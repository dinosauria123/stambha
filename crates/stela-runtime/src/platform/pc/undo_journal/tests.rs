//! Two devices with volatile caches on one power supply: every write, torn
//! write and flush of either is a point where the power can go.
use super::*;
use alloc::{boxed::Box, rc::Rc, string::String};
use core::cell::{Cell, RefCell};
use stela_drivers::block::{Features, Transport};

const BLOCK: usize = 512;
const DISK_CHUNKS: usize = 48;
/// The last chunk is a short one.
const DISK: usize = DISK_CHUNKS * CHUNK - 3 * UNIT;
/// The sealed container starts in the middle of a chunk.
const SEAL: u64 = (2 * CHUNK + 3 * UNIT) as u64;
const ID: [u8; 16] = [0x5a; 16];

/// xorshift64*: the tests' own repeatable choices.
struct Random(u64);

impl Random {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_f491_4f6c_dd1d)
    }
    fn below(&mut self, limit: u64) -> u64 {
        self.next() % limit
    }
}

/// The supply both devices hang on: after `left` more events it is off.
#[derive(Clone)]
struct Power {
    left: Rc<Cell<Option<u64>>>,
    events: Rc<Cell<u64>>,
    off: Rc<Cell<bool>>,
}

impl Power {
    fn new() -> Self {
        Self {
            left: Rc::new(Cell::new(None)),
            events: Rc::new(Cell::new(0)),
            off: Rc::new(Cell::new(false)),
        }
    }
    /// Count one event; false when the power is gone by now.
    fn event(&self) -> bool {
        self.events.set(self.events.get() + 1);
        match self.left.get() {
            None => true,
            Some(0) => {
                self.off.set(true);
                false
            }
            Some(left) => {
                self.left.set(Some(left - 1));
                true
            }
        }
    }
}

/// The medium of a device and the writes its cache still holds.
struct Medium {
    durable: Vec<u8>,
    cached: Vec<(usize, Vec<u8>)>,
    random: Random,
}

#[derive(Clone)]
struct Device {
    medium: Rc<RefCell<Medium>>,
    identity: Rc<Identity>,
    power: Power,
    present: Rc<Cell<bool>>,
}

impl Device {
    fn new(bytes: Vec<u8>, serial: &str, power: &Power, seed: u64) -> Self {
        Self {
            identity: Rc::new(Identity {
                transport: Transport::VirtioBlk,
                location: String::from("test"),
                model: String::from("test"),
                serial: serial.into(),
                blocks: (bytes.len() / BLOCK) as u64,
                block_size: BLOCK as u32,
                read_only: false,
                features: Features {
                    write_cache: true,
                    ..Features::default()
                },
            }),
            medium: Rc::new(RefCell::new(Medium {
                durable: bytes,
                cached: Vec::new(),
                random: Random(seed | 1),
            })),
            power: power.clone(),
            present: Rc::new(Cell::new(true)),
        }
    }

    /// What the medium holds after the cut: of each cached write all, none or
    /// any of its blocks, in any order.
    fn lose_power(&self) {
        let medium = &mut *self.medium.borrow_mut();
        for (at, data) in core::mem::take(&mut medium.cached) {
            let way = medium.random.below(4);
            for (index, block) in data.chunks(BLOCK).enumerate() {
                let kept = match way {
                    0 => false,
                    1 => true,
                    _ => medium.random.below(2) == 0,
                };
                if kept {
                    let at = at + index * BLOCK;
                    medium.durable[at..at + BLOCK].copy_from_slice(block);
                }
            }
        }
    }

    fn durable(&self) -> Vec<u8> {
        let medium = self.medium.borrow();
        assert!(medium.cached.is_empty());
        medium.durable.clone()
    }

    fn failure() -> BlockError {
        BlockError::Device { status: 0xdead }
    }
}

impl BlockDevice for Device {
    fn identity(&self) -> &Identity {
        &self.identity
    }

    fn read(&mut self, lba: u64, buffer: &mut [u8]) -> Result<(), BlockError> {
        if !self.present.get() || self.power.off.get() {
            return Err(Self::failure());
        }
        self.identity.check(lba, buffer.len())?;
        let at = lba as usize * BLOCK;
        let medium = self.medium.borrow();
        buffer.copy_from_slice(&medium.durable[at..at + buffer.len()]);
        for (start, data) in &medium.cached {
            let (from, to) = (at.max(*start), (at + buffer.len()).min(start + data.len()));
            if from < to {
                buffer[from - at..to - at].copy_from_slice(&data[from - start..to - start]);
            }
        }
        Ok(())
    }

    fn write(&mut self, lba: u64, data: &[u8]) -> Result<(), BlockError> {
        self.identity.check_write(lba, data.len())?;
        if !self.present.get() {
            return Err(Self::failure());
        }
        // A write the power went during may reach the medium in part.
        let was_off = self.power.off.get();
        let powered = self.power.event();
        if powered || !was_off {
            let at = lba as usize * BLOCK;
            self.medium.borrow_mut().cached.push((at, data.to_vec()));
        }
        powered.then_some(()).ok_or(Self::failure())
    }

    fn flush_cache(&mut self) -> Result<(), BlockError> {
        if !self.present.get() || !self.power.event() {
            return Err(Self::failure());
        }
        let medium = &mut *self.medium.borrow_mut();
        for (at, data) in medium.cached.drain(..) {
            medium.durable[at..at + data.len()].copy_from_slice(&data);
        }
        Ok(())
    }
}

fn old_disk() -> Vec<u8> {
    let mut random = Random(77);
    (0..DISK / 8)
        .flat_map(|_| random.next().to_le_bytes())
        .collect()
}

fn journal_space() -> Vec<u8> {
    vec![0xee; journal_bytes(DISK as u64, DISK_CHUNKS as u64 + WINDOW) as usize]
}

struct Rig {
    power: Power,
    disk: Device,
    stick: Device,
}

impl Rig {
    fn new(seed: u64) -> Self {
        let power = Power::new();
        Self {
            disk: Device::new(old_disk(), "disk", &power, seed ^ 0xabcd),
            stick: Device::new(journal_space(), "stick", &power, seed ^ 0x1234),
            power,
        }
    }

    fn start(&self) -> Result<Guarded<Device, Device>> {
        Guarded::start(
            self.disk.clone(),
            self.stick.clone(),
            ID,
            &[0, SEAL],
            |_| false,
        )
    }

    /// Cut the power and turn it on again.
    fn cut(&self) {
        self.disk.lose_power();
        self.stick.lose_power();
        self.power.left.set(None);
        self.power.off.set(false);
    }

    fn recover(&self) -> Result<Outcome> {
        recover(&mut self.disk.clone(), self.stick.clone())
    }
}

/// What an update does to a disk: many small writes, some flushed, then a
/// long run that replaces a whole region in place as `apfs_invert` does, then
/// small writes again. Deterministic for `seed`; stops at the first error.
fn update(disk: &mut dyn BlockDevice, seed: u64) -> Result<(), BlockError> {
    let mut random = Random(seed | 1);
    let blocks = (DISK / BLOCK) as u64;
    let mut small = |disk: &mut dyn BlockDevice, count: u64| {
        for _ in 0..count {
            let length = 1 + random.below(24);
            let lba = random.below(blocks - length);
            let data = vec![random.next() as u8; length as usize * BLOCK];
            disk.write(lba, &data)?;
            if random.below(4) == 0 {
                disk.flush()?;
            }
        }
        Ok::<_, BlockError>(())
    };
    small(disk, 12)?;
    // The system volume's blocks, in transfers across many chunks.
    for step in 0..6 {
        let data = vec![0xa0 + step as u8; 4 * CHUNK];
        disk.write(((8 + 4 * step) * CHUNK / BLOCK) as u64 + 5, &data)?;
    }
    disk.flush()?;
    // The sealed blocks, which APFS writes at every checkpoint.
    disk.write(SEAL / BLOCK as u64, &[0x77; UNIT])?;
    disk.write(0, &[0x78; 2 * UNIT])?;
    small(disk, 12)?;
    disk.flush()
}

/// The events an undisturbed run of `run` takes.
fn events(seed: u64, run: impl Fn(&Rig)) -> u64 {
    let rig = Rig::new(seed);
    run(&rig);
    rig.power.events.get()
}

fn whole_update(rig: &Rig, seed: u64) -> Result<()> {
    let mut guarded = rig.start()?;
    update(&mut guarded, seed).map_err(Error::Disk)
}

#[test]
fn power_cut_at_every_point_of_an_update_puts_every_block_back() {
    let old = old_disk();
    for seed in 1..=3 {
        let total = events(seed, |rig| whole_update(rig, seed).unwrap());
        assert!(total > 60, "{total}");
        for at in 0..total {
            let rig = Rig::new(seed * 1000 + at);
            rig.power.left.set(Some(at));
            assert!(whole_update(&rig, seed).is_err());
            rig.cut();
            rig.recover().unwrap();
            assert!(rig.disk.durable() == old, "seed {seed} cut {at}");
            // The next start finds nothing to do.
            assert_eq!(rig.recover(), Ok(Outcome::Nothing));
        }
    }
}

#[test]
fn power_cut_at_every_point_of_the_restore_is_repeated_to_the_same_disk() {
    let old = old_disk();
    let prepare = |seed| {
        let rig = Rig::new(seed);
        whole_update(&rig, 5).unwrap();
        rig.cut();
        rig
    };
    let rig = prepare(1);
    let before = rig.power.events.get();
    assert_eq!(rig.recover(), Ok(Outcome::Restored));
    let total = rig.power.events.get() - before;
    for at in 0..total {
        let rig = prepare(at + 2);
        let mut random = Random(at + 9);
        rig.power.left.set(Some(at));
        assert!(rig.recover().is_err());
        rig.cut();
        // Cut again somewhere in the second try, then let the third run.
        rig.power.left.set(Some(random.below(total)));
        let _ = rig.recover();
        rig.cut();
        rig.recover().unwrap();
        assert!(rig.disk.durable() == old, "cut {at}");
    }
}

#[test]
fn power_cut_at_every_point_of_a_trial_and_commit_leaves_one_whole_system() {
    let old = old_disk();
    let run = |rig: &Rig| -> Result<()> {
        let mut guarded = rig.start()?;
        update(&mut guarded, 3).map_err(Error::Disk)?;
        guarded.updated()?;
        drop(guarded);
        let mut guarded = Guarded::resume_trial(rig.disk.clone(), rig.stick.clone())?;
        update(&mut guarded, 4).map_err(Error::Disk)?;
        guarded.commit()
    };
    let rig = Rig::new(1);
    run(&rig).unwrap();
    rig.cut();
    let new = rig.disk.durable();
    // What the two updates write without any journal.
    let mut plain = Rig::new(1).disk;
    update(&mut plain, 3).unwrap();
    update(&mut plain, 4).unwrap();
    assert!(new == plain.durable());

    let total = rig.power.events.get();
    let (mut kept, mut trials) = (0, 0);
    for at in 0..total {
        let rig = Rig::new(at + 2);
        rig.power.left.set(Some(at));
        assert!(run(&rig).is_err());
        rig.cut();
        if rig.recover().unwrap() == Outcome::Trial {
            // The user, or a failed check, may still go back from here.
            trials += 1;
            restore(&mut rig.disk.clone(), rig.stick.clone()).unwrap();
        }
        let now = rig.disk.durable();
        assert!(now == old || now == new, "cut {at}");
        kept += u32::from(now == new);
    }
    assert!(kept > 0 && trials > 0);
}

#[test]
fn a_write_reaches_the_disk_only_after_its_old_content_is_durable() {
    let rig = Rig::new(1);
    let mut guarded = rig.start().unwrap();
    let before = rig.stick.medium.borrow().durable.clone();
    guarded.write(40 * 128, &[1; BLOCK]).unwrap();
    assert!(rig.stick.medium.borrow().durable != before);
    assert!(rig.stick.medium.borrow().cached.is_empty());
    assert_eq!(guarded.usage().0, 1);
    // A chunk is saved once, and never by a read or a discard.
    guarded.write(40 * 128 + 7, &[2; BLOCK]).unwrap();
    guarded.read(0, &mut [0; BLOCK]).unwrap();
    guarded.discard(0, 4096).unwrap();
    assert_eq!(guarded.usage().0, 1);
    assert!(guarded.identity().features.discard.is_none());
}

#[test]
fn without_its_stick_nothing_reaches_the_disk_until_it_is_back() {
    let rig = Rig::new(1);
    let mut guarded = rig.start().unwrap();
    guarded.write(0, &[1; UNIT]).unwrap();
    guarded.write(10 * 128, &[1; BLOCK]).unwrap();
    guarded.flush().unwrap();
    let before = rig.disk.durable();
    rig.stick.present.set(false);
    assert_eq!(guarded.write(20 * 128, &[2; BLOCK]), Err(LOST));
    assert!(guarded.lost());
    // Even to a chunk that is saved already.
    assert_eq!(guarded.write(10 * 128, &[2; BLOCK]), Err(LOST));
    assert_eq!(guarded.updated(), Err(Error::Journal(LOST)));
    assert!(rig.disk.durable() == before);
    // Reads go on.
    let mut sealed = [0; UNIT];
    guarded.read(0, &mut sealed).unwrap();
    assert_eq!(sealed, [1; UNIT]);

    // Another stick, or an old copy of this one, is not taken.
    let other = Device::new(journal_space(), "other", &rig.power, 3);
    assert_eq!(guarded.reconnect(other.clone()), Err(Error::NoJournal));
    Guarded::start(rig.disk.clone(), other.clone(), [9; 16], &[], |_| false).unwrap();
    assert_eq!(guarded.reconnect(other), Err(Error::OtherDisk));
    assert!(guarded.lost());

    rig.stick.present.set(true);
    guarded.reconnect(rig.stick.clone()).unwrap();
    guarded.write(20 * 128, &[2; BLOCK]).unwrap();
    guarded.read(0, &mut sealed).unwrap();
    assert_eq!(sealed, [1; UNIT]);
    drop(guarded);
    rig.cut();
    assert_eq!(rig.recover(), Ok(Outcome::Restored));
    assert!(rig.disk.durable() == old_disk());
}

#[test]
fn a_stick_pulled_at_any_point_and_returned_loses_nothing() {
    for pulled in 0..30 {
        let rig = Rig::new(pulled + 1);
        let mut guarded = rig.start().unwrap();
        let mut plain = Rig::new(1).disk;
        let mut random = Random(pulled + 5);
        for step in 0..40 {
            let lba = random.below((DISK / BLOCK) as u64 - 300);
            let data = vec![step as u8; (1 + random.below(299)) as usize * BLOCK];
            if step == pulled {
                rig.stick.present.set(false);
                guarded.unplugged();
                assert_eq!(guarded.write(lba, &data), Err(LOST));
                rig.stick.present.set(true);
                guarded.reconnect(rig.stick.clone()).unwrap();
            }
            guarded.write(lba, &data).unwrap();
            plain.write(lba, &data).unwrap();
        }
        guarded.flush().unwrap();
        let (mut now, mut want) = (vec![0; DISK], vec![0; DISK]);
        guarded.read(0, &mut now).unwrap();
        plain.read(0, &mut want).unwrap();
        assert!(now == want);
        rig.cut();
        assert_eq!(rig.recover(), Ok(Outcome::Restored));
        assert!(rig.disk.durable() == old_disk(), "pulled at {pulled}");
    }
}

#[test]
fn nothing_else_sees_a_container_until_the_update_is_settled() {
    let rig = Rig::new(1);
    let old = old_disk();
    let mut guarded = rig.start().unwrap();
    let on_disk = |at: usize| rig.disk.durable()[at..at + UNIT].to_vec();
    for at in [0, SEAL as usize] {
        assert_eq!(&on_disk(at)[..32], MARKER);
        let mut seen = vec![0; UNIT];
        guarded.read((at / BLOCK) as u64, &mut seen).unwrap();
        assert_eq!(seen, old[at..at + UNIT]);
    }
    // The guest's own writes of a block stay out of the disk, also in part
    // of a larger write.
    guarded
        .write(SEAL / BLOCK as u64 - 1, &[3; UNIT + 2 * BLOCK])
        .unwrap();
    guarded.flush().unwrap();
    assert_eq!(&on_disk(SEAL as usize)[..32], MARKER);
    assert_eq!(on_disk(SEAL as usize - BLOCK)[..BLOCK], [3; BLOCK]);
    guarded.updated().unwrap();
    drop(guarded);
    let mut guarded = Guarded::resume_trial(rig.disk.clone(), rig.stick.clone()).unwrap();
    let mut seen = [0; UNIT];
    guarded.read(SEAL / BLOCK as u64, &mut seen).unwrap();
    assert_eq!(seen, [3; UNIT]);
    assert_eq!(&on_disk(SEAL as usize)[..32], MARKER);
    guarded.commit().unwrap();
    assert_eq!(on_disk(SEAL as usize), [3; UNIT]);
    assert_eq!(on_disk(0), old[..UNIT]);
}

#[test]
fn a_disk_something_else_wrote_to_is_not_overwritten() {
    let rig = Rig::new(1);
    whole_update(&rig, 1).unwrap();
    rig.cut();
    let mut disk = rig.disk.clone();
    disk.write(SEAL / BLOCK as u64, &[9; UNIT]).unwrap();
    disk.flush().unwrap();
    let before = disk.durable();
    assert_eq!(rig.recover(), Err(Error::DiskChanged));
    assert!(disk.durable() == before);
    // Another disk of the same size is not this journal's.
    let mut other = Device::new(old_disk(), "other", &rig.power, 1);
    assert_eq!(
        recover(&mut other, rig.stick.clone()),
        Err(Error::OtherDisk)
    );
    assert!(other.durable() == old_disk());
}

#[test]
fn a_seal_torn_by_a_power_cut_is_no_change_by_something_else() {
    let old = old_disk();
    for torn in 1..8 {
        let rig = Rig::new(1);
        whole_update(&rig, 1).unwrap();
        rig.cut();
        let at = SEAL as usize;
        rig.disk.medium.borrow_mut().durable[at..at + torn * BLOCK]
            .copy_from_slice(&old[at..at + torn * BLOCK]);
        assert_eq!(rig.recover(), Ok(Outcome::Restored));
        assert!(rig.disk.durable() == old);
    }
    // One foreign sector among them is.
    let rig = Rig::new(1);
    whole_update(&rig, 1).unwrap();
    rig.cut();
    rig.disk.medium.borrow_mut().durable[SEAL as usize + 5 * BLOCK] ^= 1;
    assert_eq!(rig.recover(), Err(Error::DiskChanged));
}

#[test]
fn a_damaged_record_before_others_stops_the_restore_before_its_first_write() {
    let rig = Rig::new(1);
    let mut guarded = rig.start().unwrap();
    for chunk in 0..8 {
        guarded.write(chunk * 128 + 64, &[1; BLOCK]).unwrap();
    }
    guarded.flush().unwrap();
    drop(guarded);
    let before = rig.disk.durable();
    let at = journal_bytes(DISK as u64, 3) as usize + UNIT + 100;
    rig.stick.medium.borrow_mut().durable[at] ^= 1;
    assert_eq!(rig.recover(), Err(Error::Damaged));
    assert!(rig.disk.durable() == before);
    rig.stick.medium.borrow_mut().durable[at] ^= 1;
    assert_eq!(rig.recover(), Ok(Outcome::Restored));
    assert!(rig.disk.durable() == old_disk());
}

#[test]
fn a_full_journal_refuses_the_write_and_still_restores() {
    let power = Power::new();
    let disk = Device::new(old_disk(), "disk", &power, 1);
    let small = vec![0; journal_bytes(DISK as u64, WINDOW) as usize];
    assert!(
        Guarded::start(
            disk.clone(),
            Device::new(small[BLOCK..].to_vec(), "s", &power, 1),
            ID,
            &[],
            |_| false
        )
        .is_err_and(|error| error == Error::TooSmall)
    );
    // A disk of more chunks than the journal holds.
    let big: Vec<u8> = old_disk()
        .iter()
        .cycle()
        .take(100 * CHUNK)
        .copied()
        .collect();
    let disk = Device::new(big.clone(), "disk", &power, 1);
    let stick = Device::new(small, "stick", &power, 2);
    let mut guarded = Guarded::start(disk.clone(), stick.clone(), ID, &[0], |_| false).unwrap();
    let mut refused = 0;
    for chunk in 0..100 {
        refused += u32::from(guarded.write(chunk * 128, &[1; BLOCK]).is_err());
    }
    assert_eq!(refused, 36);
    assert!(!guarded.lost());
    guarded.flush().unwrap();
    assert_eq!(recover(&mut disk.clone(), stick), Ok(Outcome::Restored));
    assert!(disk.durable() == big);
}

#[test]
fn chunks_of_free_space_are_neither_saved_nor_put_back() {
    let rig = Rig::new(1);
    let free = |chunk| (20..30).contains(&chunk);
    let mut guarded = Guarded::start(rig.disk.clone(), rig.stick.clone(), ID, &[0], free).unwrap();
    update(&mut guarded, 2).unwrap();
    assert!(guarded.usage().0 <= DISK_CHUNKS as u64 - 10);
    guarded.updated().unwrap();
    drop(guarded);
    // The map outlives the restart: a trial does not save them either.
    let mut guarded = Guarded::resume_trial(rig.disk.clone(), rig.stick.clone()).unwrap();
    let saved = guarded.usage().0;
    guarded.write(25 * 128, &[1; BLOCK]).unwrap();
    assert_eq!(guarded.usage().0, saved);
    guarded.flush().unwrap();
    assert_eq!(rig.recover(), Ok(Outcome::Restored));
    let (now, old) = (rig.disk.durable(), old_disk());
    for (chunk, (now, old)) in now.chunks(CHUNK).zip(old.chunks(CHUNK)).enumerate() {
        assert!(now == old || free(chunk as u64), "{chunk}");
    }
}

#[test]
fn an_unfinished_journal_is_never_written_over() {
    let rig = Rig::new(1);
    drop(rig.start().unwrap());
    assert!(rig.start().is_err_and(|error| error == Error::Unfinished));
    let mut stick = rig.stick.clone();
    assert_eq!(
        measure(&mut stick, DISK as u64, 1, || 0),
        Err(Error::Unfinished)
    );
    assert_eq!(rig.recover(), Ok(Outcome::Restored));
    // A finished one is, and its records are none of the new one's.
    drop(rig.start().unwrap());
    assert_eq!(state(&mut stick), Ok(Some(State::Updating)));
}

#[test]
fn a_stick_is_measured_before_anything_is_written_to_the_disk() {
    let rig = Rig::new(1);
    let mut stick = rig.stick.clone();
    let clock = Rc::new(Cell::new(0));
    let tick: Box<dyn FnMut() -> u64> = Box::new(move || {
        clock.set(clock.get() + 100);
        clock.get()
    });
    let measured = measure(&mut stick, DISK as u64, 1, tick).unwrap();
    assert_eq!(measured.longest_flush_ms, 100);
    assert_eq!(measured.bytes_per_second, WINDOW * SLOT as u64 * 1000 / 300);
    let need = journal_bytes(DISK as u64, 100);
    assert_eq!(fit(need, DISK as u64, 100, measured), Ok(()));
    assert!(matches!(
        fit(need - 1, DISK as u64, 100, measured),
        Err(Unfit::Small { .. })
    ));
    for slow in [
        Measured {
            bytes_per_second: MIN_BYTES_PER_SECOND - 1,
            ..measured
        },
        Measured {
            longest_flush_ms: MAX_FLUSH_MS + 1,
            ..measured
        },
    ] {
        assert_eq!(fit(need, DISK as u64, 100, slow), Err(Unfit::Slow));
    }
}

#[test]
fn a_reader_of_a_sealed_disk_sees_what_the_guest_wrote_and_cannot_write() {
    let rig = Rig::new(1);
    let mut guarded = rig.start().unwrap();
    guarded.write(SEAL / BLOCK as u64, &[4; UNIT]).unwrap();
    guarded.updated().unwrap();
    drop(guarded);
    let seals = sealed(&mut rig.stick.clone()).unwrap();
    assert_eq!(seals.len(), 2);
    let mut view = Unsealed::new(rig.disk.clone(), seals);
    let mut block = vec![0; UNIT + BLOCK];
    view.read(SEAL / BLOCK as u64, &mut block).unwrap();
    assert_eq!(block[..UNIT], [4; UNIT]);
    view.read(0, &mut block).unwrap();
    assert_eq!(block[..UNIT], old_disk()[..UNIT]);
    assert_eq!(view.write(0, &[0; BLOCK]), Err(BlockError::ReadOnly));
    // A finished journal seals nothing.
    restore(&mut rig.disk.clone(), rig.stick.clone()).unwrap();
    assert!(sealed(&mut rig.stick.clone()).unwrap().is_empty());
}
