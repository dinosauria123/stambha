//! The way back from a macOS update: an undo journal for a disk.
//!
//! Apple's updater turns its downloaded image into the System volume in place
//! (`apfs_invert`) and has no way back from there. So while an update runs,
//! the guest's disk is a [`Guarded`] one: before a chunk of it is written for
//! the first time, its old content goes to a journal on another device, and
//! only once that is durable does the write reach the disk. [`restore`] puts
//! every saved chunk back; [`Guarded::commit`] keeps the new content.
//!
//! The journal's device is whatever the caller has: a file on the USB stick
//! or a partition. It is never the guarded disk's own container.
//!
//! **The seal.** From the first write to the end, the first block of each
//! sealed container holds Stambha's marker on the real disk, and the guest is
//! served (and writes) the real block from the journal's memory. No other
//! system, older Stambha or repair tool finds an APFS container there, so
//! none mounts, repairs or writes the half-updated one. It does not stop a
//! tool that erases or repartitions the disk; a restore refuses a disk whose
//! sealed blocks hold neither the marker nor their old content.
//!
//! **Layout.** Two copies of the [`Head`], written in turn, then the map of
//! chunks whose old content does not matter, then fixed-size slots, each a
//! record header and a chunk. Everything is checksummed. A record torn by a
//! power cut ends the journal: its chunk was not written yet, as the write
//! waits for the flush. A bad record that others were already flushed after
//! is damage, and a restore refuses rather than restore a part. Damage to
//! the last flushed records alone looks like a torn end; a device that
//! reports a flush it did not make can lose them so.
//!
//! Restoring only rewrites the same old content, so one that was itself cut
//! is simply run again.
use alloc::{collections::BTreeMap, vec, vec::Vec};
use core::fmt;
use stela_crypto::Sha256;
use stela_crypto::digest::Digest;
use stela_drivers::block::{BlockDevice, BlockError, Identity};

/// What is saved at once.
pub const CHUNK: usize = 64 << 10;
/// The journal's and the seals' unit.
const UNIT: usize = 4096;
const SLOT: usize = UNIT + CHUNK;
/// The least a disk writes whole.
const SECTOR: usize = 512;
/// Containers one journal seals at most.
pub const MAX_SEALS: usize = 8;
const HEAD_BYTES: usize = UNIT * (1 + 2 * MAX_SEALS);
/// The most records between two flushes.
const WINDOW: u64 = 64;
const HEAD_MAGIC: &[u8; 8] = b"STAMBUN1";
const RECORD_MAGIC: &[u8; 8] = b"STAMBUR1";
const MARKER: &[u8; 32] = b"STAMBHA: macOS update unfinished";

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Error {
    /// The guarded disk failed.
    Disk(BlockError),
    /// The journal's device failed or is gone.
    Journal(BlockError),
    /// The journal holds no more chunks.
    Full,
    /// The device is too small for a journal of this disk.
    TooSmall,
    /// A journal is there and is not finished.
    Unfinished,
    /// No journal, or none that can be read.
    NoJournal,
    /// The journal is another disk's, or another journal than expected.
    OtherDisk,
    /// The disk was changed by something else since.
    DiskChanged,
    /// Saved content that the restore needs is damaged.
    Damaged,
    /// The call does not fit the journal's state.
    State(State),
    /// The seals are not distinct aligned blocks of the disk.
    Seals,
    /// A device's blocks do not divide the journal's unit.
    BlockSize(u32),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Disk(error) => write!(f, "the Mac's disk failed: {error}"),
            Self::Journal(error) => write!(f, "the undo journal's device failed: {error}"),
            Self::Full => f.write_str("the undo journal is full"),
            Self::TooSmall => f.write_str("there is too little room for the undo journal"),
            Self::Unfinished => f.write_str("an earlier update's undo journal is not finished"),
            Self::NoJournal => f.write_str("there is no readable undo journal"),
            Self::OtherDisk => f.write_str("the undo journal belongs to another disk or update"),
            Self::DiskChanged => f.write_str(
                "something else changed the Mac's disk during the update, so the old content \
                 was not put back over it",
            ),
            Self::Damaged => f.write_str("the undo journal is damaged"),
            Self::State(state) => write!(f, "the undo journal is in state {state:?}"),
            Self::Seals => f.write_str("the sealed blocks are not distinct blocks of the disk"),
            Self::BlockSize(size) => write!(f, "unsupported block size {size}"),
        }
    }
}

impl core::error::Error for Error {}

pub type Result<T, E = Error> = core::result::Result<T, E>;

/// How far the update is. What a start does that finds each is [`recover`]'s.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum State {
    /// The updater runs: a start that finds this restores.
    Updating = 1,
    /// The updater finished; the new system has not started: the next start
    /// is its trial ([`Guarded::resume_trial`]).
    Updated = 2,
    /// The trial started: a start that finds this restores.
    Trial = 3,
    /// The new content is kept: a start that finds this finishes the commit.
    Committing = 4,
    Committed = 5,
    Restored = 6,
}

impl State {
    fn parse(value: u8) -> Option<Self> {
        [
            Self::Updating,
            Self::Updated,
            Self::Trial,
            Self::Committing,
            Self::Committed,
            Self::Restored,
        ]
        .into_iter()
        .find(|state| *state as u8 == value)
    }

    /// Whether nothing is left to do.
    pub fn finished(self) -> bool {
        matches!(self, Self::Committed | Self::Restored)
    }
}

type Unit = [u8; UNIT];

#[derive(Clone, Debug, PartialEq, Eq)]
struct Seal {
    /// The sealed block's byte offset on the disk.
    at: u64,
    old: Unit,
    /// What the guest last wrote there.
    new: Unit,
}

#[derive(Clone, Debug, PartialEq, Eq)]
struct Head {
    generation: u64,
    state: State,
    id: [u8; 16],
    disk_bytes: u64,
    disk: [u8; 32],
    map: [u8; 32],
    seals: Vec<Seal>,
}

fn sha(parts: &[&[u8]]) -> [u8; 32] {
    let mut hash = Sha256::new();
    parts.iter().for_each(|part| hash.update(part));
    hash.finalize().into()
}

fn bytes_of(identity: &Identity) -> u64 {
    identity.blocks * u64::from(identity.block_size)
}

/// What names a disk: its model, serial and size.
fn disk_name(identity: &Identity) -> [u8; 32] {
    sha(&[
        identity.model.as_bytes(),
        &[0],
        identity.serial.as_bytes(),
        &[0],
        &bytes_of(identity).to_le_bytes(),
    ])
}

fn u64_at(bytes: &[u8], at: usize) -> u64 {
    u64::from_le_bytes(bytes[at..at + 8].try_into().expect("8 bytes"))
}

impl Head {
    fn encode(&self) -> Vec<u8> {
        let mut bytes = vec![0; HEAD_BYTES];
        bytes[..8].copy_from_slice(HEAD_MAGIC);
        bytes[8..16].copy_from_slice(&self.generation.to_le_bytes());
        bytes[16] = self.state as u8;
        bytes[17] = self.seals.len() as u8;
        bytes[24..40].copy_from_slice(&self.id);
        bytes[40..48].copy_from_slice(&self.disk_bytes.to_le_bytes());
        bytes[48..80].copy_from_slice(&self.disk);
        bytes[80..112].copy_from_slice(&self.map);
        for (index, seal) in self.seals.iter().enumerate() {
            bytes[128 + index * 8..][..8].copy_from_slice(&seal.at.to_le_bytes());
            bytes[UNIT * (1 + 2 * index)..][..UNIT].copy_from_slice(&seal.old);
            bytes[UNIT * (2 + 2 * index)..][..UNIT].copy_from_slice(&seal.new);
        }
        let sum = sha(&[&bytes]);
        bytes[UNIT - 32..UNIT].copy_from_slice(&sum);
        bytes
    }

    fn decode(bytes: &[u8]) -> Option<Self> {
        let mut unsummed = bytes.to_vec();
        unsummed[UNIT - 32..UNIT].fill(0);
        if &bytes[..8] != HEAD_MAGIC || bytes[UNIT - 32..UNIT] != sha(&[&unsummed]) {
            return None;
        }
        let count = usize::from(bytes[17]);
        if count > MAX_SEALS {
            return None;
        }
        let unit = |at: usize| -> Unit { bytes[at * UNIT..][..UNIT].try_into().expect("a unit") };
        Some(Self {
            generation: u64_at(bytes, 8),
            state: State::parse(bytes[16])?,
            id: bytes[24..40].try_into().expect("16 bytes"),
            disk_bytes: u64_at(bytes, 40),
            disk: bytes[48..80].try_into().expect("32 bytes"),
            map: bytes[80..112].try_into().expect("32 bytes"),
            seals: (0..count)
                .map(|index| Seal {
                    at: u64_at(bytes, 128 + index * 8),
                    old: unit(1 + 2 * index),
                    new: unit(2 + 2 * index),
                })
                .collect(),
        })
    }

    fn marker(&self) -> Unit {
        let mut marker = [0; UNIT];
        marker[..32].copy_from_slice(MARKER);
        marker[32..48].copy_from_slice(&self.id);
        marker
    }
}

/// Read in transfers of a chunk at most.
fn read(
    device: &mut dyn BlockDevice,
    at: u64,
    bytes: &mut [u8],
) -> core::result::Result<(), BlockError> {
    let block = u64::from(device.identity().block_size);
    for (index, part) in bytes.chunks_mut(CHUNK).enumerate() {
        device.read((at + (index * CHUNK) as u64) / block, part)?;
    }
    Ok(())
}

fn write(
    device: &mut dyn BlockDevice,
    at: u64,
    bytes: &[u8],
) -> core::result::Result<(), BlockError> {
    let block = u64::from(device.identity().block_size);
    for (index, part) in bytes.chunks(CHUNK).enumerate() {
        device.write((at + (index * CHUNK) as u64) / block, part)?;
    }
    Ok(())
}

/// One bit per chunk.
struct Bitmap(Vec<u8>);

impl Bitmap {
    fn has(&self, chunk: u64) -> bool {
        self.0[(chunk / 8) as usize] & (1 << (chunk % 8)) != 0
    }
    fn set(&mut self, chunk: u64) {
        self.0[(chunk / 8) as usize] |= 1 << (chunk % 8);
    }
}

fn map_bytes(disk_bytes: u64) -> usize {
    (disk_bytes.div_ceil(CHUNK as u64).div_ceil(8) as usize).next_multiple_of(UNIT)
}

/// How many bytes a journal that saves `chunks` chunks of a disk takes.
pub fn journal_bytes(disk_bytes: u64, chunks: u64) -> u64 {
    (2 * HEAD_BYTES + map_bytes(disk_bytes)) as u64 + chunks * SLOT as u64
}

/// A saved chunk as its slot holds it.
struct Record {
    chunk: u64,
    /// How many records were durable when this one was written.
    durable: u64,
    old: Vec<u8>,
}

/// The journal on its device.
struct Journal<T> {
    target: T,
    head: Head,
    records: u64,
    durable: u64,
}

/// The newest valid head on `target`.
fn newest(target: &mut dyn BlockDevice) -> Result<Option<Head>> {
    check_blocks(target.identity())?;
    if bytes_of(target.identity()) < 2 * HEAD_BYTES as u64 {
        return Ok(None);
    }
    let mut newest: Option<Head> = None;
    for copy in 0..2 {
        let mut bytes = vec![0; HEAD_BYTES];
        read(target, copy * HEAD_BYTES as u64, &mut bytes).map_err(Error::Journal)?;
        if let Some(head) = Head::decode(&bytes)
            && newest
                .as_ref()
                .is_none_or(|n| n.generation < head.generation)
        {
            newest = Some(head);
        }
    }
    Ok(newest)
}

/// The state of the journal on `target`, when it holds one.
pub fn state(target: &mut dyn BlockDevice) -> Result<Option<State>> {
    Ok(newest(target)?.map(|head| head.state))
}

impl<T: BlockDevice> Journal<T> {
    fn open(mut target: T) -> Result<Self> {
        let head = newest(&mut target)?.ok_or(Error::NoJournal)?;
        Ok(Self {
            target,
            head,
            records: 0,
            durable: 0,
        })
    }

    /// Write the head, changed, as the next generation over the older copy,
    /// durably.
    fn put_head(&mut self, change: impl FnOnce(&mut Head)) -> Result<()> {
        let mut head = self.head.clone();
        head.generation += 1;
        change(&mut head);
        let at = (head.generation % 2) * HEAD_BYTES as u64;
        write(&mut self.target, at, &head.encode()).map_err(Error::Journal)?;
        self.target.flush().map_err(Error::Journal)?;
        self.head = head;
        Ok(())
    }

    fn map(&mut self) -> Result<Bitmap> {
        let mut map = vec![0; map_bytes(self.head.disk_bytes)];
        read(&mut self.target, 2 * HEAD_BYTES as u64, &mut map).map_err(Error::Journal)?;
        if sha(&[&map]) != self.head.map {
            return Err(Error::Damaged);
        }
        Ok(Bitmap(map))
    }

    fn slot_at(&self, slot: u64) -> u64 {
        journal_bytes(self.head.disk_bytes, slot)
    }

    fn slots(&self) -> u64 {
        bytes_of(self.target.identity()).saturating_sub(self.slot_at(0)) / SLOT as u64
    }

    /// Append chunk `chunk`'s old content; durable at [`Self::sync`].
    fn append(&mut self, chunk: u64, old: &[u8]) -> Result<()> {
        if self.records >= self.slots() {
            return Err(Error::Full);
        }
        let mut slot = vec![0; SLOT];
        slot[..8].copy_from_slice(RECORD_MAGIC);
        slot[8..24].copy_from_slice(&self.head.id);
        slot[24..32].copy_from_slice(&self.records.to_le_bytes());
        slot[32..40].copy_from_slice(&self.durable.to_le_bytes());
        slot[40..48].copy_from_slice(&chunk.to_le_bytes());
        slot[48..56].copy_from_slice(&(old.len() as u64).to_le_bytes());
        slot[UNIT..UNIT + old.len()].copy_from_slice(old);
        let sum = sha(&[&slot]);
        slot[64..96].copy_from_slice(&sum);
        let at = self.slot_at(self.records);
        write(&mut self.target, at, &slot).map_err(Error::Journal)?;
        self.records += 1;
        Ok(())
    }

    fn sync(&mut self) -> Result<()> {
        self.target.flush().map_err(Error::Journal)?;
        self.durable = self.records;
        Ok(())
    }

    fn record(&mut self, slot: u64) -> Result<Option<Record>> {
        if slot >= self.slots() {
            return Ok(None);
        }
        let at = self.slot_at(slot);
        let mut bytes = vec![0; SLOT];
        read(&mut self.target, at, &mut bytes).map_err(Error::Journal)?;
        let sum: [u8; 32] = bytes[64..96].try_into().expect("32 bytes");
        bytes[64..96].fill(0);
        let (chunk, durable) = (u64_at(&bytes, 40), u64_at(&bytes, 32));
        let start = chunk.saturating_mul(CHUNK as u64);
        let length = self.head.disk_bytes.saturating_sub(start).min(CHUNK as u64);
        if &bytes[..8] != RECORD_MAGIC
            || bytes[8..24] != self.head.id
            || u64_at(&bytes, 24) != slot
            || length == 0
            || u64_at(&bytes, 48) != length
            || sha(&[&bytes]) != sum
        {
            return Ok(None);
        }
        bytes.drain(..UNIT);
        bytes.truncate(length as usize);
        Ok(Some(Record {
            chunk,
            durable,
            old: bytes,
        }))
    }

    /// Find the end of the journal, giving each record's slot and chunk to
    /// `seen`.
    fn scan(&mut self, mut seen: impl FnMut(u64, u64)) -> Result<()> {
        let mut end = 0;
        while let Some(record) = self.record(end)? {
            seen(end, record.chunk);
            end += 1;
        }
        // Records are flushed at least every WINDOW, so the first one written
        // after a flush that covered this slot is at most WINDOW further on.
        for later in end + 1..=end + WINDOW {
            if self
                .record(later)?
                .is_some_and(|record| record.durable > end)
            {
                return Err(Error::Damaged);
            }
        }
        (self.records, self.durable) = (end, end);
        Ok(())
    }
}

fn check_blocks(identity: &Identity) -> Result<()> {
    match identity.block_size {
        size if size != 0 && UNIT.is_multiple_of(size as usize) => Ok(()),
        size => Err(Error::BlockSize(size)),
    }
}

/// A disk whose every first write to a chunk is preceded by a durable copy of
/// the chunk's old content.
pub struct Guarded<D, T> {
    disk: D,
    journal: Journal<T>,
    /// Chunks that need no saving: saved, or of no old content that matters.
    settled: Bitmap,
    identity: Identity,
    /// The journal's device failed: no write reaches the disk until
    /// [`Self::reconnect`].
    lost: bool,
}

impl<D: BlockDevice, T: BlockDevice> Guarded<D, T> {
    /// Start a journal named `id` on `target` for `disk` and seal the blocks
    /// at the byte offsets `seals`. `unneeded` says which chunks' old content
    /// does not matter (only free space): they are not saved, so a restore
    /// leaves in them what the update wrote.
    pub fn start(
        mut disk: D,
        mut target: T,
        id: [u8; 16],
        seals: &[u64],
        mut unneeded: impl FnMut(u64) -> bool,
    ) -> Result<Self> {
        check_blocks(disk.identity())?;
        let earlier = newest(&mut target)?;
        if earlier.as_ref().is_some_and(|head| !head.state.finished()) {
            return Err(Error::Unfinished);
        }
        let disk_bytes = bytes_of(disk.identity());
        if bytes_of(target.identity()) < journal_bytes(disk_bytes, WINDOW) {
            return Err(Error::TooSmall);
        }
        if seals.len() > MAX_SEALS
            || seals.iter().enumerate().any(|(index, at)| {
                !at.is_multiple_of(UNIT as u64)
                    || at + UNIT as u64 > disk_bytes
                    || seals[..index].contains(at)
            })
        {
            return Err(Error::Seals);
        }
        let mut map = Bitmap(vec![0; map_bytes(disk_bytes)]);
        (0..disk_bytes.div_ceil(CHUNK as u64))
            .filter(|&chunk| unneeded(chunk))
            .for_each(|chunk| map.set(chunk));
        write(&mut target, 2 * HEAD_BYTES as u64, &map.0).map_err(Error::Journal)?;
        target.flush().map_err(Error::Journal)?;
        let mut sealed = Vec::new();
        for &at in seals {
            let mut old = [0; UNIT];
            read(&mut disk, at, &mut old).map_err(Error::Disk)?;
            sealed.push(Seal { at, old, new: old });
        }
        let mut journal = Journal {
            target,
            head: Head {
                // Over an earlier, finished journal its generations go on, so
                // its heads are the older ones.
                generation: earlier.map_or(0, |head| head.generation),
                state: State::Updating,
                id,
                disk_bytes,
                disk: disk_name(disk.identity()),
                map: sha(&[&map.0]),
                seals: sealed,
            },
            records: 0,
            durable: 0,
        };
        journal.put_head(|_| ())?;
        write_seals(&mut disk, &journal.head, |head, _| head.marker())?;
        Ok(Self::new(disk, journal, map))
    }

    fn new(disk: D, journal: Journal<T>, settled: Bitmap) -> Self {
        let mut identity = disk.identity().clone();
        // Discards are dropped: they could remove what is not saved yet.
        identity.features.discard = None;
        identity.features.write_zeroes = None;
        Self {
            disk,
            journal,
            settled,
            identity,
            lost: false,
        }
    }

    /// The updater finished and what it left was checked: the next start is
    /// the new system's trial.
    pub fn updated(&mut self) -> Result<()> {
        self.step(State::Updating, State::Updated)
    }

    /// Go on guarding in the new system's first start. From here to
    /// [`Self::commit`], a start that finds the journal restores.
    pub fn resume_trial(mut disk: D, target: T) -> Result<Self> {
        let mut journal = Journal::open(target)?;
        if journal.head.state != State::Updated {
            return Err(Error::State(journal.head.state));
        }
        check_disk(&mut disk, &journal.head)?;
        let mut settled = journal.map()?;
        journal.scan(|_, chunk| settled.set(chunk))?;
        journal.put_head(|head| head.state = State::Trial)?;
        Ok(Self::new(disk, journal, settled))
    }

    /// The new system started: keep it. There is no way back after this.
    pub fn commit(&mut self) -> Result<()> {
        self.step(State::Trial, State::Committing)?;
        finish_commit(&mut self.disk, &mut self.journal)
    }

    fn step(&mut self, from: State, to: State) -> Result<()> {
        if self.journal.head.state != from {
            return Err(Error::State(self.journal.head.state));
        }
        if self.lost {
            return Err(Error::Journal(LOST));
        }
        // What the new state vouches for is durable before it is.
        self.disk.flush().map_err(Error::Disk)?;
        let result = self.journal.put_head(|head| head.state = to);
        self.lost |= result.is_err();
        result
    }

    /// The journal's device was unplugged: refuse every write from now on. A
    /// write to saved chunks alone never asks the journal, so the caller that
    /// hears of it says so.
    pub fn unplugged(&mut self) {
        self.lost = true;
    }

    /// Whether the journal's device is gone, and with it every write.
    pub fn lost(&self) -> bool {
        self.lost
    }

    /// Chunks saved so far, and how many fit.
    pub fn usage(&self) -> (u64, u64) {
        (self.journal.records, self.journal.slots())
    }

    /// The journal's device is back as `target`: go on once it holds this
    /// very journal with every record that was durable.
    pub fn reconnect(&mut self, target: T) -> Result<()> {
        let mut journal = Journal::open(target)?;
        if journal.head.id != self.journal.head.id
            || journal.head.generation < self.journal.head.generation
        {
            return Err(Error::OtherDisk);
        }
        journal.scan(|_, _| ())?;
        if journal.records < self.journal.durable {
            return Err(Error::Damaged);
        }
        // Records past the durable ones belong to writes that never ran.
        journal.records = self.journal.durable;
        journal.durable = self.journal.durable;
        // The guest's latest sealed blocks are only in memory.
        journal.head.seals.clone_from(&self.journal.head.seals);
        self.journal = journal;
        self.lost = false;
        Ok(())
    }

    /// Save what a write of `bytes` bytes at `at` changes for the first time.
    fn save(&mut self, at: u64, bytes: usize) -> Result<()> {
        if self.lost {
            return Err(Error::Journal(LOST));
        }
        let first = self.journal.records;
        let mut saved = Vec::new();
        let result = self.save_chunks(at, bytes, &mut saved);
        if let Err(error) = &result {
            // Nothing of this write reached the disk. Records that were not
            // flushed are written over by the next ones.
            self.journal.records = self.journal.durable;
            self.lost |= matches!(error, Error::Journal(_));
        }
        for (slot, chunk) in (first..self.journal.durable).zip(saved) {
            debug_assert!(slot < self.journal.durable);
            self.settled.set(chunk);
        }
        result
    }

    fn save_chunks(&mut self, at: u64, bytes: usize, saved: &mut Vec<u64>) -> Result<()> {
        for chunk in at / CHUNK as u64..(at + bytes as u64).div_ceil(CHUNK as u64) {
            if self.settled.has(chunk) {
                continue;
            }
            let start = chunk * CHUNK as u64;
            let length = (self.journal.head.disk_bytes - start).min(CHUNK as u64) as usize;
            let mut old = vec![0; length];
            read(&mut self.disk, start, &mut old).map_err(Error::Disk)?;
            self.journal.append(chunk, &old)?;
            saved.push(chunk);
            if self.journal.records - self.journal.durable >= WINDOW {
                self.journal.sync()?;
            }
        }
        match self.journal.records != self.journal.durable {
            true => self.journal.sync(),
            false => Ok(()),
        }
    }

    fn put(&mut self, lba: u64, data: &[u8], fua: bool) -> Result<(), BlockError> {
        self.identity.check_write(lba, data.len())?;
        let at = lba * u64::from(self.identity.block_size);
        self.save(at, data.len()).map_err(block_error)?;
        let marker = self.journal.head.marker();
        let mut real = Vec::new();
        for seal in &mut self.journal.head.seals {
            if let Some((inside, offset, length)) = overlap(seal.at, at, data.len()) {
                if real.is_empty() {
                    real.extend_from_slice(data);
                }
                seal.new[inside..inside + length].copy_from_slice(&data[offset..offset + length]);
                real[offset..offset + length].copy_from_slice(&marker[inside..inside + length]);
            }
        }
        let data = if real.is_empty() { data } else { &real };
        match fua {
            true => self.disk.write_fua(lba, data),
            false => self.disk.write(lba, data),
        }
    }
}

/// Where a transfer of `bytes` at `at` meets the sealed block at `seal`: the
/// offset in the block, the offset in the transfer and the length.
fn overlap(seal: u64, at: u64, bytes: usize) -> Option<(usize, usize, usize)> {
    let (from, to) = (
        at.max(seal),
        (at + bytes as u64).min(seal.saturating_add(UNIT as u64)),
    );
    (from < to).then(|| {
        (
            (from - seal) as usize,
            (from - at) as usize,
            (to - from) as usize,
        )
    })
}

const LOST: BlockError = BlockError::Protocol("the undo journal's device is gone");

fn block_error(error: Error) -> BlockError {
    match error {
        Error::Disk(error) => error,
        Error::Journal(_) => LOST,
        _ => BlockError::Protocol("the undo journal took no more"),
    }
}

impl<D: BlockDevice, T: BlockDevice> BlockDevice for Guarded<D, T> {
    fn identity(&self) -> &Identity {
        &self.identity
    }

    fn read(&mut self, lba: u64, buffer: &mut [u8]) -> Result<(), BlockError> {
        self.disk.read(lba, buffer)?;
        let at = lba * u64::from(self.identity.block_size);
        for seal in &self.journal.head.seals {
            if let Some((inside, offset, length)) = overlap(seal.at, at, buffer.len()) {
                buffer[offset..offset + length].copy_from_slice(&seal.new[inside..inside + length]);
            }
        }
        Ok(())
    }

    fn write(&mut self, lba: u64, data: &[u8]) -> Result<(), BlockError> {
        self.put(lba, data, false)
    }

    fn write_fua(&mut self, lba: u64, data: &[u8]) -> Result<(), BlockError> {
        self.put(lba, data, true)
    }

    fn flush_cache(&mut self) -> Result<(), BlockError> {
        self.disk.flush()
    }

    /// Dropped: a discard is only a hint.
    fn discard(&mut self, _: u64, _: u64) -> Result<(), BlockError> {
        Ok(())
    }
}

fn write_seals(
    disk: &mut dyn BlockDevice,
    head: &Head,
    content: impl Fn(&Head, &Seal) -> Unit,
) -> Result<()> {
    for seal in &head.seals {
        write(disk, seal.at, &content(head, seal)).map_err(Error::Disk)?;
    }
    disk.flush().map_err(Error::Disk)
}

/// Refuse a disk that is not the journal's, or that something else wrote to:
/// each sector of a sealed block must be the marker's or one of the block's
/// own contents'. A power cut while a block is sealed or opened again leaves
/// it made of both, sector by sector. Anything that writes an APFS container
/// changes the first sector, which holds the block's checksum.
fn check_disk(disk: &mut dyn BlockDevice, head: &Head) -> Result<()> {
    check_blocks(disk.identity())?;
    if disk_name(disk.identity()) != head.disk {
        return Err(Error::OtherDisk);
    }
    for seal in &head.seals {
        let mut now = [0; UNIT];
        read(disk, seal.at, &mut now).map_err(Error::Disk)?;
        let marker = head.marker();
        let known = (0..UNIT).step_by(SECTOR).all(|at| {
            let is = |content: &Unit| now[at..at + SECTOR] == content[at..at + SECTOR];
            is(&marker) || is(&seal.old) || head.state == State::Committing && is(&seal.new)
        });
        if !known {
            return Err(Error::DiskChanged);
        }
    }
    Ok(())
}

fn finish_commit<T: BlockDevice>(
    disk: &mut dyn BlockDevice,
    journal: &mut Journal<T>,
) -> Result<()> {
    write_seals(disk, &journal.head, |_, seal| seal.new)?;
    journal.put_head(|head| head.state = State::Committed)
}

/// The sealed blocks of the unfinished journal on `target`, by byte offset,
/// with what the guest last wrote there: what a reader of the disk is served
/// in place of the marker (the new system's trial reads its boot files so).
/// Empty without a journal or with a finished one.
pub fn sealed(target: &mut dyn BlockDevice) -> Result<Vec<(u64, [u8; UNIT])>> {
    Ok(match newest(target)? {
        Some(head) if !head.state.finished() => {
            head.seals.iter().map(|seal| (seal.at, seal.new)).collect()
        }
        _ => Vec::new(),
    })
}

/// A disk read through its sealed blocks ([`sealed`]); its writes are
/// refused, as only the journal may change a guarded disk.
pub struct Unsealed<D> {
    disk: D,
    seals: Vec<(u64, [u8; UNIT])>,
    identity: Identity,
}

impl<D: BlockDevice> Unsealed<D> {
    pub fn new(disk: D, seals: Vec<(u64, [u8; UNIT])>) -> Self {
        let mut identity = disk.identity().clone();
        identity.read_only = true;
        Self {
            disk,
            seals,
            identity,
        }
    }
}

impl<D: BlockDevice> BlockDevice for Unsealed<D> {
    fn identity(&self) -> &Identity {
        &self.identity
    }

    fn read(&mut self, lba: u64, buffer: &mut [u8]) -> Result<(), BlockError> {
        self.disk.read(lba, buffer)?;
        let at = lba * u64::from(self.identity.block_size);
        for (seal, new) in &self.seals {
            if let Some((inside, offset, length)) = overlap(*seal, at, buffer.len()) {
                buffer[offset..offset + length].copy_from_slice(&new[inside..inside + length]);
            }
        }
        Ok(())
    }

    fn write(&mut self, _: u64, _: &[u8]) -> Result<(), BlockError> {
        Err(BlockError::ReadOnly)
    }
}

/// What a start found in the journal and did about it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outcome {
    /// No journal, or a finished one.
    Nothing,
    /// The new system waits for its trial ([`Guarded::resume_trial`]).
    Trial,
    /// The old content is back.
    Restored,
    /// The commit that was cut is finished.
    Committed,
}

/// Settle the journal on `target` before anything else reads `disk`: restore
/// an update or trial that did not finish, finish a commit that was cut.
pub fn recover<T: BlockDevice>(disk: &mut dyn BlockDevice, mut target: T) -> Result<Outcome> {
    let state = match state(&mut target)? {
        None | Some(State::Committed | State::Restored) => return Ok(Outcome::Nothing),
        Some(State::Updated) => return Ok(Outcome::Trial),
        Some(state) => state,
    };
    let mut journal = Journal::open(target)?;
    if state == State::Committing {
        check_disk(disk, &journal.head)?;
        finish_commit(disk, &mut journal)?;
        return Ok(Outcome::Committed);
    }
    put_back(disk, &mut journal)?;
    Ok(Outcome::Restored)
}

/// Put every old chunk back, also from a journal that waits for a trial: the
/// user's choice, or a check that found something missing.
pub fn restore<T: BlockDevice>(disk: &mut dyn BlockDevice, target: T) -> Result<()> {
    let mut journal = Journal::open(target)?;
    match journal.head.state {
        State::Updating | State::Updated | State::Trial => put_back(disk, &mut journal),
        state => Err(Error::State(state)),
    }
}

fn put_back<T: BlockDevice>(disk: &mut dyn BlockDevice, journal: &mut Journal<T>) -> Result<()> {
    check_disk(disk, &journal.head)?;
    // The whole journal is read and checked before the first write.
    let mut slots = BTreeMap::new();
    journal.scan(|slot, chunk| {
        slots.entry(chunk).or_insert(slot);
    })?;
    let marker = journal.head.marker();
    for (chunk, slot) in slots {
        let mut old = journal.record(slot)?.ok_or(Error::Damaged)?.old;
        let start = chunk * CHUNK as u64;
        // The seals stay until everything else is back.
        for seal in &journal.head.seals {
            if let Some((inside, offset, length)) = overlap(seal.at, start, old.len()) {
                old[offset..offset + length].copy_from_slice(&marker[inside..inside + length]);
            }
        }
        write(disk, start, &old).map_err(Error::Disk)?;
    }
    disk.flush().map_err(Error::Disk)?;
    write_seals(disk, &journal.head, |_, seal| seal.old)?;
    journal.put_head(|head| head.state = State::Restored)
}

/// What a measurement of the journal's device found.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Measured {
    /// Bytes a second of journal records with their flushes.
    pub bytes_per_second: u64,
    /// The longest one flush took.
    pub longest_flush_ms: u64,
}

/// The slowest journal device an update starts with.
pub const MIN_BYTES_PER_SECOND: u64 = 4_000_000;
/// The longest flush one is taken with: the guest's disk driver gives up on
/// a command that takes much longer.
pub const MAX_FLUSH_MS: u64 = 5_000;

/// Write and flush `rounds` windows of records where the journal will be,
/// timed by `now_ms`. Run before [`Guarded::start`]; refuses over an
/// unfinished journal.
pub fn measure(
    target: &mut dyn BlockDevice,
    disk_bytes: u64,
    rounds: u64,
    mut now_ms: impl FnMut() -> u64,
) -> Result<Measured> {
    if state(target)?.is_some_and(|state| !state.finished()) {
        return Err(Error::Unfinished);
    }
    if rounds == 0 || bytes_of(target.identity()) < journal_bytes(disk_bytes, rounds * WINDOW) {
        return Err(Error::TooSmall);
    }
    // Not zeroes, which some sticks store without writing.
    let slot: Vec<u8> = (0..SLOT as u32)
        .map(|index| (index.wrapping_mul(0x9e37_79b1) >> 24) as u8)
        .collect();
    let begin = now_ms();
    let mut longest = 0;
    for index in 0..rounds * WINDOW {
        write(target, journal_bytes(disk_bytes, index), &slot).map_err(Error::Journal)?;
        if (index + 1).is_multiple_of(WINDOW) {
            let before = now_ms();
            target.flush().map_err(Error::Journal)?;
            longest = longest.max(now_ms() - before);
        }
    }
    let took = (now_ms() - begin).max(1);
    Ok(Measured {
        bytes_per_second: rounds * WINDOW * SLOT as u64 * 1000 / took,
        longest_flush_ms: longest,
    })
}

/// Why a device cannot take the journal, in words for the user.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Unfit {
    /// It has `free` bytes and needs `need`.
    Small {
        free: u64,
        need: u64,
    },
    Slow,
}

impl fmt::Display for Unfit {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Small { free, need } => write!(
                f,
                "The USB stick has {} GB free and the update needs {} GB there, so it can undo \
                 itself if something goes wrong. Use a bigger stick. Nothing was changed.",
                free / 1_000_000_000,
                need.div_ceil(1_000_000_000)
            ),
            Self::Slow => f.write_str(
                "The USB stick is too slow to keep the update safe. Use a faster one, in a USB 3 \
                 port. Nothing was changed.",
            ),
        }
    }
}

/// Whether a device with `free` bytes that measured `speed` takes a journal
/// of up to `chunks` chunks.
pub fn fit(free: u64, disk_bytes: u64, chunks: u64, speed: Measured) -> Result<(), Unfit> {
    let need = journal_bytes(disk_bytes, chunks);
    if free < need {
        return Err(Unfit::Small { free, need });
    }
    if speed.bytes_per_second < MIN_BYTES_PER_SECOND || speed.longest_flush_ms > MAX_FLUSH_MS {
        return Err(Unfit::Slow);
    }
    Ok(())
}

#[cfg(test)]
mod tests;
