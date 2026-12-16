//! A macOS update in place, held to what it may do to the disk.
//!
//! [`Update::begin`] refuses a disk, a version or a journal device that is
//! not fit for one before anything is written, and starts the undo journal
//! ([`super::undo_journal`]) with every APFS container of the Mac sealed.
//! [`Update::finish`] compares what the updater left with what was there
//! ([`Layout::lost`]) and lets the new system have its trial only when
//! nothing of the user's is missing.
//!
//! The guarded device is the whole area Stambha keeps the Mac in: its disk
//! and, when they share it, the machine state after it (NVRAM and the SEP's
//! store). One journal then takes all of them back together. A Mac whose
//! machine state is elsewhere is refused: its disk would go back to the old
//! system and its NVRAM and SEP would not.
use super::undo_journal::{self, CHUNK, Guarded, MAX_SEALS, Measured, Unfit};
use alloc::{rc::Rc, string::String, vec, vec::Vec};
use core::{cell::RefCell, fmt};
use stela_drivers::block::{BlockDevice, BlockError, Identity};
use stela_formats::{
    apfs::{self, Container, kept::Layout, space::Used},
    builds,
    payload::{ReadAt, gpt::Guid},
    preboot,
};

/// Why an update did not start, or did not pass.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Refused {
    /// The Mac's disk cannot be read as one.
    Unreadable(String),
    /// The disk is not one an update may run on ([`Layout::updatable`]).
    Disk(String),
    /// `from` is not updated to `to` ([`builds::updates`]).
    Version {
        from: String,
        to: String,
    },
    /// The machine state is not in the guarded area.
    StateElsewhere,
    /// More containers than a journal seals.
    Containers(usize),
    Journal(undo_journal::Error),
    Unfit(Unfit),
    /// What the updater did not leave as it was.
    Lost(Vec<String>),
}

impl fmt::Display for Refused {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Unreadable(error) => write!(f, "the Mac's disk cannot be read: {error}"),
            Self::Disk(reason) => write!(f, "{reason}, so there is nothing to update safely"),
            Self::Version { from, to } => write!(
                f,
                "macOS {to} is not a newer build of the installed macOS {from}; going back or \
                 to another macOS version needs a new install"
            ),
            Self::StateElsewhere => f.write_str(
                "this Mac keeps its NVRAM outside its disk area, where an update cannot be undone",
            ),
            Self::Containers(count) => {
                write!(
                    f,
                    "the Mac's disk holds {count} containers, too many to guard"
                )
            }
            Self::Journal(error) => write!(f, "{error}"),
            Self::Unfit(reason) => write!(f, "{reason}"),
            Self::Lost(lost) => {
                write!(f, "the update did not keep everything: {}", lost.join("; "))
            }
        }
    }
}

impl core::error::Error for Refused {}

/// The first `bytes` bytes of a device, read at any offset.
struct View<'a> {
    device: &'a mut dyn BlockDevice,
    bytes: u64,
}

impl ReadAt for View<'_> {
    type Error = BlockError;

    fn len(&self) -> u64 {
        self.bytes
    }

    fn read_at(&mut self, offset: u64, buffer: &mut [u8]) -> Result<(), BlockError> {
        let block = u64::from(self.device.identity().block_size);
        let end = offset + buffer.len() as u64;
        if end > self.bytes {
            return Err(BlockError::OutOfRange {
                lba: offset / block,
                blocks: (buffer.len() as u64).div_ceil(block),
                capacity: self.bytes / block,
            });
        }
        // Whole chunks, so a large read stays within a device's transfers.
        let chunk = undo_journal::CHUNK as u64;
        let mut at = offset;
        while at < end {
            let start = at / block * block;
            let stop = end.next_multiple_of(block).min(start + chunk);
            let mut whole = vec![0; (stop - start) as usize];
            self.device.read(start / block, &mut whole)?;
            let count = stop.min(end) - at;
            buffer[(at - offset) as usize..][..count as usize]
                .copy_from_slice(&whole[(at - start) as usize..][..count as usize]);
            at += count;
        }
        Ok(())
    }
}

fn layout(device: &mut dyn BlockDevice, bytes: u64) -> Result<Layout, Refused> {
    Layout::read(&mut View { device, bytes })
        .map_err(|error| Refused::Unreadable(alloc::format!("{error}")))
}

/// The byte offsets of every APFS container of the disk: macOS's, the iBoot
/// System Container and the recoveryOS container. An older Stambha starts
/// System Recovery from the last when it finds no macOS, so all are sealed.
fn containers(layout: &Layout) -> Vec<u64> {
    let types = [
        apfs::PARTITION_TYPE,
        apfs::ISC_PARTITION_TYPE,
        apfs::RECOVERY_PARTITION_TYPE,
    ]
    .map(|text| Guid::parse(text).expect("constant GUID"));
    layout
        .partitions
        .iter()
        .filter(|partition| types.contains(&partition.type_guid))
        .map(|partition| partition.first_lba * layout.sector)
        .collect()
}

/// The free blocks of each container of the disk, by the container's byte
/// range on it: a chunk wholly inside a container's free blocks holds
/// nothing the old system needs, so the journal does not save it.
pub struct FreeSpace(Vec<(u64, u64, Used)>);

impl FreeSpace {
    fn read(device: &mut dyn BlockDevice, layout: &Layout, bytes: u64) -> Result<Self, Refused> {
        let mut free = Vec::new();
        for start in containers(layout) {
            let mut view = View { device, bytes };
            let used = Container::open(&mut view, start)
                .and_then(|mut container| container.used_blocks())
                .map_err(|error| Refused::Unreadable(alloc::format!("{error}")))?;
            let end = start + used.blocks * u64::from(used.block_size);
            free.push((start, end, used));
        }
        Ok(Self(free))
    }

    /// Whether disk chunk `chunk` holds nothing in use.
    pub fn unneeded(&self, chunk: u64) -> bool {
        let (start, end) = (chunk * CHUNK as u64, (chunk + 1) * CHUNK as u64);
        self.0.iter().any(|(first, last, used)| {
            *first <= start && end <= *last && used.free(start - first, end - first)
        })
    }
}

/// The build of the one installed macOS on the first `bytes` bytes of
/// `device`: its Preboot volume's `SystemVersion.plist`, the Cryptex1 copy
/// first, as the loader reads it.
pub fn installed_build(device: &mut dyn BlockDevice, bytes: u64) -> Result<String, Refused> {
    let unreadable = |error: &dyn fmt::Display| Refused::Unreadable(alloc::format!("{error}"));
    let layout = layout(device, bytes)?;
    let group = layout.updatable().map_err(Refused::Disk)?;
    let group = apfs::uuid_text(&group);
    let mut view = View { device, bytes };
    for start in apfs::containers(&mut view).map_err(|error| unreadable(&error))? {
        let mut container =
            Container::open(&mut view, start).map_err(|error| unreadable(&error))?;
        let Ok(preboot) = container.volume_with_role(apfs::volume::APFS_VOL_ROLE_PREBOOT) else {
            continue;
        };
        for path in [preboot::CRYPTEX_SYSTEM_VERSION, preboot::SYSTEM_VERSION] {
            let path = alloc::format!("{group}/{path}");
            let device = &mut container.device;
            let Ok(inode) = preboot.lookup(device, &path, true) else {
                continue;
            };
            let bytes = preboot
                .read(device, &inode)
                .map_err(|error| unreadable(&error))?;
            let text = core::str::from_utf8(&bytes).unwrap_or_default();
            if let Some(build) = plist_value(text, "ProductBuildVersion") {
                return Ok(build);
            }
        }
    }
    Err(Refused::Disk(String::from(
        "the installed macOS names no build on its Preboot volume",
    )))
}

/// The `<string>` after `<key>key</key>` in an XML property list.
fn plist_value(text: &str, key: &str) -> Option<String> {
    let after = text.split(&alloc::format!("<key>{key}</key>")).nth(1)?;
    let value = after.trim_start().strip_prefix("<string>")?;
    Some(String::from(value.split("</string>").next()?.trim()))
}

/// Whether `layout`'s installed macOS `from` may be updated to `to`.
fn allowed(layout: &Layout, from: &str, to: &str) -> Result<(), Refused> {
    layout.updatable().map_err(Refused::Disk)?;
    if !builds::updates(from, to) {
        return Err(Refused::Version {
            from: from.into(),
            to: to.into(),
        });
    }
    Ok(())
}

/// What an update is asked to do.
pub struct Plan<'a> {
    /// A name for this update's journal, from the boot's entropy.
    pub id: [u8; 16],
    /// How much of the device is the guest's disk; the machine state follows.
    pub disk_bytes: u64,
    /// The machine state is in the device, after the disk.
    pub state_inside: bool,
    /// The installed and the new build.
    pub from: &'a str,
    pub to: &'a str,
    /// The journal device, measured.
    pub speed: Measured,
    /// The most chunks the update is expected to change.
    pub chunks: u64,
}

/// An update under way.
pub struct Update<D, T> {
    guarded: Rc<RefCell<Guarded<D, T>>>,
    before: Layout,
    disk_bytes: u64,
}

impl<D: BlockDevice, T: BlockDevice> Update<D, T> {
    /// Check everything that can refuse the update, then start the journal.
    /// Chunks wholly in a container's free space are not saved ([`FreeSpace`]).
    pub fn begin(mut device: D, target: T, plan: &Plan) -> Result<Self, Refused> {
        if !plan.state_inside {
            return Err(Refused::StateElsewhere);
        }
        let before = layout(&mut device, plan.disk_bytes)?;
        allowed(&before, plan.from, plan.to)?;
        let seals = containers(&before);
        if seals.len() > MAX_SEALS {
            return Err(Refused::Containers(seals.len()));
        }
        undo_journal::fit(
            target.identity().bytes(),
            device.identity().bytes(),
            plan.chunks,
            plan.speed,
        )
        .map_err(Refused::Unfit)?;
        let free = FreeSpace::read(&mut device, &before, plan.disk_bytes)?;
        let guarded = Guarded::start(device, target, plan.id, &seals, |chunk| {
            free.unneeded(chunk)
        })
        .map_err(Refused::Journal)?;
        Ok(Self {
            guarded: Rc::new(RefCell::new(guarded)),
            before,
            disk_bytes: plan.disk_bytes,
        })
    }

    /// The device the guest's disk and machine state are made of.
    pub fn device(&self) -> Device<D, T> {
        Device {
            identity: self.guarded.borrow().identity().clone(),
            guarded: self.guarded.clone(),
        }
    }

    /// The journal's device was unplugged: no write reaches the disk until
    /// [`Self::reconnect`].
    pub fn unplugged(&self) {
        self.guarded.borrow_mut().unplugged();
    }

    pub fn reconnect(&self, target: T) -> Result<(), Refused> {
        self.guarded
            .borrow_mut()
            .reconnect(target)
            .map_err(Refused::Journal)
    }

    /// The updater reported success and the guest is stopped: let the next
    /// start be the new system's trial when nothing is lost. Any refusal
    /// leaves the journal as it was, so the next start puts the old system
    /// back.
    pub fn finish(&self) -> Result<(), Refused> {
        let mut guarded = self.guarded.borrow_mut();
        let after = layout(&mut *guarded, self.disk_bytes)?;
        passed(&self.before, &after)?;
        guarded.updated().map_err(Refused::Journal)
    }
}

/// The new system's first start under the journal ([`Guarded::resume_trial`]).
pub struct Trial<D, T> {
    guarded: Rc<RefCell<Guarded<D, T>>>,
}

impl<D: BlockDevice, T: BlockDevice> Trial<D, T> {
    pub fn resume(device: D, target: T) -> Result<Self, Refused> {
        let guarded = Guarded::resume_trial(device, target).map_err(Refused::Journal)?;
        Ok(Self {
            guarded: Rc::new(RefCell::new(guarded)),
        })
    }

    pub fn device(&self) -> Device<D, T> {
        Device {
            identity: self.guarded.borrow().identity().clone(),
            guarded: self.guarded.clone(),
        }
    }

    pub fn unplugged(&self) {
        self.guarded.borrow_mut().unplugged();
    }

    /// The new system shut down or restarted by itself: keep it.
    pub fn commit(&self) -> Result<(), Refused> {
        self.guarded.borrow_mut().commit().map_err(Refused::Journal)
    }
}

/// Whether `after` still holds one whole installed macOS and everything of
/// the user's that `before` did.
fn passed(before: &Layout, after: &Layout) -> Result<(), Refused> {
    let lost = before.lost(after);
    if !lost.is_empty() {
        return Err(Refused::Lost(lost));
    }
    after.updatable().map_err(Refused::Disk)?;
    Ok(())
}

/// The guarded device, shared between the guest's devices and [`Update`].
pub struct Device<D, T> {
    identity: Identity,
    guarded: Rc<RefCell<Guarded<D, T>>>,
}

impl<D: BlockDevice, T: BlockDevice> BlockDevice for Device<D, T> {
    fn identity(&self) -> &Identity {
        &self.identity
    }
    fn read(&mut self, lba: u64, buffer: &mut [u8]) -> Result<(), BlockError> {
        self.guarded.borrow_mut().read(lba, buffer)
    }
    fn write(&mut self, lba: u64, data: &[u8]) -> Result<(), BlockError> {
        self.guarded.borrow_mut().write(lba, data)
    }
    fn write_fua(&mut self, lba: u64, data: &[u8]) -> Result<(), BlockError> {
        self.guarded.borrow_mut().write_fua(lba, data)
    }
    fn flush_cache(&mut self) -> Result<(), BlockError> {
        self.guarded.borrow_mut().flush_cache()
    }
    fn discard(&mut self, lba: u64, blocks: u64) -> Result<(), BlockError> {
        self.guarded.borrow_mut().discard(lba, blocks)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use stela_drivers::block::RamDisk;
    use stela_formats::{
        apfs::{
            kept::{ContainerId, VolumeId},
            volume::{APFS_VOL_ROLE_DATA, APFS_VOL_ROLE_SYSTEM},
        },
        payload::gpt::Partition,
    };

    const GROUP: [u8; 16] = [7; 16];

    fn partition(type_guid: &str, id: u8, first_lba: u64) -> Partition {
        Partition {
            type_guid: Guid::parse(type_guid).unwrap(),
            unique_guid: Guid([id; 16]),
            first_lba,
            last_lba: first_lba + 99,
            attributes: 0,
            name: String::new(),
        }
    }

    fn installed() -> Layout {
        let volume = |name: &str, role, id| VolumeId {
            name: name.into(),
            role,
            uuid: [id; 16],
            group: GROUP,
        };
        Layout {
            disk: Guid([1; 16]),
            sector: 4096,
            partitions: vec![
                partition(apfs::ISC_PARTITION_TYPE, 1, 6),
                partition(apfs::PARTITION_TYPE, 2, 200),
                partition(apfs::RECOVERY_PARTITION_TYPE, 3, 400),
                partition("0FC63DAF-8483-4772-8E79-3D69D8477DE4", 4, 600),
            ],
            containers: vec![ContainerId {
                uuid: [9; 16],
                bytes: 1 << 30,
                volumes: vec![
                    volume("Macintosh HD", APFS_VOL_ROLE_SYSTEM, 1),
                    volume("Data", APFS_VOL_ROLE_DATA, 2),
                ],
            }],
        }
    }

    #[test]
    fn every_container_of_the_mac_is_sealed_and_nothing_else() {
        assert_eq!(containers(&installed()), [6 * 4096, 200 * 4096, 400 * 4096]);
    }

    #[test]
    fn only_a_newer_build_of_the_one_installed_macos_is_taken() {
        let layout = installed();
        assert_eq!(allowed(&layout, "26B123", "26C62"), Ok(()));
        assert!(matches!(
            allowed(&layout, "26C62", "26B123"),
            Err(Refused::Version { .. })
        ));
        let mut empty = layout;
        empty.containers[0].volumes.clear();
        assert!(matches!(
            allowed(&empty, "26B123", "26C62"),
            Err(Refused::Disk(_))
        ));
    }

    #[test]
    fn a_trial_needs_the_data_volume_and_a_system() {
        let before = installed();
        let mut after = before.clone();
        after.containers[0].volumes[0].uuid = [42; 16];
        assert_eq!(passed(&before, &after), Ok(()));
        let mut no_system = before.clone();
        no_system.containers[0].volumes.remove(0);
        assert!(matches!(passed(&before, &no_system), Err(Refused::Disk(_))));
        let mut no_data = before.clone();
        no_data.containers[0].volumes.remove(1);
        assert!(matches!(passed(&before, &no_data), Err(Refused::Lost(_))));
    }

    #[test]
    fn a_disk_that_is_refused_is_not_written_and_gets_no_journal() {
        for state_inside in [false, true] {
            let disk = Rc::new(RefCell::new(RamDisk::new("test", 4096, 512)));
            let stick = Rc::new(RefCell::new(RamDisk::new("test", 65536, 512)));
            let plan = Plan {
                id: [3; 16],
                disk_bytes: 4000 * 512,
                state_inside,
                from: "26B123",
                to: "26C62",
                speed: Measured {
                    bytes_per_second: u64::MAX,
                    longest_flush_ms: 0,
                },
                chunks: 1,
            };
            let refused = Update::begin(Lent::of(&disk), Lent::of(&stick), &plan)
                .err()
                .unwrap();
            assert_eq!(refused == Refused::StateElsewhere, !state_inside);
            assert!(disk.borrow().bytes.iter().all(|&byte| byte == 0));
            assert!(stick.borrow().bytes.iter().all(|&byte| byte == 0));
        }
    }

    #[test]
    fn a_view_reads_any_bytes_of_the_disk_and_none_of_the_state_after_it() {
        let mut disk = RamDisk::new("test", 1024, 512);
        for (index, byte) in disk.bytes.iter_mut().enumerate() {
            *byte = (index / 7) as u8;
        }
        let want = disk.bytes.clone();
        let bytes = 1000 * 512;
        let mut view = View {
            device: &mut disk,
            bytes,
        };
        for (at, length) in [(0, 1), (511, 2), (1000, 200_000), (bytes as usize - 5, 5)] {
            let mut read = vec![0; length];
            view.read_at(at as u64, &mut read).unwrap();
            assert!(read == want[at..at + length], "{at}");
        }
        assert!(view.read_at(bytes - 1, &mut [0; 2]).is_err());
    }

    #[test]
    fn the_installed_build_is_read_from_the_system_version_property_list() {
        let text = "<plist><dict><key>ProductBuildVersion</key>\n\t<string>26B123</string>\
                    <key>ProductVersion</key><string>27.2</string></dict></plist>";
        assert_eq!(
            plist_value(text, "ProductBuildVersion").as_deref(),
            Some("26B123")
        );
        assert_eq!(plist_value(text, "ProductVersion").as_deref(), Some("27.2"));
        assert_eq!(plist_value(text, "Missing"), None);
    }

    /// A disk the test still sees after it was given away.
    struct Lent {
        identity: Identity,
        disk: Rc<RefCell<RamDisk>>,
    }

    impl Lent {
        fn of(disk: &Rc<RefCell<RamDisk>>) -> Self {
            Self {
                identity: disk.borrow().identity().clone(),
                disk: disk.clone(),
            }
        }
    }

    impl BlockDevice for Lent {
        fn identity(&self) -> &Identity {
            &self.identity
        }
        fn read(&mut self, lba: u64, buffer: &mut [u8]) -> Result<(), BlockError> {
            self.disk.borrow_mut().read(lba, buffer)
        }
        fn write(&mut self, lba: u64, data: &[u8]) -> Result<(), BlockError> {
            self.disk.borrow_mut().write(lba, data)
        }
    }
}
