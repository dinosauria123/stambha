//! What an update in place must leave alone: the disk's partitions and the
//! volumes that hold the user's files.
//!
//! [`Layout::read`] records them, reading only. [`Layout::updatable`] says
//! whether the disk holds the one installed system an update may replace, and
//! [`Layout::lost`] names everything of an earlier layout that a later one no
//! longer has. It compares identities, places and sizes, not file contents:
//! an empty answer says the volumes are still there, not that each file is.
use super::{
    ApfsError, Container, ReadAt, Result, container_partitions, gpt, partition_table,
    volume::{APFS_VOL_ROLE_DATA, APFS_VOL_ROLE_SYSTEM, APFS_VOL_ROLE_USER},
};
use alloc::{format, string::String, vec::Vec};

/// A volume, by what identifies it across an update.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct VolumeId {
    pub name: String,
    pub role: u16,
    pub uuid: [u8; 16],
    pub group: [u8; 16],
}

impl VolumeId {
    /// Whether it holds files an update may not remove: a Data or user home
    /// volume, or one with no role, which the user added.
    fn holds_user_files(&self) -> bool {
        [APFS_VOL_ROLE_DATA, APFS_VOL_ROLE_USER, 0].contains(&self.role)
    }
}

/// An APFS container and its volumes.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ContainerId {
    pub uuid: [u8; 16],
    pub bytes: u64,
    pub volumes: Vec<VolumeId>,
}

/// A disk's partitions and the volumes of its APFS partitions.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Layout {
    pub disk: gpt::Guid,
    /// The block size its partition table counts in.
    pub sector: u64,
    pub partitions: Vec<gpt::Partition>,
    pub containers: Vec<ContainerId>,
}

impl Layout {
    /// Read `source`, a whole disk with a GUID partition table. A container
    /// that does not open fails the read: a disk that is not understood is
    /// not one to update.
    pub fn read<R: ReadAt>(source: &mut R) -> Result<Self> {
        let (sector, table) = partition_table(source)?
            .ok_or_else(|| ApfsError::NotFound("a GUID partition table".into()))?;
        let mut containers = Vec::new();
        for (offset, _) in container_partitions(source)? {
            let mut container = Container::open(&mut *source, offset)?;
            let volumes = container
                .volumes()?
                .into_iter()
                .map(|volume| VolumeId {
                    name: volume.name,
                    role: volume.role,
                    uuid: volume.uuid,
                    group: volume.volume_group,
                })
                .collect();
            let superblock = &container.superblock;
            containers.push(ContainerId {
                uuid: superblock.uuid,
                bytes: superblock
                    .block_count
                    .saturating_mul(u64::from(superblock.block_size)),
                volumes,
            });
        }
        Ok(Self {
            disk: table.disk_guid,
            sector,
            partitions: table.partitions,
            containers,
        })
    }

    /// The volume group of the one installed system, or why an update may
    /// not run: no system, several (which one is meant is a guess), or a
    /// system without exactly one Data volume of its group.
    pub fn updatable(&self) -> core::result::Result<[u8; 16], String> {
        let volumes = || self.containers.iter().flat_map(|c| &c.volumes);
        let mut systems = volumes().filter(|v| v.role == APFS_VOL_ROLE_SYSTEM);
        let Some(system) = systems.next() else {
            return Err("the disk holds no installed macOS".into());
        };
        if systems.next().is_some() {
            return Err("the disk holds more than one installed macOS".into());
        }
        if system.group == [0; 16] {
            return Err("the installed macOS belongs to no volume group".into());
        }
        let data = volumes()
            .filter(|v| v.role == APFS_VOL_ROLE_DATA && v.group == system.group)
            .count();
        match data {
            1 => Ok(system.group),
            0 => Err("the installed macOS has no Data volume".into()),
            _ => Err("the installed macOS has several Data volumes".into()),
        }
    }

    /// What of `self` the later layout `after` no longer has as it was; empty
    /// when the partitions are where they were and no container shrank or
    /// lost a volume with the user's files. Other volumes may be replaced.
    pub fn lost(&self, after: &Self) -> Vec<String> {
        let mut lost = Vec::new();
        if self.disk != after.disk {
            lost.push("the disk has another partition table".into());
        }
        for (index, old) in self.partitions.iter().enumerate() {
            let same = after.partitions.iter().any(|new| {
                (new.unique_guid, new.type_guid, new.first_lba, new.last_lba)
                    == (old.unique_guid, old.type_guid, old.first_lba, old.last_lba)
            });
            if !same {
                lost.push(format!(
                    "partition {} ({}) was moved, resized or removed",
                    index + 1,
                    old.name
                ));
            }
        }
        for old in &self.containers {
            let Some(new) = after.containers.iter().find(|c| c.uuid == old.uuid) else {
                lost.push("an APFS container was removed or made anew".into());
                continue;
            };
            if new.bytes < old.bytes {
                lost.push("an APFS container was shrunk".into());
            }
            for volume in old.volumes.iter().filter(|v| v.holds_user_files()) {
                let same = new
                    .volumes
                    .iter()
                    .any(|v| (v.uuid, v.role, v.group) == (volume.uuid, volume.role, volume.group));
                if !same {
                    lost.push(format!("the volume \"{}\" was replaced", volume.name));
                }
            }
        }
        lost
    }
}

#[cfg(test)]
mod tests {
    use super::super::tests::{fixture, on_gpt};
    use super::*;

    const GROUP: [u8; 16] = [7; 16];

    fn volume(name: &str, role: u16, id: u8, group: [u8; 16]) -> VolumeId {
        VolumeId {
            name: name.into(),
            role,
            uuid: [id; 16],
            group,
        }
    }

    fn installed() -> Layout {
        let mut layout = Layout::read(&mut on_gpt(&fixture().0, gpt::Guid([3; 16]))).unwrap();
        layout.containers[0].volumes = vec![
            volume("Macintosh HD", APFS_VOL_ROLE_SYSTEM, 1, GROUP),
            volume("Data", APFS_VOL_ROLE_DATA, 2, GROUP),
            volume("Photos", 0, 3, [0; 16]),
        ];
        layout
    }

    #[test]
    fn a_disk_is_read_with_its_partitions_containers_and_volumes() {
        let layout = Layout::read(&mut on_gpt(&fixture().0, gpt::Guid([3; 16]))).unwrap();
        assert_eq!(layout.partitions.len(), 1);
        assert_eq!(layout.partitions[0].unique_guid, gpt::Guid([3; 16]));
        assert_eq!(layout.containers.len(), 1);
        assert!(layout.containers[0].bytes > 0);
        assert_eq!(layout.containers[0].volumes[0].name, "Stela");
        // Its only volume is a Preboot one: nothing here to update.
        assert!(layout.updatable().unwrap_err().contains("no installed"));
        assert!(layout.lost(&layout).is_empty());
    }

    #[test]
    fn a_disk_whose_container_does_not_open_is_not_read() {
        let mut disk = on_gpt(&fixture().0, gpt::Guid([3; 16]));
        disk.0[2048 * 512..2048 * 512 + 4096].fill(0);
        assert!(Layout::read(&mut disk).is_err());
    }

    #[test]
    fn only_one_system_with_its_one_data_volume_is_updatable() {
        assert_eq!(installed().updatable(), Ok(GROUP));
        let change = |edit: fn(&mut Vec<VolumeId>)| {
            let mut layout = installed();
            edit(&mut layout.containers[0].volumes);
            layout.updatable().unwrap_err()
        };
        assert!(change(|v| drop(v.remove(1))).contains("no Data volume"));
        assert!(change(|v| v[1].group = [9; 16]).contains("no Data volume"));
        assert!(change(|v| v[0].group = [0; 16]).contains("no volume group"));
        assert!(change(|v| v.push(v[0].clone())).contains("more than one"));
        assert!(change(|v| v.push(v[1].clone())).contains("several Data"));
    }

    #[test]
    fn an_update_may_replace_the_system_volume_and_nothing_of_the_users() {
        let before = installed();
        let mut after = before.clone();
        after.containers[0].volumes[0].uuid = [42; 16];
        assert!(before.lost(&after).is_empty());
        for index in [1, 2] {
            let mut after = before.clone();
            after.containers[0].volumes[index].uuid = [42; 16];
            assert_eq!(before.lost(&after).len(), 1);
            after.containers[0].volumes.remove(index);
            assert_eq!(before.lost(&after).len(), 1);
        }
    }

    #[test]
    fn a_moved_partition_and_a_shrunk_or_new_container_are_losses() {
        let before = installed();
        let lost = |edit: fn(&mut Layout)| {
            let mut after = before.clone();
            edit(&mut after);
            before.lost(&after)
        };
        assert_eq!(lost(|l| l.partitions[0].last_lba -= 1).len(), 1);
        assert_eq!(lost(|l| l.partitions[0].first_lba += 8).len(), 1);
        assert_eq!(lost(|l| drop(l.partitions.remove(0))).len(), 1);
        assert_eq!(lost(|l| l.disk = gpt::Guid([8; 16])).len(), 1);
        assert_eq!(lost(|l| l.containers[0].bytes -= 4096).len(), 1);
        assert_eq!(lost(|l| l.containers[0].uuid = [8; 16]).len(), 1);
        // A container that grew lost nothing.
        assert!(lost(|l| l.containers[0].bytes += 4096).is_empty());
    }
}
