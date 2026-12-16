//! The undo journal's files on the stick's data partition, which a macOS
//! update in place keeps the old system's blocks in until the new one has
//! started (`stela_runtime::pc::undo_journal`). `stela.efi` writes only
//! their existing clusters, so setup makes them whole, and never over an
//! earlier update's: one that is not finished holds the way back.
use anyhow::{Context, Result};
use std::{fs, path::Path};

/// `stela.efi`'s `update::DIRECTORY`.
pub(super) const DIRECTORY: &str = "stambha/update";
/// Each file stays under FAT32's 4 GiB.
const FILE_BYTES: u64 = (4 << 30) - (1 << 20);
/// What setup asks for, and the least it makes do with.
pub(super) const WANTED_BYTES: u64 = 8 << 30;
pub(super) const LEAST_BYTES: u64 = 4 << 30;

fn file(volume: &Path, index: usize) -> std::path::PathBuf {
    volume.join(DIRECTORY).join(format!("journal-{index}.bin"))
}

/// Whether the stick holds journal files.
pub(super) fn present(volume: &Path) -> bool {
    file(volume, 0).is_file()
}

/// The bytes the journal files hold.
pub(super) fn bytes(volume: &Path) -> u64 {
    (0..16)
        .map(|index| file(volume, index))
        .take_while(|path| path.is_file())
        .filter_map(|path| fs::metadata(path).ok())
        .map(|metadata| metadata.len())
        .sum()
}

/// Make `bytes` of journal files, unless there are some already.
pub(super) fn make(volume: &Path, bytes: u64) -> Result<bool> {
    if present(volume) {
        return Ok(false);
    }
    let directory = volume.join(DIRECTORY);
    fs::create_dir_all(&directory)
        .with_context(|| format!("cannot create {}", directory.display()))?;
    let mut left = bytes;
    let mut index = 0;
    while left > 0 {
        let size = left.min(FILE_BYTES);
        let path = file(volume, index);
        let written = fs::File::create(&path).and_then(|file| {
            // FAT32 allocates the clusters for the length set.
            file.set_len(size)?;
            file.sync_all()
        });
        if let Err(error) = written {
            for made in 0..=index {
                let _ = fs::remove_file(file(volume, made));
            }
            return Err(error).with_context(|| format!("cannot make {}", path.display()));
        }
        left -= size;
        index += 1;
    }
    Ok(true)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn files_stay_under_four_gib_and_an_earlier_journal_is_kept() {
        let volume = tempfile::tempdir().unwrap();
        assert!(!present(volume.path()));
        assert!(make(volume.path(), (5 << 30) + 4096).unwrap());
        assert!(present(volume.path()));
        assert_eq!(bytes(volume.path()), (5 << 30) + 4096);
        let first = fs::metadata(file(volume.path(), 0)).unwrap().len();
        assert!(first < 4 << 30);
        // An earlier update's files are never made again.
        fs::write(file(volume.path(), 0), b"unfinished").unwrap();
        assert!(!make(volume.path(), LEAST_BYTES).unwrap());
        assert_eq!(fs::read(file(volume.path(), 0)).unwrap(), b"unfinished");
    }
}
