//! Which blocks of a container are free: the space manager's bitmaps, read
//! through the newest checkpoint's map (Apple's APFS Reference,
//! `spaceman_phys_t`, `chunk_info_block_t`, `cib_addr_block_t`).
//!
//! A block counts as free only when its bitmap bit is clear. Blocks freed in
//! a transaction stay set until the space manager's free queue releases
//! them, so a reader errs towards "in use", which is the safe side for its
//! one caller: an update's undo journal saves every chunk that is not free.
use super::{
    ApfsError, Container, Result,
    object::{self, Header},
    u32_at, u64_at,
};
use crate::payload::ReadAt;
use alloc::{vec, vec::Vec};

const OBJECT_TYPE_SPACEMAN: u32 = 0x0000_0005;
const OBJECT_TYPE_SPACEMAN_CAB: u32 = 0x0000_0006;
const OBJECT_TYPE_SPACEMAN_CIB: u32 = 0x0000_0007;
const OBJECT_TYPE_SPACEMAN_BITMAP: u32 = 0x0000_0008;
const OBJECT_TYPE_CHECKPOINT_MAP: u32 = 0x0000_000c;
/// `sm_dev[SD_MAIN]` in `spaceman_phys_t`.
const SM_DEV_MAIN: usize = 48;
/// A `checkpoint_mapping_t`.
const CPM_ENTRY: usize = 40;
/// A `chunk_info_t`.
const CHUNK_INFO: usize = 32;

/// One bit per block of the container, set where the block is in use.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Used {
    pub block_size: u32,
    pub blocks: u64,
    bits: Vec<u8>,
    /// The blocks the space manager counts as free (`sm_free_count`).
    pub free_count: u64,
}

impl Used {
    pub fn in_use(&self, block: u64) -> bool {
        block >= self.blocks || self.bits[(block / 8) as usize] & (1 << (block % 8)) != 0
    }

    /// Whether every block of the byte range `start..end` of the container
    /// is free.
    pub fn free(&self, start: u64, end: u64) -> bool {
        let size = u64::from(self.block_size);
        (start / size..end.div_ceil(size)).all(|block| !self.in_use(block))
    }

    /// The blocks whose bit is clear.
    pub fn count_free(&self) -> u64 {
        (0..self.blocks)
            .filter(|&block| !self.in_use(block))
            .count() as u64
    }
}

impl<R: ReadAt> Container<R> {
    /// The newest checkpoint's space manager: which blocks are in use.
    pub fn used_blocks(&mut self) -> Result<Used> {
        let superblock = self.device.read_block(self.superblock.paddr)?;
        let spaceman_oid = u64_at(&superblock, 152)?;
        let paddr = self.checkpoint_paddr(&superblock, spaceman_oid)?;
        let block_size = self.superblock.block_size;
        let mut spaceman = self.device.read_block(paddr.0)?;
        if paddr.1 > block_size {
            let mut whole = vec![0; paddr.1 as usize];
            self.device
                .read_bytes(paddr.0 * u64::from(block_size), &mut whole)?;
            spaceman = whole;
        }
        let header = Header::parse(&spaceman)?;
        if header.object_type() != OBJECT_TYPE_SPACEMAN || !object::checksum_valid(&spaceman) {
            return Err(ApfsError::Malformed("not the space manager"));
        }
        if u32_at(&spaceman, 32)? != block_size {
            return Err(ApfsError::Malformed("space manager block size"));
        }
        let blocks_per_chunk = u64::from(u32_at(&spaceman, 36)?);
        let blocks = u64_at(&spaceman, SM_DEV_MAIN)?;
        let cib_count = u32_at(&spaceman, SM_DEV_MAIN + 16)? as usize;
        let cab_count = u32_at(&spaceman, SM_DEV_MAIN + 20)? as usize;
        let free_count = u64_at(&spaceman, SM_DEV_MAIN + 24)?;
        let addresses = u32_at(&spaceman, SM_DEV_MAIN + 32)? as usize;
        if blocks != self.superblock.block_count || blocks_per_chunk == 0 {
            return Err(ApfsError::Malformed("space manager geometry"));
        }
        let address = |at: usize| u64_at(&spaceman, addresses + at * 8);
        // The chunk-info blocks, through address blocks when there are any.
        let mut cibs = Vec::new();
        if cab_count == 0 {
            for index in 0..cib_count {
                cibs.push(address(index)?);
            }
        } else {
            for index in 0..cab_count {
                let cab = self.object(address(index)?, OBJECT_TYPE_SPACEMAN_CAB)?;
                let count = u32_at(&cab, 36)? as usize;
                for at in 0..count {
                    cibs.push(u64_at(&cab, 40 + at * 8)?);
                }
            }
        }
        if cibs.len() != cib_count {
            return Err(ApfsError::Malformed("space manager chunk-info count"));
        }
        let mut bits = vec![0u8; blocks.div_ceil(8) as usize];
        let mut chunks = 0;
        for cib in cibs {
            let cib = self.object(cib, OBJECT_TYPE_SPACEMAN_CIB)?;
            let count = u32_at(&cib, 36)? as usize;
            for at in 0..count {
                let info = 40 + at * CHUNK_INFO;
                let first = u64_at(&cib, info + 8)?;
                let length = u64::from(u32_at(&cib, info + 16)?);
                let free = u64::from(u32_at(&cib, info + 20)?);
                let bitmap = u64_at(&cib, info + 24)?;
                if first.checked_add(length).is_none_or(|end| end > blocks)
                    || length > blocks_per_chunk
                    || free > length
                {
                    return Err(ApfsError::Malformed("space manager chunk"));
                }
                let set =
                    |bits: &mut Vec<u8>, block: u64| bits[(block / 8) as usize] |= 1 << (block % 8);
                match (bitmap, free) {
                    // No bitmap: the whole chunk is free.
                    (0, free) if free == length => {}
                    (0, _) => return Err(ApfsError::Malformed("space manager chunk bitmap")),
                    (bitmap, _) => {
                        let map = self.device.read_block(bitmap)?;
                        for block in 0..length {
                            if map[(block / 8) as usize] & (1 << (block % 8)) != 0 {
                                set(&mut bits, first + block);
                            }
                        }
                    }
                }
                chunks += 1;
            }
        }
        if chunks == 0 {
            return Err(ApfsError::Malformed("space manager has no chunks"));
        }
        let _ = OBJECT_TYPE_SPACEMAN_BITMAP;
        Ok(Used {
            block_size,
            blocks,
            bits,
            free_count,
        })
    }

    /// A physical object of `kind`, checked.
    fn object(&mut self, paddr: u64, kind: u32) -> Result<Vec<u8>> {
        let block = self.device.read_block(paddr)?;
        if Header::parse(&block)?.object_type() != kind || !object::checksum_valid(&block) {
            return Err(ApfsError::Malformed("space manager object"));
        }
        Ok(block)
    }

    /// Where the newest checkpoint keeps the ephemeral object `oid`, and its
    /// size: its checkpoint map in the descriptor ring.
    fn checkpoint_paddr(&mut self, superblock: &[u8], oid: u64) -> Result<(u64, u32)> {
        let descriptor_blocks = u64::from(u32_at(superblock, 104)? & 0x7fff_ffff);
        let descriptor_base = u64_at(superblock, 112)?;
        let index = u64::from(u32_at(superblock, 136)?);
        let length = u64::from(u32_at(superblock, 140)?);
        if descriptor_blocks == 0 || length > descriptor_blocks {
            return Err(ApfsError::Malformed("checkpoint descriptor area"));
        }
        for step in 0..length {
            let paddr = descriptor_base + (index + step) % descriptor_blocks;
            let block = self.device.read_block(paddr)?;
            let header = Header::parse(&block)?;
            if header.object_type() != OBJECT_TYPE_CHECKPOINT_MAP
                || header.xid != self.superblock.xid
                || !object::checksum_valid(&block)
            {
                continue;
            }
            let count = u32_at(&block, 36)? as usize;
            for at in 0..count {
                let entry = 40 + at * CPM_ENTRY;
                if u64_at(&block, entry + 24)? == oid {
                    return Ok((u64_at(&block, entry + 32)?, u32_at(&block, entry + 8)?));
                }
            }
        }
        Err(ApfsError::NotFound(
            "the space manager in the checkpoint map".into(),
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::super::tests::fixture;
    use super::*;

    #[test]
    fn the_bitmaps_agree_with_the_space_managers_own_free_count() {
        let mut container = Container::open(fixture(), 0).unwrap();
        let used = container.used_blocks().unwrap();
        assert_eq!(used.blocks, container.superblock.block_count);
        assert_eq!(used.count_free(), used.free_count);
        assert!(used.free_count > 0 && used.free_count < used.blocks);
        // Block zero and the newest superblock are in use.
        assert!(used.in_use(0));
        assert!(used.in_use(container.superblock.paddr));
        assert!(!used.free(0, u64::from(used.block_size)));
        // Past the end counts as in use.
        assert!(used.in_use(used.blocks));
    }
}
