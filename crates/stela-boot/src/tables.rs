//! x86 page tables, five-level under LA57 and four-level otherwise
//! (`layout::top_level`), built from any frame source. The loader uses
//! firmware pages reached by identity; the engine uses its own pool reached
//! through the physmap.
use crate::Result;
use crate::layout;
use stela_contracts::refuse;

pub const PAGE: u64 = 4096;
pub const LARGE: u64 = 2 * 1024 * 1024;
pub const PRESENT: u64 = 1;
pub const WRITABLE: u64 = 1 << 1;
/// A user page, which SMAP keeps supervisor data accesses out of while
/// RFLAGS.AC is clear. Every level must set it for a page to be one, so
/// intermediate entries always do and a leaf alone decides.
pub const USER: u64 = 1 << 2;
const HUGE: u64 = 1 << 7;
/// Kept across CR3 writes while CR4.PGE is set: only for mappings every
/// root shares and nothing changes.
pub const GLOBAL: u64 = 1 << 8;
pub const NX: u64 = 1 << 63;
/// PWT and PCD: uncached, for device registers.
pub const UNCACHED: u64 = 1 << 3 | 1 << 4;
/// PWT alone: PAT entry 1, which `paging::take_over` makes write-combining,
/// for the framebuffer.
pub const WRITE_COMBINING: u64 = 1 << 3;
pub const ADDRESS: u64 = 0x000f_ffff_ffff_f000;
const ENTRIES: u64 = 512;

/// Zeroed 4 KiB table pages and a way to reach them.
pub trait Frames {
    /// The physical address of a fresh, zeroed page.
    fn frame(&mut self) -> Option<u64>;
    /// A pointer to the page-table entries at `physical`.
    fn table(&self, physical: u64) -> *mut u64;
}

pub fn index(address: u64, level: u32) -> usize {
    ((address >> (12 + 9 * level)) & (ENTRIES - 1)) as usize
}

/// The entry for `address` at `level` (0 = PT, 3 = PML4) under `root`,
/// creating tables on the way when `create`.
pub fn entry(
    frames: &mut dyn Frames,
    root: u64,
    address: u64,
    level: u32,
    create: bool,
) -> Result<Option<*mut u64>> {
    let mut table = root;
    for current in (level + 1..=layout::top_level()).rev() {
        let slot = frames.table(table).wrapping_add(index(address, current));
        // SAFETY: `table` is a live table page owned by this builder.
        let value = unsafe { slot.read_volatile() };
        if value & PRESENT == 0 {
            if !create {
                return Ok(None);
            }
            let next = frames.frame().ok_or(refuse!("no page-table frame left"))?;
            // SAFETY: as above; intermediate entries never carry NX.
            unsafe { slot.write_volatile(next | PRESENT | WRITABLE | USER) };
            table = next;
        } else if value & HUGE != 0 {
            return Err(refuse!("address already mapped by a large page"));
        } else {
            table = value & ADDRESS;
        }
    }
    Ok(Some(
        frames.table(table).wrapping_add(index(address, level)),
    ))
}

/// Map one 4 KiB page.
pub fn map_page(
    frames: &mut dyn Frames,
    root: u64,
    address: u64,
    physical: u64,
    rights: u64,
) -> Result<()> {
    map_page_slot(frames, root, address, physical, rights).map(|_| ())
}

/// Map one 4 KiB page and retain its slot for an adjacent prefill.
pub(crate) fn map_page_slot(
    frames: &mut dyn Frames,
    root: u64,
    address: u64,
    physical: u64,
    rights: u64,
) -> Result<*mut u64> {
    let slot = entry(frames, root, address, 0, true)?.expect("created");
    // SAFETY: a live leaf slot of this builder's tables.
    unsafe { slot.write_volatile((physical & ADDRESS) | rights) };
    Ok(slot)
}

/// Map one 2 MiB page; both addresses are 2 MiB aligned.
pub fn map_large(
    frames: &mut dyn Frames,
    root: u64,
    address: u64,
    physical: u64,
    rights: u64,
) -> Result<()> {
    let slot = entry(frames, root, address, 1, true)?.expect("created");
    // SAFETY: a live directory slot of this builder's tables.
    unsafe {
        if slot.read_volatile() & PRESENT != 0 && slot.read_volatile() & HUGE == 0 {
            return Err(refuse!(
                "2 MiB page at {address:#x} (physical {physical:#x}) over an existing table",
                address,
                physical
            ));
        }
        slot.write_volatile((physical & ADDRESS) | rights | HUGE);
    }
    Ok(())
}

/// Whether the 2 MiB slot of `address` holds a table of 4 KiB pages
/// already.
fn holds_table(frames: &mut dyn Frames, root: u64, address: u64) -> Result<bool> {
    let Some(slot) = entry(frames, root, address, 1, false)? else {
        return Ok(false);
    };
    // SAFETY: a live directory slot of this builder's tables.
    let value = unsafe { slot.read_volatile() };
    Ok(value & PRESENT != 0 && value & HUGE == 0)
}

/// The leaf `rights` for `physical` take over a leaf `existing` mapped
/// before: an empty one, or one of the same page, whose uncached type a
/// write-back mapping keeps (a write-combining one, the framebuffer's,
/// replaces it). `None` when it maps another page.
pub(crate) fn over_leaf(existing: u64, physical: u64, rights: u64) -> Option<u64> {
    if existing & PRESENT == 0 {
        return Some(rights);
    }
    if existing & ADDRESS != physical & ADDRESS {
        return None;
    }
    Some(match rights & UNCACHED {
        0 => rights | (existing & UNCACHED),
        _ => rights,
    })
}

/// The 2 MiB run at `address` as 512 pages, where its slot holds a table:
/// the firmware's runtime regions are mapped page by page, and one that
/// covers a whole PCI window (an Acer Swift 3 SP314-54N's 1.9 GB, stambha
/// issue #150) holds the framebuffer that is mapped after it. A page
/// mapped already keeps its place ([`over_leaf`]); one of another page
/// is refused.
fn map_large_as_pages(
    frames: &mut dyn Frames,
    root: u64,
    address: u64,
    physical: u64,
    rights: u64,
) -> Result<()> {
    for offset in (0..LARGE).step_by(PAGE as usize) {
        let (va, pa) = (address + offset, physical + offset);
        let slot = entry(frames, root, va, 0, true)?.expect("created");
        // SAFETY: a live leaf slot of this builder's tables.
        let existing = unsafe { slot.read_volatile() };
        let Some(leaf) = over_leaf(existing, pa, rights) else {
            let mapped = existing & ADDRESS;
            return Err(refuse!(
                "4 KiB page at {va:#x} (physical {pa:#x}) over one of physical {mapped:#x}",
                va,
                pa,
                mapped
            ));
        };
        // SAFETY: as above.
        unsafe { slot.write_volatile((pa & ADDRESS) | leaf) };
    }
    let count = SPLIT.fetch_add(1, core::sync::atomic::Ordering::Relaxed) + 1;
    if count <= SPLIT_SHOWN {
        crate::output::arguments(format_args!(
            "PAGE TABLES the 2 MiB run at {address:#x} (physical {physical:#x}) lies where 4 KiB \
             pages are mapped already: mapped as 512 pages, those already there kept \
             ({count} so far)\n"
        ));
    }
    Ok(())
}

/// 2 MiB runs [`map_range`] mapped as pages ([`map_large_as_pages`]), for
/// the report of the first [`SPLIT_SHOWN`].
static SPLIT: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);
const SPLIT_SHOWN: u64 = 8;

/// Map `[physical, physical + bytes)` at `address`, using 2 MiB pages
/// wherever both sides are aligned and no table of 4 KiB pages is there
/// already, which takes the run's pages instead.
pub fn map_range(
    frames: &mut dyn Frames,
    root: u64,
    address: u64,
    physical: u64,
    bytes: u64,
    rights: u64,
) -> Result<()> {
    let mut offset = 0;
    while offset < bytes {
        let (va, pa) = (address + offset, physical + offset);
        if va.is_multiple_of(LARGE) && pa.is_multiple_of(LARGE) && bytes - offset >= LARGE {
            if holds_table(frames, root, va)? {
                map_large_as_pages(frames, root, va, pa, rights)?;
            } else {
                map_large(frames, root, va, pa, rights)?;
            }
            offset += LARGE;
        } else {
            map_page(frames, root, va, pa, rights)?;
            offset += PAGE;
        }
    }
    Ok(())
}

/// Unmap `first..=last`, a canonical address range in one half, reporting
/// an address in each present leaf removed. Intermediate tables stay linked
/// for reuse. The caller invalidates any cached translations of those leaves.
pub fn unmap(frames: &dyn Frames, root: u64, first: u64, last: u64, mut removed: impl FnMut(u64)) {
    clear(frames, root, layout::top_level(), first, last, &mut removed);
}

/// Report each table page under the root entry `entry`, every level down
/// to the page tables, deepest first. Leaves and large pages hold no table.
pub fn tables_under(frames: &dyn Frames, entry: u64, table: &mut impl FnMut(u64)) {
    if entry & PRESENT != 0 && entry & HUGE == 0 {
        tables_of(frames, entry & ADDRESS, layout::top_level() - 1, table);
    }
}

fn tables_of(frames: &dyn Frames, physical: u64, level: u32, table: &mut impl FnMut(u64)) {
    if level > 0 {
        let entries = frames.table(physical);
        for slot in 0..ENTRIES as usize {
            // SAFETY: `physical` is a live table page of these frames.
            let value = unsafe { entries.wrapping_add(slot).read_volatile() };
            if value & PRESENT != 0 && value & HUGE == 0 {
                tables_of(frames, value & ADDRESS, level - 1, table);
            }
        }
    }
    table(physical);
}

fn clear(
    frames: &dyn Frames,
    table: u64,
    level: u32,
    first: u64,
    last: u64,
    removed: &mut impl FnMut(u64),
) {
    let shift = 12 + 9 * level;
    // The table maps the aligned region holding the range.
    let region = first & !((1u64 << (shift + 9)) - 1);
    let entries = frames.table(table);
    for slot in index(first, level)..=index(last, level) {
        let entry = entries.wrapping_add(slot);
        // SAFETY: `table` is a live table page of these frames.
        let value = unsafe { entry.read_volatile() };
        if value & PRESENT == 0 {
            continue;
        }
        let start = region | (slot as u64) << shift;
        if level == 0 || value & HUGE != 0 {
            // SAFETY: as above.
            unsafe { entry.write_volatile(0) };
            removed(start.max(first));
        } else {
            let end = start | ((1u64 << shift) - 1);
            clear(
                frames,
                value & ADDRESS,
                level - 1,
                first.max(start),
                last.min(end),
                removed,
            );
        }
    }
}
