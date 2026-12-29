//! A mode for a built-in panel whose driver read its EDID and lists no mode
//! of it. Linux names such a panel connected with an empty list when the
//! driver refuses every timing of the EDID: nouveau has no DSC, so a laptop
//! panel whose one timing is 2560x1600 at 240 Hz has none where its link
//! carries less than that uncompressed (`nv50_dp_mode_valid`), which is what
//! issue #149's log points to, and no eDP connector gets the 640x480 Linux
//! adds to a DisplayPort one (`drm_helper_probe_single_connector_modes`). The
//! panel then stayed black.
//! An EDID the driver could not read is another case: Linux then lists the
//! VESA modes, or nouveau says the panel is not connected.
use super::listing::{DISPLAYID_DETAILED, DISPLAYID_EXTENSION, displayid_blocks};
use super::{ModeInfo, PREFERRED, USER_DEFINED, refresh};

/// The refresh the panel's own timing is slowed to, in hertz.
const SLOWED: u32 = 60;
/// `DRM_MODE_FLAG_PHSYNC`, `_NHSYNC`, `_PVSYNC` and `_NVSYNC`.
const POSITIVE_H: u32 = 1 << 0;
const NEGATIVE_H: u32 = 1 << 1;
const POSITIVE_V: u32 = 1 << 2;
const NEGATIVE_V: u32 = 1 << 3;

/// The preferred detailed timing of `edid` with its pixel clock lowered to
/// [`SLOWED`] and its blanking kept. `None` when that timing is no faster:
/// something other than its clock then keeps the driver from listing it.
pub(super) fn mode(edid: &[u8]) -> Option<ModeInfo> {
    let own = preferred(edid)?;
    if refresh(&own) <= (SLOWED + 1) * 1000 {
        return None;
    }
    let total = u32::from(own.timing_h[2]) * u32::from(own.timing_v[2]);
    Some(ModeInfo {
        clock: (u64::from(total) * u64::from(SLOWED)).div_ceil(1000) as u32,
        vrefresh: SLOWED,
        kind: PREFERRED | USER_DEFINED,
        ..own
    })
}

/// The first detailed timing of the base block, else the one its DisplayID
/// extensions prefer, else their first.
fn preferred(edid: &[u8]) -> Option<ModeInfo> {
    let blocks = edid.as_chunks::<128>().0;
    let (base, extensions) = blocks.split_first()?;
    if let Some(own) = detailed(&base[54..72]) {
        return Some(own);
    }
    let (mut marked, mut first) = (None, None);
    for extension in extensions {
        if extension[0] != DISPLAYID_EXTENSION {
            continue;
        }
        displayid_blocks(extension, |tag, _, bytes| {
            // `add_displayid_detailed_1_modes`: whole descriptors only.
            if !DISPLAYID_DETAILED.contains(&tag) || bytes.len() % 20 != 0 {
                return;
            }
            for descriptor in bytes.as_chunks::<20>().0 {
                let timing = displayid(descriptor, tag == DISPLAYID_DETAILED[1]);
                first = first.or(timing);
                if descriptor[3] & 0x80 != 0 {
                    marked = marked.or(timing);
                }
            }
        });
    }
    marked.or(first)
}

/// One axis of a timing: its active pixels, its blanking, and the sync
/// pulse's offset into that blanking and width.
type Axis = [u32; 4];

/// The mode of a timing of `clock` kilohertz. `None` for one Linux refuses
/// on any output (`drm_mode_validate_basic`): no clock, no active pixels, or
/// a sync pulse with no width or past the blanking.
fn timing(clock: u32, h: Axis, v: Axis, flags: u32) -> Option<ModeInfo> {
    let axis = |[active, blank, offset, width]: Axis| {
        let (start, total) = (active + offset, active + blank);
        (active != 0 && width != 0 && start + width <= total).then_some(())?;
        let field = |value: u32| u16::try_from(value).ok();
        Some((
            field(active)?,
            [field(start)?, field(start + width)?, field(total)?, 0],
        ))
    };
    let ((hdisplay, timing_h), (vdisplay, timing_v)) = (axis(h)?, axis(v)?);
    (clock != 0).then_some(ModeInfo {
        clock,
        hdisplay,
        timing_h,
        vdisplay,
        timing_v,
        flags,
        ..ModeInfo::default()
    })
}

/// DRM's sync flags for a horizontal and a vertical pulse that are positive.
fn polarity(h: bool, v: bool) -> u32 {
    (if h { POSITIVE_H } else { NEGATIVE_H }) | (if v { POSITIVE_V } else { NEGATIVE_V })
}

/// An 18-byte EDID detailed timing descriptor, as Linux's
/// `drm_mode_detailed` reads it; none for a display descriptor, an
/// interlaced or a stereo timing.
fn detailed(d: &[u8]) -> Option<ModeInfo> {
    let part = |low: u8, high: u8, shift: u32| u32::from(low) | u32::from(high) << shift;
    let misc = d[17];
    if misc & 0xa0 != 0 {
        return None;
    }
    // Separate digital syncs name each polarity; others are negative.
    let digital = misc & 0x18 == 0x18;
    timing(
        u32::from(u16::from_le_bytes([d[0], d[1]])) * 10,
        [
            part(d[2], d[4] >> 4, 8),
            part(d[3], d[4] & 0xf, 8),
            part(d[8], d[11] >> 6, 8),
            part(d[9], d[11] >> 4 & 3, 8),
        ],
        [
            part(d[5], d[7] >> 4, 8),
            part(d[6], d[7] & 0xf, 8),
            part(d[10] >> 4, d[11] >> 2 & 3, 4),
            part(d[10] & 0xf, d[11] & 3, 4),
        ],
        polarity(digital && misc & 2 != 0, digital && misc & 4 != 0),
    )
}

/// A DisplayID type I or type VII detailed timing descriptor, as Linux's
/// `drm_mode_displayid_detailed` reads it: each field one less than its
/// value, a sync offset's top bit its polarity, and the clock in 10 kHz for
/// type I and in kHz for type VII.
fn displayid(d: &[u8; 20], type_7: bool) -> Option<ModeInfo> {
    let field = |at: usize| u32::from(u16::from_le_bytes([d[at], d[at + 1]]));
    let offset = |at: usize| (field(at) & 0x7fff) + 1;
    let positive = |at: usize| field(at) & 0x8000 != 0;
    let clock = u32::from_le_bytes([d[0], d[1], d[2], 0]) + 1;
    timing(
        clock * if type_7 { 1 } else { 10 },
        [field(4) + 1, field(6) + 1, offset(8), field(10) + 1],
        [field(12) + 1, field(14) + 1, offset(16), field(18) + 1],
        polarity(positive(8), positive(16)),
    )
}
