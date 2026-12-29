//! The size macOS's display is taken in on a PC with little RAM whose
//! integrated GPU draws.
//!
//! On 8 GB PCs with only built-in graphics, Setup stayed black and
//! WindowServer died with the GPU out of memory: florentinity_'s UHD
//! Graphics refused "color0=[Rgba16Float 3840x2160 ...]" on a 1920x1080
//! panel. macOS already draws such a panel at 1x (each DCP swap surface is
//! the panel's own size), so a 1x mode alone saves nothing: that texture is
//! Liquid Glass's blur target, which macOS makes at twice the screen's size
//! in each direction. Every full-screen buffer, that one among them, shrinks
//! only with the screen macOS is told of. On such a PC the display is taken
//! in a smaller size of its shape ([`choose`]), one its scaler fills or one
//! it lists, unless `--display-size` names a size or `native`.
use alloc::{format, string::String, vec::Vec};
use core::cmp::Reverse;

use crate::host_memory::{LOW_MEMORY_FREE, low_memory};

/// The fewest pixels across and down a lowered size keeps: 1024x768, the
/// smallest screen macOS lays its windows out for. Lowered sizes are 768
/// tall but for narrow shapes; Setup has not been tried at that height.
pub const LEAST: (u32, u32) = (1024, 768);
/// The most pixels a lowered size has where one can be had: 1440x900's, a
/// 13-inch MacBook Air's screen. A panel within it keeps its own size; its
/// 2x blur target is about 40 MB, where the 3840x2160 one that failed was
/// 66 MB.
pub const MOST_PIXELS: u64 = 1440 * 900;
/// A lowered size is taken only where it has at most this percentage of
/// the panel's pixels: past it, the scaled picture is softer for little
/// memory back.
pub const MOST_PERCENT: u64 = 75;
/// The installed RAM from which a PC is not an 8 GB one. A PC may have less
/// than [`LOW_MEMORY_FREE`] free with more installed: an APU with 12 GB
/// whose firmware gives its graphics 4 GB of its own. Past 8 GB for what
/// some firmware lists beside the modules, such as its flash chip.
pub const INSTALLED_BELOW: u64 = 9 << 30;
/// Where the line tells a person to put `--display-size`.
const WHERE: &str = "to the line of the entry it starts in \\EFI\\stela\\choices.cfg (or to \
                     \\EFI\\stela\\stela.cfg without a menu)";

/// What the options say of the display's size.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Setting {
    /// No `--display-size`: lowered on its own where [`choose`] says so.
    Auto,
    /// `--display-size native`: the panel's own size, never lowered.
    Native,
    /// `--display-size WIDTHxHEIGHT`.
    Size((u32, u32)),
}

impl Setting {
    /// The setting of `--display-size`'s two option fields.
    pub fn of(size: Option<(u32, u32)>, native: bool) -> Self {
        match (size, native) {
            (Some(size), _) => Self::Size(size),
            (None, true) => Self::Native,
            (None, false) => Self::Auto,
        }
    }
}

/// The PC's RAM in bytes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ram {
    /// Free as the memory plan split it (`HOST MEMORY free=`).
    pub free: u64,
    /// What the firmware's SMBIOS table says is installed, `None` where it
    /// does not say.
    pub installed: Option<u64>,
}

impl Ram {
    /// Whether this is a PC with 8 GB of RAM or less: on the low-memory
    /// profile ([`low_memory`]), its installed RAM, where known, no more.
    /// Free RAM alone decides where it is not: 8 GB PCs show 6.2 to 7.5 GiB
    /// free, 12 GB ones about 11.
    pub fn little(self) -> bool {
        low_memory(self.free) && self.installed.is_none_or(|bytes| bytes < INSTALLED_BELOW)
    }
}

impl core::fmt::Display for Ram {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let free = self.free >> 20;
        match self.installed {
            Some(installed) => write!(f, "{}M of RAM, {free}M of it free", installed >> 20),
            None => write!(f, "{free}M of RAM free"),
        }
    }
}

/// A connected display, as the GPU's driver reads it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Screen {
    /// Its own size.
    pub native: (u32, u32),
    /// The sizes it lists.
    pub sizes: Vec<(u32, u32)>,
    /// It fills itself with a smaller size it does not list, where it gives
    /// the picture its size.
    pub scales: bool,
    /// It does so with another display's picture.
    pub follows: bool,
}

/// Why the display keeps the panel's own size.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kept {
    /// `--display-size native`.
    Setting,
    /// The PC has more than 8 GB ([`Ram::little`]).
    Memory,
    /// The GPU that draws has memory of its own.
    Discrete,
    /// No connected display listed a mode to size from.
    Unknown,
    /// The panel, of this size, has no smaller size worth taking
    /// ([`smaller`]).
    Small((u32, u32)),
    /// No smaller size shows on every connected display, the first of this
    /// size.
    Unshown((u32, u32)),
}

/// The size the display is taken in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Choice {
    /// `--display-size WIDTHxHEIGHT`, the person's choice.
    Asked((u32, u32)),
    /// A smaller size of the `native` panel's shape, chosen for its RAM.
    Lowered {
        native: (u32, u32),
        size: (u32, u32),
    },
    /// The panel's own size.
    Kept(Kept),
}

impl Choice {
    /// The size to ask the display for, where one is asked.
    pub fn size(self) -> Option<(u32, u32)> {
        match self {
            Self::Asked(size) | Self::Lowered { size, .. } => Some(size),
            Self::Kept(_) => None,
        }
    }
}

fn pixels((width, height): (u32, u32)) -> u64 {
    u64::from(width) * u64::from(height)
}

/// `value` rounded to the nearest even number, up on a tie.
fn even(value: u64) -> u32 {
    u32::try_from((value + 1) & !1).unwrap_or(u32::MAX)
}

/// Whether `size` is smaller than `native` both ways and saves enough of
/// its pixels ([`MOST_PERCENT`]).
fn saves(size: (u32, u32), native: (u32, u32)) -> bool {
    size.0 < native.0 && size.1 < native.1 && pixels(size) * 100 <= pixels(native) * MOST_PERCENT
}

/// The size a `native` panel is lowered to, or `None` where it keeps its
/// own: one within [`MOST_PIXELS`] and at least [`LEAST`] each way, of the
/// panel's shape. The panel's size halved or thirded where that is such a
/// size, so each picture pixel fills whole panel pixels (2560x1600 runs
/// 1280x800); else the shape's size [`LEAST`] tall, or as tall as keeps it
/// [`LEAST`] wide (1920x1080 runs 1366x768). None where the panel is within
/// [`MOST_PIXELS`] already, or the size would keep more than
/// [`MOST_PERCENT`] of its pixels.
pub fn smaller(native: (u32, u32)) -> Option<(u32, u32)> {
    let (width, height) = native;
    if width == 0 || height == 0 || pixels(native) <= MOST_PIXELS {
        return None;
    }
    let fits = |size: (u32, u32)| {
        size.0 >= LEAST.0
            && size.1 >= LEAST.1
            && pixels(size) <= MOST_PIXELS
            && size.0.is_multiple_of(2)
            && size.1.is_multiple_of(2)
    };
    let whole = (2..=3)
        .filter(|&by| width.is_multiple_of(by) && height.is_multiple_of(by))
        .map(|by| (width / by, height / by))
        .find(|&size| fits(size));
    let size = whole.unwrap_or_else(|| {
        let (w, h) = (u64::from(width), u64::from(height));
        // As tall as LEAST, or taller where the shape is narrower than 4:3.
        let tall = u64::from(LEAST.1).max((u64::from(LEAST.0) * h).div_ceil(w));
        let tall = even(tall);
        (even(w * u64::from(tall) / h), tall)
    });
    saves(size, native).then_some(size)
}

/// Whether sizes `a` and `b` have the same shape, within 1%: 1366x768 is
/// 16:9.
fn same_shape(a: (u32, u32), b: (u32, u32)) -> bool {
    let across = u64::from(a.0) * u64::from(b.1);
    let down = u64::from(a.1) * u64::from(b.0);
    across.abs_diff(down) * 100 <= down
}

/// Whether every one of `screens` shows a picture of `size`, as the take
/// sets them: where one lists it, that one gives it and the others list it
/// or scale it up; where none does, the first that scales one it does not
/// list gives it.
fn all_show(screens: &[Screen], size: (u32, u32)) -> bool {
    let lists = |screen: &Screen| screen.sizes.contains(&size);
    let holds = |screen: &Screen| size.0 <= screen.native.0 && size.1 <= screen.native.1;
    let follows = |screen: &Screen| lists(screen) || (screen.follows && holds(screen));
    if screens.iter().any(lists) {
        return screens.iter().all(follows);
    }
    let Some(gives) = screens
        .iter()
        .position(|screen| screen.scales && holds(screen))
    else {
        return false;
    };
    screens
        .iter()
        .enumerate()
        .all(|(index, screen)| index == gives || follows(screen))
}

/// The size for `screens`, the first of which gives the picture its shape.
/// [`smaller`]'s where every one of them shows it, so that lowering turns
/// no display off that showed the panel's own size; else a size one lists
/// that they all show, of the first's shape and worth it: the largest
/// within [`MOST_PIXELS`], else the smallest past it. An Intel PC's HDMI or
/// DisplayPort monitor scales nothing, so only its listed sizes serve.
fn lowered(screens: &[Screen]) -> Choice {
    let Some(first) = screens.first() else {
        return Choice::Kept(Kept::Unknown);
    };
    let native = first.native;
    let Some(best) = smaller(native) else {
        return Choice::Kept(Kept::Small(native));
    };
    let mut listed: Vec<(u32, u32)> = screens
        .iter()
        .flat_map(|screen| screen.sizes.iter().copied())
        .filter(|&size| {
            size.0 >= LEAST.0
                && size.1 >= LEAST.1
                && same_shape(size, native)
                && saves(size, native)
        })
        .collect();
    listed.sort_by_key(|&size| match pixels(size) {
        within if within <= MOST_PIXELS => (0, Reverse(within), 0),
        past => (1, Reverse(0), past),
    });
    core::iter::once(best)
        .chain(listed)
        .find(|&size| all_show(screens, size))
        .map_or(Choice::Kept(Kept::Unshown(native)), |size| {
            Choice::Lowered { native, size }
        })
}

/// The display's size for `setting`, on a PC with `ram` whose GPU that
/// draws is integrated where `integrated`. `screens` reads the connected
/// displays, the one that gives the picture first; it is called only where
/// they decide. The person's `--display-size` always wins. Else the size is
/// lowered only on a PC with 8 GB or less ([`Ram::little`]) with an
/// integrated GPU drawing in its share of that RAM.
pub fn choose(
    setting: Setting,
    ram: Ram,
    integrated: bool,
    screens: impl FnOnce() -> Vec<Screen>,
) -> Choice {
    match setting {
        Setting::Size(size) => Choice::Asked(size),
        Setting::Native => Choice::Kept(Kept::Setting),
        Setting::Auto if !ram.little() => Choice::Kept(Kept::Memory),
        Setting::Auto if !integrated => Choice::Kept(Kept::Discrete),
        Setting::Auto => lowered(&screens()),
    }
}

/// The boot log's `DISPLAY SIZE` words for `choice` on a PC with `ram`,
/// whose display then runs `shown`: what was chosen, why, and how to change
/// it. None for [`Choice::Asked`], which its own line reports.
pub fn describe(choice: Choice, ram: Ram, shown: (u32, u32)) -> Option<String> {
    let kept = |why: String| {
        format!(
            "DISPLAY SIZE {}x{}, no smaller size chosen: {why}",
            shown.0, shown.1
        )
    };
    Some(match choice {
        Choice::Asked(_) => return None,
        Choice::Lowered { native, size } if shown == size => format!(
            "DISPLAY SIZE {}x{} in place of the display's own {}x{}, chosen on its own: this PC \
             has {ram}, and its built-in graphics draw macOS in a share of it, which macOS's \
             full-screen buffers ran out on 8 GB PCs (Setup stayed black). Each of them now \
             takes {}% of what the display's own size needs; text is softer, and a monitor \
             connected later shows only if it lists this size or scales it. Add \
             `--display-size native` {WHERE} to keep the display's own size, or \
             `--display-size WIDTHxHEIGHT` for another",
            size.0,
            size.1,
            native.0,
            native.1,
            pixels(size) * 100 / pixels(native).max(1),
        ),
        Choice::Lowered { native, size } => format!(
            "DISPLAY SIZE {}x{}: {}x{} was chosen on its own in place of the display's own \
             {}x{}, as this PC has {ram} and its built-in graphics draw macOS, but the display \
             could not be set to it. Add `--display-size WIDTHxHEIGHT` {WHERE} for another \
             size, or `--display-size native` to stop the choice",
            shown.0, shown.1, size.0, size.1, native.0, native.1,
        ),
        Choice::Kept(Kept::Setting) => kept(String::from("`--display-size native` keeps it")),
        Choice::Kept(Kept::Memory) => kept(format!(
            "this PC has {ram}, and one is chosen only with 8 GB or less (under {}M free)",
            LOW_MEMORY_FREE >> 20
        )),
        Choice::Kept(Kept::Discrete) => kept(format!(
            "this PC has {ram}, but the GPU that draws has memory of its own, so macOS's \
             buffers do not take the PC's RAM"
        )),
        Choice::Kept(Kept::Unknown) => kept(String::from(
            "no connected display listed a mode to choose one from",
        )),
        Choice::Kept(Kept::Small(native)) => kept(format!(
            "this PC has {ram} and built-in graphics draw macOS, but the {}x{} display is small \
             already. Add `--display-size WIDTHxHEIGHT` {WHERE} to lower it",
            native.0, native.1,
        )),
        Choice::Kept(Kept::Unshown(native)) => kept(format!(
            "this PC has {ram} and built-in graphics draw macOS, which may run out of memory \
             at {}x{}, but no smaller size shows on every connected display. Start with one \
             display connected, or add `--display-size WIDTHxHEIGHT` {WHERE}",
            native.0, native.1,
        )),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    const GIB: u64 = 1 << 30;
    const MIB: u64 = 1 << 20;
    /// florentinity_'s 8 GB Lenovo V15 G5 (`HOST MEMORY free=7136M`).
    const EIGHT_GB: Ram = Ram {
        free: 7136 * MIB,
        installed: Some(8 * GIB),
    };
    /// A 16 GB PC's 14.5 GiB free.
    const SIXTEEN_GB: Ram = Ram {
        free: 14848 * MIB,
        installed: Some(16 * GIB),
    };

    /// A laptop's panel: its own mode alone, and a scaler (i915, xe).
    fn panel(width: u32, height: u32) -> Screen {
        Screen {
            native: (width, height),
            sizes: alloc::vec![(width, height)],
            scales: true,
            follows: false,
        }
    }

    /// A monitor on an Intel GPU's HDMI or DisplayPort: the sizes it lists,
    /// its own first, and no scaler.
    fn monitor(sizes: &[(u32, u32)]) -> Screen {
        Screen {
            native: sizes[0],
            sizes: sizes.to_vec(),
            scales: false,
            follows: false,
        }
    }

    /// The automatic choice for `ram` and `screens`, built-in graphics
    /// drawing.
    fn auto(ram: Ram, screens: &[Screen]) -> Choice {
        choose(Setting::Auto, ram, true, || screens.to_vec())
    }

    /// For a choice the displays have no part in.
    fn unread() -> Vec<Screen> {
        panic!("the displays were read")
    }

    #[test]
    fn panels_get_a_smaller_size_of_their_shape() {
        for (native, lowered) in [
            // The 8 GB testers' 1080p laptop panels.
            ((1920, 1080), Some((1366, 768))),
            ((1920, 1200), Some((1228, 768))),
            ((2560, 1440), Some((1366, 768))),
            ((3840, 2160), Some((1366, 768))),
            ((1600, 900), Some((1366, 768))),
            // Halved where that is within the pixels: crisp.
            ((2560, 1600), Some((1280, 800))),
            ((2880, 1800), Some((1440, 900))),
            // volshebnuk's 3K panel: half is past the pixels, so 768 tall.
            ((3120, 2080), Some((1152, 768))),
            ((2256, 1504), Some((1152, 768))),
            // Small panels keep theirs.
            ((1366, 768), None),
            ((1440, 900), None),
            ((1280, 800), None),
            ((1024, 768), None),
            ((800, 600), None),
            ((1024, 600), None),
            ((0, 0), None),
            ((1920, 0), None),
            // Too narrow to save anything at LEAST across.
            ((1080, 1920), None),
        ] {
            assert_eq!(smaller(native), lowered, "{native:?}");
        }
    }

    #[test]
    fn every_smaller_size_keeps_the_shape_and_the_bounds() {
        let mut checked = 0;
        for width in (800..=5120).step_by(16) {
            for height in (600..=2880).step_by(8) {
                let native = (width, height);
                let Some(size) = smaller(native) else {
                    continue;
                };
                checked += 1;
                assert!(same_shape(size, native), "{native:?} {size:?}");
                assert!(
                    size.0 >= LEAST.0 && size.1 >= LEAST.1,
                    "{native:?} {size:?}"
                );
                assert_eq!((size.0 % 2, size.1 % 2), (0, 0), "{native:?} {size:?}");
                assert!(saves(size, native), "{native:?} {size:?}");
                // Past the pixels only where LEAST makes it so (very wide
                // or very tall shapes).
                assert!(
                    pixels(size) <= MOST_PIXELS || size.0 <= LEAST.0 + 2 || size.1 <= LEAST.1 + 2,
                    "{native:?} {size:?}"
                );
            }
        }
        assert!(checked > 1000);
    }

    #[test]
    fn only_an_8_gb_pc_whose_integrated_gpu_draws_is_lowered() {
        let screens = [panel(1920, 1080)];
        let lowered = Choice::Lowered {
            native: (1920, 1080),
            size: (1366, 768),
        };
        assert_eq!(auto(EIGHT_GB, &screens), lowered);
        // exbms: 8 GB, but an Arc B580 draws. A laptop whose NVIDIA GPU
        // draws and whose AMD APU shows is the same.
        assert_eq!(
            choose(Setting::Auto, EIGHT_GB, false, unread),
            Choice::Kept(Kept::Discrete)
        );
        assert_eq!(
            choose(Setting::Auto, SIXTEEN_GB, true, unread),
            Choice::Kept(Kept::Memory)
        );
        // That NVIDIA GPU opened no Metal device and the APU draws.
        assert_eq!(auto(EIGHT_GB, &screens), lowered);
        assert_eq!(auto(EIGHT_GB, &[]), Choice::Kept(Kept::Unknown));
        assert_eq!(
            auto(EIGHT_GB, &[panel(1366, 768)]),
            Choice::Kept(Kept::Small((1366, 768)))
        );
    }

    #[test]
    fn a_pc_sold_with_8_gb_counts_and_one_with_more_does_not() {
        let ram = |free: u64, installed: Option<u64>| Ram {
            free: free * MIB,
            installed: installed.map(|mib| mib * MIB),
        };
        // The testers' 8 GB PCs, #160's among them, and ones whose firmware
        // counts what it left of 8 GB, or its flash chip too, or nothing.
        for (free, installed) in [
            (6892, Some(8192)),
            (7136, Some(8192)),
            (7294, Some(8192)),
            (7136, Some(7900)),
            (7136, Some(8208)),
            (7136, None),
            (3500, Some(4096)),
            // An APU's firmware gave its graphics 2 GB of the 8.
            (5400, Some(8192)),
        ] {
            assert!(ram(free, installed).little(), "{free} {installed:?}");
        }
        for (free, installed) in [
            (11000, Some(12288)),
            (11000, None),
            (14848, Some(16384)),
            (14848, None),
            // Little is free, but not because little is installed: an APU's
            // firmware gave its graphics 4 GB of 12, or 8 GB of 16.
            (7200, Some(12288)),
            (7200, Some(16384)),
            // More is free than the table admits to.
            (14848, Some(8192)),
        ] {
            assert!(!ram(free, installed).little(), "{free} {installed:?}");
        }
        // The low-memory profile's own figure.
        let unsaid = |free| Ram {
            free,
            installed: None,
        };
        assert!(unsaid(LOW_MEMORY_FREE - 1).little());
        assert!(!unsaid(LOW_MEMORY_FREE).little());
    }

    #[test]
    fn a_monitor_that_does_not_scale_takes_a_size_it_lists() {
        let full = (1920, 1080);
        let size = |sizes: &[(u32, u32)]| auto(EIGHT_GB, &[monitor(sizes)]).size();
        // The size of its own accord, or the nearest of its shape.
        assert_eq!(
            size(&[full, (1600, 900), (1366, 768), (1360, 768)]),
            Some((1366, 768))
        );
        assert_eq!(
            size(&[full, (1600, 900), (1360, 768), (1280, 720)]),
            Some((1360, 768))
        );
        // Past 1440x900's pixels, the smallest that still saves a quarter.
        assert_eq!(
            size(&[(3840, 2160), full, (1600, 900), (1280, 720)]),
            Some((1600, 900))
        );
        // Another shape would be stretched, and 720 lines are too few.
        assert_eq!(
            auto(
                EIGHT_GB,
                &[monitor(&[full, (1280, 1024), (1024, 768), (1280, 720)])]
            ),
            Choice::Kept(Kept::Unshown(full))
        );
    }

    #[test]
    fn lowering_turns_no_connected_display_off() {
        let full = (1920, 1080);
        // An Intel laptop with a monitor that does not list the size: at
        // the panel's own size both show, so it stays.
        let plain = monitor(&[full, (1280, 720)]);
        assert_eq!(
            auto(EIGHT_GB, &[panel(1920, 1080), plain.clone()]),
            Choice::Kept(Kept::Unshown(full))
        );
        // One that lists it gives it, and the panel would then stay dark.
        let lists = monitor(&[full, (1366, 768)]);
        assert_eq!(
            auto(EIGHT_GB, &[panel(1920, 1080), lists.clone()]),
            Choice::Kept(Kept::Unshown(full))
        );
        // An AMD GPU scales any picture on any output.
        let amd = |screen: Screen| Screen {
            scales: true,
            follows: true,
            ..screen
        };
        for other in [plain, lists] {
            assert_eq!(
                auto(EIGHT_GB, &[amd(panel(1920, 1080)), amd(other)]).size(),
                Some((1366, 768))
            );
        }
        // But never down: a small second monitor would go dark.
        assert_eq!(
            auto(
                EIGHT_GB,
                &[amd(panel(1920, 1080)), amd(monitor(&[(1280, 720)]))]
            ),
            Choice::Kept(Kept::Unshown(full))
        );
    }

    #[test]
    fn the_persons_display_size_always_wins() {
        for (ram, integrated) in [(EIGHT_GB, true), (EIGHT_GB, false), (SIXTEEN_GB, true)] {
            // Even a size larger than the automatic one.
            for size in [(1600, 900), (1920, 1080), (800, 600)] {
                assert_eq!(
                    choose(Setting::Size(size), ram, integrated, unread),
                    Choice::Asked(size)
                );
            }
            assert_eq!(
                choose(Setting::Native, ram, integrated, unread),
                Choice::Kept(Kept::Setting)
            );
        }
        assert_eq!(Choice::Asked((800, 600)).size(), Some((800, 600)));
        assert_eq!(Choice::Kept(Kept::Setting).size(), None);
    }

    #[test]
    fn the_setting_follows_the_options() {
        assert_eq!(Setting::of(None, false), Setting::Auto);
        assert_eq!(Setting::of(None, true), Setting::Native);
        assert_eq!(Setting::of(Some((1, 2)), false), Setting::Size((1, 2)));
        assert_eq!(Setting::of(Some((1, 2)), true), Setting::Size((1, 2)));
    }

    #[test]
    fn the_line_says_what_was_chosen_why_and_how_to_change_it() {
        let full = (1920, 1080);
        let lowered = auto(EIGHT_GB, &[panel(1920, 1080)]);
        let line = describe(lowered, EIGHT_GB, (1366, 768)).unwrap();
        assert!(line.starts_with("DISPLAY SIZE 1366x768 in place of the display's own 1920x1080"));
        assert!(line.contains("8192M of RAM, 7136M of it free"));
        assert!(line.contains("built-in graphics"));
        assert!(line.contains("50% of what"));
        assert!(line.contains("Add `--display-size native` to the line"));
        assert!(line.contains("choices.cfg"));

        // The display could not be set to it.
        let line = describe(lowered, EIGHT_GB, full).unwrap();
        assert!(line.starts_with("DISPLAY SIZE 1920x1080: 1366x768 was chosen on its own"));
        assert!(line.contains("could not be set to it"));

        for (kept, ram, words) in [
            (Kept::Setting, EIGHT_GB, "`--display-size native` keeps it"),
            (Kept::Memory, SIXTEEN_GB, "16384M of RAM, 14848M of it free"),
            (Kept::Discrete, EIGHT_GB, "memory of its own"),
            (Kept::Unknown, EIGHT_GB, "no connected display"),
            (Kept::Small(full), EIGHT_GB, "small already"),
            (Kept::Unshown(full), EIGHT_GB, "every connected display"),
        ] {
            let line = describe(Choice::Kept(kept), ram, full).unwrap();
            assert!(
                line.starts_with("DISPLAY SIZE 1920x1080, no smaller size chosen: "),
                "{line}"
            );
            assert!(line.contains(words), "{line}");
        }
        assert_eq!(
            describe(Choice::Asked((800, 600)), EIGHT_GB, (800, 600)),
            None
        );
    }
}
