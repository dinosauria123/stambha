//! macOS's own pointer settings, as the StelaGPU kext reads them from the
//! guest's I/O Registry and stores them to the gate's `POINTER` register.
//!
//! macOS gives none of them to a pointing device: the tracking speeds are
//! IOHIDSystem's `HIDTrackpadAcceleration` and `HIDMouseAcceleration`
//! (16.16 fixed point, 0 to 3), which scale relative motion alone, and the
//! corner click is in AppleMultitouchDevice's `MultitouchPreferences`,
//! applied to the trackpad's own presses. With the host cursor, motion is
//! absolute and a one-finger press the tablet's, so the host applies them.
use stela_contracts::gate::window::{
    POINTER_CLICKING_SHIFT, POINTER_CORNER_SHIFT, POINTER_MOUSE_SHIFT, POINTER_SPEED_NONE,
};

/// The speed macOS starts with (IOHIDSystem `createParameters`: 0xb000).
const DEFAULT: u32 = 45_056;

/// The pointer's gain at each of the slider's speeds, in 1/256 of the
/// host's own curve, which is unchanged at [`DEFAULT`]. macOS bends its
/// curve with the speed (0.8 to 1.4 times for a slow finger, 0.1 to 5.6 for
/// a fast one); one factor between the two keeps the host's curve's shape.
const SPEEDS: [(u32, u32); 10] = [
    (0, 102),
    (8_192, 154),
    (32_768, 218),
    (DEFAULT, 256),
    (57_344, 294),
    (65_536, 333),
    (98_304, 410),
    (131_072, 486),
    (163_840, 563),
    (196_608, 640),
];

/// The bottom corner whose press is a secondary click
/// (`TrackpadCornerSecondaryClick`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Corner {
    Left,
    Right,
}

/// What macOS's settings say; `None` where the kext found none.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Settings {
    /// The tracking speeds, in 1/65536.
    pub trackpad: Option<u32>,
    pub mouse: Option<u32>,
    pub corner: Option<Corner>,
    /// Tap to click.
    pub clicking: Option<bool>,
}

impl Settings {
    /// The settings a store of `value` to `POINTER` names.
    pub fn from_raw(value: u64) -> Self {
        let speed = |shift: u64| {
            let speed = (value >> shift) & POINTER_SPEED_NONE;
            (speed != POINTER_SPEED_NONE).then_some(speed as u32)
        };
        Self {
            trackpad: speed(0),
            mouse: speed(POINTER_MOUSE_SHIFT),
            corner: match (value >> POINTER_CORNER_SHIFT) & 3 {
                1 => Some(Corner::Left),
                2 => Some(Corner::Right),
                _ => None,
            },
            clicking: match (value >> POINTER_CLICKING_SHIFT) & 3 {
                1 => Some(false),
                2 => Some(true),
                _ => None,
            },
        }
    }
}

/// The gain of tracking speed `speed`, in 1/256, between [`SPEEDS`]' in
/// proportion; 256 for none.
pub fn scale(speed: Option<u32>) -> i32 {
    let Some(speed) = speed else {
        return 256;
    };
    let after = SPEEDS.partition_point(|&(at, _)| at <= speed);
    let Some(&(above, more)) = SPEEDS.get(after) else {
        return SPEEDS[SPEEDS.len() - 1].1 as i32;
    };
    // The first speed is 0, so one is always at or below.
    let (below, less) = SPEEDS[after - 1];
    (less + (more - less) * (speed - below) / (above - below)) as i32
}

impl core::fmt::Display for Settings {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        for (name, speed) in [("trackpad", self.trackpad), ("mouse", self.mouse)] {
            match speed {
                Some(speed) => write!(
                    f,
                    "{name}_speed={}.{:03} ",
                    speed >> 16,
                    ((speed & 0xffff) * 1000) >> 16
                )?,
                None => write!(f, "{name}_speed=none ")?,
            }
            write!(f, "{name}_gain={}% ", scale(speed) * 100 / 256)?;
        }
        write!(
            f,
            "corner_click={} tap_to_click={}",
            match self.corner {
                Some(Corner::Left) => "left",
                Some(Corner::Right) => "right",
                None => "off",
            },
            match self.clicking {
                Some(true) => "on",
                Some(false) => "off",
                None => "unknown",
            }
        )
    }
}
