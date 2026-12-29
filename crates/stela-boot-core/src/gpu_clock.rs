//! The clock an i915 GPU ran at against what its driver asked for, as i915
//! last said it: third-party patch 0241 has the render engine's heartbeat
//! say both, at most every 30 s while the engine is awake and at each beat
//! that finds it stuck, in a line such as `<5> i915 0000:00:02.0: [drm] rcs0
//! clock: gpu 250 MHz (asked 350, 100-1200); perf limit reasons
//! 0x15001400: pl1`. The host's sink of Linux's lines offers each here, so
//! the heartbeat's `PES CLOCK` line can give the GPU's clock beside the
//! cores' without a register read. A clock of 0 is a GPU asleep and leaves
//! the last reading.
use alloc::{format, string::String};
use core::{
    fmt,
    sync::atomic::{AtomicU64, Ordering::Relaxed},
};

/// One reading, in MHz.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reading {
    pub actual: u32,
    pub asked: u32,
}

/// The last reading, `actual` above `asked`; 0 before the first.
static LAST: AtomicU64 = AtomicU64::new(0);

/// The reading in one of Linux's lines, if it is i915's clock line and the
/// GPU was awake.
pub fn parse(line: &str) -> Option<Reading> {
    let (before, rest) = line.split_once(": gpu ")?;
    if !before.contains(" i915 ") || !before.contains(" clock") {
        return None;
    }
    let (actual, rest) = rest.split_once(" MHz (asked ")?;
    let (asked, _) = rest.split_once(',')?;
    let reading = Reading {
        actual: actual.parse().ok()?,
        asked: asked.parse().ok()?,
    };
    (reading.actual != 0).then_some(reading)
}

/// The start of a formatted line, cut at the buffer's end. Nothing is
/// allocated: the sink may run where nothing can be.
struct Start {
    bytes: [u8; 160],
    len: usize,
}

impl fmt::Write for Start {
    fn write_str(&mut self, text: &str) -> fmt::Result {
        let room = &mut self.bytes[self.len..];
        let taken = text.len().min(room.len());
        room[..taken].copy_from_slice(&text.as_bytes()[..taken]);
        self.len += taken;
        Ok(())
    }
}

/// Keep the reading in one of Linux's lines, if it has one.
pub fn note(line: fmt::Arguments<'_>) {
    let mut start = Start {
        bytes: [0; 160],
        len: 0,
    };
    let _ = fmt::write(&mut start, line);
    // A character cut at the end leaves the text before it.
    let text = match core::str::from_utf8(&start.bytes[..start.len]) {
        Ok(text) => text,
        Err(error) => core::str::from_utf8(&start.bytes[..error.valid_up_to()]).unwrap_or_default(),
    };
    if let Some(reading) = parse(text) {
        LAST.store(
            u64::from(reading.actual) << 32 | u64::from(reading.asked),
            Relaxed,
        );
    }
}

/// The last reading, none before the first.
pub fn last() -> Option<Reading> {
    let value = LAST.load(Relaxed);
    (value != 0).then_some(Reading {
        actual: (value >> 32) as u32,
        asked: value as u32,
    })
}

/// What ends the `PES CLOCK` line: ` gpu_mhz=450/500`, the last reading's
/// clock and the one asked for, and after the cores took the balanced
/// request the last reading before that, ` gpu_mhz_before_balance=250/350`.
/// Nothing on a PC whose GPU gave no reading.
pub fn suffix(last: Option<Reading>, before: Option<Reading>) -> String {
    let mut text = String::new();
    if let Some(reading) = last {
        text.push_str(&format!(" gpu_mhz={}/{}", reading.actual, reading.asked));
    }
    if let Some(reading) = before {
        text.push_str(&format!(
            " gpu_mhz_before_balance={}/{}",
            reading.actual, reading.asked
        ));
    }
    text
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn i915s_clock_lines_give_the_clock_and_the_one_asked_for() {
        // butler.nn's i5-12450H, 0.6.7.
        assert_eq!(
            parse(
                "<5> i915 0000:00:02.0: [drm] rcs0 clock: gpu 250 MHz (asked 350, 100-1200); \
                 perf limit reasons 0x15001400: pl1"
            ),
            Some(Reading {
                actual: 250,
                asked: 350
            })
        );
        assert_eq!(
            parse(
                "<5> i915 0000:00:02.0: [drm] rcs0 clock at a stuck heartbeat: gpu 500 MHz \
                 (asked 1200, 100-1200); perf limit reasons 0x15000400: pl1"
            ),
            Some(Reading {
                actual: 500,
                asked: 1200
            })
        );
        for line in [
            // Asleep.
            "<5> i915 0000:00:02.0: [drm] rcs0 clock: gpu 0 MHz (asked 800, 800-2200); perf",
            "<6> i915 0000:00:02.0: [drm] GT0: GUC: RC enabled",
            "<6> nouveau 0000:01:00.0: clock: gpu 250 MHz (asked 350, 100-1200)",
            "<5> i915 0000:00:02.0: [drm] rcs0 clock: gpu 25",
            "",
        ] {
            assert_eq!(parse(line), None, "{line}");
        }
    }

    #[test]
    fn the_last_reading_stays_until_the_next_one() {
        // The only test that notes a line: the reading is the boot's.
        assert_eq!(last(), None);
        let long = "\u{e9}".repeat(200);
        let (actual, asked) = (300, 467);
        note(format_args!(
            "<5> i915 0000:00:02.0: [drm] rcs0 clock: gpu {actual} MHz (asked {asked}, 100-1200); {long}"
        ));
        note(format_args!("<6> i915 0000:00:02.0: [drm] {long}"));
        assert_eq!(last(), Some(Reading { actual, asked }));
        assert_eq!(suffix(last(), None), " gpu_mhz=300/467");
        assert_eq!(
            suffix(
                last(),
                Some(Reading {
                    actual: 250,
                    asked: 350
                })
            ),
            " gpu_mhz=300/467 gpu_mhz_before_balance=250/350"
        );
        assert_eq!(suffix(None, None), "");
    }
}
