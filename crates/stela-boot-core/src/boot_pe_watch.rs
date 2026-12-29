//! Whether the boot PE still comes back to its run loop, as the other PEs
//! see it: the `BOOT PE SILENT` and `BOOT PE BACK` lines.
//!
//! The boot PE alone writes the heartbeat, presents the screen's frames,
//! pumps the GPU's Linux work and passes macOS's console output on. A boot
//! PE that stops coming back to its run loop for good leaves a log whose
//! guest lines end while the other PEs' host service lines (`GUEST NETWORK
//! frames`, `HOST DISK IO`, `INPUT TIMES`) go on, and a screen that does not
//! move: three boots of a Lunar Lake laptop on 0.6.6 and 0.6.7 ended so at
//! macOS's setup, a second after a click on Continue, with nothing that
//! named where the boot PE was. The Linux step watchdog (`step_watchdog`)
//! covers Linux's steps only.
//!
//! The boot PE marks each place it enters between two slices ([`Watch::mark`],
//! a relaxed store or two); another PE, between two of its slices, looks
//! ([`Watch::look`]) and writes a line once the boot PE has stayed in one place
//! [`SILENT_SECONDS`]`[0]` seconds, and again at each later bound. The boot
//! PE's next mark after such a line gets `BOOT PE BACK`, so a long step that
//! ends is told from one that never does.
use core::fmt;
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, AtomicU64, Ordering};

/// The silences, in seconds, after which a line is written: the boot PE
/// ends a slice every 4 ms and returns from a guest wait 20 times a second,
/// and the Linux step watchdog stops the boot after 30 s.
pub const SILENT_SECONDS: [u64; 4] = [5, 30, 120, 600];

/// Where the boot PE is: an index into [`PLACES`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Place {
    /// A slice of macOS's code, device accesses and the GPU calls it makes
    /// among them.
    Guest = 0,
    /// The guest's console output and the drained device reports.
    Reports,
    /// The host service: USB, input, network, Bluetooth, NOR, log.
    Service,
    /// The GPUs' Linux work.
    Pump,
    /// The presented frames' copy to the screen.
    Display,
    /// The staged guest disks' steps and the translation pack's writes.
    Disks,
    /// The rest of a slice's end: shutdown, GPU jobs.
    SliceRest,
    /// The heartbeat's first reports.
    Beat,
    /// One of the heartbeat's later stages.
    BeatStep,
}

/// The names [`Place`] indexes, as the lines show them.
pub const PLACES: [&str; 9] = [
    "guest slice",
    "slice end: reports",
    "slice end: service",
    "slice end: gpu pump",
    "slice end: display",
    "slice end: disks and translations",
    "slice end: rest",
    "beat",
    "beat step",
];

impl Place {
    pub fn name(self) -> &'static str {
        PLACES[self as usize]
    }

    fn from_index(index: u8) -> &'static str {
        PLACES.get(index as usize).copied().unwrap_or("unknown")
    }
}

/// The next line due for a silence of `silent_ticks` of a `hz` counter, of
/// which `reported` lines were written: Some with the count after it.
pub const fn due(silent_ticks: u64, hz: u64, reported: u32) -> Option<u32> {
    if reported as usize >= SILENT_SECONDS.len() {
        return None;
    }
    if silent_ticks >= SILENT_SECONDS[reported as usize].saturating_mul(hz) {
        Some(reported + 1)
    } else {
        None
    }
}

/// The boot PE's last mark, shared with the PEs that look.
pub struct Watch {
    /// The counter at the last mark; 0 while the boot PE runs no guest.
    at: AtomicU64,
    place: AtomicU8,
    /// The guest's state at the last slice's start.
    pc: AtomicU64,
    el: AtomicU8,
    masked: AtomicBool,
    /// Lines written for the silence that began at [`Self::claimed_at`].
    reported: AtomicU32,
    claimed_at: AtomicU64,
}

/// A silence to report: [`fmt::Display`] is the `BOOT PE SILENT` line.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Silent {
    pub millis: u64,
    pub place: &'static str,
    pub pc: u64,
    pub el: u8,
    pub irqs_masked: bool,
    /// The PE that saw it.
    pub seen_by: usize,
    /// Which line of this silence, from 1.
    pub report: u32,
}

impl fmt::Display for Silent {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "BOOT PE SILENT ms={} in=\"{}\" guest_pc={:#x} el={} irqs_masked={} seen_by=pe{} report={}: \
             the boot PE has not come back to its run loop, so the heartbeat, the screen's \
             frames, the GPU's Linux work and macOS's console output wait for it",
            self.millis, self.place, self.pc, self.el, self.irqs_masked, self.seen_by, self.report,
        )
    }
}

/// A reported silence that ended: [`fmt::Display`] is the `BOOT PE BACK`
/// line.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Back {
    pub millis: u64,
    pub place: &'static str,
}

impl fmt::Display for Back {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "BOOT PE BACK after ms={} in=\"{}\"",
            self.millis, self.place
        )
    }
}

impl Default for Watch {
    fn default() -> Self {
        Self::new()
    }
}

impl Watch {
    pub const fn new() -> Self {
        Self {
            at: AtomicU64::new(0),
            place: AtomicU8::new(0),
            pc: AtomicU64::new(0),
            el: AtomicU8::new(0),
            masked: AtomicBool::new(false),
            reported: AtomicU32::new(0),
            claimed_at: AtomicU64::new(0),
        }
    }

    /// The boot PE entered `place` at counter `now` (never 0) of a `hz`
    /// counter. Some when a silence it was in was reported: the `BOOT PE
    /// BACK` line to write.
    pub fn mark(&self, place: Place, now: u64, hz: u64) -> Option<Back> {
        let now = now.max(1);
        let before = self.at.swap(now, Ordering::Relaxed);
        let left = self.place.swap(place as u8, Ordering::Relaxed);
        // The common path: one load more.
        if self.reported.load(Ordering::Relaxed) == 0 {
            return None;
        }
        let reported = self.reported.swap(0, Ordering::Relaxed);
        let claimed = self.claimed_at.load(Ordering::Relaxed);
        if reported == 0 || before == 0 || claimed != before {
            return None;
        }
        Some(Back {
            millis: now.wrapping_sub(before).saturating_mul(1000) / hz.max(1),
            place: Place::from_index(left),
        })
    }

    /// The boot PE starts a slice of guest code at `pc`, at level `el`.
    pub fn mark_guest(&self, now: u64, hz: u64, pc: u64, el: u8, masked: bool) -> Option<Back> {
        self.pc.store(pc, Ordering::Relaxed);
        self.el.store(el, Ordering::Relaxed);
        self.masked.store(masked, Ordering::Relaxed);
        self.mark(Place::Guest, now, hz)
    }

    /// The boot PE left its run loop (a stop, a reset): no silence counts.
    pub fn disarm(&self) {
        self.at.store(0, Ordering::Relaxed);
        self.reported.store(0, Ordering::Relaxed);
    }

    /// PE `pe` looks at counter `now` of a `hz` counter: Some when a line is
    /// due, which this call claims, so that one PE writes it.
    pub fn look(&self, now: u64, hz: u64, pe: usize) -> Option<Silent> {
        let at = self.at.load(Ordering::Relaxed);
        if at == 0 || hz == 0 {
            return None;
        }
        let silent = now.saturating_sub(at);
        // Fewer than the first bound: the common path, one load and a compare.
        if silent < SILENT_SECONDS[0].saturating_mul(hz) {
            return None;
        }
        let reported = if self.claimed_at.load(Ordering::Relaxed) == at {
            self.reported.load(Ordering::Relaxed)
        } else {
            0
        };
        let next = due(silent, hz, reported)?;
        // One PE claims each line: the claim names the silence and its count.
        if reported == 0 {
            let claimed = self.claimed_at.load(Ordering::Relaxed);
            if claimed == at
                || self
                    .claimed_at
                    .compare_exchange(claimed, at, Ordering::Relaxed, Ordering::Relaxed)
                    .is_err()
            {
                return None;
            }
            self.reported.store(next, Ordering::Relaxed);
        } else if self
            .reported
            .compare_exchange(reported, next, Ordering::Relaxed, Ordering::Relaxed)
            .is_err()
        {
            return None;
        }
        // The boot PE came back meanwhile: no silence to report.
        if self.at.load(Ordering::Relaxed) != at {
            return None;
        }
        Some(Silent {
            millis: silent.saturating_mul(1000) / hz,
            place: Place::from_index(self.place.load(Ordering::Relaxed)),
            pc: self.pc.load(Ordering::Relaxed),
            el: self.el.load(Ordering::Relaxed),
            irqs_masked: self.masked.load(Ordering::Relaxed),
            seen_by: pe,
            report: next,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::{format, vec::Vec};

    const HZ: u64 = 1000;

    #[test]
    fn due_follows_the_bounds_once_each() {
        assert_eq!(due(4_999, HZ, 0), None);
        assert_eq!(due(5_000, HZ, 0), Some(1));
        assert_eq!(due(29_999, HZ, 1), None);
        assert_eq!(due(30_000, HZ, 1), Some(2));
        assert_eq!(due(120_000, HZ, 2), Some(3));
        assert_eq!(due(600_000, HZ, 3), Some(4));
        assert_eq!(due(u64::MAX, HZ, 4), None);
    }

    #[test]
    fn an_unarmed_watch_reports_nothing() {
        let watch = Watch::new();
        assert_eq!(watch.look(1_000_000, HZ, 3), None);
        assert_eq!(watch.look(1_000_000, 0, 3), None);
    }

    #[test]
    fn a_boot_pe_that_keeps_marking_is_never_silent() {
        let watch = Watch::new();
        for now in (1..100_000).step_by(4) {
            assert_eq!(watch.mark(Place::Service, now, HZ), None);
            assert_eq!(watch.look(now + 3, HZ, 1), None);
        }
    }

    #[test]
    fn a_stuck_boot_pe_is_reported_at_each_bound_once() {
        let watch = Watch::new();
        assert_eq!(
            watch.mark_guest(1_000, HZ, 0xfffffe0012345678, 1, true),
            None
        );
        assert_eq!(watch.mark(Place::Pump, 2_000, HZ), None);
        let mut lines = Vec::new();
        for now in (2_000..800_000).step_by(10) {
            // Two PEs look each time; only one may write a line.
            for pe in [1, 5] {
                if let Some(silent) = watch.look(now, HZ, pe) {
                    lines.push(silent);
                }
            }
        }
        let reports: Vec<_> = lines
            .iter()
            .map(|line| (line.report, line.millis))
            .collect();
        assert_eq!(
            reports,
            [(1, 5_000), (2, 30_000), (3, 120_000), (4, 600_000)]
        );
        let first = lines[0];
        assert_eq!(first.place, "slice end: gpu pump");
        assert_eq!(first.pc, 0xfffffe0012345678);
        assert!(first.irqs_masked);
        assert_eq!(first.el, 1);
        assert_eq!(first.seen_by, 1);
        assert_eq!(
            format!("{first}"),
            "BOOT PE SILENT ms=5000 in=\"slice end: gpu pump\" guest_pc=0xfffffe0012345678 el=1 \
             irqs_masked=true seen_by=pe1 report=1: the boot PE has not come back to its run \
             loop, so the heartbeat, the screen's frames, the GPU's Linux work and macOS's \
             console output wait for it"
        );
    }

    #[test]
    fn a_reported_silence_that_ends_gets_one_back_line() {
        let watch = Watch::new();
        watch.mark(Place::Display, 10_000, HZ);
        assert!(watch.look(16_000, HZ, 2).is_some());
        let back = watch.mark(Place::Disks, 17_500, HZ).expect("a back line");
        assert_eq!(
            back,
            Back {
                millis: 7_500,
                place: "slice end: display"
            }
        );
        assert_eq!(
            format!("{back}"),
            "BOOT PE BACK after ms=7500 in=\"slice end: display\""
        );
        // The next marks and a short wait after it report nothing.
        assert_eq!(watch.mark(Place::Guest, 17_600, HZ), None);
        assert_eq!(watch.look(20_000, HZ, 2), None);
        // A second silence starts its count anew.
        assert_eq!(
            watch.look(22_600, HZ, 2).map(|silent| silent.report),
            Some(1)
        );
    }

    #[test]
    fn an_unreported_long_place_gets_no_back_line() {
        let watch = Watch::new();
        watch.mark(Place::Beat, 1, HZ);
        assert_eq!(watch.mark(Place::Guest, 4_000, HZ), None);
    }

    #[test]
    fn a_disarmed_watch_stays_quiet() {
        let watch = Watch::new();
        watch.mark(Place::Guest, 1_000, HZ);
        watch.disarm();
        assert_eq!(watch.look(1_000_000, HZ, 1), None);
    }
}
