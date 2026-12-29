//! Whether an Intel PC's cores take the balanced HWP request
//! ([`crate::host_performance::INTEL_BALANCED`]) without being asked.
//!
//! The cores and the integrated GPU share the package's power limit. Cores
//! held at their highest level take all of a low one, with `--cpu-balanced`
//! off in each of these:
//!
//! - i5-1035G1, 15 W: the GPU at 100 MHz of the 1050 asked for, whose render
//!   engine then missed i915's preemption timeout and could not be reset.
//! - i5-1235U, 15 W held: 100 MHz of 300-450. With the balanced request it
//!   had the clock it asked for, and its busy cores ran a fifth slower.
//! - Core 5 210H, design power 45 W with its PL1 at 22 W: 100-400 MHz of 500.
//! - i7-13700H, 45 W: 1250 of 1500 MHz, which needs no change.
//!
//! So the power the package may hold decides, not its design power alone,
//! up to [`LOW_POWER`]. No power limit is written.
//!
//! That budget misses laptops: butler.nn's i5-12450H reads 34.8 W from its
//! limits and then holds 24, where its integrated GPU ran at 250 MHz of
//! 350-500 while every heartbeat found the package held by its power limit.
//! So where the default left the cores at full speed, a laptop's heartbeats
//! are watched ([`watches`], [`Watch`]) and the cores take the balanced
//! request once the package was held for [`HELD_MS`] while such a GPU draws.
//! They keep it until the PC turns off: a package that is no longer held
//! under the balanced request does not say that full speed would not hold it
//! again, so going back would only alternate between the two.
use crate::options::{Laptop, System};
use alloc::{format, string::String};
use core::sync::atomic::AtomicBool;

/// The share of a heartbeat's samples, in percent, that find the package
/// held by its power limit for the beat to count as held. Over the testers'
/// logs 60 picks the same laptops whose integrated GPU draws.
pub const HELD_SHARE: u64 = 80;

/// How long the package is held, in milliseconds of heartbeats in a row and
/// at least two of them, before the cores take the balanced request: past
/// PL1's own averaging window (28 s), over six beats of a boot's first ten
/// minutes.
pub const HELD_MS: u64 = 60_000;

/// The boot's heartbeats watch for a held package ([`watches`]). Cleared
/// once the cores take the balanced request.
pub static WATCHING: AtomicBool = AtomicBool::new(false);

/// The highest package budget, in milliwatts, that takes the balanced
/// request by default: the highest one seen to starve its GPU.
pub const LOW_POWER: u64 = 22_000;

/// What the boot read of the PC.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Facts {
    /// The FADT's Preferred_PM_Profile ([`crate::laptop::pm_profile`]).
    pub pm_profile: Option<u8>,
    /// An Intel package's budget in milliwatts
    /// ([`crate::host_power_limits::IntelPackage::budget`]).
    pub budget: Option<u64>,
    /// The GPU that draws is an integrated one i915 drives.
    pub integrated_i915: bool,
}

/// Whether the cores take the balanced request, and why.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Decision {
    /// `--cpu-balanced` asks for it.
    Given,
    /// A laptop with this budget in milliwatts, by default.
    LowPower(u64),
    /// Full speed, for this reason.
    Off(&'static str),
}

/// The off switch first, then the option, then the default: a Mobile or
/// Tablet profile (not an Appliance PC, which may be a small desktop), a
/// budget up to [`LOW_POWER`] and an integrated GPU of i915's that draws.
pub fn decide(options: &System, facts: Facts) -> Decision {
    if options.no_cpu_balanced {
        return Decision::Off("--no-cpu-balanced");
    }
    if options.cpu_balanced {
        return Decision::Given;
    }
    if options.laptop() == Laptop::Off {
        return Decision::Off("--laptop off");
    }
    if !matches!(facts.pm_profile, Some(2 | 8)) {
        return Decision::Off("not a laptop by its FADT's profile");
    }
    match facts.budget {
        None => Decision::Off("no Intel package power limit was read"),
        Some(budget) if budget > LOW_POWER => Decision::Off("the package may hold more than 22 W"),
        Some(_) if !facts.integrated_i915 => Decision::Off("no integrated GPU of i915's draws"),
        Some(budget) => Decision::LowPower(budget),
    }
}

impl Decision {
    pub fn on(self) -> bool {
        !matches!(self, Self::Off(_))
    }

    /// The boot's FEATURES line for it.
    pub fn line(self) -> String {
        match self {
            Self::Given => String::from("FEATURES balanced CPU request on: --cpu-balanced\n"),
            Self::LowPower(budget) => format!(
                "FEATURES balanced CPU request on: a laptop whose package holds {}.{} W, shared \
                 with the integrated GPU that draws; --no-cpu-balanced turns it off\n",
                budget / 1000,
                budget % 1000 / 100
            ),
            Self::Off(reason) => format!("FEATURES balanced CPU request off: {reason}\n"),
        }
    }
}

/// Whether the heartbeats watch the package's power limit: on a Mobile or
/// Tablet profile with an Intel package limit read, unless an option settles
/// the request (`--no-cpu-balanced`, `--laptop off`) or the cores have the
/// balanced one already. The GPU that draws is asked at each beat ([`Beat`]),
/// as another one may take its place after the start.
pub fn watches(options: &System, facts: Facts) -> bool {
    !options.no_cpu_balanced
        && options.laptop() != Laptop::Off
        && matches!(facts.pm_profile, Some(2 | 8))
        && facts.budget.is_some()
        && !decide(options, facts).on()
}

/// The boot's FEATURES line for a watched PC.
pub const WATCH_LINE: &str = "FEATURES balanced CPU request watched: a laptop's cores take it once \
     the package was held by its power limit for a minute while an integrated i915 GPU draws; \
     --no-cpu-balanced turns it off\n";

/// What one full heartbeat measured.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Beat {
    pub milliseconds: u64,
    /// The share of samples that found the package held by its power limit,
    /// in percent ([`crate::host_clock::package_held`]); none where the
    /// processor does not say.
    pub held: Option<u64>,
    /// As [`Facts::integrated_i915`], now.
    pub integrated_i915: bool,
}

/// The heartbeats in a row that found the package held.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Watch {
    beats: u32,
    milliseconds: u64,
}

impl Watch {
    /// Count `beat`: the time the package was held, in milliseconds, once it
    /// is long enough for the cores to take the balanced request.
    pub fn beat(&mut self, beat: Beat) -> Option<u64> {
        if !beat.integrated_i915 || beat.held.is_none_or(|held| held < HELD_SHARE) {
            *self = Self::default();
            return None;
        }
        self.beats = self.beats.saturating_add(1);
        self.milliseconds = self.milliseconds.saturating_add(beat.milliseconds);
        (self.beats >= 2 && self.milliseconds >= HELD_MS).then_some(self.milliseconds)
    }
}

/// The boot's one line for the change, with the last beat's package power
/// and the GPU's last clock where they are known.
pub fn held_line(
    held_ms: u64,
    package_milliwatts: Option<u64>,
    gpu: Option<crate::gpu_clock::Reading>,
) -> String {
    let mut line = format!(
        "HOST PERFORMANCE balanced request from now until the PC turns off: the package was held \
         by its power limit for {} s",
        held_ms / 1000
    );
    if let Some(milliwatts) = package_milliwatts {
        line.push_str(&format!(
            " at {}.{} W",
            milliwatts / 1000,
            milliwatts % 1000 / 100
        ));
    }
    line.push_str(", which the cores share with the integrated GPU that draws");
    if let Some(gpu) = gpu {
        line.push_str(&format!(
            ", last seen at {} MHz of {} asked for",
            gpu.actual, gpu.asked
        ));
    }
    line.push_str("; --no-cpu-balanced keeps full speed\n");
    line
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The Inspiron 5400 2-in-1's (i5-1035G1).
    const INSPIRON: Facts = Facts {
        pm_profile: Some(2),
        budget: Some(15_000),
        integrated_i915: true,
    };

    fn with(line: &str, facts: Facts) -> Decision {
        decide(&System::parse(line).unwrap(), facts)
    }

    #[test]
    fn a_low_power_laptop_drawing_on_its_integrated_gpu_is_balanced() {
        let decision = with("--system", INSPIRON);
        assert_eq!(decision, Decision::LowPower(15_000));
        assert!(decision.on());
        assert!(decision.line().contains("holds 15.0 W"));
        let tablet = Facts {
            pm_profile: Some(8),
            ..INSPIRON
        };
        assert!(with("--system", tablet).on());
        // Ashu's Motobook 60: a 45 W Core 5 210H held at 22 W.
        let motobook = Facts {
            budget: Some(22_000),
            ..INSPIRON
        };
        assert_eq!(with("--system", motobook), Decision::LowPower(22_000));
    }

    #[test]
    fn every_other_pc_keeps_full_speed() {
        for facts in [
            Facts {
                pm_profile: Some(1),
                ..INSPIRON
            },
            Facts {
                pm_profile: Some(6),
                ..INSPIRON
            },
            Facts {
                pm_profile: None,
                ..INSPIRON
            },
            Facts {
                budget: Some(22_001),
                ..INSPIRON
            },
            Facts {
                budget: Some(45_000),
                ..INSPIRON
            },
            Facts {
                budget: None,
                ..INSPIRON
            },
            Facts {
                integrated_i915: false,
                ..INSPIRON
            },
            Facts::default(),
        ] {
            assert!(!with("--system", facts).on(), "{facts:?}");
        }
    }

    #[test]
    fn the_options_overrule_the_default() {
        assert_eq!(
            with("--system --cpu-balanced", Facts::default()),
            Decision::Given
        );
        for line in [
            "--system --no-cpu-balanced",
            "--system --cpu-balanced --no-cpu-balanced",
            "--system --laptop off",
        ] {
            assert!(!with(line, INSPIRON).on(), "{line}");
        }
    }

    /// butler.nn's i5-12450H, whose limits read 34.8 W.
    const BUTLER: Facts = Facts {
        pm_profile: Some(2),
        budget: Some(34_800),
        integrated_i915: true,
    };

    fn watched(line: &str, facts: Facts) -> bool {
        watches(&System::parse(line).unwrap(), facts)
    }

    /// A beat of a boot's first ten minutes.
    fn beat(held: u64) -> Beat {
        Beat {
            milliseconds: 10_000,
            held: Some(held),
            integrated_i915: true,
        }
    }

    /// The beat, from 1, at which the cores take the balanced request.
    fn taken_at(beats: impl IntoIterator<Item = Beat>) -> Option<usize> {
        let mut watch = Watch::default();
        beats
            .into_iter()
            .position(|beat| watch.beat(beat).is_some())
            .map(|at| at + 1)
    }

    #[test]
    fn a_laptop_left_at_full_speed_is_watched() {
        assert!(!with("--system", BUTLER).on());
        assert!(watched("--system", BUTLER));
        // The GPU that draws is asked at each beat.
        let separate = Facts {
            integrated_i915: false,
            ..BUTLER
        };
        assert!(watched("--system", separate));
        // An AMD laptop has no Intel package limit.
        let amd = Facts {
            budget: None,
            ..BUTLER
        };
        assert!(!watched("--system", amd));
        // Balanced from its start already.
        assert!(!watched("--system", INSPIRON));
        for line in [
            "--system --cpu-balanced",
            "--system --no-cpu-balanced",
            "--system --cpu-balanced --no-cpu-balanced",
            "--system --laptop off",
        ] {
            assert!(!watched(line, BUTLER), "{line}");
        }
    }

    #[test]
    fn a_desktop_is_never_watched() {
        // anto003974's i7-9700 is held at its 65 W with its integrated GPU
        // drawing; 6 is an Appliance PC.
        for pm_profile in [None, Some(1), Some(3), Some(6)] {
            let facts = Facts {
                pm_profile,
                budget: Some(65_000),
                integrated_i915: true,
            };
            assert!(!watched("--system", facts), "{pm_profile:?}");
        }
    }

    #[test]
    fn a_minute_at_the_power_limit_takes_the_balanced_request() {
        assert_eq!(taken_at([beat(100); 20]), Some(6));
        // Later beats are a minute each, and ten after an hour.
        for milliseconds in [60_000, 600_000] {
            let long = Beat {
                milliseconds,
                ..beat(100)
            };
            assert_eq!(taken_at([long; 3]), Some(2));
        }
        let mut watch = Watch::default();
        for _ in 0..5 {
            assert_eq!(watch.beat(beat(HELD_SHARE)), None);
        }
        assert_eq!(watch.beat(beat(HELD_SHARE)), Some(60_000));
    }

    #[test]
    fn a_laptop_that_is_not_held_keeps_full_speed() {
        // dev64's i7-13700H: 38 W of 45, never held.
        assert_eq!(taken_at([beat(0); 200]), None);
        assert_eq!(taken_at([beat(HELD_SHARE - 1); 200]), None);
        // A beat that is not held starts the count again.
        let bursts = (0..200).map(|at| beat(if at % 6 == 5 { 37 } else { 100 }));
        assert_eq!(taken_at(bursts), None);
        // A processor that does not say (AMD's).
        let silent = Beat {
            held: None,
            ..beat(100)
        };
        assert_eq!(taken_at([silent; 200]), None);
    }

    #[test]
    fn a_laptop_whose_separate_gpu_draws_keeps_full_speed() {
        // twelar's i5-12450H, held at 25 W with its RTX 4050 drawing.
        let separate = Beat {
            integrated_i915: false,
            ..beat(100)
        };
        assert_eq!(taken_at([separate; 200]), None);
        // The integrated GPU takes its place: the minute starts there.
        let fallback = [separate; 10].into_iter().chain([beat(100); 10]);
        assert_eq!(taken_at(fallback), Some(16));
    }

    #[test]
    fn the_line_says_why_and_how_to_keep_full_speed() {
        let gpu = crate::gpu_clock::Reading {
            actual: 250,
            asked: 350,
        };
        assert_eq!(
            held_line(60_012, Some(23_960), Some(gpu)),
            "HOST PERFORMANCE balanced request from now until the PC turns off: the package was \
             held by its power limit for 60 s at 23.9 W, which the cores share with the \
             integrated GPU that draws, last seen at 250 MHz of 350 asked for; \
             --no-cpu-balanced keeps full speed\n"
        );
        assert!(!held_line(60_000, None, None).contains("MHz"));
        assert!(WATCH_LINE.ends_with("--no-cpu-balanced turns it off\n"));
    }
}
