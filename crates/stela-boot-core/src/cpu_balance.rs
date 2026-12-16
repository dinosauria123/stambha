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
use crate::options::{Laptop, System};
use alloc::{format, string::String};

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
}
