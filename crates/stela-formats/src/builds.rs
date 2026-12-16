//! The macOS builds the native mount admits.
//! Device models implement each tested build's AP-to-coprocessor protocols.
//! Every other build of the same macOS major version ([`MAJOR`]) is admitted
//! with the protocol values of the nearest tested build at or below it
//! ([`find`]); [`tested`] tells the two apart so callers can say so. Setup and
//! boot-bundle preparation reject builds of other macOS versions with
//! [`Unsupported`].
use alloc::{string::String, vec::Vec};
use core::fmt;

/// One supported build and the protocol values its firmware fixes.
#[derive(Debug, PartialEq, Eq)]
pub struct Build {
    /// The build, such as `26A434`.
    pub build: &'static str,
    /// Its product version, such as `27.0.1`.
    pub version: &'static str,
    /// The interface version of the DCP link library, which the
    /// coprocessor announces and the AP hashes into the interface CRC
    /// (`platform::apple::dcp::link`).
    pub dcp_link_version: u32,
    /// The RTKit management protocol version every RTKit coprocessor offers
    /// in its HELLO and the AP's RTBuddy accepts
    /// (`platform::apple::rtkit`).
    pub rtkit_version: u64,
}

/// Every build whose protocol values are recovered, newest first. The first
/// [`UNTESTED`] of them have not run on Stela: their values come from their
/// kernelcache alone.
pub const RECOVERED: &[Build] = &[
    Build {
        build: "26C62",
        version: "27.3",
        // The same global, at the 26C62 kernelcache's file offset 0x5c8a588.
        // RTBuddy's version checks are 26B123's.
        dcp_link_version: 214,
        rtkit_version: 12,
    },
    Build {
        build: "26B123",
        version: "27.2",
        // IOMobileGraphicsFamily-DCP's `link_version__`, at the 26B123
        // Mac14,3 kernelcache's file offset 0x5c06768.
        dcp_link_version: 213,
        rtkit_version: 12,
    },
    Build {
        build: "26A434",
        version: "27.0.1",
        // The same global, at the 26A434 kernelcache's file offset 0x5bd9bd8.
        dcp_link_version: 211,
        rtkit_version: 12,
    },
];

/// How many of [`RECOVERED`] have not run on Stela.
const UNTESTED: usize = 1;

/// Every tested build, newest first.
pub const SUPPORTED: &[Build] = RECOVERED.split_at(UNTESTED).1;

/// The native firmware build setup selects when none is named:
/// the newest entry admitted by [`SUPPORTED`].
pub const DEFAULT: &Build = &SUPPORTED[0];

/// The macOS major version Stela supports: every build of it is admitted.
pub const MAJOR: u32 = 27;

/// The major version of a product version such as `27.0.1`.
pub fn version_major(version: &str) -> Option<u32> {
    version.split('.').next()?.trim().parse().ok()
}

/// An Apple build such as `26B123` in order: its Darwin major (the leading
/// digits), its train letter, its number and any suffix letters.
fn order(build: &str) -> Option<(u32, u8, u32, &str)> {
    let digits = build.find(|c: char| !c.is_ascii_digit())?;
    let darwin = build[..digits].parse().ok()?;
    let train = *build.as_bytes().get(digits)?;
    if !train.is_ascii_uppercase() {
        return None;
    }
    let rest = &build[digits + 1..];
    let number_end = rest
        .find(|c: char| !c.is_ascii_digit())
        .unwrap_or(rest.len());
    let number = rest[..number_end].parse().ok()?;
    let suffix = &rest[number_end..];
    suffix
        .bytes()
        .all(|b| b.is_ascii_lowercase())
        .then_some((darwin, train, number, suffix))
}

/// The macOS major version of an Apple build such as `26B123`: Darwin 20
/// to 24 are macOS 11 to 15, and Darwin 25 onward macOS 26 onward.
pub fn build_major(build: &str) -> Option<u32> {
    let (darwin, ..) = order(build)?;
    match darwin {
        20..=24 => Some(darwin - 9),
        25.. => Some(darwin + 1),
        _ => None,
    }
}

/// Whether an update in place may take an installed `from` to `to`: a newer
/// build of the same macOS major version. An older system cannot read what a
/// newer one left in the user's Data volume, so going back is refused, and so
/// is a build whose order is not known.
pub fn updates(from: &str, to: &str) -> bool {
    let (Some(old), Some(new)) = (order(from), order(to)) else {
        return false;
    };
    build_major(from) == build_major(to) && new > old
}

/// `build` is one of the tested builds of [`SUPPORTED`].
pub fn tested(build: &str) -> bool {
    SUPPORTED.iter().any(|entry| entry.build == build)
}

/// Whether `build` is of a later release train than every build of `table`,
/// such as `26C62` (27.3) over `26B123` (27.2). Such a release can change the
/// display's link version, as 27.3 did (214 over 213), and macOS panics when
/// the version it is served is another, so it must not be installed with the
/// nearest tested build's values.
pub fn later_train(table: &[Build], build: &str) -> bool {
    let train = |build: &str| order(build).map(|(darwin, train, ..)| (darwin, train));
    let newest = table.iter().filter_map(|entry| train(entry.build)).max();
    train(build) > newest
}

/// The entry of `table` whose protocol values `build` uses: its own, or
/// for another build of a macOS major version `table` holds, the nearest
/// tested build at or below it (the oldest one when it is older than all).
pub fn find_in<'t>(table: &'t [Build], build: &str) -> Result<&'t Build, Unsupported> {
    if let Some(entry) = table.iter().find(|entry| entry.build == build) {
        return Ok(entry);
    }
    let unsupported = || Unsupported {
        build: build.into(),
        majors: {
            let mut majors: Vec<u32> = table
                .iter()
                .filter_map(|entry| version_major(entry.version))
                .collect();
            majors.dedup();
            majors
        },
        tested: table.iter().map(|entry| entry.build).collect(),
    };
    let (Some(major), Some(key)) = (build_major(build), order(build)) else {
        return Err(unsupported());
    };
    let mut same: Vec<&Build> = table
        .iter()
        .filter(|entry| version_major(entry.version) == Some(major))
        .filter(|entry| order(entry.build).is_some())
        .collect();
    same.sort_by_key(|entry| order(entry.build));
    same.iter()
        .rev()
        .find(|entry| order(entry.build) <= Some(key))
        .or(same.first())
        .copied()
        .ok_or_else(unsupported)
}

/// The protocol values `build` uses: its own when they are recovered, tested
/// or not, or the nearest such build's, as [`find_in`] chooses it.
pub fn find(build: &str) -> Result<&'static Build, Unsupported> {
    find_in(RECOVERED, build).map_err(|error| Unsupported {
        tested: SUPPORTED.iter().map(|entry| entry.build).collect(),
        ..error
    })
}

/// A build of a macOS version the table does not hold.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Unsupported {
    pub build: String,
    /// The macOS major versions the table holds.
    pub majors: Vec<u32>,
    /// The tested builds.
    pub tested: Vec<&'static str>,
}

impl fmt::Display for Unsupported {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "macOS build {} is not supported", self.build)?;
        if let Some(major) = build_major(&self.build) {
            write!(f, " (macOS {major})")?;
        }
        let majors: Vec<String> = self.majors.iter().map(|m| alloc::format!("{m}")).collect();
        write!(
            f,
            "; Stambha supports macOS {} (tested: {})",
            majors.join(", "),
            self.tested.join(", ")
        )
    }
}

impl core::error::Error for Unsupported {}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tested_builds_keep_their_own_protocol_values() {
        assert_eq!(find("26A434").unwrap().dcp_link_version, 211);
        assert_eq!(find("26A434").unwrap().rtkit_version, 12);
        assert_eq!(find("26B123").unwrap().dcp_link_version, 213);
        assert_eq!(DEFAULT.build, "26B123");
        assert!(tested("26B123") && tested("26A434") && !tested("26B5040"));
        for entry in SUPPORTED {
            assert_eq!(version_major(entry.version), Some(MAJOR), "{}", entry.build);
            assert_eq!(build_major(entry.build), Some(MAJOR), "{}", entry.build);
        }
    }

    #[test]
    fn every_macos_27_build_is_admitted_with_the_nearest_recovered_values() {
        // Older than every tested build: the oldest tested one.
        assert_eq!(find("26A5").unwrap().build, "26A434");
        assert_eq!(find("26A400").unwrap().build, "26A434");
        // Between them, betas included: the tested one at or below.
        assert_eq!(find("26A440a").unwrap().build, "26A434");
        assert_eq!(find("26B50").unwrap().build, "26A434");
        assert_eq!(find("26B5040a").unwrap().build, "26B123");
        assert_eq!(find("26B123a").unwrap().build, "26B123");
        // Newer than every tested build: the newest at or below it whose
        // values are recovered.
        assert_eq!(find("26C55").unwrap().build, "26B123");
        assert_eq!(find("26E1000").unwrap().build, "26C62");
    }

    #[test]
    fn builds_of_other_macos_versions_are_refused_naming_macos_27() {
        assert_eq!(build_major("25A354"), Some(26));
        assert_eq!(build_major("24G84"), Some(15));
        assert_eq!(build_major("20A2411"), Some(11));
        assert_eq!(build_major("27A100"), Some(28));
        for build in [
            "25A354", "25G5", "27A100", "24G84", "STELA1", "26", "26b1", "",
        ] {
            assert!(find(build).is_err(), "{build}");
        }
        assert_eq!(
            find("25A354").unwrap_err().to_string(),
            "macOS build 25A354 is not supported (macOS 26); Stambha supports macOS 27 \
             (tested: 26B123, 26A434)"
        );
        assert_eq!(
            find("27A100").unwrap_err().to_string(),
            "macOS build 27A100 is not supported (macOS 28); Stambha supports macOS 27 \
             (tested: 26B123, 26A434)"
        );
    }

    #[test]
    fn an_update_goes_only_to_a_newer_build_of_the_same_macos() {
        assert!(updates("26B123", "26B131"));
        assert!(updates("26B131", "26C62"));
        assert!(updates("26A434", "26C62"));
        assert!(!updates("26C62", "26B123"));
        assert!(!updates("26B123", "26B123"));
        assert!(!updates("26B123", "27A1"));
        assert!(!updates("25G83", "26B123"));
        assert!(!updates("26B123", "latest"));
        assert!(!updates("", "26C62"));
    }

    #[test]
    fn a_recovered_build_has_its_own_values_without_counting_as_tested() {
        let build = find("26C62").unwrap();
        assert_eq!((build.version, build.dcp_link_version), ("27.3", 214));
        assert!(!tested("26C62"));
        assert!(SUPPORTED.iter().all(|entry| entry.build != "26C62"));
        // The build setup installs stays the newest tested one.
        assert_eq!(DEFAULT.build, "26B123");
        // Builds between the two keep the older interface, later ones the newer.
        assert_eq!(find("26B131").unwrap().dcp_link_version, 213);
        assert_eq!(find("26C70").unwrap().dcp_link_version, 214);
    }

    #[test]
    fn a_later_release_than_every_tested_one_is_told_apart_from_its_updates() {
        for build in ["26C62", "26C5056a", "26E1000"] {
            assert!(later_train(SUPPORTED, build), "{build}");
        }
        for build in ["26B123", "26B131", "26A434", "26A440a"] {
            assert!(!later_train(SUPPORTED, build), "{build}");
        }
    }

    #[test]
    fn this_release_admits_27_2_at_most_and_refuses_27_3() {
        // 27.3's display values are recovered, but it is not tested: setup
        // refuses it (`later_train` over `SUPPORTED`) and 27.2 stays the
        // newest build it installs.
        assert_eq!(DEFAULT.build, "26B123");
        assert!(!tested("26C62"));
        assert!(later_train(SUPPORTED, "26C62"));
        assert!(!later_train(SUPPORTED, "26B123"));
    }

    #[test]
    fn a_release_is_later_than_the_recovered_ones_only_past_27_3() {
        assert!(!later_train(RECOVERED, "26C62"));
        assert!(!later_train(RECOVERED, "26C70"));
        assert!(later_train(RECOVERED, "26D50"));
        assert!(later_train(RECOVERED, "26E1000"));
    }
}
