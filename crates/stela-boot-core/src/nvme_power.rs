//! Autonomous power state transitions (APST) of the PC's NVMe disks after
//! one fell off PCIe.
//!
//! A host NVMe controller whose status register reads `0xffffffff` in the
//! timeout handling (`HOST NVME RECOVERY ... CSTS=0xffffffff`) is gone from
//! the bus, and a reset cannot bring it back in that boot; nor can one
//! whose reset failed. On Linux the same reading makes `nvme_timeout` ask
//! whether the drive has "a faulty power saving mode enabled" and suggest
//! `nvme_core.default_ps_max_latency_us=0`, which keeps APST off, as
//! `NVME_QUIRK_NO_APST` does for the drives known to fall off from a deep
//! power state (Linux's quirk table names WD/SanDisk, Samsung and others).
//! The TUF A16 FA608UH's SanDisk 15b7:5036 stopped answering every command
//! (jovial_avocado_29228, boots 57 and 59); what its status read is not in
//! those logs yet.
//!
//! So a start after one whose log shows a controller gone or a failed
//! reset ([`fell_off`]) runs its NVMe disks with APST off, as that Linux
//! setting does, and says so ([`line`]). `--nvme-apst-off` keeps it off on
//! every start.
use alloc::{format, string::String};

/// What the boot before this one shows of an NVMe disk that fell off.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FellOff {
    /// The log's line that shows it, without its time stamp.
    pub evidence: String,
}

/// The first line of `previous`, the newest lines of the boot before this
/// one, that shows a host NVMe controller gone from PCIe (its status read
/// all ones) or a reset of one that failed.
pub fn fell_off(previous: &str) -> Option<FellOff> {
    previous.lines().find_map(|line| {
        let body = line
            .strip_prefix('[')
            .and_then(|rest| rest.split_once("] "))
            .map_or(line, |(_, body)| body);
        let recovery = body.starts_with("HOST NVME RECOVERY ");
        (recovery && (body.contains("CSTS=0xffffffff") || body.contains("controller reset FAILED")))
            .then(|| FellOff {
                evidence: String::from(body.trim_end()),
            })
    })
}

/// Why APST is off this start, if it is: `--nvme-apst-off` (`asked`), or
/// the boot before's NVMe disk that fell off (`fell`).
pub fn line(asked: bool, fell: Option<&FellOff>) -> Option<String> {
    match (asked, fell) {
        (true, _) => Some(String::from(
            "HOST NVME APST off (--nvme-apst-off): the PC's NVMe disks stay out of their \
             autonomous power saving states, as Linux's nvme_core.default_ps_max_latency_us=0\n",
        )),
        (false, Some(fell)) => Some(format!(
            "HOST NVME APST off this start: the last start's log shows an NVMe disk gone from \
             PCIe or not reset (\"{}\"), which Linux answers with \
             nvme_core.default_ps_max_latency_us=0 (APST off) for a drive that drops off from a \
             power saving state. Only this start: --nvme-apst-off on the entry's line in \
             \\EFI\\stela\\choices.cfg keeps it off\n",
            fell.evidence
        )),
        (false, None) => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_controller_gone_or_not_reset_is_found_and_a_live_one_is_not() {
        let gone = "[ 1298.7] HOST DISK IO serial=..9610 reads read=207498\n\
                    [ 1298.8] HOST NVME RECOVERY command opcode=0x02 lba=100 passed its deadline; \
                    CSTS=0xffffffff: the controller is removed or fatally failed (CFS), reset at once\n";
        let found = fell_off(gone).unwrap();
        assert!(found.evidence.starts_with("HOST NVME RECOVERY command"));
        assert!(found.evidence.contains("CSTS=0xffffffff"));
        let failed = "[ 9.0] HOST NVME RECOVERY controller reset FAILED status=0x7: every command \
                      on this disk fails from now on\n";
        assert!(fell_off(failed).is_some());
        // A stuck command on a live controller that a reset brought back.
        let alive = "[ 1.0] HOST NVME RECOVERY abort unanswered for opcode=0x02; CSTS=0x00000001: \
                     resetting the controller (disable, enable, queues again)\n\
                     [ 2.0] HOST NVME RECOVERY controller reset done: 3 commands run again\n";
        assert_eq!(fell_off(alive), None);
        // The words elsewhere than a recovery line.
        assert_eq!(fell_off("GPU read CSTS=0xffffffff\n"), None);
    }

    #[test]
    fn the_line_says_why_and_how_to_keep_it() {
        assert_eq!(line(false, None), None);
        assert!(line(true, None).unwrap().contains("--nvme-apst-off"));
        let fell = FellOff {
            evidence: "HOST NVME RECOVERY controller reset FAILED status=0x7".into(),
        };
        let text = line(false, Some(&fell)).unwrap();
        assert!(text.contains("Only this start"), "{text}");
        assert!(text.contains("reset FAILED"), "{text}");
        assert!(text.contains("default_ps_max_latency_us=0"), "{text}");
        assert!(
            line(true, Some(&fell))
                .unwrap()
                .contains("(--nvme-apst-off)")
        );
    }
}
