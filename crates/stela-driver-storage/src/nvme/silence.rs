// SPDX-License-Identifier: GPL-2.0-only
//! A controller whose registers read all ones right after CC.EN was cleared.
//! Linux's `nvme_wait_ready` takes that reading as a removed controller, and
//! for the drives it lists (`NVME_QUIRK_DELAY_BEFORE_CHK_RDY`) reads CSTS
//! only after a delay. A Toshiba THNSN5512GPUK (1179:0115) in a Dell XPS 15
//! 9560 is on no such list and read so within 55 ms of its start. Here a
//! function that still answers in PCI configuration space gets Linux's delay
//! with its registers left alone, then its ready timeout; one that does not
//! is gone at once, as before.
use super::*;
use crate::block::Expired;

/// How often the function's configuration space, and after the delay its
/// CSTS, is looked at.
const LOOK_US: u64 = 50_000;

pub(super) const GONE: &str = "NVMe controller disable: its registers read all ones and the \
                               drive no longer answers in PCI configuration space";
pub(super) const STAYED_SILENT: &str = "NVMe controller disable: its registers stayed all ones, \
                                        or it never read stopped again, though the drive answers \
                                        in PCI configuration space; nothing was written to it";

/// A silence that ended: how long after it was first seen the controller
/// read stopped, and what the function's configuration space said when it
/// began and when it ended.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Silence {
    pub lasted_us: u64,
    pub first: LinkEnd,
    pub last: LinkEnd,
}

impl core::fmt::Display for Silence {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(
            f,
            "NVMe registers read all ones right after the controller was told to stop; it read \
             stopped {} ms later and was started;",
            self.lasted_us / 1000
        )?;
        for (name, value) in configuration(&self.first, &self.last) {
            write!(f, " {name}={value:#x}")?;
        }
        Ok(())
    }
}

/// What the log keeps of the function's configuration space, by name: the
/// Vendor ID, Command (bit 2 is Bus Master), PM Control/Status, the link and
/// AER's error status last read, and the Link Status first read.
fn configuration(first: &LinkEnd, last: &LinkEnd) -> Vec<(&'static str, u32)> {
    let mut registers = alloc::vec![("vendor", u32::from(last.vendor))];
    if last.answers() {
        registers.push(("command", u32::from(last.command)));
        if let Some(power) = last.power {
            registers.push(("pmcsr", u32::from(power)));
        }
        if let Some(express) = last.express {
            registers.push(("device-status", u32::from(express.device_status)));
            registers.push(("link-control", u32::from(express.link_control)));
            registers.push(("link-status", u32::from(express.link_status)));
        }
        if let Some([uncorrectable, correctable, _]) = last.aer {
            registers.push(("aer-uncorrectable", uncorrectable));
            registers.push(("aer-correctable", correctable));
        }
    }
    if let Some(express) = first.express {
        registers.push(("first-link-status", u32::from(express.link_status)));
    }
    registers
}

/// Wait out the all-ones registers of `controller`, which was just told to
/// stop: Linux's 2.3 s without touching them, then its ready timeout reading
/// CSTS, as long as `link` finds the function in configuration space. Only a
/// controller that reads stopped again, as [`stopped`] tells, is success:
/// every other end is an error that names what was read, before any queue,
/// bus mastering or command, so a drive in an unknown state is never used.
/// Waits: only at attach. A passed device start budget ends it early.
pub(super) fn outlast(
    controller: &Controller,
    mut link: impl FnMut() -> Result<LinkEnd, ConfigError>,
) -> Result<Silence, BlockError> {
    let clock = controller.clock;
    let delay = clock.deadline(quirks::READY_CHECK_DELAY_US);
    let limit = clock.deadline(quirks::READY_CHECK_DELAY_US + controller.ready_timeout_us);
    let elapsed = || clock.try_elapsed_us(limit.started()).unwrap_or(0);
    let first = link()?;
    let mut last = first;
    let mut status = REMOVED;
    let step = loop {
        if !last.answers() {
            break GONE;
        }
        // Looked at before the registers, whose last reading then counts.
        let over = limit.passed();
        if delay.passed() {
            status = controller.registers.read32(STATUS)?;
            if status != REMOVED && stopped(controller, status)? {
                return Ok(Silence {
                    lasted_us: elapsed(),
                    first,
                    last,
                });
            }
        }
        if over {
            break STAYED_SILENT;
        }
        clock.wait(LOOK_US, || false);
        last = link()?;
    };
    let mut registers = alloc::vec![("CSTS", status)];
    registers.extend(configuration(&first, &last));
    Err(BlockError::Expired(Box::new(Expired {
        step,
        waited_us: elapsed(),
        registers,
    })))
}

/// Whether a controller back from its silence, its CSTS `status`, is the one
/// that was stopped, and stopped: CSTS.RDY and CSTS.CFS clear, CC.EN still
/// clear, and CAP as [`Controller::stop`] took it, by the doorbell stride,
/// the ready timeout and the NVM command set.
fn stopped(controller: &Controller, status: u32) -> Result<bool, BlockError> {
    if status & (READY | FATAL) != 0 || controller.registers.read32(CONFIGURATION)? & ENABLE != 0 {
        return Ok(false);
    }
    let capabilities = controller.registers.read64(CAPABILITIES)?;
    Ok(capabilities != u64::MAX
        && capabilities >> 37 & 1 != 0
        && 4usize << (capabilities >> 32 & 0xf) == controller.doorbell_stride
        && ready_wait_us(capabilities >> 24 & 0xff) == controller.ready_timeout_us)
}
