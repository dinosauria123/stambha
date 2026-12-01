// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright (C) 2005-2014, 2018-2026 Intel Corporation
// Copyright (C) 2013-2015 Intel Mobile Communications GmbH
// Copyright (C) 2016-2017 Intel Deutschland GmbH
//! One claimed Intel Wi-Fi function taken from its registers to ROM boot, as
//! `iwl_pci_probe` identifies it from CSR_HW_REV and CSR_HW_RF_ID, wakes it,
//! loads its firmware and `iwl_trans_pcie_gen2_start_fw` starts it, then
//! handed to the polled bring-up.
use super::{
    boot::{self, BootIo, ProductResetPolicy, RomBoot},
    firmware::{self, Family},
    identity::{self, IdentityError, Observed, Profile, StageError},
    link::{Inputs, Phase, Station, Wifi},
    platform::{self, Observations},
    power::{self, ManagementSession, Power},
    radio::bios::service::{BiosIo, DmiIdentity},
};
use crate::{
    Clock, Mac,
    bus::dma::{mapping::DmaDomain, memory::PageSource},
    firmware::{ErrorKind, Provider},
};
use alloc::{format, string::String, sync::Arc};
use core::fmt;

/// CSR_HW_REV.
const HW_REV: u32 = 0x28;
/// CSR_HW_RF_ID.
const HW_RF_ID: u32 = 0x9c;

/// The function's PCI identity from its configuration space.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pci {
    pub vendor: u16,
    pub device: u16,
    pub subsystem_vendor: u16,
    pub subsystem_device: u16,
    pub revision: u8,
    /// PCI_EXP_LNKSTA's current speed.
    pub link_speed: u8,
    /// Whether the function's first MSI-X vector wakes the core that looks
    /// for its frames.
    pub vector: bool,
}

/// Why the function did not reach ROM boot.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum AttachError {
    /// The handoff carries no regulatory database, so nothing may scan.
    NoRegulatoryDatabase,
    /// This build reads no ACPI namespace, which iwlwifi's platform
    /// configuration comes from.
    NoNamespace,
    Register(power::AccessError),
    Identity(IdentityError),
    Power(power::Error),
    /// The handoff carries no firmware image `name` for `family`.
    NoPinnedFirmware {
        family: Family,
        name: &'static str,
    },
    Resource {
        name: &'static str,
        kind: ErrorKind,
    },
    Firmware {
        name: &'static str,
        error: firmware::Error,
    },
    Step(String),
    Boot(boot::Error),
    BringUp(String),
}

impl fmt::Display for AttachError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NoPinnedFirmware { family, name } => {
                write!(f, "no pinned firmware for {family:?} ({name})")
            }
            error => write!(f, "{error:?}"),
        }
    }
}

/// Maximum time spent waiting during `attach()` for ROM boot (ALIVE 2s), PNVM
/// (250ms), and `NVM_GET_INFO` so `Link::mac()` already returns the station's
/// hardware unicast MAC address when `GuestNetwork::open` builds USB ECM.
const ADDRESS_TIMEOUT_US: u64 = 5_000_000;

fn wait_for_address(
    clock: Clock,
    timeout_us: u64,
    mut step: impl FnMut() -> (Mac, Phase, Option<String>),
) -> Result<Mac, AttachError> {
    let deadline = clock.deadline(timeout_us);
    loop {
        let (address, phase, error) = step();
        if let Some(error) = error {
            return Err(AttachError::BringUp(error));
        }
        if address.0 != [0; 6] {
            return Ok(address);
        }
        if phase == Phase::Failed {
            return Err(AttachError::BringUp(
                "bring-up failed before NVM address".into(),
            ));
        }
        if deadline.passed() {
            return Err(AttachError::BringUp(
                "timed out waiting for NVM MAC address".into(),
            ));
        }
        core::hint::spin_loop();
    }
}

/// The RX buffer count `iwl_trans_get_num_rbds` gives each family's HE
/// radio, within what the ROM boot's context accepts.
fn receive_entries(family: Family) -> u16 {
    match family {
        Family::Ax200 => 2048,
        _ => 1024,
    }
}

/// Identify, wake and ROM-boot the function `io` reaches, then hand it to
/// [`Wifi`].
///
/// # Safety
/// `io` reaches the BAR0 of the claimed, stopped function `pci` describes,
/// with memory decoding and bus mastering on and its interrupts off;
/// `domain` isolates its requester; and [`Wifi::new`]'s contract holds for
/// `inputs`.
pub unsafe fn attach<Q: BootIo, B: BiosIo>(
    mut io: Q,
    pci: Pci,
    domain: Arc<dyn DmaDomain>,
    mut inputs: Inputs<B>,
) -> Result<Station<Q, B>, AttachError> {
    let hardware_revision = io.read32(HW_REV).map_err(AttachError::Register)?;
    let radio_id = io.read32(HW_RF_ID).map_err(AttachError::Register)?;
    let (family, _) =
        identity::device(pci.device).ok_or(AttachError::Identity(IdentityError::UnsupportedPci))?;
    let silicon = power::read_silicon(
        &mut io,
        family,
        identity::bisr_workaround(pci.device),
        identity::cnvi_bring_up(pci.device),
        ManagementSession::NotConnected,
    )
    .map_err(AttachError::Power)?;
    let mut profile = Profile::select(Observed {
        vendor: pci.vendor,
        device: pci.device,
        subsystem_vendor: pci.subsystem_vendor,
        subsystem_device: pci.subsystem_device,
        pci_revision: pci.revision,
        link_speed: pci.link_speed,
        hardware_revision,
        radio_id,
        silicon,
    })
    .map_err(AttachError::Identity)?;
    // A system without an SMBIOS identity is on no vendor's list.
    if let Ok(DmiIdentity {
        system_vendor: Some(vendor),
        ..
    }) = inputs.bios.dmi_identity()
    {
        profile = profile.with_system_vendor(&vendor);
    }
    let cnvi = profile.cnvi_bring_up();
    // SAFETY: the caller's contract is RomBoot's.
    let boot = unsafe {
        start(
            io,
            profile,
            pci.vector,
            domain,
            receive_entries(family),
            inputs.firmware,
            inputs.observations,
            inputs.pages,
        )
    }?;
    // On the CNVi bring-up alone, wait until ALIVE + PNVM + NVM_GET_INFO
    // complete so `Link::mac()` returns the real station MAC address
    // immediately after `attach()`; every other device starts as before.
    let clock = inputs.clock;
    // SAFETY: forwarded from the caller.
    let mut station = unsafe { Wifi::new(boot, inputs) };
    if !cnvi {
        return Ok(station);
    }
    wait_for_address(clock, ADDRESS_TIMEOUT_US, || {
        let wifi = station.radio_mut();
        let phase = wifi.poll();
        (
            wifi.address(),
            phase,
            wifi.error().map(|error| format!("{error:?}")),
        )
    })?;
    Ok(station)
}

/// Stage `profile`'s firmware, wake the function and ROM-boot it.
///
/// # Safety
/// [`attach`]'s contract, with `io` alone in reaching the stopped function.
#[expect(clippy::too_many_arguments, reason = "each is one input of the boot")]
pub(super) unsafe fn start<Q: BootIo>(
    io: Q,
    profile: Profile,
    vector: bool,
    domain: Arc<dyn DmaDomain>,
    entries: u16,
    firmware: &'static dyn Provider,
    observations: Observations,
    pages: &'static dyn PageSource,
) -> Result<RomBoot<'static, Q>, AttachError> {
    let family = profile.family();
    let staged = identity::stage(&profile, firmware).map_err(|error| match error {
        StageError::Resource { request, error } if error.kind == ErrorKind::Missing => {
            AttachError::NoPinnedFirmware {
                family,
                name: request.name,
            }
        }
        StageError::Resource { request, error } => AttachError::Resource {
            name: request.name,
            kind: error.kind,
        },
        StageError::Firmware { request, error } => AttachError::Firmware {
            name: request.name,
            error,
        },
    })?;
    let mut power = Power::new(io, profile);
    if vector {
        power = power.with_vector();
    }
    power
        .wake(ManagementSession::NotConnected)
        .map_err(AttachError::Power)?;
    match family {
        // SAFETY: the caller's contract is RomBoot's.
        Family::Ax200 => unsafe { RomBoot::start(power, staged, pages, Some(domain), entries) },
        _ => {
            let step = platform::load_step(observations.step, firmware)
                .map_err(|error| AttachError::Step(format!("{error:?}")))?;
            // SAFETY: as above; no CSME session is attached to the function.
            unsafe {
                RomBoot::start_ax210(
                    power,
                    staged,
                    step,
                    pages,
                    Some(domain),
                    entries,
                    ProductResetPolicy::NoIwlmei,
                )
            }
        }
    }
    .map_err(AttachError::Boot)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn attach_waits_for_non_zero_nvm_mac_address_across_boot_polls() {
        let clock = Clock {
            ticks_per_microsecond: 1,
        };
        let mut polls = 0;
        let mac = wait_for_address(clock, 1_000_000, || {
            polls += 1;
            if polls < 4 {
                (Mac([0; 6]), Phase::Booting, None)
            } else {
                (
                    Mac([0x02, 0x11, 0x22, 0x33, 0x44, 0x55]),
                    Phase::Booting,
                    None,
                )
            }
        })
        .unwrap();
        assert_eq!(polls, 4);
        assert_eq!(mac, Mac([0x02, 0x11, 0x22, 0x33, 0x44, 0x55]));
    }

    #[test]
    fn attach_returns_bring_up_error_if_firmware_fails_before_nvm_address() {
        let clock = Clock {
            ticks_per_microsecond: 1,
        };
        let mut polls = 0;
        let result = wait_for_address(clock, 1_000_000, || {
            polls += 1;
            if polls == 1 {
                (Mac([0; 6]), Phase::Booting, None)
            } else {
                (
                    Mac([0; 6]),
                    Phase::Failed,
                    Some("Timeout(\"ALIVE\")".into()),
                )
            }
        });
        assert_eq!(
            result,
            Err(AttachError::BringUp("Timeout(\"ALIVE\")".into()))
        );
    }

    #[test]
    fn attach_times_out_if_nvm_mac_address_never_arrives() {
        let clock = Clock {
            ticks_per_microsecond: 1,
        };
        let result = wait_for_address(clock, 0, || (Mac([0; 6]), Phase::Booting, None));
        assert_eq!(
            result,
            Err(AttachError::BringUp(
                "timed out waiting for NVM MAC address".into()
            ))
        );
    }
}
