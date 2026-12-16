//! A Broadcom BCM4350 (PCI 14e4:43a3, the Dell DW1820A among others) as a
//! FullMAC station kept connected to the `--wifi` network, experimental: no
//! such card has run here yet.
//!
//! The function is claimed with Bus Master sealed off until the chip is
//! proven quiescent ([`claim`]): by a Function Level Reset, else a
//! Secondary Bus Reset, as the other Wi-Fi functions are, else, where
//! neither PCI reset is offered, by the chip's own ChipCommon watchdog
//! reset with its ARM then held halted, as brcmfmac resets it (and as the
//! RTL8852CE is quiesced through its own registers). Then BAR0 (the 32 KiB register window) and BAR2 (the
//! chip's memory, brcmfmac's "BAR1") are mapped uncached, memory decoding
//! and Bus Master are turned on with every interrupt off (the station is
//! polled), and brcmfmac's bring-up runs: the chip recognised and reset
//! ([`station::attach`]), its image picked by its revision
//! ([`broadcom::Chip::firmware`]), the image downloaded and the firmware's
//! rings and interface set up ([`FullMac::start_reporting`]), all with
//! Linux's 2 s ioctl wait. The keeper ([`Station`]) then runs its commands
//! with every radio's 200 ms bound.
use super::super::{Error, NativeServices, ServiceError};
use super::{Claimed, Failure, Located, keep_error, map, unmastered, wifi_claim};
use crate::{
    Clock,
    bus::{
        dma::{DomainAllocator, memory::PageSource},
        mmio::{Mmio, owned::Mapping},
        pci::{
            Address, Bar, ConfigError, ConfigSpace, Function,
            owned::OwnedConfig,
            requester::preparation::{Attachment, PreparingRequester},
        },
    },
    firmware::{Requirement, Target},
    net::wifi::{
        broadcom::{
            self,
            keeper::Station,
            pcie::{self, Pcie},
            station::{self, FullMac},
        },
        network::Network,
    },
};
use alloc::{boxed::Box, format, rc::Rc, string::String, sync::Arc, vec::Vec};
use core::{any::Any, cell::RefCell, fmt};
use stela_driver_base::entropy::Entropy;

/// `BRCMF_PCIE_FW_UP_TIMEOUT`'s sibling for commands at bring-up: Linux
/// waits up to 2 s for each ioctl (`MSGBUF_IOCTL_RESP_TIMEOUT`).
const BRING_UP_COMMAND_US: u64 = 2_000_000;

/// What the station's claim keeps for the rest of the boot: its function,
/// BAR0's and BAR2's mappings, and the binding of its own domain.
pub type Custody = (RefCell<Function<OwnedConfig>>, Mapping, Mapping, Attachment);

/// Config space of the BCM4350's function: the claimed one, or the one
/// still under preparation while its own reset quiesces it.
pub trait ConfigAccess {
    fn read32(&mut self, offset: u16) -> Result<u32, ConfigError>;
    fn write32(&mut self, offset: u16, value: u32) -> Result<(), ConfigError>;
}

impl ConfigAccess for Rc<Custody> {
    fn read32(&mut self, offset: u16) -> Result<u32, ConfigError> {
        self.0.borrow_mut().config().read32(offset)
    }
    fn write32(&mut self, offset: u16, value: u32) -> Result<(), ConfigError> {
        self.0.borrow_mut().config().write32(offset, value)
    }
}

impl<C: ConfigSpace> ConfigAccess for &mut Function<C> {
    fn read32(&mut self, offset: u16) -> Result<u32, ConfigError> {
        self.config().read32(offset)
    }
    fn write32(&mut self, offset: u16, value: u32) -> Result<(), ConfigError> {
        self.config().write32(offset, value)
    }
}

/// The chip as the bring-up sees it: config space through `C`, BAR0 and,
/// once mapped, BAR2 through their uncached mappings.
pub struct ChipIo<C: ConfigAccess> {
    config: C,
    regs: Mmio,
    /// None while the claim quiesces the chip, which needs no TCM.
    tcm: Option<Mmio>,
    clock: Clock,
}

/// The claimed chip.
pub type Io = ChipIo<Rc<Custody>>;

impl<C: ConfigAccess> ChipIo<C> {
    fn reg(&self, offset: u32, width: usize) -> Result<usize, pcie::Error> {
        let at = offset as usize;
        if at
            .checked_add(width)
            .is_some_and(|end| end <= self.regs.len())
        {
            Ok(at)
        } else {
            Err(pcie::Error::Access {
                what: "BAR0",
                offset,
            })
        }
    }

    fn tcm(&self) -> Result<&Mmio, pcie::Error> {
        self.tcm.as_ref().ok_or(pcie::Error::Access {
            what: "BAR2 (TCM), not mapped yet",
            offset: 0,
        })
    }

    fn mem(&self, offset: u32, width: usize) -> Result<usize, pcie::Error> {
        self.tcm()?;
        let at = offset as usize;
        if at
            .checked_add(width)
            .is_some_and(|end| end <= self.tcm.as_ref().map_or(0, Mmio::len))
        {
            Ok(at)
        } else {
            Err(pcie::Error::Access {
                what: "BAR2 (TCM)",
                offset,
            })
        }
    }
}

impl<C: ConfigAccess> Pcie for ChipIo<C> {
    fn config_read32(&mut self, offset: u16) -> Result<u32, pcie::Error> {
        self.config.read32(offset).map_err(|_| pcie::Error::Access {
            what: "config space",
            offset: u32::from(offset),
        })
    }
    fn config_write32(&mut self, offset: u16, value: u32) -> Result<(), pcie::Error> {
        self.config
            .write32(offset, value)
            .map_err(|_| pcie::Error::Access {
                what: "config space",
                offset: u32::from(offset),
            })
    }
    fn reg_read32(&mut self, offset: u32) -> Result<u32, pcie::Error> {
        let at = self.reg(offset, 4)?;
        Ok(self.regs.read32(at))
    }
    fn reg_write32(&mut self, offset: u32, value: u32) -> Result<(), pcie::Error> {
        let at = self.reg(offset, 4)?;
        self.regs.write32(at, value);
        Ok(())
    }
    fn tcm_read8(&mut self, offset: u32) -> Result<u8, pcie::Error> {
        let at = self.mem(offset, 1)?;
        Ok(self.tcm()?.read8(at))
    }
    fn tcm_read16(&mut self, offset: u32) -> Result<u16, pcie::Error> {
        let at = self.mem(offset, 2)?;
        Ok(self.tcm()?.read16(at))
    }
    fn tcm_read32(&mut self, offset: u32) -> Result<u32, pcie::Error> {
        let at = self.mem(offset, 4)?;
        Ok(self.tcm()?.read32(at))
    }
    fn tcm_write16(&mut self, offset: u32, value: u16) -> Result<(), pcie::Error> {
        let at = self.mem(offset, 2)?;
        self.tcm()?.write16(at, value);
        Ok(())
    }
    fn tcm_write32(&mut self, offset: u32, value: u32) -> Result<(), pcie::Error> {
        let at = self.mem(offset, 4)?;
        self.tcm()?.write32(at, value);
        Ok(())
    }
    fn tcm_write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), pcie::Error> {
        let at = self.mem(offset, bytes.len())?;
        copy_in(self.tcm()?, at, bytes);
        Ok(())
    }
    fn tcm_read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), pcie::Error> {
        let at = self.mem(offset, bytes.len())?;
        copy_out(self.tcm()?, at, bytes);
        Ok(())
    }
    fn delay_us(&mut self, us: u64) {
        self.clock.delay(us);
    }
}

/// `memcpy_toio` into `window` at `at`: whole words where aligned, bytes at
/// the edges.
fn copy_in(window: &Mmio, mut at: usize, bytes: &[u8]) {
    let mut rest = bytes;
    while !at.is_multiple_of(4) && !rest.is_empty() {
        window.write8(at, rest[0]);
        (at, rest) = (at + 1, &rest[1..]);
    }
    let (words, tail) = rest.as_chunks::<4>();
    for word in words {
        window.write32(at, u32::from_le_bytes(*word));
        at += 4;
    }
    for &byte in tail {
        window.write8(at, byte);
        at += 1;
    }
}

/// `memcpy_fromio` from `window` at `at`, as [`copy_in`] copies.
fn copy_out(window: &Mmio, mut at: usize, bytes: &mut [u8]) {
    let mut i = 0;
    while !at.is_multiple_of(4) && i < bytes.len() {
        bytes[i] = window.read8(at);
        (at, i) = (at + 1, i + 1);
    }
    while i + 4 <= bytes.len() {
        bytes[i..i + 4].copy_from_slice(&window.read32(at).to_le_bytes());
        (at, i) = (at + 4, i + 4);
    }
    while i < bytes.len() {
        bytes[i] = window.read8(at);
        (at, i) = (at + 1, i + 1);
    }
}

/// A BCM4350 station kept connected to the network.
pub type Wifi = Station<Io, DomainAllocator<'static>>;

/// What the station needs of the machine around it.
pub struct Inputs {
    pub firmware: &'static dyn crate::firmware::Provider,
    pub pages: &'static dyn PageSource,
    pub clock: Clock,
    pub network: Network,
    /// The source of the station's handshake nonces.
    pub entropy: Arc<dyn Entropy>,
}

/// Why a BCM4350 did not become a station.
#[derive(Debug)]
pub enum BringUpError {
    /// The chip refused its recognition, reset or download, at the step
    /// the error names.
    Chip(pcie::Error),
    /// The chip's revision has no brcmfmac image.
    NoImage { revision: u32 },
    /// Setup did not write the image, or it failed its check.
    Firmware(&'static str, crate::firmware::Error),
    /// The firmware ran but its rings or interface did not come up, with
    /// what its console printed.
    Start(pcie::Error, Vec<String>),
}

impl fmt::Display for BringUpError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Chip(error) => write!(f, "BCM4350 bring-up: {error}"),
            Self::NoImage { revision } => {
                write!(f, "BCM4350 revision {revision} has no brcmfmac image")
            }
            Self::Firmware(name, error) => write!(
                f,
                "BCM4350 needs {name}, which setup writes for this card: {error}"
            ),
            Self::Start(error, console) => {
                write!(f, "BCM4350 firmware start: {error}")?;
                if !console.is_empty() {
                    write!(f, "; its console: {}", console.join(" | "))?;
                }
                Ok(())
            }
        }
    }
}

/// A BCM4350 whose station runs.
pub struct Up {
    pub station: Located<Wifi>,
    /// The boot log's line: the chip's revision, the image, the firmware's
    /// protocol, its MAC and its version.
    pub report: String,
    pub quiesced: wifi_claim::Quiesced,
    /// The claim's custody, kept for the rest of the boot.
    pub kept: Box<dyn Any>,
}

/// The firmware request for `name`, under the binding setup writes the
/// BCM4350's images with (`stela_loader` `select_broadcom_wifi`).
pub fn requirement(name: &str) -> Requirement<'_> {
    Requirement {
        name,
        target: Target {
            driver: "broadcom-wifi",
            hardware: "pci:14e4:43a3",
            revision: "linux-firmware",
            board: None,
        },
        minimum_bytes: 4,
    }
}

/// BAR `index` of `bars` mapped uncached, with its address and length.
#[expect(
    clippy::result_large_err,
    reason = "The shared error preserves exact source and cleanup causes without allocating on propagation."
)]
fn window(
    services: &dyn NativeServices,
    address: Address,
    bars: &[Option<Bar>; 6],
    index: usize,
) -> Result<(Mapping, u64, usize), Error> {
    let mapping = map(services, address, bars, index).map_err(Error::Native)?;
    let (base, bytes) = mapping
        .bytes()
        .and_then(|bytes| Ok((mapping.address(0, bytes)?, bytes)))
        .map_err(|error| Error::Native(ServiceError::Mapping(error)))?;
    Ok((mapping, base.as_ptr() as u64, bytes))
}

/// The chip's own quiescence, under the seal (Bus Master clear since the
/// mount parked the function): brcmfmac's `brcmf_chip_attach` over BAR0,
/// which recognises the chip, holds its ARM halted, resets every core by
/// the ChipCommon watchdog with ASPM off, restores the PCIE2 core's config
/// and holds the ARM halted again ([`pcie::attach_chip`]). The BAR0
/// mapping is kept for the attach.
fn chip_watchdog(
    services: &dyn NativeServices,
    address: Address,
    clock: Clock,
    preparing: &mut PreparingRequester,
    regs: &mut Option<Mapping>,
) -> Result<(), String> {
    let bars = preparing
        .function_mut()
        .bars()
        .map_err(|error| format!("{}", Error::from(error)))?;
    let (mapping, base, bytes) =
        window(services, address, &bars, 0).map_err(|error| format!("BAR0: {error}"))?;
    // SAFETY: the mount mapped BAR0 uncached for this driver alone, `bytes`
    // long; `mapping` lives through this use and is then kept in `regs`.
    let registers = unsafe { Mmio::new(base, bytes) };
    *regs = Some(mapping);
    let mut io = ChipIo {
        config: preparing.function_mut(),
        regs: registers,
        tcm: None,
        clock,
    };
    pcie::attach_chip(&mut io, broadcom::Chip::Bcm4350.chip_id())
        .map(|_| ())
        .map_err(|error| format!("{error}"))
}

/// Claim the BCM4350 at `address` through the mount's cold preparation:
/// quiesced by a Function Level Reset, else a Secondary Bus Reset, else its
/// own chip watchdog ([`wifi_claim::quiesce_or_own`]); only then is its
/// quiescence acknowledged, its own domain bound and its seal released. A
/// function none of the three quiesces keeps its preparation and the seal.
/// Returns the claim and, after the chip's own reset, its BAR0 mapping.
#[expect(
    clippy::result_large_err,
    reason = "The shared error preserves exact source and cleanup causes without allocating on propagation."
)]
fn claim(
    services: &dyn NativeServices,
    address: Address,
    clock: Clock,
) -> Result<(Claimed, Option<Mapping>), Failure> {
    let minimum = services
        .minimum_delay()
        .map_err(|error| (Error::Native(error), None))?;
    let mut preparing = services
        .prepare_requester(address)
        .map_err(|error| (Error::Native(error), None))?;
    let mut regs = None;
    let quiesced = match wifi_claim::quiesce_or_own(
        &mut preparing,
        wifi_claim::Chip::Bcm4350,
        minimum.as_ref(),
        |preparing| chip_watchdog(services, address, clock, preparing, &mut regs),
    ) {
        Ok(quiesced) => quiesced,
        Err(error) => {
            return Err(keep_error(
                Error::WifiClaim(wifi_claim::Chip::Bcm4350, error),
                (preparing, regs),
            ));
        }
    };
    let bars = match preparing.function_mut().bars() {
        Ok(bars) => bars,
        Err(error) => return Err(keep_error(error, (preparing, regs))),
    };
    // SAFETY: `PreparingRequester::acknowledge_quiescence`'s contract, as
    // `claim_quiesced` gives it for a PCI reset, and for the chip's own:
    // - Engine stop and submission exclusion: Bus Master has been clear
    //   since the mount parked the function, and the seal has kept it so,
    //   so nothing the chip ran reached memory. Then either a Function
    //   Level or Secondary Bus Reset returned the function to its power-on
    //   state, or, where neither is offered, the ChipCommon watchdog reset
    //   every core of the chip (its PCIe DMA engines and the ARM running
    //   its firmware among them) and the ARM was left halted, so no
    //   firmware runs and no engine is programmed until this driver
    //   downloads and releases it. The function then answered as the same
    //   stopped function (`requester::validate_stopped`).
    // - Firmware, IRQ and worker users retired, bypass and peer traffic,
    //   BARs and backing kept: as in `claim_quiesced`; the BAR0 mapping the
    //   chip's reset used is register access only and is kept with the
    //   claim.
    let bound = match unsafe { preparing.acknowledge_quiescence() }.finalize() {
        Ok(bound) => bound,
        Err(failure) => {
            return Err((
                Error::Preparation(failure.error),
                Some(Box::new((failure, regs))),
            ));
        }
    };
    let domain = bound.attachment.domain();
    Ok((
        Claimed {
            function: bound.requester.into_function(),
            domain,
            attachment: bound.attachment,
            bars,
            quiesced,
        },
        regs,
    ))
}

/// Attach the BCM4350 at `address` as a station kept connected to
/// `inputs.network`. Every failure after the claim clears Bus Master again
/// and keeps whatever DMA could still reach.
///
/// # Safety
/// As for [`super::tg3`].
#[allow(
    clippy::result_large_err,
    reason = "a failed attach hands back the owners that must outlive the device"
)]
pub(in crate::probe) unsafe fn attach(
    services: &dyn NativeServices,
    address: Address,
    inputs: Inputs,
) -> Result<Up, Failure> {
    let (
        Claimed {
            mut function,
            domain,
            attachment,
            bars,
            quiesced,
        },
        regs,
    ) = claim(services, address, inputs.clock)?;
    let regs = match regs {
        Some(mapping) => mapping
            .bytes()
            .and_then(|bytes| Ok((mapping.address(0, bytes)?.as_ptr() as u64, bytes)))
            .map(|(base, bytes)| (mapping, base, bytes))
            .map_err(|error| Error::Native(ServiceError::Mapping(error))),
        None => window(services, address, &bars, 0),
    };
    let (regs, regs_base, regs_bytes) = match regs {
        Ok(window) => window,
        Err(error) => return Err(keep_error(error, (function, domain, attachment))),
    };
    let (tcm, tcm_base, tcm_bytes) = match window(services, address, &bars, 2) {
        Ok(window) => window,
        Err(error) => return Err(keep_error(error, (function, domain, attachment, regs))),
    };
    // Polled: memory decoding and Bus Master on, INTx, MSI and MSI-X off.
    if let Err(error) = function.enable_polled() {
        let error = unmastered(&mut function, error.into());
        return Err(keep_error(error, (function, domain, attachment, regs, tcm)));
    }
    let custody: Rc<Custody> = Rc::new((RefCell::new(function), regs, tcm, attachment));
    let kept = || Box::new((custody.clone(), domain.clone())) as Box<dyn Any>;
    // SAFETY: the mount mapped BAR0 and BAR2 uncached for this driver
    // alone, `regs_bytes` and `tcm_bytes` long, and `custody` keeps both
    // mappings for as long as `Io` and the kept owner live.
    let (regs_window, tcm_window) = unsafe {
        (
            Mmio::new(regs_base, regs_bytes),
            Mmio::new(tcm_base, tcm_bytes),
        )
    };
    let mut io = Io {
        config: custody.clone(),
        regs: regs_window,
        tcm: Some(tcm_window),
        clock: inputs.clock,
    };
    let fail = |error: BringUpError| {
        let error = unmastered(
            &mut custody.0.borrow_mut(),
            Error::BroadcomWifi(Box::new(error)),
        );
        (error, Some(kept()))
    };
    let chip = match station::attach(&mut io, broadcom::Chip::Bcm4350.chip_id()) {
        Ok(chip) => chip,
        Err(error) => return Err(fail(BringUpError::Chip(error))),
    };
    let revision = chip.id.revision;
    let Some(name) = broadcom::Chip::Bcm4350.firmware(revision) else {
        return Err(fail(BringUpError::NoImage { revision }));
    };
    let image = match inputs.firmware.load(requirement(name)) {
        Ok(image) => image.bytes(),
        Err(error) => return Err(fail(BringUpError::Firmware(name, error))),
    };
    // SAFETY: the claim finalized this requester's own domain and bound it
    // (`claim`), whose binding `custody` keeps; `pages` is the
    // mount's coherent page source. brcmfmac's DMA mask is 64 bits.
    let mut allocator = unsafe { DomainAllocator::new(inputs.pages, domain.clone(), u64::MAX) };
    let fullmac = match FullMac::start_reporting(
        io,
        &mut allocator,
        chip,
        image,
        None,
        BRING_UP_COMMAND_US,
    ) {
        Ok(fullmac) => fullmac,
        Err((error, console)) => {
            // The firmware may still reach the rings: their memory stays.
            let (error, kept) = fail(BringUpError::Start(error, console));
            return Err((error, Some(Box::new((kept, allocator)) as Box<dyn Any>)));
        }
    };
    let mac = fullmac.identity.mac;
    let report = format!(
        "BCM4350 rev {revision}, image {name}, firmware up (shared area protocol {}), MAC {:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}, firmware {} (experimental)",
        fullmac.msgbuf.shared.version,
        mac[0],
        mac[1],
        mac[2],
        mac[3],
        mac[4],
        mac[5],
        fullmac.identity.version,
    );
    let station = Station::keep(
        fullmac,
        allocator,
        inputs.network,
        inputs.entropy,
        inputs.clock,
    );
    Ok(Up {
        station: Located {
            location: format!("{address}"),
            link: station,
        },
        report,
        quiesced,
        kept: kept(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tcm_copies_round_trip_at_any_alignment() {
        let mut memory = alloc::vec![0u32; 64];
        // SAFETY: the window is this test's own heap memory, 256 bytes.
        let window = unsafe { Mmio::new(memory.as_mut_ptr() as u64, 256) };
        let image: Vec<u8> = (0..=100u8).collect();
        for at in [0, 1, 2, 3, 7, 64] {
            copy_in(&window, at, &image);
            let mut back = alloc::vec![0u8; image.len()];
            copy_out(&window, at, &mut back);
            assert_eq!(back, image, "at {at}");
        }
        copy_in(&window, 4, &[1, 2, 3, 4]);
        assert_eq!(window.read32(4), 0x0403_0201);
    }

    /// The config space of a function under preparation, for the chip's
    /// own reset: it answers whatever was written.
    struct Words([u32; 64]);

    impl ConfigAccess for Words {
        fn read32(&mut self, offset: u16) -> Result<u32, ConfigError> {
            Ok(self.0[usize::from(offset / 4)])
        }
        fn write32(&mut self, offset: u16, value: u32) -> Result<(), ConfigError> {
            self.0[usize::from(offset / 4)] = value;
            Ok(())
        }
    }

    /// While the claim quiesces the chip through its own watchdog, BAR0
    /// and config space reach the chip and BAR2, not mapped yet, refuses
    /// every access rather than touching memory.
    #[test]
    fn the_chips_own_reset_reaches_bar0_and_config_and_never_the_tcm() {
        let mut memory = alloc::vec![0u32; 64];
        memory[0] = 0x2235_4350;
        // SAFETY: the window is this test's own heap memory, 256 bytes.
        let regs = unsafe { Mmio::new(memory.as_mut_ptr() as u64, 256) };
        let mut io = ChipIo {
            config: Words([0; 64]),
            regs,
            tcm: None,
            clock: Clock {
                ticks_per_microsecond: 1,
            },
        };
        io.config_write32(pcie::CFG_BAR0_WINDOW, 0x1800_0000)
            .unwrap();
        assert_eq!(io.config_read32(pcie::CFG_BAR0_WINDOW), Ok(0x1800_0000));
        assert_eq!(io.reg_read32(0), Ok(0x2235_4350));
        assert!(matches!(
            io.reg_read32(256),
            Err(pcie::Error::Access { what: "BAR0", .. })
        ));
        for result in [
            io.tcm_read32(0).map(|_| ()),
            io.tcm_write32(0, 1),
            io.tcm_write(0, &[1, 2, 3]),
        ] {
            assert!(matches!(
                result,
                Err(pcie::Error::Access {
                    what: "BAR2 (TCM), not mapped yet",
                    ..
                })
            ));
        }
    }

    #[test]
    fn the_firmware_request_is_setups_binding() {
        let request = requirement("brcm/brcmfmac4350-pcie.bin");
        assert_eq!(request.name, "brcm/brcmfmac4350-pcie.bin");
        assert_eq!(
            (
                request.target.driver,
                request.target.hardware,
                request.target.revision
            ),
            ("broadcom-wifi", "pci:14e4:43a3", "linux-firmware")
        );
    }
}
