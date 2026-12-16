// SPDX-License-Identifier: ISC
// Copyright (c) 2014 Broadcom Corporation
//! The PCIe bring-up of a Broadcom FullMAC chip, as brcmfmac's `pcie.c`
//! does it: the backplane reached through the BAR0 window
//! (`brcmf_pcie_buscore_*`), the chip recognised and held passive, the
//! watchdog reset with ASPM off (`brcmf_pcie_reset_device`), the BAR1 window
//! sizing fix (`brcmf_pcie_attach`), the firmware (and NVRAM, when there is
//! one) copied into the ARM's TCM, the ARM released at the image's reset
//! vector, and the shared area the firmware announces in the last word of
//! its RAM read (`brcmf_pcie_download_fw_nvram`,
//! `brcmf_pcie_init_share_ram_info`, `pcie.c:1599-1785`).
//!
//! BAR0 ("regs", 32 KiB) is the register window; BAR2 ("tcm", brcmfmac's
//! "BAR1") maps the chip's memory directly.
use super::{
    chip::{self, Chip},
    erom::{self, Backplane, Core},
};
use core::fmt;

/// `BRCMF_PCIE_BAR0_WINDOW`: the backplane address BAR0's first 4 KiB show.
pub const CFG_BAR0_WINDOW: u16 = 0x80;
const BAR0_REG_SIZE: u32 = 0x1000;
/// `BRCMF_PCIE_REG_LINK_STATUS_CTRL` and its ASPM field.
const CFG_LINK_STATUS_CTRL: u16 = 0xBC;
const LINK_STATUS_CTRL_ASPM_ENAB: u32 = 3;
/// `BRCMF_PCIE_REG_SBMBX`: the host-to-device mailbox interrupt.
pub const CFG_SBMBX: u16 = 0x98;
/// The config registers `brcmf_pcie_reset_device` rewrites through the
/// PCIE2 core after the watchdog on PCIE2 revisions up to 13.
const RESET_CFG_OFFSETS: [u32; 11] = [
    0x4, 0x4C, 0x58, 0x5C, 0x60, 0x64, 0xDC, 0x228, 0x248, 0x4E0, 0x4F4,
];
/// PCIE2 core registers (`pcie.c:184-196`).
pub const PCIE2_INTMASK: u32 = 0x24;
pub const PCIE2_MAILBOXINT: u32 = 0x48;
pub const PCIE2_MAILBOXMASK: u32 = 0x4C;
pub const PCIE2_CONFIGADDR: u32 = 0x120;
pub const PCIE2_CONFIGDATA: u32 = 0x124;
pub const PCIE2_H2D_MAILBOX_0: u32 = 0x140;
pub const PCIE2_H2D_MAILBOX_1: u32 = 0x144;
/// The same on PCIE2 revisions 64 and later (`brcmf_reginfo_64`).
const PCIE2_64_MAILBOXINT: u32 = 0xC30;
/// ChipCommon `watchdog` (`chipcregs`, offset 0x80).
const CC_WATCHDOG: u32 = 0x80;
/// `BRCMF_PCIE_FW_UP_TIMEOUT` polled every 50 ms.
const FW_UP_POLLS: u32 = 5000 / 50;
const FW_UP_POLL_US: u64 = 50_000;
/// `BRCMF_RAMSIZE_MAGIC` ("SMAR") at `BRCMF_RAMSIZE_OFFSET`.
const RAMSIZE_MAGIC: u32 = 0x534d_4152;
const RAMSIZE_OFFSET: usize = 0x6c;

/// The shared area (`pcie.c:242-276`).
const SHARED_VERSION_MASK: u32 = 0x00FF;
const MIN_SHARED_VERSION: u8 = 5;
const MAX_SHARED_VERSION: u8 = 7;
pub const SHARED_DMA_INDEX: u32 = 0x10000;
pub const SHARED_DMA_2B_IDX: u32 = 0x100000;
pub const SHARED_HOSTRDY_DB1: u32 = 0x1000_0000;
const SHARED_MAX_RXBUFPOST_OFFSET: u32 = 34;
const SHARED_RX_DATAOFFSET_OFFSET: u32 = 36;
const SHARED_CONSOLE_ADDR_OFFSET: u32 = 20;
const SHARED_HTOD_MB_DATA_ADDR_OFFSET: u32 = 40;
const SHARED_DTOH_MB_DATA_ADDR_OFFSET: u32 = 44;
const SHARED_RING_INFO_ADDR_OFFSET: u32 = 48;
const DEF_MAX_RXBUFPOST: u16 = 255;
const CONSOLE_BUFADDR_OFFSET: u32 = 8;
const CONSOLE_BUFSIZE_OFFSET: u32 = 12;

/// The PCI function: its config space, BAR0's register window and BAR2's
/// memory, each access exact, plus delays.
pub trait Pcie {
    fn config_read32(&mut self, offset: u16) -> Result<u32, Error>;
    fn config_write32(&mut self, offset: u16, value: u32) -> Result<(), Error>;
    /// BAR0 at `offset` (below 32 KiB).
    fn reg_read32(&mut self, offset: u32) -> Result<u32, Error>;
    fn reg_write32(&mut self, offset: u32, value: u32) -> Result<(), Error>;
    /// The chip's memory through BAR2 at `offset`.
    fn tcm_read8(&mut self, offset: u32) -> Result<u8, Error>;
    fn tcm_read16(&mut self, offset: u32) -> Result<u16, Error>;
    fn tcm_read32(&mut self, offset: u32) -> Result<u32, Error>;
    fn tcm_write16(&mut self, offset: u32, value: u16) -> Result<(), Error>;
    fn tcm_write32(&mut self, offset: u32, value: u32) -> Result<(), Error>;
    /// `memcpy_toio` of `bytes` at `offset`.
    fn tcm_write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Error>;
    /// `memcpy_fromio` into `bytes` from `offset`.
    fn tcm_read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Error>;
    fn delay_us(&mut self, us: u64);
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Error {
    /// A BAR or config access failed or fell outside its window.
    Access { what: &'static str, offset: u32 },
    /// The backplane or its cores refused, as [`erom::Error`] says.
    Chip(erom::Error),
    /// The PCI ID's chip is not the one ChipCommon names.
    WrongChip { expected: u32, found: u32 },
    /// The chip's revision has no image.
    NoImage { revision: u32 },
    /// The image does not fit the RAM or has no reset vector.
    Image(&'static str),
    /// The firmware never wrote its shared-area address
    /// (`FW failed to initialize`).
    FirmwareSilent,
    /// The firmware's shared-area address is outside its RAM.
    SharedAddress(u32),
    /// The shared area's protocol version is outside 5 to 7.
    SharedVersion(u8),
    /// A message ring could not be set up or broke its format.
    Ring(&'static str),
    /// The firmware answered a command with an error, or not in time.
    Firmware(&'static str),
    /// The firmware refused `command` (an iovar name or a command's) with
    /// a negative status (a `BCME_*` code).
    Refused { command: &'static str, status: i16 },
}

impl From<erom::Error> for Error {
    fn from(error: erom::Error) -> Self {
        Self::Chip(error)
    }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Access { what, offset } => write!(f, "{what} access at {offset:#x} failed"),
            Self::Chip(erom::Error::ReadFailed) => {
                f.write_str("the chip ID reads all ones (the BAR0 window is dead)")
            }
            Self::Chip(erom::Error::NotAxi) => f.write_str("the chip's backplane is not AXI"),
            Self::Chip(erom::Error::Erom(why)) => write!(f, "chip: {why}"),
            Self::Chip(erom::Error::Window) => f.write_str("the backplane window failed"),
            Self::WrongChip { expected, found } => {
                write!(f, "ChipCommon names chip {found:#x}, not {expected:#x}")
            }
            Self::NoImage { revision } => write!(f, "no firmware image for revision {revision}"),
            Self::Image(why) => write!(f, "firmware image: {why}"),
            Self::FirmwareSilent => f.write_str(
                "the firmware did not announce its shared area within 5 s (it did not start)",
            ),
            Self::SharedAddress(address) => {
                write!(
                    f,
                    "the firmware's shared area {address:#x} is outside its RAM"
                )
            }
            Self::SharedVersion(version) => {
                write!(f, "the firmware speaks PCIe protocol {version}, not 5 to 7")
            }
            Self::Ring(why) => write!(f, "message rings: {why}"),
            Self::Firmware(why) => write!(f, "firmware: {why}"),
            Self::Refused { command, status } => {
                write!(f, "the firmware refused {command} (status {status})")
            }
        }
    }
}

/// The backplane through BAR0's window: the window moved to the address's
/// 4 KiB page before every access, as `brcmf_pcie_buscore_prep_addr` does.
pub struct Window<'a, P: Pcie + ?Sized>(pub &'a mut P);

impl<P: Pcie + ?Sized> Window<'_, P> {
    fn prep(&mut self, address: u32) -> Result<u32, erom::Error> {
        self.0
            .config_write32(CFG_BAR0_WINDOW, address & !(BAR0_REG_SIZE - 1))
            .map_err(|_| erom::Error::Window)?;
        Ok(address & (BAR0_REG_SIZE - 1))
    }
}

impl<P: Pcie + ?Sized> Backplane for Window<'_, P> {
    fn read32(&mut self, address: u32) -> Result<u32, erom::Error> {
        let offset = self.prep(address)?;
        self.0.reg_read32(offset).map_err(|_| erom::Error::Window)
    }
}

impl<P: Pcie + ?Sized> chip::Bus for Window<'_, P> {
    fn write32(&mut self, address: u32, value: u32) -> Result<(), erom::Error> {
        let offset = self.prep(address)?;
        self.0
            .reg_write32(offset, value)
            .map_err(|_| erom::Error::Window)
    }
    fn delay_us(&mut self, us: u64) {
        self.0.delay_us(us);
    }
}

/// `brcmf_pcie_select_core`: BAR0's window on `core`, written again if it
/// did not read back.
pub fn select_core<P: Pcie + ?Sized>(pcie: &mut P, core: Core) -> Result<(), Error> {
    pcie.config_write32(CFG_BAR0_WINDOW, core.base)?;
    if pcie.config_read32(CFG_BAR0_WINDOW)? != core.base {
        pcie.config_write32(CFG_BAR0_WINDOW, core.base)?;
    }
    Ok(())
}

fn core(chip: &Chip, id: u16) -> Result<Core, Error> {
    chip.core(id).ok_or(Error::Chip(erom::Error::Erom(
        "a core the bring-up needs is missing",
    )))
}

/// `brcmf_pcie_reset_device`: ASPM off, the ChipCommon watchdog fired and
/// 100 ms waited, ASPM back, and on PCIE2 revisions up to 13 the config
/// registers the reset lost written back through the core.
fn reset_device<P: Pcie + ?Sized>(pcie: &mut P, chip: &Chip) -> Result<(), Error> {
    let pcie2 = core(chip, erom::CORE_PCIE2)?;
    let cc = core(chip, erom::CORE_CHIPCOMMON)?;
    select_core(pcie, pcie2)?;
    let lsc = pcie.config_read32(CFG_LINK_STATUS_CTRL)?;
    pcie.config_write32(CFG_LINK_STATUS_CTRL, lsc & !LINK_STATUS_CTRL_ASPM_ENAB)?;
    select_core(pcie, cc)?;
    pcie.reg_write32(CC_WATCHDOG, 4)?;
    pcie.delay_us(100_000);
    select_core(pcie, pcie2)?;
    pcie.config_write32(CFG_LINK_STATUS_CTRL, lsc)?;
    if pcie2.revision <= 13 {
        for offset in RESET_CFG_OFFSETS {
            pcie.reg_write32(PCIE2_CONFIGADDR, offset)?;
            let val = pcie.reg_read32(PCIE2_CONFIGDATA)?;
            pcie.reg_write32(PCIE2_CONFIGDATA, val)?;
        }
    }
    Ok(())
}

/// `brcmf_pcie_buscore_reset`: the device reset, then any mailbox
/// interrupt left from before cleared.
fn buscore_reset<P: Pcie + ?Sized>(pcie: &mut P, chip: &Chip) -> Result<(), Error> {
    reset_device(pcie, chip)?;
    let pcie2 = core(chip, erom::CORE_PCIE2)?;
    let reg = if pcie2.revision >= 64 {
        PCIE2_64_MAILBOXINT
    } else {
        PCIE2_MAILBOXINT
    };
    let val = pcie.reg_read32(reg)?;
    if val != u32::MAX {
        pcie.reg_write32(reg, val)?;
    }
    Ok(())
}

/// `brcmf_chip_attach` over PCIe: the chip recognised (and checked against
/// the PCI ID's), held passive, reset, held passive again, and its RAM
/// sized. ChipCommon and PMU capabilities, which brcmfmac's PCIe path only
/// logs, are not read.
pub fn attach_chip<P: Pcie + ?Sized>(pcie: &mut P, expected: u32) -> Result<Chip, Error> {
    let mut chip = chip::recognise(&mut Window(pcie))?;
    if chip.id.chip != expected {
        return Err(Error::WrongChip {
            expected,
            found: chip.id.chip,
        });
    }
    if chip.core(erom::CORE_PCIE2).is_none() || chip.core(erom::CORE_CHIPCOMMON).is_none() {
        return Err(Error::Chip(erom::Error::Erom(
            "no PCIE2 or ChipCommon core in the EROM",
        )));
    }
    chip::set_passive(&mut Window(pcie), &chip)?;
    buscore_reset(pcie, &chip)?;
    chip::set_passive(&mut Window(pcie), &chip)?;
    chip::get_raminfo(&mut Window(pcie), &mut chip)?;
    Ok(chip)
}

/// `brcmf_pcie_attach`: BAR1's window re-sized by writing its config
/// register back through the PCIE2 core.
fn bar1_fixup<P: Pcie + ?Sized>(pcie: &mut P, chip: &Chip) -> Result<(), Error> {
    select_core(pcie, core(chip, erom::CORE_PCIE2)?)?;
    pcie.reg_write32(PCIE2_CONFIGADDR, 0x4e0)?;
    let config = pcie.reg_read32(PCIE2_CONFIGDATA)?;
    pcie.reg_write32(PCIE2_CONFIGDATA, config)
}

/// `brcmf_pcie_adjust_ramsize`: an image that names its RAM size.
pub fn image_ramsize(image: &[u8]) -> Option<u32> {
    let word = |at: usize| {
        image
            .get(at..at + 4)
            .map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    };
    (word(RAMSIZE_OFFSET)? == RAMSIZE_MAGIC)
        .then(|| word(RAMSIZE_OFFSET + 4))
        .flatten()
}

/// The firmware's console in its RAM (`brcmf_pcie_bus_console_init`).
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct Console {
    pub base: u32,
    pub buffer: u32,
    pub size: u32,
}

/// `struct brcmf_pcie_shared_info` as the firmware wrote it.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Shared {
    pub address: u32,
    pub flags: u32,
    pub version: u8,
    /// Ring index width in host memory, or 0 for indices kept in TCM.
    pub dma_index_bytes: u8,
    pub max_rxbufpost: u16,
    pub rx_dataoffset: u32,
    pub htod_mb_data_addr: u32,
    pub dtoh_mb_data_addr: u32,
    pub ring_info_addr: u32,
    pub console: Console,
}

/// `brcmf_pcie_init_share_ram_info`.
fn read_shared<P: Pcie + ?Sized>(pcie: &mut P, address: u32) -> Result<Shared, Error> {
    let flags = pcie.tcm_read32(address)?;
    let version = (flags & SHARED_VERSION_MASK) as u8;
    if !(MIN_SHARED_VERSION..=MAX_SHARED_VERSION).contains(&version) {
        return Err(Error::SharedVersion(version));
    }
    let dma_index_bytes = if flags & SHARED_DMA_INDEX == 0 {
        0
    } else if flags & SHARED_DMA_2B_IDX != 0 {
        2
    } else {
        4
    };
    let mut max_rxbufpost = pcie.tcm_read16(address + SHARED_MAX_RXBUFPOST_OFFSET)?;
    if max_rxbufpost == 0 {
        max_rxbufpost = DEF_MAX_RXBUFPOST;
    }
    let rx_dataoffset = pcie.tcm_read32(address + SHARED_RX_DATAOFFSET_OFFSET)?;
    let htod_mb_data_addr = pcie.tcm_read32(address + SHARED_HTOD_MB_DATA_ADDR_OFFSET)?;
    let dtoh_mb_data_addr = pcie.tcm_read32(address + SHARED_DTOH_MB_DATA_ADDR_OFFSET)?;
    let ring_info_addr = pcie.tcm_read32(address + SHARED_RING_INFO_ADDR_OFFSET)?;
    let base = pcie.tcm_read32(address + SHARED_CONSOLE_ADDR_OFFSET)?;
    let buffer = pcie.tcm_read32(base + CONSOLE_BUFADDR_OFFSET)?;
    let size = pcie.tcm_read32(base + CONSOLE_BUFSIZE_OFFSET)?;
    Ok(Shared {
        address,
        flags,
        version,
        dma_index_bytes,
        max_rxbufpost,
        rx_dataoffset,
        htod_mb_data_addr,
        dtoh_mb_data_addr,
        ring_info_addr,
        console: Console { base, buffer, size },
    })
}

/// `brcmf_pcie_setup` up to the shared area: BAR1's window fixed, RAM
/// sized (from the image when it says), the image copied to the RAM's base,
/// the last RAM word cleared, the NVRAM at the RAM's end, the reset vector
/// (the image's first word) written at TCM 0 and the ARM released, then
/// the last RAM word polled for the firmware's shared-area address for up
/// to 5 s. The BCM4350 has no NVRAM file in linux-firmware: as on Linux,
/// the card's own OTP/SROM serves.
pub fn download<P: Pcie + ?Sized>(
    pcie: &mut P,
    chip: &mut Chip,
    image: &[u8],
    nvram: Option<&[u8]>,
) -> Result<Shared, Error> {
    bar1_fixup(pcie, chip)?;
    chip::get_raminfo(&mut Window(pcie), chip)?;
    if let Some(size) = image_ramsize(image) {
        chip.ramsize = size;
    }
    let ram_end = chip
        .rambase
        .checked_add(chip.ramsize)
        .ok_or(Error::Image("the RAM's end overflows"))?;
    let reserved = 4 + nvram.map_or(0, <[u8]>::len);
    if image.len() < 4 || image.len() + reserved > chip.ramsize as usize {
        return Err(Error::Image("the image is empty or larger than the RAM"));
    }
    // brcmf_pcie_enter_download_state: nothing on chips but the 43602.
    pcie.tcm_write(chip.rambase, image)?;
    let resetintr = u32::from_le_bytes([image[0], image[1], image[2], image[3]]);
    let last = ram_end - 4;
    pcie.tcm_write32(last, 0)?;
    if let Some(nvram) = nvram {
        pcie.tcm_write(ram_end - nvram.len() as u32, nvram)?;
    }
    let written = pcie.tcm_read32(last)?;
    // brcmf_pcie_exit_download_state -> brcmf_chip_cr4_set_active.
    pcie.tcm_write32(0, resetintr)?;
    chip::release_arm(&mut Window(pcie), chip)?;
    let mut address = written;
    for _ in 0..FW_UP_POLLS {
        if address != written {
            break;
        }
        pcie.delay_us(FW_UP_POLL_US);
        address = pcie.tcm_read32(last)?;
    }
    if address == written {
        return Err(Error::FirmwareSilent);
    }
    if address < chip.rambase || address >= ram_end {
        return Err(Error::SharedAddress(address));
    }
    read_shared(pcie, address)
}

#[cfg(test)]
pub(crate) mod tests;
