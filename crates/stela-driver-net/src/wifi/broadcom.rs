// SPDX-License-Identifier: ISC
// Copyright (c) 2010-2014 Broadcom Corporation
//! Broadcom FullMAC PCIe Wi-Fi (Linux brcmfmac), started with the BCM4350
//! (PCI 14e4:43a3, the Dell DW1820A among others). Experimental groundwork:
//! the exact PCI IDs taken, and the firmware file brcmfmac picks for the
//! chip and its revision (`brcmf_pcie_fwnames`, `pcie.c:52-89`), the chip's
//! cores ([`chip`]) and its PCIe bring-up to running firmware ([`pcie`]).
//! A `--wifi` boot starts it (`stela_drivers::probe::native::broadcom_wifi`).
//!
//! A FullMAC chip runs its own scan, join and roaming: the host speaks to
//! its firmware through message rings in shared memory (`msgbuf`) with
//! named variables (`iovar`s) and reads its events, where every other chip
//! here has its frames built by the host. Its station ([`station`]) is kept
//! connected by its own small keeper ([`keeper`]), which runs our
//! supplicant over the data path.

pub mod chip;
pub mod erom;
pub mod escan;
pub mod fweh;
pub mod fwil;
pub mod join;
pub mod keeper;
pub mod msgbuf;
pub mod pcie;
pub mod station;

/// `PCI_VENDOR_ID_BROADCOM`.
pub const VENDOR: u16 = 0x14e4;

/// A Broadcom FullMAC chip driven here.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Chip {
    /// `BRCM_CC_4350_CHIP_ID` (0x4350), PCI `BRCM_PCIE_4350_DEVICE_ID`.
    Bcm4350,
}

impl Chip {
    /// The chip of PCI device `device` of Broadcom's, by
    /// `brcmf_pcie_devid_table` (`pcie.c:2726-2760`): only IDs whose chip
    /// is driven here.
    pub fn of_pci(vendor: u16, device: u16) -> Option<Self> {
        match (vendor, device) {
            (VENDOR, 0x43a3) => Some(Self::Bcm4350),
            _ => None,
        }
    }

    /// `chip->chip`, the chip ID in ChipCommon's ID register that the PCI
    /// ID must be confirmed by.
    pub fn chip_id(self) -> u32 {
        match self {
            Self::Bcm4350 => 0x4350,
        }
    }

    /// The firmware image brcmfmac loads for chip revision `revision`
    /// (`brcmf_fw_alloc_request` over `brcmf_pcie_fwnames`): the BCM4350's
    /// revisions 0 to 7 (C2 and earlier) take `brcmfmac4350c2-pcie.bin`, the
    /// later ones `brcmfmac4350-pcie.bin` (`pcie.c:88-89`).
    pub fn firmware(self, revision: u32) -> Option<&'static str> {
        match self {
            Self::Bcm4350 if revision < 32 && 0x0000_00FF & (1u32 << revision) != 0 => {
                Some("brcm/brcmfmac4350c2-pcie.bin")
            }
            Self::Bcm4350 if revision < 32 && 0xFFFF_FF00 & (1u32 << revision) != 0 => {
                Some("brcm/brcmfmac4350-pcie.bin")
            }
            Self::Bcm4350 => None,
        }
    }

    /// Every image setup must write for this chip, whatever its revision.
    pub fn firmware_images(self) -> &'static [&'static str] {
        match self {
            Self::Bcm4350 => &["brcm/brcmfmac4350c2-pcie.bin", "brcm/brcmfmac4350-pcie.bin"],
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_the_bcm4350_pci_id_is_taken() {
        assert_eq!(Chip::of_pci(0x14e4, 0x43a3), Some(Chip::Bcm4350));
        // BCM4360 (no brcmfmac driver), BCM43602, BCM4356, another vendor.
        for (vendor, device) in [
            (0x14e4, 0x43a0),
            (0x14e4, 0x43ba),
            (0x14e4, 0x43ec),
            (0x8086, 0x43a3),
        ] {
            assert_eq!(
                Chip::of_pci(vendor, device),
                None,
                "{vendor:04x}:{device:04x}"
            );
        }
        assert_eq!(Chip::Bcm4350.chip_id(), 0x4350);
    }

    #[test]
    fn the_revision_picks_brcmfmacs_image() {
        let chip = Chip::Bcm4350;
        for revision in 0..8 {
            assert_eq!(
                chip.firmware(revision),
                Some("brcm/brcmfmac4350c2-pcie.bin")
            );
        }
        for revision in 8..32 {
            assert_eq!(chip.firmware(revision), Some("brcm/brcmfmac4350-pcie.bin"));
        }
        assert_eq!(chip.firmware(32), None);
        for revision in 0..32 {
            let name = chip.firmware(revision).unwrap();
            assert!(chip.firmware_images().contains(&name));
        }
    }
}
