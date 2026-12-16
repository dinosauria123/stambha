// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2019-2022  Realtek Corporation
//! Which rtw89 AX chip a step runs for: the RTL8852CE this module was
//! written for, or the RTL8852BE (`rtw8852b_chip_info`), whose steps differ
//! where rtw89 calls a chip op or branches on `chip_id`. Every function that
//! takes a [`Variant`] runs the RTL8852CE's path unchanged for
//! [`Variant::Rtl8852C`]; the RTL8852BE's steps are ported one layer at a
//! time beside it and are experimental: none has run on an RTL8852BE here.
//! A `--wifi` boot starts an RTL8852BE as an experimental station
//! ([`super::attach::attach_reporting_variant`]).

/// An rtw89 AX chip.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Variant {
    /// `rtw8852c_chip_info`.
    Rtl8852C,
    /// `rtw8852b_chip_info` (PCI 10ec:b852 and 10ec:b85b, `rtw8852be.c`).
    Rtl8852B,
}

impl Variant {
    /// The chip as the boot log names it: `"RTL8852CE"` or `"RTL8852BE"`.
    pub const fn name(self) -> &'static str {
        match self {
            Self::Rtl8852C => "RTL8852CE",
            Self::Rtl8852B => "RTL8852BE",
        }
    }

    /// The variant of an rtw89 AX chip `identity::Chip` names; `None` for
    /// an rtw88 chip.
    pub const fn of_chip(chip: crate::wifi::realtek::identity::Chip) -> Option<Self> {
        use crate::wifi::realtek::identity::Chip;
        match chip {
            Chip::Rtl8852C => Some(Self::Rtl8852C),
            Chip::Rtl8852B => Some(Self::Rtl8852B),
            Chip::Rtl8822C | Chip::Rtl8821C => None,
        }
    }
}

/// `CHIP_CBV` (`core.h`): the B cut, as `hal.cv` names it from SYS_CFG1.
pub const CHIP_CBV: u8 = 1;

/// What rtw89 has read of the chip when it powers it on or off, which the
/// RTL8852BE's power functions branch on (`rtw8852b_pwr_sps_ana`,
/// `rtw8852b_pwr_sps_dig_off`, `rtw8852b_pwr_on_func`). Before the efuse is
/// read (the first power-on of a probe) Linux has a zeroed `rtwdev->efuse`:
/// [`PowerInputs::default`].
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct PowerInputs {
    /// `efuse.rfe_type`.
    pub rfe_type: u8,
    /// `efuse.valid`: the logical map was parsed.
    pub efuse_valid: bool,
    /// `efuse.power_k_valid`: the efuse carries its own power calibration.
    pub power_k_valid: bool,
    /// `hal.cv`, the cut.
    pub cut: u8,
}
