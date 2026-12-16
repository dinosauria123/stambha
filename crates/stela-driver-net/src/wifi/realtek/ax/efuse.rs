// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2019-2020  Realtek Corporation
// Copyright(c) 2019-2022  Realtek Corporation
//! RTL8852CE (PCIe) efuse access, from `rtw89_enable_efuse_pwr_cut_ddv` /
//! `rtw89_disable_efuse_pwr_cut_ddv` (`efuse.c:74`, `:93`),
//! `rtw89_dump_physical_efuse_map_ddv` and its 5-try wrapper
//! `rtw89_dump_physical_efuse_map` (`efuse.c:113-228`),
//! `rtw89_dump_logical_efuse_map` (`efuse.c:238-279`),
//! `rtw89_efuse_recognize_mss_index_v0` / `_info_v1` and
//! `rtw89_efuse_read_fw_secure_ax` (`efuse.c:427-516`), with the chip sizes of
//! `rtw8852c_chip_info` and the MAC offset of `struct rtw8852c_efuse`
//! (`rtw8852c.h:33-103`). The PHY fields come from `rtw8852c_read_efuse`
//! (`rtw8852c.c:633-662`) and `rtw8852c_read_phycap` (`:807-814`), with the
//! phycap window dumped as `rtw89_parse_phycap_map_ax` does (`efuse.c:350-381`),
//! and the RX gain offsets of `rtw8852c_efuse_parsing_gain_offset`
//! (`rtw8852c.c:565-622`), and the country code of `rtw8852c_read_efuse`
//! (`rtw8852c.c:641-642`). Only the DDV (non-DAV) physical map is read; the
//! DAV map, the efuse version byte, the TSSI tables and all other logical
//! fields are not ported. This module does not grant firmware download, secure-boot
//! support or any claim that the MAC address is valid.
use super::io::{AxError, AxIo, clear8, clear16, poll32_value_atomic, set8, set16};
use alloc::{vec, vec::Vec};

// reg.h (pinned rtw89).
const R_AX_SYS_ISO_CTRL: u32 = 0x0000;
const R_AX_EFUSE_CTRL: u32 = 0x0030;
const R_AX_PMC_DBG_CTRL2: u32 = 0x00CC;
const B_AX_PWC_EV2EF_B14: u16 = 1 << 14;
const B_AX_PWC_EV2EF_B15: u16 = 1 << 15;
const B_AX_ISO_EB2CORE: u16 = 1 << 8;
const B_AX_SYSON_DIS_PMCR_AX_WRMSK: u8 = 1 << 2;
const B_AX_EF_RDY: u32 = 1 << 29;
const B_AX_EF_ADDR_MASK: u32 = 0x07FF_0000; // GENMASK(26, 16)

// rtw8852c_chip_info (rtw8852c.c:3226-3228).
const SEC_CTRL_EFUSE_SIZE: usize = 4;
pub const PHYSICAL_EFUSE_SIZE: usize = 1216;
const LOGICAL_EFUSE_SIZE: usize = 2048;

// efuse.c:15 and the 5-try (efuse.c:211-228) loop of rtw89_dump_physical_efuse_map.
const EFUSE_EXTERNALPN_ADDR_AX: u16 = 0x5EC;
const DUMP_TRIES: usize = 5;

/// `fsleep(1000)` in the power-cut sequences.
const PWR_CUT_DELAY_US: u64 = 1_000;
/// `read_poll_timeout_atomic(..., 1, 1000000, ...)` of the byte read.
const READ_POLL_INTERVAL_US: u64 = 1;
const READ_POLL_TIMEOUT_US: u64 = 1_000_000;

/// Offset of `e.mac_addr` in the packed `struct rtw8852c_efuse` for PCIe
/// (the union follows `rsvd24[71]`; see `mac_offset_matches_the_layout`).
pub const MAC_ADDR_OFFSET: usize = 0x400;

/// `rtw89_enable_efuse_pwr_cut_ddv` (`efuse.c:74`), RTL8852C: not an 8852A,
/// and the 8852B burst-mode branch does not apply.
fn enable_pwr_cut<I: AxIo + ?Sized>(io: &mut I) -> Result<(), AxError> {
    set8(io, R_AX_PMC_DBG_CTRL2, B_AX_SYSON_DIS_PMCR_AX_WRMSK)?;
    set16(io, R_AX_SYS_ISO_CTRL, B_AX_PWC_EV2EF_B14)?;
    io.delay_us(PWR_CUT_DELAY_US);
    set16(io, R_AX_SYS_ISO_CTRL, B_AX_PWC_EV2EF_B15)?;
    clear16(io, R_AX_SYS_ISO_CTRL, B_AX_ISO_EB2CORE)
}

/// `rtw89_disable_efuse_pwr_cut_ddv` (`efuse.c:93`), the reverse.
fn disable_pwr_cut<I: AxIo + ?Sized>(io: &mut I) -> Result<(), AxError> {
    set16(io, R_AX_SYS_ISO_CTRL, B_AX_ISO_EB2CORE)?;
    clear16(io, R_AX_SYS_ISO_CTRL, B_AX_PWC_EV2EF_B15)?;
    io.delay_us(PWR_CUT_DELAY_US);
    clear16(io, R_AX_SYS_ISO_CTRL, B_AX_PWC_EV2EF_B14)?;
    clear8(io, R_AX_PMC_DBG_CTRL2, B_AX_SYSON_DIS_PMCR_AX_WRMSK)
}

/// `rtw89_dump_physical_efuse_map_ddv`: one power-cut enable, then per byte a
/// whole-word write of the address with `EF_RDY` clear and a poll of
/// `EF_RDY`, then one power-cut disable. A failed byte returns at once, with
/// the power cut left enabled, as Linux does.
fn dump_once<I: AxIo + ?Sized>(io: &mut I, start: u16, out: &mut [u8]) -> Result<(), AxError> {
    enable_pwr_cut(io)?;
    for (i, byte) in out.iter_mut().enumerate() {
        let addr = u32::from(start) + i as u32;
        let ctl = (addr << 16) & B_AX_EF_ADDR_MASK;
        io.write32(R_AX_EFUSE_CTRL, ctl & !B_AX_EF_RDY)?;
        // `read_poll_timeout_atomic(..., delay_before_read = true)`
        // (efuse.c:126-128): the 1 us wait before the first sample counts
        // against the iteration budget.
        let value = poll32_value_atomic(
            io,
            R_AX_EFUSE_CTRL,
            B_AX_EF_RDY,
            B_AX_EF_RDY,
            READ_POLL_INTERVAL_US,
            READ_POLL_TIMEOUT_US,
            true,
        )?;
        *byte = value as u8;
    }
    disable_pwr_cut(io)
}

/// `rtw89_dump_physical_efuse_map` (DDV): up to five whole dumps, the last
/// error returned. Fills `out` from physical efuse address `start`. An empty
/// `out` does nothing (`dump_size == 0`).
pub fn read_physical<I: AxIo + ?Sized>(
    io: &mut I,
    start: u16,
    out: &mut [u8],
) -> Result<(), AxError> {
    if out.is_empty() {
        return Ok(());
    }
    let mut result = Ok(());
    for _ in 0..DUMP_TRIES {
        result = dump_once(io, start, out);
        if result.is_ok() {
            break;
        }
    }
    result
}

/// What `rtw89_efuse_read_fw_secure_ax` decides.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SecureBoot {
    Off,
    /// `sec->secure_boot`, with `sec->mss_idx` (0 unless the v0 key table
    /// matched).
    On {
        mss_index: u8,
    },
}

/// `otp_key_info_{externalPN,customer,serialNum}` (`efuse.c:25-27`).
const OTP_KEY_INFO: [(u8, u8, u8); 2] = [(0x0, 0x0, 0x0), (0x0, 0x1, 0x1)];

/// `rtw89_efuse_recognize_mss_index_v0` (`efuse.c:459`): the matching row.
fn mss_index_v0(b1: u8, b2: u8) -> Option<u8> {
    let external_pn = 0xFF - b1;
    let customer = 0xF - (b2 & 0x0F);
    let serial_num = 0x7 - ((b2 >> 4) & 0x7);
    OTP_KEY_INFO
        .iter()
        .position(|&(pn, cust, serial)| {
            external_pn == pn && customer == cust && serial_num == serial
        })
        .map(|i| i as u8)
}

/// `rtw89_efuse_recognize_mss_info_v1` (`efuse.c:427`) reduced to its verdict:
/// `get_mss_dev_type_idx` accepts only these device types. (The 8852B special
/// case does not apply.)
fn mss_info_v1_valid(b1: u8) -> bool {
    matches!(b1 & 0x0F, 0xC | 0xA | 0x9 | 0x6 | 0xF)
}

/// The decision of `rtw89_efuse_read_fw_secure_ax` (`efuse.c:484-516`) on the two
/// bytes at 0x5EC and 0x5ED. Both 0xFF is off. Otherwise secure boot is on
/// only if the v0 key table or the v1 device type accepts them.
pub fn decode_secure_boot(b1: u8, b2: u8) -> SecureBoot {
    if b1 == 0xFF && b2 == 0xFF {
        return SecureBoot::Off;
    }
    let v0 = mss_index_v0(b1, b2);
    if v0.is_none() && !mss_info_v1_valid(b1) {
        return SecureBoot::Off;
    }
    SecureBoot::On {
        mss_index: v0.unwrap_or(0),
    }
}

/// `rtw89_efuse_read_fw_secure_ax`: read the two physical bytes at 0x5EC and
/// 0x5ED, in one dump.
pub fn secure_boot<I: AxIo + ?Sized>(io: &mut I) -> Result<SecureBoot, AxError> {
    let mut sec = [0u8; 2];
    read_physical(io, EFUSE_EXTERNALPN_ADDR_AX, &mut sec)?;
    Ok(decode_secure_boot(sec[0], sec[1]))
}

/// `rtw89_dump_logical_efuse_map` (`efuse.c:238`) for the 8852C DDV map: a
/// 2048-byte map filled with 0xFF, then each block's words placed, parsing
/// from physical index 4. Linux's `-EINVAL` returns are `AxError::Efuse`.
pub fn logical_map(physical: &[u8]) -> Result<Vec<u8>, AxError> {
    if physical.len() < PHYSICAL_EFUSE_SIZE {
        return Err(AxError::Efuse("physical map is shorter than 1216 bytes"));
    }
    let mut log = vec![0xFFu8; LOGICAL_EFUSE_SIZE];
    let end = PHYSICAL_EFUSE_SIZE - SEC_CTRL_EFUSE_SIZE;
    let mut phy_idx = SEC_CTRL_EFUSE_SIZE;
    while phy_idx < end {
        let hdr1 = physical[phy_idx];
        let hdr2 = physical[phy_idx + 1];
        if hdr1 == 0xFF || hdr2 == 0xFF {
            break;
        }
        let blk_idx = usize::from(((hdr2 & 0xF0) >> 4) | ((hdr1 & 0x0F) << 4));
        let word_en = hdr2 & 0x0F;
        phy_idx += 2;
        for i in 0..4 {
            if word_en & (1 << i) != 0 {
                continue;
            }
            let log_idx = (blk_idx << 3) + (i << 1);
            if phy_idx + 1 > end - 1 || log_idx + 1 > LOGICAL_EFUSE_SIZE {
                return Err(AxError::Efuse("logical map out of range"));
            }
            log[log_idx] = physical[phy_idx];
            log[log_idx + 1] = physical[phy_idx + 1];
            phy_idx += 2;
        }
    }
    Ok(log)
}

/// `chip->phycap_addr` and `chip->phycap_size` (`rtw8852c.c:3233-3234`).
pub const PHYCAP_ADDR: u16 = 0x590;
pub const PHYCAP_SIZE: usize = 0x60;

/// Logical offsets of `xtal_k` and `rfe_type` in `struct rtw8852c_efuse`.
pub const XTAL_K_OFFSET: usize = 0x2B9;
pub const RFE_TYPE_OFFSET: usize = 0x2CA;
/// Physical efuse addresses of the thermal and PA bias trims, path A then B
/// (`rtw8852c.c:713`, `:761-779`).
const THERMAL_TRIM: [usize; 2] = [0x5DF, 0x5DC];
const PA_BIAS_TRIM: [usize; 2] = [0x5DE, 0x5DB];

/// `rtw89_parse_phycap_map_ax` (`efuse.c:350-381`): dump physical
/// `0x590..0x5F0` in one DDV dump. Milestone 1's 1216-byte map ends at 0x4C0,
/// so these cells need their own dump, as in Linux.
pub fn phycap<I: AxIo + ?Sized>(io: &mut I) -> Result<[u8; PHYCAP_SIZE], AxError> {
    let mut window = [0u8; PHYCAP_SIZE];
    read_physical(io, PHYCAP_ADDR, &mut window)?;
    Ok(window)
}

/// The PHY fields of `rtw8852c_read_efuse` and `rtw8852c_read_phycap`.
/// Index 0 of a trim is path A.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PhyEfuse {
    /// `efuse->rfe_type`, raw (`rtw8852c.c:658`).
    pub rfe_type: u8,
    /// `efuse->xtal_cap`, raw (`rtw8852c.c:659`).
    pub xtal_cap: u8,
    /// `pwr_trim.thermal_trim` when `pg_thermal_trim` (either byte != 0xFF).
    pub thermal_trim: Option<[u8; 2]>,
    /// `pwr_trim.pa_bias_trim` when `pg_pa_bias_trim` (either byte != 0xFF).
    pub pa_bias_trim: Option<[u8; 2]>,
}

fn trim(window: &[u8], addrs: [usize; 2]) -> Option<[u8; 2]> {
    let v = [
        window[addrs[0] - usize::from(PHYCAP_ADDR)],
        window[addrs[1] - usize::from(PHYCAP_ADDR)],
    ];
    (v[0] != 0xFF || v[1] != 0xFF).then_some(v)
}

/// `rtw8852c_read_efuse` fields from the logical map and the trims from the
/// phycap window (`phycap_map[addr - phycap_addr]`, `rtw8852c.c:718`). A map
/// or window shorter than Linux's is an error, never a default.
pub fn phy_efuse(logical: &[u8], phycap: &[u8]) -> Result<PhyEfuse, AxError> {
    if logical.len() < LOGICAL_EFUSE_SIZE {
        return Err(AxError::Efuse("logical map is shorter than 2048 bytes"));
    }
    if phycap.len() < PHYCAP_SIZE {
        return Err(AxError::Efuse("phycap window is shorter than 0x60 bytes"));
    }
    Ok(PhyEfuse {
        rfe_type: logical[RFE_TYPE_OFFSET],
        xtal_cap: logical[XTAL_K_OFFSET],
        thermal_trim: trim(phycap, THERMAL_TRIM),
        pa_bias_trim: trim(phycap, PA_BIAS_TRIM),
    })
}

/// Logical offsets of `rx_gain_2g_cck`, `rx_gain_2g_ofdm`,
/// `rx_gain_5g_{low,mid,high}` and `rx_gain_6g_{l0,l1,m0,m1,h0,h1,uh0,uh1}`
/// in `struct rtw8852c_efuse` (`rtw8852c.h:33-103`), indexed by
/// `enum rtw89_gain_offset` (`core.h:138-154`).
pub const RX_GAIN_OFFSETS: [usize; 13] = [
    0x2D6, 0x2D4, 0x2D8, 0x2DA, 0x2DC, 0x3A8, 0x3AA, 0x3AC, 0x3AE, 0x3B0, 0x3B2, 0x3B4, 0x3B6,
];

/// `rtwdev->efuse_gain.offset` and `offset_valid` as
/// `rtw8852c_efuse_parsing_gain_offset` (`rtw8852c.c:575-622`) leaves them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RxGain {
    /// `offset_valid`: any of the 13 bytes is not 0xFF.
    pub valid: bool,
    /// `offset[path][enum rtw89_gain_offset]`, path A then B, S(8, 0).
    pub offset: [[i8; 13]; 2],
}

/// `rtw8852c_efuse_parsing_gain_offset` with `_decode_efuse_gain`
/// (`rtw8852c.c:565-573`): path A is the high nibble and path B the low
/// one, each sign-extended from 4 bits (`FIELD_GET_SIGNED`). A map too short
/// to hold a byte reads it as unprogrammed 0xFF.
pub fn rx_gain(logical: &[u8]) -> RxGain {
    let mut gain = RxGain {
        valid: false,
        offset: [[0; 13]; 2],
    };
    for (i, &at) in RX_GAIN_OFFSETS.iter().enumerate() {
        let data = logical.get(at).copied().unwrap_or(0xFF);
        gain.offset[0][i] = (data as i8) >> 4;
        gain.offset[1][i] = ((data << 4) as i8) >> 4;
        gain.valid |= data != 0xFF;
    }
    gain
}

/// Logical offset of `country_code[2]` in `struct rtw8852c_efuse`
/// (`rtw8852c.h:61-62`), the two bytes after `rfe_type`.
pub const COUNTRY_CODE: usize = 0x2CB;

/// `efuse->country_code` as `rtw8852c_read_efuse` copies it
/// (`rtw8852c.c:641-642`), kept only when both bytes are ASCII upper-case
/// letters, as every alpha2 a REGD map can name is. Unprogrammed `FF FF`,
/// `00 00`, any other byte, or a map too short to hold the field gives
/// `None`. Linux copies the bytes unchecked and finds no map entry for
/// them (`regd.c:307-320`), which [`super::regd::select`] reads the same
/// way.
pub fn country_code(logical: &[u8]) -> Option<[u8; 2]> {
    let code: [u8; 2] = logical
        .get(COUNTRY_CODE..COUNTRY_CODE + 2)?
        .try_into()
        .ok()?;
    code.iter().all(u8::is_ascii_uppercase).then_some(code)
}

/// `ether_addr_copy(efuse->addr, map->e.mac_addr)` (`rtw8852c.c:648`). A map
/// too short to hold the address yields 0xFF for the missing bytes.
pub fn mac_address(logical: &[u8]) -> [u8; 6] {
    let mut mac = [0xFFu8; 6];
    for (i, b) in mac.iter_mut().enumerate() {
        if let Some(&v) = logical.get(MAC_ADDR_OFFSET + i) {
            *b = v;
        }
    }
    mac
}

/// The RTL8852BE's `chip->phycap_addr` and `phycap_size` (`rtw8852b.c:1029-1030`).
pub const PHYCAP_ADDR_8852B: u16 = 0x580;
pub const PHYCAP_SIZE_8852B: usize = 128;
/// `PWR_K_CHK_OFFSET` and `PWR_K_CHK_VALUE` (`rtw8852b_common.c:273-274`).
const POWER_K_CHECK: usize = 0x5E9;
const POWER_K_VALID: u8 = 0xAA;
/// `tssi_trim_addr` (`rtw8852b_common.c:284`), each the first of
/// `TSSI_TRIM_CH_GROUP_NUM` (8) addresses in decreasing order.
const TSSI_TRIM_8852B: [usize; 2] = [0x5D6, 0x5AB];
pub const TSSI_TRIM_GROUPS: usize = 8;
/// `comp_addrs` (`rtw8852b_common.c:411-414`), per path, indexed by
/// `enum rtw89_subband` up to `RTW89_CH_5G_BAND_4`; 0 is no cell.
const GAIN_COMP_8852B: [[usize; 5]; 2] = [
    [0x5BB, 0x5BA, 0, 0x5B9, 0x5B8],
    [0x590, 0x58F, 0, 0x58E, 0x58D],
];
/// The RX gain offsets an RTL8852BE carries: `rx_gain_2g_cck`, `_2g_ofdm` and
/// `_5g_{low,mid,high}` of `struct rtw8852bx_efuse` (`rtw8852b_common.h:36-92`),
/// at the RTL8852CE's offsets; it has no 6 GHz entries.
const RX_GAIN_OFFSETS_8852B: usize = 5;

/// `rtw89_parse_phycap_map_ax` for the RTL8852BE: physical `0x580..0x600`.
pub fn phycap_8852b<I: AxIo + ?Sized>(io: &mut I) -> Result<[u8; PHYCAP_SIZE_8852B], AxError> {
    let mut window = [0u8; PHYCAP_SIZE_8852B];
    read_physical(io, PHYCAP_ADDR_8852B, &mut window)?;
    Ok(window)
}

/// What `__rtw8852bx_read_efuse` and `__rtw8852bx_read_phycap`
/// (`rtw8852b_common.c:241-443`) leave beyond [`PhyEfuse`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PhyEfuse8852b {
    /// The RFE type, crystal cap and trims, at the RTL8852CE's addresses.
    pub phy: PhyEfuse,
    /// `efuse.power_k_valid`: phycap 0x5E9 reads 0xAA.
    pub power_k_valid: bool,
    /// `tssi.tssi_trim`, all zero when no cell is programmed.
    pub tssi_trim: [[u8; TSSI_TRIM_GROUPS]; 2],
    /// `efuse_gain.comp[path][subband]` and `comp_valid`.
    pub gain_comp: [[i8; 5]; 2],
    pub gain_comp_valid: bool,
}

fn window_byte(window: &[u8], at: usize) -> u8 {
    window[at - usize::from(PHYCAP_ADDR_8852B)]
}

fn trim_8852b(window: &[u8], addrs: [usize; 2]) -> Option<[u8; 2]> {
    let v = [window_byte(window, addrs[0]), window_byte(window, addrs[1])];
    (v[0] != 0xFF || v[1] != 0xFF).then_some(v)
}

/// The RTL8852BE's [`phy_efuse`]: the same logical fields and trim cells,
/// read through its larger phycap window, with the power calibration check,
/// TSSI trims and gain compensation `__rtw8852bx_read_phycap` adds.
pub fn phy_efuse_8852b(logical: &[u8], phycap: &[u8]) -> Result<PhyEfuse8852b, AxError> {
    if logical.len() < LOGICAL_EFUSE_SIZE {
        return Err(AxError::Efuse("logical map is shorter than 2048 bytes"));
    }
    if phycap.len() < PHYCAP_SIZE_8852B {
        return Err(AxError::Efuse("phycap window is shorter than 128 bytes"));
    }
    let mut tssi_trim = [[0u8; TSSI_TRIM_GROUPS]; 2];
    let mut programmed = false;
    for (path, &first) in TSSI_TRIM_8852B.iter().enumerate() {
        for (group, trim) in tssi_trim[path].iter_mut().enumerate() {
            *trim = window_byte(phycap, first - group);
            programmed |= *trim != 0xFF;
        }
    }
    if !programmed {
        tssi_trim = [[0; TSSI_TRIM_GROUPS]; 2];
    }
    let mut gain_comp = [[0i8; 5]; 2];
    let mut gain_comp_valid = false;
    for (path, addrs) in GAIN_COMP_8852B.iter().enumerate() {
        for (subband, &at) in addrs.iter().enumerate() {
            if at == 0 {
                continue;
            }
            let data = window_byte(phycap, at);
            gain_comp[path][subband] = ((data << 4) as i8) >> 4;
            gain_comp_valid |= data != 0xFF;
        }
    }
    Ok(PhyEfuse8852b {
        phy: PhyEfuse {
            rfe_type: logical[RFE_TYPE_OFFSET],
            xtal_cap: logical[XTAL_K_OFFSET],
            thermal_trim: trim_8852b(phycap, THERMAL_TRIM),
            pa_bias_trim: trim_8852b(phycap, PA_BIAS_TRIM),
        },
        power_k_valid: window_byte(phycap, POWER_K_CHECK) == POWER_K_VALID,
        tssi_trim,
        gain_comp,
        gain_comp_valid,
    })
}

/// `rtw8852bx_efuse_parsing_gain_offset` (`rtw8852b_common.c:216-239`): the
/// RTL8852CE's decoding of its first five bytes; the 6 GHz entries stay 0
/// and do not count toward `offset_valid`.
pub fn rx_gain_8852b(logical: &[u8]) -> RxGain {
    let mut gain = RxGain {
        valid: false,
        offset: [[0; 13]; 2],
    };
    for (i, &at) in RX_GAIN_OFFSETS
        .iter()
        .take(RX_GAIN_OFFSETS_8852B)
        .enumerate()
    {
        let data = logical.get(at).copied().unwrap_or(0xFF);
        gain.offset[0][i] = (data as i8) >> 4;
        gain.offset[1][i] = ((data << 4) as i8) >> 4;
        gain.valid |= data != 0xFF;
    }
    gain
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wifi::realtek::ax::tests::model::{Op, RegisterModel};
    use alloc::{boxed::Box, vec, vec::Vec};

    /// A model whose efuse controller answers every read of 0x0030 with
    /// `EF_RDY`, the address last written and that address's physical byte.
    fn efuse_model(phys: Vec<u8>) -> RegisterModel {
        let mut m = RegisterModel::new();
        m.on_read(
            R_AX_EFUSE_CTRL,
            Box::new(move |m: &mut RegisterModel| {
                let ctl = m.get32(R_AX_EFUSE_CTRL);
                let addr = ((ctl >> 16) & 0x7FF) as usize;
                (ctl & 0x07FF_0000) | B_AX_EF_RDY | u32::from(phys[addr])
            }),
        );
        m
    }

    fn phys_with(bytes: &[(usize, u8)]) -> Vec<u8> {
        let mut p = vec![0xFF; 2048];
        for &(i, v) in bytes {
            p[i] = v;
        }
        p
    }

    /// `efuse.c:74-90` on a zeroed model.
    fn enable_ops() -> Vec<Op> {
        vec![
            Op::R8(0x00CC),
            Op::W8(0x00CC, 0x04), // set8 PMC_DBG_CTRL2 bit2
            Op::R16(0x0000),
            Op::W16(0x0000, 0x4000), // set B14
            Op::Delay(1000),         // fsleep(1000)
            Op::R16(0x0000),
            Op::W16(0x0000, 0xC000), // set B15
            Op::R16(0x0000),
            Op::W16(0x0000, 0xC000), // clr bit8 (already clear)
        ]
    }

    /// `efuse.c:93-110`, after `enable_ops` left 0x0000 = 0xC000, 0x00CC = 4.
    fn disable_ops() -> Vec<Op> {
        vec![
            Op::R16(0x0000),
            Op::W16(0x0000, 0xC100), // set ISO_EB2CORE (bit8)
            Op::R16(0x0000),
            Op::W16(0x0000, 0x4100), // clr B15
            Op::Delay(1000),
            Op::R16(0x0000),
            Op::W16(0x0000, 0x0100), // clr B14
            Op::R8(0x00CC),
            Op::W8(0x00CC, 0x00), // clr bit2
        ]
    }

    #[test]
    fn efuse_read_byte_protocol() {
        let mut m = efuse_model(phys_with(&[(0x5EC, 0xA5)]));
        let mut out = [0u8; 1];
        read_physical(&mut m, 0x5EC, &mut out).unwrap();
        assert_eq!(out, [0xA5]);
        let mut want = enable_ops();
        // efuse.c:124-132: whole-word write of addr << 16 with RDY clear,
        // then one read of the poll.
        want.push(Op::W32(0x0030, 0x05EC_0000));
        want.push(Op::Delay(1)); // delay_before_read (efuse.c:126-128)
        want.push(Op::R32(0x0030));
        want.extend(disable_ops());
        assert_eq!(m.trace, want);
    }

    #[test]
    fn read_physical_enables_the_power_cut_once_per_dump() {
        let mut m = efuse_model(phys_with(&[(0x5EC, 1), (0x5ED, 2), (0x5EE, 3)]));
        let mut out = [0u8; 3];
        read_physical(&mut m, 0x5EC, &mut out).unwrap();
        assert_eq!(out, [1, 2, 3]);
        let writes = m.writes();
        assert_eq!(writes.iter().filter(|o| **o == Op::Delay(1000)).count(), 2);
        assert_eq!(
            writes
                .iter()
                .filter(|o| matches!(o, Op::W32(0x0030, _)))
                .cloned()
                .collect::<Vec<_>>(),
            vec![
                Op::W32(0x0030, 0x05EC_0000),
                Op::W32(0x0030, 0x05ED_0000),
                Op::W32(0x0030, 0x05EE_0000)
            ]
        );
    }

    #[test]
    fn read_physical_retries_whole_dump_and_leaves_power_cut_on_failure() {
        // The controller is not ready until past the first poll's 1 s
        // timeout; the second whole dump then succeeds (efuse.c:211-228).
        let phys = phys_with(&[(0x10, 0x42)]);
        let mut m = RegisterModel::new();
        m.on_read(
            R_AX_EFUSE_CTRL,
            Box::new(move |m: &mut RegisterModel| {
                let ctl = m.get32(R_AX_EFUSE_CTRL);
                if m.now < 1_002_500 {
                    return ctl & !B_AX_EF_RDY;
                }
                let addr = ((ctl >> 16) & 0x7FF) as usize;
                B_AX_EF_RDY | (ctl & 0x07FF_0000) | u32::from(phys[addr])
            }),
        );
        let mut out = [0u8; 1];
        read_physical(&mut m, 0x10, &mut out).unwrap();
        assert_eq!(out, [0x42]);
        let w = m.writes();
        // Enable ran twice and disable once: no disable ran between the
        // failed poll and the retry (so the second enable saw B14 and B15
        // already set).
        assert_eq!(w.iter().filter(|o| **o == Op::Delay(1000)).count(), 3);
        assert_eq!(w.iter().filter(|o| **o == Op::W16(0, 0x0100)).count(), 1);
    }

    #[test]
    fn read_physical_gives_up_after_five_dumps() {
        let mut m = RegisterModel::new(); // EF_RDY never sets
        let mut out = [0u8; 1];
        let err = read_physical(&mut m, 0, &mut out).unwrap_err();
        assert!(matches!(err, AxError::Timeout { register: 0x30, .. }));
        let enables = m
            .writes()
            .iter()
            .filter(|o| matches!(o, Op::W8(0x00CC, 0x04)))
            .count();
        assert_eq!(enables, 5);
    }

    #[test]
    fn read_physical_of_nothing_touches_nothing() {
        let mut m = RegisterModel::new();
        read_physical(&mut m, 0, &mut []).unwrap();
        assert!(m.trace.is_empty());
    }

    #[test]
    fn secure_boot_reads_both_bytes_in_one_dump() {
        let mut m = efuse_model(phys_with(&[]));
        assert_eq!(secure_boot(&mut m).unwrap(), SecureBoot::Off);
        let w = m.writes();
        assert_eq!(w.iter().filter(|o| **o == Op::Delay(1000)).count(), 2);
        assert!(w.contains(&Op::W32(0x0030, 0x05EC_0000)));
        assert!(w.contains(&Op::W32(0x0030, 0x05ED_0000)));
    }

    #[test]
    fn secure_boot_off_when_both_ff() {
        assert_eq!(decode_secure_boot(0xFF, 0xFF), SecureBoot::Off);
    }

    #[test]
    fn secure_boot_on_when_a_key_table_row_matches() {
        // efuse.c:459-480: externalPN = 0xFF - b1, customer = 0xF - b2[3:0],
        // serialNum = 0x7 - b2[6:4]; row 0 is {0,0,0}, row 1 is {0,1,1}.
        // b1 = 0xFF, b2 = 0x7F: PN 0, customer 0, serial 0 -> row 0.
        assert_eq!(
            decode_secure_boot(0xFF, 0x7F),
            SecureBoot::On { mss_index: 0 }
        );
        // b2 = 0x6E: customer 0xF - 0xE = 1, serial 7 - 6 = 1 -> row 1.
        assert_eq!(
            decode_secure_boot(0xFF, 0x6E),
            SecureBoot::On { mss_index: 1 }
        );
        let mut m = efuse_model(phys_with(&[(0x5EC, 0xFF), (0x5ED, 0x6E)]));
        assert_eq!(
            secure_boot(&mut m).unwrap(),
            SecureBoot::On { mss_index: 1 }
        );
    }

    #[test]
    fn secure_boot_on_by_v1_device_type_alone_keeps_mss_index_zero() {
        // 0x5EC = 0x0C: device type 0xC (WINLIN_INBOX) is valid for v1 even
        // though no v0 row matches (0xFF - 0x0C != 0).
        assert_eq!(
            decode_secure_boot(0x0C, 0xFF),
            SecureBoot::On { mss_index: 0 }
        );
    }

    #[test]
    fn secure_boot_off_when_neither_decode_accepts() {
        // The brief expected On for 0x5EC = 0x01, 0x5ED = 0xFF. Linux:
        // v0 needs externalPN 0 (b1 == 0xFF); v1 maps device type 0x1 to
        // INV, so `can_mss_v0 || can_mss_v1` is false and secure_boot stays
        // false (efuse.c:508-511).
        assert_eq!(decode_secure_boot(0x01, 0xFF), SecureBoot::Off);
        // Device type 0xE is not valid either.
        assert_eq!(decode_secure_boot(0xFE, 0xFF), SecureBoot::Off);
    }

    #[test]
    fn logical_map_places_words_by_header() {
        // h1 = 0x08, h2 = 0x0E: blk = (h2 >> 4) | (h1 & 0xF) << 4 = 0x80,
        // word_en = 0xE, so only word 0 (a 0 bit) follows, at 0x80 * 8 = 0x400.
        // The next header is 0xFF 0xFF: stop.
        let phys = phys_with(&[(4, 0x08), (5, 0x0E), (6, 0x11), (7, 0x22)]);
        let log = logical_map(&phys).unwrap();
        assert_eq!(log.len(), 2048);
        assert_eq!(&log[0x400..0x402], &[0x11, 0x22]);
        assert!(log[..0x400].iter().all(|&b| b == 0xFF));
        assert!(log[0x402..].iter().all(|&b| b == 0xFF));
    }

    #[test]
    fn logical_map_places_each_enabled_word_at_its_slot() {
        // h2 low nibble 0b0101: words 1 and 3 present, at blk * 8 + 2 / + 6.
        let phys = phys_with(&[
            (4, 0x00),
            (5, 0x15), // blk = 0x01
            (6, 0xA1),
            (7, 0xA2),
            (8, 0xB1),
            (9, 0xB2),
        ]);
        let log = logical_map(&phys).unwrap();
        assert_eq!(&log[10..12], &[0xA1, 0xA2]);
        assert_eq!(&log[14..16], &[0xB1, 0xB2]);
        assert_eq!(log[8], 0xFF);
    }

    #[test]
    fn logical_map_stops_when_either_header_byte_is_ff() {
        let phys = phys_with(&[(4, 0xFF), (5, 0x00), (6, 0), (7, 0), (8, 0x00), (9, 0x00)]);
        assert!(logical_map(&phys).unwrap().iter().all(|&b| b == 0xFF));
        let phys = phys_with(&[(4, 0x00), (5, 0xFF)]);
        assert!(logical_map(&phys).unwrap().iter().all(|&b| b == 0xFF));
    }

    #[test]
    fn logical_map_skips_the_four_control_bytes() {
        let phys = phys_with(&[(0, 0x08), (1, 0x0E), (2, 0x33), (3, 0x44)]);
        assert!(logical_map(&phys).unwrap().iter().all(|&b| b == 0xFF));
    }

    #[test]
    fn logical_map_rejects_a_word_past_the_physical_limit() {
        // Headers and words all sit at even indices from 4. Pad with empty
        // blocks (h2 low nibble 0xF: no words) up to the header under test.
        let padded = |at: usize, rest: &[(usize, u8)]| {
            let mut p = phys_with(rest);
            for i in (4..at).step_by(2) {
                p[i] = 0x00;
                p[i + 1] = 0x0F;
            }
            p
        };
        // Header at 1208 (< 1212), word 0 at 1210..1212: Linux rejects only
        // phy_idx + 1 > 1211, and 1211 is not past it (efuse.c:269).
        let p = padded(
            1208,
            &[(1208, 0x00), (1209, 0x0E), (1210, 0x55), (1211, 0x66)],
        );
        assert_eq!(&logical_map(&p).unwrap()[0..2], &[0x55, 0x66]);
        // A second word would start at 1212: 1213 > 1211.
        let p = padded(
            1208,
            &[(1208, 0x00), (1209, 0x0C), (1210, 0x55), (1211, 0x66)],
        );
        assert!(logical_map(&p).is_err());
        // A header at 1210 is still parsed (1210 < 1212); its word is out.
        let p = padded(1210, &[(1210, 0x00), (1211, 0x0E)]);
        assert!(logical_map(&p).is_err());
        // A header at 1212 is not parsed: the loop ends.
        let p = padded(1212, &[(1212, 0x00), (1213, 0x0E)]);
        assert!(logical_map(&p).is_ok());
    }

    #[test]
    fn logical_map_last_word_of_block_ff_fits() {
        // blk 0xFF word 3 lands at 2046..2048, the last two logical bytes.
        let phys = phys_with(&[(4, 0x0F), (5, 0xF7), (6, 0xAA), (7, 0xBB)]);
        let log = logical_map(&phys).unwrap();
        assert_eq!(&log[2046..2048], &[0xAA, 0xBB]);
    }

    #[test]
    fn logical_map_needs_a_full_physical_map() {
        assert!(logical_map(&[0xFF; 100]).is_err());
    }

    #[test]
    fn mac_from_logical_0x400() {
        let mut log = vec![0xFFu8; 2048];
        log[0x3FF] = 0x99;
        log[0x400..0x406].copy_from_slice(&[1, 2, 3, 4, 5, 6]);
        log[0x406] = 0x99;
        assert_eq!(mac_address(&log), [1, 2, 3, 4, 5, 6]);
        assert_eq!(mac_address(&[]), [0xFF; 6]);
    }

    #[test]
    fn mac_offset_matches_the_layout() {
        // rtw8852c.h:33-103, packed. TSSI offset: CCK 6 + MCS_2G 5 + 7 + 5G 14.
        let tssi = 6 + 5 + 7 + 14;
        let mut off = 0x210;
        off += tssi + 10 + tssi + 94; // path A, rsvd1, path B, rsvd2
        off += 1 + 1 + 1 + 1 + 5; // channel_plan, xtal_k, rsvd3, iqk_lck, rsvd4
        off += 1 + 1 + 1 + 1 + 1; // bitfield, rsvd5, bitfield, eeprom_version, customer_id
        off += 1 + 1 + 1 + 1 + 1; // swing 2g/5g, pwr_trk, trx_path, rfe_type
        off += 2 + 3 + 1 + 1 + 2; // country_code, rsvd7, therm a/b, rsvd8
        off += 9 + 35; // rx_gain 2g ofdm..5g high (9 bytes incl. rsvds), rsvd13
        off += 32 + 10 + 32 + 94; // 6 GHz TSSI A, rsvd14, B, rsvd15
        off += 16 + 1 + 71; // rx_gain_6g pairs, channel_plan_6g, rsvd24
        assert_eq!(off, MAC_ADDR_OFFSET);
    }

    #[test]
    fn phy_offsets_match_the_layout() {
        let tssi = 6 + 5 + 7 + 14;
        let mut off = 0x210;
        off += tssi + 10 + tssi + 94; // path A, rsvd1, path B, rsvd2
        off += 1; // channel_plan
        assert_eq!(off, XTAL_K_OFFSET);
        off += 1 + 1 + 1 + 5; // xtal_k, rsvd3, iqk_lck, rsvd4
        off += 1 + 1 + 1 + 1 + 1; // bitfield, rsvd5, bitfield, eeprom_version, customer_id
        off += 1 + 1 + 1; // swing 2g/5g, pwr_trk, then trx_path
        off += 1;
        assert_eq!(off, RFE_TYPE_OFFSET);
    }

    #[test]
    fn country_code_offset_matches_the_layout() {
        // rtw8852c.h:33-62, packed: country_code[2] follows rfe_type.
        let tssi = 6 + 5 + 7 + 14;
        let mut off = 0x210;
        off += tssi + 10 + tssi + 94; // path A, rsvd1, path B, rsvd2
        off += 1 + 1 + 1 + 1 + 5; // channel_plan, xtal_k, rsvd3, iqk_lck, rsvd4
        off += 1 + 1 + 1 + 1 + 1; // bitfield, rsvd5, bitfield, eeprom_version, customer_id
        off += 1 + 1 + 1 + 1 + 1; // swing 2g/5g, pwr_trk, trx_path, rfe_type
        assert_eq!(off, COUNTRY_CODE);
        assert_eq!(COUNTRY_CODE, 0x2CB);
        // rsvd7, therm a/b and rsvd8 lie between it and rx_gain_2g_ofdm.
        assert_eq!(COUNTRY_CODE + 2 + 3 + 1 + 1 + 2, RX_GAIN_OFFSETS[1]);
    }

    #[test]
    fn country_code_takes_two_upper_case_letters_only() {
        let mut log = vec![0xFFu8; 2048];
        log[0x2CA] = 0x02; // rfe_type, not part of it
        log[0x2CD] = b'Q'; // rsvd7, not part of it
        // Unprogrammed.
        assert_eq!(country_code(&log), None);
        log[0x2CB..0x2CD].copy_from_slice(b"US");
        assert_eq!(country_code(&log), Some(*b"US"));
        log[0x2CB..0x2CD].copy_from_slice(&[0, 0]);
        assert_eq!(country_code(&log), None);
        // One bad byte is enough.
        for bad in [*b"U\xFF", *b"\xFFS", *b"us", *b"U1", *b"00", *b"U@", *b"[S"] {
            log[0x2CB..0x2CD].copy_from_slice(&bad);
            assert_eq!(country_code(&log), None, "{bad:?}");
        }
        log[0x2CB..0x2CD].copy_from_slice(b"AZ");
        assert_eq!(country_code(&log), Some(*b"AZ"));
        // A map too short to hold it has none.
        assert_eq!(country_code(&log[..0x2CC]), None);
        assert_eq!(country_code(&log[..0x2CD]), Some(*b"AZ"));
    }

    #[test]
    fn rx_gain_offsets_match_the_layout() {
        // rtw8852c.h:33-103, packed, from rfe_type onwards.
        let mut off = RFE_TYPE_OFFSET + 1;
        off += 2 + 3 + 1 + 1 + 2; // country_code, rsvd7, therm a/b, rsvd8
        let ofdm_2g = off;
        let cck_2g = ofdm_2g + 2; // rsvd9
        let low_5g = cck_2g + 2; // rsvd10
        let mid_5g = low_5g + 2; // rsvd11
        let high_5g = mid_5g + 2; // rsvd12
        off = high_5g + 1 + 35; // rsvd13
        off += 32 + 10 + 32 + 94; // 6 GHz TSSI A, rsvd14, B, rsvd15
        let l0_6g = off;
        // l0, l1, m0, m1, h0, h1, uh0, uh1, each followed by one rsvd byte.
        let six: [usize; 8] = core::array::from_fn(|i| l0_6g + 2 * i);
        let mut want = [
            cck_2g, ofdm_2g, low_5g, mid_5g, high_5g, 0, 0, 0, 0, 0, 0, 0, 0,
        ];
        want[5..].copy_from_slice(&six);
        assert_eq!(RX_GAIN_OFFSETS, want);
        // Spec S5's table, by enum rtw89_gain_offset (core.h:138-154).
        assert_eq!(
            RX_GAIN_OFFSETS,
            [
                0x2D6, 0x2D4, 0x2D8, 0x2DA, 0x2DC, 0x3A8, 0x3AA, 0x3AC, 0x3AE, 0x3B0, 0x3B2, 0x3B4,
                0x3B6
            ]
        );
        // channel_plan_6g and rsvd24 follow uh1's rsvd23 up to the MAC.
        assert_eq!(six[7] + 2 + 1 + 71, MAC_ADDR_OFFSET);
    }

    #[test]
    fn rx_gain_decodes_signed_nibbles() {
        let mut log = vec![0xFFu8; 2048];
        log[0x2D6] = 0x7F; // 2G_CCK
        log[0x2D4] = 0x8F; // 2G_OFDM
        log[0x2DC] = 0x18; // 5G_HIGH
        log[0x3B6] = 0xE7; // 6G_UH1
        let g = rx_gain(&log);
        assert!(g.valid);
        assert_eq!((g.offset[0][0], g.offset[1][0]), (7, -1));
        assert_eq!((g.offset[0][1], g.offset[1][1]), (-8, -1));
        assert_eq!((g.offset[0][4], g.offset[1][4]), (1, -8));
        assert_eq!((g.offset[0][12], g.offset[1][12]), (-2, 7));
        // An unprogrammed byte still decodes to -1/-1 (FIELD_GET_SIGNED).
        assert_eq!((g.offset[0][2], g.offset[1][2]), (-1, -1));

        let blank = rx_gain(&vec![0xFFu8; 2048]);
        assert_eq!(
            blank,
            RxGain {
                valid: false,
                offset: [[-1; 13]; 2]
            }
        );
        // One programmed byte among the 13 is enough, and bytes outside
        // them do not count.
        let mut log = vec![0x00u8; 2048];
        for &o in &RX_GAIN_OFFSETS {
            log[o] = 0xFF;
        }
        assert!(!rx_gain(&log).valid);
        log[0x3B0] = 0xFE;
        let g = rx_gain(&log);
        assert!(g.valid);
        assert_eq!((g.offset[0][9], g.offset[1][9]), (-1, -2));
        // A map too short to hold the fields reads as unprogrammed.
        assert!(!rx_gain(&[0u8; 0x2D4]).valid);
    }

    fn window(bytes: &[(usize, u8)]) -> Vec<u8> {
        let mut w = vec![0xFF; PHYCAP_SIZE];
        for &(addr, v) in bytes {
            w[addr - 0x590] = v;
        }
        w
    }

    #[test]
    fn phy_efuse_reads_raw_values() {
        let mut log = vec![0xFFu8; 2048];
        let p = phy_efuse(&log, &window(&[])).unwrap();
        assert_eq!((p.rfe_type, p.xtal_cap), (0xFF, 0xFF));
        log[0x2CA] = 0x35;
        log[0x2B9] = 0x1D;
        let p = phy_efuse(&log, &window(&[])).unwrap();
        assert_eq!((p.rfe_type, p.xtal_cap), (0x35, 0x1D));
    }

    #[test]
    fn trim_is_programmed_when_either_path_is() {
        let log = vec![0xFFu8; 2048];
        let p = phy_efuse(&log, &window(&[(0x5DF, 0x07)])).unwrap();
        assert_eq!(p.thermal_trim, Some([0x07, 0xFF]));
        assert_eq!(p.pa_bias_trim, None);
        let p = phy_efuse(&log, &window(&[])).unwrap();
        assert_eq!((p.thermal_trim, p.pa_bias_trim), (None, None));
        let p = phy_efuse(&log, &window(&[(0x5DB, 0x5A), (0x5DC, 0x03)])).unwrap();
        assert_eq!(p.pa_bias_trim, Some([0xFF, 0x5A]));
        assert_eq!(p.thermal_trim, Some([0xFF, 0x03]));
        let p = phy_efuse(&log, &window(&[(0x5DE, 0x11)])).unwrap();
        assert_eq!(p.pa_bias_trim, Some([0x11, 0xFF]));
    }

    #[test]
    fn short_maps_are_errors_not_defaults() {
        assert!(phy_efuse(&[0xFF; 2048], &[0xFF; 0x5F]).is_err());
        assert!(phy_efuse(&[0xFF; 2047], &[0xFF; 0x60]).is_err());
        assert!(phy_efuse(&[0xFF; 2048], &[0xFF; 0x60]).is_ok());
    }

    #[test]
    fn phycap_dump_is_the_per_byte_protocol_from_0x590() {
        let mut phys = vec![0xFFu8; 2048];
        phys[0x5DF] = 0x07;
        let mut m = efuse_model(phys);
        let w = phycap(&mut m).unwrap();
        assert_eq!(w[0x5DF - 0x590], 0x07);
        let mut want = enable_ops();
        for a in 0x590u32..0x5F0 {
            want.push(Op::W32(0x0030, a << 16));
            want.push(Op::Delay(1));
            want.push(Op::R32(0x0030));
        }
        want.extend(disable_ops());
        assert_eq!(m.trace, want);
    }

    #[test]
    fn end_to_end_physical_to_mac() {
        let mut phys = vec![0xFFu8; PHYSICAL_EFUSE_SIZE];
        // Block 0x80 (logical 0x400): words 0, 1, 2 -> six MAC bytes.
        phys[4..6].copy_from_slice(&[0x08, 0x08]);
        phys[6..12].copy_from_slice(&[0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xF0]);
        let log = logical_map(&phys).unwrap();
        assert_eq!(mac_address(&log), [0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xF0]);
    }
}

#[cfg(test)]
mod budget_tests {
    use super::*;
    use crate::wifi::realtek::ax::tests::model::{Op, RegisterModel};

    /// `read_poll_timeout_atomic(.., 1, 1000000, true)` (`efuse.c:126-128`):
    /// the delay_before wait leaves left_ns = 999_999_000, cost 1001 per
    /// failure, so the expired sample is k = 999_999_000 / 1001 + 1 = 999_001
    /// and the poll makes 999_002 samples, where wall time with a 1 us read
    /// ends near 500_000.
    #[test]
    fn efuse_ready_poll_spends_the_linux_iteration_budget() {
        let mut m = RegisterModel::new();
        m.read_cost_us = 1;
        let err = poll32_value_atomic(
            &mut m,
            R_AX_EFUSE_CTRL,
            B_AX_EF_RDY,
            B_AX_EF_RDY,
            READ_POLL_INTERVAL_US,
            READ_POLL_TIMEOUT_US,
            true,
        );
        assert!(err.is_err());
        let reads = m
            .trace
            .iter()
            .filter(|o| **o == Op::R32(R_AX_EFUSE_CTRL))
            .count();
        assert_eq!(reads, 999_002);
        // dump_once itself must be the atomic caller: its first sample of a
        // never-ready byte comes after exactly one 1 us wait.
        let mut d = RegisterModel::new();
        d.read_cost_us = 1;
        let mut out = [0u8; 1];
        assert!(dump_once(&mut d, 0, &mut out).is_err());
        let polls = d
            .trace
            .iter()
            .filter(|o| **o == Op::R32(R_AX_EFUSE_CTRL))
            .count();
        assert_eq!(polls, 999_002);
    }

    #[test]
    fn rtl8852b_phycap_reads_its_window_and_cells() {
        use alloc::vec;
        let base = usize::from(PHYCAP_ADDR_8852B);
        let mut window = [0xFFu8; PHYCAP_SIZE_8852B];
        let mut logical = vec![0xFFu8; LOGICAL_EFUSE_SIZE];
        logical[RFE_TYPE_OFFSET] = 1;
        logical[XTAL_K_OFFSET] = 0x3C;
        // Nothing programmed: no trims, no TSSI trim (zeroed), no gain comp.
        let blank = phy_efuse_8852b(&logical, &window).unwrap();
        assert_eq!(blank.phy.rfe_type, 1);
        assert_eq!(blank.phy.xtal_cap, 0x3C);
        assert_eq!(blank.phy.thermal_trim, None);
        assert_eq!(blank.tssi_trim, [[0; 8]; 2]);
        assert!(!blank.power_k_valid && !blank.gain_comp_valid);
        // rtw8852b_common.c:273-278: 0x5E9 == 0xAA.
        window[0x5E9 - base] = 0xAA;
        // 284-292: path A 0x5D6 down to 0x5CF, path B 0x5AB down to 0x5A4.
        window[0x5D6 - base] = 0x11;
        window[0x5CF - base] = 0x18;
        window[0x5A4 - base] = 0x28;
        // 317, 365: thermal 0x5DF/0x5DC, PA bias 0x5DE/0x5DB.
        window[0x5DF - base] = 0x12;
        window[0x5DB - base] = 0x34;
        // 411-428: path B's 5G band 4 at 0x58D, its low nibble signed.
        window[0x58D - base] = 0xFE;
        let e = phy_efuse_8852b(&logical, &window).unwrap();
        assert!(e.power_k_valid);
        assert_eq!(e.tssi_trim[0][0], 0x11);
        assert_eq!(e.tssi_trim[0][7], 0x18);
        assert_eq!(e.tssi_trim[1][7], 0x28);
        assert_eq!(e.tssi_trim[1][0], 0xFF);
        assert_eq!(e.phy.thermal_trim, Some([0x12, 0xFF]));
        assert_eq!(e.phy.pa_bias_trim, Some([0xFF, 0x34]));
        assert!(e.gain_comp_valid);
        assert_eq!(e.gain_comp[1][4], -2);
        // Path A unprogrammed: each 0xFF reads -1; subband 2 has no cell.
        assert_eq!(e.gain_comp[0], [-1, -1, 0, -1, -1]);
        assert!(phy_efuse_8852b(&logical, &window[..127]).is_err());
    }

    #[test]
    fn rtl8852b_rx_gain_reads_five_bytes_and_no_6ghz() {
        use alloc::vec;
        let mut logical = vec![0xFFu8; LOGICAL_EFUSE_SIZE];
        logical[0x3A8] = 0x12; // an RTL8852CE 6 GHz cell
        assert!(!rx_gain_8852b(&logical).valid);
        logical[0x2D6] = 0x1F; // 2G CCK: A = 1, B = -1
        let gain = rx_gain_8852b(&logical);
        assert!(gain.valid);
        assert_eq!((gain.offset[0][0], gain.offset[1][0]), (1, -1));
        assert_eq!(gain.offset[0][5..], [0; 8]);
    }

    #[test]
    fn rtl8852b_phycap_dumps_0x580_to_0x600() {
        use alloc::{boxed::Box, vec::Vec};
        let mut m = RegisterModel::new();
        m.on_read(
            0x0030,
            Box::new(|m: &mut RegisterModel| m.get32(0x0030) | 1 << 29),
        );
        let window = phycap_8852b(&mut m).unwrap();
        assert_eq!(window.len(), 128);
        // The first and last cells the DDV dump asks for.
        let addrs: Vec<u32> = m
            .writes()
            .iter()
            .filter_map(|op| match op {
                Op::W32(0x0030, v) => Some((v >> 16) & 0x7FF),
                _ => None,
            })
            .collect();
        assert_eq!(addrs.first(), Some(&0x580));
        assert_eq!(addrs.last(), Some(&0x5FF));
    }
}
