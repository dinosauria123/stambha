// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2019-2022  Realtek Corporation
// Copyright(c) 2024  Realtek Corporation
//! The RTL8852BE's TSSI (closed-loop TX power control), adapted from Linux
//! rtw89 (pinned rtw8852b_rfk.c:2719-3935, the tables of
//! rtw8852b_rfk_table.c:239-794, the PMAC helpers of rtw8852b_common.c and
//! the TX power tracking deltas of rtw8852b_table.c), for PHY 0 without
//! DBCC on a 20 MHz 2.4 or 5 GHz [`Chan`]:
//! - [`tssi`] is `rtw8852b_tssi(phy, hwtx_en = true)` (:3817-3854), which
//!   `rtw8852b_rfk_channel` runs: `_tssi_disable`, then per path its RF
//!   setting, system, TX power control, DCK, thermal meter, DAC gain, slope
//!   and default alignment tables, then, with the TX scheduler paused
//!   through the firmware's register mailbox ([`super::Sch`]) and the path
//!   out of TX mode ([`super::wait_rx_mode`], `_tmac_tx_pause(true)`), the
//!   alignment calibration `_tssi_alimentk` (:3563-3737), whose PMAC
//!   transmissions measure the TSSI code word at two powers; then
//!   `_tssi_enable` and the efuse DE values (`_tssi_set_efuse_to_de`);
//! - [`tssi_scan`] is `rtw8852b_tssi_scan` (:3856-3893), the band-changed
//!   notify (`rtw8852b_rfk_band_changed`), which turns TSSI on with the
//!   saved alignment of the band, or the default tables;
//! - [`scan_notify`] is `rtw8852b_wifi_scan_notify` (:3937-3945) with
//!   `rtw8852b_tssi_default_txagc` (:3895-3935).
//!
//! The coex notifies around [`tssi`] are `BTC_WRFK_ONESHOT_START`/`_STOP`
//! of type IQK, which `_ntfy_wl_rfk` (coex.c:9429-9433) only counts: no
//! register access, none here. `_tssi_alimentk`'s `ktime` accounting and
//! every debug print are memory only, but the register reads that only feed
//! a print are kept (spec ruling S1.4: `rtw89_debug` is a function, so its
//! arguments are always evaluated), left to right where one print reads
//! several. A poll that never completes is only logged in Linux and the
//! flow goes on; so it does here, reported in [`TssiReport`].
//!
//! `_tssi_alimentk` saves and reloads eight BB registers around its PMAC
//! transmissions (among them `R_RXHT_MCS_LIMIT`/`R_RXVHT_MCS_LIMIT` 0x0D18,
//! `R_RXHE` 0x0D80 and `R_FC0_BW_V1` 0x49C0) and `rtw8852bx_bb_restore_tssi`
//! puts back the TX path, `B_ANT_RX_SEG0` and the RF modes; what
//! `rtw8852bx_bb_ctrl_rx_path` wrote elsewhere stays as Linux leaves it: the
//! gain offset, the BT share fields of `_ctrl_btg_bt_rx` and the TX power
//! reset pulse.
use super::super::bb;
use super::super::chan::{Chan, HwBand, Subband};
use super::super::dm::{self, GainOffset8852b};
use super::super::efuse::{RxGain, TSSI_TRIM_GROUPS};
use super::super::elements::{self, RfPath};
use super::super::h2creg::H2cReg;
use super::super::io::{AxError, AxIo};
use super::super::rf;
use super::Step::{self, Wm};
use super::{Sch, parse, wait_rx_mode};
use alloc::vec::Vec;

// reg.h (pinned rtw89): RF registers.
/// `RR_TXPOW` with `RR_TXPOW_TXA` b8 and `RR_TXPOW_TXG` b1 (reg.h:8690-8693).
const RR_TXPOW: u32 = 0x7F;
const RR_TXPOW_TXA: u32 = 1 << 8;
const RR_TXPOW_TXG: u32 = 1 << 1;
/// `RR_TXGA_V1` (the direct window) with `RR_TXGA_V1_TRK_EN` b7
/// (reg.h:8652-8653).
const RR_TXGA_V1: u32 = 0x1_0055;
const RR_TXGA_V1_TRK_EN: u32 = 1 << 7;

// reg.h: BB registers. Path B's TSSI registers are 0x2000 above path A's
// (`+ (path << 13)`).
/// `R_P0_TSSIC` with `B_P0_TSSIC_BYPASS` b11 (reg.h:9873-9874; path B's
/// :9885-9886).
const R_P0_TSSIC: u32 = 0x5814;
const B_TSSIC_BYPASS: u32 = 1 << 11;
/// `R_P0_TMETER` with `B_P0_TMETER` [15:10], `_DIS` b16, `_TRK` b24
/// (reg.h:9879-9882; path B's :10075-10078).
const R_P0_TMETER: u32 = 0x5810;
const B_TMETER: u32 = 0xFC00;
const B_TMETER_DIS: u32 = 1 << 16;
const B_TMETER_TRK: u32 = 1 << 24;
/// `R_P0_TSSI_TRK` with `B_P0_TSSI_OFT` [7:0], `_RFC` [28:27] and
/// `_OFT_EN` b28 (reg.h:9887-9891; path B's :10079-10083).
const R_P0_TSSI_TRK: u32 = 0x5818;
const B_TSSI_OFT: u32 = 0xFF;
const B_TSSI_RFC: u32 = 0x1800_0000;
const B_TSSI_OFT_EN: u32 = 1 << 28;
/// `R_P0_TSSI_AVG` with `B_P0_TSSI_EN` b31 and `B_P0_TSSI_AVG` [15:12]
/// (reg.h:9894-9896; path B's :10084-10086). `_tssi_trigger` names the same
/// registers (rtw8852b_rfk.c:83).
const R_P0_TSSI_AVG: u32 = 0x5820;
const B_TSSI_EN: u32 = 1 << 31;
const B_TSSI_AVG: u32 = 0xF000;
/// `R_P0_RFCTM` with `B_P0_RFCTM_VAL` [25:20] and `R_P0_RFCTM_RDY` b26
/// (reg.h:9897-9902; path B's :10087-10091).
const R_P0_RFCTM: u32 = 0x5864;
const B_RFCTM_VAL: u32 = 0x03F0_0000;
const B_RFCTM_RDY: u32 = 1 << 26;
/// `R_P0_TSSI_MV_AVG` with `B_P0_TSSI_MV_AVG` [13:11], `_MV_CLR` b14 and
/// `_MV_MIX` [19:11] (path B's `B_P1_RFCTM_DEL`) (reg.h:9939-9943,
/// 10092, 10100-10104).
const R_P0_TSSI_MV_AVG: u32 = 0x58E4;
const B_TSSI_MV_AVG: u32 = 0x3800;
const B_TSSI_MV_CLR: u32 = 1 << 14;
const B_TSSI_MV_MIX: u32 = 0x000F_F800;
/// `R_P0_TSSI_BASE` and `R_TSSI_THOF`, each path's 64 thermal offsets
/// (reg.h:9949, 10107).
const TSSI_THOF: [u32; 2] = [0x5C00, 0x7C00];
/// `R_TSSI_PA_K1`..`_K8` and `R_P0_TSSI_ALIM1`..`4` (reg.h:9841-9854).
const R_TSSI_PA_K1: u32 = 0x5600;
const R_TSSI_PA_K2: u32 = 0x5604;
const R_P0_TSSI_ALIM1: u32 = 0x5630;
const R_P0_TSSI_ALIM3: u32 = 0x5634;
const R_TSSI_PA_K5: u32 = 0x5638;
const R_P0_TSSI_ALIM2: u32 = 0x563C;
const R_P0_TSSI_ALIM4: u32 = 0x5640;
const R_TSSI_PA_K8: u32 = 0x5644;
/// `B_P0_TSSI_ALIM1`/`2` [29:0], `B_P1_TSSI_ALIM11`/`12`/`13` [29:20],
/// [19:10], [9:0], and `B_P0_TSSI_ALIM31` [9:0] (reg.h:9844-9852,
/// 10059-10066).
const B_TSSI_ALIM: u32 = 0x3FFF_FFFF;
const B_TSSI_ALIM11: u32 = 0x3FF0_0000;
const B_TSSI_ALIM12: u32 = 0x000F_FC00;
const B_TSSI_ALIM13: u32 = 0x3FF;
/// `R_TX_COUNTER` (reg.h:9188), its low half (`MASKLWORD`).
const R_TX_COUNTER: u32 = 0x1A40;
const MASKLWORD: u32 = 0xFFFF;
/// `_tssi_cw_rpt_addr` (rtw8852b_rfk.c:84) with `B_TSSI_CWRPT_RDY` b16 and
/// `B_TSSI_CWRPT` [8:0] (reg.h:9297-9298).
const TSSI_CW_RPT: [u32; 2] = [0x1C18, 0x3C18];
const B_TSSI_CWRPT_RDY: u32 = 1 << 16;
const B_TSSI_CWRPT: u32 = 0x1FF;
/// `_tssi_cw_default_addr` and `_tssi_cw_default_mask`
/// (rtw8852b_rfk.c:85-89).
const TSSI_CW_DEFAULT_ADDR: [[u32; 4]; 2] = [
    [0x5634, 0x5630, 0x5630, 0x5630],
    [0x7634, 0x7630, 0x7630, 0x7630],
];
const TSSI_CW_DEFAULT_MASK: [u32; 4] = [0x3FF, 0x3FF0_0000, 0x000F_FC00, 0x3FF];
/// `_tssi_de_*` (rtw8852b_rfk.c:90-97), path A then B, and `_TSSI_DE_MASK`
/// [21:12] (:27).
const TSSI_DE_CCK_LONG: [u32; 2] = [0x5858, 0x7858];
const TSSI_DE_CCK_SHORT: [u32; 2] = [0x5860, 0x7860];
const TSSI_DE_MCS: [[u32; 2]; 6] = [
    [0x5838, 0x7838], // 20 MHz
    [0x5840, 0x7840], // 40 MHz
    [0x5848, 0x7848], // 80 MHz
    [0x5850, 0x7850], // 80+80 MHz
    [0x5828, 0x7828], // 5 MHz
    [0x5830, 0x7830], // 10 MHz
];
const TSSI_DE_MASK: u32 = 0x003F_F000;

// reg.h: the PMAC, TX path and RX path registers rtw8852b_common.c's
// helpers write.
/// `R_PMAC_GNT` with `B_PMAC_GNT_TXEN` b0, `_RXEN` b16, `_P1` [20:17]
/// (reg.h:8935-8938).
const R_PMAC_GNT: u32 = 0x0980;
const B_PMAC_GNT_TXEN: u32 = 1 << 0;
const B_PMAC_GNT_RXEN: u32 = 1 << 16;
const B_PMAC_GNT_P1: u32 = 0x001E_0000;
/// `R_PMAC_RX_CFG1` / `B_PMAC_OPT1_MSK` [11:0] (reg.h:8940-8941).
const R_PMAC_RX_CFG1: u32 = 0x0988;
const B_PMAC_OPT1_MSK: u32 = 0xFFF;
/// `R_PMAC_RXMOD` / `B_PMAC_RXMOD_MSK` [7:4] (reg.h:8942-8943).
const R_PMAC_RXMOD: u32 = 0x0994;
const B_PMAC_RXMOD_MSK: u32 = 0xF0;
/// `R_MAC_SEL` with `B_MAC_SEL_MOD` [4:2], `_DPD_EN` b10, `_PWR_EN` b16
/// (reg.h:8944-8949).
const R_MAC_SEL: u32 = 0x09A4;
const B_MAC_SEL_MOD: u32 = 0x1C;
const B_MAC_SEL_DPD_EN: u32 = 1 << 10;
const B_MAC_SEL_PWR_EN: u32 = 1 << 16;
/// `R_PMAC_TX_CTRL` / `B_PMAC_TXEN_DIS` b0; `R_PMAC_TX_PRD` with
/// `B_PMAC_CTX_EN` b0, `B_PMAC_PTX_EN` b4 and `B_PMAC_TX_PRD_MSK` [31:8];
/// `R_PMAC_TX_CNT` / `B_PMAC_TX_CNT_MSK` (reg.h:8950-8957).
const R_PMAC_TX_CTRL: u32 = 0x09C0;
const B_PMAC_TXEN_DIS: u32 = 1 << 0;
const R_PMAC_TX_PRD: u32 = 0x09C4;
const B_PMAC_PTX_EN: u32 = 1 << 4;
const B_PMAC_TX_PRD_MSK: u32 = 0xFFFF_FF00;
const R_PMAC_TX_CNT: u32 = 0x09C8;
const B_PMAC_TX_CNT_MSK: u32 = 0xFFFF_FFFF;
/// `R_RSTB_ASYNC` / `B_RSTB_ASYNC_ALL` b1 (reg.h:8891-8893).
const R_RSTB_ASYNC: u32 = 0x0704;
const B_RSTB_ASYNC_ALL: u32 = 1 << 1;
/// `R_PD_CTRL` / `B_PD_HIT_DIS` b9 (reg.h:9017-9018).
const R_PD_CTRL: u32 = 0x0C3C;
const B_PD_HIT_DIS: u32 = 1 << 9;
/// `R_GNT_BT_WGT_EN` / `B_GNT_BT_WGT_EN` b21 (reg.h:9024-9025).
const R_GNT_BT_WGT_EN: u32 = 0x0C6C;
const B_GNT_BT_WGT_EN: u32 = 1 << 21;
/// `R_RXHT_MCS_LIMIT` [9:8] and `R_RXVHT_MCS_LIMIT` [22:21], one register
/// (reg.h:9051-9054); `R_RXHE` with `B_RXHETB_MAX_NSS` [25:23],
/// `B_RXHE_MAX_NSS` [16:14] and `B_RXHE_USER_MAX` [13:6] (reg.h:9059-9062).
const R_RXHT_MCS_LIMIT: u32 = 0x0D18;
const B_RXHT_MCS_LIMIT: u32 = 0x300;
const B_RXVHT_MCS_LIMIT: u32 = 0x0060_0000;
const R_RXHE: u32 = 0x0D80;
const B_RXHETB_MAX_NSS: u32 = 0x0380_0000;
const B_RXHE_MAX_NSS: u32 = 0x0001_C000;
const B_RXHE_USER_MAX: u32 = 0x3FC0;
/// `R_P0_RFMODE`, `R_P0_RFMODE_FTM_RX`, `R_P1_RFMODE`,
/// `R_P1_RFMODE_FTM_RX` (reg.h:9091, 9096, 9432, 9437).
const R_P0_RFMODE: u32 = 0x12AC;
const R_P0_RFMODE_FTM_RX: u32 = 0x12B0;
const R_P1_RFMODE: u32 = 0x32AC;
const R_P1_RFMODE_FTM_RX: u32 = 0x32B0;
/// `R_RXCCA` / `B_RXCCA_DIS` b31 (reg.h:9344-9345).
const R_RXCCA: u32 = 0x2344;
const B_RXCCA_DIS: u32 = 1 << 31;
/// `R_BT_DYN_DC_EST_EN_V1` / `B_BT_DYN_DC_EST_EN_MSK` b31 (reg.h:9502-9503).
const R_BT_DYN_DC_EST_EN_V1: u32 = 0x4420;
const B_BT_DYN_DC_EST_EN_MSK: u32 = 1 << 31;
/// `R_TXPATH_SEL` / `B_TXPATH_SEL_MSK` [31:28], `R_TXPWR` / `B_TXPWR_MSK`
/// [30:22] and `R_TXNSS_MAP` / `B_TXNSS_MAP_MSK` [20:17] (reg.h:9541-9548).
const R_TXPATH_SEL: u32 = 0x458C;
const B_TXPATH_SEL_MSK: u32 = 0xF000_0000;
const R_TXPWR: u32 = 0x4594;
const B_TXPWR_MSK: u32 = 0x7FC0_0000;
const R_TXNSS_MAP: u32 = 0x45B4;
const B_TXNSS_MAP_MSK: u32 = 0x001E_0000;
/// `R_PATH0_BT_SHARE_V1`/`_BTG_PATH_V1` b19/b22 (reg.h:9630-9633),
/// `R_PATH1_G_LNA6_OP1DB_V1` [31:24] (:9655-9656),
/// `R_PATH1_G_TIA0_LNA6_OP1DB_V1` [7:0] (:9669-9670),
/// `R_PATH1_BT_SHARE_V1`/`_BTG_PATH_V1` b19/b22 (:9676-9679).
const R_PATH0_BT_SHARE_V1: u32 = 0x4738;
const R_PATH1_BT_SHARE_V1: u32 = 0x4AA4;
const B_BT_SHARE_V1: u32 = 1 << 19;
const B_BTG_PATH_V1: u32 = 1 << 22;
const R_PATH1_G_LNA6_OP1DB_V1: u32 = 0x476C;
const B_PATH1_G_LNA6_OP1DB_V1: u32 = 0xFF00_0000;
const R_PATH1_G_TIA0_LNA6_OP1DB_V1: u32 = 0x4778;
const B_PATH1_G_TIA0_LNA6_OP1DB_V1: u32 = 0xFF;
/// `R_FC0_BW_V1` with `B_ANT_RX_1RCCA_SEG0` [17:14], `_SEG1` [21:18] and
/// `B_ANT_RX_BT_SEG0` [25:22]; `R_CHBW_MOD_V1` with `B_ANT_RX_SEG0` [3:0]
/// and `B_BT_SHARE` b14 (reg.h:9702-9716).
const R_FC0_BW_V1: u32 = 0x49C0;
const B_ANT_RX_1RCCA_SEG0: u32 = 0x0003_C000;
const B_ANT_RX_1RCCA_SEG1: u32 = 0x003C_0000;
const B_ANT_RX_BT_SEG0: u32 = 0x03C0_0000;
const R_CHBW_MOD_V1: u32 = 0x49C4;
const B_ANT_RX_SEG0: u32 = 0xF;
const B_BT_SHARE: u32 = 1 << 14;
/// `R_P0_TXPW_RSTB` with `B_P0_TXPW_RSTB_MANON` b30 and `_TSSI` b31
/// (reg.h:9936-9938; path B's :10097-10099).
const R_P0_TXPW_RSTB: u32 = 0x58DC;
const R_P1_TXPW_RSTB: u32 = 0x78DC;
const B_TXPW_RSTB_MANON_TSSI: u32 = 0xC000_0000;

/// `DELTA_SWINGIDX_SIZE` (core.h:63).
pub const DELTA_SWINGIDX_SIZE: usize = 30;
/// `TSSI_MAX_CH_NUM` (core.h:6934) and `TSSI_ALIMK_MAX` (core.h:6921).
const TSSI_MAX_CH_NUM: usize = 67;
const TSSI_ALIMK_MAX: usize = 4;
/// `TSSI_CCK_CH_GROUP_NUM` and the 2.4 + 5 GHz `TSSI_MCS_CH_GROUP_NUM`
/// (core.h:6928-6933).
pub const TSSI_CCK_GROUPS: usize = 6;
pub const TSSI_MCS_GROUPS: usize = 19;

/// `RF_AB` and `RF_ABCD` of `enum rtw89_rf_path_bit` (core.h:940-945).
const RF_A: u8 = 1;
const RF_B: u8 = 2;
const RF_AB: u8 = 3;
const RF_ABCD: u8 = 0xF;

/// The efuse's TSSI data: `rtw8852bx_efuse_parsing_tssi`
/// (rtw8852b_common.c:175-200) and the phycap TSSI trims
/// (`__rtw8852bx_read_phycap`'s `tssi_trim`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TssiEfuse {
    /// `tssi.thermal[path]`, `path_a_therm`/`path_b_therm`; 0xFF unset.
    pub thermal: [u8; 2],
    /// `tssi.tssi_cck[path][group]`.
    pub cck: [[i8; TSSI_CCK_GROUPS]; 2],
    /// `tssi.tssi_mcs[path][group]`: the 2.4 GHz `bw40_tssi`, then the
    /// 5 GHz `bw40_1s_tssi_5g`.
    pub mcs: [[i8; TSSI_MCS_GROUPS]; 2],
    /// `tssi.tssi_trim[path][group]`.
    pub trim: [[i8; TSSI_TRIM_GROUPS]; 2],
}

/// `struct rtw8852bx_efuse` (rtw8852b_common.h:30-60): `path_a_tssi` at
/// 0x210 (`rsvd[0x210]`), each `struct rtw8852bx_tssi_offset` 32 bytes
/// (`cck_tssi[6]`, `bw40_tssi[5]`, `rsvd[7]`, `bw40_1s_tssi_5g[14]`),
/// `path_b_tssi` after `rsvd1[10]`; then `rsvd2[94]`, nine single bytes and
/// two bit-field bytes, `rfe_type` at 0x2CA, `country_code[2]`, `rsvd7[3]`,
/// and `path_a_therm`/`path_b_therm` at 0x2D0/0x2D1.
const EFUSE_TSSI: [usize; 2] = [0x210, 0x23A];
const EFUSE_TSSI_5G: usize = 6 + 5 + 7;
const EFUSE_THERM: [usize; 2] = [0x2D0, 0x2D1];

impl TssiEfuse {
    /// From the logical map and `PhyEfuse8852b::tssi_trim`. A map too
    /// short to hold a byte reads it as unprogrammed 0xFF, as the other
    /// efuse fields do.
    pub fn from_logical(logical: &[u8], trim: [[u8; TSSI_TRIM_GROUPS]; 2]) -> Self {
        let byte = |at: usize| logical.get(at).copied().unwrap_or(0xFF);
        let mut efuse = Self {
            thermal: EFUSE_THERM.map(byte),
            trim: trim.map(|path| path.map(|t| t as i8)),
            ..Self::default()
        };
        for (path, &base) in EFUSE_TSSI.iter().enumerate() {
            for (g, cck) in efuse.cck[path].iter_mut().enumerate() {
                *cck = byte(base + g) as i8;
            }
            for (g, mcs) in efuse.mcs[path].iter_mut().enumerate() {
                let at = if g < 5 {
                    base + 6 + g
                } else {
                    base + EFUSE_TSSI_5G + (g - 5)
                };
                *mcs = byte(at) as i8;
            }
        }
        efuse
    }
}

/// `RTW89_FW_ELEMENT_ID_TXPWR_TRK` (fw.h:4401).
const ID_TXPWR_TRK: u32 = 18;
/// `enum rtw89_fw_txpwr_trk_type` (fw.h:4493-4519).
const TRK_5GB_N: usize = 4;
const TRK_5GB_P: usize = 5;
const TRK_5GA_N: usize = 6;
const TRK_5GA_P: usize = 7;
const TRK_2GB_N: usize = 8;
const TRK_2GB_P: usize = 9;
const TRK_2GA_N: usize = 10;
const TRK_2GA_P: usize = 11;
const TRK_TYPE_NR: usize = 16;
/// `RTW89_DEFAULT_NEEDED_FW_TXPWR_TRK_5GHZ | _2GHZ` (fw.h:4531-4545): the
/// RTL8852B has no 6 GHz.
const TRK_NEEDED: u32 = 0xFFF0;

/// One delta row, `s8 [DELTA_SWINGIDX_SIZE]`.
pub type TrkRow = [i8; DELTA_SWINGIDX_SIZE];

/// The TX power tracking deltas `_tssi_set_tmeter_tbl` reads,
/// `struct rtw89_fw_txpwr_track_cfg` (fw.h:4522-4524): by type, the rows of
/// its subbands (3 for a 5 GHz type, 1 for a 2.4 GHz one); empty where the
/// type is absent.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TxpwrTrk {
    delta: [Vec<TrkRow>; TRK_TYPE_NR],
    /// Whether the rows came from the firmware file, not the built-in
    /// `rtw89_8852b_trk_cfg`.
    pub from_file: bool,
}

impl Default for TxpwrTrk {
    fn default() -> Self {
        Self::built_in()
    }
}

impl TxpwrTrk {
    /// The firmware file's TXPWR_TRK element, as
    /// `rtw89_build_txpwr_trk_tbl_from_elm` (fw.c:1224-1290) builds it:
    /// an element for another `aid` is skipped; one without every 2.4 and
    /// 5 GHz type, or whose rows run past its size, is refused (Linux then
    /// fails the firmware; here the built-in table is used); a later valid
    /// element replaces an earlier one, as Linux's reassignment does. A
    /// file without one, or that cannot be walked, gives Linux's built-in
    /// `rtw89_8852b_trk_cfg` (`elm_info.txpwr_trk` NULL,
    /// rtw8852b_rfk.c:2800-2801).
    pub fn from_firmware(file: &[u8], chip_aid: u16) -> Self {
        let mut found = None;
        let _ = elements::walk(file, &mut |element| {
            if element.id != ID_TXPWR_TRK || (element.aid != 0 && element.aid != chip_aid) {
                return;
            }
            if let Some(trk) = Self::from_element(&element.head, element.contents) {
                found = Some(trk);
            }
        });
        found.unwrap_or_else(Self::built_in)
    }

    /// One element's rows: `head` holds `bitmap` then `rsvd`, `contents`
    /// the rows.
    fn from_element(head: &[u8; 8], contents: &[u8]) -> Option<Self> {
        let mut bitmap = u32::from_le_bytes([head[0], head[1], head[2], head[3]]);
        if bitmap & TRK_NEEDED != TRK_NEEDED {
            return None;
        }
        let mut delta: [Vec<TrkRow>; TRK_TYPE_NR] = Default::default();
        let mut offset = 0usize;
        let mut ty = 0usize;
        while bitmap != 0 {
            if bitmap & 1 != 0 {
                let subband = match ty {
                    0..=3 => 4,
                    4..=7 => 3,
                    8..=15 => 1,
                    _ => break,
                };
                let start = offset;
                offset += subband;
                if offset * DELTA_SWINGIDX_SIZE > contents.len() {
                    return None;
                }
                if ty < TRK_TYPE_NR {
                    delta[ty] = (start..offset)
                        .map(|row| {
                            let at = row * DELTA_SWINGIDX_SIZE;
                            core::array::from_fn(|i| contents[at + i] as i8)
                        })
                        .collect();
                }
            }
            ty += 1;
            bitmap >>= 1;
        }
        Some(Self {
            delta,
            from_file: true,
        })
    }

    /// `rtw89_8852b_trk_cfg` (rtw8852b_table.c:22899-22912).
    pub fn built_in() -> Self {
        let mut delta: [Vec<TrkRow>; TRK_TYPE_NR] = Default::default();
        delta[TRK_5GB_N] = TRK_5GB_N_ROWS.to_vec();
        delta[TRK_5GB_P] = TRK_5GB_P_ROWS.to_vec();
        delta[TRK_5GA_N] = TRK_5GA_N_ROWS.to_vec();
        delta[TRK_5GA_P] = TRK_5GA_P_ROWS.to_vec();
        for (ty, row) in [
            (TRK_2GB_N, TRK_2GB_N_ROW),
            (TRK_2GB_P, TRK_2GB_P_ROW),
            (TRK_2GA_N, TRK_2GA_N_ROW),
            (TRK_2GA_P, TRK_2GA_P_ROW),
            (12, TRK_2G_CCK_B_N_ROW),
            (13, TRK_2G_CCK_B_P_ROW),
            (14, TRK_2G_CCK_A_N_ROW),
            (15, TRK_2G_CCK_A_P_ROW),
        ] {
            delta[ty] = alloc::vec![row];
        }
        Self {
            delta,
            from_file: false,
        }
    }

    /// `trk->delta[ty][row]`; zeros where absent (Linux would read a NULL
    /// pointer, which its needed-bitmap check rules out).
    fn row(&self, ty: usize, row: usize) -> TrkRow {
        self.delta[ty]
            .get(row)
            .copied()
            .unwrap_or([0; DELTA_SWINGIDX_SIZE])
    }
}

/// What `rtw8852bx_bb_ctrl_rx_path`'s `rtw8852bx_set_gain_offset` reads:
/// the efuse RX gain offsets, the phycap gain compensation and the RPL
/// biases, as [`dm::GainOffset8852b`] holds them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TssiGain {
    pub rx_gain: RxGain,
    pub gain_comp: Option<[[i8; 5]; 2]>,
    /// `efuse_gain.offset_base[PHY0]` and `rssi_base[PHY0]`.
    pub bases: [i8; 2],
}

/// `rtwdev->tssi` (`struct rtw89_tssi_info`, core.h:6937-6953) and
/// `is_tssi_mode` for an RTL8852BE.
#[derive(Clone, Debug)]
pub struct Tssi {
    efuse: TssiEfuse,
    trk: TxpwrTrk,
    gain: TssiGain,
    mode: [bool; 2],
    alignment_done: [[bool; TSSI_ALIMK_MAX]; 2],
    alignment_value: [[[u32; 4]; TSSI_ALIMK_MAX]; 2],
    check_backup_aligmk: [[bool; TSSI_MAX_CH_NUM]; 2],
    alignment_backup_by_ch: [[[u32; 4]; TSSI_MAX_CH_NUM]; 2],
}

impl Tssi {
    /// The state after `rtw8852b_rfk_init`: TSSI off on both paths and no
    /// alignment saved (`rtwdev->tssi` is zeroed at allocation).
    pub fn new(efuse: TssiEfuse, trk: TxpwrTrk, gain: TssiGain) -> Self {
        Self {
            efuse,
            trk,
            gain,
            mode: [false; 2],
            alignment_done: [[false; TSSI_ALIMK_MAX]; 2],
            alignment_value: [[[0; 4]; TSSI_ALIMK_MAX]; 2],
            check_backup_aligmk: [[false; TSSI_MAX_CH_NUM]; 2],
            alignment_backup_by_ch: [[[0; 4]; TSSI_MAX_CH_NUM]; 2],
        }
    }

    /// `is_tssi_mode[path]`.
    pub fn mode(&self) -> [bool; 2] {
        self.mode
    }

    /// The efuse data this state was built with.
    pub fn efuse(&self) -> &TssiEfuse {
        &self.efuse
    }

    /// The tracking deltas this state was built with.
    pub fn trk(&self) -> &TxpwrTrk {
        &self.trk
    }

    /// `alignment_done[path][band]`, band in `TSSI_ALIMK_2G`..`_5GH` order.
    pub fn alignment_done(&self) -> [[bool; TSSI_ALIMK_MAX]; 2] {
        self.alignment_done
    }
}

/// What one `rtw8852b_tssi` did.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TssiReport {
    /// Each path's alignment: its code word reports came, or the channel's
    /// earlier alignment was reloaded.
    pub aligned: [bool; 2],
    /// Each path's wait to leave TX mode timed out (either `_wait_rx_mode`
    /// before that path's alignment).
    pub rx_mode_timed_out: [bool; 2],
    /// Each path's alignment reloaded the channel's earlier result.
    pub reloaded: [bool; 2],
    pub sch: Sch,
}

/// The path's index and its `RfPath`.
const PATHS: [(usize, RfPath); 2] = [(0, RfPath::A), (1, RfPath::B)];

/// `+ (path << 13)`.
const fn at(reg: u32, path: usize) -> u32 {
    reg + ((path as u32) << 13)
}

/// `sign_extend32(v, index)`.
fn sign_extend32(v: u32, index: u32) -> i32 {
    let shift = 31 - index;
    ((v << shift) as i32) >> shift
}

/// `TSSI_ALIMK_*` of `channel` (rtw8852b_rfk.c:3389-3398).
fn alimk_band(channel: u8) -> usize {
    match channel {
        1..=14 => 0,
        36..=64 => 1,
        100..=144 => 2,
        149..=177 => 3,
        _ => 0,
    }
}

/// `_tssi_rf_setting` (rtw8852b_rfk.c:2719-2728).
fn rf_setting<I: AxIo + ?Sized>(io: &mut I, path: RfPath, chan: &Chan) -> Result<(), AxError> {
    let mask = if chan.band == HwBand::G2 {
        RR_TXPOW_TXG
    } else {
        RR_TXPOW_TXA
    };
    rf::write_rf(io, path, RR_TXPOW, mask, 1)
}

/// `_tssi_set_sys` (rtw8852b_rfk.c:2730-2745).
fn set_sys<I: AxIo + ?Sized>(io: &mut I, path: usize, chan: &Chan) -> Result<(), AxError> {
    parse(io, &TSSI_SYS_DEFS)?;
    let g2 = chan.band == HwBand::G2;
    let table: &[Step] = match (path, g2) {
        (0, true) => &TSSI_SYS_A_DEFS_2G,
        (0, false) => &TSSI_SYS_A_DEFS_5G,
        (_, true) => &TSSI_SYS_B_DEFS_2G,
        (_, false) => &TSSI_SYS_B_DEFS_5G,
    };
    parse(io, table)
}

/// `_tssi_ini_txpwr_ctrl_bb`, `_he_tb`, `_tssi_set_dck` (rtw8852b_rfk.c:
/// 2747-2771): path A's table, or B's.
fn by_path<I: AxIo + ?Sized>(
    io: &mut I,
    path: usize,
    a: &[Step],
    b: &[Step],
) -> Result<(), AxError> {
    parse(io, if path == 0 { a } else { b })
}

/// `_tssi_set_tmeter_tbl` (rtw8852b_rfk.c:2773-2932): the thermal meter
/// from the efuse thermal and the 64 thermal offsets from the tracking
/// deltas of the channel's subband, or 32 and zeros without an efuse
/// thermal.
fn set_tmeter_tbl<I: AxIo + ?Sized>(
    io: &mut I,
    state: &Tssi,
    path: usize,
    chan: &Chan,
) -> Result<(), AxError> {
    let row = match chan.subband {
        Subband::G2 => None,
        Subband::G5Band1 => Some(0),
        Subband::G5Band3 => Some(1),
        Subband::G5Band4 => Some(2),
    };
    let (up, down) = match (path, row) {
        (0, None) => (state.trk.row(TRK_2GA_P, 0), state.trk.row(TRK_2GA_N, 0)),
        (_, None) => (state.trk.row(TRK_2GB_P, 0), state.trk.row(TRK_2GB_N, 0)),
        (0, Some(r)) => (state.trk.row(TRK_5GA_P, r), state.trk.row(TRK_5GA_N, r)),
        (_, Some(r)) => (state.trk.row(TRK_5GB_P, r), state.trk.row(TRK_5GB_N, r)),
    };
    let thermal = state.efuse.thermal[path];
    let tmeter = at(R_P0_TMETER, path);
    let rfctm = at(R_P0_RFCTM, path);
    bb::field32(io, tmeter, B_TMETER_DIS, 0)?;
    bb::field32(io, tmeter, B_TMETER_TRK, 1)?;
    if thermal == 0xFF {
        bb::field32(io, tmeter, B_TMETER, 32)?;
        bb::field32(io, rfctm, B_RFCTM_VAL, 32)?;
        for i in (0..64).step_by(4) {
            bb::write32(io, TSSI_THOF[path] + i, 0)?;
        }
    } else {
        bb::field32(io, tmeter, B_TMETER, thermal.into())?;
        bb::field32(io, rfctm, B_RFCTM_VAL, thermal.into())?;
        let last = DELTA_SWINGIDX_SIZE - 1;
        let mut ofst = [0i8; 64];
        for (j, o) in ofst.iter_mut().take(32).enumerate() {
            *o = down[j.min(last)].wrapping_neg();
        }
        // j from 63 down to 32 takes up[1], up[2], .., then up[29].
        for (k, j) in (32..64).rev().enumerate() {
            ofst[j] = up[(k + 1).min(last)];
        }
        for i in (0..64).step_by(4) {
            let v = u32::from_le_bytes(core::array::from_fn(|b| ofst[i + b] as u8));
            bb::write32(io, TSSI_THOF[path] + i as u32, v)?;
        }
    }
    bb::field32(io, rfctm, B_RFCTM_RDY, 1)?;
    bb::field32(io, rfctm, B_RFCTM_RDY, 0)
}

/// `_tssi_slope_cal_org` (rtw8852b_rfk.c:2942-2955).
fn slope_cal_org<I: AxIo + ?Sized>(io: &mut I, path: usize, chan: &Chan) -> Result<(), AxError> {
    let g2 = chan.band == HwBand::G2;
    let table: &[Step] = match (path, g2) {
        (0, true) => &TSSI_SLOPE_A_DEFS_2G,
        (0, false) => &TSSI_SLOPE_A_DEFS_5G,
        (_, true) => &TSSI_SLOPE_B_DEFS_2G,
        (_, false) => &TSSI_SLOPE_B_DEFS_5G,
    };
    parse(io, table)
}

/// `_tssi_alignment_default(all = true)` (rtw8852b_rfk.c:2957-3013): path
/// A picks its 2.4 GHz table by band, path B by channel 1-14; a channel in
/// no range writes nothing. Every caller passes `all = true`, so the
/// `_part_defs` tables of rtw8852b_rfk_table.c are not ported.
fn alignment_default<I: AxIo + ?Sized>(
    io: &mut I,
    path: usize,
    chan: &Chan,
) -> Result<(), AxError> {
    let ch = chan.channel;
    let table: Option<&[Step]> = if path == 0 {
        if chan.band == HwBand::G2 {
            Some(&TSSI_ALIGN_A_2G_ALL_DEFS)
        } else {
            match ch {
                36..=64 => Some(&TSSI_ALIGN_A_5G1_ALL_DEFS),
                100..=144 => Some(&TSSI_ALIGN_A_5G2_ALL_DEFS),
                149..=177 => Some(&TSSI_ALIGN_A_5G3_ALL_DEFS),
                _ => None,
            }
        }
    } else {
        match ch {
            1..=14 => Some(&TSSI_ALIGN_B_2G_ALL_DEFS),
            36..=64 => Some(&TSSI_ALIGN_B_5G1_ALL_DEFS),
            100..=144 => Some(&TSSI_ALIGN_B_5G2_ALL_DEFS),
            149..=177 => Some(&TSSI_ALIGN_B_5G3_ALL_DEFS),
            _ => None,
        }
    };
    match table {
        Some(table) => parse(io, table),
        None => Ok(()),
    }
}

/// `_tssi_enable` (rtw8852b_rfk.c:3045-3095), with `_tssi_set_tssi_track`
/// and `_tssi_set_txagc_offset_mv_avg` for each path.
fn enable<I: AxIo + ?Sized>(io: &mut I, state: &mut Tssi) -> Result<(), AxError> {
    for (i, path) in PATHS {
        bb::field32(io, at(R_P0_TSSIC, i), B_TSSIC_BYPASS, 0)?;
        // B_P0_TSSI_MV_MIX and path B's B_P1_RFCTM_DEL: the same [19:11].
        bb::field32(io, at(R_P0_TSSI_MV_AVG, i), B_TSSI_MV_MIX, 0x010)?;
        bb::field32(io, at(R_P0_TSSI_MV_AVG, i), B_TSSI_MV_CLR, 0)?;
        bb::field32(io, at(R_P0_TSSI_AVG, i), B_TSSI_EN, 0)?;
        bb::field32(io, at(R_P0_TSSI_AVG, i), B_TSSI_EN, 1)?;
        rf::write_rf(io, path, RR_TXGA_V1, RR_TXGA_V1_TRK_EN, 1)?;
        bb::field32(io, at(R_P0_TSSI_TRK, i), B_TSSI_RFC, 0x3)?;
        bb::field32(io, at(R_P0_TSSI_TRK, i), B_TSSI_OFT, 0xC0)?;
        bb::field32(io, at(R_P0_TSSI_TRK, i), B_TSSI_OFT_EN, 0)?;
        bb::field32(io, at(R_P0_TSSI_TRK, i), B_TSSI_OFT_EN, 1)?;
        state.mode[i] = true;
    }
    Ok(())
}

/// `_tssi_disable` (rtw8852b_rfk.c:3097-3108).
fn disable<I: AxIo + ?Sized>(io: &mut I, state: &mut Tssi) -> Result<(), AxError> {
    for i in 0..2 {
        bb::field32(io, at(R_P0_TSSI_AVG, i), B_TSSI_EN, 0)?;
        bb::field32(io, at(R_P0_TSSI_TRK, i), B_TSSI_RFC, 0x1)?;
        bb::field32(io, at(R_P0_TSSI_MV_AVG, i), B_TSSI_MV_CLR, 0x1)?;
    }
    state.mode = [false; 2];
    Ok(())
}

/// `_tssi_get_cck_group` (rtw8852b_rfk.c:3110-3128).
fn cck_group(ch: u8) -> usize {
    match ch {
        1..=2 => 0,
        3..=5 => 1,
        6..=8 => 2,
        9..=11 => 3,
        12..=13 => 4,
        14 => 5,
        _ => 0,
    }
}

/// `_tssi_get_ofdm_group` (rtw8852b_rfk.c:3136-3202): a group, or the two
/// groups whose values an "extra" channel averages.
fn ofdm_group(ch: u8) -> (usize, bool) {
    match ch {
        1..=2 => (0, false),
        3..=5 => (1, false),
        6..=8 => (2, false),
        9..=11 => (3, false),
        12..=14 => (4, false),
        36..=40 => (5, false),
        41..=43 => (5, true),
        44..=48 => (6, false),
        49..=51 => (6, true),
        52..=56 => (7, false),
        57..=59 => (7, true),
        60..=64 => (8, false),
        100..=104 => (9, false),
        105..=107 => (9, true),
        108..=112 => (10, false),
        113..=115 => (10, true),
        116..=120 => (11, false),
        121..=123 => (11, true),
        124..=128 => (12, false),
        129..=131 => (12, true),
        132..=136 => (13, false),
        137..=139 => (13, true),
        140..=144 => (14, false),
        149..=153 => (15, false),
        154..=156 => (15, true),
        157..=161 => (16, false),
        162..=164 => (16, true),
        165..=169 => (17, false),
        170..=172 => (17, true),
        173..=177 => (18, false),
        _ => (0, false),
    }
}

/// `_tssi_get_trim_group` (rtw8852b_rfk.c:3204-3226): never an extra group.
fn trim_group(ch: u8) -> usize {
    match ch {
        1..=8 => 0,
        9..=14 => 1,
        36..=48 => 2,
        52..=64 => 3,
        100..=112 => 4,
        116..=128 => 5,
        132..=144 => 6,
        149..=177 => 7,
        _ => 0,
    }
}

/// `_tssi_get_ofdm_de` (rtw8852b_rfk.c:3228-3261): an extra group's mean is
/// C's `int` division, toward zero.
fn ofdm_de(efuse: &TssiEfuse, path: usize, ch: u8) -> i8 {
    match ofdm_group(ch) {
        (g, true) => {
            ((i32::from(efuse.mcs[path][g]) + i32::from(efuse.mcs[path][g + 1])) / 2) as i8
        }
        (g, false) => efuse.mcs[path][g],
    }
}

/// `_tssi_get_ofdm_trim_de` (rtw8852b_rfk.c:3263-3298).
fn ofdm_trim_de(efuse: &TssiEfuse, path: usize, ch: u8) -> i8 {
    efuse.trim[path][trim_group(ch)]
}

/// `_tssi_set_efuse_to_de` (rtw8852b_rfk.c:3300-3353): each path's CCK DE
/// (`tssi_cck + trim`) and MCS DE (`tssi_mcs + trim`) into [21:12] of
/// their registers, each followed by its debug read-back.
fn set_efuse_to_de<I: AxIo + ?Sized>(io: &mut I, state: &Tssi, chan: &Chan) -> Result<(), AxError> {
    let ch = chan.channel;
    let efuse = &state.efuse;
    for i in 0..2 {
        let trim_de = i32::from(ofdm_trim_de(efuse, i, ch));
        let val = i32::from(efuse.cck[i][cck_group(ch)]) + trim_de;
        bb::field32(io, TSSI_DE_CCK_LONG[i], TSSI_DE_MASK, val as u32)?;
        bb::field32(io, TSSI_DE_CCK_SHORT[i], TSSI_DE_MASK, val as u32)?;
        bb::read32_mask(io, TSSI_DE_CCK_LONG[i], TSSI_DE_MASK)?;
        let ofdm = i32::from(ofdm_de(efuse, i, ch));
        let trim_de = i32::from(ofdm_trim_de(efuse, i, ch));
        let val = ofdm + trim_de;
        for regs in TSSI_DE_MCS {
            bb::field32(io, regs[i], TSSI_DE_MASK, val as u32)?;
        }
        bb::read32_mask(io, TSSI_DE_MCS[0][i], TSSI_DE_MASK)?;
    }
    Ok(())
}

/// `_tssi_alimentk_dump_result` (rtw8852b_rfk.c:3355-3376): its eight
/// reads, for the debug print only.
fn alimentk_dump<I: AxIo + ?Sized>(io: &mut I, path: usize) -> Result<(), AxError> {
    for reg in [
        R_TSSI_PA_K1,
        R_TSSI_PA_K2,
        R_P0_TSSI_ALIM1,
        R_P0_TSSI_ALIM3,
        R_TSSI_PA_K5,
        R_P0_TSSI_ALIM2,
        R_P0_TSSI_ALIM4,
        R_TSSI_PA_K8,
    ] {
        bb::read32(io, at(reg, path))?;
    }
    Ok(())
}

/// The alignment registers in `alignment_value`'s order: ALIM1, ALIM3,
/// ALIM2, ALIM4.
const ALIM_REGS: [u32; 4] = [
    R_P0_TSSI_ALIM1,
    R_P0_TSSI_ALIM3,
    R_P0_TSSI_ALIM2,
    R_P0_TSSI_ALIM4,
];

fn write_alim<I: AxIo + ?Sized>(io: &mut I, path: usize, values: &[u32; 4]) -> Result<(), AxError> {
    for (reg, &v) in ALIM_REGS.iter().zip(values) {
        bb::field32(io, at(*reg, path), 0xFFFF_FFFF, v)?;
    }
    Ok(())
}

fn read_alim<I: AxIo + ?Sized>(io: &mut I, path: usize) -> Result<[u32; 4], AxError> {
    let mut v = [0; 4];
    for (out, reg) in v.iter_mut().zip(ALIM_REGS) {
        *out = bb::read32(io, at(reg, path))?;
    }
    Ok(v)
}

/// `_tssi_alimentk_done` (rtw8852b_rfk.c:3378-3412): the band's saved
/// alignment back, if any, then the dump.
fn alimentk_done<I: AxIo + ?Sized>(
    io: &mut I,
    state: &Tssi,
    path: usize,
    chan: &Chan,
) -> Result<(), AxError> {
    let band = alimk_band(chan.channel);
    if state.alignment_done[path][band] {
        write_alim(io, path, &state.alignment_value[path][band])?;
    }
    alimentk_dump(io, path)
}

/// `__rtw8852bx_bb_set_plcp_tx` (rtw8852b_common.c:1431-1438).
fn set_plcp_tx<I: AxIo + ?Sized>(io: &mut I) -> Result<(), AxError> {
    parse(io, &PMAC_HT20_MCS7)
}

/// `__rtw8852bx_bb_cfg_tx_path` (rtw8852b_common.c:1529-1548) for
/// `RF_PATH_A`, `_B`, or any other value (only the MAC select mode).
fn cfg_tx_path<I: AxIo + ?Sized>(io: &mut I, tx: Tx) -> Result<(), AxError> {
    bb::field32(io, R_MAC_SEL, B_MAC_SEL_MOD, 7)?;
    let (sel, nss) = match tx {
        Tx::Path(0) => (1, 0),
        Tx::Path(_) => (2, 0),
        Tx::Abcd => return Ok(()),
    };
    bb::field32(io, R_TXPATH_SEL, B_TXPATH_SEL_MSK, sel)?;
    bb::field32(io, R_TXNSS_MAP, B_TXNSS_MAP_MSK, nss)
}

/// `__rtw8852bx_ctrl_btg_bt_rx` (rtw8852b_common.c:1608-1651).
fn ctrl_btg_bt_rx<I: AxIo + ?Sized>(io: &mut I, en: bool) -> Result<(), AxError> {
    let (lna6, tia0, p1, share, seg0, wgt) = if en {
        (0x20, 0x30, 0x0, 1, 0x2, 1)
    } else {
        (0x1A, 0x2A, 0xC, 0, 0x0, 0)
    };
    let e = u32::from(en);
    bb::field32(io, R_PATH0_BT_SHARE_V1, B_BT_SHARE_V1, e)?;
    bb::field32(io, R_PATH0_BT_SHARE_V1, B_BTG_PATH_V1, 0)?;
    bb::field32(io, R_PATH1_G_LNA6_OP1DB_V1, B_PATH1_G_LNA6_OP1DB_V1, lna6)?;
    bb::field32(
        io,
        R_PATH1_G_TIA0_LNA6_OP1DB_V1,
        B_PATH1_G_TIA0_LNA6_OP1DB_V1,
        tia0,
    )?;
    bb::field32(io, R_PATH1_BT_SHARE_V1, B_BT_SHARE_V1, e)?;
    bb::field32(io, R_PATH1_BT_SHARE_V1, B_BTG_PATH_V1, e)?;
    bb::field32(io, R_PMAC_GNT, B_PMAC_GNT_P1, p1)?;
    bb::field32(io, R_CHBW_MOD_V1, B_BT_SHARE, share)?;
    bb::field32(io, R_FC0_BW_V1, B_ANT_RX_BT_SEG0, seg0)?;
    bb::field32(io, R_BT_DYN_DC_EST_EN_V1, B_BT_DYN_DC_EST_EN_MSK, 1)?;
    bb::field32(io, R_GNT_BT_WGT_EN, B_GNT_BT_WGT_EN, wgt)
}

/// `__rtw8852bx_bb_ctrl_rx_path` (rtw8852b_common.c:1653-1702) for
/// `rx_path` (`RF_A`, `RF_B`, `RF_AB`, or `RF_ABCD`, which sets no path),
/// with `rtw8852bx_set_gain_offset(chan->subband_type)`.
fn ctrl_rx_path<I: AxIo + ?Sized>(
    io: &mut I,
    gain: &TssiGain,
    rx_path: u8,
    chan: &Chan,
) -> Result<(), AxError> {
    let limits = match rx_path {
        RF_A => Some((1, 0)),
        RF_B => Some((2, 0)),
        RF_AB => Some((3, 1)),
        _ => None,
    };
    if let Some((ant, ss)) = limits {
        bb::field32(io, R_CHBW_MOD_V1, B_ANT_RX_SEG0, ant)?;
        bb::field32(io, R_FC0_BW_V1, B_ANT_RX_1RCCA_SEG0, ant)?;
        bb::field32(io, R_FC0_BW_V1, B_ANT_RX_1RCCA_SEG1, ant)?;
        bb::field32(io, R_RXHT_MCS_LIMIT, B_RXHT_MCS_LIMIT, ss)?;
        bb::field32(io, R_RXHT_MCS_LIMIT, B_RXVHT_MCS_LIMIT, ss)?;
        bb::field32(io, R_RXHE, B_RXHE_USER_MAX, 4)?;
        bb::field32(io, R_RXHE, B_RXHE_MAX_NSS, ss)?;
        bb::field32(io, R_RXHE, B_RXHETB_MAX_NSS, ss)?;
    }
    let offset = GainOffset8852b {
        rx_gain: &gain.rx_gain,
        gain_comp: gain.gain_comp,
        bases: gain.bases,
    };
    dm::set_gain_offset_8852b_at(
        io,
        &offset,
        chan.subband as usize,
        chan.ofdm_gain_offset(),
        chan.subband == Subband::G2,
    )?;
    let g2 = chan.band == HwBand::G2;
    ctrl_btg_bt_rx(io, g2 && (rx_path == RF_B || rx_path == RF_AB))?;
    let rstb = if rx_path == RF_A {
        R_P0_TXPW_RSTB
    } else {
        R_P1_TXPW_RSTB
    };
    bb::field32(io, rstb, B_TXPW_RSTB_MANON_TSSI, 1)?;
    bb::field32(io, rstb, B_TXPW_RSTB_MANON_TSSI, 3)
}

/// `__rtw8852bx_bb_set_power` (rtw8852b_common.c:1519-1527): the S9 power
/// into `B_TXPWR_MSK`.
fn set_power<I: AxIo + ?Sized>(io: &mut I, pwr_dbm: i16) -> Result<(), AxError> {
    bb::field32(io, R_MAC_SEL, B_MAC_SEL_PWR_EN, 1)?;
    bb::field32(io, R_TXPWR, B_TXPWR_MSK, i32::from(pwr_dbm) as u32)
}

/// `__rtw8852bx_bb_set_pmac_pkt_tx(enable, tx_cnt, period, 20, PHY0)`
/// (rtw8852b_common.c:1440-1517) in `PKTS_TX` mode.
fn set_pmac_pkt_tx<I: AxIo + ?Sized>(
    io: &mut I,
    enable: bool,
    tx_cnt: u16,
    period: u16,
    chan: &Chan,
) -> Result<(), AxError> {
    if !enable {
        // rtw8852bx_stop_pmac_tx.
        bb::field32(io, R_PMAC_TX_PRD, B_PMAC_PTX_EN, 0)?;
        bb::field32(io, R_PD_CTRL, B_PD_HIT_DIS, 0)?;
        if chan.band == HwBand::G2 {
            bb::clear32(io, R_RXCCA, B_RXCCA_DIS)?;
        }
        return Ok(());
    }
    bb::field32(io, R_PMAC_GNT, B_PMAC_GNT_TXEN, 1)?;
    bb::field32(io, R_PMAC_GNT, B_PMAC_GNT_RXEN, 1)?;
    bb::field32(io, R_PMAC_RX_CFG1, B_PMAC_OPT1_MSK, 0x3F)?;
    bb::field32(io, R_RSTB_ASYNC, B_RSTB_ASYNC_ALL, 0)?;
    bb::field32(io, R_PD_CTRL, B_PD_HIT_DIS, 1)?;
    bb::set32(io, R_RXCCA, B_RXCCA_DIS)?;
    bb::field32(io, R_RSTB_ASYNC, B_RSTB_ASYNC_ALL, 1)?;
    // rtw8852bx_start_pmac_tx.
    bb::field32(io, R_PMAC_TX_PRD, B_PMAC_PTX_EN, 1)?;
    bb::field32(io, R_PMAC_TX_PRD, B_PMAC_TX_PRD_MSK, period.into())?;
    bb::field32(io, R_PMAC_TX_CNT, B_PMAC_TX_CNT_MSK, tx_cnt.into())?;
    bb::field32(io, R_PMAC_TX_CTRL, B_PMAC_TXEN_DIS, 1)?;
    bb::field32(io, R_PMAC_TX_CTRL, B_PMAC_TXEN_DIS, 0)
}

/// `__rtw8852bx_bb_tx_mode_switch(PHY0, 0)` (rtw8852b_common.c:1550-1566).
fn tx_mode_switch<I: AxIo + ?Sized>(io: &mut I) -> Result<(), AxError> {
    bb::field32(io, R_PMAC_GNT, B_PMAC_GNT_TXEN, 0)?;
    bb::field32(io, R_PMAC_GNT, B_PMAC_GNT_RXEN, 0)?;
    bb::field32(io, R_PMAC_RX_CFG1, B_PMAC_OPT1_MSK, 0)?;
    bb::field32(io, R_PMAC_RXMOD, B_PMAC_RXMOD_MSK, 0)?;
    bb::field32(io, R_MAC_SEL, B_MAC_SEL_DPD_EN, 0)?;
    bb::field32(io, R_MAC_SEL, B_MAC_SEL_MOD, 0)?;
    bb::field32(io, R_MAC_SEL, B_MAC_SEL_PWR_EN, 0)
}

/// `struct rtw8852bx_bb_tssi_bak` (rtw8852b_common.h:106-114).
#[derive(Clone, Copy, Debug)]
struct TssiBak {
    tx_path: u32,
    rx_path: u32,
    rfmode: [u32; 4],
    tx_pwr: i32,
}

/// The RF mode registers `TssiBak::rfmode` holds, in order.
const RFMODE_REGS: [u32; 4] = [
    R_P0_RFMODE,
    R_P0_RFMODE_FTM_RX,
    R_P1_RFMODE,
    R_P1_RFMODE_FTM_RX,
];

/// `__rtw8852bx_bb_backup_tssi` (rtw8852b_common.c:1568-1582).
fn backup_tssi<I: AxIo + ?Sized>(io: &mut I) -> Result<TssiBak, AxError> {
    let tx_path = bb::read32_mask(io, R_TXPATH_SEL, B_TXPATH_SEL_MSK)?;
    let rx_path = bb::read32_mask(io, R_CHBW_MOD_V1, B_ANT_RX_SEG0)?;
    let mut rfmode = [0; 4];
    for (out, reg) in rfmode.iter_mut().zip(RFMODE_REGS) {
        *out = bb::read32(io, reg)?;
    }
    let tmp = bb::read32_mask(io, R_TXPWR, B_TXPWR_MSK)?;
    Ok(TssiBak {
        tx_path,
        rx_path,
        rfmode,
        tx_pwr: sign_extend32(tmp, 8),
    })
}

/// `__rtw8852bx_bb_restore_tssi` (rtw8852b_common.c:1584-1601).
fn restore_tssi<I: AxIo + ?Sized>(io: &mut I, bak: &TssiBak) -> Result<(), AxError> {
    bb::field32(io, R_TXPATH_SEL, B_TXPATH_SEL_MSK, bak.tx_path)?;
    let nss = if bak.tx_path == u32::from(RF_AB) {
        4
    } else {
        0
    };
    bb::field32(io, R_TXNSS_MAP, B_TXNSS_MAP_MSK, nss)?;
    bb::field32(io, R_CHBW_MOD_V1, B_ANT_RX_SEG0, bak.rx_path)?;
    bb::field32(io, R_MAC_SEL, B_MAC_SEL_PWR_EN, 1)?;
    for (reg, &v) in RFMODE_REGS.iter().zip(&bak.rfmode) {
        bb::field32(io, *reg, 0xFFFF_FFFF, v)?;
    }
    // The s16 S9 power, truncated by the mask as Linux's write is.
    bb::field32(io, R_TXPWR, B_TXPWR_MSK, bak.tx_pwr as u32)
}

/// What `_tssi_hw_tx` transmits on: a path (`RF_PATH_A`/`_B`) or
/// `RF_PATH_ABCD`, which leaves the TX path alone and selects RX path
/// `RF_ABCD`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Tx {
    Path(usize),
    Abcd,
}

/// `_tssi_hw_tx` (rtw8852b_rfk.c:3414-3437) with `rtw8852bx`'s helpers.
fn hw_tx<I: AxIo + ?Sized>(
    io: &mut I,
    gain: &TssiGain,
    tx: Tx,
    pwr_dbm: i16,
    enable: bool,
    chan: &Chan,
) -> Result<(), AxError> {
    if enable {
        let rx_path = match tx {
            Tx::Path(0) => RF_A,
            Tx::Path(_) => RF_B,
            Tx::Abcd => RF_ABCD,
        };
        set_plcp_tx(io)?;
        cfg_tx_path(io, tx)?;
        ctrl_rx_path(io, gain, rx_path, chan)?;
        set_power(io, pwr_dbm)?;
    }
    set_pmac_pkt_tx(io, enable, 100, 5000, chan)
}

/// `_tssi_get_cw_report` (rtw8852b_rfk.c:3488-3561): for each of the two
/// powers, the trigger pulsed, a PMAC burst (on `path`, then on every
/// path), up to 100 reads 30 us apart for the code word's ready bit, the
/// code word, the burst stopped. `None` when one never became ready (the
/// burst stopped first).
fn cw_report<I: AxIo + ?Sized>(
    io: &mut I,
    gain: &TssiGain,
    path: usize,
    power: &[i16; 4],
    chan: &Chan,
) -> Result<Option<[u32; 2]>, AxError> {
    let trigger = at(R_P0_TSSI_AVG, path);
    let mut rpt = [0; 2];
    for (j, out) in rpt.iter_mut().enumerate() {
        bb::field32(io, trigger, B_TSSI_EN, 0)?;
        bb::field32(io, trigger, B_TSSI_EN, 1)?;
        bb::read32_mask(io, R_TX_COUNTER, MASKLWORD)?;
        // The "[TSSI PA K] 0x%x = 0x%08x" print's read.
        bb::read32(io, trigger)?;
        let tx = if j == 0 { Tx::Path(path) } else { Tx::Abcd };
        hw_tx(io, gain, tx, power[j], true, chan)?;
        bb::read32_mask(io, R_TX_COUNTER, MASKLWORD)?;
        let mut ready = false;
        for _ in 0..100 {
            if bb::read32_mask(io, TSSI_CW_RPT[path], B_TSSI_CWRPT_RDY)? != 0 {
                ready = true;
                break;
            }
            io.delay_us(30);
            bb::read32_mask(io, R_TX_COUNTER, MASKLWORD)?;
        }
        if !ready {
            hw_tx(io, gain, Tx::Path(path), power[j], false, chan)?;
            return Ok(None);
        }
        *out = bb::read32_mask(io, TSSI_CW_RPT[path], B_TSSI_CWRPT)?;
        hw_tx(io, gain, Tx::Path(path), power[j], false, chan)?;
        bb::read32_mask(io, R_TX_COUNTER, MASKLWORD)?;
    }
    Ok(Some(rpt))
}

/// `_tssi_ch_to_idx` (rtw8852b_rfk.c:3470-3486).
fn ch_to_idx(channel: u8) -> usize {
    let ch = usize::from(channel);
    match channel {
        1..=14 => ch - 1,
        36..=64 => (ch - 36) / 2 + 14,
        100..=144 => (ch - 100) / 2 + 15 + 14,
        149..=177 => (ch - 149) / 2 + 38 + 14,
        _ => 0,
    }
}

/// `_tssi_alimentk`'s eight saved BB registers (rtw8852b_rfk.c:3566-3567).
const ALIMK_BB_REGS: [u32; 8] = [
    0x5820, 0x7820, 0x4978, 0x58E4, 0x78E4, 0x49C0, 0x0D18, 0x0D80,
];

/// How one path's `_tssi_alimentk` ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Alimk {
    Reloaded,
    Aligned,
    NoReport,
}

/// `_tssi_alimentk` (rtw8852b_rfk.c:3563-3737): the channel's earlier
/// alignment back if it has one; else the BB set up for averaging, the
/// code words at 48 and 20 (quarter-dBm) on the path, the three alignment
/// offsets from them and the default code words, saved for the band and
/// the channel; then the BB, the TSSI backup and the TX mode restored.
fn alimentk<I: AxIo + ?Sized>(
    io: &mut I,
    state: &mut Tssi,
    path: usize,
    chan: &Chan,
) -> Result<Alimk, AxError> {
    const POWER: [i16; 4] = [48, 20, 4, 4];
    let ch_idx = ch_to_idx(chan.channel);
    if state.check_backup_aligmk[path][ch_idx] {
        let values = state.alignment_backup_by_ch[path][ch_idx];
        write_alim(io, path, &values)?;
        alimentk_dump(io, path)?;
        return Ok(Alimk::Reloaded);
    }
    let band = alimk_band(chan.channel);
    let bak = backup_tssi(io)?;
    let mut saved = [0u32; 8];
    for (out, reg) in saved.iter_mut().zip(ALIMK_BB_REGS) {
        *out = bb::read32(io, reg)?;
    }
    bb::field32(io, at(R_P0_TSSI_AVG, 0), B_TSSI_AVG, 0x8)?;
    bb::field32(io, at(R_P0_TSSI_AVG, 1), B_TSSI_AVG, 0x8)?;
    bb::field32(io, at(R_P0_TSSI_MV_AVG, 0), B_TSSI_MV_AVG, 0x2)?;
    bb::field32(io, at(R_P0_TSSI_MV_AVG, 1), B_TSSI_MV_AVG, 0x2)?;

    let gain = state.gain;
    let outcome = match cw_report(io, &gain, path, &POWER, chan)? {
        None => Alimk::NoReport,
        Some(rpt) => {
            let default = |io: &mut I, k: usize| -> Result<i32, AxError> {
                let tmp =
                    bb::read32_mask(io, TSSI_CW_DEFAULT_ADDR[path][k], TSSI_CW_DEFAULT_MASK[k])?;
                Ok(sign_extend32(tmp, 8))
            };
            // u32 arithmetic in C, kept to 32 bits by the s32.
            let cw_default = default(io, 1)?;
            let offset_1 = (rpt[0] as i32)
                .wrapping_sub((i32::from(POWER[0]) - i32::from(POWER[1])) * 2)
                .wrapping_sub(rpt[1] as i32)
                .wrapping_add(cw_default);
            let diff = offset_1.wrapping_sub(cw_default);
            let offset_2 = default(io, 2)?.wrapping_add(diff);
            let offset_3 = default(io, 3)?.wrapping_add(diff);
            let prep = |mask: u32, v: i32| ((v as u32) << mask.trailing_zeros()) & mask;
            let tmp = prep(B_TSSI_ALIM11, offset_1)
                | prep(B_TSSI_ALIM12, offset_2)
                | prep(B_TSSI_ALIM13, offset_3);
            bb::field32(io, at(R_P0_TSSI_ALIM1, path), B_TSSI_ALIM, tmp)?;
            bb::field32(io, at(R_P0_TSSI_ALIM2, path), B_TSSI_ALIM, tmp)?;
            // The "tssi_alim_offset" print's four reads.
            bb::read32_mask(io, at(R_P0_TSSI_ALIM3, path), B_TSSI_ALIM13)?;
            for mask in [B_TSSI_ALIM11, B_TSSI_ALIM12, B_TSSI_ALIM13] {
                bb::read32_mask(io, at(R_P0_TSSI_ALIM1, path), mask)?;
            }
            state.alignment_done[path][band] = true;
            state.alignment_value[path][band] = read_alim(io, path)?;
            state.check_backup_aligmk[path][ch_idx] = true;
            state.alignment_backup_by_ch[path][ch_idx] = read_alim(io, path)?;
            Alimk::Aligned
        }
    };
    // out:
    for (reg, &v) in ALIMK_BB_REGS.iter().zip(&saved) {
        bb::field32(io, *reg, 0xFFFF_FFFF, v)?;
    }
    restore_tssi(io, &bak)?;
    tx_mode_switch(io)?;
    Ok(outcome)
}

/// `rtw8852b_tssi(PHY0, hwtx_en = true)` on `chan` (see the module
/// documentation). A failed scheduler pause or resume is kept in the
/// report, not returned, as Linux goes on without it; an I/O error returns
/// at once.
pub fn tssi<I: AxIo + ?Sized>(
    io: &mut I,
    regs: &mut H2cReg,
    state: &mut Tssi,
    chan: &Chan,
) -> Result<TssiReport, AxError> {
    let mut report = TssiReport::default();
    disable(io, state)?;
    for (i, path) in PATHS {
        rf_setting(io, path, chan)?;
        set_sys(io, i, chan)?;
        by_path(io, i, &TSSI_INIT_TXPWR_DEFS_A, &TSSI_INIT_TXPWR_DEFS_B)?;
        by_path(
            io,
            i,
            &TSSI_INIT_TXPWR_HE_TB_DEFS_A,
            &TSSI_INIT_TXPWR_HE_TB_DEFS_B,
        )?;
        by_path(io, i, &TSSI_DCK_DEFS_A, &TSSI_DCK_DEFS_B)?;
        set_tmeter_tbl(io, state, i, chan)?;
        by_path(io, i, &TSSI_DAC_GAIN_DEFS_A, &TSSI_DAC_GAIN_DEFS_B)?;
        slope_cal_org(io, i, chan)?;
        alignment_default(io, i, chan)?;
        by_path(io, i, &TSSI_SLOPE_DEFS_A, &TSSI_SLOPE_DEFS_B)?;

        let tx_en = report.sch.stop(io, regs);
        // _tmac_tx_pause(true): _wait_rx_mode on both paths.
        let waited = wait_rx_mode(io)?;
        for (out, w) in report.rx_mode_timed_out.iter_mut().zip(waited) {
            *out |= w;
        }
        match alimentk(io, state, i, chan)? {
            Alimk::Reloaded => {
                report.aligned[i] = true;
                report.reloaded[i] = true;
            }
            Alimk::Aligned => report.aligned[i] = true,
            Alimk::NoReport => {}
        }
        report.sch.resume(io, regs, tx_en);
    }
    enable(io, state)?;
    set_efuse_to_de(io, state, chan)?;
    Ok(report)
}

/// `rtw8852b_tssi_scan(PHY0, chan)`, the band-changed notify: TSSI off,
/// then per path its RF setting, system tables and thermal meter, and the
/// band's saved alignment or the default one; then TSSI on and the efuse
/// DE values.
pub fn tssi_scan<I: AxIo + ?Sized>(
    io: &mut I,
    state: &mut Tssi,
    chan: &Chan,
) -> Result<(), AxError> {
    let band = alimk_band(chan.channel);
    disable(io, state)?;
    for (i, path) in PATHS {
        rf_setting(io, path, chan)?;
        set_sys(io, i, chan)?;
        set_tmeter_tbl(io, state, i, chan)?;
        if state.alignment_done[i][band] {
            alimentk_done(io, state, i, chan)?;
        } else {
            alignment_default(io, i, chan)?;
        }
    }
    enable(io, state)?;
    set_efuse_to_de(io, state, chan)
}

/// `rtw8852b_wifi_scan_notify(start, PHY0)` with
/// `rtw8852b_tssi_default_txagc`: at a scan's start, [`tssi`] when neither
/// path is in TSSI mode (its report returned), else nothing; at its end,
/// both offsets back to 0xC0 with their enables pulsed and each path's
/// saved alignment back, between the two debug prints' reads.
pub fn scan_notify<I: AxIo + ?Sized>(
    io: &mut I,
    regs: &mut H2cReg,
    state: &mut Tssi,
    chan: &Chan,
    start: bool,
) -> Result<Option<TssiReport>, AxError> {
    if start {
        if !state.mode[0] && !state.mode[1] {
            return tssi(io, regs, state, chan).map(Some);
        }
        return Ok(None);
    }
    let trk = [at(R_P0_TSSI_TRK, 0), at(R_P0_TSSI_TRK, 1)];
    for reg in trk {
        bb::read32_mask(io, reg, B_TSSI_OFT)?;
    }
    for reg in trk {
        bb::field32(io, reg, B_TSSI_OFT, 0xC0)?;
    }
    for reg in trk {
        bb::field32(io, reg, B_TSSI_OFT_EN, 0)?;
        bb::field32(io, reg, B_TSSI_OFT_EN, 1)?;
    }
    alimentk_done(io, state, 0, chan)?;
    alimentk_done(io, state, 1, chan)?;
    for reg in trk {
        bb::read32_mask(io, reg, B_TSSI_OFT)?;
    }
    Ok(None)
}

// rtw8852b_table.c:14602-14668, `rtw89_8852b_trk_cfg`'s rows.
const TRK_5GB_N_ROWS: [TrkRow; 3] = [
    [
        0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 6, 6, 6, 6, 7, 7, 7, 7, 8,
    ],
    [
        0, 1, 1, 1, 1, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 5, 5, 5, 5, 6, 6, 6, 6, 7, 7, 7, 8, 8, 8, 8,
    ],
    [
        0, 1, 1, 2, 2, 2, 3, 3, 4, 4, 4, 5, 5, 6, 6, 6, 7, 7, 8, 8, 8, 9, 9, 10, 10, 10, 11, 11,
        12, 12,
    ],
];
const TRK_5GB_P_ROWS: [TrkRow; 3] = [
    [
        0, 1, 1, 1, 1, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 5, 5, 5, 5, 6, 6, 6, 6, 7, 7, 7, 8, 8, 8, 8,
    ],
    [
        0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 6, 6, 6, 6, 7, 7, 7, 7, 8,
    ],
    [
        0, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 5, 5, 5, 5, 6, 6, 6, 7, 7, 7, 7, 8, 8, 8, 9,
    ],
];
const TRK_5GA_N_ROWS: [TrkRow; 3] = [
    [
        0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 2, 2, 2, 2, 2, 2, 2, 2, 3, 3, 3, 3, 3, 3, 3, 3, 3, 4, 4, 4,
    ],
    [
        0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 3, 3, 3, 3, 3, 3,
    ],
    [
        0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 3, 3, 3, 3, 3, 3,
    ],
];
const TRK_5GA_P_ROWS: [TrkRow; 3] = [
    [
        0, 1, 1, 1, 1, 2, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 6, 6, 6, 6, 7, 7, 7, 7,
    ],
    [
        0, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 6, 6, 6, 7, 7, 7, 7, 8, 8, 8, 9,
    ],
    [
        0, 1, 1, 1, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 5, 5, 5, 6, 6, 6, 6, 7, 7, 7, 8, 8, 8, 9, 9, 9,
    ],
];
const TRK_2GB_N_ROW: TrkRow = [
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
    -1, -2, -2,
];
const TRK_2GB_P_ROW: TrkRow = [
    0, 1, 1, 1, 1, 1, 2, 2, 2, 2, 2, 2, 3, 3, 3, 3, 3, 4, 4, 4, 4, 4, 5, 5, 5, 5, 5, 5, 6, 6,
];
const TRK_2GA_N_ROW: TrkRow = [0; DELTA_SWINGIDX_SIZE];
const TRK_2GA_P_ROW: TrkRow = [
    0, 1, 1, 1, 1, 1, 1, 1, 2, 2, 2, 2, 2, 2, 3, 3, 3, 3, 3, 3, 3, 4, 4, 4, 4, 4, 4, 5, 5, 5,
];
const TRK_2G_CCK_B_N_ROW: TrkRow = [
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
    -1, -1,
];
const TRK_2G_CCK_B_P_ROW: TrkRow = [
    0, 1, 1, 1, 1, 1, 2, 2, 2, 2, 2, 3, 3, 3, 3, 3, 4, 4, 4, 4, 4, 4, 5, 5, 5, 5, 5, 6, 6, 6,
];
const TRK_2G_CCK_A_N_ROW: TrkRow = [
    0, 0, 0, 0, 0, 0, 0, 0, -1, -1, -1, -1, -1, -1, -1, -2, -2, -2, -2, -2, -2, -2, -2, -3, -3, -3,
    -3, -3, -3, -3,
];
const TRK_2G_CCK_A_P_ROW: TrkRow = [
    0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
];

// rtw8852b_rfk_table.c:239.
const TSSI_SYS_DEFS: [Step; 17] = [
    Wm(0x12A8, 0xF, 0x5),
    Wm(0x32A8, 0xF, 0x5),
    Wm(0x12BC, 0x000F_FFF0, 0x5555),
    Wm(0x32BC, 0x000F_FFF0, 0x5555),
    Wm(0x300, 0xFF00_0000, 0x16),
    Wm(0x304, 0xFF, 0x19),
    Wm(0x314, 0xFFFF_0000, 0x2041),
    Wm(0x318, 0xFFFF_FFFF, 0x2041),
    Wm(0x318, 0xFFFF_FFFF, 0x2001_2041),
    Wm(0x20, 0x6000, 0x3),
    Wm(0x24, 0x6000, 0x3),
    Wm(0x704, 0xFFFF_0000, 0x601E),
    Wm(0x2704, 0xFFFF_0000, 0x601E),
    Wm(0x700, 0xF000_0000, 0x4),
    Wm(0x2700, 0xF000_0000, 0x4),
    Wm(0x650, 0x3C00_0000, 0x0),
    Wm(0x2650, 0x3C00_0000, 0x0),
];
// rtw8852b_rfk_table.c:261.
const TSSI_SYS_A_DEFS_2G: [Step; 4] = [
    Wm(0x120C, 0xFF, 0x33),
    Wm(0x12C0, 0x0FF0_0000, 0x33),
    Wm(0x58F8, 0x4000_0000, 0x1),
    Wm(0x304, 0xFF00, 0x1E),
];
// rtw8852b_rfk_table.c:270.
const TSSI_SYS_A_DEFS_5G: [Step; 4] = [
    Wm(0x120C, 0xFF, 0x44),
    Wm(0x12C0, 0x0FF0_0000, 0x44),
    Wm(0x58F8, 0x4000_0000, 0x0),
    Wm(0x304, 0xFF00, 0x1D),
];
// rtw8852b_rfk_table.c:279.
const TSSI_SYS_B_DEFS_2G: [Step; 4] = [
    Wm(0x32C0, 0x0FF0_0000, 0x33),
    Wm(0x320C, 0xFF, 0x33),
    Wm(0x78F8, 0x4000_0000, 0x1),
    Wm(0x304, 0xFF00, 0x1E),
];
// rtw8852b_rfk_table.c:288.
const TSSI_SYS_B_DEFS_5G: [Step; 4] = [
    Wm(0x32C0, 0x0FF0_0000, 0x44),
    Wm(0x320C, 0xFF, 0x44),
    Wm(0x78F8, 0x4000_0000, 0x0),
    Wm(0x304, 0xFF00, 0x1D),
];
// rtw8852b_rfk_table.c:297.
const TSSI_INIT_TXPWR_DEFS_A: [Step; 39] = [
    Wm(0x566C, 0x1000, 0x0),
    Wm(0x5800, 0xFFFF_FFFF, 0x003F_807F),
    Wm(0x580C, 0x7F, 0x40),
    Wm(0x580C, 0x0FFF_FF00, 0x40),
    Wm(0x5810, 0xFFFF_FFFF, 0x5901_0000),
    Wm(0x5814, 0x01FF_FFFF, 0x0002_D000),
    Wm(0x5814, 0xF800_0000, 0x0),
    Wm(0x5818, 0xFFFF_FFFF, 0x002C_1800),
    Wm(0x581C, 0x3FFF_FFFF, 0x1DC8_0280),
    Wm(0x5820, 0xFFFF_FFFF, 0x2080),
    Wm(0x580C, 0x1000_0000, 0x1),
    Wm(0x580C, 0x4000_0000, 0x1),
    Wm(0x5834, 0x3FFF_FFFF, 0x0001_15F2),
    Wm(0x5838, 0x7FFF_FFFF, 0x121),
    Wm(0x5854, 0x3FFF_FFFF, 0x0001_15F2),
    Wm(0x5858, 0x7FFF_FFFF, 0x121),
    Wm(0x5860, 0x8000_0000, 0x0),
    Wm(0x5864, 0x07FF_FFFF, 0x0008_01FF),
    Wm(0x5898, 0xFFFF_FFFF, 0x0),
    Wm(0x589C, 0xFFFF_FFFF, 0x0),
    Wm(0x58A4, 0xFF, 0x16),
    Wm(0x58B0, 0xFFFF_FFFF, 0x0),
    Wm(0x58B4, 0x7FFF_FFFF, 0x0A00_2000),
    Wm(0x58B8, 0x7FFF_FFFF, 0x7628),
    Wm(0x58BC, 0x07FF_FFFF, 0x07A7_807F),
    Wm(0x58C0, 0xFFFE_0000, 0x3F),
    Wm(0x58C4, 0xFFFF_FFFF, 0x0003_FFFF),
    Wm(0x58C8, 0x00FF_FFFF, 0x0),
    Wm(0x58C8, 0xF000_0000, 0x0),
    Wm(0x58CC, 0xFFFF_FFFF, 0x0),
    Wm(0x58D0, 0x07FF_FFFF, 0x0200_8101),
    Wm(0x58D4, 0xFF, 0x0),
    Wm(0x58D4, 0x0003_FE00, 0xFF),
    Wm(0x58D4, 0x07FC_0000, 0x100),
    Wm(0x58D8, 0xFFFF_FFFF, 0x8008_016C),
    Wm(0x58DC, 0x0001_FFFF, 0x807F),
    Wm(0x58DC, 0xFFF0_0000, 0x800),
    Wm(0x58F0, 0x0003_FFFF, 0x1FF),
    Wm(0x58F4, 0x000F_FFFF, 0x0),
];
// rtw8852b_rfk_table.c:341.
const TSSI_INIT_TXPWR_DEFS_B: [Step; 39] = [
    Wm(0x566C, 0x1000, 0x0),
    Wm(0x7800, 0xFFFF_FFFF, 0x003F_807F),
    Wm(0x780C, 0x7F, 0x40),
    Wm(0x780C, 0x0FFF_FF00, 0x40),
    Wm(0x7810, 0xFFFF_FFFF, 0x5901_0000),
    Wm(0x7814, 0x01FF_FFFF, 0x0002_D000),
    Wm(0x7814, 0xF800_0000, 0x0),
    Wm(0x7818, 0xFFFF_FFFF, 0x002C_1800),
    Wm(0x781C, 0x3FFF_FFFF, 0x1DC8_0280),
    Wm(0x7820, 0xFFFF_FFFF, 0x2080),
    Wm(0x780C, 0x1000_0000, 0x1),
    Wm(0x780C, 0x4000_0000, 0x1),
    Wm(0x7834, 0x3FFF_FFFF, 0x0001_15F2),
    Wm(0x7838, 0x7FFF_FFFF, 0x121),
    Wm(0x7854, 0x3FFF_FFFF, 0x0001_15F2),
    Wm(0x7858, 0x7FFF_FFFF, 0x121),
    Wm(0x7860, 0x8000_0000, 0x0),
    Wm(0x7864, 0x07FF_FFFF, 0x0008_01FF),
    Wm(0x7898, 0xFFFF_FFFF, 0x0),
    Wm(0x789C, 0xFFFF_FFFF, 0x0),
    Wm(0x78A4, 0xFF, 0x16),
    Wm(0x78B0, 0xFFFF_FFFF, 0x0),
    Wm(0x78B4, 0x7FFF_FFFF, 0x0A00_2000),
    Wm(0x78B8, 0x7FFF_FFFF, 0x7628),
    Wm(0x78BC, 0x07FF_FFFF, 0x07A7_807F),
    Wm(0x78C0, 0xFFFE_0000, 0x3F),
    Wm(0x78C4, 0xFFFF_FFFF, 0x0003_FFFF),
    Wm(0x78C8, 0x00FF_FFFF, 0x0),
    Wm(0x78C8, 0xF000_0000, 0x0),
    Wm(0x78CC, 0xFFFF_FFFF, 0x0),
    Wm(0x78D0, 0x07FF_FFFF, 0x0200_8101),
    Wm(0x78D4, 0xFF, 0x0),
    Wm(0x78D4, 0x0003_FE00, 0xFF),
    Wm(0x78D4, 0x07FC_0000, 0x100),
    Wm(0x78D8, 0xFFFF_FFFF, 0x8008_016C),
    Wm(0x78DC, 0x0001_FFFF, 0x807F),
    Wm(0x78DC, 0xFFF0_0000, 0x800),
    Wm(0x78F0, 0x0003_FFFF, 0x1FF),
    Wm(0x78F4, 0x000F_FFFF, 0x0),
];
// rtw8852b_rfk_table.c:385.
const TSSI_INIT_TXPWR_HE_TB_DEFS_A: [Step; 2] =
    [Wm(0x58A0, 0xFFFF_FFFF, 0xFE), Wm(0x58E4, 0x7F, 0x1F)];
// rtw8852b_rfk_table.c:392.
const TSSI_INIT_TXPWR_HE_TB_DEFS_B: [Step; 2] =
    [Wm(0x78A0, 0xFFFF_FFFF, 0xFE), Wm(0x78E4, 0x7F, 0x1F)];
// rtw8852b_rfk_table.c:399.
const TSSI_DCK_DEFS_A: [Step; 3] = [
    Wm(0x580C, 0x0FFF_0000, 0x0),
    Wm(0x5814, 0x003F_F000, 0xEF),
    Wm(0x5814, 0x1800_0000, 0x0),
];
// rtw8852b_rfk_table.c:407.
const TSSI_DCK_DEFS_B: [Step; 3] = [
    Wm(0x780C, 0x0FFF_0000, 0x0),
    Wm(0x7814, 0x003F_F000, 0xEF),
    Wm(0x7814, 0x1800_0000, 0x0),
];
// rtw8852b_rfk_table.c:415.
const TSSI_DAC_GAIN_DEFS_A: [Step; 52] = [
    Wm(0x58B0, 0x400, 0x1),
    Wm(0x58B0, 0xFFF, 0x0),
    Wm(0x58B0, 0x800, 0x1),
    Wm(0x5A00, 0xFFFF_FFFF, 0x0),
    Wm(0x5A04, 0xFFFF_FFFF, 0x0),
    Wm(0x5A08, 0xFFFF_FFFF, 0x0),
    Wm(0x5A0C, 0xFFFF_FFFF, 0x0),
    Wm(0x5A10, 0xFFFF_FFFF, 0x0),
    Wm(0x5A14, 0xFFFF_FFFF, 0x0),
    Wm(0x5A18, 0xFFFF_FFFF, 0x0),
    Wm(0x5A1C, 0xFFFF_FFFF, 0x0),
    Wm(0x5A20, 0xFFFF_FFFF, 0x0),
    Wm(0x5A24, 0xFFFF_FFFF, 0x0),
    Wm(0x5A28, 0xFFFF_FFFF, 0x0),
    Wm(0x5A2C, 0xFFFF_FFFF, 0x0),
    Wm(0x5A30, 0xFFFF_FFFF, 0x0),
    Wm(0x5A34, 0xFFFF_FFFF, 0x0),
    Wm(0x5A38, 0xFFFF_FFFF, 0x0),
    Wm(0x5A3C, 0xFFFF_FFFF, 0x0),
    Wm(0x5A40, 0xFFFF_FFFF, 0x0),
    Wm(0x5A44, 0xFFFF_FFFF, 0x0),
    Wm(0x5A48, 0xFFFF_FFFF, 0x0),
    Wm(0x5A4C, 0xFFFF_FFFF, 0x0),
    Wm(0x5A50, 0xFFFF_FFFF, 0x0),
    Wm(0x5A54, 0xFFFF_FFFF, 0x0),
    Wm(0x5A58, 0xFFFF_FFFF, 0x0),
    Wm(0x5A5C, 0xFFFF_FFFF, 0x0),
    Wm(0x5A60, 0xFFFF_FFFF, 0x0),
    Wm(0x5A64, 0xFFFF_FFFF, 0x0),
    Wm(0x5A68, 0xFFFF_FFFF, 0x0),
    Wm(0x5A6C, 0xFFFF_FFFF, 0x0),
    Wm(0x5A70, 0xFFFF_FFFF, 0x0),
    Wm(0x5A74, 0xFFFF_FFFF, 0x0),
    Wm(0x5A78, 0xFFFF_FFFF, 0x0),
    Wm(0x5A7C, 0xFFFF_FFFF, 0x0),
    Wm(0x5A80, 0xFFFF_FFFF, 0x0),
    Wm(0x5A84, 0xFFFF_FFFF, 0x0),
    Wm(0x5A88, 0xFFFF_FFFF, 0x0),
    Wm(0x5A8C, 0xFFFF_FFFF, 0x0),
    Wm(0x5A90, 0xFFFF_FFFF, 0x0),
    Wm(0x5A94, 0xFFFF_FFFF, 0x0),
    Wm(0x5A98, 0xFFFF_FFFF, 0x0),
    Wm(0x5A9C, 0xFFFF_FFFF, 0x0),
    Wm(0x5AA0, 0xFFFF_FFFF, 0x0),
    Wm(0x5AA4, 0xFFFF_FFFF, 0x0),
    Wm(0x5AA8, 0xFFFF_FFFF, 0x0),
    Wm(0x5AAC, 0xFFFF_FFFF, 0x0),
    Wm(0x5AB0, 0xFFFF_FFFF, 0x0),
    Wm(0x5AB4, 0xFFFF_FFFF, 0x0),
    Wm(0x5AB8, 0xFFFF_FFFF, 0x0),
    Wm(0x5ABC, 0xFFFF_FFFF, 0x0),
    Wm(0x5AC0, 0xFFFF_FFFF, 0x0),
];
// rtw8852b_rfk_table.c:472.
const TSSI_DAC_GAIN_DEFS_B: [Step; 51] = [
    Wm(0x78B0, 0xFFF, 0x0),
    Wm(0x78B0, 0x800, 0x1),
    Wm(0x7A00, 0xFFFF_FFFF, 0x0),
    Wm(0x7A04, 0xFFFF_FFFF, 0x0),
    Wm(0x7A08, 0xFFFF_FFFF, 0x0),
    Wm(0x7A0C, 0xFFFF_FFFF, 0x0),
    Wm(0x7A10, 0xFFFF_FFFF, 0x0),
    Wm(0x7A14, 0xFFFF_FFFF, 0x0),
    Wm(0x7A18, 0xFFFF_FFFF, 0x0),
    Wm(0x7A1C, 0xFFFF_FFFF, 0x0),
    Wm(0x7A20, 0xFFFF_FFFF, 0x0),
    Wm(0x7A24, 0xFFFF_FFFF, 0x0),
    Wm(0x7A28, 0xFFFF_FFFF, 0x0),
    Wm(0x7A2C, 0xFFFF_FFFF, 0x0),
    Wm(0x7A30, 0xFFFF_FFFF, 0x0),
    Wm(0x7A34, 0xFFFF_FFFF, 0x0),
    Wm(0x7A38, 0xFFFF_FFFF, 0x0),
    Wm(0x7A3C, 0xFFFF_FFFF, 0x0),
    Wm(0x7A40, 0xFFFF_FFFF, 0x0),
    Wm(0x7A44, 0xFFFF_FFFF, 0x0),
    Wm(0x7A48, 0xFFFF_FFFF, 0x0),
    Wm(0x7A4C, 0xFFFF_FFFF, 0x0),
    Wm(0x7A50, 0xFFFF_FFFF, 0x0),
    Wm(0x7A54, 0xFFFF_FFFF, 0x0),
    Wm(0x7A58, 0xFFFF_FFFF, 0x0),
    Wm(0x7A5C, 0xFFFF_FFFF, 0x0),
    Wm(0x7A60, 0xFFFF_FFFF, 0x0),
    Wm(0x7A64, 0xFFFF_FFFF, 0x0),
    Wm(0x7A68, 0xFFFF_FFFF, 0x0),
    Wm(0x7A6C, 0xFFFF_FFFF, 0x0),
    Wm(0x7A70, 0xFFFF_FFFF, 0x0),
    Wm(0x7A74, 0xFFFF_FFFF, 0x0),
    Wm(0x7A78, 0xFFFF_FFFF, 0x0),
    Wm(0x7A7C, 0xFFFF_FFFF, 0x0),
    Wm(0x7A80, 0xFFFF_FFFF, 0x0),
    Wm(0x7A84, 0xFFFF_FFFF, 0x0),
    Wm(0x7A88, 0xFFFF_FFFF, 0x0),
    Wm(0x7A8C, 0xFFFF_FFFF, 0x0),
    Wm(0x7A90, 0xFFFF_FFFF, 0x0),
    Wm(0x7A94, 0xFFFF_FFFF, 0x0),
    Wm(0x7A98, 0xFFFF_FFFF, 0x0),
    Wm(0x7A9C, 0xFFFF_FFFF, 0x0),
    Wm(0x7AA0, 0xFFFF_FFFF, 0x0),
    Wm(0x7AA4, 0xFFFF_FFFF, 0x0),
    Wm(0x7AA8, 0xFFFF_FFFF, 0x0),
    Wm(0x7AAC, 0xFFFF_FFFF, 0x0),
    Wm(0x7AB0, 0xFFFF_FFFF, 0x0),
    Wm(0x7AB4, 0xFFFF_FFFF, 0x0),
    Wm(0x7AB8, 0xFFFF_FFFF, 0x0),
    Wm(0x7ABC, 0xFFFF_FFFF, 0x0),
    Wm(0x7AC0, 0xFFFF_FFFF, 0x0),
];
// rtw8852b_rfk_table.c:528.
const TSSI_SLOPE_A_DEFS_2G: [Step; 12] = [
    Wm(0x5608, 0x07FF_FFFF, 0x0080_1008),
    Wm(0x560C, 0x07FF_FFFF, 0x0020_1020),
    Wm(0x5610, 0x07FF_FFFF, 0x0020_1008),
    Wm(0x5614, 0x07FF_FFFF, 0x0080_4008),
    Wm(0x5618, 0x07FF_FFFF, 0x0020_1008),
    Wm(0x561C, 0x1FF, 0x8),
    Wm(0x561C, 0xFFFF_0000, 0x808),
    Wm(0x5620, 0xFFFF_FFFF, 0x0808_1E28),
    Wm(0x5624, 0xFFFF_FFFF, 0x0808_0808),
    Wm(0x5628, 0xFFFF_FFFF, 0x0808_1E28),
    Wm(0x562C, 0xFFFF, 0x808),
    Wm(0x581C, 0x0010_0000, 0x1),
];
// rtw8852b_rfk_table.c:545.
const TSSI_SLOPE_A_DEFS_5G: [Step; 12] = [
    Wm(0x5608, 0x07FF_FFFF, 0x0020_1008),
    Wm(0x560C, 0x07FF_FFFF, 0x0020_1020),
    Wm(0x5610, 0x07FF_FFFF, 0x0020_1008),
    Wm(0x5614, 0x07FF_FFFF, 0x0020_1008),
    Wm(0x5618, 0x07FF_FFFF, 0x0020_1008),
    Wm(0x561C, 0x1FF, 0x8),
    Wm(0x561C, 0xFFFF_0000, 0x808),
    Wm(0x5620, 0xFFFF_FFFF, 0x0808_1E08),
    Wm(0x5624, 0xFFFF_FFFF, 0x0808_0808),
    Wm(0x5628, 0xFFFF_FFFF, 0x0808_0808),
    Wm(0x562C, 0xFFFF, 0x808),
    Wm(0x581C, 0x0010_0000, 0x1),
];
// rtw8852b_rfk_table.c:562.
const TSSI_SLOPE_B_DEFS_2G: [Step; 12] = [
    Wm(0x7608, 0x07FF_FFFF, 0x0080_1008),
    Wm(0x760C, 0x07FF_FFFF, 0x0020_1020),
    Wm(0x7610, 0x07FF_FFFF, 0x0020_1008),
    Wm(0x7614, 0x07FF_FFFF, 0x0080_4008),
    Wm(0x7618, 0x07FF_FFFF, 0x0020_1008),
    Wm(0x761C, 0x1FF, 0x8),
    Wm(0x761C, 0xFFFF_0000, 0x808),
    Wm(0x7620, 0xFFFF_FFFF, 0x0808_1E28),
    Wm(0x7624, 0xFFFF_FFFF, 0x0808_0808),
    Wm(0x7628, 0xFFFF_FFFF, 0x0808_1E28),
    Wm(0x762C, 0xFFFF, 0x808),
    Wm(0x781C, 0x0010_0000, 0x1),
];
// rtw8852b_rfk_table.c:579.
const TSSI_SLOPE_B_DEFS_5G: [Step; 12] = [
    Wm(0x7608, 0x07FF_FFFF, 0x0020_1008),
    Wm(0x760C, 0x07FF_FFFF, 0x0020_1020),
    Wm(0x7610, 0x07FF_FFFF, 0x0020_1008),
    Wm(0x7614, 0x07FF_FFFF, 0x0020_1008),
    Wm(0x7618, 0x07FF_FFFF, 0x0020_1008),
    Wm(0x761C, 0x1FF, 0x8),
    Wm(0x761C, 0xFFFF_0000, 0x808),
    Wm(0x7620, 0xFFFF_FFFF, 0x0808_1E08),
    Wm(0x7624, 0xFFFF_FFFF, 0x0808_0808),
    Wm(0x7628, 0xFFFF_FFFF, 0x0808_0808),
    Wm(0x762C, 0xFFFF, 0x808),
    Wm(0x781C, 0x0010_0000, 0x1),
];
// rtw8852b_rfk_table.c:596.
const TSSI_ALIGN_A_2G_ALL_DEFS: [Step; 9] = [
    Wm(0x5604, 0x8000_0000, 0x1),
    Wm(0x5600, 0x3FFF_FFFF, 0x3F2D_2721),
    Wm(0x5604, 0x003F_FFFF, 0x0001_0101),
    Wm(0x5630, 0x3FFF_FFFF, 0x01EF_27AF),
    Wm(0x5634, 0x3FFF_FFFF, 0x75),
    Wm(0x5638, 0x000F_FFFF, 0x0),
    Wm(0x563C, 0x3FFF_FFFF, 0x017F_13AE),
    Wm(0x5640, 0x3FFF_FFFF, 0x6E),
    Wm(0x5644, 0x000F_FFFF, 0x0),
];
// rtw8852b_rfk_table.c:619.
const TSSI_ALIGN_A_5G1_ALL_DEFS: [Step; 9] = [
    Wm(0x5604, 0x8000_0000, 0x1),
    Wm(0x5600, 0x3FFF_FFFF, 0x3F2D_2721),
    Wm(0x5604, 0x003F_FFFF, 0x0001_0101),
    Wm(0x5630, 0x3FFF_FFFF, 0x0160_37E7),
    Wm(0x5634, 0x3FFF_FFFF, 0x6F),
    Wm(0x5638, 0x000F_FFFF, 0x0),
    Wm(0x563C, 0x3FFF_FFFF, 0x0),
    Wm(0x5640, 0x3FFF_FFFF, 0x0),
    Wm(0x5644, 0x000F_FFFF, 0x0),
];
// rtw8852b_rfk_table.c:642.
const TSSI_ALIGN_A_5G2_ALL_DEFS: [Step; 9] = [
    Wm(0x5604, 0x8000_0000, 0x1),
    Wm(0x5600, 0x3FFF_FFFF, 0x3F2D_2721),
    Wm(0x5604, 0x003F_FFFF, 0x0001_0101),
    Wm(0x5630, 0x3FFF_FFFF, 0x01F0_53F1),
    Wm(0x5634, 0x3FFF_FFFF, 0x70),
    Wm(0x5638, 0x000F_FFFF, 0x0),
    Wm(0x563C, 0x3FFF_FFFF, 0x0),
    Wm(0x5640, 0x3FFF_FFFF, 0x0),
    Wm(0x5644, 0x000F_FFFF, 0x0),
];
// rtw8852b_rfk_table.c:665.
const TSSI_ALIGN_A_5G3_ALL_DEFS: [Step; 9] = [
    Wm(0x5604, 0x8000_0000, 0x1),
    Wm(0x5600, 0x3FFF_FFFF, 0x3F2D_2721),
    Wm(0x5604, 0x003F_FFFF, 0x0001_0101),
    Wm(0x5630, 0x3FFF_FFFF, 0x01C0_47EE),
    Wm(0x5634, 0x3FFF_FFFF, 0x70),
    Wm(0x5638, 0x000F_FFFF, 0x0),
    Wm(0x563C, 0x3FFF_FFFF, 0x0),
    Wm(0x5640, 0x3FFF_FFFF, 0x0),
    Wm(0x5644, 0x000F_FFFF, 0x0),
];
// rtw8852b_rfk_table.c:688.
const TSSI_ALIGN_B_2G_ALL_DEFS: [Step; 9] = [
    Wm(0x7604, 0x8000_0000, 0x1),
    Wm(0x7600, 0x3FFF_FFFF, 0x3F2D_2721),
    Wm(0x7604, 0x003F_FFFF, 0x0001_0101),
    Wm(0x7630, 0x3FFF_FFFF, 0x01FF_2BB5),
    Wm(0x7634, 0x3FFF_FFFF, 0x78),
    Wm(0x7638, 0x000F_FFFF, 0x0),
    Wm(0x763C, 0x3FFF_FFFF, 0x018F_2BB0),
    Wm(0x7640, 0x3FFF_FFFF, 0x72),
    Wm(0x7644, 0x000F_FFFF, 0x0),
];
// rtw8852b_rfk_table.c:711.
const TSSI_ALIGN_B_5G1_ALL_DEFS: [Step; 9] = [
    Wm(0x7604, 0x8000_0000, 0x1),
    Wm(0x7600, 0x3FFF_FFFF, 0x3F2D_2721),
    Wm(0x7604, 0x003F_FFFF, 0x0001_0101),
    Wm(0x7630, 0x3FFF_FFFF, 0x0090_03DA),
    Wm(0x7634, 0x3FFF_FFFF, 0x69),
    Wm(0x7638, 0x000F_FFFF, 0x0),
    Wm(0x763C, 0x3FFF_FFFF, 0x0),
    Wm(0x7640, 0x3FFF_FFFF, 0x0),
    Wm(0x7644, 0x000F_FFFF, 0x0),
];
// rtw8852b_rfk_table.c:734.
const TSSI_ALIGN_B_5G2_ALL_DEFS: [Step; 9] = [
    Wm(0x7604, 0x8000_0000, 0x1),
    Wm(0x7600, 0x3FFF_FFFF, 0x3F2D_2721),
    Wm(0x7604, 0x003F_FFFF, 0x0001_0101),
    Wm(0x7630, 0x3FFF_FFFF, 0x0130_27E6),
    Wm(0x7634, 0x3FFF_FFFF, 0x69),
    Wm(0x7638, 0x000F_FFFF, 0x0),
    Wm(0x763C, 0x3FFF_FFFF, 0x0),
    Wm(0x7640, 0x3FFF_FFFF, 0x0),
    Wm(0x7644, 0x000F_FFFF, 0x0),
];
// rtw8852b_rfk_table.c:757.
const TSSI_ALIGN_B_5G3_ALL_DEFS: [Step; 9] = [
    Wm(0x7604, 0x8000_0000, 0x1),
    Wm(0x7600, 0x3FFF_FFFF, 0x3F2D_2721),
    Wm(0x7604, 0x003F_FFFF, 0x0001_0101),
    Wm(0x7630, 0x3FFF_FFFF, 0x0090_03DA),
    Wm(0x7634, 0x3FFF_FFFF, 0x69),
    Wm(0x7638, 0x000F_FFFF, 0x0),
    Wm(0x763C, 0x3FFF_FFFF, 0x0),
    Wm(0x7640, 0x3FFF_FFFF, 0x0),
    Wm(0x7644, 0x000F_FFFF, 0x0),
];
// rtw8852b_rfk_table.c:780.
const TSSI_SLOPE_DEFS_A: [Step; 3] = [
    Wm(0x5814, 0x800, 0x1),
    Wm(0x581C, 0x2000_0000, 0x1),
    Wm(0x5814, 0x2000_0000, 0x1),
];
// rtw8852b_rfk_table.c:788.
const TSSI_SLOPE_DEFS_B: [Step; 3] = [
    Wm(0x7814, 0x800, 0x1),
    Wm(0x781C, 0x2000_0000, 0x1),
    Wm(0x7814, 0x2000_0000, 0x1),
];
// rtw8852b_common.c:14 `rtw8852bx_pmac_ht20_mcs7_tbl`.
const PMAC_HT20_MCS7: [Step; 120] = [
    Wm(0x4580, 0xFFFF, 0x0),
    Wm(0x4580, 0xFFFF_0000, 0x0),
    Wm(0x4584, 0xFFFF, 0x0),
    Wm(0x4584, 0xFFFF_0000, 0x0),
    Wm(0x4580, 0xFFFF, 0x1),
    Wm(0x4578, 0x00FF_FFFF, 0x0002_018B),
    Wm(0x4570, 0x03FF_FFFF, 0x7),
    Wm(0x4574, 0x03FF_FFFF, 0x0003_2407),
    Wm(0x45B8, 0x10, 0x0),
    Wm(0x45B8, 0x100, 0x0),
    Wm(0x45B8, 0x80, 0x0),
    Wm(0x45B8, 0x8, 0x0),
    Wm(0x45A0, 0xFF00, 0x0),
    Wm(0x45A0, 0xFF00_0000, 0x1),
    Wm(0x45A4, 0xFF00, 0x2),
    Wm(0x45A4, 0xFF00_0000, 0x3),
    Wm(0x45B8, 0x20, 0x0),
    Wm(0x4568, 0xE000_0000, 0x0),
    Wm(0x45B8, 0x2, 0x1),
    Wm(0x456C, 0xE000_0000, 0x0),
    Wm(0x45B4, 0x6000, 0x0),
    Wm(0x45B4, 0x1800, 0x1),
    Wm(0x45B8, 0x40, 0x0),
    Wm(0x45B8, 0x4, 0x0),
    Wm(0x45B8, 0x200, 0x0),
    Wm(0x4598, 0xF800_0000, 0x0),
    Wm(0x45B8, 0x0010_0000, 0x0),
    Wm(0x45A8, 0xFC0, 0x0),
    Wm(0x45B8, 0x0020_0000, 0x0),
    Wm(0x45B0, 0x38, 0x0),
    Wm(0x45B0, 0x1C0, 0x0),
    Wm(0x45A0, 0xFF, 0x0),
    Wm(0x45B8, 0x0040_0000, 0x0),
    Wm(0x4590, 0x7FF, 0x0),
    Wm(0x45B0, 0xE00, 0x0),
    Wm(0x45AC, 0x1F, 0x0),
    Wm(0x45B8, 0x0080_0000, 0x0),
    Wm(0x45A8, 0x0003_F000, 0x0),
    Wm(0x45B8, 0x0100_0000, 0x0),
    Wm(0x45B0, 0x7000, 0x0),
    Wm(0x45B0, 0x0003_8000, 0x0),
    Wm(0x45A0, 0x00FF_0000, 0x0),
    Wm(0x45B8, 0x0200_0000, 0x0),
    Wm(0x4590, 0x003F_F800, 0x0),
    Wm(0x45B0, 0x001C_0000, 0x0),
    Wm(0x45AC, 0x3E0, 0x0),
    Wm(0x45B8, 0x0400_0000, 0x0),
    Wm(0x45A8, 0x00FC_0000, 0x0),
    Wm(0x45B8, 0x0800_0000, 0x0),
    Wm(0x45B0, 0x00E0_0000, 0x0),
    Wm(0x45B0, 0x0700_0000, 0x0),
    Wm(0x45A4, 0xFF, 0x0),
    Wm(0x45B8, 0x1000_0000, 0x0),
    Wm(0x4594, 0x7FF, 0x0),
    Wm(0x45B0, 0x3800_0000, 0x0),
    Wm(0x45AC, 0x7C00, 0x0),
    Wm(0x45B8, 0x2000_0000, 0x0),
    Wm(0x45A8, 0x3F00_0000, 0x0),
    Wm(0x45B8, 0x4000_0000, 0x0),
    Wm(0x45B4, 0x7, 0x0),
    Wm(0x45B4, 0x38, 0x0),
    Wm(0x45A4, 0x00FF_0000, 0x0),
    Wm(0x45B8, 0x8000_0000, 0x0),
    Wm(0x4594, 0x003F_F800, 0x0),
    Wm(0x45B4, 0x1C0, 0x0),
    Wm(0x4598, 0xF800_0000, 0x0),
    Wm(0x45B8, 0x0010_0000, 0x0),
    Wm(0x45A8, 0xFC0, 0x7),
    Wm(0x45B8, 0x0020_0000, 0x0),
    Wm(0x45B0, 0x38, 0x0),
    Wm(0x45B0, 0x1C0, 0x0),
    Wm(0x45A0, 0xFF, 0x0),
    Wm(0x45B4, 0x0600_0000, 0x0),
    Wm(0x45B0, 0x7, 0x0),
    Wm(0x45B8, 0x0008_0000, 0x0),
    Wm(0x45A8, 0x3F, 0x0),
    Wm(0x457C, 0xFFE0_0000, 0x1),
    Wm(0x4530, 0xFFFF_FFFF, 0x0),
    Wm(0x4588, 0x3FFF, 0x0),
    Wm(0x4598, 0x1FF, 0x0),
    Wm(0x4534, 0xFFFF_FFFF, 0x0),
    Wm(0x4538, 0xFFFF_FFFF, 0x0),
    Wm(0x453C, 0xFFFF_FFFF, 0x0),
    Wm(0x4588, 0x0FFF_C000, 0x0),
    Wm(0x4598, 0x0003_FE00, 0x0),
    Wm(0x4540, 0xFFFF_FFFF, 0x0),
    Wm(0x4544, 0xFFFF_FFFF, 0x0),
    Wm(0x4548, 0xFFFF_FFFF, 0x0),
    Wm(0x458C, 0x3FFF, 0x0),
    Wm(0x4598, 0x07FC_0000, 0x0),
    Wm(0x454C, 0xFFFF_FFFF, 0x0),
    Wm(0x4550, 0xFFFF_FFFF, 0x0),
    Wm(0x4554, 0xFFFF_FFFF, 0x0),
    Wm(0x458C, 0x0FFF_C000, 0x0),
    Wm(0x459C, 0x1FF, 0x0),
    Wm(0x4558, 0xFFFF_FFFF, 0x0),
    Wm(0x455C, 0xFFFF_FFFF, 0x0),
    Wm(0x4530, 0xFFFF_FFFF, 0x4E79_0001),
    Wm(0x4588, 0x3FFF, 0x0),
    Wm(0x4598, 0x1FF, 0x1),
    Wm(0x4534, 0xFFFF_FFFF, 0x0),
    Wm(0x4538, 0xFFFF_FFFF, 0x4B),
    Wm(0x45AC, 0x3800_0000, 0x7),
    Wm(0x4588, 0xF000_0000, 0x0),
    Wm(0x459C, 0x7E00_0000, 0x0),
    Wm(0x45B8, 0x0004_0000, 0x0),
    Wm(0x45B8, 0x0002_0000, 0x0),
    Wm(0x4590, 0xFFC0_0000, 0x0),
    Wm(0x45B8, 0x4000, 0x0),
    Wm(0x4578, 0xFF00_0000, 0x0),
    Wm(0x45B8, 0x400, 0x0),
    Wm(0x45B8, 0x800, 0x0),
    Wm(0x45B8, 0x1000, 0x0),
    Wm(0x45B8, 0x2000, 0x0),
    Wm(0x45B4, 0x0001_8000, 0x0),
    Wm(0x45AC, 0x0780_0000, 0x0),
    Wm(0x45B4, 0x600, 0x2),
    Wm(0x459C, 0x0001_FE00, 0x80),
    Wm(0x45AC, 0x0007_8000, 0x3),
    Wm(0x459C, 0x01FE_0000, 0x1),
];

#[cfg(test)]
mod tests;
