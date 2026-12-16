// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2019-2022  Realtek Corporation
//! The RTL8852BE's IQ imbalance and LO leakage calibration, `rtw8852b_iqk(PHY0)`
//! (pinned rtw8852b_rfk.c:3761-3776), which `rtw8852b_rfk_channel` runs per
//! channel: the coex RFK START, the TX scheduler paused through the
//! firmware's register mailbox ([`Sch`]), `_wait_rx_mode` (RF_AB),
//! `_iqk_init` (:1538-1567), `_iqk` (:1628-1647) on path A then B, the
//! scheduler resumed and the coex RFK STOP.
//!
//! `_doiqk` (:1596-1626) on each path: `iqk_times` counted, `_iqk_get_ch_info`
//! (:1386-1432), the BB and the path's RF registers backed up
//! ([`super::dpk::backup_bb`], [`super::dpk::backup_rf`]), the non-DBCC
//! MAC/BB set-up `rtw8852b_set_nondbcc_path01` (:121-154), `_iqk_preset`
//! (:1493-1512), `_iqk_by_path` (:1347-1384: the TX clock, up to three LOK
//! tries with a rising `ibias`, the wideband TX K over four groups, the RX
//! clock and set-up, the wideband RX K over four groups, `_iqk_info_iqk`),
//! `_iqk_restore` (:1439-1465), `rtw8852b_restore_nondbcc_path01`
//! (:156-175) and the backups restored. Its ONESHOT coex notifies touch no
//! register (coex.c:9429-9433 returns before any for an IQK-type one-shot).
//!
//! Every one-shot is `_iqk_one_shot` (:815-868) with `_iqk_check_cal`
//! (:253-275): its `read_poll_timeout_atomic(.., 1, 8200, ..)` of the NCTL
//! report byte for 0x55; Linux only logs a timeout and carries on, with the
//! K counted as failed, and so does this. `is_nbiqk` is never set (`_iqk_init`
//! clears it), so the narrowband `_iqk_nbtxk`/`_iqk_nbrxk` never run and are
//! not here; `iqk_bw` is 20 MHz ([`Chan`] has no other width), so the 80 MHz
//! RX clock never runs. `rfk_mcc.table_idx` is 0 with one channel context
//! (`rtw8852b_mcc_get_ch_info` finds or replaces entry 0). The register
//! reads Linux makes only for its debug prints are kept, as [`super`] keeps
//! them (spec ruling S1.4): `_iqk_check_cal`'s `R_NCTL_RPT`, `_lok_res_table`'s
//! RF 0x7C, `_iqk_preset`'s two, `_iqk_get_ch_info`'s RF 0x18 and
//! `R_CIRST`, `_iqk_info_iqk`'s three result reads.
use super::super::bb;
use super::super::chan::{Chan, HwBand};
use super::super::coex;
use super::super::elements::RfPath;
use super::super::h2creg::H2cReg;
use super::super::io::{AxError, AxIo, Polled, poll_sample_atomic};
use super::super::rf::{self, RFREG_MASK};
use super::super::variant::Variant;
use super::dpk::{backup_bb, backup_rf, restore_bb, restore_rf};
use super::{RR_MOD, RR_MOD_MASK, RR_RSV1, RR_RSV1_RST, Sch, Step, Wm, parse, wait_rx_mode};

/// `MASKBYTE0` and `MASKDWORD` (core.h).
const MASKBYTE0: u32 = 0xFF;
const MASKDWORD: u32 = 0xFFFF_FFFF;

/// `RTW8852B_IQK_VER` (rtw8852b_rfk.c:18).
const IQK_VER: u32 = 0x2A;
/// `RTW8852B_RXK_GROUP_NR` (rtw8852b_rfk.c:20).
const RXK_GROUP_NR: usize = 4;

// reg.h: BB (KIP) registers.
/// `R_NCTL_CFG` (reg.h:10126); `R_NCTL_RPT` / `B_NCTL_RPT_FLG` b26
/// (:10131-10132); `R_NCTL_N1` / `B_NCTL_N1_CIP` [7:0] (:10133-10134).
const R_NCTL_CFG: u32 = 0x8000;
const R_NCTL_RPT: u32 = 0x8008;
const B_NCTL_RPT_FLG: u32 = 1 << 26;
const R_NCTL_N1: u32 = 0x8010;
const B_NCTL_N1_CIP: u32 = 0xFF;
/// `R_IQK_DIF4` / `B_IQK_DIF4_TXT` [11:0] (reg.h:10143, 10145).
const R_IQK_DIF4: u32 = 0x802C;
const B_IQK_DIF4_TXT: u32 = 0xFFF;
/// `R_KIP_SYSCFG` (reg.h:10165).
const R_KIP_SYSCFG: u32 = 0x8088;
/// `R_COEF_SEL` / `B_COEF_SEL_IQC` b0 (reg.h:10214, 10216).
const R_COEF_SEL: u32 = 0x8104;
const B_COEF_SEL_IQC: u32 = 1 << 0;
/// `R_CFIR_SYS` (reg.h:10222); `R_IQK_RES` with `B_IQK_RES_K` b28,
/// `B_IQK_RES_TXCFIR` [11:8] and `B_IQK_RES_RXCFIR` [3:0] (:10223-10226);
/// `R_TXIQC` and `R_RXIQC` (:10227-10228). Path B's are 0x100 above.
const R_CFIR_SYS: u32 = 0x8120;
const R_IQK_RES: u32 = 0x8124;
const B_IQK_RES_K: u32 = 1 << 28;
const B_IQK_RES_TXCFIR: u32 = 0xF00;
const B_IQK_RES_RXCFIR: u32 = 0xF;
const R_TXIQC: u32 = 0x8138;
const R_RXIQC: u32 = 0x813C;
/// `R_CFIR_LUT` with `B_CFIR_LUT_SEL` b8, `_SET` b4, `_G3` b3, `_G2` b2,
/// `_GP_V1` [2:0] and `_GP` [1:0] (reg.h:10242-10250).
const R_CFIR_LUT: u32 = 0x8154;
const B_CFIR_LUT_SEL: u32 = 1 << 8;
const B_CFIR_LUT_SET: u32 = 1 << 4;
const B_CFIR_LUT_G3: u32 = 1 << 3;
const B_CFIR_LUT_G2: u32 = 1 << 2;
const B_CFIR_LUT_GP_V1: u32 = 0x7;
const B_CFIR_LUT_GP: u32 = 0x3;
/// `R_KIP_IQP` (reg.h:10270).
const R_KIP_IQP: u32 = 0x81CC;
/// `R_IQRSN` with `B_IQRSN_K1` b28 and `B_IQRSN_K2` b16 (reg.h:10289-10291).
const R_IQRSN: u32 = 0x8220;
const B_IQRSN_K1: u32 = 1 << 28;
const B_IQRSN_K2: u32 = 1 << 16;
/// `R_IQKINF` with `B_IQKINF_VER` [31:24], `_FAIL` [3:0], `_F_RX` b3,
/// `_FTX` b2, `_FFIN` b1, `_FCOR` b0 (reg.h:10309-10317); `R_IQKCH` with
/// `B_IQKCH_CH` [15:8], `_BW` [7:4], `_BAND` [3:0] (:10318-10321);
/// `R_IQKINF2` with `B_IQKINF2_FCNT` [23:16] and `_KCNT` [15:8]
/// (:10322-10324).
const R_IQKINF: u32 = 0x9FE0;
const B_IQKINF_VER: u32 = 0xFF00_0000;
const B_IQKINF_FAIL: u32 = 0xF;
const B_IQKINF_F_RX: u32 = 1 << 3;
const B_IQKINF_FTX: u32 = 1 << 2;
const B_IQKINF_FFIN: u32 = 1 << 1;
const B_IQKINF_FCOR: u32 = 1 << 0;
const R_IQKCH: u32 = 0x9FE4;
const B_IQKCH_CH: u32 = 0xFF00;
const B_IQKCH_BW: u32 = 0xF0;
const B_IQKCH_BAND: u32 = 0xF;
const R_IQKINF2: u32 = 0x9FE8;
const B_IQKINF2_FCNT: u32 = 0xFF_0000;
const B_IQKINF2_KCNT: u32 = 0xFF00;
/// `R_P0_RFCTM` / `B_P0_RFCTM_EN` b29 (reg.h:9897-9899).
const R_P0_RFCTM: u32 = 0x5864;
const B_P0_RFCTM_EN: u32 = 1 << 29;
/// `R_P0_NRBW` / `B_P0_NRBW_DBG` b30 (reg.h:9098-9099); `R_P1_DBGMOD` /
/// `B_P1_DBGMOD_ON` b30 (:9439-9440).
const R_P0_NRBW: u32 = 0x12B8;
const B_P0_NRBW_DBG: u32 = 1 << 30;
const R_P1_DBGMOD: u32 = 0x32B8;
const B_P1_DBGMOD_ON: u32 = 1 << 30;
/// `R_ANAPAR_PW15` / `B_ANAPAR_PW15` [31:24] (reg.h:8839-8840); `R_ANAPAR`
/// / `B_ANAPAR_15` [31:16] (:8843-8844); `R_CIRST` / `B_CIRST_SYN` [11:10]
/// (:8856-8857).
const R_ANAPAR_PW15: u32 = 0x030C;
const B_ANAPAR_PW15: u32 = 0xFF00_0000;
const R_ANAPAR: u32 = 0x032C;
const B_ANAPAR_15: u32 = 0xFFFF_0000;
const R_CIRST: u32 = 0x035C;
const B_CIRST_SYN: u32 = 0xC00;
/// `R_P0_RXCK` / `R_P1_RXCK` with `B_P0_RXCK_ON` b19 and `_VAL` [18:16]
/// (reg.h:9083-9088, 9427-9431); `R_UPD_CLK_ADC` with `B_UPD_CLK_ADC_VAL`
/// [26:25] and `_ON` b24 (:8886-8889).
const R_P0_RXCK: u32 = 0x12A0;
const R_P1_RXCK: u32 = 0x32A0;
const B_RXCK_ON: u32 = 1 << 19;
const B_RXCK_VAL: u32 = 0x7_0000;
const R_UPD_CLK_ADC: u32 = 0x0700;
const B_UPD_CLK_ADC_VAL: u32 = 0x0600_0000;
const B_UPD_CLK_ADC_ON: u32 = 1 << 24;
/// The NCTL report byte a one-shot polls (`0xbff8`, `MASKBYTE0`).
const R_NCTL_DONE: u32 = 0xBFF8;

// reg.h: RF registers.
/// `RR_MOD_IQK` [19:4] and `RR_MOD_RGM` [13:4] of `RR_MOD` (reg.h:8537,
/// 8541).
const RR_MOD_IQK: u32 = 0xF_FFF0;
const RR_MOD_RGM: u32 = 0x3FF0;
/// `RR_LOKVB` with `RR_LOKVB_COI` [19:14] and `_COQ` [9:4] (reg.h:8571-8573).
const RR_LOKVB: u32 = 0x0A;
const RR_LOKVB_COI: u32 = 0xF_C000;
const RR_LOKVB_COQ: u32 = 0x3F0;
/// `RR_TXIG` with `RR_TXIG_TG` [16:12], `_GR1` [6:4], `_GR0` [1:0]
/// (reg.h:8574-8577).
const RR_TXIG: u32 = 0x11;
const RR_TXIG_TG: u32 = 0x1_F000;
const RR_TXIG_GR1: u32 = 0x70;
const RR_TXIG_GR0: u32 = 0x3;
/// `RR_CFGCH` (reg.h:8581), `RR_RXKPLL` (:8617), `RR_RSV4` (:8620).
const RR_CFGCH: u32 = 0x18;
const RR_RSV4: u32 = 0x1F;
/// `RR_RXK` with `RR_RXK_SEL2G` b8 and `_SEL5G` b7 (reg.h:8623-8625).
const RR_RXK: u32 = 0x20;
const RR_RXK_SEL2G: u32 = 1 << 8;
const RR_RXK_SEL5G: u32 = 1 << 7;
/// `RR_LUTWA` / `RR_LUTWA_M1` [7:0] (reg.h:8627-8629), `RR_LUTWD0` (:8632).
const RR_LUTWA: u32 = 0x33;
const RR_LUTWA_M1: u32 = 0xFF;
const RR_LUTWD0: u32 = 0x3F;
/// `RR_TXG1` with `RR_TXG1_ATT2` b19 and `_ATT1` b11, `RR_TXG2` /
/// `RR_TXG2_ATT0` b11, `RR_TXGA` / `RR_TXGA_LOK_EXT` [4:0]
/// (reg.h:8642-8650).
const RR_TXG1: u32 = 0x51;
const RR_TXG1_ATT2: u32 = 1 << 19;
const RR_TXG1_ATT1: u32 = 1 << 11;
const RR_TXG2: u32 = 0x52;
const RR_TXG2_ATT0: u32 = 1 << 11;
const RR_TXGA: u32 = 0x55;
const RR_TXGA_LOK_EXT: u32 = 0x1F;
/// `RR_TXMO` with `RR_TXMO_COI` [19:15] and `_COQ` [14:10]
/// (reg.h:8658-8660).
const RR_TXMO: u32 = 0x58;
const RR_TXMO_COI: u32 = 0xF_8000;
const RR_TXMO_COQ: u32 = 0x7C00;
/// `RR_BIASA` / `RR_BIASA_A` [2:0] (reg.h:8671, 8678).
const RR_BIASA: u32 = 0x60;
const RR_BIASA_A: u32 = 0x7;
/// `RR_TXVBUF` / `RR_TXVBUF_DACEN` b5 (reg.h:8688-8689).
const RR_TXVBUF: u32 = 0x7C;
const RR_TXVBUF_DACEN: u32 = 1 << 5;
/// `RR_RXBB` with `RR_RXBB_C2G` [16:10] and `_C1G` [9:8] (reg.h:8696-8700).
const RR_RXBB: u32 = 0x83;
const RR_RXBB_C2G: u32 = 0x1_FC00;
const RR_RXBB_C1G: u32 = 0x300;
/// `RR_XGLNA2` / `RR_XGLNA2_SW` [1:0] (reg.h:8706-8707).
const RR_XGLNA2: u32 = 0x85;
const RR_XGLNA2_SW: u32 = 0x3;
/// `RR_RXA2` with `RR_RXA2_CC2` [8:7] and `_HATT` [6:0] (reg.h:8713-8720).
const RR_RXA2: u32 = 0x8C;
const RR_RXA2_CC2: u32 = 0x180;
const RR_RXA2_HATT: u32 = 0x7F;
/// `RR_XALNA2` / `RR_XALNA2_SW2` [9:8] (reg.h:8731-8732).
const RR_XALNA2: u32 = 0x90;
const RR_XALNA2_SW2: u32 = 0x300;
/// `RR_LUTWE` / `RR_LUTWE_LOK` b2 (reg.h:8808-8809).
const RR_LUTWE: u32 = 0xEF;
const RR_LUTWE_LOK: u32 = 1 << 2;
/// `RR_BBDC` / `RR_BBDC_SEL` b0 (reg.h:8567-8568), through the direct
/// window.
const RR_BBDC: u32 = 0x1_0005;
const RR_BBDC_SEL: u32 = 1 << 0;

// rtw8852b_rfk.c:98-111, the RX and TX K groups.
const A_IDXRXGAIN: [u32; RXK_GROUP_NR] = [0x190, 0x198, 0x350, 0x352];
const A_IDXATTC2: [u32; RXK_GROUP_NR] = [0x0F, 0x0F, 0x3F, 0x7F];
const A_IDXATTC1: [u32; RXK_GROUP_NR] = [0x3, 0x1, 0x0, 0x0];
const G_IDXRXGAIN: [u32; RXK_GROUP_NR] = [0x212, 0x21C, 0x350, 0x360];
const G_IDXATTC2: [u32; RXK_GROUP_NR] = [0x00, 0x00, 0x28, 0x5F];
const G_IDXATTC1: [u32; RXK_GROUP_NR] = [0x3, 0x3, 0x2, 0x1];
const A_POWER_RANGE: [u32; RXK_GROUP_NR] = [0x0, 0x0, 0x0, 0x0];
const A_TRACK_RANGE: [u32; RXK_GROUP_NR] = [0x3, 0x3, 0x6, 0x6];
const A_GAIN_BB: [u32; RXK_GROUP_NR] = [0x08, 0x0E, 0x06, 0x0E];
const A_ITQT: [u32; RXK_GROUP_NR] = [0x12, 0x12, 0x12, 0x1B];
const G_POWER_RANGE: [u32; RXK_GROUP_NR] = [0x0, 0x0, 0x0, 0x0];
const G_TRACK_RANGE: [u32; RXK_GROUP_NR] = [0x4, 0x4, 0x6, 0x6];
const G_GAIN_BB: [u32; RXK_GROUP_NR] = [0x08, 0x0E, 0x06, 0x0E];
const G_ITQT: [u32; RXK_GROUP_NR] = [0x09, 0x12, 0x1B, 0x24];

/// `rtw8852b_set_nondbcc_path01` (rtw8852b_rfk.c:121-154).
const SET_NONDBCC_PATH01: [Step; 32] = [
    Wm(0x20FC, 0xFFFF_0000, 0x0303),
    Wm(0x5864, 0x1800_0000, 0x3),
    Wm(0x7864, 0x1800_0000, 0x3),
    Wm(0x12B8, 0x4000_0000, 0x1),
    Wm(0x32B8, 0x4000_0000, 0x1),
    Wm(0x030C, 0xFF00_0000, 0x13),
    Wm(0x032C, 0xFFFF_0000, 0x0041),
    Wm(0x12B8, 0x1000_0000, 0x1),
    Wm(0x58C8, 0x0100_0000, 0x1),
    Wm(0x78C8, 0x0100_0000, 0x1),
    Wm(0x5864, 0xC000_0000, 0x3),
    Wm(0x7864, 0xC000_0000, 0x3),
    Wm(0x2008, 0x01FF_FFFF, 0x1FF_FFFF),
    Wm(0x0C1C, 0x0000_0004, 0x1),
    Wm(0x0700, 0x0800_0000, 0x1),
    Wm(0x0C70, 0x0000_03FF, 0x3FF),
    Wm(0x0C60, 0x0000_0003, 0x3),
    Wm(0x0C6C, 0x0000_0001, 0x1),
    Wm(0x58AC, 0x0800_0000, 0x1),
    Wm(0x78AC, 0x0800_0000, 0x1),
    Wm(0x0C3C, 0x0000_0200, 0x1),
    Wm(0x2344, 0x8000_0000, 0x1),
    Wm(0x4490, 0x8000_0000, 0x1),
    Wm(0x12A0, 0x0000_7000, 0x7),
    Wm(0x12A0, 0x0000_8000, 0x1),
    Wm(0x12A0, 0x0007_0000, 0x3),
    Wm(0x12A0, 0x0008_0000, 0x1),
    Wm(0x32A0, 0x0007_0000, 0x3),
    Wm(0x32A0, 0x0008_0000, 0x1),
    Wm(0x0700, 0x0100_0000, 0x1),
    Wm(0x0700, 0x0600_0000, 0x2),
    Wm(0x20FC, 0xFFFF_0000, 0x3333),
];

/// `rtw8852b_restore_nondbcc_path01` (rtw8852b_rfk.c:156-175).
const RESTORE_NONDBCC_PATH01: [Step; 18] = [
    Wm(0x20FC, 0xFFFF_0000, 0x0303),
    Wm(0x12B8, 0x4000_0000, 0x0),
    Wm(0x32B8, 0x4000_0000, 0x0),
    Wm(0x5864, 0xC000_0000, 0x0),
    Wm(0x7864, 0xC000_0000, 0x0),
    Wm(0x2008, 0x01FF_FFFF, 0x000_0000),
    Wm(0x0C1C, 0x0000_0004, 0x0),
    Wm(0x0700, 0x0800_0000, 0x0),
    Wm(0x0C70, 0x0000_001F, 0x03),
    Wm(0x0C70, 0x0000_03E0, 0x03),
    Wm(0x12A0, 0x000F_F000, 0x00),
    Wm(0x32A0, 0x000F_F000, 0x00),
    Wm(0x0700, 0x0700_0000, 0x0),
    Wm(0x20FC, 0xFFFF_0000, 0x0000),
    Wm(0x58C8, 0x0100_0000, 0x0),
    Wm(0x78C8, 0x0100_0000, 0x0),
    Wm(0x0C3C, 0x0000_0200, 0x0),
    Wm(0x2344, 0x8000_0000, 0x0),
];

/// The `rtw89_iqk_info` an RTL8852BE keeps between its IQKs: what the BB
/// reports (`iqk_times`, `iqk_fail_cnt`) carry on from, and whether
/// `_iqk_init` ran. The rest of Linux's structure is written only for its
/// debugfs, or is the narrowband IQK's, which never runs.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Iqk {
    /// `is_iqk_init`.
    init: bool,
    /// `iqk_times`, one more for every path calibrated.
    times: u32,
    /// `iqk_fail_cnt`, one more for every path whose `R_IQKINF` failure
    /// bits are not all clear.
    fail_cnt: u32,
}

impl Iqk {
    /// `iqk_times` and `iqk_fail_cnt`.
    pub fn counts(&self) -> (u32, u32) {
        (self.times, self.fail_cnt)
    }
}

/// What each path's IQK found, as `R_IQKINF` records it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct IqkPath {
    /// The LOK still failed after its three tries (`_lok_finetune_check`'s
    /// codes out of range).
    pub lok_fail: bool,
    /// `lok_cor_fail` and `lok_fin_fail` of the last try.
    pub lok_coarse_fail: bool,
    pub lok_fine_fail: bool,
    /// `iqk_tx_fail` and `iqk_rx_fail`: a group's K failed.
    pub tx_fail: bool,
    pub rx_fail: bool,
}

/// What one `rtw8852b_iqk` did.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct IqkReport {
    pub paths: [IqkPath; 2],
    /// One-shots and the restore whose NCTL report never came within its
    /// 8.2 ms.
    pub timeouts: u16,
    pub rx_mode_timed_out: [bool; 2],
    pub sch: Sch,
}

/// The `ktype`s of `_iqk_one_shot` the wideband IQK runs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Shot {
    FlokCoarse,
    FlokFine,
    FlokVbuffer,
    Txk,
    Rxk,
}

fn path_of(path: usize) -> RfPath {
    if path == 0 { RfPath::A } else { RfPath::B }
}

/// `rtw8852b_iqk(PHY0)` on `chan` (see the module documentation). An I/O
/// error returns at once with no STOP; a failed scheduler pause or resume
/// is kept in [`IqkReport::sch`] and the calibration goes on.
pub fn iqk<I: AxIo + ?Sized>(
    io: &mut I,
    regs: &mut H2cReg,
    state: &mut Iqk,
    chan: &Chan,
) -> Result<IqkReport, AxError> {
    let mut report = IqkReport::default();
    coex::rfk_notify_variant(io, Variant::Rtl8852B, true)?;
    let tx_en = report.sch.stop(io, regs);
    report.rx_mode_timed_out = wait_rx_mode(io)?;
    // _iqk_init.
    bb::field32(io, R_IQKINF, MASKDWORD, 0)?;
    state.init = true;
    let mut run = Run {
        state,
        band: chan.band,
        timeouts: 0,
        nb_txcfir: 0,
        nb_rxcfir: 0,
    };
    for path in 0..2 {
        report.paths[path] = run.doiqk(io, path, chan)?;
    }
    report.timeouts = run.timeouts;
    report.sch.resume(io, regs, tx_en);
    coex::rfk_notify_variant(io, Variant::Rtl8852B, false)?;
    Ok(report)
}

/// One IQK in progress.
struct Run<'a> {
    state: &'a mut Iqk,
    /// `iqk_band[path]`, the same for both paths.
    band: HwBand,
    timeouts: u16,
    /// `nb_txcfir[path]` and `nb_rxcfir[path]` of the path calibrating, as
    /// `_txk_group_sel` and `_rxk_group_sel` leave them for `_iqk_restore`.
    nb_txcfir: u32,
    nb_rxcfir: u32,
}

/// The narrowband CFIR `_txk_group_sel`/`_rxk_group_sel` leave after a
/// failed group, and after none.
const NB_CFIR_FAILED: u32 = 0x4000_0002;
const NB_CFIR_OK: u32 = 0x4000_0000;

impl Run<'_> {
    fn is_2g(&self) -> bool {
        self.band == HwBand::G2
    }

    /// `_iqk_check_cal` (rtw8852b_rfk.c:253-275): whether the K failed.
    fn check_cal<I: AxIo + ?Sized>(&mut self, io: &mut I) -> Result<bool, AxError> {
        let done = poll_sample_atomic(
            io,
            1,
            8200,
            false,
            |io| bb::read32_mask(io, R_NCTL_DONE, MASKBYTE0),
            |v| v == 0x55,
        )?;
        let timed_out = matches!(done, Polled::Expired(_));
        if timed_out {
            self.timeouts = self.timeouts.saturating_add(1);
        }
        io.delay_us(200);
        let fail = if timed_out {
            true
        } else {
            bb::read32_mask(io, R_NCTL_RPT, B_NCTL_RPT_FLG)? != 0
        };
        bb::field32(io, R_NCTL_N1, MASKBYTE0, 0)?;
        // The "0x8008 = " debug print's read.
        bb::read32_mask(io, R_NCTL_RPT, MASKDWORD)?;
        Ok(fail)
    }

    /// `_iqk_one_shot` (rtw8852b_rfk.c:815-868) for 20 MHz (`iqk_bw` 0).
    fn one_shot<I: AxIo + ?Sized>(
        &mut self,
        io: &mut I,
        path: usize,
        shot: Shot,
    ) -> Result<bool, AxError> {
        let sel = 1u32 << (4 + path);
        let cmd = match shot {
            Shot::FlokCoarse => {
                bb::field32(io, R_P0_RFCTM, B_P0_RFCTM_EN, 1)?;
                0x108 | sel
            }
            Shot::FlokFine => {
                bb::field32(io, R_P0_RFCTM, B_P0_RFCTM_EN, 1)?;
                0x208 | sel
            }
            Shot::FlokVbuffer => {
                bb::field32(io, R_P0_RFCTM, B_P0_RFCTM_EN, 1)?;
                0x308 | sel
            }
            Shot::Txk => {
                bb::field32(io, R_P0_RFCTM, B_P0_RFCTM_EN, 0)?;
                0x008 | sel | ((0x8 & 0xF) << 8)
            }
            Shot::Rxk => {
                bb::field32(io, R_P0_RFCTM, B_P0_RFCTM_EN, 1)?;
                0x008 | sel | ((0xB & 0xF) << 8)
            }
        };
        bb::field32(io, R_NCTL_CFG, MASKDWORD, cmd + 1)?;
        io.delay_us(1);
        let fail = self.check_cal(io)?;
        bb::field32(io, R_P0_RFCTM, B_P0_RFCTM_EN, 0)?;
        Ok(fail)
    }

    /// `_doiqk` (rtw8852b_rfk.c:1596-1626) on `path`.
    fn doiqk<I: AxIo + ?Sized>(
        &mut self,
        io: &mut I,
        path: usize,
        chan: &Chan,
    ) -> Result<IqkPath, AxError> {
        let rf_path = path_of(path);
        self.state.times = self.state.times.wrapping_add(1);
        self.get_ch_info(io, path, chan)?;
        let bb_saved = backup_bb(io)?;
        let rf_saved = backup_rf(io, rf_path)?;
        parse(io, &SET_NONDBCC_PATH01)?;
        self.preset(io, path)?;
        let result = self.by_path(io, path)?;
        self.restore(io, path)?;
        parse(io, &RESTORE_NONDBCC_PATH01)?;
        restore_bb(io, &bb_saved)?;
        restore_rf(io, rf_path, &rf_saved)?;
        Ok(result)
    }

    /// `_iqk_get_ch_info` (rtw8852b_rfk.c:1386-1432): RF 0x18 and `R_CIRST`
    /// read (only printed, and `syn1to2`, memory only), then the version,
    /// band, bandwidth (20 MHz, 0) and channel into the BB's IQK report.
    fn get_ch_info<I: AxIo + ?Sized>(
        &mut self,
        io: &mut I,
        path: usize,
        chan: &Chan,
    ) -> Result<(), AxError> {
        rf::read_rf(io, path_of(path), RR_CFGCH, RFREG_MASK)?;
        bb::read32_mask(io, R_CIRST, B_CIRST_SYN)?;
        let shift = (path as u32) * 16;
        bb::field32(io, R_IQKINF, B_IQKINF_VER, IQK_VER)?;
        bb::field32(io, R_IQKCH, B_IQKCH_BAND << shift, self.band as u32)?;
        bb::field32(io, R_IQKCH, B_IQKCH_BW << shift, 0)?;
        bb::field32(io, R_IQKCH, B_IQKCH_CH << shift, u32::from(chan.channel))
    }

    /// `_iqk_preset` (rtw8852b_rfk.c:1493-1512) with `table_idx` 0.
    fn preset<I: AxIo + ?Sized>(&mut self, io: &mut I, path: usize) -> Result<(), AxError> {
        let off = (path as u32) << 8;
        let rf_path = path_of(path);
        bb::field32(io, R_COEF_SEL + off, B_COEF_SEL_IQC, 0)?;
        bb::field32(io, R_CFIR_LUT + off, B_CFIR_LUT_G3, 0)?;
        rf::write_rf(io, rf_path, RR_RSV1, RR_RSV1_RST, 0)?;
        rf::write_rf(io, rf_path, RR_BBDC, RR_BBDC_SEL, 0)?;
        bb::field32(io, R_NCTL_RPT, MASKDWORD, 0x0000_0080)?;
        bb::field32(io, R_KIP_SYSCFG, MASKDWORD, 0x81FF_010A)?;
        // The two "[IQK](1)" debug prints' reads.
        bb::read32_mask(io, R_CFIR_LUT + off, MASKDWORD)?;
        bb::read32_mask(io, R_COEF_SEL + off, MASKDWORD)?;
        Ok(())
    }

    /// `_iqk_by_path` (rtw8852b_rfk.c:1347-1384), wideband.
    fn by_path<I: AxIo + ?Sized>(&mut self, io: &mut I, path: usize) -> Result<IqkPath, AxError> {
        let mut result = IqkPath::default();
        self.txclk_setting(io)?;
        // `ibias` from 0x1, one more each try, three tries.
        for ibias in (0x1..).take(3) {
            self.lok_res_table(io, path, ibias)?;
            self.txk_setting(io, path)?;
            let (lok_fail, coarse, fine) = self.lok(io, path)?;
            result.lok_fail = lok_fail;
            result.lok_coarse_fail = coarse;
            result.lok_fine_fail = fine;
            if !lok_fail {
                break;
            }
        }
        result.tx_fail = self.txk_group_sel(io, path)?;
        self.rxclk_setting(io)?;
        self.rxk_setting(io, path)?;
        result.rx_fail = self.rxk_group_sel(io, path)?;
        self.info_iqk(io, path, &result)?;
        Ok(result)
    }

    /// `_iqk_txclk_setting` (rtw8852b_rfk.c:1303-1314).
    fn txclk_setting<I: AxIo + ?Sized>(&mut self, io: &mut I) -> Result<(), AxError> {
        bb::field32(io, R_P0_NRBW, B_P0_NRBW_DBG, 1)?;
        bb::field32(io, R_P1_DBGMOD, B_P1_DBGMOD_ON, 1)?;
        io.delay_us(1);
        bb::field32(io, R_ANAPAR_PW15, B_ANAPAR_PW15, 0x1F)?;
        io.delay_us(1);
        bb::field32(io, R_ANAPAR_PW15, B_ANAPAR_PW15, 0x13)?;
        bb::field32(io, R_ANAPAR, B_ANAPAR_15, 0x0001)?;
        io.delay_us(1);
        bb::field32(io, R_ANAPAR, B_ANAPAR_15, 0x0041)
    }

    /// `_iqk_rxclk_setting` (rtw8852b_rfk.c:977-1014) for a bandwidth below
    /// 80 MHz.
    fn rxclk_setting<I: AxIo + ?Sized>(&mut self, io: &mut I) -> Result<(), AxError> {
        bb::field32(io, R_P0_NRBW, B_P0_NRBW_DBG, 1)?;
        bb::field32(io, R_P1_DBGMOD, B_P1_DBGMOD_ON, 1)?;
        io.delay_us(1);
        bb::field32(io, R_ANAPAR_PW15, B_ANAPAR_PW15, 0x0F)?;
        io.delay_us(1);
        bb::field32(io, R_ANAPAR_PW15, B_ANAPAR_PW15, 0x03)?;
        bb::field32(io, R_ANAPAR, B_ANAPAR_15, 0xA001)?;
        io.delay_us(1);
        bb::field32(io, R_ANAPAR, B_ANAPAR_15, 0xA041)?;
        bb::field32(io, R_P0_RXCK, B_RXCK_VAL, 0x1)?;
        bb::field32(io, R_P0_RXCK, B_RXCK_ON, 0x1)?;
        bb::field32(io, R_P1_RXCK, B_RXCK_VAL, 0x1)?;
        bb::field32(io, R_P1_RXCK, B_RXCK_ON, 0x1)?;
        bb::field32(io, R_UPD_CLK_ADC, B_UPD_CLK_ADC_ON, 0x1)?;
        bb::field32(io, R_UPD_CLK_ADC, B_UPD_CLK_ADC_VAL, 0x0)
    }

    /// `_lok_res_table` (rtw8852b_rfk.c:1127-1145).
    fn lok_res_table<I: AxIo + ?Sized>(
        &mut self,
        io: &mut I,
        path: usize,
        ibias: u32,
    ) -> Result<(), AxError> {
        let p = path_of(path);
        rf::write_rf(io, p, RR_LUTWE, RFREG_MASK, 0x2)?;
        let lutwa = if self.is_2g() { 0x0 } else { 0x1 };
        rf::write_rf(io, p, RR_LUTWA, RFREG_MASK, lutwa)?;
        rf::write_rf(io, p, RR_LUTWD0, RFREG_MASK, ibias)?;
        rf::write_rf(io, p, RR_LUTWE, RFREG_MASK, 0x0)?;
        rf::write_rf(io, p, RR_TXVBUF, RR_TXVBUF_DACEN, 0x1)?;
        // The "0x7c = " debug print's read.
        rf::read_rf(io, p, RR_TXVBUF, RFREG_MASK)?;
        Ok(())
    }

    /// `_iqk_txk_setting` (rtw8852b_rfk.c:1273-1301).
    fn txk_setting<I: AxIo + ?Sized>(&mut self, io: &mut I, path: usize) -> Result<(), AxError> {
        let p = path_of(path);
        if self.is_2g() {
            rf::write_rf(io, p, RR_XALNA2, RR_XALNA2_SW2, 0x00)?;
            rf::write_rf(io, p, RR_TXG1, RR_TXG1_ATT2, 0x0)?;
            rf::write_rf(io, p, RR_TXG1, RR_TXG1_ATT1, 0x0)?;
            rf::write_rf(io, p, RR_TXG2, RR_TXG2_ATT0, 0x1)?;
            rf::write_rf(io, p, RR_TXGA, RR_TXGA_LOK_EXT, 0x0)?;
            rf::write_rf(io, p, RR_LUTWE, RR_LUTWE_LOK, 0x1)?;
            rf::write_rf(io, p, RR_LUTWA, RR_LUTWA_M1, 0x00)?;
        } else {
            rf::write_rf(io, p, RR_XGLNA2, RR_XGLNA2_SW, 0x00)?;
            rf::write_rf(io, p, RR_BIASA, RR_BIASA_A, 0x1)?;
            rf::write_rf(io, p, RR_TXGA, RR_TXGA_LOK_EXT, 0x0)?;
            rf::write_rf(io, p, RR_LUTWE, RR_LUTWE_LOK, 0x1)?;
            rf::write_rf(io, p, RR_LUTWA, RR_LUTWA_M1, 0x80)?;
        }
        rf::write_rf(io, p, RR_MOD, RR_MOD_IQK, 0x403E)?;
        io.delay_us(1);
        Ok(())
    }

    /// `_iqk_lok` (rtw8852b_rfk.c:1191-1271): returns
    /// `_lok_finetune_check`'s verdict, then `lok_cor_fail` and
    /// `lok_fin_fail`.
    fn lok<I: AxIo + ?Sized>(
        &mut self,
        io: &mut I,
        path: usize,
    ) -> Result<(bool, bool, bool), AxError> {
        let p = path_of(path);
        let iqp = R_KIP_IQP + ((path as u32) << 8);
        bb::field32(io, R_IQK_DIF4, B_IQK_DIF4_TXT, 0x021)?;
        rf::write_rf(io, p, RR_TXIG, RR_TXIG_GR0, 0x0)?;
        let gr1 = if self.is_2g() { 0x6 } else { 0x4 };
        rf::write_rf(io, p, RR_TXIG, RR_TXIG_GR1, gr1)?;
        rf::write_rf(io, p, RR_TXIG, RR_TXIG_TG, 0x0)?;
        bb::field32(io, iqp, MASKDWORD, 0x9)?;
        let coarse = self.one_shot(io, path, Shot::FlokCoarse)?;
        rf::write_rf(io, p, RR_TXIG, RR_TXIG_TG, 0x12)?;
        bb::field32(io, iqp, MASKDWORD, 0x24)?;
        self.one_shot(io, path, Shot::FlokVbuffer)?;
        rf::write_rf(io, p, RR_TXIG, RR_TXIG_TG, 0x0)?;
        bb::field32(io, iqp, MASKDWORD, 0x9)?;
        bb::field32(io, R_IQK_DIF4, B_IQK_DIF4_TXT, 0x021)?;
        let fine = self.one_shot(io, path, Shot::FlokFine)?;
        rf::write_rf(io, p, RR_TXIG, RR_TXIG_TG, 0x12)?;
        bb::field32(io, iqp, MASKDWORD, 0x24)?;
        self.one_shot(io, path, Shot::FlokVbuffer)?;
        // _lok_finetune_check (rtw8852b_rfk.c:1147-1189).
        let tmp = rf::read_rf(io, p, RR_TXMO, RFREG_MASK)?;
        let core_i = field(tmp, RR_TXMO_COI);
        let core_q = field(tmp, RR_TXMO_COQ);
        let fail1 = !(0x2..=0x1D).contains(&core_i) || !(0x2..=0x1D).contains(&core_q);
        let tmp = rf::read_rf(io, p, RR_LOKVB, RFREG_MASK)?;
        let vbuff_i = field(tmp, RR_LOKVB_COI);
        let vbuff_q = field(tmp, RR_LOKVB_COQ);
        let fail2 = !(0x2..=0x3D).contains(&vbuff_i) || !(0x2..=0x3D).contains(&vbuff_q);
        Ok((fail1 | fail2, coarse, fine))
    }

    /// `_txk_group_sel` (rtw8852b_rfk.c:1016-1077): whether any group
    /// failed; `nb_txcfir` is left for [`Run::restore`].
    fn txk_group_sel<I: AxIo + ?Sized>(
        &mut self,
        io: &mut I,
        path: usize,
    ) -> Result<bool, AxError> {
        let p = path_of(path);
        let off = (path as u32) << 8;
        let (power, track, gain, itqt) = if self.is_2g() {
            (G_POWER_RANGE, G_TRACK_RANGE, G_GAIN_BB, G_ITQT)
        } else {
            (A_POWER_RANGE, A_TRACK_RANGE, A_GAIN_BB, A_ITQT)
        };
        let mut kfail = false;
        for gp in 0..RXK_GROUP_NR {
            rf::write_rf(io, p, RR_TXIG, RR_TXIG_GR0, power[gp])?;
            rf::write_rf(io, p, RR_TXIG, RR_TXIG_GR1, track[gp])?;
            rf::write_rf(io, p, RR_TXIG, RR_TXIG_TG, gain[gp])?;
            bb::field32(io, R_KIP_IQP + off, MASKDWORD, itqt[gp])?;
            bb::field32(io, R_CFIR_LUT + off, B_CFIR_LUT_SEL, 0x1)?;
            bb::field32(io, R_CFIR_LUT + off, B_CFIR_LUT_SET, 0x1)?;
            bb::field32(io, R_CFIR_LUT + off, B_CFIR_LUT_G2, 0x0)?;
            bb::field32(io, R_CFIR_LUT + off, B_CFIR_LUT_GP, gp as u32)?;
            bb::field32(io, R_NCTL_N1, B_NCTL_N1_CIP, 0x00)?;
            let fail = self.one_shot(io, path, Shot::Txk)?;
            let bit = 1u32 << (8 + gp + path * 4);
            bb::field32(io, R_IQKINF, bit, u32::from(fail))?;
            kfail |= fail;
        }
        self.nb_txcfir = if kfail { NB_CFIR_FAILED } else { NB_CFIR_OK };
        let v = if kfail { 0x0 } else { 0x5 };
        bb::field32(io, R_IQK_RES + off, B_IQK_RES_TXCFIR, v)?;
        Ok(kfail)
    }

    /// `_iqk_rxk_setting` (rtw8852b_rfk.c:792-813).
    fn rxk_setting<I: AxIo + ?Sized>(&mut self, io: &mut I, path: usize) -> Result<(), AxError> {
        let p = path_of(path);
        rf::write_rf(io, p, RR_MOD, RR_MOD_MASK, 0xC)?;
        let sel = if self.is_2g() {
            RR_RXK_SEL2G
        } else {
            RR_RXK_SEL5G
        };
        rf::write_rf(io, p, RR_RXK, sel, 0x1)?;
        let tmp = rf::read_rf(io, p, RR_CFGCH, RFREG_MASK)?;
        rf::write_rf(io, p, RR_RSV4, RFREG_MASK, tmp)
    }

    /// `_rxk_group_sel` (rtw8852b_rfk.c:870-926): whether any group failed.
    fn rxk_group_sel<I: AxIo + ?Sized>(
        &mut self,
        io: &mut I,
        path: usize,
    ) -> Result<bool, AxError> {
        let p = path_of(path);
        let off = (path as u32) << 8;
        let mut kfail = false;
        for gp in 0..RXK_GROUP_NR {
            if self.is_2g() {
                rf::write_rf(io, p, RR_MOD, RR_MOD_RGM, G_IDXRXGAIN[gp])?;
                rf::write_rf(io, p, RR_RXBB, RR_RXBB_C2G, G_IDXATTC2[gp])?;
                rf::write_rf(io, p, RR_RXBB, RR_RXBB_C1G, G_IDXATTC1[gp])?;
            } else {
                rf::write_rf(io, p, RR_MOD, RR_MOD_RGM, A_IDXRXGAIN[gp])?;
                rf::write_rf(io, p, RR_RXA2, RR_RXA2_HATT, A_IDXATTC2[gp])?;
                rf::write_rf(io, p, RR_RXA2, RR_RXA2_CC2, A_IDXATTC1[gp])?;
            }
            bb::field32(io, R_CFIR_LUT + off, B_CFIR_LUT_SEL, 0x1)?;
            bb::field32(io, R_CFIR_LUT + off, B_CFIR_LUT_SET, 0x0)?;
            bb::field32(io, R_CFIR_LUT + off, B_CFIR_LUT_GP_V1, gp as u32)?;
            let fail = self.one_shot(io, path, Shot::Rxk)?;
            let bit = 1u32 << (16 + gp + path * 4);
            bb::field32(io, R_IQKINF, bit, u32::from(fail))?;
            kfail |= fail;
        }
        rf::write_rf(io, p, RR_RXK, RR_RXK_SEL5G, 0x0)?;
        self.nb_rxcfir = if kfail { NB_CFIR_FAILED } else { NB_CFIR_OK };
        let v = if kfail { 0x0 } else { 0x5 };
        bb::field32(io, R_IQK_RES + off, B_IQK_RES_RXCFIR, v)?;
        Ok(kfail)
    }

    /// `_iqk_info_iqk` (rtw8852b_rfk.c:1316-1345): the four failure flags
    /// into `R_IQKINF`, the three results read (memory only in Linux), the
    /// K count, then the failure count.
    fn info_iqk<I: AxIo + ?Sized>(
        &mut self,
        io: &mut I,
        path: usize,
        result: &IqkPath,
    ) -> Result<(), AxError> {
        let shift = (path as u32) * 4;
        let off = (path as u32) << 8;
        let flags = [
            (B_IQKINF_FCOR, result.lok_coarse_fail),
            (B_IQKINF_FFIN, result.lok_fine_fail),
            (B_IQKINF_FTX, result.tx_fail),
            (B_IQKINF_F_RX, result.rx_fail),
        ];
        for (bit, flag) in flags {
            bb::field32(io, R_IQKINF, bit << shift, u32::from(flag))?;
        }
        for reg in [R_IQK_RES, R_TXIQC, R_RXIQC] {
            bb::read32_mask(io, reg + off, MASKDWORD)?;
        }
        bb::field32(io, R_IQKINF2, B_IQKINF2_KCNT, self.state.times)?;
        if bb::read32_mask(io, R_IQKINF, B_IQKINF_FAIL << shift)? != 0 {
            self.state.fail_cnt = self.state.fail_cnt.wrapping_add(1);
        }
        bb::field32(io, R_IQKINF2, B_IQKINF2_FCNT << shift, self.state.fail_cnt)
    }

    /// `_iqk_restore` (rtw8852b_rfk.c:1439-1465): the narrowband CFIRs
    /// `_txk_group_sel` and `_rxk_group_sel` chose (0x40000002 after a
    /// failure, else 0x40000000) into `R_TXIQC`/`R_RXIQC`, the restore
    /// one-shot and its check, then the KIP and the RF back to normal.
    fn restore<I: AxIo + ?Sized>(&mut self, io: &mut I, path: usize) -> Result<(), AxError> {
        let p = path_of(path);
        let off = (path as u32) << 8;
        bb::field32(io, R_TXIQC + off, MASKDWORD, self.nb_txcfir)?;
        bb::field32(io, R_RXIQC + off, MASKDWORD, self.nb_rxcfir)?;
        bb::field32(
            io,
            R_NCTL_CFG,
            MASKDWORD,
            0x0000_0E19 + ((path as u32) << 4),
        )?;
        self.check_cal(io)?;
        bb::field32(io, R_NCTL_N1, B_NCTL_N1_CIP, 0x00)?;
        bb::field32(io, R_NCTL_RPT, MASKDWORD, 0x0000_0000)?;
        bb::field32(io, R_KIP_SYSCFG, MASKDWORD, 0x8000_0000)?;
        bb::field32(io, R_CFIR_SYS, B_IQK_RES_K, 0x0)?;
        bb::field32(io, R_IQRSN, B_IQRSN_K1, 0x0)?;
        bb::field32(io, R_IQRSN, B_IQRSN_K2, 0x0)?;
        rf::write_rf(io, p, RR_LUTWE, RR_LUTWE_LOK, 0x0)?;
        rf::write_rf(io, p, RR_LUTWE, RR_LUTWE_LOK, 0x0)?;
        rf::write_rf(io, p, RR_MOD, RR_MOD_MASK, 0x3)?;
        rf::write_rf(io, p, RR_RSV1, RR_RSV1_RST, 0x1)?;
        rf::write_rf(io, p, RR_BBDC, RR_BBDC_SEL, 0x1)
    }
}

/// `FIELD_GET(mask, v)`.
fn field(v: u32, mask: u32) -> u32 {
    (v & mask) >> mask.trailing_zeros()
}

#[cfg(test)]
mod tests;
