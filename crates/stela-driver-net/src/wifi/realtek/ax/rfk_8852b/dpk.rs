// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2019-2022  Realtek Corporation
//! The RTL8852BE's digital pre-distortion calibration, `rtw8852b_dpk(PHY0)`
//! (pinned rtw8852b_rfk.c:3794-3810), which `rtw8852b_rfk_channel` runs per
//! channel: the coex RFK START, the TX scheduler paused through the
//! firmware's register mailbox ([`Sch`]), `_wait_rx_mode` (RF_AB),
//! `is_dpk_enable` on and `is_dpk_reload_en` off, `_dpk` (:2574-2586), the
//! scheduler resumed and the coex RFK STOP. `_dpk` runs `_dpk_cal_select`
//! (:2484-2537) on both paths, each path's `_dpk_main` (:2435-2482):
//! `_dpk_kip_pwr_clk_on`, the TX AGC 0x38, `_dpk_rf_setting`, `_dpk_rx_dck`,
//! `_dpk_kip_preset`, `_dpk_kip_set_rxagc`, `_dpk_table_select`, the AGC
//! loop `_dpk_agc` (:2208-2325), then on success the thermal, `_dpk_idl_mpa`
//! and `_dpk_fill_result`; then `_dpk_onoff`. The BB, the KIP registers and
//! the RF registers are backed up around it, with the BB/AFE set-up and
//! restore tables of rtw8852b_rfk_table.c:169-237.
//!
//! What never runs here, and why:
//! - `_dpk_bypass_check` (:2539-2560) is always false: nothing sets
//!   `rtwdev->fem.epa_*` for an RTL8852B (only rtw8852a.c does), so
//!   `_dpk_force_bypass` never runs;
//! - every 80 MHz branch (`_dpk_bb_afe_setting`/`_restore`'s
//!   `R_P0_CFCH_BW1`/`R_PATH1_BW_SEL_V1`, `_dpk_lbk_rxiqk` in the AGC,
//!   `_dpk_tpg_sel`'s 80 MHz case): [`Chan`] is 20 MHz only, so
//!   `band_width` is `RTW89_CHANNEL_WIDTH_20` (0);
//! - the reload path of `_dpk_cal_select`: `rtw8852b_dpk` clears
//!   `is_dpk_reload_en` before it, so both paths calibrate into index 0;
//! - `rtw8852b_dpk_track` (:2588-2690), which `rtw8852b_rfk_track` runs
//!   from the watchdog with the averaged thermal (`phystat.avg_thermal`):
//!   no watchdog or thermal average exists here, so the power scaling
//!   factor stays at what the calibration wrote;
//! - the MCC callback `rtw8852b_rfk_chanctx_cb`: one channel context only.
//!
//! The register reads Linux makes only for its debug prints are kept, as
//! [`super`] keeps them (spec ruling S1.4): `_dpk_rf_setting`'s three RF
//! reads, `_dpk_kip_set_rxagc`'s two, `_dpk_bypass_rxcfir`'s. Where one
//! print reads several registers, they are read left to right. Every poll
//! is `read_poll_timeout_atomic` with Linux's budget; Linux only logs a
//! timeout and carries on, so this does too and counts it in the report.
//! `corr_idx`/`corr_val`/`dc_i`/`dc_q` and the other `rtw89_dpk_info`
//! fields only debugfs reads are not kept.
use super::super::bb;
use super::super::chan::{Chan, HwBand};
use super::super::coex;
use super::super::elements::RfPath;
use super::super::h2creg::H2cReg;
use super::super::io::{AxError, AxIo, Polled, poll_sample_atomic};
use super::super::rf::{self, RFREG_MASK};
use super::super::variant::Variant;
use super::{
    R_P0_TSSI_TRK, RR_MOD, RR_MOD_MASK, RR_MOD_V_RX, RR_RSV1, RR_RSV1_RST, Sch, Step, Wm, parse,
    set_rx_dck, wait_rx_mode,
};

/// `MASKBYTE0`..`MASKBYTE3`, `MASKLWORD`, `MASKHWORD`, `MASKDWORD`
/// (core.h:40-47).
const MASKBYTE0: u32 = 0xFF;
const MASKBYTE2: u32 = 0xFF_0000;
const MASKBYTE3: u32 = 0xFF00_0000;
const MASKLWORD: u32 = 0xFFFF;
const MASKHWORD: u32 = 0xFFFF_0000;
const MASKDWORD: u32 = 0xFFFF_FFFF;

// reg.h: BB (KIP) registers.
/// `R_NCTL_CFG` (reg.h:10126), `R_NCTL_RPT` (:10131), `R_NCTL_N1` (:10133).
const R_NCTL_CFG: u32 = 0x8000;
const R_NCTL_RPT: u32 = 0x8008;
const R_NCTL_N1: u32 = 0x8010;
/// `R_TPG_MOD` / `B_TPG_MOD_F` [2:1] (reg.h:10152-10153).
const R_TPG_MOD: u32 = 0x806C;
const B_TPG_MOD_F: u32 = 0x6;
/// `R_MDPK_SYNC` with `B_MDPK_SYNC_SEL` b31 and `B_MDPK_SYNC_MAN` [31:28]
/// (reg.h:10154-10156).
const R_MDPK_SYNC: u32 = 0x8070;
const B_MDPK_SYNC_SEL: u32 = 1 << 31;
const B_MDPK_SYNC_MAN: u32 = 0xF000_0000;
/// `R_KIP_MOD` / `B_KIP_MOD` [19:0] (reg.h:10160-10161).
const R_KIP_MOD: u32 = 0x8078;
const B_KIP_MOD: u32 = 0xF_FFFF;
/// `R_KIP_SYSCFG` (reg.h:10165).
const R_KIP_SYSCFG: u32 = 0x8088;
/// `R_LDL_NORM` with `B_LDL_NORM_PN` [12:8] and `B_LDL_NORM_OP` [1:0]
/// (reg.h:10170-10173).
const R_LDL_NORM: u32 = 0x80A0;
const B_LDL_NORM_PN: u32 = 0x1F00;
const B_LDL_NORM_OP: u32 = 0x3;
/// `R_DPK_CFG2` / `B_DPK_CFG2_ST` b14, `R_DPK_CFG3` (reg.h:10178-10180).
const R_DPK_CFG2: u32 = 0x80BC;
const B_DPK_CFG2_ST: u32 = 1 << 14;
const R_DPK_CFG3: u32 = 0x80C0;
/// `R_KIP_RPT1` with `B_KIP_RPT1_SEL` [21:16] and `B_KIP_RPT1_SEL_V1`
/// [19:16] (reg.h:10183-10185).
const R_KIP_RPT1: u32 = 0x80D4;
const B_KIP_RPT1_SEL: u32 = 0x3F_0000;
const B_KIP_RPT1_SEL_V1: u32 = 0xF_0000;
/// `R_RPT_COM` with `B_PRT_COM_DCI` [27:16], `_CORV` [15:8], `_DCQ` [11:0],
/// `_GL` [7:4], `_CORI` [7:0], `_RXBB_V1` [4:0] (reg.h:10202-10212).
const R_RPT_COM: u32 = 0x80FC;
const B_PRT_COM_DCI: u32 = 0x0FFF_0000;
const B_PRT_COM_CORV: u32 = 0xFF00;
const B_PRT_COM_DCQ: u32 = 0xFFF;
const B_PRT_COM_GL: u32 = 0xF0;
const B_PRT_COM_CORI: u32 = 0xFF;
const B_PRT_COM_RXBB_V1: u32 = 0x1F;
/// `R_COEF_SEL` / `B_COEF_SEL_MDPD` b8 (reg.h:10214, 10218).
const R_COEF_SEL: u32 = 0x8104;
const B_COEF_SEL_MDPD: u32 = 1 << 8;
/// `R_CFIR_SYS` (reg.h:10222), `R_IQK_RES` (:10223), `R_RXIQC` with
/// `B_RXIQC_BYPASS2` b2 and `B_RXIQC_BYPASS` b0 (:10228-10230): the KIP
/// registers `_dpk_bkup_kip` saves, each path's 0x100 above.
const R_CFIR_SYS: u32 = 0x8120;
const R_IQK_RES: u32 = 0x8124;
const R_RXIQC: u32 = 0x813C;
const B_RXIQC_BYPASS2: u32 = 1 << 2;
const B_RXIQC_BYPASS: u32 = 1 << 0;
/// `R_DPD_V1` (reg.h:10254), `R_DPD_CH0` (:10256), `R_DPD_BND` (:10257),
/// `R_DPD_CH0A` with `B_DPD_ORDER_V1` [26:25] (:10260, 10263),
/// `R_TXAGC_RFK` (:10266), `R_DPD_COM` / `B_DPD_COM_OF` b15 (:10268-10269),
/// `R_LOAD_COEF` / `B_LOAD_COEF_MDPD` b16 (:10276-10277).
const R_DPD_V1: u32 = 0x81A0;
const R_DPD_CH0: u32 = 0x81AC;
const R_DPD_BND: u32 = 0x81B4;
const R_DPD_CH0A: u32 = 0x81BC;
const B_DPD_ORDER_V1: u32 = 0x0600_0000;
const R_TXAGC_RFK: u32 = 0x81C4;
const R_DPD_COM: u32 = 0x81C8;
const B_DPD_COM_OF: u32 = 1 << 15;
const R_LOAD_COEF: u32 = 0x81DC;
const B_LOAD_COEF_MDPD: u32 = 1 << 16;
/// `R_P0_RFCTM` / `B_P0_RFCTM_EN` b29 (reg.h:9897-9899).
const R_P0_RFCTM: u32 = 0x5864;
const B_P0_RFCTM_EN: u32 = 1 << 29;
/// `B_P0_TSSI_TRK_EN` b30 (reg.h:9888).
const B_P0_TSSI_TRK_EN: u32 = 1 << 30;
/// The NCTL report byte the one-shots poll (`0xbff8`, `MASKBYTE0`), and the
/// KIP report they then poll (`0x80fc`, `MASKLWORD`).
const R_NCTL_DONE: u32 = 0xBFF8;

// reg.h: RF registers.
/// `RR_TXAGC` (reg.h:8545): through the direct window (address bit 16).
const RR_TXAGC: u32 = 0x1_0001;
/// `RR_BBDC` / `RR_BBDC_SEL` b0 (reg.h:8567-8568), direct window.
const RR_BBDC: u32 = 0x1_0005;
const RR_BBDC_SEL: u32 = 1 << 0;
/// `RR_TXIG` (reg.h:8574).
const RR_TXIG: u32 = 0x11;
/// `RR_BTC` with `RR_BTC_TXBB` [14:12] and `RR_BTC_RXBB` [11:10]
/// (reg.h:8609-8611).
const RR_BTC: u32 = 0x1A;
const RR_BTC_TXBB: u32 = 0x7000;
const RR_BTC_RXBB: u32 = 0xC00;
/// `RR_TM` with `RR_TM_TRI` b19 and `RR_TM_VAL` [6:1] (reg.h:8635-8639).
const RR_TM: u32 = 0x42;
const RR_TM_TRI: u32 = 1 << 19;
const RR_TM_VAL: u32 = 0x7E;
/// `RR_RXBB` / `RR_RXBB_FATT` [7:0] (reg.h:8696, 8701).
const RR_RXBB: u32 = 0x83;
const RR_RXBB_FATT: u32 = 0xFF;
/// `RR_RXA_LNA` (reg.h:8712), `RR_RXA2` / `RR_RAA2_SWATT` [15:9]
/// (:8713-8715).
const RR_RXA_LNA: u32 = 0x8B;
const RR_RXA2: u32 = 0x8C;
const RR_RAA2_SWATT: u32 = 0xFE00;
/// `RR_RXBB2` / `RR_EN_TIA_IDA` [11:10] (reg.h:8725-8728).
const RR_RXBB2: u32 = 0x8F;
const RR_EN_TIA_IDA: u32 = 0xC00;
/// `RR_XALNA2` (reg.h:8731), `RR_IQGEN` (:8750).
const RR_XALNA2: u32 = 0x90;
const RR_IQGEN: u32 = 0x97;
/// `RR_TIA` / `RR_TIA_N6` b8 (reg.h:8755-8756).
const RR_TIA: u32 = 0x9E;
const RR_TIA_N6: u32 = 1 << 8;
/// `RR_RCKD` / `RR_RCKD_BW` b2 (reg.h:8796-8798), `RR_LUTDBG` /
/// `RR_LUTDBG_TIA` b12 (:8800-8801).
const RR_RCKD: u32 = 0xDE;
const RR_RCKD_BW: u32 = 1 << 2;
const RR_LUTDBG: u32 = 0xDF;
const RR_LUTDBG_TIA: u32 = 1 << 12;
/// `RFREG_MASKRXBB` (rtw8852b_rfk.c:32): RF 0x00 [9:5].
const RFREG_MASKRXBB: u32 = 0x3E0;

/// `DPK_TXAGC_LOWER` and `_UPPER` (rtw8852b_rfk.c:29-30); `DPK_TXAGC_INVAL`
/// (:31) is what a failed sync returns.
const DPK_TXAGC_LOWER: u8 = 0x2E;
const DPK_TXAGC_UPPER: u8 = 0x3F;
const DPK_TXAGC_INVAL: u8 = 0xFF;
/// `RTW89_DPK_BKUP_NUM` (core.h:6698).
const DPK_BKUP_NUM: usize = 2;

/// `enum rtw8852b_dpk_id` (rtw8852b_rfk.c:35-55), the ones `_dpk` runs.
const SYNC: u8 = 0x10;
const MDPK_IDL: u8 = 0x11;
const GAIN_LOSS: u8 = 0x13;
const DPK_RXAGC: u8 = 0x15;
const KIP_PRESET: u8 = 0x16;
const DPK_TXAGC: u8 = 0x19;

// rtw8852b_rfk_table.c:169-237.
const DPK_AFE: [Step; 29] = [
    Wm(0x20FC, 0xFFFF_0000, 0x0303),
    Wm(0x12B8, 1 << 30, 0x1),
    Wm(0x32B8, 1 << 30, 0x1),
    Wm(0x030C, 0xFF00_0000, 0x13),
    Wm(0x032C, 0xFFFF_0000, 0x0041),
    Wm(0x12B8, 1 << 28, 0x1),
    Wm(0x58C8, 1 << 24, 0x1),
    Wm(0x78C8, 1 << 24, 0x1),
    Wm(0x5864, 0xC000_0000, 0x3),
    Wm(0x7864, 0xC000_0000, 0x3),
    Wm(0x2008, 0x01FF_FFFF, 0x1FF_FFFF),
    Wm(0x0C1C, 1 << 2, 0x1),
    Wm(0x0700, 1 << 27, 0x1),
    Wm(0x0C70, 0x3FF, 0x3FF),
    Wm(0x0C60, 0x3, 0x3),
    Wm(0x0C6C, 1 << 0, 0x1),
    Wm(0x58AC, 1 << 27, 0x1),
    Wm(0x78AC, 1 << 27, 0x1),
    Wm(0x0C3C, 1 << 9, 0x1),
    Wm(0x2344, 1 << 31, 0x1),
    Wm(0x4490, 1 << 31, 0x1),
    Wm(0x12A0, 0x000F_F000, 0xBF),
    Wm(0x32A0, 0x000F_0000, 0xB),
    Wm(0x0700, 0x0700_0000, 0x5),
    Wm(0x20FC, 0xFFFF_0000, 0x3333),
    Wm(0x580C, 1 << 15, 0x1),
    Wm(0x5800, 0xFFFF, 0x0000),
    Wm(0x780C, 1 << 15, 0x1),
    Wm(0x7800, 0xFFFF, 0x0000),
];
const DPK_AFE_RESTORE: [Step; 24] = [
    Wm(0x20FC, 0xFFFF_0000, 0x0303),
    Wm(0x12B8, 1 << 30, 0x0),
    Wm(0x32B8, 1 << 30, 0x0),
    Wm(0x5864, 0xC000_0000, 0x0),
    Wm(0x7864, 0xC000_0000, 0x0),
    Wm(0x2008, 0x01FF_FFFF, 0x0),
    Wm(0x0C1C, 1 << 2, 0x0),
    Wm(0x0700, 1 << 27, 0x0),
    Wm(0x0C70, 0x3FF, 0x63),
    Wm(0x12A0, 0x000F_F000, 0x00),
    Wm(0x32A0, 0x000F_F000, 0x00),
    Wm(0x0700, 0x0700_0000, 0x0),
    Wm(0x5864, 1 << 29, 0x0),
    Wm(0x7864, 1 << 29, 0x0),
    Wm(0x20FC, 0xFFFF_0000, 0x0000),
    Wm(0x58C8, 1 << 24, 0x0),
    Wm(0x78C8, 1 << 24, 0x0),
    Wm(0x0C3C, 1 << 9, 0x0),
    Wm(0x580C, 1 << 15, 0x0),
    Wm(0x58E4, 0x1800_0000, 0x1),
    Wm(0x58E4, 0x1800_0000, 0x2),
    Wm(0x780C, 1 << 15, 0x0),
    Wm(0x78E4, 0x1800_0000, 0x1),
    Wm(0x78E4, 0x1800_0000, 0x2),
];
const DPK_KIP: [Step; 2] = [
    Wm(0x8008, 0xFFFF_FFFF, 0x0000_0000),
    Wm(0x8088, 0xFFFF_FFFF, 0x8000_0000),
];

/// `rtw8852b_backup_bb_regs` (rtw8852b_rfk.c:113).
pub(super) const BACKUP_BB_REGS: [u32; 3] = [0x2344, 0x5800, 0x7800];
/// `rtw8852b_backup_rf_regs` (rtw8852b_rfk.c:114-116); 0x10005 goes
/// through the direct window.
pub(super) const BACKUP_RF_REGS: [u32; 11] = [
    0xDE, 0xDF, 0x8B, 0x90, 0x97, 0x85, 0x1E, 0x0, 0x2, 0x5, 0x1_0005,
];

/// `_rfk_backup_bb_reg` (rtw8852b_rfk.c:177-189): each whole register.
pub(super) fn backup_bb<I: AxIo + ?Sized>(io: &mut I) -> Result<[u32; 3], AxError> {
    let mut saved = [0; 3];
    for (out, reg) in saved.iter_mut().zip(BACKUP_BB_REGS) {
        *out = bb::read32_mask(io, reg, MASKDWORD)?;
    }
    Ok(saved)
}

/// `_rfk_backup_rf_reg` (rtw8852b_rfk.c:191-204) on `path`.
pub(super) fn backup_rf<I: AxIo + ?Sized>(io: &mut I, path: RfPath) -> Result<[u32; 11], AxError> {
    let mut saved = [0; 11];
    for (out, reg) in saved.iter_mut().zip(BACKUP_RF_REGS) {
        *out = rf::read_rf(io, path, reg, RFREG_MASK)?;
    }
    Ok(saved)
}

/// `_rfk_restore_bb_reg` (rtw8852b_rfk.c:206-218).
pub(super) fn restore_bb<I: AxIo + ?Sized>(io: &mut I, saved: &[u32; 3]) -> Result<(), AxError> {
    for (reg, &v) in BACKUP_BB_REGS.into_iter().zip(saved) {
        bb::field32(io, reg, MASKDWORD, v)?;
    }
    Ok(())
}

/// `_rfk_restore_rf_reg` (rtw8852b_rfk.c:220-233) on `path`.
pub(super) fn restore_rf<I: AxIo + ?Sized>(
    io: &mut I,
    path: RfPath,
    saved: &[u32; 11],
) -> Result<(), AxError> {
    for (reg, &v) in BACKUP_RF_REGS.into_iter().zip(saved) {
        rf::write_rf(io, path, reg, RFREG_MASK, v)?;
    }
    Ok(())
}

/// One `rtw89_dpk_bkup_para` (core.h): what a calibration of one path and
/// index left.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DpkBackup {
    /// `band`: 0 2.4 GHz, 1 5 GHz.
    pub band: u8,
    /// `ch`: 0 until calibrated.
    pub ch: u8,
    /// `bw`: always 0 (20 MHz) here.
    pub bw: u8,
    pub path_ok: bool,
    pub txagc_dpk: u8,
    pub pwsf: u16,
    pub gs: u8,
    pub ther_dpk: u8,
}

/// `rtwdev->dpk` for an RTL8852BE: `dpk_gs[PHY0]`, `is_dpk_enable`, each
/// path's current index and backups.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Dpk {
    gs: u8,
    is_dpk_enable: bool,
    cur_idx: [usize; 2],
    bp: [[DpkBackup; DPK_BKUP_NUM]; 2],
}

impl Dpk {
    /// The state `rtw8852b_rfk_init` leaves: `dpk_gs[PHY0]` 0x7F when
    /// `rtw8852b_dpk_init` moved the DPD backoff to the BB, else 0x5B
    /// (`_set_dpd_backoff`, rtw8852b_rfk.c:2692-2716); nothing calibrated.
    pub fn new(backoff_moved: bool) -> Self {
        Self {
            gs: if backoff_moved { 0x7F } else { 0x5B },
            is_dpk_enable: false,
            cur_idx: [0; 2],
            bp: [[DpkBackup::default(); DPK_BKUP_NUM]; 2],
        }
    }

    /// `dpk_gs[PHY0]`.
    pub fn gs(&self) -> u8 {
        self.gs
    }

    /// Path `path`'s current backup, `bp[path][cur_idx[path]]`.
    pub fn current(&self, path: usize) -> DpkBackup {
        self.bp[path][self.cur_idx[path]]
    }
}

/// What one `rtw8852b_dpk` did.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DpkReport {
    /// Each path's `bp[path][kidx].path_ok`: its sync passed.
    pub path_ok: [bool; 2],
    /// Each path's TX AGC from `_dpk_agc` (0xFF after a failed sync).
    pub txagc: [u8; 2],
    /// Each path's thermal at DPK (0 when it failed before reading it).
    pub thermal: [u8; 2],
    /// Each path's wait to leave TX mode timed out.
    pub rx_mode_timed_out: [bool; 2],
    /// One-shot polls that timed out (Linux logs "one-shot over 20ms").
    pub one_shot_timeouts: u16,
    pub sch: Sch,
}

/// The state one `_dpk_main` works in.
struct Run<'a> {
    state: &'a mut Dpk,
    cut: u8,
    one_shot_timeouts: u16,
}

fn path_of(path: usize) -> RfPath {
    if path == 0 { RfPath::A } else { RfPath::B }
}

/// `sign_extend32(v, 11)` then `abs`.
fn abs12(v: u32) -> u32 {
    (((v << 20) as i32) >> 20).unsigned_abs()
}

/// `rtw8852b_dpk(PHY0)` on `chan` (see the module documentation), with
/// `tssi_mode` Linux's `is_tssi_mode` and `cut` its `hal.cv`. An I/O error
/// returns at once with no STOP; a failed scheduler pause or resume is
/// kept in [`DpkReport::sch`] and the calibration goes on.
pub fn dpk<I: AxIo + ?Sized>(
    io: &mut I,
    regs: &mut H2cReg,
    state: &mut Dpk,
    chan: &Chan,
    cut: u8,
    tssi_mode: [bool; 2],
) -> Result<DpkReport, AxError> {
    let mut report = DpkReport::default();
    coex::rfk_notify_variant(io, Variant::Rtl8852B, true)?;
    let tx_en = report.sch.stop(io, regs);
    report.rx_mode_timed_out = wait_rx_mode(io)?;
    state.is_dpk_enable = true;
    let mut run = Run {
        state,
        cut,
        one_shot_timeouts: 0,
    };
    run.cal_select(io, chan, tssi_mode, &mut report)?;
    report.one_shot_timeouts = run.one_shot_timeouts;
    report.sch.resume(io, regs, tx_en);
    coex::rfk_notify_variant(io, Variant::Rtl8852B, false)?;
    Ok(report)
}

/// The KIP registers `_dpk_cal_select` saves (rtw8852b_rfk.c:2489).
const KIP_REGS: [u32; 3] = [R_RXIQC, R_IQK_RES, R_CFIR_SYS];

impl Run<'_> {
    /// `_dpk_cal_select(force false, PHY0, RF_AB)` without reload.
    fn cal_select<I: AxIo + ?Sized>(
        &mut self,
        io: &mut I,
        chan: &Chan,
        tssi_mode: [bool; 2],
        report: &mut DpkReport,
    ) -> Result<(), AxError> {
        self.state.cur_idx = [0; 2];
        let bb_saved = backup_bb(io)?;
        let mut kip_saved = [[0u32; 3]; 2];
        let mut rf_saved = [[0u32; 11]; 2];
        for path in 0..2 {
            // _dpk_bkup_kip.
            for (out, reg) in kip_saved[path].iter_mut().zip(KIP_REGS) {
                *out = bb::read32_mask(io, reg + ((path as u32) << 8), MASKDWORD)?;
            }
            rf_saved[path] = backup_rf(io, path_of(path))?;
            // _dpk_information.
            let kidx = self.state.cur_idx[path];
            let bp = &mut self.state.bp[path][kidx];
            bp.band = chan.band as u8;
            bp.ch = chan.channel;
            bp.bw = 0;
            if tssi_mode[path] {
                tssi_pause(io, path, true)?;
            }
        }
        parse(io, &DPK_AFE)?;
        for path in 0..2 {
            let fail = self.main(io, path, 1, report)?;
            self.onoff(io, path, fail)?;
            report.path_ok[path] = !fail;
        }
        parse(io, &DPK_AFE_RESTORE)?;
        restore_bb(io, &bb_saved)?;
        for path in 0..2 {
            // _dpk_kip_restore.
            parse(io, &DPK_KIP)?;
            if self.cut > 0 {
                bb::field32(io, R_DPD_COM + ((path as u32) << 8), B_DPD_COM_OF, 1)?;
            }
            // _dpk_reload_kip.
            for (reg, &v) in KIP_REGS.into_iter().zip(&kip_saved[path]) {
                bb::field32(io, reg + ((path as u32) << 8), MASKDWORD, v)?;
            }
            restore_rf(io, path_of(path), &rf_saved[path])?;
            if tssi_mode[path] {
                tssi_pause(io, path, false)?;
            }
        }
        Ok(())
    }

    /// `_dpk_main` (rtw8852b_rfk.c:2435-2482) on `path` with gain `gain`.
    /// Returns whether it failed.
    fn main<I: AxIo + ?Sized>(
        &mut self,
        io: &mut I,
        path: usize,
        gain: u8,
        report: &mut DpkReport,
    ) -> Result<bool, AxError> {
        let p = path_of(path);
        let kidx = self.state.cur_idx[path];
        // _rfk_rf_direct_cntrl and _rfk_drf_direct_cntrl, not by BB.
        rf::write_rf(io, p, RR_RSV1, RR_RSV1_RST, 0)?;
        rf::write_rf(io, p, RR_BBDC, RR_BBDC_SEL, 0)?;
        // _dpk_kip_pwr_clk_on.
        bb::field32(io, R_NCTL_RPT, MASKDWORD, 0x0000_0080)?;
        bb::field32(io, R_KIP_SYSCFG, MASKDWORD, 0x807F_030A)?;
        bb::field32(
            io,
            R_CFIR_SYS + ((path as u32) << 8),
            MASKDWORD,
            0xCE00_0A08,
        )?;
        let txagc = 0x38;
        self.kip_set_txagc(io, path, txagc)?;
        self.rf_setting(io, path, kidx)?;
        // _dpk_rx_dck.
        rf::write_rf(io, p, RR_RXBB2, RR_EN_TIA_IDA, 0x3)?;
        set_rx_dck(io, p)?;
        // _dpk_kip_preset: _dpk_tpg_sel (20 MHz), then the one-shot.
        bb::field32(io, R_TPG_MOD, B_TPG_MOD_F, 0x1)?;
        self.one_shot(io, path, KIP_PRESET)?;
        self.kip_set_rxagc(io, path)?;
        table_select(io, path, kidx, gain)?;
        let txagc = self.agc(io, path, kidx, txagc)?;
        report.txagc[path] = txagc;
        let fail = txagc == DPK_TXAGC_INVAL;
        if !fail {
            report.thermal[path] = self.get_thermal(io, path, kidx)?;
            self.idl_mpa(io, path, kidx)?;
            rf::write_rf(io, p, RR_MOD, RR_MOD_MASK, RR_MOD_V_RX)?;
            self.fill_result(io, path, kidx, gain, txagc)?;
        }
        self.state.bp[path][kidx].path_ok = !fail;
        Ok(fail)
    }

    /// `_dpk_one_shot` (rtw8852b_rfk.c:1702-1742): the command, then up to
    /// 20 ms for NCTL's 0x55 and 2 ms for the KIP report's 0x8000.
    fn one_shot<I: AxIo + ?Sized>(
        &mut self,
        io: &mut I,
        path: usize,
        id: u8,
    ) -> Result<(), AxError> {
        let cmd = (u32::from(id) << 8) | (0x19 + ((path as u32) << 4));
        bb::field32(io, R_NCTL_CFG, MASKDWORD, cmd)?;
        let polled = poll_sample_atomic(
            io,
            1,
            20_000,
            false,
            |io| bb::read32_mask(io, R_NCTL_DONE, MASKBYTE0),
            |v| v == 0x55,
        )?;
        if matches!(polled, Polled::Expired(_)) {
            self.one_shot_timeouts = self.one_shot_timeouts.saturating_add(1);
        }
        io.delay_us(1);
        bb::field32(io, R_KIP_RPT1, MASKDWORD, 0x0003_0000)?;
        let polled = poll_sample_atomic(
            io,
            1,
            2000,
            false,
            |io| bb::read32_mask(io, R_RPT_COM, MASKLWORD),
            |v| v == 0x8000,
        )?;
        if matches!(polled, Polled::Expired(_)) {
            self.one_shot_timeouts = self.one_shot_timeouts.saturating_add(1);
        }
        bb::field32(io, R_NCTL_N1, MASKBYTE0, 0)
    }

    /// `_dpk_kip_set_txagc` (rtw8852b_rfk.c:2117-2126).
    fn kip_set_txagc<I: AxIo + ?Sized>(
        &mut self,
        io: &mut I,
        path: usize,
        txagc: u8,
    ) -> Result<(), AxError> {
        rf::write_rf(io, path_of(path), RR_TXAGC, RFREG_MASK, txagc.into())?;
        bb::field32(io, R_P0_RFCTM, B_P0_RFCTM_EN, 1)?;
        self.one_shot(io, path, DPK_TXAGC)?;
        bb::field32(io, R_P0_RFCTM, B_P0_RFCTM_EN, 0)
    }

    /// `_dpk_kip_set_rxagc` (rtw8852b_rfk.c:2128-2144), with its debug
    /// print's two reads.
    fn kip_set_rxagc<I: AxIo + ?Sized>(&mut self, io: &mut I, path: usize) -> Result<(), AxError> {
        let p = path_of(path);
        let tmp = rf::read_rf(io, p, RR_MOD, RFREG_MASK)?;
        bb::field32(io, R_KIP_MOD, B_KIP_MOD, tmp)?;
        bb::field32(io, R_P0_RFCTM, B_P0_RFCTM_EN, 1)?;
        self.one_shot(io, path, DPK_RXAGC)?;
        bb::field32(io, R_P0_RFCTM, B_P0_RFCTM_EN, 0)?;
        bb::field32(io, R_KIP_RPT1, B_KIP_RPT1_SEL_V1, 0x8)?;
        bb::read32_mask(io, R_RPT_COM, B_PRT_COM_RXBB_V1)?;
        rf::read_rf(io, p, RR_MOD, RFREG_MASKRXBB)?;
        Ok(())
    }

    /// `_dpk_rf_setting` (rtw8852b_rfk.c:1892-1921), with its debug print's
    /// three reads.
    fn rf_setting<I: AxIo + ?Sized>(
        &mut self,
        io: &mut I,
        path: usize,
        kidx: usize,
    ) -> Result<(), AxError> {
        let p = path_of(path);
        let bp = self.state.bp[path][kidx];
        rf::write_rf(io, p, RR_MOD, RFREG_MASK, 0x50220)?;
        if bp.band == HwBand::G2 as u8 {
            rf::write_rf(io, p, RR_RXBB, RR_RXBB_FATT, 0xF2)?;
            rf::write_rf(io, p, RR_LUTDBG, RR_LUTDBG_TIA, 0x1)?;
            rf::write_rf(io, p, RR_TIA, RR_TIA_N6, 0x1)?;
        } else {
            rf::write_rf(io, p, RR_RXA2, RR_RAA2_SWATT, 0x5)?;
            rf::write_rf(io, p, RR_LUTDBG, RR_LUTDBG_TIA, 0x1)?;
            rf::write_rf(io, p, RR_TIA, RR_TIA_N6, 0x1)?;
            rf::write_rf(io, p, RR_RXA_LNA, RFREG_MASK, 0x920FC)?;
            rf::write_rf(io, p, RR_XALNA2, RFREG_MASK, 0x002C0)?;
            rf::write_rf(io, p, RR_IQGEN, RFREG_MASK, 0x38800)?;
        }
        rf::write_rf(io, p, RR_RCKD, RR_RCKD_BW, 0x1)?;
        rf::write_rf(io, p, RR_BTC, RR_BTC_TXBB, u32::from(bp.bw) + 1)?;
        rf::write_rf(io, p, RR_BTC, RR_BTC_RXBB, 0x0)?;
        rf::read_rf(io, p, RR_MOD, RFREG_MASK)?;
        rf::read_rf(io, p, RR_TXIG, RFREG_MASK)?;
        rf::read_rf(io, p, RR_BTC, RFREG_MASK)?;
        Ok(())
    }

    /// `_dpk_sync` (rtw8852b_rfk.c:2016-2022) with `_dpk_sync_check`
    /// (:1974-2014): whether the sync failed (a DC over 200 or a
    /// correlation under 170).
    fn sync<I: AxIo + ?Sized>(&mut self, io: &mut I, path: usize) -> Result<bool, AxError> {
        self.one_shot(io, path, SYNC)?;
        bb::clear32(io, R_KIP_RPT1, B_KIP_RPT1_SEL)?;
        bb::read32_mask(io, R_RPT_COM, B_PRT_COM_CORI)?;
        let corr_val = bb::read32_mask(io, R_RPT_COM, B_PRT_COM_CORV)?;
        bb::field32(io, R_KIP_RPT1, B_KIP_RPT1_SEL, 0x9)?;
        let dc_i = abs12(bb::read32_mask(io, R_RPT_COM, B_PRT_COM_DCI)?);
        let dc_q = abs12(bb::read32_mask(io, R_RPT_COM, B_PRT_COM_DCQ)?);
        Ok(dc_i > 200 || dc_q > 200 || corr_val < 170)
    }

    /// `_dpk_set_offset` (rtw8852b_rfk.c:2146-2165): the RF TX AGC moved by
    /// `-gain_offset`, held within `DPK_TXAGC_LOWER..=UPPER`, in C's int
    /// arithmetic on the u8 read.
    fn set_offset<I: AxIo + ?Sized>(
        &mut self,
        io: &mut I,
        path: usize,
        gain_offset: i8,
    ) -> Result<u8, AxError> {
        let txagc = rf::read_rf(io, path_of(path), RR_TXAGC, RFREG_MASK)? as u8;
        let moved = i32::from(txagc) - i32::from(gain_offset);
        let txagc = if moved < i32::from(DPK_TXAGC_LOWER) {
            DPK_TXAGC_LOWER
        } else if moved > i32::from(DPK_TXAGC_UPPER) {
            DPK_TXAGC_UPPER
        } else {
            moved as u8
        };
        self.kip_set_txagc(io, path, txagc)?;
        Ok(txagc)
    }

    /// `_dpk_agc` (rtw8852b_rfk.c:2208-2325) with `loss_only` false, at 20
    /// MHz (so a gain adjustment bypasses the RX CFIR rather than running
    /// the loopback RX IQK).
    fn agc<I: AxIo + ?Sized>(
        &mut self,
        io: &mut I,
        path: usize,
        kidx: usize,
        init_txagc: u8,
    ) -> Result<u8, AxError> {
        #[derive(Clone, Copy)]
        enum AgcStep {
            SyncDgain,
            GainAdj,
            GainLossIdx,
            GlGtCriterion,
            GlLtCriterion,
            SetTxGain,
        }
        let p = path_of(path);
        let mut step = AgcStep::SyncDgain;
        let mut tmp_txagc = init_txagc;
        let mut tmp_gl_idx: u8 = 0;
        let mut goout = false;
        let mut agc_cnt: u8 = 0;
        let mut limited_rxbb = false;
        let mut dgain: u16 = 0;
        let mut limit: i32 = 200;
        loop {
            match step {
                AgcStep::SyncDgain => {
                    if self.sync(io, path)? {
                        tmp_txagc = DPK_TXAGC_INVAL;
                        goout = true;
                    } else {
                        // _dpk_dgain_read.
                        bb::field32(io, R_KIP_RPT1, B_KIP_RPT1_SEL, 0x0)?;
                        dgain = bb::read32_mask(io, R_RPT_COM, B_PRT_COM_DCI)? as u16;
                        step = if limited_rxbb {
                            AgcStep::GainLossIdx
                        } else {
                            AgcStep::GainAdj
                        };
                    }
                }
                AgcStep::GainAdj => {
                    let rxbb = rf::read_rf(io, p, RR_MOD, RFREG_MASKRXBB)? as u8;
                    let offset = dgain_mapping(dgain);
                    let sum = i32::from(rxbb) + i32::from(offset);
                    let tmp_rxbb = if sum > 0x1F {
                        limited_rxbb = true;
                        0x1F
                    } else if sum < 0 {
                        limited_rxbb = true;
                        0
                    } else {
                        sum as u32
                    };
                    rf::write_rf(io, p, RR_MOD, RFREG_MASKRXBB, tmp_rxbb)?;
                    if offset != 0 || agc_cnt == 0 {
                        // _dpk_bypass_rxcfir(true), with its debug read.
                        let reg = R_RXIQC + ((path as u32) << 8);
                        bb::field32(io, reg, B_RXIQC_BYPASS2, 1)?;
                        bb::field32(io, reg, B_RXIQC_BYPASS, 1)?;
                        bb::read32_mask(io, reg, MASKDWORD)?;
                    }
                    step = if !(342..=1922).contains(&dgain) {
                        AgcStep::SyncDgain
                    } else {
                        AgcStep::GainLossIdx
                    };
                    agc_cnt += 1;
                }
                AgcStep::GainLossIdx => {
                    // _dpk_gainloss, then _dpk_gainloss_read.
                    table_select(io, path, kidx, 1)?;
                    self.one_shot(io, path, GAIN_LOSS)?;
                    bb::field32(io, R_KIP_RPT1, B_KIP_RPT1_SEL, 0x6)?;
                    bb::field32(io, R_DPK_CFG2, B_DPK_CFG2_ST, 0x1)?;
                    tmp_gl_idx = bb::read32_mask(io, R_RPT_COM, B_PRT_COM_GL)? as u8;
                    step = if (tmp_gl_idx == 0 && pas_read(io)?) || tmp_gl_idx >= 7 {
                        AgcStep::GlGtCriterion
                    } else if tmp_gl_idx == 0 {
                        AgcStep::GlLtCriterion
                    } else {
                        AgcStep::SetTxGain
                    };
                }
                AgcStep::GlGtCriterion => {
                    if tmp_txagc == DPK_TXAGC_LOWER {
                        goout = true;
                    } else {
                        tmp_txagc = self.set_offset(io, path, 0x3)?;
                    }
                    step = AgcStep::GainLossIdx;
                    agc_cnt += 1;
                }
                AgcStep::GlLtCriterion => {
                    if tmp_txagc == DPK_TXAGC_UPPER {
                        goout = true;
                    } else {
                        tmp_txagc = self.set_offset(io, path, -2)?;
                    }
                    step = AgcStep::GainLossIdx;
                    agc_cnt += 1;
                }
                AgcStep::SetTxGain => {
                    tmp_txagc = self.set_offset(io, path, tmp_gl_idx as i8)?;
                    goout = true;
                    agc_cnt += 1;
                }
            }
            // while (!goout && agc_cnt < 6 && limit-- > 0)
            if goout || agc_cnt >= 6 {
                break;
            }
            let more = limit > 0;
            limit -= 1;
            if !more {
                break;
            }
        }
        Ok(tmp_txagc)
    }

    /// `_dpk_get_thermal` (rtw8852b_rfk.c:1876-1890): the thermal meter
    /// triggered, 200 us, then read.
    fn get_thermal<I: AxIo + ?Sized>(
        &mut self,
        io: &mut I,
        path: usize,
        kidx: usize,
    ) -> Result<u8, AxError> {
        let p = path_of(path);
        rf::write_rf(io, p, RR_TM, RR_TM_TRI, 0x1)?;
        rf::write_rf(io, p, RR_TM, RR_TM_TRI, 0x0)?;
        rf::write_rf(io, p, RR_TM, RR_TM_TRI, 0x1)?;
        io.delay_us(200);
        let ther = rf::read_rf(io, p, RR_TM, RR_TM_VAL)? as u8;
        self.state.bp[path][kidx].ther_dpk = ther;
        Ok(ther)
    }

    /// `_dpk_idl_mpa` (rtw8852b_rfk.c:2355-2367) with `_dpk_set_mdpd_para`
    /// (:2327-2353): MDPD order 2 on 5 GHz under 80 MHz, else 0.
    fn idl_mpa<I: AxIo + ?Sized>(
        &mut self,
        io: &mut I,
        path: usize,
        kidx: usize,
    ) -> Result<(), AxError> {
        if self.state.bp[path][kidx].band == HwBand::G5 as u8 {
            bb::field32(io, R_LDL_NORM, B_LDL_NORM_OP, 2)?;
            bb::clear32(io, R_LDL_NORM, B_LDL_NORM_PN)?;
            bb::clear32(io, R_MDPK_SYNC, B_MDPK_SYNC_MAN)?;
        } else {
            bb::field32(io, R_LDL_NORM, B_LDL_NORM_OP, 0)?;
            bb::field32(io, R_LDL_NORM, B_LDL_NORM_PN, 0x3)?;
            bb::field32(io, R_MDPK_SYNC, B_MDPK_SYNC_MAN, 0x1)?;
        }
        self.one_shot(io, path, MDPK_IDL)
    }

    /// `_dpk_fill_result` (rtw8852b_rfk.c:2369-2406).
    fn fill_result<I: AxIo + ?Sized>(
        &mut self,
        io: &mut I,
        path: usize,
        kidx: usize,
        gain: u8,
        txagc: u8,
    ) -> Result<(), AxError> {
        let po = (path as u32) << 8;
        let ko = (kidx as u32) << 2;
        let pwsf: u16 = 0x78;
        let gs = self.state.gs;
        bb::field32(io, R_COEF_SEL + po, B_COEF_SEL_MDPD, kidx as u32)?;
        let mask = 0x3F << ((u32::from(gain) << 3) + ((kidx as u32) << 4));
        bb::field32(io, R_TXAGC_RFK + po, mask, txagc.into())?;
        bb::field32(
            io,
            R_DPD_BND + po + ko,
            0x1FF << (u32::from(gain) << 4),
            pwsf.into(),
        )?;
        bb::field32(io, R_LOAD_COEF + po, B_LOAD_COEF_MDPD, 1)?;
        bb::field32(io, R_LOAD_COEF + po, B_LOAD_COEF_MDPD, 0)?;
        let bp = &mut self.state.bp[path][kidx];
        bp.txagc_dpk = txagc;
        bp.pwsf = pwsf;
        bp.gs = gs;
        let cfg = if gs == 0x7F { 0x007F_7F7F } else { 0x005B_5B5B };
        bb::field32(io, R_DPD_CH0A + po + ko, MASKDWORD, cfg)?;
        let order = order_convert(io)?;
        bb::field32(io, R_DPD_CH0A + po + ko, B_DPD_ORDER_V1, order)?;
        bb::field32(io, R_DPD_V1 + po, MASKDWORD, 0)?;
        bb::field32(io, R_MDPK_SYNC, B_MDPK_SYNC_SEL, 0)
    }

    /// `_dpk_onoff` (rtw8852b_rfk.c:1688-1700): the index's DPD on when
    /// enabled, not `off` and calibrated, with the MDPD order.
    fn onoff<I: AxIo + ?Sized>(
        &mut self,
        io: &mut I,
        path: usize,
        off: bool,
    ) -> Result<(), AxError> {
        let kidx = self.state.cur_idx[path];
        let val = self.state.is_dpk_enable && !off && self.state.bp[path][kidx].path_ok;
        let order = order_convert(io)?;
        let reg = R_DPD_CH0A + ((path as u32) << 8) + ((kidx as u32) << 2);
        bb::field32(io, reg, MASKBYTE3, (order << 1) | u32::from(val))
    }
}

/// `_dpk_order_convert` (rtw8852b_rfk.c:1675-1686): `0x3 >> order`.
fn order_convert<I: AxIo + ?Sized>(io: &mut I) -> Result<u32, AxError> {
    let order = bb::read32_mask(io, R_LDL_NORM, B_LDL_NORM_OP)?;
    Ok(0x3 >> order)
}

/// `_dpk_table_select` (rtw8852b_rfk.c:1962-1972).
fn table_select<I: AxIo + ?Sized>(
    io: &mut I,
    path: usize,
    kidx: usize,
    gain: u8,
) -> Result<(), AxError> {
    let val = 0x80 + (kidx as u32) * 0x20 + u32::from(gain) * 0x10;
    bb::field32(io, R_DPD_CH0 + ((path as u32) << 8), MASKBYTE3, val)
}

/// `_dpk_tssi_pause` (rtw8852b_rfk.c:1811-1819).
fn tssi_pause<I: AxIo + ?Sized>(io: &mut I, path: usize, pause: bool) -> Result<(), AxError> {
    bb::field32(
        io,
        R_P0_TSSI_TRK + ((path as u32) << 13),
        B_P0_TSSI_TRK_EN,
        u32::from(pause),
    )
}

/// `_dpk_dgain_mapping` (rtw8852b_rfk.c:2037-2083): the RX BB step for a
/// digital gain.
fn dgain_mapping(dgain: u16) -> i8 {
    const BND: [u16; 15] = [
        0xBF1, 0xAA5, 0x97D, 0x875, 0x789, 0x6B7, 0x5FC, 0x556, 0x4C1, 0x43D, 0x3C7, 0x35E, 0x2AC,
        0x262, 0x220,
    ];
    const OFFSET: [i8; 15] = [6, 6, 5, 4, 3, 2, 1, 0, -1, -2, -3, -4, -5, -6, -7];
    for (bnd, offset) in BND.into_iter().zip(OFFSET) {
        if dgain >= bnd {
            return offset;
        }
    }
    -8
}

/// `_dpk_pas_read(true)` (rtw8852b_rfk.c:2167-2206): whether the first PA
/// sample's power is at least 8/5 of the last's.
fn pas_read<I: AxIo + ?Sized>(io: &mut I) -> Result<bool, AxError> {
    bb::field32(io, R_KIP_RPT1, MASKBYTE2, 0x06)?;
    bb::field32(io, R_DPK_CFG2, B_DPK_CFG2_ST, 0x0)?;
    bb::field32(io, R_DPK_CFG3, MASKBYTE2, 0x08)?;
    bb::field32(io, R_DPK_CFG3, MASKBYTE3, 0x00)?;
    let val1_i = abs12(bb::read32_mask(io, R_RPT_COM, MASKHWORD)?);
    let val1_q = abs12(bb::read32_mask(io, R_RPT_COM, MASKLWORD)?);
    bb::field32(io, R_DPK_CFG3, MASKBYTE3, 0x1F)?;
    let val2_i = abs12(bb::read32_mask(io, R_RPT_COM, MASKHWORD)?);
    let val2_q = abs12(bb::read32_mask(io, R_RPT_COM, MASKLWORD)?);
    // u32 arithmetic, as Linux's.
    let p1 = val1_i
        .wrapping_mul(val1_i)
        .wrapping_add(val1_q.wrapping_mul(val1_q));
    let p2 = val2_i
        .wrapping_mul(val2_i)
        .wrapping_add(val2_q.wrapping_mul(val2_q));
    Ok(p1 >= p2.wrapping_mul(8) / 5)
}

#[cfg(test)]
mod tests;
