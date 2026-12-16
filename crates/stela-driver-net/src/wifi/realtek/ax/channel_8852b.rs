// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2019-2020  Realtek Corporation
// Copyright(c) 2024  Realtek Corporation
//! An RTL8852BE's channel switch, `__rtw89_set_channel` (pinned
//! rtw89/core.c:568-598) on MAC 0 and PHY 0 without DBCC, for the 20 MHz
//! 2.4 or 5 GHz [`Chan`] the RTL8852CE's [`super::channel`] takes (the
//! RTL8852B has no 6 GHz). [`set_channel`] runs the chip ops of
//! `rtw8852b_chip_ops` (rtw8852b.c:846-902):
//! - [`help_enter`] is `rtw8852b_set_channel_help(enter)` (rtw8852b.c:
//!   675-695): the TX scheduler stopped through the firmware's register
//!   mailbox (`rtw89_mac_stop_sch_tx`, [`h2creg::stop_sch_tx`]), PPDU status
//!   off (`cmac::cfg_ppdu_status`), `rtw8852b_tssi_cont_en_phyidx(false)`
//!   (:640-667), `rtw8852b_adc_en(false)` (:661-667), 40 us, then
//!   `rtw8852b_bb_reset_en(false)` (:588-611);
//! - [`set_channel_mac`] is `__rtw8852bx_set_channel_mac`
//!   (rtw8852b_common.c:451-497) through `rtw8852b_set_channel`
//!   (rtw8852b.c:628-636);
//! - [`set_channel_bb`] is `__rtw8852bx_set_channel_bb` (:1166-1203):
//!   `rtw8852bx_ctrl_sco_cck` (:509-517), `rtw8852bx_ctrl_ch` (:745-802)
//!   with `rtw8852bx_sco_mapping` (:519-545), `rtw8852bx_set_gain_error`
//!   (:577-609), `rtw8852bx_set_gain_offset` (:632-703,
//!   [`dm::set_gain_offset_8852b_at`]) and `rtw8852bx_set_rxsc_rpl_comp`
//!   (:705-743); `rtw8852bx_ctrl_bw` (:900-1009) with `rtw8852b_bw_setting`
//!   (:804-833); `rtw8852bx_ctrl_cck_en` (:1011-1020); the RTL8852B's 5 GHz
//!   BT-share clear (:1180-1195); the channel index; `rtw8852bx_5m_mask`
//!   (:1022-1075); `rtw8852bx_bb_set_pop` (:1115-1119, monitor mode only)
//!   and `__rtw8852bx_bb_reset_all` (:1077-1087, [`bb::bb_reset`]);
//! - [`set_channel_rf`] is `rtw8852b_set_channel_rf` (rtw8852b_rfk.c:
//!   4164-4170), `rtw8852b_ctrl_bw_ch` (:4155-4162): `_ctrl_ch` (:4111-4117)
//!   with `_ch_setting` (:4075-4109), whose path-A DAV write is `_set_ch`
//!   (:4066-4073), `_set_s0_arfc18` (:3998-4016) and `_lck_check`
//!   (:4018-4064); `_ctrl_bw` (:3989-3996) with `_bw_setting` (:3947-3987);
//!   `_rxbb_bw` (:4140-4153) with `_set_rxbb_bw` (:4119-4138);
//! - then `rtw8852bx_set_txpwr` ([`super::txpwr::set_txpwr_8852b`]) with the
//!   TX scheduler still stopped and the BB still held in reset;
//! - [`help_exit`] is `rtw8852b_set_channel_help(exit)` (rtw8852b.c:
//!   689-695), the scheduler resumed through the mailbox
//!   (`rtw89_mac_resume_sch_tx`, [`h2creg::resume_sch_tx`]).
//!
//! Unlike the RTL8852C's, the RTL8852B's BB part never calls
//! `ctrl_btg_bt_rx`: on 5 GHz it clears the BT share fields itself, and
//! nothing in the switch shares them again on 2.4 GHz (Linux leaves that to
//! the coex's band notify, which is not ported). The register reads Linux
//! makes only for its debug prints are kept (`_ch_setting`'s, `_bw_setting`'s
//! and `_set_rxbb_bw`'s read-backs, `_lck_check`'s last two), as
//! [`super::rfk_8852b`] keeps them. `_set_s0_arfc18`'s LCK poll only logs a
//! timeout in Linux and goes on; so does this, and [`set_channel_rf`]
//! returns whether it timed out.
//!
//! Where Linux ignores a failed scheduler pause or CMAC check, this fails,
//! as the RTL8852C's switch does. The band notify after the switch,
//! `rtw8852b_rfk_band_changed` (`rtw8852b_tssi_scan`, which runs whatever
//! the TSSI mode, unlike the RTL8852C's), and `rtw8852b_rfk_channel` are the
//! live chip's ([`super::rfk_8852b::band_switched`],
//! [`super::rfk_8852b::rfk_channel`]). This module grants no DBCC, no PHY 1,
//! no 6 GHz and no 40 or 80 MHz channel, and transmits nothing.
use super::bb::{self, BbGain};
use super::chan::{Chan, HwBand, Subband};
use super::channel::{ChannelError, ChannelInputs, TxPower, check_chan};
use super::cmac::cfg_ppdu_status;
use super::dm::{self, GainOffset8852b};
use super::elements::RfPath;
use super::h2creg::{self, H2cReg};
use super::io::{self, AxError, AxIo, Polled, poll_sample_atomic};
use super::rf::{RFREG_MASK, read_rf, write_rf};
use super::txpwr;

// reg.h (pinned rtw89): MAC registers of band 0.
const R_AX_WMAC_RFMOD: u32 = 0xC010;
const B_AX_WMAC_RFMOD_MASK: u8 = 0x3; // GENMASK(1, 0)
const R_AX_TX_SUB_CARRIER_VALUE: u32 = 0xC088;
const R_AX_TXRATE_CHK: u32 = 0xC628;
const B_AX_BAND_MODE: u8 = 1 << 4;
const B_AX_RTS_LIMIT_IN_OFDM6: u8 = 1 << 1;
const B_AX_CHECK_CCK_EN: u8 = 1 << 0;

// reg.h: BB registers (offsets from `bb::CR_BASE`).
/// `R_P0_TSSI_TRK` / `B_P0_TSSI_TRK_EN` b30 and `R_P0_TXPW_RSTB` /
/// `B_P0_TXPW_RSTB_MANON` b30, path A then B (`rtw8852b_tssi_cont_en`'s
/// `tssi_trk` and `ctrl_bbrst`, reg.h:9887-9888, 9936-9937, 10079-10080,
/// 10097-10098).
const TSSI_TRK: [u32; 2] = [0x5818, 0x7818];
const TXPW_RSTB: [u32; 2] = [0x58DC, 0x78DC];
const B_TSSI_BIT: u32 = 1 << 30;
const R_ADC_FIFO: u32 = 0x20FC;
const B_ADC_FIFO_RST: u32 = 0xFF00_0000; // GENMASK(31, 24)
/// `R_RXCCA` / `B_RXCCA_DIS` b31 (reg.h:9344-9345), the RTL8852B's CCK RX
/// CCA disable.
const R_RXCCA: u32 = 0x2344;
const B_RXCCA_DIS: u32 = 1 << 31;
const R_PD_CTRL: u32 = 0x0C3C;
const B_PD_HIT_DIS: u32 = 1 << 9;
const R_S0_HW_SI_DIS: u32 = 0x1200;
const R_S1_HW_SI_DIS: u32 = 0x3200;
/// `B_S0_HW_SI_DIS_W_R_TRIG` and `B_S1_...`: GENMASK(30, 28).
const B_HW_SI_DIS_W_R_TRIG: u32 = 0x7000_0000;
const R_RSTB_ASYNC: u32 = 0x0704;
const B_RSTB_ASYNC_ALL: u32 = 1 << 1;

/// `R_RXSCOBC` / `B_RXSCOBC_TH` and `R_RXSCOCCK` / `B_RXSCOCCK_TH`, [18:0]
/// each (reg.h:9364-9367).
const R_RXSCOBC: u32 = 0x23B0;
const R_RXSCOCCK: u32 = 0x23B4;
const B_RXSCO_TH: u32 = 0x7_FFFF;
/// `R_PATH0_BAND_SEL_V1` and `R_PATH1_BAND_SEL_V1`, b17 each
/// (reg.h:9627-9628, 9673-9674).
const BAND_SEL: [u32; 2] = [0x4738, 0x4AA4];
const B_BAND_SEL_MSK_V1: u32 = 1 << 17;
/// `R_FC0_BW_V1` with `B_FC0_BW_SET` [31:30], `B_ANT_RX_BT_SEG0` [25:22]
/// and `B_FC0_BW_INV` [6:0] (reg.h:9702-9707).
const R_FC0_BW_V1: u32 = 0x49C0;
const B_FC0_BW_SET: u32 = 0xC000_0000;
const B_ANT_RX_BT_SEG0: u32 = 0x03C0_0000;
const B_FC0_BW_INV: u32 = 0x7F;
/// `R_TXFIR0`..`R_TXFIRE`, each `B_TXFIR_C*` [23:0] (reg.h:9324-9339).
const TXFIR: [u32; 8] = [
    0x2300, 0x2304, 0x2308, 0x230C, 0x2310, 0x2314, 0x2318, 0x231C,
];
const B_TXFIR: u32 = 0xFF_FFFF;
/// `rtw8852bx_ctrl_ch`'s CCK parameters for channel 14 and for every other
/// channel (rtw8852b_common.c:770-789), written on 5 GHz too.
const TXFIR_CH14: [u32; 8] = [
    0x3B13FF, 0x1C42DE, 0xFDB0AD, 0xF60F6E, 0xFD8F92, 0x2D011, 0x1C02C, 0xFFF00A,
];
const TXFIR_OTHER: [u32; 8] = [
    0x3D23FF, 0x29B354, 0xFC1C8, 0xFDB053, 0xF86F9A, 0xFAEF92, 0xFE5FCC, 0xFFDFF5,
];
/// `R_P0_RPL1`, `R_P1_RPL1` with `B_P0_RPL1_MASK` [31:8] (shift 8), and
/// `R_P0_RPL2`/`R_P1_RPL2`, `R_P0_RPL3`/`R_P1_RPL3` (reg.h:9722-9745).
const R_P0_RPL1: u32 = 0x49B0;
const R_P1_RPL1: u32 = 0x4A00;
const B_P0_RPL1_MASK: u32 = 0xFFFF_FF00;
const R_P0_RPL2: u32 = 0x49B4;
const R_P1_RPL2: u32 = 0x4A04;
const R_P0_RPL3: u32 = 0x49B8;
const R_P1_RPL3: u32 = 0x4A08;
/// `R_CHBW_MOD_V1` with `B_BT_SHARE` b14, `B_CHBW_MOD_SBW` [13:12],
/// `B_CHBW_MOD_PRICH` [11:8] and `B_ANT_RX_SEG0` [3:0] (reg.h:9712-9716).
const R_CHBW_MOD_V1: u32 = 0x49C4;
const B_BT_SHARE: u32 = 1 << 14;
const B_CHBW_MOD_SBW: u32 = 0x3000;
const B_CHBW_MOD_PRICH: u32 = 0x0F00;
const B_ANT_RX_SEG0: u32 = 0xF;
/// `R_P0_RFMODE_ORI_RX` and `R_P1_RFMODE_ORI_RX`, [23:12] each
/// (reg.h:9094-9095, 9435-9436).
const RFMODE_ORI_RX: [u32; 2] = [0x12AC, 0x32AC];
const B_RFMODE_ORI_RX_ALL: u32 = 0x00FF_F000;
/// `rtw8852b_bw_setting`'s `adc_sel` [14:13] and `wbadc_sel` [5:4]
/// (rtw8852b_common.c:804-833).
const ADC_SEL: [u32; 2] = [0xC0EC, 0xC1EC];
const B_ADC_SEL: u32 = 0x6000;
const WBADC_SEL: [u32; 2] = [0xC0E4, 0xC1E4];
const B_WBADC_SEL: u32 = 0x30;
/// `R_UPD_CLK_ADC` / `B_ENABLE_CCK` (reg.h:8886-8890).
const R_UPD_CLK_ADC: u32 = 0x0700;
const B_ENABLE_CCK: u32 = 1 << 5;
/// `R_PATH0_BT_SHARE_V1` b19 and `R_PATH0_BTG_PATH_V1` b22, and their
/// path-1 twins (reg.h:9630-9633, 9676-9679).
const BT_SHARE_V1: [u32; 2] = [0x4738, 0x4AA4];
const B_BT_SHARE_V1: u32 = 1 << 19;
const B_BTG_PATH_V1: u32 = 1 << 22;
/// `R_BT_DYN_DC_EST_EN_V1` b31 (reg.h:9502-9503) and `R_GNT_BT_WGT_EN`
/// b21 (reg.h:9024-9025).
const R_BT_DYN_DC_EST_EN_V1: u32 = 0x4420;
const B_BT_DYN_DC_EST_EN_MSK: u32 = 1 << 31;
const R_GNT_BT_WGT_EN: u32 = 0x0C6C;
const B_GNT_BT_WGT_EN: u32 = 1 << 21;
/// `R_MAC_PIN_SEL` / `B_CH_IDX_SEG0` [23:16] (reg.h:8903-8905).
const R_MAC_PIN_SEL: u32 = 0x0734;
const B_CH_IDX_SEG0: u32 = 0x00FF_0000;
/// `R_PATH0_5MDET_V1`, `R_PATH1_5MDET_V1` (`B_PATH*_5MDET_EN` b12) and
/// `R_ASSIGN_SBD_OPT_V1` / `B_ASSIGN_SBD_OPT_EN_V1` b31 (reg.h:9504-9505,
/// 9783-9798).
const PATH_5MDET_V1: [u32; 2] = [0x46F8, 0x47B8];
const B_5MDET_EN: u32 = 1 << 12;
const R_ASSIGN_SBD_OPT_V1: u32 = 0x4440;
const B_ASSIGN_SBD_OPT_EN_V1: u32 = 1 << 31;

// reg.h: RF registers.
/// `RR_CFGCH` (DAV, over SWSI) and `RR_CFGCH_V1` (DDV, the direct window),
/// with their fields (reg.h:8583-8603).
const RR_CFGCH: u32 = 0x18;
const RR_CFGCH_V1: u32 = 0x10018;
const RR_CFGCH_BAND1: u32 = 0x3_0000; // GENMASK(17, 16)
const RR_CFGCH_POW_LCK: u32 = 1 << 15;
const RR_CFGCH_TRX_AH: u32 = 1 << 14;
const RR_CFGCH_BCN: u32 = 1 << 13;
const RR_CFGCH_BW2: u32 = 1 << 12;
const RR_CFGCH_BW: u32 = 0x0C00; // GENMASK(11, 10)
const RR_CFGCH_BAND0: u32 = 0x0300; // GENMASK(9, 8)
const RR_CFGCH_CH: u32 = 0x00FF; // GENMASK(7, 0)
/// `CFGCH_BAND1_5G` and `CFGCH_BAND0_5G` (1) in their fields.
const CFGCH_BAND_5G: u32 = (1 << 16) | (1 << 8);
/// `CFGCH_BW_20M` (3) in `RR_CFGCH_BW`.
const CFGCH_BW_20M: u32 = 3 << 10;
/// The bits both `_ch_setting` and `_bw_setting` clear before setting BW2.
const RR_CFGCH_LCK_BITS: u32 = RR_CFGCH_POW_LCK | RR_CFGCH_TRX_AH | RR_CFGCH_BCN | RR_CFGCH_BW2;
const RR_LDO: u32 = 0xB1;
const RR_LDO_SEL: u32 = 0x1C0; // GENMASK(8, 6)
const RR_LPF: u32 = 0xB7;
const RR_LPF_BUSY: u32 = 1 << 8;
const RR_SYNFB: u32 = 0xC5;
const RR_SYNFB_LK: u32 = 1 << 15;
const RR_MMD: u32 = 0xD5;
const RR_MMD_RST_EN: u32 = 1 << 8;
const RR_MMD_RST_SYN: u32 = 1 << 6;
const RR_LCK_TRG: u32 = 0xD3;
const RR_LCK_TRGSEL: u32 = 1 << 8;
const RR_POW: u32 = 0xA0;
const RR_POW_SYN: u32 = 0xC; // GENMASK(3, 2)
const RR_SX: u32 = 0xAF;
const RR_SYNLUT: u32 = 0xDD;
const RR_SYNLUT_MOD: u32 = 1 << 4;
const RR_LCKST: u32 = 0xCF;
const RR_LCKST_BIN: u32 = 1 << 0;
const RR_VCO: u32 = 0xB2;
const RR_LUTWE2: u32 = 0xEE;
const RR_LUTWE2_RTXBW: u32 = 1 << 2;
const RR_LUTWA: u32 = 0x33;
const RR_LUTWA_M2: u32 = 0x1F; // GENMASK(4, 0)
const RR_LUTWD0: u32 = 0x3F;
const RR_LUTWD0_LB: u32 = 0x3F; // GENMASK(5, 0)

/// `_kpath` without DBCC is `RF_AB` (rtw8852b_rfk.c:277-296).
const KPATH: [RfPath; 2] = [RfPath::A, RfPath::B];

/// `rtw8852bx_sco_barker_threshold` and `rtw8852bx_sco_cck_threshold`
/// (rtw8852b_common.c:499-507), by channel - 1.
const SCO_BARKER_THRESHOLD: [u32; 14] = [
    0x1CFEA, 0x1D0E1, 0x1D1D7, 0x1D2CD, 0x1D3C3, 0x1D4B9, 0x1D5B0, 0x1D6A6, 0x1D79C, 0x1D892,
    0x1D988, 0x1DA7F, 0x1DB75, 0x1DDC4,
];
const SCO_CCK_THRESHOLD: [u32; 14] = [
    0x27DE3, 0x27F35, 0x28088, 0x281DA, 0x2832D, 0x2847F, 0x285D2, 0x28724, 0x28877, 0x289C9,
    0x28B1C, 0x28C6E, 0x28DC1, 0x290ED,
];

/// `LNA_GAIN_NUM` (core.h:6829).
const LNA_GAIN_NUM: usize = 7;
/// `bb_gain_lna` (rtw8852b_common.c:553-568): the 2G register by path, the
/// 5G register by path, the mask.
const BB_GAIN_LNA: [([u32; 2], [u32; 2], u32); LNA_GAIN_NUM] = [
    ([0x4678, 0x475C], [0x45DC, 0x4740], 0x00FF_0000),
    ([0x4678, 0x475C], [0x45DC, 0x4740], 0xFF00_0000),
    ([0x467C, 0x4760], [0x4660, 0x4744], 0x0000_00FF),
    ([0x467C, 0x4760], [0x4660, 0x4744], 0x0000_FF00),
    ([0x467C, 0x4760], [0x4660, 0x4744], 0x00FF_0000),
    ([0x467C, 0x4760], [0x4660, 0x4744], 0xFF00_0000),
    ([0x4680, 0x4764], [0x4664, 0x4748], 0x0000_00FF),
];
/// `bb_gain_tia` (rtw8852b_common.c:570-575), laid out as [`BB_GAIN_LNA`].
const BB_GAIN_TIA: [([u32; 2], [u32; 2], u32); 2] = [
    ([0x4680, 0x4764], [0x4664, 0x4748], 0x00FF_0000),
    ([0x4680, 0x4764], [0x4664, 0x4748], 0xFF00_0000),
];

/// What the RTL8852BE's switch takes beyond [`ChannelInputs`]: its
/// `set_gain_offset` reads the phycap gain compensation and `rssi_base`
/// as well, and its help pauses the TX scheduler through the firmware's
/// register mailbox, whose counters go on from the bring-up's.
#[derive(Debug)]
pub struct Chip8852b<'a> {
    /// `efuse_gain.comp` when `comp_valid`.
    pub gain_comp: Option<[[i8; 5]; 2]>,
    /// `efuse_gain.rssi_base[PHY0]`, as `__rtw8852bx_bb_sethw` read it.
    pub rssi_base: i8,
    /// The mailbox counters, as the last message left them.
    pub h2creg: &'a mut H2cReg,
}

/// `rtw8852b_tssi_cont_en_phyidx(en, PHY0)` without DBCC: path A then B,
/// the TX power manual-on bit then the TSSI tracking bit set to `!en`.
fn tssi_cont_en<I: AxIo + ?Sized>(io: &mut I, en: bool) -> Result<(), AxError> {
    let v = u32::from(!en);
    for path in 0..2 {
        bb::field32(io, TXPW_RSTB[path], B_TSSI_BIT, v)?;
        bb::field32(io, TSSI_TRK[path], B_TSSI_BIT, v)?;
    }
    Ok(())
}

/// `rtw8852b_set_channel_help(true, ..)` (rtw8852b.c:675-688): the TX
/// scheduler paused through the firmware ([`h2creg::stop_sch_tx`], whose
/// `R_AX_CTN_TXEN` read is returned for [`help_exit`]), the PPDU status
/// report off, TSSI tracking and the ADC FIFO off, 40 us, then the BB held
/// in reset (`rtw8852b_bb_reset_en(false)`: CCK RX CCA and PD hit off, both
/// SI triggers held, 1 us, the asynchronous reset asserted). Linux passes
/// the channel, but nothing in the enter half reads it.
pub fn help_enter<I: AxIo + ?Sized>(io: &mut I, regs: &mut H2cReg) -> Result<u16, AxError> {
    let tx_en = h2creg::stop_sch_tx(io, regs)?;
    cfg_ppdu_status(io, false)?;
    tssi_cont_en(io, false)?;
    bb::field32(io, R_ADC_FIFO, B_ADC_FIFO_RST, 0xF)?;
    io.delay_us(40);
    bb::field32(io, R_RXCCA, B_RXCCA_DIS, 1)?;
    bb::field32(io, R_PD_CTRL, B_PD_HIT_DIS, 1)?;
    bb::field32(io, R_S0_HW_SI_DIS, B_HW_SI_DIS_W_R_TRIG, 0x7)?;
    bb::field32(io, R_S1_HW_SI_DIS, B_HW_SI_DIS_W_R_TRIG, 0x7)?;
    io.delay_us(1);
    bb::field32(io, R_RSTB_ASYNC, B_RSTB_ASYNC_ALL, 0)?;
    Ok(tx_en)
}

/// `rtw8852b_set_channel_help(false, ..)` (rtw8852b.c:689-695): the PPDU
/// status report and the ADC FIFO back on, TSSI tracking back, the BB out of
/// reset (`rtw8852b_bb_reset_en(true)`: CCK RX CCA re-enabled on 2.4 GHz
/// only, as Linux does), then the TX scheduler resumed through the firmware
/// with `tx_en` ([`h2creg::resume_sch_tx`]).
pub fn help_exit<I: AxIo + ?Sized>(
    io: &mut I,
    regs: &mut H2cReg,
    chan: &Chan,
    tx_en: u16,
) -> Result<(), AxError> {
    cfg_ppdu_status(io, true)?;
    bb::field32(io, R_ADC_FIFO, B_ADC_FIFO_RST, 0)?;
    tssi_cont_en(io, true)?;
    bb::field32(io, R_S0_HW_SI_DIS, B_HW_SI_DIS_W_R_TRIG, 0)?;
    bb::field32(io, R_S1_HW_SI_DIS, B_HW_SI_DIS_W_R_TRIG, 0)?;
    bb::field32(io, R_RSTB_ASYNC, B_RSTB_ASYNC_ALL, 1)?;
    if chan.band == HwBand::G2 {
        bb::field32(io, R_RXCCA, B_RXCCA_DIS, 0)?;
    }
    bb::field32(io, R_PD_CTRL, B_PD_HIT_DIS, 0)?;
    h2creg::resume_sch_tx(io, regs, tx_en)
}

/// `__rtw8852bx_set_channel_mac(chan, MAC_0)` (rtw8852b_common.c:451-497) at
/// 20 MHz: RFMOD cleared and no TX sub-carrier, then the TX rate checks by
/// channel: above 14 `BAND_MODE` cleared then `CHECK_CCK_EN |
/// RTS_LIMIT_IN_OFDM6` set, else `BAND_MODE` set then the two cleared. Every
/// write is an 8-bit read-modify-write but the sub-carrier's.
pub fn set_channel_mac<I: AxIo + ?Sized>(io: &mut I, chan: &Chan) -> Result<(), AxError> {
    io::clear8(io, R_AX_WMAC_RFMOD, B_AX_WMAC_RFMOD_MASK)?;
    io.write32(R_AX_TX_SUB_CARRIER_VALUE, 0)?;
    let cck_rts = B_AX_CHECK_CCK_EN | B_AX_RTS_LIMIT_IN_OFDM6;
    if chan.channel > 14 {
        io::clear8(io, R_AX_TXRATE_CHK, B_AX_BAND_MODE)?;
        io::set8(io, R_AX_TXRATE_CHK, cck_rts)
    } else {
        io::set8(io, R_AX_TXRATE_CHK, B_AX_BAND_MODE)?;
        io::clear8(io, R_AX_TXRATE_CHK, cck_rts)
    }
}

/// `rtw8852bx_sco_mapping(central_ch)` (rtw8852b_common.c:519-545).
fn sco_mapping(ch: u8) -> u8 {
    match ch {
        1 => 109,
        2..=6 => 108,
        7..=10 => 107,
        11..=14 => 106,
        36 | 38 => 51,
        40..=58 => 50,
        60..=64 => 49,
        100 | 102 => 48,
        104..=126 => 47,
        128..=151 => 46,
        153..=177 => 45,
        _ => 0,
    }
}

/// An `s8` gain as `rtw89_phy_write32_mask` takes it: sign-extended to the
/// u32 that the mask then cuts.
fn s8(v: i8) -> u32 {
    i32::from(v) as u32
}

/// `rtw8852bx_set_gain_error(subband, path)` (rtw8852b_common.c:577-609):
/// the firmware's seven LNA gains, then its two TIA gains, of `chan`'s BB
/// gain band into the path's 2G or 5G registers. Unlike the RTL8852C's, no
/// bypass or OP1dB gain is written.
fn set_gain_error<I: AxIo + ?Sized>(
    io: &mut I,
    gain: &BbGain,
    chan: &Chan,
    p: usize,
) -> Result<(), AxError> {
    let gb = chan.bb_gain_band();
    let is_2g = chan.subband == Subband::G2;
    for (i, &(reg_g, reg_a, mask)) in BB_GAIN_LNA.iter().enumerate() {
        let reg = if is_2g { reg_g[p] } else { reg_a[p] };
        bb::field32(io, reg, mask, s8(gain.lna_gain[gb][p][i]))?;
    }
    for (i, &(reg_g, reg_a, mask)) in BB_GAIN_TIA.iter().enumerate() {
        let reg = if is_2g { reg_g[p] } else { reg_a[p] };
        bb::field32(io, reg, mask, s8(gain.tia_gain[gb][p][i]))?;
    }
    Ok(())
}

/// `u32_encode_bits(v, mask)` of an int: `v` cut to the field.
fn encode(v: i32, mask: u32) -> u32 {
    ((v as u32) << mask.trailing_zeros()) & mask
}

/// The two paths' mean, `(a + b) >> 1` in C's int arithmetic.
fn mean(a: i8, b: i8) -> i32 {
    (i32::from(a) + i32::from(b)) >> 1
}

/// `rtw8852bx_set_rxsc_rpl_comp(subband)` (rtw8852b_common.c:705-743): the
/// two paths' mean RPL offsets of `chan`'s BB gain band, from the firmware's
/// BB gain table: the 20 MHz one and the 40 MHz sub-channels 0 and 1 into
/// [31:8] of both `RPL1` words (read-modify-writes that keep the RPL bias
/// [7:0]); 40 MHz sub-channel 2 and 80 MHz sub-channels 0, 1 and 10 written
/// whole into both `RPL2` words; 80 MHz sub-channels 2, 3, 4 and 9 written
/// whole into both `RPL3` words.
fn set_rxsc_rpl_comp<I: AxIo + ?Sized>(
    io: &mut I,
    gain: &BbGain,
    chan: &Chan,
) -> Result<(), AxError> {
    let band = chan.bb_gain_band();
    let r20 = &gain.rpl_ofst_20[band];
    let [a40, b40] = &gain.rpl_ofst_40[band];
    let [a80, b80] = &gain.rpl_ofst_80[band];
    let val = encode(mean(r20[0], r20[1]), 0x0000_FF00)
        | encode(mean(a40[0], b40[0]), 0x00FF_0000)
        | encode(mean(a40[1], b40[1]), 0xFF00_0000);
    bb::field32(io, R_P0_RPL1, B_P0_RPL1_MASK, val >> 8)?;
    bb::field32(io, R_P1_RPL1, B_P0_RPL1_MASK, val >> 8)?;
    let val = encode(mean(a40[2], b40[2]), 0x0000_00FF)
        | encode(mean(a80[0], b80[0]), 0x0000_FF00)
        | encode(mean(a80[1], b80[1]), 0x00FF_0000)
        | encode(mean(a80[10], b80[10]), 0xFF00_0000);
    bb::write32(io, R_P0_RPL2, val)?;
    bb::write32(io, R_P1_RPL2, val)?;
    let val = encode(mean(a80[2], b80[2]), 0x0000_00FF)
        | encode(mean(a80[3], b80[3]), 0x0000_FF00)
        | encode(mean(a80[4], b80[4]), 0x00FF_0000)
        | encode(mean(a80[9], b80[9]), 0xFF00_0000);
    bb::write32(io, R_P0_RPL3, val)?;
    bb::write32(io, R_P1_RPL3, val)
}

/// `rtw8852bx_ctrl_ch(chan, PHY0)` (rtw8852b_common.c:745-802): each path's
/// band select, the SCO compensation, the CCK TX filter (on 5 GHz too),
/// the gain error of path A then B, the gain offset
/// ([`dm::set_gain_offset_8852b_at`]) and the RX sub-channel RPL
/// compensation.
fn ctrl_ch<I: AxIo + ?Sized>(
    io: &mut I,
    chan: &Chan,
    inputs: &ChannelInputs<'_>,
    chip: &Chip8852b<'_>,
) -> Result<(), AxError> {
    let is_2g = chan.channel <= 14;
    for reg in BAND_SEL {
        bb::field32(io, reg, B_BAND_SEL_MSK_V1, u32::from(is_2g))?;
    }
    bb::field32(
        io,
        R_FC0_BW_V1,
        B_FC0_BW_INV,
        u32::from(sco_mapping(chan.channel)),
    )?;
    let fir = if chan.channel == 14 {
        TXFIR_CH14
    } else {
        TXFIR_OTHER
    };
    for (reg, v) in TXFIR.into_iter().zip(fir) {
        bb::field32(io, reg, B_TXFIR, v)?;
    }
    set_gain_error(io, inputs.gain, chan, 0)?;
    set_gain_error(io, inputs.gain, chan, 1)?;
    let gain = GainOffset8852b {
        rx_gain: inputs.rx_gain,
        gain_comp: chip.gain_comp,
        bases: [inputs.offset_base, chip.rssi_base],
    };
    dm::set_gain_offset_8852b_at(
        io,
        &gain,
        chan.subband as usize,
        chan.ofdm_gain_offset(),
        chan.subband == Subband::G2,
    )?;
    set_rxsc_rpl_comp(io, inputs.gain, chan)
}

/// `rtw8852bx_ctrl_bw(pri_ch_idx, 20 MHz, PHY0)` (rtw8852b_common.c:
/// 900-1009) for an RTL8852B: the RX path read from `R_CHBW_MOD_V1` [3:0]
/// first; no BW40 set or sub-band mode; RF mode 0x333 on both paths;
/// `rtw8852b_bw_setting` for path A then B; then, for an RX path of A only
/// (1) or B only (2), the other path's RF mode back to 0x111.
fn ctrl_bw_20<I: AxIo + ?Sized>(io: &mut I) -> Result<(), AxError> {
    let rx_path_0 = bb::read32_mask(io, R_CHBW_MOD_V1, B_ANT_RX_SEG0)?;
    bb::field32(io, R_FC0_BW_V1, B_FC0_BW_SET, 0)?;
    bb::field32(io, R_CHBW_MOD_V1, B_CHBW_MOD_SBW, 0)?;
    bb::field32(io, R_CHBW_MOD_V1, B_CHBW_MOD_PRICH, 0)?;
    for reg in RFMODE_ORI_RX {
        bb::field32(io, reg, B_RFMODE_ORI_RX_ALL, 0x333)?;
    }
    for (adc, wbadc) in ADC_SEL.into_iter().zip(WBADC_SEL) {
        bb::field32(io, adc, B_ADC_SEL, 0x0)?;
        bb::field32(io, wbadc, B_WBADC_SEL, 0x2)?;
    }
    match rx_path_0 {
        1 => bb::field32(io, RFMODE_ORI_RX[1], B_RFMODE_ORI_RX_ALL, 0x111),
        2 => bb::field32(io, RFMODE_ORI_RX[0], B_RFMODE_ORI_RX_ALL, 0x111),
        _ => Ok(()),
    }
}

/// `__rtw8852bx_set_channel_bb(chan, PHY0)` (rtw8852b_common.c:1166-1203)
/// for an RTL8852B and a 20 MHz 2.4 or 5 GHz [`Chan`], in Linux's order:
/// 1. 2.4 GHz only, the CCK SCO thresholds (`rtw8852bx_ctrl_sco_cck`);
/// 2. `ctrl_ch`: band selects, SCO, CCK TX filter, gain error, gain offset,
///    RX sub-channel RPL compensation;
/// 3. `ctrl_bw` at 20 MHz;
/// 4. `ctrl_cck_en`: CCK and CCK RX CCA on for 2.4 GHz, off for 5 GHz;
/// 5. 5 GHz only, the BT share fields of both paths, the BT segment, the
///    dynamic DC estimation and the GNT_BT weighting cleared;
/// 6. the channel index ([`Chan::chan_idx`]);
/// 7. `5m_mask` off (20 MHz);
/// 8. `__rtw8852bx_bb_reset_all` ([`bb::bb_reset`]).
///
/// A channel [`Chan::new20`] would not build is refused before any I/O.
pub fn set_channel_bb<I: AxIo + ?Sized>(
    io: &mut I,
    chan: &Chan,
    inputs: &ChannelInputs<'_>,
    chip: &Chip8852b<'_>,
) -> Result<(), AxError> {
    check_chan(chan)?;
    let cck_en = chan.channel <= 14;
    if cck_en {
        let i = usize::from(chan.channel - 1);
        bb::field32(io, R_RXSCOBC, B_RXSCO_TH, SCO_BARKER_THRESHOLD[i])?;
        bb::field32(io, R_RXSCOCCK, B_RXSCO_TH, SCO_CCK_THRESHOLD[i])?;
    }
    ctrl_ch(io, chan, inputs, chip)?;
    ctrl_bw_20(io)?;
    bb::field32(io, R_UPD_CLK_ADC, B_ENABLE_CCK, u32::from(cck_en))?;
    bb::field32(io, R_RXCCA, B_RXCCA_DIS, u32::from(!cck_en))?;
    if chan.band == HwBand::G5 {
        bb::field32(io, BT_SHARE_V1[0], B_BT_SHARE_V1, 0)?;
        bb::field32(io, BT_SHARE_V1[0], B_BTG_PATH_V1, 0)?;
        bb::field32(io, BT_SHARE_V1[1], B_BT_SHARE_V1, 0)?;
        bb::field32(io, BT_SHARE_V1[1], B_BTG_PATH_V1, 0)?;
        bb::field32(io, R_CHBW_MOD_V1, B_BT_SHARE, 0)?;
        bb::field32(io, R_FC0_BW_V1, B_ANT_RX_BT_SEG0, 0)?;
        bb::field32(io, R_BT_DYN_DC_EST_EN_V1, B_BT_DYN_DC_EST_EN_MSK, 0)?;
        bb::field32(io, R_GNT_BT_WGT_EN, B_GNT_BT_WGT_EN, 0)?;
    }
    bb::field32(io, R_MAC_PIN_SEL, B_CH_IDX_SEG0, u32::from(chan.chan_idx()))?;
    for reg in PATH_5MDET_V1 {
        bb::field32(io, reg, B_5MDET_EN, 0)?;
    }
    bb::field32(io, R_ASSIGN_SBD_OPT_V1, B_ASSIGN_SBD_OPT_EN_V1, 0)?;
    // rtw8852bx_bb_set_pop: only in monitor mode, which Stela never is.
    bb::bb_reset(io)
}

/// `_set_s0_arfc18(val)` (rtw8852b_rfk.c:3998-4016): path A's RF 0xB1 kept,
/// its LDO select [8:6] = 1, `val` written to RF 0x18 over SWSI, the LCK
/// busy bit (RF 0xB7 b8) polled to clear every 1 us for up to 1 ms, then RF
/// 0xB1 restored. Returns whether the poll timed out, which Linux only logs.
fn set_s0_arfc18<I: AxIo + ?Sized>(io: &mut I, val: u32) -> Result<bool, AxError> {
    let bak = read_rf(io, RfPath::A, RR_LDO, RFREG_MASK)?;
    write_rf(io, RfPath::A, RR_LDO, RR_LDO_SEL, 0x1)?;
    write_rf(io, RfPath::A, RR_CFGCH, RFREG_MASK, val)?;
    let busy = poll_sample_atomic(
        io,
        1,
        1000,
        false,
        |io| read_rf(io, RfPath::A, RR_LPF, RR_LPF_BUSY),
        |v| v == 0,
    )?;
    write_rf(io, RfPath::A, RR_LDO, RFREG_MASK, bak)?;
    Ok(matches!(busy, Polled::Expired(_)))
}

/// Whether path A's synthesizer reports lock (RF 0xC5 b15).
fn locked<I: AxIo + ?Sized>(io: &mut I) -> Result<bool, AxError> {
    Ok(read_rf(io, RfPath::A, RR_SYNFB, RR_SYNFB_LK)? != 0)
}

/// Path A's RF 0x18 set again through [`set_s0_arfc18`] with the LCK
/// trigger select held, as `_lck_check` does twice; the poll's timeout is
/// ignored there, as Linux ignores it.
fn retrigger<I: AxIo + ?Sized>(io: &mut I) -> Result<(), AxError> {
    write_rf(io, RfPath::A, RR_LCK_TRG, RR_LCK_TRGSEL, 0x1)?;
    let tmp = read_rf(io, RfPath::A, RR_CFGCH, RFREG_MASK)?;
    set_s0_arfc18(io, tmp)?;
    write_rf(io, RfPath::A, RR_LCK_TRG, RR_LCK_TRGSEL, 0x0)
}

/// `_lck_check` (rtw8852b_rfk.c:4018-4064): while path A's synthesizer is
/// not locked, three escalating fixes, each only if the lock is still
/// missing: the MMD reset, then (after 10 us) RF 0x18 set again, then the
/// synthesizer power cycled with RF 0xA0 and 0xAF rewritten from themselves
/// and RF 0x18 set again, followed by the debug print's reads of RF 0xB2
/// and 0xC5.
fn lck_check<I: AxIo + ?Sized>(io: &mut I) -> Result<(), AxError> {
    if !locked(io)? {
        write_rf(io, RfPath::A, RR_MMD, RR_MMD_RST_EN, 0x1)?;
        write_rf(io, RfPath::A, RR_MMD, RR_MMD_RST_SYN, 0x0)?;
        write_rf(io, RfPath::A, RR_MMD, RR_MMD_RST_SYN, 0x1)?;
        write_rf(io, RfPath::A, RR_MMD, RR_MMD_RST_EN, 0x0)?;
    }
    io.delay_us(10);
    if !locked(io)? {
        retrigger(io)?;
    }
    if !locked(io)? {
        let tmp = read_rf(io, RfPath::A, RR_POW, RFREG_MASK)?;
        write_rf(io, RfPath::A, RR_POW, RFREG_MASK, tmp)?;
        let tmp = read_rf(io, RfPath::A, RR_SX, RFREG_MASK)?;
        write_rf(io, RfPath::A, RR_SX, RFREG_MASK, tmp)?;
        write_rf(io, RfPath::A, RR_SYNLUT, RR_SYNLUT_MOD, 0x1)?;
        write_rf(io, RfPath::A, RR_POW, RR_POW_SYN, 0x0)?;
        write_rf(io, RfPath::A, RR_POW, RR_POW_SYN, 0x3)?;
        write_rf(io, RfPath::A, RR_SYNLUT, RR_SYNLUT_MOD, 0x0)?;
        retrigger(io)?;
        // The "[LCK]0xb2=%x, 0xc5=%x" debug print's reads.
        read_rf(io, RfPath::A, RR_VCO, RFREG_MASK)?;
        read_rf(io, RfPath::A, RR_SYNFB, RFREG_MASK)?;
    }
    Ok(())
}

/// `_ch_setting(path, ch, dav)` (rtw8852b_rfk.c:4075-4109): RF 0x18 (DAV)
/// or 0x10018 (DDV) read; the band, LCK and channel bits replaced (5 GHz
/// band bits above channel 14) with BW2 set; path A's DAV value goes through
/// `_set_ch` ([`set_s0_arfc18`], then [`lck_check`] unless it timed out),
/// any other is written whole; then the LCK state bin pulsed 0, 1 and the
/// register read back for the debug print. Returns whether path A's LCK
/// poll timed out.
fn ch_setting<I: AxIo + ?Sized>(
    io: &mut I,
    path: RfPath,
    ch: u8,
    addr: u32,
) -> Result<bool, AxError> {
    let mut rf18 = read_rf(io, path, addr, RFREG_MASK)?;
    rf18 &= !(RR_CFGCH_BAND1
        | RR_CFGCH_POW_LCK
        | RR_CFGCH_TRX_AH
        | RR_CFGCH_BCN
        | RR_CFGCH_BAND0
        | RR_CFGCH_CH);
    rf18 |= u32::from(ch) & RR_CFGCH_CH;
    if ch > 14 {
        rf18 |= CFGCH_BAND_5G;
    }
    rf18 &= !RR_CFGCH_LCK_BITS & RFREG_MASK;
    rf18 |= RR_CFGCH_BW2;
    let mut timed_out = false;
    if path == RfPath::A && addr == RR_CFGCH {
        timed_out = set_s0_arfc18(io, rf18)?;
        if !timed_out {
            lck_check(io)?;
        }
    } else {
        write_rf(io, path, addr, RFREG_MASK, rf18)?;
    }
    write_rf(io, path, RR_LCKST, RR_LCKST_BIN, 0)?;
    write_rf(io, path, RR_LCKST, RR_LCKST_BIN, 1)?;
    // The "[RFK]CH: %d for Path-%d" debug print's read.
    read_rf(io, path, addr, RFREG_MASK)?;
    Ok(timed_out)
}

/// `_bw_setting(path, 20 MHz, dav)` (rtw8852b_rfk.c:3947-3987): RF 0x18 or
/// 0x10018 read, BW 20M and BW2 set with the LCK bits cleared, written
/// whole, then read back for the debug print. (Linux returns early on an
/// `INV_RF_DATA` read, which [`read_rf`] reports as an error instead.)
fn bw_setting<I: AxIo + ?Sized>(io: &mut I, path: RfPath, addr: u32) -> Result<(), AxError> {
    let mut rf18 = read_rf(io, path, addr, RFREG_MASK)?;
    rf18 = (rf18 & !RR_CFGCH_BW) | CFGCH_BW_20M;
    rf18 &= !RR_CFGCH_LCK_BITS & RFREG_MASK;
    rf18 |= RR_CFGCH_BW2;
    write_rf(io, path, addr, RFREG_MASK, rf18)?;
    // The "[RFK] set %x at path%d" debug print's read.
    read_rf(io, path, addr, RFREG_MASK)?;
    Ok(())
}

/// `rtw8852b_set_channel_rf(chan, PHY0)` (rtw8852b_rfk.c:4164-4170) at
/// 20 MHz:
/// 1. `_ctrl_ch`: `_ch_setting` on path A DAV, B DAV, A DDV, B DDV;
/// 2. `_ctrl_bw`: `_bw_setting` in the same order;
/// 3. `_rxbb_bw`: for path A then B, the RX baseband LUT (0xEE, 0x33 =
///    0x12, 0x3F = 0x1B), with the debug print's read of 0x3F before the
///    LUT write enable is cleared. The RTL8852B sets no TIA bandwidth.
///
/// Returns whether path A's LCK poll timed out, which Linux only logs.
pub fn set_channel_rf<I: AxIo + ?Sized>(io: &mut I, chan: &Chan) -> Result<bool, AxError> {
    check_chan(chan)?;
    let mut timed_out = false;
    for addr in [RR_CFGCH, RR_CFGCH_V1] {
        for path in KPATH {
            timed_out |= ch_setting(io, path, chan.channel, addr)?;
        }
    }
    for addr in [RR_CFGCH, RR_CFGCH_V1] {
        for path in KPATH {
            bw_setting(io, path, addr)?;
        }
    }
    for path in KPATH {
        write_rf(io, path, RR_LUTWE2, RR_LUTWE2_RTXBW, 0x1)?;
        write_rf(io, path, RR_LUTWA, RR_LUTWA_M2, 0x12)?;
        write_rf(io, path, RR_LUTWD0, RR_LUTWD0_LB, 0x1B)?;
        // The "[RFK] set S%d RXBB BW 0x3F" debug print's read.
        read_rf(io, path, RR_LUTWD0, RR_LUTWD0_LB)?;
        write_rf(io, path, RR_LUTWE2, RR_LUTWE2_RTXBW, 0x0)?;
    }
    Ok(timed_out)
}

fn at(step: &'static str) -> impl Fn(AxError) -> ChannelError {
    move |error| ChannelError { step, error }
}

/// `__rtw89_set_channel` (core.c:568-598) on MAC 0 and PHY 0 for an RTL8852BE
/// and a 20 MHz 2.4 or 5 GHz [`Chan`]: [`help_enter`], [`set_channel_mac`],
/// [`set_channel_bb`], [`set_channel_rf`] (its LCK timeout ignored, as
/// Linux ignores it), then `rtw8852bx_set_txpwr`
/// ([`txpwr::set_txpwr_8852b`]) with the TX scheduler still stopped and the
/// BB still held in reset, then [`help_exit`] with the TX enable
/// [`help_enter`] read. The mailbox counters in `chip` go on across both
/// messages.
///
/// A channel [`Chan::new20`] would not build is refused before any I/O. Any
/// failure stops the switch where it happened; the caller powers the chip
/// off. The error's step is `"set channel"`, or `"tx power"` for the TX
/// power part, as on the RTL8852C.
pub fn set_channel<I: AxIo + ?Sized>(
    io: &mut I,
    chan: &Chan,
    inputs: &ChannelInputs<'_>,
    power: TxPower<'_>,
    chip: &mut Chip8852b<'_>,
) -> Result<(), ChannelError> {
    let switching = at("set channel");
    check_chan(chan).map_err(&switching)?;
    let tx_en = help_enter(io, chip.h2creg).map_err(&switching)?;
    set_channel_mac(io, chan).map_err(&switching)?;
    set_channel_bb(io, chan, inputs, chip).map_err(&switching)?;
    set_channel_rf(io, chan).map_err(&switching)?;
    txpwr::set_txpwr_8852b(io, power.tables, power.regds, chan).map_err(at("tx power"))?;
    help_exit(io, chip.h2creg, chan, tx_en).map_err(switching)
}

#[cfg(test)]
mod tests;
