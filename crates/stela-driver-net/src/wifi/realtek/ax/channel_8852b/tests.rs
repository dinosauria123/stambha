// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2019-2020  Realtek Corporation
// Copyright(c) 2024  Realtek Corporation
use super::*;
use crate::wifi::realtek::ax::channel::{self, ChannelChip};
use crate::wifi::realtek::ax::efuse::RxGain;
use crate::wifi::realtek::ax::regd::{Regd, Regds};
use crate::wifi::realtek::ax::tests::model::{Expect, Op, RegisterModel};
use crate::wifi::realtek::ax::txpwr_tables::TxPowerTables;
use alloc::{boxed::Box, vec, vec::Vec};

/// RF 0x18 as the bring-up leaves it (2G ch 1, 20 MHz bits clear).
const RF18_RESET: u32 = 0x01001;
/// MMIO of RF 0x18 in the direct window (0xE060, 0xF060 plus `CR_BASE`).
const DIRECT_18: [u32; 2] = [0x1E060, 0x1F060];
/// Path A's RF 0xB1 (LDO) before `_set_s0_arfc18` keeps it.
const LDO: u32 = 0x12345;
/// `R_AX_CTN_TXEN` before the switch.
const TXEN: u16 = 0x1234;
/// The firmware's TX_PAUSE_RPT reply in C2HREG_DATA0.
const PAUSE_RPT: u32 = 0x0104;

fn g2(ch: u8) -> Chan {
    Chan::new20(HwBand::G2, ch).unwrap()
}

fn g5(ch: u8) -> Chan {
    Chan::new20(HwBand::G5, ch).unwrap()
}

/// CMAC on, `R_AX_CTN_TXEN` at [`TXEN`], PPDU status as the core start
/// leaves it, RF 0x18 at [`RF18_RESET`] everywhere, path A's synthesizer
/// locked, and a firmware that answers every mailbox message at once.
fn model() -> RegisterModel {
    let mut m = RegisterModel::new();
    m.emulate_rf();
    m.set32(0xC000, 0x4000_0000);
    m.set32(0xC348, u32::from(TXEN));
    m.set32(0xCE40, 0x2B);
    for p in 0..2 {
        m.set_rf(p, 0x18, RF18_RESET);
        m.set32(DIRECT_18[usize::from(p)], RF18_RESET);
    }
    m.set_rf(0, 0xB1, LDO);
    m.set_rf(0, 0xC5, 0x8000);
    m.on_read(
        0x8164,
        Box::new(|m: &mut RegisterModel| {
            if m.get32(0x8160) & 0xFF != 0 {
                m.set32(0x8160, 0);
                m.set32(0x8150, PAUSE_RPT);
                1
            } else {
                m.get32(0x8164)
            }
        }),
    );
    m
}

/// One SCH_TX_EN mailbox exchange, the `n`th since the download, with
/// `tx_en`, from UDM1's counter byte `udm1`: the CMAC check, the mailbox
/// check, the four words, the H2C counter, the trigger, the reply wait, the
/// reply, the clear and the C2H counter (as `h2creg`'s tests pin it).
fn exchange(n: u8, tx_en: u16, udm1: u8) -> Vec<Op> {
    let after_h2c = (udm1 & !0x0F) | (n & 0x0F);
    let after_c2h = (after_h2c & !0xF0) | ((n << 4) & 0xF0);
    vec![
        Op::R32(0xC000),
        Op::R8(0x8160),
        Op::W32(0x8140, (u32::from(tx_en) << 16) | 0x0205),
        Op::W32(0x8144, 0xFFFF),
        Op::W32(0x8148, 0),
        Op::W32(0x814C, 0),
        Op::R8(0x01F5),
        Op::W8(0x01F5, after_h2c),
        Op::W8(0x8160, 1),
        Op::R8(0x8164),
        Op::R32(0x8150),
        Op::R32(0x8154),
        Op::R32(0x8158),
        Op::R32(0x815C),
        Op::W8(0x8164, 0),
        Op::R8(0x01F5),
        Op::W8(0x01F5, after_c2h),
    ]
}

/// `rtw8852b_set_channel_help(true)` (rtw8852b.c:675-688) on [`model`]'s
/// registers, the `n`th mailbox exchange.
fn enter_ops(e: &mut Expect, n: u8, udm1: u8) {
    e.ops.push(Op::R16(0xC348));
    e.ops.extend(exchange(n, 0, udm1));
    // rtw89_mac_cfg_ppdu_status(false): the CMAC check, RPT_EN cleared.
    e.read(0xC000);
    e.field(0xCE40, 0x1, 0);
    // rtw8852b_tssi_cont_en(false): manual-on then tracking, A then B.
    e.bb(0x58DC, 1 << 30, 1);
    e.bb(0x5818, 1 << 30, 1);
    e.bb(0x78DC, 1 << 30, 1);
    e.bb(0x7818, 1 << 30, 1);
    // rtw8852b_adc_en(false), fsleep(40).
    e.bb(0x20FC, 0xFF00_0000, 0xF);
    e.delay(40);
    // rtw8852b_bb_reset_en(false).
    e.bb(0x2344, 1 << 31, 1);
    e.bb(0x0C3C, 1 << 9, 1);
    e.bb(0x1200, 0x7000_0000, 7);
    e.bb(0x3200, 0x7000_0000, 7);
    e.delay(1);
    e.bb(0x0704, 1 << 1, 0);
}

/// `rtw8852b_set_channel_help(false)` (:689-695), the `n`th exchange.
fn exit_ops(e: &mut Expect, chan: &Chan, n: u8, udm1: u8) {
    // rtw89_mac_cfg_ppdu_status(true).
    e.read(0xC000);
    e.write(0xCE40, 0x2B);
    e.field(0x9C18, 0x3, 1);
    e.bb(0x20FC, 0xFF00_0000, 0);
    e.bb(0x58DC, 1 << 30, 0);
    e.bb(0x5818, 1 << 30, 0);
    e.bb(0x78DC, 1 << 30, 0);
    e.bb(0x7818, 1 << 30, 0);
    e.bb(0x1200, 0x7000_0000, 0);
    e.bb(0x3200, 0x7000_0000, 0);
    e.bb(0x0704, 1 << 1, 1);
    if chan.band == HwBand::G2 {
        e.bb(0x2344, 1 << 31, 0);
    }
    e.bb(0x0C3C, 1 << 9, 0);
    e.ops.extend(exchange(n, TXEN, udm1));
}

#[test]
fn help_enter_then_exit_match_linux_sequence() {
    for chan in [g2(1), g5(36)] {
        let mut m = model();
        let mut regs = H2cReg::after_download();
        assert_eq!(help_enter(&mut m, &mut regs), Ok(TXEN));
        assert_eq!(regs.counters(), (1, 1));
        assert_eq!(help_exit(&mut m, &mut regs, &chan, TXEN), Ok(()));
        assert_eq!(regs.counters(), (2, 2));
        let mut e = Expect::new();
        e.preset(0xCE40, 0x2B);
        enter_ops(&mut e, 1, 0);
        exit_ops(&mut e, &chan, 2, 0x11);
        assert_eq!(m.trace, e.ops, "{chan:?}");
    }
}

#[test]
fn help_counters_go_on_from_the_calibrations() {
    // The RX DCK left both counters at 3: the next message is the 4th.
    let mut m = model();
    m.set32(0x01F4, 0x3300);
    let mut regs = H2cReg::after_download();
    // Three exchanges, as a stand-in for the calibration's own.
    for _ in 0..3 {
        h2creg::resume_sch_tx(&mut m, &mut regs, 0).unwrap();
    }
    m.trace.clear();
    help_enter(&mut m, &mut regs).unwrap();
    assert_eq!(regs.counters(), (4, 4));
    assert!(m.trace.contains(&Op::W8(0x01F5, 0x34)));
    assert!(m.trace.contains(&Op::W8(0x01F5, 0x44)));
}

#[test]
fn help_enter_fails_on_another_reply_before_the_ppdu_status() {
    let mut m = model();
    m.on_read(
        0x8164,
        Box::new(|m: &mut RegisterModel| {
            m.set32(0x8150, 0x0101);
            1
        }),
    );
    let mut regs = H2cReg::after_download();
    assert!(help_enter(&mut m, &mut regs).is_err());
    assert!(!m.trace.iter().any(|op| matches!(op, Op::W32(0xCE40, _))));
}

#[test]
fn set_channel_mac_by_band() {
    let mut m = RegisterModel::new();
    m.set32(0xC010, 0xFF);
    m.set32(0xC628, 0x03);
    set_channel_mac(&mut m, &g2(1)).unwrap();
    assert_eq!(
        m.trace,
        [
            Op::R8(0xC010),
            Op::W8(0xC010, 0xFC),
            Op::W32(0xC088, 0),
            Op::R8(0xC628),
            Op::W8(0xC628, 0x13),
            Op::R8(0xC628),
            Op::W8(0xC628, 0x10),
        ]
    );
    let mut m = RegisterModel::new();
    m.set32(0xC628, 0x10);
    set_channel_mac(&mut m, &g5(36)).unwrap();
    assert_eq!(
        m.trace,
        [
            Op::R8(0xC010),
            Op::W8(0xC010, 0),
            Op::W32(0xC088, 0),
            Op::R8(0xC628),
            Op::W8(0xC628, 0),
            Op::R8(0xC628),
            Op::W8(0xC628, 0x03),
        ]
    );
}

#[test]
fn sco_mapping_matches_linux() {
    let got: Vec<u8> = [
        1, 2, 6, 7, 10, 11, 14, 36, 38, 40, 58, 60, 64, 100, 102, 104, 126,
    ]
    .into_iter()
    .chain([128, 149, 151, 153, 165, 177, 15])
    .map(sco_mapping)
    .collect();
    assert_eq!(
        got,
        [
            109, 108, 108, 107, 107, 106, 106, 51, 51, 50, 50, 49, 49, 48, 48, 47, 47, 46, 46, 46,
            45, 45, 45, 0
        ]
    );
}

fn rx_gain(valid: bool) -> RxGain {
    RxGain {
        valid,
        offset: [[0; 13]; 2],
    }
}

fn inputs<'a>(gain: &'a BbGain, rx: &'a RxGain, offset_base: i8) -> ChannelInputs<'a> {
    ChannelInputs {
        gain,
        rx_gain: rx,
        offset_base,
        cut: 1,
    }
}

/// `bb_gain_lna` and `bb_gain_tia` (rtw8852b_common.c:553-575), i = 0..8:
/// the 2G and 5G register per path and the mask.
const GAIN_REGS: [([u32; 2], [u32; 2], u32); 9] = [
    ([0x4678, 0x475C], [0x45DC, 0x4740], 0x00FF_0000),
    ([0x4678, 0x475C], [0x45DC, 0x4740], 0xFF00_0000),
    ([0x467C, 0x4760], [0x4660, 0x4744], 0x0000_00FF),
    ([0x467C, 0x4760], [0x4660, 0x4744], 0x0000_FF00),
    ([0x467C, 0x4760], [0x4660, 0x4744], 0x00FF_0000),
    ([0x467C, 0x4760], [0x4660, 0x4744], 0xFF00_0000),
    ([0x4680, 0x4764], [0x4664, 0x4748], 0x0000_00FF),
    ([0x4680, 0x4764], [0x4664, 0x4748], 0x00FF_0000),
    ([0x4680, 0x4764], [0x4664, 0x4748], 0xFF00_0000),
];

/// `rtw8852bx_set_gain_error` for both paths: the seven LNA gains then the
/// two TIA gains of each.
fn gain_error(e: &mut Expect, g: &BbGain, band: usize, is_2g: bool) {
    for p in 0..2 {
        for (i, &(reg_g, reg_a, mask)) in GAIN_REGS.iter().enumerate() {
            let v = if i < 7 {
                g.lna_gain[band][p][i]
            } else {
                g.tia_gain[band][p][i - 7]
            };
            let reg = if is_2g { reg_g[p] } else { reg_a[p] };
            e.bb(reg, mask, i32::from(v) as u32);
        }
    }
}

/// `rtw8852bx_ctrl_bw` at 20 MHz with an RX path of both antennas, then
/// `ctrl_cck_en`.
fn bw_and_cck(e: &mut Expect, cck: bool) {
    e.bb_read(0x49C4);
    e.bb(0x49C0, 0xC000_0000, 0);
    e.bb(0x49C4, 0x3000, 0);
    e.bb(0x49C4, 0x0F00, 0);
    e.bb(0x12AC, 0x00FF_F000, 0x333);
    e.bb(0x32AC, 0x00FF_F000, 0x333);
    e.bb(0xC0EC, 0x6000, 0);
    e.bb(0xC0E4, 0x30, 2);
    e.bb(0xC1EC, 0x6000, 0);
    e.bb(0xC1E4, 0x30, 2);
    e.bb(0x0700, 1 << 5, u32::from(cck));
    e.bb(0x2344, 1 << 31, u32::from(!cck));
}

/// The channel index, `5m_mask` off and `__rtw8852bx_bb_reset_all`.
fn bb_tail(e: &mut Expect, chan_idx: u32) {
    e.bb(0x0734, 0x00FF_0000, chan_idx);
    e.bb(0x46F8, 1 << 12, 0);
    e.bb(0x47B8, 1 << 12, 0);
    e.bb(0x4440, 1 << 31, 0);
    e.bb(0x1200, 0x7000_0000, 7);
    e.bb(0x3200, 0x7000_0000, 7);
    e.delay(1);
    e.bb(0x0704, 1 << 1, 1);
    e.bb(0x0704, 1 << 1, 0);
    e.bb(0x1200, 0x7000_0000, 0);
    e.bb(0x3200, 0x7000_0000, 0);
    e.bb(0x0704, 1 << 1, 1);
}

const TXFIR_OTHER_WANT: [u32; 8] = [
    0x3D23FF, 0x29B354, 0x0FC1C8, 0xFDB053, 0xF86F9A, 0xFAEF92, 0xFE5FCC, 0xFFDFF5,
];

#[test]
fn set_channel_bb_2g_ch1_matches_linux_sequence() {
    let mut g = BbGain::default();
    g.lna_gain[0][0] = [1, -2, 3, -4, 5, -6, 7];
    g.lna_gain[0][1] = [-7; 7];
    g.tia_gain[0][0] = [9, -9];
    g.tia_gain[0][1] = [0x7F, -0x80];
    g.rpl_ofst_20[0] = [4, -6];
    g.rpl_ofst_40[0][0][0] = 2;
    g.rpl_ofst_40[0][1][0] = 2;
    g.rpl_ofst_40[0][0][2] = 1;
    g.rpl_ofst_40[0][1][2] = -1;
    g.rpl_ofst_80[0][0][0] = 10;
    g.rpl_ofst_80[0][1][0] = 10;
    g.rpl_ofst_80[0][0][9] = -3;
    g.rpl_ofst_80[0][1][9] = -3;
    let mut rx = rx_gain(true);
    rx.offset[0][1] = -2;
    rx.offset[1][1] = 3;
    rx.offset[0][0] = 1;
    let mut comp = [[0i8; 5]; 2];
    comp[0][0] = 2;
    comp[1][0] = -1;
    let mut h = H2cReg::after_download();
    let chip = Chip8852b {
        gain_comp: Some(comp),
        rssi_base: 4,
        h2creg: &mut h,
    };
    let mut m = RegisterModel::new();
    set_channel_bb(&mut m, &g2(1), &inputs(&g, &rx, -12), &chip).unwrap();

    let mut e = Expect::new();
    e.bb(0x23B0, 0x7_FFFF, 0x1CFEA);
    e.bb(0x23B4, 0x7_FFFF, 0x27DE3);
    // rtw8852bx_ctrl_ch.
    e.bb(0x4738, 1 << 17, 1);
    e.bb(0x4AA4, 1 << 17, 1);
    e.bb(0x49C0, 0x7F, 109);
    for (i, v) in TXFIR_OTHER_WANT.into_iter().enumerate() {
        e.bb(0x2300 + 4 * i as u32, 0xFF_FFFF, v);
    }
    gain_error(&mut e, &g, 0, true);
    // rtw8852bx_set_gain_offset: comp << 2 into AGC_RSVD; then the RSSI
    // offsets -((-o << 2) + (-12 >> 2)): A (o = -2) -5, B (o = 3) 15; the
    // RPL biases (2 << 4) - 12 = 20 and (2 << 4) + 4 = 36; the CCK
    // (-1 << 3) + (-12 >> 1) = -14.
    e.bb(0x4ACC, 0xFF, 8);
    e.bb(0x4AD8, 0xFF, 0xFC);
    e.bb(0x4694, 0x00FF_0000, 0xFB);
    e.bb(0x4778, 0x00FF_0000, 0x0F);
    e.bb(0x49B0, 0xFF, 20);
    e.bb(0x4A00, 0xFF, 36);
    e.bb(0x23AC, 0x7F, 0x72);
    // rtw8852bx_set_rxsc_rpl_comp: the means (4 - 6) >> 1 = -1, 2, 0;
    // 0, 10, 0, 0; 0, 0, 0, -3.
    e.bb(0x49B0, 0xFFFF_FF00, 0x02FF);
    e.bb(0x4A00, 0xFFFF_FF00, 0x02FF);
    e.write(0x149B4, 0x0A00);
    e.write(0x14A04, 0x0A00);
    e.write(0x149B8, 0xFD00_0000);
    e.write(0x14A08, 0xFD00_0000);
    bw_and_cck(&mut e, true);
    bb_tail(&mut e, 1);
    assert_eq!(m.trace, e.ops);
    assert_eq!(m.get32(0x149B0), 0x0002_FF14);
    assert_eq!(m.get32(0x14A00), 0x0002_FF24);
}

#[test]
fn set_channel_bb_5g_ch36_matches_linux_sequence() {
    let mut g = BbGain::default();
    g.lna_gain[1][0] = [3; 7];
    g.tia_gain[1][1] = [-1, 1];
    let mut rx = rx_gain(true);
    rx.offset[0][2] = 1;
    let mut comp = [[0i8; 5]; 2];
    comp[0][1] = 1;
    let mut h = H2cReg::after_download();
    let chip = Chip8852b {
        gain_comp: Some(comp),
        rssi_base: 0,
        h2creg: &mut h,
    };
    let mut m = RegisterModel::new();
    set_channel_bb(&mut m, &g5(36), &inputs(&g, &rx, 0), &chip).unwrap();

    let mut e = Expect::new();
    e.bb(0x4738, 1 << 17, 0);
    e.bb(0x4AA4, 1 << 17, 0);
    e.bb(0x49C0, 0x7F, 51);
    for (i, v) in TXFIR_OTHER_WANT.into_iter().enumerate() {
        e.bb(0x2300 + 4 * i as u32, 0xFF_FFFF, v);
    }
    gain_error(&mut e, &g, 1, false);
    // Subband 5G_BAND_1's comp, its OFDM offset (index 2), no CCK.
    e.bb(0x4ACC, 0xFF, 4);
    e.bb(0x4AD8, 0xFF, 0);
    e.bb(0x4694, 0x00FF_0000, 4);
    e.bb(0x4778, 0x00FF_0000, 0);
    e.bb(0x49B0, 0xFF, 0xF0);
    e.bb(0x4A00, 0xFF, 0xF0);
    e.bb(0x49B0, 0xFFFF_FF00, 0);
    e.bb(0x4A00, 0xFFFF_FF00, 0);
    e.write(0x149B4, 0);
    e.write(0x14A04, 0);
    e.write(0x149B8, 0);
    e.write(0x14A08, 0);
    bw_and_cck(&mut e, false);
    // The RTL8852B's 5 GHz BT share clear.
    e.bb(0x4738, 1 << 19, 0);
    e.bb(0x4738, 1 << 22, 0);
    e.bb(0x4AA4, 1 << 19, 0);
    e.bb(0x4AA4, 1 << 22, 0);
    e.bb(0x49C4, 1 << 14, 0);
    e.bb(0x49C0, 0x03C0_0000, 0);
    e.bb(0x4420, 1 << 31, 0);
    e.bb(0x0C6C, 1 << 21, 0);
    bb_tail(&mut e, 0x20);
    assert_eq!(m.trace, e.ops);
}

#[test]
fn set_channel_bb_ch14_uses_its_cck_filter_and_thresholds() {
    let g = BbGain::default();
    let rx = rx_gain(false);
    let mut h = H2cReg::after_download();
    let chip = Chip8852b {
        gain_comp: None,
        rssi_base: 0,
        h2creg: &mut h,
    };
    let mut m = RegisterModel::new();
    set_channel_bb(&mut m, &g2(14), &inputs(&g, &rx, 0), &chip).unwrap();
    assert_eq!(m.get32(0x123B0), 0x1DDC4);
    assert_eq!(m.get32(0x123B4), 0x290ED);
    let want = [
        0x3B13FF, 0x1C42DE, 0xFDB0AD, 0xF60F6E, 0xFD8F92, 0x2D011, 0x1C02C, 0xFFF00A,
    ];
    for (i, v) in want.into_iter().enumerate() {
        assert_eq!(m.get32(0x12300 + 4 * i as u32), v);
    }
    // No gain offset without valid efuse offsets or compensation.
    assert!(!m.trace.iter().any(|op| matches!(op, Op::W32(0x14ACC, _))));
}

#[test]
fn ctrl_bw_restores_the_other_paths_rf_mode_for_one_rx_path() {
    for (rx_path, reg) in [(1u32, 0x132AC), (2, 0x112AC)] {
        let mut m = RegisterModel::new();
        m.set32(0x149C4, rx_path);
        ctrl_bw_20(&mut m).unwrap();
        assert_eq!(m.trace.last(), Some(&Op::W32(reg, 0x0011_1000)));
    }
}

#[test]
fn set_channel_bb_refuses_an_unbuilt_channel_before_any_io() {
    let g = BbGain::default();
    let rx = rx_gain(false);
    let mut h = H2cReg::after_download();
    let chip = Chip8852b {
        gain_comp: None,
        rssi_base: 0,
        h2creg: &mut h,
    };
    let mut m = RegisterModel::new();
    let bad = Chan {
        channel: 15,
        ..g2(1)
    };
    assert!(set_channel_bb(&mut m, &bad, &inputs(&g, &rx, 0), &chip).is_err());
    assert!(m.trace.is_empty());
}

/// A direct-window `rtw89_write_rf(RFREG_MASK)`: the read-modify-write and
/// its 1 us settle.
fn direct_write(e: &mut Expect, reg: u32, v: u32) {
    e.field(reg, 0xF_FFFF, v);
    e.delay(1);
}

/// `rtw8852b_set_channel_rf` from [`model`] with the synthesizer locked:
/// RF 0x18 becomes `ch_val` then `bw_val`.
fn rf_want(ch_val: u32, bw_val: u32) -> Vec<Op> {
    let mut e = Expect::new();
    for p in 0..2u8 {
        e.preset(DIRECT_18[usize::from(p)], RF18_RESET);
    }
    // _ctrl_ch: path A over SWSI, through _set_ch.
    e.rf_read(0, 0x18);
    e.rf_read(0, 0xB1);
    e.rf_write(0, 0xB1, 0x1C0, 1);
    e.rf_write(0, 0x18, RFREG_MASK, ch_val);
    e.rf_read(0, 0xB7);
    e.rf_write(0, 0xB1, RFREG_MASK, LDO);
    // _lck_check, locked at every check.
    e.rf_read(0, 0xC5);
    e.delay(10);
    e.rf_read(0, 0xC5);
    e.rf_read(0, 0xC5);
    e.rf_write(0, 0xCF, 1, 0);
    e.rf_write(0, 0xCF, 1, 1);
    e.rf_read(0, 0x18);
    // Path B over SWSI.
    e.rf_read(1, 0x18);
    e.rf_write(1, 0x18, RFREG_MASK, ch_val);
    e.rf_write(1, 0xCF, 1, 0);
    e.rf_write(1, 0xCF, 1, 1);
    e.rf_read(1, 0x18);
    // Both paths through the direct window.
    for p in 0..2u8 {
        let reg = DIRECT_18[usize::from(p)];
        e.read(reg);
        direct_write(&mut e, reg, ch_val);
        e.rf_write(p, 0xCF, 1, 0);
        e.rf_write(p, 0xCF, 1, 1);
        e.read(reg);
    }
    // _ctrl_bw: SWSI A, B; direct A, B.
    for p in 0..2u8 {
        e.rf_read(p, 0x18);
        e.rf_write(p, 0x18, RFREG_MASK, bw_val);
        e.rf_read(p, 0x18);
    }
    for p in 0..2u8 {
        let reg = DIRECT_18[usize::from(p)];
        e.read(reg);
        direct_write(&mut e, reg, bw_val);
        e.read(reg);
    }
    // _rxbb_bw: the LUT, its debug read, the LUT write enable off.
    for p in 0..2u8 {
        e.rf_write(p, 0xEE, 1 << 2, 1);
        e.rf_write(p, 0x33, 0x1F, 0x12);
        e.rf_write(p, 0x3F, 0x3F, 0x1B);
        e.rf_read(p, 0x3F);
        e.rf_write(p, 0xEE, 1 << 2, 0);
    }
    e.ops
}

#[test]
fn set_channel_rf_2g_ch1_matches_linux_sequence() {
    let mut m = model();
    assert_eq!(set_channel_rf(&mut m, &g2(1)), Ok(false));
    assert_eq!(m.mmio_rf_ops(), rf_want(0x01001, 0x01C01));
    for p in 0..2 {
        assert_eq!(m.get_rf(p, 0x18), 0x01C01);
        assert_eq!(m.get32(DIRECT_18[usize::from(p)]), 0x01C01);
    }
    assert_eq!(m.get_rf(0, 0xB1), LDO);
}

#[test]
fn set_channel_rf_5g_ch36_sets_band_bits_and_clears_the_lck_bits() {
    let mut m = model();
    // POW_LCK, TRX_AH and BCN set, BW2 clear: all three are cleared.
    for p in 0..2 {
        m.set_rf(p, 0x18, 0x0E001);
        m.set32(DIRECT_18[usize::from(p)], 0x0E001);
    }
    assert_eq!(set_channel_rf(&mut m, &g5(36)), Ok(false));
    for p in 0..2 {
        assert_eq!(m.get_rf(p, 0x18), 0x11D24);
        assert_eq!(m.get32(DIRECT_18[usize::from(p)]), 0x11D24);
    }
}

#[test]
fn an_unlocked_synthesizer_runs_every_lck_fix() {
    let mut m = model();
    m.set_rf(0, 0xC5, 0);
    m.set_rf(0, 0xA0, 0x0ABCD);
    m.set_rf(0, 0xAF, 0x05432);
    assert_eq!(set_channel_rf(&mut m, &g2(6)), Ok(false));
    let ops = m.rf_ops();
    let pos = |want: Op| ops.iter().position(|op| *op == want).unwrap();
    // The MMD reset, then RF 0x18 set again, then the power cycle.
    let mmd = pos(Op::RfW(0, 0xD5, 1 << 8, 1 << 8));
    let trg = pos(Op::RfW(0, 0xD3, 1 << 8, 1 << 8));
    let pow = pos(Op::RfW(0, 0xA0, RFREG_MASK, 0x0ABCD));
    let sx = pos(Op::RfW(0, 0xAF, RFREG_MASK, 0x05432));
    let syn = pos(Op::RfW(0, 0xA0, 0xC, 0));
    assert!(mmd < trg && trg < pow && pow < sx && sx < syn);
    // _set_s0_arfc18 runs three times: _set_ch and both re-sets.
    let arfc = ops
        .iter()
        .filter(|op| matches!(op, Op::RfW(0, 0x18, RFREG_MASK, _)))
        .count();
    assert_eq!(arfc, 3 + 1);
    assert!(ops.contains(&Op::RfR(0, 0xB2)));
}

#[test]
fn a_busy_lck_skips_the_lock_check_and_reports_the_timeout() {
    let mut m = model();
    m.set_rf(0, 0xB7, 0x100);
    assert_eq!(set_channel_rf(&mut m, &g2(1)), Ok(true));
    assert!(!m.trace.contains(&Op::RfR(0, 0xC5)));
    // The LDO is restored anyway.
    assert_eq!(m.get_rf(0, 0xB1), LDO);
}

fn power(tables: &TxPowerTables) -> TxPower<'_> {
    TxPower {
        tables,
        regds: Regds {
            g2: Regd::Fcc,
            g5: Regd::Etsi,
        },
    }
}

#[test]
fn set_channel_matches_its_parts_in_order() {
    let mut g = BbGain::default();
    g.lna_gain[3][0] = [5; 7];
    let mut rx = rx_gain(true);
    rx.offset[0][4] = -2;
    let mut tables = TxPowerTables::default();
    tables.byr[1][0].ofdm[4] = 0x28;
    for chan in [g2(1), g5(153)] {
        let ins = inputs(&g, &rx, -12);
        let mut h = H2cReg::after_download();
        let mut whole = model();
        let mut chip = Chip8852b {
            gain_comp: None,
            rssi_base: 3,
            h2creg: &mut h,
        };
        set_channel(&mut whole, &chan, &ins, power(&tables), &mut chip).unwrap();
        assert_eq!(h.counters(), (2, 2));

        let mut h = H2cReg::after_download();
        let mut parts = model();
        let tx_en = help_enter(&mut parts, &mut h).unwrap();
        set_channel_mac(&mut parts, &chan).unwrap();
        let chip = Chip8852b {
            gain_comp: None,
            rssi_base: 3,
            h2creg: &mut H2cReg::after_download(),
        };
        set_channel_bb(&mut parts, &chan, &ins, &chip).unwrap();
        set_channel_rf(&mut parts, &chan).unwrap();
        txpwr::set_txpwr_8852b(&mut parts, &tables, power(&tables).regds, &chan).unwrap();
        help_exit(&mut parts, &mut h, &chan, tx_en).unwrap();
        assert_eq!(whole.trace, parts.trace, "{chan:?}");
    }
}

#[test]
fn a_tx_power_failure_is_named_and_leaves_the_help_undone() {
    let g = BbGain::default();
    let rx = rx_gain(false);
    let tables = TxPowerTables::default();
    let mut m = model();
    m.fail_reads_of(0xD204);
    let mut h = H2cReg::after_download();
    let mut chip = Chip8852b {
        gain_comp: None,
        rssi_base: 0,
        h2creg: &mut h,
    };
    let got = set_channel(
        &mut m,
        &g2(1),
        &inputs(&g, &rx, 0),
        power(&tables),
        &mut chip,
    );
    assert_eq!(got.map_err(|e| e.step), Err("tx power"));
    // The scheduler was paused, never resumed.
    assert_eq!(h.counters(), (1, 1));
}

#[test]
fn set_channel_refuses_an_unbuilt_channel_before_any_io() {
    let g = BbGain::default();
    let rx = rx_gain(false);
    let tables = TxPowerTables::default();
    let mut m = model();
    let mut h = H2cReg::after_download();
    let mut chip = Chip8852b {
        gain_comp: None,
        rssi_base: 0,
        h2creg: &mut h,
    };
    let bad = Chan {
        channel: 2,
        ..g5(36)
    };
    let got = set_channel(&mut m, &bad, &inputs(&g, &rx, 0), power(&tables), &mut chip);
    assert_eq!(got.map_err(|e| e.step), Err("set channel"));
    assert!(m.trace.is_empty());
}

#[test]
fn rtl8852c_switch_is_unchanged_through_the_variant() {
    let mut g = BbGain::default();
    g.lna_gain[0][1] = [-3; 7];
    let mut rx = rx_gain(true);
    rx.offset[1][1] = 2;
    let mut tables = TxPowerTables::default();
    tables.byr[0][0].cck[1] = 0x20;
    for chan in [g2(1), g2(14), g5(36), g5(153)] {
        let ins = inputs(&g, &rx, -8);
        let c_model = || {
            let mut m = RegisterModel::new();
            m.emulate_rf();
            m.set32(0xC000, 0x4000_0000);
            m.set32(0xC398, 0x3FFFF);
            m
        };
        let mut old = c_model();
        let got_old = channel::set_channel(&mut old, &chan, &ins, power(&tables));
        let mut new = c_model();
        let got_new = channel::set_channel_variant(
            &mut new,
            &chan,
            &ins,
            power(&tables),
            ChannelChip::Rtl8852C,
        );
        assert_eq!(got_old, got_new);
        assert_eq!(old.trace, new.trace, "{chan:?}");
    }
}

#[test]
fn the_variant_runs_the_rtl8852b_switch() {
    let g = BbGain::default();
    let rx = rx_gain(false);
    let tables = TxPowerTables::default();
    let ins = inputs(&g, &rx, 0);
    let mut h = H2cReg::after_download();
    let mut via = model();
    channel::set_channel_variant(
        &mut via,
        &g2(1),
        &ins,
        power(&tables),
        ChannelChip::Rtl8852B(Chip8852b {
            gain_comp: None,
            rssi_base: 0,
            h2creg: &mut h,
        }),
    )
    .unwrap();
    assert_eq!(h.counters(), (2, 2));
    let mut h2 = H2cReg::after_download();
    let mut direct = model();
    let mut chip = Chip8852b {
        gain_comp: None,
        rssi_base: 0,
        h2creg: &mut h2,
    };
    set_channel(&mut direct, &g2(1), &ins, power(&tables), &mut chip).unwrap();
    assert_eq!(via.trace, direct.trace);
}
