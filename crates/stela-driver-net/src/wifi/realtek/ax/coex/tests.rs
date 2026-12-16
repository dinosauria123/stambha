// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2019-2020  Realtek Corporation
// Copyright(c) 2019-2022  Realtek Corporation
use super::*;
use crate::wifi::realtek::ax::tests::model::{Op, RegisterModel};
use alloc::{vec, vec::Vec};

const F: u32 = 0xFFFFF;

/// A model answering SWSI, with the CMAC enabled and the scoreboard's
/// firmware byte as milestone 1 leaves it.
fn model() -> RegisterModel {
    let mut m = RegisterModel::new();
    m.emulate_rf();
    m.set32(0xC000, 0x4000_0000);
    m.set32(0x00AC, 0x8100_0000);
    m
}

/// One TRX mask LUT entry as four RF writes.
fn lut(path: u8, group: u32, val: u32) -> Vec<Op> {
    vec![
        Op::RfW(path, 0xEF, F, 0x20000),
        Op::RfW(path, 0x33, F, group),
        Op::RfW(path, 0x3F, F, val),
        Op::RfW(path, 0xEF, F, 0),
    ]
}

/// The writes up to the first TRX mask entry (B1-B10).
fn head() -> Vec<Op> {
    vec![
        Op::W32(0xDA00, 0x8001_0000),
        Op::W32(0xDA10, 1),
        Op::W16(0xC340, 0x20),
        Op::W16(0xC340, 0x20),
        Op::W32(0xDA00, 0x8001_0000),
        Op::W32(0xDA04, 5),
        Op::W32(0xDA24, 0x400),
        Op::W32(0xDA24, 0x0040_0400),
        Op::RfW(0, 0x02, F, 0),
        Op::RfW(1, 0x02, F, 0),
    ]
}

/// B23, B24, R1, R3, N1-N14 and the scoreboard write (W1).
fn tail() -> Vec<Op> {
    vec![
        Op::W32(0xDA44, 0xF0FF_FFFF),
        Op::W32(0xDA10, 3),
        Op::W32(0xDA48, 0x0005_7DDF),
        Op::W16(0xC67C, 0x0111),
        Op::W32(0x14C00, 0),
        Op::W32(0x14CC4, 0),
        Op::W32(0x14AD4, 0x60),
        Op::W32(0x14AE0, 0x60),
        Op::W32(0x14688, 0x1A00_0000),
        Op::W32(0x1476C, 0x1A00_0000),
        Op::W32(0x14694, 0x2A),
        Op::W32(0x14694, 0x2A2A),
        Op::W32(0x14778, 0x2A),
        Op::W32(0x14778, 0x2A2A),
        Op::W32(0x14AE4, 0x79_E99E),
        Op::W32(0x14AEC, 0x79_E99E),
        Op::W32(0x1469C, 0x9800_0000),
        Op::W32(0x149F0, 0x9800_0000),
        Op::W32(0x00AC, 0x8100_4003),
        Op::Delay(1000),
    ]
}

#[test]
fn coex_init_shared_matches_linux_sequence() {
    let mut m = model();
    init(&mut m, 1).unwrap();
    let mut want = head();
    want.extend(lut(0, 0, 0x5FF));
    want.extend(lut(1, 0, 0x5FF));
    want.extend(lut(0, 2, 0x5FF));
    want.extend(tail());
    assert_eq!(m.rf_ops(), want);
}

#[test]
fn rfe_zero_and_odd_are_shared_even_is_dedicated() {
    for (rfe, shared) in [(0, true), (1, true), (2, false), (3, true), (4, false)] {
        let mut m = model();
        init(&mut m, rfe).unwrap();
        let luts = m
            .rf_ops()
            .iter()
            .filter(|op| matches!(op, Op::RfW(_, 0x33, _, _)))
            .count();
        assert_eq!(luts, if shared { 3 } else { 2 }, "rfe {rfe}");
    }
}

#[test]
fn coex_init_dedicated_writes_two_5df_masks() {
    let mut m = model();
    init(&mut m, 2).unwrap();
    let mut want = head();
    want.extend(lut(0, 0, 0x5DF));
    want.extend(lut(1, 0, 0x5DF));
    want.extend(tail());
    assert_eq!(m.rf_ops(), want);
}

#[test]
fn coex_init_refuses_cmac_off() {
    let mut m = model();
    m.set32(0xC000, 0);
    assert_eq!(
        init(&mut m, 1),
        Err(AxError::Mac("CMAC function is not enabled"))
    );
    assert!(m.trace.iter().any(|op| matches!(op, Op::W32(0xDA48, _))));
    assert!(!m.trace.iter().any(|op| matches!(op, Op::W16(0xC67C, _))));
    // Nothing of the BB or the scoreboard ran after it.
    assert!(!m.trace.iter().any(|op| matches!(op, Op::W32(0x14C00, _))));
    assert!(!m.trace.iter().any(|op| matches!(op, Op::W32(0x00AC, _))));
}

#[test]
fn coex_init_keeps_bits_outside_its_fields() {
    let mut m = model();
    m.set32(0xDA00, 0x0300_FFFF);
    m.set32(0xDA04, 0xAABB_CC00);
    m.set32(0x14AD4, 0xFFFF_FFFF);
    m.set32(0x1469C, 0x03FF_FFFF);
    init(&mut m, 1).unwrap();
    // BTC_EN | LNA1 set, MODE [25:24] cleared, the rest kept.
    assert_eq!(m.get32(0xDA00), 0x8001_FFFF);
    assert_eq!(m.get32(0xDA04), 0xAABB_CC05);
    assert_eq!(m.get32(0x14AD4), 0x60);
    assert_eq!(m.get32(0x1469C), 0x9BFF_FFFF);
}

#[test]
fn scoreboard_keeps_firmware_bits() {
    let mut m = model();
    m.set32(0x00AC, 0x8500_0000);
    scoreboard(&mut m, SCBD_WL_ON).unwrap();
    assert_eq!(m.writes(), [Op::W32(0x00AC, 0x8500_4003), Op::Delay(1000)]);
}

#[test]
fn scoreboard_clears_btgs1_notify_and_sets_tp_major() {
    let mut m = model();
    m.set32(0x00AC, 0xFE00_FFFF);
    scoreboard(&mut m, SCBD_WL_ON).unwrap();
    // fw = (0x7E & !1) | 0x81 = 0xFF; the driver's bits are replaced.
    assert_eq!(m.get32(0x00AC), 0xFF00_4003);
}

#[test]
fn rfk_notify_start_and_stop() {
    let mut m = model();
    rfk_notify(&mut m, true).unwrap();
    assert_eq!(
        m.trace,
        [
            Op::W32(0xDA48, 0x5_7DDF),
            Op::R32(0xC000),
            Op::W16(0xC67C, 0x111),
            Op::R32(0x00AC),
            Op::W32(0x00AC, 0x8100_4803),
            Op::Delay(1000),
        ]
    );
    let mut m = model();
    rfk_notify(&mut m, false).unwrap();
    assert_eq!(
        m.trace,
        [
            Op::R32(0x00AC),
            Op::W32(0x00AC, 0x8100_4003),
            Op::Delay(1000),
        ]
    );
}

#[test]
fn rfk_start_refuses_cmac_off_before_the_scoreboard() {
    let mut m = model();
    m.set32(0xC000, 0);
    assert_eq!(
        rfk_notify(&mut m, true),
        Err(AxError::Mac("CMAC function is not enabled"))
    );
    assert!(!m.trace.iter().any(|op| matches!(op, Op::W32(0x00AC, _))));
}

#[test]
fn gnt_reads_the_grant_value_register() {
    let mut m = model();
    m.set32(0xDA4C, 0x0000_0006);
    assert_eq!(gnt(&mut m), Ok(6));
    assert_eq!(m.trace, [Op::R32(0xDA4C)]);
}

#[test]
fn grant_constant_is_the_gnt_v1_bit_arithmetic() {
    // WL VAL: RFC S0 b3, S1 b7, TX b11, RX b13, BB b1.
    let wl_val = 1 << 3 | 1 << 7 | 1 << 11 | 1 << 13 | 1 << 1;
    // WL SWCTRL: RFC S0 b2, S1 b6, TX b10, RX b12, BB b0.
    let wl_sw = 1 << 2 | 1 << 6 | 1 << 10 | 1 << 12 | 1;
    // BT SWCTRL (VAL 0): RFC S0 b4, S1 b8, TX b14, RX b16, WL_ACT b18.
    let bt_sw = 1 << 4 | 1 << 8 | 1 << 14 | 1 << 16 | 1 << 18;
    assert_eq!(wl_val | wl_sw | bt_sw, GNT_WL_ONLY);
    assert_eq!(PLT_GNT_WL, 1 | 1 << 4 | 1 << 8);
    assert_eq!(SCBD_WL_ON, 1 | 1 << 1 | 1 << 14);
    assert_eq!(SCBD_WLRFK, 0x800);
}

#[test]
fn radio_off_hands_the_antenna_to_bt_then_clears_the_driver_scoreboard() {
    let mut m = model();
    init(&mut m, 1).unwrap();
    m.trace.clear();
    radio_off(&mut m).unwrap();
    assert_eq!(
        m.trace,
        [
            Op::W32(0xDA48, 0x0007_D775),
            Op::R32(0xC000),
            Op::W16(0xC67C, 0x0111),
            Op::R32(0x00AC),
            // Toggle, the firmware's TP_MAJOR byte kept, every driver bit
            // (ACTIVE, ON, BTLOG) cleared.
            Op::W32(0x00AC, 0x8100_0000),
            Op::Delay(1000),
        ]
    );
}

#[test]
fn radio_off_still_clears_the_scoreboard_when_the_cmac_reads_off() {
    let mut m = model();
    m.set32(0x00AC, 0x8100_4003);
    m.set32(0xC000, 0);
    assert_eq!(
        radio_off(&mut m),
        Err(AxError::Mac("CMAC function is not enabled"))
    );
    assert!(!m.trace.iter().any(|o| matches!(o, Op::W16(0xC67C, _))));
    assert_eq!(m.get32(0x00AC), 0x8100_0000);
}

#[test]
fn wl_off_grant_is_the_gnt_v1_bit_arithmetic() {
    // BT VAL: RFC S0 b5, S1 b9, TX b15, RX b17.
    let bt_val = 1 << 5 | 1 << 9 | 1 << 15 | 1 << 17;
    // BT SWCTRL: RFC S0 b4, S1 b8, TX b14, RX b16, and WL_ACT_SWCTRL b18.
    let bt_sw = 1 << 4 | 1 << 8 | 1 << 14 | 1 << 16 | 1 << 18;
    // WL SWCTRL with VAL 0: BB b0, RFC S0 b2, S1 b6, TX b10, RX b12.
    let wl_sw = 1 | 1 << 2 | 1 << 6 | 1 << 10 | 1 << 12;
    assert_eq!(GNT_WL_OFF, bt_val | bt_sw | wl_sw);
}

/// An RTL8852B model: SWSI, the CMAC on, the scoreboard's firmware byte,
/// and an LTE window that is always ready.
fn model_8852b() -> RegisterModel {
    let mut m = model();
    m.on_read(0xDAF3, alloc::boxed::Box::new(|_| 0x20));
    m
}

/// `rtw89_mac_coex_init` for the RTL8852B from zeroed registers, with an LTE
/// `R_AX_LTE_SW_CFG_2` reading 0.
fn coex_init_8852b_writes() -> Vec<Op> {
    vec![
        Op::W8(0x0040, 0x20),
        Op::W8(0xDA20, 0x02),
        Op::W8(0xDA35, 0x01),
        Op::W8(0xDA40, 0x0C),
        Op::W8(0xDA42, 0x01),
        Op::W8(0xCC07, 0x00),
        Op::W16(0xC340, 0x0020),
        // rtw89_mac_read_lte(R_AX_LTE_SW_CFG_2), then the write of b8 alone.
        Op::W32(0xDAF0, 0x800F_003C),
        Op::W32(0xDAF4, 0),
        Op::W32(0xDAF0, 0xC00F_003C),
        // RTK mode: BT mode 0-3, RTK BT enable, sample rate 5; inner direction.
        Op::W8(0x0040, 0x20),
        Op::W8(0xDA4C, 0x01),
        Op::W8(0xDA6C, 0x05),
        Op::W8(0x0041, 0x02),
        // set_wl_pri: TX response, beacon; RF gnt debug off.
        Op::W32(0xDA30, 0x8),
        Op::W32(0xDA10, 0x100),
        Op::RfW(0, 0x02, F, 0),
        Op::RfW(1, 0x02, F, 0),
    ]
}

/// From the break table to the scoreboard, after the TRX masks.
fn coex_tail_8852b() -> Vec<Op> {
    vec![
        Op::W32(0xDA2C, 0xF0FF_FFFF),
        Op::W32(0xDA40, 0x0001_000C),
        // rtw8852b_btc_set_wl_txpwr_ctrl(WL_TX_POWER_NO_BTC_CTRL).
        Op::W32(0xD200, 0),
        Op::W32(0xD220, 0),
        // _set_ant(WINIT): the grant through LTE, the control path, the PLT.
        Op::W32(0xDAF4, 0x7700_7700),
        Op::W32(0xDAF0, 0xC00F_0038),
        Op::W8(0x0073, 0x04),
        Op::W16(0xC67C, 0x0111),
        // rtw8852bx_btc_preagc_dis_defs.
        Op::W32(0x146D0, 0),
        Op::W32(0x14790, 0),
        Op::W32(0x14AD4, 0x60),
        Op::W32(0x14AE0, 0x60),
        Op::W32(0x14688, 0x1A00_0000),
        Op::W32(0x1476C, 0x1A00_0000),
        Op::W32(0x14694, 0x2A),
        Op::W32(0x14694, 0x2A2A),
        Op::W32(0x14778, 0x2A),
        Op::W32(0x14778, 0x2A2A),
        Op::W32(0x14AE4, 0x79_E99E),
        Op::W32(0x14AEC, 0x79_E99E),
        Op::W32(0x1469C, 0x9800_0000),
        Op::W32(0x149F0, 0x9800_0000),
        Op::W32(0x00AC, 0x8100_4003),
        Op::Delay(1000),
    ]
}

#[test]
fn rtl8852b_coex_init_shared_matches_linux_sequence() {
    let mut m = model_8852b();
    init_variant(&mut m, Variant::Rtl8852B, 1).unwrap();
    let mut want = coex_init_8852b_writes();
    want.extend(lut(0, 0, 0x5FF));
    want.extend(lut(1, 0, 0x5FF));
    want.extend(lut(0, 2, 0x5FF));
    want.extend(lut(1, 2, 0x55F));
    want.extend(coex_tail_8852b());
    assert_eq!(m.rf_ops(), want);
    // rtw89_mac_get_ctrl_path's read sits between the counter and the TX
    // power control.
    let at = |op: Op| m.trace.iter().position(|o| *o == op).unwrap();
    assert!(at(Op::W32(0xDA40, 0x0001_000C)) < at(Op::R8(0x0073)));
    assert!(at(Op::R8(0x0073)) < at(Op::W32(0xD200, 0)));
}

#[test]
fn rtl8852b_coex_init_dedicated_takes_its_own_masks() {
    let mut m = model_8852b();
    init_variant(&mut m, Variant::Rtl8852B, 2).unwrap();
    let mut want = coex_init_8852b_writes();
    want.extend(lut(0, 0, 0x5DF));
    want.extend(lut(1, 0, 0x5DF));
    want.extend(lut(0, 2, 0x5FF));
    want.extend(lut(1, 2, 0x5FF));
    want.extend(coex_tail_8852b());
    assert_eq!(m.rf_ops(), want);
}

#[test]
fn rtl8852b_coex_init_keeps_the_lte_rx_ctrl_bit_and_other_bits() {
    let mut m = model_8852b();
    // LTE RDATA: R_AX_LTE_SW_CFG_2 with b8 and others set.
    m.set32(0xDAF8, 0xFFFF_FFFF);
    m.set32(0x0040, 0xC3);
    m.set32(0xDA6C, 0xC0);
    m.set32(0x0040, 0x0000_04C3);
    m.set32(0xC340, 0x0200);
    init_variant(&mut m, Variant::Rtl8852B, 1).unwrap();
    let w = m.writes();
    // Only B_AX_WL_RX_CTRL is written back.
    assert!(w.contains(&Op::W32(0xDAF4, 0x100)));
    // ENBT set, BT mode [7:6] cleared; the direction b2 cleared, b1 set.
    assert_eq!(m.get32(0x0040) & 0xFF, 0x23);
    assert_eq!((m.get32(0x0040) >> 8) & 0xFF, 0x02);
    // Sample rate [5:0] = 5, [7:6] kept.
    assert_eq!(m.get32(0xDA6C) & 0xFF, 0xC5);
    // BTCCA_EN set, BRK_TXOP cleared, in one write.
    assert!(w.contains(&Op::W16(0xC340, 0x0020)));
}

#[test]
fn rtl8852b_coex_init_fails_on_an_lte_window_never_ready() {
    let mut m = model();
    assert_eq!(
        init_variant(&mut m, Variant::Rtl8852B, 1),
        Err(AxError::Timeout {
            register: 0xDAF3,
            mask: 0x20
        })
    );
    // The window was polled for 50 ms in 50 us steps and never touched.
    assert!(!m.trace.iter().any(|op| matches!(op, Op::W32(0xDAF0, _))));
    assert!(m.trace.contains(&Op::Delay(50)));
    // Nothing after mac_coex_init's LTE step ran.
    assert!(!m.trace.iter().any(|op| matches!(op, Op::W32(0x00AC, _))));
}

#[test]
fn rtl8852b_radio_off_hands_the_grant_and_path_to_bt() {
    let mut m = model_8852b();
    m.set32(0x0070, 0x0400_0000);
    radio_off_variant(&mut m, Variant::Rtl8852B).unwrap();
    assert_eq!(
        m.writes(),
        [
            Op::W32(0xDAF4, 0xDD00_DD00),
            Op::W32(0xDAF0, 0xC00F_0038),
            Op::W8(0x0073, 0x00),
            Op::W16(0xC67C, 0x0111),
            Op::W32(0x00AC, 0x8100_0000),
            Op::Delay(1000),
        ]
    );
}

#[test]
fn rtl8852b_radio_off_still_clears_the_scoreboard_with_the_cmac_off() {
    let mut m = model_8852b();
    m.set32(0xC000, 0);
    assert_eq!(
        radio_off_variant(&mut m, Variant::Rtl8852B),
        Err(AxError::Mac("CMAC function is not enabled"))
    );
    assert!(!m.trace.iter().any(|op| matches!(op, Op::W16(0xC67C, _))));
    assert!(m.trace.contains(&Op::W32(0x00AC, 0x8100_0000)));
}

#[test]
fn rtl8852b_rfk_notify_grants_wl_and_marks_the_rfk() {
    let mut m = model_8852b();
    rfk_notify_variant(&mut m, Variant::Rtl8852B, true).unwrap();
    rfk_notify_variant(&mut m, Variant::Rtl8852B, false).unwrap();
    assert_eq!(
        m.writes(),
        [
            Op::W32(0xDAF4, 0x7700_7700),
            Op::W32(0xDAF0, 0xC00F_0038),
            Op::W8(0x0073, 0x04),
            Op::W16(0xC67C, 0x0111),
            Op::W32(0x00AC, 0x8100_4803),
            Op::Delay(1000),
            Op::W32(0x00AC, 0x8100_4003),
            Op::Delay(1000),
        ]
    );
}

#[test]
fn rtl8852b_grant_reads_go_through_the_lte_window() {
    let mut m = model_8852b();
    m.set32(0xDAF8, 0x0000_0014);
    assert_eq!(gnt_variant(&mut m, Variant::Rtl8852B), Ok(0x14));
    assert_eq!(gnt_sw_variant(&mut m, Variant::Rtl8852B), Ok(0x14));
    assert_eq!(
        m.writes(),
        [Op::W32(0xDAF0, 0x800F_0054), Op::W32(0xDAF0, 0x800F_0038)]
    );
}

#[test]
fn rtl8852c_takes_the_same_coex_trace_through_the_switch() {
    for rfe in [0, 1, 2] {
        let (mut a, mut b) = (model(), model());
        init(&mut a, rfe).unwrap();
        init_variant(&mut b, Variant::Rtl8852C, rfe).unwrap();
        assert_eq!(a.trace, b.trace, "rfe {rfe}");
    }
    for start in [true, false] {
        let (mut a, mut b) = (model(), model());
        rfk_notify(&mut a, start).unwrap();
        rfk_notify_variant(&mut b, Variant::Rtl8852C, start).unwrap();
        assert_eq!(a.trace, b.trace);
    }
    let (mut a, mut b) = (model(), model());
    radio_off(&mut a).unwrap();
    radio_off_variant(&mut b, Variant::Rtl8852C).unwrap();
    assert_eq!(a.trace, b.trace);
    let (mut a, mut b) = (model(), model());
    let ga = (gnt(&mut a), gnt_sw(&mut a));
    let gb = (
        gnt_variant(&mut b, Variant::Rtl8852C),
        gnt_sw_variant(&mut b, Variant::Rtl8852C),
    );
    assert_eq!(ga, gb);
    assert_eq!(a.trace, b.trace);
}
