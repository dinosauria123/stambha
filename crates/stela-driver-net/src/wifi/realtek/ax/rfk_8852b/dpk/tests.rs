// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2019-2022  Realtek Corporation
use super::super::super::chan::{Chan, HwBand};
use super::super::super::coex;
use super::super::super::h2creg::{self, H2cReg};
use super::super::super::variant::Variant;
use super::super::Step;
use super::super::tests::{model, table};
use super::*;
use crate::wifi::realtek::ax::tests::model::{Expect, Op, RegisterModel};
use alloc::{boxed::Box, vec::Vec};

const F: u32 = 0xFFFFF;
const MD: u32 = 0xFFFF_FFFF;

/// What the KIP report (`R_RPT_COM`) answers, by `B_KIP_RPT1_SEL`.
#[derive(Clone, Copy)]
struct Reports {
    /// SEL 0: `B_PRT_COM_DCI`, the digital gain.
    dgain: u32,
    /// SEL 0: `B_PRT_COM_CORV`, the sync correlation.
    corv: u32,
    /// SEL 6 with `B_DPK_CFG2_ST` set: `B_PRT_COM_GL`, the gain loss.
    gl: u32,
}

/// The 2.4 GHz run's reports: sync passes (correlation 200, DC 5/-5), a
/// digital gain of 0x600 (RX BB +1), a gain loss of 2.
const SHORT: Reports = Reports {
    dgain: 0x600,
    corv: 0xC8,
    gl: 2,
};

/// An RTL8852B model for DPK: the mailbox and coex of `model()`, TXEN
/// 0x00FF, both paths in RX mode with RF 0x05 set, NCTL always done
/// (0xBFF8 = 0x55) and the KIP report answering `r`; a SEL 6 read with
/// `B_DPK_CFG2_ST` clear (`_dpk_pas_read`) sees I and Q 16 on every sample.
fn dpk_model(r: Reports) -> RegisterModel {
    let mut m = model();
    m.set32(0xC348, 0x00FF);
    for p in 0..2u8 {
        m.set_rf(p, 0x00, 0x3_0000);
        m.set_rf(p, 0x05, 0x1_0001 + u32::from(p));
        // RR_TM: thermal 0x1E in [6:1].
        m.set_rf(p, 0x42, 0x1E << 1);
    }
    m.set32(0x1BFF8, 0x55);
    m.on_read(
        0x180FC,
        Box::new(
            move |m: &mut RegisterModel| match (m.get32(0x180D4) >> 16) & 0x3F {
                3 => 0x8000,
                0 => (r.dgain << 16) | (r.corv << 8) | 0x12,
                9 => (5 << 16) | 0xFFB,
                6 if m.get32(0x180BC) & (1 << 14) != 0 => r.gl << 4,
                6 => 0x0010_0010,
                _ => 0,
            },
        ),
    );
    m
}

/// The START and the scheduler stop, then the resume and the STOP, on a
/// fresh model.
fn frame() -> (Vec<Op>, Vec<Op>) {
    let mut m = dpk_model(SHORT);
    let mut regs = H2cReg::after_download();
    coex::rfk_notify_variant(&mut m, Variant::Rtl8852B, true).unwrap();
    assert_eq!(h2creg::stop_sch_tx(&mut m, &mut regs), Ok(0xFF));
    let head = m.mmio_rf_ops();
    h2creg::resume_sch_tx(&mut m, &mut regs, 0xFF).unwrap();
    coex::rfk_notify_variant(&mut m, Variant::Rtl8852B, false).unwrap();
    let all = m.mmio_rf_ops();
    (head.clone(), all[head.len()..].to_vec())
}

/// The direct RF window's BB offset of RF `addr` (bit 16 set) on path `p`.
fn direct(p: u8, addr: u32) -> u32 {
    [0xE000, 0xF000][usize::from(p)] + ((addr & 0xFF) << 2)
}

/// `rtw89_write_rf` of a direct-window register.
fn direct_write(want: &mut Expect, p: u8, addr: u32, mask: u32, v: u32) {
    want.bb(direct(p, addr), mask, v);
    want.delay(1);
}

/// `_dpk_one_shot(path p, id)`, both polls done at once.
fn one_shot(want: &mut Expect, p: u8, id: u32) {
    want.bb(0x8000, MD, (id << 8) | (0x19 + (u32::from(p) << 4)));
    want.bb_read(0xBFF8);
    want.delay(1);
    want.bb(0x80D4, MD, 0x0003_0000);
    want.bb_read(0x80FC);
    want.bb(0x8010, 0xFF, 0);
}

/// `_dpk_kip_set_txagc`.
fn set_txagc(want: &mut Expect, p: u8, txagc: u32) {
    direct_write(want, p, 0x1_0001, F, txagc);
    want.bb(0x5864, 1 << 29, 1);
    one_shot(want, p, 0x19);
    want.bb(0x5864, 1 << 29, 0);
}

/// The RF registers `_rfk_backup_rf_reg` reads, in order.
const RF_REGS: [u32; 11] = [
    0xDE, 0xDF, 0x8B, 0x90, 0x97, 0x85, 0x1E, 0x0, 0x2, 0x5, 0x1_0005,
];

/// What `dpk_model` holds in those registers when DPK starts.
fn rf_saved(p: u8, reg: u32) -> u32 {
    match reg {
        0x0 => 0x3_0000,
        0x5 => 0x1_0001 + u32::from(p),
        _ => 0,
    }
}

/// `_dpk_main(path p, gain 1)` on `dpk_model(SHORT)` at `band`, from Linux's
/// order (rtw8852b_rfk.c:2435-2482), through the AGC's short path: sync,
/// RX BB 17 -> 18 with the CFIR bypassed, gain loss 2, TX AGC 0x38 -> 0x36.
fn main_ops(want: &mut Expect, p: u8, band: HwBand) {
    let po = u32::from(p) << 8;
    want.rf_write(p, 0x05, 0x1, 0);
    direct_write(want, p, 0x1_0005, 0x1, 0);
    // _dpk_kip_pwr_clk_on.
    want.bb(0x8008, MD, 0x80);
    want.bb(0x8088, MD, 0x807F_030A);
    want.bb(0x8120 + po, MD, 0xCE00_0A08);
    set_txagc(want, p, 0x38);
    // _dpk_rf_setting.
    want.rf_write(p, 0x00, F, 0x50220);
    if band == HwBand::G2 {
        want.rf_write(p, 0x83, 0xFF, 0xF2);
        want.rf_write(p, 0xDF, 1 << 12, 1);
        want.rf_write(p, 0x9E, 1 << 8, 1);
    } else {
        want.rf_write(p, 0x8C, 0xFE00, 0x5);
        want.rf_write(p, 0xDF, 1 << 12, 1);
        want.rf_write(p, 0x9E, 1 << 8, 1);
        want.rf_write(p, 0x8B, F, 0x920FC);
        want.rf_write(p, 0x90, F, 0x002C0);
        want.rf_write(p, 0x97, F, 0x38800);
    }
    want.rf_write(p, 0xDE, 1 << 2, 1);
    want.rf_write(p, 0x1A, 0x7000, 1);
    want.rf_write(p, 0x1A, 0xC00, 0);
    want.rf_read(p, 0x00);
    want.rf_read(p, 0x11);
    want.rf_read(p, 0x1A);
    // _dpk_rx_dck.
    want.rf_write(p, 0x8F, 0xC00, 3);
    want.rf_write(p, 0x93, 0xF, 0);
    want.rf_write(p, 0x92, 0x1, 0);
    want.rf_write(p, 0x92, 0x1, 1);
    want.delay(1000);
    // _dpk_kip_preset: TPG 20 MHz.
    want.bb(0x806C, 0x6, 1);
    one_shot(want, p, 0x16);
    // _dpk_kip_set_rxagc.
    want.rf_read(p, 0x00);
    want.bb(0x8078, F, 0x50220);
    want.bb(0x5864, 1 << 29, 1);
    one_shot(want, p, 0x15);
    want.bb(0x5864, 1 << 29, 0);
    want.bb(0x80D4, 0xF_0000, 0x8);
    want.bb_read(0x80FC);
    want.rf_read(p, 0x00);
    // _dpk_table_select(kidx 0, gain 1).
    want.bb(0x81AC + po, 0xFF00_0000, 0x90);
    // _dpk_agc: SYNC_DGAIN.
    one_shot(want, p, 0x10);
    want.bb(0x80D4, 0x3F_0000, 0);
    want.bb_read(0x80FC);
    want.bb_read(0x80FC);
    want.bb(0x80D4, 0x3F_0000, 0x9);
    want.bb_read(0x80FC);
    want.bb_read(0x80FC);
    want.bb(0x80D4, 0x3F_0000, 0);
    want.bb_read(0x80FC);
    // GAIN_ADJ: RX BB 0x11 + 1.
    want.rf_read(p, 0x00);
    want.rf_write(p, 0x00, 0x3E0, 0x12);
    want.bb(0x813C + po, 1 << 2, 1);
    want.bb(0x813C + po, 1 << 0, 1);
    want.bb_read(0x813C + po);
    // GAIN_LOSS_IDX.
    want.bb(0x81AC + po, 0xFF00_0000, 0x90);
    one_shot(want, p, 0x13);
    want.bb(0x80D4, 0x3F_0000, 0x6);
    want.bb(0x80BC, 1 << 14, 1);
    want.bb_read(0x80FC);
    // SET_TX_GAIN: 0x38 - 2.
    want.bb_read(direct(p, 0x1_0001));
    set_txagc(want, p, 0x36);
    // _dpk_get_thermal.
    want.rf_write(p, 0x42, 1 << 19, 1);
    want.rf_write(p, 0x42, 1 << 19, 0);
    want.rf_write(p, 0x42, 1 << 19, 1);
    want.delay(200);
    want.rf_read(p, 0x42);
    // _dpk_idl_mpa.
    if band == HwBand::G2 {
        want.bb(0x80A0, 0x3, 0);
        want.bb(0x80A0, 0x1F00, 0x3);
        want.bb(0x8070, 0xF000_0000, 0x1);
    } else {
        want.bb(0x80A0, 0x3, 2);
        want.bb(0x80A0, 0x1F00, 0);
        want.bb(0x8070, 0xF000_0000, 0);
    }
    one_shot(want, p, 0x11);
    want.rf_write(p, 0x00, 0xF_0000, 0x3);
    // _dpk_fill_result(kidx 0, gain 1, 0x36), gs 0x5B.
    let order = if band == HwBand::G2 { 3 } else { 0 };
    want.bb(0x8104 + po, 1 << 8, 0);
    want.bb(0x81C4 + po, 0x3F << 8, 0x36);
    want.bb(0x81B4 + po, 0x1FF << 16, 0x78);
    want.bb(0x81DC + po, 1 << 16, 1);
    want.bb(0x81DC + po, 1 << 16, 0);
    want.bb(0x81BC + po, MD, 0x005B_5B5B);
    want.bb_read(0x80A0);
    want.bb(0x81BC + po, 0x0600_0000, order);
    want.bb(0x81A0 + po, MD, 0);
    want.bb(0x8070, 1 << 31, 0);
    // _dpk_onoff: on.
    want.bb_read(0x80A0);
    want.bb(0x81BC + po, 0xFF00_0000, (order << 1) | 1);
}

/// `_dpk_cal_select` around `body` for each path, at cut 1, no TSSI.
fn cal_select_ops(want: &mut Expect, band: HwBand) {
    // _wait_rx_mode.
    want.rf_read(0, 0x00);
    want.rf_read(1, 0x00);
    for reg in [0x2344, 0x5800, 0x7800] {
        want.bb_read(reg);
    }
    for p in 0..2u8 {
        let po = u32::from(p) << 8;
        for reg in [0x813C, 0x8124, 0x8120] {
            want.bb_read(reg + po);
        }
        for reg in RF_REGS {
            if reg & 0x1_0000 != 0 {
                want.bb_read(direct(p, reg));
            } else {
                want.rf_read(p, reg as u8);
            }
        }
    }
    table(want, &DPK_AFE);
    for p in 0..2u8 {
        main_ops(want, p, band);
    }
    table(want, &DPK_AFE_RESTORE);
    for reg in [0x2344, 0x5800, 0x7800] {
        want.bb(reg, MD, 0);
    }
    for p in 0..2u8 {
        let po = u32::from(p) << 8;
        table(want, &DPK_KIP);
        want.bb(0x81C8 + po, 1 << 15, 1);
        for reg in [0x813C, 0x8124, 0x8120] {
            want.bb(reg + po, MD, 0);
        }
        for reg in RF_REGS {
            if reg & 0x1_0000 != 0 {
                direct_write(want, p, reg, F, rf_saved(p, reg));
            } else {
                want.rf_write(p, reg as u8, F, rf_saved(p, reg));
            }
        }
    }
}

fn run(m: &mut RegisterModel, chan: &Chan, state: &mut Dpk, tssi: [bool; 2]) -> DpkReport {
    let mut regs = H2cReg::after_download();
    dpk(m, &mut regs, state, chan, 1, tssi).unwrap()
}

fn full_trace(band: HwBand) -> Vec<Op> {
    let mut body = Expect::new();
    cal_select_ops(&mut body, band);
    let (head, tail) = frame();
    let mut want = head;
    want.extend(body.ops);
    want.extend(tail);
    want
}

#[test]
fn dpk_2g_matches_linux_sequence() {
    let mut m = dpk_model(SHORT);
    let mut state = Dpk::new(false);
    let chan = Chan::new20(HwBand::G2, 1).unwrap();
    let report = run(&mut m, &chan, &mut state, [false; 2]);
    assert_eq!(
        report,
        DpkReport {
            path_ok: [true; 2],
            txagc: [0x36; 2],
            thermal: [0x1E; 2],
            rx_mode_timed_out: [false; 2],
            one_shot_timeouts: 0,
            sch: Sch::default(),
        }
    );
    assert_eq!(m.mmio_rf_ops(), full_trace(HwBand::G2));
    for path in 0..2 {
        assert_eq!(
            state.current(path),
            DpkBackup {
                band: 0,
                ch: 1,
                bw: 0,
                path_ok: true,
                txagc_dpk: 0x36,
                pwsf: 0x78,
                gs: 0x5B,
                ther_dpk: 0x1E,
            }
        );
    }
}

#[test]
fn dpk_5g_uses_its_rf_settings_and_mdpd_order_2() {
    let mut m = dpk_model(SHORT);
    let mut state = Dpk::new(false);
    let chan = Chan::new20(HwBand::G5, 36).unwrap();
    let report = run(&mut m, &chan, &mut state, [false; 2]);
    assert_eq!(report.path_ok, [true; 2]);
    assert_eq!(m.mmio_rf_ops(), full_trace(HwBand::G5));
    // Order 2 converts to 0: the DPD on bit alone in byte 3.
    assert_eq!(m.get32(0x181BC) >> 24, 0x01);
    assert_eq!(state.current(1).band, 1);
    assert_eq!(state.current(1).ch, 36);
}

#[test]
fn dpk_moved_backoff_fills_0x7f() {
    let mut m = dpk_model(SHORT);
    let mut state = Dpk::new(true);
    let chan = Chan::new20(HwBand::G2, 6).unwrap();
    run(&mut m, &chan, &mut state, [false; 2]);
    assert!(m.trace.contains(&Op::W32(0x181BC, 0x007F_7F7F)));
    assert!(m.trace.contains(&Op::W32(0x182BC, 0x007F_7F7F)));
    assert_eq!(state.current(0).gs, 0x7F);
}

#[test]
fn dpk_sync_failure_leaves_the_path_off() {
    // Correlation 0x10 < 170: the first sync fails on both paths.
    let mut m = dpk_model(Reports {
        corv: 0x10,
        ..SHORT
    });
    let mut state = Dpk::new(false);
    let chan = Chan::new20(HwBand::G2, 1).unwrap();
    let report = run(&mut m, &chan, &mut state, [false; 2]);
    assert_eq!(report.path_ok, [false; 2]);
    assert_eq!(report.txagc, [0xFF; 2]);
    assert_eq!(report.thermal, [0; 2]);
    // No thermal, no IDL/MPA, no result.
    assert!(!m.rf_ops().contains(&Op::RfR(0, 0x42)));
    assert!(!m.trace.contains(&Op::W32(0x18000, 0x1119)));
    // _dpk_onoff(off): order 3, DPD off.
    assert_eq!(m.get32(0x181BC) >> 24, 0x06);
    assert_eq!(m.get32(0x182BC) >> 24, 0x06);
    assert!(!state.current(0).path_ok);
    // The KIP, BB and RF were still restored.
    assert!(m.trace.contains(&Op::RfW(1, 0x05, F, 0x1_0002)));
}

#[test]
fn dpk_gain_loss_over_criterion_walks_txagc_down_to_its_bound() {
    // Gain loss 7 every time: TX AGC 0x38 -> 0x35 -> 0x32 -> 0x2F -> 0x2E,
    // then the lower bound ends the loop (six AGC counts).
    let mut m = dpk_model(Reports { gl: 7, ..SHORT });
    let mut state = Dpk::new(false);
    let chan = Chan::new20(HwBand::G2, 1).unwrap();
    let report = run(&mut m, &chan, &mut state, [false; 2]);
    assert_eq!(report.txagc, [0x2E; 2]);
    let gain_loss = |cmd| {
        m.trace
            .iter()
            .filter(|op| **op == Op::W32(0x18000, cmd))
            .count()
    };
    assert_eq!(gain_loss(0x1319), 5);
    assert_eq!(gain_loss(0x1329), 5);
}

#[test]
fn dpk_gain_loss_zero_with_low_pa_power_walks_txagc_up() {
    // Gain loss 0 and _dpk_pas_read false (equal samples): TX AGC +2 each
    // time, 0x3A, 0x3C, 0x3E, 0x3F, then the upper bound ends the loop.
    let mut m = dpk_model(Reports { gl: 0, ..SHORT });
    let mut state = Dpk::new(false);
    let chan = Chan::new20(HwBand::G2, 1).unwrap();
    let report = run(&mut m, &chan, &mut state, [false; 2]);
    assert_eq!(report.txagc, [0x3F; 2]);
    // Each _dpk_pas_read selects sample 0, then sample 0x1F.
    assert!(m.trace.contains(&Op::W32(0x180C0, 0x1F08_0000)));
}

#[test]
fn dpk_in_tssi_mode_pauses_and_resumes_tracking() {
    let mut m = dpk_model(SHORT);
    let mut state = Dpk::new(false);
    let chan = Chan::new20(HwBand::G2, 1).unwrap();
    run(&mut m, &chan, &mut state, [true, true]);
    let at = |op: Op| m.trace.iter().position(|o| *o == op).unwrap();
    let afe = at(Op::W32(0x120FC, 0x0303_0000));
    for reg in [0x15818, 0x17818] {
        let paused = at(Op::W32(reg, 1 << 30));
        let resumed = m.trace.iter().rposition(|o| *o == Op::W32(reg, 0)).unwrap();
        assert!(paused < afe);
        assert!(resumed > paused);
        assert_eq!(m.get32(reg) & (1 << 30), 0);
    }
}

#[test]
fn dpk_goes_on_when_the_mailbox_pause_fails() {
    let mut m = dpk_model(SHORT);
    // A reply of another kind (PHY_CAP) to every message.
    m.on_read(
        0x8164,
        Box::new(|m: &mut RegisterModel| {
            if m.get32(0x8160) & 0xFF != 0 {
                m.set32(0x8160, 0);
                m.set32(0x8150, 0x0103);
                1
            } else {
                m.get32(0x8164)
            }
        }),
    );
    let mut state = Dpk::new(false);
    let chan = Chan::new20(HwBand::G2, 1).unwrap();
    let report = run(&mut m, &chan, &mut state, [false; 2]);
    assert_eq!(
        report.sch.error,
        Some(AxError::Mac(
            "the firmware answered SCH_TX_EN with another C2H register message"
        ))
    );
    assert_eq!(report.path_ok, [true; 2]);
    assert!(m.rf_ops().contains(&Op::RfR(1, 0x42)));
}

#[test]
fn dpk_one_shot_timeouts_are_counted_and_carried_on() {
    let mut m = dpk_model(SHORT);
    // NCTL never reports done.
    m.set32(0x1BFF8, 0);
    let mut state = Dpk::new(false);
    let chan = Chan::new20(HwBand::G2, 1).unwrap();
    let report = run(&mut m, &chan, &mut state, [false; 2]);
    // Per path: TXAGC, KIP_PRESET, RXAGC, SYNC, GAIN_LOSS, TXAGC, MDPK_IDL.
    assert_eq!(report.one_shot_timeouts, 14);
    assert_eq!(report.path_ok, [true; 2]);
    // read_poll_timeout_atomic(.., 1, 20000, ..): 19982 samples each.
    let samples = m.trace.iter().filter(|op| **op == Op::R32(0x1BFF8)).count();
    assert_eq!(samples, 14 * 19982);
}

#[test]
fn dgain_mapping_matches_linux_bounds() {
    assert_eq!(dgain_mapping(0xFFF), 6);
    assert_eq!(dgain_mapping(0xBF1), 6);
    assert_eq!(dgain_mapping(0xBF0), 6);
    assert_eq!(dgain_mapping(0xAA4), 5);
    assert_eq!(dgain_mapping(0x5FC), 1);
    assert_eq!(dgain_mapping(0x556), 0);
    assert_eq!(dgain_mapping(0x555), -1);
    assert_eq!(dgain_mapping(0x220), -7);
    assert_eq!(dgain_mapping(0x21F), -8);
    assert_eq!(dgain_mapping(0), -8);
}

#[test]
fn dpk_tables_are_linux_tables() {
    // Spot checks against rtw8852b_rfk_table.c:169-237.
    assert!(matches!(DPK_AFE[0], Step::Wm(0x20FC, 0xFFFF_0000, 0x0303)));
    assert!(matches!(
        DPK_AFE[10],
        Step::Wm(0x2008, 0x01FF_FFFF, 0x1FF_FFFF)
    ));
    assert!(matches!(DPK_AFE[21], Step::Wm(0x12A0, 0x000F_F000, 0xBF)));
    assert!(matches!(DPK_AFE[22], Step::Wm(0x32A0, 0x000F_0000, 0xB)));
    assert!(matches!(DPK_AFE[28], Step::Wm(0x7800, 0xFFFF, 0x0000)));
    assert!(matches!(DPK_AFE_RESTORE[8], Step::Wm(0x0C70, 0x3FF, 0x63)));
    assert!(matches!(
        DPK_AFE_RESTORE[12],
        Step::Wm(0x5864, 0x2000_0000, 0)
    ));
    assert!(matches!(
        DPK_AFE_RESTORE[23],
        Step::Wm(0x78E4, 0x1800_0000, 0x2)
    ));
    assert!(matches!(DPK_KIP[1], Step::Wm(0x8088, MD, 0x8000_0000)));
    assert_eq!(BACKUP_RF_REGS[10], 0x1_0005);
}
