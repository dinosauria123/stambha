// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2019-2022  Realtek Corporation
use super::super::super::chan::{Chan, HwBand};
use super::super::super::coex;
use super::super::super::h2creg::{self, H2cReg};
use super::super::super::variant::Variant;
use super::super::tests::{model, table};
use super::*;
use crate::wifi::realtek::ax::tests::model::{Expect, Op, RegisterModel};
use alloc::{boxed::Box, vec::Vec};

const F: u32 = 0xFFFFF;
const MD: u32 = 0xFFFF_FFFF;

/// RF 0x18 of each path when the IQK starts.
const CFGCH: [u32; 2] = [0x1_0401, 0x1_0402];
/// RF 0x05 of each path when the IQK starts.
const RSV1: [u32; 2] = [0x1_0001, 0x1_0002];

/// An RTL8852B model for IQK: the mailbox and coex of `model()`, TXEN
/// 0x00FF, both paths in RX mode, RF 0x18 and 0x05 set, LOK codes in range
/// (RF 0x58 I/Q 0x10, RF 0x0A I/Q 0x20) and every NCTL one-shot done
/// (0xBFF8 = 0x55) and passed (`B_NCTL_RPT_FLG` clear).
fn iqk_model() -> RegisterModel {
    let mut m = model();
    m.set32(0xC348, 0x00FF);
    for p in 0..2u8 {
        m.set_rf(p, 0x00, 0x3_0000);
        m.set_rf(p, 0x05, RSV1[usize::from(p)]);
        m.set_rf(p, 0x18, CFGCH[usize::from(p)]);
        m.set_rf(p, 0x58, (0x10 << 15) | (0x10 << 10));
        m.set_rf(p, 0x0A, (0x20 << 14) | (0x20 << 4));
    }
    m.set32(0x1BFF8, 0x55);
    m
}

/// The START and the scheduler stop, then the resume and the STOP, on a
/// fresh model.
fn frame() -> (Vec<Op>, Vec<Op>) {
    let mut m = iqk_model();
    let mut regs = H2cReg::after_download();
    coex::rfk_notify_variant(&mut m, Variant::Rtl8852B, true).unwrap();
    assert_eq!(h2creg::stop_sch_tx(&mut m, &mut regs), Ok(0xFF));
    let head = m.mmio_rf_ops();
    h2creg::resume_sch_tx(&mut m, &mut regs, 0xFF).unwrap();
    coex::rfk_notify_variant(&mut m, Variant::Rtl8852B, false).unwrap();
    let all = m.mmio_rf_ops();
    (head.clone(), all[head.len()..].to_vec())
}

/// The direct RF window's BB offset of RF `addr` on path `p`.
fn direct(p: u8, addr: u32) -> u32 {
    [0xE000, 0xF000][usize::from(p)] + ((addr & 0xFF) << 2)
}

fn direct_write(want: &mut Expect, p: u8, addr: u32, mask: u32, v: u32) {
    want.bb(direct(p, addr), mask, v);
    want.delay(1);
}

/// `_iqk_check_cal` with the report done and passed.
fn check_cal(want: &mut Expect) {
    want.bb_read(0xBFF8);
    want.delay(200);
    want.bb_read(0x8008);
    want.bb(0x8010, 0xFF, 0);
    want.bb_read(0x8008);
}

/// `_iqk_one_shot` with command `cmd` (before its +1), `rfctm` the
/// `B_P0_RFCTM_EN` it sets first.
fn one_shot(want: &mut Expect, rfctm: u32, cmd: u32) {
    want.bb(0x5864, 1 << 29, rfctm);
    want.bb(0x8000, MD, cmd + 1);
    want.delay(1);
    check_cal(want);
    want.bb(0x5864, 1 << 29, 0);
}

/// The RF registers `_rfk_backup_rf_reg` reads, in order.
const RF_REGS: [u32; 11] = [
    0xDE, 0xDF, 0x8B, 0x90, 0x97, 0x85, 0x1E, 0x0, 0x2, 0x5, 0x1_0005,
];

fn rf_saved(p: u8, reg: u32) -> u32 {
    match reg {
        0x0 => 0x3_0000,
        0x5 => RSV1[usize::from(p)],
        _ => 0,
    }
}

/// `_doiqk(path p)` on `iqk_model()` at `chan`, from Linux's order
/// (rtw8852b_rfk.c:1596-1626), every K passing on its first try; `times`
/// is `iqk_times` after this path's count.
fn doiqk_ops(want: &mut Expect, p: u8, chan: &Chan, times: u32) {
    let po = u32::from(p) << 8;
    let g2 = chan.band == HwBand::G2;
    let sel = 1u32 << (4 + u32::from(p));
    // _iqk_get_ch_info.
    want.rf_read(p, 0x18);
    want.bb_read(0x035C);
    let sh = u32::from(p) * 16;
    want.bb(0x9FE0, 0xFF00_0000, 0x2A);
    want.bb(0x9FE4, 0xF << sh, chan.band as u32);
    want.bb(0x9FE4, 0xF0 << sh, 0);
    want.bb(0x9FE4, 0xFF00 << sh, u32::from(chan.channel));
    // _rfk_backup_bb_reg, _rfk_backup_rf_reg.
    for reg in [0x2344, 0x5800, 0x7800] {
        want.bb_read(reg);
    }
    for reg in RF_REGS {
        if reg & 0x1_0000 != 0 {
            want.bb_read(direct(p, reg));
        } else {
            want.rf_read(p, reg as u8);
        }
    }
    table(want, &SET_NONDBCC_PATH01);
    // _iqk_preset.
    want.bb(0x8104 + po, 1, 0);
    want.bb(0x8154 + po, 1 << 3, 0);
    want.rf_write(p, 0x05, 1, 0);
    direct_write(want, p, 0x1_0005, 1, 0);
    want.bb(0x8008, MD, 0x80);
    want.bb(0x8088, MD, 0x81FF_010A);
    want.bb_read(0x8154 + po);
    want.bb_read(0x8104 + po);
    // _iqk_txclk_setting.
    want.bb(0x12B8, 1 << 30, 1);
    want.bb(0x32B8, 1 << 30, 1);
    want.delay(1);
    want.bb(0x030C, 0xFF00_0000, 0x1F);
    want.delay(1);
    want.bb(0x030C, 0xFF00_0000, 0x13);
    want.bb(0x032C, 0xFFFF_0000, 0x0001);
    want.delay(1);
    want.bb(0x032C, 0xFFFF_0000, 0x0041);
    // LOK, first try: _lok_res_table with ibias 1.
    want.rf_write(p, 0xEF, F, 0x2);
    want.rf_write(p, 0x33, F, if g2 { 0 } else { 1 });
    want.rf_write(p, 0x3F, F, 0x1);
    want.rf_write(p, 0xEF, F, 0x0);
    want.rf_write(p, 0x7C, 1 << 5, 1);
    want.rf_read(p, 0x7C);
    // _iqk_txk_setting.
    if g2 {
        want.rf_write(p, 0x90, 0x300, 0);
        want.rf_write(p, 0x51, 1 << 19, 0);
        want.rf_write(p, 0x51, 1 << 11, 0);
        want.rf_write(p, 0x52, 1 << 11, 1);
        want.rf_write(p, 0x55, 0x1F, 0);
        want.rf_write(p, 0xEF, 1 << 2, 1);
        want.rf_write(p, 0x33, 0xFF, 0x00);
    } else {
        want.rf_write(p, 0x85, 0x3, 0);
        want.rf_write(p, 0x60, 0x7, 1);
        want.rf_write(p, 0x55, 0x1F, 0);
        want.rf_write(p, 0xEF, 1 << 2, 1);
        want.rf_write(p, 0x33, 0xFF, 0x80);
    }
    want.rf_write(p, 0x00, 0xF_FFF0, 0x403E);
    want.delay(1);
    // _iqk_lok.
    want.bb(0x802C, 0xFFF, 0x021);
    want.rf_write(p, 0x11, 0x3, 0);
    want.rf_write(p, 0x11, 0x70, if g2 { 6 } else { 4 });
    want.rf_write(p, 0x11, 0x1_F000, 0);
    want.bb(0x81CC + po, MD, 0x9);
    one_shot(want, 1, 0x108 | sel);
    want.rf_write(p, 0x11, 0x1_F000, 0x12);
    want.bb(0x81CC + po, MD, 0x24);
    one_shot(want, 1, 0x308 | sel);
    want.rf_write(p, 0x11, 0x1_F000, 0);
    want.bb(0x81CC + po, MD, 0x9);
    want.bb(0x802C, 0xFFF, 0x021);
    one_shot(want, 1, 0x208 | sel);
    want.rf_write(p, 0x11, 0x1_F000, 0x12);
    want.bb(0x81CC + po, MD, 0x24);
    one_shot(want, 1, 0x308 | sel);
    want.rf_read(p, 0x58);
    want.rf_read(p, 0x0A);
    // _txk_group_sel.
    let (track, itqt) = if g2 {
        ([0x4, 0x4, 0x6, 0x6], [0x09, 0x12, 0x1B, 0x24])
    } else {
        ([0x3, 0x3, 0x6, 0x6], [0x12, 0x12, 0x12, 0x1B])
    };
    let gain_bb = [0x08, 0x0E, 0x06, 0x0E];
    for gp in 0..4 {
        want.rf_write(p, 0x11, 0x3, 0);
        want.rf_write(p, 0x11, 0x70, track[gp]);
        want.rf_write(p, 0x11, 0x1_F000, gain_bb[gp]);
        want.bb(0x81CC + po, MD, itqt[gp]);
        want.bb(0x8154 + po, 1 << 8, 1);
        want.bb(0x8154 + po, 1 << 4, 1);
        want.bb(0x8154 + po, 1 << 2, 0);
        want.bb(0x8154 + po, 0x3, gp as u32);
        want.bb(0x8010, 0xFF, 0);
        one_shot(want, 0, 0x808 | sel);
        want.bb(0x9FE0, 1 << (8 + gp as u32 + u32::from(p) * 4), 0);
    }
    want.bb(0x8124 + po, 0xF00, 0x5);
    // _iqk_rxclk_setting below 80 MHz.
    want.bb(0x12B8, 1 << 30, 1);
    want.bb(0x32B8, 1 << 30, 1);
    want.delay(1);
    want.bb(0x030C, 0xFF00_0000, 0x0F);
    want.delay(1);
    want.bb(0x030C, 0xFF00_0000, 0x03);
    want.bb(0x032C, 0xFFFF_0000, 0xA001);
    want.delay(1);
    want.bb(0x032C, 0xFFFF_0000, 0xA041);
    want.bb(0x12A0, 0x7_0000, 1);
    want.bb(0x12A0, 1 << 19, 1);
    want.bb(0x32A0, 0x7_0000, 1);
    want.bb(0x32A0, 1 << 19, 1);
    want.bb(0x0700, 1 << 24, 1);
    want.bb(0x0700, 0x0600_0000, 0);
    // _iqk_rxk_setting.
    want.rf_write(p, 0x00, 0xF_0000, 0xC);
    want.rf_write(p, 0x20, if g2 { 1 << 8 } else { 1 << 7 }, 1);
    want.rf_read(p, 0x18);
    want.rf_write(p, 0x1F, F, CFGCH[usize::from(p)]);
    // _rxk_group_sel.
    for gp in 0..4 {
        if g2 {
            want.rf_write(p, 0x00, 0x3FF0, [0x212, 0x21C, 0x350, 0x360][gp]);
            want.rf_write(p, 0x83, 0x1_FC00, [0x00, 0x00, 0x28, 0x5F][gp]);
            want.rf_write(p, 0x83, 0x300, [0x3, 0x3, 0x2, 0x1][gp]);
        } else {
            want.rf_write(p, 0x00, 0x3FF0, [0x190, 0x198, 0x350, 0x352][gp]);
            want.rf_write(p, 0x8C, 0x7F, [0x0F, 0x0F, 0x3F, 0x7F][gp]);
            want.rf_write(p, 0x8C, 0x180, [0x3, 0x1, 0x0, 0x0][gp]);
        }
        want.bb(0x8154 + po, 1 << 8, 1);
        want.bb(0x8154 + po, 1 << 4, 0);
        want.bb(0x8154 + po, 0x7, gp as u32);
        one_shot(want, 1, 0xB08 | sel);
        want.bb(0x9FE0, 1 << (16 + gp as u32 + u32::from(p) * 4), 0);
    }
    want.rf_write(p, 0x20, 1 << 7, 0);
    want.bb(0x8124 + po, 0xF, 0x5);
    // _iqk_info_iqk.
    let s4 = u32::from(p) * 4;
    for bit in [1 << 0, 1 << 1, 1 << 2, 1 << 3] {
        want.bb(0x9FE0, bit << s4, 0);
    }
    for reg in [0x8124, 0x8138, 0x813C] {
        want.bb_read(reg + po);
    }
    want.bb(0x9FE8, 0xFF00, times);
    want.bb_read(0x9FE0);
    want.bb(0x9FE8, 0xFF_0000 << s4, 0);
    // _iqk_restore.
    want.bb(0x8138 + po, MD, 0x4000_0000);
    want.bb(0x813C + po, MD, 0x4000_0000);
    want.bb(0x8000, MD, 0xE19 + (u32::from(p) << 4));
    check_cal(want);
    want.bb(0x8010, 0xFF, 0);
    want.bb(0x8008, MD, 0);
    want.bb(0x8088, MD, 0x8000_0000);
    want.bb(0x8120, 1 << 28, 0);
    want.bb(0x8220, 1 << 28, 0);
    want.bb(0x8220, 1 << 16, 0);
    want.rf_write(p, 0xEF, 1 << 2, 0);
    want.rf_write(p, 0xEF, 1 << 2, 0);
    want.rf_write(p, 0x00, 0xF_0000, 0x3);
    want.rf_write(p, 0x05, 1, 1);
    direct_write(want, p, 0x1_0005, 1, 1);
    table(want, &RESTORE_NONDBCC_PATH01);
    // _rfk_restore_bb_reg, _rfk_restore_rf_reg: what the backups read.
    for reg in [0x2344, 0x5800, 0x7800] {
        want.bb(reg, MD, 0);
    }
    for reg in RF_REGS {
        if reg & 0x1_0000 != 0 {
            direct_write(want, p, reg, F, rf_saved(p, reg));
        } else {
            want.rf_write(p, reg as u8, F, rf_saved(p, reg));
        }
    }
}

/// `rtw8852b_iqk(PHY0)` on `chan`, every K passing.
fn iqk_ops(chan: &Chan) -> Vec<Op> {
    let (head, tail) = frame();
    let mut body = Expect::new();
    body.preset(0x1BFF8, 0x55);
    for p in 0..2 {
        body.rf_read(p, 0x00);
    }
    body.bb(0x9FE0, MD, 0);
    doiqk_ops(&mut body, 0, chan, 1);
    doiqk_ops(&mut body, 1, chan, 2);
    let mut want = head;
    want.extend(body.ops);
    want.extend(tail);
    want
}

#[test]
fn iqk_2g_matches_linux_sequence() {
    let chan = Chan::new20(HwBand::G2, 1).unwrap();
    let mut m = iqk_model();
    let mut regs = H2cReg::after_download();
    let mut state = Iqk::default();
    let report = iqk(&mut m, &mut regs, &mut state, &chan).unwrap();
    assert_eq!(report, IqkReport::default());
    assert_eq!(state.counts(), (2, 0));
    assert_eq!(m.mmio_rf_ops(), iqk_ops(&chan));
}

#[test]
fn iqk_5g_matches_linux_sequence() {
    let chan = Chan::new20(HwBand::G5, 36).unwrap();
    let mut m = iqk_model();
    let mut regs = H2cReg::after_download();
    let mut state = Iqk::default();
    let report = iqk(&mut m, &mut regs, &mut state, &chan).unwrap();
    assert_eq!(report, IqkReport::default());
    assert_eq!(m.mmio_rf_ops(), iqk_ops(&chan));
    // The counts go on from one IQK to the next, as Linux's do.
    let mut m = iqk_model();
    iqk(&mut m, &mut regs, &mut state, &chan).unwrap();
    assert_eq!(state.counts(), (4, 0));
    assert!(m.trace.contains(&Op::W32(0x19FE8, 4 << 8)));
}

#[test]
fn failed_ks_are_recorded_and_the_restore_takes_the_failure_cfir() {
    // Every one-shot reports a failure (B_NCTL_RPT_FLG reads set, whatever
    // the preset and the restore wrote).
    let chan = Chan::new20(HwBand::G2, 6).unwrap();
    let mut m = iqk_model();
    m.on_read(
        0x18008,
        Box::new(|m: &mut RegisterModel| m.get32(0x18008) | (1 << 26)),
    );
    let mut regs = H2cReg::after_download();
    let mut state = Iqk::default();
    let report = iqk(&mut m, &mut regs, &mut state, &chan).unwrap();
    for path in report.paths {
        assert!(path.tx_fail && path.rx_fail);
        assert!(path.lok_coarse_fail && path.lok_fine_fail);
        // The LOK verdict is _lok_finetune_check's codes, which are in range.
        assert!(!path.lok_fail);
    }
    assert_eq!(report.timeouts, 0);
    // Both paths count as failed.
    assert_eq!(state.counts(), (2, 2));
    for po in [0, 0x100] {
        assert!(m.trace.contains(&Op::W32(0x18138 + po, 0x4000_0002)));
        assert!(m.trace.contains(&Op::W32(0x1813C + po, 0x4000_0002)));
    }
    // The failure bits of every group of both paths, then each path's four
    // flags: everything below the version byte set.
    assert_eq!(m.get32(0x19FE0), 0x2AFF_FFFF);
}

#[test]
fn nctl_timeouts_are_counted_and_the_iqk_carries_on() {
    let chan = Chan::new20(HwBand::G2, 1).unwrap();
    let mut m = iqk_model();
    m.set32(0x1BFF8, 0);
    let mut regs = H2cReg::after_download();
    let mut state = Iqk::default();
    let report = iqk(&mut m, &mut regs, &mut state, &chan).unwrap();
    // Per path: 4 LOK one-shots, 4 TX, 4 RX and the restore's check.
    assert_eq!(report.timeouts, 2 * 13);
    assert!(report.paths.iter().all(|p| p.tx_fail && p.rx_fail));
    // A timed-out check reads no B_NCTL_RPT_FLG: only its debug read of
    // R_NCTL_RPT follows the 200 us wait. The preset's and the restore's
    // writes of R_NCTL_RPT read it too.
    let reads = m.trace.iter().filter(|op| **op == Op::R32(0x18008)).count();
    assert_eq!(reads, 2 * (13 + 2));
    // read_poll_timeout_atomic(.., 1, 8200, ..): 8193 samples each (each
    // 1 us wait and the 1 ns the loop itself counts).
    let polls = m.trace.iter().filter(|op| **op == Op::R32(0x1BFF8)).count();
    assert_eq!(polls, 2 * 13 * 8193);
}

#[test]
fn lok_retries_with_a_rising_ibias_up_to_three_times() {
    let chan = Chan::new20(HwBand::G2, 1).unwrap();
    let mut m = iqk_model();
    // Path A's LOK core code out of range: every try fails.
    m.set_rf(0, 0x58, 0x1 << 15);
    let mut regs = H2cReg::after_download();
    let mut state = Iqk::default();
    let report = iqk(&mut m, &mut regs, &mut state, &chan).unwrap();
    assert!(report.paths[0].lok_fail);
    assert!(!report.paths[1].lok_fail);
    let ibias = |p: u8| -> Vec<u32> {
        m.rf_ops()
            .into_iter()
            .filter_map(|op| match op {
                Op::RfW(q, 0x3F, F, v) if q == p => Some(v),
                _ => None,
            })
            .collect()
    };
    assert_eq!(ibias(0), [1, 2, 3]);
    assert_eq!(ibias(1), [1]);
}

#[test]
fn a_failed_scheduler_pause_is_kept_and_the_iqk_still_runs() {
    let chan = Chan::new20(HwBand::G2, 1).unwrap();
    let mut m = iqk_model();
    // The mailbox never empties: the pause and the resume both time out.
    m.set32(0x8160, 0x1);
    let mut regs = H2cReg::after_download();
    let mut state = Iqk::default();
    let report = iqk(&mut m, &mut regs, &mut state, &chan).unwrap();
    assert!(matches!(report.sch.error, Some(AxError::Timeout { .. })));
    assert_eq!(state.counts(), (2, 0));
    let restores = m
        .trace
        .iter()
        .filter(|op| matches!(op, Op::W32(0x18000, 0xE19 | 0xE29)))
        .count();
    assert_eq!(restores, 2);
}

#[test]
fn tables_are_linux_tables() {
    // Spot checks against rtw8852b_rfk.c:121-175.
    assert!(matches!(
        SET_NONDBCC_PATH01[0],
        Wm(0x20FC, 0xFFFF_0000, 0x0303)
    ));
    assert!(matches!(
        SET_NONDBCC_PATH01[12],
        Wm(0x2008, 0x01FF_FFFF, 0x1FF_FFFF)
    ));
    assert!(matches!(
        SET_NONDBCC_PATH01[31],
        Wm(0x20FC, 0xFFFF_0000, 0x3333)
    ));
    assert!(matches!(RESTORE_NONDBCC_PATH01[8], Wm(0x0C70, 0x1F, 0x03)));
    assert!(matches!(
        RESTORE_NONDBCC_PATH01[17],
        Wm(0x2344, 0x8000_0000, 0x0)
    ));
    assert_eq!(G_ITQT, [0x09, 0x12, 0x1B, 0x24]);
    assert_eq!(A_IDXRXGAIN, [0x190, 0x198, 0x350, 0x352]);
}
