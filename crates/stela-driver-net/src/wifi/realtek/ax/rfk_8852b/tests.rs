// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2019-2020  Realtek Corporation
use super::*;
use crate::wifi::realtek::ax::tests::model::{Expect, Op, RegisterModel};
use alloc::{boxed::Box, vec::Vec};

const F: u32 = 0xFFFFF;

/// An RTL8852B model: SWSI, the CMAC on, an LTE window that is always
/// ready (for the coex RFK notify) and a firmware that empties the H2C
/// mailbox and answers TX_PAUSE_RPT at every trigger.
pub(super) fn model() -> RegisterModel {
    let mut m = RegisterModel::new();
    m.emulate_rf();
    m.set32(0xC000, 0x4000_0000);
    m.on_read(0xDAF3, Box::new(|_| 0x20));
    m.on_read(
        0x8164,
        Box::new(|m: &mut RegisterModel| {
            if m.get32(0x8160) & 0xFF != 0 {
                m.set32(0x8160, 0);
                m.set32(0x8150, 0x0104);
                1
            } else {
                m.get32(0x8164)
            }
        }),
    );
    m
}

/// Only the decoded SWSI accesses.
pub(super) fn rf_only(m: &RegisterModel) -> Vec<Op> {
    m.rf_ops()
        .into_iter()
        .filter(|op| matches!(op, Op::RfW(..) | Op::RfR(..)))
        .collect()
}

pub(super) fn table(want: &mut Expect, steps: &[Step]) {
    for &step in steps {
        match step {
            Wm(addr, mask, v) => want.bb(addr, mask, v),
            Wrf(path, addr, mask, v) => {
                let p = if path == RfPath::A { 0 } else { 1 };
                want.rf_write(p, addr as u8, mask, v)
            }
            Delay(us) => want.delay(us),
        }
    }
}

#[test]
fn dpk_init_moves_a_large_backoff_to_the_bb() {
    // OFDM backoff 20 and TX scale 24: 44.
    let mut m = RegisterModel::new();
    m.set32(0x144A0, (20 << 12) | 24);
    m.set32(0x181BC, 0xFF80_0000);
    assert_eq!(dpk_init(&mut m), Ok(true));
    assert_eq!(
        m.trace,
        [
            Op::R32(0x144A0),
            Op::R32(0x144A0),
            Op::R32(0x181BC),
            Op::W32(0x181BC, 0xFFFF_7F7F),
            Op::R32(0x182BC),
            Op::W32(0x182BC, 0x007F_7F7F),
        ]
    );
    // 43: only the two reads.
    let mut m = RegisterModel::new();
    m.set32(0x144A0, (20 << 12) | 23);
    assert_eq!(dpk_init(&mut m), Ok(false));
    assert_eq!(m.trace, [Op::R32(0x144A0), Op::R32(0x144A0)]);
}

/// A model whose RF 0x05 holds 0x12345 on both paths, whose RF 0x1C has b3
/// set when `done`, and whose RF 0x1B reads `0x3C00 | stored`.
fn rck_model(done: bool) -> RegisterModel {
    let mut m = model();
    for p in 0..2u8 {
        m.set_rf(p, 0x05, 0x12345);
        m.set_rf(p, 0x1C, if done { 0x8 } else { 0 });
        m.on_rf_read(p, 0x1B, Box::new(move |m| 0x3C00 | m.get_rf(p, 0x1B)));
    }
    m
}

#[test]
fn rck_matches_linux_sequence() {
    let mut m = rck_model(true);
    assert_eq!(rck(&mut m), Ok(([0x0F, 0x0F], [false, false])));
    let mut want = Vec::new();
    for p in 0..2u8 {
        want.extend([
            Op::RfR(p, 0x05),
            Op::RfW(p, 0x05, 0x1, 0),
            Op::RfW(p, 0x00, 0xF0000, 0x30000),
            Op::RfR(p, 0x00),
            Op::RfW(p, 0x1B, F, 0x240),
            Op::RfR(p, 0x1C),
            Op::RfR(p, 0x1B),
            Op::RfW(p, 0x1B, F, 0x0F),
            Op::RfW(p, 0x05, F, 0x12345),
            // One debug read-back, where the RTL8852C has two.
            Op::RfR(p, 0x1B),
        ]);
    }
    assert_eq!(rf_only(&m), want);
}

#[test]
fn rck_timeout_takes_16_samples_and_carries_on() {
    let mut m = rck_model(false);
    assert_eq!(rck(&mut m), Ok(([0x0F, 0x0F], [true, true])));
    let ops = rf_only(&m);
    // read_poll_timeout_atomic(.., 2, 30, ..): 16 samples on each path.
    assert_eq!(ops.iter().filter(|op| **op == Op::RfR(0, 0x1C)).count(), 16);
    assert_eq!(ops.iter().filter(|op| **op == Op::RfR(1, 0x1C)).count(), 16);
    assert!(ops.contains(&Op::RfW(1, 0x05, F, 0x12345)));
}

/// The DACK model: RF 0x00 of both paths, DRCK done with code 0x0D, each
/// ADDCK done with its results, and the DACK done bits.
fn dack_model() -> (RegisterModel, Expect) {
    let mut m = model();
    m.set_rf(0, 0x00, 0x1_2345);
    m.set_rf(1, 0x00, 0x2_3456);
    let mut want = Expect::new();
    for (reg, v) in [
        // R_DRCK_RS: LPS 0x0D, done.
        (0x1C0D0, (0x0D << 15) | 0x8),
        // R_ADDCKR0: A0 0x201, A1 0x1FF (b0 done).
        (0x1C0FC, (0x201 << 10) | 0x1FF),
        // R_ADDCKR1: A0 0x200, A1 0x3C1.
        (0x1C1FC, (0x200 << 10) | 0x3C1),
        // S0: MSBK done in both, DADCK done in both.
        (0x1C040, 1 << 31),
        (0x1C064, 1 << 31),
        (0x1C05C, 1 << 2),
        (0x1C080, 1 << 2),
        // S1: MSBK done in the first (the second is never read), DADCK
        // done only in the second.
        (0x1C140, 1 << 31),
        (0x1C180, 1 << 2),
    ] {
        m.set32(reg, v);
        want.preset(reg, v);
    }
    (m, want)
}

/// The coex RFK START and STOP on a fresh model, as `rfk_notify_variant`
/// writes them (their own trace is pinned in `coex`).
pub(super) fn notify_ops() -> (Vec<Op>, Vec<Op>) {
    let mut m = model();
    coex::rfk_notify_variant(&mut m, Variant::Rtl8852B, true).unwrap();
    let start = m.mmio_rf_ops();
    coex::rfk_notify_variant(&mut m, Variant::Rtl8852B, false).unwrap();
    let all = m.mmio_rf_ops();
    (start.clone(), all[start.len()..].to_vec())
}

/// `_check_addc` for side `s`, from rtw8852b_rfk.c:488-509.
fn check_addc_ops(want: &mut Expect, s: usize) {
    table(want, if s == 0 { &CHECK_ADDC_A } else { &CHECK_ADDC_B });
    for _ in 0..100 {
        want.bb_read(0x1730);
    }
}

/// `_addck` side `s` (rtw8852b_rfk.c:511-586), from the trigger set-up to
/// the debug mode off.
fn addck_side_ops(want: &mut Expect, s: usize) {
    let dbg = [0x12B8, 0x32B8][s];
    let dly = [0xC0D4, 0xC1D4][s];
    let addck = [0xC0F4, 0xC1F4][s];
    want.bb(dbg, 1 << 30, 1);
    want.bb(0x032C, 1 << 30, 0);
    want.bb(0x032C, 1 << 22, 0);
    want.bb(0x032C, 1 << 22, 1);
    want.bb(0x030C, 0x0F00_0000, 0xF);
    want.bb(0x032C, 1 << 16, 0);
    want.bb(dly, 1 << 1, 1);
    want.bb(0x030C, 0x0F00_0000, 0x3);
    check_addc_ops(want, s);
    want.bb(addck, 1 << 11, 1);
    want.bb(addck, 1 << 11, 0);
    want.delay(1);
    want.bb(addck, 0x300, 1);
    want.bb_read([0xC0FC, 0xC1FC][s]);
    check_addc_ops(want, s);
    want.bb(dly, 1 << 1, 0);
    want.bb(0x032C, 1 << 16, 1);
    want.bb(0x030C, 0x0F00_0000, 0xC);
    want.bb(0x032C, 1 << 30, 1);
    want.bb(dbg, 1 << 30, 0);
}

/// `_dack_backup_s0`/`_s1` (rtw8852b_rfk.c:434-486).
fn backup_ops(want: &mut Expect, s: usize) {
    let dbg = [0x12B8, 0x32B8][s];
    let (sel, msbk) = if s == 0 {
        ([0xC000, 0xC020], [0xC05C, 0xC080])
    } else {
        ([0xC100, 0xC120], [0xC15C, 0xC180])
    };
    want.bb(dbg, 1 << 30, 1);
    for i in 0..16 {
        want.bb(sel[0], 0x1E, i);
        want.bb_read(msbk[0]);
        want.bb(sel[1], 0x1E, i);
        want.bb_read(msbk[1]);
    }
    let base = [0xC000, 0xC100][s];
    for reg in [0x48, 0x6C, 0x60, 0x84] {
        want.bb_read(base + reg);
    }
    want.bb(dbg, 1 << 30, 0);
}

/// `_dac_cal` (rtw8852b_rfk.c:756-790) on `dack_model`, between the coex
/// notifies.
fn dac_cal_ops(want: &mut Expect) {
    want.rf_read(0, 0x00);
    want.rf_read(1, 0x00);
    // _afe_init.
    want.write(0x8040, 0xF);
    table(want, &AFE_INIT);
    // _drck.
    want.bb(0xC0CC, 1 << 6, 1);
    want.bb_read(0xC0D0);
    want.bb(0xC0CC, 1 << 6, 0);
    want.bb(0xC094, 1 << 9, 1);
    want.delay(1);
    want.bb(0xC094, 1 << 9, 0);
    want.bb_read(0xC0D0);
    want.bb(0xC0CC, 1 << 9, 0);
    want.bb(0xC0CC, 0x1F, 0x0D);
    want.bb_read(0xC0CC);
    for p in 0..2 {
        want.rf_write(p, 0x05, 1, 0);
    }
    for p in 0..2 {
        want.rf_write(p, 0x00, F, 0x337E1);
    }
    // _addck.
    want.bb(0xC0F4, 0x30, 0);
    want.bb(0xC1D4, 0x30, 0);
    addck_side_ops(want, 0);
    addck_side_ops(want, 1);
    // _addck_backup, _addck_reload.
    want.bb(0xC0F4, 0x300, 0);
    want.bb_read(0xC0FC);
    want.bb_read(0xC0FC);
    want.bb(0xC1F4, 0x300, 0);
    want.bb_read(0xC1FC);
    want.bb_read(0xC1FC);
    want.bb(0xC0F0, 0x03FF_0000, 0x201);
    want.bb(0xC0F4, 0xF, 0x1FF >> 6);
    want.bb(0xC0F0, 0xFC00_0000, 0x1FF & 0x3F);
    want.bb(0xC0F4, 0x30, 3);
    want.bb(0xC1F0, 0x03FF_0000, 0x200);
    want.bb(0xC1F4, 0xF, 0x3C1 >> 6);
    want.bb(0xC1F0, 0xFC00_0000, 0x3C1 & 0x3F);
    want.bb(0xC1F4, 0x30, 3);
    for p in 0..2 {
        want.rf_write(p, 0x01, F, 0);
    }
    // _dack_s0.
    table(want, &DACK_S0_1);
    want.bb_read(0xC040);
    want.bb_read(0xC064);
    table(want, &DACK_S0_2);
    want.bb_read(0xC05C);
    want.bb_read(0xC080);
    table(want, &DACK_S0_3);
    backup_ops(want, 0);
    // _dack_s1: the && check stops at a set first bit.
    table(want, &DACK_S1_1);
    want.bb_read(0xC140);
    table(want, &DACK_S1_2);
    want.bb_read(0xC15C);
    want.bb_read(0xC180);
    table(want, &DACK_S1_3);
    table(want, &CHECK_DADC_EN_B);
    check_addc_ops(want, 1);
    table(want, &CHECK_DADC_DIS_B);
    backup_ops(want, 1);
    want.rf_write(0, 0x00, F, 0x1_2345);
    want.rf_write(1, 0x00, F, 0x2_3456);
    for p in 0..2 {
        want.rf_write(p, 0x05, 1, 1);
    }
}

#[test]
fn dack_matches_linux_sequence() {
    let (mut m, mut body) = dack_model();
    let got = dack(&mut m).unwrap();
    assert_eq!(
        got,
        Dack {
            drck: 0x0D,
            drck_timed_out: false,
            addck: [(0x201, 0x1FF), (0x200, 0x3C1)],
            addck_timed_out: [false; 2],
            dack_timed_out: [false; 2],
        }
    );
    dac_cal_ops(&mut body);
    let (start, stop) = notify_ops();
    let mut want = start;
    want.extend(body.ops);
    want.extend(stop);
    assert_eq!(m.mmio_rf_ops(), want);
}

#[test]
fn dack_tables_are_linux_tables() {
    // Spot checks against rtw8852b_rfk_table.c, entry by entry.
    assert!(matches!(AFE_INIT[0], Wm(0xC0D4, 0xFFFF_FFFF, 0x4486_888C)));
    assert!(matches!(AFE_INIT[9], Wm(0xC1E4, 0xFFFF_FFFF, 0x0000_272B)));
    assert!(matches!(CHECK_ADDC_B[5], Wm(0x20F0, 0xC0, 0x3)));
    assert!(matches!(DACK_S0_1[9], Wm(0xC004, 0x3FF0_0000, 0x30)));
    assert!(matches!(DACK_S0_1[17], Delay(1)));
    assert!(matches!(DACK_S1_2[3], Delay(1)));
    assert!(matches!(DACK_S1_3[4], Wm(0x32A0, 0x7000, 0x7)));
    assert!(matches!(
        CHECK_DADC_EN_B[6],
        Wrf(RfPath::B, 0x8F, 0x2000, 0x1)
    ));
    assert!(matches!(CHECK_DADC_DIS_B[3], Wm(0x032C, 0x1_0000, 0x1)));
}

#[test]
fn dack_timeouts_are_recorded_per_side_and_everything_runs() {
    // S0's MSBK never done; S1's DADCK never done (both bits clear, the &&
    // check).
    let (mut m, _) = dack_model();
    m.set32(0x1C040, 0);
    m.set32(0x1C180, 0);
    let got = dack(&mut m).unwrap();
    assert_eq!(got.dack_timed_out, [true, true]);
    assert!(!got.drck_timed_out);
    // The STOP still ran, after RF 0x05 b0 was set back on path B.
    let ops = m.mmio_rf_ops();
    let (_, stop) = notify_ops();
    assert_eq!(ops[ops.len() - stop.len()..], stop[..]);
    assert!(ops.contains(&Op::RfW(1, 0x05, 0x1, 0x1)));
    // A DRCK, ADDCK S1 and S0 DADCK that never finish.
    let (mut m, _) = dack_model();
    m.set32(0x1C0D0, 0x0D << 15);
    m.set32(0x1C1FC, 0x200 << 10);
    m.set32(0x1C05C, 0);
    let got = dack(&mut m).unwrap();
    assert!(got.drck_timed_out);
    assert_eq!(got.addck_timed_out, [false, true]);
    assert_eq!(got.dack_timed_out, [true, false]);
    assert_eq!(got.drck, 0x0D);
}

#[test]
fn dack_swsi_stuck_fails_after_the_coex_start() {
    let (mut m, _) = dack_model();
    m.swsi_status = 1 << 24;
    assert!(matches!(
        dack(&mut m),
        Err(AxError::Timeout {
            register: 0x1174C,
            ..
        })
    ));
    let (start, _) = notify_ops();
    let ops = m.mmio_rf_ops();
    assert_eq!(ops[..start.len()], start[..]);
}

/// The RX DCK model: RF 0x00 in RX mode on both paths, RF 0x05 and RF 0x92
/// with `RR_DCK_FINE` set, `R_AX_CTN_TXEN` 0x00FF.
fn rx_dck_model() -> RegisterModel {
    let mut m = model();
    m.set32(0xC348, 0x00FF);
    for p in 0..2u8 {
        m.set_rf(p, 0x00, 0x3_0000);
        m.set_rf(p, 0x05, 0x1_0001 + u32::from(p));
        m.set_rf(p, 0x92, 0x2);
    }
    m
}

/// The trace of the START, the scheduler stop, the resume with `tx_en` and
/// the STOP on a fresh model, split after the stop.
fn rx_dck_frame(tx_en: u16) -> (Vec<Op>, Vec<Op>) {
    let mut m = rx_dck_model();
    let mut regs = H2cReg::after_download();
    coex::rfk_notify_variant(&mut m, Variant::Rtl8852B, true).unwrap();
    assert_eq!(h2creg::stop_sch_tx(&mut m, &mut regs), Ok(tx_en));
    let head = m.mmio_rf_ops();
    h2creg::resume_sch_tx(&mut m, &mut regs, tx_en).unwrap();
    coex::rfk_notify_variant(&mut m, Variant::Rtl8852B, false).unwrap();
    let all = m.mmio_rf_ops();
    (head.clone(), all[head.len()..].to_vec())
}

#[test]
fn rx_dck_matches_linux_sequence() {
    let mut m = rx_dck_model();
    let mut regs = H2cReg::after_download();
    assert_eq!(rx_dck(&mut m, &mut regs), Ok([false, false]));
    // The stop and the resume each sent one message and read one reply.
    assert_eq!(regs, {
        let mut r = H2cReg::after_download();
        let mut n = rx_dck_model();
        h2creg::stop_sch_tx(&mut n, &mut r).unwrap();
        h2creg::resume_sch_tx(&mut n, &mut r, 0xFF).unwrap();
        r
    });
    let mut body = Expect::new();
    // _wait_rx_mode: one sample per path.
    body.rf_read(0, 0x00);
    body.rf_read(1, 0x00);
    for p in 0..2u8 {
        body.rf_read(p, 0x05);
        body.rf_read(p, 0x92);
        body.rf_write(p, 0x05, 0x1, 0);
        body.rf_write(p, 0x92, 0x2, 0);
        body.rf_write(p, 0x00, 0xF_0000, 0x3);
        // _set_rx_dck.
        body.rf_write(p, 0x93, 0xF, 0);
        body.rf_write(p, 0x92, 0x1, 0);
        body.rf_write(p, 0x92, 0x1, 1);
        body.delay(1000);
        body.rf_write(p, 0x92, 0x2, 1);
        body.rf_write(p, 0x05, F, 0x1_0001 + u32::from(p));
    }
    let (head, tail) = rx_dck_frame(0xFF);
    let mut want = head;
    want.extend(body.ops);
    want.extend(tail);
    assert_eq!(m.mmio_rf_ops(), want);
    // The resume restored TXEN 0x00FF: word 0 carries it in [31:16].
    assert!(m.trace.contains(&Op::W32(0x8140, 0x00FF_0205)));
}

#[test]
fn rx_dck_waits_for_tx_mode_to_end_and_records_the_timeout() {
    let mut m = rx_dck_model();
    // Path B stays in TX mode (2).
    m.set_rf(1, 0x00, 0x2_0000);
    let mut regs = H2cReg::after_download();
    assert_eq!(rx_dck(&mut m, &mut regs), Ok([false, true]));
    // read_poll_timeout_atomic(.., 2, 5000, ..): 2500 samples, each
    // 2 us and 1 ns of Linux's budget.
    let samples = rf_only(&m)
        .iter()
        .filter(|op| **op == Op::RfR(1, 0x00))
        .count();
    assert_eq!(samples, 2500);
    // Path B's RX DCK still ran.
    assert!(m.trace.contains(&Op::RfW(1, 0x93, 0xF, 0)));
}

#[test]
fn rx_dck_fails_when_the_firmware_does_not_pause_tx() {
    let mut m = rx_dck_model();
    // A reply of another kind (PHY_CAP).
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
    let mut regs = H2cReg::after_download();
    assert_eq!(
        rx_dck(&mut m, &mut regs),
        Err(AxError::Mac(
            "the firmware answered SCH_TX_EN with another C2H register message"
        ))
    );
    // Nothing of the RX DCK ran.
    assert!(!rf_only(&m).iter().any(|op| matches!(op, Op::RfR(_, 0x00))));
}

#[test]
fn rx_dck_without_tx_paused_never_reads_rf() {
    // The CMAC off: the START's grant already refuses it, so neither the
    // scheduler nor the RF is touched.
    let mut m = rx_dck_model();
    m.set32(0xC000, 0);
    let mut regs = H2cReg::after_download();
    assert_eq!(
        rx_dck(&mut m, &mut regs),
        Err(AxError::Mac("CMAC function is not enabled"))
    );
    assert!(rf_only(&m).is_empty());
    assert!(!m.trace.contains(&Op::R16(0xC348)));
    assert_eq!(regs, H2cReg::after_download());
}

#[test]
fn rx_dck_samples_once_per_path_before_any_write() {
    let mut m = rx_dck_model();
    let mut regs = H2cReg::after_download();
    rx_dck(&mut m, &mut regs).unwrap();
    let ops = rf_only(&m);
    assert_eq!(
        ops[..3],
        [Op::RfR(0, 0x00), Op::RfR(1, 0x00), Op::RfR(0, 0x05)]
    );
    // RR_DCK_LV is left high on both paths, as Linux leaves it.
    assert_eq!(m.get_rf(0, 0x92) & 0x3, 0x3);
    assert_eq!(m.get_rf(1, 0x92) & 0x3, 0x3);
}

/// The per-channel state `rtw8852b_rfk_init` leaves, with an unprogrammed
/// efuse's TSSI data and Linux's built-in tracking table.
fn rfk_state() -> Rfk8852b {
    use crate::wifi::realtek::ax::efuse::RxGain;
    let gain = TssiGain {
        rx_gain: RxGain {
            valid: false,
            offset: [[0; 13]; 2],
        },
        gain_comp: None,
        bases: [0, 0],
    };
    let tssi = Tssi::new(TssiEfuse::default(), TxpwrTrk::built_in(), gain);
    Rfk8852b::new(false, tssi, 1)
}

/// `model()` with the NCTL one-shots done (0xBFF8 = 0x55).
fn channel_model() -> RegisterModel {
    let mut m = model();
    m.set32(0x1BFF8, 0x55);
    m
}

#[test]
fn rx_dck_channel_outside_tssi_mode_is_the_init_rx_dck() {
    let mut init = model();
    let mut regs = H2cReg::after_download();
    rx_dck(&mut init, &mut regs).unwrap();
    let mut chan = model();
    let mut regs = H2cReg::after_download();
    let got = rx_dck_channel(&mut chan, &mut regs, [false; 2]).unwrap();
    assert_eq!(got, RxDckChannel::default());
    assert_eq!(chan.trace, init.trace);
}

#[test]
fn rx_dck_channel_holds_each_tssi_path_s_tracking() {
    let mut m = model();
    let mut regs = H2cReg::after_download();
    rx_dck_channel(&mut m, &mut regs, [true, true]).unwrap();
    let ops = m.mmio_rf_ops();
    for (p, trk) in [(0u8, 0x15818u32), (1, 0x17818)] {
        // Right after the RR_DCK_FINE read: the tracking on.
        let at = ops.iter().position(|op| *op == Op::RfR(p, 0x92)).unwrap();
        assert_eq!(ops[at + 2..at + 4], [Op::R32(trk), Op::W32(trk, 1 << 30)]);
        // Right after RF 0x05 is restored: the tracking off.
        let at = ops
            .iter()
            .rposition(|op| matches!(op, Op::RfW(q, 0x05, 0xFFFFF, _) if *q == p))
            .unwrap();
        assert_eq!(ops[at + 1..at + 3], [Op::R32(trk), Op::W32(trk, 0)]);
    }
}

#[test]
fn band_switched_runs_the_tssi_scan_on_the_first_switch_and_band_changes() {
    let g1 = Chan::new20(HwBand::G2, 1).unwrap();
    let mut m = channel_model();
    let mut state = rfk_state();
    band_switched(&mut m, &mut state, &g1);
    let mut direct = channel_model();
    let mut tssi = rfk_state().tssi;
    tssi::tssi_scan(&mut direct, &mut tssi, &g1).unwrap();
    assert_eq!(m.trace, direct.trace);
    assert_eq!(state.tssi_mode(), [true, true]);
    // The same band again: nothing.
    let n = m.trace.len();
    band_switched(&mut m, &mut state, &Chan::new20(HwBand::G2, 11).unwrap());
    assert_eq!(m.trace.len(), n);
    // 5 GHz: the scan again.
    band_switched(&mut m, &mut state, &Chan::new20(HwBand::G5, 36).unwrap());
    assert!(m.trace.len() > n);
    assert_eq!(state.tssi_error, None);
}

#[test]
fn rfk_channel_runs_rx_dck_iqk_tssi_then_dpk_in_tssi_mode() {
    let chan = Chan::new20(HwBand::G2, 6).unwrap();
    let mut m = channel_model();
    let mut state = rfk_state();
    band_switched(&mut m, &mut state, &chan);
    let mut regs = H2cReg::after_download();
    let got = rfk_channel(&mut m, &mut regs, &mut state, &chan).unwrap();
    assert_eq!(got.channel, 6);

    // The same four calls, one after the other, on the same start.
    let mut want = channel_model();
    let mut s = rfk_state();
    band_switched(&mut want, &mut s, &chan);
    let mut r = H2cReg::after_download();
    let mode = s.tssi_mode();
    assert_eq!(mode, [true, true]);
    let rx_dck = rx_dck_channel(&mut want, &mut r, mode).unwrap();
    let iqk = iqk::iqk(&mut want, &mut r, &mut s.iqk, &chan).unwrap();
    let tssi = tssi::tssi(&mut want, &mut r, &mut s.tssi, &chan).unwrap();
    let dpk = dpk::dpk(&mut want, &mut r, &mut s.dpk, &chan, 1, s.tssi.mode()).unwrap();
    assert_eq!(m.trace, want.trace);
    assert_eq!(
        got,
        ChannelRfk {
            channel: 6,
            rx_dck,
            iqk,
            tssi,
            dpk,
        }
    );
    assert_eq!(regs, r);
    assert_eq!(state.iqk.counts(), (2, 0));
}

#[test]
fn a_failed_register_access_is_kept_and_the_coex_released() {
    let chan = Chan::new20(HwBand::G2, 1).unwrap();
    let mut m = channel_model();
    // `_iqk_init`'s read of R_IQKINF fails, after the RX DCK ran.
    m.fail_reads_of(0x19FE0);
    let mut state = rfk_state();
    let mut regs = H2cReg::after_download();
    rfk_channel_kept(&mut m, &mut regs, &mut state, &chan);
    assert_eq!(
        state.last,
        Some(Err(crate::wifi::realtek::ax::tests::model::READ_FAILED))
    );
    // The coex RFK STOP closes the trace.
    let (_, stop) = notify_ops();
    let ops = m.mmio_rf_ops();
    assert_eq!(ops[ops.len() - stop.len()..], stop[..]);
}
