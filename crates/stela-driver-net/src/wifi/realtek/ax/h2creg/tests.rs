// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2019-2020  Realtek Corporation
use super::*;
use crate::wifi::realtek::ax::tests::model::{Op, RegisterModel};
use alloc::{boxed::Box, vec, vec::Vec};

/// A model with the CMAC on, `R_AX_CTN_TXEN` at `txen`, and a firmware
/// that answers every trigger at once with `reply` in C2HREG_DATA0.
fn model(txen: u16, reply: u32) -> RegisterModel {
    let mut m = RegisterModel::new();
    m.set32(0xC000, 0x4000_0000);
    m.set32(0xC348, u32::from(txen));
    m.set32(0x01F4, 0xAB00_5A00);
    m.on_read(
        0x8164,
        Box::new(move |m: &mut RegisterModel| {
            if m.get32(0x8160) & 0xFF != 0 {
                m.set32(0x8150, reply);
                1
            } else {
                m.get32(0x8164)
            }
        }),
    );
    m
}

/// One SCH_TX_EN exchange at counter `n` with `tx_en`: the mailbox check,
/// the four words, the H2C counter, the trigger, the reply wait, the reply,
/// the clear and the C2H counter.
fn exchange_ops(n: u8, tx_en: u16, udm1: u8) -> Vec<Op> {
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

#[test]
fn stop_then_resume_match_linux_sequence() {
    let mut m = model(0x1234, 0x0104);
    let mut regs = H2cReg::after_download();
    assert_eq!(stop_sch_tx(&mut m, &mut regs), Ok(0x1234));
    // The firmware's own end: it empties the mailbox before the next one.
    m.set32(0x8160, 0);
    assert_eq!(resume_sch_tx(&mut m, &mut regs, 0x1234), Ok(()));
    let mut want = vec![Op::R16(0xC348)];
    want.extend(exchange_ops(1, 0, 0x5A));
    want.extend(exchange_ops(2, 0x1234, 0x11));
    assert_eq!(m.trace, want);
    assert_eq!(regs, H2cReg { h2c: 2, c2h: 2 });
}

#[test]
fn a_full_mailbox_fails_after_5_ms_with_nothing_written() {
    let mut m = model(0, 0x0104);
    m.set32(0x8160, 1);
    let mut regs = H2cReg::after_download();
    assert_eq!(
        stop_sch_tx(&mut m, &mut regs),
        Err(AxError::Timeout {
            register: 0x8160,
            mask: 0xFF
        })
    );
    assert!(
        m.writes().iter().all(|op| matches!(op, Op::Delay(1000))),
        "{:?}",
        m.writes()
    );
    assert_eq!(regs, H2cReg::after_download());
}

#[test]
fn a_missing_reply_fails_after_the_h2c_counter_moved() {
    let mut m = RegisterModel::new();
    m.set32(0xC000, 0x4000_0000);
    let mut regs = H2cReg::after_download();
    assert_eq!(
        stop_sch_tx(&mut m, &mut regs),
        Err(AxError::Timeout {
            register: 0x8164,
            mask: 0xFF
        })
    );
    assert_eq!(regs, H2cReg { h2c: 1, c2h: 0 });
    assert!(m.trace.contains(&Op::W8(0x8160, 1)));
}

#[test]
fn another_reply_or_a_disabled_cmac_fails() {
    // A PHY_CAP reply (3) where TX_PAUSE_RPT (4) is due.
    let mut m = model(0, 0x0103);
    let mut regs = H2cReg::after_download();
    assert_eq!(
        stop_sch_tx(&mut m, &mut regs),
        Err(AxError::Mac(
            "the firmware answered SCH_TX_EN with another C2H register message"
        ))
    );
    assert_eq!(regs, H2cReg { h2c: 1, c2h: 1 });
    // The CMAC off: R_AX_CTN_TXEN is read, nothing is sent.
    let mut m = model(0, 0x0104);
    m.set32(0xC000, 0);
    let mut regs = H2cReg::after_download();
    assert_eq!(
        stop_sch_tx(&mut m, &mut regs),
        Err(AxError::Mac("CMAC function is not enabled"))
    );
    assert_eq!(m.trace, [Op::R16(0xC348), Op::R32(0xC000)]);
}

#[test]
fn counters_wrap_in_their_four_bits() {
    let mut m = model(0, 0x0104);
    let mut regs = H2cReg { h2c: 15, c2h: 15 };
    assert_eq!(resume_sch_tx(&mut m, &mut regs, 7), Ok(()));
    assert_eq!(regs, H2cReg { h2c: 16, c2h: 16 });
    // 16 lands as 0 in both nibbles: 0x5A becomes 0x50, then 0x00.
    assert!(m.trace.contains(&Op::W8(0x01F5, 0x50)));
    assert_eq!((m.get32(0x01F4) >> 8) & 0xFF, 0x00);
}
