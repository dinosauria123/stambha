extern crate std;
use super::*;
use crate::wifi::realtek::ax::tests::model::{Op, RegisterModel};
use alloc::{boxed::Box, format, vec::Vec};

fn without_delays(ops: Vec<Op>) -> Vec<Op> {
    ops.into_iter()
        .filter(|op| !matches!(op, Op::Delay(_)))
        .collect()
}

/// The XTAL SI command bit (0x0270 bit 31) self-clears, as the hardware's does.
fn settled() -> RegisterModel {
    let mut m = RegisterModel::new();
    m.on_read(
        0x0270,
        Box::new(|m: &mut RegisterModel| m.get32(0x0270) & 0x7FFF_FFFF),
    );
    m
}

#[test]
fn enable_bb_rf_matches_linux_sequence() {
    let mut m = settled();
    m.set32(0x0002, 0);
    m.set32(0x02F0, 0x0002_0000);
    m.set32(0x0444, 0xFFFF_FFFF);
    enable_bb_rf(&mut m).unwrap();
    assert_eq!(
        without_delays(m.writes()),
        vec![
            Op::W8(0x0002, 0x03),
            Op::W32(0x02F0, 0x0002_0000),
            Op::W32(0x02F0, 0),
            Op::W32(0x02F0, 0x0002_0000),
            Op::W32(0x0444, 0xFFBF_FFFF),
            Op::W32(0x0444, 0xFDBF_FFFF),
            Op::W32(0x0270, 0x80FF_0700),
            Op::W32(0x0270, 0x80FF_6C90),
            Op::W32(0x0270, 0x80FF_C780),
            Op::W32(0x0270, 0x80FF_C781),
            Op::W32(0x0270, 0x80FF_0D03),
        ]
    );
}

#[test]
fn reset_bb_rf_disables_then_enables() {
    // rtw89_chip_reset_bb_rf (mac.h:1377-1391): rtw8852c_mac_disable_bb_rf
    // (rtw8852c.c:3036-3043), then the M2a enable sequence unchanged.
    let mut m = settled();
    m.set32(0x02F0, 0x0002_0000);
    m.set32(0x0002, 0x03);
    m.set32(0x0444, 0xFFFF_FFFF);
    reset_bb_rf(&mut m).unwrap();
    assert_eq!(
        without_delays(m.writes()),
        vec![
            Op::W32(0x02F0, 0),
            Op::W8(0x0002, 0),
            Op::W8(0x0002, 0x03),
            Op::W32(0x02F0, 0x0002_0000),
            Op::W32(0x02F0, 0),
            Op::W32(0x02F0, 0x0002_0000),
            Op::W32(0x0444, 0xFFBF_FFFF),
            Op::W32(0x0444, 0xFDBF_FFFF),
            Op::W32(0x0270, 0x80FF_0700),
            Op::W32(0x0270, 0x80FF_6C90),
            Op::W32(0x0270, 0x80FF_C780),
            Op::W32(0x0270, 0x80FF_C781),
            Op::W32(0x0270, 0x80FF_0D03),
        ]
    );
    // Both disable steps are read-modify-writes that keep the other bits.
    assert_eq!(
        &m.trace[..4],
        [
            Op::R32(0x02F0),
            Op::W32(0x02F0, 0),
            Op::R8(0x0002),
            Op::W8(0x0002, 0),
        ]
    );
}

#[test]
fn disable_bb_rf_keeps_the_other_bits() {
    let mut m = RegisterModel::new();
    m.set32(0x02F0, 0xFFFF_FFFF);
    m.set32(0x0000, 0xFFFF_FFFF);
    disable_bb_rf(&mut m).unwrap();
    assert_eq!(
        m.writes(),
        vec![Op::W32(0x02F0, 0xFFFD_FFFF), Op::W8(0x0002, 0xFC)]
    );
}

#[test]
fn reset_bb_rf_xtal_timeout_fails_after_the_disable() {
    let mut m = RegisterModel::new(); // 0x0270 bit 31 never clears
    assert_eq!(
        reset_bb_rf(&mut m),
        Err(AxError::Timeout {
            register: 0x270,
            mask: 0x8000_0000
        })
    );
    assert_eq!(m.writes()[..2], [Op::W32(0x02F0, 0), Op::W8(0x0002, 0)]);
}

#[test]
fn sys_init_matches_linux_sequence() {
    let mut m = RegisterModel::new();
    sys_init(&mut m).unwrap();
    assert_eq!(
        m.writes(),
        vec![
            Op::W32(0x8400, 0xFB7D_4000),
            Op::W32(0x8404, 0x0B1F_0000),
            Op::W32(0xC004, 0x4000_003F),
            Op::W32(0xC000, 0xF000_003F),
        ]
    );
}

#[test]
fn enable_bb_rf_xtal_timeout_fails() {
    let mut m = RegisterModel::new(); // 0x0270 bit 31 never clears
    assert_eq!(
        enable_bb_rf(&mut m),
        Err(AxError::Timeout {
            register: 0x270,
            mask: 0x8000_0000
        })
    );
}

#[test]
fn new_errors_display() {
    assert_eq!(format!("{}", AxError::Mac("mac says")), "mac says");
    assert_eq!(format!("{}", AxError::Rx("rx says")), "rx says");
    assert_eq!(
        format!(
            "{}",
            AxError::NoAck {
                class: 1,
                func: 0x10,
                seq: 7,
                other_c2h: 2,
                unmatched_ack: 3,
                skipped: 4,
                rxq_hw: 5,
            }
        ),
        "firmware sent no acknowledgement of H2C class 1 func 0x10 seq 7 within 100 ms (RXQ \
         index 5, other C2H 2, unmatched acks 3, skipped 4)"
    );
    assert_eq!(
        format!(
            "{}",
            AxError::H2cRejected {
                class: 1,
                func: 0x10,
                seq: 7,
                ret: 3
            }
        ),
        "firmware refused H2C class 1 func 0x10 seq 7 (raw return 0x03)"
    );
}

/// Every XTAL SI command completes at once, and a read returns 0xFF.
fn xtal_ready() -> RegisterModel {
    let mut m = RegisterModel::new();
    m.on_read(
        0x0270,
        Box::new(|m: &mut RegisterModel| (m.get32(0x0270) & 0x7FFF_00FF) | 0xFF << 8),
    );
    m
}

#[test]
fn rtl8852b_enable_bb_rf_matches_linux_sequence() {
    let mut m = xtal_ready();
    enable_bb_rf_variant(&mut m, Variant::Rtl8852B).unwrap();
    let xtal =
        |offset: u32, value: u32| Op::W32(0x0270, 1 << 31 | 0xFF << 16 | value << 8 | offset);
    assert_eq!(
        m.writes(),
        [
            // rtw8852b_common.c:2004-2009.
            Op::W8(0x0002, 0x03),
            Op::W32(0x0200, 0x0002_0000),
            Op::W32(0x02F0, 1 << 17),
            Op::W32(0x02F0, 0),
            Op::W32(0x02F0, 1 << 17),
            // 2018-2026: WL_RFC_S0 and S1 = 0xC7; no RTL8852C XTAL0/3 or
            // ANAPAR words and no LDO voltage select.
            xtal(0x80, 0xC7),
            xtal(0x81, 0xC7),
            // 2028: PHYREG_SET = XYN_CYCLE.
            Op::W8(0x8040, 0x0E),
        ]
    );
}

#[test]
fn rtl8852b_disable_bb_rf_turns_both_front_ends_off() {
    let mut m = xtal_ready();
    disable_bb_rf_variant(&mut m, Variant::Rtl8852B).unwrap();
    let writes = m.writes();
    // 2039-2041 as the RTL8852C's, then each RFC read (mode 1) and written
    // back without RF00S_EN/RF10S_EN: 0xFF & !0x07 = 0xF8.
    assert_eq!(writes[..2], [Op::W32(0x02F0, 0), Op::W8(0x0002, 0)]);
    assert_eq!(
        writes[2..],
        [
            Op::W32(0x0270, 0x8100_0080),
            Op::W32(0x0270, 1 << 31 | 0xFF << 16 | 0xF8 << 8 | 0x80),
            Op::W32(0x0270, 0x8100_0081),
            Op::W32(0x0270, 1 << 31 | 0xFF << 16 | 0xF8 << 8 | 0x81),
        ]
    );
}

#[test]
fn rtl8852b_sys_init_drops_axi_dma_and_sets_ocp_l1() {
    let mut m = RegisterModel::new();
    sys_init_variant(&mut m, Variant::Rtl8852B).unwrap();
    let writes = m.writes();
    assert_eq!(writes[0], Op::W32(0x8400, 0xFB7D_0000));
    assert_eq!(writes.last(), Some(&Op::W32(0x0200, 0xE000)));
    // The switch gives the RTL8852CE its own sequence.
    let mut a = RegisterModel::new();
    let mut b = RegisterModel::new();
    sys_init(&mut a).unwrap();
    sys_init_variant(&mut b, Variant::Rtl8852C).unwrap();
    assert_eq!(a.trace, b.trace);
    let mut a = xtal_ready();
    let mut b = xtal_ready();
    reset_bb_rf(&mut a).unwrap();
    reset_bb_rf_variant(&mut b, Variant::Rtl8852C).unwrap();
    assert_eq!(a.trace, b.trace);
}
