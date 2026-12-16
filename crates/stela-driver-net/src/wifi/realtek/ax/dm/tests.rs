// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2019-2020  Realtek Corporation
// Copyright(c) 2019-2022  Realtek Corporation
use super::*;
use crate::wifi::realtek::ax::tests::model::{Op, RegisterModel};
use alloc::{boxed::Box, vec, vec::Vec};

/// A read-modify-write of BB-or-MAC `reg` that leaves `v`.
fn rmw(reg: u32, v: u32) -> [Op; 2] {
    [Op::R32(reg), Op::W32(reg, v)]
}

/// The A or B half of `rtw8852c_get_thermal` at the RF level: the three
/// trigger writes, the 200 us sleep, then the SWSI read with its own 2 us
/// settle (`rtw89_phy_read_rf_a`, phy.c:970).
fn thermal_ops(path: u8) -> Vec<Op> {
    vec![
        Op::RfW(path, 0x42, 0x80000, 0x80000),
        Op::RfW(path, 0x42, 0x80000, 0),
        Op::RfW(path, 0x42, 0x80000, 0x80000),
        Op::Delay(200),
        Op::RfR(path, 0x42),
        Op::Delay(2),
    ]
}

fn rf_model(a: u32, b: u32) -> RegisterModel {
    let mut m = RegisterModel::new();
    m.emulate_rf();
    m.set_rf(0, 0x42, a);
    m.set_rf(1, 0x42, b);
    m
}

#[test]
fn stat_init_reads_both_thermals() {
    let mut m = rf_model(0x3C, 0x3C);
    assert_eq!(stat_init(&mut m, Some([0x11, 0x10])), Ok([0x16, 0x26]));
    let mut want = thermal_ops(0);
    want.extend(thermal_ops(1));
    assert_eq!(m.rf_ops(), want);

    let mut m = rf_model(0x3C, 0x3C);
    assert_eq!(stat_init(&mut m, None), Ok([0x1E, 0x1E]));
    assert_eq!(m.rf_ops(), want);
}

#[test]
fn stat_init_compensates_an_unprogrammed_path_as_linux_does() {
    // `pg_thermal_trim` holds when either byte is programmed; a 0xFF path
    // then has VAL8 and SIGN set, so Linux takes 8 off it (rtw8852c.c:
    // 2599-2604).
    let mut m = rf_model(0x3C, 0x3C);
    assert_eq!(stat_init(&mut m, Some([0xFF, 0x10])), Ok([0x16, 0x26]));
    // A trim byte without VAL8 adds nothing.
    let mut m = rf_model(0x3C, 0x3C);
    assert_eq!(stat_init(&mut m, Some([0x0F, 0x01])), Ok([0x1E, 0x1E]));
    // `val + comp` is returned as a u8, so it wraps below zero.
    let mut m = rf_model(0, 0x7E);
    assert_eq!(stat_init(&mut m, Some([0x11, 0x10])), Ok([0xF8, 0x47]));
}

#[test]
fn stat_init_swsi_stuck_fails_without_writing() {
    let mut m = rf_model(0x3C, 0x3C);
    m.swsi_status = 1 << 24;
    assert!(matches!(
        stat_init(&mut m, None),
        Err(AxError::Timeout {
            register: 0x1174C,
            ..
        })
    ));
    assert!(m.rf_ops().iter().all(|op| !matches!(op, Op::RfW(..))));
}

/// `rtw8852c_bb_gpio_init`'s per-path head on BB `base` (0x5800 or
/// 0x7800), from zero.
fn gpio_head(base: u32) -> Vec<Op> {
    let mut ops = Vec::new();
    ops.extend(rmw(base | 0x68, 2));
    ops.extend(rmw(base | 0x68, 2));
    ops.extend(rmw(base | 0x68, 2));
    ops.push(Op::W32(base | 0x80, 0x7777_7777));
    ops.push(Op::W32(base | 0x84, 0x7777_7777));
    ops
}

const TRSW: [u32; 8] = [
    0x0001_0002,
    0x0009_0002,
    0x0029_0002,
    0x00A9_0002,
    0x01A9_0002,
    0x09A9_0002,
    0x29A9_0002,
    0xA9A9_0002,
];
const RFM: [u32; 3] = [0, 0x0400, 0x0008_0400];

#[test]
fn bb_sethw_matches_linux_sequence() {
    let mut m = RegisterModel::new();
    m.set32(0x14DF0, 0x0808_0618);
    assert_eq!(bb_sethw(&mut m), Ok([0x18, 0]));

    let mut want = Vec::new();
    want.extend(rmw(0x10A10, 1));
    want.extend(rmw(0x12A10, 1));
    // `rtw89_mac_txpwr_write32`: plain MAC writes, no read.
    for i in 0..128 {
        want.push(Op::W32(0xD36C + 4 * i, 0));
    }
    want.extend(gpio_head(0x15800));
    want.extend(gpio_head(0x17800));
    want.push(Op::W32(0x10334, 0xFFFF_FFFF));
    want.push(Op::W32(0x10338, 0));
    want.push(Op::W32(0x1033C, 0));
    want.push(Op::W32(0x10340, 0));
    for reg in [0x15868, 0x17868] {
        for v in TRSW {
            want.extend(rmw(reg, v));
        }
    }
    for reg in [0x15894, 0x17894] {
        for v in RFM {
            want.extend(rmw(reg, v));
        }
    }
    want.push(Op::R32(0x14DF0));
    want.push(Op::R32(0x16DF0));
    assert_eq!(m.trace, want);
    assert_eq!(*m.trace.last().unwrap(), Op::R32(0x16DF0));
}

#[test]
fn bb_sethw_offset_base_is_signed() {
    // `offset_base` is an s8 (core.h:7300): [7:0] of 0x4DF0 and 0x6DF0.
    let mut m = RegisterModel::new();
    m.set32(0x14DF0, 0xFFFF_FF80);
    m.set32(0x16DF0, 0x0000_01F8);
    assert_eq!(bb_sethw(&mut m), Ok([-128, -8]));
}

#[test]
fn bb_sethw_keeps_the_bits_outside_each_field() {
    let mut m = RegisterModel::new();
    for reg in [0x15868, 0x17868] {
        m.set32(reg, 0xFFFF_FFFF);
    }
    for reg in [0x15894, 0x17894] {
        m.set32(reg, 0xFFFF_FFFF);
    }
    bb_sethw(&mut m).unwrap();
    // TRSW_A set, TRSW_X and SO_A2 [7:5] cleared, [31:16] = 0xA9A9.
    assert_eq!(m.get32(0x15868), 0xA9A9_FF1B);
    assert_eq!(m.get32(0x17868), 0xA9A9_FF1B);
    // [23:0] = 0x080400, [31:24] kept.
    assert_eq!(m.get32(0x15894), 0xFF08_0400);
    assert_eq!(m.get32(0x17894), 0xFF08_0400);
}

#[test]
fn env_monitor_init_matches_linux_sequence() {
    let mut m = RegisterModel::new();
    env_monitor_init(&mut m).unwrap();
    let want: Vec<Op> = [
        (0x10C00, 1),
        (0x10C00, 3),
        (0x10C00, 7),
        (0x10C00, 7),
        (0x10C2C, 0),
        (0x10C30, 3),
        (0x10C34, 9),
        (0x10C38, 0x21),
        (0x10C2C, 0x0002_0000),
        (0x10C30, 0x0008_0003),
        (0x10C34, 0x0020_0009),
        (0x10C38, 0x0080_0021),
        (0x10C28, 0x1000),
        (0x10C2C, 0x0002_8000),
        (0x10C30, 0x0008_8003),
        (0x10C34, 0x0020_8009),
        (0x10C38, 0x0080_8021),
    ]
    .into_iter()
    .flat_map(|(reg, v)| rmw(reg, v))
    .collect();
    assert_eq!(m.trace, want);
}

#[test]
fn physts_parsing_init_rewrites_each_page() {
    let mut m = RegisterModel::new();
    let pages: Vec<u32> = (0..15).map(|p| 0x1073C + 4 * p).collect();
    for &reg in &pages {
        m.set32(reg, 0xF0);
    }
    physts_parsing_init(&mut m).unwrap();

    let mut want = Vec::new();
    want.extend(rmw(0x10738, 0x8));
    want.extend(rmw(0x10738, 0xC));
    // By bitmap index; index 9 is reserved and index 16 (EHT) is BE only.
    let values: [(u32, u32); 15] = [
        (0, 0xF0),
        (1, 0xF0),
        (2, 0xF0),
        (3, 0xF0),
        (4, 0xF0),
        (5, 0xF0),
        (6, 0x20F0),
        (7, 0x20F0),
        (8, 0xF0),
        (10, 0x20F2),
        (11, 0x2),
        (12, 0),
        (13, 0x0010_0000),
        (14, 0x0010_0000),
        (15, 0x0010_0000),
    ];
    for (i, v) in values {
        let page = if i > 9 { i - 1 } else { i };
        let reg = 0x1073C + 4 * page;
        want.push(Op::R32(reg));
        want.extend(rmw(reg, v));
    }
    assert_eq!(m.trace, want);
    // Page 9's index skipped: 0x10760 (index 10) follows 0x1075C (index 8).
    let at = |reg| m.trace.iter().position(|o| *o == Op::R32(reg)).unwrap();
    assert!(at(0x1075C) < at(0x10760));
    assert!(!m.trace.contains(&Op::R32(0x10778)));
}

#[test]
fn dig_init_matches_linux_sequence() {
    const REGS: [u32; 8] = [
        0x1481C, 0x1481C, 0x14B74, 0x14B64, 0x14C24, 0x14C28, 0x14CE8, 0x14CEC,
    ];
    let mut m = RegisterModel::new();
    dig_init(&mut m).unwrap();
    let from_zero = [0, 0, 0, 0x8000_0000, 0, 0, 0, 0];
    let want: Vec<Op> = REGS
        .iter()
        .zip(from_zero)
        .flat_map(|(&reg, v)| rmw(reg, v))
        .collect();
    assert_eq!(m.trace, want);

    let mut m = RegisterModel::new();
    for reg in REGS {
        m.set32(reg, 0xFFFF_FFFF);
    }
    dig_init(&mut m).unwrap();
    let from_ones = [
        0xFFFF_F83F,
        0xDFFF_F83F,
        0xBFFF_FFFF,
        0x80FF_FFFF,
        0xFFFF_FFDF,
        0xFFFF_FFDF,
        0xFFFF_FFDF,
        0xFFFF_FFDF,
    ];
    let want: Vec<Op> = REGS
        .iter()
        .zip(from_ones)
        .flat_map(|(&reg, v)| rmw(reg, v))
        .collect();
    assert_eq!(m.trace, want);
}

/// An XTAL SI controller behind 0x0270: a command (bit 31 set) is carried
/// out at the first read, which then reports it done; a read command
/// returns `read(offset, stored)` in [15:8]. A write stores under its mask.
fn xtal_model(read: fn(u8, u8) -> u8) -> RegisterModel {
    let mut m = RegisterModel::new();
    let mut file = [0u8; 256];
    m.on_read(
        0x0270,
        Box::new(move |m: &mut RegisterModel| {
            let cmd = m.get32(0x0270);
            if cmd & 0x8000_0000 == 0 {
                return cmd;
            }
            let offset = cmd as u8;
            let (value, mask) = ((cmd >> 8) as u8, (cmd >> 16) as u8);
            match (cmd >> 24) & 0x3 {
                0 => {
                    let old = file[usize::from(offset)];
                    file[usize::from(offset)] = (old & !mask) | (value & mask);
                    cmd & 0x7FFF_FFFF
                }
                _ => {
                    let data = read(offset, file[usize::from(offset)]);
                    (cmd & 0x7FFF_00FF) | u32::from(data) << 8
                }
            }
        }),
    );
    m
}

#[test]
fn cfo_init_writes_the_crystal_cap() {
    let mut m = xtal_model(|_, stored| stored);
    m.set32(0xD248, 0x0776_3333);
    // xtal_k 0xAF: B_AX_XTAL_SC_MASK keeps cap 0x2F.
    assert_eq!(cfo_init(&mut m, 0xAF), Ok((0x2F, 0x2F)));
    let writes: Vec<Op> = m
        .trace
        .iter()
        .copied()
        .filter(|o| matches!(o, Op::W32(..)))
        .collect();
    assert_eq!(
        writes,
        [
            Op::W32(0x0270, 0x80FF_2F05),
            Op::W32(0x0270, 0x80FF_2F04),
            Op::W32(0x0270, 0x8100_0005),
            Op::W32(0x0270, 0x8100_0004),
            Op::W32(0x14494, 0x2000_0000),
            Op::W32(0x14490, 0x0800_0000),
            Op::W32(0x14264, 1),
            Op::W32(0xD248, 0x0776_3330),
        ]
    );
    // dcfo_comp_init is read-modify-write throughout.
    let tail = &m.trace[m.trace.len() - 8..];
    let mut want = Vec::new();
    want.extend(rmw(0x14494, 0x2000_0000));
    want.extend(rmw(0x14490, 0x0800_0000));
    want.extend(rmw(0x14264, 1));
    want.extend(rmw(0xD248, 0x0776_3330));
    assert_eq!(tail, want.as_slice());
}

#[test]
fn cfo_init_returns_xo_then_xi() {
    // XO is offset 0x05 and XI 0x04 (mac.h:1678-1681): make them differ.
    let mut m = xtal_model(|offset, stored| if offset == 0x05 { 0x41 } else { stored });
    assert_eq!(cfo_init(&mut m, 0x2F), Ok((0x41, 0x2F)));
    // An unprogrammed 0xFF crystal cap is masked, never defaulted.
    let mut m = xtal_model(|_, stored| stored);
    assert_eq!(cfo_init(&mut m, 0xFF), Ok((0x7F, 0x7F)));
    assert!(m.trace.contains(&Op::W32(0x0270, 0x80FF_7F05)));
}

#[test]
fn cfo_init_xtal_timeout_fails() {
    // 0x0270 bit 31 never clears.
    let mut m = RegisterModel::new();
    assert!(matches!(
        cfo_init(&mut m, 0xAF),
        Err(AxError::Timeout {
            register: 0x270,
            ..
        })
    ));
    // Nothing past the first command was issued.
    let writes: Vec<Op> = m
        .trace
        .iter()
        .copied()
        .filter(|o| matches!(o, Op::W32(..)))
        .collect();
    assert_eq!(writes, [Op::W32(0x0270, 0x80FF_2F05)]);
}

#[test]
fn edcca_init_sets_t2r_collision() {
    let mut m = RegisterModel::new();
    edcca_init(&mut m).unwrap();
    assert_eq!(m.trace, rmw(0x10C70, 0x0290_0000));

    let mut m = RegisterModel::new();
    m.set32(0x10C70, 0xFFFF_FFFF);
    edcca_init(&mut m).unwrap();
    assert_eq!(m.get32(0x10C70), 0xFE9F_FFFF);
}

#[test]
fn cck_pd_lower_bound_follows_linux_arithmetic() {
    // The first start: min(22, 0) - 23 = -23, raised to -18, less 110.
    assert_eq!(cck_pd_lower_bound(22, 0), (-128i32) as u32);
    // A linked RSSI above the floor: min(80, 60) - 23 = 37, less 110.
    assert_eq!(cck_pd_lower_bound(80, 60), (-73i32) as u32);
}

/// `rtw8852c_bb_cal_txpwr_ref` (rtw8852c.c:2041-2066) as Linux computes it,
/// to check the constant [`set_txpwr_ctrl`] writes.
fn linux_cal_txpwr_ref(r#ref: i16, pwr_ofst_decrease: u16) -> u32 {
    let pwr_s10_3 = (r#ref << 1) + ((0x27u16 << 3) as i16) - pwr_ofst_decrease as i16;
    let bb_pwr_cw = (pwr_s10_3 as u32) & 0x7;
    let rf_pwr_cw = (((pwr_s10_3 as u32) >> 3) & 0x3F).clamp(15, 63);
    let pwr_cw = (rf_pwr_cw << 3) | bb_pwr_cw;
    let tssi_ofst_cw =
        ((0x12C_i16 + (r#ref << 1) - (16 << 3)) as u32).wrapping_sub(u32::from(pwr_ofst_decrease));
    (tssi_ofst_cw << 18) | (pwr_cw << 9) | ((r#ref as u32) & 0x1FF)
}

#[test]
fn txpwr_ref_is_linux_cal_txpwr_ref_at_zero() {
    assert_eq!(linux_cal_txpwr_ref(0, 0), 0x02B2_7000);
    assert_eq!(TXPWR_REF_0DBM, linux_cal_txpwr_ref(0, 0));
}

#[test]
fn set_txpwr_ctrl_matches_linux_sequence() {
    let mut m = RegisterModel::new();
    set_txpwr_ctrl(&mut m).unwrap();
    let mut want = Vec::new();
    // `rtw89_mac_txpwr_write32_mask`: a MAC read-modify-write of 0xD200.
    want.extend(rmw(0xD200, 0));
    // OFDM for A then B, then CCK for A then B.
    for reg in [0x15804, 0x17804, 0x15808, 0x17808] {
        want.extend(rmw(reg, 0x02B2_7000));
    }
    assert_eq!(m.trace, want);
}

#[test]
fn set_txpwr_ctrl_keeps_the_bits_outside_each_field() {
    let mut m = RegisterModel::new();
    for reg in [0xD200, 0x15804, 0x17804, 0x15808, 0x17808] {
        m.set32(reg, 0xFFFF_FFFF);
    }
    set_txpwr_ctrl(&mut m).unwrap();
    // [27:10] of 0xD200 cleared.
    assert_eq!(m.get32(0xD200), 0xF000_03FF);
    // [26:0] of each BB word replaced.
    for reg in [0x15804, 0x17804, 0x15808, 0x17808] {
        assert_eq!(m.get32(reg), 0xF800_0000 | 0x02B2_7000);
    }
}

fn phy_efuse(thermal: Option<[u8; 2]>, pa_bias: Option<[u8; 2]>) -> PhyEfuse {
    PhyEfuse {
        rfe_type: 1,
        xtal_cap: 0,
        thermal_trim: thermal,
        pa_bias_trim: pa_bias,
    }
}

#[test]
fn power_trim_writes_both_paths_when_either_is_programmed() {
    let mut m = rf_model(0, 0);
    power_trim(&mut m, &phy_efuse(Some([0x07, 0xFF]), Some([0x5A, 0xFF]))).unwrap();
    assert_eq!(
        m.rf_ops(),
        [
            // `__thm_setting(0x07)` = 0xB; the 0xFF path is still written,
            // as `__thm_setting(0xFF)` = 0xF.
            Op::RfW(0, 0x43, 0xF0000, 0xB0000),
            Op::RfW(1, 0x43, 0xF0000, 0xF0000),
            // PA bias: 2G [15:12] = low nibble, then 5G [19:16] = high
            // nibble; the 0xFF path is written as-is.
            Op::RfW(0, 0x60, 0xF000, 0xA000),
            Op::RfW(0, 0x60, 0xF0000, 0x50000),
            Op::RfW(1, 0x60, 0xF000, 0xF000),
            Op::RfW(1, 0x60, 0xF0000, 0xF0000),
        ]
    );
    assert_eq!(m.get_rf(0, 0x43), 0xB0000);
    assert_eq!(m.get_rf(1, 0x43), 0xF0000);
    assert_eq!(m.get_rf(0, 0x60), 0x5A000);
    assert_eq!(m.get_rf(1, 0x60), 0xFF000);
}

#[test]
fn power_trim_decodes_the_thermal_sign_bit_to_bit_3() {
    // (raw & 1) << 3 | (raw & 0xE) >> 1; b4 (VAL8) and above are dropped.
    let mut m = rf_model(0, 0);
    power_trim(&mut m, &phy_efuse(Some([0x01, 0x1E]), None)).unwrap();
    assert_eq!(
        m.rf_ops(),
        [
            Op::RfW(0, 0x43, 0xF0000, 0x80000),
            Op::RfW(1, 0x43, 0xF0000, 0x70000),
        ]
    );
}

#[test]
fn power_trim_applies_each_trim_on_its_own_flag() {
    let mut m = rf_model(0, 0);
    power_trim(&mut m, &phy_efuse(None, Some([0xFF, 0x12]))).unwrap();
    assert_eq!(
        m.rf_ops(),
        [
            Op::RfW(0, 0x60, 0xF000, 0xF000),
            Op::RfW(0, 0x60, 0xF0000, 0xF0000),
            Op::RfW(1, 0x60, 0xF000, 0x2000),
            Op::RfW(1, 0x60, 0xF0000, 0x10000),
        ]
    );
}

#[test]
fn power_trim_writes_nothing_when_unprogrammed() {
    let mut m = rf_model(0, 0);
    power_trim(&mut m, &phy_efuse(None, None)).unwrap();
    assert!(m.rf_ops().is_empty());
    assert!(m.trace.is_empty());
}

#[test]
fn power_trim_swsi_stuck_fails() {
    let mut m = rf_model(0, 0);
    m.swsi_status = 1 << 24;
    assert!(matches!(
        power_trim(&mut m, &phy_efuse(Some([0x07, 0xFF]), None)),
        Err(AxError::Timeout {
            register: 0x1174C,
            ..
        })
    ));
    assert!(m.rf_ops().iter().all(|op| !matches!(op, Op::RfW(..))));
}

/// `rtw8852c_bb_cfg_txrx_path` from zero: every write a
/// `rtw89_phy_write32_mask`, so a read-modify-write.
const CFG_TXRX_PATH_FROM_ZERO: [(u32, u32); 27] = [
    // `bb_cfg_rx_path(RF_PATH_AB)`: both antennas on segment 0 and 1RCCA.
    (0x14978, 3),
    (0x14974, 0xC000),
    (0x14974, 0xC_C000),
    (0x10D18, 0x100),
    (0x10D18, 0x20_0100),
    (0x10D80, 0x4000),
    (0x10D80, 0x80_4000),
    // `ctrl_btg_bt_rx(true)` at the zeroed channel's 2G band.
    (0x14738, 0x8_0000),
    (0x14738, 0x8_0000),
    (0x1476C, 0x2000_0000),
    (0x14778, 0x30),
    (0x14AA4, 0x8_0000),
    (0x14AA4, 0x48_0000),
    (0x10980, 0),
    (0x14978, 0x4003),
    (0x14974, 0x8C_C000),
    (0x1441C, 0x8000_0000),
    (0x10C6C, 0x20_0000),
    // TX power reset of path A then B: MANON|TSSI to 1, then 3.
    (0x158DC, 0x4000_0000),
    (0x158DC, 0xC000_0000),
    (0x178DC, 0x4000_0000),
    (0x178DC, 0xC000_0000),
    // `B_RXHE_USER_MAX` = 8.
    (0x10D80, 0x80_4200),
    // `rx_nss` 2.
    (0x10D18, 0x20_0100),
    (0x10D18, 0x20_0100),
    (0x10D80, 0x80_4200),
    (0x10D80, 0x80_4200),
];

#[test]
fn cfg_txrx_path_matches_linux_sequence() {
    let mut m = RegisterModel::new();
    cfg_txrx_path(&mut m).unwrap();
    let want: Vec<Op> = CFG_TXRX_PATH_FROM_ZERO
        .into_iter()
        .flat_map(|(reg, v)| rmw(reg, v))
        .collect();
    assert_eq!(m.trace, want);
}

#[test]
fn cfg_txrx_path_keeps_the_bits_outside_each_field() {
    let mut m = RegisterModel::new();
    for (reg, _) in CFG_TXRX_PATH_FROM_ZERO {
        m.set32(reg, 0xFFFF_FFFF);
    }
    cfg_txrx_path(&mut m).unwrap();
    // Segment 0 = 3, BT share b14 kept set.
    assert_eq!(m.get32(0x14978), 0xFFFF_FFF3);
    // 1RCCA [17:14] and [21:18] = 3, BT segment [25:22] = 2.
    assert_eq!(m.get32(0x14974), 0xFC8C_FFFF);
    // HT [9:8] and VHT [22:21] = 1.
    assert_eq!(m.get32(0x10D18), 0xFFBF_FDFF);
    // HE NSS [16:14] = 1, HE TB NSS [25:23] = 1, user max [13:6] = 8.
    assert_eq!(m.get32(0x10D80), 0xFCFE_423F);
    // Path 0 BTG b22 cleared, path 1 BTG b22 set.
    assert_eq!(m.get32(0x14738), 0xFFBF_FFFF);
    assert_eq!(m.get32(0x14AA4), 0xFFFF_FFFF);
    assert_eq!(m.get32(0x1476C), 0x20FF_FFFF);
    assert_eq!(m.get32(0x14778), 0xFFFF_FF30);
    // PMAC GNT P1 [20:17] cleared.
    assert_eq!(m.get32(0x10980), 0xFFE1_FFFF);
    assert_eq!(m.get32(0x158DC), 0xFFFF_FFFF);
    assert_eq!(m.get32(0x178DC), 0xFFFF_FFFF);
}

#[test]
fn ctrl_btg_bt_rx_5g_matches_linux() {
    // rtw8852c_ctrl_btg_bt_rx(en = false) (rtw8852c.c:2660-2679), from zero.
    let mut m = RegisterModel::new();
    ctrl_btg_bt_rx(&mut m, false).unwrap();
    let want: Vec<Op> = [
        (0x14738, 0),
        (0x14738, 0),
        (0x1476C, 0x1A00_0000),
        (0x14778, 0x2A),
        (0x14AA4, 0),
        (0x14AA4, 0),
        (0x10980, 0x001E_0000),
        (0x10980, 0x101E_0000),
        (0x14978, 0),
        (0x14974, 0),
        (0x1441C, 0),
        (0x10C6C, 0),
    ]
    .into_iter()
    .flat_map(|(reg, v)| rmw(reg, v))
    .collect();
    assert_eq!(m.trace, want);

    // From all ones only each named field changes; 0x14974 loses only
    // B_ANT_RX_BT_SEG0 [25:22].
    let mut m = RegisterModel::new();
    for reg in [
        0x14738, 0x1476C, 0x14778, 0x14AA4, 0x10980, 0x14978, 0x14974, 0x1441C, 0x10C6C,
    ] {
        m.set32(reg, 0xFFFF_FFFF);
    }
    ctrl_btg_bt_rx(&mut m, false).unwrap();
    assert_eq!(m.get32(0x14738), 0xFFB7_FFFF);
    assert_eq!(m.get32(0x1476C), 0x1AFF_FFFF);
    assert_eq!(m.get32(0x14778), 0xFFFF_FF2A);
    assert_eq!(m.get32(0x14AA4), 0xFFB7_FFFF);
    // P1 [20:17] = 0xF, P2 [29:26] = 4.
    assert_eq!(m.get32(0x10980), 0xD3FF_FFFF);
    assert_eq!(m.get32(0x14978), 0xFFFF_BFFF);
    assert_eq!(m.get32(0x14974), 0xFC3F_FFFF);
    assert_eq!(m.get32(0x1441C), 0x7FFF_FFFF);
    assert_eq!(m.get32(0x10C6C), 0xFFDF_FFFF);
}

#[test]
fn ctrl_btg_bt_rx_2g_is_cfg_txrx_paths_block() {
    let mut m = RegisterModel::new();
    ctrl_btg_bt_rx(&mut m, true).unwrap();
    let want: Vec<Op> = CFG_TXRX_PATH_FROM_ZERO[7..18]
        .iter()
        .flat_map(|&(reg, v)| {
            // From zero, without cfg_txrx_path's earlier 0x14974/0x14978.
            let v = match reg {
                0x14978 => v & !0x3,
                0x14974 => v & 0x03C0_0000,
                _ => v,
            };
            rmw(reg, v)
        })
        .collect();
    assert_eq!(m.trace, want);
}

// The RTL8852BE's chip ops.

#[test]
fn rtl8852b_stat_init_reads_both_thermals_without_trim() {
    let mut m = rf_model(0x3C, 0x7E);
    assert_eq!(stat_init_8852b(&mut m), Ok([0x1E, 0x3F]));
    let mut want = thermal_ops(0);
    want.extend(thermal_ops(1));
    assert_eq!(m.rf_ops(), want);
}

#[test]
fn rtl8852b_bb_sethw_matches_linux_sequence() {
    let mut m = RegisterModel::new();
    m.set32(0x10D7C, 0xFFFF_FFFF);
    m.set32(0x12D7C, 0x0000_0002);
    // R_P0_RPL1 [7:0] = -16, R_P1_RPL1 [7:0] = 5.
    m.set32(0x149B0, 0x0808_06F0);
    m.set32(0x14A00, 0xFFFF_FF05);
    assert_eq!(bb_sethw_8852b(&mut m), Ok([-16, 5]));
    let mut want = Vec::new();
    want.extend(rmw(0x10D7C, 0xFFFF_FFFD));
    want.extend(rmw(0x12D7C, 0));
    for addr in (0xD36C..=0xD568).step_by(4) {
        want.push(Op::W32(addr, 0));
    }
    want.extend([Op::R32(0x149B0), Op::R32(0x14A00)]);
    assert_eq!(m.trace, want);
}

#[test]
fn rtl8852b_dig_init_matches_linux_sequence() {
    // Cut B: support_cckpd.
    let mut m = RegisterModel::new();
    m.set32(0x14860, 0xFFFF_FFFF);
    dig_init_8852b(&mut m, 1).unwrap();
    let mut want = Vec::new();
    want.extend(rmw(0x14860, 0xFFFF_F83F));
    want.extend(rmw(0x14860, 0xBFFF_F83F));
    want.extend(rmw(0x14B74, 0));
    want.extend(rmw(0x14B64, 0x8000_0000));
    for reg in [0x146E8, 0x146EC, 0x147A8, 0x147AC] {
        want.extend(rmw(reg, 0));
    }
    assert_eq!(m.trace, want);
    // Cut A: no CCK PD.
    let mut m = RegisterModel::new();
    dig_init_8852b(&mut m, 0).unwrap();
    assert!(
        !m.trace
            .iter()
            .any(|op| matches!(op, Op::R32(0x14B74 | 0x14B64)))
    );
    assert_eq!(m.trace.len(), 12);
}

#[test]
fn rtl8852b_cfo_init_uses_the_hardware_cfo_compensation() {
    let mut m = xtal_model(|_, stored| stored);
    m.set32(0xD248, 0x0776_3333);
    assert_eq!(cfo_init_8852b(&mut m, 0xAF), Ok((0x2F, 0x2F)));
    let writes: Vec<Op> = m
        .trace
        .iter()
        .copied()
        .filter(|o| matches!(o, Op::W32(..)))
        .collect();
    assert_eq!(
        writes,
        [
            Op::W32(0x0270, 0x80FF_2F05),
            Op::W32(0x0270, 0x80FF_2F04),
            Op::W32(0x0270, 0x8100_0005),
            Op::W32(0x0270, 0x8100_0004),
            Op::W32(0x14494, 0x2000_0000),
            Op::W32(0x14490, 0x0800_0000),
            Op::W32(0xD248, 0x0776_3336),
        ]
    );
    let tail = &m.trace[m.trace.len() - 6..];
    let mut want = Vec::new();
    want.extend(rmw(0x14494, 0x2000_0000));
    want.extend(rmw(0x14490, 0x0800_0000));
    want.extend(rmw(0xD248, 0x0776_3336));
    assert_eq!(tail, want.as_slice());
}

#[test]
fn rtl8852b_power_trim_keeps_four_bits_of_the_thermal_trim() {
    // 0x1C: [4:1] = 0xE, sign clear; the RTL8852C's setting keeps 0x6.
    let mut m = rf_model(0, 0);
    power_trim_8852b(&mut m, &phy_efuse(Some([0x1C, 0x15]), Some([0x5A, 0xFF]))).unwrap();
    assert_eq!(
        m.rf_ops(),
        [
            Op::RfW(0, 0x43, 0xF_0000, 0xE_0000),
            // 0x15: sign b3 over [4:1] = 0xA.
            Op::RfW(1, 0x43, 0xF_0000, 0xA_0000),
            Op::RfW(0, 0x60, 0xF000, 0xA000),
            Op::RfW(0, 0x60, 0xF_0000, 0x5_0000),
            Op::RfW(1, 0x60, 0xF000, 0xF000),
            Op::RfW(1, 0x60, 0xF_0000, 0xF_0000),
        ]
    );
    assert_eq!(thm_setting_8852b(0xFF), 0xF);
    assert_eq!(thm_setting(0x1C), 0x6);
    let mut m = rf_model(0, 0);
    power_trim_8852b(&mut m, &phy_efuse(None, None)).unwrap();
    assert!(m.rf_ops().is_empty());
}

#[test]
fn rtl8852b_ctrl_btg_bt_rx_matches_linux() {
    use crate::wifi::realtek::ax::tests::model::Expect;
    for en in [true, false] {
        let mut m = RegisterModel::new();
        ctrl_btg_bt_rx_8852b(&mut m, en).unwrap();
        let on = u32::from(en);
        let mut want = Expect::new();
        want.bb(0x4738, 1 << 19, on);
        want.bb(0x4738, 1 << 22, 0);
        want.bb(0x476C, 0xFF00_0000, if en { 0x20 } else { 0x1A });
        want.bb(0x4778, 0xFF, if en { 0x30 } else { 0x2A });
        want.bb(0x4AA4, 1 << 19, on);
        want.bb(0x4AA4, 1 << 22, on);
        want.bb(0x0980, 0x1E_0000, if en { 0 } else { 0xC });
        want.bb(0x49C4, 1 << 14, on);
        want.bb(0x49C0, 0x03C0_0000, if en { 2 } else { 0 });
        want.bb(0x4420, 1 << 31, 1);
        want.bb(0x0C6C, 1 << 21, on);
        assert_eq!(m.trace, want.ops, "en {en}");
    }
}

/// Path A offsets: CCK -1, OFDM 2; path B: OFDM -3 (`offset[path][i]`).
fn rx_gain() -> RxGain {
    let mut offset = [[0i8; 13]; 2];
    offset[0][0] = -1;
    offset[0][1] = 2;
    offset[1][1] = -3;
    RxGain {
        valid: true,
        offset,
    }
}

#[test]
fn rtl8852b_cfg_txrx_path_matches_linux_sequence() {
    use crate::wifi::realtek::ax::tests::model::Expect;
    let gain_rx = rx_gain();
    let mut comp = [[0i8; 5]; 2];
    comp[0][0] = 3;
    comp[1][0] = -8;
    let gain = GainOffset8852b {
        rx_gain: &gain_rx,
        gain_comp: Some(comp),
        bases: [-16, 5],
    };
    let mut m = RegisterModel::new();
    cfg_txrx_path_8852b(&mut m, &gain).unwrap();
    let mut want = Expect::new();
    // __rtw8852bx_bb_ctrl_rx_path(RF_AB).
    want.bb(0x49C4, 0xF, 3);
    want.bb(0x49C0, 0x3_C000, 3);
    want.bb(0x49C0, 0x3C_0000, 3);
    want.bb(0x0D18, 0x300, 1);
    want.bb(0x0D18, 0x60_0000, 1);
    want.bb(0x0D80, 0x3FC0, 4);
    want.bb(0x0D80, 0x1_C000, 1);
    want.bb(0x0D80, 0x380_0000, 1);
    // rtw8852bx_set_gain_offset(RTW89_CH_2G): comp << 2 into byte 0.
    want.bb(0x4ACC, 0xFF, 12);
    want.bb(0x4AD8, 0xFF, (-32i32) as u32);
    // -((offset_a << 2) + (offset_base >> 2)): offset_a = -2, base -16.
    want.bb(0x4694, 0xFF_0000, 12);
    // offset_b = 3: -(12 - 4) = -8.
    want.bb(0x4778, 0xFF_0000, (-8i32) as u32);
    // (offset_ofdm << 4) + offset_base = -32 - 16; + rssi_base = -32 + 5.
    want.bb(0x49B0, 0xFF, (-48i32) as u32);
    want.bb(0x4A00, 0xFF, (-27i32) as u32);
    // (offset_cck << 3) + (offset_base >> 1) = 8 - 8.
    want.bb(0x23AC, 0x7F, 0);
    // rtw8852bx_ctrl_btg_bt_rx(true).
    want.bb(0x4738, 1 << 19, 1);
    want.bb(0x4738, 1 << 22, 0);
    want.bb(0x476C, 0xFF00_0000, 0x20);
    want.bb(0x4778, 0xFF, 0x30);
    want.bb(0x4AA4, 1 << 19, 1);
    want.bb(0x4AA4, 1 << 22, 1);
    want.bb(0x0980, 0x1E_0000, 0);
    want.bb(0x49C4, 1 << 14, 1);
    want.bb(0x49C0, 0x03C0_0000, 2);
    want.bb(0x4420, 1 << 31, 1);
    want.bb(0x0C6C, 1 << 21, 1);
    // Path B's TX power reset only.
    want.bb(0x78DC, 0xC000_0000, 1);
    want.bb(0x78DC, 0xC000_0000, 3);
    // rtw8852bx_bb_ctrl_rf_mode_rx_path(RF_AB).
    want.bb(0x12AC, 0xFFFF_FFF0, 0x123_3312);
    want.bb(0x12B0, 0xFFF, 0x333);
    want.bb(0x32AC, 0xFFFF_FFF0, 0x123_3312);
    want.bb(0x32B0, 0xFFF, 0x333);
    // rx_nss 2.
    want.bb(0x0D18, 0x300, 1);
    want.bb(0x0D18, 0x60_0000, 1);
    want.bb(0x0D80, 0x1_C000, 1);
    want.bb(0x0D80, 0x380_0000, 1);
    want.bb(0x09A4, 0x1C, 0);
    assert_eq!(m.trace, want.ops);
}

#[test]
fn rtl8852b_gain_offset_skips_what_the_efuse_does_not_carry() {
    // Neither valid: no gain offset write at all.
    let invalid = RxGain {
        valid: false,
        offset: [[0; 13]; 2],
    };
    let gain = GainOffset8852b {
        rx_gain: &invalid,
        gain_comp: None,
        bases: [0, 0],
    };
    let mut m = RegisterModel::new();
    set_gain_offset_8852b(&mut m, &gain).unwrap();
    assert!(m.trace.is_empty());
    // Large offsets are cut: OFDM -8 on path A gives 16 * 8 + 127 > 127,
    // and the CCK offset is cut to 63.
    let mut big = rx_gain();
    big.offset[0][0] = -8;
    big.offset[0][1] = -8;
    let gain = GainOffset8852b {
        rx_gain: &big,
        gain_comp: None,
        bases: [127, -128],
    };
    let mut m = RegisterModel::new();
    set_gain_offset_8852b(&mut m, &gain).unwrap();
    assert_eq!(m.get32(0x149B0), 0x7F);
    assert_eq!(m.get32(0x14A00), 0x00);
    assert_eq!(m.get32(0x123AC), 0x3F);
}

#[test]
fn rtl8852b_dig_pauses_in_its_own_register() {
    use crate::wifi::realtek::ax::tests::model::{Op, RegisterModel};
    use crate::wifi::realtek::ax::variant::Variant;
    let mut io = RegisterModel::new();
    io.set32(0x14860, 0xFFFF_FFFF);
    let mut dig = Dig::default();
    dig.suspend_variant(&mut io, Variant::Rtl8852B).unwrap();
    assert!(dig.paused());
    // Already paused: nothing.
    dig.suspend_variant(&mut io, Variant::Rtl8852B).unwrap();
    dig.resume_variant(&mut io, true, Variant::Rtl8852B)
        .unwrap();
    assert!(!dig.paused());
    dig.resume_variant(&mut io, true, Variant::Rtl8852B)
        .unwrap();
    // R_SEG0R_PD_V1: the lower bound [10:6], then spatial reuse b30.
    assert_eq!(
        io.trace,
        [
            Op::R32(0x14860),
            Op::W32(0x14860, 0xFFFF_F83F),
            Op::R32(0x14860),
            Op::W32(0x14860, 0xBFFF_F83F),
            Op::R32(0x14860),
            Op::W32(0x14860, 0xBFFF_F83F),
            Op::R32(0x14860),
            Op::W32(0x14860, 0xFFFF_F83F),
        ]
    );
}

#[test]
fn rtl8852c_dig_is_unchanged_through_the_variant() {
    use crate::wifi::realtek::ax::tests::model::RegisterModel;
    use crate::wifi::realtek::ax::variant::Variant;
    let mut traces = alloc::vec::Vec::new();
    for through in [false, true] {
        let mut io = RegisterModel::new();
        io.set32(0x1481C, 0xFFFF_FFFF);
        let mut dig = Dig::default();
        for linked in [false, true] {
            if through {
                dig.suspend_variant(&mut io, Variant::Rtl8852C).unwrap();
                dig.suspend_variant(&mut io, Variant::Rtl8852C).unwrap();
                dig.resume_variant(&mut io, linked, Variant::Rtl8852C)
                    .unwrap();
            } else {
                dig.suspend(&mut io).unwrap();
                dig.suspend(&mut io).unwrap();
                dig.resume(&mut io, linked).unwrap();
            }
        }
        traces.push((io.trace.clone(), dig));
    }
    assert_eq!(traces[0], traces[1]);
}
