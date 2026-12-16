// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2019-2022  Realtek Corporation
//! Register traces of the RTL8852BE's TSSI, each expected step written from
//! rtw8852b_rfk.c, rtw8852b_rfk_table.c and rtw8852b_common.c.
extern crate std;
use super::super::tests::{model, table};
use super::*;
use crate::wifi::realtek::ax::tests::model::{Expect, Op, RegisterModel};
use alloc::{boxed::Box, vec, vec::Vec};
use core::cell::Cell;

fn ch(band: HwBand, channel: u8) -> Chan {
    Chan::new20(band, channel).unwrap()
}

fn no_gain() -> TssiGain {
    TssiGain {
        rx_gain: RxGain {
            valid: false,
            offset: [[0; 13]; 2],
        },
        gain_comp: None,
        bases: [0, 0],
    }
}

fn efuse() -> TssiEfuse {
    let mut e = TssiEfuse {
        thermal: [0x20, 0xFF],
        ..TssiEfuse::default()
    };
    for p in 0..2 {
        for g in 0..TSSI_CCK_GROUPS {
            e.cck[p][g] = (10 * p + g) as i8 + 1;
        }
        for g in 0..TSSI_MCS_GROUPS {
            e.mcs[p][g] = -((5 * p + g) as i8) - 3;
        }
        for g in 0..TSSI_TRIM_GROUPS {
            e.trim[p][g] = (g as i8) - 2 + p as i8;
        }
    }
    e
}

fn state() -> Tssi {
    Tssi::new(efuse(), TxpwrTrk::built_in(), no_gain())
}

/// BB, RF and delay operations only: the mailbox's MAC registers dropped.
fn bb_rf(m: &RegisterModel) -> Vec<Op> {
    m.mmio_rf_ops()
        .into_iter()
        .filter(|op| match op {
            Op::R8(r) | Op::R16(r) | Op::R32(r) => *r >= 0x10000,
            Op::W8(r, _) | Op::W16(r, _) | Op::W32(r, _) => *r >= 0x10000,
            _ => true,
        })
        .collect()
}

/// `rtw89_write_rf` of a direct-window address (bit 16 set).
fn rf_direct(w: &mut Expect, path: u8, addr: u32, mask: u32, v: u32) {
    w.bb(
        [0xE000, 0xF000][path as usize] + ((addr & 0xFF) << 2),
        mask,
        v,
    );
    w.delay(1);
}

fn p13(reg: u32, path: u8) -> u32 {
    reg + (u32::from(path) << 13)
}

// rtw8852b_rfk.c:3097-3108.
fn exp_disable(w: &mut Expect) {
    w.bb(0x5820, 1 << 31, 0);
    w.bb(0x5818, 0x1800_0000, 1);
    w.bb(0x58E4, 1 << 14, 1);
    w.bb(0x7820, 1 << 31, 0);
    w.bb(0x7818, 0x1800_0000, 1);
    w.bb(0x78E4, 1 << 14, 1);
}

// rtw8852b_rfk.c:2719-2745.
fn exp_rf_sys(w: &mut Expect, p: u8, g2: bool) {
    w.rf_write(p, 0x7F, if g2 { 1 << 1 } else { 1 << 8 }, 1);
    table(w, &TSSI_SYS_DEFS);
    table(
        w,
        match (p, g2) {
            (0, true) => &TSSI_SYS_A_DEFS_2G,
            (0, false) => &TSSI_SYS_A_DEFS_5G,
            (_, true) => &TSSI_SYS_B_DEFS_2G,
            (_, false) => &TSSI_SYS_B_DEFS_5G,
        },
    );
}

// rtw8852b_rfk.c:2831-2930, with Linux's own loops.
fn exp_tmeter(w: &mut Expect, p: u8, thermal: u8, up: &TrkRow, down: &TrkRow) {
    let tm = p13(0x5810, p);
    let rfctm = p13(0x5864, p);
    let base = [0x5C00, 0x7C00][p as usize];
    w.bb(tm, 1 << 16, 0);
    w.bb(tm, 1 << 24, 1);
    if thermal == 0xFF {
        w.bb(tm, 0xFC00, 32);
        w.bb(rfctm, 0x03F0_0000, 32);
        for i in (0..64).step_by(4) {
            w.write(0x10000 + base + i, 0);
        }
    } else {
        w.bb(tm, 0xFC00, thermal.into());
        w.bb(rfctm, 0x03F0_0000, thermal.into());
        let mut ofst = [0i8; 64];
        let mut i = 0;
        for o in ofst.iter_mut().take(32) {
            *o = if i < 30 {
                let v = -down[i];
                i += 1;
                v
            } else {
                -down[29]
            };
        }
        let mut i = 1;
        let mut j = 63;
        while j >= 32 {
            ofst[j] = if i < 30 {
                let v = up[i];
                i += 1;
                v
            } else {
                up[29]
            };
            j -= 1;
        }
        for i in (0..64).step_by(4) {
            let mut v = 0u32;
            for k in 0..4 {
                v |= u32::from(ofst[i + k] as u8) << (8 * k);
            }
            w.write(0x10000 + base + i as u32, v);
        }
    }
    w.bb(rfctm, 1 << 26, 1);
    w.bb(rfctm, 1 << 26, 0);
}

// rtw8852b_rfk.c:3045-3095.
fn exp_enable(w: &mut Expect) {
    for p in 0..2u8 {
        w.bb(p13(0x5814, p), 1 << 11, 0);
        w.bb(p13(0x58E4, p), 0x000F_F800, 0x010);
        w.bb(p13(0x58E4, p), 1 << 14, 0);
        w.bb(p13(0x5820, p), 1 << 31, 0);
        w.bb(p13(0x5820, p), 1 << 31, 1);
        rf_direct(w, p, 0x1_0055, 1 << 7, 1);
        w.bb(p13(0x5818, p), 0x1800_0000, 3);
        w.bb(p13(0x5818, p), 0xFF, 0xC0);
        w.bb(p13(0x5818, p), 1 << 28, 0);
        w.bb(p13(0x5818, p), 1 << 28, 1);
    }
}

// rtw8852b_rfk.c:3300-3353 for `cck` and `mcs` DE values per path.
fn exp_de(w: &mut Expect, cck: [i32; 2], mcs: [i32; 2]) {
    for p in 0..2usize {
        w.bb([0x5858, 0x7858][p], 0x003F_F000, cck[p] as u32);
        w.bb([0x5860, 0x7860][p], 0x003F_F000, cck[p] as u32);
        w.bb_read([0x5858, 0x7858][p]);
        for reg in [0x5838, 0x5840, 0x5848, 0x5850, 0x5828, 0x5830] {
            w.bb(reg + 0x2000 * p as u32, 0x003F_F000, mcs[p] as u32);
        }
        w.bb_read([0x5838, 0x7838][p]);
    }
}

fn exp_dump(w: &mut Expect, p: u8) {
    for reg in [
        0x5600, 0x5604, 0x5630, 0x5634, 0x5638, 0x563C, 0x5640, 0x5644,
    ] {
        w.bb_read(p13(reg, p));
    }
}

#[test]
fn efuse_parsing_reads_rtw8852bx_efuse() {
    let mut logical = vec![0xFFu8; 0x300];
    for i in 0..32 {
        logical[0x210 + i] = i as u8;
        logical[0x23A + i] = 0x80 | i as u8;
    }
    logical[0x2D0] = 0x1D;
    logical[0x2D1] = 0x1E;
    let mut trim = [[0u8; 8]; 2];
    trim[0][3] = 0xFE;
    trim[1][7] = 0x05;
    let e = TssiEfuse::from_logical(&logical, trim);
    assert_eq!(e.thermal, [0x1D, 0x1E]);
    assert_eq!(e.cck[0], [0, 1, 2, 3, 4, 5]);
    // bw40_tssi at 6..11, then (after rsvd[7]) the 5 GHz ones at 18..32.
    assert_eq!(e.mcs[0][..5], [6, 7, 8, 9, 10]);
    assert_eq!(e.mcs[0][5], 18);
    assert_eq!(e.mcs[0][18], 31);
    assert_eq!(e.cck[1][0], 0x80u8 as i8);
    assert_eq!(e.mcs[1][18], 0x9Fu8 as i8);
    assert_eq!(e.trim[0][3], -2);
    assert_eq!(e.trim[1][7], 5);
    // A short map reads as unprogrammed.
    let short = TssiEfuse::from_logical(&logical[..0x220], [[0; 8]; 2]);
    assert_eq!(short.thermal, [0xFF, 0xFF]);
    assert_eq!(short.mcs[0][5], -1);
    assert_eq!(short.cck[1], [-1; 6]);
}

/// An element walk image: an MFW container with one entry, then `elements`
/// (id, aid, head, contents) at 16-byte alignment.
fn image(elements: &[(u32, u16, [u8; 8], Vec<u8>)]) -> Vec<u8> {
    let mut f = vec![0u8; 0x40];
    f[0] = 0xFF;
    f[1] = 1;
    // Entry 0: shift 0x20, size 0x10 -> elements start at 0x30.
    f[16 + 4..16 + 8].copy_from_slice(&0x20u32.to_le_bytes());
    f[16 + 8..16 + 12].copy_from_slice(&0x10u32.to_le_bytes());
    f.truncate(0x30);
    for (id, aid, head, contents) in elements {
        let mut h = vec![0u8; 32];
        h[0..4].copy_from_slice(&id.to_le_bytes());
        h[4..8].copy_from_slice(&(contents.len() as u32).to_le_bytes());
        h[12..14].copy_from_slice(&aid.to_le_bytes());
        h[24..32].copy_from_slice(head);
        f.extend(h);
        f.extend(contents);
        while !f.len().is_multiple_of(16) {
            f.push(0);
        }
    }
    // A tail so the last element does not end the file.
    f.extend([0u8; 48]);
    f
}

fn trk_element(bitmap: u32, rows: usize) -> ([u8; 8], Vec<u8>) {
    let mut head = [0u8; 8];
    head[..4].copy_from_slice(&bitmap.to_le_bytes());
    let contents = (0..rows * 30)
        .map(|i| (i % 30) as u8 + (i / 30) as u8 * 2)
        .collect();
    (head, contents)
}

#[test]
fn txpwr_trk_element_is_built_as_linux_builds_it() {
    let (head, contents) = trk_element(0xFFF0, 20);
    let f = image(&[(ID_TXPWR_TRK, 0, head, contents)]);
    let t = TxpwrTrk::from_firmware(&f, 0);
    assert!(t.from_file);
    // 5GB_N rows 0-2, 5GB_P 3-5, 5GA_N 6-8, 5GA_P 9-11, then 2G 12-19.
    assert_eq!(t.row(TRK_5GB_N, 0)[1], 1);
    assert_eq!(t.row(TRK_5GA_P, 2)[0], 22);
    assert_eq!(t.row(TRK_2GB_N, 0)[0], 24);
    assert_eq!(t.row(TRK_2GA_P, 0)[29], 30 + 29);
    assert_eq!(t.row(15, 0)[0], 38);
    assert!(t.delta[0].is_empty());

    // Another aid's element is skipped: the built-in table.
    let (head, contents) = trk_element(0xFFF0, 20);
    let f = image(&[(ID_TXPWR_TRK, 7, head, contents)]);
    assert_eq!(TxpwrTrk::from_firmware(&f, 0), TxpwrTrk::built_in());
    // A missing needed type, or rows past the size: the built-in table.
    let (head, contents) = trk_element(0x7FF0, 19);
    let f = image(&[(ID_TXPWR_TRK, 0, head, contents)]);
    assert_eq!(TxpwrTrk::from_firmware(&f, 0), TxpwrTrk::built_in());
    let (head, contents) = trk_element(0xFFF0, 19);
    let f = image(&[(ID_TXPWR_TRK, 0, head, contents)]);
    assert_eq!(TxpwrTrk::from_firmware(&f, 0), TxpwrTrk::built_in());
    // No container at all.
    assert_eq!(TxpwrTrk::from_firmware(&[0; 8], 0), TxpwrTrk::built_in());
    // 6 GHz types advance by four rows.
    let (head, contents) = trk_element(0xFFF1, 24);
    let f = image(&[(ID_TXPWR_TRK, 0, head, contents)]);
    let t = TxpwrTrk::from_firmware(&f, 0);
    assert_eq!(t.delta[0].len(), 4);
    assert_eq!(t.row(TRK_5GB_N, 0)[0], 8);
}

#[test]
fn built_in_trk_rows_are_rtw8852b_table_rows() {
    let t = TxpwrTrk::built_in();
    assert!(!t.from_file);
    assert_eq!(t.row(TRK_5GB_N, 2)[29], 12);
    assert_eq!(t.row(TRK_5GA_P, 1)[29], 9);
    assert_eq!(t.row(TRK_2GB_N, 0)[28], -2);
    assert_eq!(t.row(14, 0)[29], -3);
    assert_eq!(t.row(15, 0)[6], 1);
    assert_eq!(t.row(TRK_2GA_N, 0), [0; 30]);
}

#[test]
#[ignore = "oracle: STELA_REALTEK_WIFI_IMAGES"]
fn real_8852b_fw_2_carries_the_tracking_deltas() {
    let root = std::path::PathBuf::from(std::env::var("STELA_REALTEK_WIFI_IMAGES").unwrap());
    let b = std::fs::read(root.join("rtw89/rtw8852b_fw-2.bin")).unwrap();
    let t = TxpwrTrk::from_firmware(&b, 0);
    assert!(t.from_file);
    // The pinned file's rows are rtw8852b_table.c's.
    let built = TxpwrTrk::built_in();
    for ty in 4..16 {
        assert_eq!(t.delta[ty], built.delta[ty], "type {ty}");
    }
}

#[test]
fn table_spot_checks() {
    assert!(matches!(
        TSSI_SYS_DEFS[8],
        Wm(0x318, 0xFFFF_FFFF, 0x2001_2041)
    ));
    assert!(matches!(
        TSSI_INIT_TXPWR_DEFS_A[38],
        Wm(0x58F4, 0xF_FFFF, 0x0)
    ));
    assert!(matches!(TSSI_DAC_GAIN_DEFS_A[0], Wm(0x58B0, 0x400, 0x1)));
    assert!(matches!(TSSI_DAC_GAIN_DEFS_B[0], Wm(0x78B0, 0xFFF, 0x0)));
    assert!(matches!(
        TSSI_ALIGN_B_5G3_ALL_DEFS[3],
        Wm(0x7630, 0x3FFF_FFFF, 0x0090_03DA)
    ));
    assert!(matches!(TSSI_SLOPE_DEFS_B[2], Wm(0x7814, 0x2000_0000, 0x1)));
    assert!(matches!(PMAC_HT20_MCS7[0], Wm(0x4580, 0xFFFF, 0x0)));
    assert!(matches!(PMAC_HT20_MCS7[5], Wm(0x4578, 0xFF_FFFF, 0x2_018B)));
    assert_eq!(TSSI_DAC_GAIN_DEFS_A.len(), 52);
    assert_eq!(TSSI_DAC_GAIN_DEFS_B.len(), 51);
}

#[test]
fn groups_and_indices_follow_linux() {
    assert_eq!(ch_to_idx(1), 0);
    assert_eq!(ch_to_idx(36), 14);
    assert_eq!(ch_to_idx(100), 29);
    assert_eq!(ch_to_idx(165), 60);
    assert_eq!(ofdm_group(42), (5, true));
    assert_eq!(ofdm_group(173), (18, false));
    assert_eq!(trim_group(40), 2);
    assert_eq!(cck_group(14), 5);
    // An extra group's mean truncates toward zero: (-3 + -4) / 2 = -3.
    let mut e = TssiEfuse::default();
    e.mcs[0][5] = -3;
    e.mcs[0][6] = -4;
    assert_eq!(ofdm_de(&e, 0, 42), -3);
    assert_eq!(sign_extend32(0x1C9, 8), -55);
    assert_eq!(sign_extend32(0x0FF, 8), 255);
}

/// `rtw8852b_tssi_scan`'s trace on `chan` for [`state`], without saved
/// alignments.
fn exp_scan(w: &mut Expect, chan: &Chan, s: &Tssi) {
    let g2 = chan.band == HwBand::G2;
    exp_disable(w);
    for p in 0..2u8 {
        exp_rf_sys(w, p, g2);
        let (up, down) = match (p, chan.subband) {
            (0, Subband::G2) => (s.trk.row(TRK_2GA_P, 0), s.trk.row(TRK_2GA_N, 0)),
            (_, Subband::G2) => (s.trk.row(TRK_2GB_P, 0), s.trk.row(TRK_2GB_N, 0)),
            (0, _) => (s.trk.row(TRK_5GA_P, 0), s.trk.row(TRK_5GA_N, 0)),
            (_, _) => (s.trk.row(TRK_5GB_P, 0), s.trk.row(TRK_5GB_N, 0)),
        };
        exp_tmeter(w, p, s.efuse.thermal[p as usize], &up, &down);
        let align: &[Step] = match (p, g2) {
            (0, true) => &TSSI_ALIGN_A_2G_ALL_DEFS,
            (0, false) => &TSSI_ALIGN_A_5G1_ALL_DEFS,
            (_, true) => &TSSI_ALIGN_B_2G_ALL_DEFS,
            (_, false) => &TSSI_ALIGN_B_5G1_ALL_DEFS,
        };
        table(w, align);
    }
    exp_enable(w);
}

/// The DE values of [`efuse`] on `ch`, from Linux's group functions written
/// out by hand for channels 1 and 36.
fn de_of(channel: u8) -> ([i32; 2], [i32; 2]) {
    let e = efuse();
    match channel {
        // CCK group 0, MCS group 0, trim group 0.
        1 => (
            [
                i32::from(e.cck[0][0] + e.trim[0][0]),
                i32::from(e.cck[1][0] + e.trim[1][0]),
            ],
            [
                i32::from(e.mcs[0][0] + e.trim[0][0]),
                i32::from(e.mcs[1][0] + e.trim[1][0]),
            ],
        ),
        // CCK group 0 (default), MCS group 5, trim group 2.
        36 => (
            [
                i32::from(e.cck[0][0] + e.trim[0][2]),
                i32::from(e.cck[1][0] + e.trim[1][2]),
            ],
            [
                i32::from(e.mcs[0][5] + e.trim[0][2]),
                i32::from(e.mcs[1][5] + e.trim[1][2]),
            ],
        ),
        _ => unreachable!(),
    }
}

#[test]
fn tssi_scan_on_2g_matches_linux() {
    let mut m = model();
    let mut s = state();
    let c = ch(HwBand::G2, 1);
    tssi_scan(&mut m, &mut s, &c).unwrap();
    assert_eq!(s.mode(), [true, true]);
    let mut w = Expect::new();
    exp_scan(&mut w, &c, &state());
    let (cck, mcs) = de_of(1);
    exp_de(&mut w, cck, mcs);
    assert_eq!(m.mmio_rf_ops(), w.ops);
}

#[test]
fn tssi_scan_on_5g_ch36_matches_linux() {
    let mut m = model();
    let mut s = state();
    let c = ch(HwBand::G5, 36);
    tssi_scan(&mut m, &mut s, &c).unwrap();
    let mut w = Expect::new();
    exp_scan(&mut w, &c, &state());
    let (cck, mcs) = de_of(36);
    exp_de(&mut w, cck, mcs);
    assert_eq!(m.mmio_rf_ops(), w.ops);
    // Path A's thermal 0x20 in the meter, path B's 0xFF as 32.
    assert_eq!(m.get32(0x15810) & 0xFC00, 0x20 << 10);
    assert_eq!(m.get32(0x17810) & 0xFC00, 32 << 10);
    // The first offset word of path A: -down[0..4] of 5GA_N row 0.
    assert_eq!(m.get32(0x15C00), 0xFFFF_0000);
}

// rtw8852b_common.c:1529-1548.
fn exp_cfg_tx_path(w: &mut Expect, tx: Option<u8>) {
    w.bb(0x09A4, 0x1C, 7);
    match tx {
        Some(0) => {
            w.bb(0x458C, 0xF000_0000, 1);
            w.bb(0x45B4, 0x001E_0000, 0);
        }
        Some(_) => {
            w.bb(0x458C, 0xF000_0000, 2);
            w.bb(0x45B4, 0x001E_0000, 0);
        }
        None => {}
    }
}

// rtw8852b_common.c:1608-1651.
fn exp_btg(w: &mut Expect, en: bool) {
    let e = u32::from(en);
    w.bb(0x4738, 1 << 19, e);
    w.bb(0x4738, 1 << 22, 0);
    w.bb(0x476C, 0xFF00_0000, if en { 0x20 } else { 0x1A });
    w.bb(0x4778, 0xFF, if en { 0x30 } else { 0x2A });
    w.bb(0x4AA4, 1 << 19, e);
    w.bb(0x4AA4, 1 << 22, e);
    w.bb(0x0980, 0x001E_0000, if en { 0 } else { 0xC });
    w.bb(0x49C4, 1 << 14, e);
    w.bb(0x49C0, 0x03C0_0000, if en { 2 } else { 0 });
    w.bb(0x4420, 1 << 31, 1);
    w.bb(0x0C6C, 1 << 21, e);
}

// rtw8852b_common.c:1653-1702 for RF_A (1), RF_B (2) or RF_ABCD (15),
// with no gain offset to write.
fn exp_rx_path(w: &mut Expect, rx: u8, g2: bool) {
    if rx == 1 || rx == 2 {
        let a = u32::from(rx);
        w.bb(0x49C4, 0xF, a);
        w.bb(0x49C0, 0x0003_C000, a);
        w.bb(0x49C0, 0x003C_0000, a);
        w.bb(0x0D18, 0x300, 0);
        w.bb(0x0D18, 0x0060_0000, 0);
        w.bb(0x0D80, 0x3FC0, 4);
        w.bb(0x0D80, 0x0001_C000, 0);
        w.bb(0x0D80, 0x0380_0000, 0);
    }
    exp_btg(w, g2 && rx == 2);
    let rstb = if rx == 1 { 0x58DC } else { 0x78DC };
    w.bb(rstb, 0xC000_0000, 1);
    w.bb(rstb, 0xC000_0000, 3);
}

// rtw8852b_common.c:1440-1517 in PKTS_TX mode, 100 packets every 5000.
fn exp_pmac(w: &mut Expect, enable: bool, g2: bool) {
    if !enable {
        w.bb(0x09C4, 1 << 4, 0);
        w.bb(0x0C3C, 1 << 9, 0);
        if g2 {
            w.bb(0x2344, 1 << 31, 0);
        }
        return;
    }
    w.bb(0x0980, 1, 1);
    w.bb(0x0980, 1 << 16, 1);
    w.bb(0x0988, 0xFFF, 0x3F);
    w.bb(0x0704, 1 << 1, 0);
    w.bb(0x0C3C, 1 << 9, 1);
    w.bb(0x2344, 1 << 31, 1);
    w.bb(0x0704, 1 << 1, 1);
    w.bb(0x09C4, 1 << 4, 1);
    w.bb(0x09C4, 0xFFFF_FF00, 5000);
    w.bb(0x09C8, 0xFFFF_FFFF, 100);
    w.bb(0x09C0, 1, 1);
    w.bb(0x09C0, 1, 0);
}

// _tssi_hw_tx(enable) on a path (Some) or RF_PATH_ABCD (None).
fn exp_hw_tx_on(w: &mut Expect, tx: Option<u8>, pwr: i16, g2: bool) {
    table(w, &PMAC_HT20_MCS7);
    exp_cfg_tx_path(w, tx);
    exp_rx_path(w, tx.map_or(15, |p| p + 1), g2);
    w.bb(0x09A4, 1 << 16, 1);
    w.bb(0x4594, 0x7FC0_0000, i32::from(pwr) as u32);
    exp_pmac(w, true, g2);
}

/// `_tssi_alimentk` on 2.4 GHz for path `p` up to the code word reports,
/// with `ready` reports (the CW register read once per sample).
fn exp_alimentk_reports(w: &mut Expect, p: u8, ready: bool) -> bool {
    // rtw8852bx_bb_backup_tssi.
    w.bb_read(0x458C);
    w.bb_read(0x49C4);
    for reg in [0x12AC, 0x12B0, 0x32AC, 0x32B0] {
        w.bb_read(reg);
    }
    w.bb_read(0x4594);
    for reg in [
        0x5820, 0x7820, 0x4978, 0x58E4, 0x78E4, 0x49C0, 0x0D18, 0x0D80,
    ] {
        w.bb_read(reg);
    }
    w.bb(0x5820, 0xF000, 8);
    w.bb(0x7820, 0xF000, 8);
    w.bb(0x58E4, 0x3800, 2);
    w.bb(0x78E4, 0x3800, 2);
    let cw = [0x1C18, 0x3C18][p as usize];
    for (j, pwr) in [48i16, 20].into_iter().enumerate() {
        w.bb(p13(0x5820, p), 1 << 31, 0);
        w.bb(p13(0x5820, p), 1 << 31, 1);
        w.bb_read(0x1A40);
        w.bb_read(p13(0x5820, p));
        exp_hw_tx_on(w, if j == 0 { Some(p) } else { None }, pwr, true);
        w.bb_read(0x1A40);
        if !ready {
            for _ in 0..100 {
                w.bb_read(cw);
                w.delay(30);
                w.bb_read(0x1A40);
            }
            exp_pmac(w, false, true);
            return false;
        }
        w.bb_read(cw);
        w.bb_read(cw);
        exp_pmac(w, false, true);
        w.bb_read(0x1A40);
    }
    true
}

/// `_tssi_alimentk`'s `out:` for a 2.4 GHz run whose backups read `saved`
/// and whose TSSI backup read `bak` (TX path, RX path, RF modes, power).
fn exp_alimentk_out(w: &mut Expect, saved: [u32; 8], bak: (u32, u32, [u32; 4], u32)) {
    for (reg, v) in [
        0x5820, 0x7820, 0x4978, 0x58E4, 0x78E4, 0x49C0, 0x0D18, 0x0D80,
    ]
    .into_iter()
    .zip(saved)
    {
        w.bb(reg, 0xFFFF_FFFF, v);
    }
    w.bb(0x458C, 0xF000_0000, bak.0);
    w.bb(0x45B4, 0x001E_0000, if bak.0 == 3 { 4 } else { 0 });
    w.bb(0x49C4, 0xF, bak.1);
    w.bb(0x09A4, 1 << 16, 1);
    for (reg, v) in [0x12AC, 0x12B0, 0x32AC, 0x32B0].into_iter().zip(bak.2) {
        w.bb(reg, 0xFFFF_FFFF, v);
    }
    w.bb(0x4594, 0x7FC0_0000, bak.3);
    // tx_mode_switch(0).
    w.bb(0x0980, 1, 0);
    w.bb(0x0980, 1 << 16, 0);
    w.bb(0x0988, 0xFFF, 0);
    w.bb(0x0994, 0xF0, 0);
    w.bb(0x09A4, 1 << 10, 0);
    w.bb(0x09A4, 0x1C, 0);
    w.bb(0x09A4, 1 << 16, 0);
}

/// A model whose path A code word reads `a` then `b`, path B's `c` then `d`
/// (each value read twice: the ready bit, then the word); `ready` false
/// keeps them never ready.
fn cw_model(a: u32, b: u32, c: u32, d: u32, ready: bool) -> RegisterModel {
    let mut m = model();
    for (reg, first, second) in [(0x11C18, a, b), (0x13C18, c, d)] {
        let n = Cell::new(0u32);
        m.on_read(
            reg,
            Box::new(move |_| {
                if !ready {
                    return 0;
                }
                let k = n.get();
                n.set(k + 1);
                (1 << 16) | if k < 2 { first } else { second }
            }),
        );
    }
    m
}

/// The fixed part of a full `rtw8852b_tssi` on 2.4 GHz ch 1 before path
/// `p`'s alimentk: its tables, the scheduler pause (MAC registers, not in
/// the BB view) and `_wait_rx_mode` on both paths.
fn exp_path_setup(w: &mut Expect, s: &Tssi, p: u8) {
    exp_rf_sys(w, p, true);
    let a = p == 0;
    if a {
        table(w, &TSSI_INIT_TXPWR_DEFS_A);
        table(w, &TSSI_INIT_TXPWR_HE_TB_DEFS_A);
        table(w, &TSSI_DCK_DEFS_A);
    } else {
        table(w, &TSSI_INIT_TXPWR_DEFS_B);
        table(w, &TSSI_INIT_TXPWR_HE_TB_DEFS_B);
        table(w, &TSSI_DCK_DEFS_B);
    }
    let (up, down) = if a {
        (s.trk.row(TRK_2GA_P, 0), s.trk.row(TRK_2GA_N, 0))
    } else {
        (s.trk.row(TRK_2GB_P, 0), s.trk.row(TRK_2GB_N, 0))
    };
    exp_tmeter(w, p, s.efuse.thermal[p as usize], &up, &down);
    if a {
        table(w, &TSSI_DAC_GAIN_DEFS_A);
        table(w, &TSSI_SLOPE_A_DEFS_2G);
        table(w, &TSSI_ALIGN_A_2G_ALL_DEFS);
        table(w, &TSSI_SLOPE_DEFS_A);
    } else {
        table(w, &TSSI_DAC_GAIN_DEFS_B);
        table(w, &TSSI_SLOPE_B_DEFS_2G);
        table(w, &TSSI_ALIGN_B_2G_ALL_DEFS);
        table(w, &TSSI_SLOPE_DEFS_B);
    }
    w.rf_read(0, 0x00);
    w.rf_read(1, 0x00);
}

/// The backups both alimentk runs read on this model: the BB registers as
/// the tables left them before path `p`'s run.
fn saved_of(m_regs: &dyn Fn(u32) -> u32) -> [u32; 8] {
    [
        0x5820, 0x7820, 0x4978, 0x58E4, 0x78E4, 0x49C0, 0x0D18, 0x0D80,
    ]
    .map(|r| m_regs(0x10000 + r))
}

#[test]
fn tssi_on_2g_ch1_aligns_both_paths_as_linux() {
    // Path A: 200 at 48 and 150 at 20; path B: 210 and 150.
    let mut m = cw_model(200, 150, 210, 150, true);
    let mut regs = H2cReg::after_download();
    let mut s = state();
    let c = ch(HwBand::G2, 1);
    let report = tssi(&mut m, &mut regs, &mut s, &c).unwrap();
    assert_eq!(
        report,
        TssiReport {
            aligned: [true, true],
            rx_mode_timed_out: [false, false],
            reloaded: [false, false],
            sch: Sch::default(),
        }
    );
    assert_eq!(s.mode(), [true, true]);
    // Hand-computed alignments (rtw8852b_rfk.c:3642-3662): path A's
    // defaults from 0x5630 = 0x01EF27AF are 30, -55 and -81, so offset 1 is
    // 200 - 56 - 150 + 30 = 24, the difference -6, offsets 2 and 3 -61 and
    // -87: 24 << 20 | 0x3C3 << 10 | 0x3A9.
    assert_eq!(m.get32(0x15630), 0x018F_0FA9);
    assert_eq!(m.get32(0x1563C), 0x018F_0FA9);
    // Path B's defaults from 0x7630 = 0x01FF2BB5 are 31, -54 and -75: 210 -
    // 56 - 150 + 31 = 35, difference 4, -50 and -71.
    assert_eq!(m.get32(0x17630), 0x023F_3BB9);
    assert_eq!(s.alignment_done()[0], [true, false, false, false]);
    assert_eq!(s.alignment_value[0][0][0], 0x018F_0FA9);
    assert_eq!(s.alignment_value[1][0][2], 0x023F_3BB9);
    assert!(s.check_backup_aligmk[0][0] && s.check_backup_aligmk[1][0]);

    // The whole BB/RF trace.
    let mut w = Expect::new();
    exp_disable(&mut w);
    let fresh = state();
    // Path A.
    exp_path_setup(&mut w, &fresh, 0);
    let saved_a = saved_of(&|r| reg_of(&w, r));
    let bak_a = (0, 0, [0; 4], 0);
    exp_alimentk_reports(&mut w, 0, true);
    for k in [1usize, 2, 3] {
        w.bb_read([0x5634, 0x5630, 0x5630, 0x5630][k]);
    }
    w.bb(0x5630, 0x3FFF_FFFF, 0x018F_0FA9);
    w.bb(0x563C, 0x3FFF_FFFF, 0x018F_0FA9);
    w.bb_read(0x5634);
    for _ in 0..3 {
        w.bb_read(0x5630);
    }
    for _ in 0..2 {
        for reg in [0x5630, 0x5634, 0x563C, 0x5640] {
            w.bb_read(reg);
        }
    }
    exp_alimentk_out(&mut w, saved_a, bak_a);
    // Path B.
    exp_path_setup(&mut w, &fresh, 1);
    let saved_b = saved_of(&|r| reg_of(&w, r));
    let bak_b = (
        reg_of(&w, 0x1458C) >> 28,
        reg_of(&w, 0x149C4) & 0xF,
        [0x12AC, 0x12B0, 0x32AC, 0x32B0].map(|r| reg_of(&w, 0x10000 + r)),
        reg_of(&w, 0x14594) >> 22 & 0x1FF,
    );
    exp_alimentk_reports(&mut w, 1, true);
    for k in [1usize, 2, 3] {
        w.bb_read([0x7634, 0x7630, 0x7630, 0x7630][k]);
    }
    w.bb(0x7630, 0x3FFF_FFFF, 0x023F_3BB9);
    w.bb(0x763C, 0x3FFF_FFFF, 0x023F_3BB9);
    w.bb_read(0x7634);
    for _ in 0..3 {
        w.bb_read(0x7630);
    }
    for _ in 0..2 {
        for reg in [0x7630, 0x7634, 0x763C, 0x7640] {
            w.bb_read(reg);
        }
    }
    let tx_pwr = sign_extend32(bak_b.3, 8) as u32;
    exp_alimentk_out(&mut w, saved_b, (bak_b.0, bak_b.1, bak_b.2, tx_pwr));
    exp_enable(&mut w);
    let (cck, mcs) = de_of(1);
    exp_de(&mut w, cck, mcs);
    same(&bb_rf(&m), &w.ops);
}

/// The value the expected trace's register copy holds for MMIO `reg`: the
/// last write to it, else 0.
fn reg_of(w: &Expect, reg: u32) -> u32 {
    w.ops
        .iter()
        .rev()
        .find_map(|op| match *op {
            Op::W32(r, v) if r == reg => Some(v),
            _ => None,
        })
        .unwrap_or(0)
}

#[test]
fn a_report_that_never_comes_leaves_the_default_and_a_rerun_aligns() {
    let mut m = cw_model(0, 0, 0, 0, false);
    let mut regs = H2cReg::after_download();
    let mut s = state();
    let c = ch(HwBand::G2, 1);
    let report = tssi(&mut m, &mut regs, &mut s, &c).unwrap();
    assert_eq!(report.aligned, [false, false]);
    assert_eq!(s.mode(), [true, true]);
    assert_eq!(s.alignment_done(), [[false; 4]; 2]);
    // The default alignment stays.
    assert_eq!(m.get32(0x15630), 0x01EF_27AF);
    // Each path: 100 samples of its code word 30 us apart, then the burst
    // stopped (the first power only).
    let ops = bb_rf(&m);
    let samples = |reg| ops.iter().filter(|op| **op == Op::R32(reg)).count();
    assert_eq!(samples(0x13C18), 100);
    assert_eq!(ops.iter().filter(|op| **op == Op::Delay(30)).count(), 200);
    let samples = samples(0x11C18);
    assert_eq!(samples, 100);
}

#[test]
fn a_later_run_on_the_same_channel_reloads_its_alignment() {
    let mut m = cw_model(200, 150, 210, 150, true);
    let mut regs = H2cReg::after_download();
    let mut s = state();
    let c = ch(HwBand::G2, 1);
    tssi(&mut m, &mut regs, &mut s, &c).unwrap();
    // Wipe the registers' alignment and run again.
    m.set32(0x15630, 0);
    let before = m.trace.len();
    let report = tssi(&mut m, &mut regs, &mut s, &c).unwrap();
    assert_eq!(report.aligned, [true, true]);
    assert_eq!(report.reloaded, [true, true]);
    // The default table rewrote it, then the reload put the backup back.
    assert_eq!(m.get32(0x15630), 0x018F_0FA9);
    let tail = &m.trace[before..];
    assert!(!tail.contains(&Op::R32(0x11C18)));
    // The reload: ALIM1/3/2/4 written whole, then the eight dump reads.
    let mut w = Expect::new();
    for reg in [0x5630, 0x5634, 0x563C, 0x5640] {
        w.bb(reg, 0xFFFF_FFFF, 0);
    }
    exp_dump(&mut w, 0);
    let pos = tail
        .iter()
        .position(|op| *op == Op::W32(0x15630, 0x018F_0FA9))
        .unwrap();
    assert_eq!(tail[pos + 7..pos + 15], w.ops[8..16]);
}

#[test]
fn scan_notify_start_does_nothing_in_tssi_mode_and_runs_tssi_otherwise() {
    let mut m = model();
    let mut regs = H2cReg::after_download();
    let mut s = state();
    let c = ch(HwBand::G2, 1);
    tssi_scan(&mut m, &mut s, &c).unwrap();
    let before = m.trace.len();
    assert_eq!(scan_notify(&mut m, &mut regs, &mut s, &c, true), Ok(None));
    assert_eq!(m.trace.len(), before);

    let mut m = cw_model(200, 150, 210, 150, true);
    let mut s = state();
    let r = scan_notify(&mut m, &mut regs, &mut s, &c, true).unwrap();
    assert_eq!(r.map(|r| r.aligned), Some([true, true]));
}

#[test]
fn scan_notify_end_resets_the_offsets_and_reloads_the_band() {
    let mut m = cw_model(200, 150, 210, 150, true);
    let mut regs = H2cReg::after_download();
    let mut s = state();
    let c = ch(HwBand::G2, 1);
    tssi(&mut m, &mut regs, &mut s, &c).unwrap();
    m.trace.clear();
    let mut w = Expect::new();
    for reg in [0x5818, 0x7818] {
        w.preset(0x10000 + reg, m.get32(0x10000 + reg));
    }
    for reg in [
        0x5630, 0x5634, 0x563C, 0x5640, 0x7630, 0x7634, 0x763C, 0x7640,
    ] {
        w.preset(0x10000 + reg, m.get32(0x10000 + reg));
    }
    assert_eq!(scan_notify(&mut m, &mut regs, &mut s, &c, false), Ok(None));
    w.bb_read(0x5818);
    w.bb_read(0x7818);
    w.bb(0x5818, 0xFF, 0xC0);
    w.bb(0x7818, 0xFF, 0xC0);
    w.bb(0x5818, 1 << 28, 0);
    w.bb(0x5818, 1 << 28, 1);
    w.bb(0x7818, 1 << 28, 0);
    w.bb(0x7818, 1 << 28, 1);
    for p in 0..2u8 {
        let v = s.alignment_value[p as usize][0];
        for (reg, v) in [0x5630, 0x5634, 0x563C, 0x5640].into_iter().zip(v) {
            w.bb(p13(reg, p), 0xFFFF_FFFF, v);
        }
        exp_dump(&mut w, p);
    }
    w.bb_read(0x5818);
    w.bb_read(0x7818);
    assert_eq!(m.mmio_rf_ops(), w.ops);
}

#[test]
fn tssi_scan_with_a_saved_band_reloads_it() {
    let mut m = cw_model(200, 150, 210, 150, true);
    let mut regs = H2cReg::after_download();
    let mut s = state();
    tssi(&mut m, &mut regs, &mut s, &ch(HwBand::G2, 1)).unwrap();
    m.set32(0x15630, 0);
    // Channel 6: same band, no per-channel backup, the band's value.
    tssi_scan(&mut m, &mut s, &ch(HwBand::G2, 6)).unwrap();
    assert_eq!(m.get32(0x15630), 0x018F_0FA9);
    assert_eq!(m.get32(0x17630), 0x023F_3BB9);
}

#[test]
fn ctrl_rx_path_writes_the_gain_offset_as_dm_does() {
    let mut gain = no_gain();
    gain.rx_gain.valid = true;
    gain.rx_gain.offset[0][1] = -3;
    gain.rx_gain.offset[1][1] = 2;
    gain.gain_comp = Some([[1, 2, 3, 4, 5], [-1, -2, -3, -4, -5]]);
    gain.bases = [-8, 12];
    let c = ch(HwBand::G2, 3);
    let mut m = RegisterModel::new();
    ctrl_rx_path(&mut m, &gain, RF_ABCD, &c).unwrap();
    let mut want = RegisterModel::new();
    let offset = GainOffset8852b {
        rx_gain: &gain.rx_gain,
        gain_comp: gain.gain_comp,
        bases: gain.bases,
    };
    dm::set_gain_offset_8852b_at(&mut want, &offset, 0, 1, true).unwrap();
    let n = want.trace.len();
    assert!(n > 0);
    assert_eq!(m.trace[..n], want.trace[..]);
    // RF_AB on 2.4 GHz shares the BT path.
    let mut m = RegisterModel::new();
    ctrl_rx_path(&mut m, &no_gain(), RF_AB, &c).unwrap();
    assert_eq!(m.get32(0x14738) & (1 << 19), 1 << 19);
    assert_eq!(m.get32(0x10D18) & 0x300, 0x100);
}

/// `got == want`, failing with the first difference and its neighbours.
fn same(got: &[Op], want: &[Op]) {
    if let Some(i) = (0..got.len().max(want.len())).find(|&i| got.get(i) != want.get(i)) {
        let lo = i.saturating_sub(4);
        panic!(
            "traces differ at {i} of {}/{}:\n got {:?}\nwant {:?}",
            got.len(),
            want.len(),
            &got[lo..(i + 4).min(got.len())],
            &want[lo..(i + 4).min(want.len())]
        );
    }
}
