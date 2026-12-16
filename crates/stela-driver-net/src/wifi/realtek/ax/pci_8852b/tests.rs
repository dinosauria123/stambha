use super::*;
use crate::wifi::realtek::ax::tests::model::{Op, RegisterModel};
use alloc::{boxed::Box, vec, vec::Vec};

/// The MDIO window clears its RFLAG/WFLAG at once, and DBI its flag byte.
fn phy_model() -> RegisterModel {
    let mut m = RegisterModel::new();
    m.on_read(
        0x10A0,
        Box::new(|m: &mut RegisterModel| m.get32(0x10A0) & !0x300),
    );
    m.on_read(0x1092, Box::new(|_: &mut RegisterModel| 0));
    m
}

#[test]
fn mdio_write_selects_the_page_then_raises_wflag() {
    let mut m = phy_model();
    write16_mdio(&mut m, 0x1D, 0x2F0C, PhyGen::Gen1).unwrap();
    // pci.c:2163-2175 then 2120-2145: data, address, page 0 of Gen1, WFLAG.
    assert_eq!(
        m.writes(),
        [
            Op::W16(0x10A4, 0x2F0C),
            Op::W8(0x10A0, 0x1D),
            Op::W16(0x10A0, 0x001D),
            Op::W16(0x10A0, 0x011D),
        ]
    );
    // Page 1 of Gen2 for an address from 0x20, RFLAG for a read.
    let mut m = phy_model();
    m.set32(0x10A4, 0xBEEF << 16);
    assert_eq!(read16_mdio(&mut m, 0x30, PhyGen::Gen2).unwrap(), 0xBEEF);
    assert_eq!(
        m.writes(),
        [
            Op::W8(0x10A0, 0x10),
            Op::W16(0x10A0, 0x3010),
            Op::W16(0x10A0, 0x3210),
        ]
    );
}

#[test]
fn mdio_times_out_when_the_flag_stays_up() {
    let mut m = RegisterModel::new();
    assert_eq!(
        read16_mdio(&mut m, 0x1B, PhyGen::Gen1),
        Err(AxError::Timeout {
            register: 0x10A0,
            mask: 1 << 9
        })
    );
    // 10 us interval (pci.c:2144).
    assert!(m.trace.contains(&Op::Delay(10)));
}

#[test]
fn dbi_reads_and_writes_a_config_byte() {
    let mut m = phy_model();
    m.set32(0x1098, 0x0001_0800);
    // pci.c:2256-2278: dword address, RFLAG, then the byte lane.
    assert_eq!(config_read8(&mut m, 0x82).unwrap(), 1);
    assert_eq!(config_read8(&mut m, 0x719).unwrap(), 0x08);
    // pci.c:2233-2254: byte lane, address with its lane's write enable, WFLAG.
    config_write8(&mut m, 0x719, 0x55).unwrap();
    assert_eq!(
        m.writes(),
        [
            Op::W16(0x1090, 0x0080),
            Op::W8(0x1092, 0x02),
            Op::W16(0x1090, 0x0718),
            Op::W8(0x1092, 0x02),
            Op::W8(0x1095, 0x55),
            Op::W16(0x1090, 0x2718),
            Op::W8(0x1092, 0x01),
        ]
    );
    assert!(m.trace.contains(&Op::R8(0x109A)));
    assert!(m.trace.contains(&Op::R8(0x1099)));
}

#[test]
fn phy_pre_init_matches_linux_sequence() {
    let mut m = phy_model();
    // Config 0x82 reads Gen1, config 0x719 has L1 on; the PHY's every
    // register reads 0x2F00, CALIB_EN (bit 13) set.
    m.set32(0x1098, 0x0001_0800);
    m.set32(0x10A4, 0x2F00 << 16);
    phy_pre_init(&mut m, (0x0074, 1 << 5)).unwrap();
    let mdio_read = |addr: u8, page: u16, flag_before: u16| {
        let low = u16::from(addr & 0x1F);
        let _ = flag_before;
        [
            Op::W8(0x10A0, addr & 0x1F),
            Op::W16(0x10A0, page << 12 | low),
            Op::W16(0x10A0, page << 12 | low | 0x200),
        ]
    };
    let mdio_write = |addr: u8, page: u16, data: u16| {
        let low = u16::from(addr & 0x1F);
        [
            Op::W16(0x10A4, data),
            Op::W8(0x10A0, addr & 0x1F),
            Op::W16(0x10A0, page << 12 | low),
            Op::W16(0x10A0, page << 12 | low | 0x100),
        ]
    };
    let mut want = vec![
        // l1off_pwroff, aphy_pwrcut, hci_ldo (pci.c:2669-2723).
        Op::W32(0x1008, 0),
        Op::W32(0x0004, 0),
        Op::W32(0x0070, 0x8000),
        Op::W32(0x0070, 0x8000),
    ];
    // dphy_delay: RAC_REG_REV2 CMU_EN_DLY = 1 (pci.c:2725).
    want.extend(mdio_read(0x1B, 0, 0));
    want.extend(mdio_write(0x1B, 0, 0x1F00));
    // autok_x: RAC_REG_FLD_0 AUTOK_N = 4 (pci.c:2388).
    want.extend(mdio_read(0x1D, 0, 0));
    want.extend(mdio_write(0x1D, 0, 0x2F0C));
    // auto_refclk_cal(false) (pci.c:2400): PHY rate, L1 off, CALIB_EN
    // cleared on page 1 of Gen1, L1 back.
    want.extend([
        Op::W16(0x1090, 0x0080),
        Op::W8(0x1092, 0x02),
        Op::W16(0x1090, 0x0718),
        Op::W8(0x1092, 0x02),
        Op::W8(0x1095, 0x00),
        Op::W16(0x1090, 0x2718),
        Op::W8(0x1092, 0x01),
    ]);
    want.extend(mdio_read(0x30, 1, 0));
    want.extend(mdio_write(0x30, 1, 0x0F00));
    want.extend([
        Op::W8(0x1095, 0x08),
        Op::W16(0x1090, 0x2718),
        Op::W8(0x1092, 0x01),
        // power_wake_ax(true).
        Op::W32(0x0074, 0x20),
        // set_sic, set_lbc (2 ms timer, FLAG, EN, written then set).
        Op::W32(0x13F0, 0),
        Op::W32(0x11D8, 0x83),
        Op::W32(0x11D8, 0x83),
        // set_dbg: DBG_CTRL bits, then EXP_CTRL's two-bit field = 1.
        Op::W32(0x11C0, 0x3),
        Op::W32(0x13F0, 0x1),
        // set_keep_reg.
        Op::W32(0x1000, 0x00C0_0000),
    ]);
    assert_eq!(m.writes(), want);
}

#[test]
fn a_link_neither_gen1_nor_gen2_fails_the_pre_init() {
    let mut m = phy_model();
    m.set32(0x1098, 0x0003_0000);
    m.set32(0x10A4, 0x2F00 << 16);
    assert!(matches!(
        phy_pre_init(&mut m, (0x0074, 1 << 5)),
        Err(AxError::Mac(_))
    ));
    // Nothing after the rate read: no L1 change, no wake.
    assert!(!m.writes().iter().any(|op| matches!(op, Op::W8(0x1095, _))));
    assert!(!m.writes().iter().any(|op| matches!(op, Op::W32(0x0074, _))));
}

#[test]
fn mode_op_matches_linux_sequence() {
    let mut m = RegisterModel::new();
    mode_op(&mut m).unwrap();
    assert_eq!(
        m.writes(),
        [
            // RXBD packet mode, TX burst 2048 B (7), RX burst 128 B (3),
            // multi-tag latency control.
            Op::W32(0x1000, 0),
            Op::W32(0x1000, 0x0700),
            Op::W32(0x1000, 0xC700),
            Op::W32(0x1000, 0xD700),
            // Eight tags; WD DMA idle and active intervals of 256 ns.
            Op::W32(0x13F0, 0x0007_0000),
            Op::W32(0x1004, 0x0100_0000),
            Op::W32(0x1004, 0x0101_0000),
            // Address info 8-byte mode.
            Op::W32(0x8810, 0x1),
            Op::W32(0x9A00, 0),
        ]
    );
}

#[test]
fn ltr_set_matches_linux_and_refuses_an_error_value() {
    let mut m = RegisterModel::new();
    ltr_set(&mut m).unwrap();
    assert_eq!(
        m.writes(),
        [
            Op::W32(0x8410, 0x43),
            Op::W32(0x8410, 0x2043),
            Op::W32(0x8410, 0x2743),
            Op::W32(0x8414, 0x28),
            Op::W32(0x8414, 0x0028_0028),
            Op::W32(0x8418, 0x9003_9003),
            Op::W32(0x841C, 0x880B_880B),
        ]
    );
    let mut bad = RegisterModel::new();
    bad.set32(0x8418, 0xEAEA_EAEA);
    assert!(ltr_set(&mut bad).is_err());
    let none: Vec<Op> = Vec::new();
    assert_eq!(bad.writes(), none);
}
