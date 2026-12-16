// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2019-2020  Realtek Corporation
extern crate std;
use super::*;
use crate::wifi::realtek::ax::elements::{
    ID_BB_GAIN, ID_BB_REG, ID_RADIO_A, ID_RADIO_B, ID_RADIO_C, ID_RF_NCTL, phy_tables,
    tests::{container, element, pairs},
};
use alloc::{string::ToString, vec::Vec};

/// The elements of a file: (id, slot) in file order.
fn file(elements: &[(u32, u8)]) -> Vec<u8> {
    let mut b = container(32, 5);
    for &(id, idx) in elements {
        element(&mut b, id, [0; 4], 0, idx, &pairs(&[(0x05, 0)]));
    }
    b
}

/// Every table, radio B in slot 0 and A in slot 1, as the pinned file has
/// them.
const ALL: [(u32, u8); 5] = [
    (ID_BB_REG, 0),
    (ID_BB_GAIN, 0),
    (ID_RADIO_A, 1),
    (ID_RADIO_B, 0),
    (ID_RF_NCTL, 0),
];

fn checked(elements: &[(u32, u8)]) -> Result<(), AxError> {
    let b = file(elements);
    check_tables(&phy_tables(&b, 0).unwrap())
}

#[test]
fn check_tables_accepts_every_table_with_radio_b_then_a() {
    assert_eq!(checked(&ALL), Ok(()));
}

#[test]
fn check_tables_refuses_a_missing_or_swapped_table() {
    for (dropped, message) in [
        (0, "firmware carries no BB table"),
        (1, "firmware carries no BB gain table"),
        (2, "firmware carries no radio table for slot 1"),
        (3, "firmware carries no radio table for slot 0"),
        (4, "firmware carries no NCTL table"),
    ] {
        let mut elements = ALL.to_vec();
        elements.remove(dropped);
        assert_eq!(checked(&elements), Err(AxError::Phy(message)), "{message}");
    }
    // Radio A in slot 0 and B in slot 1.
    assert_eq!(
        checked(&[
            (ID_BB_REG, 0),
            (ID_BB_GAIN, 0),
            (ID_RADIO_A, 0),
            (ID_RADIO_B, 1),
            (ID_RF_NCTL, 0),
        ]),
        Err(AxError::Phy("firmware radio slots are not B then A"))
    );
    // A third radio path, which the RTL8852C does not have.
    let mut elements = ALL.to_vec();
    elements.push((ID_RADIO_C, 2));
    assert_eq!(
        checked(&elements),
        Err(AxError::Phy(
            "firmware carries a radio table for a slot past 1"
        ))
    );
}

#[test]
fn check_tables_names_the_first_missing_table_in_spec_order() {
    // Nothing at all: the BB table is named first.
    assert_eq!(
        check_tables(&PhyTables::default()),
        Err(AxError::Phy("firmware carries no BB table"))
    );
    // Only the radio tables missing: slot 0 before slot 1.
    assert_eq!(
        checked(&[(ID_BB_REG, 0), (ID_BB_GAIN, 0), (ID_RF_NCTL, 0)]),
        Err(AxError::Phy("firmware carries no radio table for slot 0"))
    );
}

/// The brief's report, with the extra grant reads at their expected values.
fn report() -> PhyReport {
    PhyReport {
        rfe: 1,
        xtal: 0x2F,
        bb: 1426,
        bb_gain: 336,
        rf: [2013, 2046],
        rf_words: [392, 392],
        rf18: [0x01001, 0x01001],
        gnt: 0x6,
        gnt_sw: 0x0005_7DDF,
        gnt_before: 0x18,
        c2h_after: 0,
    }
}

#[test]
fn phy_report_display() {
    assert_eq!(
        report().to_string(),
        ", PHY rfe 1 xtal 0x2f: BB 1426, BB gain 336, RF B 2013 A 2046, RF pages 392+392, \
         RF18 A 0x01001 B 0x01001, GNT 0x00000006, GNT RFC 0x06, GNT SW 0x00057ddf, \
         GNT before coex 0x00000018"
    );
    let late = PhyReport {
        c2h_after: 2,
        ..report()
    };
    assert_eq!(
        late.to_string(),
        alloc::format!("{}, C2H after RF pages 2", report())
    );
}

#[test]
fn phy_report_rfc_bits_are_gnt_bits_4_to_1() {
    // BT granted on both paths and a status bit outside [4:1] set.
    let bt = PhyReport {
        gnt: 0x0000_0119,
        ..report()
    };
    assert!(
        bt.to_string().contains("GNT 0x00000119, GNT RFC 0x18,"),
        "{bt}"
    );
}

#[test]
#[ignore = "oracle: STELA_REALTEK_WIFI_IMAGES"]
fn real_8852c_fw_2_passes_check_tables() {
    let root = std::path::PathBuf::from(std::env::var("STELA_REALTEK_WIFI_IMAGES").unwrap());
    let f = std::fs::read(root.join("rtw89/rtw8852c_fw-2.bin")).unwrap();
    let t = phy_tables(&f, 0).unwrap();
    // The probe refuses nothing in the pinned file: radio B in slot 0, A in
    // slot 1, as spec S3 lists them.
    assert_eq!(check_tables(&t), Ok(()));
    assert_eq!(t.radio[0].map(|r| r.path), Some(RfPath::B));
    assert_eq!(t.radio[1].map(|r| r.path), Some(RfPath::A));
}

/// The brief's all-clear calibration report.
fn rfk() -> RfkReport {
    RfkReport {
        thermal: [30, 31],
        xtal: (0x2F, 0x2F),
        rck: [0x0F, 0x10],
        drck: 0x0D,
        addck: [(0x201, 0x1FF), (0x200, 0x200)],
        rx_dck_rewrites: [0, 1],
        nctl_timed_out: false,
        rck_timed_out: [false; 2],
        drck_timed_out: false,
        addck_timed_out: [false; 2],
        dack_timed_out: [false; 2],
        rx_dck_timed_out: [false; 2],
    }
}

/// Spec S16's M2b2 suffix.
const CALIBRATED: &str = ", calibrated: thermal A 30 B 31, xtal 0x2f/0x2f, RCK A 0x0f B 0x10, \
                          DRCK 0x0d, ADDCK A 0x201/0x1ff B 0x200/0x200, RX DCK rewrites A 0 B 1";

#[test]
fn rfk_report_display() {
    assert_eq!(rfk().to_string(), CALIBRATED);
    let mut dack_b = [false; 2];
    dack_b[1] = true;
    let late = RfkReport {
        nctl_timed_out: true,
        dack_timed_out: dack_b,
        ..rfk()
    };
    assert_eq!(
        late.to_string(),
        alloc::format!("{CALIBRATED}, timed out: NCTL, DACK B")
    );
}

#[test]
fn rfk_report_names_every_timeout_in_spec_order() {
    let all = RfkReport {
        nctl_timed_out: true,
        rck_timed_out: [true; 2],
        drck_timed_out: true,
        addck_timed_out: [true; 2],
        dack_timed_out: [true; 2],
        rx_dck_timed_out: [true; 2],
        ..rfk()
    };
    assert_eq!(
        all.to_string(),
        alloc::format!(
            "{CALIBRATED}, timed out: NCTL, RCK A, RCK B, DRCK, ADDCK A, ADDCK B, DACK A, DACK B, \
             RX DCK A, RX DCK B"
        )
    );
    // Each field's values are zero-padded to their width.
    let small = RfkReport {
        rck: [0x01, 0x1F],
        drck: 0x02,
        addck: [(0x003, 0x00F), (0, 0x3FF)],
        ..rfk()
    };
    assert!(
        small
            .to_string()
            .contains("RCK A 0x01 B 0x1f, DRCK 0x02, ADDCK A 0x003/0x00f B 0x000/0x3ff,"),
        "{small}"
    );
}

#[test]
fn calibrate_returns_the_rpl_bias_bb_sethw_read() {
    use crate::wifi::realtek::ax::tests::model::RegisterModel;
    let b = file(&ALL);
    let t = phy_tables(&b, 0).unwrap();
    let efuse = PhyEfuse {
        rfe_type: 1,
        xtal_cap: 0x2F,
        thermal_trim: None,
        pa_bias_trim: None,
    };
    let mut m = RegisterModel::new();
    m.emulate_rf();
    // CMAC on, for the DACK's coex RFK notify.
    m.set32(0xC000, 0x4000_0000);
    // XTAL SI: every command is done at its first read.
    m.on_read(
        0x0270,
        alloc::boxed::Box::new(|m: &mut RegisterModel| m.get32(0x0270) & 0x7FFF_FFFF),
    );
    // R_RPL_BIAS_COMP [7:0] and R_RPL_BIAS_COMP1 [7:0], each an s8.
    m.set32(0x14DF0, 0x0808_06F0);
    m.set32(0x16DF0, 0xFFFF_FF05);
    // The calibration polls time out, which is recorded, not a failure.
    let (report, offset_base) = calibrate(&mut m, &t, &efuse, 1).unwrap();
    assert_eq!(offset_base, [-16, 5]);
    assert!(report.rck_timed_out[0]);
}

#[test]
fn rtl8852b_check_tables_wants_radio_a_then_b() {
    let ab = [
        (ID_BB_REG, 0),
        (ID_BB_GAIN, 0),
        (ID_RADIO_A, 0),
        (ID_RADIO_B, 1),
        (ID_RF_NCTL, 0),
    ];
    let b = file(&ab);
    let t = phy_tables(&b, 0).unwrap();
    assert_eq!(check_tables_variant(&t, Variant::Rtl8852B), Ok(()));
    assert_eq!(
        check_tables_variant(&t, Variant::Rtl8852C),
        Err(AxError::Phy("firmware radio slots are not B then A"))
    );
    let b = file(&ALL);
    let t = phy_tables(&b, 0).unwrap();
    assert_eq!(
        check_tables_variant(&t, Variant::Rtl8852B),
        Err(AxError::Phy("firmware radio slots are not A then B"))
    );
    // The RTL8852C's check is unchanged through the switch.
    assert_eq!(check_tables_variant(&t, Variant::Rtl8852C), Ok(()));
    assert_eq!(check_tables(&t), Ok(()));
}

#[test]
#[ignore = "oracle: STELA_REALTEK_WIFI_IMAGES"]
fn real_8852b_fw_2_carries_every_phy_table_a_then_b() {
    let root = std::path::PathBuf::from(std::env::var("STELA_REALTEK_WIFI_IMAGES").unwrap());
    let b = std::fs::read(root.join("rtw89/rtw8852b_fw-2.bin")).unwrap();
    assert_eq!(b.len(), 1_554_594);
    let t = phy_tables(&b, 0).unwrap();
    assert_eq!(t.stopped, None);
    assert_eq!(check_tables_variant(&t, Variant::Rtl8852B), Ok(()));
    let lens = (
        t.bb.unwrap().len(),
        t.bb_gain.unwrap().len(),
        t.radio[0].unwrap().table.len(),
        t.radio[1].unwrap().table.len(),
        t.nctl.unwrap().len(),
    );
    assert_eq!(lens, (1013, 66, 8295, 8392, 1320));
}

/// The calibration model of `calibrate_returns_the_rpl_bias_bb_sethw_read`,
/// with an LTE window that is always ready and a firmware that answers
/// every H2C register message with `reply`, for the RTL8852B.
fn calibration_model(reply: u32) -> crate::wifi::realtek::ax::tests::model::RegisterModel {
    use crate::wifi::realtek::ax::tests::model::RegisterModel;
    use alloc::boxed::Box;
    let mut m = RegisterModel::new();
    m.emulate_rf();
    m.set32(0xC000, 0x4000_0000);
    m.on_read(
        0x0270,
        Box::new(|m: &mut RegisterModel| m.get32(0x0270) & 0x7FFF_FFFF),
    );
    m.on_read(0xDAF3, Box::new(|_| 0x20));
    m.on_read(
        0x8164,
        Box::new(move |m: &mut RegisterModel| {
            if m.get32(0x8160) & 0xFF != 0 {
                m.set32(0x8160, 0);
                m.set32(0x8150, reply);
                1
            } else {
                m.get32(0x8164)
            }
        }),
    );
    m
}

#[test]
fn rtl8852c_calibration_is_unchanged_through_the_switch() {
    let b = file(&ALL);
    let t = phy_tables(&b, 0).unwrap();
    let efuse = PhyEfuse {
        rfe_type: 1,
        xtal_cap: 0x2F,
        thermal_trim: Some([0x11, 0xFF]),
        pa_bias_trim: Some([0x5A, 0x0F]),
    };
    let (mut a, mut c) = (calibration_model(0x0104), calibration_model(0x0104));
    for m in [&mut a, &mut c] {
        m.set32(0x14DF0, 0x0808_06F0);
        m.set32(0x16DF0, 0xFFFF_FF05);
        m.set_rf(0, 0x1C, 0x8);
    }
    let ra = calibrate(&mut a, &t, &efuse, 1);
    let rc = calibrate_variant(&mut c, &t, &efuse, 1, CalibrateChip::Rtl8852C);
    assert_eq!(ra, rc);
    assert!(ra.is_ok());
    assert_eq!(a.trace, c.trace);
    // The RTL8852C never touches the register mailbox.
    assert!(
        !c.trace
            .contains(&crate::wifi::realtek::ax::tests::model::Op::W8(0x8160, 1))
    );
}

/// The RTL8852B's tables, radio A in slot 0.
const AB: [(u32, u8); 5] = [
    (ID_BB_REG, 0),
    (ID_BB_GAIN, 0),
    (ID_RADIO_A, 0),
    (ID_RADIO_B, 1),
    (ID_RF_NCTL, 0),
];

#[test]
fn rtl8852b_calibration_runs_its_own_steps_and_reports() {
    use crate::wifi::realtek::ax::efuse::RxGain;
    use crate::wifi::realtek::ax::tests::model::Op;
    let b = file(&AB);
    let t = phy_tables(&b, 0).unwrap();
    let efuse = PhyEfuse {
        rfe_type: 1,
        xtal_cap: 0x2F,
        thermal_trim: None,
        pa_bias_trim: None,
    };
    let rx_gain = RxGain {
        valid: false,
        offset: [[0; 13]; 2],
    };
    let mut m = calibration_model(0x0104);
    // R_P0_RPL1 and R_P1_RPL1 [7:0]: offset_base -16, rssi_base 5.
    m.set32(0x149B0, 0x0808_06F0);
    m.set32(0x14A00, 0xFFFF_FF05);
    // RF 0x42 [6:1] = 0x1E on path A, 0x20 on path B.
    m.set_rf(0, 0x42, 0x3C);
    m.set_rf(1, 0x42, 0x40);
    let mut h2creg = H2cReg::after_download();
    let mut backoff = false;
    let chip = CalibrateChip::Rtl8852B(Calibrate8852b {
        rx_gain: &rx_gain,
        gain_comp: None,
        h2creg: &mut h2creg,
        dpk_backoff_moved: &mut backoff,
    });
    let (report, bases) = calibrate_variant(&mut m, &t, &efuse, 1, chip).unwrap();
    assert_eq!(bases, [-16, 5]);
    assert_eq!(report.thermal, [0x1E, 0x20]);
    assert_eq!(report.xtal, (0, 0));
    assert_eq!(report.rx_dck_rewrites, [0, 0]);
    // Nothing answers RCK, DRCK, ADDCK or DACK here; RF 0x00 is not in TX
    // mode, so the RX-mode waits end at once.
    assert_eq!(report.rck_timed_out, [true, true]);
    assert!(report.drck_timed_out);
    assert_eq!(report.addck_timed_out, [true, true]);
    assert_eq!(report.dack_timed_out, [true, true]);
    assert_eq!(report.rx_dck_timed_out, [false, false]);
    assert!(!report.nctl_timed_out);
    // The scheduler stop and resume each took one message and one reply.
    assert_eq!(h2creg.counters(), (2, 2));
    // Its own steps: the PD lower bound in R_SEG0R_PD_V1, the hardware CFO
    // compensation, IQK/DPK b1, the DPD backoff read, the AFE init, the
    // path-B-only TX power reset and R_MAC_SEL; none of the RTL8852C's
    // GPIO set-up.
    for op in [
        Op::R32(0x14860),
        Op::W32(0x10C60, 3),
        Op::R32(0x144A0),
        Op::W32(0x8040, 0xF),
        Op::R32(0x109A4),
    ] {
        assert!(m.trace.contains(&op), "{op:?}");
    }
    assert!(m.trace.contains(&Op::W32(0xD248, 6)));
    assert!(
        !m.trace
            .iter()
            .any(|op| matches!(op, Op::R32(0x15868 | 0x1481C)))
    );
    assert!(!m.trace.iter().any(|op| matches!(op, Op::W32(0x158DC, _))));
    assert!(m.trace.iter().any(|op| matches!(op, Op::W32(0x178DC, _))));
}

#[test]
fn rtl8852b_calibration_failures_name_their_step_with_coex_up() {
    use crate::wifi::realtek::ax::efuse::RxGain;
    let b = file(&AB);
    let t = phy_tables(&b, 0).unwrap();
    let efuse = PhyEfuse {
        rfe_type: 1,
        xtal_cap: 0x2F,
        thermal_trim: None,
        pa_bias_trim: None,
    };
    let rx_gain = RxGain {
        valid: false,
        offset: [[0; 13]; 2],
    };
    // A firmware that answers SCH_TX_EN with a PHY_CAP reply.
    let mut m = calibration_model(0x0103);
    let mut h2creg = H2cReg::after_download();
    let mut backoff = false;
    let chip = CalibrateChip::Rtl8852B(Calibrate8852b {
        rx_gain: &rx_gain,
        gain_comp: None,
        h2creg: &mut h2creg,
        dpk_backoff_moved: &mut backoff,
    });
    assert_eq!(
        calibrate_variant(&mut m, &t, &efuse, 1, chip),
        Err(PhyError {
            step: "rfk init",
            error: AxError::Mac(
                "the firmware answered SCH_TX_EN with another C2H register message"
            ),
            rf: None,
            coex_up: true,
        })
    );
    // The RTL8852C's slot order is refused before any I/O.
    let b = file(&ALL);
    let t = phy_tables(&b, 0).unwrap();
    let mut m = calibration_model(0x0104);
    let mut h2creg = H2cReg::after_download();
    let mut backoff = false;
    let chip = CalibrateChip::Rtl8852B(Calibrate8852b {
        rx_gain: &rx_gain,
        gain_comp: None,
        h2creg: &mut h2creg,
        dpk_backoff_moved: &mut backoff,
    });
    let err = calibrate_variant(&mut m, &t, &efuse, 1, chip).unwrap_err();
    assert_eq!(err.step, "phy tables");
    assert!(err.coex_up);
    assert!(m.trace.is_empty());
}

#[test]
#[ignore = "oracle: STELA_REALTEK_WIFI_IMAGES"]
fn real_8852b_fw_2_calibrates_with_its_own_nctl_table() {
    use crate::wifi::realtek::ax::efuse::RxGain;
    let root = std::path::PathBuf::from(std::env::var("STELA_REALTEK_WIFI_IMAGES").unwrap());
    let b = std::fs::read(root.join("rtw89/rtw8852b_fw-2.bin")).unwrap();
    let t = phy_tables(&b, 0).unwrap();
    let efuse = PhyEfuse {
        rfe_type: 1,
        xtal_cap: 0x2F,
        thermal_trim: None,
        pa_bias_trim: None,
    };
    let rx_gain = RxGain {
        valid: false,
        offset: [[0; 13]; 2],
    };
    let mut m = calibration_model(0x0104);
    let mut h2creg = H2cReg::after_download();
    let mut backoff = false;
    let chip = CalibrateChip::Rtl8852B(Calibrate8852b {
        rx_gain: &rx_gain,
        gain_comp: None,
        h2creg: &mut h2creg,
        dpk_backoff_moved: &mut backoff,
    });
    let (report, _) = calibrate_variant(&mut m, &t, &efuse, 1, chip).unwrap();
    assert!(!report.nctl_timed_out);
    assert_eq!(h2creg.counters(), (2, 2));
}
