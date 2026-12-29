//! The mode made for a built-in panel whose driver lists none.
use super::super::slowed;
use super::outputs::at;
use super::*;

const EDP: u32 = 14;
const DP: u32 = 10;

/// A small panel's EDID with no detailed timing in its base block and one
/// preferred type VII timing in a DisplayID extension: 16x8 in totals of
/// 100 by 100, at `refresh` hertz.
fn displayid_panel(refresh: u32) -> Vec<u8> {
    let mut edid = vec![0; 256];
    let clock = refresh * 10 - 1;
    edid[128..136].copy_from_slice(&[0x70, 0x20, 23, 0, 0, 0x22, 0, 20]);
    let timing = &mut edid[136..156];
    timing[..3].copy_from_slice(&clock.to_le_bytes()[..3]);
    timing[3] = 0x80;
    let fields: [u16; 8] = [15, 83, 0x8000 | 7, 3, 7, 91, 2, 4];
    for (at, field) in fields.iter().enumerate() {
        timing[4 + 2 * at..6 + 2 * at].copy_from_slice(&field.to_le_bytes());
    }
    edid
}

/// Connector 51 is of `kind` and connected, lists `modes`, and has `edid`.
fn panel(kind: u32, modes: Vec<ModeInfo>, edid: Option<Vec<u8>>) -> Card {
    let mut card = Card::new(modes);
    card.ports = [(11, 1), (kind, 1)];
    card.edids[1] = edid;
    card
}

#[test]
fn a_built_in_panel_whose_timings_the_driver_refused_runs_its_own_at_60_hz() {
    let mut card = panel(EDP, Vec::new(), Some(displayid_panel(240)));
    let display = Display::take(&mut card, (16, 8)).unwrap();
    assert_eq!(display.size(), (16, 8));
    assert_eq!(display.refresh_millihertz(), 60_000);
    let port = Port {
        kind: EDP,
        index: 1,
    };
    assert_eq!(
        display.slowed().collect::<Vec<_>>(),
        [(port, (16, 8), 60_000)]
    );
    drop(display);
    // The timing's blanking and syncs are the panel's; only its clock fell.
    let (set, _) = card.set.unwrap();
    assert_eq!(set.clock, 600);
    assert_eq!(set.timing_h, [24, 28, 100, 0]);
    assert_eq!(set.timing_v, [11, 16, 100, 0]);
    assert_eq!(set.flags, 0b1001);
}

#[test]
fn a_panel_with_a_mode_of_its_own_keeps_the_drivers_list() {
    let own = at(8, 4, PREFERRED, 60);
    let mut card = panel(EDP, vec![own], Some(displayid_panel(240)));
    let display = Display::take(&mut card, (16, 8)).unwrap();
    assert_eq!(display.slowed().count(), 0);
    drop(display);
    assert_eq!(card.set.unwrap().0, own);
}

#[test]
fn an_external_monitor_without_modes_gets_none() {
    let mut card = panel(DP, Vec::new(), Some(displayid_panel(240)));
    let refused = Display::take(&mut card, (16, 8)).map(|_| ());
    assert_eq!(refused, Err(Error::NoOutput));
}

#[test]
fn a_panel_without_an_edid_or_already_at_60_hz_gets_no_mode() {
    for edid in [None, Some(displayid_panel(60))] {
        let mut card = panel(EDP, Vec::new(), edid);
        let refused = Display::take(&mut card, (16, 8)).map(|_| ());
        assert_eq!(refused, Err(Error::NoOutput));
    }
}

#[test]
fn a_base_blocks_detailed_timing_is_slowed_as_linux_reads_it() {
    // 1920x1080 at 144 Hz: 2080 by 1111 at 332.76 MHz, positive
    // horizontal and negative vertical sync.
    let mut edid = vec![0; 128];
    edid[54..72].copy_from_slice(&[
        0xfc, 0x81, 0x80, 0xa0, 0x70, 0x38, 0x1f, 0x40, 0x30, 0x20, 0x35, 0x00, 0x58, 0xd7, 0x10,
        0, 0, 0x1a,
    ]);
    let made = slowed::mode(&edid).unwrap();
    assert_eq!(size_of_mode(&made), (1920, 1080));
    assert_eq!(made.timing_h, [1968, 2000, 2080, 0]);
    assert_eq!(made.timing_v, [1083, 1088, 1111, 0]);
    assert_eq!((made.clock, refresh(&made)), (138_653, 60_000));
    assert_eq!(made.flags, 0b1001);
    // A sync pulse past the blanking is no timing Linux sets.
    edid[62] = 0xa0;
    assert_eq!(slowed::mode(&edid), None);
}
