use super::*;
use crate::bus::dma::TestRegion;
use crate::wifi::broadcom::{
    chip::Chip,
    erom::ChipId,
    escan::{Bss, Chanspec, result_event},
    fweh::{FLAG_LINK, build, status},
    fwil::{C_GET_VAR, C_SET_SSID, C_SET_VAR, tests::MAC},
    msgbuf::tests::{Model, Shared2, attached},
    pcie::tests::{ARM, CC, D11, Device, PCIE2},
};
use alloc::{boxed::Box, rc::Rc, vec};
use core::cell::RefCell;

const AP: [u8; 6] = [0x02, 0x11, 0x22, 0x33, 0x44, 0x55];
const RSN: [u8; 22] = [
    48, 20, 1, 0, 0x00, 0x0f, 0xac, 4, 1, 0, 0x00, 0x0f, 0xac, 4, 1, 0, 0x00, 0x0f, 0xac, 2, 0x00,
    0x00,
];

fn answer(cmd: u32, buf: &[u8]) -> (i16, Vec<u8>) {
    if cmd == C_GET_VAR && buf.starts_with(b"wpa_auth\0") {
        return (0, 0xC0u32.to_le_bytes().to_vec());
    }
    if cmd == C_GET_VAR && buf.starts_with(b"wsec\0") {
        return (0, 4u32.to_le_bytes().to_vec());
    }
    crate::wifi::broadcom::fwil::tests::firmware(cmd, buf)
}

fn station() -> (FullMac<Device>, TestRegion, Rc<RefCell<Model>>) {
    let (mut dev, mut dma, msgbuf) = attached(7);
    let model = Rc::new(RefCell::new(Model::new(answer)));
    dev.firmware = Some(Box::new(Shared2(model.clone())));
    dev.on_delay();
    let chip = Chip {
        id: ChipId {
            chip: 0x4350,
            revision: 8,
        },
        cores: vec![CC, D11, ARM, PCIE2],
        rambase: 0x18_0000,
        ramsize: 5 * 128 * 1024,
    };
    let station = FullMac::configure(dev, &mut *dma, chip, msgbuf, 200_000).unwrap();
    (station, dma, model)
}

fn home() -> Bss {
    Bss {
        bssid: AP,
        beacon_period: 100,
        capability: 0x0411,
        ssid: b"home".to_vec(),
        chanspec: Chanspec {
            control: 36,
            five_ghz: true,
            width_mhz: 20,
        },
        rssi_dbm: -48,
        elements: vec![0, 4, b'h', b'o', b'm', b'e'],
    }
}

fn eapol(dst: [u8; 6], src: [u8; 6], body: &[u8]) -> Vec<u8> {
    let mut f = dst.to_vec();
    f.extend_from_slice(&src);
    f.extend_from_slice(&[0x88, 0x8e]);
    f.extend_from_slice(body);
    f
}

fn sets(model: &Model) -> Vec<Vec<u8>> {
    model
        .requests
        .iter()
        .filter(|(_, cmd, _, _)| *cmd == C_SET_VAR)
        .map(|(_, _, _, input)| {
            let end = input.iter().position(|&b| b == 0).unwrap_or(input.len());
            input[..end].to_vec()
        })
        .collect()
}

#[test]
fn configure_reads_the_identity() {
    let (station, _dma, _model) = station();
    assert_eq!(station.identity.mac, MAC);
    assert_eq!(station.identity.chipnum, 0x4350);
    assert_eq!(station.state, State::Idle);
}

#[test]
fn scan_join_handshake_keys_and_leave() {
    let (mut sta, mut dma, model) = station();
    let first = model.borrow().requests.len();

    // Scan: mpc off, escan, results, mpc back on.
    sta.begin_scan(&mut *dma, &[], &[]).unwrap();
    assert_eq!(sta.state, State::Scanning);
    {
        let mut m = model.borrow_mut();
        m.events.push_back(build(
            event::ESCAN_RESULT,
            status::PARTIAL,
            0,
            0,
            [0; 6],
            &result_event(&home(), 0xd024),
        ));
        m.events.push_back(build(
            event::ESCAN_RESULT,
            status::SUCCESS,
            0,
            0,
            [0; 6],
            &[],
        ));
    }
    sta.pcie.on_delay();
    assert_eq!(
        sta.next(&mut *dma).unwrap(),
        Some(Happening::ScanDone(true))
    );
    assert_eq!(sta.bss, [home()]);
    assert_eq!(sta.state, State::Idle);
    let names: Vec<_> = sets(&model.borrow())[..].to_vec();
    let scan_names: Vec<&[u8]> = names.iter().map(Vec::as_slice).collect();
    assert!(scan_names.ends_with(&[b"mpc".as_slice(), b"escan", b"mpc"]));
    let escan = model.borrow().requests[first + 1].3.clone();
    assert_eq!(escan[..6], *b"escan\0");
    assert_eq!(escan[6..], escan::request(&[], &[]));

    // Join, then the firmware's LINK up: the flow ring is asked for.
    let join = Join {
        ssid: b"home",
        bssid: AP,
        chanspec: Some(join::chanspec_of(&sta.bss[0])),
        rsn: Some(&RSN),
    };
    sta.connect(&mut *dma, &join).unwrap();
    assert_eq!(sta.state, State::Joining);
    assert!(sets(&model.borrow()).ends_with(&[
        b"wpa_auth".to_vec(),
        b"join_pref".to_vec(),
        b"join".to_vec()
    ]));
    model
        .borrow_mut()
        .events
        .push_back(build(event::LINK, 0, 0, FLAG_LINK, AP, &[]));
    sta.pcie.on_delay();
    assert_eq!(
        sta.next(&mut *dma).unwrap(),
        Some(Happening::Connected { bssid: AP })
    );
    assert_eq!(sta.state, State::Associated);
    sta.pcie.on_delay();
    sta.poll(&mut *dma).unwrap();
    assert!(sta.msgbuf.flow.as_ref().unwrap().open);

    // Message 1 in, message 2 out, then the pairwise key after its TX
    // status.
    let m1 = eapol(MAC, AP, b"\x02\x03\x00\x5f m1");
    model.borrow_mut().frames.push_back((m1.clone(), 1));
    sta.pcie.on_delay();
    assert_eq!(sta.next(&mut *dma).unwrap(), Some(Happening::Eapol(m1)));
    let m2 = eapol(AP, MAC, b"\x01\x03\x00\x75 m2");
    sta.send(&mut *dma, &m2).unwrap();
    let tk = [0x5a; 16];
    sta.add_key(&mut *dma, 0, &tk, true, None).unwrap();
    assert_eq!(model.borrow().sent, [(2, m2)]);
    let key = model.borrow().requests.last().unwrap().3.clone();
    assert_eq!(key[..9], *b"wsec_key\0");
    assert_eq!(key[9..], join::wsec_key(0, &tk, Some(AP), None));

    // A non-EAPOL frame goes to the stack.
    let ip = {
        let mut f = MAC.to_vec();
        f.extend_from_slice(&AP);
        f.extend_from_slice(&[0x08, 0x00, 0x45]);
        f
    };
    model.borrow_mut().frames.push_back((ip.clone(), 1));
    sta.pcie.on_delay();
    assert_eq!(sta.next(&mut *dma).unwrap(), None);
    assert_eq!(sta.received.pop_front(), Some(ip));

    // The AP deauthenticates: the flow ring is deleted.
    model
        .borrow_mut()
        .events
        .push_back(build(event::DEAUTH_IND, 0, 7, 0, AP, &[]));
    sta.pcie.on_delay();
    assert_eq!(
        sta.next(&mut *dma).unwrap(),
        Some(Happening::Disconnected { reason: 7 })
    );
    assert_eq!(sta.state, State::Idle);
    let flow = sta.msgbuf.flow.as_ref().unwrap();
    assert!(!flow.open && !flow.created);
    sta.pcie.on_delay();
    sta.poll(&mut *dma).unwrap();
    assert!(model.borrow().flow.is_none());
}

#[test]
fn a_join_to_no_network_fails_and_a_refused_join_falls_back() {
    let (mut sta, mut dma, model) = station();
    let join = Join {
        ssid: b"gone",
        bssid: [0xff; 6],
        chanspec: None,
        rsn: None,
    };
    sta.connect(&mut *dma, &join).unwrap();
    model.borrow_mut().events.push_back(build(
        event::SET_SSID,
        status::NO_NETWORKS,
        0,
        0,
        [0; 6],
        &[],
    ));
    sta.pcie.on_delay();
    assert_eq!(
        sta.next(&mut *dma).unwrap(),
        Some(Happening::JoinFailed {
            status: status::NO_NETWORKS,
            reason: 0
        })
    );
    assert_eq!(sta.state, State::Idle);
    // A LINK up nobody asked for is ignored.
    model
        .borrow_mut()
        .events
        .push_back(build(event::LINK, 0, 0, FLAG_LINK, AP, &[]));
    sta.pcie.on_delay();
    assert_eq!(sta.next(&mut *dma).unwrap(), None);
    assert!(
        !model
            .borrow()
            .requests
            .iter()
            .any(|(_, cmd, _, _)| *cmd == C_SET_SSID)
    );
}
