use super::*;
use crate::{
    bus::dma::TestRegion,
    test_clock,
    wifi::{
        broadcom::{
            escan::{Bss, Chanspec, result_event},
            fweh::{FLAG_LINK, build, status},
            fwil::{C_GET_VAR, C_SET_VAR, event, tests::MAC},
            msgbuf::tests::{Model, RING_INFO, S, Shared2, shared},
            pcie::tests::{Device, image},
            station,
        },
        supplicant::tests::Authenticator,
    },
};
use alloc::{rc::Rc, sync::Arc};
use core::cell::RefCell;
use stela_driver_base::entropy::EntropyError;

const CLOCK: Clock = Clock {
    ticks_per_microsecond: 1,
};
const AP: [u8; 6] = [0x02, 0x11, 0x22, 0x33, 0x44, 0x55];
const PSK_KEY: [u8; 32] = [0x44; 32];
/// WPA2-PSK with CCMP, as the AP's beacon carries it.
const RSN: [u8; 22] = [
    48, 20, 1, 0, 0x00, 0x0f, 0xac, 4, 1, 0, 0x00, 0x0f, 0xac, 4, 1, 0, 0x00, 0x0f, 0xac, 2, 0x00,
    0x00,
];

struct Fixed;

impl Entropy for Fixed {
    fn fill(&self, bytes: &mut [u8]) -> Result<(), EntropyError> {
        bytes.fill(0x5a);
        Ok(())
    }
}

/// The firmware's answers: brcmfmac's preinit ones, and the values the
/// join and key paths read back.
fn answer(cmd: u32, buf: &[u8]) -> (i16, Vec<u8>) {
    if cmd == C_GET_VAR && buf.starts_with(b"wpa_auth\0") {
        return (0, 0x80u32.to_le_bytes().to_vec());
    }
    if cmd == C_GET_VAR && buf.starts_with(b"wsec\0") {
        return (0, 4u32.to_le_bytes().to_vec());
    }
    crate::wifi::broadcom::fwil::tests::firmware(cmd, buf)
}

/// The iovar names the host set, in order.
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

fn network(ssid: &[u8]) -> Network {
    Network {
        ssid: ssid.to_vec(),
        secret: Secret::Psk(Zeroizing::new(PSK_KEY)),
        country: None,
        alternates: Vec::new(),
    }
}

fn home(elements_after_ssid: &[u8]) -> Bss {
    let mut elements = vec![0, 4];
    elements.extend_from_slice(b"home");
    elements.extend_from_slice(elements_after_ssid);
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
        elements,
    }
}

fn frame(dst: [u8; 6], src: [u8; 6], kind: u16, body: &[u8]) -> Vec<u8> {
    let mut f = dst.to_vec();
    f.extend_from_slice(&src);
    f.extend_from_slice(&kind.to_be_bytes());
    f.extend_from_slice(body);
    f
}

type Kept = Station<Device, TestRegion>;

/// A BCM4350 brought up from reset by [`station::attach`] and
/// [`FullMac::start`] (image download, firmware boot, the shared area of
/// protocol 7 with its ring indices in TCM, the rings, preinit and the
/// dongle configuration), then kept connected to `network`.
fn started(network: Network) -> (Kept, Rc<RefCell<Model>>) {
    let mut dev = Device::new();
    dev.shared_flags = 7;
    shared(&mut dev, 7);
    // The model firmware announces its ring info at S + 0xD0.
    dev.tcm.copy_within(
        RING_INFO as usize..RING_INFO as usize + 64,
        S as usize + 0xD0,
    );
    let model = Rc::new(RefCell::new(Model::new(answer)));
    dev.firmware = Some(Box::new(Shared2(model.clone())));
    let chip = station::attach(&mut dev, 0x4350).unwrap();
    assert_eq!((chip.id.chip, chip.id.revision), (0x4350, 2));
    let name = super::super::Chip::Bcm4350
        .firmware(chip.id.revision)
        .unwrap();
    assert_eq!(name, "brcm/brcmfmac4350c2-pcie.bin");
    let mut dma = TestRegion::new(4 << 20);
    let fullmac = FullMac::start_reporting(dev, &mut dma, chip, &image(64), None, 2_000_000)
        .map_err(|(error, _)| error)
        .unwrap();
    assert_eq!(fullmac.identity.mac, MAC);
    assert_eq!(fullmac.identity.chipnum, 0x4350);
    assert!(fullmac.identity.version.contains("7.35.180.133"));
    let kept = Station::keep(fullmac, dma, network, Arc::new(Fixed), CLOCK);
    assert_eq!(
        kept.fullmac().timeout_us,
        keeper::RUNTIME_COMMAND_TIMEOUT_US
    );
    (kept, model)
}

/// One firmware step, then one receive.
fn turn(kept: &mut Kept) -> Option<Vec<u8>> {
    kept.fullmac_mut().pcie.on_delay();
    kept.receive().unwrap()
}

/// The scan the keeper started answered with `bss`, then its end.
fn scan_finds(kept: &mut Kept, model: &Rc<RefCell<Model>>, bss: &[Bss]) {
    assert_eq!(kept.receive().unwrap(), None);
    assert_eq!(kept.fullmac().state, station::State::Scanning);
    let escan = model
        .borrow()
        .requests
        .iter()
        .rev()
        .find(|(_, _, _, input)| input.starts_with(b"escan\0"))
        .unwrap()
        .3
        .clone();
    // An active scan for the wildcard SSID, as wpa_supplicant asks.
    assert_eq!(escan[6..], escan::request(&[], &[b""]));
    {
        let mut m = model.borrow_mut();
        for bss in bss {
            m.events.push_back(build(
                event::ESCAN_RESULT,
                status::PARTIAL,
                0,
                0,
                [0; 6],
                &result_event(bss, 0xd024),
            ));
        }
        m.events.push_back(build(
            event::ESCAN_RESULT,
            status::SUCCESS,
            0,
            0,
            [0; 6],
            &[],
        ));
    }
    assert_eq!(turn(kept), None);
}

fn notices(kept: &mut Kept) -> Vec<String> {
    core::iter::from_fn(|| kept.take_diagnostic()).collect()
}

#[test]
fn attach_scan_join_handshake_and_data() {
    let _clock = test_clock::virtualize();
    let (mut kept, model) = started(network(b"home"));
    assert!(!kept.carrier());

    // The scan finds the network; the keeper joins its BSS with our RSN
    // element as the firmware's "wpaie".
    scan_finds(&mut kept, &model, &[home(&RSN)]);
    assert_eq!(kept.scan_generation(), 1);
    let listed = kept.scan_results();
    assert_eq!(listed.len(), 1);
    assert_eq!(
        (listed[0].bssid, &listed[0].ssid[..], listed[0].band),
        (Mac(AP), &b"home"[..], Band::Ghz5)
    );
    assert_eq!((listed[0].channel, listed[0].signal_dbm), (36, -48));
    assert_eq!(kept.fullmac().state, station::State::Joining);
    let names = sets(&model.borrow());
    assert!(names.iter().any(|name| name == b"wpaie"));
    assert!(names.ends_with(&[b"join".to_vec()]));
    let wpaie = model
        .borrow()
        .requests
        .iter()
        .rev()
        .find(|(_, _, _, input)| input.starts_with(b"wpaie\0"))
        .unwrap()
        .3
        .clone();
    let security = wpa2_personal(&RSN).unwrap();
    assert_eq!(wpaie[6..], security.element()[..]);

    // The firmware associates: the flow ring is created and the handshake
    // waits for message 1.
    model
        .borrow_mut()
        .events
        .push_back(build(event::LINK, 0, 0, FLAG_LINK, AP, &[]));
    assert_eq!(turn(&mut kept), None);
    assert_eq!(turn(&mut kept), None);
    assert!(kept.fullmac().msgbuf.flow.as_ref().unwrap().open);
    assert!(!kept.carrier());

    // The 4-way handshake with a real authenticator, over the data path.
    let mut ap = Authenticator::between(
        security.suites(),
        Zeroizing::new(PSK_KEY),
        Mac(AP),
        Mac(MAC),
        security.element(),
    );
    let m1 = frame(MAC, AP, EAPOL, &ap.message_1());
    model.borrow_mut().frames.push_back((m1, 1));
    assert_eq!(turn(&mut kept), None);
    kept.fullmac_mut().pcie.on_delay();
    let m2 = model.borrow().sent.last().unwrap().1.clone();
    assert_eq!(m2[..14], frame(AP, MAC, EAPOL, &[])[..]);
    ap.message_2(&m2[14..]);
    let m3 = frame(MAC, AP, EAPOL, &ap.message_3(&RSN));
    model.borrow_mut().frames.push_back((m3, 1));
    assert_eq!(turn(&mut kept), None);
    let m4 = model.borrow().sent.last().unwrap().1.clone();
    ap.signed_reply(&m4[14..], 0x0308);
    // The pairwise key to the AP, then the group key with its RSC.
    let keys: Vec<Vec<u8>> = model
        .borrow()
        .requests
        .iter()
        .filter(|(_, _, _, input)| input.starts_with(b"wsec_key\0"))
        .map(|(_, _, _, input)| input[9..].to_vec())
        .collect();
    assert_eq!(keys.len(), 2);
    let gtk: Vec<u8> = (0x50..0x60).collect();
    assert_eq!(
        keys[1],
        join::wsec_key(1, &gtk, None, Some([7, 0, 0, 0, 0, 0]))
    );
    assert_eq!(
        kept.take_join(),
        Some(crate::Join::Joined {
            ssid: b"home".to_vec()
        })
    );
    assert!(kept.carrier());
    assert_eq!(kept.association().map(|bss| bss.bssid), Some(Mac(AP)));

    // Data both ways.
    let out = frame(AP, MAC, 0x0800, b"\x45 an IPv4 packet");
    kept.transmit(&out).unwrap();
    kept.fullmac_mut().pcie.on_delay();
    assert_eq!(model.borrow().sent.last().unwrap().1, out);
    let inbound = frame(MAC, AP, 0x0800, b"\x45 a reply");
    model.borrow_mut().frames.push_back((inbound.clone(), 1));
    assert_eq!(turn(&mut kept), Some(inbound));

    // The AP leaves: the port closes and the keeper says so.
    model
        .borrow_mut()
        .events
        .push_back(build(event::DEAUTH_IND, 0, 7, 0, AP, &[]));
    assert_eq!(turn(&mut kept), None);
    assert!(!kept.carrier());
    assert_eq!(kept.transmit(&out), Err(LinkError::NoCarrier));
    let said = notices(&mut kept);
    assert!(said.contains(&String::from("BCM4350: Wi-Fi stage: connected")));
    assert!(said.contains(&String::from(
        "BCM4350: the AP ended the association (reason 7)"
    )));
}

/// A boot with no network saved starts the BCM4350 scanning only, as every
/// other radio: it joins nothing by itself, lists what it hears for macOS's
/// own Wi-Fi menu, and joins the network macOS picks.
#[test]
fn with_no_network_saved_it_scans_for_the_guest_and_joins_its_choice() {
    let _clock = test_clock::virtualize();
    let (mut kept, model) = started(Network::scan_only(None));
    scan_finds(&mut kept, &model, &[home(&RSN)]);
    assert_eq!(kept.scan_generation(), 1);
    assert_eq!(kept.scan_results()[0].ssid, b"home");
    assert_eq!(kept.fullmac().state, station::State::Idle);
    assert!(!sets(&model.borrow()).iter().any(|name| name == b"join"));
    assert_eq!(kept.take_join(), None);
    assert!(!kept.carrier());

    // macOS's menu picks the network: the keeper scans for it and joins.
    assert!(kept.join_network(b"home", Secret::Psk(Zeroizing::new(PSK_KEY))));
    assert_eq!(kept.receive().unwrap(), None);
    assert_eq!(kept.fullmac().state, station::State::Scanning);
    {
        let mut m = model.borrow_mut();
        m.events.push_back(build(
            event::ESCAN_RESULT,
            status::PARTIAL,
            0,
            0,
            [0; 6],
            &result_event(&home(&RSN), 0xd024),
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
    assert_eq!(turn(&mut kept), None);
    assert_eq!(kept.fullmac().state, station::State::Joining);
    assert!(sets(&model.borrow()).ends_with(&[b"join".to_vec()]));
}

#[test]
fn a_network_the_scan_misses_is_not_in_range() {
    let _clock = test_clock::virtualize();
    let (mut kept, model) = started(network(b"elsewhere"));
    scan_finds(&mut kept, &model, &[home(&RSN)]);
    assert_eq!(
        kept.take_join(),
        Some(crate::Join::NotInRange {
            ssid: b"elsewhere".to_vec()
        })
    );
    assert!(notices(&mut kept).contains(&String::from("BCM4350: elsewhere not found")));
    // The guest still sees what was heard.
    assert_eq!(kept.scan_results()[0].ssid, b"home");
}

#[test]
fn a_wpa3_only_network_is_refused_by_name() {
    let _clock = test_clock::virtualize();
    let mut sae = RSN;
    sae[19] = 8;
    sae[20] = 0xc0;
    let (mut kept, model) = started(network(b"home"));
    scan_finds(&mut kept, &model, &[home(&sae)]);
    assert_eq!(kept.fullmac().state, station::State::Idle);
    assert!(notices(&mut kept).iter().any(|said| {
        said.starts_with("BCM4350: home offers no WPA2-Personal: a WPA3-only network needs SAE")
    }));
}

#[test]
fn wpa2_personal_takes_psk_and_leaves_management_frames_unprotected() {
    let ssid = [0, 1, b'x'];
    let with = |rsn: &[u8]| {
        let mut elements = ssid.to_vec();
        elements.extend_from_slice(rsn);
        wpa2_personal(&elements)
    };
    let psk = with(&RSN).unwrap();
    assert_eq!((psk.akm, psk.management), (Akm::Psk, None));
    // A WPA3 transition network (PSK and SAE, MFPC) is joined with PSK.
    let mut mixed = vec![
        48, 24, 1, 0, 0x00, 0x0f, 0xac, 4, 1, 0, 0x00, 0x0f, 0xac, 4, 2, 0,
    ];
    mixed.extend_from_slice(&[0x00, 0x0f, 0xac, 2, 0x00, 0x0f, 0xac, 8, 0x80, 0x00]);
    let mixed = with(&mixed).unwrap();
    assert_eq!((mixed.akm, mixed.management), (Akm::Psk, None));
    assert_eq!(mixed.element(), RSN.to_vec());
    // MFPR: refused.
    let mut required = RSN;
    required[20] = 0xc0;
    assert!(
        with(&required)
            .unwrap_err()
            .contains("management frame protection")
    );
    assert!(with(&[]).is_err());
}

#[test]
fn a_halted_firmware_loses_the_radio_with_its_reason() {
    let _clock = test_clock::virtualize();
    let (mut kept, _model) = started(network(b"home"));
    assert_eq!(kept.receive().unwrap(), None);
    // D2H mailbox data: the firmware halted.
    let dev = &mut kept.fullmac_mut().pcie;
    let pcie2 = crate::wifi::broadcom::pcie::tests::PCIE2;
    dev.bp.insert(pcie2.base + 0x48, 0x100);
    dev.put32(S + 0xC4, 0x1000_0000);
    let error = kept.receive().unwrap_err();
    assert!(matches!(&error, LinkError::Adapter(why) if why.starts_with("BCM4350: ")));
    assert!(kept.lost().is_some());
    assert!(!kept.carrier());
}
