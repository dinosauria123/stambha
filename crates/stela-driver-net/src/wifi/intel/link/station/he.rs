// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright (C) 2005-2014, 2018-2026 Intel Corporation
// Copyright (C) 2013-2015 Intel Mobile Communications GmbH
// Copyright (C) 2016-2017 Intel Deutschland GmbH
//! A station's HE capabilities, `iwl_iftype_cap` as `iwl_nvm_fixup_sband_iftd`
//! fixes it up for a band and device. Only what `IEEE80211_HE_PHY_CAP0` says
//! the width set holds goes on the air, as `ieee80211_put_he_cap` writes it.
use crate::wifi::{
    Band,
    intel::{firmware::Family, identity::Rf},
    station::phy::McsMaps,
};
use alloc::vec::Vec;

const EXTENSION: u8 = 255;
const HE_CAPABILITIES: u8 = 35;
/// `IEEE80211_HE_MAC_CAP3_MAX_AMPDU_LEN_EXP_EXT_*`'s shift.
const AMPDU_EXTENSION: u8 = 3;
const HE_6GHZ_CAPABILITIES: u8 = 59;
/// PPET16 at 0 and PPET8 at 7, for two streams.
const THRESHOLDS: [u8; 4] = [0x61, 0x1c, 0xc7, 0x71];
/// Every MCS of one stream, or of two.
const ONE_STREAM: u16 = 0xfffe;
const TWO_STREAMS: u16 = 0xfffa;
const NO_STREAMS: u16 = 0xffff;

/// The device's maps for 80, 160 and 80+80 MHz.
pub(super) fn maps(two_streams: bool) -> [McsMaps; 3] {
    let map = if two_streams { TWO_STREAMS } else { ONE_STREAM };
    [
        McsMaps { rx: map, tx: map },
        McsMaps { rx: map, tx: map },
        McsMaps {
            rx: NO_STREAMS,
            tx: NO_STREAMS,
        },
    ]
}

/// The HE 6 GHz Band Capabilities `iwl_init_he_6ghz_capa` derives from a
/// station's HT and VHT ones, with spatial multiplexing power save off as
/// `ieee80211_put_he_6ghz_cap` writes it.
pub(super) fn six_ghz_capability(tx: u32, rx: u32) -> [u8; 5] {
    let capability: u16 = 5 // 4 us A-MPDU spacing
        | 7 << 3 // 1 MB A-MPDUs
        | 2 << 6 // 11454-byte MPDUs
        | 3 << 9 // SMPS off
        | u16::from(rx == 1) << 12
        | u16::from(tx == 1) << 13;
    let [low, high] = capability.to_le_bytes();
    [EXTENSION, 3, HE_6GHZ_CAPABILITIES, low, high]
}

/// The element for `band`. `two_streams` is both directions having both
/// antennas; `wide` is 160 MHz being usable; `eht` is an EHT element following.
pub(super) fn capability(
    band: Band,
    family: Family,
    radio: Rf,
    two_streams: bool,
    wide: bool,
    eht: bool,
) -> Vec<u8> {
    // HTC-HE; 16 us trigger padding and eight receive TIDs; 32-bit bitmaps;
    // OM control and control frames to the multiple BSSID set; A-MSDU in
    // A-MPDU; eight transmit TIDs, 2x996 uplink, dynamic SMPS and trigger
    // frames in HT and VHT PPDUs.
    let mut mac = [0x01, 0x78, 0x20, 0x82, 0xc0, 0xab];
    // Punctured receive, class A, LDPC; NDP LTF and RX STBC; DCM BPSK;
    // beamformee of eight; trigger feedback and PPE thresholds; boost and 4x LTF;
    // ER SU, and 20 and 80 MHz within wider PPDUs; SIG-B full bandwidth, and the
    // reserved nominal padding; M-1 RU LTF.
    let mut phy = [0, 0x3f, 0x0a, 0x09, 0xfd, 0, 0x8c, 0x06, 0x0f, 0xfc, 0x01];
    if band == Band::Ghz2 {
        mac[3] |= 3 << AMPDU_EXTENSION;
        phy[0] |= 0x02;
    } else {
        let extension = if band == Band::Ghz6 && eht { 2 } else { 1 };
        mac[3] |= extension << AMPDU_EXTENSION;
        phy[0] |= 0x04 | if wide { 0x08 } else { 0 };
    }
    if two_streams {
        phy[2] |= 0x04;
        phy[5] |= 0x09;
        phy[7] |= 0x10;
    } else {
        phy[7] |= 0x08;
    }
    // The HR radio has no 1024-QAM below a 242-tone RU.
    if radio == Rf::Hr {
        phy[9] &= !0x0c;
    }
    if family >= Family::Ax210 {
        phy[2] |= 0x40;
    }
    let [narrow, broad, _] = maps(two_streams);
    let mut element = Vec::new();
    element.extend_from_slice(&[EXTENSION, 0, HE_CAPABILITIES]);
    element.extend_from_slice(&mac);
    element.extend_from_slice(&phy);
    let mut supported = alloc::vec![narrow];
    if phy[0] & 0x08 != 0 {
        supported.push(broad);
    }
    for map in supported {
        element.extend_from_slice(&map.rx.to_le_bytes());
        element.extend_from_slice(&map.tx.to_le_bytes());
    }
    element.extend_from_slice(&THRESHOLDS);
    element[1] = (element.len() - 2) as u8;
    element
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wifi::{
        intel::association as commands,
        station::phy::{Capabilities, Mode, Negotiated, Role, Width},
    };

    fn ax210() -> super::super::Device {
        super::super::Device {
            family: Family::Ax210,
            radio: Rf::Gf,
            chains: (3, 3),
            eht: None,
        }
    }

    fn parsed(band: Band, family: Family, two_streams: bool, wide: bool) -> Capabilities {
        let mut elements = if band == Band::Ghz2 {
            alloc::vec![1, 1, 0x82]
        } else {
            alloc::vec![1, 1, 0x8c]
        };
        let radio = if family == Family::Ax200 {
            Rf::Hr
        } else {
            Rf::Gf
        };
        elements.extend(capability(band, family, radio, two_streams, wide, false));
        Capabilities::parse(band, Role::Station, &elements).unwrap()
    }

    fn negotiated(band: Band, mode: Mode, width: Width) -> Negotiated {
        let own = || super::super::probe_elements(band, ax210(), Width::Mhz160);
        let mut station = own();
        station.extend([221, 7, 0, 0x50, 0xf2, 2, 0, 1, 0]);
        let mut ap = own();
        ap.extend([221, 24, 0, 0x50, 0xf2, 2, 1, 1, 0x80, 0]);
        for category in 0..4 {
            ap.extend([category << 5 | 3, 0xa4, 0, 0]);
        }
        let parsed = |role, elements: &[u8]| Capabilities::parse(band, role, elements).unwrap();
        let station = parsed(Role::Station, &station);
        Negotiated::between(&station, &parsed(Role::AccessPoint, &ap), mode, width).unwrap()
    }

    #[test]
    fn a_peer_takes_a_megabyte_and_more_of_aggregate() {
        let wide = negotiated(Band::Ghz5, Mode::He, Width::Mhz80);
        assert_eq!(commands::ampdu_exponent(&wide), 8, "2 MB");
        let narrow = negotiated(Band::Ghz2, Mode::He, Width::Mhz20);
        assert_eq!(commands::ampdu_exponent(&narrow), 6, "512 KB");
    }

    #[test]
    fn a_peer_receiving_dual_carrier_modulation_gets_it() {
        let shape = commands::RateShape::of(4).unwrap();
        let he = negotiated(Band::Ghz5, Mode::He, Width::Mhz80);
        let rates = commands::rate_config(&he, Band::Ghz5, 3, shape, true, 0, 0).unwrap();
        assert_eq!(rates[shape.head + 4] & 8, 8);
        let vht = negotiated(Band::Ghz5, Mode::Vht, Width::Mhz80);
        let rates = commands::rate_config(&vht, Band::Ghz5, 3, shape, true, 0, 0).unwrap();
        assert_eq!(rates[shape.head + 4] & 8, 0);
    }

    #[test]
    fn an_hr_radio_on_an_ax210_family_mac_takes_each_from_its_own_side() {
        let phy = |element: &[u8]| element[9..20].to_vec();
        let so = phy(&capability(
            Band::Ghz5,
            Family::Ax210,
            Rf::Hr,
            true,
            true,
            false,
        ));
        assert_eq!(so[9] & 0x0c, 0);
        assert_ne!(so[2] & 0x40, 0);
    }

    #[test]
    fn six_ghz_names_he_and_its_own_band_capabilities_alone() {
        let elements = super::super::capability_elements(Band::Ghz6, ax210(), Width::Mhz160);
        let capabilities = Capabilities::parse(Band::Ghz6, Role::Station, &elements).unwrap();
        assert_eq!(capabilities.he_6ghz(), Some(0x6bd));
        assert!(capabilities.ht().is_none() && capabilities.vht().is_none());
        assert_eq!(six_ghz_capability(1, 1)[3..], 0x36bdu16.to_le_bytes());
    }

    #[test]
    fn the_band_sets_its_widths_and_its_ampdu_extension() {
        let low = capability(Band::Ghz2, Family::Ax210, Rf::Gf, true, true, false);
        assert_eq!(low[3..9], [0x01, 0x78, 0x20, 0x9a, 0xc0, 0xab]);
        assert_eq!(low[9], 0x02);
        assert_eq!(low.len(), 3 + 17 + 4 + 4, "2.4 GHz names no 160 MHz map");
        let high = capability(Band::Ghz5, Family::Ax210, Rf::Gf, true, true, false);
        assert_eq!(high[6], 0x8a);
        assert_eq!(high[9], 0x0c);
        assert_eq!(high.len(), 3 + 17 + 8 + 4);
        let narrow = capability(Band::Ghz5, Family::Ax210, Rf::Gf, true, false, false);
        assert_eq!(narrow[9], 0x04);
        assert_eq!(narrow.len(), 3 + 17 + 4 + 4);
    }

    #[test]
    fn a_single_chain_names_one_stream() {
        let single = capability(Band::Ghz5, Family::Ax210, Rf::Gf, false, true, false);
        assert_eq!(single[9 + 2] & 0x04, 0);
        assert_eq!(single[9 + 5], 0);
        assert_eq!(single[9 + 7], 0x0e);
        assert_eq!(single[20..24], [0xfe, 0xff, 0xfe, 0xff]);
    }

    #[test]
    fn the_radio_decides_small_rus_and_full_mu_mimo() {
        let hr = capability(Band::Ghz5, Family::Ax200, Rf::Hr, true, true, false);
        assert_eq!(hr[9 + 9], 0xf0);
        assert_eq!(hr[9 + 2] & 0x40, 0);
        let gf = capability(Band::Ghz5, Family::Ax210, Rf::Gf, true, true, false);
        assert_eq!(gf[9 + 9], 0xfc);
        assert_ne!(gf[9 + 2] & 0x40, 0);
    }

    #[test]
    fn the_element_parses_to_the_maps_it_was_built_from() {
        for (two_streams, wide) in [(true, true), (true, false), (false, true)] {
            let he = parsed(Band::Ghz5, Family::Ax210, two_streams, wide);
            let he = he.he().unwrap();
            let [narrow, broad, _] = maps(two_streams);
            assert_eq!(he.mcs_80, narrow);
            assert_eq!(he.mcs_160, wide.then_some(broad));
            assert_eq!(he.mcs_80p80, None);
            assert_eq!(he.ppe.as_slice(), THRESHOLDS);
        }
        assert!(parsed(Band::Ghz2, Family::Ax200, true, true).he().is_some());
    }

    fn radio(family: Family, radio: Rf, chains: (u32, u32)) -> super::super::Device {
        super::super::Device {
            family,
            radio,
            chains,
            eht: None,
        }
    }

    /// The bodies of `elements` with `id`, and an extension's first byte.
    fn named(elements: &[u8], id: u8, extension: Option<u8>) -> Option<&[u8]> {
        let mut rest = elements;
        while let [found, length, body @ ..] = rest {
            let (body, after) = body.split_at(usize::from(*length));
            if *found == id && extension.is_none_or(|extension| body.first() == Some(&extension)) {
                return Some(body);
            }
            rest = after;
        }
        None
    }

    /// Between a station of `device` and a Wi-Fi 6 AP of two streams.
    fn beside_an_ax_ap(
        band: Band,
        device: super::super::Device,
        widest: Width,
        mode: Mode,
        width: Width,
    ) -> Result<Negotiated, crate::wifi::station::phy::Error> {
        let station = super::super::capability_elements(band, device, widest);
        let mut ap = super::super::probe_elements(band, ax210(), Width::Mhz160);
        ap.extend([221, 24, 0, 0x50, 0xf2, 2, 1, 1, 0x80, 0]);
        for category in 0..4 {
            ap.extend([category << 5 | 3, 0xa4, 0, 0]);
        }
        let parsed = |role, elements: &[u8]| Capabilities::parse(band, role, elements).unwrap();
        Negotiated::between(
            &parsed(Role::Station, &station),
            &parsed(Role::AccessPoint, &ap),
            mode,
            width,
        )
    }

    #[test]
    fn a_jefferson_peak_asks_to_associate_with_ht_and_vht_and_nothing_of_he() {
        for family in [Family::Ax200, Family::Ax210] {
            for band in [Band::Ghz2, Band::Ghz5] {
                let jf = radio(family, Rf::Jf, (3, 3));
                let elements = super::super::capability_elements(band, jf, Width::Mhz160);
                let capabilities = Capabilities::parse(band, Role::Station, &elements).unwrap();
                assert!(capabilities.he().is_none() && capabilities.he_6ghz().is_none());
                assert!(capabilities.ht().is_some());
                assert_eq!(capabilities.vht().is_some(), band == Band::Ghz5);
                assert!(named(&elements, EXTENSION, None).is_none(), "{band:?}");
                // No Multiple BSSID, and none of `iwl_vendor_caps`.
                assert_eq!(
                    named(&elements, 127, None).unwrap(),
                    [4, 0, 0, 0, 0, 0, 0, 0xc0, 1]
                );
                assert_eq!(named(&elements, 221, None).unwrap()[..3], [0, 0x50, 0xf2]);
            }
        }
        // The AX201's request is what it was: HE, Multiple BSSID and Intel's
        // capabilities.
        let hr = radio(Family::Ax200, Rf::Hr, (3, 3));
        let elements = super::super::capability_elements(Band::Ghz5, hr, Width::Mhz160);
        assert!(named(&elements, EXTENSION, Some(HE_CAPABILITIES)).is_some());
        assert_eq!(named(&elements, 127, None).unwrap()[2], 0x40);
        assert_eq!(named(&elements, 221, None).unwrap()[..3], [0, 0x17, 0x35]);
    }

    #[test]
    fn a_jefferson_peak_joins_a_wifi_6_ap_in_vht() {
        let jf = || radio(Family::Ax200, Rf::Jf, (3, 3));
        let join = |mode, width| beside_an_ax_ap(Band::Ghz5, jf(), Width::Mhz160, mode, width);
        assert!(join(Mode::He, Width::Mhz80).is_err());
        let vht = join(Mode::Vht, Width::Mhz160).unwrap();
        assert!(vht.he.is_none() && vht.eht.is_none());
        let shape = commands::RateShape::of(4).unwrap();
        let rates = commands::rate_config(&vht, Band::Ghz5, 3, shape, true, 0, 0).unwrap();
        assert_eq!(rates[shape.head + 1], 2, "IWL_TLC_MNG_MODE_VHT");
        assert_ne!(rates[shape.head + 3], 0, "short guard intervals are named");
        assert_eq!(rates[shape.head + 4] & 1, 1, "STBC of two antennas");
        let streams = |nss: usize| {
            let at = shape.head + 8 + nss * shape.classes * shape.rate_bytes;
            u16::from_le_bytes(rates[at..at + 2].try_into().unwrap())
        };
        assert_eq!((streams(0), streams(1)), (0x3ff, 0x3ff));
    }

    /// Wireless-AC 9461 and 9462, and AX101, whichever antenna theirs is.
    #[test]
    fn one_antenna_offers_one_stream_and_sends_with_it() {
        for antenna in [1, 2] {
            for (device, mode) in [
                (radio(Family::Ax200, Rf::Jf, (antenna, antenna)), Mode::Vht),
                (radio(Family::Ax210, Rf::Hr, (antenna, antenna)), Mode::He),
            ] {
                let elements = super::super::capability_elements(Band::Ghz5, device, Width::Mhz80);
                let ht = named(&elements, 45, None).unwrap();
                assert_eq!(ht[0] & 0x80, 0, "no transmit STBC");
                assert_eq!(ht[3..5], [0xff, 0]);
                let vht = named(&elements, 191, None).unwrap();
                assert_eq!(vht[4..6], [0xfe, 0xff]);
                assert_eq!(vht[0] & 0x44, 0, "no 160 MHz");
                if let Some(he) = named(&elements, EXTENSION, Some(HE_CAPABILITIES)) {
                    assert_eq!(he[7] & 0x08, 0, "no 160 MHz");
                    assert_eq!(he[18..22], [0xfe, 0xff, 0xfe, 0xff]);
                }
                let negotiated =
                    beside_an_ax_ap(Band::Ghz5, device, Width::Mhz80, mode, Width::Mhz80).unwrap();
                let shape = commands::RateShape::of(4).unwrap();
                let antennas = antenna as u8;
                let rates =
                    commands::rate_config(&negotiated, Band::Ghz5, antennas, shape, true, 0, 0)
                        .unwrap();
                assert_eq!(rates[shape.head + 2], antennas);
                assert_eq!(rates[shape.head + 4] & 1, 0, "no STBC from one antenna");
            }
        }
    }
}
