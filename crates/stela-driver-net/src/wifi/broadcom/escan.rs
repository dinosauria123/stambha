// SPDX-License-Identifier: ISC
// Copyright (c) 2010 Broadcom Corporation
//! Scanning by "escan" (`brcmf_escan_prep`, `brcmf_run_escan`,
//! `brcmf_cfg80211_escan_handler`): the v1 scan request this firmware
//! takes (it has no `scan_ver`), each `ESCAN_RESULT` event's one
//! `brcmf_bss_info_le`, and the D11AC channel specs (`brcmu_d11.c`) the
//! BCM4350 speaks.
use super::fweh::{self, Event};
use alloc::vec::Vec;

/// `BRCMF_ESCAN_REQ_VERSION`, `WL_ESCAN_ACTION_START`, brcmfmac's sync ID.
const ESCAN_REQ_VERSION: u32 = 1;
const ACTION_START: u16 = 1;
pub const SYNC_ID: u16 = 0x1234;
/// `BRCMF_SCAN_PARAMS_FIXED_SIZE` and the escan header before it.
const SCAN_PARAMS_FIXED_SIZE: usize = 64;
const ESCAN_HEADER: usize = 8;
/// `DOT11_BSSTYPE_ANY`, `BRCMF_SCANTYPE_ACTIVE`/`_PASSIVE`.
const BSSTYPE_ANY: u8 = 2;
const SCANTYPE_ACTIVE: u8 = 0;
const SCANTYPE_PASSIVE: u8 = 1;
const NSSID_SHIFT: u32 = 16;
/// `WL_ESCAN_RESULTS_FIXED_SIZE` and `sizeof(struct brcmf_bss_info_le)`.
const RESULTS_FIXED_SIZE: usize = 12;
const BSS_INFO_FIXED: usize = 128;
/// `WLAN_CAPABILITY_IBSS`.
const CAPABILITY_IBSS: u16 = 0x0002;

/// D11AC chanspec fields (`brcmu_d11.h`).
const CH_MASK: u16 = 0x00ff;
const SB_MASK: u16 = 0x0700;
const SB_SHIFT: u16 = 8;
const BW_MASK: u16 = 0x3800;
pub const BW_20: u16 = 0x1000;
pub const BW_40: u16 = 0x1800;
pub const BW_80: u16 = 0x2000;
const BND_MASK: u16 = 0xc000;
pub const BND_2G: u16 = 0x0000;
pub const BND_5G: u16 = 0xc000;

/// A channel as the firmware names it.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Chanspec {
    /// The control (primary) channel number.
    pub control: u8,
    pub five_ghz: bool,
    /// 20, 40, 80 or 160 MHz.
    pub width_mhz: u16,
}

/// `brcmu_d11ac_encchspec` for a 20 MHz channel (what brcmfmac's
/// `channel_to_chanspec` gives a scan or join channel).
pub fn encode20(channel: u8, five_ghz: bool) -> u16 {
    u16::from(channel) | BW_20 | if five_ghz { BND_5G } else { BND_2G }
}

/// `brcmu_d11ac_decchspec`: the control channel of 20, 40 and 80 MHz
/// specs; `None` for others.
pub fn decode(chanspec: u16) -> Option<Chanspec> {
    let ch = (chanspec & CH_MASK) as u8;
    let sb = (chanspec & SB_MASK) >> SB_SHIFT;
    let five_ghz = match chanspec & BND_MASK {
        BND_2G => false,
        BND_5G => true,
        _ => return None,
    };
    let (control, width_mhz) = match chanspec & BW_MASK {
        BW_20 => (ch, 20),
        BW_40 => (
            if sb == 0 {
                ch.checked_sub(2)?
            } else {
                ch.checked_add(2)?
            },
            40,
        ),
        BW_80 => (ch.checked_sub(6)?.checked_add((sb as u8) * 4)?, 80),
        _ => return None,
    };
    Some(Chanspec {
        control,
        five_ghz,
        width_mhz,
    })
}

/// `brcmf_run_escan` with `brcmf_escan_prep` and the v1 conversion: the
/// "escan" iovar's value for the given chanspecs (empty: all) and SSIDs
/// (empty: a passive scan of any).
pub fn request(chanspecs: &[u16], ssids: &[&[u8]]) -> Vec<u8> {
    let n_channels = chanspecs.len();
    let size =
        ESCAN_HEADER + SCAN_PARAMS_FIXED_SIZE + 4 * n_channels.div_ceil(2) + 36 * ssids.len();
    let mut b = alloc::vec![0u8; size];
    b[0..4].copy_from_slice(&ESCAN_REQ_VERSION.to_le_bytes());
    b[4..6].copy_from_slice(&ACTION_START.to_le_bytes());
    b[6..8].copy_from_slice(&SYNC_ID.to_le_bytes());
    let p = ESCAN_HEADER;
    // ssid_le zero, bssid broadcast.
    b[p + 36..p + 42].fill(0xff);
    b[p + 42] = BSSTYPE_ANY;
    b[p + 43] = if ssids.is_empty() {
        SCANTYPE_PASSIVE
    } else {
        SCANTYPE_ACTIVE
    };
    for field in [44, 48, 52, 56] {
        b[p + field..p + field + 4].copy_from_slice(&u32::MAX.to_le_bytes());
    }
    let channel_num = (ssids.len() as u32) << NSSID_SHIFT | (n_channels as u32 & 0xffff);
    b[p + 60..p + 64].copy_from_slice(&channel_num.to_le_bytes());
    for (i, chanspec) in chanspecs.iter().enumerate() {
        let at = p + 64 + 2 * i;
        b[at..at + 2].copy_from_slice(&chanspec.to_le_bytes());
    }
    let mut at = p + 64 + (2 * n_channels).next_multiple_of(4);
    for ssid in ssids {
        let len = ssid.len().min(32);
        b[at..at + 4].copy_from_slice(&(len as u32).to_le_bytes());
        b[at + 4..at + 4 + len].copy_from_slice(&ssid[..len]);
        at += 36;
    }
    b
}

/// One BSS from `brcmf_bss_info_le`.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Bss {
    pub bssid: [u8; 6],
    pub beacon_period: u16,
    pub capability: u16,
    pub ssid: Vec<u8>,
    pub chanspec: Chanspec,
    pub rssi_dbm: i16,
    /// The beacon's or probe response's elements.
    pub elements: Vec<u8>,
}

fn le16(b: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([b[at], b[at + 1]])
}
fn le32(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

/// `brcmf_bss_info_le` as a [`Bss`]; `None` if malformed.
pub fn parse_bss(info: &[u8]) -> Option<Bss> {
    if info.len() < BSS_INFO_FIXED {
        return None;
    }
    let length = le32(info, 4) as usize;
    if length > info.len() || length < BSS_INFO_FIXED {
        return None;
    }
    let ssid_len = usize::from(info[18]).min(32);
    let ie_offset = usize::from(le16(info, 116));
    let ie_length = le32(info, 120) as usize;
    let elements = info.get(ie_offset..ie_offset.checked_add(ie_length)?)?;
    if ie_offset + ie_length > length {
        return None;
    }
    Some(Bss {
        bssid: info[8..14].try_into().ok()?,
        beacon_period: le16(info, 14),
        capability: le16(info, 16),
        ssid: info[19..19 + ssid_len].to_vec(),
        chanspec: decode(le16(info, 72))?,
        rssi_dbm: le16(info, 78) as i16,
        elements: elements.to_vec(),
    })
}

/// Where an escan stands after an event.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum Progress {
    /// A result (kept or merged) or nothing usable: more follow.
    Partial,
    /// The scan ended; `true` when it finished rather than aborting.
    Done(bool),
}

/// The BSSs one escan found (`brcmf_cfg80211_escan_handler`'s list, with
/// `brcmf_compare_update_same_bss` keeping the stronger of a BSS heard on
/// the same band twice).
#[derive(Default)]
pub struct Results {
    pub bss: Vec<Bss>,
}

impl Results {
    pub fn handle(&mut self, event: &Event) -> Progress {
        if event.status != fweh::status::PARTIAL {
            return Progress::Done(event.status == fweh::status::SUCCESS);
        }
        let data = &event.data;
        if data.len() < RESULTS_FIXED_SIZE + BSS_INFO_FIXED {
            return Progress::Partial;
        }
        let buflen = le32(data, 0) as usize;
        if buflen > data.len()
            || buflen < RESULTS_FIXED_SIZE + BSS_INFO_FIXED
            || le16(data, 10) != 1
        {
            return Progress::Partial;
        }
        let info = &data[RESULTS_FIXED_SIZE..buflen];
        if le32(info, 4) as usize != buflen - RESULTS_FIXED_SIZE {
            return Progress::Partial;
        }
        let Some(bss) = parse_bss(info) else {
            return Progress::Partial;
        };
        if bss.capability & CAPABILITY_IBSS != 0 {
            return Progress::Partial;
        }
        if let Some(same) = self.bss.iter_mut().find(|known| {
            known.bssid == bss.bssid
                && known.ssid == bss.ssid
                && known.chanspec.five_ghz == bss.chanspec.five_ghz
        }) {
            if bss.rssi_dbm > same.rssi_dbm {
                *same = bss;
            }
        } else {
            self.bss.push(bss);
        }
        Progress::Partial
    }
}

/// A `brcmf_escan_result_le` event payload carrying `bss`, for tests and
/// models.
pub fn result_event(bss: &Bss, chanspec: u16) -> Vec<u8> {
    let length = BSS_INFO_FIXED + bss.elements.len();
    let mut info = alloc::vec![0u8; length];
    info[0..4].copy_from_slice(&109u32.to_le_bytes());
    info[4..8].copy_from_slice(&(length as u32).to_le_bytes());
    info[8..14].copy_from_slice(&bss.bssid);
    info[14..16].copy_from_slice(&bss.beacon_period.to_le_bytes());
    info[16..18].copy_from_slice(&bss.capability.to_le_bytes());
    info[18] = bss.ssid.len() as u8;
    info[19..19 + bss.ssid.len()].copy_from_slice(&bss.ssid);
    info[72..74].copy_from_slice(&chanspec.to_le_bytes());
    info[78..80].copy_from_slice(&(bss.rssi_dbm as u16).to_le_bytes());
    info[116..118].copy_from_slice(&(BSS_INFO_FIXED as u16).to_le_bytes());
    info[120..124].copy_from_slice(&(bss.elements.len() as u32).to_le_bytes());
    info[BSS_INFO_FIXED..].copy_from_slice(&bss.elements);
    let mut data = alloc::vec![0u8; RESULTS_FIXED_SIZE];
    data[0..4].copy_from_slice(&((RESULTS_FIXED_SIZE + length) as u32).to_le_bytes());
    data[4..8].copy_from_slice(&109u32.to_le_bytes());
    data[8..10].copy_from_slice(&SYNC_ID.to_le_bytes());
    data[10..12].copy_from_slice(&1u16.to_le_bytes());
    data.extend_from_slice(&info);
    data
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wifi::broadcom::fwil::event;

    #[test]
    fn chanspecs_are_d11ac() {
        assert_eq!(encode20(1, false), 0x1001);
        assert_eq!(encode20(36, true), 0xd024);
        assert_eq!(
            decode(0xd024),
            Some(Chanspec {
                control: 36,
                five_ghz: true,
                width_mhz: 20
            })
        );
        // 40 MHz centred on 38, upper and lower; 80 MHz centred on 42.
        assert_eq!(decode(0xd826).unwrap().control, 36);
        assert_eq!(decode(0xd926).unwrap().control, 40);
        assert_eq!(decode(0xe02a).unwrap().control, 36);
        assert_eq!(decode(0xe32a).unwrap().control, 48);
        assert_eq!(decode(0xe32a).unwrap().width_mhz, 80);
        assert_eq!(
            decode(0x1006).unwrap(),
            Chanspec {
                control: 6,
                five_ghz: false,
                width_mhz: 20
            }
        );
        // A band brcmfmac does not decode here (6 GHz's 0x8000), and 160.
        assert_eq!(decode(0x9001), None);
        assert_eq!(decode(0xe832), None);
    }

    #[test]
    fn the_escan_request_is_the_v1_struct() {
        let all = request(&[], &[]);
        assert_eq!(all.len(), 72);
        assert_eq!(all[0..8], [1, 0, 0, 0, 1, 0, 0x34, 0x12]);
        assert_eq!(
            all[8 + 36..8 + 44],
            [0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 2, 1]
        );
        assert_eq!(all[8 + 44..8 + 60], [0xff; 16]);
        assert_eq!(all[8 + 60..8 + 64], [0; 4]);
        let some = request(&[0x1001, 0x1006, 0xd024], &[b"home"]);
        // 72 + 2 words for 3 channels + one SSID.
        assert_eq!(some.len(), 72 + 8 + 36);
        assert_eq!(some[8 + 43], 0);
        assert_eq!(some[8 + 60..8 + 64], [3, 0, 1, 0]);
        assert_eq!(some[72..78], [0x01, 0x10, 0x06, 0x10, 0x24, 0xd0]);
        assert_eq!(some[80..88], [4, 0, 0, 0, b'h', b'o', b'm', b'e']);
    }

    fn bss(rssi: i16) -> Bss {
        Bss {
            bssid: [2, 0, 0, 0, 0, 1],
            beacon_period: 100,
            capability: 0x0411,
            ssid: b"home".to_vec(),
            chanspec: Chanspec {
                control: 36,
                five_ghz: true,
                width_mhz: 20,
            },
            rssi_dbm: rssi,
            elements: alloc::vec![0, 4, b'h', b'o', b'm', b'e', 48, 2, 1, 0],
        }
    }

    fn escan_event(status: u32, data: &[u8]) -> Event {
        fweh::parse(&fweh::build(
            event::ESCAN_RESULT,
            status,
            0,
            0,
            [0; 6],
            data,
        ))
        .unwrap()
    }

    #[test]
    fn results_parse_merge_and_end() {
        let mut results = Results::default();
        let weak = escan_event(fweh::status::PARTIAL, &result_event(&bss(-70), 0xd024));
        let strong = escan_event(fweh::status::PARTIAL, &result_event(&bss(-50), 0xd024));
        assert_eq!(results.handle(&weak), Progress::Partial);
        assert_eq!(results.handle(&strong), Progress::Partial);
        assert_eq!(results.handle(&weak), Progress::Partial);
        assert_eq!(results.bss, [bss(-50)]);
        // An IBSS and a truncated record are dropped.
        let mut ibss = bss(-40);
        ibss.capability |= 2;
        ibss.bssid[5] = 9;
        results.handle(&escan_event(
            fweh::status::PARTIAL,
            &result_event(&ibss, 0xd024),
        ));
        let mut cut = result_event(&bss(-40), 0xd024);
        cut[0] = 200;
        results.handle(&escan_event(fweh::status::PARTIAL, &cut));
        assert_eq!(results.bss.len(), 1);
        assert_eq!(results.handle(&escan_event(0, &[])), Progress::Done(true));
        assert_eq!(results.handle(&escan_event(4, &[])), Progress::Done(false));
    }
}
