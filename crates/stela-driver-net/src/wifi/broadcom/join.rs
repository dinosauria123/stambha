// SPDX-License-Identifier: ISC
// Copyright (c) 2010 Broadcom Corporation
//! Joining a WPA2-PSK (or open) network the way brcmfmac's
//! `brcmf_cfg80211_connect` does when the host runs the supplicant (this
//! firmware has no in-dongle supplicant, "idsup"): the host's RSN element
//! handed over as "wpaie" so the firmware's association request carries it,
//! "wpa_auth", "auth", "wsec", the MFP mode from that element, the join
//! preference, then "join" with the SSID, BSSID and channel (`SET_SSID` if
//! the firmware refuses it). The 4-way handshake then runs on the host over
//! the data path, and its keys go in with "wsec_key"
//! (`brcmf_cfg80211_add_key`). `DISASSOC` leaves.
use super::{
    escan,
    fwil::{self, Control},
    pcie::Error,
};
use alloc::vec::Vec;

/// `WPA2_AUTH_UNSPECIFIED`, `WPA2_AUTH_PSK`, `WPA_AUTH_DISABLED`
/// (`brcmu_wifi.h`).
pub const WPA2_AUTH_UNSPECIFIED: u32 = 0x0040;
pub const WPA2_AUTH_PSK: u32 = 0x0080;
pub const WPA_AUTH_DISABLED: u32 = 0;
/// `AES_ENABLED`.
pub const AES_ENABLED: u32 = 0x0004;
/// `CRYPTO_ALGO_AES_CCM`, `BRCMF_PRIMARY_KEY`.
pub const CRYPTO_ALGO_AES_CCM: u32 = 4;
pub const PRIMARY_KEY: u32 = 1 << 1;
/// `BRCMF_MFP_NONE`/`_CAPABLE`/`_REQUIRED`, RSN capability bits.
const MFP_NONE: u32 = 0;
const MFP_CAPABLE: u32 = 1;
const MFP_REQUIRED: u32 = 2;
const RSN_CAP_MFPR: u16 = 0x40;
const RSN_CAP_MFPC: u16 = 0x80;
/// `WLC_BAND_AUTO` for `SET_ASSOC_PREFER`.
const C_SET_ASSOC_PREFER: u32 = 205;
/// `BRCMF_SCAN_JOIN_*` (`cfg80211.c:80-82`).
const JOIN_ACTIVE_DWELL_MS: u32 = 320;
const JOIN_PASSIVE_DWELL_MS: u32 = 400;
const JOIN_PROBE_INTERVAL_MS: u32 = 20;
/// `sizeof(struct brcmf_wsec_key_le)`.
pub const WSEC_KEY_LEN: usize = 164;

/// One network to join.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Join<'a> {
    pub ssid: &'a [u8],
    pub bssid: [u8; 6],
    /// The BSS's control channel, as a 20 MHz chanspec.
    pub chanspec: Option<u16>,
    /// The station's RSN element (id and length first) for WPA2, or none
    /// for an open network.
    pub rsn: Option<&'a [u8]>,
}

/// The MFP mode brcmfmac reads from the RSN element's capabilities
/// (`brcmf_set_key_mgmt`); `None` when the element ends before them.
fn mfp(rsn: &[u8]) -> Option<u32> {
    // id, len, version, group suite.
    let mut offset = 2 + 2 + 4;
    let count = |at: usize| -> Option<usize> {
        Some(usize::from(*rsn.get(at)?) | usize::from(*rsn.get(at + 1)?) << 8)
    };
    if offset + 2 >= rsn.len() {
        return None;
    }
    offset += 2 + 4 * count(offset)?;
    if offset + 2 >= rsn.len() {
        return None;
    }
    offset += 2 + 4 * count(offset)?;
    if offset + 2 > rsn.len() {
        return None;
    }
    let caps = count(offset)? as u16;
    Some(if caps & RSN_CAP_MFPR != 0 {
        MFP_REQUIRED
    } else if caps & RSN_CAP_MFPC != 0 {
        MFP_CAPABLE
    } else {
        MFP_NONE
    })
}

/// `struct brcmf_ext_join_params_le` cut where brcmfmac cuts it: with one
/// chanspec when the channel is known.
pub fn ext_join_params(join: &Join<'_>) -> Vec<u8> {
    let mut b = alloc::vec![0u8; 36 + 20 + 16];
    let len = join.ssid.len().min(32);
    b[0..4].copy_from_slice(&(len as u32).to_le_bytes());
    b[4..4 + len].copy_from_slice(&join.ssid[..len]);
    // brcmf_join_scan_params_le: scan_type -1, then the times.
    b[36] = 0xff;
    let (nprobes, active, passive) = if join.chanspec.is_some() {
        (
            JOIN_ACTIVE_DWELL_MS / JOIN_PROBE_INTERVAL_MS,
            JOIN_ACTIVE_DWELL_MS,
            JOIN_PASSIVE_DWELL_MS,
        )
    } else {
        (u32::MAX, u32::MAX, u32::MAX)
    };
    b[40..44].copy_from_slice(&nprobes.to_le_bytes());
    b[44..48].copy_from_slice(&active.to_le_bytes());
    b[48..52].copy_from_slice(&passive.to_le_bytes());
    b[52..56].copy_from_slice(&u32::MAX.to_le_bytes());
    // brcmf_assoc_params_le
    b[56..62].copy_from_slice(&join.bssid);
    let mut size = 56 + 12;
    if let Some(chanspec) = join.chanspec {
        b[64..68].copy_from_slice(&1u32.to_le_bytes());
        b[68..70].copy_from_slice(&chanspec.to_le_bytes());
        size += 2;
    }
    b.truncate(size);
    b
}

/// `struct brcmf_join_params` for the `SET_SSID` fallback.
pub fn join_params(join: &Join<'_>) -> Vec<u8> {
    let mut b = alloc::vec![0u8; 36 + 16];
    let len = join.ssid.len().min(32);
    b[0..4].copy_from_slice(&(len as u32).to_le_bytes());
    b[4..4 + len].copy_from_slice(&join.ssid[..len]);
    b[36..42].copy_from_slice(&join.bssid);
    match join.chanspec {
        Some(chanspec) => {
            b[44..48].copy_from_slice(&1u32.to_le_bytes());
            b[48..50].copy_from_slice(&chanspec.to_le_bytes());
        }
        None => b.truncate(36),
    }
    b
}

/// `brcmf_cfg80211_connect` for a host-supplicant WPA2-PSK or open join.
pub fn connect(c: &mut dyn Control, join: &Join<'_>) -> Result<(), Error> {
    let rsn = join.rsn.unwrap_or(&[]);
    // Its result is not checked.
    let _ = fwil::iovar_set(c, "wpaie", rsn);
    // brcmf_set_wpa_version
    let wpa_auth = if join.rsn.is_some() {
        WPA2_AUTH_PSK | WPA2_AUTH_UNSPECIFIED
    } else {
        WPA_AUTH_DISABLED
    };
    fwil::iovar_int_set(c, "wpa_auth", wpa_auth)?;
    // brcmf_set_auth_type: open system.
    fwil::iovar_int_set(c, "auth", 0)?;
    // brcmf_set_wsec_mode: CCMP pairwise and group.
    let wsec = if join.rsn.is_some() { AES_ENABLED } else { 0 };
    fwil::iovar_int_set(c, "wsec", wsec)?;
    // brcmf_set_key_mgmt: only with an AKM (PSK).
    if join.rsn.is_some() {
        let current = fwil::iovar_int_get(c, "wpa_auth")?;
        if current & (WPA2_AUTH_PSK | WPA2_AUTH_UNSPECIFIED) == 0 {
            return Err(Error::Firmware("wpa_auth did not keep WPA2"));
        }
        if let Some(mode) = mfp(rsn) {
            let _ = fwil::iovar_int_set(c, "mfp", mode);
        }
        fwil::iovar_int_set(c, "wpa_auth", WPA2_AUTH_PSK)?;
    }
    // brcmf_set_join_pref with no BSS selection.
    let _ = fwil::cmd_int_set(c, C_SET_ASSOC_PREFER, 0);
    let join_pref = [4, 2, 8, 1, 1, 2, 0, 0];
    let _ = fwil::iovar_set(c, "join_pref", &join_pref);
    if fwil::iovar_set(c, "join", &ext_join_params(join)).is_ok() {
        return Ok(());
    }
    fwil::cmd_data(c, fwil::C_SET_SSID, &mut join_params(join))
}

/// `struct brcmf_wsec_key_le` for a CCMP key: pairwise keys name the
/// peer, group keys are primary (`brcmf_cfg80211_add_key`); `rx_seq` is
/// the 6-byte receive sequence counter, when known.
pub fn wsec_key(
    index: u32,
    key: &[u8],
    peer: Option<[u8; 6]>,
    rx_seq: Option<[u8; 6]>,
) -> [u8; WSEC_KEY_LEN] {
    let mut b = [0u8; WSEC_KEY_LEN];
    let len = key.len().min(32);
    b[0..4].copy_from_slice(&index.to_le_bytes());
    b[4..8].copy_from_slice(&(len as u32).to_le_bytes());
    b[8..8 + len].copy_from_slice(&key[..len]);
    b[112..116].copy_from_slice(&CRYPTO_ALGO_AES_CCM.to_le_bytes());
    let flags = if peer.is_some() { 0 } else { PRIMARY_KEY };
    b[116..120].copy_from_slice(&flags.to_le_bytes());
    if let Some(iv) = rx_seq {
        b[132..136].copy_from_slice(&1u32.to_le_bytes());
        let hi = u32::from_le_bytes([iv[2], iv[3], iv[4], iv[5]]);
        let lo = u16::from_le_bytes([iv[0], iv[1]]);
        b[140..144].copy_from_slice(&hi.to_le_bytes());
        b[144..146].copy_from_slice(&lo.to_le_bytes());
    }
    if let Some(peer) = peer {
        b[156..162].copy_from_slice(&peer);
    }
    b
}

/// `brcmf_cfg80211_add_key` for CCMP: the key, then for a group key the
/// AES bit added to "wsec".
pub fn add_key(
    c: &mut dyn Control,
    index: u32,
    key: &[u8],
    peer: Option<[u8; 6]>,
    rx_seq: Option<[u8; 6]>,
) -> Result<(), Error> {
    fwil::iovar_set(c, "wsec_key", &wsec_key(index, key, peer, rx_seq))?;
    if peer.is_some() {
        return Ok(());
    }
    let wsec = fwil::iovar_int_get(c, "wsec")?;
    fwil::iovar_int_set(c, "wsec", wsec | AES_ENABLED)
}

/// `brcmf_cfg80211_disconnect`: `DISASSOC` with the reason and the BSSID.
pub fn disconnect(c: &mut dyn Control, bssid: [u8; 6], reason: u16) -> Result<(), Error> {
    let mut scbval = [0u8; 12];
    scbval[..4].copy_from_slice(&u32::from(reason).to_le_bytes());
    scbval[4..10].copy_from_slice(&bssid);
    fwil::cmd_data(c, fwil::C_DISASSOC, &mut scbval)
}

/// The 20 MHz chanspec a join names for a BSS the scan found.
pub fn chanspec_of(bss: &escan::Bss) -> u16 {
    escan::encode20(bss.chanspec.control, bss.chanspec.five_ghz)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wifi::broadcom::fwil::{C_GET_VAR, C_SET_SSID, C_SET_VAR, iovar};

    struct Script {
        sent: Vec<(u32, Vec<u8>)>,
        refuse_join: bool,
    }

    impl Control for Script {
        fn dcmd(&mut self, cmd: u32, buf: &mut [u8]) -> Result<i16, Error> {
            self.sent.push((cmd, buf.to_vec()));
            if cmd == C_GET_VAR && buf.starts_with(b"wpa_auth\0") {
                buf[..4].copy_from_slice(&0xC0u32.to_le_bytes());
            }
            if cmd == C_GET_VAR && buf.starts_with(b"wsec\0") {
                buf[..4].copy_from_slice(&4u32.to_le_bytes());
            }
            if self.refuse_join && cmd == C_SET_VAR && buf.starts_with(b"join\0") {
                return Ok(-23);
            }
            Ok(0)
        }
    }

    const BSSID: [u8; 6] = [0x02, 0x11, 0x22, 0x33, 0x44, 0x55];
    /// RSN: version 1, CCMP group, 1 CCMP pairwise, 1 PSK AKM, MFP capable.
    const RSN: [u8; 22] = [
        48, 20, 1, 0, 0x00, 0x0f, 0xac, 4, 1, 0, 0x00, 0x0f, 0xac, 4, 1, 0, 0x00, 0x0f, 0xac, 2,
        0x80, 0x00,
    ];

    fn int(v: u32) -> Vec<u8> {
        v.to_le_bytes().to_vec()
    }

    #[test]
    fn the_join_structs_are_brcmfmacs() {
        let join = Join {
            ssid: b"home",
            bssid: BSSID,
            chanspec: Some(0xd024),
            rsn: Some(&RSN),
        };
        let ext = ext_join_params(&join);
        assert_eq!(ext.len(), 70);
        assert_eq!(ext[0..8], [4, 0, 0, 0, b'h', b'o', b'm', b'e']);
        assert_eq!(
            ext[36..56],
            [
                0xff, 0, 0, 0, 16, 0, 0, 0, 0x40, 1, 0, 0, 0x90, 1, 0, 0, 0xff, 0xff, 0xff, 0xff
            ]
        );
        assert_eq!(
            ext[56..70],
            [
                0x02, 0x11, 0x22, 0x33, 0x44, 0x55, 0, 0, 1, 0, 0, 0, 0x24, 0xd0
            ]
        );
        let any = ext_join_params(&Join {
            chanspec: None,
            ..join.clone()
        });
        assert_eq!(any.len(), 68);
        assert_eq!(any[40..56], [0xff; 16]);
        let fallback = join_params(&join);
        assert_eq!(fallback.len(), 52);
        assert_eq!(
            fallback[36..52],
            [
                0x02, 0x11, 0x22, 0x33, 0x44, 0x55, 0, 0, 1, 0, 0, 0, 0x24, 0xd0, 0, 0
            ]
        );
        assert_eq!(
            join_params(&Join {
                chanspec: None,
                ..join
            })
            .len(),
            36
        );
    }

    #[test]
    fn connect_sends_brcmfmacs_sequence_for_wpa2_psk() {
        let mut fw = Script {
            sent: Vec::new(),
            refuse_join: false,
        };
        let join = Join {
            ssid: b"home",
            bssid: BSSID,
            chanspec: Some(0xd024),
            rsn: Some(&RSN),
        };
        connect(&mut fw, &join).unwrap();
        assert_eq!(
            fw.sent,
            [
                (C_SET_VAR, iovar("wpaie", &RSN)),
                (C_SET_VAR, iovar("wpa_auth", &int(0xC0))),
                (C_SET_VAR, iovar("auth", &int(0))),
                (C_SET_VAR, iovar("wsec", &int(4))),
                (C_GET_VAR, iovar("wpa_auth", &int(0))),
                (C_SET_VAR, iovar("mfp", &int(1))),
                (C_SET_VAR, iovar("wpa_auth", &int(0x80))),
                (205, int(0)),
                (C_SET_VAR, iovar("join_pref", &[4, 2, 8, 1, 1, 2, 0, 0])),
                (C_SET_VAR, iovar("join", &ext_join_params(&join))),
            ]
        );
    }

    #[test]
    fn a_refused_join_falls_back_to_set_ssid_and_open_networks_skip_the_akm() {
        let mut fw = Script {
            sent: Vec::new(),
            refuse_join: true,
        };
        let join = Join {
            ssid: b"cafe",
            bssid: [0xff; 6],
            chanspec: None,
            rsn: None,
        };
        connect(&mut fw, &join).unwrap();
        let cmds: Vec<_> = fw.sent.iter().map(|(c, b)| (*c, b[..4].to_vec())).collect();
        assert_eq!(cmds[0], (C_SET_VAR, b"wpai".to_vec()));
        assert_eq!(fw.sent[1], (C_SET_VAR, iovar("wpa_auth", &int(0))));
        assert_eq!(fw.sent[3], (C_SET_VAR, iovar("wsec", &int(0))));
        assert_eq!(fw.sent.last().unwrap(), &(C_SET_SSID, join_params(&join)));
        assert!(!fw.sent.iter().any(|(_, b)| b.starts_with(b"mfp\0")));
    }

    #[test]
    fn keys_are_the_wsec_key_struct() {
        let tk = [0x11u8; 16];
        let pairwise = wsec_key(0, &tk, Some(BSSID), None);
        assert_eq!(pairwise[0..8], [0, 0, 0, 0, 16, 0, 0, 0]);
        assert_eq!(pairwise[8..24], tk);
        assert_eq!(pairwise[112..120], [4, 0, 0, 0, 0, 0, 0, 0]);
        assert_eq!(pairwise[156..162], BSSID);
        let group = wsec_key(1, &tk, None, Some([1, 2, 3, 4, 5, 6]));
        assert_eq!(group[116..120], [2, 0, 0, 0]);
        assert_eq!(group[132..136], [1, 0, 0, 0]);
        assert_eq!(group[140..146], [3, 4, 5, 6, 1, 2]);
        assert_eq!(group[156..162], [0; 6]);

        let mut fw = Script {
            sent: Vec::new(),
            refuse_join: false,
        };
        add_key(&mut fw, 1, &tk, None, None).unwrap();
        assert_eq!(fw.sent[1], (C_GET_VAR, iovar("wsec", &int(0))));
        assert_eq!(fw.sent[2], (C_SET_VAR, iovar("wsec", &int(4))));
        disconnect(&mut fw, BSSID, 3).unwrap();
        assert_eq!(
            fw.sent[3],
            (
                52,
                alloc::vec![3, 0, 0, 0, 0x02, 0x11, 0x22, 0x33, 0x44, 0x55, 0, 0]
            )
        );
    }

    #[test]
    fn mfp_comes_from_the_rsn_capabilities() {
        assert_eq!(mfp(&RSN), Some(MFP_CAPABLE));
        let mut required = RSN;
        required[20] = 0xC0;
        assert_eq!(mfp(&required), Some(MFP_REQUIRED));
        assert_eq!(mfp(&RSN[..20]), None);
    }
}
