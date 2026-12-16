// SPDX-License-Identifier: ISC
// Copyright (c) 2012 Broadcom Corporation
//! Firmware events (`fweh.c`, `fweh.h:200-250`): an Ethernet frame of
//! type `ETH_P_LINK_CTL` with Broadcom's OUI header and a big-endian
//! `brcmf_event_msg`, then the event's data.

/// `ETH_P_LINK_CTL`.
pub const ETH_P_LINK_CTL: u16 = 0x886c;
/// `BRCM_OUI`, `BCMILCP_SUBTYPE_VENDOR_LONG`, `BCMILCP_BCM_SUBTYPE_EVENT`.
const BRCM_OUI: [u8; 3] = [0x00, 0x10, 0x18];
const SUBTYPE_VENDOR_LONG: u16 = 32769;
const BCM_SUBTYPE_EVENT: u16 = 1;
/// `ethhdr` + `brcm_ethhdr` + `brcmf_event_msg_be`.
pub const HEADER_LEN: usize = 14 + 10 + 48;

/// `BRCMF_E_STATUS_*` (`fweh.h:118-133`).
pub mod status {
    pub const SUCCESS: u32 = 0;
    pub const FAIL: u32 = 1;
    pub const TIMEOUT: u32 = 2;
    pub const NO_NETWORKS: u32 = 3;
    pub const ABORT: u32 = 4;
    pub const PARTIAL: u32 = 8;
}
/// `BRCMF_EVENT_MSG_LINK`.
pub const FLAG_LINK: u16 = 0x01;

/// One `brcmf_event_msg` with its data.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Event {
    pub code: u32,
    pub flags: u16,
    pub status: u32,
    pub reason: u32,
    pub auth_type: u32,
    pub addr: [u8; 6],
    pub ifidx: u8,
    pub bsscfgidx: u8,
    pub data: alloc::vec::Vec<u8>,
}

fn be16(b: &[u8], at: usize) -> u16 {
    u16::from_be_bytes([b[at], b[at + 1]])
}
fn be32(b: &[u8], at: usize) -> u32 {
    u32::from_be_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

/// `brcmf_fweh_process_event`'s checks, then the message: `None` for a
/// frame that is not a Broadcom event or whose data runs past it.
pub fn parse(frame: &[u8]) -> Option<Event> {
    if frame.len() < HEADER_LEN || be16(frame, 12) != ETH_P_LINK_CTL {
        return None;
    }
    let hdr = &frame[14..24];
    if be16(hdr, 0) != SUBTYPE_VENDOR_LONG
        || hdr[5..8] != BRCM_OUI
        || be16(hdr, 8) != BCM_SUBTYPE_EVENT
    {
        return None;
    }
    let msg = &frame[24..72];
    let datalen = be32(msg, 20) as usize;
    let data = frame.get(HEADER_LEN..HEADER_LEN.checked_add(datalen)?)?;
    Some(Event {
        flags: be16(msg, 2),
        code: be32(msg, 4),
        status: be32(msg, 8),
        reason: be32(msg, 12),
        auth_type: be32(msg, 16),
        addr: msg[24..30].try_into().ok()?,
        ifidx: msg[46],
        bsscfgidx: msg[47],
        data: data.to_vec(),
    })
}

/// An event frame as the firmware sends it, for tests and models.
pub fn build(
    code: u32,
    status: u32,
    reason: u32,
    flags: u16,
    addr: [u8; 6],
    data: &[u8],
) -> alloc::vec::Vec<u8> {
    let mut f = alloc::vec![0u8; HEADER_LEN];
    f[12..14].copy_from_slice(&ETH_P_LINK_CTL.to_be_bytes());
    f[14..16].copy_from_slice(&SUBTYPE_VENDOR_LONG.to_be_bytes());
    f[16..18].copy_from_slice(&((HEADER_LEN - 14 + data.len()) as u16).to_be_bytes());
    f[18] = 0;
    f[19..22].copy_from_slice(&BRCM_OUI);
    f[22..24].copy_from_slice(&BCM_SUBTYPE_EVENT.to_be_bytes());
    let m = 24;
    f[m..m + 2].copy_from_slice(&2u16.to_be_bytes());
    f[m + 2..m + 4].copy_from_slice(&flags.to_be_bytes());
    f[m + 4..m + 8].copy_from_slice(&code.to_be_bytes());
    f[m + 8..m + 12].copy_from_slice(&status.to_be_bytes());
    f[m + 12..m + 16].copy_from_slice(&reason.to_be_bytes());
    f[m + 20..m + 24].copy_from_slice(&(data.len() as u32).to_be_bytes());
    f[m + 24..m + 30].copy_from_slice(&addr);
    f[m + 30..m + 34].copy_from_slice(b"wlan");
    f.extend_from_slice(data);
    f
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_event_frame_is_brcmfmacs_layout() {
        let frame = build(16, 0, 0, FLAG_LINK, [1, 2, 3, 4, 5, 6], b"xy");
        assert_eq!(frame.len(), 74);
        assert_eq!(
            frame[12..32],
            [
                0x88, 0x6c, // ETH_P_LINK_CTL
                0x80, 0x01, 0, 60, 0, 0x00, 0x10, 0x18, 0, 1, // brcm_ethhdr
                0, 2, 0, 1, 0, 0, 0, 16, // version, flags, event_type
            ]
        );
        let event = parse(&frame).unwrap();
        assert_eq!(
            event,
            Event {
                code: 16,
                flags: FLAG_LINK,
                status: 0,
                reason: 0,
                auth_type: 0,
                addr: [1, 2, 3, 4, 5, 6],
                ifidx: 0,
                bsscfgidx: 0,
                data: b"xy".to_vec(),
            }
        );
    }

    #[test]
    fn other_frames_and_short_data_are_not_events() {
        let mut frame = build(0, 0, 0, 0, [0; 6], b"abc");
        assert!(parse(&frame[..73]).is_none());
        frame[12] = 0x08;
        assert!(parse(&frame).is_none());
        let mut frame = build(0, 0, 0, 0, [0; 6], b"");
        frame[19] = 0x01;
        assert!(parse(&frame).is_none());
    }
}
