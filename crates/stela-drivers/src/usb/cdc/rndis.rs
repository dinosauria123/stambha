// SPDX-License-Identifier: GPL-2.0-or-later AND GPL-2.0-only
// RNDIS host messages adapted from Linux drivers/net/usb/rndis_host.c,
// include/linux/usb/rndis_host.h (Copyright (C) 2005 by David Brownell) and
// include/linux/rndis.h.
//! Remote NDIS over USB, the link most Android phones offer for USB
//! tethering, as Linux `rndis_host` drives it.
//!
//! The function is a CDC-like pair: a control interface (02/02/ff, e0/01/03
//! or ef/04/01) with one interrupt IN endpoint, and a CDC data interface
//! with two bulk endpoints at alternate setting 0. Control messages go out
//! with SEND_ENCAPSULATED_COMMAND and their completions come back with
//! GET_ENCAPSULATED_RESPONSE on the control interface ([`command`]). Attach
//! sends INITIALIZE, queries the physical medium (a wireless RNDIS adapter
//! is not a phone link, and the query is optional) and the 802.3 permanent
//! address, then sets the packet filter. Every data transfer carries packet
//! messages: the 44-byte header ([`HEADER`]) then one Ethernet frame. A
//! received transfer may batch several ([`decode`]); each sent frame is one
//! message ([`encode`]).
//!
//! A device whose `max_transfer_size` is below a full frame gets a smaller
//! frame size, as Linux lowers its MTU ([`frame_limit`]): the TCP maximum
//! segment size of every SYN either way is lowered to fit
//! ([`clamp_mss`]), since the guest's and the mount's MTU stay 1500.
//! Linux's per-device quirks for the functions taken here are kept
//! ([`quirks`]): a status notification read before each command's response
//! (2Wire HomePortal 1000SW) and ZTE modems' bogus destination address.
use crate::{
    block::BlockError,
    net::{MAX_FRAME, Mac},
};
use alloc::vec::Vec;

/// The control interface's class, subclass and protocol triples Linux
/// `rndis_host` takes: RNDIS as the unofficial CDC ACM variant, RNDIS for
/// tethering (wireless controller class), and RNDIS over Ethernet.
pub const INTERFACES: [(u8, u8, u8); 3] =
    [(0x02, 0x02, 0xff), (0xe0, 0x01, 0x03), (0xef, 0x04, 0x01)];

pub fn matches(class: u8, subclass: u8, protocol: u8) -> bool {
    INTERFACES.contains(&(class, subclass, protocol))
}

/// Linux `rndis_host`'s per-device `driver_info` data for a function taken
/// here.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Quirks {
    /// `RNDIS_DRIVER_DATA_POLL_STATUS`: each command waits for the
    /// device's notification on its status endpoint before its response is
    /// polled for ([`Channel::notification`]).
    pub poll_status: bool,
    /// `RNDIS_DRIVER_DATA_DST_MAC_FIXUP`: received frames with a locally
    /// administered destination get the link's own address there
    /// ([`fix_destination`]).
    pub dst_mac_fixup: bool,
}

/// ZTE's USB vendor ID, whose WWAN modules Linux gives `zte_rndis_info`.
pub const ZTE: u16 = 0x19d2;

/// The quirks of `products[]` in Linux `rndis_host.c` for the device
/// `vendor`:`product` whose control interface is `kind`: the 2Wire
/// HomePortal 1000SW (1630:0042, 02/02/ff) polls its status, and ZTE's
/// modules (19d2, e0/01/03 or 02/02/ff) fix the destination address. The
/// rest of Linux's table (ActiveSync's ef/01/01, which is not taken here,
/// OnePlus's receive aggregation, Telit's power management) changes nothing
/// this driver does.
pub fn quirks(vendor: u16, product: u16, kind: (u8, u8, u8)) -> Quirks {
    Quirks {
        poll_status: (vendor, product, kind) == (0x1630, 0x0042, (0x02, 0x02, 0xff)),
        dst_mac_fixup: vendor == ZTE && matches!(kind, (0xe0, 0x01, 0x03) | (0x02, 0x02, 0xff)),
    }
}

/// The notification a [`Quirks::poll_status`] device sends before each
/// response, `struct usb_cdc_notification`, and how long it is waited for
/// (Linux `RNDIS_CONTROL_TIMEOUT_MS`).
pub const NOTIFICATION_BYTES: usize = 8;
pub const NOTIFICATION_US: u64 = 5_000_000;

pub const SEND_ENCAPSULATED_COMMAND: u8 = 0x00;
pub const GET_ENCAPSULATED_RESPONSE: u8 = 0x01;
/// Windows' response buffer size, which Linux copies.
pub const CONTROL_BUFFER_SIZE: u16 = 1025;
/// Response polls per command, each after the last waited [`POLL_US`].
const POLLS: usize = 10;
pub const POLL_US: u64 = 40_000;

pub const MSG_PACKET: u32 = 0x0000_0001;
pub const MSG_INIT: u32 = 0x0000_0002;
pub const MSG_HALT: u32 = 0x0000_0003;
pub const MSG_QUERY: u32 = 0x0000_0004;
pub const MSG_SET: u32 = 0x0000_0005;
pub const MSG_RESET: u32 = 0x0000_0006;
pub const MSG_INDICATE: u32 = 0x0000_0007;
pub const MSG_KEEPALIVE: u32 = 0x0000_0008;
pub const MSG_COMPLETION: u32 = 0x8000_0000;
pub const STATUS_SUCCESS: u32 = 0;

pub const OID_802_3_PERMANENT_ADDRESS: u32 = 0x0101_0101;
pub const OID_GEN_CURRENT_PACKET_FILTER: u32 = 0x0001_010e;
pub const OID_GEN_PHYSICAL_MEDIUM: u32 = 0x0001_0202;
const PHYSICAL_MEDIUM_WIRELESS_LAN: u32 = 1;
/// Directed, broadcast, all-multicast and promiscuous, Linux's
/// RNDIS_DEFAULT_FILTER.
pub const DEFAULT_FILTER: u32 = 0x01 | 0x08 | 0x04 | 0x20;

/// A packet message's header, `struct rndis_data_hdr`.
pub const HEADER: usize = 44;
/// The Ethernet header plus [`HEADER`], Linux's `hard_header_len`.
const HARD_HEADER: usize = 14 + HEADER;
/// Linux's `hard_mtu`: a 1500-byte MTU plus [`HARD_HEADER`].
const HARD_MTU: usize = 1500 + HARD_HEADER;

fn word(bytes: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_le_bytes(bytes.get(at..at + 4)?.try_into().ok()?))
}

fn message(words: &[u32]) -> Vec<u8> {
    words.iter().flat_map(|word| word.to_le_bytes()).collect()
}

/// The largest Ethernet frame a device taking `max_transfer` bytes in one
/// message carries: Linux sets `hard_mtu` to a `max_transfer_size` below its
/// own, so its MTU becomes the transfer less [`HARD_HEADER`]; a frame is
/// that plus its Ethernet header, at most [`MAX_FRAME`].
pub fn frame_limit(max_transfer: usize) -> usize {
    max_transfer.saturating_sub(HEADER).min(MAX_FRAME)
}

/// One's complement sum update of RFC 1624 eqn. 3, for one 16-bit word of
/// a checksummed header changed from `old` to `new`.
fn checksum_update(checksum: u16, old: u16, new: u16) -> u16 {
    let mut sum = u32::from(!checksum) + u32::from(!old) + u32::from(new);
    sum = (sum & 0xffff) + (sum >> 16);
    sum = (sum & 0xffff) + (sum >> 16);
    !(sum as u16)
}

/// Lower the maximum segment size option of a TCP SYN in the Ethernet
/// `frame` (IPv4 without fragment offset, or IPv6 with TCP as its first
/// next header) so a segment fits a `limit`-byte frame, fixing the TCP
/// checksum; whether it changed. Linux lowers the interface MTU instead,
/// from which its own TCP derives the segment size; neither the guest's
/// nor the mount's stack knows this link's, so both ends of a connection
/// are told in its handshake, as a router clamping the MSS does.
pub fn clamp_mss(frame: &mut [u8], limit: usize) -> bool {
    let Some(&[high, low]) = frame.get(12..14) else {
        return false;
    };
    let (tcp, headers) = match u16::from_be_bytes([high, low]) {
        0x0800 => {
            let Some(&[version, ..]) = frame.get(14..34) else {
                return false;
            };
            let length = usize::from(version & 0x0f) * 4;
            let fragment = u16::from_be_bytes([frame[20], frame[21]]) & 0x1fff;
            if version >> 4 != 4 || length < 20 || frame[23] != 6 || fragment != 0 {
                return false;
            }
            (14 + length, 40)
        }
        0x86dd => {
            if frame.len() < 54 || frame[14] >> 4 != 6 || frame[20] != 6 {
                return false;
            }
            (54, 60)
        }
        _ => return false,
    };
    let Some(header) = frame.get(tcp..tcp + 20) else {
        return false;
    };
    // SYN set, whether or not ACK is.
    if header[13] & 0x02 == 0 {
        return false;
    }
    let Some(most) = limit
        .checked_sub(14 + headers)
        .and_then(|most| u16::try_from(most).ok())
    else {
        return false;
    };
    let end = (tcp + usize::from(header[12] >> 4) * 4).min(frame.len());
    let mut at = tcp + 20;
    while at < end {
        match frame[at] {
            0 => return false,
            1 => at += 1,
            kind => {
                let Some(&length) = frame.get(at + 1) else {
                    return false;
                };
                let length = usize::from(length);
                if length < 2 || at + length > end {
                    return false;
                }
                if kind == 2 && length == 4 {
                    let mss = u16::from_be_bytes([frame[at + 2], frame[at + 3]]);
                    if mss <= most {
                        return false;
                    }
                    frame[at + 2..at + 4].copy_from_slice(&most.to_be_bytes());
                    let sum = u16::from_be_bytes([frame[tcp + 16], frame[tcp + 17]]);
                    let sum = checksum_update(sum, mss, most);
                    frame[tcp + 16..tcp + 18].copy_from_slice(&sum.to_be_bytes());
                    return true;
                }
                at += length;
            }
        }
    }
    false
}

/// Linux `usbnet_cdc_zte_rx_fixup`: some ZTE modems (MF823, MF831, MF910)
/// send frames to a static, bogus, locally administered destination, which
/// becomes the link's own address `mac`.
pub fn fix_destination(frame: &mut [u8], mac: Mac) {
    if frame.len() >= 14 && frame[0] & 0x02 != 0 {
        frame[..6].copy_from_slice(&mac.0);
    }
}

/// The receive transfer size Linux `generic_rndis_bind` computes, and tells
/// the device in INITIALIZE: [`HARD_MTU`] plus one more than the bulk OUT
/// packet size, rounded down to a whole packet.
pub fn receive_size(max_packet: u16) -> usize {
    let packet = usize::from(max_packet & 0x7ff).max(1).next_power_of_two();
    (HARD_MTU + packet + 1) & !(packet - 1)
}

/// REMOTE_NDIS_INITIALIZE_MSG, version 1.0.
pub fn initialize(request: u32, max_transfer: u32) -> Vec<u8> {
    message(&[MSG_INIT, 24, request, 1, 0, max_transfer])
}

/// REMOTE_NDIS_QUERY_MSG with `in_len` zero bytes of input, as Linux
/// `rndis_query` sends it.
pub fn query(request: u32, oid: u32, in_len: u32) -> Vec<u8> {
    let mut bytes = message(&[MSG_QUERY, 28 + in_len, request, oid, in_len, 20, 0]);
    bytes.resize(28 + in_len as usize, 0);
    bytes
}

/// REMOTE_NDIS_SET_MSG of one 32-bit value.
pub fn set(request: u32, oid: u32, value: u32) -> Vec<u8> {
    message(&[MSG_SET, 32, request, oid, 4, 20, 0, value])
}

/// REMOTE_NDIS_KEEPALIVE_CMPLT answering the device's keepalive `request`.
pub fn keepalive_complete(request: u32) -> Vec<u8> {
    message(&[MSG_KEEPALIVE | MSG_COMPLETION, 16, request, STATUS_SUCCESS])
}

/// What the encapsulated control channel of one RNDIS function does. At
/// boot each call ends in one poll; after boot each wait ends a step of a
/// service turn (`usb::xhci::Access`).
#[allow(async_fn_in_trait)]
pub trait Channel {
    /// SEND_ENCAPSULATED_COMMAND.
    async fn send(&mut self, message: &[u8]) -> Result<(), BlockError>;
    /// GET_ENCAPSULATED_RESPONSE of up to [`CONTROL_BUFFER_SIZE`] bytes.
    async fn response(&mut self) -> Result<Vec<u8>, BlockError>;
    /// Wait [`POLL_US`] before the next poll.
    async fn pause(&mut self) -> Result<(), BlockError>;
    /// Read the device's [`NOTIFICATION_BYTES`] notification from its
    /// status endpoint, waiting up to [`NOTIFICATION_US`], for a
    /// [`Quirks::poll_status`] device; a failure fails the command, as in
    /// Linux `rndis_command`.
    async fn notification(&mut self) -> Result<(), BlockError> {
        Ok(())
    }
}

/// One function's control conversation: Linux's transaction IDs, which start
/// at 1 and skip 0, and whether each command waits for the device's
/// notification ([`Quirks::poll_status`]).
pub struct Conversation {
    xid: u32,
    poll_status: bool,
}

impl Default for Conversation {
    fn default() -> Self {
        Self::new()
    }
}

impl Conversation {
    pub fn new() -> Self {
        Self {
            xid: 0,
            poll_status: false,
        }
    }

    /// A conversation with a device of `quirks`.
    pub fn with(quirks: Quirks) -> Self {
        Self {
            poll_status: quirks.poll_status,
            ..Self::new()
        }
    }

    fn next(&mut self) -> u32 {
        let mut xid = self.xid;
        self.xid = self.xid.wrapping_add(1);
        if xid == 0 {
            xid = self.xid;
            self.xid = self.xid.wrapping_add(1);
        }
        xid
    }

    /// Linux `rndis_command`: send `message` (its request ID filled in,
    /// except for HALT and RESET) and poll for its completion up to ten
    /// times, 40 ms apart; a [`Quirks::poll_status`] device's notification
    /// is read first. A keepalive from the device is answered and an
    /// indication skipped while waiting; a reply to another request, a
    /// failed poll (a stall: nothing ready yet) and anything else are
    /// polled past. The completion, at least 16 bytes, is returned when its
    /// status is success.
    pub async fn command<C: Channel>(
        &mut self,
        channel: &mut C,
        mut message: Vec<u8>,
    ) -> Result<Vec<u8>, BlockError> {
        let kind = word(&message, 0).ok_or(BlockError::Unsupported("RNDIS message too short"))?;
        let xid = word(&message, 8).unwrap_or(0);
        let xid = if kind != MSG_RESET && kind != MSG_HALT && message.len() >= 12 {
            let xid = self.next();
            message[8..12].copy_from_slice(&xid.to_le_bytes());
            xid
        } else {
            xid
        };
        channel.send(&message).await?;
        if self.poll_status {
            channel.notification().await?;
        }
        let completion = kind | MSG_COMPLETION;
        for _ in 0..POLLS {
            if let Ok(mut reply) = channel.response().await
                && reply.len() >= 8
            {
                // Linux reads a zeroed buffer past a short reply.
                if reply.len() < 16 {
                    reply.resize(16, 0);
                }
                let received = word(&reply, 0).unwrap_or(0);
                if received == completion {
                    if word(&reply, 8) == Some(xid) {
                        if completion == MSG_RESET | MSG_COMPLETION
                            || word(&reply, 12) == Some(STATUS_SUCCESS)
                        {
                            return Ok(reply);
                        }
                        return Err(BlockError::Unsupported("RNDIS request refused"));
                    }
                } else if received == MSG_KEEPALIVE {
                    let request = word(&reply, 8).unwrap_or(0);
                    // Linux only logs a keepalive answer that fails.
                    let _ = channel.send(&keepalive_complete(request)).await;
                }
            }
            channel.pause().await?;
        }
        Err(BlockError::Timeout)
    }

    /// QUERY `oid` and return its answer, which must be `expected` bytes
    /// when given (Linux `rndis_query`).
    pub async fn query<C: Channel>(
        &mut self,
        channel: &mut C,
        oid: u32,
        in_len: u32,
        expected: Option<usize>,
    ) -> Result<Vec<u8>, BlockError> {
        let reply = self.command(channel, query(0, oid, in_len)).await?;
        let malformed = BlockError::Unsupported("RNDIS query answer outside its message");
        let len = word(&reply, 16).ok_or(malformed.clone())? as usize;
        let offset = word(&reply, 20).ok_or(malformed.clone())? as usize;
        let start = offset.checked_add(8).ok_or(malformed.clone())?;
        let answer = start
            .checked_add(len)
            .and_then(|end| reply.get(start..end))
            .ok_or(malformed)?;
        if expected.is_some_and(|expected| expected != len) {
            return Err(BlockError::Unsupported(
                "RNDIS query answer of another length",
            ));
        }
        Ok(answer.to_vec())
    }
}

/// What INITIALIZE and the queries found.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Started {
    /// The largest message the device takes, `max_transfer_size`.
    pub max_transfer: usize,
    /// The 802.3 permanent address, the link's own.
    pub mac: Mac,
}

/// Linux `generic_rndis_bind` up to the packet filter: INITIALIZE with our
/// `receive` size, then the optional physical medium and the permanent
/// address.
pub async fn start<C: Channel>(
    conversation: &mut Conversation,
    channel: &mut C,
    receive: usize,
) -> Result<Started, BlockError> {
    let reply = conversation
        .command(channel, initialize(0, receive as u32))
        .await?;
    let max_transfer = word(&reply, 36)
        .ok_or(BlockError::Unsupported("RNDIS initialize answer too short"))?
        as usize;
    // Linux lowers its MTU for a device below the full frame
    // ([`frame_limit`]), and refuses one that takes no frame at all.
    if max_transfer <= HARD_HEADER {
        return Err(BlockError::Unsupported(
            "RNDIS device takes no Ethernet frame",
        ));
    }
    let medium = conversation
        .query(channel, OID_GEN_PHYSICAL_MEDIUM, 4, Some(4))
        .await
        .ok()
        .and_then(|answer| word(&answer, 0));
    if medium == Some(PHYSICAL_MEDIUM_WIRELESS_LAN) {
        return Err(BlockError::Unsupported(
            "RNDIS wireless LAN adapter, not a tethering link",
        ));
    }
    let answer = conversation
        .query(channel, OID_802_3_PERMANENT_ADDRESS, 48, Some(6))
        .await?;
    let mut mac = Mac([0; 6]);
    mac.0.copy_from_slice(&answer);
    Ok(Started { max_transfer, mac })
}

/// Set Linux's default packet filter, which starts data transfers.
pub async fn filter<C: Channel>(
    conversation: &mut Conversation,
    channel: &mut C,
) -> Result<(), BlockError> {
    conversation
        .command(
            channel,
            set(0, OID_GEN_CURRENT_PACKET_FILTER, DEFAULT_FILTER),
        )
        .await
        .map(|_| ())
}

/// Write `frame` as one packet message at the start of `out`, as Linux
/// `rndis_tx_fixup` does, and return its length; `None` when it does not fit.
pub fn encode(frame: &[u8], out: &mut [u8]) -> Option<usize> {
    let length = HEADER.checked_add(frame.len())?;
    let out = out.get_mut(..length)?;
    let header = message(&[
        MSG_PACKET,
        length as u32,
        (HEADER - 8) as u32,
        frame.len() as u32,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
    ]);
    out[..HEADER].copy_from_slice(&header);
    out[HEADER..].copy_from_slice(frame);
    Some(length)
}

/// The frames of one received transfer, as Linux `rndis_rx_fixup` splits
/// a batch, and whether a damaged message ended it early (the frames before
/// it are kept). A transfer shorter than an Ethernet header in a packet
/// message is damaged whole; an empty one carries nothing; bytes too few
/// for another header after the last message are its padding.
pub fn decode(transfer: &[u8]) -> (Vec<&[u8]>, bool) {
    let mut frames = Vec::new();
    if transfer.is_empty() {
        return (frames, false);
    }
    if transfer.len() < HARD_HEADER {
        return (frames, true);
    }
    let mut rest = transfer;
    while rest.len() >= HEADER {
        let field = |at| word(rest, at).unwrap_or(0) as usize;
        let (kind, length, offset, data) = (field(0), field(4), field(8), field(12));
        let end = offset.checked_add(data).and_then(|end| end.checked_add(8));
        let Some(end) =
            end.filter(|end| kind == MSG_PACKET as usize && length <= rest.len() && *end <= length)
        else {
            return (frames, true);
        };
        frames.push(&rest[end - data..end]);
        rest = &rest[length..];
    }
    (frames, false)
}

#[cfg(test)]
pub(crate) mod tests;
