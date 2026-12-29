use super::*;
use alloc::{collections::VecDeque, vec};
use stela_driver_base::stepped::block_on;

#[test]
fn control_interfaces_are_the_three_linux_rndis_host_takes() {
    assert!(matches(0x02, 0x02, 0xff));
    assert!(matches(0xe0, 0x01, 0x03));
    assert!(matches(0xef, 0x04, 0x01));
    // Bluetooth (e0/01/01), CDC ACM (02/02/01) and ECM are not RNDIS.
    assert!(!matches(0xe0, 0x01, 0x01));
    assert!(!matches(0x02, 0x02, 0x01));
    assert!(!matches(0x02, 0x06, 0x00));
}

#[test]
fn receive_size_is_linux_rx_urb_size() {
    // (1558 + maxpacket + 1) rounded down to a whole packet.
    assert_eq!(receive_size(512), 2048);
    assert_eq!(receive_size(1024), 2048);
    assert_eq!(receive_size(64), 1600);
}

#[test]
fn control_messages_are_byte_exact() {
    assert_eq!(
        initialize(1, 2048),
        [
            2, 0, 0, 0, 24, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 8, 0, 0
        ]
    );
    let mut expected = vec![
        4, 0, 0, 0, 76, 0, 0, 0, 3, 0, 0, 0, 1, 1, 1, 1, 48, 0, 0, 0, 20, 0, 0, 0, 0, 0, 0, 0,
    ];
    expected.resize(76, 0);
    assert_eq!(query(3, OID_802_3_PERMANENT_ADDRESS, 48), expected);
    assert_eq!(
        set(4, OID_GEN_CURRENT_PACKET_FILTER, DEFAULT_FILTER),
        [
            5, 0, 0, 0, 32, 0, 0, 0, 4, 0, 0, 0, 0x0e, 1, 1, 0, 4, 0, 0, 0, 20, 0, 0, 0, 0, 0, 0,
            0, 0x2d, 0, 0, 0
        ]
    );
    assert_eq!(
        keepalive_complete(0x77),
        [8, 0, 0, 0x80, 16, 0, 0, 0, 0x77, 0, 0, 0, 0, 0, 0, 0]
    );
}

#[test]
fn packet_messages_are_byte_exact() {
    let frame: Vec<u8> = (0..20).collect();
    let mut out = [0xa5u8; 128];
    assert_eq!(encode(&frame, &mut out), Some(64));
    let mut expected = vec![1, 0, 0, 0, 64, 0, 0, 0, 36, 0, 0, 0, 20, 0, 0, 0];
    expected.resize(HEADER, 0);
    expected.extend_from_slice(&frame);
    assert_eq!(&out[..64], expected.as_slice());
    assert_eq!(out[64], 0xa5);
    assert_eq!(encode(&frame, &mut out[..63]), None);
}

fn packet(frame: &[u8]) -> Vec<u8> {
    let mut bytes = vec![0; HEADER + frame.len()];
    encode(frame, &mut bytes).unwrap();
    bytes
}

#[test]
fn received_batches_split_into_their_frames() {
    let first: Vec<u8> = (0..60).collect();
    let second: Vec<u8> = (100..164).collect();
    let mut batch = packet(&first);
    batch.extend(packet(&second));
    let (frames, damaged) = decode(&batch);
    assert_eq!(frames, [first.as_slice(), second.as_slice()]);
    assert!(!damaged);
    // A trailing pad byte after the last message is no message.
    batch.push(0);
    assert_eq!(
        decode(&batch),
        (vec![first.as_slice(), second.as_slice()], false)
    );
    // Out-of-band space between header and data is skipped by data_offset.
    let mut spaced = vec![0u8; HEADER + 8 + first.len()];
    spaced[..16].copy_from_slice(&[1, 0, 0, 0, 112, 0, 0, 0, 44, 0, 0, 0, 60, 0, 0, 0]);
    spaced[HEADER + 8..].copy_from_slice(&first);
    assert_eq!(decode(&spaced), (vec![first.as_slice()], false));
    assert_eq!(decode(&[]), (vec![], false));
}

#[test]
fn damaged_messages_end_the_transfer_but_keep_earlier_frames() {
    let frame: Vec<u8> = (0..60).collect();
    // Too short for an Ethernet frame in a packet message.
    assert_eq!(decode(&[1; 57]), (vec![], true));
    // Not a packet message.
    let mut other = packet(&frame);
    other[0] = 7;
    assert_eq!(decode(&other), (vec![], true));
    // A message longer than the transfer.
    let mut long = packet(&frame);
    long[4] += 1;
    assert_eq!(decode(&long), (vec![], true));
    // Data past the message's end, and an offset that overflows.
    let mut past = packet(&frame);
    past[12] += 1;
    assert_eq!(decode(&past), (vec![], true));
    let mut overflow = packet(&frame);
    overflow[8..12].copy_from_slice(&u32::MAX.to_le_bytes());
    assert_eq!(decode(&overflow), (vec![], true));
    let mut batch = packet(&frame);
    batch.extend(other);
    assert_eq!(decode(&batch), (vec![frame.as_slice()], true));
}

/// A scripted device: each answer is one GET_ENCAPSULATED_RESPONSE, an
/// error a stalled poll.
#[derive(Default)]
struct Script {
    sent: Vec<Vec<u8>>,
    answers: VecDeque<Result<Vec<u8>, BlockError>>,
    pauses: usize,
    /// Each send, response and notification, in order.
    steps: Vec<&'static str>,
    /// What each notification read gives; none waiting is a timeout.
    notifications: VecDeque<Result<(), BlockError>>,
}

impl Channel for Script {
    async fn send(&mut self, message: &[u8]) -> Result<(), BlockError> {
        self.steps.push("send");
        self.sent.push(message.to_vec());
        Ok(())
    }
    async fn response(&mut self) -> Result<Vec<u8>, BlockError> {
        self.steps.push("response");
        self.answers.pop_front().unwrap_or(Err(BlockError::Timeout))
    }
    async fn pause(&mut self) -> Result<(), BlockError> {
        self.pauses += 1;
        Ok(())
    }
    async fn notification(&mut self) -> Result<(), BlockError> {
        self.steps.push("notification");
        self.notifications
            .pop_front()
            .unwrap_or(Err(BlockError::Timeout))
    }
}

/// Linux's table: the 2Wire HomePortal 1000SW polls its status, ZTE's
/// modules on either control interface fix the destination, and every
/// other phone has neither.
#[test]
fn quirks_are_linux_rndis_host_s_per_device_data() {
    let acm = (0x02, 0x02, 0xff);
    let tethering = (0xe0, 0x01, 0x03);
    assert_eq!(
        quirks(0x1630, 0x0042, acm),
        Quirks {
            poll_status: true,
            dst_mac_fixup: false
        }
    );
    assert_eq!(quirks(0x1630, 0x0042, tethering), Quirks::default());
    assert_eq!(quirks(0x1630, 0x0043, acm), Quirks::default());
    for kind in [acm, tethering] {
        assert_eq!(
            quirks(ZTE, 0x1225, kind),
            Quirks {
                poll_status: false,
                dst_mac_fixup: true
            }
        );
    }
    assert_eq!(quirks(ZTE, 0x1225, (0xef, 0x04, 0x01)), Quirks::default());
    assert_eq!(quirks(0x04e8, 0x6863, tethering), Quirks::default());
}

/// A polling device's notification is read after each command is sent and
/// before its response is asked for, as in Linux `rndis_command`; one that
/// never comes fails the command, and no other device reads one.
#[test]
fn a_polling_device_s_notification_comes_between_command_and_response() {
    let polling = Quirks {
        poll_status: true,
        dst_mac_fixup: false,
    };
    let mut script = Script::default();
    script.notifications.push_back(Ok(()));
    script.answers.push_back(Ok(init_complete(1, 1580)));
    let reply =
        block_on(Conversation::with(polling).command(&mut script, initialize(0, 2048))).unwrap();
    assert_eq!(reply, init_complete(1, 1580));
    assert_eq!(script.steps, ["send", "notification", "response"]);
    let mut silent = Script::default();
    silent.answers.push_back(Ok(init_complete(1, 1580)));
    assert_eq!(
        block_on(Conversation::with(polling).command(&mut silent, initialize(0, 2048))),
        Err(BlockError::Timeout)
    );
    assert_eq!(silent.steps, ["send", "notification"]);
    let mut plain = Script::default();
    plain.answers.push_back(Ok(init_complete(1, 1580)));
    block_on(Conversation::with(Quirks::default()).command(&mut plain, initialize(0, 2048)))
        .unwrap();
    assert_eq!(plain.steps, ["send", "response"]);
}

/// Linux's `hard_mtu`: a device below a full frame carries frames of its
/// transfer less the packet header; a full one carries every frame.
#[test]
fn the_frame_limit_follows_a_small_max_transfer_size() {
    assert_eq!(frame_limit(1580), MAX_FRAME);
    assert_eq!(frame_limit(1558), MAX_FRAME);
    assert_eq!(frame_limit(1557), 1513);
    assert_eq!(frame_limit(600), 556);
    // A device that small binds; one taking no frame does not.
    let mut script = Script::default();
    script.answers.extend([
        Ok(init_complete(1, 600)),
        Ok(query_complete(2, &0u32.to_le_bytes())),
        Ok(query_complete(3, &[2, 0, 0, 0, 0, 1])),
    ]);
    let started = block_on(start(&mut Conversation::new(), &mut script, 2048)).unwrap();
    assert_eq!(started.max_transfer, 600);
}

/// The one's complement sum of `bytes`, as an Internet checksum adds them.
fn sum(bytes: &[u8], mut total: u32) -> u32 {
    for pair in bytes.chunks(2) {
        total += u32::from(u16::from_be_bytes([pair[0], *pair.get(1).unwrap_or(&0)]));
    }
    total
}

fn fold(mut total: u32) -> u16 {
    while total > 0xffff {
        total = (total & 0xffff) + (total >> 16);
    }
    !(total as u16)
}

/// A TCP segment's checksum over its pseudo-header and itself.
pub(crate) fn tcp_checksum(frame: &[u8]) -> u16 {
    let (pseudo, tcp) = match frame[12..14] {
        [0x08, 0x00] => {
            let tcp = 14 + usize::from(frame[14] & 0x0f) * 4;
            let length = (frame.len() - tcp) as u32;
            (sum(&frame[26..34], 6 + length), tcp)
        }
        _ => {
            let length = (frame.len() - 54) as u32;
            (sum(&frame[22..54], 6 + length), 54)
        }
    };
    fold(sum(&frame[tcp..], pseudo))
}

/// An Ethernet frame holding a TCP segment with `flags`, its options
/// `options` and no payload, over IPv4 or IPv6, its checksum right.
pub(crate) fn segment(ipv6: bool, flags: u8, options: &[u8]) -> Vec<u8> {
    let mut frame = vec![0x02, 0, 0, 0, 0, 1, 0x02, 0, 0, 0, 0, 2];
    let tcp_length = 20 + options.len();
    if ipv6 {
        frame.extend_from_slice(&[0x86, 0xdd, 0x60, 0, 0, 0]);
        frame.extend_from_slice(&(tcp_length as u16).to_be_bytes());
        frame.extend_from_slice(&[6, 64]);
        frame.extend((0..32).map(|byte| byte as u8));
    } else {
        frame.extend_from_slice(&[0x08, 0x00, 0x45, 0]);
        frame.extend_from_slice(&((20 + tcp_length) as u16).to_be_bytes());
        frame.extend_from_slice(&[0, 0, 0x40, 0, 64, 6, 0, 0, 192, 168, 42, 129, 1, 1, 1, 1]);
    }
    frame.extend_from_slice(&[0x9c, 0x40, 0, 80, 0, 0, 0, 1, 0, 0, 0, 0]);
    frame.push((tcp_length as u8 / 4) << 4);
    frame.extend_from_slice(&[flags, 0xff, 0xff, 0, 0, 0, 0]);
    frame.extend_from_slice(options);
    let tcp = frame.len() - tcp_length;
    let checksum = tcp_checksum(&frame);
    frame[tcp + 16..tcp + 18].copy_from_slice(&checksum.to_be_bytes());
    assert_eq!(tcp_checksum(&frame), 0);
    frame
}

/// A SYN's segment size above what the phone's frame carries is lowered
/// over IPv4 and IPv6 with its checksum still right, past other options;
/// one already small enough, a segment without SYN and a frame that is not
/// TCP are left alone.
#[test]
fn a_syn_s_segment_size_is_lowered_to_the_phone_s_frame() {
    // NOP, NOP, SACK permitted, then MSS 1460.
    let options = [1, 1, 4, 2, 2, 4, 0x05, 0xb4];
    for (ipv6, flags, expected) in [
        (false, 0x02, 556 - 54),
        (false, 0x12, 556 - 54),
        (true, 0x02, 556 - 74),
    ] {
        let mut frame = segment(ipv6, flags, &options);
        assert!(clamp_mss(&mut frame, 556));
        let tcp = frame.len() - 28;
        assert_eq!(
            u16::from_be_bytes([frame[tcp + 26], frame[tcp + 27]]),
            expected
        );
        assert_eq!(tcp_checksum(&frame), 0, "the checksum stays right");
    }
    for (frame, limit) in [
        (segment(false, 0x02, &options), MAX_FRAME),
        (segment(false, 0x10, &options), 556),
        (segment(false, 0x02, &[2, 4, 0x01, 0x00]), 556),
        (segment(false, 0x02, &[]), 556),
    ] {
        let mut copy = frame.clone();
        assert!(!clamp_mss(&mut copy, limit));
        assert_eq!(copy, frame);
    }
    let mut arp = segment(false, 0x02, &options);
    arp[12..14].copy_from_slice(&[0x08, 0x06]);
    assert!(!clamp_mss(&mut arp.clone(), 556));
    // A malformed option length ends the walk without a change.
    let mut broken = segment(false, 0x02, &[1, 9, 0, 0, 2, 4, 5, 0xb4]);
    let before = broken.clone();
    assert!(!clamp_mss(&mut broken, 556));
    assert_eq!(broken, before);
    // A truncated frame is not read past its end.
    let mut short = segment(false, 0x02, &options);
    short.truncate(40);
    assert!(!clamp_mss(&mut short, 556));
}

/// Linux `usbnet_cdc_zte_rx_fixup`: a locally administered destination
/// becomes the link's address; any other, and a runt, stays.
#[test]
fn a_zte_modem_s_bogus_destination_becomes_the_link_s_address() {
    let mac = Mac([0x2a, 1, 2, 3, 4, 5]);
    let mut bogus = vec![0x36, 0x4b, 0x50, 0xb7, 0xef, 0xda, 0, 0, 0, 0, 0, 1, 8, 0];
    fix_destination(&mut bogus, mac);
    assert_eq!(bogus[..6], mac.0);
    let mut global = vec![0x00, 0x1e, 0x10, 1, 2, 3, 0, 0, 0, 0, 0, 1, 8, 0];
    let before = global.clone();
    fix_destination(&mut global, mac);
    assert_eq!(global, before);
    let mut runt = vec![0x02; 13];
    fix_destination(&mut runt, mac);
    assert_eq!(runt, vec![0x02; 13]);
}

fn completion(kind: u32, xid: u32, status: u32, rest: &[u32]) -> Vec<u8> {
    let mut words = vec![kind | MSG_COMPLETION, 0, xid, status];
    words.extend_from_slice(rest);
    words[1] = 4 * words.len() as u32;
    message(&words)
}

fn init_complete(xid: u32, max_transfer: u32) -> Vec<u8> {
    // version 1.0, flags, 802.3 medium, one packet per message, its
    // transfer size, alignment, no address family list.
    completion(MSG_INIT, xid, 0, &[1, 0, 1, 0, 1, max_transfer, 0, 0, 0])
}

fn query_complete(xid: u32, answer: &[u8]) -> Vec<u8> {
    let mut bytes = completion(MSG_QUERY, xid, 0, &[answer.len() as u32, 16]);
    bytes.extend_from_slice(answer);
    let length = bytes.len() as u32;
    bytes[4..8].copy_from_slice(&length.to_le_bytes());
    bytes
}

#[test]
fn start_initializes_queries_and_filters_as_generic_rndis_bind() {
    let mut script = Script::default();
    script.answers.extend([
        Ok(init_complete(1, 1580)),
        Ok(query_complete(2, &0u32.to_le_bytes())),
        Ok(query_complete(3, &[0x2a, 0x11, 0x22, 0x33, 0x44, 0x55])),
        Ok(completion(MSG_SET, 4, 0, &[])),
    ]);
    let mut conversation = Conversation::new();
    let started = block_on(start(&mut conversation, &mut script, 2048)).unwrap();
    assert_eq!(
        started,
        Started {
            max_transfer: 1580,
            mac: Mac([0x2a, 0x11, 0x22, 0x33, 0x44, 0x55]),
        }
    );
    block_on(filter(&mut conversation, &mut script)).unwrap();
    assert_eq!(
        script.sent,
        [
            initialize(1, 2048),
            query(2, OID_GEN_PHYSICAL_MEDIUM, 4),
            query(3, OID_802_3_PERMANENT_ADDRESS, 48),
            set(4, OID_GEN_CURRENT_PACKET_FILTER, DEFAULT_FILTER),
        ]
    );
    assert_eq!(script.pauses, 0);
}

#[test]
fn polls_answer_keepalives_and_skip_indications_and_stale_replies() {
    let mut script = Script::default();
    script.answers.extend([
        Err(BlockError::Device { status: 6 }),
        Ok(message(&[MSG_KEEPALIVE, 12, 0x99])),
        Ok(message(&[MSG_INDICATE, 20, 0x4001_000b, 0, 0])),
        // A completion of an earlier request.
        Ok(init_complete(7, 1580)),
        Ok(init_complete(1, 1580)),
    ]);
    let reply = block_on(Conversation::new().command(&mut script, initialize(0, 2048))).unwrap();
    assert_eq!(reply, init_complete(1, 1580));
    assert_eq!(script.sent, [initialize(1, 2048), keepalive_complete(0x99)]);
    assert_eq!(script.pauses, 4);
}

#[test]
fn refused_silent_and_malformed_answers_fail() {
    let mut script = Script::default();
    script
        .answers
        .push_back(Ok(completion(MSG_INIT, 1, 0xc000_0001, &[])));
    assert_eq!(
        block_on(Conversation::new().command(&mut script, initialize(0, 2048))),
        Err(BlockError::Unsupported("RNDIS request refused"))
    );
    let mut script = Script::default();
    assert_eq!(
        block_on(Conversation::new().command(&mut script, initialize(0, 2048))),
        Err(BlockError::Timeout)
    );
    assert_eq!(script.pauses, 10);
    // An address answer of the wrong length or outside its message.
    for answer in [query_complete(1, &[1, 2, 3, 4, 5]), {
        let mut bytes = query_complete(1, &[1, 2, 3, 4, 5, 6]);
        bytes[20] = 200;
        bytes
    }] {
        let mut script = Script::default();
        script.answers.push_back(Ok(answer));
        assert!(
            block_on(Conversation::new().query(
                &mut script,
                OID_802_3_PERMANENT_ADDRESS,
                48,
                Some(6)
            ))
            .is_err()
        );
    }
}

#[test]
fn medium_query_is_optional_but_a_wireless_adapter_is_refused() {
    // The medium query stalls every poll: the address still follows.
    let mut script = Script::default();
    script.answers.push_back(Ok(init_complete(1, 1580)));
    script
        .answers
        .extend((0..10).map(|_| Err(BlockError::Device { status: 6 })));
    script
        .answers
        .push_back(Ok(query_complete(3, &[2, 0, 0, 0, 0, 1])));
    let started = block_on(start(&mut Conversation::new(), &mut script, 2048)).unwrap();
    assert_eq!(started.mac, Mac([2, 0, 0, 0, 0, 1]));
    let mut script = Script::default();
    script.answers.extend([
        Ok(init_complete(1, 1580)),
        Ok(query_complete(2, &1u32.to_le_bytes())),
    ]);
    assert_eq!(
        block_on(start(&mut Conversation::new(), &mut script, 2048)),
        Err(BlockError::Unsupported(
            "RNDIS wireless LAN adapter, not a tethering link"
        ))
    );
    let mut script = Script::default();
    script.answers.push_back(Ok(init_complete(1, 58)));
    assert_eq!(
        block_on(start(&mut Conversation::new(), &mut script, 2048)),
        Err(BlockError::Unsupported(
            "RNDIS device takes no Ethernet frame"
        ))
    );
}
