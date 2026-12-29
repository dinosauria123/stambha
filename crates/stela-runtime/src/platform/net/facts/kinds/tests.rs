use super::super::tests::{ipv4, query, reply, tcp, udp};
use super::*;
use crate::platform::net::stack::dhcp::tests::frame as dhcp_frame;
use alloc::vec::Vec;

const MAC: [u8; 6] = [2, 0, 0, 0, 0, 1];
const PEER: [u8; 6] = [2, 0, 0, 0, 0, 2];
/// The address and server `dhcp_frame` gives, and a router beside them.
const GUEST: [u8; 4] = [10, 0, 2, 15];
const ROUTER: [u8; 4] = [10, 0, 2, 1];

fn arp_frame(
    destination: [u8; 6],
    kind: u8,
    sender: [u8; 6],
    sender_ip: [u8; 4],
    target_ip: [u8; 4],
) -> Vec<u8> {
    let mut frame = Vec::new();
    frame.extend_from_slice(&destination);
    frame.extend_from_slice(&sender);
    frame.extend_from_slice(&[8, 6, 0, 1, 8, 0, 6, 4, 0, kind]);
    frame.extend_from_slice(&sender);
    frame.extend_from_slice(&sender_ip);
    frame.extend_from_slice(&[0; 6]);
    frame.extend_from_slice(&target_ip);
    frame
}

fn icmpv6(message: &[u8]) -> Vec<u8> {
    let mut frame = Vec::from([0x33, 0x33, 0, 0, 0, 1, 2, 0, 0, 0, 0, 2, 0x86, 0xdd]);
    frame.extend_from_slice(&[0x60, 0, 0, 0, 0, message.len() as u8, 58, 255]);
    frame.extend_from_slice(&[0; 32]);
    frame.extend_from_slice(message);
    frame
}

fn advertisement(lifetime: u8, options: &[u8]) -> Vec<u8> {
    let mut message = Vec::from([134, 0, 0, 0, 64, 0, 0, lifetime]);
    message.extend_from_slice(&[0; 8]);
    message.extend_from_slice(options);
    icmpv6(&message)
}

/// A full DHCP exchange whose ACK holds `options`.
fn exchange(kinds: &mut Kinds, options: &[u8]) {
    kinds.outbound(&dhcp_frame(68, 67, dhcp::DISCOVER, 7, MAC, true, &[]));
    kinds.inbound(&dhcp_frame(67, 68, dhcp::OFFER, 7, MAC, false, &[]), MAC);
    kinds.outbound(&dhcp_frame(68, 67, dhcp::REQUEST, 7, MAC, true, &[]));
    kinds.inbound(&dhcp_frame(67, 68, dhcp::ACK, 7, MAC, false, options), MAC);
}

/// A network that gives an address and no name server, and one that gives
/// everything, are told apart by the lease's words and by what the guest
/// then asks, with no address in the line.
#[test]
fn a_lease_without_a_router_or_name_server_is_told_from_a_whole_one() {
    let mut kinds = Kinds::default();
    assert_eq!(kinds.line(), None);
    exchange(&mut kinds, &[51, 4, 0, 0, 2, 88, 1, 4, 255, 255, 255, 0]);
    let line = kinds.line().unwrap();
    assert!(
        line.contains(
            "dhcp discover=1 request=1 decline=0 offer=1 ack=1 nak=0; lease seconds=600 \
             mask=yes router=none dns_servers=0 ipv6_only=no;"
        ),
        "{line}"
    );
    assert!(line.contains("dns asked=0 answered=0"), "{line}");

    let mut kinds = Kinds::default();
    exchange(
        &mut kinds,
        &[
            1, 4, 255, 255, 255, 0, 3, 4, 10, 0, 2, 1, 6, 8, 10, 0, 2, 1, 1, 1, 1, 1, 108, 4, 0, 0,
            0, 9,
        ],
    );
    let everyone = [0xff; 6];
    kinds.outbound(&arp_frame(everyone, 1, MAC, [0; 4], GUEST));
    kinds.outbound(&arp_frame(everyone, 1, MAC, GUEST, GUEST));
    kinds.outbound(&arp_frame(everyone, 1, MAC, GUEST, ROUTER));
    kinds.inbound(&arp_frame(MAC, 2, PEER, ROUTER, GUEST), MAC);
    let question = udp(5000, 53, &query("example.org"));
    kinds.outbound(&ipv4(17, GUEST, ROUTER, &question));
    let answer = udp(53, 5000, &reply("example.org", 0, &[ROUTER]));
    let mut answer = ipv4(17, ROUTER, GUEST, &answer);
    answer[..6].copy_from_slice(&MAC);
    kinds.inbound(&answer, MAC);
    kinds.outbound(&ipv4(6, GUEST, ROUTER, &tcp(5000, 80, 0x02, &[])));
    let mut accepted = ipv4(6, ROUTER, GUEST, &tcp(80, 5000, 0x12, &[]));
    accepted[..6].copy_from_slice(&MAC);
    kinds.inbound(&accepted, MAC);
    assert_eq!(
        kinds.line().unwrap(),
        "sent broadcast=5 multicast=0 unicast=2, received broadcast=0 multicast=0 unicast=5 \
         for_other_stations=0 vlan_tagged=0; dhcp discover=1 request=1 decline=0 offer=1 ack=1 \
         nak=0; lease seconds=none mask=yes router=in_network dns_servers=2 ipv6_only=yes; arp \
         probe=1 address_taken=0 announce=1 asked=1 answered=1 router_asked=1 \
         router_answered=1; ipv6 router_asked=0 router_adverts=0 with_dns=0; dns asked=1 \
         answered=1 mdns=0; tcp opened=1 accepted=1"
    );
    assert_eq!(kinds.line(), None);
}

/// A router the address cannot reach directly is said to be outside.
#[test]
fn a_router_outside_the_leases_network_is_named_so() {
    let mut kinds = Kinds::default();
    let options = [1, 4, 255, 255, 255, 0, 3, 4, 10, 0, 9, 1];
    exchange(&mut kinds, &options);
    assert!(kinds.line().unwrap().contains("router=outside_network"));
}

/// Another station that has the address the guest probed is counted, and
/// neither the guest's own frames nor another address's owner is.
#[test]
fn an_address_another_station_has_is_counted_as_taken() {
    let mut kinds = Kinds::default();
    kinds.inbound(&arp_frame(MAC, 2, PEER, GUEST, [0; 4]), MAC);
    kinds.outbound(&arp_frame([0xff; 6], 1, MAC, [0; 4], GUEST));
    kinds.inbound(&arp_frame([0xff; 6], 1, MAC, GUEST, GUEST), MAC);
    kinds.inbound(&arp_frame(MAC, 2, PEER, ROUTER, GUEST), MAC);
    assert!(kinds.line().unwrap().contains("address_taken=0"));
    kinds.inbound(&arp_frame(MAC, 2, PEER, GUEST, [0; 4]), MAC);
    kinds.outbound(&dhcp_frame(68, 67, dhcp::DECLINE, 7, MAC, true, &[]));
    let line = kinds.line().unwrap();
    assert!(line.contains("address_taken=1"), "{line}");
    assert!(line.contains("decline=1"), "{line}");
}

/// The network's own chatter is counted but gives no line by itself, and
/// another client's DHCP reply is not the guest's.
#[test]
fn other_stations_traffic_gives_no_line_until_the_guest_takes_part() {
    let mut kinds = Kinds::default();
    kinds.inbound(&arp_frame([0xff; 6], 1, PEER, ROUTER, GUEST), MAC);
    kinds.inbound(&advertisement(0, &[]), MAC);
    kinds.inbound(&advertisement(30, &[]), MAC);
    kinds.inbound(
        &advertisement(30, &[1, 1, 0, 0, 0, 0, 0, 0, 25, 1, 0, 0, 0, 0, 0, 0]),
        MAC,
    );
    kinds.inbound(&arp_frame(PEER, 2, ROUTER_MAC, ROUTER, GUEST), MAC);
    kinds.inbound(&dhcp_frame(67, 68, dhcp::ACK, 7, PEER, true, &[]), MAC);
    assert_eq!(kinds.line(), None);
    kinds.outbound(&icmpv6(&[133, 0, 0, 0, 0, 0, 0, 0]));
    let line = kinds.line().unwrap();
    assert!(
        line.starts_with(
            "sent broadcast=0 multicast=1 unicast=0, received broadcast=2 multicast=3 unicast=0 \
             for_other_stations=1 "
        ),
        "{line}"
    );
    assert!(line.contains("ack=0 nak=0; lease none seen;"), "{line}");
    assert!(
        line.contains("ipv6 router_asked=1 router_adverts=2 with_dns=1;"),
        "{line}"
    );
}

const ROUTER_MAC: [u8; 6] = [2, 0, 0, 0, 0, 3];

/// Truncated and damaged frames are passed over, never read past.
#[test]
fn damaged_frames_are_counted_without_reading_past_them() {
    let frames = [
        dhcp_frame(67, 68, dhcp::ACK, 7, MAC, false, &[3, 4, 10, 0, 2, 1]),
        arp_frame(MAC, 2, PEER, ROUTER, GUEST),
        advertisement(30, &[25, 1, 0, 0, 0, 0, 0, 0]),
        ipv4(6, GUEST, ROUTER, &tcp(5000, 80, 0x02, &[])),
    ];
    let mut kinds = Kinds::default();
    for frame in &frames {
        for end in 0..frame.len() {
            kinds.inbound(&frame[..end], MAC);
            kinds.outbound(&frame[..end]);
            let mut damaged = frame.clone();
            damaged[end] ^= 0xff;
            kinds.inbound(&damaged, MAC);
            kinds.outbound(&damaged);
        }
    }
}
