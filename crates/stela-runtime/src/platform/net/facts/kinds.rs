//! What a bridged guest sent and was sent, counted by kind: broadcast,
//! multicast and unicast frames, its address search (DHCP, ARP, IPv6 router
//! advertisements) and the names and connections it then asked for. An I219
//! whose guest sent 48 frames in 21 minutes and asked for no name logged only
//! totals, so whether the guest had an address, a router and a name server
//! could not be told from its log.
//!
//! Headers and DHCP options are read, never changed. The address the guest
//! probes for and its router's are kept to tell their ARP answers apart; the
//! line holds counts and yes or no, no address.

use super::super::stack::dhcp;
use super::{packet, ports, segment};
use alloc::{format, string::String};

const ARP: [u8; 2] = [0x08, 0x06];
const VLAN: [u8; 2] = [0x81, 0x00];
/// Neighbour discovery's types (RFC 4861 section 4) and the RDNSS option
/// (RFC 8106 section 5.1).
const ROUTER_SOLICITATION: u8 = 133;
const ROUTER_ADVERTISEMENT: u8 = 134;
const RDNSS: u8 = 25;

/// Frames by destination.
#[derive(Default)]
struct Destinations {
    broadcast: u64,
    multicast: u64,
    unicast: u64,
}

impl Destinations {
    fn count(&mut self, destination: [u8; 6]) {
        *match destination {
            [0xff, 0xff, 0xff, 0xff, 0xff, 0xff] => &mut self.broadcast,
            [first, ..] if first & 1 != 0 => &mut self.multicast,
            _ => &mut self.unicast,
        } += 1;
    }
}

/// Where the last ACK's router is, seen from the address it gives.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Router {
    None,
    Inside,
    Outside,
}

/// What the last ACK to the guest gave it.
struct Lease {
    seconds: Option<u32>,
    mask: bool,
    router: Router,
    dns_servers: usize,
    /// Option 108 (RFC 8925): the guest gives IPv4 up for IPv6 alone.
    ipv6_only: bool,
}

/// The counts, since the guest network opened.
#[derive(Default)]
pub struct Kinds {
    sent: Destinations,
    received: Destinations,
    /// Unicast frames received for another station.
    others: u64,
    tagged: u64,
    discovers: u64,
    requests: u64,
    declines: u64,
    offers: u64,
    acks: u64,
    naks: u64,
    lease: Option<Lease>,
    /// ARP: probes for an address, its announcements, other questions, and
    /// answers to the guest.
    probes: u64,
    announcements: u64,
    asked: u64,
    answered: u64,
    /// Another station said it has the address the guest probed.
    taken: u64,
    probed: Option<[u8; 4]>,
    router: Option<[u8; 4]>,
    router_asked: u64,
    router_answered: u64,
    solicitations: u64,
    /// Advertisements by a router, and those of them naming name servers.
    advertisements: u64,
    advertised_dns: u64,
    dns_asked: u64,
    dns_answered: u64,
    mdns: u64,
    tcp_opened: u64,
    tcp_accepted: u64,
    /// Whether the guest sent a frame, or was sent one of its own, since the
    /// last [`Kinds::line`].
    changed: bool,
}

/// An ARP packet for IPv4 over Ethernet (RFC 826).
struct Arp {
    question: bool,
    sender: [u8; 6],
    sender_ip: [u8; 4],
    target_ip: [u8; 4],
}

fn arp(frame: &[u8]) -> Option<Arp> {
    if frame.get(12..14)? != ARP || frame.get(14..20)? != [0, 1, 8, 0, 6, 4] {
        return None;
    }
    Some(Arp {
        question: match frame.get(20..22)? {
            [0, 1] => true,
            [0, 2] => false,
            _ => return None,
        },
        sender: frame.get(22..28)?.try_into().ok()?,
        sender_ip: frame.get(28..32)?.try_into().ok()?,
        target_ip: frame.get(38..42)?.try_into().ok()?,
    })
}

/// Whether a router advertisement (its ICMPv6 message) names name servers.
fn names_servers(message: &[u8]) -> bool {
    let mut options = message.get(16..).unwrap_or_default();
    while let [kind, units, ..] = options {
        let length = usize::from(*units) * 8;
        if length == 0 || length > options.len() {
            return false;
        }
        if *kind == RDNSS {
            return true;
        }
        options = &options[length..];
    }
    false
}

impl Kinds {
    /// A frame the guest sent toward the network.
    pub fn outbound(&mut self, frame: &[u8]) {
        let Some(&destination) = frame.first_chunk() else {
            return;
        };
        self.sent.count(destination);
        self.changed = true;
        if let Some(arp) = arp(frame) {
            if !arp.question {
                return;
            }
            if arp.sender_ip == [0; 4] {
                self.probes += 1;
                self.probed = Some(arp.target_ip);
            } else if arp.sender_ip == arp.target_ip {
                self.announcements += 1;
            } else {
                self.asked += 1;
                self.router_asked += u64::from(self.router == Some(arp.target_ip));
            }
            return;
        }
        match dhcp::client_message(frame) {
            Some(dhcp::DISCOVER) => self.discovers += 1,
            Some(dhcp::REQUEST) => self.requests += 1,
            Some(dhcp::DECLINE) => self.declines += 1,
            _ => {}
        }
        let Some(packet) = packet(frame) else {
            return;
        };
        match packet.protocol {
            17 => match ports(packet.payload, 8) {
                Some((_, 53, _)) => self.dns_asked += 1,
                Some((_, 5353, _)) => self.mdns += 1,
                _ => {}
            },
            6 => {
                if let Some((_, _, _, flags)) = segment(packet.payload) {
                    self.tcp_opened += u64::from(flags & 0x12 == 0x02);
                }
            }
            58 => {
                self.solicitations +=
                    u64::from(packet.payload.first() == Some(&ROUTER_SOLICITATION));
            }
            _ => {}
        }
    }

    /// A frame the host adapter received, for the guest whose station
    /// address is `guest`.
    pub fn inbound(&mut self, frame: &[u8], guest: [u8; 6]) {
        let Some(&destination) = frame.first_chunk::<6>() else {
            return;
        };
        if destination[0] & 1 == 0 && destination != guest {
            self.others += 1;
            return;
        }
        self.received.count(destination);
        self.changed |= destination == guest;
        self.tagged += u64::from(frame.get(12..14) == Some(&VLAN));
        if let Some(arp) = arp(frame) {
            if arp.sender != guest && self.probed == Some(arp.sender_ip) {
                self.taken += 1;
            }
            if !arp.question && destination == guest {
                self.answered += 1;
                self.router_answered += u64::from(self.router == Some(arp.sender_ip));
            }
            return;
        }
        if let Some(reply) = dhcp::server_message(frame, guest) {
            self.changed = true;
            match reply.kind() {
                Some(dhcp::OFFER) => self.offers += 1,
                Some(dhcp::NAK) => self.naks += 1,
                Some(dhcp::ACK) => {
                    self.acks += 1;
                    self.leased(&reply);
                }
                _ => {}
            }
        }
        let Some(packet) = packet(frame) else {
            return;
        };
        match packet.protocol {
            17 => {
                if let Some((53, _, _)) = ports(packet.payload, 8) {
                    self.dns_answered += 1;
                }
            }
            6 => {
                if let Some((_, _, _, flags)) = segment(packet.payload) {
                    self.tcp_accepted += u64::from(flags & 0x12 == 0x12);
                }
            }
            // A router lifetime of zero is a neighbour, not a way out.
            58 if packet.payload.first() == Some(&ROUTER_ADVERTISEMENT)
                && packet.payload.get(6..8).is_some_and(|life| life != [0, 0]) =>
            {
                self.advertisements += 1;
                self.advertised_dns += u64::from(names_servers(packet.payload));
            }
            _ => {}
        }
    }

    fn leased(&mut self, reply: &dhcp::Message<'_>) {
        let mask = reply.option_address(1);
        let router = reply.option_address(3).filter(|at| !at.is_unspecified());
        self.router = router.map(|at| at.octets());
        self.lease = Some(Lease {
            seconds: reply
                .option(51)
                .and_then(|value| value.first_chunk().copied())
                .map(u32::from_be_bytes),
            mask: mask.is_some(),
            router: match (router, mask) {
                (None, _) => Router::None,
                (Some(router), Some(mask))
                    if router.to_bits() & mask.to_bits()
                        != reply.yiaddr().to_bits() & mask.to_bits() =>
                {
                    Router::Outside
                }
                (Some(_), _) => Router::Inside,
            },
            dns_servers: reply.option(6).map_or(0, |value| value.len() / 4),
            ipv6_only: reply.option(108).is_some(),
        });
    }

    /// The line of counts, when the guest sent a frame or was sent one of
    /// its own since the last line, else none.
    pub fn line(&mut self) -> Option<String> {
        if !core::mem::take(&mut self.changed) {
            return None;
        }
        let yes = |value: bool| if value { "yes" } else { "no" };
        let lease = match &self.lease {
            None => String::from("none seen"),
            Some(lease) => format!(
                "seconds={} mask={} router={} dns_servers={} ipv6_only={}",
                lease
                    .seconds
                    .map_or(String::from("none"), |seconds| format!("{seconds}")),
                yes(lease.mask),
                match lease.router {
                    Router::None => "none",
                    Router::Inside => "in_network",
                    Router::Outside => "outside_network",
                },
                lease.dns_servers,
                yes(lease.ipv6_only),
            ),
        };
        Some(format!(
            "sent broadcast={} multicast={} unicast={}, received broadcast={} multicast={} \
             unicast={} for_other_stations={} vlan_tagged={}; dhcp discover={} request={} \
             decline={} offer={} ack={} nak={}; lease {lease}; arp probe={} address_taken={} \
             announce={} asked={} answered={} router_asked={} router_answered={}; ipv6 \
             router_asked={} router_adverts={} with_dns={}; dns asked={} answered={} mdns={}; \
             tcp opened={} accepted={}",
            self.sent.broadcast,
            self.sent.multicast,
            self.sent.unicast,
            self.received.broadcast,
            self.received.multicast,
            self.received.unicast,
            self.others,
            self.tagged,
            self.discovers,
            self.requests,
            self.declines,
            self.offers,
            self.acks,
            self.naks,
            self.probes,
            self.taken,
            self.announcements,
            self.asked,
            self.answered,
            self.router_asked,
            self.router_answered,
            self.solicitations,
            self.advertisements,
            self.advertised_dns,
            self.dns_asked,
            self.dns_answered,
            self.mdns,
            self.tcp_opened,
            self.tcp_accepted,
        ))
    }
}

#[cfg(test)]
mod tests;
