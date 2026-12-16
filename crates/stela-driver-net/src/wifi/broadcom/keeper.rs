// SPDX-License-Identifier: ISC
// Copyright (c) 2010 Broadcom Corporation
//! A Broadcom FullMAC station kept connected to the configured network.
//!
//! The firmware runs its own scan, authentication and association
//! ([`FullMac`]), so this is not the connection keeper's [`Radio`]
//! (`connection::keeper`), whose stages are host MLME's. It keeps the same
//! promises the other radios' keeper does, in the same words: a scan with
//! the wildcard SSID (naming the saved networks once one was missed), the
//! strongest BSS of the preferred network or else of a saved one
//! ([`keeper::outranks`]), our own supplicant running the 4-way and group
//! handshakes over the data path (this firmware has no `idsup`), its keys
//! handed to the firmware, wpa_supplicant's delays after a failure, the
//! guest's scans and joins, and the join outcomes ([`crate::Join`]).
//!
//! WPA2-Personal (PSK, CCMP) and open networks only: the BCM4350's firmware
//! has no SAE, so a WPA3-only network is refused by name, and management
//! frame protection is never offered, so a network that requires it is
//! refused too.
//!
//! [`Radio`]: crate::wifi::connection::keeper::Radio
use super::{
    escan,
    join::{self, Join},
    pcie::{Error, Pcie},
    station::{FullMac, Happening, State as Firmware},
};
use crate::{
    Clock, Link, LinkError, Mac,
    bus::dma::DmaAllocator,
    wifi::{
        Band,
        connection::{
            keeper::{self, CARRIER_WAIT_US, GUEST_SCAN_INTERVAL_US},
            security::{self, Security},
        },
        network::{Network, Secret},
        supplicant::{self, Akm, EAPOL, Step, Supplicant},
    },
};
use alloc::{boxed::Box, collections::VecDeque, format, string::String, vec, vec::Vec};
use stela_driver_base::entropy::Entropy;
use zeroize::Zeroizing;

/// The name the keeper's reports carry.
pub const NAME: &str = "BCM4350";

/// The longest a scan may run before it is given up.
const SCAN_BUDGET_US: u64 = 30_000_000;
/// wpa_supplicant's `scan_interval` after a scan found nothing.
const SCAN_INTERVAL_US: u64 = 5_000_000;
/// How often a station with nothing to join scans by itself.
const IDLE_SCAN_US: u64 = 30_000_000;
/// The longest the firmware's join may take to say how it went.
const JOIN_TIMEOUT_US: u64 = 10_000_000;
/// wpa_supplicant's 10 s around the 4-way handshake.
const HANDSHAKE_TIMEOUT_US: u64 = 10_000_000;
/// The pause before joining again once the AP ended the association.
const RECONNECT_US: u64 = 100_000;
/// How long a departure may wait for the firmware's link-down event before
/// the station forgets the association itself.
const LEAVE_US: u64 = 2_000_000;
/// WLAN_REASON_DEAUTH_LEAVING.
const LEAVING: u16 = 3;
/// WLAN_REASON_4WAY_HANDSHAKE_TIMEOUT, which an AP that gave up on the
/// handshake deauthenticates with.
const HANDSHAKE_REASON: u32 = 15;
/// How many distinct notices wait for [`Link::take_diagnostic`].
const MAX_NOTICES: usize = 32;
/// WLAN_CAPABILITY_PRIVACY.
const PRIVACY: u16 = 1 << 4;
/// RSN capabilities' MFPR.
const MFPR: u16 = 1 << 6;
/// The PSK AKM suite.
const PSK: [u8; 4] = [0x00, 0x0f, 0xac, 2];

/// The chosen BSS and how it is joined.
struct Attempt {
    bssid: [u8; 6],
    /// None for an open network.
    security: Option<Security>,
    /// The station's whole RSN element, as the firmware sends it ("wpaie")
    /// and message 2 repeats it.
    own_rsn: Vec<u8>,
    /// The AP's whole RSN element.
    peer_rsn: Vec<u8>,
}

enum Phase {
    /// The next scan starts at `at`.
    Waiting {
        at: u64,
    },
    Scanning {
        since: u64,
    },
    Joining {
        since: u64,
        attempt: Attempt,
    },
    Handshake {
        deadline: u64,
        attempt: Attempt,
        supplicant: Box<Supplicant>,
        mic_failed: bool,
        heard: u32,
        answered: u32,
    },
    Connected {
        attempt: Attempt,
        supplicant: Box<Supplicant>,
    },
    Open,
    /// Leaving the network; the next scan waits for `at`.
    Leaving {
        at: u64,
        since: u64,
    },
}

impl Phase {
    fn name(&self) -> &'static str {
        match self {
            Self::Waiting { .. } => "waiting to scan",
            Self::Scanning { .. } => "scanning",
            Self::Joining { .. } => "joining",
            Self::Handshake { .. } => "4-way handshake",
            Self::Connected { .. } => "connected",
            Self::Open { .. } => "connected (open network)",
            Self::Leaving { .. } => "leaving the network",
        }
    }
}

/// A guest's join on trial, as the other radios' keeper keeps one.
struct Trial {
    ssid: Vec<u8>,
    replaced: Option<(usize, Saved)>,
    retried: bool,
}

/// A network the station may join and its PMK.
type Saved = (Network, Zeroizing<[u8; 32]>);

/// A FullMAC station, its DMA memory and the connection kept on it.
pub struct Station<P: Pcie, A: DmaAllocator> {
    fullmac: FullMac<P>,
    alloc: A,
    candidates: Vec<Saved>,
    /// The network of the attempt running, and its PMK.
    network: Network,
    pmk: Zeroizing<[u8; 32]>,
    entropy: alloc::sync::Arc<dyn Entropy>,
    clock: Clock,
    phase: Phase,
    named: &'static str,
    failures: u32,
    notices: VecDeque<String>,
    noticed: Vec<String>,
    lost: Option<String>,
    join: Option<crate::Join>,
    joined: Option<crate::Join>,
    scanned: Vec<crate::Scanned>,
    scans: u64,
    scan_requested: Option<u64>,
    hold_until: Option<u64>,
    chosen: Option<crate::Scanned>,
    trial: Option<Trial>,
    held: bool,
    directed: bool,
}

/// The guest's list entry of a BSS the firmware reported; none for one
/// that hides its name.
pub fn scanned(bss: &escan::Bss) -> Option<crate::Scanned> {
    if bss.ssid.is_empty() || bss.ssid.iter().all(|&b| b == 0) {
        return None;
    }
    Some(crate::Scanned {
        bssid: Mac(bss.bssid),
        ssid: bss.ssid.clone(),
        band: if bss.chanspec.five_ghz {
            Band::Ghz5
        } else {
            Band::Ghz2
        },
        channel: u16::from(bss.chanspec.control),
        signal_dbm: bss.rssi_dbm.clamp(-128, 0) as i8,
        capabilities: bss.capability,
        beacon_interval: bss.beacon_period,
        elements: bss.elements.clone(),
    })
}

/// The AKM suites and capabilities of an RSN element's body.
fn rsn_akms(body: &[u8]) -> Option<(Vec<[u8; 4]>, u16)> {
    let count = |at: usize| -> Option<usize> {
        Some(usize::from(*body.get(at)?) | usize::from(*body.get(at + 1)?) << 8)
    };
    // Version and group suite.
    let mut at = 6;
    if body.len() <= at {
        return Some((vec![PSK], 0));
    }
    at += 2 + 4 * count(at)?;
    if body.len() <= at {
        return Some((vec![PSK], 0));
    }
    let akms = count(at)?;
    let list = body.get(at + 2..at + 2 + 4 * akms)?;
    at += 2 + 4 * akms;
    let akms = list.as_chunks::<4>().0.to_vec();
    let capabilities = count(at).unwrap_or(0) as u16;
    Some((akms, capabilities))
}

/// WPA2-Personal on the AP whose beacon carries `elements`: PSK with CCMP,
/// management frames unprotected; or why not.
pub fn wpa2_personal(elements: &[u8]) -> Result<Security, String> {
    let body = security::rsn_element(elements)
        .ok_or_else(|| String::from("offers no supported security: no RSN element"))?;
    let (akms, capabilities) =
        rsn_akms(body).ok_or_else(|| String::from("offers no supported security: Malformed"))?;
    if !akms.contains(&PSK) {
        return Err(String::from(
            "offers no WPA2-Personal: a WPA3-only network needs SAE, which this card's firmware lacks",
        ));
    }
    if capabilities & MFPR != 0 {
        return Err(String::from(
            "requires management frame protection, which this card's path does not offer",
        ));
    }
    let selected = Security::select(elements, false)
        .map_err(|reason| format!("offers no supported security: {reason:?}"))?;
    Ok(Security {
        akm: Akm::Psk,
        group: selected.group,
        management: None,
    })
}

/// Whether a BSS protects its frames (privacy, an RSN element or a WPA
/// element), which keeps an open network out.
fn protected(bss: &escan::Bss) -> bool {
    let mut rest = &bss.elements[..];
    let mut wpa = false;
    while let [id, length, tail @ ..] = rest {
        let Some((body, next)) = tail.split_at_checked(usize::from(*length)) else {
            break;
        };
        wpa |= *id == 221 && body.starts_with(&[0x00, 0x50, 0xf2, 1]);
        rest = next;
    }
    bss.capability & PRIVACY != 0 || security::rsn_element(&bss.elements).is_some() || wpa
}

/// Whether `error` leaves the firmware unusable: it halted, stopped
/// answering, or broke its rings; a refusal or a full ring does not.
fn fatal(error: &Error) -> bool {
    match error {
        Error::Refused { .. } => false,
        Error::Ring(why) => !matches!(
            *why,
            "the TX flow ring is full"
                | "the control ring is full"
                | "no free packet ID"
                | "the TX flow ring is not open"
                | "a frame shorter than its header or too long"
        ),
        _ => true,
    }
}

impl<P: Pcie, A: DmaAllocator> Station<P, A> {
    /// Keep `fullmac`, whose rings live in `alloc`'s memory, connected to
    /// `network`; `entropy` gives each handshake's SNonce. A
    /// [`Network::scan_only`] network only scans until a guest joins one.
    pub fn keep(
        mut fullmac: FullMac<P>,
        alloc: A,
        network: Network,
        entropy: alloc::sync::Arc<dyn Entropy>,
        clock: Clock,
    ) -> Self {
        // Runtime commands use the bound every radio's do: a hung firmware
        // costs the radio, never the machine.
        fullmac.timeout_us = keeper::RUNTIME_COMMAND_TIMEOUT_US;
        let mut candidates: Vec<Saved> = Vec::new();
        if !network.ssid.is_empty() {
            let preferred = Network {
                alternates: Vec::new(),
                ..network.clone()
            };
            let pmk = network.secret.pmk(&network.ssid);
            candidates.push((preferred, pmk));
        }
        for alternate in &network.alternates {
            if candidates
                .iter()
                .any(|(saved, _)| saved.ssid == alternate.ssid)
            {
                continue;
            }
            candidates.push((
                Network {
                    ssid: alternate.ssid.clone(),
                    secret: alternate.secret.clone(),
                    country: network.country,
                    alternates: Vec::new(),
                },
                alternate.secret.pmk(&alternate.ssid),
            ));
        }
        let (current, pmk) = candidates.first().cloned().unwrap_or_else(|| {
            (
                Network {
                    alternates: Vec::new(),
                    ..network.clone()
                },
                Zeroizing::new([0; 32]),
            )
        });
        Self {
            fullmac,
            alloc,
            candidates,
            network: current,
            pmk,
            entropy,
            clock,
            phase: Phase::Waiting { at: 0 },
            named: "",
            failures: 0,
            notices: VecDeque::new(),
            noticed: Vec::new(),
            lost: None,
            join: None,
            joined: None,
            scanned: Vec::new(),
            scans: 0,
            scan_requested: None,
            hold_until: None,
            chosen: None,
            trial: None,
            held: false,
            directed: false,
        }
    }

    /// The firmware station, for its owner's reports and device models.
    pub fn fullmac(&self) -> &FullMac<P> {
        &self.fullmac
    }

    /// The firmware station, for device models.
    #[cfg(test)]
    pub(crate) fn fullmac_mut(&mut self) -> &mut FullMac<P> {
        &mut self.fullmac
    }

    /// Why the radio stopped for good, once it has.
    pub fn lost(&self) -> Option<&str> {
        self.lost.as_deref()
    }

    /// A diagnostic for [`Link::take_diagnostic`], once per message.
    fn fail(&mut self, message: String) {
        if self.noticed.contains(&message) {
            return;
        }
        if self.noticed.len() == MAX_NOTICES {
            self.noticed.remove(0);
        }
        self.noticed.push(message.clone());
        if self.notices.len() == MAX_NOTICES {
            self.notices.pop_front();
        }
        self.notices.push_back(message);
    }

    /// The firmware is gone: report why once and stop using it.
    fn lose(&mut self, error: &Error) {
        let message = format!("{NAME}: {error}");
        let mut lines = Vec::new();
        if let Ok(console) = self.fullmac.msgbuf.console_lines(&mut self.fullmac.pcie) {
            lines = console;
        }
        self.fail(message.clone());
        for line in lines {
            self.fail(format!("{NAME} firmware: {line}"));
        }
        self.lost = Some(message);
    }

    fn note_join(&mut self, join: crate::Join) {
        if self
            .trial
            .as_ref()
            .is_some_and(|trial| trial.ssid == join.ssid())
        {
            self.end_trial(matches!(join, crate::Join::Joined { .. }));
        }
        if self.joined.as_ref() != Some(&join) {
            self.joined = Some(join.clone());
            self.join = Some(join);
        }
    }

    fn end_trial(&mut self, joined: bool) {
        let Some(trial) = self.trial.take() else {
            return;
        };
        if joined {
            return;
        }
        self.candidates
            .retain(|(network, _)| network.ssid != trial.ssid);
        if let Some((at, replaced)) = trial.replaced {
            let at = at.min(self.candidates.len());
            self.candidates.insert(at, replaced);
        }
    }

    /// Leave the network the firmware holds, if any, and scan again at `at`.
    fn leave(&mut self, now: u64, at: u64) {
        if matches!(self.fullmac.state, Firmware::Joining | Firmware::Associated) {
            let _ = self.fullmac.disconnect(&mut self.alloc, LEAVING);
        }
        self.phase = Phase::Leaving { at, since: now };
    }

    /// A connection attempt failed: leave it and wait as wpa_supplicant
    /// waits after `failures` attempts; a guest's join is retried once at
    /// once first.
    fn failed(&mut self, now: u64, message: String) {
        if let Some(trial) = &mut self.trial
            && trial.ssid == self.network.ssid
            && !core::mem::replace(&mut trial.retried, true)
        {
            self.fail(message);
            self.leave(now, now);
            return;
        }
        if self
            .trial
            .as_ref()
            .is_some_and(|trial| trial.ssid == self.network.ssid)
        {
            self.note_join(crate::Join::Failed {
                ssid: self.network.ssid.clone(),
            });
        }
        self.failures = self.failures.saturating_add(1);
        self.fail(message);
        self.leave(now, now + keeper::failure_delay_us(self.failures));
    }

    /// Read the firmware, act on what happened, and advance the connection.
    fn poll(&mut self) {
        if self.lost.is_some() {
            return;
        }
        let now = self.clock.now_us();
        loop {
            match self.fullmac.next(&mut self.alloc) {
                Ok(Some(happening)) => self.happened(happening, now),
                Ok(None) => break,
                Err(error) => return self.lose(&error),
            }
            if self.lost.is_some() {
                return;
            }
        }
        self.advance(now);
        let stage = self.phase.name();
        if stage != self.named {
            self.named = stage;
            self.fail(format!("{NAME}: Wi-Fi stage: {stage}"));
        }
    }

    fn happened(&mut self, happening: Happening, now: u64) {
        match happening {
            Happening::ScanDone(completed) => {
                if matches!(self.phase, Phase::Scanning { .. }) {
                    if !completed {
                        self.fail(format!("{NAME}: the firmware ended the scan early"));
                    }
                    self.choose(now);
                }
            }
            Happening::Connected { bssid } => self.associated(bssid, now),
            Happening::JoinFailed { status, reason } => {
                if matches!(self.phase, Phase::Joining { .. }) {
                    self.failed(
                        now,
                        format!(
                            "{NAME}: authentication or association failed (firmware status {status}, reason {reason})"
                        ),
                    );
                }
            }
            Happening::Disconnected { reason } => match &self.phase {
                Phase::Handshake {
                    mic_failed,
                    heard,
                    answered,
                    ..
                } => {
                    let (mic_failed, heard, answered) = (*mic_failed, *heard, *answered);
                    if mic_failed || reason == HANDSHAKE_REASON {
                        self.note_join(crate::Join::WrongPassword {
                            ssid: self.network.ssid.clone(),
                        });
                    }
                    self.failed(
                        now,
                        format!(
                            "{NAME}: the AP ended the association during the 4-way handshake (reason {reason}, EAPOL heard={heard} answered={answered})"
                        ),
                    );
                }
                Phase::Joining { .. } => self.failed(
                    now,
                    format!("{NAME}: authentication or association failed (reason {reason})"),
                ),
                Phase::Connected { .. } | Phase::Open => {
                    self.fail(format!(
                        "{NAME}: the AP ended the association (reason {reason})"
                    ));
                    self.phase = Phase::Leaving {
                        at: now + RECONNECT_US,
                        since: now,
                    };
                }
                _ => {}
            },
            Happening::Eapol(frame) => self.eapol(&frame, now),
            Happening::MichaelFailure { group } => {
                if let Phase::Connected {
                    attempt,
                    supplicant,
                } = &mut self.phase
                {
                    let bssid = attempt.bssid;
                    if let Some(report) = supplicant.michael_report(!group) {
                        let _ = self.send_eapol(bssid, &report);
                    }
                    self.fail(format!("{NAME}: a frame failed its Michael MIC"));
                }
            }
            Happening::Report(text) => self.fail(format!("{NAME}: {text}")),
        }
    }

    fn advance(&mut self, now: u64) {
        match &self.phase {
            Phase::Waiting { at } if now >= *at && self.fullmac.state == Firmware::Idle => {
                self.scan(now)
            }
            Phase::Scanning { since } if now.saturating_sub(*since) >= SCAN_BUDGET_US => {
                self.fail(format!("{NAME}: the scan never ended"));
                if let Err(error) = self.fullmac.forget(&mut self.alloc) {
                    return self.lose(&error);
                }
                self.phase = Phase::Waiting {
                    at: now + SCAN_INTERVAL_US,
                };
            }
            Phase::Joining { since, .. } if now.saturating_sub(*since) >= JOIN_TIMEOUT_US => {
                self.failed(now, format!("{NAME}: the association timed out"));
            }
            Phase::Handshake {
                deadline,
                mic_failed,
                heard,
                answered,
                ..
            } if now >= *deadline => {
                let what = if *mic_failed {
                    "the 4-way handshake failed: the passphrase may be wrong"
                } else {
                    "the 4-way handshake timed out"
                };
                let message = format!("{NAME}: {what} (EAPOL heard={heard} answered={answered})");
                self.note_join(crate::Join::WrongPassword {
                    ssid: self.network.ssid.clone(),
                });
                self.failed(now, message);
            }
            Phase::Leaving { at, since } => {
                let (at, since) = (*at, *since);
                if self.fullmac.state == Firmware::Idle {
                    if now >= at {
                        self.phase = Phase::Waiting { at: now };
                    }
                } else if now.saturating_sub(since) >= LEAVE_US
                    && let Err(error) = self.fullmac.forget(&mut self.alloc)
                {
                    self.lose(&error);
                }
            }
            _ => {}
        }
    }

    /// `wpa_supplicant_req_scan`: the wildcard SSID on every channel, and
    /// the saved networks' names once a scan missed them.
    fn scan(&mut self, now: u64) {
        let mut names: Vec<Vec<u8>> = vec![Vec::new()];
        if self.directed {
            names.extend(
                self.candidates
                    .iter()
                    .map(|(network, _)| network.ssid.clone())
                    .take(crate::wifi::scan::MAX_SSIDS - 1),
            );
        }
        let ssids: Vec<&[u8]> = names.iter().map(Vec::as_slice).collect();
        match self.fullmac.begin_scan(&mut self.alloc, &[], &ssids) {
            Ok(()) => self.phase = Phase::Scanning { since: now },
            Err(error) if fatal(&error) => self.lose(&error),
            Err(error) => {
                self.fail(format!("{NAME} scan: {error}"));
                self.phase = Phase::Waiting {
                    at: now + SCAN_INTERVAL_US,
                };
            }
        }
    }

    /// Keep what the scan heard for a guest's list.
    fn snapshot(&mut self) {
        let mut heard: Vec<crate::Scanned> = Vec::new();
        for entry in self.fullmac.bss.iter().filter_map(scanned) {
            match heard.iter_mut().find(|known| known.bssid == entry.bssid) {
                Some(known) if entry.signal_dbm > known.signal_dbm => *known = entry,
                Some(_) => {}
                None => heard.push(entry),
            }
        }
        if let Some(chosen) = &mut self.chosen
            && let Some(again) = heard.iter().find(|entry| entry.bssid == chosen.bssid)
        {
            chosen.signal_dbm = again.signal_dbm;
        }
        self.scanned = heard;
        self.scans += 1;
    }

    /// Join the strongest usable BSS of the preferred network, or else of
    /// the saved network with the strongest one, as the other radios do.
    fn choose(&mut self, now: u64) {
        self.snapshot();
        if let Some(at) = self.hold_until.take()
            && at > now
        {
            self.phase = Phase::Waiting { at };
            return;
        }
        if self.candidates.is_empty() || self.held {
            self.phase = Phase::Waiting {
                at: now + IDLE_SCAN_US,
            };
            return;
        }
        let mut best: Option<(usize, usize, Option<Security>)> = None;
        let mut refusal: Option<(usize, String)> = None;
        for (at, bss) in self.fullmac.bss.iter().enumerate() {
            let Some(index) = self
                .candidates
                .iter()
                .position(|(network, _)| bss.ssid == network.ssid)
            else {
                continue;
            };
            let refuse = |refusal: &mut Option<(usize, String)>, reason: String| {
                if refusal.as_ref().is_none_or(|(at, _)| index < *at) {
                    *refusal = Some((index, reason));
                }
            };
            let signal = |bss: &escan::Bss| bss.rssi_dbm.clamp(-128, 127) as i8;
            let outranks_best = |best: &Option<(usize, usize, Option<Security>)>| {
                best.as_ref().is_none_or(|&(i, b, _)| {
                    keeper::outranks((index, signal(bss)), (i, signal(&self.fullmac.bss[b])))
                })
            };
            if matches!(self.candidates[index].0.secret, Secret::Open) {
                if protected(bss) {
                    refuse(
                        &mut refusal,
                        String::from("is protected, and the network has no key"),
                    );
                } else if outranks_best(&best) {
                    best = Some((index, at, None));
                }
                continue;
            }
            match wpa2_personal(&bss.elements) {
                Ok(security) => {
                    if outranks_best(&best) {
                        best = Some((index, at, Some(security)));
                    }
                }
                Err(reason) => refuse(&mut refusal, reason),
            }
        }
        self.directed = best.is_none() && refusal.is_none();
        let trial = self
            .trial
            .as_ref()
            .filter(|_| best.as_ref().is_none_or(|&(index, ..)| index != 0))
            .map(|trial| match refusal {
                Some((0, _)) => crate::Join::Failed {
                    ssid: trial.ssid.clone(),
                },
                _ => crate::Join::NotInRange {
                    ssid: trial.ssid.clone(),
                },
            });
        if let (Some(crate::Join::NotInRange { .. }), Some(missed)) = (&trial, &mut self.trial)
            && !core::mem::replace(&mut missed.retried, true)
        {
            self.directed = true;
            self.phase = Phase::Waiting { at: now };
            return;
        }
        let Some((index, at, security)) = best else {
            let preferred = String::from_utf8_lossy(&self.candidates[0].0.ssid).into_owned();
            let others = self.candidates.len() - 1;
            if refusal.is_none() {
                self.note_join(crate::Join::NotInRange {
                    ssid: self.candidates[0].0.ssid.clone(),
                });
            } else if let Some(trial) = trial {
                self.note_join(trial);
            }
            self.fail(match (refusal, others) {
                (Some((0, reason)), _) => format!("{NAME}: {preferred} {reason}"),
                (Some((at, reason)), _) => {
                    format!("{NAME}: {preferred} not found, and saved network {at} {reason}")
                }
                (None, 0) => format!("{NAME}: {preferred} not found"),
                (None, others) => format!(
                    "{NAME}: {preferred} not found, nor any of the {others} other saved networks"
                ),
            });
            self.phase = Phase::Waiting {
                at: now + SCAN_INTERVAL_US,
            };
            return;
        };
        let bss = self.fullmac.bss[at].clone();
        self.chosen = scanned(&bss);
        self.network = self.candidates[index].0.clone();
        self.pmk = self.candidates[index].1.clone();
        if let Some(trial) = trial {
            self.note_join(trial);
        }
        let attempt = Attempt {
            bssid: bss.bssid,
            security,
            own_rsn: security.map(|s| s.element()).unwrap_or_default(),
            peer_rsn: security::rsn_element(&bss.elements)
                .map(|body| {
                    let mut element = vec![48, body.len() as u8];
                    element.extend_from_slice(body);
                    element
                })
                .unwrap_or_default(),
        };
        let ssid = self.network.ssid.clone();
        let request = Join {
            ssid: &ssid,
            bssid: bss.bssid,
            chanspec: Some(join::chanspec_of(&bss)),
            rsn: attempt.security.is_some().then_some(&attempt.own_rsn[..]),
        };
        match self.fullmac.connect(&mut self.alloc, &request) {
            Ok(()) => {
                self.phase = Phase::Joining {
                    since: now,
                    attempt,
                }
            }
            Err(error) if fatal(&error) => self.lose(&error),
            Err(error) => self.failed(now, format!("{NAME} join: {error}")),
        }
    }

    /// The firmware associated: an open network is joined, a protected one
    /// waits for message 1 of the 4-way handshake.
    fn associated(&mut self, bssid: [u8; 6], now: u64) {
        let Phase::Joining { attempt, .. } =
            core::mem::replace(&mut self.phase, Phase::Waiting { at: now })
        else {
            return;
        };
        let attempt = Attempt { bssid, ..attempt };
        let Some(security) = attempt.security else {
            self.note_join(crate::Join::Joined {
                ssid: self.network.ssid.clone(),
            });
            self.failures = 0;
            self.phase = Phase::Open;
            return;
        };
        match Supplicant::new(
            security.suites(),
            self.pmk.clone(),
            Mac(self.fullmac.identity.mac),
            Mac(bssid),
            attempt.own_rsn.clone(),
            attempt.peer_rsn.clone(),
        ) {
            Ok(supplicant) => {
                self.phase = Phase::Handshake {
                    deadline: now + HANDSHAKE_TIMEOUT_US,
                    attempt,
                    supplicant: Box::new(supplicant),
                    mic_failed: false,
                    heard: 0,
                    answered: 0,
                }
            }
            Err(error) => {
                self.phase = Phase::Joining {
                    since: now,
                    attempt,
                };
                self.failed(now, format!("{NAME} supplicant: {error:?}"));
            }
        }
    }

    fn send_eapol(&mut self, bssid: [u8; 6], body: &[u8]) -> Result<(), Error> {
        let mut frame = Vec::with_capacity(14 + body.len());
        frame.extend_from_slice(&bssid);
        frame.extend_from_slice(&self.fullmac.identity.mac);
        frame.extend_from_slice(&EAPOL.to_be_bytes());
        frame.extend_from_slice(body);
        self.fullmac.send(&mut self.alloc, &frame)
    }

    /// One EAPOL frame from the AP: answer it, hand the firmware the keys
    /// it carries, and open the port once the handshake is done.
    fn eapol(&mut self, frame: &[u8], now: u64) {
        if frame.get(12..14) != Some(&EAPOL.to_be_bytes()[..]) {
            return;
        }
        let mut nonce = [0; 32];
        if let Err(error) = self.entropy.fill(&mut nonce) {
            return self.failed(now, format!("{NAME} SNonce: {error}"));
        }
        let (supplicant, bssid) = match &mut self.phase {
            Phase::Handshake {
                supplicant,
                attempt,
                heard,
                ..
            } => {
                *heard = heard.saturating_add(1);
                (supplicant, attempt.bssid)
            }
            Phase::Connected {
                supplicant,
                attempt,
            } => (supplicant, attempt.bssid),
            _ => return,
        };
        let step = match supplicant.receive(&frame[14..], &mut || nonce) {
            Ok(step) => step,
            // wpa_supplicant drops a frame that does not verify.
            Err(error) => {
                if let (supplicant::Error::Mic, Phase::Handshake { mic_failed, .. }) =
                    (error, &mut self.phase)
                {
                    *mic_failed = true;
                }
                return;
            }
        };
        let established = supplicant.established();
        if let (Some(_), Phase::Handshake { answered, .. }) = (&step.reply, &mut self.phase) {
            *answered = answered.saturating_add(1);
        }
        if let Err(error) = self.apply(step, bssid) {
            if fatal(&error) {
                return self.lose(&error);
            }
            return self.failed(now, format!("{NAME} keys: {error}"));
        }
        if established && matches!(self.phase, Phase::Handshake { .. }) {
            let Phase::Handshake {
                attempt,
                supplicant,
                ..
            } = core::mem::replace(&mut self.phase, Phase::Waiting { at: now })
            else {
                return;
            };
            self.note_join(crate::Join::Joined {
                ssid: self.network.ssid.clone(),
            });
            self.failures = 0;
            self.phase = Phase::Connected {
                attempt,
                supplicant,
            };
        }
    }

    /// Send a step's reply, then hand the firmware its keys
    /// (`brcmf_cfg80211_add_key`, which waits for the reply to leave).
    fn apply(&mut self, step: Step, bssid: [u8; 6]) -> Result<(), Error> {
        if let Some(reply) = step.reply {
            self.send_eapol(bssid, &reply)?;
        }
        if let Some(key) = step.pairwise {
            self.fullmac.add_key(
                &mut self.alloc,
                u32::from(key.index),
                &key.material,
                true,
                None,
            )?;
        }
        if let Some(key) = step.group {
            let counter = key.receive.counters()[0].to_le_bytes();
            let rsc = [
                counter[0], counter[1], counter[2], counter[3], counter[4], counter[5],
            ];
            self.fullmac.add_key(
                &mut self.alloc,
                u32::from(key.index),
                &key.material,
                false,
                Some(rsc),
            )?;
        }
        Ok(())
    }

    /// Join `ssid` with `secret` for a guest ([`Link::join_network`]).
    pub fn join_network(&mut self, ssid: &[u8], secret: Secret) -> bool {
        if ssid.is_empty() || ssid.len() > crate::wifi::network::SSID_BYTES {
            return false;
        }
        let now = self.clock.now_us();
        let pmk = secret.pmk(ssid);
        let open = matches!(secret, Secret::Open);
        self.end_trial(false);
        let same_key = matches!(self.phase, Phase::Connected { .. } | Phase::Open)
            && self.network.ssid == ssid
            && *self.pmk == *pmk
            && matches!(self.network.secret, Secret::Open) == open;
        let replaced = self
            .candidates
            .iter()
            .position(|(network, _)| network.ssid == ssid)
            .map(|at| (at, self.candidates.remove(at)));
        let network = Network {
            ssid: ssid.to_vec(),
            secret,
            country: self.network.country,
            alternates: Vec::new(),
        };
        self.candidates.insert(0, (network, pmk));
        self.joined = None;
        self.noticed.clear();
        if same_key {
            self.note_join(crate::Join::Joined {
                ssid: ssid.to_vec(),
            });
            return true;
        }
        self.trial = Some(Trial {
            ssid: ssid.to_vec(),
            replaced,
            retried: false,
        });
        self.failures = 0;
        self.directed = true;
        self.hold_until = None;
        match self.phase {
            Phase::Scanning { .. } => {}
            Phase::Waiting { .. } => self.phase = Phase::Waiting { at: now },
            _ => self.leave(now, now),
        }
        true
    }

    /// Join nothing while `hold` ([`Link::hold_joins`]).
    pub fn hold_joins(&mut self, hold: bool) {
        if core::mem::replace(&mut self.held, hold) == hold {
            return;
        }
        let now = self.clock.now_us();
        match self.phase {
            Phase::Scanning { .. } | Phase::Leaving { .. } => {}
            Phase::Waiting { .. } => self.phase = Phase::Waiting { at: now },
            _ if hold => self.leave(now, now),
            _ => {}
        }
    }

    /// A scan for a guest ([`Link::request_scan`]), at most once per
    /// [`GUEST_SCAN_INTERVAL_US`].
    pub fn request_scan(&mut self) -> bool {
        let now = self.clock.now_us();
        match self.phase {
            Phase::Scanning { .. } => true,
            Phase::Waiting { at } if at <= now => true,
            Phase::Waiting { at } => {
                if self
                    .scan_requested
                    .is_some_and(|last| now < last.saturating_add(GUEST_SCAN_INTERVAL_US))
                {
                    return false;
                }
                self.scan_requested = Some(now);
                if !self.candidates.is_empty() {
                    self.hold_until = Some(at);
                }
                self.phase = Phase::Waiting { at: now };
                true
            }
            _ => false,
        }
    }

    fn port_open(&self) -> bool {
        matches!(self.phase, Phase::Connected { .. } | Phase::Open)
    }
}

impl<P: Pcie, A: DmaAllocator> Link for Station<P, A> {
    fn mac(&self) -> Mac {
        Mac(self.fullmac.identity.mac)
    }
    fn carrier(&mut self) -> bool {
        self.poll();
        self.lost.is_none() && self.port_open()
    }
    fn carrier_wait_us(&self) -> u64 {
        CARRIER_WAIT_US
    }
    fn transmit(&mut self, frame: &[u8]) -> Result<(), LinkError> {
        if let Some(lost) = &self.lost {
            return Err(LinkError::Adapter(lost.clone()));
        }
        if !self.port_open() {
            return Err(LinkError::NoCarrier);
        }
        match self.fullmac.send(&mut self.alloc, frame) {
            Ok(()) => Ok(()),
            Err(Error::Ring("the TX flow ring is full" | "no free packet ID")) => {
                Err(LinkError::Busy)
            }
            Err(Error::Ring("the TX flow ring is not open")) => Err(LinkError::NoCarrier),
            Err(Error::Ring("a frame shorter than its header or too long")) => {
                Err(LinkError::Invalid("a frame the TX flow ring does not take"))
            }
            Err(error) => {
                self.lose(&error);
                Err(LinkError::Adapter(format!("{NAME}: {error}")))
            }
        }
    }
    fn receive(&mut self) -> Result<Option<Vec<u8>>, LinkError> {
        self.poll();
        if let Some(lost) = &self.lost {
            return Err(LinkError::Adapter(lost.clone()));
        }
        if !self.port_open() {
            self.fullmac.received.clear();
            return Ok(None);
        }
        Ok(self.fullmac.received.pop_front())
    }
    /// Where the station stands, for a failure report; no address in it.
    fn diagnostic(&mut self) -> Option<String> {
        let posted = self.fullmac.msgbuf.rx_posted();
        Some(format!(
            "{NAME}: {}, firmware {:?}, {} BSSs heard, {} receive buffers posted, {} failures in a row",
            self.phase.name(),
            self.fullmac.state,
            self.fullmac.bss.len(),
            posted,
            self.failures,
        ))
    }
    fn take_diagnostic(&mut self) -> Option<String> {
        self.notices.pop_front()
    }
    fn take_join(&mut self) -> Option<crate::Join> {
        self.join.take()
    }
    fn scan_generation(&self) -> u64 {
        self.scans
    }
    fn scan_results(&self) -> Vec<crate::Scanned> {
        self.scanned.clone()
    }
    fn request_scan(&mut self) -> bool {
        Station::request_scan(self)
    }
    fn hold_joins(&mut self, hold: bool) {
        Station::hold_joins(self, hold);
    }
    fn join_network(&mut self, ssid: &[u8], secret: Secret) -> bool {
        Station::join_network(self, ssid, secret)
    }
    fn association(&self) -> Option<crate::Scanned> {
        self.port_open().then(|| self.chosen.clone()).flatten()
    }
}

#[cfg(test)]
mod tests;
