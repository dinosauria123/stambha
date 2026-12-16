// SPDX-License-Identifier: ISC
// Copyright (c) 2010 Broadcom Corporation
//! One Broadcom FullMAC station: the chip brought up to running firmware
//! ([`super::pcie`]), its rings ([`super::msgbuf`]) and interface
//! ([`super::fwil`]) configured, then scans, joins, the host's EAPOL
//! frames, keys and data, with the firmware's events turned into what a
//! connection keeper acts on: brcmfmac's `brcmf_cfg80211_escan_handler`,
//! `brcmf_notify_connect_status` (`brcmf_is_linkup`, `_is_linkdown`,
//! `_is_nonetwork`), `brcmf_notify_mic_status`, and
//! `brcmf_netdev_wait_pend8021x` before a key goes in.
use super::{
    chip::Chip,
    erom,
    escan::{self, Progress, Results},
    fweh::{self, Event},
    fwil::{self, Bus, Identity, event},
    join::{self, Join},
    msgbuf::{Message, Msgbuf},
    pcie::{self, Error, Pcie},
};
use crate::bus::dma::DmaAllocator;
use alloc::{collections::VecDeque, string::String, vec::Vec};

/// `ETH_P_PAE`.
const ETH_P_PAE: u16 = 0x888e;
/// `BRCMF_EVENT_MSG_GROUP` (`fweh.h:115`).
const EVENT_MSG_GROUP: u16 = 0x04;
/// `MAX_WAIT_FOR_8021X_TX`: 950 ms, polled every millisecond.
const WAIT_8021X_US: u64 = 950_000;

/// What happened that the station's user acts on.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum Happening {
    /// The escan ended: `true` when it completed. Its BSSs are in
    /// [`FullMac::bss`].
    ScanDone(bool),
    /// `brcmf_is_linkup`: associated to `bssid`; the TX flow ring is being
    /// created for the 4-way handshake.
    Connected { bssid: [u8; 6] },
    /// `brcmf_is_nonetwork`: the join failed.
    JoinFailed { status: u32, reason: u32 },
    /// `brcmf_is_linkdown`: the association ended.
    Disconnected { reason: u32 },
    /// An EAPOL frame from the AP (an 802.3 frame).
    Eapol(Vec<u8>),
    /// `MIC_ERROR`: a TKIP Michael failure.
    MichaelFailure { group: bool },
    /// A firmware report worth logging.
    Report(String),
}

/// Where the station stands.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum State {
    Idle,
    Scanning,
    Joining,
    Associated,
}

pub struct FullMac<P: Pcie> {
    pub pcie: P,
    pub chip: Chip,
    pub msgbuf: Msgbuf,
    pub identity: Identity,
    pub state: State,
    /// The last scan's BSSs.
    pub bss: Vec<escan::Bss>,
    scan: Option<Results>,
    bssid: Option<[u8; 6]>,
    happenings: VecDeque<Happening>,
    /// Data frames that are not EAPOL, for the network stack.
    pub received: VecDeque<Vec<u8>>,
    eapol_outstanding: Vec<u32>,
    pub timeout_us: u64,
}

/// The chip behind the PCI function, recognised, reset and held: the
/// caller picks its image by [`Chip`]'s revision
/// ([`super::Chip::firmware`]) before [`FullMac::start`].
pub fn attach<P: Pcie>(pcie: &mut P, chip_id: u32) -> Result<Chip, Error> {
    pcie::attach_chip(pcie, chip_id)
}

impl<P: Pcie> FullMac<P> {
    /// The image downloaded and the firmware's shared area read, the rings
    /// set up, then the interface configured.
    pub fn start(
        mut pcie: P,
        alloc: &mut dyn DmaAllocator,
        mut chip: Chip,
        image: &[u8],
        nvram: Option<&[u8]>,
        timeout_us: u64,
    ) -> Result<Self, Error> {
        let shared = pcie::download(&mut pcie, &mut chip, image, nvram)?;
        let pcie2 = chip
            .core(erom::CORE_PCIE2)
            .ok_or(Error::Chip(erom::Error::Erom("no PCIE2 core")))?;
        let msgbuf = Msgbuf::attach(&mut pcie, alloc, shared, pcie2)?;
        Self::configure(pcie, alloc, chip, msgbuf, timeout_us)
    }

    /// [`Self::start`], and on a failure after the firmware announced its
    /// shared area, the lines its console printed, which say why on the
    /// firmware's side.
    pub fn start_reporting(
        mut pcie: P,
        alloc: &mut dyn DmaAllocator,
        mut chip: Chip,
        image: &[u8],
        nvram: Option<&[u8]>,
        timeout_us: u64,
    ) -> Result<Self, (Error, Vec<String>)> {
        let shared =
            pcie::download(&mut pcie, &mut chip, image, nvram).map_err(|e| (e, Vec::new()))?;
        let pcie2 = chip
            .core(erom::CORE_PCIE2)
            .ok_or((Error::Chip(erom::Error::Erom("no PCIE2 core")), Vec::new()))?;
        let mut msgbuf = match Msgbuf::attach(&mut pcie, alloc, shared, pcie2) {
            Ok(msgbuf) => msgbuf,
            Err(error) => return Err((error, Vec::new())),
        };
        match Self::configured(&mut pcie, alloc, &mut msgbuf, timeout_us) {
            Ok(identity) => Ok(Self::running(pcie, chip, msgbuf, identity, timeout_us)),
            Err(error) => {
                let console = msgbuf.console_lines(&mut pcie).unwrap_or_default();
                Err((error, console))
            }
        }
    }

    /// `brcmf_c_preinit_dcmds` and `brcmf_config_dongle` over running rings.
    pub fn configure(
        mut pcie: P,
        alloc: &mut dyn DmaAllocator,
        chip: Chip,
        mut msgbuf: Msgbuf,
        timeout_us: u64,
    ) -> Result<Self, Error> {
        let identity = Self::configured(&mut pcie, alloc, &mut msgbuf, timeout_us)?;
        Ok(Self::running(pcie, chip, msgbuf, identity, timeout_us))
    }

    fn configured(
        pcie: &mut P,
        alloc: &mut dyn DmaAllocator,
        msgbuf: &mut Msgbuf,
        timeout_us: u64,
    ) -> Result<Identity, Error> {
        let mut bus = Bus {
            pcie,
            alloc,
            msgbuf,
            timeout_us,
        };
        let identity = fwil::preinit(&mut bus)?;
        fwil::config_dongle(&mut bus)?;
        Ok(identity)
    }

    fn running(pcie: P, chip: Chip, msgbuf: Msgbuf, identity: Identity, timeout_us: u64) -> Self {
        Self {
            pcie,
            chip,
            msgbuf,
            identity,
            state: State::Idle,
            bss: Vec::new(),
            scan: None,
            bssid: None,
            happenings: VecDeque::new(),
            received: VecDeque::new(),
            eapol_outstanding: Vec::new(),
            timeout_us,
        }
    }

    fn bus<'a>(&'a mut self, alloc: &'a mut dyn DmaAllocator) -> Bus<'a, P> {
        Bus {
            pcie: &mut self.pcie,
            alloc,
            msgbuf: &mut self.msgbuf,
            timeout_us: self.timeout_us,
        }
    }

    /// `brcmf_do_escan`: power save off for the scan, then "escan" over
    /// `chanspecs` (empty: every channel) for `ssids` (empty: passive).
    pub fn begin_scan(
        &mut self,
        alloc: &mut dyn DmaAllocator,
        chanspecs: &[u16],
        ssids: &[&[u8]],
    ) -> Result<(), Error> {
        if self.state != State::Idle && self.state != State::Associated {
            return Err(Error::Firmware("a scan or join is already running"));
        }
        let mut bus = self.bus(alloc);
        fwil::iovar_int_set(&mut bus, "mpc", 0)?;
        if let Err(error) = fwil::iovar_set(&mut bus, "escan", &escan::request(chanspecs, ssids)) {
            let _ = fwil::iovar_int_set(&mut bus, "mpc", 1);
            return Err(error);
        }
        self.scan = Some(Results::default());
        if self.state == State::Idle {
            self.state = State::Scanning;
        }
        Ok(())
    }

    /// `brcmf_cfg80211_connect` to a BSS of the last scan (or any BSS of
    /// the SSID when `bssid` is broadcast).
    pub fn connect(&mut self, alloc: &mut dyn DmaAllocator, join: &Join<'_>) -> Result<(), Error> {
        join::connect(&mut self.bus(alloc), join)?;
        self.bssid = Some(join.bssid);
        self.state = State::Joining;
        Ok(())
    }

    /// `brcmf_cfg80211_disconnect`.
    pub fn disconnect(&mut self, alloc: &mut dyn DmaAllocator, reason: u16) -> Result<(), Error> {
        let bssid = self.bssid.unwrap_or([0xff; 6]);
        join::disconnect(&mut self.bus(alloc), bssid, reason)
    }

    /// Forget the firmware's scan or association without waiting for its
    /// event, once a departure went unanswered: the TX flow ring is deleted
    /// when the station was associated, and the station is idle again.
    pub fn forget(&mut self, _alloc: &mut dyn DmaAllocator) -> Result<(), Error> {
        let associated = self.state == State::Associated;
        self.scan = None;
        self.eapol_outstanding.clear();
        self.state = State::Idle;
        if associated {
            self.msgbuf.delete_flowring(&mut self.pcie, 0)?;
        }
        Ok(())
    }

    /// An 802.3 frame out through the TX flow ring; EAPOL frames are
    /// counted until their TX status comes back.
    pub fn send(&mut self, alloc: &mut dyn DmaAllocator, frame: &[u8]) -> Result<(), Error> {
        let pktid = self.msgbuf.transmit(&mut self.pcie, alloc, 0, frame)?;
        if frame.len() >= 14 && u16::from_be_bytes([frame[12], frame[13]]) == ETH_P_PAE {
            self.eapol_outstanding.push(pktid);
        }
        Ok(())
    }

    /// `brcmf_cfg80211_add_key` for CCMP after `brcmf_netdev_wait_pend8021x`:
    /// EAPOL frames still in flight are waited for (up to 950 ms) so that
    /// the last handshake message does not go out under the new key.
    pub fn add_key(
        &mut self,
        alloc: &mut dyn DmaAllocator,
        index: u32,
        key: &[u8],
        pairwise: bool,
        rx_seq: Option<[u8; 6]>,
    ) -> Result<(), Error> {
        let mut waited = 0;
        while !self.eapol_outstanding.is_empty() && waited < WAIT_8021X_US {
            self.poll(alloc)?;
            if self.eapol_outstanding.is_empty() {
                break;
            }
            self.pcie.delay_us(1_000);
            waited += 1_000;
        }
        let peer = if pairwise { self.bssid } else { None };
        join::add_key(&mut self.bus(alloc), index, key, peer, rx_seq)
    }

    /// The next thing that happened, after reading whatever the firmware
    /// sent.
    pub fn next(&mut self, alloc: &mut dyn DmaAllocator) -> Result<Option<Happening>, Error> {
        if self.happenings.is_empty() {
            self.poll(alloc)?;
        }
        Ok(self.happenings.pop_front())
    }

    /// Every message the firmware sent, handled.
    pub fn poll(&mut self, alloc: &mut dyn DmaAllocator) -> Result<(), Error> {
        while let Some(message) = self.msgbuf.next(&mut self.pcie, alloc)? {
            match message {
                Message::Event { frame, .. } => {
                    if let Some(event) = fweh::parse(&frame) {
                        self.handle_event(alloc, &event)?;
                    }
                }
                Message::Frame { frame, .. } => {
                    if frame.len() >= 14 && u16::from_be_bytes([frame[12], frame[13]]) == ETH_P_PAE
                    {
                        self.happenings.push_back(Happening::Eapol(frame));
                    } else {
                        self.received.push_back(frame);
                    }
                }
                Message::TxStatus { pktid, .. } => {
                    self.eapol_outstanding.retain(|&id| id != pktid);
                }
                Message::FlowRingCreated { status, .. } if status != 0 => {
                    self.happenings.push_back(Happening::Report(alloc::format!(
                        "the firmware refused the TX flow ring (status {status})"
                    )))
                }
                Message::Report(text) => self.happenings.push_back(Happening::Report(text)),
                _ => {}
            }
        }
        Ok(())
    }

    fn handle_event(&mut self, alloc: &mut dyn DmaAllocator, e: &Event) -> Result<(), Error> {
        match e.code {
            event::ESCAN_RESULT => {
                let Some(results) = self.scan.as_mut() else {
                    return Ok(());
                };
                if let Progress::Done(completed) = results.handle(e) {
                    let results = self.scan.take().unwrap_or_default();
                    self.bss = results.bss;
                    if self.state == State::Scanning {
                        self.state = State::Idle;
                    }
                    let _ = fwil::iovar_int_set(&mut self.bus(alloc), "mpc", 1);
                    self.happenings.push_back(Happening::ScanDone(completed));
                }
            }
            event::LINK
            | event::DEAUTH
            | event::DEAUTH_IND
            | event::DISASSOC_IND
            | event::SET_SSID => self.connect_status(alloc, e)?,
            event::MIC_ERROR => self.happenings.push_back(Happening::MichaelFailure {
                group: e.flags & EVENT_MSG_GROUP != 0,
            }),
            _ => {}
        }
        Ok(())
    }

    /// `brcmf_notify_connect_status` for a station.
    fn connect_status(&mut self, alloc: &mut dyn DmaAllocator, e: &Event) -> Result<(), Error> {
        let link_up = e.code == event::LINK && e.flags & fweh::FLAG_LINK != 0;
        let link_down = matches!(
            e.code,
            event::DEAUTH | event::DEAUTH_IND | event::DISASSOC_IND
        ) || (e.code == event::LINK && e.flags & fweh::FLAG_LINK == 0);
        let no_network = (e.code == event::LINK && e.status != fweh::status::SUCCESS)
            || (e.code == event::SET_SSID && e.status != fweh::status::SUCCESS);
        if link_up && e.status == fweh::status::SUCCESS {
            if self.state != State::Joining {
                return Ok(());
            }
            let bssid = e.addr;
            self.bssid = Some(bssid);
            self.state = State::Associated;
            let mac = self.identity.mac;
            self.msgbuf
                .create_flowring(&mut self.pcie, alloc, 0, bssid, mac)?;
            self.happenings.push_back(Happening::Connected { bssid });
        } else if link_down {
            if self.state == State::Associated || self.state == State::Joining {
                self.state = State::Idle;
                self.msgbuf.delete_flowring(&mut self.pcie, 0)?;
                self.eapol_outstanding.clear();
                self.happenings
                    .push_back(Happening::Disconnected { reason: e.reason });
            }
        } else if no_network && self.state == State::Joining {
            self.state = State::Idle;
            self.happenings.push_back(Happening::JoinFailed {
                status: e.status,
                reason: e.reason,
            });
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
