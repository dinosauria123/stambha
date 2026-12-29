// SPDX-License-Identifier: GPL-2.0-or-later AND GPL-2.0-only
// NCM mode negotiation adapted from Linux cdc_ncm.c:
// Copyright (C) ST-Ericsson 2010-2012
// Original author: Hans Petter Selasky <hans.petter.selasky@stericsson.com>
//! USB CDC Ethernet adapters as host network links: the Ethernet Control
//! Model (CDC ECM 1.2) and the Network Control Model (CDC NCM 1.0), the two
//! standard USB Ethernet classes.
//!
//! The communications interface (class 2, subclass 6 for ECM or 0x0d for
//! NCM) names its data interface in its Union descriptor and its station
//! address in the Ethernet Networking descriptor's iMACAddress string.
//! Attach configures the data interface's alternate setting with two bulk
//! endpoints, selects it (SET_INTERFACE), and sets the packet filter to
//! directed, broadcast and all-multicast frames (ECM 6.2.4; NCM only when
//! its functional descriptor's bmNetworkCapabilities offers the request).
//!
//! ECM moves one frame per bulk transfer: each received frame is one bulk
//! IN transfer ended by a short packet (3.3.1); each sent frame is one bulk
//! OUT transfer. NCM moves transfer blocks (`ntb`): while the data
//! interface is still at alternate setting 0, attach reads the function's
//! NTB parameters (GetNtbParameters), selects CRC-off and NTB16 when those
//! controls are supported, and caps its IN blocks at
//! [`NCM_IN_BLOCK`] bytes (SetNtbInputSize); each IN block may carry several
//! frames, and each sent frame is one OUT block. Either way a transfer that
//! is a multiple of the endpoint's packet size is followed by a zero-length
//! packet, except an NCM block of exactly the function's largest OUT size.
//! NetworkConnection notifications on the interrupt endpoint set the
//! carrier (ECM 6.3.1, and alike in NCM); until one arrives the link is
//! taken to be up. Frames above the 1514-byte Ethernet maximum are refused.
//!
//! As usbnet keeps its URBs, one OUT transfer and one IN transfer stay in
//! flight across link calls, and no call waits for the device: a frame
//! sent while the last is in flight is refused as busy, and a failed
//! transfer's endpoint reset runs a command or poll per call.
//!
//! Remote NDIS ([`rndis`]), the USB tethering link of most Android phones,
//! moves its frames the same way, each in a packet message: its control
//! interface (02/02/ff, e0/01/03 or ef/04/01) is set up over the RNDIS
//! control channel instead of CDC class requests, and the link's address is
//! the device's 802.3 permanent address.
pub mod ntb;
pub mod rndis;

use super::descriptor::{
    DEVICE_TO_HOST, Endpoint, Interface, RECIPIENT_INTERFACE, SET_INTERFACE, TYPE_CLASS, setup,
};
use super::xhci::{Access, Device, Operation, Plan, Shared, SlotId, TransferTicket};
use crate::{
    Deadline,
    block::BlockError,
    bus::dma::{DmaAllocator, DmaBuffer},
    net::{Link, LinkError, MAX_FRAME, Mac},
};
use alloc::{collections::VecDeque, format, string::String, vec::Vec};
use stela_driver_base::stepped::block_on;

pub const COMMUNICATIONS: u8 = 2;
/// The Ethernet Control Model subclass.
pub const ECM: u8 = 6;
/// The Network Control Model subclass.
pub const NCM: u8 = 0x0d;
/// Class requests and notifications address the communications interface.
const CLASS_INTERFACE: u8 = TYPE_CLASS | RECIPIENT_INTERFACE;
pub(crate) const DATA_CLASS: u8 = 10;
const CS_INTERFACE: u8 = 0x24;
const UNION: u8 = 0x06;
const ETHERNET: u8 = 0x0f;
/// The NCM functional descriptor's subtype.
const NCM_FUNCTIONAL: u8 = 0x1a;
/// bmNetworkCapabilities: SetEthernetPacketFilter is supported.
const NCM_PACKET_FILTER: u8 = 1 << 0;
/// bmNetworkCapabilities: CRC mode can be selected.
const NCM_CRC_MODE: u8 = 1 << 4;
/// bmNetworkCapabilities: SetNtbInputSize takes 8 bytes, the size and
/// wNtbInMaxDatagrams.
const NCM_INPUT_SIZE_8: u8 = 1 << 5;
const SET_ETHERNET_PACKET_FILTER: u8 = 0x43;
const GET_NTB_PARAMETERS: u8 = 0x80;
const SET_NTB_FORMAT: u8 = 0x84;
const SET_NTB_INPUT_SIZE: u8 = 0x86;
const SET_CRC_MODE: u8 = 0x8a;
const NTB16_FORMAT: u16 = 0;
const CRC_NOT_APPENDED: u16 = 0;
/// Directed, broadcast and all-multicast frames.
const FILTER: u16 = 0x04 | 0x08 | 0x02;
/// Every frame, whatever its destination.
const PROMISCUOUS: u16 = 0x01;
const NETWORK_CONNECTION: u8 = 0x00;
/// An ECM frame's DMA buffer.
const FRAME_BYTES: usize = 2048;
/// The largest NCM IN block this driver takes: room for ten full frames.
pub const NCM_IN_BLOCK: usize = 16 * 1024;
/// How long one OUT transfer may stay outstanding before it is cancelled.
const SEND_US: u64 = 1_000_000;
/// xHCI's Incompatible Device Error, which only retiring the slot ends.
const INCOMPATIBLE_DEVICE: u32 = 22;

/// The CDC Ethernet model an adapter speaks.
#[derive(Clone, Copy, Debug)]
enum Model {
    Ecm,
    /// With its functional descriptor's bmNetworkCapabilities.
    Ncm(u8),
    /// Remote NDIS, a phone's USB tethering.
    Rndis,
}

/// How frames travel on the data interface.
enum Framing {
    Ecm,
    /// NTB16 blocks, with the next OUT block's wSequence.
    Ncm(ntb::Parameters, u16),
    /// RNDIS packet messages, none longer than the device's
    /// `max_transfer_size`, and the device's Linux quirks.
    Rndis(usize, rndis::Quirks),
}

/// The interfaces and endpoints one adapter uses.
#[derive(Clone, Debug)]
pub struct Binding {
    model: Model,
    /// The control interface's class, subclass and protocol, which name
    /// an RNDIS device's quirks with its IDs ([`rndis::quirks`]).
    kind: (u8, u8, u8),
    control: u8,
    data: u8,
    alternate: u8,
    mac_string: u8,
    input: Endpoint,
    output: Endpoint,
    notify: Option<Endpoint>,
}

impl Binding {
    /// Whether the function is RNDIS, a phone's tethering.
    pub(super) fn rndis(&self) -> bool {
        matches!(self.model, Model::Rndis)
    }

    /// The data interface and alternate setting selected by this binding.
    pub(super) fn data_setting(&self) -> (u8, u8) {
        (self.data, self.alternate)
    }

    pub(super) fn endpoints(&self) -> Vec<Endpoint> {
        let mut endpoints = alloc::vec![self.input, self.output];
        endpoints.extend(self.notify);
        endpoints
    }
}

pub(super) fn plan(interface: &Interface, all: &[Interface]) -> Result<Plan, &'static str> {
    let descriptor = |kind: u8, bytes: usize| {
        interface
            .extra
            .iter()
            .find(|d| d.len() >= bytes && d[1] == CS_INTERFACE && d[2] == kind)
    };
    let model = match (interface.class, interface.subclass) {
        _ if rndis::matches(interface.class, interface.subclass, interface.protocol) => {
            Model::Rndis
        }
        (COMMUNICATIONS, ECM) => Model::Ecm,
        (COMMUNICATIONS, NCM) => Model::Ncm(
            descriptor(NCM_FUNCTIONAL, 6)
                .ok_or("NCM interface without its functional descriptor")?[5],
        ),
        _ => return Err("not a CDC Ethernet interface"),
    };
    let rndis = matches!(model, Model::Rndis);
    // Like Linux cdc_ether, an RNDIS function without a Union descriptor
    // has its data interface next, and needs no Ethernet descriptor: its
    // address is asked for over the control channel.
    let data = match descriptor(UNION, 5) {
        Some(union) => union[4],
        None if rndis => interface
            .number
            .checked_add(1)
            .ok_or("RNDIS interface without a data interface")?,
        None => return Err("CDC Ethernet interface without a Union descriptor"),
    };
    let mac_string = match rndis {
        true => 0,
        false => descriptor(ETHERNET, 13)
            .ok_or("CDC Ethernet interface without an Ethernet Networking descriptor")?[3],
    };
    let setting = all
        .iter()
        .find(|i| i.number == data && i.class == DATA_CLASS && i.endpoints.len() >= 2)
        .ok_or("CDC Ethernet data interface without a bulk setting")?;
    let bulk = |is_in: bool| {
        setting
            .endpoints
            .iter()
            .copied()
            .find(|e| e.kind() == 2 && e.is_in() == is_in)
    };
    let (Some(input), Some(output)) = (bulk(true), bulk(false)) else {
        return Err("CDC Ethernet data interface without two bulk endpoints");
    };
    let notify = interface
        .endpoints
        .iter()
        .copied()
        .find(|e| e.kind() == 3 && e.is_in());
    if rndis && notify.is_none() {
        return Err("RNDIS interface without its status endpoint");
    }
    Ok(Plan::Ethernet(Binding {
        model,
        kind: (interface.class, interface.subclass, interface.protocol),
        control: interface.number,
        data,
        alternate: setting.alternate,
        mac_string,
        input,
        output,
        notify,
    }))
}

/// An RNDIS function's control channel: encapsulated commands and responses
/// on EP0, addressed to its control interface.
struct Encapsulated<'a, 'b> {
    access: &'a Access<'b>,
    id: SlotId,
    control: u16,
    /// The status endpoint and a buffer for its notification, for a
    /// device whose commands wait for one ([`rndis::Quirks::poll_status`]).
    notify: Option<(u8, u64)>,
}

impl rndis::Channel for Encapsulated<'_, '_> {
    async fn send(&mut self, message: &[u8]) -> Result<(), BlockError> {
        let length = u16::try_from(message.len())
            .map_err(|_| BlockError::Unsupported("RNDIS message above a control transfer"))?;
        let request = setup(
            CLASS_INTERFACE,
            rndis::SEND_ENCAPSULATED_COMMAND,
            0,
            self.control,
            length,
        );
        self.access
            .device_control(self.id, request, message)
            .await
            .map(|_| ())
    }

    async fn response(&mut self) -> Result<Vec<u8>, BlockError> {
        let request = setup(
            DEVICE_TO_HOST | CLASS_INTERFACE,
            rndis::GET_ENCAPSULATED_RESPONSE,
            0,
            self.control,
            rndis::CONTROL_BUFFER_SIZE,
        );
        self.access.device_control(self.id, request, &[]).await
    }

    async fn pause(&mut self) -> Result<(), BlockError> {
        self.access.minimum_wait(rndis::POLL_US).await
    }

    /// Linux `rndis_command`'s `usb_interrupt_msg` on the status endpoint.
    async fn notification(&mut self) -> Result<(), BlockError> {
        let Some((dci, buffer)) = self.notify else {
            return Ok(());
        };
        // Its transfer waits for up to 5 s, which no service turn may. The
        // one device that needs it is a home router's USB port.
        if self.access.stepping() {
            return Err(BlockError::Unsupported(
                "RNDIS device with a polled status endpoint, after boot",
            ));
        }
        self.access.with(|host| {
            host.device(self.id)?
                .transfer(
                    dci,
                    buffer,
                    rndis::NOTIFICATION_BYTES,
                    rndis::NOTIFICATION_US,
                )
                .map(|_| ())
        })
    }
}

fn parse_mac(text: &str) -> Option<Mac> {
    if text.len() != 12 {
        return None;
    }
    let mut mac = [0u8; 6];
    for (n, byte) in mac.iter_mut().enumerate() {
        *byte = u8::from_str_radix(text.get(2 * n..2 * n + 2)?, 16).ok()?;
    }
    Some(Mac(mac))
}

/// The OUT transfer the controller still owns: its ticket, its length, when
/// it times out, and whether a zero-length packet follows it.
struct Sending {
    ticket: TransferTicket,
    bytes: usize,
    deadline: Deadline,
    zero_length: bool,
}

/// What an endpoint reset under way is for.
enum Reset {
    /// A failed IN transfer, dropped once its endpoint is reset.
    Input,
    /// A failed or timed-out OUT transfer, reported once it is cancelled.
    Output(BlockError),
    /// A failed notification transfer, resubmitted once its endpoint is
    /// reset, as usbnet's intr_complete resubmits after an error.
    Notify,
}

pub struct UsbNet {
    controller: Shared,
    id: SlotId,
    binding: Binding,
    framing: Framing,
    mac: Mac,
    /// The device gives frames for any destination address, so the link
    /// takes another station address.
    any_station: bool,
    receive: DmaBuffer,
    /// The received frames of an NCM block not yet taken.
    pending: VecDeque<Vec<u8>>,
    send: DmaBuffer,
    status: DmaBuffer,
    queued: Option<TransferTicket>,
    /// The send buffer is the controller's until this ends or its
    /// cancellation is acknowledged.
    sending: Option<Sending>,
    /// An endpoint reset, a command or poll per link call.
    resetting: Option<(Operation, Reset)>,
    /// A failed OUT transfer's error, once its endpoint is reset, for the
    /// next transmit to report.
    sent_error: Option<BlockError>,
    notify_queued: Option<TransferTicket>,
    connected: Option<bool>,
    /// Receive transfers that failed, blocks that did not decode and frames
    /// no Ethernet link carries, dropped as usbnet counts them in
    /// `rx_errors`.
    rx_dropped: u64,
    pub location: String,
    /// The phone's maker and name, when the link is a phone's USB
    /// tethering (RNDIS).
    pub tethering: Option<String>,
}

impl UsbNet {
    /// Receive transfers, blocks and frames dropped as damaged. Saturates.
    pub fn rx_dropped(&self) -> u64 {
        self.rx_dropped
    }
    pub(super) fn new(
        controller: Shared,
        device: &Device,
        binding: Binding,
        dma: &mut dyn DmaAllocator,
    ) -> Result<Self, BlockError> {
        let shared = controller.clone();
        let mut host = controller.borrow_mut();
        block_on(Self::start(
            &Access::blocking(&mut host, Some(dma)),
            shared,
            device,
            binding,
            false,
        ))
    }

    /// [`Self::new`] over `access`, whose waits end steps after boot. A
    /// `late` adapter, plugged in or turned on while macOS runs, is to carry
    /// frames for the address macOS already has ([`Self::adopt_station`]):
    /// a CDC device is asked to pass frames for every address.
    pub(super) async fn start(
        access: &Access<'_>,
        controller: Shared,
        device: &Device,
        binding: Binding,
        late: bool,
    ) -> Result<Self, BlockError> {
        let allocate =
            |bytes: usize, align: usize| access.with_dma(|_, dma| dma.allocate(bytes, align))?;
        let quirks = rndis::quirks(
            u16::from_le_bytes([device.descriptor[8], device.descriptor[9]]),
            u16::from_le_bytes([device.descriptor[10], device.descriptor[11]]),
            binding.kind,
        );
        let mut conversation = rndis::Conversation::with(quirks);
        let rndis_receive = rndis::receive_size(binding.output.max_packet);
        // An RNDIS function's status buffer comes before its control
        // channel, which a device polling its status reads notifications
        // into; every other model's after its own requests, as before.
        let early_status = match binding.model {
            Model::Rndis => Some(allocate(64, 64)?),
            _ => None,
        };
        let notify = binding
            .notify
            .filter(|_| quirks.poll_status)
            .zip(early_status.as_ref())
            .map(|(endpoint, status)| (endpoint.dci(), status.physical()));
        let control = u16::from(binding.control);
        let mut channel = Encapsulated {
            access,
            id: device.id,
            control,
            notify,
        };
        let (mac, framing) = if let Model::Rndis = binding.model {
            let started = rndis::start(&mut conversation, &mut channel, rndis_receive).await?;
            // Like the iPhone's: a phone naming no usable unicast address
            // still gets a link, from an address of its own.
            let mac = match started.mac.is_valid() {
                true => started.mac,
                false => Mac::random(device.location.as_bytes()),
            };
            (mac, Framing::Rndis(started.max_transfer, quirks))
        } else {
            let text = match device.language {
                Some(language) => {
                    access
                        .device_string(device.id, language, binding.mac_string)
                        .await
                }
                None => None,
            }
            .ok_or(BlockError::Unsupported(
                "CDC Ethernet adapter without a MAC address string",
            ))?;
            let mac = parse_mac(&text)
                .ok_or(BlockError::Unsupported("CDC Ethernet MAC address string"))?;
            // NCM's mode and size requests precede the data setting.
            let framing = match binding.model {
                Model::Ecm => Framing::Ecm,
                Model::Rndis => {
                    return Err(BlockError::Unsupported(
                        "RNDIS is set up over its control channel",
                    ));
                }
                Model::Ncm(capabilities) => {
                    let request = setup(
                        DEVICE_TO_HOST | CLASS_INTERFACE,
                        GET_NTB_PARAMETERS,
                        0,
                        control,
                        ntb::PARAMETER_BYTES as u16,
                    );
                    let reply = access.device_control(device.id, request, &[]).await?;
                    let mut parameters =
                        ntb::Parameters::parse(&reply).map_err(BlockError::Unsupported)?;
                    if capabilities & NCM_CRC_MODE != 0 {
                        let request =
                            setup(CLASS_INTERFACE, SET_CRC_MODE, CRC_NOT_APPENDED, control, 0);
                        access.device_control(device.id, request, &[]).await?;
                    }
                    // NTB16 is the reset default. Like Linux cdc_ncm_init,
                    // explicitly select it when both formats are offered.
                    if parameters.supports_ntb32 {
                        let request =
                            setup(CLASS_INTERFACE, SET_NTB_FORMAT, NTB16_FORMAT, control, 0);
                        access.device_control(device.id, request, &[]).await?;
                    }
                    if parameters.in_max > NCM_IN_BLOCK {
                        parameters.in_max = NCM_IN_BLOCK;
                        let mut size = (NCM_IN_BLOCK as u32).to_le_bytes().to_vec();
                        if capabilities & NCM_INPUT_SIZE_8 != 0 {
                            // wNtbInMaxDatagrams 0: no limit.
                            size.extend_from_slice(&[0; 4]);
                        }
                        let request = setup(
                            CLASS_INTERFACE,
                            SET_NTB_INPUT_SIZE,
                            0,
                            control,
                            size.len() as u16,
                        );
                        access.device_control(device.id, request, &size).await?;
                    }
                    Framing::Ncm(parameters, 0)
                }
            };
            (mac, framing)
        };
        let (receive_bytes, send_bytes) = match &framing {
            Framing::Ecm => (FRAME_BYTES, FRAME_BYTES),
            Framing::Rndis(..) => (rndis_receive, FRAME_BYTES),
            Framing::Ncm(parameters, _) => (
                parameters.in_max,
                parameters
                    .encoded_len(MAX_FRAME)
                    .ok_or(BlockError::Unsupported(
                        "NCM OUT parameters cannot fit the maximum Ethernet frame",
                    ))?,
            ),
        };
        // Both one-TD buffers must stay inside one 64 KiB xHCI window. The
        // validated NTB16 OUT size is below 64 KiB, and IN is capped at 16 KiB;
        // next-power-of-two alignment therefore contains every transfer.
        let receive_align = receive_bytes
            .checked_next_power_of_two()
            .ok_or(BlockError::NoDmaMemory)?;
        let send_align = send_bytes
            .checked_next_power_of_two()
            .ok_or(BlockError::NoDmaMemory)?;
        let receive = allocate(receive_bytes, receive_align)?;
        let send = allocate(send_bytes, send_align)?;
        let status = match early_status {
            Some(status) => status,
            None => allocate(64, 64)?,
        };
        // Do not activate the data setting if any bounded DMA allocation failed.
        if binding.alternate != 0 {
            let request = setup(
                1,
                SET_INTERFACE,
                u16::from(binding.alternate),
                u16::from(binding.data),
                0,
            );
            access.device_control(device.id, request, &[]).await?;
        }
        let filter = match binding.model {
            Model::Ecm => true,
            Model::Ncm(capabilities) => capabilities & NCM_PACKET_FILTER != 0,
            // RNDIS sets its filter over its control channel, which
            // starts its data transfers (Linux generic_rndis_bind).
            Model::Rndis => {
                rndis::filter(&mut conversation, &mut channel).await?;
                false
            }
        };
        if filter {
            let request = setup(
                CLASS_INTERFACE,
                SET_ETHERNET_PACKET_FILTER,
                FILTER | if late { PROMISCUOUS } else { 0 },
                control,
                0,
            );
            access.device_control(device.id, request, &[]).await?;
        }
        let tethering = matches!(binding.model, Model::Rndis).then(|| device.maker_and_name());
        // RNDIS_DEFAULT_FILTER holds promiscuous, and a phone's end of the
        // cable (Linux u_ether) sends every frame it has for this side.
        let any_station = matches!(binding.model, Model::Rndis) || late && filter;
        Ok(Self {
            controller,
            id: device.id,
            binding,
            framing,
            mac,
            any_station,
            receive,
            pending: VecDeque::new(),
            send,
            status,
            queued: None,
            sending: None,
            resetting: None,
            sent_error: None,
            notify_queued: None,
            connected: None,
            rx_dropped: 0,
            location: format!("{} ({})", device.location, device.name()),
            tethering,
        })
    }

    /// Whether the device left the bus: its slot is retired for good, and
    /// plugged in again it is another device.
    pub fn gone(&self) -> bool {
        self.controller.borrow().departed(self.id)
    }

    /// Takes any NetworkConnection notifications that arrived. A failed
    /// notification transfer leaves its endpoint to a reset, after which
    /// the next call submits again; the carrier stays as last reported.
    fn notifications(&mut self) -> Result<(), BlockError> {
        let Some(notify) = self.binding.notify else {
            return Ok(());
        };
        let mut host = self.controller.borrow_mut();
        let mut c = host.device(self.id)?;
        let length = usize::from(notify.max_packet & 0x7ff).min(64);
        for _ in 0..4 {
            if self.notify_queued.is_none() {
                self.notify_queued =
                    Some(c.submit_ticket(notify.dci(), self.status.physical(), length)?);
            }
            let Some(result) = c.completed_ticket(self.notify_queued.as_ref().unwrap()) else {
                return Ok(());
            };
            self.notify_queued = None;
            let bytes = match result {
                Ok(bytes) => bytes,
                // Only retiring the slot ends this; no reset can.
                Err(
                    error @ BlockError::Device {
                        status: INCOMPATIBLE_DEVICE,
                    },
                ) => return Err(error),
                Err(_) => {
                    let operation = c.start_clear(&notify)?;
                    drop(host);
                    self.resetting = Some((operation, Reset::Notify));
                    self.advance()?;
                    return Ok(());
                }
            };
            if bytes >= 8 {
                let header = &self.status.bytes()[..8];
                if header[0] == DEVICE_TO_HOST | CLASS_INTERFACE && header[1] == NETWORK_CONNECTION
                {
                    self.connected = Some(header[2] != 0);
                }
            }
        }
        Ok(())
    }
}

fn link_error(error: BlockError) -> LinkError {
    LinkError::Adapter(format!("USB Ethernet: {error}"))
}

impl UsbNet {
    /// One look at the endpoint reset under way: whether none runs any more.
    /// A reset that fails leaves its endpoint refusing every transfer.
    fn advance(&mut self) -> Result<bool, BlockError> {
        let Some((operation, _)) = &mut self.resetting else {
            return Ok(true);
        };
        let result = {
            let mut host = self.controller.borrow_mut();
            host.device(self.id)?.poll(operation)
        };
        let Some(result) = result else {
            return Ok(false);
        };
        let (_, reset) = self.resetting.take().unwrap();
        result?;
        match reset {
            Reset::Input => self.rx_dropped = self.rx_dropped.saturating_add(1),
            Reset::Output(error) => {
                self.sending = None;
                self.sent_error = Some(error);
            }
            Reset::Notify => {}
        }
        Ok(true)
    }

    /// Whether the send buffer is free: no OUT transfer in flight, or the
    /// one in flight completed, after which a due zero-length packet is
    /// sent. A failed transfer is reported once its endpoint's TDs are
    /// cancelled, and one past its deadline once its cancellation is
    /// acknowledged; until then the buffer stays the controller's.
    fn sent(&mut self) -> Result<bool, LinkError> {
        if let Some(error) = self.sent_error.take() {
            return Err(link_error(error));
        }
        let output = self.binding.output;
        loop {
            let Some(sending) = &self.sending else {
                return Ok(true);
            };
            let mut host = self.controller.borrow_mut();
            let clock = host.clock;
            let mut c = host.device(self.id).map_err(link_error)?;
            let (error, clear) = match c.completed_ticket(&sending.ticket) {
                Some(Ok(actual)) if actual != sending.bytes => {
                    self.sending = None;
                    return Err(LinkError::Adapter(String::from(
                        "short USB Ethernet OUT transfer",
                    )));
                }
                Some(Ok(_)) if sending.zero_length => {
                    let deadline = clock.try_deadline(SEND_US).map_err(|_| {
                        LinkError::Adapter(String::from("USB Ethernet send clock unavailable"))
                    })?;
                    let ticket = c
                        .submit_ticket(output.dci(), self.send.physical(), 0)
                        .map_err(link_error)?;
                    self.sending = Some(Sending {
                        ticket,
                        bytes: 0,
                        deadline,
                        zero_length: false,
                    });
                    continue;
                }
                Some(Ok(_)) => {
                    self.sending = None;
                    return Ok(true);
                }
                // Only retiring the slot ends this; no cancellation can.
                Some(Err(
                    error @ BlockError::Device {
                        status: INCOMPATIBLE_DEVICE,
                    },
                )) => {
                    self.sending = None;
                    return Err(link_error(error));
                }
                // A failed transfer, a STALL above all, also clears the
                // device's halt, as usbnet's EVENT_TX_HALT does; one past
                // its deadline is only cancelled, as usbnet_tx_timeout
                // unlinks it.
                Some(Err(error)) => (error, true),
                None if sending.deadline.passed() => (BlockError::Timeout, false),
                None => return Ok(false),
            };
            let operation = match clear {
                true => c.start_clear(&output),
                false => c.start_cancel(output.dci()),
            }
            .map_err(link_error)?;
            drop(host);
            self.resetting = Some((operation, Reset::Output(error)));
            self.advance().map_err(link_error)?;
            return match self.sent_error.take() {
                Some(error) => Err(link_error(error)),
                None => Ok(false),
            };
        }
    }
}

impl Link for UsbNet {
    fn mac(&self) -> Mac {
        self.mac
    }

    fn adopts_station(&self) -> bool {
        self.any_station
    }

    /// Nothing is written to the device, which gives every frame.
    fn adopt_station(&mut self, mac: Mac) -> bool {
        if !self.any_station || !mac.is_valid() {
            return false;
        }
        self.mac = mac;
        true
    }

    /// While an endpoint reset runs, the carrier last reported; none once
    /// the device left the bus.
    fn carrier(&mut self) -> bool {
        if self.gone() {
            return false;
        }
        match self.advance() {
            Ok(true) => self.notifications().is_ok() && self.connected.unwrap_or(true),
            Ok(false) => self.connected.unwrap_or(true),
            Err(_) => false,
        }
    }

    /// Queue `frame` and return without waiting for the controller, as
    /// usbnet_start_xmit submits its URB. While the previous frame, or an
    /// endpoint reset, is still under way the frame is refused as busy.
    fn transmit(&mut self, frame: &[u8]) -> Result<(), LinkError> {
        let idle = self.advance().map_err(link_error)?;
        if frame.len() > MAX_FRAME {
            return Err(LinkError::Adapter(String::from(
                "frame above the Ethernet maximum",
            )));
        }
        if !idle || !self.sent()? {
            return Err(LinkError::Busy);
        }
        let mut host = self.controller.borrow_mut();
        let clock = host.clock;
        let mut c = host.device(self.id).map_err(link_error)?;
        c.endpoint_ready(self.binding.output.dci())
            .map_err(link_error)?;
        let deadline = clock
            .try_deadline(SEND_US)
            .map_err(|_| LinkError::Adapter(String::from("USB Ethernet send clock unavailable")))?;
        // The length of the one OUT transfer, and the NCM block size that
        // needs no zero-length packet after it.
        let (length, whole) = match &mut self.framing {
            Framing::Ecm => {
                self.send.bytes_mut()[..frame.len()].copy_from_slice(frame);
                (frame.len(), None)
            }
            Framing::Ncm(parameters, sequence) => {
                let block = parameters
                    .encode(*sequence, frame)
                    .filter(|block| block.len() <= self.send.len())
                    .ok_or_else(|| {
                        LinkError::Adapter(String::from("frame above the NCM OUT block size"))
                    })?;
                *sequence = sequence.wrapping_add(1);
                self.send.bytes_mut()[..block.len()].copy_from_slice(&block);
                (block.len(), Some(parameters.out_max))
            }
            Framing::Rndis(max_transfer, _) => {
                let limit = rndis::frame_limit(*max_transfer);
                let send = self.send.bytes_mut();
                // A SYN's segment size is lowered to the phone's frame
                // first, so its connection never sends a frame above it.
                let length = rndis::encode(frame, send)
                    .inspect(|length| {
                        if limit < MAX_FRAME {
                            rndis::clamp_mss(&mut send[rndis::HEADER..*length], limit);
                        }
                    })
                    .filter(|length| *length <= *max_transfer)
                    .ok_or_else(|| {
                        LinkError::Adapter(String::from(
                            "frame above the phone's RNDIS transfer size",
                        ))
                    })?;
                // usbnet sends no zero-length packet for RNDIS: a message of
                // whole packets gets one more zero byte, outside its length.
                let packet = usize::from(self.binding.output.max_packet & 0x7ff).max(1);
                match length.is_multiple_of(packet) {
                    true => {
                        self.send.bytes_mut()[length] = 0;
                        (length + 1, Some(length + 1))
                    }
                    false => (length, None),
                }
            }
        };
        let output = self.binding.output;
        let packet = usize::from(output.max_packet & 0x7ff).max(1);
        let ticket = c
            .submit_ticket(output.dci(), self.send.physical(), length)
            .map_err(link_error)?;
        drop(host);
        self.sending = Some(Sending {
            ticket,
            bytes: length,
            deadline,
            zero_length: length.is_multiple_of(packet) && whole != Some(length),
        });
        // A controller that already finished reports the outcome now.
        self.sent().map(|_| ())
    }

    fn receive(&mut self) -> Result<Option<Vec<u8>>, LinkError> {
        if !self.advance().map_err(link_error)? {
            return Ok(None);
        }
        let mut host = self.controller.borrow_mut();
        let mut c = host.device(self.id).map_err(link_error)?;
        if let Some(frame) = self.pending.pop_front() {
            return Ok(Some(frame));
        }
        let input = self.binding.input;
        let capacity = self.receive.bytes().len();
        if self.queued.is_none() {
            self.queued = Some(
                c.submit_ticket(input.dci(), self.receive.physical(), capacity)
                    .map_err(link_error)?,
            );
        }
        let Some(result) = c.completed_ticket(self.queued.as_ref().unwrap()) else {
            return Ok(None);
        };
        self.queued = None;
        let bytes = match result {
            Ok(bytes) => &self.receive.bytes()[..bytes],
            Err(_) => {
                // usbnet's rx_complete: a failed transfer is counted and
                // dropped once its endpoint is reset; an endpoint that
                // cannot be reset is a dead device.
                let operation = c.start_clear(&input).map_err(link_error)?;
                drop(host);
                self.resetting = Some((operation, Reset::Input));
                self.advance().map_err(link_error)?;
                return Ok(None);
            }
        };
        // A malformed block, like an oversized frame, is dropped as a NIC
        // drops a frame that fails its checks.
        let frames = match self.framing {
            Framing::Ecm => Some(alloc::vec![bytes]),
            Framing::Ncm(..) => ntb::decode(bytes).ok(),
            // rndis_rx_fixup keeps the frames before a damaged message
            // and counts the rest as one error.
            Framing::Rndis(..) => {
                let (frames, damaged) = rndis::decode(bytes);
                if damaged {
                    self.rx_dropped = self.rx_dropped.saturating_add(1);
                }
                Some(frames)
            }
        };
        let Some(frames) = frames else {
            self.rx_dropped = self.rx_dropped.saturating_add(1);
            return Ok(None);
        };
        for frame in frames {
            // An empty transfer is the zero-length packet that ends a frame
            // of whole packets, not a damaged frame.
            if frame.len() > MAX_FRAME {
                self.rx_dropped = self.rx_dropped.saturating_add(1);
            } else if !frame.is_empty() {
                let mut frame = frame.to_vec();
                if let Framing::Rndis(max_transfer, quirks) = self.framing {
                    let limit = rndis::frame_limit(max_transfer);
                    if limit < MAX_FRAME {
                        rndis::clamp_mss(&mut frame, limit);
                    }
                    if quirks.dst_mac_fixup {
                        rndis::fix_destination(&mut frame, self.mac);
                    }
                }
                self.pending.push_back(frame);
            }
        }
        Ok(self.pending.pop_front())
    }
}

#[cfg(test)]
pub(crate) mod tests;
