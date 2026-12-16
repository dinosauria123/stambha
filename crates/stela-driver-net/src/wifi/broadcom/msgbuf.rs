// SPDX-License-Identifier: ISC
// Copyright (c) 2014 Broadcom Corporation
//! The msgbuf protocol between host and firmware: the five common rings in
//! host memory that the firmware's shared area points at
//! (`brcmf_pcie_init_ringbuffers`, `brcmf_pcie_init_scratchbuffers`), their
//! read and write indices in the chip's TCM or in host memory, the ring
//! arithmetic of `commonring.c`, and the messages of `msgbuf.c`: ioctl
//! requests through one host buffer, receive buffers posted for data,
//! events and ioctl responses, and the completions read back.
//!
//! Polled: the host's mailbox interrupt stays masked, and [`Msgbuf::poll`]
//! does what brcmfmac's interrupt thread does (`brcmf_pcie_isr_thread`):
//! clears the mailbox status, answers the firmware's mailbox data and
//! reads the three completion rings.
use super::pcie::{self, Error, Pcie, Shared};
use crate::bus::dma::{DmaAllocator, DmaBuffer};
use alloc::{collections::VecDeque, string::String, vec::Vec};
use core::sync::atomic::{Ordering, fence};

/// Common ring numbers (`bus.h:16-27`).
pub const CONTROL_SUBMIT: usize = 0;
pub const RXPOST_SUBMIT: usize = 1;
pub const CONTROL_COMPLETE: usize = 2;
pub const TX_COMPLETE: usize = 3;
pub const RX_COMPLETE: usize = 4;
const COMMON_RINGS: usize = 5;
const H2D_COMMON_RINGS: usize = 2;
const D2H_COMMON_RINGS: u16 = 3;
/// `BRCMF_H2D_MSGRING_FLOWRING_IDSTART`.
pub const FLOWRING_IDSTART: u16 = 2;

/// `brcmf_ring_max_item` and the item sizes before and from protocol 7
/// (`msgbuf.h:10-24`).
const MAX_ITEM: [u16; COMMON_RINGS] = [64, 1024, 64, 1024, 1024];
const ITEMSIZE_PRE_V7: [u16; COMMON_RINGS] = [40, 32, 24, 16, 32];
const ITEMSIZE: [u16; COMMON_RINGS] = [40, 32, 24, 24, 40];

/// Ring memory descriptors in TCM (`pcie.c:258-266`).
const RING_MEM_BASE_ADDR_OFFSET: u32 = 8;
const RING_MAX_ITEM_OFFSET: u32 = 4;
const RING_LEN_ITEMS_OFFSET: u32 = 6;
const RING_MEM_SZ: u32 = 16;
/// `struct brcmf_pcie_dhi_ringinfo`: 5 words, 4 host addresses, 3 counts.
const RINGINFO_LEN: usize = 58;
const RINGINFO_H2D_W_IDX_HOSTADDR: usize = 20;

/// The scratch and ring-update buffers (`pcie.c:249-283`).
const SHARED_DMA_SCRATCH_LEN_OFFSET: u32 = 52;
const SHARED_DMA_SCRATCH_ADDR_OFFSET: u32 = 56;
const SHARED_DMA_RINGUPD_LEN_OFFSET: u32 = 64;
const SHARED_DMA_RINGUPD_ADDR_OFFSET: u32 = 68;
const DMA_D2H_SCRATCH_BUF_LEN: u32 = 8;
const DMA_D2H_RINGUPD_BUF_LEN: u32 = 1024;

/// Message types (`msgbuf.c:26-47`).
pub const TYPE_GEN_STATUS: u8 = 0x1;
pub const TYPE_RING_STATUS: u8 = 0x2;
pub const TYPE_FLOW_RING_CREATE: u8 = 0x3;
pub const TYPE_FLOW_RING_CREATE_CMPLT: u8 = 0x4;
pub const TYPE_FLOW_RING_DELETE: u8 = 0x5;
pub const TYPE_FLOW_RING_DELETE_CMPLT: u8 = 0x6;
pub const TYPE_IOCTLPTR_REQ: u8 = 0x9;
pub const TYPE_IOCTLPTR_REQ_ACK: u8 = 0xA;
pub const TYPE_IOCTLRESP_BUF_POST: u8 = 0xB;
pub const TYPE_IOCTL_CMPLT: u8 = 0xC;
pub const TYPE_EVENT_BUF_POST: u8 = 0xD;
pub const TYPE_WL_EVENT: u8 = 0xE;
pub const TYPE_TX_POST: u8 = 0xF;
pub const TYPE_TX_STATUS: u8 = 0x10;
pub const TYPE_RXBUF_POST: u8 = 0x11;
pub const TYPE_RX_CMPLT: u8 = 0x12;

/// `NR_RX_PKTIDS`, `BRCMF_IOCTL_REQ_PKTID`, buffer sizes and post counts
/// (`msgbuf.c:49-66`).
const NR_RX_PKTIDS: u32 = 1024;
pub const IOCTL_REQ_PKTID: u32 = 0xFFFE;
pub const MAX_PKT_SIZE: usize = 2048;
pub const MAX_CTL_PKT_SIZE: usize = 8192;
const RXBUFPOST_THRESHOLD: u32 = 32;
const MAX_IOCTLRESPBUF_POST: u32 = 8;
const MAX_EVENTBUF_POST: u32 = 8;
const UPDATE_RX_PTR_THRS: u16 = 48;
/// `BRCMF_TX_IOCTL_MAX_MSG_SIZE`: `ETH_FRAME_LEN + ETH_FCS_LEN`.
pub const TX_IOCTL_MAX_MSG_SIZE: usize = 1518;
pub const PKT_FLAGS_FRAME_MASK: u16 = 0x07;
pub const PKT_FLAGS_FRAME_802_11: u16 = 0x02;

/// Mailbox data (`pcie.c:285-299`).
const D2H_DEV_DS_ENTER_REQ: u32 = 0x0000_0002;
const D2H_DEV_FWHALT: u32 = 0x1000_0000;
const H2D_HOST_DS_ACK: u32 = 0x0000_0002;
/// `BRCMF_PCIE_MB_INT_FN0` and `BRCMF_PCIE_MB_INT_D2H_DB` (`pcie.c:171-188`).
pub const MB_INT_FN0: u32 = 0x0300;
pub const MB_INT_D2H_DB: u32 = 0x00FF_0000;

fn le16(bytes: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([bytes[at], bytes[at + 1]])
}
fn le32(bytes: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]])
}

/// Where the ring indices live.
enum Indices {
    /// In TCM, read and written as 16 bits (`brcmf_pcie_read_tcm16`).
    Tcm,
    /// In one host buffer the firmware writes by DMA.
    Host(DmaBuffer),
}

impl Indices {
    fn read<P: Pcie + ?Sized>(&self, pcie: &mut P, at: u32) -> Result<u16, Error> {
        match self {
            Self::Tcm => pcie.tcm_read16(at),
            Self::Host(buffer) => {
                fence(Ordering::Acquire);
                Ok(buffer.read::<u16>(at as usize))
            }
        }
    }
    fn write<P: Pcie + ?Sized>(&mut self, pcie: &mut P, at: u32, value: u16) -> Result<(), Error> {
        match self {
            Self::Tcm => pcie.tcm_write16(at, value),
            Self::Host(buffer) => {
                buffer.write::<u16>(at as usize, value);
                fence(Ordering::Release);
                Ok(())
            }
        }
    }
}

/// One `brcmf_commonring` with its `brcmf_pcie_ringbuf` index addresses.
pub struct Ring {
    pub depth: u16,
    pub item_len: u16,
    memory: DmaBuffer,
    pub r_ptr: u16,
    pub w_ptr: u16,
    was_full: bool,
    pub w_idx_addr: u32,
    pub r_idx_addr: u32,
}

impl Ring {
    pub fn bus_address(&self) -> u64 {
        self.memory.bus_address()
    }

    fn available(&self) -> u16 {
        if self.r_ptr <= self.w_ptr {
            self.depth - self.w_ptr + self.r_ptr
        } else {
            self.r_ptr - self.w_ptr
        }
    }

    fn item_mut(&mut self, index: u16) -> &mut [u8] {
        let at = usize::from(index) * usize::from(self.item_len);
        &mut self.memory.bytes_mut()[at..at + usize::from(self.item_len)]
    }
}

/// The index slots of a TX flow ring whose memory is created later.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct FlowSlot {
    pub w_idx_addr: u32,
    pub r_idx_addr: u32,
}

/// What the firmware sent back.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum Message {
    /// `MSGBUF_TYPE_IOCTL_CMPLT`: the response with its data.
    Ioctl {
        status: i16,
        trans_id: u16,
        cmd: u32,
        data: Vec<u8>,
    },
    /// `MSGBUF_TYPE_WL_EVENT`: an event frame (Ethernet header, then the
    /// Broadcom event), trimmed to its length.
    Event { ifidx: u8, frame: Vec<u8> },
    /// `MSGBUF_TYPE_RX_CMPLT`: an 802.3 frame.
    Frame { ifidx: u8, frame: Vec<u8> },
    /// `MSGBUF_TYPE_TX_STATUS` for packet `pktid` (as posted).
    TxStatus {
        pktid: u32,
        flow_ring_id: u16,
        status: u16,
    },
    /// `MSGBUF_TYPE_FLOW_RING_CREATE_CMPLT`.
    FlowRingCreated { flow_ring_id: u16, status: u16 },
    /// `MSGBUF_TYPE_FLOW_RING_DELETE_CMPLT`.
    FlowRingDeleted { flow_ring_id: u16, status: u16 },
    /// A general or ring status error, or a message type brcmfmac drops.
    Report(String),
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum Kind {
    Data,
    Control,
    Tx,
}

/// The packet IDs of posted receive buffers (`brcmf_msgbuf_pktids`), with
/// the buffers kept for reuse rather than freed.
struct Pktids {
    last: u32,
    slots: Vec<Option<(Kind, DmaBuffer)>>,
    free_data: Vec<DmaBuffer>,
    free_control: Vec<DmaBuffer>,
    free_tx: Vec<DmaBuffer>,
}

impl Pktids {
    fn new(size: u32) -> Self {
        Self {
            last: 0,
            slots: (0..size).map(|_| None).collect(),
            free_data: Vec::new(),
            free_control: Vec::new(),
            free_tx: Vec::new(),
        }
    }

    /// `brcmf_msgbuf_alloc_pktid`: the next free ID after the last one,
    /// with a buffer of `kind`.
    fn alloc(&mut self, alloc: &mut dyn DmaAllocator, kind: Kind) -> Result<(u32, u64), Error> {
        let size = self.slots.len() as u32;
        let mut idx = self.last;
        let mut count = 0;
        loop {
            idx += 1;
            if idx == size {
                idx = 0;
            }
            if self.slots[idx as usize].is_none() {
                break;
            }
            count += 1;
            if count == size {
                return Err(Error::Ring("no free packet ID"));
            }
        }
        let buffer = match self.pool(kind).pop() {
            Some(buffer) => buffer,
            None => {
                let bytes = match kind {
                    Kind::Data | Kind::Tx => MAX_PKT_SIZE,
                    Kind::Control => MAX_CTL_PKT_SIZE,
                };
                alloc
                    .allocate(bytes, 8)
                    .map_err(|_| Error::Ring("no DMA memory for a receive buffer"))?
            }
        };
        let address = buffer.bus_address();
        self.slots[idx as usize] = Some((kind, buffer));
        self.last = idx;
        Ok((idx, address))
    }

    /// `brcmf_msgbuf_get_pktid`: the buffer's bytes `offset..offset+len`,
    /// the buffer back in its pool.
    fn take(&mut self, idx: u32, offset: usize, len: usize) -> Option<Vec<u8>> {
        let (kind, buffer) = self.slots.get_mut(idx as usize)?.take()?;
        fence(Ordering::Acquire);
        let bytes = buffer.bytes();
        let start = offset.min(bytes.len());
        let end = start.saturating_add(len).min(bytes.len());
        let data = bytes[start..end].to_vec();
        self.pool(kind).push(buffer);
        Some(data)
    }

    fn pool(&mut self, kind: Kind) -> &mut Vec<DmaBuffer> {
        match kind {
            Kind::Data => &mut self.free_data,
            Kind::Control => &mut self.free_control,
            Kind::Tx => &mut self.free_tx,
        }
    }

    /// The buffer of an allocated ID, to fill before posting it.
    fn buffer_mut(&mut self, idx: u32) -> Option<&mut DmaBuffer> {
        self.slots.get_mut(idx as usize)?.as_mut().map(|(_, b)| b)
    }

    /// Whether `idx` holds a buffer.
    fn held(&self, idx: u32) -> bool {
        matches!(self.slots.get(idx as usize), Some(Some(_)))
    }
}

/// `BRCMF_H2D_TXFLOWRING_MAX_ITEM`, `_ITEMSIZE`, `NR_TX_PKTIDS`.
pub const TXFLOWRING_MAX_ITEM: u16 = 512;
pub const TXFLOWRING_ITEMSIZE: u16 = 48;
const NR_TX_PKTIDS: u32 = 2048;
/// `BRCMF_MSGBUF_PKT_FLAGS_FRAME_802_3`, `_PRIO_SHIFT`.
const PKT_FLAGS_FRAME_802_3: u8 = 0x01;
const PKT_FLAGS_PRIO_SHIFT: u8 = 5;
const ETH_HLEN: usize = 14;
/// `brcmf_flowring_prio2fifo`.
const PRIO2FIFO: [u8; 8] = [0, 1, 1, 0, 2, 2, 3, 3];

/// The station's one TX flow ring (brcmfmac's indirect address mode keys
/// a station's flows by FIFO only; every frame here goes at priority 0,
/// FIFO 0, flow 0).
pub struct Flow {
    pub ring: Ring,
    pub open: bool,
    /// Created in the firmware (a create asked, no delete since).
    pub created: bool,
}

/// The rings, the ioctl buffer and the posted receive buffers.
pub struct Msgbuf {
    pub shared: Shared,
    pcie2_revision: u8,
    pub rings: [Ring; COMMON_RINGS],
    indices: Indices,
    pub flowrings: Vec<FlowSlot>,
    pub max_submissionrings: u16,
    pub max_completionrings: u16,
    _scratch: DmaBuffer,
    _ringupd: DmaBuffer,
    ioctbuf: DmaBuffer,
    rx_pktids: Pktids,
    tx_pktids: Pktids,
    pub flow: Option<Flow>,
    rxbufpost: u32,
    cur_eventbuf: u32,
    cur_ioctlrespbuf: u32,
    reqid: u16,
    pending: VecDeque<Message>,
    console_read: u32,
    console_line: Vec<u8>,
}

/// The H2D mailbox and interrupt registers (PCIE2 revisions below 64).
const MAILBOXINT: u32 = pcie::PCIE2_MAILBOXINT;
const MAILBOXMASK: u32 = pcie::PCIE2_MAILBOXMASK;
const H2D_MAILBOX_0: u32 = pcie::PCIE2_H2D_MAILBOX_0;
const H2D_MAILBOX_1: u32 = pcie::PCIE2_H2D_MAILBOX_1;

impl Msgbuf {
    /// `brcmf_pcie_init_ringbuffers` and `brcmf_pcie_init_scratchbuffers`,
    /// then the BAR0 window on the PCIE2 core with its mailbox interrupt
    /// masked (`brcmf_pcie_request_irq`'s `intr_disable`), then
    /// `brcmf_proto_msgbuf_attach`'s ioctl buffer and receive buffer posts,
    /// then `brcmf_pcie_preinit`'s host-ready doorbell. `pcie2` is the PCIE2
    /// core (its revision picks the mailbox registers).
    pub fn attach<P: Pcie + ?Sized>(
        pcie: &mut P,
        alloc: &mut dyn DmaAllocator,
        shared: Shared,
        pcie2: super::erom::Core,
    ) -> Result<Self, Error> {
        if pcie2.revision >= 64 {
            return Err(Error::Ring(
                "PCIE2 revision 64 and later is not driven here",
            ));
        }
        let mut info = [0u8; RINGINFO_LEN];
        pcie.tcm_read(shared.ring_info_addr, &mut info)?;
        let (max_submissionrings, max_flowrings, max_completionrings) = if shared.version >= 6 {
            (le16(&info, 54), le16(&info, 52), le16(&info, 56))
        } else {
            let submission = le16(&info, 52);
            let flow = submission
                .checked_sub(H2D_COMMON_RINGS as u16)
                .ok_or(Error::Ring("fewer submission rings than the common ones"))?;
            (submission, flow, D2H_COMMON_RINGS)
        };
        if max_flowrings > 512 {
            return Err(Error::Ring("more than 512 flow rings"));
        }
        let width = u32::from(shared.dma_index_bytes);
        let (mut h2d_w, mut h2d_r, mut d2h_w, mut d2h_r, step, mut indices);
        if width == 0 {
            d2h_w = le32(&info, 12);
            d2h_r = le32(&info, 16);
            h2d_w = le32(&info, 4);
            h2d_r = le32(&info, 8);
            step = 4;
            indices = Indices::Tcm;
        } else {
            let bufsz =
                (u32::from(max_submissionrings) + u32::from(max_completionrings)) * width * 2;
            let buffer = alloc
                .allocate(bufsz as usize, 8)
                .map_err(|_| Error::Ring("no DMA memory for the ring indices"))?;
            let mut address = buffer.bus_address();
            step = width;
            h2d_w = 0;
            h2d_r = h2d_w + u32::from(max_submissionrings) * width;
            d2h_w = h2d_r + u32::from(max_submissionrings) * width;
            d2h_r = d2h_w + u32::from(max_completionrings) * width;
            let advances = [
                0,
                u64::from(max_submissionrings) * u64::from(width),
                u64::from(max_submissionrings) * u64::from(width),
                u64::from(max_completionrings) * u64::from(width),
            ];
            for (slot, advance) in advances.iter().enumerate() {
                address += advance;
                let at = RINGINFO_H2D_W_IDX_HOSTADDR + 8 * slot;
                info[at..at + 4].copy_from_slice(&(address as u32).to_le_bytes());
                info[at + 4..at + 8].copy_from_slice(&((address >> 32) as u32).to_le_bytes());
            }
            pcie.tcm_write(shared.ring_info_addr, &info)?;
            indices = Indices::Host(buffer);
        }
        let item_sizes = if shared.version < 7 {
            ITEMSIZE_PRE_V7
        } else {
            ITEMSIZE
        };
        let mut ring_mem = le32(&info, 0);
        let mut rings = Vec::with_capacity(COMMON_RINGS);
        for id in 0..COMMON_RINGS {
            let (depth, item_len) = (MAX_ITEM[id], item_sizes[id]);
            let memory = alloc
                .allocate(usize::from(depth) * usize::from(item_len), 8)
                .map_err(|_| Error::Ring("no DMA memory for a ring"))?;
            let address = memory.bus_address();
            pcie.tcm_write32(ring_mem + RING_MEM_BASE_ADDR_OFFSET, address as u32)?;
            pcie.tcm_write32(
                ring_mem + RING_MEM_BASE_ADDR_OFFSET + 4,
                (address >> 32) as u32,
            )?;
            pcie.tcm_write16(ring_mem + RING_MAX_ITEM_OFFSET, depth)?;
            pcie.tcm_write16(ring_mem + RING_LEN_ITEMS_OFFSET, item_len)?;
            let (w, r) = if id < H2D_COMMON_RINGS {
                let pair = (h2d_w, h2d_r);
                h2d_w += step;
                h2d_r += step;
                pair
            } else {
                let pair = (d2h_w, d2h_r);
                d2h_w += step;
                d2h_r += step;
                pair
            };
            rings.push(Ring {
                depth,
                item_len,
                memory,
                r_ptr: 0,
                w_ptr: 0,
                was_full: false,
                w_idx_addr: w,
                r_idx_addr: r,
            });
            ring_mem += RING_MEM_SZ;
        }
        let flowrings = (0..max_flowrings)
            .map(|_| {
                let slot = FlowSlot {
                    w_idx_addr: h2d_w,
                    r_idx_addr: h2d_r,
                };
                h2d_w += step;
                h2d_r += step;
                slot
            })
            .collect();
        let scratch = Self::scratch(
            pcie,
            alloc,
            shared.address + SHARED_DMA_SCRATCH_ADDR_OFFSET,
            shared.address + SHARED_DMA_SCRATCH_LEN_OFFSET,
            DMA_D2H_SCRATCH_BUF_LEN,
        )?;
        let ringupd = Self::scratch(
            pcie,
            alloc,
            shared.address + SHARED_DMA_RINGUPD_ADDR_OFFSET,
            shared.address + SHARED_DMA_RINGUPD_LEN_OFFSET,
            DMA_D2H_RINGUPD_BUF_LEN,
        )?;
        pcie::select_core(pcie, pcie2)?;
        pcie.reg_write32(MAILBOXMASK, 0)?;
        let ioctbuf = alloc
            .allocate(TX_IOCTL_MAX_MSG_SIZE, 8)
            .map_err(|_| Error::Ring("no DMA memory for the ioctl buffer"))?;
        let rings: [Ring; COMMON_RINGS] =
            rings.try_into().map_err(|_| Error::Ring("ring count"))?;
        // The indices start at zero; brcmf_commonring_config writes none.
        if let Indices::Host(buffer) = &mut indices {
            buffer.bytes_mut().fill(0);
        }
        let mut msgbuf = Self {
            shared,
            pcie2_revision: pcie2.revision,
            rings,
            indices,
            flowrings,
            max_submissionrings,
            max_completionrings,
            _scratch: scratch,
            _ringupd: ringupd,
            ioctbuf,
            rx_pktids: Pktids::new(NR_RX_PKTIDS),
            tx_pktids: Pktids::new(NR_TX_PKTIDS),
            flow: None,
            rxbufpost: 0,
            cur_eventbuf: 0,
            cur_ioctlrespbuf: 0,
            reqid: 0,
            pending: VecDeque::new(),
            console_read: 0,
            console_line: Vec::new(),
        };
        // brcmf_proto_msgbuf_attach: data buffers (10 tries), events, ioctl
        // responses.
        for _ in 0..10 {
            msgbuf.rxbuf_data_fill(pcie, alloc)?;
            if msgbuf.rxbufpost == u32::from(msgbuf.shared.max_rxbufpost) {
                break;
            }
            pcie.delay_us(10_000);
        }
        msgbuf.rxbuf_ctrl_fill(pcie, alloc, true)?;
        msgbuf.rxbuf_ctrl_fill(pcie, alloc, false)?;
        // brcmf_pcie_hostready (interrupts stay masked: polled).
        if msgbuf.shared.flags & pcie::SHARED_HOSTRDY_DB1 != 0 {
            pcie.reg_write32(H2D_MAILBOX_1, 1)?;
        }
        Ok(msgbuf)
    }

    fn scratch<P: Pcie + ?Sized>(
        pcie: &mut P,
        alloc: &mut dyn DmaAllocator,
        addr_at: u32,
        len_at: u32,
        len: u32,
    ) -> Result<DmaBuffer, Error> {
        let buffer = alloc
            .allocate(len as usize, 8)
            .map_err(|_| Error::Ring("no DMA memory for the scratch buffers"))?;
        let address = buffer.bus_address();
        pcie.tcm_write32(addr_at, address as u32)?;
        pcie.tcm_write32(addr_at + 4, (address >> 32) as u32)?;
        pcie.tcm_write32(len_at, len)?;
        Ok(buffer)
    }

    fn update_rptr<P: Pcie + ?Sized>(&mut self, pcie: &mut P, ring: usize) -> Result<(), Error> {
        let at = self.rings[ring].r_idx_addr;
        self.rings[ring].r_ptr = self.indices.read(pcie, at)?;
        Ok(())
    }

    /// `brcmf_commonring_reserve_for_write_multiple`: the first free item
    /// and how many follow it, up to `n`.
    fn reserve<P: Pcie + ?Sized>(
        &mut self,
        pcie: &mut P,
        ring: usize,
        n: u16,
    ) -> Result<Option<(u16, u16)>, Error> {
        let mut retry = true;
        loop {
            let r = &mut self.rings[ring];
            let available = r.available();
            if available > 1 {
                let start = r.w_ptr;
                let mut alloced = n.min(available - 1);
                if alloced + r.w_ptr > r.depth {
                    alloced = r.depth - r.w_ptr;
                }
                r.w_ptr += alloced;
                if r.w_ptr == r.depth {
                    r.w_ptr = 0;
                }
                return Ok(Some((start, alloced)));
            }
            if !retry {
                r.was_full = true;
                return Ok(None);
            }
            retry = false;
            self.update_rptr(pcie, ring)?;
        }
    }

    /// `brcmf_commonring_write_complete`: the write index published, then
    /// the doorbell.
    fn write_complete<P: Pcie + ?Sized>(&mut self, pcie: &mut P, ring: usize) -> Result<(), Error> {
        fence(Ordering::Release);
        let (at, value) = (self.rings[ring].w_idx_addr, self.rings[ring].w_ptr);
        self.indices.write(pcie, at, value)?;
        pcie.reg_write32(H2D_MAILBOX_0, 1)
    }

    /// `brcmf_commonring_write_cancel`.
    fn write_cancel(&mut self, ring: usize, n: u16) {
        let r = &mut self.rings[ring];
        if r.w_ptr == 0 {
            r.w_ptr = r.depth - n;
        } else {
            r.w_ptr -= n;
        }
    }

    /// `brcmf_msgbuf_rxbuf_data_post`.
    fn rxbuf_data_post<P: Pcie + ?Sized>(
        &mut self,
        pcie: &mut P,
        alloc: &mut dyn DmaAllocator,
        count: u32,
    ) -> Result<u32, Error> {
        let Some((start, alloced)) = self.reserve(pcie, RXPOST_SUBMIT, count as u16)? else {
            return Ok(0);
        };
        let mut posted = 0;
        for i in 0..alloced {
            let (pktid, address) = match self.rx_pktids.alloc(alloc, Kind::Data) {
                Ok(id) => id,
                Err(_) => {
                    self.write_cancel(RXPOST_SUBMIT, alloced - i);
                    break;
                }
            };
            let item = self.rings[RXPOST_SUBMIT].item_mut(start + i);
            item[..32].copy_from_slice(&rx_bufpost(pktid, MAX_PKT_SIZE as u16, address));
            posted += 1;
        }
        if posted > 0 {
            self.write_complete(pcie, RXPOST_SUBMIT)?;
        }
        Ok(posted)
    }

    /// `brcmf_msgbuf_rxbuf_data_fill`.
    fn rxbuf_data_fill<P: Pcie + ?Sized>(
        &mut self,
        pcie: &mut P,
        alloc: &mut dyn DmaAllocator,
    ) -> Result<(), Error> {
        let mut fill = u32::from(self.shared.max_rxbufpost).saturating_sub(self.rxbufpost);
        while fill > 0 {
            let posted = self.rxbuf_data_post(pcie, alloc, fill)?;
            if posted == 0 {
                break;
            }
            self.rxbufpost += posted;
            fill -= posted;
        }
        Ok(())
    }

    /// `brcmf_msgbuf_rxbuf_ctrl_post` for event or ioctl response buffers,
    /// up to their eight.
    fn rxbuf_ctrl_fill<P: Pcie + ?Sized>(
        &mut self,
        pcie: &mut P,
        alloc: &mut dyn DmaAllocator,
        event: bool,
    ) -> Result<(), Error> {
        let (max, cur) = if event {
            (MAX_EVENTBUF_POST, self.cur_eventbuf)
        } else {
            (MAX_IOCTLRESPBUF_POST, self.cur_ioctlrespbuf)
        };
        let Some((start, alloced)) = self.reserve(pcie, CONTROL_SUBMIT, (max - cur) as u16)? else {
            return Ok(());
        };
        let mut posted = 0;
        for i in 0..alloced {
            let (pktid, address) = match self.rx_pktids.alloc(alloc, Kind::Control) {
                Ok(id) => id,
                Err(_) => {
                    self.write_cancel(CONTROL_SUBMIT, alloced - i);
                    break;
                }
            };
            let msgtype = if event {
                TYPE_EVENT_BUF_POST
            } else {
                TYPE_IOCTLRESP_BUF_POST
            };
            let item = self.rings[CONTROL_SUBMIT].item_mut(start + i);
            item[..40].copy_from_slice(&rx_ctrl_post(
                msgtype,
                pktid,
                MAX_CTL_PKT_SIZE as u16,
                address,
            ));
            posted += 1;
        }
        if posted > 0 {
            self.write_complete(pcie, CONTROL_SUBMIT)?;
        }
        if event {
            self.cur_eventbuf += posted;
        } else {
            self.cur_ioctlrespbuf += posted;
        }
        Ok(())
    }

    /// `brcmf_msgbuf_tx_ioctl`: request `cmd` on interface `ifidx` with
    /// `data` (cut to the ioctl buffer) and room for `out_len` bytes back.
    /// Returns the transaction ID its response carries.
    pub fn send_ioctl<P: Pcie + ?Sized>(
        &mut self,
        pcie: &mut P,
        ifidx: u8,
        cmd: u32,
        data: &[u8],
        out_len: u16,
    ) -> Result<u16, Error> {
        let Some((start, _)) = self.reserve(pcie, CONTROL_SUBMIT, 1)? else {
            return Err(Error::Ring("the control ring is full"));
        };
        self.reqid = self.reqid.wrapping_add(1);
        let buf_len = usize::from(out_len).min(TX_IOCTL_MAX_MSG_SIZE);
        let bytes = self.ioctbuf.bytes_mut();
        bytes[..buf_len].fill(0);
        let copied = data.len().min(buf_len);
        bytes[..copied].copy_from_slice(&data[..copied]);
        let address = self.ioctbuf.bus_address();
        let request = ioctl_request(ifidx, cmd, self.reqid, buf_len as u16, out_len, address);
        self.rings[CONTROL_SUBMIT].item_mut(start)[..40].copy_from_slice(&request);
        self.write_complete(pcie, CONTROL_SUBMIT)?;
        Ok(self.reqid)
    }

    /// Wait for the ioctl response, polling every 100 us for `timeout_us`
    /// (brcmfmac waits up to 2 s); other messages stay queued.
    pub fn wait_ioctl<P: Pcie + ?Sized>(
        &mut self,
        pcie: &mut P,
        alloc: &mut dyn DmaAllocator,
        timeout_us: u64,
    ) -> Result<(i16, Vec<u8>), Error> {
        let mut waited = 0;
        loop {
            self.poll(pcie, alloc)?;
            if let Some(at) = self
                .pending
                .iter()
                .position(|m| matches!(m, Message::Ioctl { .. }))
            {
                let Some(Message::Ioctl { status, data, .. }) = self.pending.remove(at) else {
                    unreachable!()
                };
                return Ok((status, data));
            }
            if waited >= timeout_us {
                return Err(Error::Firmware("no ioctl response in time"));
            }
            pcie.delay_us(100);
            waited += 100;
        }
    }

    /// The next message the firmware sent, polled for once if none waits.
    pub fn next<P: Pcie + ?Sized>(
        &mut self,
        pcie: &mut P,
        alloc: &mut dyn DmaAllocator,
    ) -> Result<Option<Message>, Error> {
        if self.pending.is_empty() {
            self.poll(pcie, alloc)?;
        }
        Ok(self.pending.pop_front())
    }

    /// `brcmf_pcie_isr_thread` without the interrupt: the mailbox status
    /// cleared, mailbox data answered, then `brcmf_proto_msgbuf_rx_trigger`
    /// over the RX, TX and control completion rings.
    pub fn poll<P: Pcie + ?Sized>(
        &mut self,
        pcie: &mut P,
        alloc: &mut dyn DmaAllocator,
    ) -> Result<(), Error> {
        let status = pcie.reg_read32(MAILBOXINT)?;
        if status == u32::MAX {
            return Err(Error::Access {
                what: "mailbox status (the device is gone)",
                offset: MAILBOXINT,
            });
        }
        if status != 0 {
            pcie.reg_write32(MAILBOXINT, status)?;
            if status & MB_INT_FN0 != 0 {
                self.handle_mb_data(pcie)?;
            }
        }
        for ring in [RX_COMPLETE, TX_COMPLETE, CONTROL_COMPLETE] {
            self.process_ring(pcie, alloc, ring)?;
        }
        Ok(())
    }

    /// `brcmf_pcie_handle_mb_data`.
    fn handle_mb_data<P: Pcie + ?Sized>(&mut self, pcie: &mut P) -> Result<(), Error> {
        let addr = self.shared.dtoh_mb_data_addr;
        let data = pcie.tcm_read32(addr)?;
        if data == 0 {
            return Ok(());
        }
        pcie.tcm_write32(addr, 0)?;
        if data & D2H_DEV_DS_ENTER_REQ != 0 {
            self.send_mb_data(pcie, H2D_HOST_DS_ACK)?;
        }
        if data & D2H_DEV_FWHALT != 0 {
            return Err(Error::Firmware("the firmware halted (it crashed)"));
        }
        Ok(())
    }

    /// `brcmf_pcie_send_mb_data`.
    fn send_mb_data<P: Pcie + ?Sized>(&mut self, pcie: &mut P, data: u32) -> Result<(), Error> {
        let addr = self.shared.htod_mb_data_addr;
        let mut tries = 0;
        while pcie.tcm_read32(addr)? != 0 {
            pcie.delay_us(10_000);
            tries += 1;
            if tries > 100 {
                return Err(Error::Firmware("a mailbox transaction stayed pending"));
            }
        }
        pcie.tcm_write32(addr, data)?;
        pcie.config_write32(pcie::CFG_SBMBX, 1)?;
        if self.pcie2_revision <= 13 {
            pcie.config_write32(pcie::CFG_SBMBX, 1)?;
        }
        Ok(())
    }

    /// `brcmf_msgbuf_process_rx` on one completion ring.
    fn process_ring<P: Pcie + ?Sized>(
        &mut self,
        pcie: &mut P,
        alloc: &mut dyn DmaAllocator,
        ring: usize,
    ) -> Result<(), Error> {
        loop {
            // brcmf_commonring_get_read_ptr
            let at = self.rings[ring].w_idx_addr;
            let w_ptr = self.indices.read(pcie, at)?;
            let r = &mut self.rings[ring];
            if w_ptr >= r.depth {
                return Err(Error::Ring("the firmware wrote a ring index past the ring"));
            }
            r.w_ptr = w_ptr;
            let count = if r.w_ptr >= r.r_ptr {
                r.w_ptr - r.r_ptr
            } else {
                r.depth - r.r_ptr
            };
            if count == 0 {
                return Ok(());
            }
            fence(Ordering::Acquire);
            let mut processed = 0;
            for n in 0..count {
                let r = &self.rings[ring];
                let start = usize::from(r.r_ptr + n) * usize::from(r.item_len);
                let offset = self.shared.rx_dataoffset as usize;
                let end = start + usize::from(r.item_len);
                let item = r
                    .memory
                    .bytes()
                    .get(start + offset..end)
                    .map(<[u8]>::to_vec)
                    .unwrap_or_default();
                self.process_message(pcie, alloc, &item)?;
                processed += 1;
                if processed == UPDATE_RX_PTR_THRS {
                    self.read_complete(pcie, ring, processed)?;
                    processed = 0;
                }
            }
            if processed > 0 {
                self.read_complete(pcie, ring, processed)?;
            }
            if self.rings[ring].r_ptr != 0 {
                return Ok(());
            }
        }
    }

    /// `brcmf_commonring_read_complete`.
    fn read_complete<P: Pcie + ?Sized>(
        &mut self,
        pcie: &mut P,
        ring: usize,
        n: u16,
    ) -> Result<(), Error> {
        let r = &mut self.rings[ring];
        r.r_ptr += n;
        if r.r_ptr == r.depth {
            r.r_ptr = 0;
        }
        let (at, value) = (r.r_idx_addr, r.r_ptr);
        self.indices.write(pcie, at, value)
    }

    /// `brcmf_msgbuf_process_msgtype`.
    fn process_message<P: Pcie + ?Sized>(
        &mut self,
        pcie: &mut P,
        alloc: &mut dyn DmaAllocator,
        item: &[u8],
    ) -> Result<(), Error> {
        if item.len() < 12 {
            return Ok(());
        }
        let (msgtype, ifidx, request_id) = (item[0], item[1], le32(item, 4));
        let status = le16(item, 8);
        let flow_ring_id = le16(item, 10);
        let offset = self.shared.rx_dataoffset as usize;
        match msgtype {
            TYPE_GEN_STATUS | TYPE_RING_STATUS => {
                if status != 0 {
                    self.pending.push_back(Message::Report(alloc::format!(
                        "the firmware reported {} error {} (ring {flow_ring_id})",
                        if msgtype == TYPE_GEN_STATUS {
                            "a general"
                        } else {
                            "a ring"
                        },
                        status as i16
                    )));
                }
            }
            TYPE_FLOW_RING_CREATE_CMPLT => {
                // brcmf_msgbuf_process_flow_ring_create_response
                if flow_ring_id == FLOWRING_IDSTART
                    && let Some(flow) = self.flow.as_mut()
                {
                    if status == 0 {
                        flow.open = true;
                    } else {
                        flow.created = false;
                    }
                }
                self.pending.push_back(Message::FlowRingCreated {
                    flow_ring_id,
                    status,
                });
            }
            TYPE_FLOW_RING_DELETE_CMPLT => self.pending.push_back(Message::FlowRingDeleted {
                flow_ring_id,
                status,
            }),
            TYPE_IOCTLPTR_REQ_ACK => {}
            TYPE_IOCTL_CMPLT if item.len() >= 20 => {
                let resp_len = le16(item, 12);
                let trans_id = le16(item, 14);
                let cmd = le32(item, 16);
                let data = self
                    .rx_pktids
                    .take(request_id, 0, usize::from(resp_len))
                    .unwrap_or_default();
                self.pending.push_back(Message::Ioctl {
                    status: status as i16,
                    trans_id,
                    cmd,
                    data,
                });
                self.cur_ioctlrespbuf = self.cur_ioctlrespbuf.saturating_sub(1);
                self.rxbuf_ctrl_fill(pcie, alloc, false)?;
            }
            TYPE_WL_EVENT if item.len() >= 14 => {
                let len = le16(item, 12);
                self.cur_eventbuf = self.cur_eventbuf.saturating_sub(1);
                self.rxbuf_ctrl_fill(pcie, alloc, true)?;
                if let Some(frame) = self.rx_pktids.take(request_id, offset, usize::from(len)) {
                    self.pending.push_back(Message::Event { ifidx, frame });
                }
            }
            TYPE_TX_STATUS => {
                // brcmf_msgbuf_process_txstatus: the ID posted was pktid + 1.
                let pktid = request_id.wrapping_sub(1);
                if self.tx_pktids.held(pktid) {
                    self.tx_pktids.take(pktid, 0, 0);
                    self.pending.push_back(Message::TxStatus {
                        pktid,
                        flow_ring_id,
                        status: if item.len() >= 16 { le16(item, 14) } else { 0 },
                    });
                }
            }
            TYPE_RX_CMPLT if item.len() >= 20 => {
                // brcmf_msgbuf_update_rxbufpost_count
                self.rxbufpost = self.rxbufpost.saturating_sub(1);
                if self.rxbufpost
                    <= u32::from(self.shared.max_rxbufpost).saturating_sub(RXBUFPOST_THRESHOLD)
                {
                    self.rxbuf_data_fill(pcie, alloc)?;
                }
                let data_len = le16(item, 14);
                let data_offset = le16(item, 16);
                let flags = le16(item, 18);
                let skip = if data_offset != 0 {
                    usize::from(data_offset)
                } else {
                    offset
                };
                if let Some(frame) = self.rx_pktids.take(request_id, skip, usize::from(data_len))
                    && flags & PKT_FLAGS_FRAME_MASK != PKT_FLAGS_FRAME_802_11
                {
                    self.pending.push_back(Message::Frame { ifidx, frame });
                }
            }
            other => self.pending.push_back(Message::Report(alloc::format!(
                "unsupported msgtype {other}"
            ))),
        }
        Ok(())
    }

    /// `brcmf_pcie_bus_console_read`: whole lines the firmware's console
    /// printed since the last call.
    pub fn console_lines<P: Pcie + ?Sized>(&mut self, pcie: &mut P) -> Result<Vec<String>, Error> {
        let console = self.shared.console;
        let mut lines = Vec::new();
        if console.base == 0 || console.size == 0 {
            return Ok(lines);
        }
        let newidx = pcie.tcm_read32(console.base + 16)?;
        if newidx >= console.size {
            return Ok(lines);
        }
        while newidx != self.console_read {
            let ch = pcie.tcm_read8(console.buffer + self.console_read)?;
            self.console_read += 1;
            if self.console_read == console.size {
                self.console_read = 0;
            }
            if ch == b'\r' {
                continue;
            }
            if ch == b'\n' || self.console_line.len() == 254 {
                if ch != b'\n' {
                    self.console_line.push(ch);
                }
                lines.push(String::from_utf8_lossy(&self.console_line).into_owned());
                self.console_line.clear();
            } else {
                self.console_line.push(ch);
            }
        }
        Ok(lines)
    }
}

impl Msgbuf {
    /// `brcmf_msgbuf_flowring_create_worker` for the station's flow: its
    /// ring allocated with both indices zeroed, then the create request on
    /// the control ring. The flow opens on its completion
    /// ([`Message::FlowRingCreated`]).
    pub fn create_flowring<P: Pcie + ?Sized>(
        &mut self,
        pcie: &mut P,
        alloc: &mut dyn DmaAllocator,
        ifidx: u8,
        da: [u8; 6],
        sa: [u8; 6],
    ) -> Result<(), Error> {
        if self.flow.as_ref().is_some_and(|flow| flow.created) {
            return Ok(());
        }
        let slot = *self
            .flowrings
            .first()
            .ok_or(Error::Ring("the firmware offers no flow rings"))?;
        // A deleted flow's memory is used again.
        let memory = match self.flow.take() {
            Some(flow) => flow.ring.memory,
            None => alloc
                .allocate(
                    usize::from(TXFLOWRING_MAX_ITEM) * usize::from(TXFLOWRING_ITEMSIZE),
                    8,
                )
                .map_err(|_| Error::Ring("no DMA memory for a flow ring"))?,
        };
        let address = memory.bus_address();
        let ring = Ring {
            depth: TXFLOWRING_MAX_ITEM,
            item_len: TXFLOWRING_ITEMSIZE,
            memory,
            r_ptr: 0,
            w_ptr: 0,
            was_full: false,
            w_idx_addr: slot.w_idx_addr,
            r_idx_addr: slot.r_idx_addr,
        };
        // brcmf_commonring_config with the callbacks registered.
        self.indices.write(pcie, slot.r_idx_addr, 0)?;
        self.indices.write(pcie, slot.w_idx_addr, 0)?;
        self.flow = Some(Flow {
            ring,
            open: false,
            created: true,
        });
        let Some((start, _)) = self.reserve(pcie, CONTROL_SUBMIT, 1)? else {
            self.flow = None;
            return Err(Error::Ring("the control ring is full"));
        };
        let request = flowring_create(ifidx, da, sa, PRIO2FIFO[0], FLOWRING_IDSTART, address);
        self.rings[CONTROL_SUBMIT].item_mut(start)[..40].copy_from_slice(&request);
        self.write_complete(pcie, CONTROL_SUBMIT)
    }

    /// `brcmf_msgbuf_txflow` for one 802.3 frame on the open flow: the frame
    /// copied into a TX buffer, its body's address and Ethernet header in a
    /// TX post, the flow's write index and doorbell. Returns the packet ID
    /// its TX status names.
    pub fn transmit<P: Pcie + ?Sized>(
        &mut self,
        pcie: &mut P,
        alloc: &mut dyn DmaAllocator,
        ifidx: u8,
        frame: &[u8],
    ) -> Result<u32, Error> {
        if frame.len() < ETH_HLEN || frame.len() > MAX_PKT_SIZE {
            return Err(Error::Ring("a frame shorter than its header or too long"));
        }
        if !self.flow.as_ref().is_some_and(|flow| flow.open) {
            return Err(Error::Ring("the TX flow ring is not open"));
        }
        let (pktid, address) = self.tx_pktids.alloc(alloc, Kind::Tx)?;
        if let Some(buffer) = self.tx_pktids.buffer_mut(pktid) {
            buffer.bytes_mut()[..frame.len()].copy_from_slice(frame);
        }
        // reserve_for_write on the flow ring, with one read-index refresh.
        let mut start = None;
        for retry in [false, true] {
            let Some(flow) = self.flow.as_mut() else {
                break;
            };
            let available = flow.ring.available();
            if available > 1 {
                start = Some(flow.ring.w_ptr);
                flow.ring.w_ptr += 1;
                if flow.ring.w_ptr == flow.ring.depth {
                    flow.ring.w_ptr = 0;
                }
                break;
            }
            if retry {
                break;
            }
            let at = flow.ring.r_idx_addr;
            let r_ptr = self.indices.read(pcie, at)?;
            if let Some(flow) = self.flow.as_mut() {
                flow.ring.r_ptr = r_ptr;
            }
        }
        let (Some(start), Some(flow)) = (start, self.flow.as_mut()) else {
            self.tx_pktids.take(pktid, 0, 0);
            return Err(Error::Ring("the TX flow ring is full"));
        };
        let post = tx_post(
            ifidx,
            pktid + 1,
            frame[..ETH_HLEN].try_into().unwrap_or([0; ETH_HLEN]),
            0,
            address + ETH_HLEN as u64,
            (frame.len() - ETH_HLEN) as u16,
        );
        flow.ring.item_mut(start)[..48].copy_from_slice(&post);
        fence(Ordering::Release);
        let (at, value) = (flow.ring.w_idx_addr, flow.ring.w_ptr);
        self.indices.write(pcie, at, value)?;
        pcie.reg_write32(H2D_MAILBOX_0, 1)?;
        Ok(pktid)
    }

    /// `brcmf_msgbuf_delete_flowring`: the flow closed at once, and the
    /// firmware asked to delete it. Its memory stays for the next flow.
    pub fn delete_flowring<P: Pcie + ?Sized>(
        &mut self,
        pcie: &mut P,
        ifidx: u8,
    ) -> Result<(), Error> {
        let Some(flow) = self.flow.as_mut() else {
            return Ok(());
        };
        let was_created = flow.created;
        flow.open = false;
        flow.created = false;
        if !was_created {
            return Ok(());
        }
        let Some((start, _)) = self.reserve(pcie, CONTROL_SUBMIT, 1)? else {
            return Err(Error::Ring("the control ring is full"));
        };
        let mut request = [0u8; 40];
        request[0] = TYPE_FLOW_RING_DELETE;
        request[1] = ifidx;
        request[8..10].copy_from_slice(&FLOWRING_IDSTART.to_le_bytes());
        self.rings[CONTROL_SUBMIT].item_mut(start)[..40].copy_from_slice(&request);
        self.write_complete(pcie, CONTROL_SUBMIT)
    }

    /// The TX flow ring's item `index`.
    pub fn flow_item(&self, index: u16) -> Option<Vec<u8>> {
        let ring = &self.flow.as_ref()?.ring;
        let at = usize::from(index) * usize::from(ring.item_len);
        Some(ring.memory.bytes()[at..at + usize::from(ring.item_len)].to_vec())
    }
}

/// `struct msgbuf_tx_flowring_create_req` (40 bytes).
pub fn flowring_create(
    ifidx: u8,
    da: [u8; 6],
    sa: [u8; 6],
    tid: u8,
    flow_ring_id: u16,
    address: u64,
) -> [u8; 40] {
    let mut b = [0u8; 40];
    b[0] = TYPE_FLOW_RING_CREATE;
    b[1] = ifidx;
    b[8..14].copy_from_slice(&da);
    b[14..20].copy_from_slice(&sa);
    b[20] = tid;
    b[22..24].copy_from_slice(&flow_ring_id.to_le_bytes());
    b[28..30].copy_from_slice(&TXFLOWRING_MAX_ITEM.to_le_bytes());
    b[30..32].copy_from_slice(&TXFLOWRING_ITEMSIZE.to_le_bytes());
    b[32..36].copy_from_slice(&(address as u32).to_le_bytes());
    b[36..40].copy_from_slice(&((address >> 32) as u32).to_le_bytes());
    b
}

/// `struct msgbuf_tx_msghdr` (48 bytes).
pub fn tx_post(
    ifidx: u8,
    request_id: u32,
    header: [u8; 14],
    priority: u8,
    data_address: u64,
    data_len: u16,
) -> [u8; 48] {
    let mut b = [0u8; 48];
    b[0] = TYPE_TX_POST;
    b[1] = ifidx;
    b[4..8].copy_from_slice(&request_id.to_le_bytes());
    b[8..22].copy_from_slice(&header);
    b[22] = PKT_FLAGS_FRAME_802_3 | (priority & 0x07) << PKT_FLAGS_PRIO_SHIFT;
    b[23] = 1;
    b[32..36].copy_from_slice(&(data_address as u32).to_le_bytes());
    b[36..40].copy_from_slice(&((data_address >> 32) as u32).to_le_bytes());
    b[42..44].copy_from_slice(&data_len.to_le_bytes());
    b
}

/// `struct msgbuf_rx_bufpost` (32 bytes).
pub fn rx_bufpost(pktid: u32, len: u16, address: u64) -> [u8; 32] {
    let mut b = [0u8; 32];
    b[0] = TYPE_RXBUF_POST;
    b[4..8].copy_from_slice(&pktid.to_le_bytes());
    b[10..12].copy_from_slice(&len.to_le_bytes());
    b[24..28].copy_from_slice(&(address as u32).to_le_bytes());
    b[28..32].copy_from_slice(&((address >> 32) as u32).to_le_bytes());
    b
}

/// `struct msgbuf_rx_ioctl_resp_or_event` (40 bytes).
pub fn rx_ctrl_post(msgtype: u8, pktid: u32, len: u16, address: u64) -> [u8; 40] {
    let mut b = [0u8; 40];
    b[0] = msgtype;
    b[4..8].copy_from_slice(&pktid.to_le_bytes());
    b[8..10].copy_from_slice(&len.to_le_bytes());
    b[16..20].copy_from_slice(&(address as u32).to_le_bytes());
    b[20..24].copy_from_slice(&((address >> 32) as u32).to_le_bytes());
    b
}

/// `struct msgbuf_ioctl_req_hdr` (40 bytes).
pub fn ioctl_request(
    ifidx: u8,
    cmd: u32,
    trans_id: u16,
    input_len: u16,
    output_len: u16,
    address: u64,
) -> [u8; 40] {
    let mut b = [0u8; 40];
    b[0] = TYPE_IOCTLPTR_REQ;
    b[1] = ifidx;
    b[4..8].copy_from_slice(&IOCTL_REQ_PKTID.to_le_bytes());
    b[8..12].copy_from_slice(&cmd.to_le_bytes());
    b[12..14].copy_from_slice(&trans_id.to_le_bytes());
    b[14..16].copy_from_slice(&input_len.to_le_bytes());
    b[16..18].copy_from_slice(&output_len.to_le_bytes());
    b[24..28].copy_from_slice(&(address as u32).to_le_bytes());
    b[28..32].copy_from_slice(&((address >> 32) as u32).to_le_bytes());
    b
}

impl Msgbuf {
    /// Release-free view for tests and the data path: the ring's item bytes.
    pub fn ring_item(&self, ring: usize, index: u16) -> Vec<u8> {
        let r = &self.rings[ring];
        let at = usize::from(index) * usize::from(r.item_len);
        r.memory.bytes()[at..at + usize::from(r.item_len)].to_vec()
    }

    /// The number of data receive buffers posted.
    pub fn rx_posted(&self) -> u32 {
        self.rxbufpost
    }

    /// Event and ioctl response buffers posted.
    pub fn ctrl_posted(&self) -> (u32, u32) {
        (self.cur_eventbuf, self.cur_ioctlrespbuf)
    }
}

#[cfg(test)]
pub(crate) mod tests;
