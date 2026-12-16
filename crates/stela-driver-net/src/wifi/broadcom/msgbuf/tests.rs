use super::*;
use crate::bus::dma::TestRegion;
use crate::wifi::broadcom::pcie::tests::{Device, Firmware, Op, PCIE2, RAMBASE};
use alloc::boxed::Box;

pub const S: u32 = RAMBASE + 0x9_0000;
pub const RING_INFO: u32 = S + 0x100;
pub const RING_MEM: u32 = S + 0x200;
pub const H2D_W: u32 = S + 0x300;
pub const H2D_R: u32 = S + 0x380;
pub const D2H_W: u32 = S + 0x400;
pub const D2H_R: u32 = S + 0x440;
pub const HTOD_MB: u32 = S + 0xC0;
pub const DTOH_MB: u32 = S + 0xC4;
pub const CONSOLE: u32 = S + 0x80;
pub const CONSOLE_BUF: u32 = RAMBASE + 0x1000;
pub const MAX_FLOWRINGS: u16 = 40;

/// The firmware's shared area for protocol 7 with indices in TCM, the ring
/// info it points at, and its console.
pub fn shared(dev: &mut Device, flags: u32) -> Shared {
    dev.put32(RING_INFO, RING_MEM);
    dev.put32(RING_INFO + 4, H2D_W);
    dev.put32(RING_INFO + 8, H2D_R);
    dev.put32(RING_INFO + 12, D2H_W);
    dev.put32(RING_INFO + 16, D2H_R);
    let counts = [MAX_FLOWRINGS, MAX_FLOWRINGS + 2, 3];
    for (i, count) in counts.iter().enumerate() {
        let at = (RING_INFO + 52) as usize + 2 * i;
        dev.tcm[at..at + 2].copy_from_slice(&count.to_le_bytes());
    }
    dev.put32(CONSOLE + 8, CONSOLE_BUF);
    dev.put32(CONSOLE + 12, 64);
    Shared {
        address: S,
        flags,
        version: (flags & 0xff) as u8,
        dma_index_bytes: if flags & pcie::SHARED_DMA_INDEX == 0 {
            0
        } else if flags & pcie::SHARED_DMA_2B_IDX != 0 {
            2
        } else {
            4
        },
        max_rxbufpost: 255,
        rx_dataoffset: 0,
        htod_mb_data_addr: HTOD_MB,
        dtoh_mb_data_addr: DTOH_MB,
        ring_info_addr: RING_INFO,
        console: pcie::Console {
            base: CONSOLE,
            buffer: CONSOLE_BUF,
            size: 64,
        },
    }
}

/// Host memory at a bus address, as the device reaches it (the test
/// region is identity-mapped).
///
/// # Safety
/// `address..address + len` is inside a live test region.
pub unsafe fn host<'a>(address: u64, len: usize) -> &'a mut [u8] {
    // SAFETY: the caller's contract.
    unsafe { core::slice::from_raw_parts_mut(address as *mut u8, len) }
}

fn addr64(item: &[u8], at: usize) -> u64 {
    u64::from(le32(item, at)) | u64::from(le32(item, at + 4)) << 32
}

fn ring_address(dev: &Device, ring: u32) -> u64 {
    let at = RING_MEM + 16 * ring + 8;
    u64::from(dev.get32(at)) | u64::from(dev.get32(at + 4)) << 32
}

fn tcm16(dev: &Device, at: u32) -> u16 {
    u16::from_le_bytes([dev.tcm[at as usize], dev.tcm[at as usize + 1]])
}
fn set_tcm16(dev: &mut Device, at: u32, value: u16) {
    dev.tcm[at as usize..at as usize + 2].copy_from_slice(&value.to_le_bytes());
}

/// Firmware that reads the control submit ring (indices in TCM): it keeps
/// the ioctl response and event buffers posted to it, answers each ioctl
/// with `answer(cmd, input)` in an ioctl response buffer, and sends the
/// events and frames queued in `to_send` once asked.
pub struct Model {
    pub read: u16,
    pub resp_bufs: VecDeque<(u32, u64)>,
    pub event_bufs: VecDeque<(u32, u64)>,
    pub data_bufs: VecDeque<(u32, u64)>,
    pub data_read: u16,
    pub control_written: u16,
    pub rx_written: u16,
    pub requests: Vec<(u8, u32, u16, Vec<u8>)>,
    pub answer: fn(u32, &[u8]) -> (i16, Vec<u8>),
    pub events: VecDeque<Vec<u8>>,
    pub frames: VecDeque<(Vec<u8>, u16)>,
    pub tx_written: u16,
    pub flow: Option<(u64, u16)>,
    pub sent: Vec<(u32, Vec<u8>)>,
}

impl Model {
    pub fn new(answer: fn(u32, &[u8]) -> (i16, Vec<u8>)) -> Self {
        Self {
            read: 0,
            resp_bufs: VecDeque::new(),
            event_bufs: VecDeque::new(),
            data_bufs: VecDeque::new(),
            data_read: 0,
            control_written: 0,
            rx_written: 0,
            requests: Vec::new(),
            answer,
            events: VecDeque::new(),
            frames: VecDeque::new(),
            tx_written: 0,
            flow: None,
            sent: Vec::new(),
        }
    }

    fn complete(&mut self, dev: &mut Device, ring: u32, item: &[u8]) {
        let (written, depth, size) = match ring {
            2 => (&mut self.control_written, 64u16, 24usize),
            3 => (&mut self.tx_written, 1024, 24),
            _ => (&mut self.rx_written, 1024, 40),
        };
        let base = ring_address(dev, ring);
        // SAFETY: the ring's memory is the host's live DMA buffer.
        let slot = unsafe { host(base + (usize::from(*written) * size) as u64, size) };
        slot.fill(0);
        slot[..item.len()].copy_from_slice(item);
        *written = (*written + 1) % depth;
        let w = *written;
        set_tcm16(dev, D2H_W + 4 * (ring - 2), w);
        let old = *dev.bp.get(&(PCIE2.base + 0x48)).unwrap_or(&0);
        dev.bp.insert(PCIE2.base + 0x48, old | 0x10000);
    }
}

impl Firmware for Model {
    fn step(&mut self, dev: &mut Device) {
        // RX buffer posts.
        let w = tcm16(dev, H2D_W + 4);
        let base = ring_address(dev, 1);
        while self.data_read != w {
            // SAFETY: the RX post ring's memory.
            let item = unsafe { host(base + u64::from(self.data_read) * 32, 32) };
            let address = u64::from(le32(item, 24)) | u64::from(le32(item, 28)) << 32;
            self.data_bufs.push_back((le32(item, 4), address));
            self.data_read = (self.data_read + 1) % 1024;
        }
        set_tcm16(dev, H2D_R + 4, self.data_read);
        // Control submissions.
        let w = tcm16(dev, H2D_W);
        let base = ring_address(dev, 0);
        while self.read != w {
            // SAFETY: the control submit ring's memory.
            let item = unsafe { host(base + u64::from(self.read) * 40, 40) }.to_vec();
            self.read = (self.read + 1) % 64;
            let pktid = le32(&item, 4);
            match item[0] {
                TYPE_IOCTLRESP_BUF_POST => self.resp_bufs.push_back((pktid, addr64(&item, 16))),
                TYPE_EVENT_BUF_POST => self.event_bufs.push_back((pktid, addr64(&item, 16))),
                TYPE_IOCTLPTR_REQ => {
                    let cmd = le32(&item, 8);
                    let trans_id = le16(&item, 12);
                    let input_len = le16(&item, 14);
                    let address = addr64(&item, 24);
                    // SAFETY: the host's ioctl buffer.
                    let input = unsafe { host(address, usize::from(input_len)) }.to_vec();
                    self.requests.push((item[1], cmd, trans_id, input.clone()));
                    let (status, data) = (self.answer)(cmd, &input);
                    let (resp_id, resp_addr) = self.resp_bufs.pop_front().unwrap();
                    // SAFETY: a posted ioctl response buffer.
                    unsafe { host(resp_addr, data.len()) }.copy_from_slice(&data);
                    let mut done = [0u8; 24];
                    done[0] = TYPE_IOCTL_CMPLT;
                    done[1] = item[1];
                    done[4..8].copy_from_slice(&resp_id.to_le_bytes());
                    done[8..10].copy_from_slice(&(status as u16).to_le_bytes());
                    done[12..14].copy_from_slice(&(data.len() as u16).to_le_bytes());
                    done[14..16].copy_from_slice(&trans_id.to_le_bytes());
                    done[16..20].copy_from_slice(&cmd.to_le_bytes());
                    self.complete(dev, 2, &done);
                }
                TYPE_FLOW_RING_CREATE => {
                    let id = le16(&item, 22);
                    self.flow = Some((addr64(&item, 32), 0));
                    let mut done = [0u8; 24];
                    done[0] = TYPE_FLOW_RING_CREATE_CMPLT;
                    done[10..12].copy_from_slice(&id.to_le_bytes());
                    self.complete(dev, 2, &done);
                }
                TYPE_FLOW_RING_DELETE => {
                    let id = le16(&item, 8);
                    self.flow = None;
                    let mut done = [0u8; 24];
                    done[0] = TYPE_FLOW_RING_DELETE_CMPLT;
                    done[10..12].copy_from_slice(&id.to_le_bytes());
                    self.complete(dev, 2, &done);
                }
                other => panic!("unexpected control message {other}"),
            }
        }
        set_tcm16(dev, H2D_R, self.read);
        // The TX flow ring (flow 0, after the two common H2D rings).
        if let Some((base, mut read)) = self.flow {
            let w = tcm16(dev, H2D_W + 8);
            while read != w {
                // SAFETY: the flow ring's memory.
                let item = unsafe { host(base + u64::from(read) * 48, 48) }.to_vec();
                read = (read + 1) % 512;
                let len = usize::from(le16(&item, 42));
                // SAFETY: the posted frame body.
                let body = unsafe { host(addr64(&item, 32), len) }.to_vec();
                let mut frame = item[8..22].to_vec();
                frame.extend_from_slice(&body);
                self.sent.push((le32(&item, 4), frame));
                let mut done = [0u8; 24];
                done[0] = TYPE_TX_STATUS;
                done[4..8].copy_from_slice(&item[4..8]);
                done[10..12].copy_from_slice(&2u16.to_le_bytes());
                self.complete(dev, 3, &done);
            }
            set_tcm16(dev, H2D_R + 8, read);
            self.flow = Some((base, read));
        }
        while let Some(event) = self.events.pop_front() {
            let (id, address) = self.event_bufs.pop_front().unwrap();
            // SAFETY: a posted event buffer.
            unsafe { host(address, event.len()) }.copy_from_slice(&event);
            let mut done = [0u8; 24];
            done[0] = TYPE_WL_EVENT;
            done[4..8].copy_from_slice(&id.to_le_bytes());
            done[12..14].copy_from_slice(&(event.len() as u16).to_le_bytes());
            self.complete(dev, 2, &done);
        }
        while let Some((frame, flags)) = self.frames.pop_front() {
            let (id, address) = self.data_bufs.pop_front().unwrap();
            // SAFETY: a posted data buffer; the frame goes 4 bytes in.
            unsafe { host(address + 4, frame.len()) }.copy_from_slice(&frame);
            let mut done = [0u8; 40];
            done[0] = TYPE_RX_CMPLT;
            done[4..8].copy_from_slice(&id.to_le_bytes());
            done[14..16].copy_from_slice(&(frame.len() as u16).to_le_bytes());
            done[16..18].copy_from_slice(&4u16.to_le_bytes());
            done[18..20].copy_from_slice(&flags.to_le_bytes());
            self.complete(dev, 4, &done);
        }
    }
}

pub fn echo(cmd: u32, input: &[u8]) -> (i16, Vec<u8>) {
    match cmd {
        // An error for command 99.
        99 => (-23, Vec::new()),
        _ => {
            let mut out = input.to_vec();
            out.reverse();
            (0, out)
        }
    }
}

pub fn attached(flags: u32) -> (Device, TestRegion, Msgbuf) {
    let mut dev = Device::new();
    let shared = shared(&mut dev, flags);
    let mut dma = TestRegion::new(4 << 20);
    let msgbuf = Msgbuf::attach(&mut dev, &mut *dma, shared, PCIE2).unwrap();
    (dev, dma, msgbuf)
}

#[test]
fn the_messages_are_brcmfmacs_structs_byte_for_byte() {
    assert_eq!(
        ioctl_request(0, 262, 7, 6, 6, 0x1_2345_6780),
        [
            0x09, 0, 0, 0, 0xFE, 0xFF, 0, 0, // common header, BRCMF_IOCTL_REQ_PKTID
            0x06, 0x01, 0, 0, // cmd 262
            7, 0, 6, 0, 6, 0, // trans_id, input_buf_len, output_buf_len
            0, 0, 0, 0, 0, 0, // rsvd0[3]
            0x80, 0x67, 0x45, 0x23, 0x01, 0, 0, 0, // req_buf_addr low, high
            0, 0, 0, 0, 0, 0, 0, 0, // rsvd1[2]
        ]
    );
    assert_eq!(
        rx_bufpost(3, 2048, 0xAABB_CC00),
        [
            0x11, 0, 0, 0, 3, 0, 0, 0, // header
            0, 0, 0x00, 0x08, 0, 0, 0, 0, // metadata_buf_len, data_buf_len, rsvd0
            0, 0, 0, 0, 0, 0, 0, 0, // metadata_buf_addr
            0x00, 0xCC, 0xBB, 0xAA, 0, 0, 0, 0, // data_buf_addr
        ]
    );
    assert_eq!(
        rx_ctrl_post(TYPE_EVENT_BUF_POST, 256, 8192, 0x10_0000),
        [
            0x0D, 0, 0, 0, 0, 1, 0, 0, // header
            0x00, 0x20, 0, 0, 0, 0, 0, 0, // host_buf_len, rsvd0[3]
            0, 0, 0x10, 0, 0, 0, 0, 0, // host_buf_addr
            0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, // rsvd1[4]
        ]
    );
}

#[test]
fn attach_programs_the_rings_scratch_buffers_and_posts_as_brcmfmac_does() {
    let (dev, _dma, msgbuf) = attached(7 | pcie::SHARED_HOSTRDY_DB1);
    let writes: Vec<Op> = dev
        .ops
        .iter()
        .filter(|op| !matches!(op, Op::TcmR(_) | Op::CfgR(_)))
        .cloned()
        .collect();
    let mut expected = Vec::new();
    let sizes = [(64, 40), (1024, 32), (64, 24), (1024, 24), (1024, 40)];
    for (i, (depth, size)) in sizes.iter().enumerate() {
        let mem = RING_MEM + 16 * i as u32;
        let address = msgbuf.rings[i].bus_address();
        expected.push(Op::TcmW32(mem + 8, address as u32));
        expected.push(Op::TcmW32(mem + 12, (address >> 32) as u32));
        expected.push(Op::TcmW16(mem + 4, *depth));
        expected.push(Op::TcmW16(mem + 6, *size));
    }
    // The scratch and ring-update buffers (their addresses checked below).
    let scratch = u64::from(dev.get32(S + 56)) | u64::from(dev.get32(S + 60)) << 32;
    let ringupd = u64::from(dev.get32(S + 68)) | u64::from(dev.get32(S + 72)) << 32;
    expected.extend([
        Op::TcmW32(S + 56, scratch as u32),
        Op::TcmW32(S + 60, (scratch >> 32) as u32),
        Op::TcmW32(S + 52, 8),
        Op::TcmW32(S + 68, ringupd as u32),
        Op::TcmW32(S + 72, (ringupd >> 32) as u32),
        Op::TcmW32(S + 64, 1024),
        // select_core(PCIE2), the mailbox interrupt masked.
        Op::CfgW(0x80, PCIE2.base),
        Op::RegW(PCIE2.base + 0x4C, 0),
        // 255 data buffers in one go, then 8 event and 8 ioctl buffers.
        Op::TcmW16(H2D_W + 4, 255),
        Op::RegW(PCIE2.base + 0x140, 1),
        Op::TcmW16(H2D_W, 8),
        Op::RegW(PCIE2.base + 0x140, 1),
        Op::TcmW16(H2D_W, 16),
        Op::RegW(PCIE2.base + 0x140, 1),
        // Host ready.
        Op::RegW(PCIE2.base + 0x144, 1),
    ]);
    assert_eq!(writes, expected);
    assert_ne!(scratch, ringupd);
    // Index slots: H2D common rings, then D2H, 4 bytes apart in TCM; the
    // flow rings follow the H2D ones.
    let idx: Vec<_> = msgbuf
        .rings
        .iter()
        .map(|r| (r.w_idx_addr, r.r_idx_addr))
        .collect();
    assert_eq!(
        idx,
        [
            (H2D_W, H2D_R),
            (H2D_W + 4, H2D_R + 4),
            (D2H_W, D2H_R),
            (D2H_W + 4, D2H_R + 4),
            (D2H_W + 8, D2H_R + 8),
        ]
    );
    assert_eq!(msgbuf.flowrings.len(), usize::from(MAX_FLOWRINGS));
    assert_eq!(
        msgbuf.flowrings[0],
        FlowSlot {
            w_idx_addr: H2D_W + 8,
            r_idx_addr: H2D_R + 8
        }
    );
    // Posted items: packet IDs count from 1 through data, events, ioctl.
    for i in 0..255u16 {
        let item = msgbuf.ring_item(RXPOST_SUBMIT, i);
        assert_eq!(item[0], TYPE_RXBUF_POST);
        assert_eq!(le32(&item, 4), u32::from(i) + 1);
        assert_eq!(le16(&item, 10), 2048);
    }
    for i in 0..16u16 {
        let item = msgbuf.ring_item(CONTROL_SUBMIT, i);
        let kind = if i < 8 {
            TYPE_EVENT_BUF_POST
        } else {
            TYPE_IOCTLRESP_BUF_POST
        };
        assert_eq!((item[0], le32(&item, 4)), (kind, 256 + u32::from(i)));
        assert_eq!(le16(&item, 8), 8192);
    }
    assert_eq!(msgbuf.rx_posted(), 255);
    assert_eq!(msgbuf.ctrl_posted(), (8, 8));
}

#[test]
fn an_ioctl_goes_out_and_its_answer_comes_back_through_a_posted_buffer() {
    let (mut dev, mut dma, mut msgbuf) = attached(7);
    dev.firmware = Some(Box::new(Model::new(echo)));
    dev.ops.clear();
    let trans = msgbuf.send_ioctl(&mut dev, 0, 262, b"abc\0", 6).unwrap();
    assert_eq!(trans, 1);
    let (status, data) = msgbuf.wait_ioctl(&mut dev, &mut *dma, 200_000).unwrap();
    assert_eq!(status, 0);
    // The whole input buffer (6 bytes, zero-padded) reversed.
    assert_eq!(data, b"\0\0\0cba");
    // The request item, then its doorbell; the response consumed, the
    // completion ring's read index written back and an ioctl buffer posted
    // again in place of the used one.
    let item = msgbuf.ring_item(CONTROL_SUBMIT, 16);
    assert_eq!(item[..18], ioctl_request(0, 262, 1, 6, 6, 0)[..18]);
    assert_eq!(
        dev.ops[..2],
        [Op::TcmW16(H2D_W, 17), Op::RegW(PCIE2.base + 0x140, 1)]
    );
    assert!(dev.ops.contains(&Op::TcmW16(D2H_R, 1)));
    assert!(dev.ops.contains(&Op::TcmW16(H2D_W, 18)));
    let repost = msgbuf.ring_item(CONTROL_SUBMIT, 17);
    assert_eq!(
        (repost[0], le32(&repost, 4)),
        (TYPE_IOCTLRESP_BUF_POST, 272)
    );
    assert_eq!(msgbuf.ctrl_posted(), (8, 8));
    // The mailbox status was cleared.
    assert!(dev.ops.contains(&Op::RegW(PCIE2.base + 0x48, 0x10000)));

    // A firmware error comes back as its status.
    msgbuf.send_ioctl(&mut dev, 0, 99, &[], 4).unwrap();
    let (status, data) = msgbuf.wait_ioctl(&mut dev, &mut *dma, 200_000).unwrap();
    assert_eq!((status, data.len()), (-23, 0));
}

#[test]
fn a_firmware_that_never_answers_times_out() {
    let (mut dev, mut dma, mut msgbuf) = attached(7);
    msgbuf.send_ioctl(&mut dev, 0, 1, &[], 0).unwrap();
    assert_eq!(
        msgbuf.wait_ioctl(&mut dev, &mut *dma, 1_000),
        Err(Error::Firmware("no ioctl response in time"))
    );
}

#[test]
fn events_and_frames_come_back_and_their_buffers_are_posted_again() {
    let (mut dev, mut dma, mut msgbuf) = attached(7);
    let mut model = Model::new(echo);
    model.events.push_back(b"event-frame".to_vec());
    model.frames.push_back((b"data-frame".to_vec(), 1));
    model
        .frames
        .push_back((b"monitor".to_vec(), PKT_FLAGS_FRAME_802_11));
    dev.firmware = Some(Box::new(model));
    dev.on_delay();
    let mut got = Vec::new();
    while let Some(message) = msgbuf.next(&mut dev, &mut *dma).unwrap() {
        got.push(message);
    }
    assert_eq!(
        got,
        [
            Message::Frame {
                ifidx: 0,
                frame: b"data-frame".to_vec()
            },
            Message::Event {
                ifidx: 0,
                frame: b"event-frame".to_vec()
            },
        ]
    );
    // An event buffer was posted again; data buffers wait for the
    // threshold (2 used of 255).
    assert_eq!(msgbuf.ctrl_posted(), (8, 8));
    assert_eq!(msgbuf.rx_posted(), 253);
}

#[test]
fn host_memory_indices_rewrite_the_ring_info_and_leave_tcm_alone() {
    let flags = 7 | pcie::SHARED_DMA_INDEX | pcie::SHARED_DMA_2B_IDX;
    let (dev, _dma, msgbuf) = attached(flags);
    // The four host index addresses, each after the previous region:
    // 42 submission rings and 3 completion rings of 2 bytes.
    let addr = |slot: u32| {
        let at = RING_INFO + 20 + 8 * slot;
        u64::from(dev.get32(at)) | u64::from(dev.get32(at + 4)) << 32
    };
    assert_eq!(addr(1) - addr(0), 84);
    assert_eq!(addr(2) - addr(1), 84);
    assert_eq!(addr(3) - addr(2), 6);
    assert!(dev.ops.contains(&Op::TcmBlock(RING_INFO, 58)));
    // Index writes go to host memory: no 16-bit TCM index writes.
    assert!(
        !dev.ops
            .iter()
            .any(|op| matches!(op, Op::TcmW16(at, _) if *at >= H2D_W))
    );
    assert_eq!(msgbuf.rings[1].w_idx_addr, 2);
    assert_eq!(msgbuf.rings[2].w_idx_addr, 168);
    // SAFETY: the host index buffer.
    let rxpost_w = unsafe { host(addr(0) + 2, 2) };
    assert_eq!(u16::from_le_bytes([rxpost_w[0], rxpost_w[1]]), 255);
}

#[test]
fn mailbox_data_acks_deep_sleep_and_reports_a_halt() {
    let (mut dev, mut dma, mut msgbuf) = attached(7);
    dev.bp.insert(PCIE2.base + 0x48, 0x100);
    dev.put32(DTOH_MB, 2);
    dev.ops.clear();
    msgbuf.poll(&mut dev, &mut *dma).unwrap();
    assert_eq!(dev.get32(DTOH_MB), 0);
    assert_eq!(dev.get32(HTOD_MB), 2);
    let sbmbx: Vec<_> = dev
        .ops
        .iter()
        .filter(|op| **op == Op::CfgW(0x98, 1))
        .collect();
    // Twice, for PCIE2 revision 11.
    assert_eq!(sbmbx.len(), 2);
    dev.bp.insert(PCIE2.base + 0x48, 0x100);
    dev.put32(DTOH_MB, 0x1000_0000);
    assert_eq!(
        msgbuf.poll(&mut dev, &mut *dma),
        Err(Error::Firmware("the firmware halted (it crashed)"))
    );
}

#[test]
fn the_console_gives_whole_lines() {
    let (mut dev, _dma, mut msgbuf) = attached(7);
    let text = b"wl0: up\r\nCONSOLE: par";
    dev.tcm[CONSOLE_BUF as usize..CONSOLE_BUF as usize + text.len()].copy_from_slice(text);
    dev.put32(CONSOLE + 16, text.len() as u32);
    assert_eq!(msgbuf.console_lines(&mut dev).unwrap(), ["wl0: up"]);
    let more = b"tial\n";
    let at = CONSOLE_BUF as usize + text.len();
    dev.tcm[at..at + more.len()].copy_from_slice(more);
    dev.put32(CONSOLE + 16, (text.len() + more.len()) as u32);
    assert_eq!(
        msgbuf.console_lines(&mut dev).unwrap(),
        ["CONSOLE: partial"]
    );
}

/// The station's frames reach the firmware through its flow ring.
pub struct Shared2(pub alloc::rc::Rc<core::cell::RefCell<Model>>);

impl Firmware for Shared2 {
    fn step(&mut self, device: &mut Device) {
        self.0.borrow_mut().step(device);
    }
}

#[test]
fn the_flow_ring_is_created_then_carries_frames_and_their_status() {
    let (mut dev, mut dma, mut msgbuf) = attached(7);
    let model = alloc::rc::Rc::new(core::cell::RefCell::new(Model::new(echo)));
    dev.firmware = Some(Box::new(Shared2(model.clone())));
    dev.on_delay();
    let ap = [2, 0x11, 0x22, 0x33, 0x44, 0x55];
    let us = [0, 0x90, 0x4c, 0x12, 0x34, 0x56];
    let frame: Vec<u8> = ap
        .iter()
        .chain(us.iter())
        .chain([0x88, 0x8e].iter())
        .chain(b"eapol-key".iter())
        .copied()
        .collect();
    assert_eq!(
        msgbuf.transmit(&mut dev, &mut *dma, 0, &frame),
        Err(Error::Ring("the TX flow ring is not open"))
    );
    dev.ops.clear();
    msgbuf
        .create_flowring(&mut dev, &mut *dma, 0, ap, us)
        .unwrap();
    // Both flow indices zeroed, then the request and its doorbell.
    assert_eq!(
        dev.ops[..4],
        [
            Op::TcmW16(H2D_R + 8, 0),
            Op::TcmW16(H2D_W + 8, 0),
            Op::TcmW16(H2D_W, 17),
            Op::RegW(PCIE2.base + 0x140, 1),
        ]
    );
    let address = msgbuf.flow.as_ref().unwrap().ring.bus_address();
    assert_eq!(
        msgbuf.ring_item(CONTROL_SUBMIT, 16)[..40],
        flowring_create(0, ap, us, 0, 2, address)
    );
    assert_eq!(
        flowring_create(0, ap, us, 0, 2, 0x1_0000_0040)[..],
        [
            3, 0, 0, 0, 0, 0, 0, 0, // header
            2, 0x11, 0x22, 0x33, 0x44, 0x55, 0, 0x90, 0x4c, 0x12, 0x34, 0x56, // da, sa
            0, 0, 2, 0, 0, 0, 0, 0, // tid, if_flags, flow_ring_id, tc, priority, int_vector
            0, 2, 48, 0, 0x40, 0, 0, 0, 1, 0, 0, 0, // max_items 512, len_item 48, address
        ]
    );
    dev.on_delay();
    while msgbuf.next(&mut dev, &mut *dma).unwrap().is_some() {}
    assert!(msgbuf.flow.as_ref().unwrap().open);
    let pktid = msgbuf.transmit(&mut dev, &mut *dma, 0, &frame).unwrap();
    assert_eq!(pktid, 1);
    let post = msgbuf.flow_item(0).unwrap();
    assert_eq!(post[..8], [0x0F, 0, 0, 0, 2, 0, 0, 0]);
    assert_eq!(post[8..22], frame[..14]);
    assert_eq!((post[22], post[23]), (1, 1));
    assert_eq!(post[42..44], [9, 0]);
    dev.on_delay();
    assert_eq!(model.borrow().sent, [(2, frame.clone())]);
    let mut status = None;
    while let Some(message) = msgbuf.next(&mut dev, &mut *dma).unwrap() {
        status = Some(message);
    }
    assert_eq!(
        status,
        Some(Message::TxStatus {
            pktid: 1,
            flow_ring_id: 2,
            status: 0
        })
    );
    // The buffer went back: the next frame takes ID 2 with the same buffer.
    assert_eq!(msgbuf.transmit(&mut dev, &mut *dma, 0, &frame), Ok(2));
}
