use super::*;
use crate::wifi::broadcom::chip::{
    ARMCR4_BANKINFO, ARMCR4_CAP, ARMCR4_IOCTL_CPUHALT, BCMA_IOCTL, BCMA_IOCTL_CLK, BCMA_RESET_CTL,
};
use alloc::{collections::BTreeMap, vec, vec::Vec};

pub const CC: Core = Core {
    id: erom::CORE_CHIPCOMMON,
    revision: 49,
    base: 0x1800_0000,
    wrapper: 0x1810_0000,
};
pub const D11: Core = Core {
    id: erom::CORE_80211,
    revision: 42,
    base: 0x1800_1000,
    wrapper: 0x1810_1000,
};
pub const ARM: Core = Core {
    id: erom::CORE_ARM_CR4,
    revision: 7,
    base: 0x1800_2000,
    wrapper: 0x1810_2000,
};
pub const PCIE2: Core = Core {
    id: erom::CORE_PCIE2,
    revision: 11,
    base: 0x1800_3000,
    wrapper: 0x1810_3000,
};
pub const RAMBASE: u32 = 0x18_0000;
/// CAP 0x32 (2 + 3 banks) of 128 KiB each.
pub const RAMSIZE: u32 = 5 * 128 * 1024;
pub const SHARED: u32 = RAMBASE + 0x9_0000;
const EROM: u32 = 0x1800_0F00;

#[derive(Clone, Debug, Eq, PartialEq)]
pub enum Op {
    CfgR(u16),
    CfgW(u16, u32),
    /// BAR0 accesses at their backplane address (window + offset).
    RegR(u32),
    RegW(u32, u32),
    TcmR(u32),
    TcmW16(u32, u16),
    TcmW32(u32, u32),
    TcmBlock(u32, usize),
    Delay(u64),
}

/// A BCM4350 behind its PCI function: config space with the BAR0 window,
/// a backplane of latched registers (the PCIE2 core's config pair and the
/// CR4's bank registers behave as on the chip), the TCM as bytes, and
/// firmware that, once the ARM leaves halt with the expected reset vector
/// at TCM 0, writes its shared area after `boot_polls` reads of the last
/// RAM word.
pub struct Device {
    pub config: BTreeMap<u16, u32>,
    pub bp: BTreeMap<u32, u32>,
    pub pcie_cfg: BTreeMap<u32, u32>,
    pub tcm: Vec<u8>,
    pub ops: Vec<Op>,
    pub boot_polls: Option<u32>,
    pub shared_flags: u32,
    pub announce: u32,
    pub booted: bool,
    pub trace_tcm_reads: bool,
    /// Firmware that runs whenever the host waits.
    pub firmware: Option<alloc::boxed::Box<dyn Firmware>>,
}

/// The chip's firmware as a test plays it.
pub trait Firmware {
    fn step(&mut self, device: &mut Device);
}

fn component(id: u16, revision: u8, base: u32, wrapper: u32) -> [u32; 4] {
    [
        u32::from(id) << 8 | 1,
        u32::from(revision) << 24 | 1 << 19 | 1,
        base | 5,
        wrapper | 2 << 6 | 5,
    ]
}

impl Device {
    pub fn new() -> Self {
        let mut bp = BTreeMap::new();
        bp.insert(0x1800_0000, 1 << 28 | 2 << 16 | 0x4350);
        bp.insert(0x1800_00FC, EROM);
        let mut words = Vec::new();
        for core in [CC, D11, ARM, PCIE2] {
            words.extend(component(core.id, core.revision, core.base, core.wrapper));
        }
        words.push(0xF);
        for (i, word) in words.iter().enumerate() {
            bp.insert(EROM + 4 * i as u32, *word);
        }
        bp.insert(ARM.base + ARMCR4_CAP, 0x32);
        bp.insert(ARM.base + ARMCR4_BANKINFO, 15);
        // The ARM is running, the D11 core out of reset, as after a warm boot.
        bp.insert(ARM.wrapper + BCMA_IOCTL, 1);
        bp.insert(PCIE2.base + PCIE2_MAILBOXINT, 0x0001_0000);
        let mut config = BTreeMap::new();
        config.insert(CFG_LINK_STATUS_CTRL, 0x1043);
        let mut pcie_cfg = BTreeMap::new();
        for (i, offset) in RESET_CFG_OFFSETS.iter().enumerate() {
            pcie_cfg.insert(*offset, 0x100 + i as u32);
        }
        Self {
            config,
            bp,
            pcie_cfg,
            tcm: vec![0; (RAMBASE + RAMSIZE) as usize],
            ops: Vec::new(),
            boot_polls: Some(2),
            shared_flags: 0x0001_0005,
            announce: SHARED,
            booted: false,
            trace_tcm_reads: true,
            firmware: None,
        }
    }

    pub fn on_delay(&mut self) {
        if let Some(mut firmware) = self.firmware.take() {
            firmware.step(self);
            self.firmware = Some(firmware);
        }
    }

    fn window(&self) -> u32 {
        *self.config.get(&CFG_BAR0_WINDOW).unwrap_or(&0)
    }

    pub fn put32(&mut self, offset: u32, value: u32) {
        let at = offset as usize;
        self.tcm[at..at + 4].copy_from_slice(&value.to_le_bytes());
    }

    pub fn get32(&self, offset: u32) -> u32 {
        let at = offset as usize;
        u32::from_le_bytes(self.tcm[at..at + 4].try_into().unwrap())
    }

    /// The firmware's shared area, console and ring info, as the BCM4350's
    /// 7.35 firmware lays them out.
    fn boot(&mut self) {
        let s = self.announce;
        if s >= RAMBASE && s + 0x100 <= RAMBASE + RAMSIZE {
            self.put32(s, self.shared_flags);
            self.tcm[(s + 34) as usize..(s + 36) as usize].copy_from_slice(&0u16.to_le_bytes());
            self.put32(s + 36, 0);
            self.put32(s + 20, s + 0x80);
            self.put32(s + 0x80 + 8, RAMBASE + 0x1000);
            self.put32(s + 0x80 + 12, 0x400);
            self.put32(s + 40, s + 0xC0);
            self.put32(s + 44, s + 0xC4);
            self.put32(s + 48, s + 0xD0);
        }
        self.put32(RAMBASE + RAMSIZE - 4, s);
    }
}

impl Pcie for Device {
    fn config_read32(&mut self, offset: u16) -> Result<u32, Error> {
        self.ops.push(Op::CfgR(offset));
        Ok(*self.config.get(&offset).unwrap_or(&0))
    }
    fn config_write32(&mut self, offset: u16, value: u32) -> Result<(), Error> {
        self.ops.push(Op::CfgW(offset, value));
        self.config.insert(offset, value);
        Ok(())
    }
    fn reg_read32(&mut self, offset: u32) -> Result<u32, Error> {
        let address = self.window() + offset;
        self.ops.push(Op::RegR(address));
        if address == PCIE2.base + PCIE2_CONFIGDATA {
            let at = *self.bp.get(&(PCIE2.base + PCIE2_CONFIGADDR)).unwrap_or(&0);
            return Ok(*self.pcie_cfg.get(&at).unwrap_or(&0));
        }
        Ok(*self.bp.get(&address).unwrap_or(&0))
    }
    fn reg_write32(&mut self, offset: u32, value: u32) -> Result<(), Error> {
        let address = self.window() + offset;
        self.ops.push(Op::RegW(address, value));
        if address == PCIE2.base + PCIE2_CONFIGDATA {
            let at = *self.bp.get(&(PCIE2.base + PCIE2_CONFIGADDR)).unwrap_or(&0);
            self.pcie_cfg.insert(at, value);
            return Ok(());
        }
        if address == PCIE2.base + PCIE2_MAILBOXINT {
            // Write one to clear.
            let old = *self.bp.get(&address).unwrap_or(&0);
            self.bp.insert(address, old & !value);
            return Ok(());
        }
        self.bp.insert(address, value);
        let reset = *self.bp.get(&(ARM.wrapper + BCMA_RESET_CTL)).unwrap_or(&0);
        if address == ARM.wrapper + BCMA_IOCTL
            && value == BCMA_IOCTL_CLK
            && reset == 0
            && self.get32(0) == 0xb840_f180
        {
            self.booted = true;
        }
        Ok(())
    }
    fn tcm_read8(&mut self, offset: u32) -> Result<u8, Error> {
        self.ops.push(Op::TcmR(offset));
        Ok(self.tcm[offset as usize])
    }
    fn tcm_read16(&mut self, offset: u32) -> Result<u16, Error> {
        if self.trace_tcm_reads {
            self.ops.push(Op::TcmR(offset));
        }
        let at = offset as usize;
        Ok(u16::from_le_bytes([self.tcm[at], self.tcm[at + 1]]))
    }
    fn tcm_read32(&mut self, offset: u32) -> Result<u32, Error> {
        if self.trace_tcm_reads {
            self.ops.push(Op::TcmR(offset));
        }
        if offset == RAMBASE + RAMSIZE - 4
            && self.booted
            && let Some(polls) = self.boot_polls.as_mut()
        {
            if *polls == 0 {
                self.boot_polls = None;
                self.boot();
            } else {
                *polls -= 1;
            }
        }
        Ok(self.get32(offset))
    }
    fn tcm_write16(&mut self, offset: u32, value: u16) -> Result<(), Error> {
        self.ops.push(Op::TcmW16(offset, value));
        let at = offset as usize;
        self.tcm[at..at + 2].copy_from_slice(&value.to_le_bytes());
        Ok(())
    }
    fn tcm_write32(&mut self, offset: u32, value: u32) -> Result<(), Error> {
        self.ops.push(Op::TcmW32(offset, value));
        self.put32(offset, value);
        Ok(())
    }
    fn tcm_write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Error> {
        self.ops.push(Op::TcmBlock(offset, bytes.len()));
        let at = offset as usize;
        self.tcm
            .get_mut(at..at + bytes.len())
            .ok_or(Error::Access {
                what: "tcm",
                offset,
            })?
            .copy_from_slice(bytes);
        Ok(())
    }
    fn tcm_read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Error> {
        if self.trace_tcm_reads {
            self.ops.push(Op::TcmR(offset));
        }
        let at = offset as usize;
        bytes.copy_from_slice(&self.tcm[at..at + bytes.len()]);
        Ok(())
    }
    fn delay_us(&mut self, us: u64) {
        self.ops.push(Op::Delay(us));
        self.on_delay();
    }
}

/// A firmware image: the BCM4350 images' first word (a Thumb-2 branch,
/// the reset vector) and a body.
pub fn image(len: usize) -> Vec<u8> {
    let mut image = vec![0u8; len];
    image[..4].copy_from_slice(&0xb840_f180u32.to_le_bytes());
    for (i, b) in image.iter_mut().enumerate().skip(4) {
        *b = i as u8;
    }
    image
}

/// The ops a Window access makes: the window set to the page, then the
/// access at the page offset.
fn bp_read(address: u32) -> [Op; 2] {
    [
        Op::CfgW(CFG_BAR0_WINDOW, address & !0xfff),
        Op::RegR(address),
    ]
}
fn bp_write(address: u32, value: u32) -> [Op; 2] {
    [
        Op::CfgW(CFG_BAR0_WINDOW, address & !0xfff),
        Op::RegW(address, value),
    ]
}

#[test]
fn the_device_reset_is_brcmfmacs_watchdog_with_aspm_off_and_the_config_restore() {
    let mut dev = Device::new();
    let chip = chip::recognise(&mut Window(&mut dev)).unwrap();
    dev.ops.clear();
    buscore_reset(&mut dev, &chip).unwrap();
    use Op::*;
    let mut expected = vec![
        CfgW(0x80, PCIE2.base),
        CfgR(0x80),
        CfgR(0xBC),
        CfgW(0xBC, 0x1040),
        CfgW(0x80, CC.base),
        CfgR(0x80),
        RegW(CC.base + 0x80, 4),
        Delay(100_000),
        CfgW(0x80, PCIE2.base),
        CfgR(0x80),
        CfgW(0xBC, 0x1043),
    ];
    for offset in RESET_CFG_OFFSETS {
        expected.push(RegW(PCIE2.base + 0x120, offset));
        expected.push(RegR(PCIE2.base + 0x124));
        let value = dev.pcie_cfg[&offset];
        expected.push(RegW(PCIE2.base + 0x124, value));
    }
    expected.push(RegR(PCIE2.base + 0x48));
    expected.push(RegW(PCIE2.base + 0x48, 0x0001_0000));
    assert_eq!(dev.ops, expected);
    // The stale doorbell was cleared; the config values are unchanged.
    assert_eq!(dev.bp[&(PCIE2.base + PCIE2_MAILBOXINT)], 0);
    assert_eq!(dev.pcie_cfg[&0x4E0], 0x109);
}

#[test]
fn attach_finds_the_chip_holds_the_arm_and_sizes_its_ram() {
    let mut dev = Device::new();
    let chip = attach_chip(&mut dev, 0x4350).unwrap();
    assert_eq!(chip.id.chip, 0x4350);
    assert_eq!(chip.id.revision, 2);
    assert_eq!(chip.cores, [CC, D11, ARM, PCIE2]);
    assert_eq!((chip.rambase, chip.ramsize), (RAMBASE, RAMSIZE));
    // The ARM ends halted with its clock, out of reset; the D11 core in
    // reset with its PHY clock enabled.
    assert_eq!(
        dev.bp[&(ARM.wrapper + BCMA_IOCTL)],
        ARMCR4_IOCTL_CPUHALT | BCMA_IOCTL_CLK
    );
    assert_eq!(dev.bp[&(ARM.wrapper + BCMA_RESET_CTL)], 0);
    assert_eq!(dev.bp[&(D11.wrapper + BCMA_IOCTL)], 0x4 | 3);
    assert_eq!(dev.bp[&(D11.wrapper + BCMA_RESET_CTL)], 1);
    // Passive twice around the reset: the watchdog sits between the two
    // ARM halts.
    let halts: Vec<usize> = dev
        .ops
        .iter()
        .enumerate()
        .filter(|(_, op)| **op == Op::RegW(ARM.wrapper + BCMA_IOCTL, 0x21))
        .map(|(i, _)| i)
        .collect();
    let watchdog = dev
        .ops
        .iter()
        .position(|op| *op == Op::RegW(CC.base + 0x80, 4))
        .unwrap();
    assert_eq!(halts.len(), 2);
    assert!(halts[0] < watchdog && watchdog < halts[1]);
    // The first read is the chip ID through the window.
    assert_eq!(dev.ops[..2], bp_read(0x1800_0000));
}

#[test]
fn another_chip_behind_the_id_is_refused() {
    let mut dev = Device::new();
    dev.bp.insert(0x1800_0000, 1 << 28 | 0x4356);
    assert_eq!(
        attach_chip(&mut dev, 0x4350),
        Err(Error::WrongChip {
            expected: 0x4350,
            found: 0x4356
        })
    );
    // Nothing was written to the chip but the window.
    assert!(
        dev.ops
            .iter()
            .all(|op| !matches!(op, Op::RegW(..) | Op::TcmW32(..)))
    );
}

#[test]
fn download_copies_the_image_releases_the_arm_and_reads_the_shared_area() {
    let mut dev = Device::new();
    let mut chip = attach_chip(&mut dev, 0x4350).unwrap();
    dev.ops.clear();
    let fw = image(64);
    let shared = download(&mut dev, &mut chip, &fw, None).unwrap();
    use Op::*;
    let last = RAMBASE + RAMSIZE - 4;
    let mut expected = vec![
        // brcmf_pcie_attach
        CfgW(0x80, PCIE2.base),
        CfgR(0x80),
        RegW(PCIE2.base + 0x120, 0x4e0),
        RegR(PCIE2.base + 0x124),
        RegW(PCIE2.base + 0x124, 0x109),
    ];
    // get_raminfo: CAP, then BANKIDX/BANKINFO per bank.
    expected.extend(bp_read(ARM.base + 4));
    for idx in 0..5 {
        expected.extend(bp_write(ARM.base + 0x40, idx));
        expected.extend(bp_read(ARM.base + 0x44));
    }
    expected.extend([
        TcmBlock(RAMBASE, 64),
        TcmW32(last, 0),
        TcmR(last),
        TcmW32(0, 0xb840_f180),
    ]);
    // cr4_set_active: resetcore(ARM, CPUHALT, 0, 0) from the halted state.
    let a = ARM.wrapper;
    expected.extend(bp_read(a + 0x800));
    expected.extend(bp_write(a + 0x408, 0x20 | 3));
    expected.extend(bp_read(a + 0x408));
    expected.extend(bp_write(a + 0x800, 1));
    expected.push(Delay(10));
    expected.extend(bp_read(a + 0x800));
    expected.extend(bp_write(a + 0x408, 3));
    expected.extend(bp_read(a + 0x408));
    expected.extend(bp_read(a + 0x800));
    expected.extend(bp_write(a + 0x800, 0));
    expected.push(Delay(40));
    expected.extend(bp_read(a + 0x800));
    expected.extend(bp_write(a + 0x408, 1));
    expected.extend(bp_read(a + 0x408));
    // Three 50 ms polls: the model answers on the third.
    for _ in 0..3 {
        expected.push(Delay(50_000));
        expected.push(TcmR(last));
    }
    // brcmf_pcie_init_share_ram_info
    let s = SHARED;
    expected.extend([
        TcmR(s),
        TcmR(s + 34),
        TcmR(s + 36),
        TcmR(s + 40),
        TcmR(s + 44),
        TcmR(s + 48),
        TcmR(s + 20),
        TcmR(s + 0x88),
        TcmR(s + 0x8C),
    ]);
    assert_eq!(dev.ops, expected);
    assert_eq!(&dev.tcm[RAMBASE as usize..RAMBASE as usize + 64], &fw[..]);
    assert_eq!(
        shared,
        Shared {
            address: SHARED,
            flags: 0x0001_0005,
            version: 5,
            dma_index_bytes: 4,
            max_rxbufpost: 255,
            rx_dataoffset: 0,
            htod_mb_data_addr: s + 0xC0,
            dtoh_mb_data_addr: s + 0xC4,
            ring_info_addr: s + 0xD0,
            console: Console {
                base: s + 0x80,
                buffer: RAMBASE + 0x1000,
                size: 0x400
            },
        }
    );
}

#[test]
fn nvram_goes_at_the_end_of_ram_before_the_handshake_word_is_read() {
    let mut dev = Device::new();
    let mut chip = attach_chip(&mut dev, 0x4350).unwrap();
    dev.ops.clear();
    let nvram = b"boardtype=0x0700\0\0\0\0";
    download(&mut dev, &mut chip, &image(16), Some(nvram)).unwrap();
    let end = RAMBASE + RAMSIZE;
    let at = dev
        .ops
        .iter()
        .position(|op| *op == Op::TcmBlock(end - nvram.len() as u32, nvram.len()))
        .unwrap();
    assert_eq!(dev.ops[at - 1], Op::TcmW32(end - 4, 0));
    assert_eq!(dev.ops[at + 1], Op::TcmR(end - 4));
}

#[test]
fn a_silent_firmware_a_stray_address_and_an_old_protocol_are_refused() {
    let mut dev = Device::new();
    let mut chip = attach_chip(&mut dev, 0x4350).unwrap();
    dev.boot_polls = None;
    dev.ops.clear();
    assert_eq!(
        download(&mut dev, &mut chip, &image(16), None),
        Err(Error::FirmwareSilent)
    );
    let waited: u64 = dev
        .ops
        .iter()
        .filter_map(|op| match op {
            Op::Delay(us) if *us == 50_000 => Some(us),
            _ => None,
        })
        .sum();
    assert_eq!(waited, 5_000_000);

    let mut dev = Device::new();
    dev.announce = 0x1000;
    let mut chip = attach_chip(&mut dev, 0x4350).unwrap();
    assert_eq!(
        download(&mut dev, &mut chip, &image(16), None),
        Err(Error::SharedAddress(0x1000))
    );

    let mut dev = Device::new();
    dev.shared_flags = 4;
    let mut chip = attach_chip(&mut dev, 0x4350).unwrap();
    assert_eq!(
        download(&mut dev, &mut chip, &image(16), None),
        Err(Error::SharedVersion(4))
    );

    let mut dev = Device::new();
    let mut chip = attach_chip(&mut dev, 0x4350).unwrap();
    assert!(matches!(
        download(&mut dev, &mut chip, &image(RAMSIZE as usize), None),
        Err(Error::Image(_))
    ));
}

#[test]
fn an_image_that_names_its_ram_size_is_believed() {
    let mut fw = image(0x100);
    assert_eq!(image_ramsize(&fw), None);
    fw[0x6c..0x70].copy_from_slice(&0x534d_4152u32.to_le_bytes());
    fw[0x70..0x74].copy_from_slice(&0x9_0000u32.to_le_bytes());
    assert_eq!(image_ramsize(&fw), Some(0x9_0000));
    assert_eq!(image_ramsize(&fw[..0x72]), None);
}
