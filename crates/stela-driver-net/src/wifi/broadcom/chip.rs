// SPDX-License-Identifier: ISC
// Copyright (c) 2014 Broadcom Corporation
//! The chip's cores driven through their AXI wrappers, as brcmfmac's
//! `chip.c` does for a chip with an ARM Cortex-R4: the core disable and
//! reset sequences (`brcmf_chip_ai_coredisable`, `brcmf_chip_ai_resetcore`,
//! `chip.c:350-480`), holding the ARM halted with the 802.11 cores disabled
//! (`brcmf_chip_cr4_set_passive`), the size and base of its TCM
//! (`brcmf_chip_tcm_ramsize`, `brcmf_chip_tcm_rambase`) and releasing the
//! ARM at its reset vector (`brcmf_chip_cr4_set_active`).
use super::erom::{self, Backplane, ChipId, Core, Error};
use alloc::vec::Vec;

/// `BCMA_IOCTL` and `BCMA_RESET_CTL` in a core's wrapper, with their bits
/// (`include/linux/bcma/bcma_regs.h`).
pub const BCMA_IOCTL: u32 = 0x0408;
pub const BCMA_IOCTL_CLK: u32 = 0x0001;
pub const BCMA_IOCTL_FGC: u32 = 0x0002;
pub const BCMA_RESET_CTL: u32 = 0x0800;
pub const BCMA_RESET_CTL_RESET: u32 = 0x0001;
/// `ARMCR4_BCMA_IOCTL_CPUHALT`, `D11_BCMA_IOCTL_PHYCLOCKEN`,
/// `D11_BCMA_IOCTL_PHYRESET` (`chip.c:78-82`).
pub const ARMCR4_IOCTL_CPUHALT: u32 = 0x0020;
pub const D11_IOCTL_PHYCLOCKEN: u32 = 0x0004;
pub const D11_IOCTL_PHYRESET: u32 = 0x0008;
/// The ARM CR4's own registers (`chip.c:205-217`).
pub const ARMCR4_CAP: u32 = 0x04;
pub const ARMCR4_BANKIDX: u32 = 0x40;
pub const ARMCR4_BANKINFO: u32 = 0x44;
const ARMCR4_TCBBNB_MASK: u32 = 0xf0;
const ARMCR4_TCBBNB_SHIFT: u32 = 4;
const ARMCR4_TCBANB_MASK: u32 = 0xf;
const ARMCR4_BSZ_MASK: u32 = 0x7f;
const ARMCR4_BSZ_MULT: u32 = 8192;
const ARMCR4_BLK_1K_MASK: u32 = 0x200;
/// `BRCMF_CHIP_MAX_MEMSIZE` (`chip.c:94`).
const MAX_MEMSIZE: u32 = 4 * 1024 * 1024;
/// `SPINWAIT(..., 300)`: 300 us in 10 us steps.
const SPINWAIT_US: u64 = 300;
const SPINWAIT_STEP_US: u64 = 10;

/// The backplane with the writes and waits that core resets need.
pub trait Bus: Backplane {
    fn write32(&mut self, address: u32, value: u32) -> Result<(), Error>;
    fn delay_us(&mut self, us: u64);
}

/// What `brcmf_chip_attach` learns: the chip, its cores in EROM order and,
/// once `get_raminfo` ran, its TCM.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Chip {
    pub id: ChipId,
    pub cores: Vec<Core>,
    pub rambase: u32,
    pub ramsize: u32,
}

impl Chip {
    /// `brcmf_chip_get_core`: the first core with this ID.
    pub fn core(&self, id: u16) -> Option<Core> {
        self.cores.iter().copied().find(|core| core.id == id)
    }

    /// `brcmf_chip_get_d11core`: the `unit`th 802.11 core.
    pub fn d11(&self, unit: usize) -> Option<Core> {
        self.cores
            .iter()
            .copied()
            .filter(|core| core.id == erom::CORE_80211)
            .nth(unit)
    }

    fn require(&self, id: u16) -> Result<Core, Error> {
        self.core(id)
            .ok_or(Error::Erom("a core the bring-up needs is missing"))
    }
}

/// `brcmf_chip_recognition` for an AXI chip, then `brcmf_chip_cores_check`:
/// the cores, refused without a CPU. Only an ARM CR4 is driven here (the
/// BCM4350's; CM3 chips need SOCRAM handling and CA7 chips SYSMEM).
pub fn recognise(bp: &mut dyn Backplane) -> Result<Chip, Error> {
    let id = erom::chip_id(bp)?;
    let cores = erom::scan(bp)?;
    let chip = Chip {
        id,
        cores,
        rambase: 0,
        ramsize: 0,
    };
    if chip.core(erom::CORE_ARM_CR4).is_none() {
        return Err(Error::Erom("no ARM CR4 core (CPU core not detected)"));
    }
    Ok(chip)
}

/// `brcmf_chip_ai_coredisable`.
pub fn core_disable(bp: &mut dyn Bus, core: Core, prereset: u32, reset: u32) -> Result<(), Error> {
    let wrap = core.wrapper;
    let regdata = bp.read32(wrap + BCMA_RESET_CTL)?;
    if regdata & BCMA_RESET_CTL_RESET == 0 {
        bp.write32(
            wrap + BCMA_IOCTL,
            prereset | BCMA_IOCTL_FGC | BCMA_IOCTL_CLK,
        )?;
        bp.read32(wrap + BCMA_IOCTL)?;
        bp.write32(wrap + BCMA_RESET_CTL, BCMA_RESET_CTL_RESET)?;
        bp.delay_us(10);
        // SPINWAIT: until the reset reads exactly 1, 300 us at most.
        let mut waited = 0;
        while bp.read32(wrap + BCMA_RESET_CTL)? != BCMA_RESET_CTL_RESET && waited < SPINWAIT_US {
            bp.delay_us(SPINWAIT_STEP_US);
            waited += SPINWAIT_STEP_US;
        }
    }
    bp.write32(wrap + BCMA_IOCTL, reset | BCMA_IOCTL_FGC | BCMA_IOCTL_CLK)?;
    bp.read32(wrap + BCMA_IOCTL)?;
    Ok(())
}

/// Release a core's reset: write 0 until it reads clear, 50 tries.
fn release_reset(bp: &mut dyn Bus, core: Core) -> Result<(), Error> {
    let mut count = 0;
    while bp.read32(core.wrapper + BCMA_RESET_CTL)? & BCMA_RESET_CTL_RESET != 0 {
        bp.write32(core.wrapper + BCMA_RESET_CTL, 0)?;
        count += 1;
        if count > 50 {
            break;
        }
        bp.delay_us(40);
    }
    Ok(())
}

/// `brcmf_chip_ai_resetcore`, including its second 802.11 core.
pub fn reset_core(
    bp: &mut dyn Bus,
    chip: &Chip,
    core: Core,
    prereset: u32,
    reset: u32,
    postreset: u32,
) -> Result<(), Error> {
    let second = if core.id == erom::CORE_80211 {
        chip.d11(1)
    } else {
        None
    };
    core_disable(bp, core, prereset, reset)?;
    if let Some(d11) = second {
        core_disable(bp, d11, prereset, reset)?;
    }
    release_reset(bp, core)?;
    if let Some(d11) = second {
        release_reset(bp, d11)?;
    }
    bp.write32(core.wrapper + BCMA_IOCTL, postreset | BCMA_IOCTL_CLK)?;
    bp.read32(core.wrapper + BCMA_IOCTL)?;
    if let Some(d11) = second {
        bp.write32(d11.wrapper + BCMA_IOCTL, postreset | BCMA_IOCTL_CLK)?;
        bp.read32(d11.wrapper + BCMA_IOCTL)?;
    }
    Ok(())
}

/// `brcmf_chip_cr4_set_passive`: the ARM held halted (`brcmf_chip_disable_arm`
/// keeps only the halt bit of its IOCTL across the reset), then every
/// 802.11 core disabled with its PHY clock on, for the firmware to enable.
pub fn set_passive(bp: &mut dyn Bus, chip: &Chip) -> Result<(), Error> {
    let arm = chip.require(erom::CORE_ARM_CR4)?;
    let val = bp.read32(arm.wrapper + BCMA_IOCTL)? & ARMCR4_IOCTL_CPUHALT;
    reset_core(
        bp,
        chip,
        arm,
        val,
        ARMCR4_IOCTL_CPUHALT,
        ARMCR4_IOCTL_CPUHALT,
    )?;
    let mut unit = 0;
    while let Some(d11) = chip.d11(unit) {
        core_disable(
            bp,
            d11,
            D11_IOCTL_PHYRESET | D11_IOCTL_PHYCLOCKEN,
            D11_IOCTL_PHYCLOCKEN,
        )?;
        unit += 1;
    }
    Ok(())
}

/// `brcmf_chip_cr4_set_active` after the bus wrote the reset vector
/// (`brcmf_pcie_buscore_activate`): the ARM released from halt.
pub fn release_arm(bp: &mut dyn Bus, chip: &Chip) -> Result<(), Error> {
    let arm = chip.require(erom::CORE_ARM_CR4)?;
    reset_core(bp, chip, arm, ARMCR4_IOCTL_CPUHALT, 0, 0)
}

/// `brcmf_chip_tcm_ramsize`: the CR4's TCM banks summed.
pub fn tcm_ramsize(bp: &mut dyn Bus, cr4: Core) -> Result<u32, Error> {
    let corecap = bp.read32(cr4.base + ARMCR4_CAP)?;
    let nab = corecap & ARMCR4_TCBANB_MASK;
    let nbb = (corecap & ARMCR4_TCBBNB_MASK) >> ARMCR4_TCBBNB_SHIFT;
    let mut memsize: u32 = 0;
    for idx in 0..nab + nbb {
        bp.write32(cr4.base + ARMCR4_BANKIDX, idx)?;
        let bxinfo = bp.read32(cr4.base + ARMCR4_BANKINFO)?;
        let mut blksize = ARMCR4_BSZ_MULT;
        if bxinfo & ARMCR4_BLK_1K_MASK != 0 {
            blksize >>= 3;
        }
        memsize = memsize.saturating_add(((bxinfo & ARMCR4_BSZ_MASK) + 1) * blksize);
    }
    Ok(memsize)
}

/// `brcmf_chip_tcm_rambase` for the chips driven here.
pub fn tcm_rambase(chip: u32) -> Option<u32> {
    match chip {
        0x4350 => Some(0x18_0000),
        _ => None,
    }
}

/// `brcmf_chip_get_raminfo` for an ARM CR4 chip.
pub fn get_raminfo(bp: &mut dyn Bus, chip: &mut Chip) -> Result<(), Error> {
    let cr4 = chip.require(erom::CORE_ARM_CR4)?;
    chip.ramsize = tcm_ramsize(bp, cr4)?;
    chip.rambase =
        tcm_rambase(chip.id.chip).ok_or(Error::Erom("no RAM base known for this chip"))?;
    if chip.ramsize == 0 {
        return Err(Error::Erom("RAM size is undetermined"));
    }
    if chip.ramsize > MAX_MEMSIZE {
        return Err(Error::Erom("RAM size is incorrect"));
    }
    Ok(())
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use alloc::{collections::BTreeMap, vec};

    #[derive(Clone, Debug, Eq, PartialEq)]
    pub enum Op {
        Read(u32),
        Write(u32, u32),
        Delay(u64),
    }

    /// A backplane whose wrapper reset registers latch what was written,
    /// with every access recorded.
    #[derive(Default)]
    pub struct Model {
        pub regs: BTreeMap<u32, u32>,
        pub ops: Vec<Op>,
    }

    impl Backplane for Model {
        fn read32(&mut self, address: u32) -> Result<u32, Error> {
            self.ops.push(Op::Read(address));
            Ok(*self.regs.get(&address).unwrap_or(&0))
        }
    }
    impl Bus for Model {
        fn write32(&mut self, address: u32, value: u32) -> Result<(), Error> {
            self.ops.push(Op::Write(address, value));
            self.regs.insert(address, value);
            Ok(())
        }
        fn delay_us(&mut self, us: u64) {
            self.ops.push(Op::Delay(us));
        }
    }

    pub const ARM: Core = Core {
        id: erom::CORE_ARM_CR4,
        revision: 2,
        base: 0x1800_2000,
        wrapper: 0x1810_2000,
    };
    pub const D11: Core = Core {
        id: erom::CORE_80211,
        revision: 42,
        base: 0x1800_1000,
        wrapper: 0x1810_1000,
    };

    pub fn chip() -> Chip {
        Chip {
            id: ChipId {
                chip: 0x4350,
                revision: 8,
            },
            cores: vec![ARM, D11],
            rambase: 0,
            ramsize: 0,
        }
    }

    #[test]
    fn passive_halts_the_arm_and_disables_the_d11_core_as_brcmfmac_does() {
        let mut bp = Model::default();
        // The ARM runs (IOCTL CLK plus a stray bit), out of reset; the D11
        // core is already in reset.
        bp.regs.insert(ARM.wrapper + BCMA_IOCTL, 0x0021 | 0x0100);
        bp.regs.insert(D11.wrapper + BCMA_RESET_CTL, 1);
        set_passive(&mut bp, &chip()).unwrap();
        let a = ARM.wrapper;
        let d = D11.wrapper;
        use Op::*;
        assert_eq!(
            bp.ops,
            [
                Read(a + BCMA_IOCTL),
                // core_disable(ARM, prereset = halt kept, reset = halt)
                Read(a + BCMA_RESET_CTL),
                Write(a + BCMA_IOCTL, 0x20 | 3),
                Read(a + BCMA_IOCTL),
                Write(a + BCMA_RESET_CTL, 1),
                Delay(10),
                Read(a + BCMA_RESET_CTL),
                Write(a + BCMA_IOCTL, 0x20 | 3),
                Read(a + BCMA_IOCTL),
                // reset released
                Read(a + BCMA_RESET_CTL),
                Write(a + BCMA_RESET_CTL, 0),
                Delay(40),
                Read(a + BCMA_RESET_CTL),
                // postreset: halt with the clock
                Write(a + BCMA_IOCTL, 0x20 | 1),
                Read(a + BCMA_IOCTL),
                // D11 already in reset: only the in-reset configuration.
                Read(d + BCMA_RESET_CTL),
                Write(d + BCMA_IOCTL, 0x4 | 3),
                Read(d + BCMA_IOCTL),
            ]
        );
    }

    #[test]
    fn release_clears_the_halt() {
        let mut bp = Model::default();
        bp.regs.insert(ARM.wrapper + BCMA_RESET_CTL, 1);
        release_arm(&mut bp, &chip()).unwrap();
        let a = ARM.wrapper;
        use Op::*;
        assert_eq!(
            bp.ops,
            [
                Read(a + BCMA_RESET_CTL),
                Write(a + BCMA_IOCTL, 3),
                Read(a + BCMA_IOCTL),
                Read(a + BCMA_RESET_CTL),
                Write(a + BCMA_RESET_CTL, 0),
                Delay(40),
                Read(a + BCMA_RESET_CTL),
                Write(a + BCMA_IOCTL, 1),
                Read(a + BCMA_IOCTL),
            ]
        );
    }

    #[test]
    fn two_d11_cores_reset_together() {
        let d11b = Core {
            base: 0x1800_5000,
            wrapper: 0x1810_5000,
            ..D11
        };
        let mut c = chip();
        c.cores.push(d11b);
        let mut bp = Model::default();
        bp.regs.insert(D11.wrapper + BCMA_RESET_CTL, 1);
        bp.regs.insert(d11b.wrapper + BCMA_RESET_CTL, 1);
        reset_core(&mut bp, &c, D11, 0xc, 4, 4).unwrap();
        let writes: Vec<_> = bp
            .ops
            .iter()
            .filter(|op| matches!(op, Op::Write(..)))
            .cloned()
            .collect();
        use Op::*;
        assert_eq!(
            writes,
            [
                Write(D11.wrapper + BCMA_IOCTL, 7),
                Write(d11b.wrapper + BCMA_IOCTL, 7),
                Write(D11.wrapper + BCMA_RESET_CTL, 0),
                Write(d11b.wrapper + BCMA_RESET_CTL, 0),
                Write(D11.wrapper + BCMA_IOCTL, 5),
                Write(d11b.wrapper + BCMA_IOCTL, 5),
            ]
        );
    }

    #[test]
    fn the_tcm_is_its_banks_summed() {
        let mut bp = Model::default();
        // 2 A banks + 3 B banks, the BCM4350's 768 KiB: banks of 128 KiB
        // (BSZ 15 * 8 KiB) and one of 1 KiB blocks (BSZ 127 => 128 KiB).
        bp.regs.insert(ARM.base + ARMCR4_CAP, 0x32);
        let mut c = chip();
        // The model latches BANKIDX, so every BANKINFO read sees the same
        // value: 5 banks of 128 KiB.
        bp.regs.insert(ARM.base + ARMCR4_BANKINFO, 15);
        get_raminfo(&mut bp, &mut c).unwrap();
        assert_eq!((c.rambase, c.ramsize), (0x18_0000, 5 * 128 * 1024));
        let idx: Vec<_> = bp
            .ops
            .iter()
            .filter_map(|op| match op {
                Op::Write(r, v) if *r == ARM.base + ARMCR4_BANKIDX => Some(*v),
                _ => None,
            })
            .collect();
        assert_eq!(idx, [0, 1, 2, 3, 4]);
        bp.regs
            .insert(ARM.base + ARMCR4_BANKINFO, 127 | ARMCR4_BLK_1K_MASK);
        bp.regs.insert(ARM.base + ARMCR4_CAP, 1);
        assert_eq!(tcm_ramsize(&mut bp, ARM).unwrap(), 128 * 1024);
        // Too big and empty are refused.
        bp.regs.insert(ARM.base + ARMCR4_CAP, 0);
        assert!(get_raminfo(&mut bp, &mut c).is_err());
        bp.regs.insert(ARM.base + ARMCR4_CAP, 0xff);
        bp.regs.insert(ARM.base + ARMCR4_BANKINFO, 127);
        assert!(get_raminfo(&mut bp, &mut c).is_err());
    }
}
