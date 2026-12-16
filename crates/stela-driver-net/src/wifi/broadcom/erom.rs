// SPDX-License-Identifier: ISC
// Copyright (c) 2014 Broadcom Corporation
//! The chip's identity and its cores, as brcmfmac learns them before
//! anything else (`brcmf_chip_recognition`, `brcmf_chip_dmp_erom_scan`,
//! `chip.c:813-990`): ChipCommon's ID register at the enumeration base,
//! then the enumeration ROM (EROM) the ID register's neighbour points at,
//! walked descriptor by descriptor for each core's ID, revision, register
//! base and wrapper base. Reads only; nothing is written to the chip.

/// `SI_ENUM_BASE_DEFAULT` (`soc.h:9`): ChipCommon's registers.
pub const ENUM_BASE: u32 = 0x1800_0000;
/// ChipCommon `chipid` (offset 0) and `eromptr` (0xFC, `chipcommon.h:107`).
const CC_CHIPID: u32 = 0x00;
const CC_EROMPTR: u32 = 0xFC;
/// `CID_ID_MASK`, `CID_REV_MASK`/`SHIFT`, `CID_TYPE_MASK`/`SHIFT`
/// (`chipcommon.h:222-230`).
const CID_ID_MASK: u32 = 0x0000_FFFF;
const CID_REV_MASK: u32 = 0x000F_0000;
const CID_REV_SHIFT: u32 = 16;
const CID_TYPE_SHIFT: u32 = 28;
/// `SOCI_AI`: an AXI backplane with an EROM (`chip.c:22`).
const SOCI_AI: u32 = 1;

// chip.c:25-71.
const DMP_DESC_TYPE_MSK: u32 = 0x0F;
const DMP_DESC_EMPTY: u32 = 0x00;
const DMP_DESC_VALID: u32 = 0x01;
const DMP_DESC_COMPONENT: u32 = 0x01;
const DMP_DESC_MASTER_PORT: u32 = 0x03;
const DMP_DESC_ADDRESS: u32 = 0x05;
const DMP_DESC_ADDRSIZE_GT32: u32 = 0x08;
const DMP_DESC_EOT: u32 = 0x0F;
const DMP_COMP_PARTNUM: u32 = 0x000F_FF00;
const DMP_COMP_PARTNUM_S: u32 = 8;
const DMP_COMP_REVISION: u32 = 0xFF00_0000;
const DMP_COMP_REVISION_S: u32 = 24;
const DMP_COMP_NUM_SWRAP: u32 = 0x00F8_0000;
const DMP_COMP_NUM_SWRAP_S: u32 = 19;
const DMP_COMP_NUM_MWRAP: u32 = 0x0007_C000;
const DMP_COMP_NUM_MWRAP_S: u32 = 14;
const DMP_SLAVE_ADDR_BASE: u32 = 0xFFFF_F000;
const DMP_SLAVE_TYPE: u32 = 0xC0;
const DMP_SLAVE_TYPE_S: u32 = 6;
const DMP_SLAVE_TYPE_SLAVE: u32 = 0;
const DMP_SLAVE_TYPE_SWRAP: u32 = 2;
const DMP_SLAVE_TYPE_MWRAP: u32 = 3;
const DMP_SLAVE_SIZE_TYPE: u32 = 0x30;
const DMP_SLAVE_SIZE_TYPE_S: u32 = 4;
const DMP_SLAVE_SIZE_4K: u32 = 0;
const DMP_SLAVE_SIZE_8K: u32 = 1;
const DMP_SLAVE_SIZE_DESC: u32 = 3;

/// `BCMA_CORE_PMU` and `BCMA_CORE_GCI` (`bcma.h:136`, `:156`): cores kept
/// without ports.
const CORE_PMU: u16 = 0x827;
const CORE_GCI: u16 = 0x840;
/// Other core IDs brcmfmac's PCIe path uses (`bcma.h`).
pub const CORE_CHIPCOMMON: u16 = 0x800;
pub const CORE_80211: u16 = 0x812;
pub const CORE_PCIE2: u16 = 0x83C;
pub const CORE_ARM_CR4: u16 = 0x83E;

/// A bound on the EROM's descriptors, so a ROM that never ends is refused.
const MAX_DESCRIPTORS: usize = 4096;
/// More cores than any chip has.
const MAX_CORES: usize = 64;

/// The chip's 32-bit backplane, read through whatever window reaches it.
pub trait Backplane {
    fn read32(&mut self, address: u32) -> Result<u32, Error>;
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Error {
    /// The ID register read all ones (`brcmf_chip_recognition`'s
    /// `READ_FAILED`).
    ReadFailed,
    /// A Sonics (SB) backplane: only the BCM4329 has one, and it is not PCIe.
    NotAxi,
    /// The EROM broke its own format.
    Erom(&'static str),
    /// The window could not read an address.
    Window,
}

/// ChipCommon's ID register: `chip.chip` and `chip.chiprev`.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ChipId {
    pub chip: u32,
    pub revision: u32,
}

/// One core as `brcmf_chip_add_core` records it.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Core {
    pub id: u16,
    pub revision: u8,
    pub base: u32,
    pub wrapper: u32,
}

/// `brcmf_chip_recognition`'s first read: the chip ID and revision, refused
/// for a dead window or a non-AXI backplane.
pub fn chip_id(bp: &mut dyn Backplane) -> Result<ChipId, Error> {
    let regdata = bp.read32(ENUM_BASE + CC_CHIPID)?;
    if regdata == u32::MAX {
        return Err(Error::ReadFailed);
    }
    if regdata >> CID_TYPE_SHIFT != SOCI_AI {
        return Err(Error::NotAxi);
    }
    Ok(ChipId {
        chip: regdata & CID_ID_MASK,
        revision: (regdata & CID_REV_MASK) >> CID_REV_SHIFT,
    })
}

struct Reader<'a> {
    bp: &'a mut dyn Backplane,
    address: u32,
    taken: usize,
}

impl Reader<'_> {
    /// `brcmf_chip_dmp_get_desc`: the next descriptor and its type, an
    /// address descriptor of either width typed as `DMP_DESC_ADDRESS`.
    fn next(&mut self) -> Result<(u32, u32), Error> {
        self.taken += 1;
        if self.taken > MAX_DESCRIPTORS {
            return Err(Error::Erom("no end-of-table descriptor"));
        }
        let value = self.bp.read32(self.address)?;
        self.address = self.address.wrapping_add(4);
        let mut kind = value & DMP_DESC_TYPE_MSK;
        if kind & !DMP_DESC_ADDRSIZE_GT32 == DMP_DESC_ADDRESS {
            kind = DMP_DESC_ADDRESS;
        }
        Ok((value, kind))
    }

    fn back(&mut self) {
        self.address = self.address.wrapping_sub(4);
    }

    /// `brcmf_chip_dmp_get_regaddr`: the register and wrapper bases of the
    /// component just read; `None` where its ports are not a core's.
    fn regaddr(&mut self) -> Result<Option<(u32, u32)>, Error> {
        let (_, desc) = self.next()?;
        let wraptype = match desc {
            DMP_DESC_MASTER_PORT => DMP_SLAVE_TYPE_MWRAP,
            DMP_DESC_ADDRESS => {
                self.back();
                DMP_SLAVE_TYPE_SWRAP
            }
            _ => {
                self.back();
                return Ok(None);
            }
        };
        let (mut base, mut wrapper) = (0, 0);
        loop {
            let value = loop {
                let (value, desc) = self.next()?;
                if desc == DMP_DESC_EOT {
                    self.back();
                    return Ok(None);
                }
                if desc == DMP_DESC_COMPONENT {
                    // The next component's border: what was found stands.
                    self.back();
                    return Ok(Some((base, wrapper)));
                }
                if desc == DMP_DESC_ADDRESS {
                    break value;
                }
            };
            if value & DMP_DESC_ADDRSIZE_GT32 != 0 {
                self.next()?;
            }
            let size = (value & DMP_SLAVE_SIZE_TYPE) >> DMP_SLAVE_SIZE_TYPE_S;
            if size == DMP_SLAVE_SIZE_DESC {
                let (sizedesc, _) = self.next()?;
                if sizedesc & DMP_DESC_ADDRSIZE_GT32 != 0 {
                    self.next()?;
                }
            }
            if size == DMP_SLAVE_SIZE_4K || size == DMP_SLAVE_SIZE_8K {
                let kind = (value & DMP_SLAVE_TYPE) >> DMP_SLAVE_TYPE_S;
                if base == 0 && kind == DMP_SLAVE_TYPE_SLAVE {
                    base = value & DMP_SLAVE_ADDR_BASE;
                }
                if wrapper == 0 && kind == wraptype {
                    wrapper = value & DMP_SLAVE_ADDR_BASE;
                }
            }
            if base != 0 && wrapper != 0 {
                return Ok(Some((base, wrapper)));
            }
        }
    }
}

/// `brcmf_chip_dmp_erom_scan`: every core with ports (and the PMU and GCI
/// without), in EROM order.
pub fn scan(bp: &mut dyn Backplane) -> Result<alloc::vec::Vec<Core>, Error> {
    let start = bp.read32(ENUM_BASE + CC_EROMPTR)?;
    let mut reader = Reader {
        bp,
        address: start,
        taken: 0,
    };
    let mut cores = alloc::vec::Vec::new();
    loop {
        let (value, desc) = reader.next()?;
        if desc == DMP_DESC_EOT {
            return Ok(cores);
        }
        if value & DMP_DESC_VALID == 0 || desc == DMP_DESC_EMPTY || desc != DMP_DESC_COMPONENT {
            continue;
        }
        let id = ((value & DMP_COMP_PARTNUM) >> DMP_COMP_PARTNUM_S) as u16;
        let (value, desc) = reader.next()?;
        if desc != DMP_DESC_COMPONENT {
            return Err(Error::Erom("a component's second descriptor is not one"));
        }
        let masters = (value & DMP_COMP_NUM_MWRAP) >> DMP_COMP_NUM_MWRAP_S;
        let slaves = (value & DMP_COMP_NUM_SWRAP) >> DMP_COMP_NUM_SWRAP_S;
        let revision = ((value & DMP_COMP_REVISION) >> DMP_COMP_REVISION_S) as u8;
        if masters + slaves == 0 && id != CORE_PMU && id != CORE_GCI {
            continue;
        }
        let Some((base, wrapper)) = reader.regaddr()? else {
            continue;
        };
        if cores.len() == MAX_CORES {
            return Err(Error::Erom("more cores than a chip has"));
        }
        cores.push(Core {
            id,
            revision,
            base,
            wrapper,
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::collections::BTreeMap;

    struct Rom(BTreeMap<u32, u32>);
    impl Backplane for Rom {
        fn read32(&mut self, address: u32) -> Result<u32, Error> {
            Ok(*self.0.get(&address).unwrap_or(&0))
        }
    }

    fn component_a(id: u16) -> u32 {
        u32::from(id) << DMP_COMP_PARTNUM_S | DMP_DESC_COMPONENT
    }
    fn component_b(masters: u32, slaves: u32, revision: u8) -> u32 {
        u32::from(revision) << 24 | slaves << 19 | masters << 14 | DMP_DESC_COMPONENT
    }
    fn address(base: u32, kind: u32, size: u32) -> u32 {
        base | kind << 6 | size << 4 | DMP_DESC_ADDRESS
    }

    /// A BCM4350 C-cut ROM: ChipCommon (master port, its registers, a
    /// 64-bit region skipped, its master wrapper), the ARM CR4 (slave
    /// wrapper), a portless core, the PMU, then end-of-table.
    fn bcm4350() -> Rom {
        let erom = 0x1800_0F00;
        let mut map = BTreeMap::new();
        map.insert(ENUM_BASE, 1 << 28 | 8 << 16 | 0x4350);
        map.insert(ENUM_BASE + 0xFC, erom);
        let words = [
            component_a(CORE_CHIPCOMMON),
            component_b(1, 0, 52),
            DMP_DESC_MASTER_PORT,
            address(0x1800_0000, 0, 0),
            address(0x2000_0000, 0, 0) | DMP_DESC_ADDRSIZE_GT32,
            0x0000_0001,
            address(0x1810_0000, 3, 0),
            component_a(CORE_ARM_CR4),
            component_b(0, 1, 2),
            address(0x1800_2000, 0, 1),
            address(0x1810_2000, 2, 0),
            component_a(0x123),
            component_b(0, 0, 1),
            component_a(CORE_PMU),
            component_b(0, 0, 28),
            address(0x1801_2000, 0, 0),
            address(0x1811_2000, 2, 0),
            DMP_DESC_EOT,
        ];
        for (i, word) in words.iter().enumerate() {
            map.insert(erom + 4 * i as u32, *word);
        }
        Rom(map)
    }

    #[test]
    fn the_chip_id_and_cores_come_from_chipcommon_and_the_erom() {
        let mut rom = bcm4350();
        assert_eq!(
            chip_id(&mut rom).unwrap(),
            ChipId {
                chip: 0x4350,
                revision: 8
            }
        );
        let cores = scan(&mut rom).unwrap();
        assert_eq!(
            cores,
            [
                Core {
                    id: CORE_CHIPCOMMON,
                    revision: 52,
                    base: 0x1800_0000,
                    wrapper: 0x1810_0000
                },
                Core {
                    id: CORE_ARM_CR4,
                    revision: 2,
                    base: 0x1800_2000,
                    wrapper: 0x1810_2000
                },
                Core {
                    id: CORE_PMU,
                    revision: 28,
                    base: 0x1801_2000,
                    wrapper: 0x1811_2000
                },
            ]
        );
    }

    #[test]
    fn a_dead_window_an_sb_bus_and_an_endless_rom_are_refused() {
        let mut dead = Rom(BTreeMap::from([(ENUM_BASE, u32::MAX)]));
        assert_eq!(chip_id(&mut dead), Err(Error::ReadFailed));
        let mut sb = Rom(BTreeMap::from([(ENUM_BASE, 0x4329)]));
        assert_eq!(chip_id(&mut sb), Err(Error::NotAxi));
        // Every word a valid empty-component pair: no end-of-table.
        let mut endless = Rom(BTreeMap::from([(ENUM_BASE + 0xFC, 0x1000)]));
        for i in 0..5000u32 {
            endless.0.insert(0x1000 + 4 * i, 0x0000_0011);
        }
        assert!(matches!(scan(&mut endless), Err(Error::Erom(_))));
    }
}
