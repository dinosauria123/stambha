// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2020  Realtek Corporation
//! The RTL8852BE's half of the PCIe pre-init, post-init and deinit
//! (`rtw89_pci_ops_mac_pre_init_ax`, `pci.c:3070-3144`, for
//! `rtw8852b_pci_info`, `rtw8852be.c:13-67`): the 885xB PHY steps the
//! RTL8852C skips, the PCIe PHY's MDIO window (`rtw89_pci_check_mdio` and
//! friends, `pci.c:2120-2231`), byte access to the function's own config
//! space through the chip's DBI window (`rtw89_dbi_read8`/`_write8`,
//! `pci.c:2233-2278`), the non-V1 `rtw89_pci_mode_op` (`pci.c:2953`) and
//! `rtw89_pci_ltr_set` (`pci.c:3150`). Experimental: none of it has run on
//! an RTL8852BE.
//!
//! Linux reaches config space with `pci_read_config_byte` and falls back to
//! DBI for this chip family only when that fails; here every config byte
//! goes through DBI, which reads and writes the same register from the
//! chip's side, so the register window stays the only path to the device.
use super::io::{AxError, AxIo, Polled, clear32, field32, poll_sample, poll_sample_atomic, set32};

// reg.h / pci.h (pinned rtw89), PCIe AX, non-V1.
const R_AX_SYS_PW_CTRL: u32 = 0x0004;
const B_AX_PSUS_OFF_CAPC_EN: u32 = 1 << 14;
const R_AX_SYS_SDIO_CTRL: u32 = 0x0070;
const B_AX_PCIE_DIS_L2_CTRL_LDO_HCI: u32 = 1 << 15;
const B_AX_PCIE_DIS_WLSUS_AFT_PDN: u32 = 1 << 14;
const R_AX_PCIE_INIT_CFG1: u32 = 0x1000;
const B_AX_PCIE_RXRST_KEEP_REG: u32 = 1 << 23;
const B_AX_PCIE_TXRST_KEEP_REG: u32 = 1 << 22;
const B_AX_RXBD_MODE: u32 = 1 << 18;
const B_AX_PCIE_MAX_RXDMA_MASK: u32 = 0x0001_C000; // GENMASK(16, 14)
const B_AX_LATENCY_CONTROL: u32 = 1 << 12;
const B_AX_PCIE_MAX_TXDMA_MASK: u32 = 0x0000_0700; // GENMASK(10, 8)
const R_AX_PCIE_INIT_CFG2: u32 = 0x1004;
const B_AX_WD_ITVL_IDLE: u32 = 0x0F00_0000; // GENMASK(27, 24)
const B_AX_WD_ITVL_ACT: u32 = 0x000F_0000; // GENMASK(19, 16)
const R_AX_PCIE_PS_CTRL: u32 = 0x1008;
const B_AX_L1OFF_PWR_OFF_EN: u32 = 1 << 5;
const R_AX_DBI_FLAG: u32 = 0x1090;
const R_AX_DBI_WDATA: u32 = 0x1094;
const R_AX_DBI_RDATA: u32 = 0x1098;
/// `B_AX_DBI_RFLAG` (bit 17) and `B_AX_DBI_WFLAG` (bit 16) as the byte at
/// `R_AX_DBI_FLAG + 2` holds them.
const DBI_RFLAG_BYTE: u8 = 1 << 1;
const DBI_WFLAG_BYTE: u8 = 1 << 0;
const B_AX_DBI_ADDR_MSK: u16 = 0x0FFC; // GENMASK(11, 2)
const B_AX_DBI_WREN_SHIFT: u32 = 12; // GENMASK(15, 12)
const R_AX_MDIO_CFG: u32 = 0x10A0;
const R_AX_MDIO_WDATA: u32 = 0x10A4;
const R_AX_MDIO_RDATA: u32 = 0x10A6;
const B_AX_MDIO_PHY_ADDR_MASK: u16 = 0x3000; // GENMASK(13, 12)
const B_AX_MDIO_RFLAG: u16 = 1 << 9;
const B_AX_MDIO_WFLAG: u16 = 1 << 8;
const R_AX_PCIE_DBG_CTRL: u32 = 0x11C0;
const B_AX_ASFF_FULL_NO_STK: u32 = 1 << 1;
const B_AX_EN_STUCK_DBG: u32 = 1 << 0;
const R_AX_LBC_WATCHDOG: u32 = 0x11D8;
const B_AX_LBC_TIMER: u32 = 0xF0; // GENMASK(7, 4)
const B_AX_LBC_FLAG: u32 = 1 << 1;
const B_AX_LBC_EN: u32 = 1 << 0;
const R_AX_PCIE_EXP_CTRL: u32 = 0x13F0;
const B_AX_MAX_TAG_NUM: u32 = 0x0007_0000; // GENMASK(18, 16)
const B_AX_SIC_EN_FORCE_CLKREQ: u32 = 1 << 4;
const R_AX_TX_ADDRESS_INFO_MODE_SETTING: u32 = 0x8810;
const B_AX_HOST_ADDR_INFO_8B_SEL: u32 = 1 << 0;
const R_AX_PKTIN_SETTING: u32 = 0x9A00;
const B_AX_WD_ADDR_INFO_LENGTH: u32 = 1 << 1;
const R_AX_LTR_CTRL_0: u32 = 0x8410;
const B_AX_LTR_SPACE_IDX_MASK: u32 = 0x3000; // GENMASK(13, 12)
const B_AX_LTR_IDLE_TIMER_IDX_MASK: u32 = 0x0700; // GENMASK(10, 8)
const B_AX_LTR_WD_NOEMP_CHK: u32 = 1 << 6;
const B_AX_LTR_EN: u32 = 1 << 1;
const B_AX_LTR_HW_EN: u32 = 1 << 0;
const R_AX_LTR_CTRL_1: u32 = 0x8414;
const B_AX_LTR_RX1_TH_MASK: u32 = 0x0FFF_0000; // GENMASK(27, 16)
const B_AX_LTR_RX0_TH_MASK: u32 = 0x0FFF; // GENMASK(11, 0)
const R_AX_LTR_IDLE_LATENCY: u32 = 0x8418;
const R_AX_LTR_ACTIVE_LATENCY: u32 = 0x841C;

// PCIe PHY (MDIO) registers and settings.
const RAC_REG_REV2: u8 = 0x1B;
const BAC_CMU_EN_DLY_MASK: u16 = 0xF000; // GENMASK(15, 12)
const PCIE_DPHY_DLY_25US: u16 = 0x1;
const RAC_REG_FLD_0: u8 = 0x1D;
const BAC_AUTOK_N_MASK: u16 = 0x000C; // GENMASK(3, 2)
const PCIE_AUTOK_4: u16 = 0x3;
const RAC_CTRL_PPR_V1: u8 = 0x30;
const B_AX_CALIB_EN: u16 = 1 << 13;
// Config space.
const RTW89_PCIE_PHY_RATE: u16 = 0x82;
const RTW89_PCIE_PHY_RATE_MASK: u8 = 0x3;
const RTW89_PCIE_L1_CTRL: u16 = 0x0719;
const RTW89_PCIE_BIT_L1: u8 = 1 << 3;

/// `rtw8852b_pci_info` (`rtw8852be.c:13-41`).
const TX_BURST_2048B: u32 = 7;
const RX_BURST_128B: u32 = 3;
const TAG_NUM_8: u32 = 7;
const WD_DMA_INTVL_256NS: u32 = 1;
const LBC_TMR_2MS: u32 = 8;
/// `PCI_LTR_SPC_500US`, `PCI_LTR_IDLE_TIMER_3_2MS` (`reg.h:594-601`).
const LTR_SPC_500US: u32 = 2;
const LTR_IDLE_TIMER_3_2MS: u32 = 7;
const LTR_RX_TH: u32 = 0x28;
const LTR_IDLE_LATENCY: u32 = 0x9003_9003;
const LTR_ACTIVE_LATENCY: u32 = 0x880B_880B;

/// `read_poll_timeout(.., 10, 2000)` of `rtw89_pci_check_mdio`.
const MDIO_POLL_INTERVAL_US: u64 = 10;
const MDIO_POLL_TIMEOUT_US: u64 = 2000;
/// `read_poll_timeout_atomic(.., 10, 10 * RTW89_PCI_WR_RETRY_CNT)` of DBI.
const DBI_POLL_INTERVAL_US: u64 = 10;
const DBI_POLL_TIMEOUT_US: u64 = 10 * 20;

/// `enum rtw89_pcie_phy`.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PhyGen {
    Gen1,
    Gen2,
}

/// `rtw89_pci_check_mdio` (`pci.c:2120`): select `addr` on its page of the
/// PHY of `phy`, raise `rw_bit` and wait for the PHY to clear it.
fn check_mdio<I: AxIo + ?Sized>(
    io: &mut I,
    addr: u8,
    phy: PhyGen,
    rw_bit: u16,
) -> Result<(), AxError> {
    io.write8(R_AX_MDIO_CFG, addr & 0x1F)?;
    let page = match (phy, addr < 0x20) {
        (PhyGen::Gen1, true) => 0,
        (PhyGen::Gen1, false) => 1,
        (PhyGen::Gen2, true) => 2,
        (PhyGen::Gen2, false) => 3,
    };
    let val = io.read16(R_AX_MDIO_CFG)?;
    let val = (val & !B_AX_MDIO_PHY_ADDR_MASK) | (page << 12);
    io.write16(R_AX_MDIO_CFG, val)?;
    let val = io.read16(R_AX_MDIO_CFG)?;
    io.write16(R_AX_MDIO_CFG, val | rw_bit)?;
    match poll_sample(
        io,
        MDIO_POLL_INTERVAL_US,
        MDIO_POLL_TIMEOUT_US,
        |io| io.read16(R_AX_MDIO_CFG),
        |v| v & rw_bit == 0,
    )? {
        Polled::Met(_) => Ok(()),
        Polled::Expired(_) => Err(AxError::Timeout {
            register: R_AX_MDIO_CFG,
            mask: u32::from(rw_bit),
        }),
    }
}

/// `rtw89_read16_mdio`.
pub fn read16_mdio<I: AxIo + ?Sized>(io: &mut I, addr: u8, phy: PhyGen) -> Result<u16, AxError> {
    check_mdio(io, addr, phy, B_AX_MDIO_RFLAG)?;
    io.read16(R_AX_MDIO_RDATA)
}

/// `rtw89_write16_mdio`.
pub fn write16_mdio<I: AxIo + ?Sized>(
    io: &mut I,
    addr: u8,
    data: u16,
    phy: PhyGen,
) -> Result<(), AxError> {
    io.write16(R_AX_MDIO_WDATA, data)?;
    check_mdio(io, addr, phy, B_AX_MDIO_WFLAG)
}

/// `rtw89_write16_mdio_mask`.
fn write16_mdio_mask<I: AxIo + ?Sized>(
    io: &mut I,
    addr: u8,
    mask: u16,
    data: u16,
    phy: PhyGen,
) -> Result<(), AxError> {
    let val = read16_mdio(io, addr, phy)?;
    let shift = mask.trailing_zeros();
    write16_mdio(io, addr, (val & !mask) | ((data << shift) & mask), phy)
}

fn dbi_wait<I: AxIo + ?Sized>(io: &mut I) -> Result<(), AxError> {
    match poll_sample_atomic(
        io,
        DBI_POLL_INTERVAL_US,
        DBI_POLL_TIMEOUT_US,
        false,
        |io| io.read8(R_AX_DBI_FLAG + 2),
        |flag| flag == 0,
    )? {
        Polled::Met(_) => Ok(()),
        Polled::Expired(_) => Err(AxError::Timeout {
            register: R_AX_DBI_FLAG + 2,
            mask: 0xFF,
        }),
    }
}

/// `rtw89_dbi_read8` (`pci.c:2256`): a config space byte, read by the chip.
pub fn config_read8<I: AxIo + ?Sized>(io: &mut I, addr: u16) -> Result<u8, AxError> {
    io.write16(R_AX_DBI_FLAG, addr & B_AX_DBI_ADDR_MSK)?;
    io.write8(R_AX_DBI_FLAG + 2, DBI_RFLAG_BYTE)?;
    dbi_wait(io)?;
    io.read8(R_AX_DBI_RDATA + u32::from(addr & 3))
}

/// `rtw89_dbi_write8` (`pci.c:2233`): a config space byte, written by the
/// chip.
pub fn config_write8<I: AxIo + ?Sized>(io: &mut I, addr: u16, data: u8) -> Result<(), AxError> {
    let lsb = addr & 3;
    let write_addr = (addr & B_AX_DBI_ADDR_MSK) | (1 << lsb) << B_AX_DBI_WREN_SHIFT;
    io.write8(R_AX_DBI_WDATA + u32::from(lsb), data)?;
    io.write16(R_AX_DBI_FLAG, write_addr)?;
    io.write8(R_AX_DBI_FLAG + 2, DBI_WFLAG_BYTE)?;
    dbi_wait(io)
}

/// `rtw89_pci_auto_refclk_cal(rtwdev, false)` (`pci.c:2400`): the link's
/// PHY generation from config 0x82, L1 held off around the step, and the
/// PHY's reference clock calibration turned off. A link that is neither
/// Gen1 nor Gen2 fails the pre-init, as in Linux.
fn auto_refclk_cal_off<I: AxIo + ?Sized>(io: &mut I) -> Result<(), AxError> {
    let phy = match config_read8(io, RTW89_PCIE_PHY_RATE)? & RTW89_PCIE_PHY_RATE_MASK {
        1 => PhyGen::Gen1,
        2 => PhyGen::Gen2,
        _ => return Err(AxError::Mac("PCIe PHY rate is neither Gen1 nor Gen2")),
    };
    let l1 = config_read8(io, RTW89_PCIE_L1_CTRL)?;
    let l1_held = l1 & RTW89_PCIE_BIT_L1 != 0;
    if l1_held {
        config_write8(io, RTW89_PCIE_L1_CTRL, l1 & !RTW89_PCIE_BIT_L1)?;
    }
    let calibrated = (|| {
        let val = read16_mdio(io, RAC_CTRL_PPR_V1, phy)?;
        if val & B_AX_CALIB_EN != 0 {
            write16_mdio(io, RAC_CTRL_PPR_V1, val & !B_AX_CALIB_EN, phy)?;
        }
        Ok(())
    })();
    // `end:` restores L1 whatever happened; its error replaces the step's.
    if l1_held {
        config_write8(io, RTW89_PCIE_L1_CTRL, l1)?;
    }
    calibrated
}

/// The RTL8852BE's steps of `rtw89_pci_ops_mac_pre_init_ax` up to the DMA
/// stop (`pci.c:3075-3111`), in Linux's order: `l1off_pwroff`,
/// `aphy_pwrcut`, `hci_ldo`, `dphy_delay`, `autok_x`,
/// `auto_refclk_cal(false)`, `power_wake_ax(true)`, `set_sic`, `set_lbc`,
/// `set_dbg` and `set_keep_reg`. The rest are the RTL8852A's or the
/// RTL8852C's (`rtw89_pci_ber` is a Dell quirk, not ported).
pub fn phy_pre_init<I: AxIo + ?Sized>(io: &mut I, wake: (u32, u32)) -> Result<(), AxError> {
    // rtw89_pci_l1off_pwroff (pci.c:2669).
    clear32(io, R_AX_PCIE_PS_CTRL, B_AX_L1OFF_PWR_OFF_EN)?;
    // rtw89_pci_aphy_pwrcut (pci.c:2699).
    clear32(io, R_AX_SYS_PW_CTRL, B_AX_PSUS_OFF_CAPC_EN)?;
    // rtw89_pci_hci_ldo (pci.c:2709), 885xB branch.
    set32(io, R_AX_SYS_SDIO_CTRL, B_AX_PCIE_DIS_L2_CTRL_LDO_HCI)?;
    clear32(io, R_AX_SYS_SDIO_CTRL, B_AX_PCIE_DIS_WLSUS_AFT_PDN)?;
    // rtw89_pci_dphy_delay (pci.c:2725); its result is ignored by Linux.
    let _ = write16_mdio_mask(
        io,
        RAC_REG_REV2,
        BAC_CMU_EN_DLY_MASK,
        PCIE_DPHY_DLY_25US,
        PhyGen::Gen1,
    );
    // rtw89_pci_autok_x (pci.c:2388).
    write16_mdio_mask(
        io,
        RAC_REG_FLD_0,
        BAC_AUTOK_N_MASK,
        PCIE_AUTOK_4,
        PhyGen::Gen1,
    )?;
    auto_refclk_cal_off(io)?;
    // rtw89_pci_power_wake_ax(true) (pci.c:2733).
    set32(io, wake.0, wake.1)?;
    // rtw89_pci_set_sic (pci.c:2786).
    clear32(io, R_AX_PCIE_EXP_CTRL, B_AX_SIC_EN_FORCE_CLKREQ)?;
    // rtw89_pci_set_lbc (pci.c:2795), lbc_en with a 2 ms timer.
    let lbc = io.read32(R_AX_LBC_WATCHDOG)?;
    let lbc = (lbc & !B_AX_LBC_TIMER) | (LBC_TMR_2MS << 4) | B_AX_LBC_FLAG | B_AX_LBC_EN;
    io.write32(R_AX_LBC_WATCHDOG, lbc)?;
    set32(io, R_AX_LBC_WATCHDOG, lbc)?;
    // rtw89_pci_set_dbg (pci.c:2841).
    set32(
        io,
        R_AX_PCIE_DBG_CTRL,
        B_AX_ASFF_FULL_NO_STK | B_AX_EN_STUCK_DBG,
    )?;
    field32(
        io,
        R_AX_PCIE_EXP_CTRL,
        B_AX_EN_STUCK_DBG | B_AX_ASFF_FULL_NO_STK,
        B_AX_EN_STUCK_DBG,
    )?;
    // rtw89_pci_set_keep_reg (pci.c:2858).
    set32(
        io,
        R_AX_PCIE_INIT_CFG1,
        B_AX_PCIE_TXRST_KEEP_REG | B_AX_PCIE_RXRST_KEEP_REG,
    )
}

/// `rtw89_pci_mode_op` (`pci.c:2953`) for `rtw8852b_pci_info`: no BD trunc
/// register, RXBD packet mode, 2048 B TX and 128 B RX bursts, multi-tag
/// latency control, eight tags, 256 ns WD DMA intervals, then the
/// trunc-mode address-info settings.
pub fn mode_op<I: AxIo + ?Sized>(io: &mut I) -> Result<(), AxError> {
    clear32(io, R_AX_PCIE_INIT_CFG1, B_AX_RXBD_MODE)?;
    field32(
        io,
        R_AX_PCIE_INIT_CFG1,
        B_AX_PCIE_MAX_TXDMA_MASK,
        TX_BURST_2048B,
    )?;
    field32(
        io,
        R_AX_PCIE_INIT_CFG1,
        B_AX_PCIE_MAX_RXDMA_MASK,
        RX_BURST_128B,
    )?;
    let val = io.read32(R_AX_PCIE_INIT_CFG1)? | B_AX_LATENCY_CONTROL;
    io.write32(R_AX_PCIE_INIT_CFG1, val)?;
    field32(io, R_AX_PCIE_EXP_CTRL, B_AX_MAX_TAG_NUM, TAG_NUM_8)?;
    field32(
        io,
        R_AX_PCIE_INIT_CFG2,
        B_AX_WD_ITVL_IDLE,
        WD_DMA_INTVL_256NS,
    )?;
    field32(
        io,
        R_AX_PCIE_INIT_CFG2,
        B_AX_WD_ITVL_ACT,
        WD_DMA_INTVL_256NS,
    )?;
    addr_info_8b(io)
}

/// The trunc-mode address-info settings of `rtw89_pci_mode_op`, which the
/// RTL8852B's post-init writes again (`pci.c:3249-3253`).
pub fn addr_info_8b<I: AxIo + ?Sized>(io: &mut I) -> Result<(), AxError> {
    set32(
        io,
        R_AX_TX_ADDRESS_INFO_MODE_SETTING,
        B_AX_HOST_ADDR_INFO_8B_SEL,
    )?;
    clear32(io, R_AX_PKTIN_SETTING, B_AX_WD_ADDR_INFO_LENGTH)
}

/// `rtw89_pci_ltr_set(rtwdev, true)` (`pci.c:3150`) once
/// `rtw89_pci_dev_ltr_enabled` held: read and check four LTR registers, then
/// program them. Disabling does nothing on this chip.
pub fn ltr_set<I: AxIo + ?Sized>(io: &mut I) -> Result<(), AxError> {
    for reg in [
        R_AX_LTR_CTRL_0,
        R_AX_LTR_CTRL_1,
        R_AX_LTR_IDLE_LATENCY,
        R_AX_LTR_ACTIVE_LATENCY,
    ] {
        let value = io.read32(reg)?;
        // rtw89_pci_ltr_is_err_reg_val (pci.h:1731).
        if value == u32::MAX || value == 0xEAEA_EAEA {
            return Err(AxError::Mac("LTR register reads an error value"));
        }
    }
    set32(
        io,
        R_AX_LTR_CTRL_0,
        B_AX_LTR_HW_EN | B_AX_LTR_EN | B_AX_LTR_WD_NOEMP_CHK,
    )?;
    field32(io, R_AX_LTR_CTRL_0, B_AX_LTR_SPACE_IDX_MASK, LTR_SPC_500US)?;
    field32(
        io,
        R_AX_LTR_CTRL_0,
        B_AX_LTR_IDLE_TIMER_IDX_MASK,
        LTR_IDLE_TIMER_3_2MS,
    )?;
    field32(io, R_AX_LTR_CTRL_1, B_AX_LTR_RX0_TH_MASK, LTR_RX_TH)?;
    field32(io, R_AX_LTR_CTRL_1, B_AX_LTR_RX1_TH_MASK, LTR_RX_TH)?;
    io.write32(R_AX_LTR_IDLE_LATENCY, LTR_IDLE_LATENCY)?;
    io.write32(R_AX_LTR_ACTIVE_LATENCY, LTR_ACTIVE_LATENCY)
}

#[cfg(test)]
mod tests;
