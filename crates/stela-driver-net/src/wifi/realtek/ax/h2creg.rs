// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2019-2020  Realtek Corporation
//! The register mailbox to the firmware (pinned rtw89/fw.c:9178-9282) and
//! the TX scheduler pause the RTL8852BE's calibrations take through it:
//! - [`H2cReg::exchange`] is `rtw89_fw_msg_reg` with both an H2C and a C2H
//!   message (fw.c:9256-9282): `rtw89_fw_write_h2c_reg` (:9178-9209) waits
//!   for `R_AX_H2CREG_CTRL` to read 0, writes the four `R_AX_H2CREG_DATA`
//!   words, the H2C counter in `R_AX_UDM1` [11:8] and the trigger; then
//!   `rtw89_fw_read_c2h_reg` (:9211-9254) waits for `R_AX_C2HREG_CTRL` to read
//!   non-zero, reads the four `R_AX_C2HREG_DATA` words, clears the control
//!   byte and writes the C2H counter in `R_AX_UDM1` [15:12];
//! - [`stop_sch_tx`] is the RTL8852BE's `stop_sch_tx`, `rtw89_mac_stop_sch_tx`
//!   (mac.c:3403-3442) with `RTW89_SCH_TX_SEL_ALL` on MAC 0, and
//!   [`resume_sch_tx`] its `resume_sch_tx`, `rtw89_mac_resume_sch_tx`
//!   (mac.c:3485-3494) (rtw8852b.c:895-896). Both go through
//!   `rtw89_set_hw_sch_tx_en` (mac.c:3363-3383), which, with the firmware
//!   running (`RTW89_FLAG_FW_RDY`), asks the firmware with
//!   `rtw89_hw_sch_tx_en_h2c` (mac.c:3337-3361) instead of writing
//!   `R_AX_CTN_TXEN`.
//!
//! Linux ignores what these return where the RTL8852BE's calibrations call
//! them (rtw8852b_rfk.c:3785, 3790): a disabled CMAC, a mailbox the firmware
//! never empties, a reply that never comes or one of another kind. Stela
//! fails the step instead, as it does for the RTL8852CE's scheduler pause
//! (`super::channel`): the calibration after it would run with TX live.
//!
//! This module grants no other H2C register message and no C2H register
//! message the firmware sends unasked.
use super::cmac::check_cmac_en;
use super::io::{self, AxError, AxIo, Polled, poll_sample, poll_sample_atomic};

/// `R_AX_H2CREG_DATA0`..`3`, `R_AX_C2HREG_DATA0`..`3`, `R_AX_H2CREG_CTRL`
/// and `R_AX_C2HREG_CTRL` (reg.h:533-544), the RTL8852BE's `h2c_regs`,
/// `c2h_regs`, `h2c_ctrl_reg` and `c2h_ctrl_reg` (rtw8852b.c:124-132,
/// 1060-1065).
const R_AX_H2CREG_DATA: [u32; 4] = [0x8140, 0x8144, 0x8148, 0x814C];
const R_AX_C2HREG_DATA: [u32; 4] = [0x8150, 0x8154, 0x8158, 0x815C];
const R_AX_H2CREG_CTRL: u32 = 0x8160;
const R_AX_C2HREG_CTRL: u32 = 0x8164;
/// `B_AX_H2CREG_TRIGGER` (reg.h:542).
const B_AX_H2CREG_TRIGGER: u8 = 1 << 0;
/// `R_AX_UDM1 + 1` with `B_AX_UDM1_HALMAC_H2C_DEQ_CNT_MASK >> 8` and
/// `B_AX_UDM1_HALMAC_C2H_ENQ_CNT_MASK >> 8` (reg.h:244-247), the
/// `h2c_counter_reg` and `c2h_counter_reg` (rtw8852b.c:1061, 1064).
const R_AX_UDM1_CNT: u32 = 0x01F4 + 1;
const H2C_COUNTER_MASK: u8 = 0x0F;
const C2H_COUNTER_MASK: u8 = 0xF0;
/// `RTW89_H2CREG_HDR_FUNC_MASK` [6:0] and `RTW89_H2CREG_HDR_LEN_MASK`
/// [11:8] (fw.h:101-102); the C2H header has the same two fields
/// (fw.h:25-27).
const HDR_FUNC_MASK: u32 = 0x7F;
const HDR_LEN_SHIFT: u32 = 8;
/// `RTW89_H2CREG_HDR_LEN` (fw.h:120).
const H2CREG_HDR_LEN: u32 = 2;
/// `RTW89_C2H_TIMEOUT` (fw.h:121), the reply wait on PCIe.
const C2H_TIMEOUT_US: u64 = 1_000_000;
/// `RTW89_FWCMD_H2CREG_FUNC_SCH_TX_EN` and
/// `RTW89_FWCMD_C2HREG_FUNC_TX_PAUSE_RPT` (fw.h:146-165).
const H2CREG_FUNC_SCH_TX_EN: u8 = 5;
const C2HREG_FUNC_TX_PAUSE_RPT: u8 = 4;
/// `RTW89_H2CREG_SCH_TX_EN_W0_EN` [31:16] and `_W1_MASK` [15:0]
/// (fw.h:109-110); `_W1_BAND` b16 is MAC 0's 0.
const SCH_TX_EN_W0_SHIFT: u32 = 16;
/// `struct rtw89_h2creg_sch_tx_en` is two words (fw.h:104-107).
const SCH_TX_EN_LEN: u32 = 8;
/// `R_AX_CTN_TXEN` (reg.h:2289) and `B_AX_CTN_TXEN_ALL_MASK` [15:0]
/// (reg.h:2307).
const R_AX_CTN_TXEN: u32 = 0xC348;
const B_AX_CTN_TXEN_ALL_MASK: u16 = 0xFFFF;

/// The driver's mailbox counters, `fw_info->h2c_counter` and
/// `c2h_counter`: a firmware download zeroes both (fw.c:2023-2024), and
/// each message advances its own. Only their low four bits reach the chip.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct H2cReg {
    h2c: u8,
    c2h: u8,
}

impl H2cReg {
    /// The counters a successful download leaves: both 0.
    pub const fn after_download() -> Self {
        Self { h2c: 0, c2h: 0 }
    }

    /// The H2C and C2H counters, as the driver holds them (eight bits).
    pub const fn counters(&self) -> (u8, u8) {
        (self.h2c, self.c2h)
    }

    /// `rtw89_fw_msg_reg(h2c, c2h)` for message `func` whose content is
    /// `content_len` bytes after the header, in `words` (header bits clear).
    /// Returns the reply's four words. A mailbox the firmware has not
    /// emptied within 5 ms (`read_poll_timeout(.., 1000, 5000)`) fails with
    /// a timeout on `R_AX_H2CREG_CTRL`, before anything is written; a reply
    /// that does not come within 1 s (`read_poll_timeout_atomic(.., 1,
    /// RTW89_C2H_TIMEOUT)`) with a timeout on `R_AX_C2HREG_CTRL`, as Linux
    /// returns `-ETIMEDOUT` for both. The counters advance as Linux's do:
    /// the H2C one once the message is written, the C2H one once a reply is
    /// read.
    pub fn exchange<I: AxIo + ?Sized>(
        &mut self,
        io: &mut I,
        func: u8,
        content_len: u32,
        mut words: [u32; 4],
    ) -> Result<[u32; 4], AxError> {
        let free = poll_sample(io, 1000, 5000, |io| io.read8(R_AX_H2CREG_CTRL), |v| v == 0)?;
        if let Polled::Expired(_) = free {
            return Err(AxError::Timeout {
                register: R_AX_H2CREG_CTRL,
                mask: 0xFF,
            });
        }
        let len = (content_len + H2CREG_HDR_LEN).div_ceil(4);
        words[0] = (words[0] & !(HDR_FUNC_MASK | (0xF << HDR_LEN_SHIFT)))
            | (u32::from(func) & HDR_FUNC_MASK)
            | ((len & 0xF) << HDR_LEN_SHIFT);
        for (reg, word) in R_AX_H2CREG_DATA.into_iter().zip(words) {
            io.write32(reg, word)?;
        }
        self.h2c = self.h2c.wrapping_add(1);
        io::field8(io, R_AX_UDM1_CNT, H2C_COUNTER_MASK, self.h2c)?;
        io.write8(R_AX_H2CREG_CTRL, B_AX_H2CREG_TRIGGER)?;

        let reply = poll_sample_atomic(
            io,
            1,
            C2H_TIMEOUT_US,
            false,
            |io| io.read8(R_AX_C2HREG_CTRL),
            |v| v != 0,
        )?;
        if let Polled::Expired(_) = reply {
            return Err(AxError::Timeout {
                register: R_AX_C2HREG_CTRL,
                mask: 0xFF,
            });
        }
        let mut c2h = [0u32; 4];
        for (word, reg) in c2h.iter_mut().zip(R_AX_C2HREG_DATA) {
            *word = io.read32(reg)?;
        }
        io.write8(R_AX_C2HREG_CTRL, 0)?;
        self.c2h = self.c2h.wrapping_add(1);
        io::field8(io, R_AX_UDM1_CNT, C2H_COUNTER_MASK, self.c2h)?;
        Ok(c2h)
    }
}

/// `rtw89_set_hw_sch_tx_en(MAC_0, tx_en, mask)` with the firmware running:
/// the CMAC check, then `rtw89_hw_sch_tx_en_h2c`, whose reply must be a
/// TX_PAUSE_RPT.
fn set_sch_tx_en<I: AxIo + ?Sized>(
    io: &mut I,
    regs: &mut H2cReg,
    tx_en: u16,
    mask: u16,
) -> Result<(), AxError> {
    check_cmac_en(io)?;
    let words = [
        u32::from(tx_en) << SCH_TX_EN_W0_SHIFT,
        u32::from(mask),
        0,
        0,
    ];
    let reply = regs.exchange(
        io,
        H2CREG_FUNC_SCH_TX_EN,
        SCH_TX_EN_LEN - H2CREG_HDR_LEN,
        words,
    )?;
    if (reply[0] & HDR_FUNC_MASK) as u8 != C2HREG_FUNC_TX_PAUSE_RPT {
        return Err(AxError::Mac(
            "the firmware answered SCH_TX_EN with another C2H register message",
        ));
    }
    Ok(())
}

/// `rtw89_mac_stop_sch_tx(MAC_0, .., RTW89_SCH_TX_SEL_ALL)`: read
/// `R_AX_CTN_TXEN` as it is (`tx_en`), then ask the firmware to clear every
/// TX enable. Returns `tx_en` for [`resume_sch_tx`].
pub fn stop_sch_tx<I: AxIo + ?Sized>(io: &mut I, regs: &mut H2cReg) -> Result<u16, AxError> {
    let tx_en = io.read16(R_AX_CTN_TXEN)?;
    set_sch_tx_en(io, regs, 0, B_AX_CTN_TXEN_ALL_MASK)?;
    Ok(tx_en)
}

/// [`stop_sch_tx`]'s same accesses, for a caller that goes on after a
/// failure as Linux's per-channel calibrations do: `tx_en` when its read
/// succeeded (`None` and that error otherwise, nothing asked), and how the
/// firmware's clearing went.
pub fn stop_sch_tx_reporting<I: AxIo + ?Sized>(
    io: &mut I,
    regs: &mut H2cReg,
) -> (Option<u16>, Result<(), AxError>) {
    match io.read16(R_AX_CTN_TXEN) {
        Ok(tx_en) => (
            Some(tx_en),
            set_sch_tx_en(io, regs, 0, B_AX_CTN_TXEN_ALL_MASK),
        ),
        Err(error) => (None, Err(error)),
    }
}

/// `rtw89_mac_resume_sch_tx(MAC_0, tx_en)`: ask the firmware to restore
/// every TX enable to `tx_en`.
pub fn resume_sch_tx<I: AxIo + ?Sized>(
    io: &mut I,
    regs: &mut H2cReg,
    tx_en: u16,
) -> Result<(), AxError> {
    set_sch_tx_en(io, regs, tx_en, B_AX_CTN_TXEN_ALL_MASK)
}

#[cfg(test)]
mod tests;
