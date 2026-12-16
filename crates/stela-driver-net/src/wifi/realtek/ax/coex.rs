// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2019-2020  Realtek Corporation
// Copyright(c) 2019-2022  Realtek Corporation
//! The hardware end state of Linux's Bluetooth coexistence start for an
//! RTL8852C whose BT is off, as `rtw89_btc_ntfy_init(BTC_MODE_NORMAL)`
//! leaves it (pinned rtw89/coex.c:8723). Only registers are written; the
//! coex firmware commands (the H2Cs of `_fw_set_drv_info`, `btc_fw_set_monreg`
//! and the slot and policy sets) are not sent, and the driver's own coex
//! state is not kept. [`init`] runs, in this order:
//! 1. `rtw8852c_btc_init_cfg` (rtw8852c.c:2693-2736): `rtw89_mac_coex_init_v1`
//!    (mac.c:6461-6482) for the RTK mode, `rtw8852c_btc_set_wl_pri` for the
//!    TX response and beacon (rtw8852c.c:2738-2759), `RR_WLSEL` cleared on
//!    both paths, the TRX mask table of `rtw8852c_set_trx_mask`
//!    (rtw8852c.c:2685-2691), the PTA break table and the BT counter;
//! 2. `_action_wl_init` (coex.c:5721): `_set_ant(BTC_ANT_WINIT)` with BT
//!    seen as off, which is `_set_gnt(WL SW high, BT SW low)`
//!    (coex.c:5650-5655, 3616-3747) through `rtw89_mac_cfg_gnt_v1`
//!    (mac.c:6530-6580) into `R_AX_GNT_SW_CTRL`, then `_set_bt_plut`
//!    (coex.c:5572-5601) through `rtw89_mac_cfg_plt_ax` (mac.c:6583-6606);
//! 3. `_set_wl_preagc_ctrl` (coex.c:6257-6340), which with BT off reaches
//!    `rtw8852c_ctrl_nbtg_bt_tx(false)` (rtw8852c.c:2522-2550);
//! 4. the scoreboard write queued by `_write_scbd` and sent in
//!    `_action_common` (coex.c:6974-7009) as `rtw89_mac_cfg_sb`
//!    (mac.c:6608-6627).
//!
//! BT is off because `rtw89_btc_ntfy_init` sets `bt0.enable.now`, but
//! `_run_coex(BTC_RSN_NTFY_INIT)` first runs `_update_bt_scbd` (coex.c:8467),
//! which takes the BT scoreboard from `bt->scbd_c2h`; no BT C2H has arrived
//! at a first start, so `BTC_BSCB_ON` is clear. Every register here is
//! reached directly or through RF (SWSI); no BT-side indirect register is
//! written, so nothing here needs its own poll.
//!
//! [`radio_off`] is the register end state of the coex half of
//! `rtw89_core_stop`: the antenna handed to BT and the driver's scoreboard
//! bits cleared.
//!
//! This module grants no coex H2C, no BT-on grant, no TDMA or policy, no
//! second MAC and no RFK beyond [`rfk_notify`]'s register end state.
use super::bb;
use super::cmac::check_cmac_en;
use super::elements::RfPath;
use super::io::{AxError, AxIo, clear16, field32, set16, set32};
use super::rf::{self, RFREG_MASK};
use super::variant::Variant;

/// `R_AX_BTC_CFG` (reg.h:3618): `B_AX_BTC_EN` b31, `B_AX_BTG_LNA1_GAIN_SEL`
/// b16, `B_AX_BTC_MODE_MASK` [25:24] (`MAC_AX_RTK_MODE` is 0).
const R_AX_BTC_CFG: u32 = 0xDA00;
const BTC_EN_BTG_LNA1: u32 = 0x8001_0000;
const B_AX_BTC_MODE_MASK: u32 = 0x0300_0000;
const MAC_AX_RTK_MODE: u32 = 0;
/// `R_AX_RTK_MODE_CFG_V1` (reg.h:3635), `B_AX_SAMPLE_CLK_MASK` [7:0] and
/// `MAC_AX_RTK_RATE`.
const R_AX_RTK_MODE_CFG_V1: u32 = 0xDA04;
const B_AX_SAMPLE_CLK_MASK: u32 = 0xFF;
const MAC_AX_RTK_RATE: u32 = 5;
/// `R_AX_BT_CNT_CFG` (reg.h:3648): `B_AX_BT_CNT_EN` b0, `B_AX_BT_CNT_RST_V1`
/// b1.
const R_AX_BT_CNT_CFG: u32 = 0xDA10;
const BT_CNT_EN: u32 = 1;
const BT_CNT_EN_RST: u32 = 3;
/// `R_AX_CCA_CFG_0` (reg.h:2279): `B_AX_BTCCA_EN` b5,
/// `B_AX_BTCCA_BRK_TXOP_EN` b9.
const R_AX_CCA_CFG_0: u32 = 0xC340;
const B_AX_BTCCA_EN: u16 = 1 << 5;
const B_AX_BTCCA_BRK_TXOP_EN: u16 = 1 << 9;
/// `R_BTC_COEX_WL_REQ` (reg.h:3661): `B_BTC_RSP_ACK_HI` b10,
/// `B_BTC_TX_BCN_HI` b22.
const R_BTC_COEX_WL_REQ: u32 = 0xDA24;
const B_BTC_RSP_ACK_HI: u32 = 1 << 10;
const B_BTC_TX_BCN_HI: u32 = 1 << 22;
/// `R_AX_BT_BREAK_TABLE` (reg.h:3698) and `BTC_BREAK_PARAM` (reg.h:3671).
const R_AX_BT_BREAK_TABLE: u32 = 0xDA44;
const BTC_BREAK_PARAM: u32 = 0xF0FF_FFFF;
/// `R_AX_GNT_SW_CTRL` (reg.h:3707) and `R_AX_GNT_VAL_V1` (reg.h:3737).
const R_AX_GNT_SW_CTRL: u32 = 0xDA48;
const R_AX_GNT_VAL_V1: u32 = 0xDA4C;
/// `R_AX_BT_PLT` (reg.h:2623).
const R_AX_BT_PLT: u32 = 0xC67C;
/// `R_AX_SCOREBOARD` (reg.h:156) and its fields (reg.h:157-162).
const R_AX_SCOREBOARD: u32 = 0x00AC;
const B_AX_TOGGLE: u32 = 1 << 31;
const SB_FW_SHIFT: u32 = 24;
const B_MAC_AX_SB_FW_MASK: u32 = 0x7F00_0000;
const B_MAC_AX_SB_DRV_MASK: u32 = 0x00FF_FFFF;
const B_MAC_AX_BTGS1_NOTIFY: u32 = 1;
const MAC_AX_NOTIFY_TP_MAJOR: u32 = 0x81;
/// `fsleep(1000)` after a scoreboard write (mac.c:6626).
const SB_DELAY_US: u64 = 1000;

/// `RR_WLSEL`, `RR_LUTWE`, `RR_LUTWA` and `RR_LUTWD0` (reg.h:8563, 8808,
/// 8627, 8632).
const RR_WLSEL: u32 = 0x02;
const RR_LUTWE: u32 = 0xEF;
const RR_LUTWA: u32 = 0x33;
const RR_LUTWD0: u32 = 0x3F;
const LUTWE_OPEN: u32 = 0x2_0000;
/// `BTC_BT_SS_GROUP` and `BTC_BT_TX_GROUP` (coex.h:96-97).
const BT_SS_GROUP: u32 = 0;
const BT_TX_GROUP: u32 = 2;

/// The `R_AX_GNT_SW_CTRL` value of `rtw89_mac_cfg_gnt_v1` for both bands
/// with WL at SW high and BT at SW low: WL RFC S0/S1, RX, TX and BB VAL and
/// SWCTRL, BT RFC S0/S1, RX and TX SWCTRL with VAL 0, and `WL_ACT_SWCTRL`
/// (reg.h:3707-3729; mac.c:6530-6580).
pub const GNT_WL_ONLY: u32 = 0x0005_7DDF;
/// `B_AX_TX_PLT_GNT_WL | B_AX_RX_PLT_GNT_WL | B_AX_PLT_EN` (reg.h:2627-2635;
/// mac.c:6583-6606).
pub const PLT_GNT_WL: u16 = 0x0111;
/// The `R_AX_GNT_SW_CTRL` value of `rtw89_mac_cfg_gnt_v1` for both bands
/// with WL at SW low and BT at SW high (`_set_ant(BTC_ANT_WOFF)`,
/// coex.c:5663-5667): WL RFC S0/S1, RX, TX and BB SWCTRL with VAL 0, BT
/// RFC S0/S1, RX and TX SWCTRL and VAL, and `WL_ACT_SWCTRL`
/// (reg.h:3707-3729; mac.c:6530-6580).
pub const GNT_WL_OFF: u32 = 0x0007_D775;
/// `BTC_WSCB_ACTIVE | BTC_WSCB_ON | BTC_WSCB_BTLOG` (coex.c:805-818).
pub const SCBD_WL_ON: u32 = 0x4003;
/// `BTC_WSCB_WLRFK` (coex.c:815).
pub const SCBD_WLRFK: u32 = 1 << 11;

/// `rtw8852c_set_trx_mask` (rtw8852c.c:2685-2691).
fn set_trx_mask<I: AxIo + ?Sized>(
    io: &mut I,
    path: RfPath,
    group: u32,
    val: u32,
) -> Result<(), AxError> {
    rf::write_rf(io, path, RR_LUTWE, RFREG_MASK, LUTWE_OPEN)?;
    rf::write_rf(io, path, RR_LUTWA, RFREG_MASK, group)?;
    rf::write_rf(io, path, RR_LUTWD0, RFREG_MASK, val)?;
    rf::write_rf(io, path, RR_LUTWE, RFREG_MASK, 0)
}

/// `rtw8852c_btc_set_rfe`'s antenna type (rtw8852c.c:2609-2635): shared when
/// the RFE type is 0 or odd, dedicated when it is even and above 0.
fn shared_antenna(rfe: u8) -> bool {
    rfe == 0 || rfe % 2 == 1
}

/// `rtw89_mac_cfg_gnt_v1` for WL SW high and BT SW low, then
/// `rtw89_mac_cfg_plt_ax` for band 0, which first checks the CMAC.
fn grant_wl<I: AxIo + ?Sized>(io: &mut I) -> Result<(), AxError> {
    io.write32(R_AX_GNT_SW_CTRL, GNT_WL_ONLY)?;
    check_cmac_en(io)?;
    io.write16(R_AX_BT_PLT, PLT_GNT_WL)
}

/// `rtw8852c_ctrl_nbtg_bt_tx(false, PHY0)` (rtw8852c.c:2522-2550, the else
/// branch at :2536-2549).
fn nbtg_bt_tx_off<I: AxIo + ?Sized>(io: &mut I) -> Result<(), AxError> {
    bb::field32(io, 0x4C00, 0x3, 0)?;
    bb::field32(io, 0x4CC4, 0x3, 0)?;
    bb::field32(io, 0x4AD4, u32::MAX, 0x60)?;
    bb::field32(io, 0x4AE0, u32::MAX, 0x60)?;
    bb::field32(io, 0x4688, 0xFF00_0000, 0x1A)?;
    bb::field32(io, 0x476C, 0xFF00_0000, 0x1A)?;
    bb::field32(io, 0x4694, 0x0000_00FF, 0x2A)?;
    bb::field32(io, 0x4694, 0x0000_FF00, 0x2A)?;
    bb::field32(io, 0x4778, 0x0000_00FF, 0x2A)?;
    bb::field32(io, 0x4778, 0x0000_FF00, 0x2A)?;
    bb::field32(io, 0x4AE4, 0x00FF_FFFF, 0x79_E99E)?;
    bb::field32(io, 0x4AEC, 0x00FF_FFFF, 0x79_E99E)?;
    bb::field32(io, 0x469C, 0xFC00_0000, 0x26)?;
    bb::field32(io, 0x49F0, 0xFC00_0000, 0x26)
}

/// `rtw89_mac_cfg_sb` (mac.c:6608-6627) with the chip powered on: the
/// firmware's bits (b24-30) are kept with `B_MAC_AX_BTGS1_NOTIFY` cleared
/// and `MAC_AX_NOTIFY_TP_MAJOR` set, the driver's 24 bits become `scbd`, and
/// the toggle bit is set, then 1 ms is waited so the BT firmware sees it.
fn scoreboard<I: AxIo + ?Sized>(io: &mut I, scbd: u32) -> Result<(), AxError> {
    let rd = io.read32(R_AX_SCOREBOARD)?;
    let fw = (((rd & B_MAC_AX_SB_FW_MASK) >> SB_FW_SHIFT) & !B_MAC_AX_BTGS1_NOTIFY)
        | MAC_AX_NOTIFY_TP_MAJOR;
    io.write32(
        R_AX_SCOREBOARD,
        B_AX_TOGGLE | ((fw << SB_FW_SHIFT) & B_MAC_AX_SB_FW_MASK) | (scbd & B_MAC_AX_SB_DRV_MASK),
    )?;
    io.delay_us(SB_DELAY_US);
    Ok(())
}

/// The hardware end state of `rtw89_btc_ntfy_init(BTC_MODE_NORMAL)` with BT
/// off (see the module doc), for the efuse RFE type `rfe`. The CMAC must be
/// enabled (checked after the grant register is written, as Linux's
/// `rtw89_mac_cfg_plt_ax` does).
pub fn init<I: AxIo + ?Sized>(io: &mut I, rfe: u8) -> Result<(), AxError> {
    // rtw89_mac_coex_init_v1, RTK mode.
    set32(io, R_AX_BTC_CFG, BTC_EN_BTG_LNA1)?;
    set32(io, R_AX_BT_CNT_CFG, BT_CNT_EN)?;
    set16(io, R_AX_CCA_CFG_0, B_AX_BTCCA_EN)?;
    clear16(io, R_AX_CCA_CFG_0, B_AX_BTCCA_BRK_TXOP_EN)?;
    field32(io, R_AX_BTC_CFG, B_AX_BTC_MODE_MASK, MAC_AX_RTK_MODE)?;
    field32(
        io,
        R_AX_RTK_MODE_CFG_V1,
        B_AX_SAMPLE_CLK_MASK,
        MAC_AX_RTK_RATE,
    )?;
    // rtw8852c_btc_set_wl_pri: TX response, then beacon, high priority.
    set32(io, R_BTC_COEX_WL_REQ, B_BTC_RSP_ACK_HI)?;
    set32(io, R_BTC_COEX_WL_REQ, B_BTC_TX_BCN_HI)?;
    // RF gnt debug off.
    rf::write_rf(io, RfPath::A, RR_WLSEL, RFREG_MASK, 0)?;
    rf::write_rf(io, RfPath::B, RR_WLSEL, RFREG_MASK, 0)?;
    // The TRX mask table.
    if shared_antenna(rfe) {
        set_trx_mask(io, RfPath::A, BT_SS_GROUP, 0x5FF)?;
        set_trx_mask(io, RfPath::B, BT_SS_GROUP, 0x5FF)?;
        set_trx_mask(io, RfPath::A, BT_TX_GROUP, 0x5FF)?;
    } else {
        set_trx_mask(io, RfPath::A, BT_SS_GROUP, 0x5DF)?;
        set_trx_mask(io, RfPath::B, BT_SS_GROUP, 0x5DF)?;
    }
    // PTA break table, then the BT counter enable and reset.
    io.write32(R_AX_BT_BREAK_TABLE, BTC_BREAK_PARAM)?;
    set32(io, R_AX_BT_CNT_CFG, BT_CNT_EN_RST)?;
    // The WL-init grant, the pre-AGC off state, the scoreboard.
    grant_wl(io)?;
    nbtg_bt_tx_off(io)?;
    scoreboard(io, SCBD_WL_ON)
}

/// The register end state of `_ntfy_wl_rfk` (coex.c:9400-9462): on start the
/// WL grant again and the scoreboard with `BTC_WSCB_WLRFK` set, on stop the
/// scoreboard without it.
pub fn rfk_notify<I: AxIo + ?Sized>(io: &mut I, start: bool) -> Result<(), AxError> {
    if start {
        grant_wl(io)?;
        scoreboard(io, SCBD_WL_ON | SCBD_WLRFK)
    } else {
        scoreboard(io, SCBD_WL_ON)
    }
}

/// The register end state of the coex half of `rtw89_core_stop`
/// (core.c:6738, 6760) after [`init`], with BT off:
/// 1. `rtw89_btc_ntfy_radio_state(BTC_RFCTRL_WL_OFF)` (coex.c:9345-9396)
///    sets `rf_off` and queues `_write_scbd(BTC_ALL_BT, BTC_WSCB_ALL,
///    false)`, then `_run_coex(BTC_RSN_NTFY_RADIO_STATE)` takes
///    `_action_wl_off` (coex.c:8499-8502, 5729-5748): `_set_ant(WOFF)`,
///    forced by the reason (coex.c:5615-5618), writes [`GNT_WL_OFF`]
///    through `rtw89_mac_cfg_gnt_v1`; `rtw89_chip_cfg_ctrl_path` does no
///    I/O on the RTL8852C; `_set_bt_plut` writes the WL PLT through
///    `rtw89_mac_cfg_plt_ax` after its CMAC check (firmware 0.27.97 and up
///    has `fwlrole` 101, so it is not cached, coex.c:5581-5592). The policy
///    is H2C only, and the other `_action_common` steps find nothing
///    changed since [`init`]; its scoreboard write then sends the cleared
///    driver bits (coex.c:6704-6705, 6994-7000), as `scoreboard` with
///    `scbd` 0.
/// 2. `rtw89_btc_ntfy_poweroff` (coex.c:8671-8689) queues the same clear,
///    but its `_run_coex` returns early: `rf_off` did not change
///    (coex.c:8455-8464). It writes nothing of its own.
///
/// A failed CMAC check skips the PLT write and, as Linux's `_set_bt_plut`
/// ignores it, the scoreboard is still cleared; the first error is
/// returned.
pub fn radio_off<I: AxIo + ?Sized>(io: &mut I) -> Result<(), AxError> {
    io.write32(R_AX_GNT_SW_CTRL, GNT_WL_OFF)?;
    let plt = check_cmac_en(io).and_then(|()| io.write16(R_AX_BT_PLT, PLT_GNT_WL));
    scoreboard(io, 0)?;
    plt
}

/// `R_AX_GNT_VAL_V1` (reg.h:3737-3741): `GNT_WL_RFC_S0` b1, `S1` b2,
/// `GNT_BT_RFC_S0` b3, `S1` b4.
pub fn gnt<I: AxIo + ?Sized>(io: &mut I) -> Result<u32, AxError> {
    io.read32(R_AX_GNT_VAL_V1)
}

/// `R_AX_GNT_SW_CTRL` (reg.h:3707) read back: [`GNT_WL_ONLY`] once [`init`]
/// has run, unless the chip changed it.
pub fn gnt_sw<I: AxIo + ?Sized>(io: &mut I) -> Result<u32, AxError> {
    io.read32(R_AX_GNT_SW_CTRL)
}

// The RTL8852BE's coex registers (reg.h:81-126, 3051-3059, 3645-3803).
// Its grant lives behind the LTE indirect window, as on the RTL8852AE.
const R_AX_GPIO_MUXCFG: u32 = 0x0040;
const B_AX_ENBT: u8 = 1 << 5;
/// `B_AX_BTMODE_MASK` [7:6]; `MAC_AX_BT_MODE_0_3` is 0.
const B_AX_BTMODE_MASK: u8 = 0xC0;
/// `R_AX_SYS_SDIO_CTRL + 3`, whose b2 is `B_AX_LTE_MUX_CTRL_PATH >> 24`.
const R_AX_SYS_SDIO_CTRL_3: u32 = 0x0073;
const LTE_MUX_CTRL_PATH: u8 = 1 << 2;
const R_AX_TRXPTCL_RESP_0_3: u32 = 0xCC07;
/// `B_AX_RSP_CHK_BTCCA >> 24`.
const RSP_CHK_BTCCA: u8 = 1 << 1;
const R_AX_WL_PRI_MSK: u32 = 0xDA10;
const B_AX_PTA_WL_PRI_MASK_BCNQ: u32 = 1 << 8;
const R_AX_BTC_FUNC_EN: u32 = 0xDA20;
const B_AX_PTA_WL_TX_EN: u8 = 1 << 1;
const R_BTC_BREAK_TABLE: u32 = 0xDA2C;
const R_BTC_BT_COEX_MSK_TABLE: u32 = 0xDA30;
const B_BTC_PRI_MASK_TX_RESP_V1: u32 = 1 << 3;
const R_AX_BT_COEX_CFG_2: u32 = 0xDA34;
/// `B_AX_GNT_BT_POLARITY >> 8`.
const GNT_BT_POLARITY: u8 = 1;
const R_AX_CSR_MODE: u32 = 0xDA40;
const B_AX_STATIS_BT_EN: u32 = 1 << 2;
const B_AX_WL_ACT_MSK: u32 = 1 << 3;
const B_AX_BT_CNT_RST: u32 = 1 << 16;
const R_AX_TDMA_MODE: u32 = 0xDA4C;
const B_AX_RTK_BT_ENABLE: u8 = 1;
const R_AX_BT_COEX_CFG_5: u32 = 0xDA6C;
const B_AX_BT_RPT_SAMPLE_RATE_MASK: u8 = 0x3F;
const R_AX_LTE_CTRL: u32 = 0xDAF0;
const R_AX_LTE_WDATA: u32 = 0xDAF4;
const R_AX_LTE_RDATA: u32 = 0xDAF8;
/// `R_AX_LTE_CTRL + 3` b5: the window is ready (`rtw89_mac_write_lte`).
const LTE_READY: u8 = 1 << 5;
/// `read_poll_timeout(..., 50, 50000, ...)` of the LTE window (mac.c:91).
const LTE_POLL_US: (u64, u64) = (50, 50_000);
/// LTE addresses: `R_AX_LTE_SW_CFG_1` (the grant's SW control and value),
/// `R_AX_LTE_SW_CFG_2` with `B_AX_WL_RX_CTRL` b8, and `R_AX_GNT_VAL`.
pub const LTE_SW_CFG_1: u32 = 0x0038;
const LTE_SW_CFG_2: u32 = 0x003C;
const B_AX_WL_RX_CTRL: u32 = 1 << 8;
const LTE_GNT_VAL: u32 = 0x0054;
// TX power registers `rtw8852b_btc_set_wl_txpwr_ctrl` writes (reg.h:3493-3502):
// `B_AX_FORCE_PWR_BY_RATE_VALUE_MASK | _EN` and `B_AX_TXAGC_BT_MASK | _EN`.
const R_AX_PWR_RATE_CTRL: u32 = 0xD200;
const FORCE_PWR_BY_RATE_FIELDS: u32 = 0x3FF;
const R_AX_PWR_COEXT_CTRL: u32 = 0xD220;
const TXAGC_BT_FIELDS: u32 = 0xFFA;

/// `rtw89_mac_cfg_gnt` (mac.c:6490-6527) for both bands with WL at SW high
/// and BT at SW low, as `_set_ant(BTC_ANT_WINIT)` with BT off and
/// `_set_ant(BTC_ANT_WRFK)` ask for it: WL RFC and BB SW value and control,
/// BT RFC and BB SW control, on S0 (b8-b14) and S1 (b24-b30).
pub const GNT_WL_ONLY_8852B: u32 = 0x7700_7700;
/// `rtw89_mac_cfg_gnt` for WL at SW low and BT at SW high
/// (`_set_ant(BTC_ANT_WOFF)`): WL SW control, BT SW value and control.
pub const GNT_WL_OFF_8852B: u32 = 0xDD00_DD00;

/// `rtw89_mac_read_lte`/`rtw89_mac_write_lte`'s wait (mac.c:86-116): 50 us
/// polls of `R_AX_LTE_CTRL + 3` b5 for 50 ms. Linux goes on after a timeout
/// and returns the error, which `rtw89_mac_coex_init` stops on and
/// `rtw89_mac_cfg_gnt` returns; here a timeout fails the step before the
/// window is touched.
fn lte_ready<I: AxIo + ?Sized>(io: &mut I) -> Result<(), AxError> {
    let (interval, timeout) = LTE_POLL_US;
    match super::io::poll_sample(
        io,
        interval,
        timeout,
        |io| io.read8(R_AX_LTE_CTRL + 3),
        |v| v & LTE_READY != 0,
    )? {
        super::io::Polled::Met(_) => Ok(()),
        super::io::Polled::Expired(_) => Err(AxError::Timeout {
            register: R_AX_LTE_CTRL + 3,
            mask: u32::from(LTE_READY),
        }),
    }
}

/// `rtw89_mac_write_lte` (mac.c:86-100).
fn write_lte<I: AxIo + ?Sized>(io: &mut I, offset: u32, val: u32) -> Result<(), AxError> {
    lte_ready(io)?;
    io.write32(R_AX_LTE_WDATA, val)?;
    io.write32(R_AX_LTE_CTRL, 0xC00F_0000 | offset)
}

/// `rtw89_mac_read_lte` (mac.c:102-116).
fn read_lte<I: AxIo + ?Sized>(io: &mut I, offset: u32) -> Result<u32, AxError> {
    lte_ready(io)?;
    io.write32(R_AX_LTE_CTRL, 0x800F_0000 | offset)?;
    io.read32(R_AX_LTE_RDATA)
}

/// `rtw89_mac_coex_init` (mac.c:6366-6458) for the RTL8852B in RTK mode
/// with the inner direction (`__rtw8852bx_btc_init_cfg`'s `coex_params`).
fn coex_init_8852b<I: AxIo + ?Sized>(io: &mut I) -> Result<(), AxError> {
    super::io::set8(io, R_AX_GPIO_MUXCFG, B_AX_ENBT)?;
    super::io::set8(io, R_AX_BTC_FUNC_EN, B_AX_PTA_WL_TX_EN)?;
    super::io::set8(io, R_AX_BT_COEX_CFG_2 + 1, GNT_BT_POLARITY)?;
    super::io::set8(
        io,
        R_AX_CSR_MODE,
        (B_AX_STATIS_BT_EN | B_AX_WL_ACT_MSK) as u8,
    )?;
    super::io::set8(io, R_AX_CSR_MODE + 2, (B_AX_BT_CNT_RST >> 16) as u8)?;
    super::io::clear8(io, R_AX_TRXPTCL_RESP_0_3, RSP_CHK_BTCCA)?;
    let cca = io.read16(R_AX_CCA_CFG_0)?;
    io.write16(
        R_AX_CCA_CFG_0,
        (cca | B_AX_BTCCA_EN) & !B_AX_BTCCA_BRK_TXOP_EN,
    )?;
    let rx_ctrl = read_lte(io, LTE_SW_CFG_2)? & B_AX_WL_RX_CTRL;
    write_lte(io, LTE_SW_CFG_2, rx_ctrl)?;
    // RTW89_MAC_AX_COEX_RTK_MODE.
    let mux = io.read8(R_AX_GPIO_MUXCFG)?;
    io.write8(R_AX_GPIO_MUXCFG, mux & !B_AX_BTMODE_MASK)?;
    let tdma = io.read8(R_AX_TDMA_MODE)?;
    io.write8(R_AX_TDMA_MODE, tdma | B_AX_RTK_BT_ENABLE)?;
    let rate = io.read8(R_AX_BT_COEX_CFG_5)?;
    io.write8(
        R_AX_BT_COEX_CFG_5,
        (rate & !B_AX_BT_RPT_SAMPLE_RATE_MASK) | MAC_AX_RTK_RATE as u8,
    )?;
    // RTW89_MAC_AX_COEX_INNER.
    let dir = io.read8(R_AX_GPIO_MUXCFG + 1)?;
    io.write8(R_AX_GPIO_MUXCFG + 1, (dir & !(1 << 2)) | (1 << 1))
}

/// `rtw8852bx_set_trx_mask` (rtw8852b_common.c:1786-1793), the RTL8852C's
/// LUT write.
fn trx_masks_8852b<I: AxIo + ?Sized>(io: &mut I, rfe: u8) -> Result<(), AxError> {
    // rtw8852b_btc_set_rfe (rtw8852b.c:751-778) picks the antenna type as
    // the RTL8852C's does.
    let masks: [(RfPath, u32, u32); 4] = if shared_antenna(rfe) {
        [
            (RfPath::A, BT_SS_GROUP, 0x5FF),
            (RfPath::B, BT_SS_GROUP, 0x5FF),
            (RfPath::A, BT_TX_GROUP, 0x5FF),
            (RfPath::B, BT_TX_GROUP, 0x55F),
        ]
    } else {
        [
            (RfPath::A, BT_SS_GROUP, 0x5DF),
            (RfPath::B, BT_SS_GROUP, 0x5DF),
            (RfPath::A, BT_TX_GROUP, 0x5FF),
            (RfPath::B, BT_TX_GROUP, 0x5FF),
        ]
    };
    for (path, group, val) in masks {
        set_trx_mask(io, path, group, val)?;
    }
    Ok(())
}

/// `rtw89_mac_cfg_ctrl_path` (mac.c:6637-6645), which `_set_ant` calls with
/// `BTC_CTRL_BY_WL` (1) or `BTC_CTRL_BY_BT` (0).
fn ctrl_path_8852b<I: AxIo + ?Sized>(io: &mut I, wl: bool) -> Result<(), AxError> {
    let v = io.read8(R_AX_SYS_SDIO_CTRL_3)?;
    let v = if wl {
        v | LTE_MUX_CTRL_PATH
    } else {
        v & !LTE_MUX_CTRL_PATH
    };
    io.write8(R_AX_SYS_SDIO_CTRL_3, v)
}

/// `_set_ant` for WL at SW high and BT at SW low on the RTL8852B
/// (`BTC_ANT_WINIT` with BT off, `BTC_ANT_WRFK`): the grant through the LTE
/// window, the control path to WL, then `_set_bt_plut` for band 0 (this
/// firmware's coex `fwlrole` is 2, coex.c:289-296), which checks the CMAC.
fn grant_wl_8852b<I: AxIo + ?Sized>(io: &mut I) -> Result<(), AxError> {
    write_lte(io, LTE_SW_CFG_1, GNT_WL_ONLY_8852B)?;
    ctrl_path_8852b(io, true)?;
    check_cmac_en(io)?;
    io.write16(R_AX_BT_PLT, PLT_GNT_WL)
}

/// `__rtw8852bx_ctrl_nbtg_bt_tx(false)` (rtw8852b_common.c:1601-1606): the
/// `rtw8852bx_btc_preagc_dis_defs` table (:156-171).
fn nbtg_bt_tx_off_8852b<I: AxIo + ?Sized>(io: &mut I) -> Result<(), AxError> {
    bb::field32(io, 0x46D0, 0x3, 0)?;
    bb::field32(io, 0x4790, 0x3, 0)?;
    bb::field32(io, 0x4AD4, u32::MAX, 0x60)?;
    bb::field32(io, 0x4AE0, u32::MAX, 0x60)?;
    bb::field32(io, 0x4688, 0xFF00_0000, 0x1A)?;
    bb::field32(io, 0x476C, 0xFF00_0000, 0x1A)?;
    bb::field32(io, 0x4694, 0x0000_00FF, 0x2A)?;
    bb::field32(io, 0x4694, 0x0000_FF00, 0x2A)?;
    bb::field32(io, 0x4778, 0x0000_00FF, 0x2A)?;
    bb::field32(io, 0x4778, 0x0000_FF00, 0x2A)?;
    bb::field32(io, 0x4AE4, 0x00FF_FFFF, 0x79_E99E)?;
    bb::field32(io, 0x4AEC, 0x00FF_FFFF, 0x79_E99E)?;
    bb::field32(io, 0x469C, 0xFC00_0000, 0x26)?;
    bb::field32(io, 0x49F0, 0xFC00_0000, 0x26)
}

/// [`init`] for `variant`. The RTL8852BE's, with BT off as for the
/// RTL8852C (the generic coex code is the same; chip ops differ):
/// 1. `__rtw8852bx_btc_init_cfg` (rtw8852b_common.c:1795-1839):
///    `rtw89_mac_coex_init` (RTK mode, inner direction, with its LTE
///    read-modify-write of `R_AX_LTE_SW_CFG_2`), `__rtw8852bx_btc_set_wl_pri`
///    for the TX response (`R_BTC_BT_COEX_MSK_TABLE` b3) and beacon
///    (`R_AX_WL_PRI_MSK` b8), `RR_WLSEL` cleared on both paths, its own TRX
///    masks (path B's TX group 0x55F on a shared antenna), the break table
///    at `R_BTC_BREAK_TABLE` and the BT counter in `R_AX_CSR_MODE`;
/// 2. `rtw89_btc_ntfy_init`'s `rtw89_mac_get_ctrl_path` read
///    (coex.c:8767, mac.c:6667-6679), then `_set_wl_tx_power(
///    RTW89_BTC_WL_DEF_TX_PWR)` (coex.c:3769-3818): this firmware's coex
///    `fcxtrx` is 0 (0.29.29, coex.c:289-296), so it reaches
///    `rtw8852b_btc_set_wl_txpwr_ctrl(WL_TX_POWER_NO_BTC_CTRL)`
///    (rtw8852b.c:800-844), which clears the forced rate power and the BT
///    TX AGC fields with their enables;
/// 3. `_action_wl_init`'s `_set_ant(BTC_ANT_WINIT)` ([`grant_wl_8852b`]);
/// 4. `_set_wl_preagc_ctrl` with the RTL8852B's pre-AGC off table;
/// 5. the scoreboard, as on the RTL8852C (`btc_sb` is `R_AX_SCOREBOARD`,
///    rtw8852b.c:1082).
///
/// An LTE window that never reports ready fails the step.
pub fn init_variant<I: AxIo + ?Sized>(
    io: &mut I,
    variant: Variant,
    rfe: u8,
) -> Result<(), AxError> {
    if variant == Variant::Rtl8852C {
        return init(io, rfe);
    }
    coex_init_8852b(io)?;
    set32(io, R_BTC_BT_COEX_MSK_TABLE, B_BTC_PRI_MASK_TX_RESP_V1)?;
    set32(io, R_AX_WL_PRI_MSK, B_AX_PTA_WL_PRI_MASK_BCNQ)?;
    rf::write_rf(io, RfPath::A, RR_WLSEL, RFREG_MASK, 0)?;
    rf::write_rf(io, RfPath::B, RR_WLSEL, RFREG_MASK, 0)?;
    trx_masks_8852b(io, rfe)?;
    io.write32(R_BTC_BREAK_TABLE, BTC_BREAK_PARAM)?;
    set32(io, R_AX_CSR_MODE, B_AX_BT_CNT_RST | B_AX_STATIS_BT_EN)?;
    // rtw89_mac_get_ctrl_path: only a debug warning follows it.
    io.read8(R_AX_SYS_SDIO_CTRL_3)?;
    field32(io, R_AX_PWR_RATE_CTRL, FORCE_PWR_BY_RATE_FIELDS, 0)?;
    field32(io, R_AX_PWR_COEXT_CTRL, TXAGC_BT_FIELDS, 0)?;
    grant_wl_8852b(io)?;
    nbtg_bt_tx_off_8852b(io)?;
    scoreboard(io, SCBD_WL_ON)
}

/// [`rfk_notify`] for `variant`: the RTL8852BE's `_set_ant(BTC_ANT_WRFK)`
/// is [`grant_wl_8852b`].
pub fn rfk_notify_variant<I: AxIo + ?Sized>(
    io: &mut I,
    variant: Variant,
    start: bool,
) -> Result<(), AxError> {
    if variant == Variant::Rtl8852C {
        return rfk_notify(io, start);
    }
    if start {
        grant_wl_8852b(io)?;
        scoreboard(io, SCBD_WL_ON | SCBD_WLRFK)
    } else {
        scoreboard(io, SCBD_WL_ON)
    }
}

/// [`radio_off`] for `variant`: the RTL8852BE's `_set_ant(BTC_ANT_WOFF)`
/// writes [`GNT_WL_OFF_8852B`] through the LTE window and gives the control
/// path to BT (`rtw89_mac_cfg_ctrl_path(false)`) before the same PLT and
/// scoreboard steps. A failed grant write stops it there; a failed CMAC
/// check skips the PLT write only, as on the RTL8852C.
pub fn radio_off_variant<I: AxIo + ?Sized>(io: &mut I, variant: Variant) -> Result<(), AxError> {
    if variant == Variant::Rtl8852C {
        return radio_off(io);
    }
    write_lte(io, LTE_SW_CFG_1, GNT_WL_OFF_8852B)?;
    ctrl_path_8852b(io, false)?;
    let plt = check_cmac_en(io).and_then(|()| io.write16(R_AX_BT_PLT, PLT_GNT_WL));
    scoreboard(io, 0)?;
    plt
}

/// [`gnt`] for `variant`: the RTL8852BE's grant state is `R_AX_GNT_VAL`
/// behind the LTE window (`_get_gnt`, coex.c:11914-11929), whose RFC bits
/// are b2-b5.
pub fn gnt_variant<I: AxIo + ?Sized>(io: &mut I, variant: Variant) -> Result<u32, AxError> {
    match variant {
        Variant::Rtl8852C => gnt(io),
        Variant::Rtl8852B => read_lte(io, LTE_GNT_VAL),
    }
}

/// [`gnt_sw`] for `variant`: the RTL8852BE's is `R_AX_LTE_SW_CFG_1` read
/// back through the LTE window: [`GNT_WL_ONLY_8852B`] after
/// [`init_variant`].
pub fn gnt_sw_variant<I: AxIo + ?Sized>(io: &mut I, variant: Variant) -> Result<u32, AxError> {
    match variant {
        Variant::Rtl8852C => gnt_sw(io),
        Variant::Rtl8852B => read_lte(io, LTE_SW_CFG_1),
    }
}

#[cfg(test)]
mod tests;
