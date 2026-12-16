// SPDX-License-Identifier: ISC
// Copyright (c) 2012 Broadcom Corporation
//! The firmware interface layer (`fwil.c`): numbered commands ("dcmds")
//! and named variables ("iovars", `name\0` then the value, through
//! `BRCMF_C_GET_VAR`/`BRCMF_C_SET_VAR`) carried as msgbuf ioctls, a
//! negative firmware status refused; then the commands brcmfmac sends to
//! bring a station interface up (`brcmf_c_preinit_dcmds`,
//! `brcmf_fweh_activate_events`, `brcmf_config_dongle`).
use super::{
    msgbuf::Msgbuf,
    pcie::{Error, Pcie},
};
use crate::bus::dma::DmaAllocator;
use alloc::{string::String, vec, vec::Vec};

/// Command numbers (`fwil.h:14-82`).
pub const C_UP: u32 = 2;
pub const C_DOWN: u32 = 3;
pub const C_SET_INFRA: u32 = 20;
pub const C_SET_AUTH: u32 = 22;
pub const C_GET_BSSID: u32 = 23;
pub const C_SET_SSID: u32 = 26;
pub const C_GET_CHANNEL: u32 = 29;
pub const C_DISASSOC: u32 = 52;
pub const C_SET_ROAM_TRIGGER: u32 = 55;
pub const C_SET_ROAM_DELTA: u32 = 57;
pub const C_SET_PM: u32 = 86;
pub const C_GET_REVINFO: u32 = 98;
pub const C_GET_RSSI: u32 = 127;
pub const C_SET_WSEC: u32 = 134;
pub const C_GET_BSS_INFO: u32 = 136;
pub const C_SET_SCAN_CHANNEL_TIME: u32 = 185;
pub const C_SET_SCAN_UNASSOC_TIME: u32 = 187;
pub const C_SCB_DEAUTHENTICATE_FOR_REASON: u32 = 201;
pub const C_SET_FAKEFRAG: u32 = 219;
pub const C_SET_SCAN_PASSIVE_TIME: u32 = 258;
pub const C_GET_VAR: u32 = 262;
pub const C_SET_VAR: u32 = 263;
pub const C_SET_WSEC_PMK: u32 = 268;

/// `BRCMF_DCMD_MAXLEN`.
pub const DCMD_MAXLEN: usize = 8192;

/// The name a refusal reports for command `cmd`.
pub fn command_name(cmd: u32) -> &'static str {
    match cmd {
        C_UP => "UP",
        C_DOWN => "DOWN",
        C_SET_INFRA => "SET_INFRA",
        C_SET_AUTH => "SET_AUTH",
        C_GET_BSSID => "GET_BSSID",
        C_SET_SSID => "SET_SSID",
        C_GET_CHANNEL => "GET_CHANNEL",
        C_DISASSOC => "DISASSOC",
        C_SET_ROAM_TRIGGER => "SET_ROAM_TRIGGER",
        C_SET_ROAM_DELTA => "SET_ROAM_DELTA",
        C_SET_PM => "SET_PM",
        C_GET_REVINFO => "GET_REVINFO",
        C_GET_RSSI => "GET_RSSI",
        C_SET_WSEC => "SET_WSEC",
        C_GET_BSS_INFO => "GET_BSS_INFO",
        C_SET_SCAN_CHANNEL_TIME => "SET_SCAN_CHANNEL_TIME",
        C_SET_SCAN_UNASSOC_TIME => "SET_SCAN_UNASSOC_TIME",
        C_SCB_DEAUTHENTICATE_FOR_REASON => "SCB_DEAUTHENTICATE_FOR_REASON",
        C_SET_FAKEFRAG => "SET_FAKEFRAG",
        C_SET_SCAN_PASSIVE_TIME => "SET_SCAN_PASSIVE_TIME",
        C_SET_WSEC_PMK => "SET_WSEC_PMK",
        _ => "a command",
    }
}

/// One dcmd to the firmware on interface 0: `buf` goes out, the answer
/// comes back into it (cut to its length), and the firmware's status is
/// returned (`brcmf_proto_query_dcmd`).
pub trait Control {
    fn dcmd(&mut self, cmd: u32, buf: &mut [u8]) -> Result<i16, Error>;
}

/// The msgbuf transport as a [`Control`], each answer waited for up to
/// `timeout_us`.
pub struct Bus<'a, P: Pcie + ?Sized> {
    pub pcie: &'a mut P,
    pub alloc: &'a mut dyn DmaAllocator,
    pub msgbuf: &'a mut Msgbuf,
    pub timeout_us: u64,
}

impl<P: Pcie + ?Sized> Control for Bus<'_, P> {
    fn dcmd(&mut self, cmd: u32, buf: &mut [u8]) -> Result<i16, Error> {
        let len = buf.len().min(DCMD_MAXLEN);
        self.msgbuf
            .send_ioctl(self.pcie, 0, cmd, &buf[..len], len as u16)?;
        let (status, data) = self
            .msgbuf
            .wait_ioctl(self.pcie, self.alloc, self.timeout_us)?;
        let n = data.len().min(len);
        buf[..n].copy_from_slice(&data[..n]);
        Ok(status)
    }
}

fn checked(status: i16, command: &'static str) -> Result<(), Error> {
    if status < 0 {
        Err(Error::Refused { command, status })
    } else {
        Ok(())
    }
}

/// `brcmf_fil_cmd_data_set`/`_get`: `buf` out and its answer back.
pub fn cmd_data(c: &mut dyn Control, cmd: u32, buf: &mut [u8]) -> Result<(), Error> {
    let status = c.dcmd(cmd, buf)?;
    checked(status, command_name(cmd))
}

/// `brcmf_fil_cmd_int_set`.
pub fn cmd_int_set(c: &mut dyn Control, cmd: u32, value: u32) -> Result<(), Error> {
    cmd_data(c, cmd, &mut value.to_le_bytes())
}

/// `brcmf_fil_cmd_int_get`.
pub fn cmd_int_get(c: &mut dyn Control, cmd: u32) -> Result<u32, Error> {
    let mut buf = [0u8; 4];
    cmd_data(c, cmd, &mut buf)?;
    Ok(u32::from_le_bytes(buf))
}

/// `brcmf_create_iovar`: the name with its NUL, then the value.
pub fn iovar(name: &str, data: &[u8]) -> Vec<u8> {
    let mut buf = Vec::with_capacity(name.len() + 1 + data.len());
    buf.extend_from_slice(name.as_bytes());
    buf.push(0);
    buf.extend_from_slice(data);
    buf
}

/// `brcmf_create_bsscfg`: as [`iovar`] on configuration 0, else
/// `bsscfg:` + name + NUL + the index + the value.
pub fn bsscfg_iovar(index: u32, name: &str, data: &[u8]) -> Vec<u8> {
    if index == 0 {
        return iovar(name, data);
    }
    let mut buf = Vec::from(&b"bsscfg:"[..]);
    buf.extend_from_slice(name.as_bytes());
    buf.push(0);
    buf.extend_from_slice(&index.to_le_bytes());
    buf.extend_from_slice(data);
    buf
}

/// `brcmf_fil_iovar_data_set`.
pub fn iovar_set(c: &mut dyn Control, name: &'static str, data: &[u8]) -> Result<(), Error> {
    let mut buf = iovar(name, data);
    if buf.len() > DCMD_MAXLEN {
        return Err(Error::Refused {
            command: name,
            status: -1,
        });
    }
    let status = c.dcmd(C_SET_VAR, &mut buf)?;
    checked(status, name)
}

/// `brcmf_fil_iovar_data_get`: `data` is sent after the name and its
/// first `data.len()` bytes are replaced by the answer.
pub fn iovar_get(c: &mut dyn Control, name: &'static str, data: &mut [u8]) -> Result<(), Error> {
    let mut buf = iovar(name, data);
    if buf.len() > DCMD_MAXLEN {
        return Err(Error::Refused {
            command: name,
            status: -1,
        });
    }
    let status = c.dcmd(C_GET_VAR, &mut buf)?;
    checked(status, name)?;
    data.copy_from_slice(&buf[..data.len()]);
    Ok(())
}

/// `brcmf_fil_iovar_int_set`.
pub fn iovar_int_set(c: &mut dyn Control, name: &'static str, value: u32) -> Result<(), Error> {
    iovar_set(c, name, &value.to_le_bytes())
}

/// `brcmf_fil_iovar_int_get`.
pub fn iovar_int_get(c: &mut dyn Control, name: &'static str) -> Result<u32, Error> {
    let mut buf = [0u8; 4];
    iovar_get(c, name, &mut buf)?;
    Ok(u32::from_le_bytes(buf))
}

/// Firmware event codes (`fweh.h:26-97`) this driver listens to.
pub mod event {
    pub const SET_SSID: u32 = 0;
    pub const AUTH: u32 = 3;
    pub const DEAUTH: u32 = 5;
    pub const DEAUTH_IND: u32 = 6;
    pub const ASSOC: u32 = 7;
    pub const REASSOC: u32 = 9;
    pub const DISASSOC: u32 = 11;
    pub const DISASSOC_IND: u32 = 12;
    pub const LINK: u32 = 16;
    pub const MIC_ERROR: u32 = 17;
    pub const ROAM: u32 = 19;
    pub const PSK_SUP: u32 = 46;
    pub const IF: u32 = 54;
    pub const ESCAN_RESULT: u32 = 69;
    /// `BRCMF_WCC_E_LAST`: the event mask's size in bits.
    pub const LAST: usize = 213;
    /// The events brcmfmac's station registers handlers for
    /// (`brcmf_register_event_handlers`), with IF.
    pub const STATION: [u32; 10] = [
        ESCAN_RESULT,
        LINK,
        DEAUTH_IND,
        DEAUTH,
        DISASSOC_IND,
        ROAM,
        MIC_ERROR,
        SET_SSID,
        IF,
        PSK_SUP,
    ];
}

/// The event mask's length in bytes (`DIV_ROUND_UP(num_event_codes, 8)`).
pub const EVENT_MASK_LEN: usize = event::LAST.div_ceil(8);

/// The station event mask `brcmf_fweh_activate_events` sets.
pub fn station_event_mask() -> [u8; EVENT_MASK_LEN] {
    let mut mask = [0u8; EVENT_MASK_LEN];
    for code in event::STATION {
        mask[code as usize / 8] |= 1 << (code % 8);
    }
    mask
}

/// What the firmware says it is.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Identity {
    pub mac: [u8; 6],
    /// `brcmf_rev_info_le`'s chip number and revision.
    pub chipnum: u32,
    pub chiprev: u32,
    /// The first line of "ver".
    pub version: String,
}

/// `BRCMF_DEFAULT_SCAN_CHANNEL_TIME` / `_UNASSOC_TIME` (`common.c:28`),
/// `BRCMF_SCAN_PASSIVE_TIME` (`cfg80211.c:86`).
const SCAN_CHANNEL_TIME: u32 = 40;
const SCAN_UNASSOC_TIME: u32 = 40;
const SCAN_PASSIVE_TIME: u32 = 120;
/// `BRCMF_JOIN_PREF_RSSI`, `_RSSI_DELTA`, `_RSSI_BOOST`, `WLC_BAND_5G`.
const JOIN_PREF_RSSI: u8 = 1;
const JOIN_PREF_RSSI_DELTA: u8 = 4;
const JOIN_PREF_RSSI_BOOST: u8 = 8;
const WLC_BAND_5G: u8 = 1;
/// `PM_FAST` (cfg80211's default `pwr_save`).
pub const PM_FAST: u32 = 2;
/// `BRCMF_DEFAULT_BCN_TIMEOUT_ROAM_OFF`, `WL_ROAM_TRIGGER_LEVEL`,
/// `WL_ROAM_DELTA`, `BRCM_BAND_ALL`.
const BCN_TIMEOUT_ROAM_OFF: u32 = 4;
const ROAM_TRIGGER_LEVEL: i32 = -75;
const ROAM_DELTA: u32 = 20;
const BAND_ALL: u32 = 3;

/// `brcmf_c_preinit_dcmds` without the CLM, TX cap and calibration blobs
/// (the BCM4350 takes none): the MAC from "cur_etheraddr", the chip from
/// `GET_REVINFO`, the "ver" string, "mpc" on, the RSSI join preference,
/// "event_msgs" read and written back with IF, the scan dwell times and
/// "txbf" (its refusal ignored).
pub fn preinit(c: &mut dyn Control) -> Result<Identity, Error> {
    let mut mac = [0u8; 6];
    iovar_get(c, "cur_etheraddr", &mut mac)?;
    let mut revinfo = [0u8; 17 * 4];
    cmd_data(c, C_GET_REVINFO, &mut revinfo)?;
    let word = |i: usize| u32::from_le_bytes(revinfo[4 * i..4 * i + 4].try_into().unwrap());
    let (chiprev, chipnum) = (word(3), word(11));
    let mut ver = vec![0u8; 256];
    iovar_get(c, "ver", &mut ver)?;
    let end = ver
        .iter()
        .position(|&b| b == 0 || b == b'\n')
        .unwrap_or(ver.len());
    let version = String::from_utf8_lossy(&ver[..end]).trim().into();
    iovar_int_set(c, "mpc", 1)?;
    // brcmf_c_set_joinpref_default: its error is only logged.
    let join_pref = [
        JOIN_PREF_RSSI_DELTA,
        2,
        JOIN_PREF_RSSI_BOOST,
        WLC_BAND_5G,
        JOIN_PREF_RSSI,
        2,
        0,
        0,
    ];
    let _ = iovar_set(c, "join_pref", &join_pref);
    let mut mask = [0u8; EVENT_MASK_LEN];
    iovar_get(c, "event_msgs", &mut mask)?;
    mask[event::IF as usize / 8] |= 1 << (event::IF % 8);
    iovar_set(c, "event_msgs", &mask)?;
    cmd_int_set(c, C_SET_SCAN_CHANNEL_TIME, SCAN_CHANNEL_TIME)?;
    cmd_int_set(c, C_SET_SCAN_UNASSOC_TIME, SCAN_UNASSOC_TIME)?;
    let _ = iovar_int_set(c, "txbf", 1);
    Ok(Identity {
        mac,
        chipnum,
        chiprev,
        version,
    })
}

/// `brcmf_fweh_activate_events` for the station's handlers, then
/// `brcmf_config_dongle` for a station: `UP`, the scan times, power save,
/// `brcmf_dongle_roam` and infrastructure mode, then frame bursting.
///
/// Roaming in the firmware is turned off (brcmfmac's `roamoff` module
/// parameter): the connection keeper chooses the access point and runs the
/// 4-way handshake, as for every other chip here.
pub fn config_dongle(c: &mut dyn Control) -> Result<(), Error> {
    iovar_set(c, "event_msgs", &station_event_mask())?;
    // "make sure RF is ready for work": its result is not checked.
    let _ = cmd_int_set(c, C_UP, 0);
    cmd_int_set(c, C_SET_SCAN_CHANNEL_TIME, SCAN_CHANNEL_TIME)?;
    cmd_int_set(c, C_SET_SCAN_UNASSOC_TIME, SCAN_UNASSOC_TIME)?;
    cmd_int_set(c, C_SET_SCAN_PASSIVE_TIME, SCAN_PASSIVE_TIME)?;
    cmd_int_set(c, C_SET_PM, PM_FAST)?;
    iovar_int_set(c, "bcn_timeout", BCN_TIMEOUT_ROAM_OFF)?;
    iovar_int_set(c, "roam_off", 1)?;
    let mut trigger = [0u8; 8];
    trigger[..4].copy_from_slice(&ROAM_TRIGGER_LEVEL.to_le_bytes());
    trigger[4..].copy_from_slice(&BAND_ALL.to_le_bytes());
    let _ = cmd_data(c, C_SET_ROAM_TRIGGER, &mut trigger);
    let mut delta = [0u8; 8];
    delta[..4].copy_from_slice(&ROAM_DELTA.to_le_bytes());
    delta[4..].copy_from_slice(&BAND_ALL.to_le_bytes());
    let _ = cmd_data(c, C_SET_ROAM_DELTA, &mut delta);
    // brcmf_cfg80211_change_iface to a station: infrastructure mode.
    cmd_int_set(c, C_SET_INFRA, 1)?;
    cmd_int_set(c, C_SET_FAKEFRAG, 1)
}

#[cfg(test)]
pub(crate) mod tests;
