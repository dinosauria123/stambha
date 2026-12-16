use super::*;
use crate::wifi::broadcom::msgbuf::tests::{Model, attached};
use alloc::boxed::Box;

/// A firmware that records every dcmd and answers from `answer`.
pub struct Script {
    pub sent: Vec<(u32, Vec<u8>)>,
    pub answer: fn(u32, &[u8]) -> (i16, Vec<u8>),
}

impl Control for Script {
    fn dcmd(&mut self, cmd: u32, buf: &mut [u8]) -> Result<i16, Error> {
        self.sent.push((cmd, buf.to_vec()));
        let (status, data) = (self.answer)(cmd, buf);
        let n = data.len().min(buf.len());
        buf[..n].copy_from_slice(&data[..n]);
        Ok(status)
    }
}

pub const MAC: [u8; 6] = [0x00, 0x90, 0x4c, 0x12, 0x34, 0x56];

/// A BCM4350 firmware: its MAC, revision info, version, and an event mask
/// with only SET_SSID enabled; everything else succeeds with no data.
pub fn firmware(cmd: u32, buf: &[u8]) -> (i16, Vec<u8>) {
    let name_end = buf.iter().position(|&b| b == 0).unwrap_or(0);
    let name = &buf[..name_end];
    match (cmd, name) {
        (C_GET_VAR, b"cur_etheraddr") => (0, MAC.to_vec()),
        (C_GET_VAR, b"ver") => (
            0,
            b"wl0: Nov 26 2015 03:54:22 version 7.35.180.133 (r602372) FWID 01-c45b39d6\n\0"
                .to_vec(),
        ),
        (C_GET_VAR, b"event_msgs") => {
            let mut mask = vec![0u8; EVENT_MASK_LEN];
            mask[0] = 1;
            (0, mask)
        }
        (C_GET_REVINFO, _) => {
            let mut info = vec![0u8; 68];
            info[0..4].copy_from_slice(&0x14e4u32.to_le_bytes());
            info[12..16].copy_from_slice(&2u32.to_le_bytes());
            info[44..48].copy_from_slice(&0x4350u32.to_le_bytes());
            (0, info)
        }
        (C_SET_VAR, b"txbf") => (-23, Vec::new()),
        (C_SET_VAR, b"join_pref") => (-23, Vec::new()),
        _ => (0, Vec::new()),
    }
}

fn int(v: u32) -> Vec<u8> {
    v.to_le_bytes().to_vec()
}

#[test]
fn iovars_are_the_name_its_nul_and_the_value() {
    assert_eq!(iovar("mpc", &1u32.to_le_bytes()), b"mpc\0\x01\0\0\0");
    assert_eq!(iovar("ver", &[]), b"ver\0");
    assert_eq!(bsscfg_iovar(0, "wsec", &[4, 0, 0, 0]), b"wsec\0\x04\0\0\0");
    assert_eq!(
        bsscfg_iovar(1, "wsec", &[4, 0, 0, 0]),
        b"bsscfg:wsec\0\x01\0\0\0\x04\0\0\0"
    );
    let mask = station_event_mask();
    assert_eq!(mask.len(), 27);
    // SET_SSID 0, DEAUTH 5, DEAUTH_IND 6, LINK 16, MIC_ERROR 17, ROAM 19,
    // PSK_SUP 46, IF 54, ESCAN_RESULT 69.
    assert_eq!(mask[0], 0b0110_0001);
    assert_eq!(mask[1], 0b0001_0000);
    assert_eq!(mask[2], 0b0000_1011);
    assert_eq!(mask[5], 0b0100_0000);
    assert_eq!(mask[6], 0b0100_0000);
    assert_eq!(mask[8], 0b0010_0000);
    assert_eq!(mask.iter().map(|b| b.count_ones()).sum::<u32>(), 10);
}

#[test]
fn preinit_sends_brcmfmacs_commands_in_order_and_reads_the_identity() {
    let mut fw = Script {
        sent: Vec::new(),
        answer: firmware,
    };
    let identity = preinit(&mut fw).unwrap();
    assert_eq!(
        identity,
        Identity {
            mac: MAC,
            chipnum: 0x4350,
            chiprev: 2,
            version: "wl0: Nov 26 2015 03:54:22 version 7.35.180.133 (r602372) FWID 01-c45b39d6"
                .into(),
        }
    );
    let mut event_set = iovar("event_msgs", &[0; 27]);
    event_set[11] = 1;
    event_set[11 + 6] = 0x40;
    let expected: Vec<(u32, Vec<u8>)> = vec![
        (C_GET_VAR, iovar("cur_etheraddr", &[0; 6])),
        (C_GET_REVINFO, vec![0; 68]),
        (C_GET_VAR, iovar("ver", &[0; 256])),
        (C_SET_VAR, iovar("mpc", &int(1))),
        (C_SET_VAR, iovar("join_pref", &[4, 2, 8, 1, 1, 2, 0, 0])),
        (C_GET_VAR, iovar("event_msgs", &[0; 27])),
        (C_SET_VAR, event_set),
        (C_SET_SCAN_CHANNEL_TIME, int(40)),
        (C_SET_SCAN_UNASSOC_TIME, int(40)),
        (C_SET_VAR, iovar("txbf", &int(1))),
    ];
    // What went out (the answers overwrite the buffers afterwards, so
    // compare the requests as sent).
    let sent: Vec<_> = fw.sent.iter().map(|(c, b)| (*c, b.clone())).collect();
    assert_eq!(sent, expected);
}

#[test]
fn config_dongle_brings_the_station_up_with_roaming_off() {
    let mut fw = Script {
        sent: Vec::new(),
        answer: firmware,
    };
    config_dongle(&mut fw).unwrap();
    let mut trigger = int((-75i32) as u32);
    trigger.extend(int(3));
    let mut delta = int(20);
    delta.extend(int(3));
    assert_eq!(
        fw.sent,
        [
            (C_SET_VAR, iovar("event_msgs", &station_event_mask())),
            (C_UP, int(0)),
            (C_SET_SCAN_CHANNEL_TIME, int(40)),
            (C_SET_SCAN_UNASSOC_TIME, int(40)),
            (C_SET_SCAN_PASSIVE_TIME, int(120)),
            (C_SET_PM, int(2)),
            (C_SET_VAR, iovar("bcn_timeout", &int(4))),
            (C_SET_VAR, iovar("roam_off", &int(1))),
            (C_SET_ROAM_TRIGGER, trigger),
            (C_SET_ROAM_DELTA, delta),
            (C_SET_INFRA, int(1)),
            (C_SET_FAKEFRAG, int(1)),
        ]
    );
}

#[test]
fn a_negative_status_is_a_refusal_naming_the_command() {
    let mut fw = Script {
        sent: Vec::new(),
        answer: |_, _| (-23, Vec::new()),
    };
    assert_eq!(
        iovar_int_set(&mut fw, "mpc", 1),
        Err(Error::Refused {
            command: "mpc",
            status: -23
        })
    );
    assert_eq!(
        cmd_int_set(&mut fw, C_UP, 0),
        Err(Error::Refused {
            command: "UP",
            status: -23
        })
    );
    assert!(preinit(&mut fw).is_err());
}

#[test]
fn iovars_travel_over_the_msgbuf_rings() {
    let (mut dev, mut dma, mut msgbuf) = attached(7);
    dev.firmware = Some(Box::new(Model::new(firmware)));
    let mut bus = Bus {
        pcie: &mut dev,
        alloc: &mut *dma,
        msgbuf: &mut msgbuf,
        timeout_us: 200_000,
    };
    let identity = preinit(&mut bus).unwrap();
    assert_eq!(identity.mac, MAC);
    assert_eq!(identity.chipnum, 0x4350);
    config_dongle(&mut bus).unwrap();
}
