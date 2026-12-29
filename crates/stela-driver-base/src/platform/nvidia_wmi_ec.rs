// SPDX-License-Identifier: GPL-2.0-only
// The EC-driven panel backlight of NVIDIA's WMI brightness interface,
// following Linux drivers/platform/x86/nvidia-wmi-ec-backlight.c and
// nvidia_wmi_ec_supported in drivers/acpi/video_detect.c, through the
// ACPI-WMI mapping of drivers/platform/wmi/core.c.
// Copyright (c) 2020, NVIDIA CORPORATION. All rights reserved.
//! A hybrid laptop whose panel either GPU may drive (NVIDIA's Advanced
//! Optimus) keeps the panel's backlight in its EC, behind the WMI method
//! `_WDG` names for `WMI_BRIGHTNESS_GUID`: neither GPU's own backlight
//! reaches the panel there, and Linux's `acpi_video_get_backlight_type`
//! picks this one before them wherever the method says the EC is the
//! brightness source.
//!
//! Each call is the method with instance 0, the method ID (level or
//! source) and a 24-byte `struct wmi_brightness_args` (mode, value, and
//! the answer); the firmware answers an integer, which Linux reads where
//! `args.ret` lies over the `union acpi_object` it gets back.
use super::{
    acpi::{self, Argument, Handle, Session, Value},
    asus_wmi::{BLOCK_METHOD, BLOCK_STRING, WMI, blocks},
};
use alloc::string::String;

/// `WMI_BRIGHTNESS_GUID`, 603E9613-EF25-4338-A3D0-C46177516DB7, in `_WDG`'s
/// byte order.
pub const BRIGHTNESS: [u8; 16] = [
    0x13, 0x96, 0x3e, 0x60, 0x25, 0xef, 0x38, 0x43, 0xa3, 0xd0, 0xc4, 0x61, 0x77, 0x51, 0x6d, 0xb7,
];
/// `WMI_BRIGHTNESS_METHOD_LEVEL` and `_SOURCE`.
const METHOD_LEVEL: u32 = 1;
const METHOD_SOURCE: u32 = 2;
/// `WMI_BRIGHTNESS_MODE_GET`, `_SET` and `_GET_MAX_LEVEL`.
const MODE_GET: u32 = 0;
const MODE_SET: u32 = 1;
const MODE_GET_MAX_LEVEL: u32 = 2;
/// `WMI_BRIGHTNESS_SOURCE_EC`.
pub const SOURCE_EC: u32 = 2;

/// The name of a brightness source the method answers.
pub fn source_name(source: u32) -> &'static str {
    match source {
        1 => "the GPU",
        SOURCE_EC => "the EC",
        3 => "the panel's DisplayPort AUX",
        _ => "unknown",
    }
}

/// What the search found: the EC's backlight, or a WMI brightness method
/// whose source is not the EC, which leaves the panel to the GPU drivers.
pub enum Found<'a> {
    Ec(EcBacklight<'a>),
    NotEc { path: String, source: u32 },
}

/// The EC's panel backlight behind NVIDIA's WMI brightness method.
pub struct EcBacklight<'a> {
    pub path: String,
    handle: Handle<'a>,
    /// `WM` and the brightness block's object ID.
    method: String,
    /// The highest level (`GET_MAX_LEVEL`).
    pub max: u32,
    /// The level as last read or set.
    pub level: u32,
}

/// `wmi_brightness_notify`: the method `method` of `handle` for `id` in
/// `mode`, with `value` where it sets; what it answered, an integer, or a
/// buffer's `ret` field, else 0.
fn call(
    handle: Handle<'_>,
    method: &str,
    id: u32,
    mode: u32,
    value: u32,
) -> Result<u32, acpi::Error> {
    let mut args = [0; 24];
    args[..4].copy_from_slice(&mode.to_le_bytes());
    args[4..8].copy_from_slice(&value.to_le_bytes());
    let answer = handle.evaluate(
        Some(method),
        &[
            Argument::Integer(0),
            Argument::Integer(u64::from(id)),
            Argument::Buffer(&args),
        ],
    )?;
    Ok(match answer {
        Some(Value::Integer(value)) => value as u32,
        Some(Value::Buffer(bytes)) => bytes.get(8..12).map_or(0, |ret| {
            u32::from_le_bytes(ret.try_into().expect("4 bytes"))
        }),
        _ => 0,
    })
}

impl<'a> EcBacklight<'a> {
    /// The first present WMI device whose `_WDG` has the brightness method:
    /// the EC's backlight where its source is the EC, with its maximum and
    /// level, as nvidia-wmi-ec-backlight probes it; `None` without one.
    pub fn find(session: &'a Session) -> Result<Option<Found<'a>>, acpi::Error> {
        for handle in session.devices(WMI)? {
            let wdg = match handle.evaluate(Some("_WDG"), &[]) {
                Ok(Some(Value::Buffer(bytes))) => bytes,
                _ => continue,
            };
            let Some(block) = blocks(&wdg).into_iter().find(|block| {
                block.guid == BRIGHTNESS
                    && block.flags & BLOCK_METHOD != 0
                    && block.flags & BLOCK_STRING == 0
                    && block.instances > 0
            }) else {
                continue;
            };
            let [first, second] = block.id;
            let method = alloc::format!("WM{}{}", char::from(first), char::from(second));
            let path = handle.path()?;
            let source = call(handle, &method, METHOD_SOURCE, MODE_GET, 0)?;
            if source != SOURCE_EC {
                return Ok(Some(Found::NotEc { path, source }));
            }
            let max = call(handle, &method, METHOD_LEVEL, MODE_GET_MAX_LEVEL, 0)?;
            let level = call(handle, &method, METHOD_LEVEL, MODE_GET, 0)?;
            return Ok(Some(Found::Ec(Self {
                path,
                handle,
                method,
                max,
                level: level.min(max),
            })));
        }
        Ok(None)
    }

    /// `nvidia_wmi_ec_backlight_get_brightness`: the level the EC holds,
    /// kept as the level known.
    pub fn read(&mut self) -> Result<u32, acpi::Error> {
        self.level = call(self.handle, &self.method, METHOD_LEVEL, MODE_GET, 0)?.min(self.max);
        Ok(self.level)
    }

    /// `nvidia_wmi_ec_backlight_update_status`: set `level`, at most the
    /// maximum.
    pub fn set(&mut self, level: u32) -> Result<(), acpi::Error> {
        let level = level.min(self.max);
        call(self.handle, &self.method, METHOD_LEVEL, MODE_SET, level)?;
        self.level = level;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use crate::platform::acpi::{
        Mode,
        test_support::{self, TEST_SERIAL, aml},
    };
    use alloc::vec::Vec;

    /// `CreateDWordField (source, index, name)`.
    fn dword_field(source: u8, index: u64, name: &str) -> Vec<u8> {
        [&[0x8a, source][..], &aml::integer(index), &aml::name(name)].concat()
    }

    /// A WMI device whose brightness method, object "BL", answers `source`
    /// as its source, 100 as its maximum and `LEVL` as its level, which a
    /// set stores.
    fn namespace(source: u64) -> Vec<u8> {
        let level = [
            aml::if_equal(
                &aml::name("MODE"),
                &aml::integer(u64::from(MODE_GET)),
                &aml::ret(&aml::name("LEVL")),
            ),
            aml::if_equal(
                &aml::name("MODE"),
                &aml::integer(u64::from(MODE_GET_MAX_LEVEL)),
                &aml::ret(&aml::integer(100)),
            ),
            aml::if_equal(
                &aml::name("MODE"),
                &aml::integer(u64::from(MODE_SET)),
                &[
                    aml::store(&aml::name("VALU"), &aml::name("LEVL")),
                    aml::ret(&aml::integer(0)),
                ]
                .concat(),
            ),
        ]
        .concat();
        let wmbl = [
            dword_field(aml::ARG2, 0, "MODE"),
            dword_field(aml::ARG2, 4, "VALU"),
            aml::if_equal(
                &[aml::ARG1],
                &aml::integer(u64::from(METHOD_SOURCE)),
                &aml::ret(&aml::integer(source)),
            ),
            aml::if_equal(&[aml::ARG1], &aml::integer(u64::from(METHOD_LEVEL)), &level),
            aml::ret(&aml::integer(0)),
        ]
        .concat();
        let wdg = [&BRIGHTNESS[..], b"BL", &[1, BLOCK_METHOD]].concat();
        aml::scope(
            "\\_SB_",
            &aml::device(
                "NVWM",
                &[
                    aml::named("_HID", &aml::string(WMI)),
                    aml::named("_WDG", &aml::buffer(&wdg)),
                    aml::named("LEVL", &aml::integer(40)),
                    aml::method("WMBL", 3, &wmbl),
                ]
                .concat(),
            ),
        )
    }

    #[test]
    fn an_ec_source_gives_its_backlight_which_reads_and_sets() {
        let _serial = TEST_SERIAL.lock().unwrap();
        // SAFETY: the fixture owns every ACPICA service; serialized singleton.
        let session = unsafe {
            Session::start(
                test_support::dsdt_fixture(&namespace(u64::from(SOURCE_EC))),
                Mode::InterpreterOnly,
            )
        }
        .unwrap();
        let Some(Found::Ec(mut backlight)) = EcBacklight::find(&session).unwrap() else {
            panic!("no EC backlight");
        };
        assert_eq!(backlight.path, "\\_SB_.NVWM");
        assert_eq!((backlight.level, backlight.max), (40, 100));
        backlight.set(70).unwrap();
        assert_eq!(backlight.read().unwrap(), 70);
        backlight.set(500).unwrap();
        assert_eq!(backlight.read().unwrap(), 100);
    }

    #[test]
    fn a_gpu_source_leaves_the_panel_to_the_gpu_drivers() {
        let _serial = TEST_SERIAL.lock().unwrap();
        // SAFETY: as above.
        let session = unsafe {
            Session::start(
                test_support::dsdt_fixture(&namespace(1)),
                Mode::InterpreterOnly,
            )
        }
        .unwrap();
        assert!(matches!(
            EcBacklight::find(&session).unwrap(),
            Some(Found::NotEc { source: 1, .. })
        ));
        assert_eq!(source_name(1), "the GPU");
    }
}
