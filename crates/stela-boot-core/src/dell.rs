//! A Dell laptop's firmware as its brightness keys need it. On the Dells
//! whose tables were read (Precision 5680 and 3571, XPS 15 9510) a press
//! arrives as EC query `_Q66`, whose `NEVT` asks the BIOS's system
//! management code what happened (`GENS`, one SMI each: 0x10, then 0x11 for
//! a hotkey) and only then notifies the panel. `\_SB.STOS` tells that code
//! which Windows `_OSI` found, in `\_SB._INI` and again at each wake.
//! Linux has entered ACPI mode before either runs.

use alloc::{format, string::String};

/// The WMI device that carries a Dell's events.
pub const WMI: &str = "\\_SB_.AMW0";
/// The method that tells the BIOS which Windows `_OSI` found.
pub const REGISTER_OS: &str = "\\_SB_.STOS";
/// `DELL_EVENT_GUID` 9DBB5994-A997-11DA-B012-B622A1EF5492 as `_WDG` holds it.
const EVENT_GUID: [u8; 16] = [
    0x94, 0x59, 0xbb, 0x9d, 0x97, 0xa9, 0xda, 0x11, 0xb0, 0x12, 0xb6, 0x22, 0xa1, 0xef, 0x54, 0x92,
];
/// `ACPI_WMI_EVENT`: the block is an event, its id the notification's value.
const EVENT: u8 = 8;
/// The WMI events a boot names.
pub const NAMED_EVENTS: u32 = 16;

/// The notification value of Dell's event block in `_WDG`'s 20-byte blocks
/// (GUID, id, reserved or second id letter, instances, flags); `None` for
/// any other maker's WMI device.
pub fn event_notification(wdg: &[u8]) -> Option<u8> {
    wdg.as_chunks::<20>()
        .0
        .iter()
        .find(|block| block[..16] == EVENT_GUID && block[19] & EVENT != 0)
        .map(|block| block[16])
}

/// The boot log's line for the event `_WED` answered: 16-bit words, the
/// length in words after it, the type and the codes (Linux `dell_wmi_notify`).
pub fn event_line(event: &[u8]) -> String {
    let mut words = event
        .as_chunks::<2>()
        .0
        .iter()
        .map(|word| u16::from_le_bytes(*word));
    let length = words.next().unwrap_or(0);
    let mut line = format!("HOST DELL WMI event length={length} type and codes:");
    for word in words.take(usize::from(length.min(8))) {
        line.push_str(&format!(" {word:#06x}"));
    }
    line.push_str(" (logged only, the first 16)\n");
    line
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The Precision 5680's `_WDG` blocks around its event block.
    #[test]
    fn only_dells_event_block_names_a_notification() {
        let mut wdg = alloc::vec![
            0xbc, 0xdc, 0x9d, 0x8d, 0x97, 0xa9, 0xda, 0x11, 0xb0, 0x12, 0xb6, 0x22, 0xa1, 0xef,
            0x54, 0x92, 0x41, 0x41, 0x01, 0x00,
        ];
        assert_eq!(event_notification(&wdg), None);
        wdg.extend(EVENT_GUID);
        wdg.extend([0xd0, 0, 1, 8]);
        assert_eq!(event_notification(&wdg), Some(0xd0));
        wdg[39] = 0;
        assert_eq!(event_notification(&wdg), None, "not an event block");
        assert_eq!(event_notification(&wdg[..30]), None);
    }

    #[test]
    fn an_event_is_named_by_its_words() {
        assert_eq!(
            event_line(&[2, 0, 0x10, 0, 0x57, 0, 9, 9]),
            "HOST DELL WMI event length=2 type and codes: 0x0010 0x0057 (logged only, the first \
             16)\n"
        );
        assert!(event_line(&[]).contains("length=0"));
        assert!(event_line(&[0xff, 0xff, 1, 0]).contains("length=65535"));
    }
}
