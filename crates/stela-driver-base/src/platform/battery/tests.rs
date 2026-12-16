use super::*;
use alloc::vec;

fn information(extended: bool, revision: u32) -> Value<'static> {
    let mut numbers = vec![0, 50_000, 45_000, 1, 12_000, 5_000, 2_000];
    if extended {
        numbers.insert(0, revision);
        numbers.extend([42, 95_000, 1_000, 100, 500, 50]);
    }
    numbers.extend([1, 2]);
    let mut values: Vec<_> = numbers
        .into_iter()
        .map(|n| Value::Integer(n.into()))
        .collect();
    values.extend([
        Value::String(b"Battery model".to_vec()),
        Value::Buffer(b"serial\0ignored".to_vec()),
        Value::Integer(u64::from_le_bytes(*b"LION\0\0\0\0")),
        Value::String(b"OEM".to_vec()),
    ]);
    if extended && revision == 1 {
        values.push(Value::Integer(1));
    }
    Value::Package(values)
}

#[test]
fn information_layouts_preserve_native_units_and_extension_fields() {
    for extended in [false, true] {
        for revision in 0..=1 {
            let info = parse_information(information(extended, revision), extended).unwrap();
            assert_eq!(info.unit, Unit::Energy);
            assert_eq!(info.design_capacity, Some(50_000));
            assert_eq!(info.design_voltage_mv, Some(12_000));
            assert_eq!(info.low_granularity, Some(1));
            assert_eq!(info.high_granularity, Some(2));
            assert_eq!(info.model, b"Battery model");
            assert_eq!(info.serial, b"serial");
            assert_eq!(info.chemistry, b"LION");
            assert_eq!(info.oem, b"OEM");
            if extended {
                let extension = info.extended.unwrap();
                assert_eq!(extension.cycle_count, Some(42));
                assert_eq!(extension.accuracy, Some(95_000));
                assert_eq!(extension.swapping_capability, (revision == 1).then_some(1));
            } else {
                assert!(info.extended.is_none());
            }
        }
    }
}

#[test]
fn malformed_firmware_is_not_coerced_into_a_charge_reading() {
    for extended in [false, true] {
        let Value::Package(values) = information(extended, 0) else {
            unreachable!()
        };
        for length in 0..values.len() {
            assert!(
                parse_information(Value::Package(values[..length].to_vec()), extended).is_err()
            );
        }
        for index in 0..if extended { 16 } else { 9 } {
            let mut invalid = values.clone();
            invalid[index] = Value::Buffer(vec![0]);
            assert!(parse_information(Value::Package(invalid), extended).is_err());
        }
    }
    assert_eq!(
        parse_information(information(true, 2), true),
        Err(Error::UnsupportedRevision(2))
    );
    let Value::Package(mut missing) = information(true, 1) else {
        unreachable!()
    };
    missing.pop();
    assert_eq!(
        parse_information(Value::Package(missing), true),
        Err(Error::Malformed(Method::ExtendedInformation))
    );
}

#[test]
fn unknown_values_remain_unknown_and_state_flags_are_not_policy() {
    let state = parse_state(Value::Package(vec![
        Value::Integer(7),
        Value::Integer(UNKNOWN.into()),
        Value::Integer(UNKNOWN.into()),
        Value::Integer(UNKNOWN.into()),
    ]))
    .unwrap();
    assert_eq!(state.charging(), Some(true));
    assert_eq!(state.discharging(), Some(true));
    assert_eq!(state.critical(), Some(true));
    assert_eq!(
        State {
            flags: UNKNOWN,
            ..state
        }
        .charging(),
        None
    );
    assert_eq!(state.rate, None);
    assert_eq!(state.remaining_capacity, None);
    assert_eq!(state.voltage_mv, None);
    assert!(parse_state(Value::Package(vec![Value::Integer(0); 3])).is_err());
    assert!(parse_state(Value::Package(vec![Value::Buffer(vec![0]); 4])).is_err());
    // A 64-bit -1 is Linux's unknown too.
    assert_eq!(
        parse_state(Value::Package(vec![Value::Integer(u64::MAX); 4])),
        Ok(State {
            flags: UNKNOWN,
            rate: None,
            remaining_capacity: None,
            voltage_mv: None,
        })
    );
}

/// The ASUS FA608PP's `UPBS`: the EC's signed 16-bit current `MBCT`, made
/// positive with 32-bit constants in 64-bit AML.
#[test]
fn an_asus_discharge_rate_negated_in_64_bit_aml_is_read() {
    let upbs = |mbct: u16| {
        let mut rate = u64::from(mbct);
        if rate & 0x8000 != 0 {
            rate |= 0xffff_0000;
            rate = (!rate).wrapping_add(1);
        }
        rate
    };
    // -1500 mA, and the 3672 mA of a charge.
    assert_eq!(upbs(0xfa24), 0xffff_ffff_0000_05dc);
    for (flags, mbct, rate) in [(1, 0xfa24, 1_500), (2, 3_672, 3_672), (1, 0x8000, 0x8000)] {
        let state = parse_state(Value::Package(vec![
            Value::Integer(flags),
            Value::Integer(upbs(mbct)),
            Value::Integer(4_418),
            Value::Integer(17_450),
        ]))
        .unwrap();
        assert_eq!(
            corrected(state, Unit::Charge),
            State {
                flags: flags as u32,
                rate: Some(rate),
                remaining_capacity: Some(4_418),
                voltage_mv: Some(17_450),
            }
        );
    }
}

#[test]
fn a_charge_firmwares_signed_16_bit_rate_is_corrected_and_others_are_kept() {
    let state = |rate| State {
        flags: 1,
        rate,
        remaining_capacity: Some(1),
        voltage_mv: Some(2),
    };
    // Linux's DSDT correction: a negative 16-bit rate is its magnitude.
    assert_eq!(
        corrected(state(Some(0xfc18)), Unit::Charge),
        state(Some(1_000))
    );
    assert_eq!(
        corrected(state(Some(1_000)), Unit::Charge),
        state(Some(1_000))
    );
    assert_eq!(corrected(state(None), Unit::Charge), state(None));
    // mW rates are kept verbatim.
    assert_eq!(
        corrected(state(Some(0xfc18)), Unit::Energy),
        state(Some(0xfc18))
    );
}

#[test]
fn identity_bounds_preserve_raw_bytes_without_utf8_or_termination_assumptions() {
    assert_eq!(
        text(Value::String(vec![0xff; 100]), Method::Information).unwrap(),
        vec![0xff; 31]
    );
    assert_eq!(
        text(Value::Buffer(vec![]), Method::Information).unwrap(),
        b""
    );
}
