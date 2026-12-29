//! Input reads a started device does not acknowledge: kept and read again,
//! as Linux `i2c_hid_get_input` does.
use super::*;
use crate::input::ptp::tests::{EMPTY, descriptor as touchpad_descriptor, report};

const INPUT_MODE_ID: u8 = 3;

/// A precision touchpad without a readable pin, in touchpad mode.
fn pad() -> (HidInput<Model, Polled, Time>, Rc<RefCell<Hardware>>) {
    let time = Rc::new(Cell::new(0));
    let h = Rc::new(RefCell::new(Hardware::new(time.clone(), 0x04f3, 0x32e2)));
    {
        let mut h = h.borrow_mut();
        h.report_desc = touchpad_descriptor();
        let length = h.report_desc.len() as u16;
        h.desc[4..6].copy_from_slice(&length.to_le_bytes());
        h.keyed = true;
        h.idle_zero = true;
    }
    let mut device = Device::new(
        Model(h.clone()),
        Polled(h.clone()),
        Time(time.clone()),
        Rc::new(MinimumTime(time)),
        Address::SevenBit(0x2c),
        0x20,
        100,
    )
    .unwrap();
    device.initialize().unwrap();
    let mut input = HidInput::new(device, String::from("pad")).unwrap();
    assert!(input.set_touch_frames(true));
    (input, h)
}

fn pass(h: &Rc<RefCell<Hardware>>, us: u64) {
    let time = h.borrow().time.clone();
    time.set(time.get() + us);
}

fn touch(input: &mut HidInput<Model, Polled, Time>, h: &Rc<RefCell<Hardware>>) -> Vec<Input> {
    h.borrow_mut().input.push_back(Hardware::frame(&report(
        [(true, true, 1, 700, 300), EMPTY],
        30,
        1,
        false,
    )));
    let mut inputs = Vec::new();
    input.poll(&mut inputs).unwrap();
    inputs
}

#[test]
fn a_touchpad_that_misses_reads_is_kept_and_gives_its_next_touch() {
    let (mut input, h) = pad();
    let resets = h.borrow().reset_count;
    h.borrow_mut().silent = true;
    for _ in 0..3 {
        input.poll(&mut Vec::new()).unwrap();
        assert!(!input.device().needs_reset());
        pass(&h, 8_000);
    }
    assert_eq!(input.take_notices(), vec![Notice::Unanswered]);
    h.borrow_mut().silent = false;
    assert!(matches!(touch(&mut input, &h)[..], [Input::Touch(_)]));
    assert_eq!(
        input.take_notices(),
        vec![Notice::Answered(Silence {
            reads: 3,
            us: 24_000
        })]
    );
    assert!(input.is_precision_touchpad());
    assert_eq!(h.borrow().reset_count, resets);
}

#[test]
fn a_touchpad_that_restarted_while_silent_is_set_back_to_touchpad_mode() {
    let (mut input, h) = pad();
    h.borrow_mut().silent = true;
    input.poll(&mut Vec::new()).unwrap();
    pass(&h, MODE_CHECK_US);
    h.borrow_mut().device_reset();
    h.borrow_mut().silent = false;
    input.poll(&mut Vec::new()).unwrap();
    assert_eq!(
        input.take_notices(),
        vec![
            Notice::Unanswered,
            Notice::Answered(Silence {
                reads: 1,
                us: MODE_CHECK_US
            }),
            Notice::ModeRestored { count: 1 }
        ]
    );
    assert!(
        h.borrow()
            .features
            .iter()
            .any(|(id, bytes)| *id == INPUT_MODE_ID && bytes[0] == 3)
    );
    assert!(matches!(touch(&mut input, &h)[..], [Input::Touch(_)]));
}

#[test]
fn a_touchpad_still_in_touchpad_mode_after_a_long_silence_is_not_restarted() {
    let (mut input, h) = pad();
    let resets = h.borrow().reset_count;
    h.borrow_mut().silent = true;
    input.poll(&mut Vec::new()).unwrap();
    pass(&h, MODE_CHECK_US);
    h.borrow_mut().silent = false;
    assert!(matches!(touch(&mut input, &h)[..], [Input::Touch(_)]));
    assert_eq!(h.borrow().reset_count, resets);
}

#[test]
fn a_device_silent_past_the_limit_is_given_up_with_the_buss_error() {
    let (mut input, h) = pad();
    h.borrow_mut().silent = true;
    input.poll(&mut Vec::new()).unwrap();
    pass(&h, UNANSWERED_LIMIT_US);
    let error = input.poll(&mut Vec::new()).unwrap_err();
    assert!(Device::<Model, Polled, Time>::address_nack(error.kind));
    assert!(input.device().needs_reset());
}

#[test]
fn a_released_pin_ends_a_silence() {
    let (mut d, h) = ready();
    h.borrow_mut().input.push_back(Hardware::frame(&[17, 1, 2]));
    h.borrow_mut().silent = true;
    let missed = Some(InputReport::Unanswered { first: true });
    assert_eq!(d.poll().unwrap(), missed);
    h.borrow_mut().force_irq_low = true;
    assert_eq!(d.poll().unwrap(), None);
    pass(&h, UNANSWERED_LIMIT_US);
    h.borrow_mut().force_irq_low = false;
    assert_eq!(d.poll().unwrap(), missed);
    h.borrow_mut().silent = false;
    assert_eq!(d.poll().unwrap(), Some(InputReport::Data(vec![17, 1, 2])));
}

#[test]
fn another_bus_failure_still_stops_the_device() {
    let (mut input, h) = pad();
    h.borrow_mut().fail_next = true;
    assert!(input.poll(&mut Vec::new()).is_err());
    assert!(input.device().needs_reset());
}
