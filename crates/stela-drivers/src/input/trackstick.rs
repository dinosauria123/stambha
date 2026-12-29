// SPDX-License-Identifier: GPL-2.0-only
// Linux psmouse-base.c reference, Copyright (c) 1999-2002 Vojtech Pavlik,
// Copyright (c) 2003-2004 Dmitry Torokhov.
//! The PS/2 TrackPoint behind a touchpad's passthrough port (RMI4 F03, on
//! ThinkPads): brought to stream mode, its three-byte packets read as a
//! mouse's motion and buttons. Its acceleration stays its own.
use super::{Input, rmi::f03::ReceivedByte};
use alloc::vec::Vec;

const SET_DEFAULTS: u8 = 0xf6;
const ENABLE: u8 = 0xf4;
const ACKNOWLEDGE: u8 = 0xfa;
const RESEND: u8 = 0xfe;
/// A device that was reset says so, and no longer streams.
const SELF_TEST_PASSED: u8 = 0xaa;
/// How long a command waits for its answer, and how often it is sent.
const ANSWER_US: u64 = 500_000;
const TRIES: u8 = 8;
/// A packet's first byte: bit 3 set, no overflow. No command's answer and no
/// [`SELF_TEST_PASSED`] reads so.
const FIRST_MASK: u8 = 0xc8;
const FIRST: u8 = 0x08;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum State {
    /// The command whose answer is awaited.
    Commanding(u8),
    Streaming,
}

#[derive(Debug)]
pub(super) struct Trackstick {
    state: State,
    /// When the command was last sent, and how often.
    sent_us: Option<u64>,
    tries: u8,
    packet: [u8; 3],
    held: usize,
    buttons: u8,
}

impl Trackstick {
    pub(super) fn new() -> Self {
        Self {
            state: State::Commanding(SET_DEFAULTS),
            sent_us: None,
            tries: 0,
            packet: [0; 3],
            held: 0,
            buttons: 0,
        }
    }

    /// The buttons held, left, right and middle in bits 0..2.
    pub(super) fn buttons(&self) -> u8 {
        self.buttons
    }

    /// The byte to send now, if any.
    pub(super) fn send(&mut self, now_us: u64) -> Option<u8> {
        let State::Commanding(command) = self.state else {
            return None;
        };
        let waiting = self
            .sent_us
            .is_some_and(|sent| now_us.saturating_sub(sent) < ANSWER_US);
        if waiting || self.tries == TRIES {
            return None;
        }
        self.sent_us = Some(now_us);
        self.tries += 1;
        Some(command)
    }

    fn command(&mut self, command: u8) {
        (self.state, self.sent_us, self.tries) = (State::Commanding(command), None, 0);
        self.held = 0;
    }

    /// One byte of the device's. Motion goes to `inputs`; the caller reports
    /// [`Self::buttons`].
    pub(super) fn receive(&mut self, byte: ReceivedByte, inputs: &mut Vec<Input>) {
        if byte.timeout() || byte.parity_error() {
            self.held = 0;
            return;
        }
        let byte = byte.data;
        match self.state {
            State::Commanding(SET_DEFAULTS) if byte == ACKNOWLEDGE => self.command(ENABLE),
            State::Commanding(_) if byte == ACKNOWLEDGE => {
                self.state = State::Streaming;
                self.held = 0;
            }
            State::Commanding(_) if byte == RESEND => self.sent_us = None,
            State::Commanding(_) => {}
            State::Streaming if self.held == 0 && byte == SELF_TEST_PASSED => {
                self.buttons = 0;
                self.command(SET_DEFAULTS);
            }
            State::Streaming if self.held == 0 && byte & FIRST_MASK != FIRST => {}
            State::Streaming => {
                self.packet[self.held] = byte;
                self.held += 1;
                if self.held == self.packet.len() {
                    self.held = 0;
                    self.report(inputs);
                }
            }
        }
    }

    /// `psmouse_process_byte`'s plain packet: nine-bit counts, y upwards.
    fn report(&mut self, inputs: &mut Vec<Input>) {
        let [first, x, y] = self.packet.map(i16::from);
        let dx = x - (first << 4 & 0x100);
        let dy = (first << 3 & 0x100) - y;
        if (dx, dy) != (0, 0) {
            inputs.push(Input::Motion { dx, dy });
        }
        self.buttons = self.packet[0] & 7;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn received(data: u8) -> ReceivedByte {
        ReceivedByte { status: 1, data }
    }

    fn streaming() -> Trackstick {
        let mut stick = Trackstick::new();
        let mut inputs = Vec::new();
        assert_eq!(stick.send(0), Some(SET_DEFAULTS));
        assert_eq!(stick.send(1), None);
        stick.receive(received(ACKNOWLEDGE), &mut inputs);
        assert_eq!(stick.send(2), Some(ENABLE));
        stick.receive(received(ACKNOWLEDGE), &mut inputs);
        assert_eq!(stick.send(u64::MAX), None);
        assert!(inputs.is_empty());
        stick
    }

    #[test]
    fn it_streams_motion_and_buttons_once_enabled() {
        let mut stick = streaming();
        let mut inputs = Vec::new();
        // Three right, two up, the left button; then five left, one down.
        for byte in [0x09, 3, 2, 0x38, 0xfb, 0xff] {
            stick.receive(received(byte), &mut inputs);
        }
        assert_eq!(
            inputs,
            [
                Input::Motion { dx: 3, dy: -2 },
                Input::Motion { dx: -5, dy: 1 }
            ]
        );
        assert_eq!(stick.buttons(), 0);
        for byte in [0x0c, 0, 0] {
            stick.receive(received(byte), &mut inputs);
        }
        assert_eq!((inputs.len(), stick.buttons()), (2, 4));
    }

    #[test]
    fn a_lost_byte_or_a_reset_starts_over() {
        let mut stick = streaming();
        let mut inputs = Vec::new();
        stick.receive(received(0x08), &mut inputs);
        stick.receive(
            ReceivedByte {
                status: 0x41,
                data: 0,
            },
            &mut inputs,
        );
        // Out of step: no first byte of a packet.
        stick.receive(received(0x03), &mut inputs);
        for byte in [0x08, 1, 0] {
            stick.receive(received(byte), &mut inputs);
        }
        assert_eq!(inputs, [Input::Motion { dx: 1, dy: 0 }]);
        for byte in [SELF_TEST_PASSED, 0] {
            stick.receive(received(byte), &mut inputs);
        }
        assert_eq!(stick.send(0), Some(SET_DEFAULTS));
    }

    #[test]
    fn an_absent_stick_is_asked_a_few_times_only() {
        let mut stick = Trackstick::new();
        let sent = (0..100).filter(|n| stick.send(n * ANSWER_US).is_some());
        assert_eq!(sent.count(), usize::from(TRIES));
        let mut stick = Trackstick::new();
        stick.send(0);
        stick.receive(received(RESEND), &mut Vec::new());
        assert_eq!(stick.send(1), Some(SET_DEFAULTS));
    }
}
