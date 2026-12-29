// SPDX-License-Identifier: GPL-2.0-only
//! Where an I/O command's start and finish spend their time on the host, for
//! a report: each part's calls and time-stamp counter ticks since the last
//! [`take`]. A part costs two counter reads and two relaxed adds.

use crate::Clock;
use core::sync::atomic::{AtomicU64, Ordering};

/// The parts, in the order a command meets them. `Start` holds `Doorbell`,
/// and `Advance` holds `Status` and `Ring`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Part {
    /// A start's look for asynchronous events and namespace changes.
    Rescan,
    /// A start on the I/O queue: tag, pages, data copy, data pointers,
    /// submission entry and doorbell.
    Start,
    /// An I/O submission doorbell write.
    Doorbell,
    /// A look at the I/O completion queue: its completions' ends, read data
    /// copies included, retries and deadlines.
    Advance,
    /// A controller status read after a completion that looked invalid.
    Status,
    /// An I/O completion doorbell write.
    Ring,
}

pub const PARTS: [&str; 6] = ["rescan", "start", "doorbell", "advance", "status", "ring"];

static TIMES: [[AtomicU64; 2]; PARTS.len()] =
    [const { [const { AtomicU64::new(0) }; 2] }; PARTS.len()];

/// Each part's calls and ticks since the last call, by [`PARTS`].
pub fn take() -> [[u64; 2]; PARTS.len()] {
    core::array::from_fn(|part| {
        [
            TIMES[part][0].swap(0, Ordering::Relaxed),
            TIMES[part][1].swap(0, Ordering::Relaxed),
        ]
    })
}

/// Run `call`, counting it as `part`.
pub(super) fn timed<T>(part: Part, call: impl FnOnce() -> T) -> T {
    let since = Clock::ticks();
    let result = call();
    TIMES[part as usize][0].fetch_add(1, Ordering::Relaxed);
    TIMES[part as usize][1].fetch_add(Clock::ticks().wrapping_sub(since), Ordering::Relaxed);
    result
}

/// What a controller's timeout handling did, for the boot log: a disk that
/// stops answering shows nothing else until the guest gives up on it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Recovery {
    /// An I/O command passed its first deadline: its opcode, first block
    /// and the controller's CSTS then. `aborted` when an Abort went out; a
    /// fatally failed controller (CSTS.CFS) is reset at once instead.
    TimedOut {
        opcode: u8,
        lba: u64,
        status: u32,
        aborted: bool,
    },
    /// The controller ended an Abort: its result (bit 0 set when the
    /// command was not aborted) and status.
    AbortAnswered { result: u32, status: u32 },
    /// An aborted command passed its second deadline with its Abort
    /// unanswered: the controller is reset. Its CSTS then.
    AbortUnanswered { opcode: u8, status: u32 },
    /// The reset ended: the controller is ready again, `commands` run again.
    Restarted { commands: u32 },
    /// The reset failed: every command ends with this error's status
    /// (`0xffff_ffff` for a timeout or a removed controller).
    Failed { status: u32 },
}

/// The notes kept between two [`take_recoveries`]; older ones are counted
/// as lost.
const NOTES: usize = 16;

static NOTE_WORDS: [[AtomicU64; 2]; NOTES] = [const { [const { AtomicU64::new(0) }; 2] }; NOTES];
/// Each slot's note number plus one once its words are written.
static NOTE_SEQUENCE: [AtomicU64; NOTES] = [const { AtomicU64::new(0) }; NOTES];
static NOTES_WRITTEN: AtomicU64 = AtomicU64::new(0);
static NOTES_READ: AtomicU64 = AtomicU64::new(0);

impl Recovery {
    pub(super) fn encode(self) -> [u64; 2] {
        let pack = |kind: u64, opcode: u8, flag: bool, status: u32| {
            kind | u64::from(opcode) << 8 | u64::from(flag) << 16 | u64::from(status) << 32
        };
        match self {
            Self::TimedOut {
                opcode,
                lba,
                status,
                aborted,
            } => [pack(1, opcode, aborted, status), lba],
            Self::AbortAnswered { result, status } => {
                [pack(2, 0, false, status), u64::from(result)]
            }
            Self::AbortUnanswered { opcode, status } => [pack(3, opcode, false, status), 0],
            Self::Restarted { commands } => [pack(4, 0, false, 0), u64::from(commands)],
            Self::Failed { status } => [pack(5, 0, false, status), 0],
        }
    }

    pub(super) fn decode([head, value]: [u64; 2]) -> Option<Self> {
        let (opcode, flag, status) = ((head >> 8) as u8, head >> 16 & 1 == 1, (head >> 32) as u32);
        Some(match head & 0xff {
            1 => Self::TimedOut {
                opcode,
                lba: value,
                status,
                aborted: flag,
            },
            2 => Self::AbortAnswered {
                result: value as u32,
                status,
            },
            3 => Self::AbortUnanswered { opcode, status },
            4 => Self::Restarted {
                commands: value as u32,
            },
            5 => Self::Failed { status },
            _ => return None,
        })
    }
}

/// Keep `note` for the next [`take_recoveries`].
pub(super) fn note(note: Recovery) {
    let number = NOTES_WRITTEN.fetch_add(1, Ordering::Relaxed);
    let slot = (number % NOTES as u64) as usize;
    NOTE_SEQUENCE[slot].store(0, Ordering::Release);
    for (word, value) in NOTE_WORDS[slot].iter().zip(note.encode()) {
        word.store(value, Ordering::Relaxed);
    }
    NOTE_SEQUENCE[slot].store(number + 1, Ordering::Release);
}

/// The notes since the last call, oldest first, and how many were lost to
/// newer ones.
pub fn take_recoveries() -> (alloc::vec::Vec<Recovery>, u64) {
    let written = NOTES_WRITTEN.load(Ordering::Acquire);
    let read = NOTES_READ.swap(written, Ordering::Relaxed).min(written);
    let first = read.max(written.saturating_sub(NOTES as u64));
    let mut lost = first - read;
    let mut notes = alloc::vec::Vec::new();
    for number in first..written {
        let slot = (number % NOTES as u64) as usize;
        let words = [
            NOTE_WORDS[slot][0].load(Ordering::Relaxed),
            NOTE_WORDS[slot][1].load(Ordering::Relaxed),
        ];
        match (NOTE_SEQUENCE[slot].load(Ordering::Acquire) == number + 1)
            .then(|| Recovery::decode(words))
            .flatten()
        {
            Some(note) => notes.push(note),
            None => lost += 1,
        }
    }
    (notes, lost)
}
