//! Each press given the guest's tablet, for a `CLICK` line: where it was,
//! how long and how far it was held, and when the guest had read it.
use super::distance;
use alloc::vec::Vec;

/// The clicks told of in one boot.
const MOST: u32 = 400;
/// A release the guest has not read for this long is told of as unread.
const UNREAD_US: u64 = 2_000_000;

/// One press, until every button was released.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Click {
    /// The buttons held, button 1 in bit 0.
    pub buttons: u8,
    pub at: (i32, i32),
    /// Where the display last showed the pointer's tip.
    pub shown: Option<(i32, i32)>,
    /// How far the pointer was from the press at the release, in pixels.
    pub moved: u64,
    pub held_ms: u64,
    /// From the last button change until the guest had read every one.
    pub read_ms: Option<u64>,
    /// Since the last press.
    pub after_ms: Option<u64>,
    pressed: u64,
    changed: u64,
    released: bool,
}

impl core::fmt::Display for Click {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let (x, y) = self.at;
        write!(f, "buttons={:#x} at={x},{y} shown=", self.buttons)?;
        match self.shown {
            Some((x, y)) => write!(f, "{x},{y}")?,
            None => f.write_str("none")?,
        }
        write!(f, " held_ms={} moved_px={}", self.held_ms, self.moved)?;
        match self.read_ms {
            Some(ms) => write!(f, " macos_read_ms={ms}")?,
            None => f.write_str(" macos_read_ms=unread")?,
        }
        match self.after_ms {
            Some(ms) => write!(f, " since_last_ms={ms}"),
            None => f.write_str(" since_last_ms=first"),
        }
    }
}

#[derive(Debug, Default)]
pub(super) struct Clicks {
    now: Option<Click>,
    last: Option<u64>,
    done: Vec<Click>,
    told: u32,
}

impl Clicks {
    /// The tablet was given `held` at `at`, the pointer shown at `shown`.
    pub fn buttons(&mut self, held: u8, at: (i32, i32), shown: Option<(i32, i32)>, now: u64) {
        if let Some(click) = self.now.as_mut().filter(|click| !click.released) {
            click.buttons |= held;
            click.read_ms = None;
            click.changed = now;
            if held == 0 {
                click.released = true;
                click.held_ms = now.saturating_sub(click.pressed) / 1000;
                click.moved = distance(at, click.at);
            }
            return;
        }
        if held == 0 {
            return;
        }
        // One whose release the guest has not read yet.
        self.finish();
        let last = self.last.replace(now);
        self.now = Some(Click {
            buttons: held,
            at,
            shown,
            moved: 0,
            held_ms: 0,
            read_ms: None,
            after_ms: last.map(|last| now.saturating_sub(last) / 1000),
            pressed: now,
            changed: now,
            released: false,
        });
    }

    /// At each turn of the input service: whether a button change still
    /// waits for the guest.
    pub fn turn(&mut self, waiting: bool, now: u64) {
        let Some(click) = &mut self.now else {
            return;
        };
        let since = now.saturating_sub(click.changed);
        if !waiting && click.read_ms.is_none() {
            click.read_ms = Some(since / 1000);
        }
        if click.released && (click.read_ms.is_some() || since > UNREAD_US) {
            self.finish();
        }
    }

    fn finish(&mut self) {
        if let Some(click) = self.now.take()
            && self.told < MOST
        {
            self.told += 1;
            self.done.push(click);
        }
    }

    pub fn take(&mut self) -> Vec<Click> {
        core::mem::take(&mut self.done)
    }
}
