//! The page Install macOS opens before its disk picker on a PC whose
//! firmware shows, before Stela starts, no graphics card Stela can start
//! macOS with (`stela-boot`'s `choice::menu`). The install draws through no
//! GPU and would finish, an hour or more later, and the installed macOS then
//! stops at its first start: four reporters met exactly that. The page says
//! why and asks; it refuses nothing, since a card the firmware keeps powered
//! off answers only after Stela has started (`NvidiaNotice::NotYet`).
//!
//! Focus starts on Back, so Enter pressed out of habit goes back to the
//! menu; Right or Tab reaches Install anyway, as the disk picker's
//! confirmation does. What the page holds and how keys change it are here,
//! where the host tests reach them; `stela-boot` paints it.
use alloc::{format, string::String, vec::Vec};
use stela_loader::host_firmware::bundle::NvidiaNotice;

/// What Stela starts macOS with, every maker's.
const NEEDED: &str = "macOS needs an NVIDIA GeForce GTX 16 or RTX 20, 30, 40 or 50 series card, an \
    AMD Radeon RX Vega or later, or Intel graphics from 6th generation Core processors on.";

/// Said on a PC without a graphics card Stela drives: the install itself
/// draws through no GPU and would finish, and the installed macOS then could
/// not start.
pub const NO_GPU: &str = "No graphics card Stambha can start macOS with was found: macOS can be \
    installed, but it will not start. It needs an NVIDIA GeForce GTX 16 or RTX 20, 30, 40 or 50 \
    series card, an AMD Radeon RX Vega or later, or Intel graphics from 6th generation Core \
    processors on.";

/// Said when no card Stela drives answers yet but a PCI port shows nothing
/// below it: a card the firmware left powered off there, as on some laptops,
/// answers only after Stela powers the port on.
pub const NO_GPU_YET: &str = "No graphics card Stambha can start macOS with was found yet: one a \
    laptop keeps powered off is found only after Stambha has started. macOS needs an NVIDIA \
    GeForce GTX 16 or RTX 20, 30, 40 or 50 series card, an AMD Radeon RX Vega or later, or Intel \
    graphics from 6th generation Core processors on.";

/// The page's reason. `shown` names the graphics cards that do answer, none
/// of which Stela drives: a Radeon RX 580's owner was told only that no
/// NVIDIA card was found yet, and installed (#166).
pub fn reason(notice: NvidiaNotice, shown: &[String]) -> Option<String> {
    let words = gpu_words(notice)?;
    let Some((last, rest)) = shown.split_last() else {
        return Some(String::from(words));
    };
    let cards = match rest {
        [] => format!("The {last} in this PC"),
        rest => format!("The {} and the {last} in this PC", rest.join(", the ")),
    };
    let laptop = match notice {
        NvidiaNotice::NotYet => {
            " A laptop may have a second card, which shows only after Stambha has started."
        }
        _ => "",
    };
    Some(format!(
        "{cards} cannot run macOS with Stambha. The install would finish, and macOS would then \
         never start. {NEEDED}{laptop}"
    ))
}

/// The page's title.
pub const TITLE: &str = "Install macOS on this PC?";

/// The page's question, under the reason.
pub const ASK: &str = "Installing takes an hour or more. Choose Install anyway only if you \
    know this PC has one of those cards.";

/// The words for the firmware census's `notice`; none when a card Stela
/// drives answers.
pub fn gpu_words(notice: NvidiaNotice) -> Option<&'static str> {
    match notice {
        NvidiaNotice::Driven => None,
        NvidiaNotice::Absent | NvidiaNotice::NotDriven => Some(NO_GPU),
        NvidiaNotice::NotYet => Some(NO_GPU_YET),
    }
}

/// A key as the page reads it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Key {
    Left,
    Right,
    Tab,
    Enter,
    Escape,
    Other,
}

/// The page's buttons, left to right.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Focus {
    Back,
    Install,
}

/// What a key press leads to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    Stay,
    /// Back to the startup menu, nothing started.
    Back,
    /// On to the disk picker.
    Install,
}

/// The page: its reason and the button with the focus.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Caution {
    pub reason: String,
    focus: Focus,
}

impl Caution {
    /// The page for the census's `notice`; `None` when a card Stela drives
    /// answers, or when another vendor's card this image drives does
    /// (`other_drawn`), and Install macOS goes on to the picker unasked.
    /// `shown` names the cards that answer ([`reason`]).
    pub fn new(notice: NvidiaNotice, other_drawn: bool, shown: &[String]) -> Option<Self> {
        if other_drawn {
            return None;
        }
        Some(Self {
            reason: reason(notice, shown)?,
            focus: Focus::Back,
        })
    }

    pub fn focus(&self) -> Focus {
        self.focus
    }

    pub fn press(&mut self, key: Key) -> Step {
        match key {
            Key::Escape => Step::Back,
            Key::Left => {
                self.focus = Focus::Back;
                Step::Stay
            }
            Key::Right => {
                self.focus = Focus::Install;
                Step::Stay
            }
            Key::Tab => {
                self.focus = match self.focus {
                    Focus::Back => Focus::Install,
                    Focus::Install => Focus::Back,
                };
                Step::Stay
            }
            Key::Enter => match self.focus {
                Focus::Back => Step::Back,
                Focus::Install => Step::Install,
            },
            Key::Other => Step::Stay,
        }
    }
}

/// `text` in lines of at most `columns` characters, broken between words;
/// a word longer than a line has a line of its own.
pub fn wrap(text: &str, columns: usize) -> Vec<&str> {
    let columns = columns.max(1);
    let mut lines = Vec::new();
    let mut start: Option<usize> = None;
    let mut end = 0;
    for (at, word) in text
        .split_ascii_whitespace()
        .map(|word| (word.as_ptr() as usize - text.as_ptr() as usize, word))
    {
        let word_end = at + word.len();
        match start {
            Some(first) if word_end - first <= columns => end = word_end,
            Some(first) => {
                lines.push(&text[first..end]);
                (start, end) = (Some(at), word_end);
            }
            None => (start, end) = (Some(at), word_end),
        }
    }
    if let Some(first) = start {
        lines.push(&text[first..end]);
    }
    lines
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_a_pc_without_a_card_stela_drives_is_asked() {
        assert_eq!(Caution::new(NvidiaNotice::Driven, false, &[]), None);
        for notice in [
            NvidiaNotice::Absent,
            NvidiaNotice::NotDriven,
            NvidiaNotice::NotYet,
        ] {
            let caution = Caution::new(notice, false, &[]).expect("asked");
            assert_eq!(Some(caution.reason.as_str()), gpu_words(notice));
            assert_eq!(caution.focus(), Focus::Back);
            // Another vendor's card this image draws with is macOS's GPU.
            assert_eq!(Caution::new(notice, true, &[]), None);
        }
        assert_eq!(gpu_words(NvidiaNotice::Absent), Some(NO_GPU));
        assert_eq!(gpu_words(NvidiaNotice::NotDriven), Some(NO_GPU));
        assert_eq!(gpu_words(NvidiaNotice::NotYet), Some(NO_GPU_YET));
        for words in [NO_GPU, NO_GPU_YET, NEEDED] {
            for maker in ["GTX 16", "Radeon RX Vega", "Intel graphics"] {
                assert!(words.contains(maker), "{words}");
            }
        }
    }

    #[test]
    fn a_card_too_old_is_named() {
        let polaris = [String::from("AMD Radeon RX 580 Series")];
        let caution = Caution::new(NvidiaNotice::NotYet, false, &polaris).unwrap();
        assert!(caution.reason.starts_with(
            "The AMD Radeon RX 580 Series in this PC cannot run macOS with Stambha. The install \
             would finish, and macOS would then never start."
        ));
        assert!(caution.reason.contains("A laptop may have a second card"));
        let absent = reason(NvidiaNotice::Absent, &polaris).unwrap();
        assert!(!absent.contains("laptop"));
        let two = [String::from("A"), String::from("B")];
        let named = reason(NvidiaNotice::NotDriven, &two).unwrap();
        assert!(named.starts_with("The A and the B in this PC cannot"));
        assert_eq!(reason(NvidiaNotice::Driven, &two), None);
    }

    #[test]
    fn enter_out_of_habit_goes_back() {
        let mut caution = Caution::new(NvidiaNotice::Absent, false, &[]).unwrap();
        assert_eq!(caution.press(Key::Enter), Step::Back);
        assert_eq!(caution.press(Key::Other), Step::Stay);
        assert_eq!(caution.press(Key::Escape), Step::Back);
    }

    #[test]
    fn install_anyway_takes_a_move_then_enter() {
        let mut caution = Caution::new(NvidiaNotice::NotYet, false, &[]).unwrap();
        assert_eq!(caution.press(Key::Right), Step::Stay);
        assert_eq!(caution.focus(), Focus::Install);
        assert_eq!(caution.press(Key::Enter), Step::Install);

        let mut caution = Caution::new(NvidiaNotice::NotYet, false, &[]).unwrap();
        assert_eq!(caution.press(Key::Tab), Step::Stay);
        assert_eq!(caution.focus(), Focus::Install);
        assert_eq!(caution.press(Key::Tab), Step::Stay);
        assert_eq!(caution.focus(), Focus::Back);
        caution.press(Key::Right);
        caution.press(Key::Left);
        assert_eq!(caution.press(Key::Enter), Step::Back);
        // Escape leaves even with Install focused.
        caution.press(Key::Right);
        assert_eq!(caution.press(Key::Escape), Step::Back);
    }

    #[test]
    fn wrap_breaks_between_words_within_the_width() {
        assert_eq!(wrap("", 10), Vec::<&str>::new());
        assert_eq!(wrap("one two three", 7), ["one two", "three"]);
        assert_eq!(wrap("  one   two  ", 20), ["one   two"]);
        assert_eq!(wrap("a verylongword b", 4), ["a", "verylongword", "b"]);
        for line in wrap(NO_GPU_YET, 50) {
            assert!(line.len() <= 50, "{line:?}");
        }
        let joined: Vec<&str> = wrap(ASK, 30)
            .into_iter()
            .flat_map(str::split_ascii_whitespace)
            .collect();
        assert_eq!(joined, ASK.split_ascii_whitespace().collect::<Vec<_>>());
    }
}
