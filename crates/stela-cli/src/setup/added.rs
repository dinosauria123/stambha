//! Options a user wrote by hand into `stela.cfg` or a startup choice.
//! Setup writes both files from its record, which does not hold them, so
//! every command that writes the files again (an update, a repair, a
//! settings change) adds them back to setup's own line. An option this
//! Stambha does not take stops the boot, so one that does not parse beside
//! setup's line is left out and named.
use super::record::Record;
use anyhow::Result;
use std::fmt::Write as _;
use stela_boot_core::options::{INSTALL, INSTALL_SOURCE, System, UPDATE_RESTORE, VERIFY_ON_READ};
use stela_loader::mount_interface::Choices;

/// What setup writes only into the Install and Update macOS choices, which
/// `stela.cfg`, the record's account of setup's own options, does not name.
const RESTORE: [&str; 5] = [
    INSTALL,
    INSTALL_SOURCE,
    VERIFY_ON_READ,
    UPDATE_RESTORE,
    "--development-restore",
];

/// The two files' text: setup's lines with the user's options.
pub(super) struct Settings {
    /// `stela.cfg`.
    pub(super) options: String,
    /// `choices.cfg`; none without an installed disk.
    pub(super) choices: Option<String>,
    pub(super) added: Added,
}

/// The user's options found in the files, each named once.
#[derive(Debug, Default, PartialEq, Eq)]
pub(super) struct Added {
    pub(super) kept: Vec<String>,
    pub(super) dropped: Vec<String>,
}

impl Added {
    /// The lines an update or repair says of them; nothing without any.
    pub(super) fn describe(&self, text: &mut String) -> Result<()> {
        if !self.kept.is_empty() {
            writeln!(
                text,
                "  options        keep the ones you added: {}",
                self.kept.join(" ")
            )?;
        }
        if !self.dropped.is_empty() {
            writeln!(
                text,
                "  options        remove the ones this Stambha would not start with: {}",
                self.dropped.join(" ")
            )?;
        }
        Ok(())
    }

    /// `line`, setup's own, with what the user added to `current`, the line
    /// on the stick: the options that neither `line` nor `setup`, the line
    /// setup last wrote, names. An option setup wrote then and not now was
    /// turned off, not added.
    fn merge(&mut self, line: &str, current: &str, setup: &str) -> String {
        let own: Vec<&str> = items(line).chain(items(setup)).map(name).collect();
        let mut waiting: Vec<String> = items(current)
            .filter(|item| !own.contains(&name(item)) && !RESTORE.contains(&name(item)))
            .map(|item| item.split_ascii_whitespace().collect::<Vec<_>>().join(" "))
            .collect();
        let mut merged = line.trim().to_owned();
        // One option may need another that stands after it, so those that
        // do not parse yet are tried again while any is taken.
        loop {
            let before = waiting.len();
            waiting.retain(|item| {
                let with = format!("{merged} {item}");
                if System::parse(&with).is_err() {
                    return true;
                }
                merged = with;
                note(&mut self.kept, item);
                false
            });
            if waiting.len() == before {
                break;
            }
        }
        for item in &waiting {
            note(&mut self.dropped, item);
        }
        if line.ends_with('\n') {
            merged.push('\n');
        }
        merged
    }
}

fn note(list: &mut Vec<String>, item: &str) {
    if !list.iter().any(|known| known == item) {
        list.push(item.into());
    }
}

/// The options of `line`, each with its values: `--gpu-aspm off`.
fn items(line: &str) -> impl Iterator<Item = &str> {
    let mut rest = line.trim();
    std::iter::from_fn(move || {
        if rest.is_empty() {
            return None;
        }
        let end = rest
            .match_indices("--")
            .map(|(at, _)| at)
            .find(|&at| at > 0 && rest.as_bytes()[at - 1].is_ascii_whitespace())
            .unwrap_or(rest.len());
        let (item, after) = rest.split_at(end);
        rest = after;
        Some(item.trim_end())
    })
}

fn name(item: &str) -> &str {
    item.split_ascii_whitespace().next().unwrap_or_default()
}

/// The files' text for `record`, with what the user added to `options` and
/// `choices`, the files as they are on the stick. A setup that is not
/// complete takes nothing from them: they may be another setup's.
pub(super) fn settings(
    record: &Record,
    options: Option<&str>,
    choices: Option<&str>,
) -> Result<Settings> {
    let mut added = Added::default();
    let mut line = record.options_text()?;
    let mut next = record.choices()?;
    if record.complete {
        if let Some(current) = options {
            line = added.merge(&line, current, &record.options);
        }
        let current = choices.and_then(|text| Choices::parse(text).ok());
        for entry in next.iter_mut().flat_map(|next| &mut next.entries) {
            let same = current
                .iter()
                .flat_map(|current| &current.entries)
                .find(|same| same.name == entry.name);
            if let Some(same) = same {
                entry.options = added.merge(&entry.options, &same.options, &record.options);
            }
        }
    }
    Ok(Settings {
        options: line,
        choices: next
            .map(|choices| choices.encode().map_err(anyhow::Error::msg))
            .transpose()?,
        added,
    })
}

/// Whether two option lines say the same: an option added in the middle of
/// a line, or an editor's line ending, changes nothing.
pub(super) fn same_options(one: &str, other: &str) -> bool {
    let sorted = |line| {
        let mut items: Vec<Vec<&str>> = items(line)
            .map(|item| item.split_ascii_whitespace().collect())
            .collect();
        items.sort();
        items
    };
    sorted(one) == sorted(other)
}

/// [`same_options`] for every choice of two `choices.cfg` texts.
pub(super) fn same_choices(one: Option<&str>, other: Option<&str>) -> bool {
    let (Some(one), Some(other)) = (one, other) else {
        return one == other;
    };
    let (Ok(one), Ok(other)) = (Choices::parse(one), Choices::parse(other)) else {
        return false;
    };
    one.timeout_seconds == other.timeout_seconds
        && one.entries.len() == other.entries.len()
        && one
            .entries
            .iter()
            .zip(&other.entries)
            .all(|(a, b)| a.name == b.name && same_options(&a.options, &b.options))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn merged(line: &str, current: &str, setup: &str) -> (String, Added) {
        let mut added = Added::default();
        let line = added.merge(line, current, setup);
        (line, added)
    }

    #[test]
    fn an_added_option_stays_and_one_setup_turned_off_goes() {
        let (line, added) = merged(
            "--system --input\n",
            "--system --gpu-aspm  off --profile --input\r\n",
            "--system --profile --input\n",
        );
        assert_eq!(line, "--system --input --gpu-aspm off\n");
        assert_eq!(added.kept, ["--gpu-aspm off"]);
        assert!(added.dropped.is_empty());
    }

    #[test]
    fn an_option_this_version_does_not_take_is_left_out() {
        let (line, added) = merged(
            "--system",
            "--system --gone-in-this-one --gpu-aspm sideways --old 5 --tier2 on",
            "--system",
        );
        assert_eq!(line, "--system --tier2 on");
        assert_eq!(added.kept, ["--tier2 on"]);
        assert_eq!(
            added.dropped,
            ["--gone-in-this-one", "--gpu-aspm sideways", "--old 5"]
        );
    }

    /// iPhone tethering's off switch, and the option that turned it on
    /// before it was on by default, survive an update as the user wrote them.
    #[test]
    fn an_update_keeps_the_iphone_tethering_options() {
        let setup = "--system --input --guest-network\n";
        let (line, added) = merged(
            setup,
            "--system --input --guest-network --no-iphone-tethering\n",
            setup,
        );
        assert_eq!(
            line,
            "--system --input --guest-network --no-iphone-tethering\n"
        );
        assert_eq!(added.kept, ["--no-iphone-tethering"]);
        let (line, added) = merged(
            setup,
            "--system --input --guest-network --iphone-tethering\n",
            setup,
        );
        assert_eq!(
            line,
            "--system --input --guest-network --iphone-tethering\n"
        );
        assert!(added.dropped.is_empty());
    }

    #[test]
    fn an_added_option_that_needs_a_later_one_stays_with_it() {
        let (line, added) = merged("--system", "--system --lid-sleep --lid method", "--system");
        assert_eq!(line, "--system --lid method --lid-sleep");
        assert!(added.dropped.is_empty());
    }

    #[test]
    fn setups_own_value_wins_and_a_restore_option_is_never_the_users() {
        let (line, added) = merged(
            "--system --guest-pes 8",
            "--system --guest-pes 4 --verify-on-read",
            "--system",
        );
        assert_eq!(line, "--system --guest-pes 8");
        assert_eq!(added, Added::default());
    }

    #[test]
    fn lines_compare_by_their_options_not_their_order() {
        assert!(same_options(
            "--system --a 1 --b\n",
            "--system --b  --a 1\r\n"
        ));
        assert!(!same_options(
            "--system --a 1 --b 2",
            "--system --a 2 --b 1"
        ));
    }
}
