//! Option files a person wrote by hand under a name Stambha does not read.
//! Options are read from `\EFI\stela\stela.cfg` and, where the stick has a
//! startup menu, from the chosen entry's line in `\EFI\stela\choices.cfg`,
//! which runs in place of `stela.cfg`'s. A tester who puts
//! `--intel-gpu-driver xe` in `stela.conf` (wowcool9798), or in `stela.cfg`
//! on a stick whose menu runs `choices.cfg`'s line (JoniG59, dev64), sees
//! no change and no word of why. The boot log now says which file holds
//! options that are not used, and where they go instead.
use alloc::{format, string::String, vec::Vec};

/// Names under `\EFI\stela\` that people wrote options into, or might,
/// that no part of Stambha reads.
pub const MISNAMED: &[&str] = &[
    "stela.conf",
    "stela.config",
    "stela.cfg.txt",
    "stela.txt",
    "stambha.cfg",
    "stambha.conf",
    "choices.conf",
    "choices.config",
    "choices.cfg.txt",
    "choices.txt",
    "config.cfg",
];

/// Where options go on this stick: the chosen entry's line in
/// `choices.cfg` where the stick has one, else `stela.cfg`.
fn read_from(choices: bool) -> &'static str {
    if choices {
        "on the line of the entry it starts in \\EFI\\stela\\choices.cfg"
    } else {
        "in \\EFI\\stela\\stela.cfg"
    }
}

/// The line for a file `name` found under `\EFI\stela\` that Stambha does
/// not read.
pub fn misnamed_line(name: &str, choices: bool) -> String {
    format!(
        "OPTIONS FILE \\EFI\\stela\\{name} is not read by Stambha: the options in it are NOT \
         used. Options go {}\n",
        read_from(choices)
    )
}

/// The option words (`--name`) of `stela_cfg` that `chosen` does not name
/// at all, in their order, each once: what a menu entry that runs its own
/// line leaves out. Lines starting with `#` are skipped.
pub fn left_out<'a>(stela_cfg: &'a str, chosen: &str) -> Vec<&'a str> {
    let named = |word: &str| {
        chosen
            .lines()
            .filter(|line| !line.trim_start().starts_with('#'))
            .flat_map(str::split_whitespace)
            .any(|other| flag(other) == word)
    };
    let mut out: Vec<&str> = Vec::new();
    for word in stela_cfg
        .lines()
        .filter(|line| !line.trim_start().starts_with('#'))
        .flat_map(str::split_whitespace)
        .filter(|word| word.starts_with("--"))
        .map(flag)
    {
        if !named(word) && !out.contains(&word) {
            out.push(word);
        }
    }
    out
}

/// The flag of a word: `--name=value` is `--name`.
fn flag(word: &str) -> &str {
    word.split_once('=').map_or(word, |(name, _)| name)
}

/// The line for options of `stela.cfg` the chosen entry's line does not
/// name; `None` where it names them all.
pub fn left_out_line(stela_cfg: &str, chosen: &str) -> Option<String> {
    let words = left_out(stela_cfg, chosen);
    if words.is_empty() {
        return None;
    }
    Some(format!(
        "OPTIONS stela.cfg names {}, which the chosen entry's line in \\EFI\\stela\\choices.cfg \
         does not: not used this start. To use them, add them to that line\n",
        words.join(" ")
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn options_of_stela_cfg_the_entry_does_not_name_are_listed_once() {
        let stela = "--system --disk ab:cd --intel-gpu-driver xe --display-size 1560x1040\n\
                     # --never this\n--intel-gpu-driver xe";
        let chosen = "--system --disk=ef:01 --display-size 1920x1080";
        assert_eq!(
            left_out(stela, chosen),
            ["--intel-gpu-driver"],
            "a flag the entry names with another value is not listed"
        );
        let line = left_out_line(stela, chosen).unwrap();
        assert!(line.starts_with("OPTIONS stela.cfg names --intel-gpu-driver, which"));
        assert!(line.contains("choices.cfg"));
        assert_eq!(left_out_line(stela, stela), None);
        assert_eq!(left_out_line("", chosen), None);
    }

    #[test]
    fn a_misnamed_file_is_named_with_where_options_go() {
        let line = misnamed_line("stela.conf", true);
        assert!(line.contains("\\EFI\\stela\\stela.conf is not read"));
        assert!(line.contains("NOT used"));
        assert!(line.contains("choices.cfg"));
        assert!(misnamed_line("stela.conf", false).contains("\\EFI\\stela\\stela.cfg"));
        // Neither file Stambha reads is in the list.
        assert!(!MISNAMED.contains(&"stela.cfg"));
        assert!(!MISNAMED.contains(&"choices.cfg"));
    }
}
