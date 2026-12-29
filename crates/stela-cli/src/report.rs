//! Speed reports: how fast macOS ran on this PC, sent to Stambha's author by
//! those who said yes. The question comes once, at a terminal, after a
//! command that made, updated or read a stick; nothing is sent before a yes,
//! and a no is kept. After a yes each later start in the stick's boot log is
//! sent once, by the next such command, which says so. `stambha report` shows
//! the last one sent and turns them on or off.
//!
//! A report holds [`Report`]'s fields and nothing else: no name, address,
//! serial number, file or app. The server refuses any other field, and keeps
//! the day and not the sender's address.
use crate::setup::cache_dir;
use anyhow::{Context, Result};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::{
    fmt::Write as _,
    fs,
    io::IsTerminal,
    path::{Path, PathBuf},
    sync::Mutex,
    time::Duration,
};

const SERVER: &str = "https://stambha-report.stambha-report.workers.dev/v1/report";
/// The reports one request holds at most, as the server takes them.
const MOST: usize = 10;
/// The starts remembered as sent.
const REMEMBERED: usize = 200;

/// One start of the installed macOS.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub(crate) struct Report {
    stambha: String,
    #[serde(skip_serializing_if = "Option::is_none", default)]
    macos: Option<String>,
    cpu: String,
    #[serde(skip_serializing_if = "Option::is_none", default)]
    gpu: Option<String>,
    ram_gb: f64,
    /// Seconds from Stambha's first line to macOS's start.
    #[serde(skip_serializing_if = "Option::is_none", default)]
    start_s: Option<f64>,
    ran_s: f64,
    /// Millions of instructions a second, over the run and at best.
    speed_mips: f64,
    best_mips: f64,
    /// Pictures a second while any were drawn.
    #[serde(skip_serializing_if = "Option::is_none", default)]
    fps: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none", default)]
    busy_pct: Option<f64>,
    gpu_lost: u32,
    end: String,
}

#[derive(Default, Serialize, Deserialize)]
struct Choice {
    /// The answer, once given.
    allowed: Option<bool>,
    /// Hashes of the starts sent.
    #[serde(default)]
    sent: Vec<String>,
    #[serde(default)]
    last: Vec<Report>,
}

/// The boot logs this run read from sticks.
static READ: Mutex<Vec<Vec<u8>>> = Mutex::new(Vec::new());
/// This run made or updated a stick, or read its log.
static ASK: Mutex<bool> = Mutex::new(false);

/// A command worth the question finished its work on a stick, whose boot
/// log, if it has one, is `log`.
pub(crate) fn note(log: Option<Vec<u8>>) {
    *ASK.lock().unwrap_or_else(|error| error.into_inner()) = true;
    let mut read = READ.lock().unwrap_or_else(|error| error.into_inner());
    read.extend(log);
}

const FILE: &str = "speed-reports.json";

/// Where the choice is kept: in the home of the person who ran the command,
/// so that `stambha report`, which needs no `sudo`, shows and turns off what
/// a run through `sudo` sent.
fn file() -> PathBuf {
    #[cfg(unix)]
    if let Some(cache) = crate::setup::person_cache() {
        return cache.join(FILE);
    }
    cache_dir().join(FILE)
}

fn read(path: &Path) -> Option<Choice> {
    serde_json::from_slice(&fs::read(path).ok()?).ok()
}

fn load() -> Choice {
    let choice = read(&file()).unwrap_or_default();
    // 0.6.7's first builds kept it in the run's own cache, which is root's
    // under Linux's `sudo`.
    let older = Some(cache_dir().join(FILE)).filter(|path| *path != file());
    match older.and_then(|path| read(&path)) {
        Some(older) => joined(choice, older),
        None => choice,
    }
}

/// `choice` with what only the `older` file holds: a start sent before is
/// not sent again, and an answer given in `choice` stands.
fn joined(mut choice: Choice, older: Choice) -> Choice {
    choice.allowed = choice.allowed.or(older.allowed);
    for sent in older.sent {
        if !choice.sent.contains(&sent) {
            choice.sent.push(sent);
        }
    }
    if choice.last.is_empty() {
        choice.last = older.last;
    }
    choice
}

fn save(choice: &Choice) -> Result<()> {
    let path = file();
    #[cfg(unix)]
    let _handback = path.parent().map(crate::setup::cache_handback);
    if let Some(folder) = path.parent() {
        fs::create_dir_all(folder)?;
    }
    fs::write(&path, serde_json::to_vec_pretty(choice)?)
        .with_context(|| format!("cannot write {}", path.display()))
}

/// The value after `name` in `line`, up to a space.
fn value<'a>(line: &'a str, name: &str) -> Option<&'a str> {
    let at = line.find(name)? + name.len();
    line[at..].split([' ', ',']).next()
}

/// `text` as a part's name, of what one is written with.
fn part(text: &str) -> Option<String> {
    let kept: String = text
        .chars()
        .filter(|c| c.is_alphanumeric() || " .,()/+-@®™".contains(*c))
        .take(80)
        .collect();
    let kept = kept.trim();
    (!kept.is_empty()).then(|| kept.to_owned())
}

/// A line's seconds since the PC started.
fn stamp(line: &str) -> Option<f64> {
    line.strip_prefix('[')?
        .split(']')
        .next()?
        .trim()
        .parse()
        .ok()
}

fn tenth(value: f64) -> f64 {
    (value * 10.0).round() / 10.0
}

/// The starts of an installed macOS in a boot log, each with its hash.
fn parse(log: &str) -> Vec<(String, Report)> {
    const BOOT: &str = "=== STAMBHA BOOT ";
    let mut starts: Vec<(&str, Vec<&str>)> = Vec::new();
    for line in log.lines() {
        match line.find(BOOT) {
            Some(at) => starts.push((&line[at..], Vec::new())),
            None => {
                if let Some((_, lines)) = starts.last_mut() {
                    lines.push(line);
                }
            }
        }
    }
    starts
        .into_iter()
        .filter_map(|(head, lines)| {
            let hash = hex::encode(&Sha256::digest(head.as_bytes())[..8]);
            Some((hash, one(head, &lines)?))
        })
        .collect()
}

fn one(head: &str, lines: &[&str]) -> Option<Report> {
    let first = lines.iter().find_map(|line| stamp(line))?;
    let (mut cpu, mut ram, mut gpu, mut macos, mut began) = (None, None, None, None, None);
    let (mut last, mut retired, mut best) = (None, 0.0, 0.0_f64);
    let (mut pictures, mut idle) = ((0.0, 0), (0.0, 0));
    let (mut lost, mut end) = (0, "unknown");
    for line in lines {
        let at = stamp(line);
        let text = line.split_once("] ").map_or(*line, |(_, text)| text);
        if text.starts_with("HOST version=") {
            cpu = text.split('"').nth(1).and_then(part);
            ram = value(text, " ram=").and_then(|ram| ram.trim_end_matches("GB").parse().ok());
        } else if text.starts_with("STEP Starting macOS") {
            began = at;
        } else if let Some(select) = text.strip_prefix("GPU SELECT 0") {
            if gpu.is_none()
                && select
                    .split(';')
                    .any(|said| said.trim().starts_with("started"))
            {
                let named = select
                    .split_once(" rev ")
                    .and_then(|(_, rest)| rest.split_once(' '));
                gpu = named.and_then(|(_, name)| part(name.split(':').next()?));
            }
        } else if let Some(version) = text.strip_prefix("GUEST| Darwin Kernel Version ") {
            let mut numbers = version.split(['.', ':']);
            if let (Some(major), Some(minor)) = (numbers.next(), numbers.next())
                && [major, minor].iter().all(|n| n.parse::<u16>().is_ok())
            {
                macos = Some(format!("{major}.{minor}"));
            }
        } else if text.starts_with("GUEST PERFORMANCE ") {
            last = at.or(last);
            retired = value(text, " retired=")
                .and_then(|n| n.parse().ok())
                .unwrap_or(retired);
            let now: f64 = value(text, "instructions_per_second=")
                .and_then(|n| n.parse().ok())
                .unwrap_or(0.0);
            best = best.max(now / 1e6);
        } else if text.starts_with("DCP PACING ") {
            if let Some(rate) = value(text, " per_second=").and_then(|n| n.parse::<f64>().ok())
                && rate > 0.0
            {
                pictures = (pictures.0 + rate, pictures.1 + 1);
            }
        } else if let Some(cores) = text.strip_prefix("PES TIME idle%") {
            for core in cores.split(' ').skip(1) {
                if let Some(share) = core
                    .split_once(':')
                    .and_then(|(_, shares)| shares.split('/').next()?.parse::<f64>().ok())
                {
                    idle = (idle.0 + share, idle.1 + 1);
                }
            }
        } else if text.contains("was lost while macOS ran") {
            lost += 1;
        } else if text.starts_with("STAMBHA RESTART") {
            end = "restart";
        } else if text.starts_with("STAMBHA POWER-OFF") {
            end = "off";
        } else if text.starts_with("STAMBHA FATAL") || text.starts_with("STAMBHA STOPPED") {
            end = "stopped";
        }
    }
    let (began, last) = (began?, last?);
    let ran = last - began;
    (ran >= 60.0 && retired > 0.0).then_some(())?;
    Some(Report {
        stambha: value(head, "version=")?.chars().take(32).collect(),
        macos,
        cpu: cpu?,
        gpu,
        ram_gb: ram?,
        start_s: Some(tenth((began - first).max(0.0))),
        ran_s: tenth(ran),
        speed_mips: tenth(retired / ran / 1e6),
        best_mips: tenth(best),
        fps: (pictures.1 > 0).then(|| tenth(pictures.0 / f64::from(pictures.1))),
        busy_pct: (idle.1 > 0)
            .then(|| tenth((100.0 - idle.0 / f64::from(idle.1)).clamp(0.0, 100.0))),
        gpu_lost: lost,
        end: end.into(),
    })
}

impl Report {
    /// Every field, as people read it.
    fn shown(&self) -> String {
        let mut text = String::new();
        let mut row = |name: &str, value: String| {
            let _ = writeln!(text, "{name:<25}{value}");
        };
        row("Stambha", self.stambha.clone());
        if let Some(macos) = &self.macos {
            row("macOS", macos.clone());
        }
        row("Processor", self.cpu.clone());
        if let Some(gpu) = &self.gpu {
            row("Graphics", gpu.clone());
        }
        row("Memory", format!("{} GB", self.ram_gb));
        if let Some(start) = self.start_s {
            row("Time until macOS began", format!("{start:.0} s"));
        }
        row("Ran for", format!("{:.0} min", self.ran_s / 60.0));
        row(
            "Speed",
            format!(
                "{:.0} million steps a second ({:.0} at best)",
                self.speed_mips, self.best_mips
            ),
        );
        if let Some(fps) = self.fps {
            row("Screen updates", format!("{fps} a second"));
        }
        if let Some(busy) = self.busy_pct {
            row("Processor busy", format!("{busy:.0}%"));
        }
        row("Graphics crashes", self.gpu_lost.to_string());
        row(
            "How it ended",
            match self.end.as_str() {
                "restart" => "restarted",
                "off" => "turned off",
                "stopped" => "Stambha stopped",
                _ => "not known",
            }
            .into(),
        );
        text
    }
}

fn send(server: &str, reports: &[Report]) -> Result<()> {
    #[derive(Serialize)]
    struct Body<'a> {
        schema: u32,
        reports: &'a [Report],
    }
    let body = serde_json::to_vec(&Body { schema: 1, reports })?;
    reqwest::blocking::Client::builder()
        .timeout(Duration::from_secs(8))
        .redirect(reqwest::redirect::Policy::none())
        .build()?
        .post(server)
        .header(reqwest::header::CONTENT_TYPE, "application/json")
        .body(body)
        .send()?
        .error_for_status()?;
    Ok(())
}

/// The reports of `logs` not sent yet, the newest [`MOST`].
fn unsent(choice: &Choice, logs: &[Vec<u8>]) -> Vec<(String, Report)> {
    let mut found: Vec<(String, Report)> = Vec::new();
    for log in logs {
        for (hash, report) in parse(&String::from_utf8_lossy(log)) {
            if !choice.sent.contains(&hash) && found.iter().all(|(held, _)| *held != hash) {
                found.push((hash, report));
            }
        }
    }
    let extra = found.len().saturating_sub(MOST);
    found.split_off(extra)
}

/// After a command: the question, if it was never answered, and what a yes
/// allows. Nothing here fails the command, which is done.
pub(crate) fn after_command() {
    let logs = std::mem::take(&mut *READ.lock().unwrap_or_else(|error| error.into_inner()));
    let ask = std::mem::take(&mut *ASK.lock().unwrap_or_else(|error| error.into_inner()));
    let terminal = std::io::stdin().is_terminal() && std::io::stderr().is_terminal();
    if cfg!(test) || !ask || !terminal {
        return;
    }
    let mut choice = load();
    let reports = unsent(&choice, &logs);
    if choice.allowed.is_none() {
        let Ok(answer) = question(reports.last().map(|(_, report)| report)) else {
            // Escape is no answer: the next command asks.
            return;
        };
        choice.allowed = Some(answer);
        if save(&choice).is_err() {
            return;
        }
        if !answer {
            let _ = cliclack::log::info("Nothing was sent, and you won't be asked again.");
            return;
        }
        if reports.is_empty() {
            let _ = cliclack::log::info("Thank you! Reports start after macOS has run once.");
        }
    }
    if choice.allowed != Some(true) || reports.is_empty() {
        return;
    }
    let (hashes, reports): (Vec<String>, Vec<Report>) = reports.into_iter().unzip();
    // Offline, or the server is away: the next command sends them.
    if send(SERVER, &reports).is_ok() {
        choice.sent.extend(hashes);
        let old = choice.sent.len().saturating_sub(REMEMBERED);
        choice.sent.drain(..old);
        choice.last = reports;
        let _ = save(&choice);
        let _ = cliclack::log::info(
            "Speed report sent, thank you! See it, or turn this off: stambha report",
        );
    }
}

fn question(report: Option<&Report>) -> std::io::Result<bool> {
    let example = report.map_or_else(
        || {
            "Your processor, graphics and memory, the Stambha and macOS versions,\n\
             how fast macOS ran, and whether it crashed."
                .to_owned()
        },
        Report::shown,
    );
    cliclack::note(
        "Help make Stambha faster on your PC",
        format!(
            "Speed reports show me what's slow on PCs like yours, so I know what to fix\n\
         next. This is everything in one:\n\n{example}\n\
         No names, serial numbers, files or apps, and your IP address isn't saved.\n\
         If you say yes, new ones are sent when you use this app. You can turn it\n\
         off any time with: stambha report --off"
        ),
    )?;
    cliclack::select("Share speed reports?")
        .item(true, "Share speed reports", "")
        .item(false, "Don't share", "")
        .interact()
}

/// `stambha report`: the last report sent, and the choice.
pub(crate) fn command(on: bool, off: bool) -> Result<()> {
    let mut choice = load();
    if on || off {
        choice.allowed = Some(on);
        save(&choice)?;
    }
    match choice.allowed {
        Some(true) => println!("Speed reports are on. Turn them off: stambha report --off"),
        Some(false) => println!("Speed reports are off. Turn them on: stambha report --on"),
        None => println!("Nothing was sent yet. You are asked before the first speed report."),
    }
    if choice.allowed == Some(true) && choice.last.is_empty() {
        println!("None was sent yet: one goes out after macOS has run and you use this app.");
    }
    for report in &choice.last {
        println!("\nSent last:\n{}", report.shown());
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    const LOG: &str = "\
=== STAMBHA BOOT 4 === version=0.6.6 firmware_clock=2026-12-17T01:07:11
[   20.000] STAMBHA UEFI MOUNT version=0.6.6
[   21.285] HOST version=0.6.6 cpu=\"AMD Ryzen 7 8840U w/ Radeon 780M Graphics\" family=0x19 ram=16.5GB firmware=\"X\"
[   54.000] GPU SELECT 0000:03:00.0 1002:1900 rev c8 AMD Radeon 780M: integrated, draws; started first
[   55.000] STEP Starting macOS t=55.000
[   55.200] GUEST| Darwin Kernel Version 27.2.0: Wed Oct 14
[   58.000] GUEST| joined Garvits-Home by someone@example.com
[  105.000] GUEST PERFORMANCE retired=50000000000 interval_retired=1 instructions_per_second=2000000000 loops=1
[  105.100] PES TIME idle%/spin%/sync% 0:0/0/0 1:50/0/0
[  105.200] DCP PACING seconds=10.0 presented=5 per_second=8.0 gap_ms=1
[  155.000] GUEST PERFORMANCE retired=100000000000 interval_retired=1 instructions_per_second=1000000000 loops=1
[  156.000] STAMBHA RESTART code=0x15
=== STAMBHA BOOT 5 === version=0.6.6 firmware_clock=2026-12-17T02:00:00
[   20.000] HOST version=0.6.6 cpu=\"X\" ram=16.5GB
[   55.000] STEP Starting the macOS installer t=55.000
[  155.000] GUEST PERFORMANCE retired=100000000000 interval_retired=1 instructions_per_second=1000000000 loops=1
";

    #[test]
    fn a_report_holds_the_numbers_of_an_installed_macos_start_and_nothing_else() {
        let found = parse(LOG);
        assert_eq!(found.len(), 1, "the installer's start is none");
        let report = &found[0].1;
        assert_eq!(
            *report,
            Report {
                stambha: "0.6.6".into(),
                macos: Some("27.2".into()),
                cpu: "AMD Ryzen 7 8840U w/ Radeon 780M Graphics".into(),
                gpu: Some("AMD Radeon 780M".into()),
                ram_gb: 16.5,
                start_s: Some(35.0),
                ran_s: 100.0,
                speed_mips: 1000.0,
                best_mips: 2000.0,
                fps: Some(8.0),
                busy_pct: Some(75.0),
                gpu_lost: 0,
                end: "restart".into(),
            }
        );
        let sent = serde_json::to_string(report).unwrap();
        assert!(!sent.contains("Garvit") && !sent.contains('@'), "{sent}");
        // The question shows each of them.
        let shown = report.shown();
        for value in [
            "0.6.6",
            "27.2",
            "8840U",
            "780M",
            "16.5",
            "35 s",
            "2 min",
            "1000",
            "2000",
            "8 a",
            "75%",
            "restarted",
        ] {
            assert!(shown.contains(value), "{value} in {shown}");
        }
    }

    /// dev6400's `stambha log` ran through `sudo` and sent a report, and
    /// `stambha report` without it said nothing was sent: each read its own
    /// home's file, so `--off` turned nothing off either.
    #[test]
    fn an_answer_kept_in_root_s_home_is_taken_over_and_a_newer_one_stands() {
        let sent = |hash: &str| Choice {
            allowed: Some(true),
            sent: vec![hash.into()],
            last: parse(LOG).into_iter().map(|(_, report)| report).collect(),
        };
        let taken = joined(Choice::default(), sent("a"));
        assert_eq!(taken.allowed, Some(true));
        assert_eq!(taken.sent, ["a"]);
        assert_eq!(taken.last.len(), 1);
        let off = Choice {
            allowed: Some(false),
            sent: vec!["b".into(), "a".into()],
            last: Vec::new(),
        };
        let kept = joined(off, sent("a"));
        assert_eq!(kept.allowed, Some(false));
        assert_eq!(kept.sent, ["b", "a"]);
    }

    #[test]
    fn a_start_is_sent_once() {
        let mut choice = Choice::default();
        let logs = [LOG.as_bytes().to_vec(), LOG.as_bytes().to_vec()];
        let found = unsent(&choice, &logs);
        assert_eq!(found.len(), 1);
        choice.sent.push(found[0].0.clone());
        assert!(unsent(&choice, &logs).is_empty());
    }

    #[test]
    fn a_report_goes_to_the_server_whole_and_a_refusal_is_an_error() {
        let answer = |status: &str| {
            vec![format!(
                "HTTP/1.1 {status}\r\nContent-Length: 0\r\nConnection: close\r\n\r\n"
            )]
        };
        let reports: Vec<Report> = parse(LOG).into_iter().map(|(_, report)| report).collect();
        let (url, served) = crate::net::tests::serve(answer("200 OK"));
        send(&url, &reports).unwrap();
        assert_eq!(served.load(std::sync::atomic::Ordering::SeqCst), 1);
        let (url, _) = crate::net::tests::serve(answer("400 Bad Request"));
        assert!(send(&url, &reports).is_err());
    }
}
