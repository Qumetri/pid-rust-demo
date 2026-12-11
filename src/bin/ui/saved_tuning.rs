//! Gains saved by the auto-tune, so they survive a restart.
//!
//! One small text file, one line per controller input:
//!
//! ```text
//! # PID gains saved by the auto-tune (Tuning page).
//! # input | mode | Kp | Ki | Kd
//! Flow rate | PI | 0.2100 | 0.0390 | 0.0000
//! Simulated tank | PID | 0.3500 | 0.0610 | 0.1200
//! ```
//!
//! It lives in `~/.config/pid-ui/tuning.txt` (or under `$XDG_CONFIG_HOME`
//! when that is set). Plain text on purpose: you can read it, edit it, or
//! delete it to go back to the starting gains in main.rs. Gains are saved
//! per input because a level loop and a flow loop need very different
//! ones; choosing an input loads its saved gains, if it has any.
//!
//! No extra crates: the format is simple enough to split by hand.

use pid_rust_demo::pid::{Gains, Mode};
use pid_rust_demo::pump_curve::PumpCurve;
use pid_rust_demo::sensors::Input;
use std::fs;
use std::path::PathBuf;

/// One line of the file.
#[derive(Debug, Clone, PartialEq)]
pub struct SavedTuning {
    /// The input's label, as in the Input drop-down.
    pub input: String,
    pub mode: Mode,
    pub gains: Gains,
}

const HEADER: &str = "# PID gains saved by the auto-tune (Tuning page).\n# input | mode | Kp | Ki | Kd\n";

/// Where the file lives.
pub fn path() -> Option<PathBuf> {
    // `or_else` tries the second way only if the first gave None.
    let config = std::env::var_os("XDG_CONFIG_HOME")
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("HOME").map(|home| PathBuf::from(home).join(".config")))?;
    Some(config.join("pid-ui").join("tuning.txt"))
}

/// Pump A's measured curve, next to the gains: `pump-curve.txt`.
fn curve_path() -> Option<PathBuf> {
    Some(path()?.with_file_name("pump-curve.txt"))
}

/// The measured pump curve, or the built-in one if none was saved (or
/// the file is broken).
pub fn load_curve() -> PumpCurve {
    curve_path()
        .and_then(|path| fs::read_to_string(path).ok())
        .and_then(|text| PumpCurve::from_text(&text))
        .unwrap_or_default()
}

/// Save a measured pump curve; returns the file's path.
pub fn save_curve(curve: &PumpCurve) -> Result<PathBuf, String> {
    let path = curve_path().ok_or("no home folder to save in")?;
    if let Some(folder) = path.parent() {
        fs::create_dir_all(folder).map_err(|e| format!("{}: {e}", folder.display()))?;
    }
    fs::write(&path, curve.to_text()).map_err(|e| format!("{}: {e}", path.display()))?;
    Ok(path)
}

/// The saved mode and gains for `input`, if there are any.
pub fn find(input: Input) -> Option<(Mode, Gains)> {
    let text = fs::read_to_string(path()?).ok()?;
    let label = input.label();
    parse(&text)
        .into_iter()
        .find(|saved| saved.input == label)
        .map(|saved| (saved.mode, saved.gains))
}

/// Save the mode and gains for `input`, replacing its old line. Returns
/// the file's path, for the screen.
pub fn save(input: Input, mode: Mode, gains: Gains) -> Result<PathBuf, String> {
    let path = path().ok_or("no home folder to save in")?;
    // A missing file is fine: start an empty list.
    let mut all = fs::read_to_string(&path).map(|t| parse(&t)).unwrap_or_default();
    let entry = SavedTuning {
        input: input.label(),
        mode,
        gains,
    };
    // `iter_mut().find` gives a mutable reference to the matching line.
    match all.iter_mut().find(|saved| saved.input == entry.input) {
        Some(existing) => *existing = entry,
        None => all.push(entry),
    }
    if let Some(folder) = path.parent() {
        fs::create_dir_all(folder).map_err(|e| format!("{}: {e}", folder.display()))?;
    }
    fs::write(&path, format(&all)).map_err(|e| format!("{}: {e}", path.display()))?;
    Ok(path)
}

/// Read every valid line; comments, blank lines and broken lines are
/// skipped, so a hand edit gone wrong costs one line, not the file.
pub fn parse(text: &str) -> Vec<SavedTuning> {
    text.lines()
        .filter(|line| !line.trim().is_empty() && !line.trim_start().starts_with('#'))
        .filter_map(parse_line)
        .collect()
}

/// One line, or None if it does not have five good fields.
fn parse_line(line: &str) -> Option<SavedTuning> {
    let fields: Vec<&str> = line.split('|').map(str::trim).collect();
    // A slice pattern: matches only a list of exactly five fields.
    let [input, mode, kp, ki, kd] = fields.as_slice() else {
        return None;
    };
    Some(SavedTuning {
        input: input.to_string(),
        mode: mode_from_name(mode)?,
        gains: Gains {
            // `.ok()?` turns a failed number parse into "skip this line".
            kp: kp.parse().ok()?,
            ki: ki.parse().ok()?,
            kd: kd.parse().ok()?,
        },
    })
}

/// The whole file's text.
pub fn format(all: &[SavedTuning]) -> String {
    let mut text = HEADER.to_string();
    for saved in all {
        text.push_str(&format!(
            "{} | {} | {:.4} | {:.4} | {:.4}\n",
            saved.input,
            mode_name(saved.mode),
            saved.gains.kp,
            saved.gains.ki,
            saved.gains.kd
        ));
    }
    text
}

pub fn mode_name(mode: Mode) -> &'static str {
    match mode {
        Mode::P => "P",
        Mode::Pi => "PI",
        Mode::Pd => "PD",
        Mode::Pid => "PID",
    }
}

fn mode_from_name(name: &str) -> Option<Mode> {
    match name {
        "P" => Some(Mode::P),
        "PI" => Some(Mode::Pi),
        "PD" => Some(Mode::Pd),
        "PID" => Some(Mode::Pid),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_file_reads_back_what_was_written() {
        let all = vec![
            SavedTuning {
                input: "Flow rate".into(),
                mode: Mode::Pi,
                gains: Gains {
                    kp: 0.21,
                    ki: 0.039,
                    kd: 0.0,
                },
            },
            SavedTuning {
                input: "Simulated tank".into(),
                mode: Mode::Pid,
                gains: Gains {
                    kp: 0.35,
                    ki: 0.061,
                    kd: 0.12,
                },
            },
        ];
        assert_eq!(parse(&format(&all)), all);
    }

    #[test]
    fn broken_lines_are_skipped() {
        let text = "# comment\n\nFlow rate | PI | 0.2 | 0.04 | 0\nnonsense\nLevel | XX | 1 | 2 | 3\n";
        let all = parse(text);
        assert_eq!(all.len(), 1);
        assert_eq!(all[0].input, "Flow rate");
    }
}
