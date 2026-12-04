//! The 3×4 keypad (0–9, `*`, `#`), wired straight to seven GPIOs.
//!
//! How it is read (docs/IO-MAP.md, "Pin budget"): each key joins one row
//! wire to one column wire. The columns are open-drain outputs: "active"
//! pulls the wire to GND, "inactive" lets it float. The rows are inputs
//! held high by the Pi's internal pull-ups. We pull one column low at a
//! time and read the four rows; a row that reads low means the key where
//! that row crosses this column is held down.
//!
//! ```text
//!              col 1   col 2   col 3
//!              GPIO7   GPIO19  GPIO20
//!   row 1 GPIO10  1       2       3
//!   row 2 GPIO9   4       5       6
//!   row 3 GPIO11  7       8       9
//!   row 4 GPIO8   *       0       #
//! ```
//!
//! A full scan takes well under a millisecond and runs every 20 ms. A key
//! counts once it reads the same in two scans in a row (debouncing: the
//! metal contacts bounce for a few milliseconds when pressed), and it
//! counts once per press, however long it is held.
//!
//! If a key gives the wrong character, the keypad's pins are in another
//! order than assumed: swap the names in `ROW_LINES` / `COL_LINES` (or
//! the wires) until "1" reads 1 and "#" reads #.
//!
//! The scanner thread hands each key press to the screen through a
//! `KeyQueue`; the screen's timer takes them out (src/bin/ui/entry.rs).

use std::collections::VecDeque;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// Row wires, top to bottom. Inputs with pull-up.
pub const ROW_LINES: [&str; 4] = ["GPIO10", "GPIO9", "GPIO11", "GPIO8"];
/// Column wires, left to right. Open-drain outputs.
pub const COL_LINES: [&str; 3] = ["GPIO7", "GPIO19", "GPIO20"];

/// The character printed on each key, by row and column.
pub const KEYS: [[char; 3]; 4] = [
    ['1', '2', '3'],
    ['4', '5', '6'],
    ['7', '8', '9'],
    ['*', '0', '#'],
];

/// Time between scans.
pub const SCAN_PERIOD: Duration = Duration::from_millis(20);

/// Key presses waiting for the screen, oldest first.
pub type KeyQueue = Arc<Mutex<VecDeque<char>>>;

/// What the Sensors page shows about the keypad.
#[derive(Clone, Debug, Default)]
pub struct KeypadState {
    /// `None` while scanning works; otherwise why it does not.
    pub error: Option<String>,
    /// The last key pressed and when, for testing the wiring.
    pub last_key: Option<(char, Instant)>,
    /// True once the GPIO lines were opened.
    pub running: bool,
}

pub type KeypadStatus = Arc<Mutex<KeypadState>>;

/// The key that one scan saw: exactly one key held gives that key; no
/// key, or several at once (ambiguous), gives `None`.
///
/// `held` lists (row, column) pairs that read as pressed.
pub fn decode(held: &[(usize, usize)]) -> Option<char> {
    match held {
        [(row, col)] => KEYS.get(*row).and_then(|r| r.get(*col)).copied(),
        _ => None,
    }
}

/// Turns raw scans into key presses: a key must read the same in two
/// scans in a row, and is reported once when it goes down.
#[derive(Default)]
pub struct Debouncer {
    /// What the previous scan saw.
    last_raw: Option<char>,
    /// The debounced state: the key held now, if any.
    stable: Option<char>,
}

impl Debouncer {
    /// Feed one scan; returns `Some(key)` on the scan where a press
    /// becomes certain.
    pub fn update(&mut self, raw: Option<char>) -> Option<char> {
        let mut pressed = None;
        if raw == self.last_raw && raw != self.stable {
            self.stable = raw;
            pressed = raw;
        }
        self.last_raw = raw;
        pressed
    }
}

pub fn new_queue() -> KeyQueue {
    Arc::new(Mutex::new(VecDeque::new()))
}

pub fn new_status() -> KeypadStatus {
    Arc::new(Mutex::new(KeypadState::default()))
}

/// Start the scanner thread. On a Mac or PC (or if the lines are busy) it
/// records the error, so the Sensors page can show it, and tries again
/// every few seconds.
pub fn start(queue: &KeyQueue, status: &KeypadStatus) {
    let queue = Arc::clone(queue);
    let status = Arc::clone(status);
    std::thread::Builder::new()
        .name("keypad".into())
        .spawn(move || run(queue, status))
        .expect("could not start keypad thread");
}

fn run(queue: KeyQueue, status: KeypadStatus) {
    loop {
        let mut keypad = match Keypad::open() {
            Ok(keypad) => keypad,
            Err(error) => {
                status.lock().unwrap().error = Some(error);
                std::thread::sleep(Duration::from_secs(5));
                continue;
            }
        };
        {
            let mut state = status.lock().unwrap();
            state.error = None;
            state.running = true;
        }
        let mut debouncer = Debouncer::default();
        loop {
            match keypad.scan() {
                Ok(raw) => {
                    if let Some(key) = debouncer.update(raw) {
                        queue.lock().unwrap().push_back(key);
                        status.lock().unwrap().last_key = Some((key, Instant::now()));
                    }
                }
                Err(error) => {
                    // Close the lines and open them again after a pause.
                    let mut state = status.lock().unwrap();
                    state.error = Some(error);
                    state.running = false;
                    break;
                }
            }
            std::thread::sleep(SCAN_PERIOD);
        }
        drop(keypad);
        std::thread::sleep(Duration::from_secs(5));
    }
}

#[cfg(target_os = "linux")]
pub struct Keypad {
    request: gpiocdev::Request,
    rows: [gpiocdev::line::Offset; 4],
    cols: [gpiocdev::line::Offset; 3],
}

#[cfg(target_os = "linux")]
impl Keypad {
    pub fn open() -> Result<Self, String> {
        use gpiocdev::line::{Bias, Drive, Value};

        // Find each named line. They are all on the Pi's main GPIO chip.
        let find = |name: &str| gpiocdev::find_named_line(name).ok_or(format!("{name} not found"));
        let row_lines = ROW_LINES.map(find);
        let col_lines = COL_LINES.map(find);
        // `?` inside a closure would only leave the closure, so check here.
        let mut rows = [0; 4];
        let mut cols = [0; 3];
        let mut chip = None;
        for (slot, line) in rows.iter_mut().zip(row_lines) {
            let line = line?;
            *slot = line.info.offset;
            chip.get_or_insert(line.chip);
        }
        for (slot, line) in cols.iter_mut().zip(col_lines) {
            *slot = line?.info.offset;
        }
        let chip = chip.expect("four rows");

        // `as_active_low` makes "active" mean "low" on every line, so a
        // pressed key reads Active and pulling a column low is Active.
        let request = gpiocdev::Request::builder()
            .on_chip(chip)
            .with_consumer("pid-ui keypad")
            .with_lines(&rows)
            .as_input()
            .as_active_low()
            .with_bias(Bias::PullUp)
            .with_lines(&cols)
            .as_output(Value::Inactive)
            .as_active_low()
            // Open drain: an inactive column floats instead of being
            // driven high, so two keys held at once never short a high
            // column to a low one.
            .with_drive(Drive::OpenDrain)
            .request()
            .map_err(|e| format!("cannot use the keypad pins: {e}"))?;
        Ok(Keypad {
            request,
            rows,
            cols,
        })
    }

    /// One pass over the three columns: the key held, if exactly one.
    pub fn scan(&mut self) -> Result<Option<char>, String> {
        use gpiocdev::line::Value;

        let mut held = Vec::new();
        for (c, &col) in self.cols.iter().enumerate() {
            self.request
                .set_value(col, Value::Active)
                .map_err(|e| e.to_string())?;
            // Let the wire settle: the pull-up has to recharge the row's
            // capacitance after the previous column let go.
            std::thread::sleep(Duration::from_micros(30));
            for (r, &row) in self.rows.iter().enumerate() {
                if self.request.value(row).map_err(|e| e.to_string())? == Value::Active {
                    held.push((r, c));
                }
            }
            self.request
                .set_value(col, Value::Inactive)
                .map_err(|e| e.to_string())?;
        }
        Ok(decode(&held))
    }
}

#[cfg(not(target_os = "linux"))]
pub struct Keypad;

#[cfg(not(target_os = "linux"))]
impl Keypad {
    pub fn open() -> Result<Self, String> {
        Err("GPIO is only available on the Raspberry Pi".to_string())
    }

    pub fn scan(&mut self) -> Result<Option<char>, String> {
        Err("GPIO is only available on the Raspberry Pi".to_string())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn one_key_decodes_and_several_do_not() {
        assert_eq!(decode(&[(0, 0)]), Some('1'));
        assert_eq!(decode(&[(3, 0)]), Some('*'));
        assert_eq!(decode(&[(3, 1)]), Some('0'));
        assert_eq!(decode(&[(3, 2)]), Some('#'));
        assert_eq!(decode(&[]), None);
        assert_eq!(decode(&[(0, 0), (1, 1)]), None);
    }

    #[test]
    fn a_press_counts_once_after_two_equal_scans() {
        let mut d = Debouncer::default();
        assert_eq!(d.update(Some('5')), None); // first contact
        assert_eq!(d.update(Some('5')), Some('5')); // confirmed
        assert_eq!(d.update(Some('5')), None); // still held
        assert_eq!(d.update(None), None); // released (bounce?)
        assert_eq!(d.update(None), None); // released for sure
        assert_eq!(d.update(Some('5')), None);
        assert_eq!(d.update(Some('5')), Some('5')); // a second press
    }

    #[test]
    fn contact_bounce_is_ignored() {
        let mut d = Debouncer::default();
        // On, off, on, off: never the same twice, so nothing yet.
        for raw in [Some('7'), None, Some('7'), None] {
            assert_eq!(d.update(raw), None);
        }
        assert_eq!(d.update(Some('7')), None);
        assert_eq!(d.update(Some('7')), Some('7'));
    }
}
