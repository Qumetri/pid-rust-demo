//! The five push buttons under the screen: Reset, Settings, Kp, Ki, Kd.
//!
//! Each button joins one GPIO to GND. The Pi's internal pull-up holds the
//! GPIO high while the contact is open. What a press looks like depends on
//! the contact used:
//!   normally open (NO):   idle high, pressed low
//!   normally closed (NC): idle low,  pressed high
//! The driver learns each button's idle level when it opens the lines, so
//! either contact works without a code change. (Do not hold a button while
//! the program starts, or that button is learnt the wrong way round.)
//!
//! A button that is not wired reads high, like an idle NO button, so it is
//! listed on the Sensors page as "open at rest" to help find loose wires.
//!
//! The lines are read every 10 ms; a change counts after three equal reads
//! (20–30 ms), which hides contact bounce. Each press is reported once, when
//! it goes down. What each button does on the screen is in
//! src/bin/ui/panel.rs.

use std::collections::VecDeque;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// The buttons, left to right on the front panel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Button {
    Reset,
    Settings,
    Kp,
    Ki,
    Kd,
}

impl Button {
    /// Every button, in panel order (also the order of `LINES`).
    pub const ALL: [Button; 5] = [
        Button::Reset,
        Button::Settings,
        Button::Kp,
        Button::Ki,
        Button::Kd,
    ];

    /// The label printed on the panel.
    pub fn name(self) -> &'static str {
        match self {
            Button::Reset => "Reset",
            Button::Settings => "Settings",
            Button::Kp => "Kp",
            Button::Ki => "Ki",
            Button::Kd => "Kd",
        }
    }

    /// The button's number in `ALL`, for the desktop keys F1–F5.
    pub fn from_index(index: usize) -> Option<Button> {
        Button::ALL.get(index).copied()
    }
}

/// The GPIO of each button, in the order of `Button::ALL`.
pub const LINES: [&str; 5] = ["GPIO5", "GPIO6", "GPIO16", "GPIO26", "GPIO25"];

/// Time between reads.
pub const POLL_PERIOD: Duration = Duration::from_millis(10);
/// Equal reads in a row before a change counts.
const STABLE_READS: u8 = 3;

/// Presses waiting for the screen, oldest first.
pub type ButtonQueue = Arc<Mutex<VecDeque<Button>>>;

/// What the Sensors page shows about the buttons.
#[derive(Clone, Debug, Default)]
pub struct ButtonState {
    /// `None` while reading works; otherwise why it does not.
    pub error: Option<String>,
    /// The last button pressed and when, for testing the wiring.
    pub last: Option<(Button, Instant)>,
    /// Buttons that read high at start: NO contacts, or not wired.
    pub open_at_rest: Vec<Button>,
    /// True once the GPIO lines were opened.
    pub running: bool,
}

pub type ButtonStatus = Arc<Mutex<ButtonState>>;

pub fn new_queue() -> ButtonQueue {
    Arc::new(Mutex::new(VecDeque::new()))
}

pub fn new_status() -> ButtonStatus {
    Arc::new(Mutex::new(ButtonState::default()))
}

/// Debouncing for one button. Feed it "pressed or not" from each read;
/// it returns true once per press.
#[derive(Default)]
pub struct Debouncer {
    /// The accepted state.
    stable: bool,
    /// Reads in a row that differ from `stable`.
    count: u8,
}

impl Debouncer {
    pub fn update(&mut self, pressed: bool) -> bool {
        if pressed == self.stable {
            self.count = 0;
            return false;
        }
        self.count += 1;
        if self.count < STABLE_READS {
            return false;
        }
        self.stable = pressed;
        self.count = 0;
        pressed
    }
}

/// Start the reading thread. On a Mac or PC (or if the lines are busy) it
/// records the error for the Sensors page and tries again every 5 s.
pub fn start(queue: &ButtonQueue, status: &ButtonStatus) {
    let queue = Arc::clone(queue);
    let status = Arc::clone(status);
    std::thread::Builder::new()
        .name("buttons".into())
        .spawn(move || run(queue, status))
        .expect("could not start buttons thread");
}

fn run(queue: ButtonQueue, status: ButtonStatus) {
    loop {
        let mut panel = match Panel::open() {
            Ok(panel) => panel,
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
            state.open_at_rest = panel.open_at_rest();
        }
        let mut debouncers: [Debouncer; 5] = Default::default();
        loop {
            match panel.read() {
                Ok(pressed) => {
                    for (i, debouncer) in debouncers.iter_mut().enumerate() {
                        if debouncer.update(pressed[i]) {
                            let button = Button::ALL[i];
                            queue.lock().unwrap().push_back(button);
                            status.lock().unwrap().last = Some((button, Instant::now()));
                        }
                    }
                }
                Err(error) => {
                    let mut state = status.lock().unwrap();
                    state.error = Some(error);
                    state.running = false;
                    break;
                }
            }
            std::thread::sleep(POLL_PERIOD);
        }
        drop(panel);
        std::thread::sleep(Duration::from_secs(5));
    }
}

#[cfg(target_os = "linux")]
pub struct Panel {
    request: gpiocdev::Request,
    offsets: [gpiocdev::line::Offset; 5],
    /// Each line's level at start (true = high): the idle level.
    idle_high: [bool; 5],
}

#[cfg(target_os = "linux")]
impl Panel {
    pub fn open() -> Result<Self, String> {
        use gpiocdev::line::Bias;

        let mut offsets = [0; 5];
        let mut chip = None;
        for (slot, name) in offsets.iter_mut().zip(LINES) {
            let line = gpiocdev::find_named_line(name).ok_or(format!("{name} not found"))?;
            *slot = line.info.offset;
            chip.get_or_insert(line.chip);
        }
        let chip = chip.expect("five lines");
        let request = gpiocdev::Request::builder()
            .on_chip(chip)
            .with_consumer("pid-ui buttons")
            .with_lines(&offsets)
            .as_input()
            .with_bias(Bias::PullUp)
            .request()
            .map_err(|e| format!("cannot use the button pins: {e}"))?;
        // Give the pull-ups a moment before learning the idle levels.
        std::thread::sleep(Duration::from_millis(5));
        let mut panel = Panel {
            request,
            offsets,
            idle_high: [false; 5],
        };
        panel.idle_high = panel.levels()?;
        Ok(panel)
    }

    /// The raw level of each line, true = high.
    fn levels(&self) -> Result<[bool; 5], String> {
        use gpiocdev::line::Value;
        let mut levels = [false; 5];
        for (level, &offset) in levels.iter_mut().zip(&self.offsets) {
            *level = self.request.value(offset).map_err(|e| e.to_string())? == Value::Active;
        }
        Ok(levels)
    }

    /// Which buttons are held now: those whose level differs from idle.
    pub fn read(&mut self) -> Result<[bool; 5], String> {
        let levels = self.levels()?;
        Ok(std::array::from_fn(|i| levels[i] != self.idle_high[i]))
    }

    pub fn open_at_rest(&self) -> Vec<Button> {
        Button::ALL
            .iter()
            .zip(self.idle_high)
            .filter(|(_, high)| *high)
            .map(|(button, _)| *button)
            .collect()
    }
}

#[cfg(not(target_os = "linux"))]
pub struct Panel;

#[cfg(not(target_os = "linux"))]
impl Panel {
    pub fn open() -> Result<Self, String> {
        Err("GPIO is only available on the Raspberry Pi".to_string())
    }

    pub fn read(&mut self) -> Result<[bool; 5], String> {
        Err("GPIO is only available on the Raspberry Pi".to_string())
    }

    pub fn open_at_rest(&self) -> Vec<Button> {
        Vec::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_press_counts_once_after_three_equal_reads() {
        let mut d = Debouncer::default();
        assert!(!d.update(true));
        assert!(!d.update(true));
        assert!(d.update(true)); // third read: pressed
        assert!(!d.update(true)); // still held
        for _ in 0..3 {
            assert!(!d.update(false)); // release is not a press
        }
        assert!(!d.update(true));
        assert!(!d.update(true));
        assert!(d.update(true)); // second press
    }

    #[test]
    fn contact_bounce_is_ignored() {
        let mut d = Debouncer::default();
        for pressed in [true, false, true, true, false, true] {
            assert!(!d.update(pressed));
        }
    }

    #[test]
    fn every_button_has_a_line() {
        assert_eq!(Button::ALL.len(), LINES.len());
        assert_eq!(Button::from_index(2), Some(Button::Kp));
        assert_eq!(Button::from_index(5), None);
    }
}
