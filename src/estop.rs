//! The e-stop sense line: lets the program see the red mushroom button.
//!
//! The e-stop's main contact cuts the pumps' supply (VMS) in hardware, so
//! the pumps stop whatever the software does. A second contact on the same
//! button goes from GPIO22 to GND, so the program knows too. When it
//! opens, the program:
//!   - switches every real output off at once (the control thread checks
//!     `EStop::is_stopped` on every step, 20 times a second),
//!   - switches the controller to the simulation, so nothing real moves
//!     again until someone picks the real rig by hand,
//!   - covers the screen with the hazard warning until the button is
//!     released and the warning is dismissed (src/bin/ui/estop.slint).
//!
//! The contact should be normally closed (NC), the usual e-stop contact:
//!   released: closed, GPIO22 joined to GND, reads low
//!   pressed:  open, the pull-up takes GPIO22 high
//! A broken wire then also reads as pressed, which fails safe.
//!
//! A line that has never read low cannot be told apart from a line that
//! is not wired yet. So the sense is armed only once it has read
//! "released": a rig without the second contact never shows a false
//! alarm, and the Sensors page says "not wired". If the button is pressed
//! while the program starts, it arms on release; the pumps have no power
//! meanwhile anyway.
//!
//! On a computer there is no GPIO: F12 stands in for the button.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// The GPIO of the sense contact (pin 15).
pub const LINE: &str = "GPIO22";

/// The contact on the sense line. Use `NormallyOpen` only if the button
/// has no spare NC contact; a broken wire then goes unnoticed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Contact {
    NormallyClosed,
    NormallyOpen,
}

pub const CONTACT: Contact = Contact::NormallyClosed;

/// Time between reads.
const POLL_PERIOD: Duration = Duration::from_millis(10);
/// Reads in a row before "pressed" counts: 20 ms. Short, because this
/// one must be quick.
const PRESS_READS: u32 = 2;
/// Reads in a row before "released" counts: 300 ms, so a button that is
/// still being twisted out does not flicker between the two.
const RELEASE_READS: u32 = 30;

/// What the Sensors page shows about the e-stop.
#[derive(Clone, Debug, Default)]
pub struct EStopStatus {
    /// `None` while reading works; otherwise why it does not.
    pub error: Option<String>,
    /// True once the line has read "released" (see the top of this file).
    pub armed: bool,
    /// When it was last pressed, for testing the wiring.
    pub last_press: Option<Instant>,
}

/// Shared between the sense thread, the control thread and the screen.
#[derive(Default)]
pub struct EStopState {
    /// The real button is pressed (debounced).
    pressed: AtomicBool,
    /// The F12 stand-in on a computer.
    test: AtomicBool,
    pub status: Mutex<EStopStatus>,
}

pub type EStop = Arc<EStopState>;

impl EStopState {
    /// True while the button (or F12) holds the rig stopped.
    pub fn is_stopped(&self) -> bool {
        self.pressed.load(Ordering::Relaxed) || self.test.load(Ordering::Relaxed)
    }

    /// F12 on a computer: press or release the stand-in button.
    pub fn toggle_test(&self) {
        self.test.fetch_xor(true, Ordering::Relaxed);
    }
}

pub fn new_state() -> EStop {
    Arc::new(EStopState::default())
}

/// Debouncing with different times for press and release.
#[derive(Default)]
pub struct Debouncer {
    pressed: bool,
    count: u32,
}

impl Debouncer {
    /// Feed one read; returns the accepted state.
    pub fn update(&mut self, pressed_now: bool) -> bool {
        if pressed_now == self.pressed {
            self.count = 0;
            return self.pressed;
        }
        self.count += 1;
        let needed = if pressed_now {
            PRESS_READS
        } else {
            RELEASE_READS
        };
        if self.count >= needed {
            self.pressed = pressed_now;
            self.count = 0;
        }
        self.pressed
    }
}

/// Whether a raw level (true = high) means "pressed" for `contact`.
pub fn level_means_pressed(high: bool, contact: Contact) -> bool {
    match contact {
        Contact::NormallyClosed => high,
        Contact::NormallyOpen => !high,
    }
}

/// Start the sense thread. On a computer (or if the line is busy) it
/// records the error for the Sensors page and tries again every 5 s.
pub fn start(state: &EStop) {
    let state = Arc::clone(state);
    std::thread::Builder::new()
        .name("estop".into())
        .spawn(move || run(state))
        .expect("could not start e-stop thread");
}

fn run(state: EStop) {
    loop {
        let line = match SenseLine::open() {
            Ok(line) => line,
            Err(error) => {
                state.status.lock().unwrap().error = Some(error);
                std::thread::sleep(Duration::from_secs(5));
                continue;
            }
        };
        state.status.lock().unwrap().error = None;
        let mut debouncer = Debouncer::default();
        loop {
            let high = match line.read_high() {
                Ok(high) => high,
                Err(error) => {
                    // Lost the line: count it as pressed until it is back,
                    // if it was armed (it was wired and now cannot be read).
                    let mut status = state.status.lock().unwrap();
                    if status.armed {
                        state.pressed.store(true, Ordering::Relaxed);
                    }
                    status.error = Some(error);
                    break;
                }
            };
            let pressed = debouncer.update(level_means_pressed(high, CONTACT));
            let mut status = state.status.lock().unwrap();
            if !pressed {
                status.armed = true;
            }
            let stopped = pressed && status.armed;
            if stopped && !state.pressed.load(Ordering::Relaxed) {
                status.last_press = Some(Instant::now());
            }
            state.pressed.store(stopped, Ordering::Relaxed);
            drop(status);
            std::thread::sleep(POLL_PERIOD);
        }
        std::thread::sleep(Duration::from_secs(5));
    }
}

#[cfg(target_os = "linux")]
struct SenseLine {
    request: gpiocdev::Request,
    offset: gpiocdev::line::Offset,
}

#[cfg(target_os = "linux")]
impl SenseLine {
    fn open() -> Result<Self, String> {
        use gpiocdev::line::Bias;
        let line = gpiocdev::find_named_line(LINE).ok_or(format!("{LINE} not found"))?;
        let request = gpiocdev::Request::builder()
            .on_chip(line.chip)
            .with_consumer("pid-ui e-stop")
            .with_line(line.info.offset)
            .as_input()
            .with_bias(Bias::PullUp)
            .request()
            .map_err(|e| format!("cannot use the e-stop pin: {e}"))?;
        std::thread::sleep(Duration::from_millis(5));
        Ok(SenseLine {
            request,
            offset: line.info.offset,
        })
    }

    fn read_high(&self) -> Result<bool, String> {
        use gpiocdev::line::Value;
        Ok(self.request.value(self.offset).map_err(|e| e.to_string())? == Value::Active)
    }
}

#[cfg(not(target_os = "linux"))]
struct SenseLine;

#[cfg(not(target_os = "linux"))]
impl SenseLine {
    fn open() -> Result<Self, String> {
        Err("GPIO is only available on the Raspberry Pi".to_string())
    }

    fn read_high(&self) -> Result<bool, String> {
        Err("GPIO is only available on the Raspberry Pi".to_string())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn press_is_quick_and_release_is_slow() {
        let mut d = Debouncer::default();
        assert!(!d.update(true));
        assert!(d.update(true), "two reads (20 ms) are a press");
        for _ in 0..RELEASE_READS - 1 {
            assert!(d.update(false), "still pressed while it settles");
        }
        assert!(!d.update(false), "released after 300 ms");
    }

    #[test]
    fn a_bounce_during_release_restarts_the_wait() {
        let mut d = Debouncer::default();
        d.update(true);
        d.update(true);
        for _ in 0..10 {
            d.update(false);
        }
        assert!(d.update(true));
        for _ in 0..RELEASE_READS - 1 {
            assert!(d.update(false));
        }
        assert!(!d.update(false));
    }

    #[test]
    fn normally_closed_opens_high() {
        assert!(level_means_pressed(true, Contact::NormallyClosed));
        assert!(!level_means_pressed(false, Contact::NormallyClosed));
        assert!(level_means_pressed(false, Contact::NormallyOpen));
    }

    #[test]
    fn f12_stands_in_for_the_button() {
        let state = new_state();
        assert!(!state.is_stopped());
        state.toggle_test();
        assert!(state.is_stopped());
        state.toggle_test();
        assert!(!state.is_stopped());
    }
}
