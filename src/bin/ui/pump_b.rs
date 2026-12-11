//! Pump B's randomizer: the Random button next to the Pump B slider on the
//! Control page. While it is on, pump B gets a new random setting every
//! 10 seconds, so the controller keeps meeting fresh disturbances without
//! anyone touching the screen.

use crate::control::PUMP_B_MIN;
use crate::MainWindow;
use slint::ComponentHandle;
use std::cell::Cell;
use std::rc::Rc;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

/// How often the randomizer picks a new value.
pub const PERIOD: Duration = Duration::from_secs(10);
/// A new value differs from the last one by at least this much (10
/// percentage points), so every change is a disturbance you can see.
const MIN_STEP: f64 = 0.1;

/// A tiny pseudo-random generator (xorshift64). Good enough for picking
/// pump settings, and it saves a dependency.
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        // xorshift must never hold 0, or it returns 0 forever.
        Rng(seed | 1)
    }

    fn from_clock() -> Self {
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos() as u64)
            .unwrap_or(0x9e37_79b9_7f4a_7c15);
        Rng::new(nanos)
    }

    /// A number in 0..1.
    fn next_fraction(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }

    /// A whole-percent pump setting in `PUMP_B_MIN..=1.0` that is at least
    /// `MIN_STEP` away from `previous`.
    pub fn pump_setting(&mut self, previous: f64) -> f64 {
        loop {
            let percent = (PUMP_B_MIN * 100.0
                + self.next_fraction() * (100.0 - PUMP_B_MIN * 100.0 + 1.0))
                .floor()
                .min(100.0);
            let value = percent / 100.0;
            if (value - previous).abs() >= MIN_STEP {
                return value;
            }
        }
    }
}

/// Wire the Random button. Turning it on changes pump B at once and then
/// every `PERIOD`; turning it off leaves pump B where it is, back under the
/// slider's control. The returned timer must be kept alive by the caller.
pub fn connect(window: &MainWindow) -> Rc<slint::Timer> {
    let timer = Rc::new(slint::Timer::default());
    let rng = Rc::new(Cell::new(Rng::from_clock().0));

    let window_weak = window.as_weak();
    let callback_timer = Rc::clone(&timer);
    window.on_pump_b_random_changed(move || {
        let window = window_weak.unwrap();
        if !window.get_pump_b_random() {
            callback_timer.stop();
            return;
        }
        let pick = {
            let window_weak = window.as_weak();
            let rng = Rc::clone(&rng);
            move || {
                let Some(window) = window_weak.upgrade() else {
                    return;
                };
                let mut generator = Rng::new(rng.get());
                let value = generator.pump_setting(window.get_pump_b() as f64);
                rng.set(generator.0);
                window.set_pump_b(value as f32);
                // The same path as moving the slider.
                window.invoke_settings_changed();
            }
        };
        pick();
        callback_timer.start(slint::TimerMode::Repeated, PERIOD, pick);
    });
    timer
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn settings_stay_in_range_and_always_move() {
        let mut rng = Rng::new(12345);
        let mut previous = PUMP_B_MIN;
        let (mut lowest, mut highest) = (1.0_f64, 0.0_f64);
        for _ in 0..2000 {
            let value = rng.pump_setting(previous);
            assert!((PUMP_B_MIN..=1.0).contains(&value), "{value}");
            assert!((value - previous).abs() >= MIN_STEP - 1e-9);
            // Whole percents, like the slider shows.
            assert!((value * 100.0 - (value * 100.0).round()).abs() < 1e-9);
            lowest = lowest.min(value);
            highest = highest.max(value);
            previous = value;
        }
        // Both ends of the range come up.
        assert!(
            lowest <= PUMP_B_MIN + 0.01 && highest >= 0.99,
            "{lowest}..{highest}"
        );
    }
}
