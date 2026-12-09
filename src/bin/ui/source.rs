//! The "where does the measurement come from?" badge on the Control page,
//! and the blinking activity dot of the real flow sensor.
//!
//! The simulated tank and a real sensor can show the same numbers, so the
//! screen must make it obvious which one is driving the controller:
//!
//!   SIMULATED   grey outline      the model tank in plant.rs, no hardware
//!   LIVE        green, filled     a real sensor with a fresh reading
//!   NO SIGNAL   red, filled       a real sensor selected but not answering
//!
//! For the flow sensor, the dot in the badge (and on its Sensors card)
//! flashes every time new turbine pulses arrive. Only real water through
//! a real sensor can make it blink; the simulator never does.

use pid_rust_demo::sensors::{Health, Input, SensorBoard, SensorId, SENSORS};
use std::time::{Duration, Instant};

/// Index of "Pulses" in the flow sensor's signals (see sensors/mod.rs).
const FLOW_PULSES: usize = 2;

/// How long the dot stays lit after new pulses. The flow sensor is read
/// every 500 ms, so while water flows the dot blinks twice a second.
const FLASH: Duration = Duration::from_millis(180);

/// What the badge shows. `kind` picks the colours in window.slint.
pub struct Badge {
    /// 0 simulated, 1 live, 2 no signal.
    pub kind: i32,
    pub text: String,
}

/// Remembers the last pulse count, to notice when it goes up.
///
/// It lives in the screen timer's closure and is only used there, so it
/// needs no lock.
#[derive(Default)]
pub struct FlowActivity {
    last_count: Option<f64>,
    lit_until: Option<Instant>,
}

impl FlowActivity {
    /// Look at the board's newest pulse count; true while the dot is lit.
    pub fn update(&mut self, board: &SensorBoard) -> bool {
        let info = &SENSORS[SensorId::Flow as usize];
        let status = board.lock().unwrap()[SensorId::Flow as usize].clone();
        let now = Instant::now();

        match status.fresh_value(FLOW_PULSES, info.stale_after) {
            Some(count) => {
                // Any increase means the turbine turned since last time.
                if self.last_count.is_some_and(|last| count > last) {
                    self.lit_until = Some(now + FLASH);
                }
                self.last_count = Some(count);
            }
            // Not connected or switched off: forget the count, so the
            // first reading after reconnecting does not count as a blink.
            None => self.last_count = None,
        }
        self.lit_until.is_some_and(|until| now < until)
    }
}

/// Build the badge for the selected controller input.
pub fn badge(input: Input, board: &SensorBoard) -> Badge {
    match input {
        Input::SimulatedTank => Badge {
            kind: 0,
            text: "SIMULATED · no hardware".to_string(),
        },
        Input::Cascade { simulated: true } => Badge {
            kind: 0,
            text: "SIMULATED · cascade".to_string(),
        },
        // Live only when both sensors are; otherwise the first one that
        // is not explains why.
        Input::Cascade { simulated: false } => {
            for sensor in [SensorId::Ultrasonic, SensorId::Flow] {
                let one = badge(Input::Sensor { sensor, signal: 0 }, board);
                if one.kind != 1 {
                    return one;
                }
            }
            Badge {
                kind: 1,
                text: "LIVE · cascade: level + flow".to_string(),
            }
        }
        Input::Sensor { sensor, .. } => {
            let info = &SENSORS[sensor as usize];
            let status = board.lock().unwrap()[sensor as usize].clone();
            match status.health(info.stale_after) {
                Health::Ok => Badge {
                    kind: 1,
                    text: format!("LIVE · {}", info.name),
                },
                Health::Failing(why) => Badge {
                    kind: 2,
                    text: format!("NO SIGNAL · {why}"),
                },
                Health::Starting => Badge {
                    kind: 2,
                    text: format!("NO SIGNAL · {} starting", info.name),
                },
                Health::Off => Badge {
                    kind: 2,
                    text: format!("NO SIGNAL · {} is switched off", info.name),
                },
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pid_rust_demo::sensors::new_board;

    #[test]
    fn simulator_is_labelled_simulated() {
        let board = new_board();
        assert_eq!(badge(Input::SimulatedTank, &board).kind, 0);
    }

    #[test]
    fn sensor_without_readings_has_no_signal() {
        let board = new_board();
        let input = Input::Sensor {
            sensor: SensorId::Flow,
            signal: 0,
        };
        assert_eq!(badge(input, &board).kind, 2);
    }

    #[test]
    fn real_cascade_needs_both_sensors() {
        let board = new_board();
        let real = Input::Cascade { simulated: false };
        assert_eq!(badge(real, &board).kind, 2);
        assert_eq!(badge(Input::Cascade { simulated: true }, &board).kind, 0);
    }

    #[test]
    fn dot_blinks_only_when_the_count_rises() {
        let board = new_board();
        let mut activity = FlowActivity::default();
        let set_count = |count: f64| {
            let mut guard = board.lock().unwrap();
            let status = &mut guard[SensorId::Flow as usize];
            status.values = vec![0.0, 0.0, count, 0.0, 0.0];
            status.last_ok = Some(Instant::now());
        };

        set_count(10.0);
        assert!(!activity.update(&board), "first reading is not a blink");
        set_count(10.0);
        assert!(!activity.update(&board), "same count: turbine still");
        set_count(14.0);
        assert!(activity.update(&board), "count went up: blink");
    }
}
