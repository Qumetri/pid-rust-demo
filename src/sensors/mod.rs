//! Real sensors: the list of supported drivers and the threads that read them.
//!
//! Design (from docs/PROJECT-NOTES.md, "Sensors as interchangeable signals"):
//!
//! - Every sensor runs in its own thread, at its own rate. A slow sensor
//!   (the DHT-22 needs 2 s between readings) never delays a fast one.
//! - Each thread publishes its latest values into one shared `SensorBoard`.
//!   The control loop and the screen only ever read from the board; they
//!   never talk to hardware themselves.
//! - A value is only trusted while it is fresh. If a sensor stops answering,
//!   its values go stale and the control loop falls back to a safe output.
//!
//! Adding a new sensor type (for example the MPU6050 gyroscope or a light
//! sensor later) means three steps:
//!   1. write a driver file next to this one that implements `Driver`;
//!   2. add a variant to `SensorId` and an entry to `SENSORS`;
//!   3. add one arm to `open_driver`.
//!
//! The screen and the control loop pick the new sensor up from the list.

pub mod dht22;
pub mod flow;
pub mod mpu6050;
pub mod ultrasonic;

use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

/// Every supported sensor type.
///
/// The explicit numbers (`= 0`, `= 1`) let us use an id as an index into
/// `SENSORS` and into the board with `id as usize`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SensorId {
    Ultrasonic = 0,
    Flow = 1,
    Dht22 = 2,
    Mpu6050 = 3,
}

/// One quantity a sensor reports, such as "Temperature in °C".
pub struct Signal {
    pub name: &'static str,
    /// Name on its own, for the input choice: "Ultrasonic level".
    pub label: &'static str,
    pub unit: &'static str,
    /// Digits after the decimal point on the sensor card: 0 for counts.
    pub decimals: usize,
    /// Top of the plot and of the setpoint slider when this signal is the
    /// controller input.
    pub max: f64,
    /// May this signal be the controller's input (process variable)?
    pub controllable: bool,
}

/// Fixed facts about a sensor type: what it is, how it is wired, how
/// often it is read.
///
/// `&'static str` is a string literal baked into the program, like a
/// `const char*` to a literal in C++. `'static` means it lives forever,
/// so the struct can hold it without owning a copy.
pub struct SensorInfo {
    pub id: SensorId,
    pub name: &'static str,
    /// Shown on the sensor screen, so the wiring is never a guess.
    pub wiring: &'static str,
    pub signals: &'static [Signal],
    /// Time between readings.
    pub period: Duration,
    /// After this long without a good reading the values are not trusted.
    pub stale_after: Duration,
}

/// The supported sensors. Order must match the `SensorId` numbers.
///
/// Pins are chosen to leave I2C (GPIO2/3), the hardware PWM pins
/// (GPIO12/13) and the serial console (GPIO14/15) free. The full pin plan
/// is in docs/IO-MAP.md.
pub const SENSORS: [SensorInfo; 4] = [
    SensorInfo {
        id: SensorId::Ultrasonic,
        name: "Ultrasonic RCWL-1601",
        wiring: "Trig GPIO23 (pin 16), Echo GPIO24 (pin 18), VCC 3.3 V",
        signals: &[
            Signal {
                name: "Distance",
                label: "Ultrasonic distance",
                unit: "cm",
                decimals: 1,
                max: 100.0,
                controllable: false,
            },
            // Level = mounting height minus distance: the sensor looks
            // down at the water, so the closer the surface, the fuller the
            // tank. See ultrasonic::MOUNT_HEIGHT_CM.
            Signal {
                name: "Level",
                label: "Ultrasonic level",
                unit: "cm",
                decimals: 1,
                max: 40.0,
                controllable: true,
            },
        ],
        period: Duration::from_millis(50), // 20 Hz
        stale_after: Duration::from_millis(500),
    },
    SensorInfo {
        id: SensorId::Flow,
        name: "Flow sensor WPSE470",
        wiring: "Signal GPIO17 (pin 11) via divider, VCC 5 V",
        signals: &[
            // The inner loop of the cascade (which converts it back to
            // l/min), or a loop of its own: hold a flow rate with the pump.
            // In ml/min, so the setpoint reads in whole millilitres. Top
            // 500 ml/min (the plot and the setpoint slider): measured on
            // 11 December 2026, pump A gives about 150 ml/min at 50 % and
            // 350 ml/min at 100 %.
            Signal {
                name: "Flow",
                label: "Flow rate",
                unit: "ml/min",
                decimals: 0,
                max: 500.0,
                controllable: true,
            },
            // For calibration: let 1 litre through and compare.
            Signal {
                name: "Total",
                label: "Total flow",
                unit: "l",
                decimals: 2,
                max: 100.0,
                controllable: false,
            },
            // The next three are for checking the wiring: every turn of
            // the turbine adds one pulse, so you can watch it count.
            Signal {
                name: "Pulses",
                label: "Flow pulses",
                unit: "",
                decimals: 0,
                max: 1e9,
                controllable: false,
            },
            Signal {
                name: "Pulse rate",
                label: "Flow pulse rate",
                unit: "Hz",
                decimals: 1,
                max: 250.0,
                controllable: false,
            },
            Signal {
                name: "Last pulse",
                label: "Time since last flow pulse",
                unit: "s ago",
                decimals: 1,
                max: 1e6,
                controllable: false,
            },
        ],
        // Ten times a second. The driver times the pulses of the last
        // 0.3 s (flow.rs), so the reading is already smooth and each read
        // is fresh. (From 11 December it was once a second, to calm a
        // reading that counted whole pulses; timing made that unneeded.)
        period: Duration::from_millis(100),
        stale_after: Duration::from_secs(1),
    },
    SensorInfo {
        id: SensorId::Dht22,
        name: "DHT-22 temperature / humidity",
        wiring: "Data GPIO4 (pin 7), VCC 3.3 V, 10 kΩ pull-up",
        // Monitoring only: the DHT-22 is slow and some reads fail, so it
        // must not be a control loop input (see PROJECT-NOTES.md §6).
        signals: &[
            Signal {
                name: "Temperature",
                label: "Temperature",
                unit: "°C",
                decimals: 1,
                max: 50.0,
                controllable: false,
            },
            Signal {
                name: "Humidity",
                label: "Humidity",
                unit: "%",
                decimals: 1,
                max: 100.0,
                controllable: false,
            },
        ],
        period: Duration::from_secs(2),
        stale_after: Duration::from_secs(10),
    },
    SensorInfo {
        id: SensorId::Mpu6050,
        name: "GY-521 gyroscope (MPU6050)",
        wiring: "I2C 0x68: SDA GPIO2 (pin 3), SCL GPIO3 (pin 5)",
        // Monitoring only until its role in the rig is decided.
        signals: &[
            Signal {
                name: "Tilt",
                label: "Tilt",
                unit: "°",
                decimals: 1,
                max: 90.0,
                controllable: false,
            },
            Signal {
                name: "Rotation",
                label: "Rotation",
                unit: "°/s",
                decimals: 1,
                max: 250.0,
                controllable: false,
            },
            Signal {
                name: "Vibration",
                label: "Vibration",
                unit: "g",
                decimals: 1,
                max: 2.0,
                controllable: false,
            },
        ],
        period: Duration::from_millis(100),
        stale_after: Duration::from_millis(500),
    },
];

/// The interface every sensor driver implements.
///
/// `read` returns one value per entry in the sensor's `signals`, in the
/// same order, or an error message for the screen.
pub trait Driver: Send {
    fn read(&mut self) -> Result<Vec<f64>, String>;
}

/// Create the driver for a sensor. Opening can fail (pin in use, kernel
/// driver not loaded), so this returns a `Result` too.
///
/// `Box<dyn Driver>` lets each arm return a different concrete type.
fn open_driver(id: SensorId) -> Result<Box<dyn Driver>, String> {
    match id {
        SensorId::Ultrasonic => Ok(Box::new(ultrasonic::Ultrasonic::open()?)),
        SensorId::Flow => Ok(Box::new(flow::Flow::open()?)),
        SensorId::Dht22 => Ok(Box::new(dht22::Dht22::open()?)),
        SensorId::Mpu6050 => Ok(Box::new(mpu6050::Mpu6050::open()?)),
    }
}

// ---------------------------------------------------------------------------
// The shared board
// ---------------------------------------------------------------------------

/// The live state of one sensor, as seen by the screen and the control loop.
#[derive(Clone, Debug, Default)]
pub struct SensorStatus {
    /// Switched on the sensor screen. A disabled sensor's thread releases
    /// its pins and does nothing.
    pub enabled: bool,
    /// Latest good values, one per signal. Empty until the first reading.
    pub values: Vec<f64>,
    /// When `values` was last updated.
    pub last_ok: Option<Instant>,
    /// The most recent error, cleared by the next good reading.
    pub error: Option<String>,
}

/// What the screen shows as the sensor's state.
#[derive(Clone, Debug, PartialEq)]
pub enum Health {
    Off,
    Starting,
    Ok,
    /// No fresh reading; the text says why.
    Failing(String),
}

impl SensorStatus {
    /// The value of signal number `signal`, if it is fresh enough to use.
    pub fn fresh_value(&self, signal: usize, stale_after: Duration) -> Option<f64> {
        // `?` on an Option returns None early, like `?` on a Result.
        let last_ok = self.last_ok?;
        if !self.enabled || last_ok.elapsed() > stale_after {
            return None;
        }
        self.values.get(signal).copied()
    }

    pub fn health(&self, stale_after: Duration) -> Health {
        let fresh = self.last_ok.is_some_and(|t| t.elapsed() <= stale_after);
        // Matching on a tuple checks several values at once. The arms are
        // tried from top to bottom, `_` matches anything, and `if ...`
        // after a pattern adds an extra condition (a "match guard").
        match (self.enabled, fresh, &self.error) {
            (false, _, _) => Health::Off,
            (true, true, _) => Health::Ok,
            (true, false, Some(error)) => Health::Failing(error.clone()),
            (true, false, None) if self.last_ok.is_some() => {
                Health::Failing("no recent reading".to_string())
            }
            (true, false, None) => Health::Starting,
        }
    }
}

/// One `SensorStatus` per entry in `SENSORS`, behind one lock.
pub type SensorBoard = Arc<Mutex<Vec<SensorStatus>>>;

/// Create the board with every sensor enabled.
pub fn new_board() -> SensorBoard {
    let statuses = SENSORS
        .iter()
        .map(|_| SensorStatus {
            enabled: true,
            ..Default::default() // remaining fields take their default
        })
        .collect();
    Arc::new(Mutex::new(statuses))
}

/// Start one reading thread per supported sensor.
pub fn start(board: &SensorBoard) {
    for info in &SENSORS {
        let board = Arc::clone(board);
        // `thread::Builder` lets us name the thread; the name shows up in
        // `top -H` and in panic messages.
        thread::Builder::new()
            .name(format!("sensor {:?}", info.id))
            .spawn(move || run_sensor(info, board))
            .expect("could not start sensor thread");
    }
}

/// The body of a sensor thread: open the driver, then read it on a fixed
/// schedule for as long as the sensor is enabled.
fn run_sensor(info: &'static SensorInfo, board: SensorBoard) {
    let index = info.id as usize;
    // No driver until the sensor is enabled and opened successfully.
    let mut driver: Option<Box<dyn Driver>> = None;
    let mut next = Instant::now();
    // Failed reads in a row. After `REOPEN_AFTER` of them we close and
    // reopen the driver, so a sensor that was unplugged and plugged back
    // in (an I2C chip wakes up reset, for example) starts working again
    // without restarting the program.
    let mut failures = 0;
    const REOPEN_AFTER: u32 = 5;

    loop {
        let enabled = board.lock().unwrap()[index].enabled;

        if !enabled {
            // Dropping the driver releases its GPIO lines, so another
            // program (or another driver) may use the pins.
            driver = None;
            thread::sleep(Duration::from_millis(200));
            next = Instant::now();
            continue;
        }

        // The port detector has borrowed the ultrasonic's lines (EXT3/EXT4
        // as an I²C bus, or a quick look for one): let go of them.
        if info.id == SensorId::Ultrasonic && ultrasonic::lines_lent() {
            driver = None;
            board.lock().unwrap()[index].error =
                Some("EXT3/EXT4 in use as I²C bus".to_string());
            thread::sleep(Duration::from_millis(100));
            next = Instant::now();
            continue;
        }

        // Open lazily, and retry once a second if it fails: the user may
        // still be wiring the sensor or loading its kernel driver.
        if driver.is_none() {
            match open_driver(info.id) {
                Ok(opened) => driver = Some(opened),
                Err(error) => {
                    board.lock().unwrap()[index].error = Some(error);
                    thread::sleep(Duration::from_secs(1));
                    continue;
                }
            }
        }

        // `as_mut()` turns `&mut Option<Box<..>>` into `Option<&mut Box<..>>`
        // so we can call the driver without taking it out of the Option.
        if let Some(active) = driver.as_mut() {
            let result = active.read();
            let mut guard = board.lock().unwrap();
            let status = &mut guard[index];
            match result {
                Ok(values) => {
                    status.values = values;
                    status.last_ok = Some(Instant::now());
                    status.error = None;
                    failures = 0;
                }
                Err(error) => {
                    status.error = Some(error);
                    failures += 1;
                }
            }
        }
        if failures >= REOPEN_AFTER {
            driver = None; // reopened at the top of the next pass
            failures = 0;
        }

        // Sleep until an absolute deadline, so the rate does not drift by
        // however long the reading took. If we fell behind (a slow read),
        // start counting again from now instead of rushing to catch up.
        next += info.period;
        let now = Instant::now();
        if next > now {
            thread::sleep(next - now);
        } else {
            next = now;
        }
    }
}

// ---------------------------------------------------------------------------
// Controller inputs
// ---------------------------------------------------------------------------

/// Where the control loop takes its measurement from.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Input {
    /// The simulated water tank in plant.rs.
    SimulatedTank,
    /// Signal number `signal` of a real sensor.
    Sensor { sensor: SensorId, signal: usize },
    /// Cascade control (cascade.rs): the level loop sets the flow loop's
    /// setpoint. `simulated`: the simulated tank and its pump flow;
    /// otherwise the ultrasonic level and the flow sensor together.
    Cascade { simulated: bool },
}

/// Index of "Level" in the ultrasonic sensor's signals.
pub const ULTRASONIC_LEVEL: usize = 1;
/// The flow rate's control unit, in ml/min (see `Input::pid_scale`).
pub const FLOW_PID_STEP_ML: f64 = 100.0;

/// Index of "Flow" in the flow sensor's signals (ml/min).
pub const FLOW_RATE: usize = 0;

impl Input {
    /// A short label for buttons and the status line.
    pub fn label(&self) -> String {
        match self {
            Input::SimulatedTank => "Simulated tank".to_string(),
            Input::Sensor { sensor, signal } => {
                SENSORS[*sensor as usize].signals[*signal].label.to_string()
            }
            Input::Cascade { simulated: true } => "Cascade, simulated".to_string(),
            Input::Cascade { simulated: false } => "Cascade: level + flow".to_string(),
        }
    }

    /// Unit of the measurement, for the setpoint slider.
    pub fn unit(&self) -> &'static str {
        match self {
            // The cascade's setpoint is the level.
            Input::SimulatedTank | Input::Cascade { .. } => "cm",
            Input::Sensor { sensor, signal } => SENSORS[*sensor as usize].signals[*signal].unit,
        }
    }

    /// Decimals for the reading and the setpoint: whole ml/min for the
    /// flow rate, tenths of a centimetre for a level.
    pub fn decimals(&self) -> usize {
        match self {
            Input::SimulatedTank | Input::Cascade { .. } => 1,
            Input::Sensor { sensor, signal } => SENSORS[*sensor as usize].signals[*signal].decimals,
        }
    }

    /// The PID works on the measurement and setpoint divided by this.
    /// The flow rate is shown in ml/min but controlled in steps of
    /// 100 ml/min, so the Tuning page's 0–1 gain sliders fit the rig's
    /// pump (about 150–350 ml/min): Kp 0.15 is 15 % pump per 100 ml/min of
    /// error. In ml/min the same tuning would need a Kp of 0.0015. (Until
    /// the flow sensor was calibrated on 11 December 2026 this was
    /// 1000, l/min, which suited readings 28 times too high.)
    pub fn pid_scale(&self) -> f64 {
        match self {
            Input::Sensor {
                sensor: SensorId::Flow,
                signal: FLOW_RATE,
            } => FLOW_PID_STEP_ML,
            _ => 1.0,
        }
    }

    /// Top of the plot and of the setpoint slider.
    pub fn max(&self) -> f64 {
        match self {
            Input::SimulatedTank | Input::Cascade { .. } => 40.0,
            Input::Sensor { sensor, signal } => SENSORS[*sensor as usize].signals[*signal].max,
        }
    }

    /// True for the inputs that need no hardware.
    pub fn is_simulated(&self) -> bool {
        matches!(
            self,
            Input::SimulatedTank | Input::Cascade { simulated: true }
        )
    }

    /// The same kind of control on the other side of the real/simulated
    /// line, for the "switch to real rig / simulation" button in Auto:
    ///   simulated tank        <->  ultrasonic level
    ///   cascade, simulated    <->  cascade: level + flow
    ///   flow rate (real only)  ->  simulated tank
    pub fn counterpart(&self) -> Input {
        match self {
            Input::SimulatedTank => Input::Sensor {
                sensor: SensorId::Ultrasonic,
                signal: ULTRASONIC_LEVEL,
            },
            Input::Cascade { simulated } => Input::Cascade {
                simulated: !simulated,
            },
            Input::Sensor { .. } => Input::SimulatedTank,
        }
    }
}

/// Every possible controller input: the simulator first, then each
/// controllable signal of each sensor, in `SENSORS` order, then the two
/// cascade choices.
pub fn inputs() -> Vec<Input> {
    let mut list = vec![Input::SimulatedTank];
    for info in &SENSORS {
        for (signal, s) in info.signals.iter().enumerate() {
            if s.controllable {
                list.push(Input::Sensor {
                    sensor: info.id,
                    signal,
                });
            }
        }
    }
    list.push(Input::Cascade { simulated: true });
    list.push(Input::Cascade { simulated: false });
    list
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn flow_rate_input_is_in_ml_per_minute_and_controlled_per_100_ml() {
        let flow = Input::Sensor {
            sensor: SensorId::Flow,
            signal: FLOW_RATE,
        };
        assert_eq!(
            (flow.unit(), flow.max(), flow.decimals()),
            ("ml/min", 500.0, 0)
        );
        assert_eq!(flow.pid_scale(), 100.0);
        // Everything else is controlled in its own unit.
        assert_eq!(Input::SimulatedTank.pid_scale(), 1.0);
        assert_eq!(Input::Cascade { simulated: false }.pid_scale(), 1.0);
        assert_eq!(Input::Cascade { simulated: true }.decimals(), 1);
    }

    #[test]
    fn sensor_ids_match_their_position() {
        for (index, info) in SENSORS.iter().enumerate() {
            assert_eq!(info.id as usize, index);
        }
    }

    #[test]
    fn inputs_start_with_the_simulator_and_skip_monitoring_signals() {
        let list = inputs();
        assert_eq!(list[0], Input::SimulatedTank);
        assert!(list.contains(&Input::Sensor {
            sensor: SensorId::Ultrasonic,
            signal: 1
        }));
        // The DHT-22 is monitoring only.
        assert!(!list.iter().any(|i| matches!(
            i,
            Input::Sensor {
                sensor: SensorId::Dht22,
                ..
            }
        )));
        assert_eq!(list[1].label(), "Ultrasonic level");
        assert_eq!(list[2].label(), "Flow rate");
    }

    #[test]
    fn cascade_reads_the_level_and_the_flow() {
        let ultrasonic = &SENSORS[SensorId::Ultrasonic as usize];
        assert_eq!(ultrasonic.signals[ULTRASONIC_LEVEL].name, "Level");
        assert_eq!(
            SENSORS[SensorId::Flow as usize].signals[FLOW_RATE].name,
            "Flow"
        );
        assert_eq!(inputs().last(), Some(&Input::Cascade { simulated: false }));
    }

    #[test]
    fn counterpart_switches_between_real_and_simulated() {
        for input in inputs() {
            let other = input.counterpart();
            assert_ne!(input.is_simulated(), other.is_simulated(), "{input:?}");
            // Every counterpart is a choice in the drop-down.
            assert!(inputs().contains(&other), "{other:?}");
        }
        // Simulated -> real -> simulated comes back to the start.
        let sim = Input::Cascade { simulated: true };
        assert_eq!(sim.counterpart().counterpart(), sim);
        assert_eq!(Input::SimulatedTank.counterpart().counterpart(), Input::SimulatedTank);
    }

    #[test]
    fn stale_values_are_not_used() {
        let status = SensorStatus {
            enabled: true,
            values: vec![1.0, 2.0],
            last_ok: Some(Instant::now() - Duration::from_secs(5)),
            error: None,
        };
        assert_eq!(status.fresh_value(1, Duration::from_secs(10)), Some(2.0));
        assert_eq!(status.fresh_value(1, Duration::from_secs(1)), None);
        assert_eq!(
            status.health(Duration::from_secs(1)),
            Health::Failing("no recent reading".to_string())
        );
    }

    #[test]
    fn disabled_sensor_reports_off_and_no_value() {
        let status = SensorStatus {
            enabled: false,
            values: vec![1.0],
            last_ok: Some(Instant::now()),
            error: None,
        };
        assert_eq!(status.health(Duration::from_secs(1)), Health::Off);
        assert_eq!(status.fresh_value(0, Duration::from_secs(1)), None);
    }
}
