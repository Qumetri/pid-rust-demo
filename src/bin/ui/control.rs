//! The control side: the settings the screen can change, the samples the
//! plot shows, and the control loop that runs in its own thread.

use pid_rust_demo::cascade::{Cascade, InnerTuning};
use pid_rust_demo::outputs::{Output, OutputBoard, OutputId, Slot, OUTPUTS};
use pid_rust_demo::pid::{Gains, Mode, Options, Pid};
use pid_rust_demo::plant::{Plant, WaterTank};
use pid_rust_demo::sensors::{
    Input, SensorBoard, SensorId, SensorInfo, FLOW_RATE, SENSORS, ULTRASONIC_LEVEL,
};
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

// `pub` makes an item visible outside this file, here to main.rs and the
// other files of the program. Struct fields need their own `pub`.

/// What the user can change from the screen.
#[derive(Clone, Copy, PartialEq)]
pub struct Settings {
    pub mode: Mode,
    pub gains: Gains,
    pub options: Options,
    pub out_min: f64,
    pub out_max: f64,
    pub setpoint: f64,
    /// Automatic (the controller sets the output) or manual (by hand).
    pub auto: bool,
    pub manual_output: f64,
    /// Pump B, 0..1: drains the tank (the disturbance). Set by hand or by
    /// the randomizer on the Control page, never below `PUMP_B_MIN`.
    pub pump_b: f64,
    /// Where the measurement comes from: the simulator or a real sensor.
    pub input: Input,
    /// Where the output goes, besides the simulated tank.
    pub output: Output,
    /// The inner (flow) loop, used when the input is a cascade.
    pub inner: InnerTuning,
}

/// One measurement, kept for the plot.
#[derive(Clone, Copy)]
pub struct Sample {
    pub setpoint: f64,
    /// `f64::NAN` when the input had no fresh reading. The plot leaves a
    /// gap there instead of drawing a made-up value.
    pub measured: f64,
    pub output: f64,
    /// Cascade only (NaN otherwise): the measured flow and the flow the
    /// level loop asked for, l/min.
    pub flow: f64,
    pub flow_setpoint: f64,
}

/// Everything the control thread and the UI thread both need to see.
pub struct Shared {
    pub settings: Settings,
    /// A double-ended queue: new samples are pushed at the back and old
    /// ones removed from the front, both cheaply.
    pub history: VecDeque<Sample>,
    /// Set by the UI (the Reset button) to clear the controller's memory:
    /// the integral and the derivative history. The control thread clears
    /// the flag when it has done so.
    pub reset_controller: bool,
}

/// The type both threads hold.
///
/// - `Mutex<T>` wraps the data so it can only be reached through
///   `.lock()`. Unlike C++, where a mutex sits next to the data and you
///   must remember to lock it, here forgetting is a compile error.
/// - `Arc<T>` is a thread-safe reference-counted pointer, like
///   `std::shared_ptr`. Each thread gets its own handle to the same data.
pub type SharedState = Arc<Mutex<Shared>>;

/// Pump B's lowest setting: a small pump stalls below about 30 % PWM, so
/// the slider starts there (and so does the pump).
pub const PUMP_B_MIN: f64 = 0.3;

/// Control period in seconds: 20 times per second, in real time.
pub const DT: f64 = 0.05;
/// How many seconds the plot shows.
pub const HISTORY_SECONDS: f64 = 30.0;
/// How many samples that is. Constants can be computed from other
/// constants; the compiler works this out before the program runs.
pub const HISTORY_LEN: usize = (HISTORY_SECONDS / DT) as usize;

/// Output used in automatic while the selected input has no fresh
/// reading. Off is the safe choice for a pump: the tank cannot overflow.
const SAFE_OUTPUT: f64 = 0.0;

/// Time constant of the simulated flow sensor, in seconds. The real one
/// counts pulses over 0.5 s, so its reading lags the pump; the simulated
/// cascade gets the same lag, so gains tuned on it suit the rig better.
const SIM_FLOW_LAG_S: f64 = 0.5;

/// The newest value of one sensor signal, or None if it is stale.
fn fresh(board: &SensorBoard, sensor: SensorId, signal: usize) -> Option<f64> {
    let info: &SensorInfo = &SENSORS[sensor as usize];
    board.lock().unwrap()[sensor as usize].fresh_value(signal, info.stale_after)
}

/// The fixed-rate loop: read settings, measure, compute, actuate, record.
pub fn run_control_loop(
    shared: SharedState,
    board: SensorBoard,
    output_board: OutputBoard,
    initial: Settings,
) {
    let mut controller = Pid::new(initial.mode, initial.gains, 0.0, 1.0);
    // Used instead of `controller` when the input is a cascade.
    let mut cascade = Cascade::new(initial.mode, initial.gains, initial.inner);
    // The simulated flow sensor's reading (see SIM_FLOW_LAG_S).
    let mut sim_flow = 0.0;
    // The simulated tank always runs on the controller's output, so the
    // demo works with or without real hardware.
    let mut plant: Box<dyn Plant> = Box::new(WaterTank::new());
    let mut last_input = initial.input;
    let mut had_reading = true;
    // One slot per real output; each opens its device when first needed.
    let mut slots: Vec<Slot> = OUTPUTS.iter().map(|info| Slot::new(info.id)).collect();

    loop {
        // Take a copy of the settings. Settings is `Copy`, so reading the
        // field copies the value out; the guard is dropped at the end of
        // the block and the mutex is free again before any maths.
        let (settings, reset) = {
            let mut guard = shared.lock().unwrap();
            // `mem::take` reads the flag and leaves `false` behind.
            (guard.settings, std::mem::take(&mut guard.reset_controller))
        };
        controller.set_mode(settings.mode);
        controller.set_gains(settings.gains);
        controller.set_options(settings.options);
        controller.set_limits(settings.out_min, settings.out_max);
        cascade.configure(
            settings.mode,
            settings.gains,
            settings.options,
            settings.inner,
            settings.out_min,
            settings.out_max,
        );

        // The Reset button, or a new input (bumpless switching): start
        // clean.
        if reset || settings.input != last_input {
            controller.reset();
            cascade.reset();
            last_input = settings.input;
        }

        sim_flow += (plant.inflow_lpm() - sim_flow) * DT / (SIM_FLOW_LAG_S + DT);

        // `Option<f64>`: None when the selected sensor has no fresh value.
        // `flow` is only read in cascade mode.
        let (measurement, flow) = match settings.input {
            Input::SimulatedTank => (Some(plant.measure()), None),
            Input::Sensor { sensor, signal } => (fresh(&board, sensor, signal), None),
            Input::Cascade { simulated: true } => (Some(plant.measure()), Some(sim_flow)),
            Input::Cascade { simulated: false } => (
                fresh(&board, SensorId::Ultrasonic, ULTRASONIC_LEVEL),
                fresh(&board, SensorId::Flow, FLOW_RATE),
            ),
        };
        let is_cascade = matches!(settings.input, Input::Cascade { .. });
        let mut flow_setpoint = f64::NAN;

        let output = if is_cascade {
            // `zip` gives Some((level, flow)) only when both are there:
            // the cascade needs both readings.
            match (settings.auto, measurement.zip(flow)) {
                (false, Some((level, flow))) => {
                    cascade.track(settings.setpoint, level, flow, settings.manual_output);
                    flow_setpoint = flow;
                    settings.manual_output
                }
                (false, None) => settings.manual_output,
                (true, Some((level, flow))) => {
                    if !had_reading {
                        cascade.reset();
                    }
                    let step = cascade.update(settings.setpoint, level, flow, DT);
                    flow_setpoint = step.flow_setpoint;
                    step.output
                }
                (true, None) => SAFE_OUTPUT,
            }
        } else {
            // A `match` on a pair handles all four combinations explicitly.
            match (settings.auto, measurement) {
                // Manual: the hand-set value goes out unchanged, and the
                // controller follows along for a bumpless return to auto.
                (false, Some(value)) => {
                    controller.track(settings.setpoint, value, settings.manual_output);
                    settings.manual_output
                }
                (false, None) => settings.manual_output,
                (true, Some(value)) => {
                    // Coming back from a failure: do not differentiate
                    // across the gap or reuse an integral from before it.
                    if !had_reading {
                        controller.reset();
                    }
                    controller.update(settings.setpoint, value, DT)
                }
                (true, None) => SAFE_OUTPUT,
            }
        };
        had_reading = measurement.is_some() && (flow.is_some() || !is_cascade);

        let pump_b = settings.pump_b.clamp(PUMP_B_MIN, 1.0);
        plant.set_disturbance(pump_b);
        plant.step(output, DT);

        // Real outputs. Pump B (the disturbance) only runs together with
        // pump A, i.e. when the real pump rig is being controlled.
        let pump_rig = settings.output == Output::Device(OutputId::PumpA);
        {
            let mut states = output_board.lock().unwrap();
            for slot in &mut slots {
                let wanted = if settings.output == Output::Device(slot.id) {
                    Some(output)
                } else if slot.id == OutputId::PumpB && pump_rig {
                    Some(pump_b)
                } else {
                    None
                };
                slot.drive(wanted, &mut states[slot.id as usize]);
            }
        }

        // Record the sample, dropping the oldest once the plot is full.
        {
            let mut guard = shared.lock().unwrap();
            if guard.history.len() == HISTORY_LEN {
                guard.history.pop_front();
            }
            guard.history.push_back(Sample {
                setpoint: settings.setpoint,
                measured: measurement.unwrap_or(f64::NAN),
                output,
                flow: if is_cascade {
                    flow.unwrap_or(f64::NAN)
                } else {
                    f64::NAN
                },
                flow_setpoint,
            });
        }

        // Simple pacing. Sleeping for a fixed time lets the period drift
        // by however long the work above took; the real project will
        // sleep until an absolute deadline instead (the sensor threads in
        // src/sensors/mod.rs already do).
        thread::sleep(Duration::from_secs_f64(DT));
    }
}

/// The line under the plot: live numbers, or why the output is what it is.
pub fn status_text(settings: &Settings, latest: &Sample, output_error: Option<String>) -> String {
    let unit = settings.input.unit();
    let output = latest.output * 100.0;
    let is_cascade = matches!(settings.input, Input::Cascade { .. });
    // In cascade both readings are needed; say which one is missing.
    let missing = match (is_cascade, latest.measured.is_nan(), latest.flow.is_nan()) {
        (false, true, _) => Some(settings.input.label()),
        (true, true, true) => Some("level and flow".to_string()),
        (true, true, false) => Some("level".to_string()),
        (true, false, true) => Some("flow".to_string()),
        _ => None,
    };
    let mut text = match (settings.auto, missing) {
        (true, Some(what)) => format!("{what}: no reading, output off"),
        (false, Some(_)) if !is_cascade => format!("MANUAL  output {output:.0} %  (no reading)"),
        (false, Some(what)) => format!("MANUAL  output {output:.0} %  (no {what} reading)"),
        (false, None) => format!(
            "MANUAL  {:.1} {unit}  output {output:.0} %",
            latest.measured
        ),
        (true, None) => format!("{:.1} {unit}  output {output:.0} %", latest.measured),
    };
    if is_cascade && !latest.flow.is_nan() {
        text.push_str(&format!(
            "  flow {:.1} of {:.1} l/min",
            latest.flow, latest.flow_setpoint
        ));
    }
    text.push_str(&format!("  → {}", settings.output.label()));
    if let Some(error) = output_error {
        text.push_str(&format!("\nOutput problem: {error}"));
    }
    text
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn status_explains_a_missing_reading() {
        let settings = Settings {
            mode: Mode::Pid,
            gains: Gains {
                kp: 0.1,
                ki: 0.0,
                kd: 0.0,
            },
            options: Options::default(),
            out_min: 0.0,
            out_max: 1.0,
            setpoint: 20.0,
            auto: true,
            manual_output: 0.0,
            pump_b: PUMP_B_MIN,
            input: Input::SimulatedTank,
            output: Output::SimulationOnly,
            inner: InnerTuning::default(),
        };
        let sample = Sample {
            setpoint: 20.0,
            measured: f64::NAN,
            output: 0.0,
            flow: f64::NAN,
            flow_setpoint: f64::NAN,
        };
        let text = status_text(&settings, &sample, Some("PWM off".into()));
        assert!(text.starts_with("Simulated tank: no reading, output off"));
        assert!(text.ends_with("Output problem: PWM off"));

        // Cascade with a level but no flow reading.
        let cascade = Settings {
            input: Input::Cascade { simulated: false },
            ..settings
        };
        let sample = Sample {
            measured: 12.0,
            ..sample
        };
        let text = status_text(&cascade, &sample, None);
        assert!(text.starts_with("flow: no reading, output off"), "{text}");
    }
}
