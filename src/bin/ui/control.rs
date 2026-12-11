//! The control side: the settings the screen can change, the samples the
//! plot shows, and the control loop that runs in its own thread.

use pid_rust_demo::autotune::{Session, SessionStep, Ultimate};
use pid_rust_demo::cascade::{Cascade, InnerTuning};
use pid_rust_demo::estop::EStop;
use pid_rust_demo::outputs::{Output, OutputBoard, OutputId, Slot, OUTPUTS};
use pid_rust_demo::pid::{Gains, Mode, Options, Pid};
use pid_rust_demo::plant::{Plant, WaterTank};
use pid_rust_demo::sensors::flow::ML_PER_LITRE;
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
    /// Set by the UI: Some(true) starts an auto-tune, Some(false) stops
    /// it. The control thread takes it (leaving None) and answers in
    /// `autotune`.
    pub autotune_request: Option<bool>,
    /// What the auto-tune is doing, for the Tuning page.
    pub autotune: AutotuneStatus,
}

/// The auto-tune's state, as the Tuning page shows it.
#[derive(Clone, Debug, PartialEq)]
pub enum AutotuneStatus {
    Idle,
    /// Step 1, the relay test: `cycles` full oscillations so far.
    Relay { cycles: usize, seconds: f64 },
    /// Step 2, checking the gains on the running loop: `seconds` of
    /// `window`, after `softened` softenings.
    Checking {
        softened: usize,
        seconds: f64,
        window: f64,
    },
    /// Finished. The checked gains are already running (the control
    /// thread keeps them until the page shows them, `on_page`); Keep saves
    /// them, Undo goes back to `previous`.
    Done {
        result: Ultimate,
        mode: Mode,
        gains: Gains,
        /// The D filter it ran with (raised in PD and PID), seconds.
        d_filter_s: f64,
        previous: Gains,
        previous_d_filter_s: f64,
        input: Input,
        softened: usize,
        warning: Option<String>,
        on_page: bool,
    },
    /// Did not start, or stopped early, with the reason.
    Failed(String),
    /// A line for the page: what was saved, or undone.
    Note(String),
}

/// The type both threads hold.
///
/// - `Mutex<T>` wraps the data so it can only be reached through
///   `.lock()`. Unlike C++, where a mutex sits next to the data and you
///   must remember to lock it, here forgetting is a compile error.
/// - `Arc<T>` is a thread-safe reference-counted pointer, like
///   `std::shared_ptr`. Each thread gets its own handle to the same data.
pub type SharedState = Arc<Mutex<Shared>>;

/// The PWM duty where the rig's pumps start to turn. The pump supply is
/// 7 V and cannot go higher; the VMA409 (L298N) loses about 2 V, so a pump
/// gets about 5 V at 100 % and roughly 0.5 × 5 V = 2.5 V on average at
/// 50 %, about where a small DC pump starts. **An estimate, not measured
/// on the rig**: find the real point in Manual (raise Output until pump A
/// turns) and put it here. The simulated tank's pumps stall below it too,
/// so the simulator behaves like the rig.
pub const PUMP_START: f64 = 0.5;

/// The starting "Output min" (Tuning page): just where the pump starts, so
/// in Auto the PID never winds up through a band that moves no water, yet
/// the pump can still stand still at the minimum. Manual and the safe
/// "no reading" output still go down to 0 %.
pub const OUTPUT_MIN: f64 = PUMP_START;

/// Pump B's lowest setting, and its default: the point where it starts, so
/// the slider's left end is "stopped" and every step up drains the tank.
pub const PUMP_B_MIN: f64 = PUMP_START;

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
/// counts pulses over 1 s, so its reading lags the pump; the simulated
/// cascade gets the same lag, so gains tuned on it suit the rig better.
const SIM_FLOW_LAG_S: f64 = 1.0;

/// The relay's dead band for the auto-tune, in the input's own units: it
/// must be wider than the reading's jitter, or noise flicks the relay.
/// The flow reading moves in steps of about 7 ml/min (one pulse a second)
/// and jitters by one or two, so 15 ml/min; a level, 1 % of its range
/// (0.4 cm), above the ultrasonic sensor's few millimetres of noise.
fn autotune_band(input: Input) -> f64 {
    match input {
        Input::Sensor {
            sensor: SensorId::Flow,
            signal: FLOW_RATE,
        } => 15.0,
        _ => 0.01 * input.max(),
    }
}

/// A running auto-tune and what it was started for.
struct Tuning {
    session: Session,
    input: Input,
    mode: Mode,
    /// The gains and D filter before the test, for Undo.
    previous: Gains,
    previous_d_filter_s: f64,
    seconds: f64,
}

/// Start an auto-tune, or say why it cannot start.
fn start_autotune(settings: &Settings, measurement: Option<f64>) -> Result<Tuning, String> {
    if matches!(settings.input, Input::Cascade { .. }) {
        return Err("auto-tune works on one loop: pick an input other than a cascade".into());
    }
    if !settings.auto {
        return Err("switch to Auto first (Control page)".into());
    }
    if measurement.is_none() {
        return Err(format!("{}: no reading", settings.input.label()));
    }
    if settings.out_max - settings.out_min < 0.05 {
        return Err("the output limits are too close together".into());
    }
    let scale = settings.input.pid_scale();
    Ok(Tuning {
        session: Session::new(
            settings.setpoint / scale,
            autotune_band(settings.input) / scale,
            settings.mode,
            settings.options,
            settings.out_min,
            settings.out_max,
        )
        .with_units(scale, settings.input.unit()),
        input: settings.input,
        mode: settings.mode,
        previous: settings.gains,
        previous_d_filter_s: settings.options.d_filter_s,
        seconds: 0.0,
    })
}

/// Are two sets of gains the same, give or take the screen's rounding?
/// The sliders hold `f32`, so a value read back is not bit-for-bit the
/// `f64` that was put there.
fn same_gains(a: Gains, b: Gains) -> bool {
    let close = |x: f64, y: f64| (x - y).abs() <= 1e-4 * x.abs().max(y.abs()).max(1e-3);
    close(a.kp, b.kp) && close(a.ki, b.ki) && close(a.kd, b.kd)
}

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
    estop: EStop,
    initial: Settings,
) {
    let mut controller = Pid::new(initial.mode, initial.gains, 0.0, 1.0);
    // Used instead of `controller` when the input is a cascade.
    let mut cascade = Cascade::new(initial.mode, initial.gains, initial.inner);
    // The simulated flow sensor's reading (see SIM_FLOW_LAG_S).
    let mut sim_flow = 0.0;
    // The simulated tank always runs on the controller's output, so the
    // demo works with or without real hardware.
    let mut plant: Box<dyn Plant> = Box::new(WaterTank::with_dead_zone(PUMP_START));
    let mut last_input = initial.input;
    let mut had_reading = true;
    // One slot per real output; each opens its device when first needed.
    let mut slots: Vec<Slot> = OUTPUTS.iter().map(|info| Slot::new(info.id)).collect();
    // The auto-tune, while one runs.
    let mut tuning: Option<Tuning> = None;
    // Gains and D filter the auto-tune finished with, kept until the
    // screen's settings show them (a moment later), so the loop does not
    // fall back to the old ones in between. Counts down in steps; gives up
    // after 2 s.
    let mut hold_gains: Option<(Gains, f64, u32)> = None;

    loop {
        // Take a copy of the settings. Settings is `Copy`, so reading the
        // field copies the value out; the guard is dropped at the end of
        // the block and the mutex is free again before any maths.
        let (settings, reset, autotune_request) = {
            let mut guard = shared.lock().unwrap();
            // `mem::take` reads the flag and leaves `false` (or None)
            // behind.
            (
                guard.settings,
                std::mem::take(&mut guard.reset_controller),
                guard.autotune_request.take(),
            )
        };
        controller.set_mode(settings.mode);
        // The auto-tune's gains until the settings catch up (above).
        let mut options = settings.options;
        let gains = match hold_gains {
            Some((held, d_filter_s, steps)) if steps > 0 && !same_gains(held, settings.gains) => {
                hold_gains = Some((held, d_filter_s, steps - 1));
                options.d_filter_s = d_filter_s;
                held
            }
            _ => {
                hold_gains = None;
                settings.gains
            }
        };
        controller.set_gains(gains);
        controller.set_options(options);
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
                // The cascade's flow loop works in l/min; the sensor
                // reports ml/min.
                fresh(&board, SensorId::Flow, FLOW_RATE).map(|ml| ml / ML_PER_LITRE),
            ),
        };
        let is_cascade = matches!(settings.input, Input::Cascade { .. });
        let mut flow_setpoint = f64::NAN;

        // The auto-tune: start or stop it, and while it runs its relay
        // drives the output instead of the PID (see autotune.rs).
        let mut autotune_output = None;
        let mut new_status = None;
        match autotune_request {
            Some(true) if tuning.is_none() => match start_autotune(&settings, measurement) {
                Ok(started) => tuning = Some(started),
                Err(reason) => new_status = Some(AutotuneStatus::Failed(reason)),
            },
            Some(false) if tuning.is_some() => {
                tuning = None;
                new_status = Some(AutotuneStatus::Failed("stopped".into()));
            }
            _ => {}
        }
        let stopped = estop.is_stopped();
        if let Some(running) = tuning.as_mut() {
            // Anything that changes what is being tuned ends the test.
            let abort = if stopped {
                Some("e-stop pressed".to_string())
            } else if !settings.auto {
                Some("switched to Manual".to_string())
            } else if settings.input != running.input {
                Some("the input changed".to_string())
            } else if settings.mode != running.mode {
                Some("the mode changed".to_string())
            } else if measurement.is_none() {
                Some(format!("{}: lost the reading", running.input.label()))
            } else {
                None
            };
            let scale = running.input.pid_scale();
            let step = match (abort, measurement) {
                (None, Some(value)) => {
                    running.seconds += DT;
                    running.session.step(value / scale, DT)
                }
                (Some(reason), _) => SessionStep::Failed(reason),
                // `abort` is Some whenever the measurement is missing.
                (None, None) => SessionStep::Failed("no reading".into()),
            };
            match step {
                SessionStep::Relay { output, cycles } => {
                    autotune_output = Some(output);
                    new_status = Some(AutotuneStatus::Relay {
                        cycles,
                        seconds: running.seconds,
                    });
                }
                SessionStep::Checking {
                    output,
                    softened,
                    seconds,
                    window,
                } => {
                    autotune_output = Some(output);
                    new_status = Some(AutotuneStatus::Checking {
                        softened,
                        seconds,
                        window,
                    });
                }
                SessionStep::Done(outcome) => {
                    // Hand over without a jump: the loop's PID takes the
                    // checked gains and the check's integral, so its next
                    // output follows on from the check's last one.
                    controller.set_gains(outcome.gains);
                    controller.set_options(Options {
                        d_filter_s: outcome.d_filter_s,
                        ..settings.options
                    });
                    controller.set_integral(outcome.integral);
                    hold_gains = Some((outcome.gains, outcome.d_filter_s, (2.0 / DT) as u32));
                    new_status = Some(AutotuneStatus::Done {
                        result: outcome.result,
                        mode: running.mode,
                        gains: outcome.gains,
                        d_filter_s: outcome.d_filter_s,
                        previous: running.previous,
                        previous_d_filter_s: running.previous_d_filter_s,
                        input: running.input,
                        softened: outcome.softened,
                        warning: outcome.warning,
                        on_page: false,
                    });
                }
                SessionStep::Failed(reason) => {
                    new_status = Some(AutotuneStatus::Failed(reason));
                    // The PID takes over from the last output, bumpless.
                    if let Some(value) = measurement {
                        let last = shared.lock().unwrap().history.back().map_or(0.0, |s| s.output);
                        controller.track(settings.setpoint / scale, value / scale, last);
                    }
                }
            }
            if autotune_output.is_none() {
                tuning = None;
            }
        }
        if let Some(status) = new_status {
            shared.lock().unwrap().autotune = status;
        }

        // While the e-stop is pressed on a real input, the output is held
        // at 0 % (the pumps are off anyway) and the controllers follow it,
        // as in Manual. So nothing winds up meanwhile, and after the
        // e-stop the loop carries on from 0 % with every setting as it
        // was. A simulated input keeps running: it moves nothing real.
        let estop_hold = stopped && !settings.input.is_simulated();

        let output = if let Some(relay) = autotune_output {
            relay
        } else if estop_hold {
            let scale = settings.input.pid_scale();
            match (is_cascade, measurement, flow) {
                (true, Some(level), Some(flow)) => cascade.track(settings.setpoint, level, flow, SAFE_OUTPUT),
                (false, Some(value), _) => {
                    controller.track(settings.setpoint / scale, value / scale, SAFE_OUTPUT)
                }
                _ => {}
            }
            SAFE_OUTPUT
        } else if is_cascade {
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
            single_loop_step(&mut controller, &settings, measurement, had_reading)
        };
        had_reading = measurement.is_some() && (flow.is_some() || !is_cascade);

        let pump_b = settings.pump_b.clamp(PUMP_B_MIN, 1.0);
        plant.set_disturbance(pump_b);
        plant.step(output, DT);

        // Real outputs. Pump B (the disturbance) only runs together with
        // pump A, i.e. when the real pump rig is being controlled. While
        // the e-stop is pressed every real output is off, whatever the
        // settings say (the screen also sets the output to "Simulation
        // only", but this check does not wait for it).
        let pump_rig = settings.output == Output::Device(OutputId::PumpA);
        {
            let mut states = output_board.lock().unwrap();
            for slot in &mut slots {
                let wanted = if stopped {
                    None
                } else if settings.output == Output::Device(slot.id) {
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

/// The setpoint after switching inputs: the same fraction of the new
/// input's range, rounded to its decimals. A level of 20 of 40 cm becomes
/// a flow of 250 of 500 ml/min, not 20 ml/min, which the pump cannot
/// even hold.
pub fn carry_setpoint(setpoint: f64, from: Input, to: Input) -> f64 {
    if from.unit() == to.unit() && from.max() == to.max() {
        return setpoint.clamp(0.0, to.max());
    }
    let fraction = (setpoint / from.max()).clamp(0.0, 1.0);
    let step = 10f64.powi(to.decimals() as i32);
    (fraction * to.max() * step).round() / step
}

/// One step of the single loop (every input except the cascade): the
/// output for this measurement. The PID sees the setpoint and measurement
/// in the input's control units (`Input::pid_scale`: steps of 100 ml/min
/// for the flow rate, which is shown in ml/min); the plot keeps the shown units.
fn single_loop_step(
    controller: &mut Pid,
    settings: &Settings,
    measurement: Option<f64>,
    had_reading: bool,
) -> f64 {
    let scale = settings.input.pid_scale();
    let setpoint = settings.setpoint / scale;
    // A `match` on a pair handles all four combinations explicitly.
    match (settings.auto, measurement.map(|value| value / scale)) {
        // Manual: the hand-set value goes out unchanged, and the
        // controller follows along for a bumpless return to auto.
        (false, Some(value)) => {
            controller.track(setpoint, value, settings.manual_output);
            settings.manual_output
        }
        (false, None) => settings.manual_output,
        (true, Some(value)) => {
            // Coming back from a failure: do not differentiate across the
            // gap or reuse an integral from before it.
            if !had_reading {
                controller.reset();
            }
            controller.update(setpoint, value, DT)
        }
        (true, None) => SAFE_OUTPUT,
    }
}

/// The line under the plot: live numbers, or why the output is what it is.
pub fn status_text(settings: &Settings, latest: &Sample, output_error: Option<String>) -> String {
    let unit = settings.input.unit();
    let prec = settings.input.decimals();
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
            "MANUAL  {:.prec$} {unit}  output {output:.0} %",
            latest.measured
        ),
        (true, None) => format!("{:.prec$} {unit}  output {output:.0} %", latest.measured),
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

    fn flow_settings(auto: bool, setpoint: f64, gains: Gains, mode: Mode) -> Settings {
        Settings {
            mode,
            gains,
            options: Options::default(),
            out_min: 0.0,
            out_max: 1.0,
            setpoint,
            auto,
            manual_output: 0.4,
            pump_b: PUMP_B_MIN,
            input: Input::Sensor {
                sensor: SensorId::Flow,
                signal: FLOW_RATE,
            },
            output: Output::SimulationOnly,
            inner: InnerTuning::default(),
        }
    }

    /// The program's starting gains (main.rs `starting_settings`).
    const START: Gains = Gains {
        kp: 0.15,
        ki: 0.03,
        kd: 0.05,
    };

    /// Pump A as measured on 11 December 2026 (pulse rates at each output,
    /// 8300 pulses per litre): ml/min at 50, 60 ... 100 % output, straight
    /// lines in between, nothing below `PUMP_START` (dead zone).
    const PUMP_A_MEASURED: [(f64, f64); 6] = [
        (0.5, 152.0),
        (0.6, 212.0),
        (0.7, 249.0),
        (0.8, 280.0),
        (0.9, 286.0),
        (1.0, 343.0),
    ];

    fn pump_ml_per_min(output: f64) -> f64 {
        if output < PUMP_START {
            return 0.0;
        }
        // `windows(2)` walks the table in overlapping pairs: (50 %, 60 %),
        // (60 %, 70 %) ... Find the pair around `output`, interpolate.
        for pair in PUMP_A_MEASURED.windows(2) {
            let ((x0, y0), (x1, y1)) = (pair[0], pair[1]);
            if output <= x1 {
                return y0 + (y1 - y0) * (output - x0) / (x1 - x0);
            }
        }
        PUMP_A_MEASURED[PUMP_A_MEASURED.len() - 1].1
    }

    #[test]
    fn flow_mode_reaches_a_setpoint_in_ml_per_minute() {
        for target in [180.0, 250.0, 320.0] {
            let settings = flow_settings(true, target, START, Mode::Pid);
            let mut pid = Pid::new(settings.mode, settings.gains, 0.0, 1.0);
            let mut flow = 0.0;
            for _ in 0..(120.0 / DT) as usize {
                let output = single_loop_step(&mut pid, &settings, Some(flow), true);
                flow += (pump_ml_per_min(output) - flow) * DT / (SIM_FLOW_LAG_S + DT);
            }
            assert!((flow - target).abs() < 15.0, "{target}: {flow}");
        }
    }

    #[test]
    fn flow_gains_are_per_100_ml_per_minute() {
        // P only, Kp 0.2, 100 ml/min short: 1 step × 0.2 = 20 % pump.
        // Without the scale the PID would see 100 and saturate at 100 %.
        let gains = Gains {
            kp: 0.2,
            ki: 0.0,
            kd: 0.0,
        };
        let settings = flow_settings(true, 600.0, gains, Mode::P);
        let mut pid = Pid::new(Mode::P, gains, 0.0, 1.0);
        let output = single_loop_step(&mut pid, &settings, Some(500.0), true);
        assert!((output - 0.2).abs() < 1e-9, "{output}");
    }

    #[test]
    fn flow_mode_manual_to_auto_is_bumpless() {
        let manual = flow_settings(false, 1500.0, START, Mode::Pid);
        let mut pid = Pid::new(Mode::Pid, START, 0.0, 1.0);
        for _ in 0..10 {
            single_loop_step(&mut pid, &manual, Some(1200.0), true);
        }
        let auto = Settings {
            auto: true,
            ..manual
        };
        let output = single_loop_step(&mut pid, &auto, Some(1200.0), true);
        assert!((output - 0.4).abs() < 0.02, "jumped to {output}");
    }

    #[test]
    fn switching_inputs_keeps_the_setpoint_at_the_same_place() {
        let flow = Input::Sensor {
            sensor: SensorId::Flow,
            signal: FLOW_RATE,
        };
        let level = Input::Sensor {
            sensor: SensorId::Ultrasonic,
            signal: ULTRASONIC_LEVEL,
        };
        assert_eq!(carry_setpoint(20.0, Input::SimulatedTank, flow), 250.0);
        assert_eq!(carry_setpoint(500.0, flow, level), 40.0);
        assert_eq!(carry_setpoint(246.0, flow, Input::SimulatedTank), 19.7);
        // Same unit and range: unchanged.
        assert_eq!(carry_setpoint(20.0, Input::SimulatedTank, level), 20.0);
    }

    #[test]
    fn flow_status_shows_whole_millilitres() {
        let settings = flow_settings(true, 1500.0, START, Mode::Pid);
        let sample = Sample {
            setpoint: 1500.0,
            measured: 1499.6,
            output: 0.5,
            flow: f64::NAN,
            flow_setpoint: f64::NAN,
        };
        let text = status_text(&settings, &sample, None);
        assert!(text.starts_with("1500 ml/min  output 50 %"), "{text}");
    }

    #[test]
    fn default_output_minimum_still_reaches_the_setpoints() {
        let options = Options::default();
        // Simulated tank, single loop, pump B at its default.
        let mut tank = WaterTank::with_dead_zone(PUMP_START);
        tank.set_disturbance(PUMP_B_MIN);
        let mut pid = Pid::new(Mode::Pid, START, OUTPUT_MIN, 1.0);
        pid.set_options(options);
        let mut lowest_output: f64 = 1.0;
        for _ in 0..(120.0 / DT) as usize {
            let output = pid.update(20.0, tank.measure(), DT);
            lowest_output = lowest_output.min(output);
            tank.step(output, DT);
        }
        assert!(
            (tank.measure() - 20.0).abs() < 0.3,
            "tank {}",
            tank.measure()
        );
        assert!(lowest_output >= OUTPUT_MIN, "went down to {lowest_output}");

        // Simulated cascade, the program's starting state.
        let mut tank = WaterTank::with_dead_zone(PUMP_START);
        tank.set_disturbance(PUMP_B_MIN);
        let mut cascade = Cascade::new(Mode::Pid, START, InnerTuning::default());
        cascade.configure(
            Mode::Pid,
            START,
            options,
            InnerTuning::default(),
            OUTPUT_MIN,
            1.0,
        );
        let mut flow = 0.0;
        for _ in 0..(180.0 / DT) as usize {
            let step = cascade.update(20.0, tank.measure(), flow, DT);
            assert!(step.output >= OUTPUT_MIN);
            tank.step(step.output, DT);
            flow += (tank.inflow_lpm() - flow) * DT / (SIM_FLOW_LAG_S + DT);
        }
        assert!(
            (tank.measure() - 20.0).abs() < 0.3,
            "cascade {}",
            tank.measure()
        );

        // Flow rate, on the pump with its dead zone.
        for target in [180.0, 320.0] {
            let settings = Settings {
                out_min: OUTPUT_MIN,
                ..flow_settings(true, target, START, Mode::Pid)
            };
            let mut pid = Pid::new(settings.mode, settings.gains, OUTPUT_MIN, 1.0);
            let mut flow = 0.0;
            for _ in 0..(120.0 / DT) as usize {
                let output = single_loop_step(&mut pid, &settings, Some(flow), true);
                flow += (pump_ml_per_min(output) - flow) * DT / (SIM_FLOW_LAG_S + DT);
            }
            assert!((flow - target).abs() < 15.0, "{target}: {flow}");
        }
    }

    #[test]
    fn no_reading_and_manual_still_go_to_zero() {
        let settings = Settings {
            out_min: OUTPUT_MIN,
            ..flow_settings(true, 1500.0, START, Mode::Pid)
        };
        let mut pid = Pid::new(Mode::Pid, START, OUTPUT_MIN, 1.0);
        assert_eq!(single_loop_step(&mut pid, &settings, None, true), 0.0);
        let manual = Settings {
            auto: false,
            manual_output: 0.0,
            ..settings
        };
        assert_eq!(single_loop_step(&mut pid, &manual, Some(800.0), true), 0.0);
    }

    #[test]
    fn autotune_refuses_a_cascade_manual_or_missing_reading() {
        let flow = flow_settings(true, 250.0, START, Mode::Pi);
        let cascade = Settings {
            input: Input::Cascade { simulated: true },
            ..flow
        };
        let manual = Settings {
            auto: false,
            ..flow
        };
        // `.err()` keeps only the reason; `unwrap_or_default` gives ""
        // if it unexpectedly started.
        let why = |s: &Settings, m: Option<f64>| start_autotune(s, m).err().unwrap_or_default();
        assert!(why(&cascade, Some(20.0)).contains("cascade"));
        assert!(why(&manual, Some(200.0)).contains("Auto"));
        assert!(why(&flow, None).contains("no reading"));
        assert!(start_autotune(&flow, Some(200.0)).is_ok());
    }

    /// The real flow reading, step by step: the water follows the pump
    /// within about 0.3 s, and the sensor counts pulses for a whole second
    /// and then holds that average until the next count (sensors/flow.rs).
    struct FlowRig {
        water: f64,
        sum: f64,
        steps: usize,
        reading: f64,
    }

    impl FlowRig {
        fn new() -> Self {
            FlowRig {
                water: 0.0,
                sum: 0.0,
                steps: 0,
                reading: 0.0,
            }
        }

        /// Advance one control period with this output; the reading.
        fn step(&mut self, output: f64) -> f64 {
            self.water += (pump_ml_per_min(output) - self.water) * DT / (0.3 + DT);
            self.sum += self.water;
            self.steps += 1;
            if self.steps as f64 * DT >= 1.0 {
                self.reading = self.sum / self.steps as f64;
                self.sum = 0.0;
                self.steps = 0;
            }
            self.reading
        }
    }

    /// The whole auto-tune (relay and check) on pump A's measured flow
    /// curve, with the once-a-second reading and the output limits
    /// 50-100 %: it must finish with gains that fit the Tuning page's
    /// sliders, hand over to the loop's PID without a jump, and hold the
    /// setpoint.
    #[test]
    fn autotune_on_the_measured_pump_gives_working_gains() {
        let settings = Settings {
            out_min: OUTPUT_MIN,
            ..flow_settings(true, 250.0, START, Mode::Pi)
        };
        let scale = settings.input.pid_scale();
        let mut tuning = start_autotune(&settings, Some(0.0)).unwrap();
        let mut rig = FlowRig::new();
        let mut flow = 0.0;
        let mut last_output = 0.0;
        let outcome = loop {
            match tuning.session.step(flow / scale, DT) {
                SessionStep::Relay { output, .. } | SessionStep::Checking { output, .. } => {
                    last_output = output;
                    flow = rig.step(output);
                }
                SessionStep::Done(outcome) => break outcome,
                SessionStep::Failed(reason) => panic!("{reason}"),
            }
        };
        let gains = outcome.gains;
        // The sliders go to Kp 1 and Ki 0.5.
        assert!(gains.kp < 1.0 && gains.ki < 0.5, "{outcome:?}");

        // The control loop takes over the way run_control_loop does: the
        // checked gains and the check's integral. Its first output must
        // follow on from the check's last one.
        let tuned = Settings { gains, ..settings };
        let mut pid = Pid::new(Mode::Pi, gains, OUTPUT_MIN, 1.0);
        pid.set_integral(outcome.integral);
        let mut last_minute = Vec::new();
        for step in 0..(120.0 / DT) as usize {
            let output = single_loop_step(&mut pid, &tuned, Some(flow), true);
            if step == 0 {
                assert!((output - last_output).abs() < 0.05, "{last_output} -> {output}");
            }
            flow = rig.step(output);
            if step as f64 * DT >= 60.0 {
                last_minute.push(flow);
            }
        }
        // The reading moves in whole-second counts, so judge the average
        // over the last minute.
        let average = last_minute.iter().sum::<f64>() / last_minute.len() as f64;
        assert!((average - 250.0).abs() < 5.0, "{outcome:?}: {average}");
    }
}
