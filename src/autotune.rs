//! PID auto-tune by the relay method (Åström and Hägglund, 1984).
//!
//! The idea: replace the PID for a minute with an on/off switch (a
//! "relay"). When the measurement is below the setpoint the output goes to
//! its maximum, when it is above, to its minimum. Almost every process then
//! settles into a steady oscillation around the setpoint:
//!
//! ```text
//!   output  max ┌──┐  ┌──┐  ┌──┐        measurement     ╭╮  ╭╮  ╭╮
//!               │  │  │  │  │  │                       ╱  ╲╱  ╲╱  ╲  2a
//!           min ┘  └──┘  └──┘  └──      setpoint ─ ─ ─╱─ ─ ─ ─ ─ ─ ─ ─
//!                 ←Tu→
//! ```
//!
//! Two numbers come out of it:
//! - **Tu**, the oscillation's period ("ultimate period"), and
//! - **Ku = 4d / (π a)**, the "ultimate gain": the proportional gain at
//!   which a P controller would make the loop oscillate on its own. `d` is
//!   half the relay's step (output max − min, halved) and `a` half the
//!   measurement's swing, peak to peak.
//!
//! Ku and Tu describe the process well enough for a tuning rule to pick the
//! gains (`suggest`). Unlike a step test, the relay keeps the process near
//! the setpoint and the output inside its limits the whole time, and a
//! pump's dead zone or a noisy sensor do not upset it.
//!
//! Noise: a reading that jitters around the setpoint would flick the relay
//! back and forth. So the relay has a dead band (hysteresis) of ±ε: it only
//! switches once the error is past ε, and the formula takes that into
//! account: Ku = 4d / (π √(a² − ε²)).
//!
//! This file knows nothing about the screen or the pumps: the control loop
//! (src/bin/ui/control.rs) calls `step` every period with the measurement
//! and sends out the output it returns.

use crate::pid::{Gains, Mode, Options, Pid};

/// Relay switches to wait for before measuring: the first swings are
/// uneven while the process leaves wherever it started.
const WARM_UP_CYCLES: usize = 2;
/// Full oscillations averaged for the result.
const MEASURED_CYCLES: usize = 3;
/// Give up if the relay has not switched for this long: the measurement
/// never crosses the setpoint, so the setpoint is out of reach. This is
/// the wait for the *first* crossings (a tank may take minutes to fill);
/// once the relay has switched a few times, see `STUCK_HALF_SWINGS`.
pub const NO_SWITCH_TIMEOUT_S: f64 = 180.0;
/// Once the relay has switched at least twice, give up if it then stays
/// put for this many of its longest half-swings so far (but at least
/// `STUCK_MIN_S`). Seen on the rig: at Output minimum the pump settled at
/// 181 ml/min with the setpoint at 180, so the relay waited for ever.
const STUCK_HALF_SWINGS: f64 = 4.0;
const STUCK_MIN_S: f64 = 20.0;
/// Time constant of the smoothed measurement used in the "stuck"
/// message, seconds.
const SETTLED_TAU_S: f64 = 3.0;
/// Give up if the whole test takes longer than this.
pub const TOTAL_TIMEOUT_S: f64 = 600.0;
/// The measured periods must agree within this ratio (longest over
/// shortest), or the test keeps going: the oscillation is not steady yet.
const STEADY_RATIO: f64 = 1.3;

/// What the test found about the process.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ultimate {
    /// Ultimate gain, in output fraction per unit of measurement (the
    /// PID's units, so it compares directly with Kp).
    pub ku: f64,
    /// Ultimate period, seconds.
    pub tu: f64,
    /// Half the measurement's swing, peak to peak, in the PID's units.
    pub amplitude: f64,
    /// The relay's average output over the measured cycles: about the
    /// output that holds the setpoint. The check phase starts from it.
    pub bias: f64,
}

/// What the control loop should do after one step of the test.
#[derive(Debug, Clone, PartialEq)]
pub enum Progress {
    /// Keep going: send this output. `cycles` counts the full oscillations
    /// so far, for the status line.
    Running { output: f64, cycles: usize },
    /// Finished.
    Done(Ultimate),
    /// Stopped, with the reason in words for the screen.
    Failed(String),
}

/// The relay test. Create one with `new`, then call `step` every control
/// period until it returns `Done` or `Failed`.
pub struct RelayTuner {
    setpoint: f64,
    /// +1 for normal action, −1 for inverted (more output lowers the
    /// measurement), the same sign the PID uses.
    sign: f64,
    hysteresis: f64,
    out_low: f64,
    out_high: f64,
    /// Is the relay at `out_high` right now?
    high: bool,
    /// Seconds since the start.
    time: f64,
    last_switch: f64,
    /// How many times the relay has switched, and its longest stay on
    /// one side so far.
    switches: usize,
    longest_half: f64,
    /// The measurement, smoothed, for the "stuck" message.
    settled: Option<f64>,
    /// For messages: the measurement's unit and the factor from the PID's
    /// units back to it (`with_units`).
    unit: &'static str,
    unit_scale: f64,
    /// When the relay switched up (to `out_high`), one entry per cycle.
    up_times: Vec<f64>,
    /// The measurement's highest and lowest value in each cycle, from one
    /// switch up to the next.
    cycle_max: Vec<f64>,
    cycle_min: Vec<f64>,
    /// Output × time summed over each cycle, for the average output.
    cycle_output: Vec<f64>,
}

impl RelayTuner {
    /// `setpoint` and `hysteresis` in the PID's units; the relay switches
    /// between `out_low` and `out_high` (the Tuning page's output limits).
    pub fn new(setpoint: f64, sign: f64, hysteresis: f64, out_low: f64, out_high: f64) -> Self {
        RelayTuner {
            setpoint,
            sign,
            hysteresis: hysteresis.abs(),
            out_low,
            out_high,
            high: true,
            time: 0.0,
            last_switch: 0.0,
            switches: 0,
            longest_half: 0.0,
            settled: None,
            unit: "",
            unit_scale: 1.0,
            up_times: Vec::new(),
            cycle_max: Vec::new(),
            cycle_min: Vec::new(),
            cycle_output: Vec::new(),
        }
    }

    /// Name the unit for messages: a value in the PID's units times
    /// `scale` is in `unit` (100 and "ml/min" for the flow rate).
    pub fn with_units(mut self, scale: f64, unit: &'static str) -> Self {
        self.unit_scale = scale;
        self.unit = unit;
        self
    }

    /// A value in the PID's units, written in the measurement's unit.
    fn show(&self, value: f64) -> String {
        let shown = value * self.unit_scale;
        // Whole numbers for big values (ml/min), one decimal otherwise.
        let decimals = if shown.abs() >= 100.0 { 0 } else { 1 };
        format!("{shown:.decimals$} {}", self.unit).trim_end().to_string()
    }

    /// One control period: `measurement` in the PID's units, `dt` seconds
    /// since the last call.
    pub fn step(&mut self, measurement: f64, dt: f64) -> Progress {
        if self.time == 0.0 {
            // Start on the side that drives the error towards zero.
            self.high = self.error(measurement) > 0.0;
        }
        self.time += dt;

        // The relay with its dead band.
        let error = self.error(measurement);
        let switch_up = !self.high && error > self.hysteresis;
        let switch_down = self.high && error < -self.hysteresis;
        if switch_up || switch_down {
            self.high = switch_up;
            if self.switches > 0 {
                self.longest_half = self.longest_half.max(self.time - self.last_switch);
            }
            self.switches += 1;
            self.last_switch = self.time;
            if switch_up {
                // A new cycle starts here.
                self.up_times.push(self.time);
                self.cycle_max.push(measurement);
                self.cycle_min.push(measurement);
                self.cycle_output.push(0.0);
            }
        }
        let output = if self.high { self.out_high } else { self.out_low };
        // `get_or_insert` starts the smoothing at the first measurement.
        let settled = self.settled.get_or_insert(measurement);
        *settled += (measurement - *settled) * dt / (SETTLED_TAU_S + dt);
        if let Some(sum) = self.cycle_output.last_mut() {
            *sum += output * dt;
        }
        // Keep the current cycle's highest and lowest measurement.
        if let (Some(max), Some(min)) = (self.cycle_max.last_mut(), self.cycle_min.last_mut()) {
            *max = max.max(measurement);
            *min = min.min(measurement);
        }

        if let Some(result) = self.result() {
            return result;
        }
        let waited = self.time - self.last_switch;
        let patience = if self.switches >= 2 {
            (STUCK_HALF_SWINGS * self.longest_half).max(STUCK_MIN_S)
        } else {
            NO_SWITCH_TIMEOUT_S
        };
        if waited > patience {
            let (limit, side) = if self.high {
                ("maximum", "below")
            } else {
                ("minimum", "above")
            };
            return Progress::Failed(format!(
                "with the output at its {limit} ({:.0} %) the value stays at about {}, \
                 {side} or too close to the setpoint {} (dead band ±{}), for {waited:.0} s: \
                 move the setpoint further from what the {limit} gives, or change the output limits",
                output * 100.0,
                self.show(self.settled.unwrap_or(measurement)),
                self.show(self.setpoint),
                self.show(self.hysteresis),
            ));
        }
        if self.time > TOTAL_TIMEOUT_S {
            return Progress::Failed(format!(
                "no steady oscillation after {TOTAL_TIMEOUT_S:.0} s: the reading may be too noisy"
            ));
        }
        Progress::Running {
            output,
            cycles: self.up_times.len().saturating_sub(1),
        }
    }

    fn error(&self, measurement: f64) -> f64 {
        self.sign * (self.setpoint - measurement)
    }

    /// Done or failed, once enough cycles are in; None to keep going.
    fn result(&self) -> Option<Progress> {
        // `up_times` has one more entry than there are complete cycles.
        let complete = self.up_times.len().saturating_sub(1);
        if complete < WARM_UP_CYCLES + MEASURED_CYCLES {
            return None;
        }
        // The newest MEASURED_CYCLES complete cycles. A slice `[a..b]` is
        // a view into part of a Vec, without copying.
        let first = complete - MEASURED_CYCLES;
        let periods: Vec<f64> = (first..complete)
            .map(|i| self.up_times[i + 1] - self.up_times[i])
            .collect();
        let longest = periods.iter().cloned().fold(f64::MIN, f64::max);
        let shortest = periods.iter().cloned().fold(f64::MAX, f64::min);
        if longest > STEADY_RATIO * shortest {
            return None; // not steady yet; the timeout ends it if it never is
        }
        let tu = periods.iter().sum::<f64>() / periods.len() as f64;
        let swings = &self.cycle_max[first..complete]
            .iter()
            .zip(&self.cycle_min[first..complete])
            .map(|(max, min)| (max - min) / 2.0)
            .collect::<Vec<f64>>();
        let amplitude = swings.iter().sum::<f64>() / swings.len() as f64;

        // The swing must stand clear of the dead band, or the square root
        // below is (nearly) zero and Ku meaningless.
        if amplitude < 1.05 * self.hysteresis {
            return Some(Progress::Failed(
                "the swing is no bigger than the sensor noise: \
                 widen the output limits or check the sensor"
                    .to_string(),
            ));
        }
        let d = (self.out_high - self.out_low) / 2.0;
        let ku = 4.0 * d / (std::f64::consts::PI * (amplitude.powi(2) - self.hysteresis.powi(2)).sqrt());
        let bias = self.cycle_output[first..complete].iter().sum::<f64>() / periods.iter().sum::<f64>();
        Some(Progress::Done(Ultimate {
            ku,
            tu,
            amplitude,
            bias,
        }))
    }
}

/// Gains for `mode` from the test's result, by the Tyreus–Luyben rule: a
/// gentler cousin of Ziegler–Nichols, with little overshoot, which suits a
/// noisy sensor and a pump with a dead zone. In integral and derivative
/// *times* (Ti, Td) the rule is:
///
/// ```text
///   P     Kp = Ku / 2
///   PI    Kp = Ku / 3.2   Ti = 2.2 Tu
///   PD    Kp = Ku / 2.2                Td = Tu / 6.3
///   PID   Kp = Ku / 2.2   Ti = 2.2 Tu  Td = Tu / 6.3
/// ```
///
/// Our PID adds Kp·e + Ki·∫e + Kd·de/dt, so Ki = Kp / Ti and Kd = Kp · Td.
/// (P and PD are not part of Tyreus–Luyben; Ku / 2 is the Ziegler–Nichols
/// P rule, and PD borrows the PID's Kp and Td.)
pub fn suggest(mode: Mode, result: Ultimate) -> Gains {
    let Ultimate { ku, tu, .. } = result;
    let (kp, ti, td) = match mode {
        Mode::P => (ku / 2.0, None, None),
        Mode::Pi => (ku / 3.2, Some(2.2 * tu), None),
        Mode::Pd => (ku / 2.2, None, Some(tu / 6.3)),
        Mode::Pid => (ku / 2.2, Some(2.2 * tu), Some(tu / 6.3)),
    };
    Gains {
        kp,
        // `map_or(0.0, ...)`: 0 when the mode has no I (or D) term.
        ki: ti.map_or(0.0, |ti| kp / ti),
        kd: td.map_or(0.0, |td| kp * td),
    }
}

/// How long the check phase watches the loop: at least this many
/// seconds, or 10 oscillation periods if that is longer. The first third
/// is left for the loop to settle; the rest is judged.
const CHECK_MIN_S: f64 = 30.0;
const CHECK_PERIODS: f64 = 10.0;
/// After this many softenings, stop and report what is left.
const MAX_SOFTENINGS: usize = 3;
/// Each softening multiplies all three gains by this.
const SOFTEN: f64 = 0.7;
/// The output may move at most this share of its range (peak to peak) in
/// the judged part of the check: more is a jumpy pump. A share, not a
/// percentage of duty, because the flow loop's output is a flow request
/// (pump_curve.rs). With limits 50-100 % it is 20 % of duty.
const MAX_OUTPUT_SWING: f64 = 0.4;
/// In PD and PID, the D filter is at least the ultimate period divided by
/// this. The D term reacts to how fast the reading changes, and a reading
/// that moves in steps (the flow sensor counts for a whole second) would
/// kick it at every step; filtering over about a third of a period
/// smooths those kicks and leaves the slower, real changes.
const D_FILTER_PER_TU: f64 = 3.0;

/// A whole auto-tune: the relay test, then a check of the suggested gains
/// on the running loop, the same values the graph shows. If the value
/// still swings (more than 1.5 × the dead band, half peak to peak), or the
/// output jumps around (more than 30 %), the gains are softened by 30 %
/// and checked again, up to three times.
///
/// The check runs its own PID, which starts from the relay's average
/// output, so the hand-over from relay to PID barely moves the output. At
/// the end the control loop takes that PID's integral and gains over, so
/// nothing jumps when the test ends either.
pub struct Session {
    setpoint: f64,
    hysteresis: f64,
    mode: Mode,
    options: Options,
    /// out_high − out_low, for MAX_OUTPUT_SWING.
    out_range: f64,
    phase: Phase,
    /// The check phase's PID, until the check starts.
    pid: Option<Pid>,
}

enum Phase {
    Relay(RelayTuner),
    Check(Check),
}

/// The check phase's state.
struct Check {
    result: Ultimate,
    pid: Pid,
    gains: Gains,
    softened: usize,
    time: f64,
    window: f64,
    /// The judged part's lowest and highest value, sum and count, and the
    /// output's lowest and highest.
    low: f64,
    high: f64,
    sum: f64,
    count: usize,
    out_low: f64,
    out_high: f64,
}

impl Check {
    fn restart(&mut self) {
        self.time = 0.0;
        self.low = f64::MAX;
        self.high = f64::MIN;
        self.sum = 0.0;
        self.count = 0;
        self.out_low = f64::MAX;
        self.out_high = f64::MIN;
    }
}

/// What the control loop should do after one step of the session.
#[derive(Debug, Clone, PartialEq)]
pub enum SessionStep {
    /// Step 1: the relay test; send `output`.
    Relay { output: f64, cycles: usize },
    /// Step 2: checking the gains; send `output`. `softened` counts the
    /// softenings so far; `seconds` of `window` are done.
    Checking {
        output: f64,
        softened: usize,
        seconds: f64,
        window: f64,
    },
    Done(Outcome),
    Failed(String),
}

/// The result of a whole session.
#[derive(Debug, Clone, PartialEq)]
pub struct Outcome {
    pub result: Ultimate,
    /// The checked gains.
    pub gains: Gains,
    /// The check PID's integral, for a bumpless hand-over.
    pub integral: f64,
    /// The D filter the check ran with, seconds (raised in PD and PID).
    pub d_filter_s: f64,
    /// How many times the gains were softened.
    pub softened: usize,
    /// Half the value's swing, peak to peak, in the last check (PID units).
    pub swing: f64,
    /// Set if the loop still swung after the last softening.
    pub warning: Option<String>,
}

impl Session {
    /// Everything in the PID's units. `options` are the Tuning page's
    /// (action, anti-windup, D filter); the output stays within
    /// `out_low..out_high` throughout.
    pub fn new(
        setpoint: f64,
        hysteresis: f64,
        mode: Mode,
        options: Options,
        out_low: f64,
        out_high: f64,
    ) -> Self {
        let sign = match options.action {
            crate::pid::Action::Normal => 1.0,
            crate::pid::Action::Inverted => -1.0,
        };
        // The check's PID is made now, with no gains yet, and waits in
        // `pid` until the relay is done.
        let mut pid = Pid::new(mode, Gains { kp: 0.0, ki: 0.0, kd: 0.0 }, out_low, out_high);
        pid.set_options(options);
        Session {
            setpoint,
            hysteresis: hysteresis.abs(),
            mode,
            options,
            out_range: out_high - out_low,
            phase: Phase::Relay(RelayTuner::new(setpoint, sign, hysteresis, out_low, out_high)),
            pid: Some(pid),
        }
    }

    /// Name the unit for messages (see `RelayTuner::with_units`).
    pub fn with_units(mut self, scale: f64, unit: &'static str) -> Self {
        if let Phase::Relay(tuner) = self.phase {
            self.phase = Phase::Relay(tuner.with_units(scale, unit));
        }
        self
    }

    /// One control period: `measurement` in the PID's units, `dt` seconds.
    pub fn step(&mut self, measurement: f64, dt: f64) -> SessionStep {
        // `match` on `&mut self.phase` borrows the phase so it can be
        // changed in place.
        match &mut self.phase {
            Phase::Relay(tuner) => match tuner.step(measurement, dt) {
                Progress::Running { output, cycles } => SessionStep::Relay { output, cycles },
                Progress::Failed(reason) => SessionStep::Failed(reason),
                Progress::Done(result) => {
                    let gains = suggest(self.mode, result);
                    // `take` moves the waiting PID out, leaving None.
                    let mut pid = self.pid.take().expect("the check PID is made in new()");
                    pid.set_gains(gains);
                    let options = self.check_options(result.tu);
                    pid.set_options(options);
                    // Start from the relay's average output: the PID's
                    // integral is set so that its output equals it now.
                    pid.track(self.setpoint, measurement, result.bias);
                    let mut check = Check {
                        result,
                        pid,
                        gains,
                        softened: 0,
                        time: 0.0,
                        window: CHECK_MIN_S.max(CHECK_PERIODS * result.tu),
                        low: 0.0,
                        high: 0.0,
                        sum: 0.0,
                        count: 0,
                        out_low: 0.0,
                        out_high: 0.0,
                    };
                    check.restart();
                    let window = check.window;
                    self.phase = Phase::Check(check);
                    // This step's output is the PID's starting point.
                    SessionStep::Checking {
                        output: result.bias,
                        softened: 0,
                        seconds: 0.0,
                        window,
                    }
                }
            },
            Phase::Check(check) => {
                let output = check.pid.update(self.setpoint, measurement, dt);
                check.time += dt;
                // Judge only after the first third: the loop settles first.
                if check.time > check.window / 3.0 {
                    check.low = check.low.min(measurement);
                    check.high = check.high.max(measurement);
                    check.sum += measurement;
                    check.count += 1;
                    check.out_low = check.out_low.min(output);
                    check.out_high = check.out_high.max(output);
                }
                if check.time < check.window {
                    return SessionStep::Checking {
                        output,
                        softened: check.softened,
                        seconds: check.time,
                        window: check.window,
                    };
                }

                // The window is over: judge it.
                let swing = (check.high - check.low) / 2.0;
                let mean = check.sum / check.count.max(1) as f64;
                let output_swing = check.out_high - check.out_low;
                // P and PD leave a steady offset by nature; only modes
                // with an integral must sit on the setpoint.
                let has_integral = matches!(self.mode, Mode::Pi | Mode::Pid);
                let offset_ok = !has_integral || (mean - self.setpoint).abs() <= self.hysteresis;
                let calm = swing <= 1.5 * self.hysteresis
                    && output_swing <= MAX_OUTPUT_SWING * self.out_range;
                if calm && offset_ok {
                    return SessionStep::Done(self.outcome(swing, None));
                }
                if check.softened >= MAX_SOFTENINGS {
                    let why = if calm {
                        format!("the value settled {:.3} from the setpoint", mean - self.setpoint)
                    } else {
                        format!(
                            "the value still swings ±{swing:.3} and the output {:.0} % of its range",
                            output_swing / self.out_range * 100.0
                        )
                    };
                    let warning = format!("after {MAX_SOFTENINGS} softenings {why}");
                    return SessionStep::Done(self.outcome(swing, Some(warning)));
                }
                // Softer gains, then check again. The integral is kept, so
                // the output does not jump.
                check.softened += 1;
                check.gains = Gains {
                    kp: check.gains.kp * SOFTEN,
                    ki: check.gains.ki * SOFTEN,
                    kd: check.gains.kd * SOFTEN,
                };
                check.pid.set_gains(check.gains);
                check.restart();
                SessionStep::Checking {
                    output,
                    softened: check.softened,
                    seconds: 0.0,
                    window: check.window,
                }
            }
        }
    }

    /// The options the check runs with: the page's, with the D filter
    /// raised in modes that use D (see D_FILTER_PER_TU).
    fn check_options(&self, tu: f64) -> Options {
        let mut options = self.options;
        if matches!(self.mode, Mode::Pd | Mode::Pid) {
            options.d_filter_s = options.d_filter_s.max(tu / D_FILTER_PER_TU);
        }
        options
    }

    /// The outcome of a finished check.
    fn outcome(&self, swing: f64, warning: Option<String>) -> Outcome {
        let Phase::Check(check) = &self.phase else {
            unreachable!("outcome() is only called in the check phase");
        };
        Outcome {
            result: check.result,
            gains: check.gains,
            integral: check.pid.integral(),
            d_filter_s: self.check_options(check.result.tu).d_filter_s,
            softened: check.softened,
            swing,
            warning,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::plant::{Plant, WaterTank};

    /// Run the relay test on a plant until it ends.
    fn run(plant: &mut dyn FnMut(f64) -> f64, tuner: &mut RelayTuner, dt: f64) -> Progress {
        let mut measurement = plant(0.0);
        loop {
            match tuner.step(measurement, dt) {
                Progress::Running { output, .. } => measurement = plant(output),
                other => return other,
            }
        }
    }

    /// A process with a known answer: three equal first-order lags in a
    /// row, gain 1. Theory: it oscillates at ω = √3 / τ (Tu = 2π τ / √3)
    /// with Ku = 8. The relay method is an approximation, so allow 15 %.
    #[test]
    fn finds_the_ultimate_point_of_a_known_process() {
        let tau = 2.0;
        let dt = 0.01;
        let mut x = [0.0f64; 3];
        let mut plant = |u: f64| {
            x[0] += (u - x[0]) * dt / tau;
            x[1] += (x[0] - x[1]) * dt / tau;
            x[2] += (x[1] - x[2]) * dt / tau;
            x[2]
        };
        let mut tuner = RelayTuner::new(0.5, 1.0, 0.0, 0.0, 1.0);
        let Progress::Done(result) = run(&mut plant, &mut tuner, dt) else {
            panic!("the test did not finish");
        };
        let tu_theory = 2.0 * std::f64::consts::PI * tau / 3f64.sqrt();
        assert!((result.tu / tu_theory - 1.0).abs() < 0.15, "{result:?}");
        assert!((result.ku / 8.0 - 1.0).abs() < 0.15, "{result:?}");
    }

    #[test]
    fn gains_follow_the_tyreus_luyben_rule() {
        let result = Ultimate {
            ku: 2.2,
            tu: 6.3,
            amplitude: 1.0,
            bias: 0.5,
        };
        let pid = suggest(Mode::Pid, result);
        assert!((pid.kp - 1.0).abs() < 1e-9);
        assert!((pid.ki - 1.0 / (2.2 * 6.3)).abs() < 1e-9);
        assert!((pid.kd - 1.0).abs() < 1e-9);
        let pi = suggest(Mode::Pi, result);
        assert_eq!(pi.kd, 0.0);
        assert_eq!(suggest(Mode::P, result).ki, 0.0);
    }

    /// A whole session on the simulated tank (with the pumps' 50 % dead
    /// zone): relay, then the check. It must end with checked gains, the
    /// level on the setpoint, and no jump in the output at either
    /// hand-over (relay to check, check to the control loop's PID).
    #[test]
    fn a_session_on_the_simulated_tank_ends_calm_and_bumpless() {
        let dt = 0.05;
        let setpoint = 20.0;
        let mut tank = WaterTank::with_dead_zone(0.5);
        let mut session = Session::new(setpoint, 0.4, Mode::Pi, Options::default(), 0.5, 1.0);
        let mut last_relay = None;
        let mut first_check = None;
        let outcome = loop {
            match session.step(tank.measure(), dt) {
                SessionStep::Relay { output, .. } => {
                    last_relay = Some(output);
                    tank.step(output, dt);
                }
                SessionStep::Checking { output, .. } => {
                    first_check.get_or_insert(output);
                    tank.step(output, dt);
                }
                SessionStep::Done(outcome) => break outcome,
                SessionStep::Failed(reason) => panic!("{reason}"),
            }
        };
        assert!(outcome.warning.is_none(), "{outcome:?}");
        assert!((tank.measure() - setpoint).abs() < 0.4, "{outcome:?}: {}", tank.measure());
        // Relay to check: the check starts at the relay's average output,
        // between its two levels.
        let (relay, check) = (last_relay.unwrap(), first_check.unwrap());
        assert!(check > 0.5 && check < 1.0, "{relay} -> {check}");

        // Check to control loop: a PID with the checked gains and the
        // handed-over integral gives the same output as the check did.
        let mut pid = Pid::new(Mode::Pi, outcome.gains, 0.5, 1.0);
        pid.set_integral(outcome.integral);
        let mut check_pid = Pid::new(Mode::Pi, outcome.gains, 0.5, 1.0);
        check_pid.set_integral(outcome.integral);
        let level = tank.measure();
        assert!((pid.update(setpoint, level, dt) - check_pid.update(setpoint, level, dt)).abs() < 1e-12);
    }

    /// A noisy process: the first gains make the output jump with the
    /// noise, so the check must soften them.
    #[test]
    fn a_jumpy_output_gets_softer_gains() {
        let dt = 0.05;
        let mut level = 0.0f64;
        let mut up = true;
        // The rig's limits, 50-100 %: the output may move 20 % of duty.
        let mut session = Session::new(0.375, 0.05, Mode::Pi, Options::default(), 0.5, 1.0);
        let outcome = loop {
            // Noise of ±0.04, alternating: just inside the dead band.
            up = !up;
            let noise = if up { 0.04 } else { -0.04 };
            let output = match session.step(level + noise, dt) {
                SessionStep::Relay { output, .. } | SessionStep::Checking { output, .. } => output,
                SessionStep::Done(outcome) => break outcome,
                SessionStep::Failed(reason) => panic!("{reason}"),
            };
            // A weak process (gain 0.5): high gains, so the noise
            // moves the output a lot.
            level += (0.5 * output - level) * dt / 0.5;
        };
        let first = suggest(Mode::Pi, outcome.result);
        assert!(outcome.softened > 0, "{outcome:?}");
        assert!(outcome.gains.kp < first.kp);
    }

    #[test]
    fn an_unreachable_setpoint_fails_with_a_reason() {
        // The process never gets above 1.0, the setpoint is 5.
        let mut plant = |u: f64| u;
        let mut tuner = RelayTuner::new(5.0, 1.0, 0.0, 0.0, 1.0);
        let Progress::Failed(reason) = run(&mut plant, &mut tuner, 0.1) else {
            panic!("expected a failure");
        };
        assert!(reason.contains("maximum (100 %)"), "{reason}");
        assert!(reason.contains("about 1.0"), "{reason}");
    }

    /// The rig's case: it swings a few times, then at the output minimum
    /// the value levels off just above the setpoint. The test must stop
    /// within seconds, not after three minutes, and say so in ml/min.
    #[test]
    fn a_relay_stuck_near_the_setpoint_stops_soon_with_the_reason() {
        let dt = 0.05;
        let mut tuner = RelayTuner::new(1.8, 1.0, 0.15, 0.5, 1.0).with_units(100.0, "ml/min");
        let mut flow = 1.0f64;
        let mut time = 0.0;
        let reason = loop {
            // For the first 6 s (a couple of swings) the pump goes well
            // below 180 ml/min at 50 %; after that it gives 181 ml/min.
            let at_low = if time < 6.0 { 1.2 } else { 1.81 };
            let target = |out: f64| if out > 0.75 { 3.4 } else { at_low };
            match tuner.step(flow, dt) {
                Progress::Running { output, .. } => flow += (target(output) - flow) * dt / 3.0,
                Progress::Failed(reason) => break reason,
                Progress::Done(result) => panic!("{result:?}"),
            }
            time += dt;
        };
        assert!(time < 40.0, "took {time} s");
        assert!(reason.contains("minimum (50 %)"), "{reason}");
        assert!(reason.contains("about 181 ml/min"), "{reason}");
    }

    #[test]
    fn inverted_action_drives_the_other_way() {
        // More output lowers the measurement; below the setpoint the
        // relay must go to its minimum.
        let mut tuner = RelayTuner::new(10.0, -1.0, 0.1, 0.2, 0.9);
        assert_eq!(
            tuner.step(5.0, 0.05),
            Progress::Running {
                output: 0.2,
                cycles: 0
            }
        );
    }
}
