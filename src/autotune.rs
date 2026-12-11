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

use crate::pid::{Gains, Mode};

/// Relay switches to wait for before measuring: the first swings are
/// uneven while the process leaves wherever it started.
const WARM_UP_CYCLES: usize = 2;
/// Full oscillations averaged for the result.
const MEASURED_CYCLES: usize = 3;
/// Give up if the relay has not switched for this long: the measurement
/// never crosses the setpoint, so the setpoint is out of reach.
pub const NO_SWITCH_TIMEOUT_S: f64 = 180.0;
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
    /// When the relay switched up (to `out_high`), one entry per cycle.
    up_times: Vec<f64>,
    /// The measurement's highest and lowest value in each cycle, from one
    /// switch up to the next.
    cycle_max: Vec<f64>,
    cycle_min: Vec<f64>,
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
            up_times: Vec::new(),
            cycle_max: Vec::new(),
            cycle_min: Vec::new(),
        }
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
            self.last_switch = self.time;
            if switch_up {
                // A new cycle starts here.
                self.up_times.push(self.time);
                self.cycle_max.push(measurement);
                self.cycle_min.push(measurement);
            }
        }
        // Keep the current cycle's highest and lowest measurement.
        if let (Some(max), Some(min)) = (self.cycle_max.last_mut(), self.cycle_min.last_mut()) {
            *max = max.max(measurement);
            *min = min.min(measurement);
        }

        if let Some(result) = self.result() {
            return result;
        }
        if self.time - self.last_switch > NO_SWITCH_TIMEOUT_S {
            return Progress::Failed(format!(
                "the value did not cross the setpoint for {NO_SWITCH_TIMEOUT_S:.0} s: \
                 pick a setpoint the output limits can reach from both sides"
            ));
        }
        if self.time > TOTAL_TIMEOUT_S {
            return Progress::Failed(format!(
                "no steady oscillation after {TOTAL_TIMEOUT_S:.0} s: the reading may be too noisy"
            ));
        }
        Progress::Running {
            output: if self.high { self.out_high } else { self.out_low },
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
        Some(Progress::Done(Ultimate { ku, tu, amplitude }))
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pid::{Options, Pid};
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
        };
        let pid = suggest(Mode::Pid, result);
        assert!((pid.kp - 1.0).abs() < 1e-9);
        assert!((pid.ki - 1.0 / (2.2 * 6.3)).abs() < 1e-9);
        assert!((pid.kd - 1.0).abs() < 1e-9);
        let pi = suggest(Mode::Pi, result);
        assert_eq!(pi.kd, 0.0);
        assert_eq!(suggest(Mode::P, result).ki, 0.0);
    }

    /// End to end on the simulated tank (with the pumps' 50 % dead zone):
    /// tune, then the suggested PI gains must bring the level to the
    /// setpoint and hold it.
    #[test]
    fn tuned_gains_control_the_simulated_tank() {
        let dt = 0.05;
        let setpoint = 20.0;
        let mut tank = WaterTank::with_dead_zone(0.5);
        let mut plant = |u: f64| {
            tank.step(u, dt);
            tank.measure()
        };
        let mut tuner = RelayTuner::new(setpoint, 1.0, 0.4, 0.5, 1.0);
        let Progress::Done(result) = run(&mut plant, &mut tuner, dt) else {
            panic!("the test did not finish");
        };
        let gains = suggest(Mode::Pi, result);

        let mut tank = WaterTank::with_dead_zone(0.5);
        let mut pid = Pid::new(Mode::Pi, gains, 0.5, 1.0);
        pid.set_options(Options::default());
        for _ in 0..(120.0 / dt) as usize {
            let output = pid.update(setpoint, tank.measure(), dt);
            tank.step(output, dt);
        }
        assert!((tank.measure() - setpoint).abs() < 0.5, "{result:?} {gains:?}: {}", tank.measure());
    }

    #[test]
    fn an_unreachable_setpoint_fails_with_a_reason() {
        // The process never gets above 1.0, the setpoint is 5.
        let mut plant = |u: f64| u;
        let mut tuner = RelayTuner::new(5.0, 1.0, 0.0, 0.0, 1.0);
        let Progress::Failed(reason) = run(&mut plant, &mut tuner, 0.1) else {
            panic!("expected a failure");
        };
        assert!(reason.contains("did not cross the setpoint"), "{reason}");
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
