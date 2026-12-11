//! Cascade control: two PID loops, one inside the other.
//!
//! ```text
//!   level      +-----------+  flow      +-----------+  PWM
//!   setpoint ->| outer PID |-----------> | inner PID |------> pump A
//!   (cm)       |  (level)  |  setpoint   |  (flow)   |
//!              +-----------+  (l/min)    +-----------+
//!                    ^                         ^
//!                    | ultrasonic level (cm)   | flow sensor (l/min)
//! ```
//!
//! Why two loops? A pump's flow per percent of PWM is not constant: a
//! small pump does not turn at all below 30–50 % (dead zone), and its flow
//! drops when the supply voltage sags, when air gets into the line, or as
//! the head rises. A single level loop notices all of that only after the
//! level has moved, seconds later. The inner loop sees it at once in the
//! flow and corrects it, so the outer loop gets a "pump" that delivers the
//! litres per minute it asks for.
//!
//! Rule of thumb: the inner loop must be several times faster than the
//! outer one. Here the flow sensor reports every second and the tank level
//! changes over tens of seconds, so that holds.
//!
//! Units, chosen so the Tuning page works unchanged:
//! - The outer loop's output is a fraction 0..1 of `max_flow`. Its gains
//!   are therefore in the same units as the single level loop (output
//!   fraction per cm), and the page's mode, Kp, Ki, Kd, action,
//!   anti-windup and D filter tune it.
//! - The inner loop is a PI with its own two gains (fraction of pump
//!   power per l/min). No D: the flow reading is noisy and a D term would
//!   amplify it. The page's output limits limit the pump, that is, the
//!   inner loop.
//!
//! Anti-windup across the two loops: when the pump is already at its
//! limit and still cannot reach the flow setpoint, asking for even more
//! flow is pointless, so the outer integral is held (see `update`).

use crate::pid::{Action, Gains, Mode, Options, Pid};

/// The inner (flow) loop's settings.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct InnerTuning {
    /// Pump power fraction per l/min of flow error.
    pub kp: f64,
    /// Pump power fraction per (l/min × s).
    pub ki: f64,
    /// The flow the outer loop may ask for at most, l/min. The outer
    /// output 0..1 is scaled to 0..`max_flow`.
    pub max_flow: f64,
}

impl Default for InnerTuning {
    /// Gentle values that stay stable even with the real flow sensor's
    /// 0.5 s update period (see docs/PROJECT-NOTES.md, "Cascade").
    fn default() -> Self {
        InnerTuning {
            kp: 0.02,
            ki: 0.1,
            max_flow: 10.0,
        }
    }
}

/// What one cascade step produced.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Step {
    /// The outer loop's request to the inner loop, l/min.
    pub flow_setpoint: f64,
    /// The pump output, 0..1.
    pub output: f64,
}

pub struct Cascade {
    outer: Pid,
    inner: Pid,
    tuning: InnerTuning,
    anti_windup: bool,
    out_min: f64,
    out_max: f64,
}

impl Cascade {
    pub fn new(mode: Mode, gains: Gains, tuning: InnerTuning) -> Self {
        let inner_gains = Gains {
            kp: tuning.kp,
            ki: tuning.ki,
            kd: 0.0,
        };
        Cascade {
            outer: Pid::new(mode, gains, 0.0, 1.0),
            inner: Pid::new(Mode::Pi, inner_gains, 0.0, 1.0),
            tuning,
            anti_windup: true,
            out_min: 0.0,
            out_max: 1.0,
        }
    }

    /// Apply the Tuning page: `mode`, `gains` and `options` go to the
    /// outer loop, `tuning` to the inner one, and the output limits to
    /// the pump.
    pub fn configure(
        &mut self,
        mode: Mode,
        gains: Gains,
        options: Options,
        tuning: InnerTuning,
        out_min: f64,
        out_max: f64,
    ) {
        self.outer.set_mode(mode);
        self.outer.set_gains(gains);
        self.outer.set_options(options);
        self.inner.set_gains(Gains {
            kp: tuning.kp,
            ki: tuning.ki,
            kd: 0.0,
        });
        // More pump power always means more flow, whatever the level
        // loop's action is.
        self.inner.set_options(Options {
            action: Action::Normal,
            anti_windup: options.anti_windup,
            d_filter_s: 0.0,
        });
        if out_min <= out_max {
            self.inner.set_limits(out_min, out_max);
            self.out_min = out_min;
            self.out_max = out_max;
        }
        self.tuning = tuning;
        self.anti_windup = options.anti_windup;
    }

    /// Forget both loops' history (see `Pid::reset`).
    pub fn reset(&mut self) {
        self.outer.reset();
        self.inner.reset();
    }

    fn max_flow(&self) -> f64 {
        // Guard against a zero range, which would divide by zero in `track`.
        self.tuning.max_flow.max(0.1)
    }

    /// One control step: level and flow in, pump output out.
    pub fn update(&mut self, level_setpoint: f64, level: f64, flow: f64, dt: f64) -> Step {
        let integral_before = self.outer.integral();
        let flow_setpoint = self.outer.update(level_setpoint, level, dt) * self.max_flow();
        let output = self.inner.update(flow_setpoint, flow, dt);

        // The pump is pinned at a limit and the flow still falls short of
        // (or exceeds) the request: undo the outer integral's growth in
        // that direction, or it would wind up while nothing can change.
        if self.anti_windup {
            let integral_after = self.outer.integral();
            let pinned_high = output >= self.out_max && flow < flow_setpoint;
            let pinned_low = output <= self.out_min && flow > flow_setpoint;
            if (pinned_high && integral_after > integral_before)
                || (pinned_low && integral_after < integral_before)
            {
                self.outer.set_integral(integral_before);
            }
        }
        Step {
            flow_setpoint,
            output,
        }
    }

    /// Manual mode: the pump runs at `output` set by hand. Both loops
    /// follow along, so switching back to automatic continues from the
    /// same flow and output without a jump (bumpless transfer). The outer
    /// loop takes the measured flow as its output, and the inner loop
    /// sees that same flow as its setpoint.
    pub fn track(&mut self, level_setpoint: f64, level: f64, flow: f64, output: f64) {
        let fraction = (flow / self.max_flow()).clamp(0.0, 1.0);
        self.outer.track(level_setpoint, level, fraction);
        self.inner.track(flow, flow, output);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::plant::{Plant, WaterTank};

    const OUTER: Gains = Gains {
        kp: 0.15,
        ki: 0.03,
        kd: 0.0,
    };
    const DT: f64 = 0.05;

    fn cascade(mode: Mode, gains: Gains) -> Cascade {
        Cascade::new(mode, gains, InnerTuning::default())
    }

    #[test]
    fn the_cascade_brings_the_simulated_tank_to_the_setpoint() {
        let mut tank = WaterTank::new();
        let mut c = cascade(Mode::Pi, OUTER);
        for _ in 0..(120.0 / DT) as usize {
            let step = c.update(20.0, tank.measure(), tank.inflow_lpm(), DT);
            tank.step(step.output, DT);
        }
        let level = tank.measure();
        assert!((level - 20.0).abs() < 0.5, "level {level}");
    }

    /// The point of the inner loop: two pumps of different strength give
    /// the same flow for the same request.
    #[test]
    fn the_inner_loop_hides_the_pump_strength() {
        for litres_per_min_at_full in [18.0, 6.0] {
            // P-only outer loop with a fixed error: a constant request of
            // 0.05 × 10 cm × 10 l/min = 5 l/min.
            let gains = Gains {
                kp: 0.05,
                ki: 0.0,
                kd: 0.0,
            };
            let mut c = cascade(Mode::P, gains);
            let mut flow = 0.0;
            let mut step = c.update(20.0, 10.0, flow, DT);
            for _ in 0..(60.0 / DT) as usize {
                flow = step.output * litres_per_min_at_full;
                step = c.update(20.0, 10.0, flow, DT);
            }
            assert!((step.flow_setpoint - 5.0).abs() < 1e-9);
            assert!(
                (flow - 5.0).abs() < 0.05,
                "pump {litres_per_min_at_full}: {flow}"
            );
        }
    }

    #[test]
    fn the_outer_integral_holds_while_the_pump_is_at_full() {
        // A pump that gives at most 2 l/min, asked for 5 l/min. The outer
        // loop itself is not saturated (P = 0.5), so only the cross-loop
        // rule can stop its integral. A brisk inner loop pins the pump at
        // once.
        let gains = Gains {
            kp: 0.05,
            ki: 0.03,
            kd: 0.0,
        };
        let inner = InnerTuning {
            kp: 0.5,
            ki: 2.0,
            max_flow: 10.0,
        };
        let run = |anti_windup: bool| {
            let mut c = Cascade::new(Mode::Pi, gains, inner);
            let options = Options {
                anti_windup,
                ..Options::default()
            };
            c.configure(Mode::Pi, gains, options, inner, 0.0, 1.0);
            let mut flow = 0.0;
            for _ in 0..2000 {
                let step = c.update(10.0, 0.0, flow, DT);
                flow = step.output * 2.0;
            }
            c.outer.integral()
        };
        // With it, the outer integral stays where it was when the pump
        // reached 100 %; without it, it grows for the whole run.
        assert!(run(true) < 0.05, "held at {}", run(true));
        assert!(run(false) > 10.0, "wound up to {}", run(false));
    }

    #[test]
    fn manual_to_automatic_is_bumpless() {
        let mut c = cascade(Mode::Pi, OUTER);
        // By hand: 40 % gives 4 l/min, the level is 5 cm low.
        for _ in 0..10 {
            c.track(20.0, 15.0, 4.0, 0.4);
        }
        let step = c.update(20.0, 15.0, 4.0, DT);
        assert!(
            (step.output - 0.4).abs() < 0.02,
            "jumped to {}",
            step.output
        );
    }
}
