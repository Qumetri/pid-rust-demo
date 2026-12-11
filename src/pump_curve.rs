//! Pump A's curve: how much water it moves at each PWM duty.
//!
//! The pump is far from linear. Measured on 11 December 2026, one percent
//! more duty added 6 ml/min near 50 %, but only 3 ml/min near 75 %. A PID
//! tuned at one flow is then too weak or too strong at another, which is
//! why the flow loop needed re-tuning for every setpoint.
//!
//! The fix is to let the flow loop ask for a *flow*, and turn that into a
//! duty with this curve (`duty_for`). To the PID the pump then looks
//! linear: asking for 10 ml/min more gives about 10 ml/min more, anywhere
//! on the curve, so one tuning fits every setpoint. The PID's integral
//! still corrects whatever the curve gets wrong (a warm pump, air in the
//! line), so the curve only needs to be roughly right.
//!
//! ```text
//!   ml/min                        duty
//!   350 ┤          ╭──●          100 % ┤             ╭
//!       │      ●───╯                   │         ╭───╯
//!   250 ┤   ●──╯          duty_for     │     ╭───╯
//!       │ ●╯              ────────>     │  ╭──╯
//!   150 ┤●                          50 % ┤──╯
//!       └┬────────────┬─ duty            └┬─────────┬─ ml/min
//!       50 %        100 %                150       350
//! ```
//!
//! The Tuning page's **Measure pump curve** runs the pump at six duties
//! from Output maximum down to Output minimum and records the flow at each
//! (control.rs); the result is saved in `~/.config/pid-ui/pump-curve.txt`.

/// How many points the curve has.
pub const POINTS: usize = 6;

/// (duty 0..1, flow in ml/min) pairs, in order of rising duty.
///
/// A fixed-size array rather than a Vec, so the curve is `Copy`: the
/// control thread takes its own copy every step, like the settings.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PumpCurve {
    pub points: [(f64, f64); POINTS],
}

impl Default for PumpCurve {
    /// Pump A as measured on 11 December 2026 (an 8 s sweep, 8300 pulses
    /// per litre, 7 V supply). Used until the curve is measured on the
    /// Tuning page.
    fn default() -> Self {
        PumpCurve {
            points: [
                (0.5, 152.0),
                (0.6, 212.0),
                (0.7, 249.0),
                (0.8, 280.0),
                (0.9, 286.0),
                (1.0, 343.0),
            ],
        }
    }
}

impl PumpCurve {
    /// Build a curve from measured points, made usable for `duty_for`:
    /// sorted by duty, and the flow never falling as the duty rises (a
    /// measured dip, from noise or a sputtering pump, is flattened).
    pub fn from_points(mut points: [(f64, f64); POINTS]) -> Self {
        // `sort_by` with `total_cmp`: floats have no plain ordering in
        // Rust (NaN), so the comparison is spelled out.
        points.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut highest = 0.0f64;
        for point in &mut points {
            highest = highest.max(point.1.max(0.0));
            point.1 = highest;
        }
        PumpCurve { points }
    }

    /// The flow at `duty`: straight lines between the points, nothing
    /// below the first point (the pump stands still), and the last
    /// point's flow above the last.
    pub fn flow_at(&self, duty: f64) -> f64 {
        let first = self.points[0];
        if duty < first.0 {
            return 0.0;
        }
        for pair in self.points.windows(2) {
            let ((d0, f0), (d1, f1)) = (pair[0], pair[1]);
            if duty <= d1 {
                return f0 + (f1 - f0) * (duty - d0) / (d1 - d0);
            }
        }
        self.points[POINTS - 1].1
    }

    /// The duty that gives `flow`: the curve read backwards. Nothing
    /// asked for gives 0 (pump off); a flow below the first point gives
    /// the first point's duty (the pump cannot go slower), and the curve's
    /// top flow or more gives the last duty, full power. (Where the curve
    /// is flat at the top, as measured on 11 December with 90 % and 100 %
    /// both at 288 ml/min, the first duty to reach the top would be 90 %;
    /// but a pump that has weakened since may still give more at 100 %.)
    pub fn duty_for(&self, flow: f64) -> f64 {
        if flow <= 0.0 {
            return 0.0;
        }
        let first = self.points[0];
        if flow <= first.1 {
            return first.0;
        }
        let last = self.points[POINTS - 1];
        if flow >= last.1 {
            return last.0;
        }
        for pair in self.points.windows(2) {
            let ((d0, f0), (d1, f1)) = (pair[0], pair[1]);
            // Skip flat stretches: no duty in them changes the flow.
            if flow <= f1 && f1 > f0 {
                return d0 + (d1 - d0) * (flow - f0) / (f1 - f0);
            }
        }
        self.points[POINTS - 1].0
    }

    /// One line for the screen: "50 % 152 · 60 % 212 · … ml/min".
    pub fn describe(&self) -> String {
        let parts: Vec<String> = self
            .points
            .iter()
            .map(|(duty, flow)| format!("{:.0} % {:.0}", duty * 100.0, flow))
            .collect();
        format!("{} ml/min", parts.join(" · "))
    }

    /// The file's text: a comment, then one "duty flow" line per point.
    pub fn to_text(&self) -> String {
        let mut text = String::from(
            "# Pump A's curve, measured on the Tuning page: duty (0..1) and flow (ml/min).\n",
        );
        for (duty, flow) in self.points {
            text.push_str(&format!("{duty:.3} {flow:.1}\n"));
        }
        text
    }

    /// Read the file's text back; None unless it has exactly `POINTS`
    /// good lines (a broken file means: use the built-in curve).
    pub fn from_text(text: &str) -> Option<Self> {
        let rows: Vec<(f64, f64)> = text
            .lines()
            .map(str::trim)
            .filter(|line| !line.is_empty() && !line.starts_with('#'))
            .map(|line| {
                let mut numbers = line.split_whitespace().map(str::parse::<f64>);
                match (numbers.next(), numbers.next()) {
                    (Some(Ok(duty)), Some(Ok(flow))) => Some((duty, flow)),
                    _ => None,
                }
            })
            // `collect` into Option<Vec<_>>: None if any line was bad.
            .collect::<Option<Vec<_>>>()?;
        // `try_into` turns the Vec into a fixed-size array, if the length
        // is right.
        let points: [(f64, f64); POINTS] = rows.try_into().ok()?;
        Some(PumpCurve::from_points(points))
    }
}

/// Seconds at each duty of the sweep, and how many of the last of them
/// are averaged (the flow needs a moment to follow a new duty).
pub const SWEEP_STEP_S: f64 = 5.0;
pub const SWEEP_AVERAGE_S: f64 = 2.0;

/// Measuring the curve: hold `POINTS` duties from `out_max` down to
/// `out_min`, `SWEEP_STEP_S` each, and average the flow at the end of
/// each. Top down, because a pump started at a low duty may not get going.
pub struct CurveSweep {
    duties: [f64; POINTS],
    step: usize,
    time: f64,
    sum: f64,
    count: usize,
    points: [(f64, f64); POINTS],
}

/// What the control loop should do after one step of the sweep.
#[derive(Debug, Clone, PartialEq)]
pub enum SweepStep {
    /// Drive the pump at `duty`; `step` (from 1) of `POINTS`.
    Drive { duty: f64, step: usize },
    Done(PumpCurve),
    Failed(String),
}

impl CurveSweep {
    pub fn new(out_min: f64, out_max: f64) -> Self {
        // `from_fn` builds the array from its index: evenly spaced, top
        // first.
        let duties = std::array::from_fn(|i| out_max - (out_max - out_min) * i as f64 / (POINTS - 1) as f64);
        CurveSweep {
            duties,
            step: 0,
            time: 0.0,
            sum: 0.0,
            count: 0,
            points: [(0.0, 0.0); POINTS],
        }
    }

    /// One control period with the flow reading (ml/min), `dt` seconds.
    pub fn step(&mut self, flow: f64, dt: f64) -> SweepStep {
        self.time += dt;
        if self.time > SWEEP_STEP_S - SWEEP_AVERAGE_S {
            self.sum += flow;
            self.count += 1;
        }
        if self.time >= SWEEP_STEP_S {
            let average = self.sum / self.count.max(1) as f64;
            self.points[self.step] = (self.duties[self.step], average);
            self.step += 1;
            self.time = 0.0;
            self.sum = 0.0;
            self.count = 0;
            if self.step == POINTS {
                let curve = PumpCurve::from_points(self.points);
                // A pump that never moved gives a useless curve.
                if curve.points[POINTS - 1].1 < 1.0 {
                    return SweepStep::Failed("no flow at Output maximum: is the pump connected?".into());
                }
                return SweepStep::Done(curve);
            }
        }
        SweepStep::Drive {
            duty: self.duties[self.step],
            step: self.step + 1,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn duty_for_reads_the_curve_backwards() {
        let curve = PumpCurve::default();
        for duty in [0.5, 0.55, 0.64, 0.8, 0.97, 1.0] {
            let back = curve.duty_for(curve.flow_at(duty));
            assert!((back - duty).abs() < 1e-9, "{duty} -> {back}");
        }
        assert_eq!(curve.duty_for(0.0), 0.0);
        assert_eq!(curve.duty_for(100.0), 0.5); // slower than it can go
        assert_eq!(curve.duty_for(500.0), 1.0); // faster than it can go
        assert_eq!(curve.flow_at(0.3), 0.0);
    }

    #[test]
    fn a_measured_dip_is_flattened() {
        let curve = PumpCurve::from_points([
            (1.0, 340.0),
            (0.5, 150.0),
            (0.6, 210.0),
            (0.7, 200.0), // a dip: noise or sputter
            (0.8, 280.0),
            (0.9, 290.0),
        ]);
        assert_eq!(curve.points[0].0, 0.5);
        assert_eq!(curve.points[2].1, 210.0);
        // 210 ml/min is first reached at 60 %.
        assert!((curve.duty_for(210.0) - 0.6).abs() < 1e-9);
        // A flat top: its flow asks for full power, not the first duty
        // that reached it.
        let flat = PumpCurve::from_points([
            (0.5, 159.0),
            (0.6, 208.0),
            (0.7, 240.0),
            (0.8, 265.0),
            (0.9, 288.0),
            (1.0, 288.0),
        ]);
        assert_eq!(flat.duty_for(288.0), 1.0);
    }

    #[test]
    fn a_sweep_measures_the_curve_top_down() {
        let pump = PumpCurve::default();
        let mut sweep = CurveSweep::new(0.5, 1.0);
        let dt = 0.05;
        let mut flow = 0.0;
        let mut first_duty = None;
        let curve = loop {
            match sweep.step(flow, dt) {
                SweepStep::Drive { duty, .. } => {
                    first_duty.get_or_insert(duty);
                    // The water follows the duty within about 0.3 s.
                    flow += (pump.flow_at(duty) - flow) * dt / 0.3;
                }
                SweepStep::Done(curve) => break curve,
                SweepStep::Failed(reason) => panic!("{reason}"),
            }
        };
        assert_eq!(first_duty, Some(1.0));
        for ((d0, f0), (d1, f1)) in curve.points.iter().zip(pump.points) {
            assert!((d0 - d1).abs() < 1e-9 && (f0 - f1).abs() < 1.0, "{curve:?}");
        }
    }

    #[test]
    fn the_file_reads_back() {
        let curve = PumpCurve::default();
        assert_eq!(PumpCurve::from_text(&curve.to_text()), Some(curve));
        assert_eq!(PumpCurve::from_text("0.5 150\nnonsense\n"), None);
    }
}
