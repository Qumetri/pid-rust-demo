//! WPSE470 water flow sensor (a small Hall-effect turbine; on the rig it
//! reads up to about 350 ml/min, see PULSES_PER_LITRE).
//!
//! Water spins a small turbine with a magnet; a Hall sensor gives one pulse
//! per turn. The pulse rate is proportional to the flow:
//!     flow (l/min) = pulses per second * 60 / PULSES_PER_LITRE
//! The "Flow" signal reports it in ml/min (l/min × 1000), the unit of the
//! flow-rate setpoint on the Control page.
//!
//! Counting: we ask the kernel for an event on every rising edge. Each
//! event carries a sequence number that counts *every* edge the kernel saw,
//! even ones dropped because our buffer was full. So the difference between
//! two sequence numbers is the exact pulse count, at any flow rate.
//!
//! Timing (since 11 December 2026): each event also carries the moment of
//! the edge, to the microsecond. The flow is worked out from the time the
//! newest pulses took (`PulseRate`): 6 pulses in 0.12 s is 50 pulses per
//! second, whenever we happen to look. Counting pulses per second instead
//! gave a reading in steps of one pulse (7 ml/min) that was up to a second
//! old; timing gives about ±2 ml/min, ten times a second, about 0.3 s old.
//!
//! Wiring caution: the sensor needs 4.7–15 V, and its signal wire usually
//! swings up to its supply voltage. Powered from 5 V, the signal must go
//! through a divider (for example 10 kΩ in series, 20 kΩ to GND) before it
//! reaches the Pi's 3.3 V input. Measure the signal voltage first.
//!
//! Is it connected? A GPIO input cannot tell "sensor plugged in, no water"
//! from "nothing plugged in": both give no pulses. So until the first pulse
//! arrives, the driver reports "no pulses yet" instead of a reassuring
//! 0 l/min. Spin the turbine (blow gently through it, or run the pump) and
//! the card turns green. After that, "Last pulse" shows how long ago the
//! turbine last moved, and "Pulses" counts up with every turn.
//!
//! The Pi's internal pull-down keeps the pin at 0 when nothing drives it,
//! so a loose wire reads as "no flow" instead of picking up random noise.

use super::Driver;

pub const FLOW_LINE: &str = "GPIO17";

/// Pulses per litre, **measured on the rig** on 11 December 2026: pump A
/// (the only pump connected) at 100 % filled 280 ml in 48 s (350 ml/min) while the
/// sensor gave a steady 48.4 pulses per second, so
///     48.4 * 60 / 0.35 = about 8300 pulses per litre (0.12 ml per pulse).
/// The sellers' figure, 300 (3.33 ml per pulse), made every reading about
/// 28 times too high. To refine it: note "Pulses" on
/// the Sensors page, pump into a measuring jug, note "Pulses" again, and
/// divide the difference by the litres in the jug.
pub const PULSES_PER_LITRE: f64 = 8300.0;

/// Millilitres in a litre: the flow signal is in ml/min.
pub const ML_PER_LITRE: f64 = 1000.0;

/// The flow is timed over the pulses of the last this-many nanoseconds
/// (0.3 s: at least 6 pulses at the pump's lowest flow, ~150 ml/min).
const WINDOW_NS: u64 = 300_000_000;
/// No pulse for this long means the turbine has stopped: flow 0. Below
/// 2 pulses a second (about 14 ml/min) the turbine does not turn anyway.
const STOPPED_NS: u64 = 500_000_000;

/// The pulse rate from the times of the newest pulses.
///
/// `rate` takes the pulses of the last `WINDOW_NS` before the newest one:
/// n pulses span n − 1 gaps, so the rate is (n − 1) / (newest − oldest).
/// When the pulses slow down or stop, the newest gap is still open and
/// growing; the rate is then never more than 1 / (time since the newest
/// pulse), so the reading falls at once instead of keeping its last value.
#[derive(Debug, Default)]
pub struct PulseRate {
    /// Pulse times, nanoseconds on the monotonic clock, oldest first.
    times: std::collections::VecDeque<u64>,
}

impl PulseRate {
    pub fn push(&mut self, time_ns: u64) {
        self.times.push_back(time_ns);
    }

    /// Pulses per second at `now_ns` (the same clock as the pulses).
    pub fn rate(&mut self, now_ns: u64) -> f64 {
        // Keep the newest pulse and those within a window of it, plus one
        // older pulse for a slow turbine with few pulses in the window.
        while self.times.len() > 2 {
            let newest = *self.times.back().unwrap();
            if newest - self.times[1] > WINDOW_NS {
                self.times.pop_front();
            } else {
                break;
            }
        }
        let Some(&newest) = self.times.back() else {
            return 0.0;
        };
        let since_newest = now_ns.saturating_sub(newest);
        if since_newest > STOPPED_NS || self.times.len() < 2 {
            return 0.0;
        }
        let oldest = self.times[0];
        let gaps = (self.times.len() - 1) as f64;
        let rate = gaps / ((newest - oldest) as f64 * 1e-9);
        // The open gap since the newest pulse caps the rate.
        rate.min(1.0 / (since_newest as f64 * 1e-9).max(1e-9))
    }
}

/// The monotonic clock in nanoseconds: the kernel stamps the pulses with
/// it (gpiocdev's default event clock), so "now" must come from it too.
#[cfg(target_os = "linux")]
fn monotonic_ns() -> u64 {
    // A C struct filled in by the C library; `unsafe` because Rust cannot
    // check what C does with the pointer.
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts) };
    ts.tv_sec as u64 * 1_000_000_000 + ts.tv_nsec as u64
}

/// Pulse count and elapsed time to flow in l/min.
pub fn pulses_to_flow_lpm(pulses: u32, seconds: f64) -> f64 {
    if seconds <= 0.0 {
        return 0.0;
    }
    pulses as f64 / seconds * 60.0 / PULSES_PER_LITRE
}

#[cfg(target_os = "linux")]
pub struct Flow {
    request: gpiocdev::Request,
    /// Sequence number of the last edge counted; the kernel starts at 1.
    last_seqno: u32,
    last_read: std::time::Instant,
    total_pulses: u64,
    /// The newest pulses' times, for the flow.
    timing: PulseRate,
    /// When the newest pulse arrived; `None` until the first one.
    last_pulse: Option<std::time::Instant>,
}

#[cfg(target_os = "linux")]
impl Flow {
    pub fn open() -> Result<Self, String> {
        use gpiocdev::line::{Bias, EdgeDetection};

        let line = gpiocdev::find_named_line(FLOW_LINE).ok_or(format!("{FLOW_LINE} not found"))?;
        let request = gpiocdev::Request::builder()
            .on_chip(&line.chip)
            .with_consumer("pid-ui flow")
            // Room for many edges between reads; the sequence numbers make
            // the count right even if it overflows.
            .with_kernel_event_buffer_size(1024)
            .with_line(line.info.offset)
            .as_input()
            // Hold the pin low when nothing drives it (see the top of
            // this file). The sensor's own pull-up easily overrides it.
            .with_bias(Bias::PullDown)
            .with_edge_detection(EdgeDetection::RisingEdge)
            .request()
            .map_err(|e| format!("cannot use {FLOW_LINE}: {e}"))?;
        Ok(Flow {
            request,
            last_seqno: 0,
            last_read: std::time::Instant::now(),
            total_pulses: 0,
            timing: PulseRate::default(),
            last_pulse: None,
        })
    }
}

#[cfg(target_os = "linux")]
impl Driver for Flow {
    fn read(&mut self) -> Result<Vec<f64>, String> {
        // Take every queued edge: its time goes to the flow timing, and
        // the newest sequence number gives the exact count.
        // Read through gpiocdev's event buffer, which takes many events
        // from the kernel at once. Reading them one at a time with
        // `read_edge_event` returned only one per read on the Pi (seen on
        // 11 December 2026): the count stayed right thanks to the sequence
        // numbers, but the pulse times went missing.
        let mut newest = self.last_seqno;
        let mut events = self.request.new_edge_event_buffer(64);
        while events.has_event().map_err(|e| e.to_string())? {
            let event = events.read_event().map_err(|e| e.to_string())?;
            newest = event.line_seqno;
            self.timing.push(event.timestamp_ns);
        }
        // `wrapping_sub` handles the counter rolling over after 4 billion.
        let pulses = newest.wrapping_sub(self.last_seqno);
        self.last_seqno = newest;

        let now = std::time::Instant::now();
        self.last_read = now;
        let rate = self.timing.rate(monotonic_ns());
        self.total_pulses += pulses as u64;
        if pulses > 0 {
            self.last_pulse = Some(now);
        }

        // Before the first pulse we cannot know a sensor is there at all.
        // `let ... else` runs the `else` block when the pattern does not
        // match, here when `last_pulse` is still `None`.
        let Some(last_pulse) = self.last_pulse else {
            return Err("no pulses yet: spin the turbine to test".to_string());
        };

        // Once the sensor has shown it is there, no pulses is a valid
        // reading (no flow), not an error.
        Ok(vec![
            rate * 60.0 / PULSES_PER_LITRE * ML_PER_LITRE,
            self.total_pulses as f64 / PULSES_PER_LITRE,
            self.total_pulses as f64,
            rate,
            (now - last_pulse).as_secs_f64(),
        ])
    }
}

#[cfg(not(target_os = "linux"))]
pub struct Flow;

#[cfg(not(target_os = "linux"))]
impl Flow {
    pub fn open() -> Result<Self, String> {
        Err("GPIO is only available on the Raspberry Pi".to_string())
    }
}

#[cfg(not(target_os = "linux"))]
impl Driver for Flow {
    fn read(&mut self) -> Result<Vec<f64>, String> {
        Err("GPIO is only available on the Raspberry Pi".to_string())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Pulses every `gap_ms`, `count` of them from 0, as nanoseconds.
    fn pulses(rate: &mut PulseRate, gap_ms: u64, count: u64) -> u64 {
        for i in 0..count {
            rate.push(i * gap_ms * 1_000_000);
        }
        (count - 1) * gap_ms * 1_000_000
    }

    #[test]
    fn steady_pulses_give_their_rate() {
        // 40 pulses a second, looked at 5 ms after the newest one.
        let mut rate = PulseRate::default();
        let newest = pulses(&mut rate, 25, 40);
        assert!((rate.rate(newest + 5_000_000) - 40.0).abs() < 0.01);
        // Only the last 0.3 s count: about 13 pulses kept.
        assert!(rate.times.len() <= 14, "{}", rate.times.len());
    }

    #[test]
    fn the_rate_falls_at_once_when_the_turbine_stops() {
        let mut rate = PulseRate::default();
        let newest = pulses(&mut rate, 25, 40); // 40 Hz, then nothing
        // 0.1 s after the last pulse: at most 10 pulses a second.
        assert!(rate.rate(newest + 100_000_000) <= 10.0 + 1e-9);
        // After 0.5 s: stopped.
        assert_eq!(rate.rate(newest + 600_000_000), 0.0);
        // No pulses at all: 0.
        assert_eq!(PulseRate::default().rate(1_000_000_000), 0.0);
    }

    #[test]
    fn pulse_rate_converts_to_flow() {
        // 8300 pulses per litre: 83 pulses in 0.6 s is 1 l/min.
        assert!((pulses_to_flow_lpm(83, 0.6) - 1.0).abs() < 1e-9);
        assert_eq!(pulses_to_flow_lpm(0, 0.5), 0.0);
        assert_eq!(pulses_to_flow_lpm(10, 0.0), 0.0);
        // The Flow signal's top, 500 ml/min, is 4150 pulses per minute.
        assert!((pulses_to_flow_lpm(4150, 60.0) * ML_PER_LITRE - 500.0).abs() < 1e-9);
    }
}
