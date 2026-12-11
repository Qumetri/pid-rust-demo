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
            last_pulse: None,
        })
    }
}

#[cfg(target_os = "linux")]
impl Driver for Flow {
    fn read(&mut self) -> Result<Vec<f64>, String> {
        // Take every queued edge; only the newest sequence number matters.
        let mut newest = self.last_seqno;
        while self.request.has_edge_event().map_err(|e| e.to_string())? {
            let event = self.request.read_edge_event().map_err(|e| e.to_string())?;
            newest = event.line_seqno;
        }
        // `wrapping_sub` handles the counter rolling over after 4 billion.
        let pulses = newest.wrapping_sub(self.last_seqno);
        self.last_seqno = newest;

        let now = std::time::Instant::now();
        let seconds = (now - self.last_read).as_secs_f64();
        self.last_read = now;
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
            pulses_to_flow_lpm(pulses, seconds) * ML_PER_LITRE,
            self.total_pulses as f64 / PULSES_PER_LITRE,
            self.total_pulses as f64,
            if seconds > 0.0 { pulses as f64 / seconds } else { 0.0 },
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
