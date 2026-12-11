//! The cards on the Sensors page: one per sensor and per output, built
//! from the live state on the sensor and output boards.

use pid_rust_demo::detect::SharedDetected;
use crate::DeviceRow;
use pid_rust_demo::buttons::{self, ButtonStatus};
use pid_rust_demo::estop::{self, Contact, EStop};
use pid_rust_demo::keypad::{self, KeypadStatus};
use pid_rust_demo::outputs::{OutputBoard, OUTPUTS};
use pid_rust_demo::pins::{Device, HEADER};
use pid_rust_demo::sensors::{Health, SensorBoard, SensorInfo, SENSORS};
use slint::{Model, VecModel};

/// Copy new rows into a model, touching only the rows that differ.
///
/// `<T: Clone + PartialEq + 'static>` makes this work for any row type
/// that can be copied and compared, like a C++ template with constraints.
pub fn update_rows<T: Clone + PartialEq + 'static>(model: &VecModel<T>, rows: Vec<T>) {
    // A different number of rows (a network interface appeared): replace
    // the whole list.
    if model.row_count() != rows.len() {
        model.set_vec(rows);
        return;
    }
    for (index, row) in rows.into_iter().enumerate() {
        if model.row_data(index).as_ref() != Some(&row) {
            model.set_row_data(index, row);
        }
    }
}

/// Build the sensor cards from the board's current state.
pub fn sensor_rows(board: &SensorBoard) -> Vec<DeviceRow> {
    // Clone the statuses so the lock is held only for the copy.
    let statuses = board.lock().unwrap().clone();

    // `zip` walks two lists side by side: each sensor's fixed info with
    // its live status.
    SENSORS
        .iter()
        .zip(statuses)
        .map(|(info, status)| {
            let health = status.health(info.stale_after);
            let reading = if health == Health::Ok {
                format_reading(info, &status.values)
            } else {
                String::new()
            };
            let (code, text) = match health {
                Health::Off => (0, "Off".to_string()),
                Health::Starting => (1, "Starting".to_string()),
                Health::Ok => (2, "OK".to_string()),
                Health::Failing(error) => (3, error),
            };
            let role = if info.signals.iter().any(|s| s.controllable) {
                "Can be the controller input"
            } else {
                "Monitoring only"
            };
            DeviceRow {
                name: info.name.into(),
                wiring: info.wiring.into(),
                role: role.into(),
                reading: reading.into(),
                status: text.into(),
                health: code,
                has_switch: true,
                enabled: status.enabled,
                // A tap on the card lights this device on the pin map.
                pins_device: Device::for_sensor(info.id).id(),
                // Set by the screen timer for the flow sensor (source.rs).
                activity: false,
            }
        })
        .collect()
}

/// Build the output cards from the output board.
pub fn output_rows(board: &OutputBoard) -> Vec<DeviceRow> {
    let states = board.lock().unwrap().clone();
    OUTPUTS
        .iter()
        .zip(states)
        .map(|(info, state)| {
            let (code, status, reading) = match (&state.error, state.active) {
                (Some(error), _) => (3, error.clone(), String::new()),
                (None, true) => (
                    2,
                    "Active".to_string(),
                    format!("{:.0} %", state.value * 100.0),
                ),
                (None, false) => (0, "Idle (not selected)".to_string(), String::new()),
            };
            DeviceRow {
                name: info.name.into(),
                wiring: info.wiring.into(),
                role: info.role.into(),
                reading: reading.into(),
                status: status.into(),
                health: code,
                has_switch: false,
                enabled: state.active,
                pins_device: Device::for_output(info.id).id(),
                activity: false,
            }
        })
        .collect()
}

/// The keypad's card: whether scanning works, and the last key pressed
/// (press any key to test the wiring).
pub fn keypad_row(status: &KeypadStatus) -> DeviceRow {
    let state = status.lock().unwrap().clone();
    let (health, text) = match (&state.error, state.running) {
        (Some(error), _) => (3, error.clone()),
        (None, true) => (2, "OK".to_string()),
        (None, false) => (1, "Starting".to_string()),
    };
    let reading = match state.last_key {
        Some((key, at)) => format!("Last key {key}, {:.0} s ago", at.elapsed().as_secs_f64()),
        None if state.running => "Press a key to test".to_string(),
        None => String::new(),
    };
    DeviceRow {
        name: "Keypad 3×4".into(),
        wiring: format!(
            "Rows {}; columns {}",
            line_list(&keypad::ROW_LINES),
            line_list(&keypad::COL_LINES)
        )
        .into(),
        role: "Tap a value, type it, # sets it, * is the point".into(),
        reading: reading.into(),
        status: text.into(),
        health,
        has_switch: false,
        enabled: state.running,
        pins_device: Device::Keypad.id(),
        activity: false,
    }
}

/// The "Detected sensors" card at the top of the Sensors page: what the
/// port watcher (pid_rust_demo::detect) found on its last look.
pub fn detected_row(detected: &SharedDetected) -> DeviceRow {
    let state = detected.lock().unwrap().clone();
    let (health, status) = match (state.ready, state.found.len()) {
        (false, _) => (1, "Looking…".to_string()),
        (true, 0) => (0, "Nothing connected".to_string()),
        (true, 1) => (2, "1 sensor connected".to_string()),
        (true, n) => (2, format!("{n} sensors connected")),
    };
    // Found sensors first, one per line, then the hints in the role line.
    DeviceRow {
        name: "Detected sensors".into(),
        wiring: "Checked every 3 s: EXT1 flow, EXT2 one-wire, EXT3/EXT4 ultrasonic or I²C, and the board's I²C bus".into(),
        role: state.notes.join("\n").into(),
        reading: state.found.join("\n").into(),
        status: status.into(),
        health,
        has_switch: false,
        enabled: true,
        pins_device: Device::External.id(),
        activity: false,
    }
}

/// The panel buttons' card: whether reading works, the last button
/// pressed, and which buttons read high at rest (NO contact or not wired).
pub fn buttons_row(status: &ButtonStatus) -> DeviceRow {
    let state = status.lock().unwrap().clone();
    let (health, text) = match (&state.error, state.running) {
        (Some(error), _) => (3, error.clone()),
        (None, true) => (2, "OK".to_string()),
        (None, false) => (1, "Starting".to_string()),
    };
    let mut lines = Vec::new();
    match state.last {
        Some((button, at)) => lines.push(format!(
            "Last button {}, {:.0} s ago",
            button.name(),
            at.elapsed().as_secs_f64()
        )),
        None if state.running => lines.push("Press a button to test".to_string()),
        None => {}
    }
    if state.running && !state.open_at_rest.is_empty() {
        let names: Vec<&str> = state.open_at_rest.iter().map(|b| b.name()).collect();
        lines.push(format!("Open at rest (NO or loose): {}", names.join(", ")));
    }
    let wiring: Vec<String> = buttons::Button::ALL
        .iter()
        .zip(buttons::LINES)
        .map(|(button, line)| format!("{} {}", button.name(), line_list(&[line])))
        .collect();
    DeviceRow {
        name: "Panel buttons".into(),
        wiring: format!("{}; other leg to GND", wiring.join(", ")).into(),
        role: "Settings: next page. Kp/Ki/Kd: type that gain. Reset: cancel, or starting tuning"
            .into(),
        reading: lines.join("\n").into(),
        status: text.into(),
        health,
        has_switch: false,
        enabled: state.running,
        pins_device: Device::Buttons.id(),
        activity: false,
    }
}

/// "GPIO7, 19, 20 (pins 26, 35, 38)": GPIO names and their header pins.
/// The e-stop sense line's card: ready, pressed, not wired, or why it
/// cannot be read.
pub fn estop_row(estop: &EStop) -> DeviceRow {
    let state = estop.status.lock().unwrap().clone();
    let pressed = estop.is_stopped();
    let (health, text) = match (&state.error, state.armed, pressed) {
        (_, _, true) => (3, "Pressed".to_string()),
        (Some(error), _, false) => (3, error.clone()),
        (None, true, false) => (2, "Ready".to_string()),
        (None, false, false) => (1, "Not wired".to_string()),
    };
    let mut lines = Vec::new();
    if state.error.is_none() && !state.armed && !pressed {
        lines.push("GPIO22 has never read closed: wire the NC contact".to_string());
    }
    if let Some(at) = state.last_press {
        lines.push(format!("Last pressed {:.0} s ago", at.elapsed().as_secs_f64()));
    }
    let contact = match estop::CONTACT {
        Contact::NormallyClosed => "NC",
        Contact::NormallyOpen => "NO",
    };
    DeviceRow {
        name: "E-stop".into(),
        wiring: format!(
            "{} contact {}; other leg to GND",
            contact,
            line_list(&[estop::LINE])
        )
        .into(),
        role: "Pressed: real outputs off, switch to the simulation, warning on screen".into(),
        reading: lines.join("\n").into(),
        status: text.into(),
        health,
        has_switch: false,
        enabled: state.error.is_none(),
        pins_device: Device::EStop.id(),
        activity: false,
    }
}

fn line_list(lines: &[&str]) -> String {
    let numbers: Vec<String> = lines
        .iter()
        .map(|name| match HEADER.iter().find(|p| p.name == *name) {
            Some(pin) => pin.number.to_string(),
            None => "?".to_string(),
        })
        .collect();
    let names: Vec<&str> = lines
        .iter()
        .enumerate()
        // "GPIO7, 19, 20": the prefix only on the first.
        .map(|(i, name)| {
            if i == 0 {
                *name
            } else {
                name.trim_start_matches("GPIO")
            }
        })
        .collect();
    let word = if numbers.len() == 1 { "pin" } else { "pins" };
    format!("{} ({word} {})", names.join(", "), numbers.join(", "))
}

/// "Distance 23.4 cm\nLevel 16.6 cm": one line per signal.
pub fn format_reading(info: &SensorInfo, values: &[f64]) -> String {
    info.signals
        .iter()
        .zip(values)
        // `{value:.prec$}` takes the number of decimals from a variable.
        .map(|(signal, value)| {
            let prec = signal.decimals;
            format!("{} {value:.prec$} {}", signal.name, signal.unit)
                .trim_end()
                .to_string()
        })
        .collect::<Vec<_>>()
        .join("\n")
}

#[cfg(test)]
mod tests {
    use super::*;
    use pid_rust_demo::sensors;

    #[test]
    fn keypad_wiring_names_gpios_and_pins() {
        assert_eq!(
            line_list(&keypad::COL_LINES),
            "GPIO7, 19, 20 (pins 26, 35, 38)"
        );
    }

    #[test]
    fn button_wiring_names_each_gpio_and_pin() {
        assert_eq!(line_list(&["GPIO5"]), "GPIO5 (pin 29)");
    }

    #[test]
    fn reading_has_one_line_per_signal() {
        let dht = &SENSORS[sensors::SensorId::Dht22 as usize];
        let text = format_reading(dht, &[21.44, 40.0]);
        assert_eq!(text, "Temperature 21.4 °C\nHumidity 40.0 %");
    }

    #[test]
    fn counts_have_no_decimals_and_no_trailing_space() {
        let flow = &SENSORS[sensors::SensorId::Flow as usize];
        let text = format_reading(flow, &[1234.4, 0.5, 225.0, 7.5, 0.31]);
        assert_eq!(
            text,
            "Flow 1234 ml/min\nTotal 0.50 l\nPulses 225\nPulse rate 7.5 Hz\nLast pulse 0.3 s ago"
        );
    }
}
