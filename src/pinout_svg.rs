//! Draws the pin plan pictures from the pin tables in pins.rs, so the
//! docs can never drift from the code:
//!   docs/images/pinout.svg            today's wiring (`HEADER`)
//!   docs/images/pinout-suggested.svg  the suggested plan with the external
//!                                     sensor port (`SUGGESTED`)
//!
//! The test at the bottom fails when a file is out of date. After any
//! change to a pin table, regenerate them with:
//!
//!   UPDATE_PINOUT=1 cargo test --lib pinout
//!
//! and commit the new SVG together with the change.

use crate::pins::{Device, Layout, Pin, PinKind};
use std::fmt::Write;

const WIDTH: f64 = 1000.0;
const ROW_TOP: f64 = 90.0;
const ROW_STEP: f64 = 30.0;
const CENTRE: f64 = WIDTH / 2.0;

/// How a pin is drawn: label background, label text colour, and the
/// colour of the description next to it.
struct Style {
    fill: &'static str,
    label: &'static str,
    text: &'static str,
}

const INK: &str = "#24292e";
const MUTED: &str = "#586069";

const PORT: &str = "#b07d00";

/// The legend, in order: (fill, text).
const LEGEND: [(&str, &str); 11] = [
    ("#d73a49", "5 V power"),
    ("#e36209", "3.3 V power"),
    ("#24292e", "Ground"),
    ("#0366d6", "I2C bus"),
    ("#22863a", "Sensor (driver)"),
    ("#6f42c1", "Pump PWM (driver)"),
    ("#1b7c83", "Keypad and buttons (driver)"),
    (PORT, "External sensor port"),
    ("#959da5", "Planned (no code yet)"),
    ("#e1e4e8", "Reserved"),
    ("#ffffff", "Spare"),
];

fn style(pin: &Pin) -> Style {
    let solid = |fill| Style {
        fill,
        label: "#fff",
        text: INK,
    };
    let has = |device: Device| pin.devices.contains(&device);
    match pin.kind {
        PinKind::Power5v => solid("#d73a49"),
        PinKind::Power3v3 => solid("#e36209"),
        PinKind::Ground => solid("#24292e"),
        PinKind::Reserved => Style {
            fill: "#e1e4e8",
            label: INK,
            text: MUTED,
        },
        PinKind::Free => Style {
            fill: "#ffffff",
            label: MUTED,
            text: MUTED,
        },
        PinKind::Signal if pin.planned => solid("#959da5"),
        PinKind::Signal if has(Device::External) => solid(PORT),
        PinKind::Signal if has(Device::I2c) => solid("#0366d6"),
        PinKind::Signal if has(Device::PumpA) || has(Device::PumpB) => solid("#6f42c1"),
        PinKind::Signal if has(Device::Keypad) || has(Device::Buttons) => solid("#1b7c83"),
        PinKind::Signal => solid("#22863a"),
    }
}

/// The short name in the pin's box.
fn label(pin: &Pin) -> &'static str {
    match pin.name {
        "3V3" => "3.3 V",
        "5V" => "5 V",
        name => name,
    }
}

fn escape(text: &str) -> String {
    text.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
}

/// One pin: the numbered pad on the header, its coloured name box, and
/// what it is used for. Odd pins are drawn on the left, even on the right.
fn draw_pin(svg: &mut String, pin: &Pin) {
    let row = f64::from((pin.number - 1) / 2);
    let y = ROW_TOP + row * ROW_STEP;
    let left = pin.number % 2 == 1;
    let pad_x = if left { CENTRE - 16.0 } else { CENTRE + 16.0 };
    let s = style(pin);

    // Pin 1 has a square pad, as on the board.
    if pin.number == 1 {
        let _ = writeln!(
            svg,
            r##"<rect x="{:.1}" y="{:.0}" width="18" height="18" fill="#d4af37"/>"##,
            pad_x - 9.0,
            y - 9.0
        );
    } else {
        let _ = writeln!(
            svg,
            r##"<circle cx="{pad_x:.1}" cy="{y:.0}" r="9" fill="#d4af37"/>"##
        );
    }
    let _ = writeln!(
        svg,
        r#"<text x="{pad_x:.1}" y="{:.0}" text-anchor="middle" font-size="10" font-weight="bold" fill="{INK}">{}</text>"#,
        y + 4.0,
        pin.number
    );

    let box_x = if left { CENTRE - 120.0 } else { CENTRE + 46.0 };
    let _ = writeln!(
        svg,
        r##"<rect x="{box_x:.1}" y="{:.0}" width="74" height="22" rx="4" fill="{}" stroke="#d1d5da"/>"##,
        y - 11.0,
        s.fill
    );
    let _ = writeln!(
        svg,
        r#"<text x="{:.1}" y="{:.0}" text-anchor="middle" font-size="12" font-weight="bold" fill="{}">{}</text>"#,
        box_x + 37.0,
        y + 5.0,
        s.label,
        label(pin)
    );
    if !pin.role.is_empty() {
        let (x, anchor) = if left {
            (CENTRE - 130.0, "end")
        } else {
            (CENTRE + 130.0, "start")
        };
        let _ = writeln!(
            svg,
            r#"<text x="{x:.1}" y="{:.0}" text-anchor="{anchor}" font-size="13" fill="{}">{}</text>"#,
            y + 5.0,
            s.text,
            escape(pin.role)
        );
    }
}

/// Where each plan's picture is saved, relative to the repository.
pub fn file(layout: Layout) -> &'static str {
    match layout {
        Layout::Current => "docs/images/pinout.svg",
        Layout::Suggested => "docs/images/pinout-suggested.svg",
    }
}

/// The whole picture as SVG text.
pub fn render(layout: Layout) -> String {
    let header_bottom = ROW_TOP + 19.0 * ROW_STEP + 18.0;
    let legend_top = header_bottom + 30.0;
    // The port colour only means something in the suggested plan.
    let legend: Vec<(&str, &str)> = LEGEND
        .iter()
        .copied()
        .filter(|(fill, _)| layout == Layout::Suggested || *fill != PORT)
        .collect();
    let legend_rows = legend.len().div_ceil(5) as f64;
    let notes_top = legend_top + legend_rows * 30.0 + 30.0;
    let (title, mut notes) = match layout {
        Layout::Current => (
            "Raspberry Pi 4 header: PID controller pin plan (current)",
            vec![
                "VMA409 IN1/IN3 are wired high and IN2/IN4 to GND (pumps run one way). The pumps and VMA409 have their own supply with a common GND.",
                "Keypad (3×4): columns are driven low one at a time, rows are read with pull-ups. Buttons: one leg to the GPIO, the other to GND (NO or NC).",
            ],
        ),
        Layout::Suggested => (
            "Raspberry Pi 4 header: suggested plan with an external sensor port",
            vec![
                "External port: EXT1–EXT4 through a 4-channel level shifter (LV 3.3 V, HV 5 V) to one socket with 5 V and GND. The pins never change.",
                "EXT1 pulses (flow), EXT2 one-wire (DHT-22, DS18B20), EXT3/EXT4 Trig/Echo (ultrasonic): the same GPIOs as today, plus GPIO27.",
                "The software would probe the port to find which sensor is plugged in (not written yet). Everything else is as in the current plan.",
            ],
        ),
    };
    notes.push("Drawn from src/pins.rs by src/pinout_svg.rs. Regenerate: UPDATE_PINOUT=1 cargo test --lib pinout");
    let height = notes_top + notes.len() as f64 * 20.0 + 10.0;

    let mut svg = String::new();
    let _ = writeln!(
        svg,
        r#"<svg xmlns="http://www.w3.org/2000/svg" width="{WIDTH:.0}" height="{height:.0}" viewBox="0 0 {WIDTH:.0} {height:.0}" font-family="Helvetica, Arial, sans-serif">"#
    );
    let _ = writeln!(
        svg,
        r##"<rect width="{WIDTH:.0}" height="{height:.0}" fill="#ffffff"/>"##
    );
    let _ = writeln!(
        svg,
        r#"<text x="{CENTRE:.1}" y="38" text-anchor="middle" font-size="22" font-weight="bold" fill="{INK}">{title}</text>"#
    );
    let _ = writeln!(
        svg,
        r#"<text x="{CENTRE:.1}" y="62" text-anchor="middle" font-size="13" fill="{MUTED}">Pin 1 is at the end of the header farthest from the USB ports (square pad underneath). GPIO pins take 3.3 V at most.</text>"#
    );
    let _ = writeln!(
        svg,
        r##"<rect x="{:.1}" y="{:.0}" width="68" height="{:.0}" rx="6" fill="#2f363d"/>"##,
        CENTRE - 34.0,
        ROW_TOP - 18.0,
        header_bottom - ROW_TOP + 18.0
    );
    for pin in layout.pins() {
        draw_pin(&mut svg, pin);
    }

    for (i, (fill, text)) in legend.iter().enumerate() {
        let x = 40.0 + (i % 5) as f64 * 190.0;
        let y = legend_top + (i / 5) as f64 * 30.0;
        let _ = writeln!(
            svg,
            r##"<rect x="{x:.0}" y="{y:.0}" width="18" height="18" rx="3" fill="{fill}" stroke="#d1d5da"/>"##
        );
        let _ = writeln!(
            svg,
            r#"<text x="{:.0}" y="{:.0}" font-size="13" fill="{INK}">{text}</text>"#,
            x + 26.0,
            y + 14.0
        );
    }
    for (i, note) in notes.iter().enumerate() {
        let _ = writeln!(
            svg,
            r#"<text x="40" y="{:.0}" font-size="12" fill="{MUTED}">{}</text>"#,
            notes_top + i as f64 * 20.0,
            escape(note)
        );
    }
    svg.push_str("</svg>\n");
    svg
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Fails when a picture does not match its pin table.
    /// `UPDATE_PINOUT=1` rewrites the files instead.
    #[test]
    fn pinout_svgs_match_the_pin_tables() {
        for layout in [Layout::Current, Layout::Suggested] {
            let path = format!("{}/{}", env!("CARGO_MANIFEST_DIR"), file(layout));
            let fresh = render(layout);
            if std::env::var_os("UPDATE_PINOUT").is_some() {
                std::fs::write(&path, &fresh).expect("write the SVG");
                continue;
            }
            let saved = std::fs::read_to_string(&path).unwrap_or_default();
            assert!(
                saved == fresh,
                "{} is out of date: run UPDATE_PINOUT=1 cargo test --lib pinout",
                file(layout)
            );
        }
    }

    #[test]
    fn every_pin_is_drawn() {
        for layout in [Layout::Current, Layout::Suggested] {
            let svg = render(layout);
            for pin in layout.pins() {
                let number = format!(">{}</text>", pin.number);
                assert!(svg.contains(&number), "pin {}", pin.number);
            }
        }
    }
}
