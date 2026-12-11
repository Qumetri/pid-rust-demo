//! Draws the VMA409 (L298N) motor driver board and what each of its
//! terminals connects to, in the style of the Pi header picture
//! (pinout_svg.rs):
//!   docs/images/vma409.svg
//!
//! The terminal table below is the single source; the full explanation is
//! in docs/IO-MAP.md "VMA409 motor driver". As with the pin pictures, the
//! test at the bottom fails when the file is out of date. Regenerate both
//! kinds of picture with:
//!
//!   UPDATE_PINOUT=1 cargo test --lib svg

use std::fmt::Write;

/// What a terminal carries, which decides its colour.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// The separate pump supply, 7–12 V.
    Supply,
    Ground,
    /// Tied to the Pi's 3.3 V: a fixed "high".
    High,
    /// A PWM signal from the Pi.
    Pwm,
    /// To a pump.
    Motor,
    /// Leave unconnected.
    Unused,
}

/// Where a terminal is on the board.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Block {
    /// The blue screw terminals for pump A.
    MotorA,
    /// The blue 3-screw power terminal.
    Power,
    MotorB,
    /// The black signal header (ENA, IN1–IN4, ENB) and its GND pin.
    Header,
}

pub struct Terminal {
    pub name: &'static str,
    pub block: Block,
    pub kind: Kind,
    /// What to connect it to.
    pub connect: &'static str,
    /// Pi header pin it goes to, if any (checked against pins.rs).
    pub pi_pin: Option<u8>,
}

const fn t(
    name: &'static str,
    block: Block,
    kind: Kind,
    connect: &'static str,
    pi_pin: Option<u8>,
) -> Terminal {
    Terminal {
        name,
        block,
        kind,
        connect,
        pi_pin,
    }
}

use Block::*;
use Kind::*;

/// The screw terminals, drawn down the board's left edge in this order.
pub const SCREWS: [Terminal; 7] = [
    t("OUT1", MotorA, Motor, "Pump A (fills the tank)", None),
    t(
        "OUT2",
        MotorA,
        Motor,
        "Pump A, other lead (swap if weak)",
        None,
    ),
    t(
        "VMS",
        Power,
        Supply,
        "Pump supply + via 2–3 A fuse and e-stop",
        None,
    ),
    t(
        "GND",
        Power,
        Ground,
        "Pump supply − (same ground as header GND)",
        None,
    ),
    t(
        "5V",
        Power,
        Unused,
        "Nothing (an output while 5V_EN is on)",
        None,
    ),
    t("OUT3", MotorB, Motor, "Pump B (drains the tank)", None),
    t("OUT4", MotorB, Motor, "Pump B, other lead", None),
];

/// The signal header, drawn down the board's right edge in this order.
/// Its GND pin is the same ground as the blue GND screw; the Pi's ground
/// wire goes here, next to the signal wires, and IN2/IN4 link to it.
pub const HEADER_PINS: [Terminal; 7] = [
    t(
        "ENA",
        Header,
        Pwm,
        "Pi GPIO12, pin 32: pump A speed",
        Some(32),
    ),
    t(
        "IN1",
        Header,
        High,
        "Pi 3.3 V, pin 17 (one wire to IN1 and IN3)",
        Some(17),
    ),
    t("IN2", Header, Ground, "Link to the header GND below", None),
    t("IN3", Header, High, "Pi 3.3 V, pin 17", Some(17)),
    t("IN4", Header, Ground, "Link to the header GND below", None),
    t(
        "ENB",
        Header,
        Pwm,
        "Pi GPIO13, pin 33: pump B speed",
        Some(33),
    ),
    t(
        "GND",
        Header,
        Ground,
        "Pi GND, pin 34 (shared ground; IN2, IN4 too)",
        Some(34),
    ),
];

const WIDTH: f64 = 1080.0;
const CENTRE: f64 = WIDTH / 2.0;
const BOARD_W: f64 = 340.0;
const BOARD_LEFT: f64 = CENTRE - BOARD_W / 2.0;
const BOARD_RIGHT: f64 = CENTRE + BOARD_W / 2.0;
const TOP: f64 = 110.0;
const ROW: f64 = 40.0;
/// Extra space between the screw blocks.
const GAP: f64 = 22.0;

const INK: &str = "#24292e";
const MUTED: &str = "#586069";
const TERMINAL_BLUE: &str = "#1f5fa8";

/// Colours in the same family as the pin picture: 3.3 V orange, ground
/// black, pump PWM purple.
fn colours(kind: Kind) -> (&'static str, &'static str, &'static str) {
    // (box fill, box text, description text)
    match kind {
        Supply => ("#b31d28", "#fff", INK),
        Ground => ("#24292e", "#fff", INK),
        High => ("#e36209", "#fff", INK),
        Pwm => ("#6f42c1", "#fff", INK),
        Motor => ("#0e7490", "#fff", INK),
        Unused => ("#ffffff", MUTED, MUTED),
    }
}

const LEGEND: [(Kind, &str); 6] = [
    (Supply, "Pump supply 7–12 V"),
    (Ground, "Ground (common)"),
    (Pwm, "PWM from the Pi"),
    (High, "Pi 3.3 V (fixed high)"),
    (Motor, "To a pump"),
    (Unused, "Leave unconnected"),
];

fn escape(text: &str) -> String {
    text.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
}

/// The y of each screw: rows, with a gap between the three blocks.
fn screw_y(index: usize) -> f64 {
    let gaps = match SCREWS[index].block {
        MotorA => 0.0,
        Power => 1.0,
        _ => 2.0,
    };
    TOP + 50.0 + index as f64 * ROW + gaps * GAP
}

/// The header pins sit opposite the power block, centred on the board.
fn header_y(index: usize) -> f64 {
    let middle = (screw_y(0) + screw_y(SCREWS.len() - 1)) / 2.0;
    // Centre the column of pins on the middle of the screw column.
    let half = (HEADER_PINS.len() - 1) as f64 / 2.0;
    middle + (index as f64 - half) * ROW
}

/// One terminal: the pad on the board edge, its coloured name box, and
/// what it connects to, outside the board.
fn draw_terminal(svg: &mut String, terminal: &Terminal, y: f64, left: bool) {
    let (fill, label, text) = colours(terminal.kind);
    let pad_x = if left {
        BOARD_LEFT + 22.0
    } else {
        BOARD_RIGHT - 22.0
    };
    if left {
        // A screw: a circle with a slot.
        let _ = writeln!(
            svg,
            r##"<circle cx="{pad_x:.1}" cy="{y:.0}" r="11" fill="#c9ced6" stroke="#8b949e"/>"##
        );
        let _ = writeln!(
            svg,
            r##"<line x1="{:.1}" y1="{:.1}" x2="{:.1}" y2="{:.1}" stroke="#57606a" stroke-width="2.5"/>"##,
            pad_x - 6.0,
            y - 6.0,
            pad_x + 6.0,
            y + 6.0
        );
    } else {
        // A header pin: a gold square post.
        let _ = writeln!(
            svg,
            r##"<rect x="{:.1}" y="{:.1}" width="14" height="14" fill="#d4af37"/>"##,
            pad_x - 7.0,
            y - 7.0
        );
    }
    let box_x = if left {
        BOARD_LEFT - 96.0
    } else {
        BOARD_RIGHT + 22.0
    };
    let _ = writeln!(
        svg,
        r##"<rect x="{box_x:.1}" y="{:.0}" width="74" height="24" rx="4" fill="{fill}" stroke="#d1d5da"/>"##,
        y - 12.0
    );
    let _ = writeln!(
        svg,
        r#"<text x="{:.1}" y="{:.0}" text-anchor="middle" font-size="12" font-weight="bold" fill="{label}">{}</text>"#,
        box_x + 37.0,
        y + 4.0,
        terminal.name
    );
    // A short lead from the pad to the name box.
    let (x1, x2) = if left {
        (box_x + 74.0, pad_x - 11.0)
    } else {
        (pad_x + 7.0, box_x)
    };
    let _ = writeln!(
        svg,
        r##"<line x1="{x1:.1}" y1="{y:.0}" x2="{x2:.1}" y2="{y:.0}" stroke="#8b949e" stroke-width="1.5"/>"##
    );
    let (x, anchor) = if left {
        (box_x - 10.0, "end")
    } else {
        (box_x + 84.0, "start")
    };
    let _ = writeln!(
        svg,
        r#"<text x="{x:.1}" y="{:.0}" text-anchor="{anchor}" font-size="13" fill="{text}">{}</text>"#,
        y + 4.0,
        escape(terminal.connect)
    );
}

/// Where the picture is saved, relative to the repository.
pub const FILE: &str = "docs/images/vma409.svg";

/// The whole picture as SVG text.
pub fn render() -> String {
    let last_screw = screw_y(SCREWS.len() - 1);
    let board_top = TOP;
    let board_bottom = last_screw + 50.0;
    let legend_top = board_bottom + 40.0;
    let legend_rows = LEGEND.len().div_ceil(3) as f64;
    let notes_top = legend_top + legend_rows * 30.0 + 26.0;
    let notes = [
        "Pi header: 32 → ENA, 33 → ENB, 17 → IN1 and IN3, 34 → GND. Pins 32, 33 and 34 sit side by side: one 3-wire lead.",
        "Remove the ENA and ENB jumpers, or the pumps run flat out. Keep 5V_EN on for 7–12 V, take it off above 12 V or with a 5 V supply.",
        "The pump current flows only between the supply and the blue screws; the wire to Pi pin 34 is just the signals' reference.",
        "The e-stop must cut the VMS line, so the pumps stop whatever the software does. Twist each pump's two wires together.",
        "Drawn from src/vma409_svg.rs; details in docs/IO-MAP.md \"VMA409 motor driver\". Regenerate: UPDATE_PINOUT=1 cargo test --lib svg",
    ];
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
        r#"<text x="{CENTRE:.1}" y="38" text-anchor="middle" font-size="22" font-weight="bold" fill="{INK}">VMA409 (L298N) motor driver: how it connects</text>"#
    );
    let _ = writeln!(
        svg,
        r#"<text x="{CENTRE:.1}" y="62" text-anchor="middle" font-size="13" fill="{MUTED}">Schematic layout, not to scale. Makers print VMS / GND / 5V in different orders: read the print before connecting.</text>"#
    );
    let _ = writeln!(
        svg,
        r#"<text x="{CENTRE:.1}" y="82" text-anchor="middle" font-size="13" fill="{MUTED}">12 V into the 5V screw destroys the regulator.</text>"#
    );

    // The board.
    let _ = writeln!(
        svg,
        r##"<rect x="{BOARD_LEFT:.1}" y="{board_top:.0}" width="{BOARD_W:.0}" height="{:.0}" rx="10" fill="#2f363d"/>"##,
        board_bottom - board_top
    );
    // The blue screw blocks behind their screws.
    for block in [MotorA, Power, MotorB] {
        let rows: Vec<usize> = (0..SCREWS.len())
            .filter(|&i| SCREWS[i].block == block)
            .collect();
        let first = screw_y(rows[0]);
        let last = screw_y(rows[rows.len() - 1]);
        let _ = writeln!(
            svg,
            r##"<rect x="{:.1}" y="{:.0}" width="44" height="{:.0}" rx="4" fill="{TERMINAL_BLUE}"/>"##,
            BOARD_LEFT,
            first - 18.0,
            last - first + 36.0
        );
        let name = match block {
            MotorA => "MOTOR A",
            Power => "POWER",
            _ => "MOTOR B",
        };
        let _ = writeln!(
            svg,
            r##"<text x="{:.1}" y="{:.1}" font-size="11" font-weight="bold" fill="#c9d1d9">{name}</text>"##,
            BOARD_LEFT + 52.0,
            (first + last) / 2.0 + 4.0
        );
    }
    // The black signal header.
    let first = header_y(0);
    let last = header_y(HEADER_PINS.len() - 1);
    let _ = writeln!(
        svg,
        r##"<rect x="{:.1}" y="{:.0}" width="30" height="{:.0}" rx="3" fill="#0d1117"/>"##,
        BOARD_RIGHT - 37.0,
        first - 17.0,
        last - first + 34.0
    );
    // ENA / ENB jumpers: drawn dashed, "remove".
    for y in [first, last] {
        let _ = writeln!(
            svg,
            r##"<rect x="{:.1}" y="{:.1}" width="30" height="16" rx="3" fill="none" stroke="#ff7b72" stroke-width="2" stroke-dasharray="4 3"/>"##,
            BOARD_RIGHT - 76.0,
            y - 8.0
        );
        // The label above ENA's jumper and below ENB's.
        let label_y = if y == first { y - 14.0 } else { y + 24.0 };
        let _ = writeln!(
            svg,
            r##"<text x="{:.1}" y="{label_y:.1}" text-anchor="middle" font-size="11" fill="#ff7b72">jumper off</text>"##,
            BOARD_RIGHT - 61.0
        );
    }
    // The L298N with its heatsink, in the middle.
    let sink_x = CENTRE - 20.0;
    let sink_y = board_top + 35.0;
    let _ = writeln!(
        svg,
        r##"<rect x="{sink_x:.1}" y="{sink_y:.0}" width="90" height="110" rx="4" fill="#57606a"/>"##
    );
    for fin in 0..6 {
        let x = sink_x + 10.0 + f64::from(fin) * 14.0;
        let _ = writeln!(
            svg,
            r##"<line x1="{x:.1}" y1="{:.0}" x2="{x:.1}" y2="{:.0}" stroke="#8b949e" stroke-width="3"/>"##,
            sink_y + 8.0,
            sink_y + 102.0
        );
    }
    let _ = writeln!(
        svg,
        r##"<text x="{:.1}" y="{:.0}" text-anchor="middle" font-size="12" font-weight="bold" fill="#ffffff">L298N</text>"##,
        sink_x + 45.0,
        sink_y + 128.0
    );
    // The 78M05 regulator and the 5V_EN jumper, next to the power block.
    let reg_y = screw_y(4) - 11.0;
    let _ = writeln!(
        svg,
        r##"<rect x="{sink_x:.1}" y="{reg_y:.0}" width="40" height="22" rx="2" fill="#0d1117"/>"##
    );
    let _ = writeln!(
        svg,
        r##"<text x="{:.1}" y="{:.0}" text-anchor="middle" font-size="10" fill="#c9d1d9">78M05</text>"##,
        sink_x + 20.0,
        reg_y + 15.0
    );
    let _ = writeln!(
        svg,
        r##"<rect x="{:.1}" y="{:.1}" width="26" height="14" rx="3" fill="#2ea043"/>"##,
        sink_x + 58.0,
        reg_y + 4.0
    );
    let _ = writeln!(
        svg,
        r##"<text x="{:.1}" y="{:.0}" text-anchor="middle" font-size="10" fill="#c9d1d9">5V_EN</text>"##,
        sink_x + 71.0,
        reg_y + 36.0
    );

    for (i, terminal) in SCREWS.iter().enumerate() {
        draw_terminal(&mut svg, terminal, screw_y(i), true);
    }
    for (i, terminal) in HEADER_PINS.iter().enumerate() {
        draw_terminal(&mut svg, terminal, header_y(i), false);
    }

    for (i, (kind, text)) in LEGEND.iter().enumerate() {
        let (fill, _, _) = colours(*kind);
        let x = 160.0 + (i % 3) as f64 * 270.0;
        let y = legend_top + (i / 3) as f64 * 30.0;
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
    use crate::pins::{Device, PinKind, HEADER};

    /// Fails when the picture does not match the table.
    /// `UPDATE_PINOUT=1` rewrites the file instead.
    #[test]
    fn vma409_svg_matches_the_table() {
        let path = format!("{}/{}", env!("CARGO_MANIFEST_DIR"), FILE);
        let fresh = render();
        if std::env::var_os("UPDATE_PINOUT").is_some() {
            std::fs::write(&path, &fresh).expect("write the SVG");
            return;
        }
        let saved = std::fs::read_to_string(&path).unwrap_or_default();
        assert!(
            saved == fresh,
            "{FILE} is out of date: run UPDATE_PINOUT=1 cargo test --lib svg"
        );
    }

    /// Every Pi pin named here is a pump pin in the pin table.
    #[test]
    fn pi_pins_agree_with_the_pin_table() {
        for terminal in SCREWS.iter().chain(&HEADER_PINS) {
            let Some(number) = terminal.pi_pin else {
                continue;
            };
            let pin = &HEADER[number as usize - 1];
            assert!(
                pin.devices.contains(&Device::PumpA) || pin.devices.contains(&Device::PumpB),
                "{} → pin {number} ({}) is not a pump pin",
                terminal.name,
                pin.role
            );
            let expected = match terminal.kind {
                Pwm => PinKind::Signal,
                High => PinKind::Power3v3,
                Ground => PinKind::Ground,
                _ => panic!("{} should not go to the Pi", terminal.name),
            };
            assert_eq!(pin.kind, expected, "{}", terminal.name);
            assert!(terminal.connect.contains(&format!("pin {number}")));
        }
    }
}
