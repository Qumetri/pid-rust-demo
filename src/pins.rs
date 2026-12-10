//! The pin plan as data: what each of the Raspberry Pi's 40 header pins
//! is used for. It is the same plan as `docs/IO-MAP.md` and
//! `docs/images/pinout.svg`.
//!
//! The Sensors page draws this table as a picture of the header, so the
//! screen shows the plan the code actually uses. The tests at the bottom
//! check the rules a wiring mistake would break: one job per GPIO, PWM
//! only where the Pi has hardware PWM, and the driver pins in agreement.

use crate::outputs::OutputId;
use crate::sensors::SensorId;

/// A part of the rig that uses header pins.
///
/// `#[derive(...)]` asks the compiler to write the boring code: `Copy`
/// and `Clone` let a Device be passed around by value like an int,
/// `PartialEq` allows `==`, `Debug` lets tests print it.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Device {
    Ultrasonic,
    Flow,
    Dht22,
    PumpA,
    PumpB,
    /// The I2C bus: MCP4725 DAC and GY-521 (MPU6050).
    I2c,
    EStop,
    Buttons,
    Keypad,
    Display,
    /// The external sensor port (suggested layout only).
    External,
}

impl Device {
    /// Every device, in the order of the filter buttons.
    pub const ALL: [Device; 11] = [
        Device::Ultrasonic,
        Device::Flow,
        Device::Dht22,
        Device::PumpA,
        Device::PumpB,
        Device::I2c,
        Device::EStop,
        Device::Buttons,
        Device::Keypad,
        Device::Display,
        Device::External,
    ];

    /// The number the screen uses for this device; 0 means "none".
    /// Must match the colours in `src/bin/ui/theme.slint`.
    pub fn id(self) -> i32 {
        // `position` finds the index in ALL; +1 keeps 0 free for "none".
        Device::ALL.iter().position(|d| *d == self).unwrap() as i32 + 1
    }

    /// The short name on the filter buttons.
    pub fn name(self) -> &'static str {
        match self {
            Device::Ultrasonic => "Ultrasonic",
            Device::Flow => "Flow",
            Device::Dht22 => "DHT-22",
            Device::PumpA => "Pump A",
            Device::PumpB => "Pump B",
            Device::I2c => "I²C",
            Device::EStop => "E-stop",
            Device::Buttons => "Buttons",
            Device::Keypad => "Keypad",
            Device::Display => "Display",
            Device::External => "Ext. port",
        }
    }

    /// The device whose pins a sensor card lights up.
    pub fn for_sensor(id: SensorId) -> Device {
        match id {
            SensorId::Ultrasonic => Device::Ultrasonic,
            SensorId::Flow => Device::Flow,
            SensorId::Dht22 => Device::Dht22,
            SensorId::Mpu6050 => Device::I2c,
        }
    }

    /// The device whose pins an output card lights up.
    pub fn for_output(id: OutputId) -> Device {
        match id {
            OutputId::PumpA => Device::PumpA,
            OutputId::PumpB => Device::PumpB,
            OutputId::Dac => Device::I2c,
        }
    }
}

/// What kind of pin it is. Decides how the pin is drawn.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum PinKind {
    /// A GPIO with nothing planned.
    Free,
    Power3v3,
    Power5v,
    Ground,
    /// A GPIO carrying a signal for a device.
    Signal,
    /// Taken by the system: the serial console and the HAT ID pins.
    Reserved,
}

impl PinKind {
    /// The number the screen uses for this kind. Must match `pins.slint`.
    pub fn id(self) -> i32 {
        match self {
            PinKind::Free => 0,
            PinKind::Power3v3 => 1,
            PinKind::Power5v => 2,
            PinKind::Ground => 3,
            PinKind::Signal => 4,
            PinKind::Reserved => 5,
        }
    }
}

/// One header pin.
///
/// `&'static str` is text baked into the program, like a C++ string
/// literal; `&'static [Device]` is likewise a fixed list.
pub struct Pin {
    /// Physical pin number, 1 to 40.
    pub number: u8,
    /// The name on pinout charts: "GPIO23", "3V3", "GND".
    pub name: &'static str,
    /// What it does here, short enough for the small screen.
    pub role: &'static str,
    pub kind: PinKind,
    /// The devices that use it. A power pin can feed more than one.
    pub devices: &'static [Device],
    /// Reserved in the plan but not wired or coded yet.
    pub planned: bool,
}

/// One table row, written short.
const fn pin(
    number: u8,
    name: &'static str,
    role: &'static str,
    kind: PinKind,
    devices: &'static [Device],
) -> Pin {
    Pin {
        number,
        name,
        role,
        kind,
        devices,
        planned: false,
    }
}

/// A row for a part that has pins reserved but no code yet.
const fn planned(
    number: u8,
    name: &'static str,
    role: &'static str,
    device: &'static [Device],
) -> Pin {
    Pin {
        number,
        name,
        role,
        kind: PinKind::Signal,
        devices: device,
        planned: true,
    }
}

use Device::*;
use PinKind::*;

/// The whole header, pin 1 first. On pinout charts the odd pins are the
/// left column and the even pins the right one, nearest the board edge.
pub const HEADER: [Pin; 40] = [
    pin(1, "3V3", "Ultrasonic, DHT", Power3v3, &[Ultrasonic, Dht22]),
    pin(2, "5V", "Display", Power5v, &[Display]),
    pin(3, "GPIO2", "I²C SDA", Signal, &[I2c]),
    pin(4, "5V", "Flow sensor", Power5v, &[Flow]),
    pin(5, "GPIO3", "I²C SCL", Signal, &[I2c]),
    pin(6, "GND", "Display", Ground, &[Display]),
    pin(7, "GPIO4", "DHT-22 data", Signal, &[Dht22]),
    pin(8, "GPIO14", "Serial console", Reserved, &[]),
    pin(9, "GND", "", Ground, &[]),
    pin(10, "GPIO15", "Serial console", Reserved, &[]),
    pin(11, "GPIO17", "Flow pulses", Signal, &[Flow]),
    pin(12, "GPIO18", "Spare (hardware PWM)", Free, &[]),
    planned(13, "GPIO27", "Spare button", &[Buttons]),
    pin(14, "GND", "", Ground, &[]),
    planned(15, "GPIO22", "E-stop sense", &[EStop]),
    pin(16, "GPIO23", "Ultrasonic Trig", Signal, &[Ultrasonic]),
    pin(17, "3V3", "DAC, IMU, VMA409 IN1/IN3", Power3v3, &[I2c, PumpA, PumpB]),
    pin(18, "GPIO24", "Ultrasonic Echo", Signal, &[Ultrasonic]),
    pin(19, "GPIO10", "Keypad row 1", Signal, &[Keypad]),
    pin(20, "GND", "", Ground, &[]),
    pin(21, "GPIO9", "Keypad row 2", Signal, &[Keypad]),
    pin(22, "GPIO25", "Button Kd", Signal, &[Buttons]),
    pin(23, "GPIO11", "Keypad row 3", Signal, &[Keypad]),
    pin(24, "GPIO8", "Keypad row 4", Signal, &[Keypad]),
    pin(25, "GND", "", Ground, &[]),
    pin(26, "GPIO7", "Keypad column 1", Signal, &[Keypad]),
    pin(27, "ID_SD", "HAT ID", Reserved, &[]),
    pin(28, "ID_SC", "HAT ID", Reserved, &[]),
    pin(29, "GPIO5", "Button Reset", Signal, &[Buttons]),
    pin(30, "GND", "", Ground, &[]),
    pin(31, "GPIO6", "Button Settings", Signal, &[Buttons]),
    pin(32, "GPIO12", "Pump A PWM", Signal, &[PumpA]),
    pin(33, "GPIO13", "Pump B PWM", Signal, &[PumpB]),
    pin(34, "GND", "VMA409 GND (common)", Ground, &[PumpA, PumpB]),
    pin(35, "GPIO19", "Keypad column 2", Signal, &[Keypad]),
    pin(36, "GPIO16", "Button Kp", Signal, &[Buttons]),
    pin(37, "GPIO26", "Button Ki", Signal, &[Buttons]),
    pin(38, "GPIO20", "Keypad column 3", Signal, &[Keypad]),
    pin(39, "GND", "", Ground, &[]),
    pin(40, "GPIO21", "Spare", Free, &[]),
];

/// The suggested future plan: the same as `HEADER`, plus an external
/// sensor port. Four GPIOs (EXT1–EXT4) go to a socket on the box with
/// 3.3 V, 5 V and GND. There is no level shifter: sensors on EXT2–EXT4
/// run on 3.3 V, and the 5 V flow sensor keeps its divider. The port
/// reuses today's flow and ultrasonic
/// pins, so the current wiring keeps working as it is; the spare button
/// pin becomes EXT2. EXT3/EXT4 are a dual-use pair: ultrasonic Trig/Echo
/// as plain GPIOs, or an I²C bus (the kernel's software I²C, the
/// `i2c-gpio` overlay, whose default pins are exactly GPIO23/24) for any
/// number of I²C sensors with different addresses; the GY-521 moves there
/// and the DAC is dropped. Which sensor is plugged in is detected by the
/// software (src/detect.rs, draft).
pub const SUGGESTED: [Pin; 40] = [
    pin(1, "3V3", "DHT-22", Power3v3, &[Dht22]),
    pin(2, "5V", "Display", Power5v, &[Display]),
    pin(3, "GPIO2", "I²C SDA", Signal, &[I2c]),
    pin(4, "5V", "Port 5 V (flow sensor)", Power5v, &[External]),
    pin(5, "GPIO3", "I²C SCL", Signal, &[I2c]),
    pin(6, "GND", "Display", Ground, &[Display]),
    pin(7, "GPIO4", "DHT-22 data", Signal, &[Dht22]),
    pin(8, "GPIO14", "Serial console", Reserved, &[]),
    pin(9, "GND", "", Ground, &[]),
    pin(10, "GPIO15", "Serial console", Reserved, &[]),
    pin(11, "GPIO17", "EXT1 flow pulses", Signal, &[External, Flow]),
    pin(12, "GPIO18", "Spare (hardware PWM)", Free, &[]),
    planned(13, "GPIO27", "EXT2 one-wire", &[External]),
    pin(14, "GND", "Port GND", Ground, &[External]),
    planned(15, "GPIO22", "E-stop sense", &[EStop]),
    pin(16, "GPIO23", "EXT3 Trig / I²C SDA", Signal, &[External, Ultrasonic, I2c]),
    pin(17, "3V3", "Port 3.3 V, VMA409 IN1/IN3", Power3v3, &[External, PumpA, PumpB]),
    pin(18, "GPIO24", "EXT4 Echo / I²C SCL", Signal, &[External, Ultrasonic, I2c]),
    pin(19, "GPIO10", "Keypad row 1", Signal, &[Keypad]),
    pin(20, "GND", "", Ground, &[]),
    pin(21, "GPIO9", "Keypad row 2", Signal, &[Keypad]),
    pin(22, "GPIO25", "Button Kd", Signal, &[Buttons]),
    pin(23, "GPIO11", "Keypad row 3", Signal, &[Keypad]),
    pin(24, "GPIO8", "Keypad row 4", Signal, &[Keypad]),
    pin(25, "GND", "", Ground, &[]),
    pin(26, "GPIO7", "Keypad column 1", Signal, &[Keypad]),
    pin(27, "ID_SD", "HAT ID", Reserved, &[]),
    pin(28, "ID_SC", "HAT ID", Reserved, &[]),
    pin(29, "GPIO5", "Button Reset", Signal, &[Buttons]),
    pin(30, "GND", "", Ground, &[]),
    pin(31, "GPIO6", "Button Settings", Signal, &[Buttons]),
    pin(32, "GPIO12", "Pump A PWM", Signal, &[PumpA]),
    pin(33, "GPIO13", "Pump B PWM", Signal, &[PumpB]),
    pin(34, "GND", "VMA409 GND (common)", Ground, &[PumpA, PumpB]),
    pin(35, "GPIO19", "Keypad column 2", Signal, &[Keypad]),
    pin(36, "GPIO16", "Button Kp", Signal, &[Buttons]),
    pin(37, "GPIO26", "Button Ki", Signal, &[Buttons]),
    pin(38, "GPIO20", "Keypad column 3", Signal, &[Keypad]),
    pin(39, "GND", "", Ground, &[]),
    pin(40, "GPIO21", "Spare", Free, &[]),
];

/// Which pin plan to show: today's wiring or the suggested future one.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Layout {
    Current,
    Suggested,
}

impl Layout {
    pub fn pins(self) -> &'static [Pin; 40] {
        match self {
            Layout::Current => &HEADER,
            Layout::Suggested => &SUGGESTED,
        }
    }

    /// 0 = current, 1 = suggested (the screen's switch).
    pub fn from_index(index: i32) -> Layout {
        if index == 1 {
            Layout::Suggested
        } else {
            Layout::Current
        }
    }

    /// The devices with at least one pin in this plan (for the filter
    /// buttons).
    pub fn devices(self) -> Vec<Device> {
        Device::ALL
            .into_iter()
            .filter(|d| self.pins().iter().any(|p| p.devices.contains(d)))
            .collect()
    }
}

/// True when `pin` belongs to the device with screen id `selected`, or
/// when nothing is selected (0).
pub fn lit(pin: &Pin, selected: i32) -> bool {
    selected == 0 || pin.devices.iter().any(|d| d.id() == selected)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::buttons;
    use crate::keypad;
    use crate::sensors::{flow, ultrasonic};

    /// The pin a GPIO name is on, for the tests below.
    fn pin_named(name: &str) -> &'static Pin {
        HEADER.iter().find(|p| p.name == name).unwrap()
    }

    #[test]
    fn suggested_port_keeps_todays_sensor_pins() {
        let suggested = |name: &str| SUGGESTED.iter().find(|p| p.name == name).unwrap();
        for line in [
            flow::FLOW_LINE,
            ultrasonic::TRIG_LINE,
            ultrasonic::ECHO_LINE,
        ] {
            assert!(suggested(line).devices.contains(&External), "{line}");
        }
        // Everything else (keypad, buttons, pumps, I2C) is unchanged.
        let port: Vec<u8> = SUGGESTED
            .iter()
            .filter(|p| p.devices.contains(&External))
            .map(|p| p.number)
            .collect();
        assert_eq!(port, [4, 11, 13, 14, 16, 17, 18]);
        for (now, later) in HEADER.iter().zip(&SUGGESTED) {
            if !port.contains(&now.number) && now.number != 1 {
                assert_eq!(now.role, later.role, "pin {}", now.number);
            }
        }
        assert_eq!(Layout::Current.devices().len(), Device::ALL.len() - 1);
    }

    #[test]
    fn pins_are_numbered_one_to_forty_in_order() {
        for (index, p) in HEADER.iter().enumerate() {
            assert_eq!(p.number as usize, index + 1);
        }
    }

    #[test]
    fn every_gpio_appears_once() {
        let mut seen = Vec::new();
        for p in HEADER.iter().filter(|p| p.name.starts_with("GPIO")) {
            assert!(!seen.contains(&p.name), "{} appears twice", p.name);
            seen.push(p.name);
        }
        assert_eq!(seen.len(), 26); // the Pi 4 header's user GPIOs
    }

    #[test]
    fn signals_have_a_device_and_free_pins_do_not() {
        for p in &HEADER {
            match p.kind {
                Signal => assert!(!p.devices.is_empty(), "pin {}", p.number),
                Free | Reserved => assert!(p.devices.is_empty(), "pin {}", p.number),
                _ => {}
            }
        }
    }

    #[test]
    fn pwm_only_on_hardware_pwm_pins() {
        for p in HEADER.iter().filter(|p| p.role.contains("PWM")) {
            assert!(["GPIO12", "GPIO13", "GPIO18", "GPIO19"].contains(&p.name));
        }
    }

    #[test]
    fn the_drivers_use_the_pins_in_the_table() {
        assert!(pin_named(ultrasonic::TRIG_LINE)
            .devices
            .contains(&Ultrasonic));
        assert!(pin_named(ultrasonic::ECHO_LINE)
            .devices
            .contains(&Ultrasonic));
        assert!(pin_named(flow::FLOW_LINE).devices.contains(&Flow));
        for line in keypad::ROW_LINES.iter().chain(&keypad::COL_LINES) {
            assert!(pin_named(line).devices.contains(&Keypad), "{line}");
        }
        for (line, button) in buttons::LINES.iter().zip(buttons::Button::ALL) {
            let pin = pin_named(line);
            assert!(pin.devices.contains(&Buttons) && !pin.planned, "{line}");
            assert!(pin.role.ends_with(button.name()), "{line}");
        }
    }

    #[test]
    fn every_device_has_pins_and_a_unique_id() {
        for d in Device::ALL {
            let in_either = HEADER
                .iter()
                .chain(&SUGGESTED)
                .any(|p| p.devices.contains(&d));
            assert!(in_either, "{d:?}");
            assert_eq!(Device::ALL.iter().filter(|x| x.id() == d.id()).count(), 1);
        }
        assert!(lit(pin_named("GPIO23"), Ultrasonic.id()));
        assert!(!lit(pin_named("GPIO23"), Flow.id()));
        assert!(lit(pin_named("GPIO23"), 0));
    }
}
