//! Autodetection for the external sensor port (draft).
//!
//! The suggested plan (docs/IO-MAP.md §7) brings four fixed lines out to
//! one socket, with 3.3 V, 5 V and GND. There is no level shifter, so
//! everything on EXT2–EXT4 runs on 3.3 V, and the 5 V flow sensor's
//! signal comes through its 10 kΩ / 20 kΩ divider, as today:
//!
//! ```text
//!   EXT1  GPIO17  pulses               flow sensor
//!   EXT2  GPIO27  one-wire             DHT-22 or DS18B20
//!   EXT3  GPIO23  Trig    or I²C SDA   ultrasonic, or I²C sensors
//!   EXT4  GPIO24  Echo    or I²C SCL
//! ```
//!
//! EXT3/EXT4 are a dual-use pair. As plain GPIOs they carry the
//! ultrasonic sensor, exactly as today. For I²C sensors the kernel's
//! software I²C (the `i2c-gpio` overlay, whose default pins are GPIO23 and
//! GPIO24) turns the same two wires into the bus /dev/i2c-3. Several I²C
//! sensors can share it (soldered onto the same four wires: SDA, SCL,
//! 3.3 V, GND), as long as their addresses differ. I²C needs pull-ups to
//! 3.3 V on SDA and SCL; most modules (the GY-521 among them) have them on
//! board.
//!
//! Detecting a sensor means asking each line "is the sensor I expect here
//! answering?":
//!
//! - **EXT3/EXT4:** first a Trig pulse, and an Echo must come back: the
//!   ultrasonic sensor. If not, load the I²C overlay and probe every
//!   address from 0x08 to 0x77; known chips are named by an identity
//!   register (see `KNOWN_I2C`). With nothing found, unload it again.
//!   (A Trig pulse on an I²C bus is harmless: the chips see a start and a
//!   stop condition with no address. I²C traffic on the ultrasonic's Trig
//!   only makes it ping.)
//! - **EXT1 flow:** a turbine only shows itself while water flows, so
//!   "no pulses" means "unknown", not "absent".
//! - **EXT2 one-wire:** read through kernel drivers. A DS18B20 appears
//!   under /sys/bus/w1/devices as 28-xxxxxxxxxxxx (needs
//!   `dtoverlay=w1-gpio,gpiopin=27`); a DHT-22 appears as the IIO device
//!   "dht11@1b" (needs `dtoverlay=dht11,gpiopin=27`; 0x1b = 27). Only one
//!   of the two overlays should be loaded at a time.
//!
//! Why idle levels are not used: an empty line, a line held by a divider
//! and a line with an idle sensor can all read the same. Only an answer
//! proves a sensor is there.
//!
//! Loading and removing overlays needs root: this draft runs `sudo -n
//! dtoverlay ...`, which works because this Pi has passwordless sudo.
//!
//! This is a draft: `scan` is called from the `port-scan` program
//! (src/bin/port-scan.rs) for trying it on the Pi, not yet from the UI.

use std::fmt;
use std::fs;
use std::path::Path;

// ---------------------------------------------------------------------------
// I²C
// ---------------------------------------------------------------------------

/// The bus number the `i2c-gpio` overlay is asked for: /dev/i2c-3.
pub const PORT_I2C_BUS: u8 = 3;

/// The `dtoverlay` arguments that turn EXT3/EXT4 into that bus. SDA and
/// SCL are the overlay's defaults (GPIO23, GPIO24), written out so the
/// pins are visible here.
pub const PORT_I2C_OVERLAY: [&str; 4] = ["i2c-gpio", "i2c_gpio_sda=23", "i2c_gpio_scl=24", "bus=3"];

/// Lowest and highest normal 7-bit addresses. 0x00–0x07 and 0x78–0x7F
/// are reserved by the I²C standard, so `i2cdetect` skips them too.
pub const I2C_FIRST: u16 = 0x08;
pub const I2C_LAST: u16 = 0x77;

/// How a known chip proves who it is.
#[derive(Debug, Clone, Copy)]
pub enum Identity {
    /// Register `register` reads `value` (one byte).
    Register { register: u8, value: u8 },
    /// Register `register` reads `value` as a big-endian 16-bit word.
    Word { register: u8, value: u16 },
    /// No identity register: an answer at this address is the best we get.
    AddressOnly,
}

/// A chip we can recognise on the port's I²C lines.
pub struct KnownChip {
    pub name: &'static str,
    /// The addresses it can have (most chips have an address pin).
    pub addresses: &'static [u16],
    pub identity: Identity,
}

/// The chips the detection knows. Several may share an address (0x76 is
/// a BMP280 or a BME280), so the first one whose identity matches wins;
/// `AddressOnly` entries come after the ones that can really be checked.
pub const KNOWN_I2C: &[KnownChip] = &[
    KnownChip {
        name: "MPU6050 gyroscope (GY-521)",
        addresses: &[0x68, 0x69],
        identity: Identity::Register { register: 0x75, value: 0x68 },
    },
    KnownChip {
        name: "MPU6500 gyroscope",
        addresses: &[0x68, 0x69],
        identity: Identity::Register { register: 0x75, value: 0x70 },
    },
    KnownChip {
        name: "BME280 temperature / humidity / pressure",
        addresses: &[0x76, 0x77],
        identity: Identity::Register { register: 0xD0, value: 0x60 },
    },
    KnownChip {
        name: "BMP280 temperature / pressure",
        addresses: &[0x76, 0x77],
        identity: Identity::Register { register: 0xD0, value: 0x58 },
    },
    KnownChip {
        name: "VL53L0X laser distance",
        addresses: &[0x29],
        identity: Identity::Register { register: 0xC0, value: 0xEE },
    },
    KnownChip {
        name: "ADS1115 analogue input",
        addresses: &[0x48, 0x49, 0x4A, 0x4B],
        // The config register's value after power-up.
        identity: Identity::Word { register: 0x01, value: 0x8583 },
    },
    KnownChip {
        name: "BH1750 light sensor (probably)",
        addresses: &[0x23, 0x5C],
        identity: Identity::AddressOnly,
    },
    KnownChip {
        name: "MCP4725 DAC (probably)",
        addresses: &[0x60, 0x61, 0x62, 0x63, 0x64, 0x65, 0x66, 0x67],
        identity: Identity::AddressOnly,
    },
];

/// What the detection needs from an I²C bus. A trait, so the tests can
/// use a pretend bus instead of real hardware (like an interface in C++).
pub trait I2cBus {
    /// Does a device answer at `address`?
    fn answers(&mut self, address: u16) -> bool;
    /// Read `buffer.len()` bytes starting at `register`.
    fn read_registers(&mut self, address: u16, register: u8, buffer: &mut [u8]) -> Result<(), String>;
}

/// One device found on the bus.
#[derive(Debug, Clone, PartialEq)]
pub struct I2cFound {
    pub address: u16,
    /// `None`: it answered, but it is not a chip we know.
    pub name: Option<&'static str>,
}

/// Probe every address, then try to name each device that answered.
pub fn scan_i2c(bus: &mut impl I2cBus) -> Vec<I2cFound> {
    // A plain loop: both steps need the bus mutably (`&mut`), which two
    // closures in an iterator chain could not share.
    let mut found = Vec::new();
    for address in I2C_FIRST..=I2C_LAST {
        if bus.answers(address) {
            let name = identify(bus, address);
            found.push(I2cFound { address, name });
        }
    }
    found
}

/// The name of the first known chip at `address` whose identity matches.
fn identify(bus: &mut impl I2cBus, address: u16) -> Option<&'static str> {
    for chip in KNOWN_I2C.iter().filter(|c| c.addresses.contains(&address)) {
        let matches = match chip.identity {
            Identity::Register { register, value } => {
                let mut byte = [0u8; 1];
                bus.read_registers(address, register, &mut byte).is_ok() && byte[0] == value
            }
            Identity::Word { register, value } => {
                let mut bytes = [0u8; 2];
                bus.read_registers(address, register, &mut bytes).is_ok()
                    && u16::from_be_bytes(bytes) == value
            }
            Identity::AddressOnly => true,
        };
        if matches {
            return Some(chip.name);
        }
    }
    None
}

/// The real bus, through /dev/i2c-N (src/hw/i2c.rs).
pub struct LinuxI2cBus {
    pub bus: u8,
}

impl I2cBus for LinuxI2cBus {
    fn answers(&mut self, address: u16) -> bool {
        // A one-byte read, like `i2cdetect -r`. Opening only selects the
        // address; the read is what the device has to acknowledge.
        crate::hw::i2c::I2cDevice::open(self.bus, address)
            .and_then(|mut device| device.read(&mut [0u8; 1]))
            .is_ok()
    }

    fn read_registers(&mut self, address: u16, register: u8, buffer: &mut [u8]) -> Result<(), String> {
        crate::hw::i2c::I2cDevice::open(self.bus, address)?.read_registers(register, buffer)
    }
}

// ---------------------------------------------------------------------------
// One-wire (EXT2), through the kernel
// ---------------------------------------------------------------------------

/// The IIO device name of the kernel DHT driver on GPIO27 (27 = 0x1b).
pub const DHT_ON_EXT2: &str = "dht11@1b";

/// DS18B20 thermometers listed by the kernel's one-wire driver: their
/// directories under `w1_devices` start with "28-" (the DS18B20 family
/// code). Takes the directory as a parameter so a test can use a fake.
pub fn ds18b20_ids(w1_devices: &Path) -> Vec<String> {
    let Ok(entries) = fs::read_dir(w1_devices) else {
        return Vec::new(); // driver not loaded: none found
    };
    let mut ids: Vec<String> = entries
        .flatten()
        .filter_map(|e| e.file_name().into_string().ok())
        .filter(|name| name.starts_with("28-"))
        .collect();
    ids.sort();
    ids
}

/// Is the kernel DHT driver loaded for EXT2? (Loaded does not yet mean a
/// sensor answers: the Sensors page's DHT card shows that.)
pub fn dht_driver_on_ext2(iio_devices: &Path) -> bool {
    let Ok(entries) = fs::read_dir(iio_devices) else {
        return false;
    };
    entries.flatten().any(|e| {
        fs::read_to_string(e.path().join("name")).is_ok_and(|n| n.trim() == DHT_ON_EXT2)
    })
}

// ---------------------------------------------------------------------------
// The whole port
// ---------------------------------------------------------------------------

/// What one check found.
#[derive(Debug, Clone, PartialEq)]
pub enum Finding {
    /// The sensor answered.
    Found(String),
    /// Nothing answered.
    NotFound,
    /// Cannot tell yet; the text says why (no water, line in use, ...).
    Unknown(String),
}

/// What EXT3/EXT4 turned out to be.
#[derive(Debug, Clone, PartialEq)]
pub enum PairMode {
    /// The ultrasonic sensor answered; the text gives its reading.
    Ultrasonic(String),
    /// I²C devices answered on /dev/i2c-3; the overlay stays loaded.
    I2c(Vec<I2cFound>),
    /// Neither answered.
    Nothing,
    /// Could not check; the text says why.
    Unknown(String),
}

/// The result of one scan of the port.
#[derive(Debug, Clone)]
pub struct PortReport {
    pub flow: Finding,
    pub one_wire: Finding,
    pub pair: PairMode,
}

impl fmt::Display for PortReport {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        writeln!(f, "EXT1 flow:       {}", describe(&self.flow))?;
        writeln!(f, "EXT2 one-wire:   {}", describe(&self.one_wire))?;
        match &self.pair {
            PairMode::Ultrasonic(what) => writeln!(f, "EXT3/4:          ultrasonic, {what}"),
            PairMode::Nothing => writeln!(f, "EXT3/4:          nothing (no echo, no I2C device)"),
            PairMode::Unknown(why) => writeln!(f, "EXT3/4:          unknown: {why}"),
            PairMode::I2c(found) => {
                writeln!(f, "EXT3/4:          I2C bus /dev/i2c-{PORT_I2C_BUS}, {} device(s)", found.len())?;
                for device in found {
                    let name = device.name.unwrap_or("unknown device");
                    writeln!(f, "  0x{:02x}  {name}", device.address)?;
                }
                Ok(())
            }
        }
    }
}

fn describe(finding: &Finding) -> String {
    match finding {
        Finding::Found(what) => format!("found: {what}"),
        Finding::NotFound => "nothing".to_string(),
        Finding::Unknown(why) => format!("unknown: {why}"),
    }
}

/// An error from opening a GPIO line that another program holds.
fn is_busy(error: &str) -> bool {
    error.contains("busy") || error.contains("Busy")
}

const BUSY_HINT: &str = "line in use (stop the UI first: sudo systemctl stop pid-ui)";

/// Run `sudo -n dtoverlay <args>`; `-n` fails at once instead of asking
/// for a password.
#[cfg(target_os = "linux")]
fn dtoverlay(args: &[&str]) -> Result<(), String> {
    let status = std::process::Command::new("sudo")
        .arg("-n")
        .arg("dtoverlay")
        .args(args)
        .status()
        .map_err(|e| format!("cannot run dtoverlay: {e}"))?;
    if status.success() {
        Ok(())
    } else {
        Err(format!("dtoverlay {} failed", args.join(" ")))
    }
}

/// I²C devices are attached only if both lines are pulled up.
pub fn i2c_lines_pulled_up(sda_high: bool, scl_high: bool) -> bool {
    sda_high && scl_high
}

/// Read one GPIO with the Pi's internal pull-down (about 50 kΩ) on:
/// true if something stronger holds it high.
#[cfg(target_os = "linux")]
fn read_pulled_down(name: &str) -> Result<bool, String> {
    use gpiocdev::line::{Bias, Value};
    let line = gpiocdev::find_named_line(name).ok_or(format!("{name} not found"))?;
    let request = gpiocdev::Request::builder()
        .on_chip(&line.chip)
        .with_consumer("port-scan")
        .with_line(line.info.offset)
        .as_input()
        .with_bias(Bias::PullDown)
        .request()
        .map_err(|e| {
            let text = e.to_string();
            if is_busy(&text) { BUSY_HINT.to_string() } else { format!("cannot use {name}: {text}") }
        })?;
    // Let the line settle after the bias changes.
    std::thread::sleep(std::time::Duration::from_millis(5));
    let value = request.value(line.info.offset).map_err(|e| e.to_string())?;
    Ok(value == Value::Active)
}

/// EXT3/EXT4: ultrasonic first, then I²C.
#[cfg(target_os = "linux")]
fn scan_pair() -> PairMode {
    use crate::sensors::{ultrasonic::Ultrasonic, Driver};
    use std::thread::sleep;
    use std::time::Duration;

    let device = format!("/dev/i2c-{PORT_I2C_BUS}");
    // Already in I²C mode (from an earlier scan): just scan the bus.
    if Path::new(&device).exists() {
        return PairMode::I2c(scan_i2c(&mut LinuxI2cBus { bus: PORT_I2C_BUS }));
    }

    // 1. Ultrasonic: three tries, since one echo can be lost.
    match Ultrasonic::open() {
        Err(e) if is_busy(&e) => return PairMode::Unknown(BUSY_HINT.to_string()),
        Err(e) => return PairMode::Unknown(e),
        Ok(mut sensor) => {
            let reading = (0..3).find_map(|_| {
                sleep(Duration::from_millis(60));
                sensor.read().ok()
            });
            if let Some(values) = reading {
                return PairMode::Ultrasonic(format!("{:.0} cm", values[0]));
            }
            // `sensor` is dropped here, which releases GPIO23/24 for the
            // I²C driver.
        }
    }

    // 2. I²C needs pull-ups on both lines, and I²C modules bring their
    //    own. Read the lines with the Pi's weak pull-down on: a module's
    //    pull-ups (2.2–10 kΩ) win and the lines read high; an empty port
    //    (or an ultrasonic sensor, whose Echo idles low) reads low. Without
    //    this check the software I²C would wait out a timeout on every
    //    address of an empty bus.
    match (read_pulled_down("GPIO23"), read_pulled_down("GPIO24")) {
        (Ok(sda), Ok(scl)) if !i2c_lines_pulled_up(sda, scl) => return PairMode::Nothing,
        (Err(e), _) | (_, Err(e)) => return PairMode::Unknown(e),
        _ => {}
    }

    // 3. I²C: hand the two lines to the kernel's software I²C and probe.
    if let Err(e) = dtoverlay(&PORT_I2C_OVERLAY) {
        return PairMode::Unknown(e);
    }
    // The new /dev file needs a moment, and udev a moment more for its
    // permissions.
    for _ in 0..20 {
        if Path::new(&device).exists() {
            break;
        }
        sleep(Duration::from_millis(50));
    }
    sleep(Duration::from_millis(200));

    let found = scan_i2c(&mut LinuxI2cBus { bus: PORT_I2C_BUS });
    if found.is_empty() {
        // Give the lines back as GPIOs for the next ultrasonic check.
        let _ = dtoverlay(&["-r", "i2c-gpio"]);
        PairMode::Nothing
    } else {
        PairMode::I2c(found)
    }
}

/// How long the scan waits for flow pulses. At 300 pulses per litre even
/// 1 l/min gives 2–3 pulses in that time.
pub const FLOW_WINDOW: std::time::Duration = std::time::Duration::from_millis(500);

/// Check every line of the port once. Takes about a second, half of it
/// waiting for flow pulses.
#[cfg(target_os = "linux")]
pub fn scan() -> PortReport {
    use crate::sensors::{flow::Flow, Driver};
    use std::thread::sleep;

    // EXT1: count pulses for FLOW_WINDOW.
    let flow = match Flow::open() {
        Err(e) if is_busy(&e) => Finding::Unknown(BUSY_HINT.to_string()),
        Err(e) => Finding::Unknown(e),
        Ok(mut sensor) => {
            let _ = sensor.read(); // start counting from now
            sleep(FLOW_WINDOW);
            match sensor.read() {
                // values[0] is in ml/min (the Flow signal's unit).
                Ok(values) => Finding::Found(format!("pulse sensor, {:.0} ml/min", values[0])),
                Err(_) => Finding::Unknown(
                    "no pulses: a flow sensor shows itself only while water flows".into(),
                ),
            }
        }
    };

    // EXT2: whatever the kernel drivers report.
    let ds = ds18b20_ids(Path::new("/sys/bus/w1/devices"));
    let one_wire = if !ds.is_empty() {
        Finding::Found(format!("DS18B20 thermometer(s): {}", ds.join(", ")))
    } else if dht_driver_on_ext2(Path::new("/sys/bus/iio/devices")) {
        Finding::Unknown("DHT driver loaded on GPIO27; see the DHT card for readings".into())
    } else {
        Finding::Unknown("no one-wire driver loaded for GPIO27".into())
    };

    PortReport {
        flow,
        one_wire,
        pair: scan_pair(),
    }
}

#[cfg(not(target_os = "linux"))]
pub fn scan() -> PortReport {
    let why = || Finding::Unknown("only on the Raspberry Pi".to_string());
    PortReport {
        flow: why(),
        one_wire: why(),
        pair: PairMode::Unknown("only on the Raspberry Pi".to_string()),
    }
}

// ---------------------------------------------------------------------------
// Watching the port from inside the app
// ---------------------------------------------------------------------------
//
// Inside the UI the sensor threads already hold the flow and ultrasonic
// lines, so the watcher does not probe them itself: it reads their live
// state from the sensor board. For EXT3/EXT4 it cooperates with the
// ultrasonic thread: when the ultrasonic has not answered for a while, the
// watcher borrows the two lines (`ultrasonic::lend_lines`), checks for I²C
// pull-ups and, if there are some, switches the lines to I²C and lists the
// devices. When they are gone, it gives the lines back.

/// Time between looks at the port.
pub const WATCH_PERIOD: std::time::Duration = std::time::Duration::from_secs(3);

/// What the Sensors page shows: one line per sensor found.
#[derive(Clone, Debug, Default)]
pub struct Detected {
    /// "Ultrasonic on EXT3/EXT4", "I²C 0x68 MPU6050 gyroscope (port)", ...
    pub found: Vec<String>,
    /// Hints, such as "EXT1: the flow sensor shows itself only while water
    /// flows".
    pub notes: Vec<String>,
    /// Has the watcher finished its first look?
    pub ready: bool,
}

/// The watcher's latest result, shared with the screen.
pub type SharedDetected = std::sync::Arc<std::sync::Mutex<Detected>>;

/// What EXT3/EXT4 are being used as, and when to look for I²C again.
struct Pair {
    i2c: bool,
    /// Looks in a row in which the ultrasonic did not answer.
    silent: u32,
    /// Looks in a row in which the I²C bus was empty.
    empty: u32,
    /// Do not borrow the lines again before this (a failed look costs
    /// the ultrasonic half a second).
    next_try: std::time::Instant,
}

/// Start the watcher thread.
pub fn start_watch(board: &crate::sensors::SensorBoard) -> SharedDetected {
    let shared = SharedDetected::default();
    let result = std::sync::Arc::clone(&shared);
    let board = std::sync::Arc::clone(board);
    std::thread::Builder::new()
        .name("port watch".into())
        .spawn(move || watch(board, result))
        .expect("could not start the port watcher");
    shared
}

fn watch(board: crate::sensors::SensorBoard, shared: SharedDetected) {
    use crate::sensors::ultrasonic;
    use std::time::Instant;

    let port_bus = format!("/dev/i2c-{PORT_I2C_BUS}");
    // Left in I²C mode by an earlier run? Then start there.
    let already_i2c = Path::new(&port_bus).exists();
    ultrasonic::lend_lines(already_i2c);
    let mut pair = Pair {
        i2c: already_i2c,
        silent: 0,
        empty: 0,
        next_try: Instant::now(),
    };

    loop {
        let mut detected = Detected {
            ready: true,
            ..Default::default()
        };
        look_at_sensor_threads(&board, &mut detected, pair.i2c);
        look_at_pair(&board, &mut pair, &mut detected);
        look_at_one_wire(&mut detected);

        // The board's own I²C bus (GPIO2/3), as wired today.
        if Path::new("/dev/i2c-1").exists() {
            for device in scan_i2c(&mut LinuxI2cBus { bus: crate::hw::i2c::BUS }) {
                detected.found.push(i2c_line(&device, "board I²C"));
            }
        }

        *shared.lock().unwrap() = detected;
        std::thread::sleep(WATCH_PERIOD);
    }
}

/// "I²C 0x68 MPU6050 gyroscope (GY-521), on the port".
fn i2c_line(device: &I2cFound, place: &str) -> String {
    let name = device.name.unwrap_or("unknown device");
    format!("I²C 0x{:02x} {name}, {place}", device.address)
}

/// The sensors the app reads anyway: answering means connected.
fn look_at_sensor_threads(board: &crate::sensors::SensorBoard, detected: &mut Detected, pair_is_i2c: bool) {
    use crate::sensors::{Health, SensorId, SENSORS};
    let statuses = board.lock().unwrap().clone();
    for (info, status) in SENSORS.iter().zip(&statuses) {
        let ok = status.health(info.stale_after) == Health::Ok;
        match info.id {
            SensorId::Ultrasonic if ok => detected.found.push("Ultrasonic on EXT3/EXT4 (GPIO23/24)".into()),
            SensorId::Flow if ok => detected.found.push("Flow sensor on EXT1 (GPIO17)".into()),
            SensorId::Flow if status.enabled => detected
                .notes
                .push("EXT1: a flow sensor shows itself only while water flows".into()),
            SensorId::Dht22 if ok => detected.found.push("DHT-22 temperature / humidity (GPIO4)".into()),
            // The gyro shows up in the I²C lists.
            _ => {}
        }
    }
    if pair_is_i2c {
        detected.notes.push("EXT3/EXT4 are an I²C bus now; the ultrasonic waits until it is gone".into());
    }
}

/// Not on the Pi (a desktop build): nothing to switch.
#[cfg(not(target_os = "linux"))]
fn look_at_pair(_board: &crate::sensors::SensorBoard, _pair: &mut Pair, _detected: &mut Detected) {}

/// EXT3/EXT4: keep the ultrasonic, or switch to I²C, or switch back.
#[cfg(target_os = "linux")]
fn look_at_pair(board: &crate::sensors::SensorBoard, pair: &mut Pair, detected: &mut Detected) {
    use crate::sensors::{ultrasonic, Health, SensorId, SENSORS};
    use std::time::{Duration, Instant};

    if pair.i2c {
        let found = scan_i2c(&mut LinuxI2cBus { bus: PORT_I2C_BUS });
        pair.empty = if found.is_empty() { pair.empty + 1 } else { 0 };
        for device in &found {
            detected.found.push(i2c_line(device, "on the port"));
        }
        // Empty twice in a row: unplugged. Give the lines back.
        if pair.empty >= 2 {
            let _ = dtoverlay(&["-r", "i2c-gpio"]);
            ultrasonic::lend_lines(false);
            *pair = Pair {
                i2c: false,
                silent: 0,
                empty: 0,
                next_try: Instant::now() + Duration::from_secs(5),
            };
        }
        return;
    }

    // Is the ultrasonic answering?
    let info = &SENSORS[SensorId::Ultrasonic as usize];
    let answering = board.lock().unwrap()[SensorId::Ultrasonic as usize].health(info.stale_after) == Health::Ok;
    pair.silent = if answering { 0 } else { pair.silent + 1 };
    // Two silent looks (6 s) so a sensor that is just starting is left alone.
    if pair.silent < 2 || Instant::now() < pair.next_try {
        return;
    }

    // Borrow the lines and wait for the ultrasonic thread to let go.
    ultrasonic::lend_lines(true);
    std::thread::sleep(Duration::from_millis(300));
    let pulled_up = matches!(
        (read_pulled_down("GPIO23"), read_pulled_down("GPIO24")),
        (Ok(sda), Ok(scl)) if i2c_lines_pulled_up(sda, scl)
    );
    let found = if pulled_up && dtoverlay(&PORT_I2C_OVERLAY).is_ok() {
        wait_for_device(&format!("/dev/i2c-{PORT_I2C_BUS}"));
        let found = scan_i2c(&mut LinuxI2cBus { bus: PORT_I2C_BUS });
        if found.is_empty() {
            let _ = dtoverlay(&["-r", "i2c-gpio"]);
        }
        found
    } else {
        Vec::new()
    };

    if found.is_empty() {
        // Nothing on I²C either: the lines go back to the ultrasonic, and
        // the next look is in 20 s.
        ultrasonic::lend_lines(false);
        pair.next_try = Instant::now() + Duration::from_secs(20);
    } else {
        for device in &found {
            detected.found.push(i2c_line(device, "on the port"));
        }
        pair.i2c = true;
        pair.empty = 0;
    }
}

/// Wait until a new /dev file exists, and a moment more for udev to set
/// its permissions.
#[cfg(target_os = "linux")]
fn wait_for_device(path: &str) {
    use std::time::Duration;
    for _ in 0..20 {
        if Path::new(path).exists() {
            break;
        }
        std::thread::sleep(Duration::from_millis(50));
    }
    std::thread::sleep(Duration::from_millis(200));
}

/// EXT2, through the kernel's one-wire driver.
fn look_at_one_wire(detected: &mut Detected) {
    for id in ds18b20_ids(Path::new("/sys/bus/w1/devices")) {
        detected.found.push(format!("DS18B20 thermometer {id} on EXT2"));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;

    /// A pretend bus: which addresses answer, and what their registers hold.
    #[derive(Default)]
    struct FakeBus {
        present: Vec<u16>,
        registers: HashMap<(u16, u8), Vec<u8>>,
    }

    impl I2cBus for FakeBus {
        fn answers(&mut self, address: u16) -> bool {
            self.present.contains(&address)
        }
        fn read_registers(&mut self, address: u16, register: u8, buffer: &mut [u8]) -> Result<(), String> {
            let data = self.registers.get(&(address, register)).ok_or("no answer")?;
            buffer.copy_from_slice(&data[..buffer.len()]);
            Ok(())
        }
    }

    #[test]
    fn several_sensors_on_one_bus_are_all_named() {
        let mut bus = FakeBus {
            present: vec![0x23, 0x68, 0x76],
            ..Default::default()
        };
        bus.registers.insert((0x68, 0x75), vec![0x68]);
        bus.registers.insert((0x76, 0xD0), vec![0x60]);

        let found = scan_i2c(&mut bus);
        let names: Vec<_> = found.iter().map(|f| (f.address, f.name)).collect();
        assert_eq!(
            names,
            vec![
                (0x23, Some("BH1750 light sensor (probably)")),
                (0x68, Some("MPU6050 gyroscope (GY-521)")),
                (0x76, Some("BME280 temperature / humidity / pressure")),
            ]
        );
    }

    #[test]
    fn the_identity_register_tells_apart_chips_with_the_same_address() {
        let mut bus = FakeBus {
            present: vec![0x76],
            ..Default::default()
        };
        bus.registers.insert((0x76, 0xD0), vec![0x58]);
        assert_eq!(scan_i2c(&mut bus)[0].name, Some("BMP280 temperature / pressure"));
    }

    #[test]
    fn a_device_that_does_not_match_is_listed_as_unknown() {
        let mut bus = FakeBus {
            present: vec![0x68, 0x10],
            ..Default::default()
        };
        // Something at 0x68 that is not an MPU (wrong WHO_AM_I).
        bus.registers.insert((0x68, 0x75), vec![0x12]);
        let found = scan_i2c(&mut bus);
        assert_eq!(found.len(), 2);
        assert!(found.iter().all(|f| f.name.is_none()));
    }

    #[test]
    fn ads1115_is_recognised_by_its_power_up_config() {
        let mut bus = FakeBus {
            present: vec![0x48],
            ..Default::default()
        };
        bus.registers.insert((0x48, 0x01), vec![0x85, 0x83]);
        assert_eq!(scan_i2c(&mut bus)[0].name, Some("ADS1115 analogue input"));
    }

    #[test]
    fn known_chips_use_normal_addresses() {
        for chip in KNOWN_I2C {
            for &a in chip.addresses {
                assert!((I2C_FIRST..=I2C_LAST).contains(&a), "{} {a:#x}", chip.name);
            }
        }
    }

    #[test]
    fn one_wire_devices_are_read_from_sysfs() {
        let dir = std::env::temp_dir().join(format!("pid-detect-test-{}", std::process::id()));
        let w1 = dir.join("w1");
        let iio = dir.join("iio");
        fs::create_dir_all(w1.join("28-0000075a1b2c")).unwrap();
        fs::create_dir_all(w1.join("w1_bus_master1")).unwrap();
        fs::create_dir_all(iio.join("iio:device0")).unwrap();
        fs::write(iio.join("iio:device0/name"), "dht11@1b\n").unwrap();

        assert_eq!(ds18b20_ids(&w1), vec!["28-0000075a1b2c".to_string()]);
        assert!(dht_driver_on_ext2(&iio));
        assert!(ds18b20_ids(&dir.join("missing")).is_empty());

        fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn report_lists_every_line() {
        let report = PortReport {
            flow: Finding::Unknown("no pulses".into()),
            one_wire: Finding::NotFound,
            pair: PairMode::I2c(vec![I2cFound {
                address: 0x68,
                name: Some("MPU6050 gyroscope (GY-521)"),
            }]),
        };
        let text = report.to_string();
        for part in ["EXT1", "EXT2", "EXT3/4", "/dev/i2c-3", "0x68  MPU6050"] {
            assert!(text.contains(part), "missing {part} in\n{text}");
        }
    }

    #[test]
    fn i2c_is_tried_only_with_both_lines_pulled_up() {
        assert!(i2c_lines_pulled_up(true, true));
        assert!(!i2c_lines_pulled_up(true, false)); // e.g. ultrasonic Echo idles low
        assert!(!i2c_lines_pulled_up(false, false)); // empty port
    }

    #[test]
    fn the_i2c_overlay_uses_the_ultrasonic_pins() {
        use crate::sensors::ultrasonic::{ECHO_LINE, TRIG_LINE};
        // EXT3 = Trig = SDA, EXT4 = Echo = SCL.
        assert_eq!(TRIG_LINE, "GPIO23");
        assert_eq!(ECHO_LINE, "GPIO24");
        assert!(PORT_I2C_OVERLAY.contains(&"i2c_gpio_sda=23"));
        assert!(PORT_I2C_OVERLAY.contains(&"i2c_gpio_scl=24"));
    }
}
