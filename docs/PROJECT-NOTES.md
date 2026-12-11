# Raspberry Pi PID controller: project notes

These notes collect the decisions, findings and open questions from the planning sessions (12 November 2026), plus
an earlier ESP32 feasibility study (21 October 2026). This repository is the warm-up demo. The notes describe the real
project it prepares for.

Library versions and maintenance status were checked against crates.io and GitHub on **26 November 2026**. Everything
else is from the planning sessions. Hardware behaviour marked *unverified* has not been tried on the real parts yet.

**Update, 26 November 2026:** the screen, touch and the UI are now running on the real Pi. What was decided and
verified that day is in [§11](#11-bring-up-on-the-pi-26-november-2026). The step-by-step setup is in
[`PI-SETUP.md`](PI-SETUP.md), and every pin in [`IO-MAP.md`](IO-MAP.md).

**Update, 10 December 2026:** the MCP4725 DAC is dropped from the project and its code removed (`src/outputs/dac.rs`,
the "DAC" output choice and card). Mentions of it below are history. The external port is now four lines with dual-use
EXT3/EXT4 (ultrasonic or I²C) and autodetection in the app: see [`IO-MAP.md`](IO-MAP.md) §7.

**Update, 9 December 2026:** a cascade controller (level → flow → pump) can be chosen as the input, and the VMA409
board has its own wiring picture; see [§12 "Cascade controller"](#cascade-controller-9-december).

**Update, 8 December 2026: start here when you continue.** Pump wiring findings, the panel buttons, the external
sensor port plan and the checklist for the next session on the Pi are in
[§12](#12-handoff-8-december-2026-pumps-buttons-external-port).

## 1. Goal and requirements

- A PID controller built on a **Raspberry Pi 4B with 1 GB RAM**, in a Fibox EKPE 130 G enclosure.
- **Live graphs and PID controls on a local touchscreen**, with a web page as an optional addition.
- **Demonstration rig:** water pumps, used to show different PID controller options with several sensors.
- **Switchable main sensor**, and **several sensors at once**.
- **External use:** the box should also work as a general-purpose PID controller for an externally connected sensor.
  Sensors added this way do not have to fit the pump demo.
- **Screen:** Raspberry Pi Touch Display 2 (5 inch), 720 × 1280, DSI, with touch.
- **Language:** Rust. The owner knows C++ well and has not used Rust before.

## 2. Hardware (component list, option A)

| Part | Role in the project |
|---|---|
| Raspberry Pi 4B, 1 GB | Controller, UI and web server |
| Raspberry Pi Touch Display 2, 720 × 1280 DSI | Local screen and touch input |
| RCWL-1601 ultrasonic sensor (3–5.5 V) | Water level (trigger pulse, echo timing) |
| YF-S401 flow sensor (5–24 V, 0.3–6 l/min) | Flow (pulse counting) |
| DHT-22 temperature and humidity sensor | Monitoring only (see §6) |
| GY-521 (MPU6050) accelerometer and gyroscope | Role in the rig not decided yet |
| VMA409 motor driver (5–35 V) | Drives the demo pumps with PWM (two channels) |
| MCP4725 DAC | Analogue output, planned as the external controller output |
| Keypad (3×4) | Number entry for values, alongside the sliders; wired straight to 7 GPIOs |
| E-stop, on/off switch, 5 panel buttons (Reset, Settings, Kp, Ki, Kd) | Safety and panel controls (status LEDs dropped 1 Dec 2026); buttons have a driver since 8 Dec 2026, the e-stop sense since 11 Dec 2026 |
| HDR-15-5 and HDR-60-5 (5 V DIN-rail supplies), fuses, AC connector and cable, DC-to-USB | Power |
| 30 mm 5 V fan | Enclosure cooling |
| WAGO connectors, pin headers, jumper wires, SD card | Wiring and storage |

## 3. Software stack and why

**Recommendation: one Rust program** that runs the control loop, talks to the sensors, draws the local screen directly
(no desktop) and serves the optional web page. There is no Python in the plan.

| Layer | Choice |
|---|---|
| OS | Raspberry Pi OS Lite 64-bit, no desktop |
| Hardware I/O | **Chosen:** `gpiocdev` for GPIO, plus the kernel's own drivers (DHT through IIO, PWM through sysfs, I2C through `/dev/i2c-1`). See §11 |
| Local UI | Slint on its `linuxkms` backend, with touch input |
| Web add-on | `axum` with a WebSocket, and a static page using uPlot embedded in the binary |
| Config and logs | TOML for profiles, gains and setpoints; CSV for run logs |
| Build | Cross-compile for `aarch64-unknown-linux-gnu`, then copy the binary to the Pi over SSH |

**Alternatives considered:**

- **Python with Qt or pyqtgraph** would fit in 1 GB. The drawback is timing jitter: garbage-collection pauses and
  a GUI sharing the process with the control loop. It is the fallback if Rust proves too steep.
- **A web UI in a Chromium kiosk as the main screen** is too heavy: Chromium alone takes 300–400 MB on a 1 GB board and
  starts slowly.
- **Rust native** uses roughly 30–60 MB of RAM, has no GC pauses, starts in seconds and deploys as one file. All of
  these are estimates; nothing has been measured on the Pi yet. *Measured: 92 MB resident, of which 26 MB is the
  app's own; about 5–8 % of one core with the plot running.*
- **Python for the sensors with Rust for the screen** was asked about and rejected. The ultrasonic and flow sensors
  depend on precise pulse timing, and a separate process would bring the jitter back. It would also add a second
  language and a link between the two programs that can fail. The split is still possible if writing drivers in
  Python is preferred.
- **Go for the core** with the same web page was suggested as a gentler middle route if Rust felt too much.

## 4. Architecture

### Control core

1. **Control thread at a fixed 50–100 Hz** with real-time priority: read the process variable, compute the PID
   output, write the actuator.
2. **PID core features:**
   - derivative on measurement, with a filter;
   - anti-windup;
   - output limits;
   - bumpless auto/manual switching;
   - direct or reverse acting.
3. **A simulated plant** sits behind the same trait as the real hardware. The whole program can then be developed and
   tuned on a normal computer, as this demo does with its water tank.
4. **A ring buffer of samples** feeds both the screen (about 30 fps) and the WebSocket (batched at 10–20 Hz).
5. **Plain threads and channels** in the control core, with no async. `async`/`tokio` stays inside the web server.

### Sensors as interchangeable signals

- **One thread per sensor, each at its own rate.** For example: ultrasonic at 20 Hz, flow at 10 Hz, DHT-22 at 0.5 Hz.
- **Each thread publishes a signal:** value, unit, timestamp and a health flag.
- **The control loop reads signals by name.** Changing the main sensor is a runtime setting, not a code change.
- **Switching sensors is bumpless:** the integral is re-initialised so the pump does not jump.
- **A stale or failed signal drops the loop to manual** with a safe output, and the screen shows why.

### Generic channels and profiles (for the external-controller use)

- **Inputs are generic channels:** anything that yields a number (pulse frequency, echo time, an I2C device).
- **Outputs are generic too:** PWM through the VMA409, or an analogue voltage through the MCP4725.
- **Each input gets two-point calibration** (raw value to engineering units), so an unknown sensor still plots
  meaningfully.
- **A profile ties channels together:** inputs, output, controller mode, gains, limits, direction and safe output
  value.
  - "Pump demo" ships as a ready profile.
  - "External" profiles are created on the screen and saved as TOML.
- **Sensors are chosen from a list of supported drivers.** Adding a new type means adding one small driver file.

### Controller modes to demonstrate

1. **Single loop:** P, PI, PD or PID on any chosen sensor. Anti-windup and the derivative filter can be toggled so
   their effect shows on the graph.
2. **Cascade:** the level controller sets a flow target and a faster inner loop holds that flow. This is the classic
   two-sensor demo and fits the ultrasonic plus flow sensors.
3. **Feedforward:** PID on one sensor plus a correction from a second, such as a measured disturbance flow.
4. **Monitoring only:** other sensors are plotted alongside without affecting the output.

Possible extras later: relay auto-tuning, and saved presets ("sluggish", "aggressive", "oscillating").

### Safety

- **The e-stop must cut actuator power in hardware.** Software only observes it.
- **Outputs go to a safe state on exit or crash,** backed by a watchdog.

### Planned code layout

The code is planned as separate crates in one Cargo workspace:

- `pid`: pure maths, fully unit-tested;
- `plant-sim`;
- `drivers`;
- `ui`;
- `web`.

Start with `pid` and the simulator; that is the easiest Rust in the project.

## 5. The screen on Raspberry Pi OS Lite

Pi OS Lite has no desktop, but the kernel still provides full graphics and input drivers. The program uses them
directly instead of going through a window manager.

- **Display:** the panel is a DRM/KMS device (`/dev/dri/card0`). Slint's `linuxkms` backend opens it, renders with
  the Pi's GPU through OpenGL ES and shows frames fullscreen.
- **Touch:** the touch controller is an input device under `/dev/input/`, which Slint reads through `libinput`.
- **Permissions:** the service user must be in the `video`, `render` and `input` groups.

### Setup steps

1. **Cabling:** connect the panel to the Pi 4's 15-pin DSI connector. The Touch Display 2 box should include a Pi 4
   cable as well as the Pi 5 one; check when it arrives.
2. **Power:** the panel takes 5 V and GND from the GPIO header. Reserve those two pins when planning sensor and fan
   wiring.
3. **Graphics driver:** keep `dtoverlay=vc4-kms-v3d` in `/boot/firmware/config.txt` (the default).
4. **Panel overlay:** current releases normally detect the panel automatically. If not, add
   `dtoverlay=vc4-kms-dsi-ili9881-5inch`. The same overlay also handles touch. *Verified: auto-detection did not work
   on the Pi 4; the overlay was needed.*
5. **Runtime libraries:** install Mesa (GBM/EGL), `libinput`, `libudev` and `libxkbcommon` with `apt`.
6. **Build and run:** enable Slint's `backend-linuxkms-noseat` feature (available in Slint 1.19) and run with
   `SLINT_BACKEND=linuxkms`. *Verified with `SLINT_BACKEND=linuxkms-femtovg` and the `kms` cargo feature.*
7. **Rotation:** for landscape mounting, set `SLINT_KMS_ROTATION=90` or `270`.
8. **Autostart:** start the program from a systemd service at boot and disable the login prompt on that screen.

### Things to know

- **Touch rotation is unverified.** It is not known whether touch follows the display rotation automatically. If it
  does not, the panel overlay accepts touch-axis swap and invert options. *Verified for portrait: touch matches the
  display with no settings. Landscape is still untested.*
- **There is no on-screen keyboard.** Gains and setpoints are typed on the physical 3×4 keypad (tap the value first;
  see [`IO-MAP.md`](IO-MAP.md)), or set with the sliders.
- **The pixels are small: about 290 per inch.** Run Slint with a scale factor of about 2, which gives a working area of
  roughly 360 × 640 logical pixels (640 × 360 in landscape). That fits one plot and a row of controls per page, so
  plan several simple pages rather than one dense screen:
  - main page: live plot, mode and sensor selectors, setpoint, auto/manual switch;
  - second page: gains and toggles.
- **The same UI runs in a normal window on a Mac or PC,** so it can be built against the simulator first. This demo's
  `src/bin/ui/` already works this way.
- **Don't compile on the Pi.** It is slow with 1 GB, so cross-compile on another machine. Cross-compiling against the
  system libraries is a little fiddly to set up the first time. *Found: compiling on the Pi works with `-j1`, and
  rebuilds after code changes take about 1–1.5 minutes. The first build is the slow part, and two parallel jobs run
  out of memory. Cross-compiling from Windows (WSL2) is planned, see [`PI-SETUP.md`](PI-SETUP.md).*

## 6. Rust libraries for the parts (checked 26 November 2026)

| Part | Crate (latest version) | `embedded-hal` version | Notes |
|---|---|---|---|
| Pi GPIO, I2C, PWM | `rppal` 0.22.1 (December 2024) | 1.0 and 0.2 | **The GitHub repo is archived** (last push July 2025): it still works on the Pi 4 but gets no fixes |
| Pi GPIO, I2C, SPI, serial (fallback) | `linux-embedded-hal` 0.5.0 (August 2026) | 1.0 only | Maintained by the Rust Embedded working group; uses the kernel's standard GPIO character device and `i2c-dev`. No PWM: hardware PWM then goes through the kernel PWM overlay and `/sys/class/pwm` |
| MCP4725 DAC | `mcp4725` 0.4.3 | 0.2 | Writing a value is only a 2–3 byte I2C write, so a small own driver is an option |
| GY-521 (MPU6050) | `mpu6050` 0.1.6 (2022) | 0.2 | Old but usable |
| ADS1115 ADC (if added) | `ads1x1x` 0.3.0 | 1.0 | Well maintained |
| DHT-22 | `dht-sensor` 0.3.0 | 1.0 | Readings sometimes fail under Linux because of timing, so retry, and never use it as a loop's process variable |
| RCWL-1601 ultrasonic | `hc-sr04` 0.1.2 exists (same protocol) | n/a | Plan: write our own (trigger pulse, time the echo with kernel GPIO edge timestamps) |
| YF-S401 flow sensor | none needed | n/a | Count pulses per second |
| VMA409 motor driver | none needed | n/a | One PWM pin and two direction pins per motor |
| Keypad | `keypad` 0.2.2 (2022) | 0.2 | Not used: our own scanner on `gpiocdev` (`src/keypad.rs`) |
| UI | `slint` 1.19.1 | n/a | Has `backend-linuxkms-noseat` |
| Web | `axum` 0.8.9, `tokio` 1.54 | n/a | Web page only |
| Config | `serde` 1.0, `toml` 1.2 | n/a | Profiles and settings |

**Compatibility finding:** `mcp4725`, `mpu6050` and `keypad` are written against **`embedded-hal` 0.2**, while
`linux-embedded-hal` 0.5 provides only 1.0.

- **With `rppal`:** it implements both versions, so all of these drivers plug in as they are. That is the simplest
  start, despite the archive status.
- **With `linux-embedded-hal`:** the 0.2 drivers need a compatibility adapter (for example `embedded-hal-compat`), or
  small drivers of our own. All three devices are simple enough for that.

Most Rust sensor drivers target the common `embedded-hal` interface, so a driver written for a microcontroller also
works on the Pi.

**Hardware gaps:**

- **No analogue inputs.** The Pi has none and the list has no ADC, so an external sensor must be digital (pulses, I2C
  and so on). Most industrial sensors output 0–10 V or 4–20 mA. To support them, add an **ADS1115** (I2C, 4 channels,
  a few euros) with a divider or shunt resistor; the software cost is one driver.
- **No 0–10 V output.** The MCP4725 outputs at most 0–5 V, or 0–3.3 V if powered from the Pi's 3.3 V rail. Driving a
  0–10 V actuator input needs a small op-amp stage.

## 7. Rust learning path (for a C++ programmer)

Topics 1–4 are enough to write the PID core and the simulator.

| # | Topic | C++ comparison | Where it is used |
|---|---|---|---|
| 1 | Ownership, moves, borrowing (`&`, `&mut`) | `unique_ptr` and move semantics by default, with references checked by the compiler | Everywhere; the one genuinely new idea |
| 2 | `struct`, `enum` with data, `match`, `Option`, `Result`, `?` | Replace null, exceptions and `std::variant` | Controller modes, sensor read errors |
| 3 | Traits, generics, `Box<dyn Trait>` | Abstract classes and templates | Sensor and output channels |
| 4 | Cargo, modules, workspaces, `#[test]` | CMake, a package manager and a test framework in one | Project layout, PID tests |
| 5 | Threads, `Arc`, `Mutex`, channels, atomics | `std::thread`, `shared_ptr`, `std::mutex`, but data races are compile errors | Sensor threads, control loop, UI data |
| 6 | `serde` with TOML, `anyhow`/`thiserror` | No direct equivalent | Profiles, config, readable errors |
| 7 | Slint `.slint` markup, properties, callbacks, updating the UI from another thread | Similar to QML | The screen |
| 8 | `async`/`tokio` basics | Coroutines | The web page only, so learn it last |

- **Skip for now:** writing macros, `unsafe`, advanced lifetimes and `Pin`.
- **When lifetime annotations get painful:** let the struct own its data.
- **Material:**
  - The Rust Book, chapters 1–10, then 15–18 when threads and traits come up;
  - Rustlings, for ownership;
  - the Slint tutorial, for topic 7.

**Tooling:**

- `rustup` installs and updates Rust. `rustup target add aarch64-unknown-linux-gnu` adds the Pi target.
- Cargo builds, tests and runs. `cargo add <crate>` adds a dependency.
- `Cargo.lock` pins exact versions, so the Pi build matches the development build.
- Libraries come from crates.io, with documentation on docs.rs.
- Cargo manages only Rust libraries; the system libraries for the screen still come from `apt`.

## 8. Earlier study: ESP32 with a web page (21 October 2026)

Before the Pi, PID on an ESP32 with MicroPython was studied. Its conclusions still matter for the web page:

- **It was feasible:** MicroPython 1.29 with Microdot (asyncio, WebSocket) and uPlot, ideally on an ESP32-S3. The
  board serves the page itself, and graphs and sliders sync both ways.
- **Traffic is tiny.** 100 Hz × 7 channels as float32 is about 3.3 KB/s; a frame every 50 ms is about 166 bytes. The
  bottleneck there was MicroPython's single thread and GC pauses, not Wi-Fi.
- **Realistic loop rate beside a web server:** 50–100 Hz for motors and light, 1–10 Hz for temperature. MicroPython
  has no second core for user code.
- **The JavaScript can stay minimal.** A working page was about 30 lines (2.2 KB): WebSocket, two uPlot graphs,
  sliders, CSV export. The form was generated from a parameter table, so new parameters need no JavaScript changes.
- **Recommended page design:** send batches every 50 ms in a binary format, keep the history in the browser, and keep
  about a 5 s ring buffer on the device.
- **Known problem (reported on GitHub, not reproduced):** Microdot 2.6.0 with MicroPython 1.27 on a classic ESP32 in
  station mode failed to complete TCP handshakes.
- **Don't expose the board to the internet.** If telemetry must leave the local network, send it outgoing only, for
  example MQTT or an occasional HTTPS POST.

The Pi plan keeps the same web design (uPlot, WebSocket, batched binary frames) and moves the rest to Rust on the Pi.

## 9. Status

| Phase | State |
|---|---|
| 0. Warm-up demo (this repo): PID against a simulated tank, terminal and Slint window with live plot and sliders | **Done** (12 November 2026). 12 unit tests pass on Linux. The window was rendered off-screen for the README screenshot; clicking through it on macOS was not tested |
| 1. Skeleton: `pid` crate, simulated plant, unit tests | Not started; the demo's `src/pid.rs` and `src/plant.rs` are the starting point |
| 2. Local UI: live plot of setpoint, measured value and output; gain and setpoint editing | **Running on the Touch Display 2** (26 November 2026): Control, Tuning, Sensors and Stats pages; auto/manual, input and output selection, disturbance, P/PI/PD/PID, action, anti-windup, D filter, limits; live system stats. Starts at boot (`deploy/pid-ui.service`) |
| 3. Real drivers: one sensor and one actuator first | Drivers written for ultrasonic, flow, DHT-22, MPU6050, both pumps, the DAC, the 3×4 keypad and the 5 panel buttons. The flow sensor gave pulses on the rig; the rest is not yet tried on the real parts. See [`IO-MAP.md`](IO-MAP.md) and §12 |
| 4. Web page | Not started |
| 5. Logging, saved profiles, systemd autostart, safety behaviour, watchdog | Not started |

## 10. Open questions

- How many pumps, and is there one tank or two? This decides the simulator and how realistic the cascade demo is.
- Is the MCP4725 the external controller output, with the VMA409 only for the demo pumps?
- What does the GY-521 measure in the rig?
- Is the screen mounted portrait or landscape? (The UI is portrait for now.)
- Should analogue external sensors (0–10 V, 4–20 mA) be supported? That means adding the ADS1115.
- Is the web page view-only, or may it change gains? Control over the network needs authentication and more care.
- ~~`rppal` or `linux-embedded-hal`?~~ Neither: `gpiocdev` plus kernel drivers and small drivers of our own (§11).
- ~~Keypad: MCP23017 expander or on-screen pad?~~ Neither: the status LEDs were dropped, which frees enough GPIOs to
  wire the 3×4 keypad directly ([`IO-MAP.md`](IO-MAP.md)).
- Pulses per litre of the WPSE470 flow sensor: sellers give 3.33 ml per pulse (300 per litre, now in the code); still to be checked with a jug (§12).

## 11. Bring-up on the Pi (26 November 2026)

### Software as built

```mermaid
flowchart TB
    subgraph app["One Rust program: target/release/ui"]
        UI["UI thread<br/>Slint, linuxkms, touch"]
        CTRL["Control thread<br/>PID at 20 Hz"]
        SENS["4 sensor threads<br/>own rate each"]
        STATS["Stats thread<br/>parked unless its tab is open"]
        SB[(SensorBoard)]
        OB[(OutputBoard)]
        SH[(Settings and history)]
    end
    SENS --> SB --> CTRL
    UI -->|settings| SH --> CTRL
    CTRL -->|samples| SH --> UI
    CTRL --> OB --> UI
    SB --> UI
    STATS --> UI
    CTRL -->|"sysfs PWM, I2C"| HW["Pumps, DAC"]
    SYSTEMD["systemd: pid-ui.service"] -->|"start at boot, restart on crash"| app
    SYSTEMD -->|"after stop: ui --safe-outputs"| HW
```

### Decisions

- **GPIO and drivers:** not `rppal` (archived) nor `linux-embedded-hal`, but:
  - `gpiocdev` for GPIO: maintained, and gives kernel-timestamped edge events, which the ultrasonic and flow drivers
    rely on;
  - the kernel's own drivers where they exist: DHT through the `dht11` IIO driver, PWM through sysfs, I2C through
    `/dev/i2c-1`;
  - small own drivers for the MPU6050 and MCP4725 (a few register reads and writes each), which avoids the
    `embedded-hal` 0.2/1.0 mismatch completely.
- **Pin plan:** chosen to keep I2C, hardware PWM (GPIO12/13) and the serial console (GPIO14/15) free. Details in
  [`IO-MAP.md`](IO-MAP.md).
- **VMA409 direction inputs wired fixed**, PWM on the enable inputs only. The pumps run one way, and this saves four
  pins.
- **Pump B is the disturbance**, set by hand, so the demo shows load rejection.
- **Monitoring only:** the DHT-22 (as planned) and the GY-521 (until its role is decided).
- **Four pages** instead of two: Control, Tuning, Sensors, Stats. One page could not hold everything at a
  touch-friendly size.

### Findings

- **The ribbon cable must be in the DISPLAY port.** In the CAMERA port the kernel reports `-121` on the panel's I2C
  bus and no display output appears at all, not even HDMI.
- **`/sys/class/pwm/pwmchip0` is the touchscreen backlight**, not GPIO PWM. The pump driver finds the right block by
  its hardware address.
- **The kernel names the DHT device `dht11@4`**, not `dht11`. An early driver version missed it.
- **The Pi 4 cannot measure current or input power.** `vcgencmd pmic_read_adc` is Pi 5 only. The Stats tab shows
  under-voltage and throttling flags instead.
- **The serial console runs on GPIO14/15** (`console=serial0` in `cmdline.txt`), so those pins stay free.
- **The panel's I2C bus is internal** (bus 10, through the ribbon cable), so it does not use GPIO2/3.

### Not done yet

- Kernel lines in `config.txt` for I2C, the DHT driver and PWM (waiting for approval).
- Testing every driver on the real parts.
- Cascade and feedforward modes; e-stop sense on the real part (code done 11 Dec 2026); buttons on the real panel; external sensor port (IO-MAP section 7); on-screen calibration; saved profiles; watchdog.
- The keypad on the real part (code done: check the pin order, then each key on the Sensors page card).

## 12. Handoff, 8 December 2026: pumps, buttons, external port

What was found and built on 8 December 2026, and what to do next on the Pi. Pull first (`git pull --ff-only`), then
rebuild and restart the UI as in [`PI-SETUP.md`](PI-SETUP.md).

### Done in code (tests pass, not yet tried on the real parts)

- **Keypad** (`src/keypad.rs`, `src/bin/ui/entry.rs`): tap a value, type it, `#` sets it, `*` is the point.
- **Panel buttons** (`src/buttons.rs`, `src/bin/ui/panel.rs`): Reset GPIO5 (pin 29), Settings GPIO6 (31), Kp GPIO16
  (36), Ki GPIO26 (37), Kd GPIO25 (22). Settings goes to the next page. Kp, Ki and Kd open that gain for the keypad
  (Ki and Kd also switch their term on if the mode lacks it). Reset cancels typing, or else restores the starting
  tuning and clears the integral. One leg of each button to its GPIO, the other to GND. NO or NC both work, because
  the resting level is learnt at start-up. Details: [`IO-MAP.md`](IO-MAP.md) "Panel buttons".
- **Pin pictures from code:** `src/pinout_svg.rs` draws `docs/images/pinout.svg` (current) and
  `docs/images/pinout-suggested.svg` from the tables in `src/pins.rs`. `cargo test` fails when a picture is stale; fix
  with `UPDATE_PINOUT=1 cargo test --lib svg`. The Sensors page has a **Current / Suggested** switch on the pin map.
- **Flow calibration** changed from 450 to **300 pulses per litre**. Sellers give the WPSE470 as 1–30 l/min,
  4.7–15 V, about 3.33 ml per pulse.

### Pump wiring findings (VMA409 = L298N board)

The VMA409 does not make power. It switches a **separate pump supply**. The Pi sends only the 3.3 V PWM signals.

| VMA409 | Connect to |
|---|---|
| VMS terminal | Pump supply +, through a **fuse (2–3 A)** and the **e-stop** (the e-stop must cut this line) |
| GND terminal | Pump supply −, **and** Pi GND (common ground) |
| 5V terminal | Nothing. Never to the Pi's 5 V |
| ENA | Pi GPIO12 (pin 32), pump A speed. **Remove the ENA jumper** |
| ENB | Pi GPIO13 (pin 33), pump B speed. **Remove the ENB jumper** |
| IN1, IN3 | High: the Pi's 3.3 V (as in IO-MAP), or the board's own +5V header pin, which needs no wire to the Pi |
| IN2, IN4 | GND |
| Header GND | Pi GND, pin 34 (next to 32 and 33) |
| MOTOR A / MOTOR B | Pump A (fills the tank, controller output) / pump B (drains it, disturbance). Swap a pump's leads if its flow is weak |

Cautions:
- **The L298N drops about 2 V.** A 12 V supply gives about 10 V at the pump, which is fine. **The rig's pump supply
  is 7 V and cannot go higher (owner, 11 December 2026):** the pumps get about 5 V at full duty and start only at about
  50 % (the software's `PUMP_START`, an estimate); and 7 V is the bottom of the 5V_EN range, so measure VMS with the
  pumps running and, if it sags below 7 V, remove 5V_EN and feed 5 V into the 5V screw. A logic-level MOSFET per pump
  would give the pumps nearly the full 7 V. With a 5 V supply (the
  HDR-60-5 is the only supply on the parts list), the pump gets about 3 V, and the board's 78M05 regulator stops
  working below about 7 V: remove the 5V_EN jumper and feed 5 V into the board's 5V terminal too. For 5 V pumps, a
  logic-level MOSFET per pump on the low side, with a diode across each pump, works much better.
- **Keep 5V_EN on** for a 7–12 V supply. Remove it above 12 V.
- **Check the green jumper strip** at the bottom of the board. On this board style it usually enables 10 kΩ pull-ups
  to 5 V on the inputs. If ENA or ENB has one, a pump can run at full speed while the Pi boots. With the board powered
  alone and the ENA/ENB jumpers off, measure ENA to GND: 0 V or floating is good, 5 V means remove that jumper.
- Twist each pump's two wires and keep them away from the Echo and flow-signal wires. A 100 nF capacitor across each
  pump's terminals helps the sensors.

### Sensors

- **Flow sensor (WPSE470)** gave pulses when connected. Its signal swings to its supply, so on 5 V it needs the
  10 kΩ / 20 kΩ divider into GPIO17 (or the level shifter of the external port). It cannot see less than about
  1 l/min: for flow control, set *Output minimum* to where the flow reading appears. It belongs in pump A's outlet
  line, arrow along the flow, horizontal, full of water. One listing gives a ¾″ thread with 8 mm hose barbs: check this
  against the pump tubing.
- **Ultrasonic (RCWL-1601):** on 3.3 V, pointing straight down, at least 3 cm above the highest water level, away from
  walls and from the inflow's splash; the tank should be about 10 cm wide or more. The code assumes 40 cm from the
  sensor to the tank bottom: measure it and change it.

### Suggested external sensor port (not wired)

Four fixed GPIOs to one socket on the box, through a 4-channel level shifter (LV 3.3 V, HV 5 V), with 5 V and GND:
EXT1 GPIO17 (flow), EXT2 GPIO27 (one-wire: DHT-22, DS18B20), EXT3 GPIO23 and EXT4 GPIO24 (ultrasonic Trig and Echo).
Flow and ultrasonic keep today's pins, so moving them to the port needs no code change. I²C stays on the board; an
I²C extender can bring it out later on GPIO2/3. Autodetection of the connected sensor is designed (IO-MAP §7) but not
written.

### Demo plan

1. **Level control:** ultrasonic level → PID → pump A, pump B drains at the Pump B slider's rate (50–100 %, or Random every 10 s). This is already
   in the code. Main demo.
2. **Flow control:** flow → PID → pump A. Fast; good for showing P, I and D. Already in the code.
3. **Cascade:** level loop sets the flow setpoint, a flow loop drives pump A. Written on 9 December (see below);
   not yet tried on the rig.

### Later on 8 December, on the Pi

- **Screen fixes:** the Control page no longer pushes the tab bar off the bottom (the logo now shares a row with the
  SIMULATED / LIVE badge; the plot's minimum height is 110 px). The scrolling pages (Sensors, Tuning) are locked to
  the screen width, so they no longer slide sideways.
- **VMA409 wiring** is fully written up in [`IO-MAP.md`](IO-MAP.md) "VMA409 motor driver": board layout (blue blocks
  MOTOR A, power, MOTOR B), why IN1/IN2 are needed, why the shared ground, the 5V_EN jumper modes, the minimum wiring
  for one pump, and how to test pump A by hand.
- **Seen on the real board (photo):** the 5V_EN jumper is on, so the regulator expects 7–12 V on VMS. The black
  6-pin signal header already has six wires: find where they go before connecting the Pi, because the plan uses only
  ENA, ENB, 3.3 V and GND from the Pi (IN2/IN4 are links to the board's GND). The print by the blue terminals and the
  green 4-jumper strip (pull-ups or current sense, "CSA"?) still has to be read.
- Pins 1 and 17 (3.3 V) can each feed several parts; everything planned draws about 10 mA. The buttons can share one
  GND wire (pin 30).

### Cascade controller (9 December)

Chosen with **Input** on the Control page: **Cascade, simulated** (the model tank and its pump flow, works anywhere)
or **Cascade: level + flow** (ultrasonic level and the WPSE470 on the rig). Code: `src/cascade.rs` (four tests), wired
into `src/bin/ui/control.rs`.

```text
level setpoint -> [outer PID: level] -> flow setpoint (0..Max flow) -> [inner PI: flow] -> pump A
                        ^ ultrasonic level, cm                              ^ flow sensor, l/min
```

- **Outer loop = the Tuning page as before** (mode, Kp/Ki/Kd, action, anti-windup, D filter). Its output is a
  fraction of *Max flow*, so its gains are in the same units as the single level loop and the starting gains work.
  The Kp/Ki/Kd panel buttons edit these.
- **Inner loop:** a PI with its own *Kp flow* (default 0.020) and *Ki flow* (0.10), and *Max flow* (10 l/min), in a
  section at the bottom of the Tuning page that appears only in cascade. No D: the flow reading is noisy. The output
  limits limit the pump. Reset restores these too.
- **Why it helps on the rig:** the inner loop absorbs what makes a pump's flow per percent uncertain (dead zone below
  30–50 %, supply voltage sag, air in the line, head). Since 11 December 2026 the simulator's pumps stall below 50 %
  like the rig's (`WaterTank::with_dead_zone`); otherwise they are linear, so the cascade still looks much like the
  single loop there; the bigger difference shows with real pumps.
- **Speed:** the real flow sensor updates every 0.5 s, so the inner loop cannot be fast; the defaults were picked to
  stay stable at that rate (the simulated flow reading gets the same 0.5 s lag). Keep the level loop several times
  slower. Tune the inner loop first: Manual off, level setpoint fixed, watch the green flow line follow "flow Y" in the
  status line.
- **Anti-windup across loops:** while the pump is pinned at a limit and the flow is still short, the level loop's
  integral is held, so it does not wind up while nothing can change.
- **Manual:** both loops track the hand-set output (the level loop takes the measured flow as its output), so going
  back to auto does not jump.
- **On the rig, needs first:** both sensors reading, pump A working, flow calibrated (checklist step 7), and a pump
  that delivers more than the flow the level needs (the status line shows it).

### VMA409 picture (9 December)

`docs/images/vma409.svg`, drawn from `src/vma409_svg.rs` in the same style as the pin pictures: the blue screw blocks
(MOTOR A, power, MOTOR B), the 6-pin header with the ENA/ENB jumpers marked "off", the 78M05 and 5V_EN, and what each
terminal connects to. A test checks its Pi pins against `src/pins.rs`. It is in IO-MAP's VMA409 section. All pictures
are regenerated with `UPDATE_PINOUT=1 cargo test --lib svg`.

### Flow sensor measured (11 December 2026)

The flow reading went far past the old 2500 ml/min top of the scale. Logging every edge on GPIO17 (`gpiomon`) with
pump A running showed **clean, real pulses**: 5–30 ms wide, evenly spaced, none with the pump off, and the turbine
coasting to a stop afterwards. So the counting was right and the **conversion** was wrong. The owner timed pump A at
100 %: 280 ml in 48 s, 350 ml/min, while the sensor gave 48.4 pulses per second, which is **8300 pulses per litre**
(0.12 ml per pulse). The sellers' 300 per litre made every reading 28 times too high. Pump B is not connected yet.

Changes: `PULSES_PER_LITRE` 300 → 8300; Flow top (plot and setpoint) 2500 → **500 ml/min**; the flow sensor is read **once a second**
(it was every 0.5 s), so the reading jumps less; "stale" is now 3 s; the flow-rate PID works in steps of **100 ml/min**
(it was l/min, too coarse for a 350 ml/min pump); the port scan's flow text said "l/min" but showed ml/min. Pump A,
by output: about 150 ml/min at 50 %, 250 at 70 %, 345 at 100 % (IO-MAP §5).

Still open: the **real cascade** still uses l/min with *Max flow* 10 l/min (slider 1–30), while pump A gives at most
0.35 l/min, so its flow range and inner gains need resetting before it can work on the rig (the simulated cascade's
tank has its own 18 l/min pump and is fine). Pump A already moves water at 50 %, so `PUMP_START` is probably lower than
0.5: measure it. The pump PWM chip number can change between boots (`pwmchip0` today, the backlight `pwmchip1`), so
always find it by its address `fe20c000`, as `src/hw/pwm.rs` does. For a finer calibration: note "Pulses", pump into a
measuring jug, note "Pulses" again and divide the difference by the litres.

### PID auto-tune (11 December 2026)

A **relay auto-tune** on the Tuning page (`src/autotune.rs`, wired in `control.rs`, saved by `saved_tuning.rs`): the
output toggles between the output limits around the setpoint, the oscillation's period and size give Ku and Tu, and the
Tyreus–Luyben rule suggests gains for the selected mode. Since the same day it also **checks** the gains on the
running loop (softening them up to three times if the value or output still swings), hands over without a jump, and
keeps them running: **Keep and save** or **Undo**. **Save gains** stores hand-set gains. Tested on the rig (IO-MAP §5):
smooth at 250 ml/min PI and 300 ml/min PID; flow setpoints of about 200–330 ml/min suit pump A. Saved per input in
`~/.config/pid-ui/tuning.txt`. The e-stop now keeps every setting (only the output goes to "Simulation only") and its
warning keeps moving until Continue is tapped. Single loops only; the cascade would need its inner loop tuned first, then
the outer loop with the relay on the flow setpoint (not done). Ki and Kd now show 3 decimals. To try on the rig:
input **Flow rate**, output **Pump A**, Auto, setpoint about 250 ml/min, Tuning page → Start auto-tune.

### One tuning for every flow setpoint (11 December 2026)

The flow graph was jumpy and every new setpoint needed re-tuning. Two causes, two fixes (details in IO-MAP §5):
the reading counted whole pulses per second (7 ml/min steps, up to 1 s old), so it now **times the pulses** of the
last 0.3 s, ten times a second (±1–2 ml/min, 0.3 s old); and pump A is strongly non-linear, so the flow loop now
works **through the pump's measured curve with feedforward** (`src/pump_curve.rs`, `FlowMap`), which makes the pump
look linear to the PID. **Measure pump curve** on the Tuning page re-measures it. One pair, PI Kp 0.5 / Ki 0.7 (now the
flow rate's starting gains), took six real setpoints from 205 to 280 ml/min to target in 0.6–0.7 s with ≤5 ml/min
overshoot. Pump A itself drifts (top 290–340 ml/min over the day) and once dropped 15 % in a second; the loop corrects
that within about 2 s, but it shows on the graph. Not done: the real cascade's inner loop does not use the curve yet.

### Checklist for the next session on the Pi

1. `git pull --ff-only`, rebuild, restart the UI.
2. Sensors page → **Panel buttons** card: press each button and check that the last button shown is the one pressed,
   and that "open at rest" lists only buttons wired NO (or none if all are NC).
3. **Keypad** card: check that "1" reads 1 and "#" reads #. If not, fix the order in `src/keypad.rs`.
4. Pump power: fuse and e-stop in the VMS line, common GND, ENA/ENB jumpers off, pull-up check (above).
5. Boot test: pumps powered, Pi rebooted. Neither pump may move until *Pump A* is chosen as the output.
6. Manual mode, Output slider: find the duty where pump A starts and where the flow reading appears; set *Output
   minimum* just below.
7. Flow calibration: 1 litre into a jug, note "Pulses", put that in `PULSES_PER_LITRE` (`src/sensors/flow.rs`).
8. Measure sensor-to-tank-bottom height for the ultrasonic.
9. Level control in auto, then disturbance with pump B.
10. Cascade: Input **Cascade: level + flow**; tune *Kp flow* / *Ki flow* first, then the level gains.

### Still to answer

- Pump voltage and current (label). The supply on VMS is 7 V (owner, 11 December 2026; cannot go higher); still to
  measure: VMS under load (5V_EN on or off), where each pump starts turning (`PUMP_START`), and VMA409 or MOSFETs.
- Water layout: reservoir plus measured tank, pump A filling, pump B draining?
- External port: which socket (GX16, M12, RJ45), and whether to build it now.

