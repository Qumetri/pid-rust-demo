# pid-rust-demo

> **Continuing the work?** Start with the latest handoff: [`docs/PROJECT-NOTES.md` §12](docs/PROJECT-NOTES.md#12-handoff-8-december-2026-pumps-buttons-external-port).

A PID controller for a **Raspberry Pi 4 with the Touch Display 2**, written in Rust. It started as a small project for
learning the language and now runs the real touchscreen:

- a PID controller (P, PI, PD, PID) against a simulated water tank, or against real sensors;
- drivers for every sensor and output on the parts list;
- a touchscreen UI with four pages: **Control**, **Tuning**, **Sensors** and **Stats**, in two colour schemes:
  **Raspberry** (white and raspberry) and **Ember** (black and orange).

<p align="center">
  <img src="docs/images/control.png" width="200" alt="Control page: live plot, auto/manual, setpoint, output, pump B with its Random button, real rig switch">
  <img src="docs/images/tuning.png" width="200" alt="Tuning page: mode, gains, action, anti-windup, derivative filter, output limits">
  <img src="docs/images/sensors.png" width="200" alt="Sensors page: a card per sensor and output with wiring and live state">
  <img src="docs/images/stats.png" width="200" alt="Stats page: CPU, memory, storage, network and power (before the colour schemes)">
</p>
<p align="center">
  <img src="docs/images/control-ember.png" width="200" alt="Control page in the Ember scheme">
  <img src="docs/images/tuning-ember.png" width="200" alt="Tuning page in the Ember scheme">
  <img src="docs/images/pin-map.png" width="200" alt="The pin map at the bottom of the Sensors page">
  <img src="docs/images/pin-map-ember.png" width="200" alt="The pin map with the ultrasonic sensor's pins lit">
</p>

Every file is heavily commented. The comments explain what the code does and why it is written that way, with C++
comparisons where useful, so the project can be read as a Rust course.

## Documentation

| Document | Contents |
|---|---|
| [`docs/PROJECT-NOTES.md`](docs/PROJECT-NOTES.md) | Goals, decisions, architecture, library choices, status, open questions |
| [`docs/IO-MAP.md`](docs/IO-MAP.md) | Every sensor and output: pins, wiring diagram, voltage cautions, role in the controller |
| [`docs/PI-SETUP.md`](docs/PI-SETUP.md) | Setting up the Pi: display, build, start at boot, troubleshooting, resource use |

## How it fits together

```mermaid
flowchart LR
    subgraph sensors["Sensor threads (one per sensor)"]
        US[Ultrasonic<br/>20 Hz]
        FL[Flow<br/>2 Hz]
        DHT[DHT-22<br/>0.5 Hz]
        IMU[MPU6050<br/>10 Hz]
    end
    sensors -->|latest values| SB[(SensorBoard)]
    SB -->|chosen input| CL[Control thread<br/>PID at 20 Hz]
    SIM[Simulated tank] <--> CL
    CL -->|PWM| OUT[Pump A, Pump B]
    CL -->|state| OB[(OutputBoard)]
    CL -->|samples| H[(History)]
    UI[UI thread<br/>touchscreen] -->|settings| CL
    H --> UI
    SB --> UI
    OB --> UI
    ST[Stats thread<br/>only while the Stats<br/>page is open] --> UI
```

Every arrow between threads goes through a value protected by a lock (`Arc<Mutex<...>>`). The control loop never waits
for drawing, and only the UI thread touches the screen.

## The pages

| Page | What it does |
|---|---|
| **Control** | Live plot of measured value, setpoint and output. Auto/manual (bumpless), setpoint (scaled to the chosen input), output by hand, **pump B** (the disturbance: 50–100 % by hand, or **Random**: a new value every 10 s), and the choice of input (simulated tank, ultrasonic level, flow, or a **cascade**: level loop → flow loop → pump, simulated or real) and output (simulation only, pump A) |
| **Tuning** | Mode, gains, normal or inverted action, anti-windup on/off, derivative filter, output limits, **auto-tune** (a relay test that works out the gains, then checks them on the running loop and softens them if it still swings) **Save gains** (per input, in `~/.config/pid-ui/tuning.txt`) and **Measure pump curve** (the flow loop turns the flow it wants into a duty with pump A's measured curve, so one tuning fits every setpoint). With a cascade input, also the inner flow loop's gains and the maximum flow |
| **Sensors** | One card per sensor and output: wiring, status, live values, on/off switch for sensors. At the bottom, the **pin map**: the 40-pin header with every pin's job. Tap a card, a filter button or **Pin map** to jump there with that part's pins lit; ringed pins are planned (no code yet). **Current / Suggested** switches between today's wiring and the suggested plan with an external sensor port |
| **Stats** | CPU (with a 60 s graph), memory, SD card, Ethernet/Wi-Fi, and power: under-voltage, throttling, core voltage, supply limits. It samples once a second, **only while the page is open** |

The five buttons under the screen work too: **Settings** goes to the next page, **Kp / Ki / Kd** open that gain for the
keypad (type, `#` sets), and **Reset** cancels typing or restores the starting tuning (F1–F5 on a computer).

The round button next to the tabs switches the colour scheme; `PID_THEME=ember` starts in Ember. The pin map is drawn
from `src/pins.rs`, the same plan as `docs/IO-MAP.md`; its tests check that no GPIO has two jobs, that PWM is only on
hardware PWM pins and that the drivers use the pins in the table.

Safety: in auto, losing the input sets the output to 0 % and the plot shows a gap. Real outputs start and end at 0 %.
The e-stop must still cut pump power in hardware. Its second contact (GPIO22) lets the program see it: pressing it
switches every real output off at once, sets the output to "Simulation only" (the input, setpoint, gains and every other
setting are kept) and covers the screen with a moving hazard-tape warning until the button is released and **Continue**
is tapped (F12 on a computer; `src/estop.rs`). Afterwards **Switch to real rig** (Auto) brings pump A back.

## Running on a PC (Mac, Windows, Linux)

The UI runs in a normal window at the panel's size, with the simulated tank. Real sensors show as unavailable.

1. Install Rust (this also installs Cargo, the build tool and package manager):
   - Mac and Linux: `curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh`
   - Windows: run `rustup-init.exe` from [rustup.rs](https://rustup.rs). It also offers to install the Visual
     Studio C++ build tools, which Rust needs on Windows.
2. Open a new terminal and check it worked: `cargo --version`.
3. Run:

   ```sh
   cargo run --bin ui   # touchscreen UI in a window
   cargo run            # terminal demo, PID mode (default)
   cargo run -- p       # terminal demo, proportional only (also: pi, pd)
   cargo test           # unit tests
   ```

The first build compiles the UI toolkit (Slint), which takes a few minutes. Later builds take seconds. On Linux the
window also needs `libfontconfig-dev`.

For editing, VS Code with the `rust-analyzer` extension gives inline types and errors as you type. The Slint extension
previews the UI markup.

## Running on the Raspberry Pi

```sh
cargo build --release --features kms -j1
sudo systemctl restart pid-ui
```

`--features kms` adds the backend that draws on the touchscreen without a desktop. `-j1` avoids running out of memory
on the 1 GB Pi. First-time setup (display, libraries, boot service) is in [`docs/PI-SETUP.md`](docs/PI-SETUP.md).

## Things to try

With the simulated tank on the Control page:

- **Mode `P`** (Tuning page): the level stops short of the setpoint. PI and PID reach it.
- **High `Ki`** (0.3 and up) with low `Kp`: about 2 cm of overshoot and a swing below the setpoint before it settles.
- **Pump B** at 70 % (or **Random**): the level dips, then the integral term pushes the pump harder and brings it back.
- **Anti-windup off**, then raise the setpoint to 40 cm (the pump saturates) and back to 20 cm: a much bigger
  overshoot than with anti-windup on.
- **Manual**, move the output, then back to **Auto**: the output continues smoothly from where you left it.
- **All gains at zero** in mode `PI` or `PID`: the pump holds its last value, because the integral term remembers what
  it accumulated.
- **Input `Cascade, simulated`**: the level loop now asks for a flow (green line on the plot, "flow X of Y l/min" in
  the status line) and an inner PI loop drives the pump to deliver it. Lower *Max flow* on the Tuning page below what
  the level needs (about 5 l/min at 20 cm) and the level can no longer reach the setpoint. See
  `docs/PROJECT-NOTES.md` §12 "Cascade controller".

## Reading order

Start at the top. Each file builds on the ones before it.

| File | What it is | Rust ideas it shows |
|---|---|---|
| `src/pid.rs` | The controller maths | structs, enums, `match`, `Option`, methods, unit tests |
| `src/cascade.rs` | Two PIDs in a cascade (level → flow → pump) | composing structs, anti-windup across two loops |
| `src/pump_curve.rs` | Pump A's curve, its inverse, and the sweep that measures it | fixed-size arrays, `Copy` types, `try_into` |
| `src/autotune.rs` | PID auto-tune: relay test, Ku and Tu, Tyreus–Luyben gains | state machines, slices, `let ... else` |
| `src/plant.rs` | The simulated tank | traits (interfaces), default methods |
| `src/lib.rs` | What the library contains | modules, sharing code between programs |
| `src/main.rs` | Terminal demo | `Result`, `Box<dyn Trait>`, threads, channels, ownership |
| `src/sensors/mod.rs` | Sensor list and sensor threads | `const` tables, traits, `Arc<Mutex<...>>`, thread loops |
| `src/sensors/dht22.rs` | Reading a kernel driver's files | file I/O, `?` with errors, testing with fake files |
| `src/sensors/ultrasonic.rs` | Timing an echo with GPIO events | external crates, `#[cfg(...)]` for Linux-only code |
| `src/sensors/flow.rs`, `mpu6050.rs` | Pulse counting, an I2C device | integer wrap-around, byte decoding |
| `src/hw/i2c.rs`, `pwm.rs` | Talking to Linux hardware | `unsafe` (one small block), `Drop` as a destructor |
| `src/outputs/` | Pumps | trait objects, `let ... else`, safe shutdown |
| `src/stats.rs` | System statistics | parsing text, `HashMap`, running helper programs |
| `src/bin/ui/window.slint` | The screen layout | Slint markup: properties, callbacks, layouts, repeaters |
| `src/bin/ui/main.rs` | Start-up of the touchscreen program | creating the window, closures, `Arc::clone`, timers |
| `src/bin/ui/control.rs` | Settings and the control loop | shared state, `match` on tuples, the fixed-rate loop |
| `src/bin/ui/plot.rs`, `cards.rs`, `stats_page.rs` | What each page shows | iterators, generics, thread parking |

## Where to change things

| To change | Look in |
|---|---|
| Starting gains, setpoint, mode | `starting_settings` in `src/bin/ui/main.rs` |
| Cascade inner-loop defaults | `InnerTuning::default` in `src/cascade.rs` |
| VMA409 wiring picture | the terminal table in `src/vma409_svg.rs` (then `UPDATE_PINOUT=1 cargo test --lib svg`) |
| Control rate, plot length | `DT`, `HISTORY_SECONDS` in `src/bin/ui/control.rs` |
| A sensor's pins, rate, units or range | `SENSORS` in `src/sensors/mod.rs`, plus the pin constant in that sensor's file |
| Ultrasonic mounting height | `MOUNT_HEIGHT_CM` in `src/sensors/ultrasonic.rs` |
| Flow sensor calibration | `PULSES_PER_LITRE` in `src/sensors/flow.rs` |
| Pump PWM frequency | `PWM_HZ` in `src/outputs/pump.rs` |
| Which outputs the Control page offers | `choices` in `src/outputs/mod.rs` |
| Layout, slider ranges | `src/bin/ui/window.slint` |
| Colour schemes, type sizes, spacing | `src/bin/ui/theme.slint` |
| Sliders, switches, drop-downs, tabs | `src/bin/ui/widgets.slint` |
| The pin plan shown on the Sensors page | `HEADER` (current) and `SUGGESTED` in `src/pins.rs`; then `UPDATE_PINOUT=1 cargo test --lib svg` redraws `docs/images/pinout*.svg` (and `vma409.svg` from `src/vma409_svg.rs`), and update `docs/IO-MAP.md` |
| Stats warning thresholds | `stat_rows` in `src/bin/ui/stats_page.rs` |
| The simulated tank | `WaterTank::new` in `src/plant.rs` |
| Adding a sensor | the steps at the top of `src/sensors/mod.rs` |

## Exercises

Ordered from easy to harder. The compiler's error messages are unusually helpful, so read them fully when something
does not build.

1. Change the gains in `main.rs` until the tank clearly overshoots the setpoint.
2. Read the gains from the command line (`cargo run -- pid 0.2 0.05 0.0`). `"0.2".parse::<f64>()` returns a `Result`.
3. Add a second plant in `plant.rs`, for example a heater with a slow temperature response, and select it with a
   command-line argument. Nothing in `run_control_loop` should need to change.
4. After `thread::spawn` in `main.rs`, try to use `controller` again. Read the error: this is the ownership rule that
   makes threads safe.
5. Add a "Reset gains" button to the Tuning page that restores the starting gains. This touches `window.slint` (a
   button and a callback) and `src/bin/ui/main.rs` (connecting the callback).
6. Show the DHT-22 temperature in the status line on the Control page. The value is already on the `SensorBoard`.
7. Show how long ago the e-stop was last pressed in the warning itself (`src/estop.rs` already records it for the
   Sensors page card).
