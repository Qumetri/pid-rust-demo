# I/O map: every part, its pins and its role in the PID demo

This covers every input and output on the component list, how each connects to the Raspberry Pi 4, and what it does
for the controller. It complements [`PROJECT-NOTES.md`](PROJECT-NOTES.md). Checked against the Pi on 26 November 2026.

**Status** says how far each part has got:
- **driver**: code written and unit-tested, not yet tried on the real part;
- **planned**: pins reserved, no code yet.

![Raspberry Pi 4 header with this project's pin plan](images/pinout.svg)

The pump driver board, and what each of its terminals connects to (details in [VMA409 motor driver](#vma409-motor-driver)):

![VMA409 terminals and what each connects to](images/vma409.svg)

Both pin pictures, this one and the suggested plan in section 7, are drawn from the pin tables in `src/pins.rs` by
`src/pinout_svg.rs`. `cargo test` fails while a picture is out of date. After any GPIO change, run
`UPDATE_PINOUT=1 cargo test --lib svg` and commit the SVGs with the change (this also redraws the VMA409 picture below). The app's Sensors page shows the same two
plans under **Pin map** (switch **Current** / **Suggested**).

## 1. Roles in the PID demo

```mermaid
flowchart LR
    PI["Raspberry Pi 4<br/>PID controller"]
    VMA["VMA409<br/>motor driver"]
    PA[Pump A]
    PB[Pump B]
    T[(Tank)]
    US["Ultrasonic sensor<br/>above the water"]
    FS["Flow sensor<br/>in the pump A line"]
    DHT[DHT-22]
    IMU[GY-521]
    ESTOP[E-stop]

    PI -->|"PWM, GPIO12 and 13"| VMA
    VMA --> PA
    VMA --> PB
    PA -->|fills| T
    T -->|drains| PB
    US -->|"level, GPIO23 and 24"| PI
    FS -->|"pulses, GPIO17"| PI
    DHT -->|"GPIO4, monitoring"| PI
    IMU -->|"I2C, monitoring"| PI
    ESTOP -.->|cuts pump power| VMA
```

The controller reads the level (or the flow), drives pump A to hold the setpoint, and pump B adds a disturbance that
it must correct.

| Part | Kind | Role for the controller | Status |
|---|---|---|---|
| RCWL-1601 ultrasonic | input | **Process value**: tank level (mounting height − distance). Outer loop of the cascade demo | driver |
| WPSE470 flow sensor | input | **Process value**: flow rate. Inner loop of the cascade demo, or the measured disturbance for feedforward | driver |
| DHT-22 | input | Monitoring only (slow, some reads fail). Enclosure temperature; could later switch the fan | driver (overlay in config.txt) |
| GY-521 (MPU6050) | input | Monitoring only until its role is decided: pump vibration, rig tilt | driver (I2C on) |
| Pump A on VMA409 channel A | output | **Controller output**: fills the tank | driver (PWM on) |
| Pump B on VMA409 channel B | output | **Disturbance**: drains the tank, 50–100 % by hand or random every 10 s, to show load rejection | driver (PWM on) |
| E-stop | safety | Cuts pump power **in hardware**. A second contact lets the software see it: real outputs off, output set to "Simulation only" (settings kept), warning on screen | yes |
| 5 panel buttons (Reset, Settings, Kp, Ki, Kd) | input | Settings changes page; Kp/Ki/Kd open that gain for the keypad; Reset cancels typing or restores the starting tuning | driver (`src/buttons.rs`, `src/bin/ui/panel.rs`), untested on the real buttons |
| 3×4 keypad (0–9, `*`, `#`) | input | Number entry for setpoint, gains and limits, alongside the sliders | driver (`src/keypad.rs`), untested on the real keypad |
| Fan 5 V | output | Enclosure cooling: always on from 5 V, or switched by a transistor from the DHT-22 temperature | planned |
| On/off switch, fuses, AC parts, HDR-15-5/HDR-60-5, DC-to-USB | power | No signal to the Pi | n/a |
| Touch Display 2 | UI | Screen and touch, on DSI | working |

Since 1 December 2026, `/boot/firmware/config.txt` turns on everything the drivers need (I2C, the `dht11` overlay
on GPIO4, and `pwm-2chan` on GPIO12/13); see [`PI-SETUP.md`](PI-SETUP.md).

### Testing a sensor by plugging it in

Every sensor is switched on from the start, and its thread retries once a second. So you can wire a sensor while the
UI runs and watch its card on the Sensors page turn green; there's no need to restart. After five failed reads in a row,
the driver is closed and opened again, so unplugging and replugging also recovers (an MPU6050 that lost power comes
back asleep, and reopening wakes it).

The **flow sensor** needs water to prove it is there: a GPIO input can't tell "no sensor" from "no flow". Its card
says *no pulses yet* until the turbine turns. Blow gently through it or run the pump: the card turns green, the status
dot flashes with each batch of pulses, and **Pulses** counts up. **Last pulse** shows how long ago it last turned.

On the Control page, a badge above the big readout always says where the measurement comes from:

- **SIMULATED** (grey outline, hollow ring): the model tank in `plant.rs`; no hardware involved.
- **LIVE · *sensor*** (filled green): a real sensor with fresh readings. With the flow sensor as input, the dot
  blinks while water flows.
- **NO SIGNAL** (filled red): a real sensor is selected but isn't answering; the text says why.

## 2. Pin plan (40-pin header)

The diagram at the top shows the same plan.

GPIO14/15 are left free because `cmdline.txt` runs the serial console on them (`console=serial0`).

| GPIO | Pin | Use | Notes |
|---|---|---|---|
| 2 | 3 | I2C SDA | MPU6050 (0x68), later a light sensor (BH1750, 0x23) or ADS1115 (0x48) |
| 3 | 5 | I2C SCL | same bus |
| 4 | 7 | DHT-22 data | 10 kΩ pull-up to 3.3 V (often on the module) |
| 17 | 11 | Flow sensor pulses | **Divider needed**: the signal swings to the sensor's 5 V supply |
| 23 | 16 | Ultrasonic Trig | |
| 24 | 18 | Ultrasonic Echo | Safe only with the sensor on **3.3 V** |
| 12 | 32 | PWM0 → VMA409 ENA (pump A) | Hardware PWM, 1 kHz |
| 13 | 33 | PWM1 → VMA409 ENB (pump B) | Hardware PWM, 1 kHz |
| 22 | 15 | E-stop sense | Second contact on the e-stop (NC), pull-up |
| 5, 6, 16, 26, 25 | 29, 31, 36, 37, 22 | Buttons Reset, Settings, Kp, Ki, Kd | One leg to the GPIO, the other to GND; internal pull-up. NO or NC both work (see below) |
| 27 | 13 | Spare button (planned) | Becomes EXT2 in the suggested plan |
| 10, 9, 11, 8 | 19, 21, 23, 24 | Keypad rows 1–4 | Inputs with internal pull-up. SPI is off, so 7–11 are free |
| 7, 19, 20 | 26, 35, 38 | Keypad columns 1–3 | Open-drain outputs, pulled low one at a time |
| 18, 21 | 12, 40 | spare | GPIO18 can do hardware PWM (a switched fan, say) |

VMA409 direction inputs are wired fixed (IN1 and IN3 to 3.3 V, IN2 and IN4 to GND): the pumps only run one way, and
this saves four pins. Full wiring: [VMA409 motor driver](#vma409-motor-driver) below.

**Power pins:** the touchscreen uses one 5 V pin and one GND. Use 3.3 V (pins 1, 17) for the ultrasonic sensor,
DHT-22 and GY-521. Use 5 V for the flow sensor. The pumps and the VMA409 get their own supply, with a common
GND to the Pi.

Pins 1 and 17 are the same 3.3 V supply, so several parts can share one pin (join the wires on a small terminal or
Wago). About 500 mA is available; everything on 3.3 V here draws about 10 mA (ultrasonic 3 mA, DHT-22 1.5 mA,
GY-521 4 mA, VMA409 inputs almost nothing). Not on 3.3 V: the flow sensor (needs 4.7–15 V) and
anything with a motor, relay or LED strip. All GND pins are joined on the Pi too, so the five buttons can share one
ground wire (pin 30 is between their pins).

### Panel buttons

| Button | GPIO | Pin | What it does |
|---|---|---|---|
| Reset | 5 | 29 | While typing: cancel. Otherwise: the tuning (mode, gains, action, anti-windup, D filter, output limits) goes back to the starting values and the controller's integral is cleared. Setpoint, auto/manual and input/output choices stay |
| Settings | 6 | 31 | Next page: Control → Tuning → Sensors → Stats → Control |
| Kp | 16 | 36 | Opens the Tuning page with Kp ready for the keypad: type, `#` sets. Pressed again, it cancels |
| Ki | 26 | 37 | Same for Ki. In P or PD mode it also switches the integral on (P → PI, PD → PID) |
| Kd | 25 | 22 | Same for Kd. In P or PI mode it also switches the derivative on (P → PD, PI → PID) |

**Wiring:** the common (C) terminal to GND, and the NO or the NC terminal to the GPIO. The program learns each
button's resting level when it starts, so either contact works; don't hold a button while it starts. A button that is
not connected reads like a resting NO button: the Sensors page's **Panel buttons** card lists the buttons that read
high at rest ("open at rest") and shows the last button pressed, so each one can be checked by pressing it. If the
buttons have a built-in LED, its two terminals go to a supply that matches the LED's rating, never to a GPIO. On a
computer, F1–F5 stand for the five buttons, left to right.

**E-stop sense (GPIO22, pin 15):** a **normally closed** contact on the e-stop, from GPIO22 to GND (pin 14 is next to
it). Released, the contact is closed and the line reads low; pressed, it opens and the pull-up takes it high. A broken
wire therefore also reads as pressed. The main contact still cuts VMS in hardware; this one only tells the program,
which then switches every real output off within one control step (50 ms), selects the "Simulation only" output, and
shows the warning (moving until it is dismissed) until the button is released and **Continue** is tapped. Since
11 December 2026 the input, setpoint, gains and other settings stay as they were (before, the input switched to its
simulated version, which moved the setpoint); with a real input the output is held at 0 % and the controller follows
it, so nothing winds up. **Switch to real rig** (Auto) then brings pump A back. The program arms the
sense only after the line has read closed once, so a rig without this contact shows no false alarm: the Sensors page's
**E-stop** card then says "Not wired". Press is accepted after 20 ms, release after 300 ms. On a computer, F12 stands
in for the button. (`src/estop.rs`; for an NO contact, change `CONTACT` there, at the cost of a broken wire going
unnoticed.)

### VMA409 motor driver

The VMA409 (an L298N board) does not make power for the pumps: it switches a **separate pump supply** on and off,
1000 times a second, as told by the Pi's two 3.3 V PWM signals. The duty cycle sets each pump's speed.

![VMA409 terminals and what each connects to](images/vma409.svg)

The picture is drawn from the terminal table in `src/vma409_svg.rs` (a test checks that its Pi pins agree with
`src/pins.rs`); regenerate it the same way as the pin pictures.

```mermaid
flowchart LR
    PSU["Pump supply<br/>(7–12 V)"]
    FUSE["Fuse 2–3 A"]
    ESTOP["E-stop<br/>(cuts this line)"]
    subgraph VMA["VMA409"]
        VMS[VMS]
        VGND[GND]
        ENA[ENA]
        ENB[ENB]
        IN["IN1, IN3"]
        INL["IN2, IN4"]
        MA[MOTOR A]
        MB[MOTOR B]
    end
    subgraph PI["Raspberry Pi"]
        P32["pin 32, GPIO12"]
        P33["pin 33, GPIO13"]
        P17["pin 17, 3.3 V"]
        P34["pin 34, GND"]
    end
    PSU -- "+" --> FUSE --> ESTOP --> VMS
    PSU -- "−" --> VGND
    P34 --- VGND
    P32 --> ENA
    P33 --> ENB
    P17 --> IN
    INL --- VGND
    MA --> PA["Pump A<br/>fills the tank"]
    MB --> PB["Pump B<br/>drains the tank"]
```

| VMA409 terminal | Connect to | Notes |
|---|---|---|
| **VMS** (screw) | Pump supply **+**, through a **2–3 A fuse** and the **e-stop** | The e-stop must cut this line, so pumps stop whatever the software does |
| **GND** (screw) | Pump supply **−** | The same ground as the header GND pin, inside the board |
| **5V** (screw) | Nothing | Never connect it to the Pi's 5 V (see the 5V_EN note below) |
| **ENA** | Pi **GPIO12, pin 32** | Pump A speed. **Remove the ENA jumper** first, or pump A runs flat out |
| **ENB** | Pi **GPIO13, pin 33** | Pump B speed. **Remove the ENB jumper** first |
| **IN1, IN3** | Pi **3.3 V, pin 17** (one wire, bridged to both) | "Forward". 3.3 V counts as high for the L298N. The board's own +5V header pin also works and needs no wire to the Pi |
| **IN2, IN4** | Linked to the header **GND** pin | "Not reverse" |
| **GND** (header pin, next to the signal pins) | Pi **GND, pin 34** | The shared ground: without it the PWM signals have no reference. Putting it on the header keeps all Pi wires together |
| **MOTOR A** (2 screws) | Pump A | Fills the tank; the controller's output. If its flow is weak, swap its two leads |
| **MOTOR B** (2 screws) | Pump B | Drains the tank; the Pump B slider |

Header pins at a glance, Pi side: **32 → ENA, 33 → ENB, 17 → IN1 + IN3, 34 → GND**. Pins 32, 33 and 34 sit next to
each other, so one 3-wire lead does it; pin 17 is on the other side.

**On the board:** the three blue screw blocks sit along one edge: **MOTOR A** (2 screws), **power** (3 screws: VMS,
GND, 5V) in the middle, **MOTOR B** (2 screws). The order of VMS / GND / 5V differs between makers: read the print
before connecting, because 12 V into the 5V screw destroys the regulator. The signals go on the black 6-pin header
(normally ENA, IN1, IN2, IN3, IN4, ENB); the board's header GND pin is the same ground as the blue GND screw.

**Why IN1 and IN2 are needed.** The L298N is an H-bridge: IN1/IN2 choose the direction, ENA switches the channel on
and off (the PWM sets the speed). ENA alone does nothing useful: with IN1 and IN2 equal, the bridge only brakes.

| ENA | IN1 | IN2 | Motor A |
|---|---|---|---|
| off | any | any | Coasts to a stop |
| on | high | low | **Runs** (our wiring) |
| on | low | high | Runs in reverse |
| on | same | same | Brakes |

A pump only moves water one way, so the direction is fixed with wires (IN1 high, IN2 low) instead of GPIOs: one GPIO
per pump. Never leave IN2/IN4 unconnected: a floating input can read high. The L298N reads anything above about 2.3 V
as high, so the Pi's 3.3 V works in every jumper mode. (Equally valid: ENA jumper on, PWM into IN1, IN2 low. The code
and this plan use ENA.)

**Why the shared ground.** The Pi's 3.3 V means "3.3 V above the Pi's GND"; the L298N judges high and low against the
board's GND (the pump supply's −). The wire from Pi pin 34 to the board's GND (header pin or blue screw) gives the
signals a common reference and a return path. It carries only about a milliamp: the pump current stays between the
pump supply and the blue screws.

**The 5V_EN jumper** (the single green jumper by the 78M05 regulator; on, on this board):

| Pump supply into VMS | 5V_EN | Then |
|---|---|---|
| 7–12 V | On | Designed mode: the regulator makes the board's 5 V; the 5V screw is an **output**, connect nothing |
| Over 12 V | Off | The regulator would overheat: feed 5 V into the 5V screw separately |
| 5 V (e.g. HDR-60-5) | Off | With it on, the logic gets only about 3 V (the L298N needs 4.5 V) and acts erratically: feed the same 5 V into VMS and the 5V screw. The pump then gets only about 3 V, so for 5 V pumps use a logic-level MOSFET per pump instead |

**Minimum for one pump (pump A):**

| VMA409 | Connect to |
|---|---|
| ENA | Pi pin 32 (GPIO12, PWM), ENA jumper off |
| IN1 | Pi pin 17 (3.3 V) |
| IN2 | GND (header GND) |
| GND (header pin) | Pi pin 34 (the blue GND screw would work too: same ground) |
| VMS / GND blue screws | Pump supply + (through fuse and e-stop) / − |
| MOTOR A | Pump A |

IN3, IN4 and ENB can stay unconnected until pump B is added: without a PWM on ENB, pump B cannot run.

**Before powering the pumps:**

1. **Supply voltage.** The L298N loses about 2 V. **The rig's pump supply is 7 V and cannot go higher**, so the pumps
   get about 5 V at 100 % and start only at about 50 % duty (the software's defaults, see §5). 7 V is also the bottom
   of the 5V_EN range: with the jumper on, the board's 78M05 makes its own 5 V from VMS and needs about 7 V to do it.
   Measure VMS with both pumps running; if it sags below 7 V, remove **5V_EN** and feed 5 V into the board's 5V screw
   (from the Pi's 5 V pin 2 or 4, or the HDR-60-5), so the driver's logic no longer depends on the pump supply. For a
   12 V supply the rule would be: 5V_EN on for 7–12 V, off above 12 V. With only a 5 V supply the pumps get about 3 V and the board's
   regulator stops working: remove 5V_EN and feed 5 V into the 5V terminal too, or better, use a logic-level MOSFET
   per pump instead (see `PROJECT-NOTES.md` §12).
2. **Pull-up check.** Some boards have a green jumper strip that pulls the inputs up to 5 V. With the board powered,
   the Pi off and the ENA/ENB jumpers removed, measure ENA and ENB to GND: 0 V or floating is good; 5 V means a pump
   would run at full speed while the Pi boots, so remove that pull-up jumper.
3. **Boot test.** Reboot the Pi with the pump supply on: neither pump may move until *Pump A* is chosen as the output
   on the Control page.

**Noise:** twist each pump's two wires together and keep them away from the Echo, flow-signal and button wires. A
100 nF capacitor across each pump's terminals helps the sensors.

**Testing pump A by hand:** Control page → *Output to* **Pump A** → **Manual** → drag the **Output** slider (or tap
its value and type it on the keypad, `#` sets). It works with no sensor connected. Start without the pump: the DC
voltage across the MOTOR A screws should follow the slider, and stay at 0 V at 0 % and while the Pi reboots. Then
connect the pump and find where it starts turning (often 30–50 %); that goes into *Output minimum* on the Tuning page
(50 % by default since 11 December 2026: an estimate for the 7 V supply).
The output starts at 0 %, drops to 0 % when another output is chosen, and stops when the program ends.

On the Sensors page, tap the **Pump A** or **Pump B** card to light these pins on the pin map.

### Pin budget

The status LEDs were dropped (1 December 2026); the screen shows that state instead. Their pins go to the 3×4 keypad,
which needs 7 (4 rows, 3 columns). That uses 22 of the 24 free GPIOs and leaves GPIO18 and GPIO21 spare.

**How the keypad is read:** each key joins one row wire to one column wire. The program drives one column low at a
time, with the other columns left floating, and reads the four rows, which the Pi's pull-ups hold high. A row that reads low means the
key at that row and column is pressed. Scanning all three columns takes well under a millisecond, so every 20 ms is
plenty, and a key must read the same twice in a row to count (debouncing).

**Using it:** tap the value at the right end of a slider row (setpoint, output, pump B, gains, D filter, output
limits). It gets a frame; type the number and press `#` to set it. `*` is the decimal point; a second `*` clears what
was typed. With nothing tapped, typing on the Control page goes to the setpoint. A value outside the slider's range is
set to the nearest end; percentages are typed as 0–100. Changing page, or tapping the value again, cancels. The
Sensors page has a Keypad card showing the last key pressed, for checking the wiring. On a computer, the keyboard
does the same (`.` for `*`, Enter for `#`, Backspace, Escape). Code: `src/keypad.rs` (scanning) and
`src/bin/ui/entry.rs` (typing).

The columns are open-drain: "off" lets the wire float instead of driving it high, so two keys held together cannot
short a high column to a low one. SPI must stay off, or the SPI driver holds GPIO7–11 and the card says the pins are
busy.

**Keypad pin order:** the order of the keypad's 7 pins is not printed on it and differs between makers. Check it with a
multimeter in continuity mode: hold a key and find the two pins that connect. For example, "1" joins row 1 and
column 1, and "#" joins row 4 and column 3. Write the result here before wiring:

| Keypad pin (left to right, keys facing you) | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
|---|---|---|---|---|---|---|---|
| Row or column | ? | ? | ? | ? | ? | ? | ? |

## 3. Voltage cautions

The Pi's GPIO pins take **3.3 V at most**. Several parts can put 5 V on them:

| Part | Risk | Fix |
|---|---|---|
| RCWL-1601 | Echo is 5 V when powered from 5 V | Power from 3.3 V (it is rated 3–5.5 V), or use a divider on Echo |
| WPSE470 | The signal swings to its supply (4.7–15 V, so at least 5 V) | Divider: 10 kΩ in series, 20 kΩ to GND gives 3.3 V from 5 V. Measure first |
| GY-521 | None: on-board regulator, pull-ups to 3.3 V | — |
| VMA409 | Inputs only: 3.3 V counts as high | Remove the ENA/ENB jumpers so PWM takes effect |

## 4. Kernel setup

These lines are in `/boot/firmware/config.txt` (added on 1 December 2026; see `PI-SETUP.md` §8).

| Line | Enables | Needed for |
|---|---|---|
| `dtparam=i2c_arm=on` | I2C bus 1, `/dev/i2c-1` | MPU6050 |
| `dtoverlay=dht11,gpiopin=4` | Kernel DHT driver | DHT-22 (it can also be loaded until the next reboot with `sudo dtoverlay dht11 gpiopin=4`) |
| `dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4` | Hardware PWM on GPIO12/13 | Pumps |

The PWM overlay uses the same PWM block as the 3.5 mm audio jack, so analogue audio stops working. Set
`dtparam=audio=off` to make that explicit.

Note that `/sys/class/pwm/pwmchip0` on this Pi is the **touchscreen backlight**, not GPIO PWM. The pump driver finds
the GPIO PWM block by its hardware address (`fe20c000.pwm`), so it never touches the backlight.

## 5. How the software uses them

- **Controller input** (Control page, or Sensors page): Simulated tank, Ultrasonic level, Flow rate, **Cascade,
  simulated** or **Cascade: level + flow**. The setpoint slider and the plot take the unit and range of the chosen
  input. Switching resets the controller so the output does not jump, and the setpoint moves to the same place on the
  new range (20 of 40 cm becomes 250 of 500 ml/min).
- **Flow rate** (since 11 December 2026): reading, setpoint and plot in **ml/min**, 0–500, whole millilitres.
  **Calibration: 8300 pulses per litre** (pump A at 100 % filled 280 ml in 48 s at 48.4 pulses per second).
  - **Reading:** the driver *times* the pulses of the last 0.3 s (the kernel stamps each edge to the microsecond;
    `PulseRate` in `flow.rs`) and is read 10 times a second. On the rig the reading wobbles by about ±1–2 ml/min and
    lags about 0.3 s; counting whole pulses per second, as before, moved in 7 ml/min steps and lagged up to 1 s. When
    the turbine stops the reading falls at once and is 0 after 0.5 s. (The events must be read through gpiocdev's
    event buffer: one at a time, only one per read came back.)
  - **Pump curve and feedforward** (`src/pump_curve.rs`, `FlowMap` in `control.rs`): pump A is far from linear (1 %
    more duty adds 6 ml/min near 50 % but 3 near 75 %), so gains that suited one setpoint did not suit another. The
    flow loop now asks for a *flow*: the setpoint goes straight through the pump's measured curve to a duty
    (feedforward), and the PID adds a trim, also as a flow, which the curve turns into duty too. The pump then looks
    linear to the PID, so **one tuning fits every setpoint**. The PID compares against a setpoint that eases over
    0.5 s (the reading's delay), so it does not wind up while the reading catches up after a step. It may ask for up to
    15 % more than the curve's top (a pump weakened since the curve was measured); the top or more is full power.
  - **Measure pump curve** (Tuning page, Output: Pump A): pump A from Output maximum down to minimum, six steps of 5 s,
    averaging the last 2 s of each; about 35 s. Saved in `~/.config/pid-ui/pump-curve.txt`, loaded at start-up (the
    built-in curve is the 11 December sweep). Measure again if the pump or its supply changes.
  - **Gains:** the PID works in steps of 100 ml/min on both sides, so Kp 0.5 means "asked for 50 ml/min more per
    100 ml/min short". Choosing Flow rate with no saved gains loads **PI, Kp 0.5, Ki 0.7**; its sliders go to Kp 5,
    Ki 5, Kd 1 (the level loops keep 1, 0.5, 0.5).
  - **On the rig, 11 December 2026**, with that one pair: six setpoints from 205 to 280 ml/min, each within 5 ml/min
    in 0.6–0.7 s, overshoot at most 5 ml/min, then ±1 ml/min. The auto-tune on the same loop took 36 s and chose PI Kp
    0.81, Ki 0.38, with similar steps. Pump A's top varied between about 290 and 340 ml/min during the day, and once
    lost 15 % within a second at a fixed duty (air or sputter); the loop brought the flow back within about 2 s.
    Setpoints of **about 200–300 ml/min** are inside its reach; below about 170 the 50 % minimum already gives more.
- **Cascade** (`src/cascade.rs`): the level loop (the Tuning page's mode and gains) sets a flow setpoint, 0 to *Max
  flow*; an inner PI loop (*Kp flow*, *Ki flow*, shown on the Tuning page only in cascade) sets pump A to deliver that
  flow. The plot adds the measured flow as a green line; the status line shows "flow X of Y l/min". The real cascade
  needs both the ultrasonic level and the flow reading: if either is stale, the output goes to 0 % and the status line
  names the missing one. If the pump is at its limit and still short of the flow setpoint, the level loop's integral is
  held (anti-windup across both loops).
- **Output to** (Control page): Simulation only (nothing real moves) or Pump A. The simulated tank always runs
  too. When Pump A is selected, Pump B follows the Pump B slider: 50–100 % (on the 7 V supply a pump stalls below
  about 50 %, so 50 %, standing still, is also the default), or with **Random** on, a new whole-percent value every 10 s, at least 10 points from the
  last; the slider follows it and is locked until Random is turned off.
  In the simulated cascade, pump B above about 75 % drains more than the default Max flow (10 l/min, Tuning page) can
  replace, so the level sags until pump B eases off: raise Max flow to about 18 l/min to cover the whole range.
- **Auto/manual** (Control page): in manual the Output slider sets the output by hand. The controller tracks it,
  so going back to auto continues from the same output (bumpless). In P and PD modes there is no integral to absorb
  the difference, so a small jump remains.
- **Lost reading**: in auto, if the input has no fresh value (ultrasonic 0.5 s, flow 1 s), the output goes to 0 % and
  the status line says why. The plot shows a gap.
- **Tuning page**: P/PI/PD/PID, gains, normal or inverted action, anti-windup on/off, derivative filter (0–2 s) and
  output limits. *Output minimum* starts at **50 %** (since 11 December 2026), where the pumps
  begin to turn on the 7 V supply (about 2.5 V average): an **estimate**, `PUMP_START` in `control.rs`. In Auto the PID
  then never winds up through a band that moves no water, and at the minimum the pump stands still. It applies in Auto
  only: Manual and the safe "no reading" output still go to 0 %. Measure where pump A really starts (Manual, raise
  Output) and set the minimum just below it. The Reset button restores 50 %. The simulated
  tank's pumps stall below 50 % too, so the simulator behaves like the rig.
- **Auto-tune** (Tuning page, since 11 December 2026; `src/autotune.rs`): in Auto, with any single-loop input (not a
  cascade), **Start auto-tune** runs two steps.
  1. **Relay test.** The output jumps between *Minimum* and *Maximum* each time the value crosses the setpoint (dead
     band: 8 ml/min for flow, 1 % of the range for a level). After two warm-up swings it averages three steady ones
     (periods within 30 %) for the ultimate period Tu and gain Ku = 4d / (π √(a² − ε²)), and works out gains for the
     selected mode by Tyreus–Luyben (PI: Kp = Ku/3.2, Ti = 2.2 Tu; PID: Kp = Ku/2.2, Ti = 2.2 Tu, Td = Tu/6.3). In PD
     and PID it also raises the *D filter* to Tu/3, since the flow reading's once-a-second steps otherwise kick the D
     term.
  2. **Check on the graph.** The loop runs with those gains for at least 30 s (or 10 Tu), starting from the relay's
     average output. After the first third it judges the rest: the value must stay within 1.5 × the dead band (half
     peak to peak), sit on the setpoint (PI, PID), and the output must move less than 40 % of its range (20 % of duty
     with limits 50–100 %). For the flow rate the test works in flows, like the loop (pump curve above). If not, all gains are
     multiplied by 0.7 and it checks again, up to three times.

  The checked gains then go straight on the page and keep running, and the loop's PID takes over the check's integral,
  so nothing jumps. **Keep and save** writes them to `~/.config/pid-ui/tuning.txt` (one line per input; choosing that
  input or restarting with it loads them, Reset goes back to them); **Undo** brings back the gains and D filter from
  before. **Save gains** saves whatever the page shows, for gains set by hand. The test stops on the e-stop, Manual,
  a new input or mode, a lost reading, or 10 min in all; and if the value stops crossing the setpoint: 3 min for the
  first crossings, then 4 of its own half-swings (at least 20 s). It then says where the value stayed, in the input's
  units.

  **Runs on the rig, 11 December 2026** (flow rate, pump A, limits 50–100 %): at 250 ml/min PI, about 45 s, Kp 0.14,
  Ki 0.033, no softening, afterwards 246–253 ml/min (one pulse either side) with the output at 68–71 %; at 300 ml/min
  PID, about 110 s, softened twice, afterwards 296–311 ml/min, output 82–84 %; the output never stepped by more than
  1 % at the hand-over. At 180 ml/min it once got stuck (at 50 % the warm pump gave 181 ml/min) and once tuned but
  then sat at the 50 % minimum with the pump sputtering. **Flow setpoints of about 200–330 ml/min** are inside what
  pump A can reach from both sides.
- **Safety**: outputs start at 0 % and return to 0 % when deselected. If the program ends, crashes or is killed,
  the service runs `ui --safe-outputs`. A panic in any thread switches the outputs off and restarts the program. The
  e-stop stays the only real protection: it must cut pump power in hardware.

## 6. Not done yet (next steps)

- **Panel buttons on the real panel:** press each one and watch the Panel buttons card.
- **External sensor port** (section 7): the socket, the level shifter and the autodetection.

- **Cascade on the rig:** written and tested against the simulator (section 5); trying it needs both sensors and
  pump A working first, and the flow sensor calibrated.
- **Feedforward:** level PID plus a correction from the measured flow of pump B.
- **Calibration settings** on screen, saved as profiles in TOML:
  - ultrasonic mounting height (now fixed at 40 cm);
  - flow pulses per litre (now 300 from the sellers' 3.33 ml per pulse, not yet checked with a jug);
  - pump minimum duty.
- **Speed-of-sound correction** for the ultrasonic sensor from the DHT-22 temperature (about 0.17 % per °C).
- **Light sensor** (for example a BH1750 on I2C) with an LED driven by PWM: a fast, safe PID demo that needs no water.

## 7. Suggested plan: external sensor port

![Suggested pin plan with an external sensor port](images/pinout-suggested.svg)

This plan is **not wired yet**: today's wiring (section 2) stays as it is. It brings four fixed GPIOs out to one socket
on the box, so sensors outside the box (the ultrasonic sensor above the tank, the flow sensor in the pump line, I²C
sensors such as the GY-521) plug in with one cable. The pins on the socket never change; what they carry is detected.

| Port line | GPIO | Pi pin | Carries |
|---|---|---|---|
| EXT1 | 17 | 11 | Pulses: the flow sensor (today's flow pin), signal through its 10 kΩ / 20 kΩ divider |
| EXT2 | 27 | 13 | One-wire: DHT-22 or DS18B20 (was the spare button pin) |
| EXT3 | 23 | 16 | Ultrasonic Trig (today's pin) **or** I²C SDA |
| EXT4 | 24 | 18 | Ultrasonic Echo (today's pin) **or** I²C SCL |
| 3.3 V | — | 17 | Power for everything on EXT2–EXT4 |
| 5 V | — | 4 | Power for the flow sensor only |
| GND | — | 14 | Ground |

The flow sensor and the ultrasonic sensor keep their GPIOs, so moving them to the port is only a matter of wiring:
no code changes.

**EXT3/EXT4 do two jobs.** As plain GPIOs they carry the ultrasonic sensor. For I²C sensors, the kernel's software
I²C (the `i2c-gpio` overlay) turns the same two wires into a bus, `/dev/i2c-3`; its default pins are exactly GPIO23
(SDA) and GPIO24 (SCL). It is loaded and removed at run time:

```
sudo dtoverlay i2c-gpio i2c_gpio_sda=23 i2c_gpio_scl=24 bus=3   # EXT3/EXT4 become I²C
sudo dtoverlay -r i2c-gpio                                       # back to plain GPIOs
```

The board's own I²C bus (GPIO2/3) is not on the port. With the DAC dropped and the GY-521 moving to the port, nothing
needs it inside the box any more.

**No level shifter.** The Pi's pins take 3.3 V at most, so:
- everything on EXT2–EXT4 runs on the port's **3.3 V**: ultrasonic (RCWL-1601 works on 3.3 V), DHT-22, DS18B20 and
  I²C modules;
- I²C modules must pull SDA and SCL up to **3.3 V**, never 5 V. The GY-521 does (its pull-ups go to its own 3.3 V
  regulator). A module powered from 5 V with pull-ups to 5 V would put 5 V on the Pi's pins;
- the flow sensor needs 4.7–15 V, so it runs on the port's 5 V and its signal keeps the 10 kΩ / 20 kΩ divider, on the
  box side of the socket.

**Several I²C sensors on one bus.** Yes: solder them onto the same four wires (SDA, SCL, 3.3 V, GND), in a chain or a
star. Rules:
- every device needs a **different address**. Many modules have an address pin or jumper (GY-521: AD0 gives 0x68 or
  0x69). Two identical chips with a fixed address need a multiplexer (TCA9548A);
- **pull-ups add up.** Each module's pull-ups are in parallel; the total should stay above about 1 kΩ. Two or three
  modules with 2.2–10 kΩ each are fine. With more, remove some modules' pull-up resistors. With none at all (bare
  chips), add 4.7 kΩ from SDA and from SCL to 3.3 V;
- **keep the cable short**, about 1 m in total at the default 100 kHz. For longer cables, slow the bus down:
  `i2c_gpio_delay_us=10` gives about 25 kHz.

**Socket:** 7 pins are needed (EXT1–EXT4, 3.3 V, 5 V, GND): GX16-8, M12 8-pin, or RJ45 with 8 wires, leaving one
spare for a second GND.

**Autodetection (draft: `src/detect.rs`).** Each line is asked "is the sensor I expect answering?"; idle levels prove
nothing (an empty line and an idle sensor can read the same).

| Check | Lines | Result |
|---|---|---|
| 10 µs Trig pulse, an Echo pulse must come back | EXT3 → EXT4 | Ultrasonic sensor |
| Otherwise, if both lines read high against the Pi's weak pull-down (I²C modules bring pull-ups): load the I²C overlay, probe addresses 0x08–0x77, read identity registers | EXT3/EXT4 | Each I²C device, named where known (MPU6050, BME280/BMP280, VL53L0X, ADS1115; BH1750 by address). With none found, the overlay is removed again |
| Kernel one-wire driver lists a `28-…` device | EXT2 | DS18B20 (needs `dtoverlay=w1-gpio,gpiopin=27`) |
| Kernel DHT driver `dht11@1b` is loaded | EXT2 | DHT-22 driver present (needs `dtoverlay=dht11,gpiopin=27`) |
| Pulses within 0.5 s | EXT1 | A pulse sensor. The flow sensor only shows itself while water flows |

A Trig pulse on an I²C bus is harmless (the chips see a start and a stop with no address), and I²C traffic on the
ultrasonic's Trig only makes it ping. Try it on the Pi with:

```
sudo systemctl stop pid-ui          # the UI holds the GPIO lines
cargo run --release --bin port-scan
sudo systemctl start pid-ui
```

**In the app:** a port watcher thread (`detect::start_watch`) looks every 3 s and fills the **Detected sensors** card
at the top of the Sensors page. It reads the flow, ultrasonic and DHT state from the sensor threads (answering means
connected) and scans the board's I²C bus. When the ultrasonic has been silent for two looks, it borrows GPIO23/24
from the ultrasonic thread (`ultrasonic::lend_lines`), checks for I²C pull-ups and, if there are some, switches the
lines to I²C and lists the devices; with no pull-ups it gives the lines back and looks again 20 s later. When the I²C
devices are gone (two empty scans), it removes the overlay and the ultrasonic gets its lines back. The GY-521 driver
looks on the board's bus and then on the port's, so its card works wherever it is plugged in.
