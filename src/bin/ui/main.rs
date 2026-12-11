//! The touchscreen program: the controller with a live plot, its tuning,
//! the sensors and outputs it can use, and the Pi's own statistics.
//!
//! Run it with:  cargo run --bin ui
//! On the Pi:    see deploy/pid-ui.service (fullscreen on the touchscreen)
//! Safe stop:    `ui --safe-outputs` switches every real output off and
//!               exits; the service runs it after the program stops.
//!
//! Four pages, chosen with tabs at the bottom:
//!   Control  plot, auto/manual, setpoint, output, pump B (by hand or
//!            random every 10 s), input and output selection
//!   Tuning   mode, gains, action, anti-windup, derivative filter, limits,
//!            auto-tune (a relay test that suggests the gains)
//!   Sensors  every sensor and output with its wiring and live state,
//!            then a picture of the 40-pin header (src/pins.rs)
//!   Stats    CPU, memory, storage, network and power of the Pi, sampled
//!            only while the page is open
//!
//! The program is split into small files in this folder:
//!   main.rs        start-up: creates the window and starts the threads
//!   window.slint   the screen layout (with theme.slint, widgets.slint
//!                  and pins.slint next to it)
//!   control.rs     settings, samples and the control loop
//!   plot.rs        turns values into plot lines
//!   cards.rs       the sensor, keypad and output cards
//!   entry.rs       typing values with the keypad (0-9, * point, # set)
//!   panel.rs       the buttons under the screen (Settings, Kp, Ki, Kd,
//!                  Reset)
//!   stats_page.rs  the Stats page and its thread
//!   pump_b.rs      the Random button for pump B
//!   estop.rs       the e-stop: warning on screen, output to simulation
//!                  (estop.slint draws the warning)
//!   saved_tuning.rs  gains saved by the auto-tune (~/.config/pid-ui)
//!
//! Two colour schemes, switched with the round button next to the tabs:
//! Raspberry (white and raspberry) and Ember (black and orange).
//! `PID_THEME=ember` starts in Ember.
//!
//! How the threads talk to each other:
//!
//!   sensor threads --- latest values ---> SensorBoard
//!                                              |
//!   control thread  <--- settings ---  UI thread (pages, sliders)
//!     |      |                              ^
//!     |      +------ history of samples ----+   (plot, redrawn by a timer)
//!     +-- drives the real outputs, state --> OutputBoard
//!
//!   stats thread (asleep unless the Stats page is open) --> LatestStats
//!   keypad thread --- key presses ---> KeyQueue (emptied by the timer)
//!   buttons thread -- button presses -> ButtonQueue (emptied by the timer)
//!   e-stop thread ---- pressed or not --> EStop (read by the control
//!                      thread, which cuts the real outputs, and the timer)
//!
//! Every arrow goes through a shared, lock-protected value.

// `mod` declares the other files in this folder as parts of this program.
mod cards;
mod control;
mod entry;
mod estop;
mod panel;
mod plot;
mod pump_b;
mod saved_tuning;
mod source;
mod stats_page;

use cards::{
    buttons_row, detected_row, estop_row, keypad_row, output_rows, sensor_rows, update_rows,
};
use control::{
    carry_setpoint, run_control_loop, status_text, AutotuneStatus, CurveStatus, Sample, Settings,
    Shared, SharedState, HISTORY_LEN, OUTPUT_MIN, PUMP_B_MIN,
};
use pid_rust_demo::buttons::{self, Button, ButtonQueue, ButtonStatus};
use pid_rust_demo::cascade::InnerTuning;
use pid_rust_demo::keypad::{self, KeyQueue, KeypadStatus};
use pid_rust_demo::outputs::{self, Output, OutputBoard, OutputId};
use pid_rust_demo::pid::{Action, Gains, Mode, Options};
use pid_rust_demo::pins::{self, Layout, Pin};
use pid_rust_demo::sensors::{self, Input, SensorBoard, SensorId};
use plot::build_path;
use slint::{Model, ModelRc, SharedString, VecModel};
use stats_page::{run_stats, stat_rows, LatestStats, CPU_HISTORY_LEN, STATS_PAGE};
use std::collections::VecDeque;
use std::rc::Rc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

// The screen layout lives in window.slint, next to this file. The
// `slint!` macro compiles it while Rust compiles this program, and
// generates the Rust types `MainWindow`, `DeviceRow`, `StatRow`, the pin
// map's `PinRow`, `PinInfo` and `DeviceChip`, and the `Theme` global.
slint::slint! {
    export { MainWindow, DeviceRow, StatRow, PinRow, PinInfo, DeviceChip, Theme, Entry } from "window.slint";
}

/// `main` can return a Result. If creating the window fails, the `?`
/// operator returns the error from `main` and Rust prints it.
fn main() -> Result<(), slint::PlatformError> {
    // `ui --safe-outputs`: switch every real output off and stop. The
    // systemd service runs this after the program ends for any reason.
    if std::env::args().any(|argument| argument == "--safe-outputs") {
        outputs::all_safe();
        return Ok(());
    }
    install_panic_handler();

    // The choices for the Input and Output drop-downs, in order.
    let inputs = sensors::inputs();
    let output_choices = outputs::choices();

    // Start with the simulated cascade (level and flow loops on the model
    // tank, so it works without any hardware) and nothing real switched
    // on. `position` finds its place in the drop-down list; if it were
    // ever missing, fall back to the first entry.
    let start_input = inputs
        .iter()
        .position(|i| *i == STARTING_INPUT)
        .unwrap_or(0);
    let mut initial = starting_settings(inputs[start_input], output_choices[0]);
    // Gains the auto-tune saved for this input win over the built-in ones
    // (and are what the Reset button goes back to).
    if let Some((mode, gains)) = saved_tuning::find(initial.input).or_else(|| starting_gains(initial.input)) {
        initial.mode = mode;
        initial.gains = gains;
    }
    let shared: SharedState = Arc::new(Mutex::new(Shared {
        settings: initial,
        history: VecDeque::with_capacity(HISTORY_LEN),
        reset_controller: false,
        autotune_request: None,
        autotune: AutotuneStatus::Idle,
        // The measured curve if one was saved, else the built-in one.
        pump_curve: saved_tuning::load_curve(),
        curve_request: None,
        curve_status: CurveStatus::Idle,
    }));

    // Start the sensor threads. They run whether or not a sensor is the
    // controller input, so the Sensors page always shows live values.
    let board = sensors::new_board();
    sensors::start(&board);
    let output_board = outputs::new_board();
    // The keypad thread scans the keys and queues each press.
    let key_queue = keypad::new_queue();
    let keypad_status = keypad::new_status();
    keypad::start(&key_queue, &keypad_status);
    // The buttons under the screen, read the same way.
    let button_queue = buttons::new_queue();
    let button_status = buttons::new_status();
    buttons::start(&button_queue, &button_status);
    // The e-stop's sense contact (src/estop.rs).
    let estop_state = pid_rust_demo::estop::new_state();
    pid_rust_demo::estop::start(&estop_state);

    let window = MainWindow::new()?;
    // `is_ok_and` is true only when the variable exists and the test
    // passes, so a missing variable needs no special case.
    if std::env::var("PID_THEME").is_ok_and(|v| v == "ember") {
        window.global::<Theme>().set_ember(true);
    }
    show_starting_values(&window, &initial, &inputs, &output_choices);
    connect_pin_map(&window);
    connect_real_switch(&window, inputs.clone(), output_choices.clone());
    let estop_watch = estop::Watch::new(Arc::clone(&estop_state), output_choices.clone());
    let estop_test = Arc::clone(&estop_state);
    window.on_estop_test(move || estop_test.toggle_test());
    connect_autotune(&window, &shared, inputs.clone());
    connect_settings(&window, &shared, inputs, output_choices);
    // Kept until the end of `main`, like the screen timer below.
    let _pump_b_timer = pump_b::connect(&window);
    connect_sensor_switches(&window, &board);
    let editor = entry::SharedEditor::default();
    entry::connect(&window, &editor);
    let panel = Rc::new(panel::Panel {
        editor: Rc::clone(&editor),
        shared: Arc::clone(&shared),
        defaults: initial,
    });
    connect_panel_keys(&window, &panel);
    let latest_stats = start_stats(&window);
    start_control_thread(&shared, &board, &output_board, &estop_state, initial);

    // The timer must live as long as the window: dropping it stops it.
    // `let _timer = ...` keeps it until the end of `main`. (A bare
    // `let _ = ...` would drop it immediately.)
    let keys = Keys {
        queue: key_queue,
        status: keypad_status,
        editor,
        buttons: button_queue,
        button_status,
        panel,
        // Watches the external port and lists what is connected (detect.rs).
        detected: pid_rust_demo::detect::start_watch(&board),
        estop: estop_watch,
    };
    let _timer = start_screen_updates(&window, &shared, &board, &output_board, &latest_stats, keys);

    // Show the window and process touches until it is closed.
    window.run()
}

/// If any thread panics, switch the outputs off and end the whole
/// program, so systemd restarts it cleanly. Without this, a panic in the
/// control thread would leave the UI running with a pump stuck on.
fn install_panic_handler() {
    let default_hook = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        default_hook(info); // print the usual panic message first
        outputs::all_safe();
        std::process::abort();
    }));
}

/// The input selected when the program starts.
const STARTING_INPUT: Input = Input::Cascade { simulated: true };

/// The values the controller starts with. Change the starting gains or
/// setpoint here.
fn starting_settings(input: Input, output: Output) -> Settings {
    Settings {
        mode: Mode::Pid,
        gains: Gains {
            kp: 0.15,
            ki: 0.03,
            kd: 0.05,
        },
        options: Options::default(),
        out_min: OUTPUT_MIN,
        out_max: 1.0,
        setpoint: 20.0,
        auto: true,
        manual_output: 0.0,
        pump_b: PUMP_B_MIN,
        input,
        output,
        inner: InnerTuning::default(),
    }
}

/// Put the starting values and the drop-down choices on the screen.
///
/// Slint uses `f32` for numbers and our maths uses `f64`, so we convert
/// with `as`. Rust never converts number types silently.
fn show_starting_values(
    window: &MainWindow,
    initial: &Settings,
    inputs: &[Input],
    output_choices: &[Output],
) {
    window.set_mode_index(panel::mode_index(initial.mode));
    window.set_kp(initial.gains.kp as f32);
    window.set_ki(initial.gains.ki as f32);
    window.set_kd(initial.gains.kd as f32);
    window.set_setpoint(initial.setpoint as f32);
    window.set_pump_b(initial.pump_b as f32);
    window.set_out_min(initial.out_min as f32);
    window.set_out_max(initial.out_max as f32);
    window.set_inner_kp(initial.inner.kp as f32);
    window.set_inner_ki(initial.inner.ki as f32);
    window.set_max_flow(initial.inner.max_flow as f32);

    // A Slint "model" is a list the screen watches. `VecModel` is the
    // ready-made one backed by a Vec; `ModelRc` is the handle the window
    // takes.
    let names: Vec<SharedString> = inputs.iter().map(|i| i.label().into()).collect();
    window.set_input_names(ModelRc::new(VecModel::from(names)));
    // Select the starting input in the drop-down (it defaults to entry 0).
    let input_index = inputs.iter().position(|i| *i == initial.input).unwrap_or(0);
    window.set_input_index(input_index as i32);
    // What normally follows a change of input (connect_settings): the
    // setpoint's unit and range, and the cascade section on Tuning.
    window.set_pv_unit(initial.input.unit().into());
    window.set_pv_max(initial.input.max() as f32);
    window.set_pv_decimals(initial.input.decimals() as i32);
    window.set_cascade(matches!(initial.input, Input::Cascade { .. }));
    show_gain_limits(window, initial.input);
    window.set_input_simulated(!is_live(initial.input, initial.output));
    let names: Vec<SharedString> = output_choices.iter().map(|o| o.label().into()).collect();
    window.set_output_names(ModelRc::new(VecModel::from(names)));
}

/// The header picture on the Sensors page, its filter buttons, and the
/// switch between today's pin plan and the suggested one.
fn connect_pin_map(window: &MainWindow) {
    // `Rc` is the single-threaded `Arc`: the window and the callbacks
    // below all hold the same list.
    let pin_model = Rc::new(VecModel::from(pin_rows(Layout::Current, 0)));
    window.set_pin_rows(ModelRc::from(pin_model.clone()));
    window.set_device_chips(ModelRc::new(VecModel::from(device_chips(Layout::Current))));

    let model = Rc::clone(&pin_model);
    let window_weak = window.as_weak();
    window.on_select_device(move |device| {
        let layout = Layout::from_index(window_weak.unwrap().get_pin_layout());
        // Change the rows in place rather than replacing the list, so
        // the pins fade (the markup animates `opacity`) instead of being
        // rebuilt.
        for (index, row) in pin_rows(layout, device).into_iter().enumerate() {
            model.set_row_data(index, row);
        }
    });

    let window_weak = window.as_weak();
    window.on_select_layout(move |index| {
        let window = window_weak.unwrap();
        let layout = Layout::from_index(index);
        // A part that has no pins in this plan (the external port in
        // today's plan) falls back to "All".
        let selected = window.get_selected_device();
        let selected = if layout.devices().iter().any(|d| d.id() == selected) {
            selected
        } else {
            0
        };
        window.set_selected_device(selected);
        window.set_device_chips(ModelRc::new(VecModel::from(device_chips(layout))));
        for (index, row) in pin_rows(layout, selected).into_iter().enumerate() {
            pin_model.set_row_data(index, row);
        }
    });
}

/// One filter button per part that has pins in `layout`.
fn device_chips(layout: Layout) -> Vec<DeviceChip> {
    layout
        .devices()
        .iter()
        .map(|d| DeviceChip {
            device: d.id(),
            name: d.name().into(),
        })
        .collect()
}

/// The header as 20 printed rows; `selected` (a device id, 0 for all)
/// decides which pins are lit.
fn pin_rows(layout: Layout, selected: i32) -> Vec<PinRow> {
    // A closure that converts one table entry into the screen's struct.
    let info = |pin: &Pin| PinInfo {
        number: pin.number as i32,
        name: pin.name.into(),
        role: pin.role.into(),
        kind: pin.kind.id(),
        // `map_or` gives 0 when the list is empty.
        device: pin.devices.first().map_or(0, |d| d.id()),
        planned: pin.planned,
        lit: pins::lit(pin, selected),
    };
    // `chunks(2)` walks the table two pins at a time: (1, 2), (3, 4), ...
    layout
        .pins()
        .chunks(2)
        .map(|pair| PinRow {
            odd: info(&pair[0]),
            even: info(&pair[1]),
        })
        .collect()
}

/// UI -> control thread: whenever any control changes, read them all and
/// store them in the shared settings.
///
/// `inputs` and `output_choices` are taken by value (not borrowed),
/// because the closure keeps them for as long as the window lives.
/// The button that replaces the Input and Output pickers in Auto: it
/// flips between the simulation and the real rig with one tap.
///
/// Going real picks the real version of the same control (Input
/// `counterpart` in sensors/mod.rs) and sends the output to Pump A, unless
/// a real output is already chosen. Going back to the simulation also
/// sets the output to "simulation only", so nothing real moves.
fn connect_real_switch(window: &MainWindow, inputs: Vec<Input>, output_choices: Vec<Output>) {
    let window_weak = window.as_weak();
    window.on_switch_real_sim(move || {
        let window = window_weak.unwrap();
        let current = inputs
            .get(window.get_input_index() as usize)
            .copied()
            .unwrap_or(Input::SimulatedTank);
        let current_output = output_choices
            .get(window.get_output_index() as usize)
            .copied()
            .unwrap_or(Output::SimulationOnly);
        let (next, next_output) = real_sim_flip(current, current_output);

        // Select both in the drop-downs, then apply them the same way a
        // change in a drop-down does.
        if let Some(index) = inputs.iter().position(|i| *i == next) {
            window.set_input_index(index as i32);
        }
        if let Some(index) = output_choices.iter().position(|o| *o == next_output) {
            window.set_output_index(index as i32);
        }
        window.invoke_settings_changed();
    });
}

/// What the Auto button switches to. "Live" means a real input driving a
/// real output. Going live keeps a real input as it is (after an e-stop
/// the input stays real and only the output went to the simulation) and
/// picks Pump A unless a real output is already chosen. Going back to the
/// simulation picks the simulated version of the input and "simulation
/// only".
fn real_sim_flip(input: Input, output: Output) -> (Input, Output) {
    if is_live(input, output) {
        (input.counterpart(), Output::SimulationOnly)
    } else {
        let input = if input.is_simulated() {
            input.counterpart()
        } else {
            input
        };
        let output = match output {
            Output::Device(_) => output,
            Output::SimulationOnly => Output::Device(OutputId::PumpA),
        };
        (input, output)
    }
}

/// A real input driving a real output: the rig is running for real.
fn is_live(input: Input, output: Output) -> bool {
    !input.is_simulated() && output != Output::SimulationOnly
}

fn connect_settings(
    window: &MainWindow,
    shared: &SharedState,
    inputs: Vec<Input>,
    output_choices: Vec<Output>,
) {
    // The closure must not own the window (the window owns the closure,
    // so that would be a reference cycle that is never freed). A weak
    // handle breaks the cycle, the same idea as `std::weak_ptr` in C++.
    let window_weak = window.as_weak();
    // `Arc::clone` copies the pointer, not the data: both handles refer
    // to the same Shared struct.
    let shared = Arc::clone(shared);

    // `move` makes the closure take ownership of everything it uses.
    window.on_settings_changed(move || {
        let window = window_weak.unwrap();

        // `.get()` returns None for an out-of-range index instead of
        // crashing; fall back to the first choice then.
        let input = inputs
            .get(window.get_input_index() as usize)
            .copied()
            .unwrap_or(Input::SimulatedTank);
        let output = output_choices
            .get(window.get_output_index() as usize)
            .copied()
            .unwrap_or(Output::SimulationOnly);

        // Labels the Auto button: "Switch to real rig" or "to simulation".
        window.set_input_simulated(!is_live(input, output));

        // A different input can have another unit and range: rescale the
        // setpoint slider, and carry the setpoint over at the same place
        // on it (20 of 40 cm becomes 250 of 500 ml/min).
        let previous_input = shared.lock().unwrap().settings.input;
        if input != previous_input {
            window.set_pv_unit(input.unit().into());
            window.set_pv_max(input.max() as f32);
            window.set_pv_decimals(input.decimals() as i32);
            let setpoint = carry_setpoint(window.get_setpoint() as f64, previous_input, input);
            window.set_setpoint(setpoint as f32);
            // The Tuning page shows the inner loop's settings only then.
            window.set_cascade(matches!(input, Input::Cascade { .. }));
            show_gain_limits(&window, input);
            // Gains saved for this input, or its own starting gains.
            if let Some((mode, gains)) = saved_tuning::find(input).or_else(|| starting_gains(input)) {
                show_gains(&window, mode, gains);
            }
        }

        let settings = read_settings(&window, input, output);

        // `.lock()` waits for the mutex and returns a guard. The data is
        // reachable only through the guard, and the mutex unlocks by
        // itself when the guard goes out of scope at the end of this
        // statement. `unwrap` crashes if another thread panicked while
        // holding the lock, which the panic handler then deals with.
        shared.lock().unwrap().settings = settings;
    });
}

/// Starting gains for inputs that need their own, when none are saved.
/// The flow rate, straightened by the pump curve: PI, Kp 0.5, Ki 0.7. On
/// the rig (11 December 2026) that one pair took six setpoints from 205
/// to 280 ml/min to within 5 ml/min in 0.6-0.7 s, with at most 5 ml/min
/// overshoot and ±1 ml/min afterwards (Kp 1.0, Ki 1.0 was as fast but
/// overshot by up to 22). The level loops keep whatever the page shows.
fn starting_gains(input: Input) -> Option<(Mode, Gains)> {
    match input {
        Input::Sensor {
            sensor: SensorId::Flow,
            ..
        } => Some((
            Mode::Pi,
            Gains {
                kp: 0.5,
                ki: 0.7,
                kd: 0.0,
            },
        )),
        _ => None,
    }
}

/// The gain sliders' tops for an input: (Kp, Ki, Kd). The flow rate,
/// straightened by the pump curve (control.rs FlowMap), is a fast, linear
/// loop in which 10 ml/min more asked gives 10 ml/min more, and it takes
/// gains of 1-3; the level loops need well under 1.
fn gain_limits(input: Input) -> (f32, f32, f32) {
    match input {
        Input::Sensor {
            sensor: SensorId::Flow,
            ..
        } => (5.0, 5.0, 1.0),
        _ => (1.0, 0.5, 0.5),
    }
}

fn show_gain_limits(window: &MainWindow, input: Input) {
    let (kp, ki, kd) = gain_limits(input);
    window.set_kp_max(kp);
    window.set_ki_max(ki);
    window.set_kd_max(kd);
}

/// Put a mode and gains on the Tuning page.
fn show_gains(window: &MainWindow, mode: Mode, gains: Gains) {
    window.set_mode_index(panel::mode_index(mode));
    window.set_kp(gains.kp as f32);
    window.set_ki(gains.ki as f32);
    window.set_kd(gains.kd as f32);
}

/// The auto-tune's buttons on the Tuning page. Start and Stop only leave
/// a request for the control thread, which runs the test (control.rs).
/// When it ends, the checked gains are already running and on the page
/// (`show_autotune`); Keep saves them, Undo puts the old ones back. Save
/// gains stores whatever the page shows, for gains set by hand.
fn connect_autotune(window: &MainWindow, shared: &SharedState, inputs: Vec<Input>) {
    let state = Arc::clone(shared);
    window.on_curve_start(move || state.lock().unwrap().curve_request = Some(true));
    let state = Arc::clone(shared);
    window.on_curve_stop(move || state.lock().unwrap().curve_request = Some(false));
    let state = Arc::clone(shared);
    window.on_autotune_start(move || state.lock().unwrap().autotune_request = Some(true));
    let state = Arc::clone(shared);
    window.on_autotune_stop(move || state.lock().unwrap().autotune_request = Some(false));

    let state = Arc::clone(shared);
    window.on_autotune_keep(move || {
        let status = state.lock().unwrap().autotune.clone();
        if let AutotuneStatus::Done {
            mode, gains, input, ..
        } = status
        {
            let note = save_note(input, mode, gains);
            state.lock().unwrap().autotune = AutotuneStatus::Note(note);
        }
    });

    let state = Arc::clone(shared);
    let window_weak = window.as_weak();
    window.on_autotune_undo(move || {
        let window = window_weak.unwrap();
        // `clone` so the lock is released before the window is touched.
        let status = state.lock().unwrap().autotune.clone();
        if let AutotuneStatus::Done {
            mode,
            previous,
            previous_d_filter_s,
            ..
        } = status
        {
            show_gains(&window, mode, previous);
            window.set_d_filter(previous_d_filter_s as f32);
            window.invoke_settings_changed();
            state.lock().unwrap().autotune =
                AutotuneStatus::Note("Undone: the gains from before the auto-tune are back.".into());
        }
    });

    let state = Arc::clone(shared);
    let window_weak = window.as_weak();
    window.on_save_gains(move || {
        let window = window_weak.unwrap();
        let input = inputs
            .get(window.get_input_index() as usize)
            .copied()
            .unwrap_or(Input::SimulatedTank);
        let settings = state.lock().unwrap().settings;
        let note = save_note(input, settings.mode, settings.gains);
        state.lock().unwrap().autotune = AutotuneStatus::Note(note);
    });
}

/// Save a mode and gains for an input; the line for the page.
fn save_note(input: Input, mode: Mode, gains: Gains) -> String {
    let what = format!(
        "{} Kp {:.3}, Ki {:.3}, Kd {:.3} for {}",
        saved_tuning::mode_name(mode),
        gains.kp,
        gains.ki,
        gains.kd,
        input.label()
    );
    match saved_tuning::save(input, mode, gains) {
        Ok(path) => format!("Saved {what} in {}.", path.display()),
        Err(error) => format!("Not saved ({error}): {what}."),
    }
}

/// Show the auto-tune's state on the Tuning page. When a test has just
/// ended, put its gains on the sliders once, so the screen's settings
/// match what the control thread is already running.
fn show_autotune(window: &MainWindow, shared: &SharedState, status: &AutotuneStatus) {
    if let AutotuneStatus::Done {
        mode,
        gains,
        d_filter_s,
        on_page: false,
        ..
    } = status
    {
        show_gains(window, *mode, *gains);
        window.set_d_filter(*d_filter_s as f32);
        window.invoke_settings_changed();
        if let AutotuneStatus::Done { on_page, .. } = &mut shared.lock().unwrap().autotune {
            *on_page = true;
        }
    }
    let (state, text) = autotune_view(status);
    window.set_autotune_state(state);
    if window.get_autotune_text() != text.as_str() {
        window.set_autotune_text(text.into());
    }
}

/// The auto-tune's state for the Tuning page: (state number, text).
/// States: 0 idle, 1 running, 2 finished, 3 failed (window.slint).
fn autotune_view(status: &AutotuneStatus) -> (i32, String) {
    match status {
        AutotuneStatus::Idle => (0, String::new()),
        AutotuneStatus::Relay { cycles, seconds } => (
            1,
            format!("Step 1 of 2, relay test: {cycles} full swings, {seconds:.0} s. It needs about 5 steady ones."),
        ),
        AutotuneStatus::Checking {
            softened,
            seconds,
            window,
        } => {
            let softer = match softened {
                0 => String::new(),
                n => format!(" (gains softened {n}×)"),
            };
            (
                1,
                format!("Step 2 of 2, checking the new gains on the graph{softer}: {seconds:.0} of {window:.0} s."),
            )
        }
        AutotuneStatus::Done {
            result,
            mode,
            gains,
            d_filter_s,
            input,
            softened,
            warning,
            ..
        } => {
            let softer = match softened {
                0 => String::new(),
                n => format!(", softened {n}× to stay calm"),
            };
            let filter = if *d_filter_s > 0.0 {
                format!(", D filter {d_filter_s:.1} s")
            } else {
                String::new()
            };
            let warn = warning
                .as_ref()
                .map_or(String::new(), |w| format!("\nCareful: {w}."));
            (
                2,
                format!(
                    "{}: Ku {:.3}, Tu {:.1} s. Running now ({}{softer}): Kp {:.3}, Ki {:.3}, Kd {:.3}{filter}.{warn}",
                    input.label(),
                    result.ku,
                    result.tu,
                    saved_tuning::mode_name(*mode),
                    gains.kp,
                    gains.ki,
                    gains.kd
                ),
            )
        }
        AutotuneStatus::Failed(reason) => (3, format!("Auto-tune: {reason}.")),
        AutotuneStatus::Note(note) => (0, note.clone()),
    }
}

/// Read every control on the Control and Tuning pages.
fn read_settings(window: &MainWindow, input: Input, output: Output) -> Settings {
    Settings {
        mode: match window.get_mode_index() {
            0 => Mode::P,
            1 => Mode::Pi,
            2 => Mode::Pd,
            // `_` is the catch-all arm; `match` must cover every
            // possible integer.
            _ => Mode::Pid,
        },
        gains: Gains {
            kp: window.get_kp() as f64,
            ki: window.get_ki() as f64,
            kd: window.get_kd() as f64,
        },
        options: Options {
            action: if window.get_inverted() {
                Action::Inverted
            } else {
                Action::Normal
            },
            anti_windup: window.get_anti_windup(),
            d_filter_s: window.get_d_filter() as f64,
        },
        out_min: window.get_out_min() as f64,
        out_max: window.get_out_max() as f64,
        setpoint: window.get_setpoint() as f64,
        auto: window.get_auto(),
        manual_output: window.get_manual_output() as f64,
        pump_b: window.get_pump_b() as f64,
        input,
        output,
        inner: InnerTuning {
            kp: window.get_inner_kp() as f64,
            ki: window.get_inner_ki() as f64,
            max_flow: window.get_max_flow() as f64,
        },
    }
}

/// The on/off switches on the sensor cards.
fn connect_sensor_switches(window: &MainWindow, board: &SensorBoard) {
    let board = Arc::clone(board);
    window.on_sensor_toggled(move |index, on| {
        // `if let Some(...)` runs the block only if the index exists.
        if let Some(status) = board.lock().unwrap().get_mut(index as usize) {
            status.enabled = on;
        }
    });
}

/// Start the stats thread, and wake it whenever the Stats tab is opened.
/// Returns the slot where the thread leaves each new sample.
fn start_stats(window: &MainWindow) -> LatestStats {
    // `AtomicBool` is a bool that several threads may read and write
    // without a mutex.
    let stats_open = Arc::new(AtomicBool::new(false));
    let latest_stats: LatestStats = Arc::new(Mutex::new(None));

    let open = Arc::clone(&stats_open);
    let latest = Arc::clone(&latest_stats);
    let handle = thread::Builder::new()
        .name("stats".into())
        .spawn(move || run_stats(open, latest))
        .expect("could not start stats thread");

    // The thread handle lets us wake the thread when the page opens.
    let stats_thread = handle.thread().clone();
    window.on_page_changed(move |page| {
        let open = page == STATS_PAGE;
        stats_open.store(open, Ordering::Relaxed);
        if open {
            stats_thread.unpark();
        }
    });

    latest_stats
}

/// Start the control thread with its own handles to the shared data.
///
/// We do not keep the thread handle: the thread loops forever and is
/// ended by the operating system when the program exits.
fn start_control_thread(
    shared: &SharedState,
    board: &SensorBoard,
    output_board: &OutputBoard,
    estop: &pid_rust_demo::estop::EStop,
    initial: Settings,
) {
    let shared = Arc::clone(shared);
    let board = Arc::clone(board);
    let output_board = Arc::clone(output_board);
    let estop = Arc::clone(estop);
    thread::Builder::new()
        .name("control".into())
        .spawn(move || run_control_loop(shared, board, output_board, estop, initial))
        .expect("could not start control thread");
}

/// What the screen timer needs for the keypad and the panel buttons: the
/// presses waiting, each driver's state for its card, and the value being
/// typed.
struct Keys {
    queue: KeyQueue,
    status: KeypadStatus,
    editor: entry::SharedEditor,
    buttons: ButtonQueue,
    button_status: ButtonStatus,
    panel: Rc<panel::Panel>,
    /// The port watcher's latest result, for the Detected sensors card.
    detected: pid_rust_demo::detect::SharedDetected,
    /// The e-stop: its warning and the switch to the simulation.
    estop: estop::Watch,
}

/// On a computer, F1–F5 stand for the five panel buttons (window.slint).
fn connect_panel_keys(window: &MainWindow, panel: &Rc<panel::Panel>) {
    let window_weak = window.as_weak();
    let panel = Rc::clone(panel);
    window.on_panel_button(move |index| {
        if let Some(button) = Button::from_index(index as usize) {
            panel::press(&window_weak.unwrap(), &panel, button);
        }
    });
}

/// Control thread -> UI: a timer on the UI thread that redraws the screen
/// about 30 times per second. Returns the timer, which must be kept alive.
///
/// Design choice: the UI pulls data on its own schedule instead of the
/// control thread pushing every sample. The control loop then never waits
/// for drawing, and UI objects are only touched from the UI thread, which
/// Slint requires.
fn start_screen_updates(
    window: &MainWindow,
    shared: &SharedState,
    board: &SensorBoard,
    output_board: &OutputBoard,
    latest_stats: &LatestStats,
    keys: Keys,
) -> slint::Timer {
    // Lists for the Sensors and Stats pages. We keep an `Rc` (a
    // single-thread shared pointer) to each, so the timer can update rows
    // in place.
    let sensor_model = Rc::new(VecModel::from(sensor_rows(board)));
    window.set_sensors(ModelRc::from(sensor_model.clone()));
    let output_model = Rc::new(VecModel::from(output_rows(output_board)));
    window.set_outputs(ModelRc::from(output_model.clone()));
    let stats_model = Rc::new(VecModel::<StatRow>::default());
    window.set_stats(ModelRc::from(stats_model.clone()));

    // The timer closure gets its own handles to everything it reads.
    let window_weak = window.as_weak();
    let shared = Arc::clone(shared);
    let board = Arc::clone(board);
    let output_board = Arc::clone(output_board);
    let latest_stats = Arc::clone(latest_stats);
    // The CPU graph's history, owned by the timer closure. It is the only
    // code that touches it, so it needs no lock.
    let mut cpu_history: VecDeque<f64> = VecDeque::with_capacity(CPU_HISTORY_LEN);
    // Notices new flow pulses, for the blinking dot (source.rs).
    let mut flow_activity = source::FlowActivity::default();
    // Changed by the timer (the e-stop watch remembers the last state).
    let mut keys = keys;

    let timer = slint::Timer::default();
    timer.start(
        slint::TimerMode::Repeated,
        Duration::from_millis(33),
        move || {
            let window = window_weak.unwrap();
            // Keypad presses since the last tick. Take them all out first,
            // so the scanner thread is never kept waiting on the lock.
            let pressed: Vec<char> = keys.queue.lock().unwrap().drain(..).collect();
            for key in pressed {
                entry::press(&window, &keys.editor, key);
            }
            let pressed: Vec<Button> = keys.buttons.lock().unwrap().drain(..).collect();
            for button in pressed {
                panel::press(&window, &keys.panel, button);
            }
            // The e-stop first, before anything reads the settings.
            keys.estop.update(&window);
            update_control_page(&window, &shared, &output_board);
            // Update only the cards that changed. Replacing the whole list
            // would rebuild every card, and a finger on a switch would
            // lose its press.
            // Real or simulated? The badge above the big readout, and the
            // flow sensor's blinking dot.
            let input = shared.lock().unwrap().settings.input;
            let badge = source::badge(input, &board);
            window.set_source_kind(badge.kind);
            window.set_source_text(badge.text.into());
            let flow_pulse = flow_activity.update(&board);
            // `matches!` is true when the value fits the pattern: here,
            // when the flow sensor is the controller input.
            let flow_is_input = matches!(
                input,
                Input::Sensor {
                    sensor: SensorId::Flow,
                    ..
                } | Input::Cascade { simulated: false }
            );
            window.set_source_pulse(flow_pulse && flow_is_input);

            let mut rows = sensor_rows(&board);
            rows[SensorId::Flow as usize].activity = flow_pulse;
            update_rows(&sensor_model, rows);
            update_rows(&output_model, output_rows(&output_board));
            let keypad_card = keypad_row(&keys.status);
            if window.get_keypad_card() != keypad_card {
                window.set_keypad_card(keypad_card);
            }
            let buttons_card = buttons_row(&keys.button_status);
            if window.get_buttons_card() != buttons_card {
                window.set_buttons_card(buttons_card);
            }
            let estop_card = estop_row(&keys.estop.estop);
            if window.get_estop_card() != estop_card {
                window.set_estop_card(estop_card);
            }
            let detected_card = detected_row(&keys.detected);
            if window.get_detected_card() != detected_card {
                window.set_detected_card(detected_card);
            }
            update_stats_page(&window, &latest_stats, &stats_model, &mut cpu_history);
        },
    );
    timer
}

/// Redraw the plot and the status line from the control thread's history.
fn update_control_page(window: &MainWindow, shared: &SharedState, output_board: &OutputBoard) {
    // Copy what we need out and release the lock straight away, so the
    // control thread is blocked for as short a time as possible. The
    // inner braces end the guard's scope.
    let (history, settings, autotune, curve, curve_status) = {
        let guard = shared.lock().unwrap();
        (
            guard.history.iter().copied().collect::<Vec<Sample>>(),
            guard.settings,
            guard.autotune.clone(),
            guard.pump_curve,
            guard.curve_status.clone(),
        )
    };
    show_autotune(window, shared, &autotune);
    // The pump curve section: the curve in use, and the sweep's state.
    let (curve_state, curve_text) = match &curve_status {
        CurveStatus::Idle => (0, format!("In use: {}.", curve.describe())),
        CurveStatus::Measuring { step, duty } => (
            1,
            format!("Measuring {step} of 6: pump A at {:.0} %, 5 s each.", duty * 100.0),
        ),
        CurveStatus::Done(text) => (0, text.clone()),
        CurveStatus::Failed(reason) => (3, format!("Pump curve: {reason}. In use: {}.", curve.describe())),
    };
    window.set_curve_state(curve_state);
    if window.get_curve_text() != curve_text.as_str() {
        window.set_curve_text(curve_text.into());
    }

    // `.iter().map(...)` transforms each sample lazily; the closure
    // `|s| s.measured` picks one field. `.into()` converts a Rust String
    // into Slint's string type.
    let pv_max = settings.input.max();
    let measured = history.iter().map(|s| s.measured);
    window.set_level_path(build_path(measured, pv_max, HISTORY_LEN).into());
    let setpoints = history.iter().map(|s| s.setpoint);
    window.set_setpoint_path(build_path(setpoints, pv_max, HISTORY_LEN).into());
    let outputs = history.iter().map(|s| s.output);
    window.set_output_path(build_path(outputs, 1.0, HISTORY_LEN).into());
    // Cascade: the measured flow as a fourth line, 0..max flow.
    let flow_path = if matches!(settings.input, Input::Cascade { .. }) {
        let flows = history.iter().map(|s| s.flow);
        build_path(flows, settings.inner.max_flow.max(0.1), HISTORY_LEN)
    } else {
        String::new()
    };
    window.set_flow_path(flow_path.into());

    // `.last()` returns an Option: the history is empty at first.
    if let Some(latest) = history.last() {
        // The big readout. A missing reading is NaN: show a dash then.
        window.set_pv_valid(latest.measured.is_finite());
        if latest.measured.is_finite() {
            window.set_pv_value(latest.measured as f32);
        }
        window.set_output_value(latest.output as f32);
        // In auto, let the Output slider follow the live output, so
        // switching to manual starts exactly from there.
        if settings.auto {
            window.set_manual_output(latest.output as f32);
        }
        let output_error = match settings.output {
            Output::Device(id) => output_board.lock().unwrap()[id as usize].error.clone(),
            Output::SimulationOnly => None,
        };
        let mut status = status_text(&settings, latest, output_error);
        match autotune {
            AutotuneStatus::Relay { cycles, .. } => {
                status = format!("AUTO-TUNE 1/2, swing {cycles}  {status}");
            }
            AutotuneStatus::Checking { .. } => status = format!("AUTO-TUNE 2/2, checking  {status}"),
            _ => {}
        }
        if let CurveStatus::Measuring { step, .. } = curve_status {
            status = format!("PUMP CURVE {step}/6  {status}");
        }
        window.set_status(status.into());
    }
}

/// Show the stats thread's newest sample, if the Stats page is open.
fn update_stats_page(
    window: &MainWindow,
    latest_stats: &LatestStats,
    stats_model: &VecModel<StatRow>,
    cpu_history: &mut VecDeque<f64>,
) {
    if window.get_page() != STATS_PAGE {
        // Closed: start a fresh graph next time it opens.
        cpu_history.clear();
        return;
    }
    // `take()` empties the slot, so each sample is shown once.
    let Some(snapshot) = latest_stats.lock().unwrap().take() else {
        return; // no new sample since the last redraw
    };
    if cpu_history.len() == CPU_HISTORY_LEN {
        cpu_history.pop_front();
    }
    cpu_history.push_back(snapshot.cpu_percent.unwrap_or(f64::NAN));
    let cpu = cpu_history.iter().copied();
    window.set_cpu_path(build_path(cpu, 100.0, CPU_HISTORY_LEN).into());
    update_rows(stats_model, stat_rows(&snapshot));
}

#[cfg(test)]
mod tests {
    use super::*;
    use pid_rust_demo::sensors::FLOW_RATE;

    #[test]
    fn the_auto_button_keeps_a_real_input_after_an_e_stop() {
        let flow = Input::Sensor {
            sensor: SensorId::Flow,
            signal: FLOW_RATE,
        };
        let pump_a = Output::Device(OutputId::PumpA);
        // After an e-stop: real input, output on the simulation. Going
        // live keeps the input and brings pump A back.
        assert_eq!(real_sim_flip(flow, Output::SimulationOnly), (flow, pump_a));
        // Live: back to the simulated version and "simulation only".
        let (input, output) = real_sim_flip(flow, pump_a);
        assert!(input.is_simulated());
        assert_eq!(output, Output::SimulationOnly);
        // From the simulation: the real version and pump A.
        let (input, output) = real_sim_flip(Input::SimulatedTank, Output::SimulationOnly);
        assert!(!input.is_simulated());
        assert_eq!(output, pump_a);
    }
}
