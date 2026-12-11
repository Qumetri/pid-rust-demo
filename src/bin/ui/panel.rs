//! What the five buttons under the screen do. The driver that reads them is
//! src/buttons.rs; this file runs on the UI thread.
//!
//!   Settings   next page: Control → Tuning → Sensors → Stats → Control
//!   Kp Ki Kd   open the Tuning page with that gain ready for the keypad:
//!              type the number, # sets it (as tapping the value does).
//!              Pressed again, it cancels. Ki in P or PD mode turns the
//!              integral on (P → PI, PD → PID); Kd turns the derivative on
//!              (P → PD, PI → PID), so the new gain has an effect.
//!   Reset      while typing: cancel. Otherwise: the tuning (mode, gains,
//!              action, anti-windup, D filter, output limits, the
//!              cascade's inner loop) goes back to
//!              the starting values and the controller's memory (integral)
//!              is cleared. Setpoint, auto/manual and the input and output
//!              choices stay as they are.
//!
//! On a computer, F1–F5 stand for the five buttons, left to right.

use crate::control::{Settings, SharedState};
use crate::entry::{self, SharedEditor};
use crate::MainWindow;
use pid_rust_demo::buttons::Button;
use pid_rust_demo::pid::{Action, Mode};

/// Number of pages (Control, Tuning, Sensors, Stats).
const PAGES: i32 = 4;
const TUNING_PAGE: i32 = 1;

/// What the buttons need besides the window.
pub struct Panel {
    pub editor: SharedEditor,
    pub shared: SharedState,
    /// The starting settings, for Reset.
    pub defaults: Settings,
}

pub fn press(window: &MainWindow, panel: &Panel, button: Button) {
    match button {
        Button::Settings => {
            entry::cancel(window, &panel.editor);
            show_page(window, (window.get_page() + 1) % PAGES);
        }
        Button::Kp | Button::Ki | Button::Kd => {
            if window.get_page() != TUNING_PAGE {
                entry::cancel(window, &panel.editor);
                show_page(window, TUNING_PAGE);
            }
            let mode = with_term(window.get_mode_index(), button);
            if mode != window.get_mode_index() {
                window.set_mode_index(mode);
                window.invoke_settings_changed();
            }
            let field = match button {
                Button::Kp => entry::KP,
                Button::Ki => entry::KI,
                _ => entry::KD,
            };
            entry::request_gain(window, &panel.editor, field);
        }
        Button::Reset => {
            if !entry::cancel(window, &panel.editor) {
                restore_tuning(window, &panel.defaults);
                panel.shared.lock().unwrap().reset_controller = true;
            }
        }
    }
}

/// Change page the way a tab does.
fn show_page(window: &MainWindow, page: i32) {
    window.set_page(page);
    window.invoke_page_changed(page);
}

/// The mode (the Tuning page's index: 0 P, 1 PI, 2 PD, 3 PID) with the
/// term of `button` switched on.
fn with_term(mode: i32, button: Button) -> i32 {
    match (button, mode) {
        (Button::Ki, 0) => 1, // P -> PI
        (Button::Ki, 2) => 3, // PD -> PID
        (Button::Kd, 0) => 2, // P -> PD
        (Button::Kd, 1) => 3, // PI -> PID
        _ => mode,
    }
}

pub fn mode_index(mode: Mode) -> i32 {
    match mode {
        Mode::P => 0,
        Mode::Pi => 1,
        Mode::Pd => 2,
        Mode::Pid => 3,
    }
}

/// Put the starting tuning back on the Tuning page, and tell the control
/// thread, the same way moving a slider does.
fn restore_tuning(window: &MainWindow, defaults: &Settings) {
    window.set_mode_index(mode_index(defaults.mode));
    window.set_kp(defaults.gains.kp as f32);
    window.set_ki(defaults.gains.ki as f32);
    window.set_kd(defaults.gains.kd as f32);
    window.set_inverted(defaults.options.action == Action::Inverted);
    window.set_anti_windup(defaults.options.anti_windup);
    window.set_d_filter(defaults.options.d_filter_s as f32);
    window.set_out_min(defaults.out_min as f32);
    window.set_out_max(defaults.out_max as f32);
    window.set_inner_kp(defaults.inner.kp as f32);
    window.set_inner_ki(defaults.inner.ki as f32);
    window.set_max_flow(defaults.inner.max_flow as f32);
    window.invoke_settings_changed();
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ki_and_kd_switch_their_term_on() {
        assert_eq!(with_term(0, Button::Ki), 1);
        assert_eq!(with_term(2, Button::Ki), 3);
        assert_eq!(with_term(0, Button::Kd), 2);
        assert_eq!(with_term(1, Button::Kd), 3);
        // Already on, or Kp: no change.
        assert_eq!(with_term(3, Button::Ki), 3);
        assert_eq!(with_term(1, Button::Ki), 1);
        assert_eq!(with_term(0, Button::Kp), 0);
    }

    #[test]
    fn mode_index_matches_the_segmented_buttons() {
        assert_eq!(mode_index(Mode::P), 0);
        assert_eq!(mode_index(Mode::Pid), 3);
    }
}
