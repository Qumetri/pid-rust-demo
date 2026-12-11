//! Typing a number with the keypad (or a computer keyboard).
//!
//! Tap the value at the right end of a slider row: it gets a frame and
//! the keys type into it.
//!   0–9   digits
//!   *     decimal point; pressed again, it clears what was typed
//!   #     confirm: the slider jumps to the typed value
//! With nothing tapped, typing on the Control page edits the Setpoint.
//! A value outside the slider's range is set to the nearest end.
//! Changing page, or tapping the value again, cancels. The Kp, Ki and Kd
//! buttons under the screen open those values the same way (panel.rs).
//!
//! On a computer keyboard, `.` or `,` works as `*`, Enter as `#`,
//! Backspace deletes one character and Escape cancels.
//!
//! The screen side is the `Entry` global in widgets.slint: each slider
//! row has a `field` number, and a tap sends this file the field and the
//! slider's range. The typed text goes back through `Entry.text`.

use crate::{Entry, MainWindow};
use slint::ComponentHandle;
use std::cell::RefCell;
use std::rc::Rc;

/// Longest whole-number part accepted (4 digits: up to 9999).
const MAX_WHOLE_DIGITS: usize = 4;

/// What a key press did to the typed text.
#[derive(Debug, PartialEq)]
pub enum Outcome {
    /// Still typing (or the key was ignored).
    Typing,
    /// `#` with a number: set it.
    Set(f64),
    /// `#` with nothing typed, or Escape: leave the value as it was.
    Cancelled,
}

/// The text being typed for one value.
pub struct Buffer {
    pub text: String,
    /// Digits allowed after the point: the slider's own `decimals`, so
    /// the value set is exactly the value shown. 0 means whole numbers.
    decimals: usize,
}

impl Buffer {
    pub fn new(decimals: usize) -> Self {
        Buffer {
            text: String::new(),
            decimals,
        }
    }

    pub fn press(&mut self, key: char) -> Outcome {
        // `split_once` gives the parts before and after the point.
        let (whole, fraction) = match self.text.split_once('.') {
            Some((whole, fraction)) => (whole.len(), Some(fraction.len())),
            None => (self.text.len(), None),
        };
        match key {
            '0'..='9' => match fraction {
                Some(n) if n < self.decimals => self.text.push(key),
                Some(_) => {} // as many decimals as the slider shows
                // A lone "0" is replaced, so "07" never appears.
                None if self.text == "0" => self.text = key.to_string(),
                None if whole < MAX_WHOLE_DIGITS => self.text.push(key),
                None => {}
            },
            '*' | '.' | ',' => {
                if self.decimals > 0 && fraction.is_none() {
                    if self.text.is_empty() {
                        self.text.push('0');
                    }
                    self.text.push('.');
                } else {
                    // A second point (or a point in a whole-number
                    // field) starts over.
                    self.text.clear();
                }
            }
            '\u{8}' => {
                self.text.pop();
            }
            '#' | '\n' | '\r' => {
                // "12." parses as 12; an empty text does not parse.
                return match self.text.parse::<f64>() {
                    Ok(value) => Outcome::Set(value),
                    Err(_) => Outcome::Cancelled,
                };
            }
            '\u{1b}' => return Outcome::Cancelled,
            _ => {}
        }
        Outcome::Typing
    }
}

/// The value being edited: which slider, its range, and the text.
struct Field {
    id: i32,
    minimum: f64,
    maximum: f64,
    /// The slider's display scale: 100 for percentages, which are typed
    /// as 0–100 but stored as 0–1.
    scale: f64,
    buffer: Buffer,
}

impl Field {
    /// The typed value converted back to the slider's own units and
    /// kept inside its range.
    fn stored_value(&self, typed: f64) -> f64 {
        (typed / self.scale).clamp(self.minimum, self.maximum)
    }
}

/// Field numbers, the same as the `field:` of each slider in
/// window.slint.
pub const SETPOINT: i32 = 0;
const MANUAL_OUTPUT: i32 = 1;
const PUMP_B: i32 = 2;
pub const KP: i32 = 3;
pub const KI: i32 = 4;
pub const KD: i32 = 5;
const D_FILTER: i32 = 6;
const OUT_MIN: i32 = 7;
const OUT_MAX: i32 = 8;
const INNER_KP: i32 = 9;
const INNER_KI: i32 = 10;
const MAX_FLOW: i32 = 11;

/// Put a confirmed value into the slider it belongs to.
fn apply(window: &MainWindow, id: i32, value: f32) {
    match id {
        SETPOINT => window.set_setpoint(value),
        MANUAL_OUTPUT => window.set_manual_output(value),
        PUMP_B => window.set_pump_b(value),
        KP => window.set_kp(value),
        KI => window.set_ki(value),
        KD => window.set_kd(value),
        D_FILTER => window.set_d_filter(value),
        OUT_MIN => window.set_out_min(value),
        OUT_MAX => window.set_out_max(value),
        INNER_KP => window.set_inner_kp(value),
        INNER_KI => window.set_inner_ki(value),
        MAX_FLOW => window.set_max_flow(value),
        _ => return,
    }
    // The same path as moving a slider: the control thread gets every
    // setting again.
    window.invoke_settings_changed();
}

/// The editing state, shared by the tap handler, the keyboard handler
/// and the screen timer (all on the UI thread, so `Rc<RefCell>`).
#[derive(Default)]
pub struct Editor {
    field: Option<Field>,
}

pub type SharedEditor = Rc<RefCell<Editor>>;

/// Show the editor's state on the screen.
fn show(window: &MainWindow, editor: &Editor) {
    let entry = window.global::<Entry>();
    match &editor.field {
        Some(field) => {
            entry.set_field(field.id);
            entry.set_text(field.buffer.text.as_str().into());
        }
        None => {
            entry.set_field(-1);
            entry.set_text("".into());
        }
    }
}

/// Handle one key from the keypad or the keyboard. Returns false for a
/// key that means nothing here.
pub fn press(window: &MainWindow, editor: &SharedEditor, key: char) -> bool {
    let mut editor = editor.borrow_mut();
    // The screen cancels by setting `Entry.field` to -1 (a page change).
    let shown = window.global::<Entry>().get_field();
    if editor.field.as_ref().is_some_and(|f| f.id != shown) {
        editor.field = None;
    }
    let starts_number = key.is_ascii_digit() || matches!(key, '*' | '.' | ',');
    if editor.field.is_none() {
        // Nothing tapped: on the Control page, type into the Setpoint.
        if !(starts_number && window.get_page() == 0) {
            return false;
        }
        editor.field = Some(Field {
            id: SETPOINT,
            minimum: 0.0,
            maximum: window.get_pv_max() as f64,
            scale: 1.0,
            // Whole ml/min for the flow rate, tenths of a cm for a level.
            buffer: Buffer::new(window.get_pv_decimals().max(0) as usize),
        });
    }
    let field = editor.field.as_mut().expect("set above");
    match field.buffer.press(key) {
        Outcome::Typing => {}
        Outcome::Set(typed) => {
            let value = field.stored_value(typed);
            let id = field.id;
            editor.field = None;
            apply(window, id, value as f32);
        }
        Outcome::Cancelled => editor.field = None,
    }
    show(window, &editor);
    true
}

/// Start typing into slider `id` with the given range, as a tap on its
/// value does. Asking for the value already being typed cancels instead.
pub fn request(
    window: &MainWindow,
    editor: &SharedEditor,
    id: i32,
    range: (f64, f64),
    scale: f64,
    decimals: usize,
) {
    let mut editor = editor.borrow_mut();
    let shown = window.global::<Entry>().get_field();
    if editor
        .field
        .as_ref()
        .is_some_and(|f| f.id == id && shown == id)
    {
        editor.field = None;
    } else {
        editor.field = Some(Field {
            id,
            minimum: range.0,
            maximum: range.1,
            scale,
            buffer: Buffer::new(decimals),
        });
    }
    show(window, &editor);
}

/// Start typing a gain (`KP`, `KI` or `KD`), for the panel buttons. The
/// ranges and decimals match the Tuning page's sliders in window.slint:
/// the tops come from the window (they depend on the input), Kp has the
/// TuneSlider default of 2 decimals, Ki and Kd 3 (auto-tuned values can
/// be small).
pub fn request_gain(window: &MainWindow, editor: &SharedEditor, id: i32) {
    let (maximum, decimals) = match id {
        KP => (window.get_kp_max() as f64, 2),
        KI => (window.get_ki_max() as f64, 3),
        KD => (window.get_kd_max() as f64, 3),
        _ => return,
    };
    request(window, editor, id, (0.0, maximum), 1.0, decimals);
}

/// Stop typing without changing anything. Returns false if nothing was
/// being typed.
pub fn cancel(window: &MainWindow, editor: &SharedEditor) -> bool {
    let mut editor = editor.borrow_mut();
    let shown = window.global::<Entry>().get_field();
    let typing = editor.field.as_ref().is_some_and(|f| f.id == shown);
    editor.field = None;
    show(window, &editor);
    typing
}

/// Connect the taps on slider values and the computer keyboard.
pub fn connect(window: &MainWindow, editor: &SharedEditor) {
    let entry = window.global::<Entry>();

    let window_weak = window.as_weak();
    let tap_editor = Rc::clone(editor);
    entry.on_request(move |id, minimum, maximum, scale, decimals| {
        let window = window_weak.unwrap();
        request(
            &window,
            &tap_editor,
            id,
            (minimum as f64, maximum as f64),
            scale as f64,
            decimals.max(0) as usize,
        );
    });

    let window_weak = window.as_weak();
    let key_editor = Rc::clone(editor);
    entry.on_key(move |text| {
        let window = window_weak.unwrap();
        // One key gives one character; anything else (arrows, F-keys)
        // is not ours.
        let mut chars = text.chars();
        match (chars.next(), chars.next()) {
            (Some(key), None) => press(&window, &key_editor, key),
            _ => false,
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    fn typed(decimals: usize, keys: &str) -> (String, Outcome) {
        let mut buffer = Buffer::new(decimals);
        let mut last = Outcome::Typing;
        for key in keys.chars() {
            last = buffer.press(key);
        }
        (buffer.text, last)
    }

    #[test]
    fn star_is_the_decimal_point_and_hash_confirms() {
        assert_eq!(typed(2, "0*15#").1, Outcome::Set(0.15));
        assert_eq!(typed(1, "12*5#").1, Outcome::Set(12.5));
        assert_eq!(typed(1, "*5#").1, Outcome::Set(0.5)); // "0.5"
        assert_eq!(typed(1, "12*#").1, Outcome::Set(12.0));
    }

    #[test]
    fn a_second_star_clears() {
        assert_eq!(typed(2, "1*2*").0, "");
        assert_eq!(typed(2, "1*2*3#").1, Outcome::Set(3.0));
        // Whole-number fields (percentages) have no point: * clears.
        assert_eq!(typed(0, "45*").0, "");
    }

    #[test]
    fn decimals_and_length_are_limited() {
        assert_eq!(typed(2, "0*1234").0, "0.12");
        assert_eq!(typed(1, "123456").0, "1234");
        assert_eq!(typed(1, "007").0, "7");
    }

    #[test]
    fn hash_with_nothing_typed_cancels() {
        assert_eq!(typed(1, "#").1, Outcome::Cancelled);
        assert_eq!(typed(1, "5\u{1b}").1, Outcome::Cancelled);
    }

    #[test]
    fn keyboard_keys_work_too() {
        assert_eq!(typed(1, "3.7\n").1, Outcome::Set(3.7));
        assert_eq!(typed(1, "3,7\u{8}9\n").1, Outcome::Set(3.9));
    }

    #[test]
    fn percentages_and_ranges() {
        let field = Field {
            id: OUT_MAX,
            minimum: 0.0,
            maximum: 1.0,
            scale: 100.0,
            buffer: Buffer::new(0),
        };
        assert_eq!(field.stored_value(80.0), 0.8);
        assert_eq!(field.stored_value(250.0), 1.0); // nearest end
    }
}
