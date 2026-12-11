//! What the screen does when the e-stop is pressed (src/estop.rs reads
//! the button): show the warning (estop.slint) and set the output to
//! "Simulation only", so nothing real starts again by itself after the
//! button is released. The input, setpoint, gains and every other setting
//! stay as they were (since 11 December 2026; before, the input switched
//! to its simulated version, which moved the setpoint and the gains).
//!
//! The control thread switches the real outputs off on its own, within
//! one step; this part only changes the settings and the screen. It runs
//! from the screen timer, about 30 times a second.

use crate::MainWindow;
use pid_rust_demo::estop::EStop;
use pid_rust_demo::outputs::Output;

pub struct Watch {
    pub estop: EStop,
    pub outputs: Vec<Output>,
    was_stopped: bool,
}

impl Watch {
    pub fn new(estop: EStop, outputs: Vec<Output>) -> Self {
        Watch {
            estop,
            outputs,
            was_stopped: false,
        }
    }

    /// Called by the screen timer.
    pub fn update(&mut self, window: &MainWindow) {
        let stopped = self.estop.is_stopped();
        if stopped && !self.was_stopped {
            window.set_estop_shown(true);
        }
        if stopped {
            // Every tick, not only on the press: whatever is tapped or
            // typed meanwhile, the output stays on the simulation.
            self.select_simulation_output(window);
        }
        if window.get_estop_pressed() != stopped {
            window.set_estop_pressed(stopped);
        }
        self.was_stopped = stopped;
    }

    /// Select "simulation only" as the output and apply it like a change
    /// in the drop-down. The input is left alone. Does nothing if the
    /// output is already the simulation.
    fn select_simulation_output(&self, window: &MainWindow) {
        let output = self
            .outputs
            .get(window.get_output_index() as usize)
            .copied()
            .unwrap_or(Output::SimulationOnly);
        if output == Output::SimulationOnly {
            return;
        }
        if let Some(index) = self
            .outputs
            .iter()
            .position(|o| *o == Output::SimulationOnly)
        {
            window.set_output_index(index as i32);
        }
        window.invoke_settings_changed();
    }
}
