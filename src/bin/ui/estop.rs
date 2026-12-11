//! What the screen does when the e-stop is pressed (src/estop.rs reads
//! the button): show the warning (estop.slint) and switch the controller
//! to the simulation, so nothing real starts again by itself after the
//! button is released.
//!
//! The control thread switches the real outputs off on its own, within
//! one step; this part only changes the settings and the screen. It runs
//! from the screen timer, about 30 times a second.

use crate::MainWindow;
use pid_rust_demo::estop::EStop;
use pid_rust_demo::outputs::Output;
use pid_rust_demo::sensors::Input;

pub struct Watch {
    pub estop: EStop,
    pub inputs: Vec<Input>,
    pub outputs: Vec<Output>,
    was_stopped: bool,
}

impl Watch {
    pub fn new(estop: EStop, inputs: Vec<Input>, outputs: Vec<Output>) -> Self {
        Watch {
            estop,
            inputs,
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
            // typed meanwhile, the selection stays on the simulation.
            self.select_simulation(window);
        }
        if window.get_estop_pressed() != stopped {
            window.set_estop_pressed(stopped);
        }
        self.was_stopped = stopped;
    }

    /// Select the simulated version of the current input and "simulation
    /// only" as the output, then apply them like a change in the
    /// drop-downs. Does nothing if both are already simulated.
    fn select_simulation(&self, window: &MainWindow) {
        let input = self
            .inputs
            .get(window.get_input_index() as usize)
            .copied()
            .unwrap_or(Input::SimulatedTank);
        let output = self
            .outputs
            .get(window.get_output_index() as usize)
            .copied()
            .unwrap_or(Output::SimulationOnly);
        if input.is_simulated() && output == Output::SimulationOnly {
            return;
        }
        let input = if input.is_simulated() {
            input
        } else {
            input.counterpart()
        };
        if let Some(index) = self.inputs.iter().position(|i| *i == input) {
            window.set_input_index(index as i32);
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
