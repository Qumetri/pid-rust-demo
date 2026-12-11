//! The library part of the project.
//!
//! A Cargo package can contain one library plus any number of programs.
//! We have two programs (the terminal demo and the window demo) that both
//! need the controller and the simulated tank, so that shared code lives
//! here and each program imports it with `use pid_rust_demo::...`.
//!
//! `pub mod` makes each file (or folder with a mod.rs) part of the library
//! and visible to its users.

pub mod autotune;
pub mod buttons;
pub mod cascade;
pub mod detect;
pub mod estop;
pub mod hw;
pub mod keypad;
pub mod outputs;
pub mod pid;
pub mod pinout_svg;
pub mod pins;
pub mod pump_curve;
pub mod plant;
pub mod sensors;
pub mod stats;
pub mod vma409_svg;
