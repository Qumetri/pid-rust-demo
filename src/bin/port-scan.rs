//! Scan the external sensor port once and print what is connected
//! (draft of the autodetection in src/detect.rs).
//!
//! On the Pi:
//!     sudo systemctl stop pid-ui     # the UI holds the GPIO lines
//!     cargo run --release --bin port-scan
//!     sudo systemctl start pid-ui
//!
//! I²C can be scanned while the UI runs; the GPIO checks report "line in
//! use" then.

fn main() {
    println!("Scanning the external sensor port...\n");
    print!("{}", pid_rust_demo::detect::scan());
}
