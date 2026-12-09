# CLAUDE.md

Rust PID controller for a Raspberry Pi 4 with a Touch Display 2 (Slint UI), driving pumps from ultrasonic and flow
sensors.

**Before you start, read the latest handoff in [`docs/PROJECT-NOTES.md`](docs/PROJECT-NOTES.md)** (§12, 8 December
2026: pump wiring, panel buttons, external sensor port, the checklist for the next session on the Pi). Every pin is in
[`docs/IO-MAP.md`](docs/IO-MAP.md); Pi setup in [`docs/PI-SETUP.md`](docs/PI-SETUP.md).

- Pull first: `git fetch && git status -sb`, then `git pull --ff-only` (the project is worked on from a server, a Mac
  and the Pi).
- After any GPIO change in `src/pins.rs` (or a VMA409 change in `src/vma409_svg.rs`): `UPDATE_PINOUT=1 cargo test --lib svg`
  and commit the SVGs with it.
- `cargo test` and `cargo clippy --all-targets` before committing.
