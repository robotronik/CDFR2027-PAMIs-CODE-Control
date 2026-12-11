# AGENTS.md

Control firmware for a PAMI robot (Coupe de France de Robotique 2027, Robotronik): 3-wheel holonomic
drivetrain, OTOS odometry and 4 servos, driven over SPI by a separate BrainBoard.
ESP32-S3, Rust `no_std`, esp-hal 1.2, esp-rtos (Embassy).

**Keep everything as simple as possible.**

## Build & test

```sh
source ~/export-esp.sh          # first, or the Xtensa linker is not found
cargo build
cargo run                       # flash + serial monitor
cd tests/host && cargo test     # HAL-free maths, on the PC
cargo hil                       # tests/hil/, on the board over USB (needs probe-rs)
```

Keep the partition flags from `.cargo/config.toml` on any other flash command: `--erase-parts otadata`
makes a USB flash win over an OTA image.

## Architecture

- **Core 1** runs only `MotorControlTask` (motors + OTOS, 8 KB stack). Drivers that bind interrupts
  (`Otos::new`) must be created inside its closure in `main.rs`. **Core 0** runs the rest.
- **Tasks own their hardware and data** and talk only through the `embassy_sync` channels declared in
  `main.rs`, passed in as endpoints. No other globals. `CriticalSectionRawMutex` across cores.
- `board.rs` is the single source of truth for pins and peripherals.
- `motor_control/`: `motor_control_task.rs` (control loop), `motors.rs` (PWM), `control_law.rs` (PID), `otos.rs` (sensor).
- `brain_comm/`: `protocol.rs` (frames, no I/O), `communication.rs` (SPI, routing), `ota.rs` (updates, trial boot).
- The Brain is the SPI master ([wire format](https://github.com/robotronik/CDFR2027-PAMIs-CODE-Control/wiki/BrainBoard-SPI-Protocol)).
  It sends `SetPose` at the start signal: poses are in the table frame from then on.

## Code conventions

- Booleans read as a question (`is_frame_valid`), functions that wait say so (`wait_for_brain`).
- One job per function: a long one becomes a list of calls. Name each condition instead of chaining them.
- No bare numbers: name them.
- Comments: only the non-obvious why, in one `//` line.
- `foo.rs` + `foo/` modules; the root file only has private `mod`s and explicit `pub use`.
- A task defines its own inbox (command enum, depth, channel aliases) and a `XxxTask::spawn(&spawner, ...)`.
- Log with `info!`, `warn!`, `debug!`, not `println!`. Filter: `ESP_LOG` in `.cargo/config.toml`.
- Keep maths free of HAL types so it can be host-tested.

## Working rules

- `DEBUG_ENABLE_*` in `debug.rs` turn components off. Never commit one set to `false`.
- Commit straight to `master` as `(type:) summary`. Don't commit `.claude/`.
- Prefer the codebase-memory-mcp graph over reading files (`search_graph`, `trace_path`, `get_code_snippet`).
