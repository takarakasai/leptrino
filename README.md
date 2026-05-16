# leptrino-rs

Rust driver and protocol layer for [Leptrino](https://www.leptrino.co.jp/)
6-axis force/torque sensors (CFS series) over RS-422 — typically through a
USB-serial converter.

Workspace layout:

| Crate               | Purpose                                                                 | Built by default |
| ------------------- | ----------------------------------------------------------------------- | ---------------- |
| `leptrino-protocol` | `no_std`, no-I/O wire-format codec (DLE/STX/ETX framing + BCC).         | yes              |
| `leptrino`          | Synchronous `serialport`-backed driver wrapping the protocol crate.     | yes              |
| `leptrino-tui`      | Terminal-UI viewer (`ratatui`). Opt-in — see "TUI" below.               | no               |

Documentation for the wire format lives in [`doc/communication_spec.md`](doc/communication_spec.md).

## Quick start

```bash
# Stream raw force/torque to stdout
cargo run --example stream -- --device /dev/ttyUSB0

# Stream with engineering units (need rated capacities from the sticker)
cargo run --example stream -- --device /dev/ttyUSB0 --rated 200,200,400,8,8,8

# One-shot read
cargo run --example single -- --device /dev/ttyUSB0

# Zero (tare) the sensor
cargo run --example zero -- --device /dev/ttyUSB0

# Product info
cargo run --example info -- --device /dev/ttyUSB0
```

## API at a glance

```rust
use std::time::Duration;
use leptrino::{Leptrino, DEFAULT_BAUD};

let mut sensor = Leptrino::open("/dev/ttyUSB0", DEFAULT_BAUD, Duration::from_millis(500))?;

sensor.zero()?;
let raw = sensor.read_single()?;          // one-shot
println!("F={:?}  M={:?}", raw.force, raw.moment);

sensor.start_stream()?;
loop {
    let raw = sensor.read_sample()?;      // streaming
    let si = raw.to_si(&[200.0, 200.0, 400.0, 8.0, 8.0, 8.0]);
    println!("{:?}", si);
}
```

## TUI

The `leptrino-tui` crate is a live terminal viewer for the sensor. It is
**not built by default** — the workspace's `default-members` excludes it, so
`cargo build` / `cargo test` ignore both the crate and its `ratatui`
dependency tree.

Two layers of opt-in are wired up:

```bash
# Build the binary (workspace-level opt-in via -p).
cargo build -p leptrino-tui

# Install it on $PATH.
cargo install --path crates/leptrino-tui

# Inside the crate the binary is also gated by a `tui` feature.
# Disabling default features produces no targets at all:
cargo build -p leptrino-tui --no-default-features   # builds nothing

# Build the whole workspace including the TUI:
cargo build --workspace
```

Run it:

```bash
leptrino-tui --device /dev/ttyUSB0 --rated 200,200,400,8,8,8
```

Keys: `q` / `Esc` quit, `z` zero, `r` restart streaming after a transient
error.

## Status

- Wire-format codec (framing, byte-stuffing, BCC): tested and stable.
- Command bytes follow the Leptrino CFS-A RS-422 manual; older firmware
  may use ASCII codes. See [`doc/communication_spec.md`](doc/communication_spec.md#known-caveats).
- Rated-capacity parsing is intentionally untyped — pass `--rated` on the
  command line or read the sticker.
