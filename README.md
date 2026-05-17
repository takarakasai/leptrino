# leptrino-rs

Rust driver, protocol codec, and live terminal UI for
[Leptrino](https://www.leptrino.co.jp/) CFS-series 6-axis force/torque
sensors over RS-422 (Leptrino-supplied USB-CDC cable or generic USB ⇄ RS-422
converter).

## Workspace

| Crate                                   | Purpose                                                                | Built by default |
| --------------------------------------- | ---------------------------------------------------------------------- | ---------------- |
| [`leptrino-protocol`](crates/leptrino-protocol) | `no_std`, zero-dependency wire-format codec (framing + BCC + parsers). | ✅               |
| [`leptrino`](crates/leptrino)                   | Synchronous `serialport`-backed driver wrapping the codec.             | ✅               |
| [`leptrino-tui`](crates/leptrino-tui)           | `ratatui` live viewer with LPF and 1-Q-1-A command queries.            | ❌ (opt-in)      |

Documentation:

- [`doc/spec.md`](doc/spec.md) — software specification (architecture, API surface, features).
- [`doc/communication_spec.md`](doc/communication_spec.md) — on-the-wire byte format.
- `ref/` (gitignored) — Leptrino-supplied protocol manual (rev 1.31) and Linux C sample.
  Obtain directly from Leptrino; this repository's protocol implementation is derived
  from those materials and verified by byte-exact reference tests.

## TUI

```
┌─ leptrino-tui ──────────────────────────────────────────────────────────────┐
│ device /dev/ttyUSB0  baud 460800  model PFS080YA08RC1  rate 1199.8 Hz       │
│ lpf  120 Hz  rated Fxyz=200/200/400 N Mxyz=8.0/8.0/8.0 N·m                  │
├─ force / torque ────────────────────────────────────────────────────────────┤
│ Fx     -2341     -23.410 N    ████████████░░░░░░░░░░░░░░░░  46.8%           │
│ Fy        12       0.120 N    ░░░░░░░░░░░░░░░░░░░░░░░░░░░░   0.2%           │
│ Fz       127       2.540 N    █░░░░░░░░░░░░░░░░░░░░░░░░░░░   1.3%           │
│ Mx         0       0.000 Nm   ░░░░░░░░░░░░░░░░░░░░░░░░░░░░   0.0%           │
│ My        45       0.036 Nm   ░░░░░░░░░░░░░░░░░░░░░░░░░░░░   0.4%           │
│ Mz        -8      -0.006 Nm   ░░░░░░░░░░░░░░░░░░░░░░░░░░░░   0.1%           │
├─────────────────────────────────────────────────────────────────────────────┤
│ q quit  z tare  c clear  r restart  i info  m limit  l lpf:120Hz  +/- …     │
└─────────────────────────────────────────────────────────────────────────────┘
```

### Quick start

```bash
# Build everything (TUI included)
cargo build --workspace --release

# Run — auto-queries model + rated capacity on startup; SI units are live
target/release/leptrino-tui --device /dev/ttyUSB0

# Install on $PATH
cargo install --path crates/leptrino-tui
```

### Key bindings

| Key        | Action                                                      |
| ---------- | ----------------------------------------------------------- |
| `q` / `Esc`| Quit                                                        |
| `z`        | Software tare (capture current reading as zero)             |
| `c`        | Clear tare                                                  |
| `r`        | Restart stream                                              |
| `l`        | Toggle low-pass filter on / off                             |
| `+` / `=`  | Increase LPF cutoff                                         |
| `-` / `_`  | Decrease LPF cutoff                                         |
| `i`        | Query `CMD_GET_INF` (model / serial / firmware / rate)      |
| `m`        | Query `CMD_GET_LIMIT` (rated capacity per axis)             |

### CLI options

```text
leptrino-tui [--device PATH]      default /dev/ttyUSB0
             [--baud N]           default 460800
             [--rated F,F,F,F,F,F]  seed SI conversion (auto-overwritten by sensor)
             [--lpf-cutoff HZ]    default 120 (range 10–1200; 0 disables)
```

## Library usage

Add the driver to your `Cargo.toml`:

```toml
[dependencies]
leptrino = { path = "../leptrino/crates/leptrino" }  # or git/version
```

Stream samples in SI units:

```rust
use std::time::Duration;
use leptrino::{DEFAULT_BAUD, Leptrino};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut sensor = Leptrino::open(
        "/dev/ttyUSB0",
        DEFAULT_BAUD,
        Duration::from_millis(500),
    )?;

    // Pull rated capacity from the sensor — no need to know it ahead of time.
    let rated = sensor.read_rated_limits()?;

    sensor.start_stream()?;
    sensor.tare()?;                       // software zero
    for _ in 0..1000 {
        let raw = sensor.read_sample()?;
        let si  = raw.to_si(&rated);      // [Fx, Fy, Fz, Mx, My, Mz]
        println!("{:?}", si);
    }
    sensor.stop_stream()?;
    Ok(())
}
```

For purely framing-level work (e.g. on `no_std` MCUs forwarding bytes),
depend only on `leptrino-protocol`.

## Examples

```bash
# Continuous stream (auto-rated → SI units)
cargo run --example stream -- --device /dev/ttyUSB0 --auto-rated

# Single-shot read (start → read → stop wrapper)
cargo run --example single -- --device /dev/ttyUSB0

# Product info + rated capacity
cargo run --example info   -- --device /dev/ttyUSB0

# Software-tare demo
cargo run --example zero   -- --device /dev/ttyUSB0

# Raw-byte dump — best diagnostic when communication is misbehaving
cargo run --example dump   -- --device /dev/ttyUSB0 --send start
cargo run --example dump   -- --device /dev/ttyUSB0 --raw-cmd 0x2A
```

## Build configuration

The TUI is gated two ways so library consumers stay light:

```bash
cargo build                                           # protocol + driver only
cargo build -p leptrino-tui                           # builds the TUI bin
cargo build -p leptrino-tui --no-default-features     # produces no targets
cargo build --workspace                               # everything
```

Implementation:

- Workspace `default-members` excludes `leptrino-tui` from the default build,
  so `ratatui` and its dependency tree are never compiled unless asked for.
- `leptrino-tui`'s `tui` feature (default on) gates `ratatui` via
  `[dependencies] ratatui = { version = "0.29", optional = true }` and
  `[[bin]] required-features = ["tui"]`.

See [`doc/spec.md §7`](doc/spec.md#7-build-configuration) for details.

## Hardware compatibility

- Verified against Leptrino CFS-series sensors using the documented RS-422
  protocol (rev 1.31).
- Default baud is **460 800 bps**, 8N1, no flow control.
- Defaults to the **broadcast** address (`TermNo = 0xFF`).

If your sensor responds with `DLE NAK` (`10 15`) to every command, the
framing is fine but the command code is unknown to your firmware — see
[`doc/communication_spec.md#known-caveats`](doc/communication_spec.md#known-caveats)
and use `examples/dump --raw-cmd 0xXX` to probe alternative codes.

## License

Apache-2.0. See [`LICENSE`](LICENSE).
