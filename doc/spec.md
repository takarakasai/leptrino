# leptrino-rs — software specification

This document captures the design and feature scope of the workspace under
`dp/leptrino/`. For the on-the-wire byte format see
[`communication_spec.md`](communication_spec.md); for the Leptrino-supplied
reference, see `ref/` (`PDF rev 1.31` + Linux C sample).

## 1. Purpose

A Rust toolkit for Leptrino CFS-series 6-axis force/torque sensors
communicating over RS-422 (typically through the Leptrino-supplied USB-CDC
cable or a generic RS-422⇄USB converter). The toolkit provides:

- A `no_std` pure-Rust **wire-format codec** (framing, BCC, byte-stuffing,
  command encoders, response parsers).
- A synchronous **serial driver** wrapping `serialport`.
- A live **terminal UI viewer** built on `ratatui`.

Non-goals: async runtime support, multi-sensor multiplexing, hardware
firmware updates.

## 2. Hardware scope

| Item                 | Value                                                  |
| -------------------- | ------------------------------------------------------ |
| Sensor family        | Leptrino CFS series (e.g. PFS080YA08RC1, CFS018CA101U) |
| Physical             | RS-422, full-duplex                                    |
| Default baud         | 460 800 bps (Leptrino factory setting)                 |
| Framing              | 8 data bits, no parity, 1 stop bit, no flow control    |
| Address              | Broadcast (`TermNo = 0xFF`)                            |
| Protocol reference   | Leptrino CFS protocol manual rev 1.31                  |

## 3. Workspace architecture

Three crates with strict layering — lower crates never depend on higher
ones:

```
┌─────────────────────────────────────────────────────────┐
│ leptrino-tui      (bin, opt-in, std + ratatui)          │  user-facing TUI
├─────────────────────────────────────────────────────────┤
│ leptrino          (lib, std + serialport)               │  blocking I/O driver
├─────────────────────────────────────────────────────────┤
│ leptrino-protocol (lib, no_std, zero deps)              │  pure protocol codec
└─────────────────────────────────────────────────────────┘
```

The split lets embedded / `no_std` consumers use just the codec, while
desktop binaries pull in the full driver and (optionally) the TUI.

## 4. `leptrino-protocol` (codec)

`#![no_std]`, no allocations, no I/O. All routines operate on caller-supplied
byte buffers.

### 4.1 Framing (`frame.rs`)

| Symbol               | Purpose                                                  |
| -------------------- | -------------------------------------------------------- |
| `encode_frame`       | Build a `DLE STX … DLE ETX BCC` frame with byte-stuffing |
| `try_decode`         | Zero-copy decode (data slice borrowed from input)        |
| `decode_into`        | Decode into a caller-owned data buffer (handles stuffed) |
| `Frame { addr, command, data }` | Decoded view                                  |
| `DecodeError`        | `NeedMore` / `BadHeader` / `BadStuffing` / `BadLength` / `Checksum` / `PayloadTooLarge` |

Implementation invariants (verified by tests):

- `LEN` field = de-stuffed body length **including the LEN byte itself**.
- `BCC` = XOR of body bytes (`LEN, TermNo, CMD, DATA…`) ⊕ `ETX` (trailing
  `DLE` is **not** folded in).
- Body bytes equal to `0x10` are doubled on the wire; the start `DLE STX`,
  the end `DLE ETX`, and the `BCC` byte are never stuffed.
- Reference test: `encode_frame(0x32, &[0x00], …) == [10 02 04 FF 32 00 10 03 CA]`.

### 4.2 Command codec (`command.rs`)

Documented command set (only these 4 exist):

| `Command`      | Code | Helper                |
| -------------- | ---- | --------------------- |
| `Information`  | 0x2A | `encode_info`         |
| `GetLimit`     | 0x2B | `encode_get_limit`    |
| `StartStream`  | 0x32 | `encode_start_stream` |
| `StopStream`   | 0x33 | `encode_stop_stream`  |

All helpers append the mandatory `Rsv = 0x00` byte after `CMD`.

### 4.3 Response parsers (`response.rs`)

| Function              | Returns                                              |
| --------------------- | ---------------------------------------------------- |
| `parse_force_torque`  | `ForceTorqueRaw { result, force[3], moment[3], temperature, status }` (17 B) |
| `parse_product_info`  | `ProductInfo { model[16], serial[8], version[4], output_rate[6] }` |
| `parse_rated_limits`  | `RatedLimits { result, limits[6: f32] }`             |

`ForceTorqueRaw::to_si(&[f32; 6])` performs the standard
`raw / 10_000 × rated` conversion.

## 5. `leptrino` (driver)

Synchronous, blocking, single-port. Wraps `serialport` with a small RX
buffer, the protocol decoder, and byte-by-byte resync on malformed input.

### 5.1 Public API

| Item                                       | Purpose                                                 |
| ------------------------------------------ | ------------------------------------------------------- |
| `DEFAULT_BAUD = 460_800`                   | Leptrino factory default                                |
| `Leptrino::open(device, baud, timeout)`    | Open + configure port                                   |
| `Leptrino::from_port(port, timeout)`       | Wrap a pre-opened port                                  |
| `set_response_timeout(d)`                  | Update per-call deadline                                |
| `flush_rx()`                               | Drop buffered + in-flight bytes                         |
| `start_stream()` / `stop_stream()`         | `CMD_DATA_START` / `CMD_DATA_STOP`                       |
| `read_sample() → ForceTorqueRaw`           | Block until next streaming frame (tare-adjusted)        |
| `read_product_info() → ProductInfo`        | `CMD_GET_INF` (stream must be stopped)                  |
| `read_rated_limits() → [f32; 6]`           | `CMD_GET_LIMIT` (stream must be stopped)                |
| `tare()` / `clear_tare()` / `tare_offset()`| Software-side zero (sensor has no hardware tare)        |
| `read_any_frame() → (addr, cmd, data)`     | Diagnostic: next frame regardless of CMD                |

### 5.2 Error model

`Error::{SerialPort, Io, Encode, Decode, Parse, Timeout, UnexpectedCommand, SensorResult{result}}`.
`SensorResult` surfaces non-OK `ucResult` codes from the sensor
(`RES_ERR_LEN=1`, `UNDEF=2`, `VAL=3`, `STATUS=4`).

### 5.3 Software tare

The Leptrino protocol has no hardware zero command. `tare()` captures the
next sample's raw counts as an offset; subsequent `read_sample()` calls
subtract the offset (saturating). `clear_tare()` removes the offset.

## 6. `leptrino-tui` (terminal UI)

Built on `ratatui` 0.29 with `crossterm`. Architecture:

```
[main thread]                       [sensor thread]
  ratatui render loop  ◄──mpsc──    Leptrino driver
  key handling          ev_tx        start_stream / read_sample
       │                             tare / stop / queries
       └──mpsc──cmd_tx────────────►
```

### 6.1 Features

- **Live 6-axis display** — raw count + SI value + colored Gauge
  (green / yellow / red by load ratio).
- **Auto-query on startup** — `CMD_GET_INF` and `CMD_GET_LIMIT` are
  issued before streaming begins so model name + rated capacities are
  ready immediately.
- **Software tare / clear-tare** via `z` / `c`.
- **First-order RC LPF**, dt-adaptive, cutoff configurable at runtime
  (10–1200 Hz, default 120 Hz). dt is measured from sensor-thread
  timestamps to avoid UI-burst aliasing.
- **1-Q-1-A command queries** via popup overlay — `i` for `CMD_GET_INF`,
  `m` for `CMD_GET_LIMIT`. The sensor thread brackets each query with
  `stop_stream` / `start_stream` automatically.
- **Receive-rate counter** in header (rolling 500 ms window).

### 6.2 Key bindings

| Key        | Action                                                       |
| ---------- | ------------------------------------------------------------ |
| `q` / `Esc`| Quit                                                         |
| `z`        | Software tare (capture current as zero)                      |
| `c`        | Clear tare                                                   |
| `r`        | Restart stream (stop + start)                                |
| `l`        | Toggle LPF on/off (re-seeds filter)                          |
| `+` / `=`  | Increase LPF cutoff (adaptive step)                          |
| `-` / `_`  | Decrease LPF cutoff (adaptive step)                          |
| `i`        | Send `CMD_GET_INF`, show response popup                      |
| `m`        | Send `CMD_GET_LIMIT`, show response popup + update SI rated  |

### 6.3 CLI

```
leptrino-tui [--device PATH] [--baud N] [--rated F,F,F,F,F,F]
             [--lpf-cutoff HZ]
```

`--rated` seeds the SI conversion; auto-query overrides it on success.
`--lpf-cutoff 0` starts with the filter disabled.

## 7. Build configuration

Workspace `Cargo.toml`:

```toml
members = [
    "crates/leptrino-protocol",
    "crates/leptrino",
    "crates/leptrino-tui",
]
default-members = [
    "crates/leptrino-protocol",
    "crates/leptrino",
]
```

- `cargo build` / `cargo test` skip the TUI (and never pull in `ratatui`).
- `cargo build -p leptrino-tui` builds the binary.
- `leptrino-tui`'s `tui` feature (default on) gates the `ratatui` dep
  via `[[bin]] required-features = ["tui"]`; `--no-default-features`
  produces no targets.

## 8. Diagnostic example

`leptrino/examples/dump.rs` opens the port, optionally sends one frame
(named command or arbitrary CMD byte via `--raw-cmd 0xXX`), and dumps
received bytes in hex with detected frame boundaries plus DLE ACK / DLE
NAK short responses. Indispensable when the sensor's firmware differs
from the documented behaviour.

## 9. Testing

| Crate                 | Coverage                                                                                                  |
| --------------------- | --------------------------------------------------------------------------------------------------------- |
| `leptrino-protocol`   | 10 unit tests: framing round-trips (stuffed / unstuffed), bad-header / length / checksum / need-more, byte-exact reference TX, F/T parser, info parser, rated-limit parser. |
| `leptrino`            | 1 doctest (compile-only) for usage example.                                                                |
| `leptrino-tui`        | None (binary; covered by manual bench testing).                                                            |

## 10. References

- [`doc/communication_spec.md`](communication_spec.md) — wire format reference.
- `ref/leptrino_cfs_ftsensor_communication_protocol_spec_1_31.pdf` — Leptrino manual rev 1.31. **Not redistributed**; obtain directly from Leptrino.
- `ref/サンプルプログラム/Linux/` — Leptrino-supplied C sample (`main.c`, `rs_comm.c`, `pComResInternal.h`, `pCommon.h`). **Not redistributed**; basis for the encoder/decoder and verified by byte-exact reference tests in [`crates/leptrino-protocol/src/frame.rs`](../crates/leptrino-protocol/src/frame.rs).
