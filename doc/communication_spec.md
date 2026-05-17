# Leptrino CFS RS-422 communication spec

This document describes the wire format implemented by `leptrino-protocol`
and `leptrino`. Authoritative source: the Leptrino CFS protocol manual
rev 1.31 and the Leptrino-supplied Linux C sample (`main.c`, `rs_comm.c`,
`pComResInternal.h`, `pCommon.h`). Those materials are vendor-distributed
and not redistributed in this repository (the local `ref/` directory is
gitignored); obtain them directly from Leptrino.

## Serial settings

| Parameter   | Value                                                    |
| ----------- | -------------------------------------------------------- |
| Physical    | RS-422 (via Leptrino-supplied USB-CDC cable or RS-422⇄USB converter) |
| Baud        | 460 800 bps (per `main.c::App_Init`)                     |
| Framing     | 8 data bits, no parity, 1 stop bit, no flow control      |
| Address     | Broadcast (`0xFF`)                                       |

## Frame format

```
[DLE=0x10][STX=0x02][ LEN ][ TermNo=0xFF ][ CMD ][ DATA... ][DLE=0x10][ETX=0x03][ BCC ]
                     \------------- body (byte-stuffed) -------------/
```

- **Body** = `LEN` (1) + `TermNo` (1) + `CMD` (1) + `DATA` (N≥1).
  The minimum body is 4 bytes — all parameterless commands carry a single
  reserved byte (`0x00`) after `CMD`. See `ST_CMD_HEAD` in
  [`pComResInternal.h`](../ref/サンプルプログラム/Linux/pComResInternal.h).
- **`LEN`** = total body length in bytes, **including the `LEN` byte itself**.
  For a parameterless command this is `4`. For a response carrying an
  `ST_R_DATA_GET_F` payload it's `20` (4-byte response header + 12B force
  + 2B temp + 1B status + 1B rsv).
- **Byte stuffing**: every `0x10` in the body is doubled to `0x10 0x10` on
  the wire. The leading `DLE STX`, the trailing `DLE ETX`, and the `BCC`
  byte are NOT subject to stuffing.
- **BCC**: `XOR` of the de-stuffed body bytes (`LEN, TermNo, CMD, DATA…`)
  plus `ETX`. The trailing `DLE` is **not** included.
  (Matches `rs_comm.c::SendData` and `rs_comm.c::Comm_Rcv`.)

### Worked example: `CMD_DATA_START`

```
body (de-stuffed) = 04 FF 32 00
BCC = 04 ^ FF ^ 32 ^ 00 ^ 03 = CA
wire = 10 02 04 FF 32 00 10 03 CA
```

This exact byte sequence is asserted in
[`frame::tests::start_stream_matches_reference_bytes`](../crates/leptrino-protocol/src/frame.rs).

## Command set

From [`pComResInternal.h`](../ref/サンプルプログラム/Linux/pComResInternal.h):

| Code | Name             | Notes                                                       |
| ---- | ---------------- | ----------------------------------------------------------- |
| 0x2A | `CMD_GET_INF`    | Product info (model / serial / firmware / output rate).     |
| 0x2B | `CMD_GET_LIMIT`  | Rated capacity per axis as 6× `f32` (little-endian).        |
| 0x32 | `CMD_DATA_START` | Begin continuous streaming. Each streamed frame echoes 0x32. |
| 0x33 | `CMD_DATA_STOP`  | Stop continuous streaming.                                  |

There is **no documented single-shot data command** and **no hardware zero/tare
command**. Both are emulated in the driver:

- "Single sample" = `start_stream` → `read_sample` → `stop_stream`
  (see `examples/single.rs`).
- "Zero / tare" = capture the current sample as an offset and have the
  driver subtract it from subsequent reads (`Leptrino::tare()` /
  `Leptrino::clear_tare()`).

## Response headers and payloads

### Response header (`ST_RES_HEAD`, 4 bytes)

| Offset | Field      | Type | Notes                                             |
| ------ | ---------- | ---- | ------------------------------------------------- |
| 0      | `ucLen`    | u8   | Body length including this byte.                  |
| 1      | `ucTermNo` | u8   | Echoed terminal number (0xFF).                    |
| 2      | `ucCmd`    | u8   | Echoed command code.                              |
| 3      | `ucResult` | u8   | 0=OK, 1=length err, 2=undef cmd, 3=val err, 4=status err |

In this crate, `Frame::data` is the body **after** `LEN`+`TermNo`+`CMD`, so
**`Frame::data[0] = ucResult`** for any response.

### `ST_R_DATA_GET_F` (response to `CMD_DATA_START` and per-cycle stream frames)

After `ucResult`, the remaining 16 bytes carry:

| Offset (in `Frame::data`) | Width | Field            |
| ------------------------- | ----- | ---------------- |
| 1                         | 2     | `Fx` (i16 LE)    |
| 3                         | 2     | `Fy` (i16 LE)    |
| 5                         | 2     | `Fz` (i16 LE)    |
| 7                         | 2     | `Mx` (i16 LE)    |
| 9                         | 2     | `My` (i16 LE)    |
| 11                        | 2     | `Mz` (i16 LE)    |
| 13                        | 2     | `Temp` (i16 LE)  |
| 15                        | 1     | `ucStatus`       |
| 16                        | 1     | `ucRsv`          |

Each axis is normalized: `value = (raw / 10_000.0) * rated_capacity_for_axis`.

### `ST_R_GET_INF` (response to `CMD_GET_INF`)

| Offset (in `Frame::data`) | Width | Field        | Constant from `pCommon.h` |
| ------------------------- | ----- | ------------ | ------------------------- |
| 1                         | 16    | Model name   | `P_NAME_SIZE`             |
| 17                        | 8     | Serial No.   | `SERIAL_SIZE`             |
| 25                        | 4     | Firmware ver | `F_VER_SIZE`              |
| 29                        | 6     | Output rate  | `FREQ_SIZE`               |

Strings are ASCII, often space-padded. The driver trims on the way out.

### `ST_R_LEP_GET_LIMIT` (response to `CMD_GET_LIMIT`)

After `ucResult`: 6× `f32` little-endian = `[Fx, Fy, Fz, Mx, My, Mz]` rated
capacity (units: N or N·m). The driver exposes this via
`Leptrino::read_rated_limits()` returning `[f32; 6]`.

## Short responses

The sensor uses two-byte short responses for framing-level acknowledgement
(not wrapped in `DLE STX`/`DLE ETX`):

| Bytes      | Meaning                                                              |
| ---------- | -------------------------------------------------------------------- |
| `10 06`    | `DLE ACK` — frame received with correct BCC and length.              |
| `10 15`    | `DLE NAK` — frame rejected (typically BCC or length error).          |

The diagnostic [`examples/dump.rs`](../crates/leptrino/examples/dump.rs)
recognises and labels these explicitly so they don't show as `BadHeader`.

## Known caveats

- Default baud rate is **460 800 bps** (per the Leptrino sample). Other
  rates are technically supported but require firmware-side configuration.
- The protocol has no concept of "single-shot data" — every data read is
  one frame from an active stream.
- Likewise, no hardware zero. The driver's `tare()` does software
  subtraction; if you need a different reference you can `clear_tare()`
  and recapture.
