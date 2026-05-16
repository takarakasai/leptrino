//! Protocol layer for Leptrino 6-axis force/torque sensors (CFS series, RS-422).
//!
//! This crate is `no_std` and performs no I/O. It encodes outgoing command
//! frames into a caller-supplied byte buffer and decodes incoming response
//! frames from a borrowed slice. Wire I/O is the responsibility of the
//! consumer (see the `leptrino` crate for a `serialport`-backed driver).
//!
//! See [`doc/communication_spec.md`](../../doc/communication_spec.md) for
//! the full wire-format reference and known caveats.
//!
//! # Wire format
//!
//! Every frame — request or response — is bracketed by `DLE STX` and
//! `DLE ETX`, ends with a single XOR check byte (BCC), and uses DLE
//! byte-stuffing inside the payload so any literal `0x10` in the data
//! cannot be mistaken for a marker:
//!
//! ```text
//! [DLE=0x10][STX=0x02][ LEN ][ ADDR=0xFF ][ CMD ][ DATA... ][DLE=0x10][ETX=0x03][ BCC ]
//!                       \--------- byte-stuffed body ---------/
//! ```
//!
//! - `LEN`  = byte count from `LEN` through `BCC` inclusive, **before**
//!           byte-stuffing (i.e. the length the host should compute when
//!           parsing the de-stuffed frame).
//! - Body bytes between `STX` and `ETX` are byte-stuffed: each `0x10`
//!   becomes `0x10 0x10` on the wire.
//! - `BCC` = XOR of `LEN, ADDR, CMD, DATA…, DLE, ETX` (i.e. every byte
//!           between the leading `DLE STX` and the trailing `BCC`,
//!           taken from the de-stuffed view).
//!
//! The framing layer in [`frame`] handles stuffing/unstuffing and the BCC.
//! Command-specific payloads live in [`command`] and [`response`].

#![no_std]

#[cfg(feature = "alloc")]
extern crate alloc;

pub mod command;
pub mod frame;
pub mod response;

pub use command::{
    Command, encode_get_limit, encode_info, encode_start_stream, encode_stop_stream,
};
pub use frame::{
    BROADCAST_ADDR, DLE, DecodeError, ETX, EncodeError, Frame, MAX_FRAME_LEN, MAX_PAYLOAD_LEN,
    STX, decode_into, encode_frame, try_decode,
};
pub use response::{
    ForceTorqueRaw, ParseError, ProductInfo, RES_OK, RatedLimits, parse_force_torque,
    parse_product_info, parse_rated_limits,
};
