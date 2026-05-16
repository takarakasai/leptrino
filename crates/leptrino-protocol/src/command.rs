//! Leptrino RS-422 command codes and request encoders.
//!
//! Values match the Leptrino CFS sensor communication-protocol manual rev 1.31
//! (see `ref/leptrino_cfs_ftsensor_communication_protocol_spec_1_31.pdf` and
//! `ref/サンプルプログラム/Linux/pComResInternal.h`).
//!
//! The command body is always at least 4 bytes:
//! `[ LEN ][ TermNo=0xFF ][ CMD ][ Rsv=0x00 ]`. `LEN` is filled in by the
//! framing layer; the `Rsv` byte is appended automatically by the helpers
//! below.

use crate::frame::{EncodeError, encode_frame};

/// Reserved byte appended after CMD in every parameterless command.
const RSV: u8 = 0x00;

/// Documented Leptrino CFS RS-422 command codes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Command {
    /// `CMD_GET_INF` — product information (model name / serial / firmware /
    /// output rate). Response payload follows `ST_R_GET_INF`.
    Information = 0x2A,
    /// `CMD_GET_LIMIT` — rated capacity for each of the 6 axes, as little-
    /// endian f32 values. Response payload follows `ST_R_LEP_GET_LIMIT`.
    GetLimit = 0x2B,
    /// `CMD_DATA_START` — begin continuous data streaming. Each streamed frame
    /// echoes CMD = 0x32 and carries `ST_R_DATA_GET_F`.
    StartStream = 0x32,
    /// `CMD_DATA_STOP` — stop continuous streaming. The sensor replies with a
    /// single frame (CMD = 0x33) acknowledging the stop.
    StopStream = 0x33,
}

impl From<Command> for u8 {
    fn from(c: Command) -> Self {
        c as u8
    }
}

/// Encode `CMD_GET_INF` into `out`. Returns bytes written.
pub fn encode_info(out: &mut [u8]) -> Result<usize, EncodeError> {
    encode_frame(Command::Information.into(), &[RSV], out)
}

/// Encode `CMD_GET_LIMIT` into `out`. Returns bytes written.
pub fn encode_get_limit(out: &mut [u8]) -> Result<usize, EncodeError> {
    encode_frame(Command::GetLimit.into(), &[RSV], out)
}

/// Encode `CMD_DATA_START` into `out`. Returns bytes written.
pub fn encode_start_stream(out: &mut [u8]) -> Result<usize, EncodeError> {
    encode_frame(Command::StartStream.into(), &[RSV], out)
}

/// Encode `CMD_DATA_STOP` into `out`. Returns bytes written.
pub fn encode_stop_stream(out: &mut [u8]) -> Result<usize, EncodeError> {
    encode_frame(Command::StopStream.into(), &[RSV], out)
}
