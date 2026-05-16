//! Error types for the Leptrino driver.

use leptrino_protocol::frame::{DecodeError, EncodeError};
use leptrino_protocol::response::ParseError;
use thiserror::Error;

#[derive(Debug, Error)]
pub enum Error {
    #[error("serial port: {0}")]
    SerialPort(#[from] serialport::Error),

    #[error("io: {0}")]
    Io(#[from] std::io::Error),

    #[error("encode: {0:?}")]
    Encode(EncodeError),

    #[error("decode: {0:?}")]
    Decode(DecodeError),

    #[error("parse: {0:?}")]
    Parse(ParseError),

    #[error("timed out after {0:?} waiting for a response frame")]
    Timeout(std::time::Duration),

    #[error("unexpected response: command=0x{command:02X} (expected 0x{expected:02X})")]
    UnexpectedCommand { command: u8, expected: u8 },

    /// Sensor returned a non-zero `ucResult` in the response header
    /// (RES_ERR_LEN=1, RES_ERR_UNDEF=2, RES_ERR_VAL=3, RES_ERR_STATUS=4).
    #[error("sensor reported result=0x{result:02X}")]
    SensorResult { result: u8 },
}

impl From<EncodeError> for Error {
    fn from(e: EncodeError) -> Self {
        Error::Encode(e)
    }
}

impl From<DecodeError> for Error {
    fn from(e: DecodeError) -> Self {
        Error::Decode(e)
    }
}

impl From<ParseError> for Error {
    fn from(e: ParseError) -> Self {
        Error::Parse(e)
    }
}

pub type Result<T> = std::result::Result<T, Error>;
