//! Typed parsers for Leptrino response payloads.
//!
//! Inputs to these parsers are the de-stuffed `DATA` portion of a frame
//! (i.e. `Frame::data` after [`crate::frame::try_decode`] /
//! [`crate::frame::decode_into`]). The leading `LEN`, `TermNo`, and `CMD`
//! bytes are *not* part of `DATA`; the **first byte of `DATA` is the
//! response-result code** (`ucResult` in `ST_RES_HEAD`).

/// Sizes from `ref/サンプルプログラム/Linux/pCommon.h`.
const P_NAME_SIZE: usize = 16;
const SERIAL_SIZE: usize = 8;
const F_VER_SIZE: usize = 4;
const FREQ_SIZE: usize = 6;

/// Successful command-result code (`RES_ERR_OK`).
pub const RES_OK: u8 = 0x00;

/// Raw 6-axis force/torque sample matching `ST_R_DATA_GET_F`.
///
/// All counts are little-endian. To convert to engineering units, scale by
/// `(rated_capacity / 10_000.0)` per axis — `±10_000` corresponds to one full
/// rated capacity (rated values come from [`crate::command::Command::GetLimit`]
/// or the sensor sticker).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ForceTorqueRaw {
    /// `ucResult` echoed by the sensor (0 = OK).
    pub result: u8,
    /// `[Fx, Fy, Fz]` raw counts.
    pub force: [i16; 3],
    /// `[Mx, My, Mz]` raw counts.
    pub moment: [i16; 3],
    /// Internal temperature reading (sensor-specific scaling).
    pub temperature: i16,
    /// `ucStatus` — sensor operational status byte.
    pub status: u8,
}

impl ForceTorqueRaw {
    /// Convert to engineering units using per-axis `rated_capacity`
    /// (order: `[Fx, Fy, Fz, Mx, My, Mz]`).
    pub fn to_si(&self, rated: &[f32; 6]) -> [f32; 6] {
        let mut out = [0f32; 6];
        for i in 0..3 {
            out[i] = (self.force[i] as f32) / 10_000.0 * rated[i];
            out[3 + i] = (self.moment[i] as f32) / 10_000.0 * rated[3 + i];
        }
        out
    }
}

/// Decoded `ST_R_GET_INF` (product information).
///
/// Field widths come from `pCommon.h`. The strings on observed firmware are
/// space-padded but not necessarily NUL-terminated, so callers should `trim`
/// before display.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ProductInfo<'a> {
    /// `ucResult` echoed by the sensor (0 = OK).
    pub result: u8,
    /// Full raw payload — convenient for hex-dumps and bespoke parsing.
    pub raw: &'a [u8],
    /// Model name (ASCII, 16 bytes).
    pub model: &'a [u8],
    /// Serial number (ASCII, 8 bytes).
    pub serial: &'a [u8],
    /// Firmware version (ASCII, 4 bytes).
    pub version: &'a [u8],
    /// Output rate string (ASCII, 6 bytes; e.g. "1.2 kHz" — sensor-defined).
    pub output_rate: &'a [u8],
}

/// Decoded `ST_R_LEP_GET_LIMIT` (rated capacity per axis).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct RatedLimits {
    /// `ucResult` echoed by the sensor (0 = OK).
    pub result: u8,
    /// Rated capacity per axis `[Fx, Fy, Fz, Mx, My, Mz]` (units: N or N·m).
    pub limits: [f32; 6],
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParseError {
    /// The payload is shorter than the parser expects for this command.
    TooShort { needed: usize, got: usize },
}

/// Parse a force/torque payload (response to start/streaming or stop).
/// Expected layout (17 bytes):
///
/// ```text
/// [Result u8][Fx i16][Fy i16][Fz i16][Mx i16][My i16][Mz i16][Temp i16][Status u8][Rsv u8]
/// ```
///
/// All multi-byte values are little-endian.
pub fn parse_force_torque(data: &[u8]) -> Result<ForceTorqueRaw, ParseError> {
    const NEED: usize = 1 + 2 * 6 + 2 + 1 + 1;
    if data.len() < NEED {
        return Err(ParseError::TooShort {
            needed: NEED,
            got: data.len(),
        });
    }
    let result = data[0];
    let mut axes = [0i16; 6];
    for i in 0..6 {
        axes[i] = i16::from_le_bytes([data[1 + 2 * i], data[2 + 2 * i]]);
    }
    let temperature = i16::from_le_bytes([data[13], data[14]]);
    let status = data[15];
    Ok(ForceTorqueRaw {
        result,
        force: [axes[0], axes[1], axes[2]],
        moment: [axes[3], axes[4], axes[5]],
        temperature,
        status,
    })
}

/// Parse a product-information payload. Lenient: a short payload still
/// returns sensible slices clipped to what's present (so a failing sensor
/// doesn't crash a diagnostic dump).
pub fn parse_product_info(data: &[u8]) -> ProductInfo<'_> {
    let result = data.first().copied().unwrap_or(0);
    let clip = |start: usize, end: usize| -> &[u8] {
        let s = start.min(data.len());
        let e = end.min(data.len());
        &data[s..e]
    };
    let mut off = 1usize;
    let model = clip(off, off + P_NAME_SIZE);
    off += P_NAME_SIZE;
    let serial = clip(off, off + SERIAL_SIZE);
    off += SERIAL_SIZE;
    let version = clip(off, off + F_VER_SIZE);
    off += F_VER_SIZE;
    let output_rate = clip(off, off + FREQ_SIZE);
    ProductInfo {
        result,
        raw: data,
        model,
        serial,
        version,
        output_rate,
    }
}

/// Parse a rated-limit payload (response to `GetLimit`). Layout:
///
/// ```text
/// [Result u8][limit[0] f32][limit[1] f32]...[limit[5] f32]   (little-endian)
/// ```
pub fn parse_rated_limits(data: &[u8]) -> Result<RatedLimits, ParseError> {
    const NEED: usize = 1 + 4 * 6;
    if data.len() < NEED {
        return Err(ParseError::TooShort {
            needed: NEED,
            got: data.len(),
        });
    }
    let result = data[0];
    let mut limits = [0f32; 6];
    for i in 0..6 {
        let b = [
            data[1 + 4 * i],
            data[2 + 4 * i],
            data[3 + 4 * i],
            data[4 + 4 * i],
        ];
        limits[i] = f32::from_le_bytes(b);
    }
    Ok(RatedLimits { result, limits })
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::vec::Vec;

    use super::*;

    #[test]
    fn parse_ft_basic() {
        // result=0, Fx=1, Fy=-1, Fz=0, Mx=2, My=-2, Mz=3, Temp=250, Status=0x11, Rsv=0
        let bytes = [
            0x00, // result
            0x01, 0x00, // Fx = 1
            0xFF, 0xFF, // Fy = -1
            0x00, 0x00, // Fz = 0
            0x02, 0x00, // Mx = 2
            0xFE, 0xFF, // My = -2
            0x03, 0x00, // Mz = 3
            0xFA, 0x00, // Temp = 250
            0x11, // status
            0x00, // reserved
        ];
        let r = parse_force_torque(&bytes).unwrap();
        assert_eq!(r.result, 0);
        assert_eq!(r.force, [1, -1, 0]);
        assert_eq!(r.moment, [2, -2, 3]);
        assert_eq!(r.temperature, 250);
        assert_eq!(r.status, 0x11);
    }

    #[test]
    fn parse_ft_too_short() {
        let bytes = [0u8; 8];
        assert!(matches!(
            parse_force_torque(&bytes),
            Err(ParseError::TooShort { .. })
        ));
    }

    #[test]
    fn product_info_partial_ok() {
        // [Result][PName(16)][Serial(8)][FVer(4)][Freq(6)]
        let mut payload = Vec::new();
        payload.push(0x00);
        payload.extend_from_slice(b"PFS080YA08RC1   "); // 16
        payload.extend_from_slice(b"12345678"); // 8
        payload.extend_from_slice(b"1.00"); // 4
        payload.extend_from_slice(b"1.2kHz"); // 6
        let info = parse_product_info(&payload);
        assert_eq!(info.result, 0);
        assert_eq!(info.model, b"PFS080YA08RC1   ");
        assert_eq!(info.serial, b"12345678");
        assert_eq!(info.version, b"1.00");
        assert_eq!(info.output_rate, b"1.2kHz");
    }

    #[test]
    fn parse_rated_limits_basic() {
        let mut payload = Vec::new();
        payload.push(0x00);
        for v in [200.0f32, 200.0, 400.0, 8.0, 8.0, 8.0] {
            payload.extend_from_slice(&v.to_le_bytes());
        }
        let r = parse_rated_limits(&payload).unwrap();
        assert_eq!(r.result, 0);
        assert_eq!(r.limits, [200.0, 200.0, 400.0, 8.0, 8.0, 8.0]);
    }
}
