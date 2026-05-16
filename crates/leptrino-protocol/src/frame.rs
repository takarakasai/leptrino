//! DLE/STX/ETX framing with byte-stuffing and XOR check (BCC).
//!
//! All routines here are `no_std` and operate on caller-supplied buffers —
//! no heap allocation, no I/O.
//!
//! See the crate-level docs for the wire-format diagram.

/// Data-link escape byte. Marks frame boundaries and is the escape character
/// for byte-stuffing inside the payload.
pub const DLE: u8 = 0x10;
/// Start-of-text. Always follows a `DLE` to open a frame.
pub const STX: u8 = 0x02;
/// End-of-text. Always follows a `DLE` to close a frame, immediately before
/// the `BCC` byte.
pub const ETX: u8 = 0x03;

/// Address field used by host→sensor commands and echoed in responses.
/// Leptrino RS-422 sensors are typically addressed as a broadcast target.
pub const BROADCAST_ADDR: u8 = 0xFF;

/// Maximum size of the de-stuffed payload (`ADDR CMD DATA…`) that this
/// implementation will accept. Plenty for the documented commands; raises
/// the bar on accidental runaway parses.
pub const MAX_PAYLOAD_LEN: usize = 64;

/// Maximum size of an on-the-wire (byte-stuffed) frame this crate will
/// emit or accept. `2 (DLE STX) + 1 (LEN) + 2*MAX_PAYLOAD_LEN + 2 (DLE ETX) + 1 (BCC)`.
pub const MAX_FRAME_LEN: usize = 2 + 1 + 2 * MAX_PAYLOAD_LEN + 2 + 1;

/// A decoded frame view borrowed from the caller's receive buffer.
///
/// `payload` is the de-stuffed `[ADDR, CMD, DATA…]` block (i.e. it includes
/// the address and command bytes, so the data is `&payload[2..]`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Frame<'a> {
    pub addr: u8,
    pub command: u8,
    pub data: &'a [u8],
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EncodeError {
    /// Payload (`ADDR CMD DATA…`) exceeds [`MAX_PAYLOAD_LEN`].
    PayloadTooLarge { len: usize, max: usize },
    /// Output buffer is too small to hold the byte-stuffed frame.
    BufferTooSmall { needed_at_least: usize, have: usize },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DecodeError {
    /// Buffer does not yet contain a complete frame; keep reading.
    NeedMore { have: usize },
    /// Frame did not start with `DLE STX`.
    BadHeader { byte0: u8, byte1: Option<u8> },
    /// Length byte disagrees with the payload that followed.
    BadLength { declared: u8, decoded: usize },
    /// Reached a `DLE` not followed by another `DLE`, `ETX`, or `STX`.
    BadStuffing { at: usize, follower: u8 },
    /// BCC mismatch.
    Checksum { expected: u8, found: u8 },
    /// De-stuffed payload exceeds [`MAX_PAYLOAD_LEN`].
    PayloadTooLarge { len: usize },
}

/// Encode a host→sensor (or sensor→host) frame with the given `command`,
/// optional `data`, and broadcast address.
///
/// Returns the number of bytes written into `out` on success.
///
/// On the wire the produced frame is:
/// `DLE STX LEN ADDR CMD <stuffed DATA…> DLE ETX BCC`, where:
///
/// - `LEN` is the de-stuffed body length in bytes, **including the `LEN`
///   field itself** (i.e. `1 + 1 + 1 + DATA.len() = 3 + DATA.len()`).
/// - `BCC` is `XOR` of the de-stuffed body bytes (`LEN, ADDR, CMD, DATA…`)
///   plus the `ETX` byte. The trailing `DLE` of `DLE ETX` is **not**
///   included in the BCC, matching the Leptrino reference implementation
///   (`rs_comm.c::SendData` / `rs_comm.c::Comm_Rcv`).
pub fn encode_frame(command: u8, data: &[u8], out: &mut [u8]) -> Result<usize, EncodeError> {
    // Payload = ADDR + CMD + DATA…
    let payload_len = 2 + data.len();
    if payload_len > MAX_PAYLOAD_LEN {
        return Err(EncodeError::PayloadTooLarge {
            len: payload_len,
            max: MAX_PAYLOAD_LEN,
        });
    }

    // Body length (incl. LEN itself) = LEN(1) + ADDR(1) + CMD(1) + DATA(N) = payload_len + 1
    let len_field: u8 = (payload_len + 1) as u8;

    // Worst-case on-wire size: every body byte (LEN + payload) may stuff to
    // two, plus DLE STX / DLE ETX / BCC.
    let worst = 2 + 2 * (payload_len + 1) + 2 + 1;
    if out.len() < worst {
        return Err(EncodeError::BufferTooSmall {
            needed_at_least: worst,
            have: out.len(),
        });
    }

    let mut bcc: u8 = 0;
    let mut n = 0usize;

    // Header
    out[n] = DLE;
    n += 1;
    out[n] = STX;
    n += 1;

    // LEN (byte-stuffed)
    bcc ^= len_field;
    n += put_stuffed(len_field, &mut out[n..]);

    // ADDR (byte-stuffed)
    bcc ^= BROADCAST_ADDR;
    n += put_stuffed(BROADCAST_ADDR, &mut out[n..]);

    // CMD (byte-stuffed)
    bcc ^= command;
    n += put_stuffed(command, &mut out[n..]);

    // DATA (byte-stuffed)
    for &b in data {
        bcc ^= b;
        n += put_stuffed(b, &mut out[n..]);
    }

    // Trailer: DLE ETX BCC. Per the Leptrino convention the trailing DLE is
    // NOT folded into BCC; only ETX is.
    bcc ^= ETX;
    out[n] = DLE;
    n += 1;
    out[n] = ETX;
    n += 1;
    // BCC is sent raw (not byte-stuffed).
    out[n] = bcc;
    n += 1;

    Ok(n)
}

/// Try to parse one complete frame out of `buf`. Returns the decoded view
/// and the number of bytes consumed from the head of `buf`.
///
/// Resync on garbage: the caller is expected to drop bytes from the front of
/// the receive buffer and retry on `BadHeader` / `BadStuffing` / `Checksum`.
pub fn try_decode(buf: &[u8]) -> Result<(Frame<'_>, usize), DecodeError> {
    if buf.len() < 2 {
        return Err(DecodeError::NeedMore { have: buf.len() });
    }
    if buf[0] != DLE || buf[1] != STX {
        return Err(DecodeError::BadHeader {
            byte0: buf[0],
            byte1: buf.get(1).copied(),
        });
    }

    // Walk through stuffed body into a fixed scratch space.
    // Body layout (de-stuffed): LEN ADDR CMD DATA…
    // We accumulate until we hit a DLE ETX terminator.
    let mut destuffed = [0u8; MAX_PAYLOAD_LEN + 1]; // +1 for LEN
    let mut destuffed_n = 0usize;

    let mut i = 2usize;
    loop {
        if i >= buf.len() {
            return Err(DecodeError::NeedMore { have: buf.len() });
        }
        let b = buf[i];
        if b == DLE {
            // Need one more byte to disambiguate.
            if i + 1 >= buf.len() {
                return Err(DecodeError::NeedMore { have: buf.len() });
            }
            match buf[i + 1] {
                DLE => {
                    // Stuffed literal 0x10
                    if destuffed_n >= destuffed.len() {
                        return Err(DecodeError::PayloadTooLarge { len: destuffed_n + 1 });
                    }
                    destuffed[destuffed_n] = DLE;
                    destuffed_n += 1;
                    i += 2;
                }
                ETX => {
                    // End of frame body.
                    i += 2;
                    break;
                }
                follower => {
                    return Err(DecodeError::BadStuffing { at: i, follower });
                }
            }
        } else {
            if destuffed_n >= destuffed.len() {
                return Err(DecodeError::PayloadTooLarge { len: destuffed_n + 1 });
            }
            destuffed[destuffed_n] = b;
            destuffed_n += 1;
            i += 1;
        }
    }

    // After DLE ETX we need exactly one BCC byte.
    if i >= buf.len() {
        return Err(DecodeError::NeedMore { have: buf.len() });
    }
    let bcc_recv = buf[i];
    let consumed = i + 1;

    // Body must contain at least LEN + ADDR + CMD.
    if destuffed_n < 3 {
        return Err(DecodeError::BadLength {
            declared: destuffed.get(0).copied().unwrap_or(0),
            decoded: destuffed_n,
        });
    }

    let len_field = destuffed[0];
    // Per Leptrino spec, LEN counts the body bytes including LEN itself.
    if (len_field as usize) != destuffed_n {
        return Err(DecodeError::BadLength {
            declared: len_field,
            decoded: destuffed_n,
        });
    }

    // BCC = XOR of body bytes + ETX. Trailing DLE is NOT included.
    let mut bcc: u8 = 0;
    for k in 0..destuffed_n {
        bcc ^= destuffed[k];
    }
    bcc ^= ETX;
    if bcc != bcc_recv {
        return Err(DecodeError::Checksum {
            expected: bcc,
            found: bcc_recv,
        });
    }

    let addr = destuffed[1];
    let command = destuffed[2];
    // Zero-copy fast path on UNSTUFFED frames: lend the DATA slice from `buf`.
    // `i` points just past `DLE ETX`, so the on-wire body occupied bytes [2, i-2).
    let on_wire_body = i - 4;
    let data = if on_wire_body == destuffed_n {
        // No stuffing was applied → safe to borrow from `buf` starting after
        // `DLE STX LEN ADDR CMD` = offset 2 + 3 = 5.
        &buf[5..(2 + destuffed_n)]
    } else {
        // Stuffing happened — caller must use [`decode_into`] for the data.
        &[][..0]
    };

    Ok((
        Frame {
            addr,
            command,
            data,
        },
        consumed,
    ))
}

/// Decode one frame and copy the de-stuffed `DATA` portion into `data_out`.
/// Returns the parsed `Frame` (whose `data` borrows from `data_out`) and the
/// number of bytes consumed from the head of `buf`.
///
/// Use this when payloads may contain `0x10` bytes (and thus be stuffed on the
/// wire). For unstuffed frames [`try_decode`] is fine and avoids the copy.
pub fn decode_into<'a>(
    buf: &[u8],
    data_out: &'a mut [u8],
) -> Result<(Frame<'a>, usize), DecodeError> {
    // Do a full de-stuffing pass into a local scratch, then copy DATA into
    // the caller buffer.
    if buf.len() < 2 {
        return Err(DecodeError::NeedMore { have: buf.len() });
    }
    if buf[0] != DLE || buf[1] != STX {
        return Err(DecodeError::BadHeader {
            byte0: buf[0],
            byte1: buf.get(1).copied(),
        });
    }

    let mut destuffed = [0u8; MAX_PAYLOAD_LEN + 1];
    let mut destuffed_n = 0usize;

    let mut i = 2usize;
    loop {
        if i >= buf.len() {
            return Err(DecodeError::NeedMore { have: buf.len() });
        }
        let b = buf[i];
        if b == DLE {
            if i + 1 >= buf.len() {
                return Err(DecodeError::NeedMore { have: buf.len() });
            }
            match buf[i + 1] {
                DLE => {
                    if destuffed_n >= destuffed.len() {
                        return Err(DecodeError::PayloadTooLarge { len: destuffed_n + 1 });
                    }
                    destuffed[destuffed_n] = DLE;
                    destuffed_n += 1;
                    i += 2;
                }
                ETX => {
                    i += 2;
                    break;
                }
                follower => return Err(DecodeError::BadStuffing { at: i, follower }),
            }
        } else {
            if destuffed_n >= destuffed.len() {
                return Err(DecodeError::PayloadTooLarge { len: destuffed_n + 1 });
            }
            destuffed[destuffed_n] = b;
            destuffed_n += 1;
            i += 1;
        }
    }

    if i >= buf.len() {
        return Err(DecodeError::NeedMore { have: buf.len() });
    }
    let bcc_recv = buf[i];
    let consumed = i + 1;

    if destuffed_n < 3 {
        return Err(DecodeError::BadLength {
            declared: destuffed.get(0).copied().unwrap_or(0),
            decoded: destuffed_n,
        });
    }

    let len_field = destuffed[0];
    if (len_field as usize) != destuffed_n {
        return Err(DecodeError::BadLength {
            declared: len_field,
            decoded: destuffed_n,
        });
    }

    let mut bcc: u8 = 0;
    for k in 0..destuffed_n {
        bcc ^= destuffed[k];
    }
    bcc ^= ETX;
    if bcc != bcc_recv {
        return Err(DecodeError::Checksum {
            expected: bcc,
            found: bcc_recv,
        });
    }

    let addr = destuffed[1];
    let command = destuffed[2];
    let data_len = destuffed_n.saturating_sub(3);
    if data_out.len() < data_len {
        return Err(DecodeError::PayloadTooLarge { len: data_len });
    }
    data_out[..data_len].copy_from_slice(&destuffed[3..3 + data_len]);

    Ok((
        Frame {
            addr,
            command,
            data: &data_out[..data_len],
        },
        consumed,
    ))
}

/// Append a single payload byte to `out`, stuffing `DLE` if needed.
/// Returns the number of bytes written (1 or 2).
#[inline]
fn put_stuffed(b: u8, out: &mut [u8]) -> usize {
    if b == DLE {
        out[0] = DLE;
        out[1] = DLE;
        2
    } else {
        out[0] = b;
        1
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip_no_stuffing() {
        let mut buf = [0u8; 64];
        // Single-data request: command 'r' (0x72), no data.
        let n = encode_frame(0x72, &[], &mut buf).unwrap();
        let (f, used) = try_decode(&buf[..n]).unwrap();
        assert_eq!(used, n);
        assert_eq!(f.addr, BROADCAST_ADDR);
        assert_eq!(f.command, 0x72);
        assert!(f.data.is_empty());
    }

    #[test]
    fn roundtrip_with_stuffing() {
        let mut buf = [0u8; 128];
        // Force the payload to include a 0x10 so stuffing engages.
        let n = encode_frame(0x52, &[0x00, 0x10, 0x00, 0x10, 0xAB], &mut buf).unwrap();
        let mut scratch = [0u8; 32];
        let (f, used) = decode_into(&buf[..n], &mut scratch).unwrap();
        assert_eq!(used, n);
        assert_eq!(f.addr, BROADCAST_ADDR);
        assert_eq!(f.command, 0x52);
        assert_eq!(f.data, &[0x00, 0x10, 0x00, 0x10, 0xAB]);
    }

    #[test]
    fn bad_header_rejected() {
        let buf = [0xAA, 0xBB, 0xCC];
        assert!(matches!(try_decode(&buf), Err(DecodeError::BadHeader { .. })));
    }

    #[test]
    fn need_more_short() {
        let buf = [DLE];
        assert!(matches!(try_decode(&buf), Err(DecodeError::NeedMore { .. })));
    }

    #[test]
    fn checksum_violation_detected() {
        let mut buf = [0u8; 64];
        let n = encode_frame(0x72, &[0x01, 0x02, 0x03], &mut buf).unwrap();
        // Corrupt the BCC.
        buf[n - 1] ^= 0xFF;
        assert!(matches!(try_decode(&buf[..n]), Err(DecodeError::Checksum { .. })));
    }

    /// Exact wire format for `CMD_DATA_START + reserved=0x00` per the
    /// Leptrino sample (main.c::SerialStart + rs_comm.c::SendData).
    /// Expected bytes: 10 02 04 FF 32 00 10 03 CA
    #[test]
    fn start_stream_matches_reference_bytes() {
        let mut buf = [0u8; 32];
        // CMD = 0x32 (CMD_DATA_START), data = [0x00] (reserved)
        let n = encode_frame(0x32, &[0x00], &mut buf).unwrap();
        assert_eq!(
            &buf[..n],
            &[0x10, 0x02, 0x04, 0xFF, 0x32, 0x00, 0x10, 0x03, 0xCA][..]
        );
    }
}
