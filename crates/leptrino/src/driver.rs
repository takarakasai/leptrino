//! Synchronous serial driver for Leptrino CFS force/torque sensors.
//!
//! Wire format and command set follow the Leptrino CFS communication-protocol
//! manual rev 1.31 (see `ref/サンプルプログラム/Linux/`). The sensor is purely
//! stream-oriented — there is no single-shot data command in the documented
//! protocol. To take one sample, `start_stream()` → `read_sample()` →
//! `stop_stream()`.

use std::io::{Read, Write};
use std::time::{Duration, Instant};

use leptrino_protocol::command::{
    Command, encode_get_limit, encode_info, encode_start_stream, encode_stop_stream,
};
use leptrino_protocol::frame::{DecodeError, MAX_FRAME_LEN, decode_into};
use leptrino_protocol::response::{
    ForceTorqueRaw, RES_OK, parse_force_torque, parse_product_info, parse_rated_limits,
};

use crate::error::{Error, Result};

/// Default baud rate for Leptrino CFS-series sensors (per the sample's
/// `App_Init` in `ref/サンプルプログラム/Linux/main.c`).
pub const DEFAULT_BAUD: u32 = 460_800;

/// Per-`read()` poll timeout. Short so the recv loop re-checks its deadline.
const READ_POLL_TIMEOUT: Duration = Duration::from_millis(20);

/// Decoded product information (owned-string equivalent of the protocol-crate
/// `ProductInfo`, which is `no_std` and borrows).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ProductInfo {
    pub model: String,
    pub serial: String,
    pub version: String,
    pub output_rate: String,
}

/// Synchronous Leptrino force/torque sensor driver.
pub struct Leptrino {
    port: Box<dyn serialport::SerialPort>,
    rx_buf: Vec<u8>,
    response_timeout: Duration,
    /// Software-tare offset applied to subsequent samples. Set via [`Self::tare`].
    zero_offset: Option<[i16; 6]>,
}

impl Leptrino {
    /// Open `device` at `baud` (8N1, no flow control).
    pub fn open(device: &str, baud: u32, response_timeout: Duration) -> Result<Self> {
        let port = serialport::new(device, baud)
            .timeout(READ_POLL_TIMEOUT)
            .data_bits(serialport::DataBits::Eight)
            .parity(serialport::Parity::None)
            .stop_bits(serialport::StopBits::One)
            .flow_control(serialport::FlowControl::None)
            .open()?;
        log::info!("leptrino: opened {} @ {} baud", device, baud);
        Ok(Self {
            port,
            rx_buf: Vec::with_capacity(MAX_FRAME_LEN * 4),
            response_timeout,
            zero_offset: None,
        })
    }

    /// Wrap an already-open port (useful for tests / custom setups).
    pub fn from_port(port: Box<dyn serialport::SerialPort>, response_timeout: Duration) -> Self {
        Self {
            port,
            rx_buf: Vec::with_capacity(MAX_FRAME_LEN * 4),
            response_timeout,
            zero_offset: None,
        }
    }

    /// Update the per-call response deadline.
    pub fn set_response_timeout(&mut self, timeout: Duration) {
        self.response_timeout = timeout;
    }

    /// Discard any buffered bytes (this driver's queue + bytes on the wire).
    pub fn flush_rx(&mut self) -> Result<()> {
        self.rx_buf.clear();
        let mut scratch = [0u8; 256];
        loop {
            match self.port.read(&mut scratch) {
                Ok(0) => break,
                Ok(_) => continue,
                Err(ref e)
                    if e.kind() == std::io::ErrorKind::TimedOut
                        || e.kind() == std::io::ErrorKind::WouldBlock =>
                {
                    break;
                }
                Err(e) => return Err(e.into()),
            }
        }
        Ok(())
    }

    // -------- command helpers --------

    /// Send `CMD_DATA_START`. Sensor begins continuous output.
    pub fn start_stream(&mut self) -> Result<()> {
        let mut buf = [0u8; MAX_FRAME_LEN];
        let n = encode_start_stream(&mut buf)?;
        self.tx(&buf[..n], "start_stream")
    }

    /// Send `CMD_DATA_STOP`. Continuous output ends. Drops any buffered bytes.
    pub fn stop_stream(&mut self) -> Result<()> {
        let mut buf = [0u8; MAX_FRAME_LEN];
        let n = encode_stop_stream(&mut buf)?;
        self.tx(&buf[..n], "stop_stream")?;
        self.flush_rx()
    }

    fn tx(&mut self, frame: &[u8], label: &str) -> Result<()> {
        self.port.write_all(frame)?;
        self.port.flush()?;
        log::debug!("leptrino TX: {} ({} bytes)", label, frame.len());
        Ok(())
    }

    // -------- reads --------

    /// Block until the next streaming frame arrives. Applies the software
    /// tare offset, if any. Use after [`Self::start_stream`].
    pub fn read_sample(&mut self) -> Result<ForceTorqueRaw> {
        let frame = self.recv_frame_with(|cmd| cmd == Command::StartStream.into())?;
        let mut sample = parse_force_torque(&frame.data)?;
        if sample.result != RES_OK {
            return Err(Error::SensorResult { result: sample.result });
        }
        if let Some(offset) = self.zero_offset {
            for i in 0..3 {
                sample.force[i] = sample.force[i].saturating_sub(offset[i]);
                sample.moment[i] = sample.moment[i].saturating_sub(offset[3 + i]);
            }
        }
        Ok(sample)
    }

    /// Capture the next streaming sample and store it as the software-tare
    /// offset, so subsequent [`Self::read_sample`] calls return values
    /// relative to that point. Requires that streaming is active.
    pub fn tare(&mut self) -> Result<()> {
        // Temporarily disable the existing offset so the captured baseline is
        // absolute, not double-subtracted.
        let prev = self.zero_offset.take();
        let sample = match self.read_sample() {
            Ok(s) => s,
            Err(e) => {
                self.zero_offset = prev;
                return Err(e);
            }
        };
        self.zero_offset = Some([
            sample.force[0],
            sample.force[1],
            sample.force[2],
            sample.moment[0],
            sample.moment[1],
            sample.moment[2],
        ]);
        log::info!("leptrino: tare offset captured: {:?}", self.zero_offset);
        Ok(())
    }

    /// Clear any previously-captured tare offset.
    pub fn clear_tare(&mut self) {
        self.zero_offset = None;
    }

    /// Return the current tare offset (if set), in raw counts.
    pub fn tare_offset(&self) -> Option<[i16; 6]> {
        self.zero_offset
    }

    /// Query product information (model name / serial / firmware / output
    /// rate). The sensor must NOT be streaming when this is called — issue
    /// `stop_stream()` first if you previously started one.
    pub fn read_product_info(&mut self) -> Result<ProductInfo> {
        self.rx_buf.clear();
        let mut buf = [0u8; MAX_FRAME_LEN];
        let n = encode_info(&mut buf)?;
        self.tx(&buf[..n], "info")?;

        let frame = self.recv_frame_with(|cmd| cmd == Command::Information.into())?;
        let parsed = parse_product_info(&frame.data);
        if parsed.result != RES_OK {
            return Err(Error::SensorResult { result: parsed.result });
        }
        Ok(ProductInfo {
            model: bytes_to_trimmed_string(parsed.model),
            serial: bytes_to_trimmed_string(parsed.serial),
            version: bytes_to_trimmed_string(parsed.version),
            output_rate: bytes_to_trimmed_string(parsed.output_rate),
        })
    }

    /// Query the per-axis rated capacity (`CMD_GET_LIMIT`). Sensor must not
    /// be streaming when called.
    pub fn read_rated_limits(&mut self) -> Result<[f32; 6]> {
        self.rx_buf.clear();
        let mut buf = [0u8; MAX_FRAME_LEN];
        let n = encode_get_limit(&mut buf)?;
        self.tx(&buf[..n], "get_limit")?;

        let frame = self.recv_frame_with(|cmd| cmd == Command::GetLimit.into())?;
        let parsed = parse_rated_limits(&frame.data)?;
        if parsed.result != RES_OK {
            return Err(Error::SensorResult { result: parsed.result });
        }
        Ok(parsed.limits)
    }

    /// Wait for the next frame regardless of its `command` byte. Useful for
    /// diagnostics when you don't yet know what the sensor will echo back.
    pub fn read_any_frame(&mut self) -> Result<(u8, u8, Vec<u8>)> {
        let frame = self.recv_frame_with(|_| true)?;
        Ok((frame.addr, frame.command, frame.data))
    }

    // -------- internals --------

    /// Wait for the next frame whose `command` byte satisfies `accept`,
    /// discarding anything else. Resync byte-by-byte on garbage.
    fn recv_frame_with<F: FnMut(u8) -> bool>(&mut self, mut accept: F) -> Result<OwnedFrame> {
        let deadline = Instant::now() + self.response_timeout;
        let mut scratch = [0u8; 256];

        loop {
            loop {
                let mut data = [0u8; MAX_FRAME_LEN];
                let parsed: ParsedFrame = match decode_into(&self.rx_buf, &mut data) {
                    Ok((f, used)) => {
                        let owned = OwnedFrame {
                            addr: f.addr,
                            command: f.command,
                            data: f.data.to_vec(),
                        };
                        self.rx_buf.drain(..used);
                        ParsedFrame::Ok(owned)
                    }
                    Err(DecodeError::NeedMore { .. }) => ParsedFrame::NeedMore,
                    Err(DecodeError::BadHeader { .. })
                    | Err(DecodeError::BadStuffing { .. })
                    | Err(DecodeError::BadLength { .. })
                    | Err(DecodeError::Checksum { .. })
                    | Err(DecodeError::PayloadTooLarge { .. }) => {
                        if !self.rx_buf.is_empty() {
                            self.rx_buf.remove(0);
                        }
                        ParsedFrame::Resync
                    }
                };

                match parsed {
                    ParsedFrame::Ok(frame) => {
                        if accept(frame.command) {
                            log::trace!(
                                "leptrino RX: cmd=0x{:02X} matched, {} data bytes",
                                frame.command,
                                frame.data.len()
                            );
                            return Ok(frame);
                        } else {
                            log::trace!(
                                "leptrino RX: cmd=0x{:02X} discarded (predicate)",
                                frame.command
                            );
                            continue;
                        }
                    }
                    ParsedFrame::Resync => continue,
                    ParsedFrame::NeedMore => break,
                }
            }

            if Instant::now() >= deadline {
                return Err(Error::Timeout(self.response_timeout));
            }

            match self.port.read(&mut scratch) {
                Ok(0) => {}
                Ok(n) => self.rx_buf.extend_from_slice(&scratch[..n]),
                Err(ref e)
                    if e.kind() == std::io::ErrorKind::TimedOut
                        || e.kind() == std::io::ErrorKind::WouldBlock => {}
                Err(e) => return Err(e.into()),
            }
        }
    }
}

#[derive(Debug, Clone)]
struct OwnedFrame {
    #[allow(dead_code)]
    addr: u8,
    command: u8,
    data: Vec<u8>,
}

enum ParsedFrame {
    Ok(OwnedFrame),
    NeedMore,
    Resync,
}

fn bytes_to_trimmed_string(bytes: &[u8]) -> String {
    String::from_utf8_lossy(bytes).trim().to_string()
}
