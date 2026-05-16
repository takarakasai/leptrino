//! Diagnostic: dump raw bytes from the sensor, optionally after sending one
//! command. Decodes frames it sees and prints `cmd / addr / data` for each.
//!
//! Use this when the higher-level `stream` / `single` examples don't return
//! data — it tells you whether the sensor is responding at all and, if so,
//! what `CMD` byte its responses carry.
//!
//! ```text
//! # default: send StartStream, capture 2 s
//! cargo run --example dump -- --device /dev/ttyUSB0
//!
//! # just listen, don't send anything
//! cargo run --example dump -- --device /dev/ttyUSB0 --send none --duration 5
//!
//! # try every command at this baud
//! for c in single start info zero; do
//!   cargo run --example dump -- --device /dev/ttyUSB0 --send $c
//! done
//! ```

use std::io::{Read, Write};
use std::time::{Duration, Instant};

use anyhow::{Result, anyhow};
use clap::Parser;
use leptrino::DEFAULT_BAUD;
use leptrino::protocol::command::{
    encode_get_limit, encode_info, encode_start_stream, encode_stop_stream,
};
use leptrino::protocol::frame::{DecodeError, MAX_FRAME_LEN, decode_into, encode_frame};

#[derive(Parser)]
struct Args {
    #[arg(long, default_value = "/dev/ttyUSB0")]
    device: String,
    #[arg(long, default_value_t = DEFAULT_BAUD)]
    baud: u32,
    /// One of: none | start | stop | info | limit
    #[arg(long, default_value = "start")]
    send: String,
    /// Override --send: wrap the given CMD byte in a Leptrino frame and send.
    /// Accepts decimal (82), hex (0x52), or single-quoted ASCII ('R').
    #[arg(long)]
    raw_cmd: Option<String>,
    /// Capture duration in seconds.
    #[arg(long, default_value_t = 2.0)]
    duration: f64,
}

fn parse_cmd_byte(s: &str) -> Result<u8> {
    let t = s.trim();
    // Allow ASCII as 'X'
    if t.len() == 3 && t.starts_with('\'') && t.ends_with('\'') {
        return Ok(t.as_bytes()[1]);
    }
    if let Some(hex) = t.strip_prefix("0x").or_else(|| t.strip_prefix("0X")) {
        return u8::from_str_radix(hex, 16).map_err(|e| anyhow!("hex parse: {}", e));
    }
    t.parse::<u8>().map_err(|e| anyhow!("dec parse: {}", e))
}

fn main() -> Result<()> {
    let args = Args::parse();

    let mut port = serialport::new(&args.device, args.baud)
        .timeout(Duration::from_millis(50))
        .data_bits(serialport::DataBits::Eight)
        .parity(serialport::Parity::None)
        .stop_bits(serialport::StopBits::One)
        .flow_control(serialport::FlowControl::None)
        .open()?;
    eprintln!("opened {} @ {} baud", args.device, args.baud);

    let mut tx_buf = [0u8; MAX_FRAME_LEN];
    let enc = |r: core::result::Result<usize, leptrino::protocol::EncodeError>| {
        r.map_err(|e| anyhow!("encode: {:?}", e))
    };
    let tx_n = if let Some(raw) = &args.raw_cmd {
        let cmd = parse_cmd_byte(raw)?;
        eprintln!("raw CMD byte: 0x{:02X}", cmd);
        enc(encode_frame(cmd, &[], &mut tx_buf))?
    } else {
        match args.send.as_str() {
            "none" => 0,
            "start" => enc(encode_start_stream(&mut tx_buf))?,
            "stop" => enc(encode_stop_stream(&mut tx_buf))?,
            "info" => enc(encode_info(&mut tx_buf))?,
            "limit" => enc(encode_get_limit(&mut tx_buf))?,
            other => return Err(anyhow!("unknown --send value: {}", other)),
        }
    };
    if tx_n > 0 {
        eprint!("TX ({} B): ", tx_n);
        for b in &tx_buf[..tx_n] {
            eprint!("{:02X} ", b);
        }
        eprintln!();
        port.write_all(&tx_buf[..tx_n])?;
        port.flush()?;
    } else {
        eprintln!("TX: (none)");
    }

    let deadline = Instant::now() + Duration::from_secs_f64(args.duration);
    let mut rx: Vec<u8> = Vec::with_capacity(4096);
    let mut scratch = [0u8; 256];
    let mut frame_count = 0usize;
    let mut total_bytes = 0usize;

    while Instant::now() < deadline {
        match port.read(&mut scratch) {
            Ok(n) if n > 0 => {
                total_bytes += n;
                eprint!("RX ({} B): ", n);
                for b in &scratch[..n] {
                    eprint!("{:02X} ", b);
                }
                eprintln!();
                rx.extend_from_slice(&scratch[..n]);

                // Peel as many frames as currently fit. Also recognize the
                // Leptrino short responses DLE ACK (0x10 0x06) and DLE NAK
                // (0x10 0x15), which are NOT framed by STX/ETX.
                loop {
                    if rx.len() >= 2 && rx[0] == 0x10 {
                        match rx[1] {
                            0x06 => {
                                eprintln!("  short response: DLE ACK (10 06) — command accepted");
                                rx.drain(..2);
                                continue;
                            }
                            0x15 => {
                                eprintln!(
                                    "  short response: DLE NAK (10 15) — command rejected by sensor"
                                );
                                rx.drain(..2);
                                continue;
                            }
                            _ => {}
                        }
                    }

                    let mut data = [0u8; MAX_FRAME_LEN];
                    match decode_into(&rx, &mut data) {
                        Ok((frame, used)) => {
                            frame_count += 1;
                            eprint!(
                                "  frame #{}: cmd=0x{:02X} addr=0x{:02X} data ({} B): ",
                                frame_count,
                                frame.command,
                                frame.addr,
                                frame.data.len()
                            );
                            for b in frame.data {
                                eprint!("{:02X} ", b);
                            }
                            eprintln!();
                            rx.drain(..used);
                        }
                        Err(DecodeError::NeedMore { .. }) => break,
                        Err(e) => {
                            eprintln!("  decode error: {:?} — dropping 1 byte and retrying", e);
                            if !rx.is_empty() {
                                rx.remove(0);
                            }
                        }
                    }
                }
            }
            Ok(_) => {}
            Err(ref e) if e.kind() == std::io::ErrorKind::TimedOut => {}
            Err(e) => return Err(e.into()),
        }
    }

    eprintln!(
        "summary: {} bytes received, {} frames decoded, {} bytes still in buffer",
        total_bytes,
        frame_count,
        rx.len()
    );
    Ok(())
}
