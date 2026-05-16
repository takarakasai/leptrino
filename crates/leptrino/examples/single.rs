//! One-shot sample example. The Leptrino protocol has no single-shot
//! command, so this just runs `start_stream → read_sample → stop_stream`.
//!
//! ```text
//! cargo run --example single -- --device /dev/ttyUSB0
//! ```

use std::time::Duration;

use clap::Parser;
use leptrino::{DEFAULT_BAUD, Leptrino};

#[derive(Parser)]
struct Args {
    #[arg(long, default_value = "/dev/ttyUSB0")]
    device: String,
    #[arg(long, default_value_t = DEFAULT_BAUD)]
    baud: u32,
    /// Repeat N times (default 1)
    #[arg(long, default_value_t = 1)]
    repeat: usize,
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    env_logger::init();
    let args = Args::parse();
    let mut sensor = Leptrino::open(&args.device, args.baud, Duration::from_millis(500))?;

    sensor.start_stream()?;
    for i in 0..args.repeat {
        let raw = sensor.read_sample()?;
        println!(
            "{:>4}  F={:?}  M={:?}  T={}  status=0x{:02X}",
            i, raw.force, raw.moment, raw.temperature, raw.status
        );
    }
    sensor.stop_stream()?;
    Ok(())
}
