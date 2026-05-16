//! Software-tare example. The Leptrino protocol has no hardware zero
//! command, so this captures the current reading as an offset and the
//! driver subtracts it from subsequent samples.
//!
//! ```text
//! cargo run --example zero -- --device /dev/ttyUSB0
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
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    env_logger::init();
    let args = Args::parse();
    let mut sensor = Leptrino::open(&args.device, args.baud, Duration::from_millis(500))?;

    sensor.start_stream()?;

    println!("before tare:");
    for i in 0..3 {
        let r = sensor.read_sample()?;
        println!("  {}  F={:?}  M={:?}", i, r.force, r.moment);
    }

    sensor.tare()?;
    println!("tare applied, offset = {:?}", sensor.tare_offset());

    println!("after tare:");
    for i in 0..3 {
        let r = sensor.read_sample()?;
        println!("  {}  F={:?}  M={:?}", i, r.force, r.moment);
    }

    sensor.stop_stream()?;
    Ok(())
}
