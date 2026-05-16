//! Continuous-streaming example.
//!
//! ```text
//! cargo run --example stream -- --device /dev/ttyUSB0
//! ```
//!
//! With `--rated 200,200,400,8,8,8` (per-axis rated capacity in N / N·m)
//! the values are converted to engineering units. Pull these off the sensor
//! sticker, or call `cargo run --example info` first.

use std::time::Duration;

use clap::Parser;
use leptrino::{DEFAULT_BAUD, Leptrino};

#[derive(Parser)]
struct Args {
    #[arg(long, default_value = "/dev/ttyUSB0")]
    device: String,

    #[arg(long, default_value_t = DEFAULT_BAUD)]
    baud: u32,

    /// Comma-separated rated capacities: Fx,Fy,Fz,Mx,My,Mz
    #[arg(long, value_parser = parse_rated)]
    rated: Option<[f32; 6]>,

    /// Auto-query rated limits from the sensor instead of passing --rated
    #[arg(long)]
    auto_rated: bool,

    /// Total samples to print before exiting (0 = forever)
    #[arg(long, default_value_t = 0)]
    count: usize,
}

fn parse_rated(s: &str) -> Result<[f32; 6], String> {
    let parts: Vec<f32> = s
        .split(',')
        .map(|p| p.trim().parse::<f32>().map_err(|e| e.to_string()))
        .collect::<Result<_, _>>()?;
    if parts.len() != 6 {
        return Err(format!("expected 6 values, got {}", parts.len()));
    }
    Ok([parts[0], parts[1], parts[2], parts[3], parts[4], parts[5]])
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    env_logger::init();
    let args = Args::parse();

    let mut sensor = Leptrino::open(&args.device, args.baud, Duration::from_millis(500))?;

    let mut rated = args.rated;
    if rated.is_none() && args.auto_rated {
        let r = sensor.read_rated_limits()?;
        eprintln!("rated capacity from sensor: {:?}", r);
        rated = Some(r);
    }

    sensor.start_stream()?;
    log::info!("streaming started");

    let mut i = 0usize;
    loop {
        let raw = sensor.read_sample()?;
        match rated {
            Some(r) => {
                let si = raw.to_si(&r);
                println!(
                    "{:>6}  F=[{:>8.3} {:>8.3} {:>8.3}] N  M=[{:>8.3} {:>8.3} {:>8.3}] N·m  T={}",
                    i, si[0], si[1], si[2], si[3], si[4], si[5], raw.temperature
                );
            }
            None => {
                println!(
                    "{:>6}  raw F={:?}  M={:?}  T={}  status=0x{:02X}",
                    i, raw.force, raw.moment, raw.temperature, raw.status
                );
            }
        }
        i += 1;
        if args.count > 0 && i >= args.count {
            break;
        }
    }

    sensor.stop_stream()?;
    Ok(())
}
