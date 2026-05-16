//! Product-information + rated-capacity example.
//!
//! ```text
//! cargo run --example info -- --device /dev/ttyUSB0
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

    let info = sensor.read_product_info()?;
    println!("model       : {:?}", info.model);
    println!("serial      : {:?}", info.serial);
    println!("version     : {:?}", info.version);
    println!("output rate : {:?}", info.output_rate);

    match sensor.read_rated_limits() {
        Ok(r) => {
            println!(
                "rated       : Fx={} Fy={} Fz={}  Mx={} My={} Mz={}",
                r[0], r[1], r[2], r[3], r[4], r[5]
            );
        }
        Err(e) => eprintln!("rated query failed: {}", e),
    }
    Ok(())
}
