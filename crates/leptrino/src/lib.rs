//! Synchronous serial driver for Leptrino CFS-series 6-axis force/torque
//! sensors over RS-422 (typically via an external RS-422⇄USB converter).
//!
//! ```no_run
//! use std::time::Duration;
//! use leptrino::{Leptrino, DEFAULT_BAUD};
//!
//! let mut sensor = Leptrino::open("/dev/ttyUSB0", DEFAULT_BAUD, Duration::from_millis(200))
//!     .unwrap();
//!
//! // Continuous stream (the Leptrino protocol has no single-shot data command).
//! sensor.start_stream().unwrap();
//! sensor.tare().unwrap();  // captures the next sample as a software-zero offset
//! for _ in 0..100 {
//!     let sample = sensor.read_sample().unwrap();
//!     println!("F={:?}  M={:?}  T={}", sample.force, sample.moment, sample.temperature);
//! }
//! sensor.stop_stream().unwrap();
//! ```
//!
//! See [`doc/communication_spec.md`](../../doc/communication_spec.md) for
//! the on-wire format and assumptions baked into this driver.

pub mod driver;
pub mod error;

pub use driver::{DEFAULT_BAUD, Leptrino, ProductInfo};
pub use error::{Error, Result};

/// Re-export of the protocol crate for users who want to drop down to raw frames.
pub use leptrino_protocol as protocol;
