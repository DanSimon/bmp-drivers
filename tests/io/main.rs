//! I/O sequence tests: each test drives a driver against the recording mock
//! (see `mock`) and asserts the trace it produced, for the blocking and the
//! async API alike, and over both transports where the chip has SPI.

// Binary register values are grouped by register field (`0b001_011_01` for
// `osrs_t | osrs_p | mode`), not in equal-sized digit groups.
#![allow(clippy::unusual_byte_groupings)]

#[macro_use]
mod mock;

mod bmp180;
mod bmp280;
mod bmp390;
mod bmp581;
