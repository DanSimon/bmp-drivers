//! Model-agnostic measurement interface: a [`SampleSettings`] quality preset
//! plus [`GetMeasurement`] / [`GetMeasurementAsync`] traits that every
//! driver implements, so application code can be written against any BMP
//! sensor. The async trait needs the `async` feature (on by default).
//!
//! Construct a concrete driver, then read through the trait; a function
//! generic over the trait works with any of them:
//!
//! ```
//! use bmp_drivers::Measurement;
//! use bmp_drivers::generic::{GetMeasurement, SampleSettings};
//!
//! fn sample<S: GetMeasurement>(sensor: &mut S) -> Result<Measurement, S::Error> {
//!     sensor.get_measurement(SampleSettings::HighRes)
//! }
//! ```
//!
// Without the `async` feature the trait doesn't exist, so the link points at
// this module instead.
#![cfg_attr(not(feature = "async"), doc = "[`GetMeasurementAsync`]: self")]

use crate::Measurement;

/// Measurement quality presets. Each driver's [`GetMeasurement`]
/// implementation maps them to its own oversampling and IIR settings; the
/// BMP581 maps them to oversampling only, since its one-shot reads are always
/// unfiltered.
///
/// A `get_measurement` call spends this long in `DelayNs` (bus transactions
/// extra):
///
/// | Variant        | Noise    | BMP180 | BMP280 | BMP390 | BMP581 |
/// |----------------|----------|--------|--------|--------|--------|
/// | `Fast`         | highest  | 10 ms  | ~7 ms  | 7 ms   | 3 ms   |
/// | `Balanced`     | moderate | 13 ms  | ~14 ms | 13 ms  | 5 ms   |
/// | `HighRes`      | low      | 19 ms  | ~25 ms | 39 ms  | 12 ms  |
/// | `UltraHighRes` | lowest   | 31 ms  | ~48 ms | 75 ms  | 87 ms  |
///
/// The BMP280 polls for the end of the conversion, so its column is the
/// datasheet's maximum conversion time rounded up to the next ms. The BMP390
/// and BMP581 can then check data-ready up to 10 times, 1 ms apart. A preset
/// that differs from the last forced read's settings adds the writes of a
/// configuration change (and, on the BMP581, a 3 ms standby wait). Each
/// sensor module's `# Timing` table gives the waits of every call.
///
/// The default is `Balanced`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SampleSettings {
    /// Lowest latency and power; minimal oversampling, IIR filter off.
    Fast,
    /// Good general-purpose default; [`SampleSettings::default()`].
    #[default]
    Balanced,
    /// Higher accuracy; significant oversampling and IIR filtering.
    HighRes,
    /// Maximum accuracy; highest oversampling and IIR available on the chip.
    UltraHighRes,
}

/// Blocking, model-agnostic single-shot measurement.
///
/// Every driver implements this by translating [`SampleSettings`] into its own
/// oversampling / IIR configuration and taking a forced (one-shot) reading.
pub trait GetMeasurement {
    /// Error type surfaced by the underlying driver (typically
    /// [`crate::Error`] over the I2C or SPI bus error).
    type Error;

    /// Takes a one-shot measurement at the requested quality preset.
    fn get_measurement(&mut self, settings: SampleSettings) -> Result<Measurement, Self::Error>;
}

/// Async counterpart to [`GetMeasurement`].
///
/// The `async_fn_in_trait` lint is allowed: this crate targets single-threaded
/// embedded executors and does not require the returned futures to be `Send`,
/// matching the convention used by `embedded-hal-async`.
#[cfg(feature = "async")]
#[allow(async_fn_in_trait)]
pub trait GetMeasurementAsync {
    /// Error type surfaced by the underlying driver.
    type Error;

    /// Takes a one-shot measurement at the requested quality preset.
    async fn get_measurement_async(
        &mut self,
        settings: SampleSettings,
    ) -> Result<Measurement, Self::Error>;
}
