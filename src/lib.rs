//! `#![no_std]` embedded-hal drivers for Bosch BMP barometric pressure and
//! temperature sensors: **BMP180**, **BMP280**, **BMP390**, and **BMP581**,
//! plus their register-compatible siblings the **BMP388** (driven by
//! [`bmp390`]) and the **BMP585** (driven by [`bmp581`]).
//!
//! Built on [`embedded-hal`](https://docs.rs/embedded-hal) v1.0, with an
//! optional async API (the default `async` feature) backed by
//! [`embedded-hal-async`](https://docs.rs/embedded-hal-async).
//!
//! # Layout
//!
//! Each sensor lives in its own module ([`bmp180`], [`bmp280`], [`bmp390`],
//! [`bmp581`]) exposing a `BmpXxx<B, D>` driver generic over its bus interface
//! `B` and a [`DelayNs`](embedded_hal::delay::DelayNs) provider. Every read
//! returns the shared [`Measurement`] type, and every fallible call yields
//! [`Error`]. `release()` consumes a driver and hands back its bus and delay.
//!
//! The BMP280, BMP390 and BMP581 run over I2C or 4-wire SPI: `new(i2c, delay,
//! addr)` builds a `BmpXxx<`[`I2cInterface`](bus::I2cInterface)`<I2C>, D>`,
//! `new_spi(spi, delay)` a `BmpXxx<`[`SpiInterface`](bus::SpiInterface)`<SPI>, D>`
//! over an `embedded-hal` `SpiDevice`, which owns chip select. Every other
//! method is the same on both. The BMP180 is I2C only. The [`bus`] module
//! has the I2C addresses and the SPI modes and clock limits.
//!
//! Every constructor reads the chip ID first and, if it isn't one the driver
//! supports, returns [`Error::InvalidChipId`] without writing anything. It
//! then soft-resets the chip, so no configuration from before an MCU reset
//! survives, and waits out the start-up time.
//!
//! A driver remembers what it last wrote to the chip: a `read_forced` that
//! repeats the last one's settings only starts the conversion. It assumes
//! nothing else configures the chip, so if the chip may have reset behind the
//! driver's back (a brown-out), call `soft_reset` or construct the driver
//! again.
//!
//! For code that should work against any of these sensors, the [`generic`]
//! module provides a [`SampleSettings`](generic::SampleSettings) quality preset
//! plus the [`GetMeasurement`](generic::GetMeasurement) /
//! [`GetMeasurementAsync`][gma] traits, which every
//! driver implements.
//!
//! The BMP390 and BMP581 can also signal through their INT pin:
//! `set_interrupt` stores the pin setting, and `read_normal_irq` /
//! `read_fifo_irq` (with `_async` twins) wait on a pin the caller lends them,
//! an [`InputPin`](embedded_hal::digital::InputPin) when blocking or an
//! `embedded_hal_async::digital::Wait` when async, instead of polling the bus.
//! Their FIFO `watermark` and `fifo_status()` work with or without the pin.
//!
//! # Timing
//!
//! The drivers wait for the chip only through the delay provider `D`: a
//! blocking call spends the time in `DelayNs` (a busy-wait or a sleep, as the
//! HAL implements it), and an `_async` call awaits it, so other tasks run.
//! Most waits are fixed times computed from the oversampling; a poll of a
//! status bit or of the INT pin checks once at the start, then after each
//! 1 ms wait. Each sensor module's docs list the waits of every call. The
//! longest are:
//!
//! - the constructors: 10 ms (BMP180), 2–12 ms (BMP280), 15 ms (BMP390),
//!   22 ms (BMP581);
//! - one-shot reads at the highest oversampling: 31 ms (BMP180), up to
//!   76 ms (BMP280), 132 ms (BMP390), 110 ms (BMP581), the last two plus up
//!   to 9 ms of data-ready checks;
//! - `read_normal`, `read_normal_irq` and `read_fifo_irq`: up to their
//!   `timeout_ms`.
//!
//! The [`SampleSettings`](generic::SampleSettings) docs give the
//! `get_measurement` time for each preset and chip.
//!
//! # Cargo features
//!
//! - `async` (on by default): the `_async` methods, constructors included,
//!   and [`GetMeasurementAsync`][gma], over `embedded-hal-async`. Without it
//!   the crate has the blocking API only and doesn't depend on
//!   `embedded-hal-async`.
//! - `defmt` (off by default): derives `defmt::Format` on [`Error`],
//!   [`Measurement`] and the configuration types. `Error<E>` then needs the
//!   bus error `E` to implement `defmt::Format` too.
//!
//! # Minimum supported Rust version
//!
//! Rust 1.88, the `rust-version` in `Cargo.toml`; CI builds on it.
//!
//! # Examples
//!
//! A one-shot BMP280 reading over I2C, written against the `embedded-hal`
//! traits your HAL implements:
//!
//! ```
//! use bmp_drivers::bmp280::{ADDR_SDO_LOW, Bmp280, IirFilter, OsrP, OsrT};
//! use bmp_drivers::Error;
//! use embedded_hal::{delay::DelayNs, i2c::I2c};
//!
//! fn read<I2C: I2c, D: DelayNs>(i2c: I2C, delay: D) -> Result<f32, Error<I2C::Error>> {
//!     let mut sensor = Bmp280::new(i2c, delay, ADDR_SDO_LOW)?;
//!     let m = sensor.read_forced(OsrP::X4, OsrT::X1, IirFilter::Coeff4)?;
//!     // m.temperature (°C), m.pressure (Pa)
//!     Ok(m.altitude_m())
//! }
//! ```
//!
//! Over SPI, with the `SpiDevice` (e.g. from `embedded-hal-bus`) owning chip
//! select:
//!
//! ```
//! use bmp_drivers::bmp390::{Bmp390, IirFilter, OsrP, OsrT};
//! use bmp_drivers::{Error, Measurement};
//! use embedded_hal::{delay::DelayNs, spi::SpiDevice};
//!
//! fn read<SPI: SpiDevice, D: DelayNs>(spi: SPI, delay: D) -> Result<Measurement, Error<SPI::Error>> {
//!     let mut sensor = Bmp390::new_spi(spi, delay)?;
//!     sensor.read_forced(OsrP::X8, OsrT::X1, IirFilter::Off)
//! }
//! ```
//!
//! The async API mirrors it with `_async` names, constructors included:
//!
//! ```
//! # #[cfg(feature = "async")]
//! # mod example {
//! use bmp_drivers::bmp581::{Bmp581, ADDR_SDO_LOW, OsrP, OsrT};
//! use bmp_drivers::{Error, Measurement};
//! use embedded_hal_async::{delay::DelayNs, i2c::I2c};
//!
//! async fn read<I2C: I2c, D: DelayNs>(i2c: I2C, delay: D) -> Result<Measurement, Error<I2C::Error>> {
//!     let mut sensor = Bmp581::new_async(i2c, delay, ADDR_SDO_LOW).await?;
//!     sensor.read_forced_async(OsrP::X16, OsrT::X1).await
//! }
//! # }
//! ```
//!
//! An async application should construct with `new_async` / `new_spi_async`
//! too: `new()` spends 2–22 ms in `DelayNs`, which on an executor is a
//! busy-wait that holds up every other task, and its bus access goes through
//! the blocking `embedded-hal` traits, where a HAL's wait may have no timeout.
//!
//! The `examples/` directory in the repository has complete programs, one per
//! sensor, that run on the host against a simulated chip.
//!
// `GetMeasurementAsync` exists only with the `async` feature; without it the
// link points at its module, so the docs build with any feature set.
#![cfg_attr(feature = "async", doc = "[gma]: generic::GetMeasurementAsync")]
#![cfg_attr(not(feature = "async"), doc = "[gma]: generic")]
#![cfg_attr(not(test), no_std)]
#![cfg_attr(docsrs, feature(doc_cfg))]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![warn(missing_debug_implementations)]

pub mod bmp180;
pub mod bmp280;
pub mod bmp390;
pub mod bmp581;
pub mod bus;
pub mod generic;
mod int_pin;

/// The README's code examples, compiled as doctests so they keep up with the
/// API. Some are async, so only with the `async` feature.
#[cfg(all(doctest, feature = "async"))]
#[doc = include_str!("../README.md")]
struct ReadmeDoctests;

/// Standard sea-level reference pressure (ISA-1976), in Pascals.
pub const BASELINE_PA: f32 = 101_325.0;

/// ISA-1976 sea-level temperature over the tropospheric lapse rate,
/// `T0 / L` = 288.15 K / 0.0065 K/m, in meters: the altitude at which the
/// barometric formula's temperature would reach absolute zero.
const ISA_T0_OVER_LAPSE_M: f32 = 44_330.77;

/// ISA-1976 barometric exponent `R·L / (g0·M)` (the reciprocal of 5.255 88),
/// the one that pairs with [`ISA_T0_OVER_LAPSE_M`].
const ISA_BAROMETRIC_EXPONENT: f32 = 0.190_263;

/// Feet per meter (1 ft = 0.3048 m exactly).
const FEET_PER_METER: f32 = 1.0 / 0.3048;

/// Temperature + pressure measurement, common to every sensor in this crate.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Measurement {
    /// Temperature in degrees Celsius.
    pub temperature: f32,
    /// Pressure in Pascals.
    pub pressure: f32,
}

impl Measurement {
    /// Altitude in meters above standard sea level (ISA-1976 baseline).
    pub fn altitude_m(&self) -> f32 {
        self.altitude_m_with_baseline(BASELINE_PA)
    }

    /// Altitude in meters relative to a custom baseline pressure (Pa).
    ///
    /// Uses the ISA-1976 tropospheric barometric formula,
    /// `h = (T0 / L) · (1 − (p / p0)^(R·L / (g0·M)))`, which holds up to 11 km.
    pub fn altitude_m_with_baseline(&self, baseline: f32) -> f32 {
        ISA_T0_OVER_LAPSE_M * (1.0 - libm::powf(self.pressure / baseline, ISA_BAROMETRIC_EXPONENT))
    }

    /// Altitude in feet above standard sea level.
    pub fn altitude_ft(&self) -> f32 {
        self.altitude_m() * FEET_PER_METER
    }

    /// The sea-level pressure (Pa) that puts this measurement at a known
    /// altitude `altitude_m` (meters): the inverse of
    /// [`altitude_m_with_baseline`](Self::altitude_m_with_baseline).
    ///
    /// Uses the same ISA-1976 formula, solved for the baseline:
    /// `p0 = p / (1 − h / (T0 / L))^(1 / (R·L / (g0·M)))`. So
    /// `m.altitude_m_with_baseline(m.sea_level_pressure(h))` gives `h` back.
    /// Like the altitude helpers, it holds up to 11 km.
    pub fn sea_level_pressure(&self, altitude_m: f32) -> f32 {
        let ratio = 1.0 - altitude_m / ISA_T0_OVER_LAPSE_M;
        self.pressure / libm::powf(ratio, 1.0 / ISA_BAROMETRIC_EXPONENT)
    }
}

/// Common error type across every sensor in this crate.
///
/// Drivers that cannot raise a particular variant simply do not construct it.
/// `E` is the underlying bus error type: the I2C error, or the `SpiDevice`
/// error for a driver built over SPI. With the `defmt` feature enabled the
/// derived `defmt::Format` impl additionally requires `E: defmt::Format`.
///
/// The enum is `#[non_exhaustive]`: new variants may be added in a minor
/// release, so a `match` on it needs a wildcard arm. It implements
/// [`Display`](core::fmt::Display) and [`core::error::Error`] whenever `E` is
/// `Debug` (every `embedded-hal` I2C and SPI error is), so it can be boxed or
/// used with `?` into a `dyn Error`; the bus error is shown with its `Debug`
/// format.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum Error<E> {
    /// Underlying bus transaction failed (I2C or SPI).
    Bus(E),
    /// The chip ID register held an ID the driver doesn't support, carried
    /// here. A BME280 reads `0x60`; an SPI bus with nothing on it typically
    /// reads `0x00` or `0xFF`. (A device that is absent on I2C doesn't
    /// acknowledge: that is [`Error::Bus`].)
    InvalidChipId(u8),
    /// The sensor did not report data-ready (or a forced conversion did not
    /// finish, or the INT pin did not go active) within the timeout, in the
    /// blocking and the async calls alike.
    Timeout,
    /// On-chip NVM is not ready or reported an error (BMP581), or the copy of
    /// the NVM trim data after a reset did not finish (BMP280).
    NvmError,
    /// Calibration read from the chip is invalid: a word is `0x0000` or
    /// `0xFFFF`, the sign of a failed or glitched read (BMP180 only).
    InvalidCalibration,
    /// A raw sample can't be compensated (a zero divisor or an out-of-range
    /// intermediate), which no working sensor produces: a glitched read
    /// (BMP180 only).
    InvalidSample,
    /// The settings or the call don't fit (BMP390, BMP581): the output data
    /// rate is too fast for the oversampling (the conversion does not fit in
    /// the sample period), a FIFO watermark is above the maximum, or an
    /// interrupt-pin read was called without a latched interrupt setting in
    /// force, or in the wrong mode.
    InvalidConfig,
    /// The interrupt pin failed: its HAL returned an error, or it was active
    /// with no interrupt flagged by the chip (a floating, stuck or
    /// wrong-polarity pin) (BMP390, BMP581).
    Pin,
}

impl<E: core::fmt::Debug> core::fmt::Display for Error<E> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Error::Bus(e) => write!(f, "bus error: {e:?}"),
            Error::InvalidChipId(id) => write!(f, "unsupported chip ID {id:#04x}"),
            Error::Timeout => f.write_str("timed out waiting for the sensor"),
            Error::NvmError => f.write_str("sensor NVM not ready or reported an error"),
            Error::InvalidCalibration => {
                f.write_str("invalid calibration data read from the sensor")
            }
            Error::InvalidSample => f.write_str("raw sample cannot be compensated"),
            Error::InvalidConfig => {
                f.write_str("invalid configuration for the sensor or for this call")
            }
            Error::Pin => f.write_str("interrupt pin error"),
        }
    }
}

impl<E: core::fmt::Debug> core::error::Error for Error<E> {}

#[cfg(test)]
mod tests {
    use super::*;
    use std::string::ToString;

    #[test]
    fn error_display_includes_the_bus_error() {
        let e: Error<u8> = Error::Bus(7);
        assert_eq!(e.to_string(), "bus error: 7");
        assert_eq!(
            Error::<u8>::InvalidChipId(0x60).to_string(),
            "unsupported chip ID 0x60"
        );
    }

    #[test]
    fn error_display_invalid_config() {
        assert_eq!(
            Error::<u8>::InvalidConfig.to_string(),
            "invalid configuration for the sensor or for this call"
        );
    }

    #[test]
    fn error_display_pin() {
        assert_eq!(Error::<u8>::Pin.to_string(), "interrupt pin error");
    }

    #[test]
    fn error_boxes_as_dyn_error_and_compares() {
        let boxed: std::boxed::Box<dyn core::error::Error> =
            std::boxed::Box::new(Error::<u8>::Timeout);
        assert_eq!(boxed.to_string(), "timed out waiting for the sensor");
        assert_eq!(Error::<u8>::Bus(1), Error::Bus(1));
        assert_ne!(Error::<u8>::Bus(1), Error::Bus(2));
    }

    /// Pressure at a standard altitude, as a `Measurement`.
    fn at(pressure: f32) -> Measurement {
        Measurement {
            temperature: 15.0,
            pressure,
        }
    }

    #[test]
    fn altitude_matches_isa_table() {
        // (geopotential altitude m, pressure Pa) from the U.S. Standard
        // Atmosphere 1976 table, across the troposphere.
        let table = [
            (0.0, 101_325.0),
            (1_000.0, 89_874.6),
            (2_000.0, 79_495.2),
            (5_000.0, 54_019.9),
            (8_000.0, 35_599.8),
            (10_000.0, 26_436.3),
            (11_000.0, 22_632.1),
        ];
        for (h, p) in table {
            let got = at(p).altitude_m();
            // The table rounds to 0.1 Pa, about 0.03 m at 11 km.
            assert!((got - h).abs() < 0.1, "{p} Pa: {got} m, table {h} m");
        }
    }

    #[test]
    fn sea_level_pressure_inverts_the_isa_table() {
        // The same table rows: the pressure at each altitude reduces to the
        // standard sea-level pressure.
        let table = [
            (0.0, 101_325.0),
            (1_000.0, 89_874.6),
            (2_000.0, 79_495.2),
            (5_000.0, 54_019.9),
            (8_000.0, 35_599.8),
            (10_000.0, 26_436.3),
            (11_000.0, 22_632.1),
        ];
        for (h, p) in table {
            let got = at(p).sea_level_pressure(h);
            // The table's 0.1 Pa rounding grows by p0 / p, up to 0.45 Pa at 11 km.
            assert!((got - BASELINE_PA).abs() < 1.0, "{p} Pa at {h} m: {got} Pa");
        }
    }

    #[test]
    fn sea_level_pressure_round_trips_with_altitude() {
        for p in [60_000.0, 85_000.0, 98_765.0, 103_000.0] {
            for h in [-200.0, 0.0, 350.0, 1_500.0, 4_000.0] {
                let m = at(p);
                let back = m.altitude_m_with_baseline(m.sea_level_pressure(h));
                assert!((back - h).abs() < 0.05, "{p} Pa, {h} m: {back} m");
            }
        }
    }

    #[test]
    fn altitude_relative_to_a_custom_baseline() {
        // The baseline's own pressure is altitude 0 whatever it is.
        assert_eq!(at(95_000.0).altitude_m_with_baseline(95_000.0), 0.0);
        // Above the baseline is positive, below it negative.
        assert!(at(90_000.0).altitude_m_with_baseline(95_000.0) > 0.0);
        assert!(at(100_000.0).altitude_m_with_baseline(95_000.0) < 0.0);
    }

    #[test]
    fn altitude_ft_converts_meters() {
        let m = at(54_019.9);
        assert!((m.altitude_ft() - 5_000.0 / 0.3048).abs() < 0.5);
    }

    #[test]
    fn sample_settings_default_is_balanced() {
        assert_eq!(
            generic::SampleSettings::default(),
            generic::SampleSettings::Balanced
        );
    }
}
