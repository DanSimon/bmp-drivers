//! Driver for the Bosch BMP280 pressure/temperature sensor over I2C or 4-wire
//! SPI, with blocking and async APIs sharing the datasheet's integer
//! compensation.
//!
//! The driver runs over I2C ([`Bmp280::new`]) or 4-wire SPI
//! ([`Bmp280::new_spi`]), with one-shot reads ([`Bmp280::read_forced`]) and
//! Normal mode ([`Bmp280::start_normal`], then [`Bmp280::read_normal`]).
//!
//! The BMP280 has no data-ready flag, only a `measuring` bit: `read_normal`
//! waits until no conversion is running and reads the last complete sample.
//! Called twice within one sample period, it returns the same sample twice.
//!
//! # Timing
//!
//! The driver polls the chip's own status bits rather than waiting a fixed
//! time, so a conversion takes what the chip takes, at most the datasheet's
//! `1.25 + 2.3·T + 2.3·P + 0.575` ms for oversampling factors `T` and `P`
//! (the `P` terms drop out for a temperature-only read):
//!
//! | Call | Waits |
//! |------|-------|
//! | `new`, `new_spi`, `soft_reset` | 2 ms start-up, then the NVM copy flag checked at once and after each 1 ms wait, up to 10 ([`Error::NvmError`]): 2–12 ms |
//! | `read_forced`, `read_temperature`, `get_measurement` | 2 ms, then `measuring` checked at once and after each 1 ms wait until the conversion has ended ([`Error::Timeout`] after 200): the conversion time rounded up to a ms, at least 2 ms; e.g. 14 ms at P ×4 / T ×1 |
//! | `read_normal(timeout_ms)` | `measuring` checked at once, then after each 1 ms wait, up to `timeout_ms` waits |
//! | `start_normal`, `sleep`, `release` | none |
//!
//! Every wait goes through the delay provider: a blocking call spends it in
//! `DelayNs`, an `_async` call awaits it. Each register access adds one bus
//! transaction on top.

use crate::generic::SampleSettings;

// The methods that touch the bus. `io_async.rs` is the hand-written source;
// `io_blocking.rs` is generated from it by `tools/unasync.py`.
#[cfg(feature = "async")]
mod io_async;
mod io_blocking;

use crate::bus::{I2cInterface, SpiInterface};
use crate::{Error, Measurement};

// ---------------------------------------------------------------------------
// Register addresses
// ---------------------------------------------------------------------------

const REG_CHIP_ID: u8 = 0xD0;
const REG_RESET: u8 = 0xE0;
const REG_STATUS: u8 = 0xF3;
const REG_CTRL_MEAS: u8 = 0xF4;
const REG_CONFIG: u8 = 0xF5;
const REG_DATA: u8 = 0xF7; // 6 bytes: press[3] then temp[3]
/// `temp_msb`: the 3 temperature bytes alone, for a temperature-only read.
const REG_TEMP_DATA: u8 = 0xFA;
const CALIB_START: u8 = 0x88; // 24 bytes, little-endian

const CHIP_ID: u8 = 0x58;
const RESET_WORD: u8 = 0xB6;
/// Dummy bytes between the SPI control byte and read data: none
/// (BST-BMP280-DS001 §5.3.2).
const SPI_READ_DUMMY_BYTES: usize = 0;

/// `status.measuring[3]`: a conversion is running.
const STATUS_MEASURING: u8 = 0x08;
/// `status.im_update[0]`: the NVM trim data is being copied to the image registers.
const STATUS_IM_UPDATE: u8 = 0x01;
/// `ctrl_meas.mode[1:0]`: the power-mode field.
const MODE_MASK: u8 = 0b11;
/// `ctrl_meas.mode`: Sleep.
const MODE_SLEEP: u8 = 0b00;
/// `ctrl_meas.mode`: Forced (one conversion, then back to Sleep).
const MODE_FORCED: u8 = 0b01;
/// `ctrl_meas.mode`: Normal (continuous, `config.t_sb` apart).
const MODE_NORMAL: u8 = 0b11;
/// `ctrl_meas` with `mode` = Sleep (and oversampling bits zeroed).
const CTRL_MEAS_SLEEP: u8 = MODE_SLEEP;
/// Wait after starting a forced conversion, so `measuring` has asserted
/// before it is polled.
const FORCED_SETTLE_MS: u32 = 2;
/// How long to poll `measuring` after a forced conversion starts, in 1 ms
/// steps after the settle wait.
const FORCED_TIMEOUT_MS: u32 = 200;
/// Start-up time after a soft reset (datasheet t_startup), before polling `im_update`.
const STARTUP_MS: u32 = 2;
/// How long to wait, in 1 ms steps after the start-up wait, for the NVM copy
/// to finish.
const NVM_COPY_TIMEOUT_MS: u32 = 10;

/// 7-bit I2C address with the SDO pin tied to GND, `0x76`.
pub const ADDR_SDO_LOW: u8 = 0x76;
/// 7-bit I2C address with the SDO pin tied to VDDIO, `0x77`.
pub const ADDR_SDO_HIGH: u8 = 0x77;

// ---------------------------------------------------------------------------
// Configuration enums
// ---------------------------------------------------------------------------

/// Pressure oversampling.
///
/// The chip can also skip the pressure or the temperature measurement. Neither
/// [`OsrP`] nor [`OsrT`] can ask for that: pressure compensation needs the
/// temperature, and a skipped pressure reads back as a fixed placeholder that
/// still compensates to a plausible-looking value. Only `read_temperature`
/// skips pressure, and it reads no pressure.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum OsrP {
    /// ×1 oversampling.
    X1 = 1,
    /// ×2 oversampling.
    X2 = 2,
    /// ×4 oversampling.
    X4 = 3,
    /// ×8 oversampling.
    X8 = 4,
    /// ×16 oversampling.
    X16 = 5,
}

/// Temperature oversampling.
///
/// Like [`OsrP`], it can't ask for a skipped measurement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum OsrT {
    /// ×1 oversampling.
    X1 = 1,
    /// ×2 oversampling.
    X2 = 2,
    /// ×4 oversampling.
    X4 = 3,
    /// ×8 oversampling.
    X8 = 4,
    /// ×16 oversampling.
    X16 = 5,
}

/// IIR filter coefficient (reduces short-term noise spikes).
///
/// Variant names are the BMP280 datasheet's coefficients (2, 4, 8, 16). The
/// BMP390 and BMP581 datasheets number the same filters one lower, so
/// `bmp280::IirFilter::Coeff4` is the same filter as
/// `bmp390::IirFilter::Coeff3`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum IirFilter {
    /// Filter off.
    Off = 0,
    /// Filter coefficient 2.
    Coeff2 = 1,
    /// Filter coefficient 4.
    Coeff4 = 2,
    /// Filter coefficient 8.
    Coeff8 = 3,
    /// Filter coefficient 16.
    Coeff16 = 4,
}

/// Inactive standby duration between normal-mode measurements.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum StandbyTime {
    /// 0.5 ms.
    Ms0_5 = 0,
    /// 62.5 ms.
    Ms62_5 = 1,
    /// 125 ms.
    Ms125 = 2,
    /// 250 ms.
    Ms250 = 3,
    /// 500 ms.
    Ms500 = 4,
    /// 1000 ms.
    Ms1000 = 5,
    /// 2000 ms.
    Ms2000 = 6,
    /// 4000 ms.
    Ms4000 = 7,
}

/// `ctrl_meas`: `osrs_t` in bits 7:5, `osrs_p` in bits 4:2, `mode` in 1:0.
fn ctrl_meas(osr_p: OsrP, osr_t: OsrT, mode: u8) -> u8 {
    ((osr_t as u8) << 5) | ((osr_p as u8) << 2) | mode
}

/// `ctrl_meas` for a temperature-only conversion: `osrs_t` in bits 7:5,
/// `osrs_p = 000` (pressure skipped), `mode` in 1:0.
fn ctrl_meas_temp_only(osr_t: OsrT, mode: u8) -> u8 {
    ((osr_t as u8) << 5) | mode
}

/// `config`: `t_sb` in bits 7:5, `filter` in bits 4:2 (`spi3w_en` off).
fn config(standby: StandbyTime, iir: IirFilter) -> u8 {
    ((standby as u8) << 5) | ((iir as u8) << 2)
}

/// `ctrl_meas` with the power mode changed to Sleep and the oversampling bits
/// of `ctrl` kept.
fn ctrl_meas_sleep(ctrl: u8) -> u8 {
    (ctrl & !MODE_MASK) | MODE_SLEEP
}

/// Compile-time check that `OsrP` and `OsrT` can't ask for a skipped
/// measurement; the first block is the control that the paths themselves
/// resolve.
///
/// ```
/// let _ = bmp_drivers::bmp280::OsrP::X1;
/// let _ = bmp_drivers::bmp280::OsrT::X1;
/// ```
///
/// ```compile_fail
/// let _ = bmp_drivers::bmp280::OsrP::Skip;
/// ```
///
/// ```compile_fail
/// let _ = bmp_drivers::bmp280::OsrT::Skip;
/// ```
#[cfg(doctest)]
pub struct OsrHasNoSkip;

// ---------------------------------------------------------------------------
// Calibration data (private)
// ---------------------------------------------------------------------------

struct CalibrationData {
    t1: u16,
    t2: i16,
    t3: i16,
    p1: u16,
    p2: i16,
    p3: i16,
    p4: i16,
    p5: i16,
    p6: i16,
    p7: i16,
    p8: i16,
    p9: i16,
}

impl CalibrationData {
    fn from_bytes(buf: &[u8; 24]) -> Self {
        let u16_le = |i: usize| u16::from_le_bytes([buf[i], buf[i + 1]]);
        let i16_le = |i: usize| i16::from_le_bytes([buf[i], buf[i + 1]]);
        Self {
            t1: u16_le(0),
            t2: i16_le(2),
            t3: i16_le(4),
            p1: u16_le(6),
            p2: i16_le(8),
            p3: i16_le(10),
            p4: i16_le(12),
            p5: i16_le(14),
            p6: i16_le(16),
            p7: i16_le(18),
            p8: i16_le(20),
            p9: i16_le(22),
        }
    }
}

// ---------------------------------------------------------------------------
// Driver
// ---------------------------------------------------------------------------

/// Settings a forced read applies: pressure and temperature oversampling,
/// IIR filter.
type ForcedConfig = (OsrP, OsrT, IirFilter);

/// BMP280 driver over a bus interface `B` and a delay provider `D`.
///
/// `B` is [`I2cInterface<I2C>`](crate::bus::I2cInterface) for a driver built
/// with [`new`](Self::new) over the I2C bus `I2C`, or
/// [`SpiInterface<SPI>`](crate::bus::SpiInterface) for one built with
/// [`new_spi`](Self::new_spi) over the SPI device `SPI`. Every other method is
/// the same on both.
#[cfg_attr(
    feature = "async",
    doc = "",
    doc = "Prefer [`new_async`](Self::new_async) / [`new_spi_async`](Self::new_spi_async) in an async",
    doc = "application: [`new`](Self::new) and [`new_spi`](Self::new_spi) block",
    doc = "through the post-reset start-up time and the NVM copy,",
    doc = "and on an executor that is a busy-wait with every other task starved."
)]
pub struct Bmp280<B, D> {
    bus: B,
    delay: D,
    calib: CalibrationData,
    /// The settings the last successful `read_forced` wrote, while the chip
    /// still holds them in Sleep; `None` after construction, a failed read or
    /// `start_normal`.
    forced: Option<ForcedConfig>,
}

/// Shows the bus interface only (the I2C address, if any), so it needs no
/// `Debug` on the bus or delay type.
impl<B: core::fmt::Debug, D> core::fmt::Debug for Bmp280<B, D> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Bmp280")
            .field("bus", &self.bus)
            .finish_non_exhaustive()
    }
}

impl<I2C, D> Bmp280<I2cInterface<I2C>, D> {
    /// Consumes the driver and returns the I2C bus and the delay provider.
    ///
    /// Touches neither the bus nor the chip: the sensor stays in whatever
    /// mode it is in. Call `sleep` first to leave it in low power.
    pub fn release(self) -> (I2C, D) {
        (self.bus.release(), self.delay)
    }
}

impl<SPI, D> Bmp280<SpiInterface<SPI>, D> {
    /// Consumes the driver and returns the SPI device and the delay provider.
    ///
    /// Touches neither the bus nor the chip: the sensor stays in whatever
    /// mode it is in. Call `sleep` first to leave it in low power.
    pub fn release(self) -> (SPI, D) {
        (self.bus.release(), self.delay)
    }
}

// ---------------------------------------------------------------------------
// Compensation (pure, shared between blocking and async)
//
// Follows BMP280 datasheet section 8.2 (32-bit integer formulas).
// Pressure compensation internally uses i64 as the datasheet requires.
// ---------------------------------------------------------------------------

/// `t_fine`, the fine temperature both formulas start from, for a raw
/// temperature `adc_t`.
fn t_fine(calib: &CalibrationData, adc_t: i32) -> i32 {
    let var1 = (((adc_t >> 3) - ((calib.t1 as i32) << 1)) * (calib.t2 as i32)) >> 11;
    let tmp = (adc_t >> 4) - (calib.t1 as i32);
    let var2 = (((tmp * tmp) >> 12) * (calib.t3 as i32)) >> 14;
    var1 + var2
}

/// The temperature in °C for `t_fine`, at the datasheet's 0.01 °C resolution.
fn t_fine_to_temperature(t_fine: i32) -> f32 {
    ((t_fine * 5 + 128) >> 8) as f32 / 100.0
}

/// The temperature half of [`compensate`]: `adc_t` alone into °C.
fn compensate_temp(calib: &CalibrationData, adc_t: i32) -> f32 {
    t_fine_to_temperature(t_fine(calib, adc_t))
}

/// Compensates a raw `adc_t` / `adc_p` pair into a [`Measurement`].
fn compensate(calib: &CalibrationData, adc_t: i32, adc_p: i32) -> Measurement {
    let t_fine = t_fine(calib, adc_t);
    let temperature = t_fine_to_temperature(t_fine);

    // Pressure
    let tf = t_fine as i64;
    let v1 = tf - 128000;
    let v2 = v1 * v1 * (calib.p6 as i64);
    let v2 = v2 + ((v1 * (calib.p5 as i64)) << 17);
    let v2 = v2 + ((calib.p4 as i64) << 35);
    let v1 = ((v1 * v1 * (calib.p3 as i64)) >> 8) + ((v1 * (calib.p2 as i64)) << 12);
    let v1 = (((1i64 << 47) + v1) * (calib.p1 as i64)) >> 33;

    let pressure = if v1 == 0 {
        0.0 // avoid division by zero
    } else {
        let p = 1048576i64 - adc_p as i64;
        let p = ((p << 31) - v2) * 3125 / v1;
        let v1 = ((calib.p9 as i64) * (p >> 13) * (p >> 13)) >> 25;
        let v2 = ((calib.p8 as i64) * p) >> 19;
        // result is Q24.8 fixed-point (Pa × 256)
        ((p + v1 + v2) >> 8) as f32 / 256.0 + (calib.p7 as f32) / 16.0
    };

    Measurement {
        temperature,
        pressure,
    }
}

/// A 20-bit ADC value from its `msb`, `lsb`, `xlsb` bytes (`xlsb` bits 7:4).
fn parse_adc20(b: &[u8; 3]) -> i32 {
    ((b[0] as i32) << 12) | ((b[1] as i32) << 4) | ((b[2] as i32) >> 4)
}

/// `(adc_t, adc_p)` from a 6-byte `press_msb` … `temp_xlsb` burst.
fn parse_data(buf: &[u8; 6]) -> (i32, i32) {
    let (p, t) = buf.split_at(3);
    let adc_p = parse_adc20(p.try_into().unwrap());
    let adc_t = parse_adc20(t.try_into().unwrap());
    (adc_t, adc_p)
}

/// The [`Measurement`] in a 6-byte `press_msb` … `temp_xlsb` burst.
fn measurement(calib: &CalibrationData, buf: &[u8; 6]) -> Measurement {
    let (adc_t, adc_p) = parse_data(buf);
    compensate(calib, adc_t, adc_p)
}

/// Pressure oversampling, temperature oversampling and IIR filter for each
/// [`SampleSettings`] preset.
fn preset(settings: SampleSettings) -> ForcedConfig {
    match settings {
        SampleSettings::Fast => (OsrP::X1, OsrT::X1, IirFilter::Off),
        SampleSettings::Balanced => (OsrP::X4, OsrT::X1, IirFilter::Coeff4),
        SampleSettings::HighRes => (OsrP::X8, OsrT::X2, IirFilter::Coeff8),
        SampleSettings::UltraHighRes => (OsrP::X16, OsrT::X4, IirFilter::Coeff16),
    }
}

/// Tests for the pure BMP280 compensation math against the Bosch datasheet's
/// worked example (section 8.2), which publishes reference calibration + raw
/// values and their expected outputs (t_fine = 128422, 25.08 °C, 100653.25 Pa).
#[cfg(test)]
mod tests {
    use super::*;

    /// Encodes the datasheet example calibration into its 24-byte little-endian
    /// register block.
    fn datasheet_calib_bytes() -> [u8; 24] {
        let mut buf = [0u8; 24];
        buf[0..2].copy_from_slice(&27504u16.to_le_bytes()); // T1
        buf[2..4].copy_from_slice(&26435i16.to_le_bytes()); // T2
        buf[4..6].copy_from_slice(&(-1000i16).to_le_bytes()); // T3
        buf[6..8].copy_from_slice(&36477u16.to_le_bytes()); // P1
        buf[8..10].copy_from_slice(&(-10685i16).to_le_bytes()); // P2
        buf[10..12].copy_from_slice(&3024i16.to_le_bytes()); // P3
        buf[12..14].copy_from_slice(&2855i16.to_le_bytes()); // P4
        buf[14..16].copy_from_slice(&140i16.to_le_bytes()); // P5
        buf[16..18].copy_from_slice(&(-7i16).to_le_bytes()); // P6
        buf[18..20].copy_from_slice(&15500i16.to_le_bytes()); // P7
        buf[20..22].copy_from_slice(&(-14600i16).to_le_bytes()); // P8
        buf[22..24].copy_from_slice(&6000i16.to_le_bytes()); // P9
        buf
    }

    /// Packs a 20-bit ADC value into 3 bytes the way the sensor reports it
    /// (MSB, LSB, then the top nibble of XLSB).
    fn pack20(v: i32) -> [u8; 3] {
        [
            ((v >> 12) & 0xFF) as u8,
            ((v >> 4) & 0xFF) as u8,
            ((v & 0x0F) << 4) as u8,
        ]
    }

    #[test]
    fn from_bytes_parses_datasheet_calibration() {
        let calib = CalibrationData::from_bytes(&datasheet_calib_bytes());
        assert_eq!(calib.t1, 27504);
        assert_eq!(calib.t2, 26435);
        assert_eq!(calib.t3, -1000);
        assert_eq!(calib.p1, 36477);
        assert_eq!(calib.p6, -7);
        assert_eq!(calib.p9, 6000);
    }

    #[test]
    fn parse_data_unpacks_adc_values() {
        // Pressure occupies the first three bytes, temperature the last three.
        let mut buf = [0u8; 6];
        buf[0..3].copy_from_slice(&pack20(415148));
        buf[3..6].copy_from_slice(&pack20(519888));
        let (adc_t, adc_p) = parse_data(&buf);
        assert_eq!(adc_t, 519888);
        assert_eq!(adc_p, 415148);
    }

    // Grouped by field: `osrs_t | osrs_p | mode`.
    #[allow(clippy::unusual_byte_groupings)]
    #[test]
    fn ctrl_meas_sleep_clears_only_the_mode() {
        // osrs_t ×1, osrs_p ×4, Normal → same oversampling, Sleep.
        assert_eq!(ctrl_meas_sleep(0b001_011_11), 0b001_011_00);
        assert_eq!(ctrl_meas_sleep(0b101_101_01), 0b101_101_00);
        assert_eq!(ctrl_meas_sleep(0b000_000_00), 0b000_000_00);
    }

    #[test]
    fn measurement_parses_then_compensates() {
        let calib = CalibrationData::from_bytes(&datasheet_calib_bytes());
        let mut buf = [0u8; 6];
        buf[0..3].copy_from_slice(&pack20(415148));
        buf[3..6].copy_from_slice(&pack20(519888));
        assert_eq!(
            measurement(&calib, &buf),
            compensate(&calib, 519888, 415148)
        );
    }

    #[test]
    fn preset_maps_each_quality_level() {
        use {OsrP as P, OsrT as T};
        assert_eq!(preset(SampleSettings::Fast), (P::X1, T::X1, IirFilter::Off));
        assert_eq!(
            preset(SampleSettings::Balanced),
            (P::X4, T::X1, IirFilter::Coeff4)
        );
        assert_eq!(
            preset(SampleSettings::HighRes),
            (P::X8, T::X2, IirFilter::Coeff8)
        );
        assert_eq!(
            preset(SampleSettings::UltraHighRes),
            (P::X16, T::X4, IirFilter::Coeff16)
        );
    }

    // Grouped by field: `osrs_t | osrs_p | mode`.
    #[allow(clippy::unusual_byte_groupings)]
    #[test]
    fn ctrl_meas_temp_only_skips_pressure() {
        // osrs_t ×1, osrs_p skipped, Forced; osrs_t ×16, Forced.
        assert_eq!(ctrl_meas_temp_only(OsrT::X1, MODE_FORCED), 0b001_000_01);
        assert_eq!(ctrl_meas_temp_only(OsrT::X16, MODE_FORCED), 0b101_000_01);
    }

    #[test]
    fn compensate_temp_matches_full_compensation() {
        let calib = CalibrationData::from_bytes(&datasheet_calib_bytes());
        // Datasheet: t_fine = 128422 for adc_T = 519888.
        assert_eq!(t_fine(&calib, 519888), 128422);
        for adc_t in (400_000..=600_000).step_by(997) {
            assert_eq!(
                compensate_temp(&calib, adc_t),
                compensate(&calib, adc_t, 415148).temperature,
                "adc_T {adc_t}"
            );
        }
    }

    #[test]
    fn compensate_matches_datasheet_example() {
        let calib = CalibrationData::from_bytes(&datasheet_calib_bytes());
        let m = compensate(&calib, 519888, 415148);
        assert!(
            (m.temperature - 25.08).abs() < 0.01,
            "temp = {}",
            m.temperature
        );
        assert!(
            (m.pressure - 100653.25).abs() < 0.5,
            "press = {}",
            m.pressure
        );
    }
}
