//! BMP180 driver: blocking and async I2C access, with the datasheet's integer
//! compensation of the raw temperature and pressure samples.
//!
//! The BMP180 is I2C only and has one measurement call, [`Bmp180::read`]: a
//! temperature conversion, then a pressure conversion at the
//! [`OversampleSetting`] the driver holds. The constructor sets it, and
//! [`Bmp180::set_oversample`] changes it; so does a
//! [`get_measurement`](crate::generic::GetMeasurement::get_measurement) call,
//! which sets its preset's setting and leaves it in place for later `read`
//! calls.
//!
//! # Timing
//!
//! The waits are the datasheet's maximum conversion times, rounded up to a
//! ms:
//!
//! | Call | Waits |
//! |------|-------|
//! | `new`, `soft_reset` | 10 ms, the start-up time after the soft reset |
//! | `read`, `get_measurement` | 5 ms for the temperature, then 5 / 8 / 14 / 26 ms for the pressure (`UltraLowPower` … `UltraHighRes`): 10 / 13 / 19 / 31 ms |
//! | `read_temperature` | 5 ms |
//! | `sleep`, `set_oversample`, `release` | none |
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

use crate::bus::I2cInterface;
use crate::{Error, Measurement};

// ---------------------------------------------------------------------------
// Register addresses & commands
// ---------------------------------------------------------------------------

const REG_CHIP_ID: u8 = 0xD0;
const REG_SOFT_RESET: u8 = 0xE0;
const REG_CONTROL: u8 = 0xF4;
const REG_DATA: u8 = 0xF6;
const CALIB_START: u8 = 0xAA;

const CMD_TEMP: u8 = 0x2E;
const CMD_PRES_BASE: u8 = 0x34;
// Writing 0x00 to REG_CONTROL cancels any in-flight conversion and returns
// the device to its minimum-power standby state.
const CMD_SLEEP: u8 = 0x00;
/// Written to `REG_SOFT_RESET`, runs the same sequence as a power-on reset.
const CMD_SOFT_RESET: u8 = 0xB6;
/// Start-up time after a (soft) reset, before the next access.
const STARTUP_MS: u32 = 10;

const CHIP_ID: u8 = 0x55;
/// The BMP180's 7-bit I2C address, `0x77` (fixed).
pub const ADDR: u8 = 0x77;

// ---------------------------------------------------------------------------
// Oversampling setting
// ---------------------------------------------------------------------------

/// Pressure oversampling (`oss`), set by `new` or [`Bmp180::set_oversample`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum OversampleSetting {
    /// One sample per pressure reading (`oss` 0): 4.5 ms conversion, most noise.
    UltraLowPower = 0,
    /// Two samples (`oss` 1): 7.5 ms conversion.
    Standard = 1,
    /// Four samples (`oss` 2): 13.5 ms conversion.
    HighRes = 2,
    /// Eight samples (`oss` 3): 25.5 ms conversion, least noise.
    UltraHighRes = 3,
}

impl OversampleSetting {
    /// Wait for a pressure conversion at this setting, in ms: the datasheet
    /// maximum conversion time (4.5 / 7.5 / 13.5 / 25.5 ms) rounded up.
    fn pressure_wait_ms(self) -> u32 {
        match self {
            OversampleSetting::UltraLowPower => 5,
            OversampleSetting::Standard => 8,
            OversampleSetting::HighRes => 14,
            OversampleSetting::UltraHighRes => 26,
        }
    }

    /// The `ctrl_meas` command that starts a pressure conversion at this
    /// setting: `0x34` with `oss` in bits 7:6.
    fn pressure_cmd(self) -> u8 {
        CMD_PRES_BASE | ((self as u8) << 6)
    }
}

/// The raw pressure `UP` from the 3-byte `MSB, LSB, XLSB` burst at `oss`:
/// `(MSB << 16 | LSB << 8 | XLSB) >> (8 - oss)` (datasheet section 3.5).
fn parse_up(buf: &[u8; 3], oss: OversampleSetting) -> u32 {
    (u32::from(buf[0]) << 16 | u32::from(buf[1]) << 8 | u32::from(buf[2])) >> (8 - oss as u8)
}

/// Wait for a temperature conversion, in ms: the datasheet maximum (4.5 ms)
/// rounded up.
const TEMP_WAIT_MS: u32 = 5;

// ---------------------------------------------------------------------------
// Calibration data (private)
// ---------------------------------------------------------------------------

struct CalibrationData {
    ac1: i16,
    ac2: i16,
    ac3: i16,
    ac4: u16,
    ac5: u16,
    ac6: u16,
    b1: i16,
    b2: i16,
    mc: i16,
    md: i16,
}

impl CalibrationData {
    fn from_bytes(buf: &[u8; 22]) -> Self {
        let i16_be = |i: usize| i16::from_be_bytes([buf[i], buf[i + 1]]);
        let u16_be = |i: usize| u16::from_be_bytes([buf[i], buf[i + 1]]);
        Self {
            ac1: i16_be(0),
            ac2: i16_be(2),
            ac3: i16_be(4),
            ac4: u16_be(6),
            ac5: u16_be(8),
            ac6: u16_be(10),
            b1: i16_be(12),
            b2: i16_be(14),
            // bytes 16-17 are MB — reserved, unused by compensation algorithm
            mc: i16_be(18),
            md: i16_be(20),
        }
    }
}

// ---------------------------------------------------------------------------
// Driver
// ---------------------------------------------------------------------------

/// BMP180 driver over an I2C bus `I2C` and a delay provider `D`.
#[cfg_attr(
    feature = "async",
    doc = "",
    doc = "Prefer [`new_async`](Self::new_async) in an async application:",
    doc = "[`new`](Self::new) blocks through the post-reset start-up time (~10 ms),",
    doc = "and on an executor that is a busy-wait with every other task starved."
)]
pub struct Bmp180<I2C, D> {
    bus: I2cInterface<I2C>,
    delay: D,
    calib: CalibrationData,
    oversample: OversampleSetting,
}

/// Shows the bus interface only (the I2C address, if any), so it needs no
/// `Debug` on the bus or delay type.
impl<I2C, D> core::fmt::Debug for Bmp180<I2C, D> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Bmp180")
            .field("bus", &self.bus)
            .finish_non_exhaustive()
    }
}

impl<I2C, D> Bmp180<I2C, D> {
    /// Change the oversampling setting used by subsequent `read()` /
    /// `read_async()` calls. A `get_measurement` / `get_measurement_async`
    /// call sets it too, to its preset's setting, and it stays that way.
    pub fn set_oversample(&mut self, os: OversampleSetting) {
        self.oversample = os;
    }

    /// Consumes the driver and returns the I2C bus and the delay provider.
    ///
    /// Touches neither the bus nor the chip. The BMP180 returns to standby on
    /// its own after each conversion.
    pub fn release(self) -> (I2C, D) {
        (self.bus.release(), self.delay)
    }
}

// ---------------------------------------------------------------------------
// Compensation (pure, shared between blocking and async)
// ---------------------------------------------------------------------------

/// Returns whether a raw 22-byte calibration block is plausible: the datasheet
/// says no word (MB included) may read as `0x0000` or `0xFFFF`.
fn calib_words_valid(buf: &[u8; 22]) -> bool {
    let (words, _) = buf.as_chunks::<2>();
    words
        .iter()
        .all(|w| !matches!(w, [0x00, 0x00] | [0xFF, 0xFF]))
}

/// Compensates a raw `ut` / `up_raw` pair taken at `oss` (datasheet section
/// 3.5).
///
/// Every `/ 2^n` in the datasheet flow chart is an arithmetic shift (a floor,
/// as in Bosch's BMP180 API); only the true divisions (`MC·2^11 / (X1 + MD)`,
/// `B7·2 / B4`, `B7 / B4`) truncate toward zero. Intermediates are `i64`, so no
/// step can overflow; for samples a working sensor produces they equal the
/// datasheet's 32-bit values. Returns `None` for a zero divisor, or when `B4`
/// or `B7` (unsigned 32-bit in the datasheet) fall outside `u32`.
fn compensate(calib: &CalibrationData, ut: u16, up_raw: u32, oss: u8) -> Option<Measurement> {
    let b5 = compute_b5(calib, ut)?;
    let temperature = b5_to_temperature(b5);
    let ac1 = i64::from(calib.ac1);
    let ac2 = i64::from(calib.ac2);
    let ac3 = i64::from(calib.ac3);
    let ac4 = i64::from(calib.ac4);
    let b1 = i64::from(calib.b1);
    let b2 = i64::from(calib.b2);
    let up = i64::from(up_raw);
    let u32_range = 0..=i64::from(u32::MAX);

    let b6 = b5 - 4000;
    let x1 = (b2 * ((b6 * b6) >> 12)) >> 11;
    let x2 = (ac2 * b6) >> 11;
    let x3 = x1 + x2;
    let b3 = (((ac1 * 4 + x3) << oss) + 2) >> 2;
    let x1 = (ac3 * b6) >> 13;
    let x2 = (b1 * ((b6 * b6) >> 12)) >> 16;
    let x3 = ((x1 + x2) + 2) >> 2;
    let b4 = ac4 * (x3 + 32768);
    if !u32_range.contains(&b4) {
        return None;
    }
    let b4 = b4 >> 15;
    let b7 = (up - b3).checked_mul(50000 >> oss)?;
    if !u32_range.contains(&b7) {
        return None;
    }
    let p = if b7 < 0x8000_0000 {
        (b7 * 2).checked_div(b4)?
    } else {
        b7.checked_div(b4)? * 2
    };
    let x1 = (p >> 8) * (p >> 8);
    let x1 = (x1 * 3038) >> 16;
    let x2 = (-7357 * p) >> 16;
    let pressure = (p + ((x1 + x2 + 3791) >> 4)) as f32;

    Some(Measurement {
        temperature,
        pressure,
    })
}

/// The temperature half of [`compensate`]: `B5`, the intermediate both the
/// temperature and the pressure formulas start from, or `None` for a zero
/// divisor (`X1 + MD = 0`).
fn compute_b5(calib: &CalibrationData, ut: u16) -> Option<i64> {
    let ac5 = i64::from(calib.ac5);
    let ac6 = i64::from(calib.ac6);
    let mc = i64::from(calib.mc);
    let md = i64::from(calib.md);
    let x1 = ((i64::from(ut) - ac6) * ac5) >> 15;
    let x2 = (mc << 11).checked_div(x1 + md)?;
    Some(x1 + x2)
}

/// The temperature in °C for `B5`: `(B5 + 8) / 2^4` in 0.1 °C.
fn b5_to_temperature(b5: i64) -> f32 {
    ((b5 + 8) >> 4) as f32 / 10.0
}

/// Compensates a raw `ut` alone into °C; `None` as for [`compensate`].
fn compensate_temp(calib: &CalibrationData, ut: u16) -> Option<f32> {
    compute_b5(calib, ut).map(b5_to_temperature)
}

/// Translates a [`SampleSettings`] preset into a BMP180 [`OversampleSetting`].
fn sample_settings_to_oversample(settings: SampleSettings) -> OversampleSetting {
    match settings {
        SampleSettings::Fast => OversampleSetting::UltraLowPower,
        SampleSettings::Balanced => OversampleSetting::Standard,
        SampleSettings::HighRes => OversampleSetting::HighRes,
        SampleSettings::UltraHighRes => OversampleSetting::UltraHighRes,
    }
}

/// Tests for the pure BMP180 compensation math against the Bosch datasheet's
/// worked example (section 3.5), which publishes reference calibration + raw
/// values and their expected outputs.
#[cfg(test)]
mod tests {
    use super::*;

    /// Encodes the datasheet example calibration into its 22-byte big-endian
    /// register block (MB at bytes 16-17 is unused by the algorithm).
    fn datasheet_calib_bytes() -> [u8; 22] {
        let mut buf = [0u8; 22];
        buf[0..2].copy_from_slice(&408i16.to_be_bytes()); // AC1
        buf[2..4].copy_from_slice(&(-72i16).to_be_bytes()); // AC2
        buf[4..6].copy_from_slice(&(-14383i16).to_be_bytes()); // AC3
        buf[6..8].copy_from_slice(&32741u16.to_be_bytes()); // AC4
        buf[8..10].copy_from_slice(&32757u16.to_be_bytes()); // AC5
        buf[10..12].copy_from_slice(&23153u16.to_be_bytes()); // AC6
        buf[12..14].copy_from_slice(&6190i16.to_be_bytes()); // B1
        buf[14..16].copy_from_slice(&4i16.to_be_bytes()); // B2
        buf[16..18].copy_from_slice(&(-32768i16).to_be_bytes()); // MB (unused)
        buf[18..20].copy_from_slice(&(-8711i16).to_be_bytes()); // MC
        buf[20..22].copy_from_slice(&2868i16.to_be_bytes()); // MD
        buf
    }

    #[test]
    fn from_bytes_parses_datasheet_calibration() {
        let calib = CalibrationData::from_bytes(&datasheet_calib_bytes());
        assert_eq!(calib.ac1, 408);
        assert_eq!(calib.ac2, -72);
        assert_eq!(calib.ac4, 32741);
        assert_eq!(calib.ac6, 23153);
        assert_eq!(calib.mc, -8711);
        assert_eq!(calib.md, 2868);
    }

    #[test]
    fn compensate_matches_datasheet_example() {
        // Datasheet: UT = 27898, UP = 23843, oss = 0 → 15.0 °C, 69964 Pa.
        let calib = CalibrationData::from_bytes(&datasheet_calib_bytes());
        let m = compensate(&calib, 27898, 23843, 0).unwrap();
        assert_eq!(m.temperature, 15.0);
        assert_eq!(m.pressure, 69964.0);
    }

    /// Reference points with the datasheet calibration, as
    /// `(UT, UP, oss, temperature °C, pressure Pa)`, from about −40 °C to
    /// +85 °C at two pressures and every `oss`.
    ///
    /// The temperature formula has a pole at `X1 + MD = 0` (UT 20285 with this
    /// calibration). The rows up to +23.9 °C sit below it; the rows from
    /// +26.8 °C sit above it, the side the datasheet example (UT 27898) and
    /// real parts are on, where `X3` in `B4` is negative.
    ///
    /// Expected values come from a transcription of the datasheet flow chart
    /// (section 3.5) outside this crate: the `/ 2^n` steps floor like an
    /// arithmetic shift (the only reading that reproduces the datasheet's own
    /// example, X2 = −7859 and p = 69964), and the true divisions
    /// (`MC·2^11 / (X1 + MD)`, `B7·2 / B4`, `B7 / B4`) truncate toward zero as C
    /// does.
    const REFERENCE_POINTS: &[(u16, u32, u8, f32, f32)] = &[
        (13940, 17152, 0, -40.0, 43891.0),
        (13940, 34331, 0, -40.0, 89140.0),
        (13940, 34305, 1, -40.0, 43892.0),
        (13940, 68662, 1, -40.0, 89140.0),
        (13940, 68609, 2, -40.0, 43892.0),
        (13940, 137322, 2, -40.0, 89138.0),
        (13940, 137217, 3, -40.0, 43891.0),
        (13940, 274643, 3, -40.0, 89138.0),
        (15003, 17152, 0, -29.8, 44995.0),
        (15003, 34331, 0, -29.8, 91339.0),
        (15003, 34305, 1, -29.8, 44995.0),
        (15003, 68662, 1, -29.8, 91339.0),
        (15003, 68609, 2, -29.8, 44995.0),
        (15003, 137322, 2, -29.8, 91337.0),
        (15003, 137217, 3, -29.8, 44995.0),
        (15003, 274643, 3, -29.8, 91337.0),
        (16511, 17152, 0, -11.9, 46967.0),
        (16511, 34331, 0, -11.9, 95277.0),
        (16511, 34305, 1, -11.9, 46968.0),
        (16511, 68662, 1, -11.9, 95277.0),
        (16511, 68609, 2, -11.9, 46968.0),
        (16511, 137322, 2, -11.9, 95277.0),
        (16511, 137217, 3, -11.9, 46968.0),
        (16511, 274643, 3, -11.9, 95276.0),
        (17262, 17152, 0, 0.1, 48312.0),
        (17262, 34331, 0, 0.1, 97962.0),
        (17262, 34305, 1, 0.1, 48314.0),
        (17262, 68662, 1, 0.1, 97962.0),
        (17262, 68609, 2, 0.1, 48314.0),
        (17262, 137322, 2, 0.1, 97961.0),
        (17262, 137217, 3, 0.1, 48313.0),
        (17262, 274643, 3, 0.1, 97961.0),
        (17801, 17152, 0, 11.5, 49595.0),
        (17801, 34331, 0, 11.5, 100524.0),
        (17801, 34305, 1, 11.5, 49598.0),
        (17801, 68662, 1, 11.5, 100526.0),
        (17801, 68609, 2, 11.5, 49597.0),
        (17801, 137322, 2, 11.5, 100524.0),
        (17801, 137217, 3, 11.5, 49597.0),
        (17801, 274643, 3, 11.5, 100524.0),
        (18240, 17152, 0, 23.9, 51003.0),
        (18240, 34331, 0, 23.9, 103333.0),
        (18240, 34305, 1, 23.9, 51006.0),
        (18240, 68662, 1, 23.9, 103335.0),
        (18240, 68609, 2, 23.9, 51005.0),
        (18240, 137322, 2, 23.9, 103333.0),
        (18240, 137217, 3, 23.9, 51004.0),
        (18240, 274643, 3, 23.9, 103333.0),
        (29400, 17152, 0, 26.8, 51339.0),
        (29400, 34331, 0, 26.8, 104003.0),
        (29400, 34305, 1, 26.8, 51339.0),
        (29400, 68662, 1, 26.8, 104002.0),
        (29400, 68609, 2, 26.8, 51339.0),
        (29400, 137322, 2, 26.8, 104001.0),
        (29400, 137217, 3, 26.8, 51339.0),
        (29400, 274643, 3, 26.8, 104000.0),
        (31300, 17152, 0, 40.8, 52924.0),
        (31300, 34331, 0, 40.8, 107171.0),
        (31300, 34305, 1, 40.8, 52927.0),
        (31300, 68662, 1, 40.8, 107172.0),
        (31300, 68609, 2, 40.8, 52926.0),
        (31300, 137322, 2, 40.8, 107171.0),
        (31300, 137217, 3, 40.8, 52926.0),
        (31300, 274643, 3, 40.8, 107170.0),
        (33200, 17152, 0, 54.1, 54434.0),
        (33200, 34331, 0, 54.1, 110186.0),
        (33200, 34305, 1, 54.1, 54438.0),
        (33200, 68662, 1, 54.1, 110188.0),
        (33200, 68609, 2, 54.1, 54437.0),
        (33200, 137322, 2, 54.1, 110186.0),
        (33200, 137217, 3, 54.1, 54436.0),
        (33200, 274643, 3, 54.1, 110186.0),
        (35300, 17152, 0, 68.5, 56035.0),
        (35300, 34331, 0, 68.5, 113384.0),
        (35300, 34305, 1, 68.5, 56038.0),
        (35300, 68662, 1, 68.5, 113385.0),
        (35300, 68609, 2, 68.5, 56038.0),
        (35300, 137322, 2, 68.5, 113384.0),
        (35300, 137217, 3, 68.5, 56037.0),
        (35300, 274643, 3, 68.5, 113383.0),
        (37700, 17152, 0, 84.5, 57791.0),
        (37700, 34331, 0, 84.5, 116891.0),
        (37700, 34305, 1, 84.5, 57792.0),
        (37700, 68662, 1, 84.5, 116891.0),
        (37700, 68609, 2, 84.5, 57792.0),
        (37700, 137322, 2, 84.5, 116890.0),
        (37700, 137217, 3, 84.5, 57791.0),
        (37700, 274643, 3, 84.5, 116889.0),
    ];

    #[test]
    fn compensate_matches_reference_points() {
        let calib = CalibrationData::from_bytes(&datasheet_calib_bytes());
        for &(ut, up, oss, temperature, pressure) in REFERENCE_POINTS {
            let m = compensate(&calib, ut, up, oss).unwrap();
            assert_eq!(
                (m.temperature, m.pressure),
                (temperature, pressure),
                "UT {ut}, UP {up}, oss {oss}"
            );
        }
    }

    /// Sweeps UT across −40 °C to +85 °C (above the pole) at every `oss` and
    /// over the pressure range; the test profile has overflow checks on, so
    /// any overflowing step panics here.
    #[test]
    fn compensate_sweep_operating_range() {
        let calib = CalibrationData::from_bytes(&datasheet_calib_bytes());
        for oss in 0..=3u8 {
            let mut last_t = f32::NEG_INFINITY;
            for ut in (23_000..=37_800u16).step_by(20) {
                let mut last_p = f32::NEG_INFINITY;
                // UP for roughly 300 hPa to 1100 hPa at this oss.
                for up in (10_000u32 << oss..=36_000 << oss).step_by(250 << oss) {
                    let m = compensate(&calib, ut, up, oss).unwrap();
                    assert!(m.pressure > last_p, "UT {ut}, UP {up}, oss {oss}");
                    last_p = m.pressure;
                    assert!(m.temperature >= last_t, "UT {ut}, oss {oss}");
                }
                let t = compensate(&calib, ut, 20_000 << oss, oss)
                    .unwrap()
                    .temperature;
                last_t = t;
            }
            assert!(last_t > 85.0, "sweep ends at {last_t} °C");
        }
        let cold = compensate(&calib, 23_000, 20_000, 0).unwrap().temperature;
        assert!(cold < -40.0, "sweep starts at {cold} °C");
    }

    #[test]
    fn compensate_temp_matches_full_compensation() {
        let calib = CalibrationData::from_bytes(&datasheet_calib_bytes());
        assert_eq!(compensate_temp(&calib, 27898), Some(15.0));
        for &(ut, up, oss, temperature, _) in REFERENCE_POINTS {
            assert_eq!(compensate_temp(&calib, ut), Some(temperature), "UT {ut}");
            let m = compensate(&calib, ut, up, oss).unwrap();
            assert_eq!(compensate_temp(&calib, ut), Some(m.temperature));
        }
        // The same divisor as the full compensation rejects.
        assert_eq!(compensate_temp(&calib, 20285), None);
    }

    #[test]
    fn pressure_cmd_puts_oss_in_bits_7_6() {
        // Datasheet table 8: 0x34, 0x74, 0xB4, 0xF4 for oss 0..=3.
        assert_eq!(OversampleSetting::UltraLowPower.pressure_cmd(), 0x34);
        assert_eq!(OversampleSetting::Standard.pressure_cmd(), 0x74);
        assert_eq!(OversampleSetting::HighRes.pressure_cmd(), 0xB4);
        assert_eq!(OversampleSetting::UltraHighRes.pressure_cmd(), 0xF4);
    }

    #[test]
    fn parse_up_drops_the_unused_xlsb_bits() {
        // 19 bits at oss 3: 0x5D 0x23 0xE0 → 0x5D23E0 >> 5.
        assert_eq!(
            parse_up(&[0x5D, 0x23, 0xE0], OversampleSetting::UltraHighRes),
            0x5D23E0 >> 5
        );
        // 16 bits at oss 0: the XLSB is dropped whole.
        assert_eq!(
            parse_up(&[0x5D, 0x23, 0xFF], OversampleSetting::UltraLowPower),
            0x5D23
        );
    }

    #[test]
    fn calib_words_valid_rejects_zero_and_ones() {
        assert!(calib_words_valid(&datasheet_calib_bytes()));
        assert!(!calib_words_valid(&[0x00; 22]));
        assert!(!calib_words_valid(&[0xFF; 22]));
        for word in 0..11 {
            for bad in [[0x00, 0x00], [0xFF, 0xFF]] {
                let mut buf = datasheet_calib_bytes();
                buf[2 * word..2 * word + 2].copy_from_slice(&bad);
                assert!(!calib_words_valid(&buf), "word {word} = {bad:02x?}");
            }
        }
        // Half-zero or half-ones words are fine.
        let mut buf = datasheet_calib_bytes();
        buf[0..2].copy_from_slice(&[0x00, 0xFF]);
        buf[2..4].copy_from_slice(&[0xFF, 0x00]);
        assert!(calib_words_valid(&buf));
    }

    #[test]
    fn compensate_rejects_uncompensable_samples() {
        let calib = CalibrationData::from_bytes(&datasheet_calib_bytes());
        // X1 + MD = 0: the temperature divisor.
        assert!(compensate(&calib, 20285, 23843, 0).is_none());
        // UP below B3: B7 would be negative.
        assert!(compensate(&calib, 27898, 0, 0).is_none());
        // All-zero calibration (what the validation in `new` guards against).
        let zero = CalibrationData::from_bytes(&[0; 22]);
        assert!(compensate(&zero, 27898, 23843, 0).is_none());
        // Extreme raw values with real calibration don't panic either.
        for ut in [0, 1, u16::MAX] {
            for oss in 0..=3u8 {
                for up in [0, 1, (1 << (16 + oss)) - 1] {
                    let _ = compensate(&calib, ut, up, oss);
                }
            }
        }
    }
}
