//! BMP390 and BMP388 driver: forced (one-shot), normal mode and FIFO
//! batching, polled or waiting on the INT pin, FIFO watermark and status,
//! with compensation in `f64` from the datasheet's formulas.
//!
//! The BMP388 (chip ID `0x50`) shares the BMP390's register map, trim layout,
//! compensation and pressure / temperature ranges, so [`Bmp390`] drives both;
//! Bosch's BMP3 SensorAPI accepts the two IDs and treats them alike.
//!
//! The driver runs over I2C ([`Bmp390::new`]) or 4-wire SPI
//! ([`Bmp390::new_spi`]); over SPI the chip sends one dummy byte before read
//! data, which the interface skips.
//!
//! Nothing is mapped to the INT pin until [`Bmp390::set_interrupt`] stores a
//! setting; the next start call writes it, and [`Bmp390::read_normal_irq`] /
//! [`Bmp390::read_fifo_irq`] then wait on the pin instead of polling the bus.
//! The driver picks what the pin signals from the mode: data-ready in normal
//! mode, FIFO full and the watermark in FIFO mode.
//!
//! # Timing
//!
//! A forced conversion waits a time computed from the oversampling factors
//! `P` and `T` (×1 → 1): `1018 + 2020·(P + T)` µs, rounded down to a ms,
//! plus 2 ms: the datasheet's maximum conversion time, with its 392 µs
//! pressure settle time used for the temperature too (the datasheet gives
//! 163), as margin. Then data-ready is checked up to 10 times, 1 ms apart,
//! before [`Error::Timeout`].
//!
//! | Call | Waits |
//! |------|-------|
//! | `new`, `new_spi` | 15 ms: 10 ms power-up, 5 ms after the soft reset |
//! | `soft_reset` | 5 ms |
//! | `read_forced`, `get_measurement` | the conversion wait, then up to 10 checks: e.g. 21 ms at P ×8 / T ×1, 39 ms at P ×16 / T ×2, 132 ms at ×32 / ×32 |
//! | `read_temperature` | `397 + 2020·T` µs, rounded down, plus 2 ms (4 ms at ×1), then up to 10 checks |
//! | `start_normal` | 3 ms start-up, before `ERR_REG` is read |
//! | `start_fifo` | 5 ms: 2 ms after the FIFO flush, 3 ms start-up |
//! | `read_normal(timeout_ms)` | data-ready checked at once, then after each 1 ms wait, up to `timeout_ms` waits |
//! | `read_normal_irq`, `read_fifo_irq` | until the INT pin is active, up to `timeout_ms`: blocking, the level checked at once and after each 1 ms wait; async, one pin wait raced against a `timeout_ms` delay |
//! | `sleep`, `fifo_count`, `read_fifo`, `fifo_status`, `set_interrupt`, `release` | none |
//!
//! A start call that returns [`Error::InvalidConfig`] up front (an ODR too
//! fast for the oversampling, a watermark above the maximum) waits nothing.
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

const REG_CHIP_ID: u8 = 0x00;
const REG_ERR: u8 = 0x02;
const REG_STATUS: u8 = 0x03;
const REG_DATA: u8 = 0x04; // 6 bytes: pressure (xlsb/lsb/msb), temp (xlsb/lsb/msb)
/// `INT_STATUS`: `drdy[3] ffull_int[1] fwm_int[0]`; clears on read.
const REG_INT_STATUS: u8 = 0x11;
/// `DATA_3`: the 3 temperature bytes alone (xlsb/lsb/msb).
const REG_TEMP_DATA: u8 = 0x07;
/// `FIFO_LENGTH_0`: 2 bytes, the 9-bit FIFO byte count (LSB first).
const REG_FIFO_LENGTH: u8 = 0x12;
/// `FIFO_DATA`: each read pops the next FIFO byte.
const REG_FIFO_DATA: u8 = 0x14;
/// `FIFO_WTM_0`: bits 7:0 of the 9-bit FIFO watermark, in bytes.
const REG_FIFO_WTM_0: u8 = 0x15;
/// `FIFO_WTM_1`: bit 0 is bit 8 of the FIFO watermark.
const REG_FIFO_WTM_1: u8 = 0x16;
/// `FIFO_CONFIG_1`: `fifo_temp_en[4] fifo_press_en[3] fifo_time_en[2]
/// fifo_stop_on_full[1] fifo_mode[0]`.
const REG_FIFO_CONFIG_1: u8 = 0x17;
/// `FIFO_CONFIG_2`: `data_select[4:3] fifo_subsampling[2:0]`.
const REG_FIFO_CONFIG_2: u8 = 0x18;
/// `INT_CTRL`: `drdy_en[6] int_ds[5] ffull_en[4] fwtm_en[3] int_latch[2]
/// int_level[1] int_od[0]`.
const REG_INT_CTRL: u8 = 0x19;
const REG_PWR_CTRL: u8 = 0x1B;
const REG_OSR: u8 = 0x1C;
const REG_ODR: u8 = 0x1D;
const REG_CONFIG: u8 = 0x1F;
const REG_CALIB: u8 = 0x31; // start of 21-byte trim block
const REG_CMD: u8 = 0x7E;

const CMD_SOFT_RESET: u8 = 0xB6;
/// `CMD` value that empties the FIFO (`fifo_flush`).
const CMD_FIFO_FLUSH: u8 = 0xB0;
/// Dummy bytes between the SPI control byte and read data: one
/// (BST-BMP390-DS002 §5.3.2; the BMP388 likewise).
const SPI_READ_DUMMY_BYTES: usize = 1;
/// The value a BMP390 reports in `CHIP_ID`.
const CHIP_ID_BMP390: u8 = 0x60;
/// The value a BMP388 reports in `CHIP_ID`.
const CHIP_ID_BMP388: u8 = 0x50;

/// Whether `id` is the `CHIP_ID` of a chip this driver supports.
fn is_supported_chip(id: u8) -> bool {
    matches!(id, CHIP_ID_BMP390 | CHIP_ID_BMP388)
}

/// Wait before the first access, for a chip that has only just powered up.
const POWERUP_MS: u32 = 10;
/// Wait after the soft reset (the datasheet start-up time, 2 ms, with margin)
/// before the trim registers are read.
const SOFT_RESET_MS: u32 = 5;
/// Wait after entering normal mode before `ERR_REG` is read (t_startup).
const NORMAL_STARTUP_MS: u32 = 3;
/// Data-ready checks after a forced conversion's worst-case time, 1 ms apart.
const FORCED_POLLS: u32 = 10;
/// Wait after `fifo_flush`, as Bosch's `bmp3_fifo_flush` does.
const FIFO_FLUSH_MS: u32 = 2;

/// `ERR_REG` bit 2, `conf_err`: the sensor configuration (ODR too fast for the
/// oversampling) is invalid. Clears on read.
const ERR_CONF: u8 = 1 << 2;

// STATUS register bits
const STATUS_DRDY_PRESS: u8 = 1 << 5;
const STATUS_DRDY_TEMP: u8 = 1 << 6;

// PWR_CTRL: press_en=bit0, temp_en=bit1, mode=bits[5:4]
const PWR_SENSORS_EN: u8 = 0x03; // press_en | temp_en
const PWR_TEMP_EN: u8 = 0x02;
const PWR_MODE_SLEEP: u8 = 0x00 << 4;
const PWR_MODE_FORCED: u8 = 0x01 << 4;
const PWR_MODE_NORMAL: u8 = 0x03 << 4;
/// `PWR_CTRL`: both sensors on, sleep mode.
const PWR_CTRL_SLEEP: u8 = PWR_SENSORS_EN | PWR_MODE_SLEEP;
/// `PWR_CTRL`: both sensors on, one forced conversion.
const PWR_CTRL_FORCED: u8 = PWR_SENSORS_EN | PWR_MODE_FORCED;
/// `PWR_CTRL`: temperature only (`press_en` clear), one forced conversion.
const PWR_CTRL_FORCED_TEMP: u8 = PWR_TEMP_EN | PWR_MODE_FORCED;
/// `PWR_CTRL`: both sensors on, normal mode.
const PWR_CTRL_NORMAL: u8 = PWR_SENSORS_EN | PWR_MODE_NORMAL;

/// `INT_STATUS` bit 0, `fwm_int`: the FIFO reached its watermark.
const INT_STATUS_FWM: u8 = 1 << 0;
/// `INT_STATUS` bit 1, `ffull_int`: the FIFO is full.
const INT_STATUS_FFULL: u8 = 1 << 1;
/// `INT_STATUS` bit 3, `drdy`: new data in the data registers.
const INT_STATUS_DRDY: u8 = 1 << 3;
/// The `INT_STATUS` bits the driver keeps for `fifo_status`.
const INT_STATUS_FIFO: u8 = INT_STATUS_FWM | INT_STATUS_FFULL;

/// `INT_CTRL` bit 0, `int_od`: open-drain output.
const INT_CTRL_OD: u8 = 1 << 0;
/// `INT_CTRL` bit 1, `int_level`: active high.
const INT_CTRL_LEVEL_HIGH: u8 = 1 << 1;
/// `INT_CTRL` bit 2, `int_latch`: latch the pin and the status bits.
const INT_CTRL_LATCH: u8 = 1 << 2;
/// `INT_CTRL` bit 3, `fwtm_en`: the FIFO watermark drives the pin.
const INT_CTRL_FWTM_EN: u8 = 1 << 3;
/// `INT_CTRL` bit 4, `ffull_en`: FIFO full drives the pin.
const INT_CTRL_FFULL_EN: u8 = 1 << 4;
/// `INT_CTRL` bit 6, `drdy_en`: data-ready drives the pin.
const INT_CTRL_DRDY_EN: u8 = 1 << 6;
/// `INT_CTRL` at reset: push-pull, active high, not latched, nothing mapped
/// to the pin.
const INT_CTRL_RESET: u8 = INT_CTRL_LEVEL_HIGH;

/// Whether `STATUS` has both `drdy_press` and `drdy_temp` set.
fn data_ready(status: u8) -> bool {
    const BOTH: u8 = STATUS_DRDY_PRESS | STATUS_DRDY_TEMP;
    status & BOTH == BOTH
}

/// Whether `STATUS` has `drdy_temp` set.
fn temp_ready(status: u8) -> bool {
    status & STATUS_DRDY_TEMP != 0
}

/// Whether `ERR_REG` has `conf_err` set.
fn conf_err(err: u8) -> bool {
    err & ERR_CONF != 0
}

// ---------------------------------------------------------------------------
// OSR settings
// ---------------------------------------------------------------------------

/// Temperature oversampling.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum OsrT {
    /// ×1 oversampling.
    X1 = 0,
    /// ×2 oversampling.
    X2 = 1,
    /// ×4 oversampling.
    X4 = 2,
    /// ×8 oversampling.
    X8 = 3,
    /// ×16 oversampling.
    X16 = 4,
    /// ×32 oversampling.
    X32 = 5,
}

impl OsrT {
    /// Wait in ms after triggering a temperature-only forced conversion: the
    /// datasheet's `234 + (163 + 2020·2^osr_t)` µs, rounded down to a ms
    /// plus 2, as in [`OsrP::conversion_ms`].
    fn temp_conversion_ms(self) -> u32 {
        let us: u32 = 234 + 163 + 2020 * (1 << self as u32);
        us / 1000 + 2
    }
}

/// Pressure oversampling.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum OsrP {
    /// ×1 oversampling.
    X1 = 0,
    /// ×2 oversampling.
    X2 = 1,
    /// ×4 oversampling.
    X4 = 2,
    /// ×8 oversampling.
    X8 = 3,
    /// ×16 oversampling.
    X16 = 4,
    /// ×32 oversampling.
    X32 = 5,
}

impl OsrP {
    /// Wait in ms after triggering a forced conversion at `self` / `osr_t`,
    /// before data-ready is first checked.
    ///
    /// The datasheet's maximum conversion time is
    ///   t = 234 + (392 + 2020·2^osr_p) + (163 + 2020·2^osr_t) µs;
    /// this uses 392 µs in the temperature term too, 229 µs of extra margin,
    /// then rounds down to a ms and adds 2.
    ///
    /// This only sets the forced-mode wait. Whether a normal-mode ODR is
    /// accepted is [`odr_fits`], which uses the figures from Bosch's reference
    /// driver instead: the two disagree only at 200 Hz with ×1 / ×1, which
    /// this formula would reject and Bosch's rule accepts.
    fn conversion_ms(self, osr_t: OsrT) -> u32 {
        let us: u32 = 234 + 392 + 2020 * (1 << osr_t as u32) + 392 + 2020 * (1 << self as u32);
        us / 1000 + 2 // round up with 2 ms margin
    }
}

// ---------------------------------------------------------------------------
// ODR selection (odr_sel field, bits[4:0] of ODR register)
// ---------------------------------------------------------------------------

/// Output data rate in normal mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum Odr {
    /// 200 Hz (5 ms period).
    Hz200 = 0x00,
    /// 100 Hz (10 ms period).
    Hz100 = 0x01,
    /// 50 Hz (20 ms period).
    Hz50 = 0x02,
    /// 25 Hz (40 ms period).
    Hz25 = 0x03,
    /// 12.5 Hz (80 ms period).
    Hz12_5 = 0x04,
    /// 6.25 Hz (160 ms period).
    Hz6_25 = 0x05,
    /// 3.1 Hz (320 ms period).
    Hz3_1 = 0x06,
    /// 1.5 Hz (640 ms period).
    Hz1_5 = 0x07,
    /// 0.78 Hz (1.28 s period).
    Hz0_78 = 0x08,
    /// 0.39 Hz (2.56 s period).
    Hz0_39 = 0x09,
    /// 0.2 Hz (5.12 s period).
    Hz0_2 = 0x0A,
    /// 0.1 Hz (10.24 s period).
    Hz0_1 = 0x0B,
    /// 0.05 Hz (20.48 s period).
    Hz0_05 = 0x0C,
    /// 0.02 Hz (40.96 s period).
    Hz0_02 = 0x0D,
    /// 0.01 Hz (81.92 s period).
    Hz0_01 = 0x0E,
    /// 0.006 Hz (163.84 s period).
    Hz0_006 = 0x0F,
    /// 0.003 Hz (327.68 s period).
    Hz0_003 = 0x10,
    /// 0.0015 Hz (655.36 s period).
    Hz0_0015 = 0x11,
}

impl Odr {
    /// Sample period in µs: 5 000 µs at 200 Hz, doubling with each step.
    fn period_us(self) -> u32 {
        5_000 << self as u32
    }
}

/// Whether a normal-mode conversion at `osr_p` / `osr_t` fits in the `odr`
/// sample period, by the rule in Bosch's `bmp3.c`
/// (`validate_osr_and_odr_settings`):
///   234 + (392 + 2000·2^osr_p) + (313 + 2000·2^osr_t) < period, in µs.
///
/// The chip flags a combination that fails this (`ERR_REG.conf_err`) and runs
/// at a different rate than asked.
fn odr_fits(odr: Odr, osr_p: OsrP, osr_t: OsrT) -> bool {
    let meas_us =
        234 + (392 + 2000 * (1u32 << osr_p as u32)) + (313 + 2000 * (1u32 << osr_t as u32));
    meas_us < odr.period_us()
}

/// `OSR`: `osr_t` in bits 5:3, `osr_p` in bits 2:0.
fn osr_reg(osr_p: OsrP, osr_t: OsrT) -> u8 {
    ((osr_t as u8) << 3) | (osr_p as u8)
}

// ---------------------------------------------------------------------------
// IIR filter coefficient (bits[3:1] of CONFIG register)
// ---------------------------------------------------------------------------

/// IIR filter coefficient for the pressure and temperature data.
///
/// Variant names are the datasheet coefficients (1, 3, 7, … 127); the
/// discriminant is the register field value (0..=7).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum IirFilter {
    /// Filter off.
    Off = 0,
    /// Filter coefficient 1.
    Coeff1 = 1,
    /// Filter coefficient 3.
    Coeff3 = 2,
    /// Filter coefficient 7.
    Coeff7 = 3,
    /// Filter coefficient 15.
    Coeff15 = 4,
    /// Filter coefficient 31.
    Coeff31 = 5,
    /// Filter coefficient 63.
    Coeff63 = 6,
    /// Filter coefficient 127.
    Coeff127 = 7,
}

/// `CONFIG`: `iir_filter` in bits 3:1.
fn config_reg(iir: IirFilter) -> u8 {
    (iir as u8) << 1
}

/// Pressure oversampling, temperature oversampling and IIR filter for each
/// [`SampleSettings`] preset.
fn preset(settings: SampleSettings) -> ForcedConfig {
    match settings {
        SampleSettings::Fast => (OsrP::X1, OsrT::X1, IirFilter::Off),
        SampleSettings::Balanced => (OsrP::X4, OsrT::X1, IirFilter::Coeff3),
        SampleSettings::HighRes => (OsrP::X16, OsrT::X2, IirFilter::Coeff31),
        SampleSettings::UltraHighRes => (OsrP::X32, OsrT::X4, IirFilter::Coeff127),
    }
}

// ---------------------------------------------------------------------------
// FIFO
// ---------------------------------------------------------------------------

/// Behavior when the FIFO fills up (`FIFO_CONFIG_1.fifo_stop_on_full`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum FifoMode {
    /// Keep sampling, overwriting the oldest frames when full.
    #[default]
    Streaming,
    /// Stop storing new frames once full; the oldest frames are kept.
    StopOnFull,
}

/// FIFO subsampling (`FIFO_CONFIG_2.fifo_subsampling`): store only every
/// Nth sample, stretching the FIFO across a longer time without lowering the
/// ODR.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum FifoSubsampling {
    /// Store every sample.
    #[default]
    None = 0,
    /// Store every 2nd sample.
    X2 = 1,
    /// Store every 4th sample.
    X4 = 2,
    /// Store every 8th sample.
    X8 = 3,
    /// Store every 16th sample.
    X16 = 4,
    /// Store every 32nd sample.
    X32 = 5,
    /// Store every 64th sample.
    X64 = 6,
    /// Store every 128th sample.
    X128 = 7,
}

/// FIFO settings for `start_fifo`: what happens when it is full, how many
/// samples it skips between frames, and the watermark. The default is
/// streaming with no subsampling and no watermark. Take the default and set
/// the fields you want: the struct is `#[non_exhaustive]`, so a field added
/// later breaks no caller.
///
/// ```
/// # use bmp_drivers::bmp390::FifoConfig;
/// let mut fifo = FifoConfig::default();
/// fifo.watermark = 12;
/// ```
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub struct FifoConfig {
    /// Behavior when the FIFO is full.
    pub mode: FifoMode,
    /// Store only every Nth sample.
    pub subsampling: FifoSubsampling,
    /// Pressure + temperature frames in the FIFO that raise the watermark
    /// flag (and, with an interrupt set, the INT pin); 0 for none. At most
    /// [`FIFO_WATERMARK_MAX`].
    pub watermark: u8,
}

/// The largest [`FifoConfig::watermark`]: the 72 frames (504 bytes) at
/// which the chip reports the FIFO full.
pub const FIFO_WATERMARK_MAX: u8 = 72;

/// FIFO flags since they were last taken
/// ([`fifo_status`](Bmp390::fifo_status)).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct FifoStatus {
    /// The fill level reached [`FifoConfig::watermark`].
    pub watermark: bool,
    /// The FIFO filled up: frames were overwritten ([`FifoMode::Streaming`])
    /// or dropped ([`FifoMode::StopOnFull`]).
    pub full: bool,
}

/// The most pressure + temperature frames one `read_fifo` can return
/// (Bosch's `BMP3_FIFO_MAX_FRAMES`): an output buffer this long always takes
/// everything the FIFO holds.
pub const FIFO_MAX_FRAMES: usize = 73;

/// FIFO size in bytes, and the most one `read_fifo` reads.
const FIFO_BYTES: usize = 512;

/// Bytes in a pressure + temperature frame: the header, then 3 bytes each.
const FIFO_FRAME_LEN: usize = 7;

/// `FIFO_CONFIG_1` at reset: FIFO off (`fifo_stop_on_full` set).
const FIFO_CONFIG_1_OFF: u8 = 0x02;

/// FIFO frame headers (BST-BMP390-DS002 FIFO frame formats; Bosch's
/// `BMP3_FIFO_*`): pressure + temperature, temperature only, pressure only,
/// sensor time, configuration change, configuration error.
const FIFO_HDR_PRESS_TEMP: u8 = 0x94;
const FIFO_HDR_TEMP: u8 = 0x90;
const FIFO_HDR_PRESS: u8 = 0x84;
const FIFO_HDR_TIME: u8 = 0xA0;
const FIFO_HDR_CONFIG_CHANGE: u8 = 0x48;
const FIFO_HDR_CONFIG_ERROR: u8 = 0x44;

/// `FIFO_CONFIG_1` for `mode`: `fifo_mode`, `fifo_press_en` and
/// `fifo_temp_en` set, plus `fifo_stop_on_full` for [`FifoMode::StopOnFull`];
/// sensor-time frames off.
fn fifo_config_1(mode: FifoMode) -> u8 {
    const FIFO_MODE: u8 = 1 << 0;
    const STOP_ON_FULL: u8 = 1 << 1;
    const PRESS_EN: u8 = 1 << 3;
    const TEMP_EN: u8 = 1 << 4;
    let stop = match mode {
        FifoMode::Streaming => 0,
        FifoMode::StopOnFull => STOP_ON_FULL,
    };
    FIFO_MODE | PRESS_EN | TEMP_EN | stop
}

/// `FIFO_CONFIG_2`: `fifo_subsampling` in bits 2:0, and `data_select = 01`
/// (filtered) in bits 4:3 when `iir` is on, so the frames carry what the data
/// registers would.
fn fifo_config_2(subsampling: FifoSubsampling, iir: IirFilter) -> u8 {
    const DATA_SELECT_FILTERED: u8 = 0b01 << 3;
    let filtered = if iir == IirFilter::Off {
        0
    } else {
        DATA_SELECT_FILTERED
    };
    filtered | subsampling as u8
}

/// `FIFO_WTM_0` / `FIFO_WTM_1` for a watermark of `frames`: the 9-bit byte
/// count `frames × 7` (one pressure + temperature frame each, as Bosch's
/// driver counts it), low byte first.
fn fifo_watermark_bytes(frames: u8) -> [u8; 2] {
    let bytes = u16::from(frames) * FIFO_FRAME_LEN as u16;
    [bytes as u8, (bytes >> 8) as u8 & 0x01]
}

/// The FIFO byte count in the 2 bytes at `FIFO_LENGTH_0`: 9 bits, LSB first.
fn fifo_length(buf: &[u8; 2]) -> usize {
    usize::from(buf[0]) | usize::from(buf[1] & 0x01) << 8
}

/// The body length of the frame that starts with `header`, or `None` for an
/// empty frame (`0x80`) or an unknown header, where parsing stops.
fn fifo_body_len(header: u8) -> Option<usize> {
    match header {
        FIFO_HDR_PRESS_TEMP => Some(6),
        FIFO_HDR_TEMP | FIFO_HDR_PRESS | FIFO_HDR_TIME => Some(3),
        FIFO_HDR_CONFIG_CHANGE | FIFO_HDR_CONFIG_ERROR => Some(1),
        _ => None,
    }
}

/// The `(raw_t, raw_p)` in the body of a pressure + temperature FIFO frame:
/// temperature first, then pressure (the reverse of the data registers),
/// each 24-bit LSB first.
fn parse_fifo_frame(body: &[u8; 6]) -> (u32, u32) {
    let raw_t = body[0] as u32 | (body[1] as u32) << 8 | (body[2] as u32) << 16;
    let raw_p = body[3] as u32 | (body[4] as u32) << 8 | (body[5] as u32) << 16;
    (raw_t, raw_p)
}

// ---------------------------------------------------------------------------
// INT pin configuration (INT_CTRL)
// ---------------------------------------------------------------------------

/// Level of the INT pin while an interrupt is active (`INT_CTRL.int_level`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum IntPolarity {
    /// Low while an interrupt is active.
    ActiveLow,
    /// High while an interrupt is active.
    #[default]
    ActiveHigh,
}

/// Output stage of the INT pin (`INT_CTRL.int_od`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum IntDrive {
    /// Drives the pin both high and low.
    #[default]
    PushPull,
    /// Needs a pull-up.
    OpenDrain,
}

/// When the INT pin releases (`INT_CTRL.int_latch`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum IntMode {
    /// Active until the driver reads `INT_STATUS` (data-ready), or until the
    /// FIFO is read below the level and `INT_STATUS` is read (FIFO
    /// interrupts). What [`read_normal_irq`](Bmp390::read_normal_irq) and
    /// [`read_fifo_irq`](Bmp390::read_fifo_irq) need.
    #[default]
    Latched,
    /// Data-ready releases the pin 2.5 ms after it asserts; the FIFO
    /// interrupts follow the fill level. For an application that handles the
    /// pin itself; the driver's pin reads refuse it.
    NonLatched,
}

/// INT pin settings for [`set_interrupt`](Bmp390::set_interrupt). The
/// default is push-pull, active high, latched. Take the default and set the
/// fields you want: the struct is `#[non_exhaustive]`, so a field added later
/// breaks no caller.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub struct IntConfig {
    /// Pin level while an interrupt is active.
    pub polarity: IntPolarity,
    /// Push-pull or open-drain output.
    pub drive: IntDrive,
    /// When the pin releases: latched or not.
    pub mode: IntMode,
}

/// Compile-time check that code outside the crate can't build `FifoConfig`
/// or `IntConfig` with a struct expression, `..Default::default()` included;
/// the first block is the control that setting fields on a default compiles.
///
/// ```
/// use bmp_drivers::bmp390::{FifoConfig, IntConfig, IntDrive};
/// let mut fifo = FifoConfig::default();
/// fifo.watermark = 12;
/// let mut int = IntConfig::default();
/// int.drive = IntDrive::OpenDrain;
/// ```
///
/// ```compile_fail,E0639
/// use bmp_drivers::bmp390::FifoConfig;
/// let _ = FifoConfig { watermark: 12, ..Default::default() };
/// ```
///
/// ```compile_fail,E0639
/// use bmp_drivers::bmp390::{IntConfig, IntDrive, IntMode, IntPolarity};
/// let _ = IntConfig {
///     polarity: IntPolarity::ActiveHigh,
///     drive: IntDrive::PushPull,
///     mode: IntMode::Latched,
/// };
/// ```
#[cfg(doctest)]
pub struct ConfigIsNonExhaustive;

/// What the INT pin signals, for a latched setting the chip holds: what the
/// pin reads check before they wait.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum IntArmed {
    /// Normal mode, and one-shot conversions: data-ready.
    DataReady,
    /// FIFO mode: FIFO full and the watermark.
    Fifo,
}

/// `INT_CTRL` for the INT pin setting `int` and the mode (`fifo`: the
/// watermark in FIFO mode, `None` otherwise).
///
/// With an interrupt set: the setting's drive, level and latch bits, plus
/// `drdy_en` outside FIFO mode, or `ffull_en` (and `fwtm_en` when the
/// watermark isn't 0) in FIFO mode. With none: the reset value outside FIFO
/// mode; in FIFO mode the status bits latched for `fifo_status`, with
/// nothing mapped to the pin.
fn int_ctrl(int: Option<IntConfig>, fifo: Option<u8>) -> u8 {
    let Some(c) = int else {
        return match fifo {
            None => INT_CTRL_RESET,
            Some(_) => INT_CTRL_LATCH | INT_CTRL_LEVEL_HIGH,
        };
    };
    let mut v = 0;
    if c.drive == IntDrive::OpenDrain {
        v |= INT_CTRL_OD;
    }
    if c.polarity == IntPolarity::ActiveHigh {
        v |= INT_CTRL_LEVEL_HIGH;
    }
    if c.mode == IntMode::Latched {
        v |= INT_CTRL_LATCH;
    }
    match fifo {
        None => v | INT_CTRL_DRDY_EN,
        Some(0) => v | INT_CTRL_FFULL_EN,
        Some(_) => v | INT_CTRL_FFULL_EN | INT_CTRL_FWTM_EN,
    }
}

// ---------------------------------------------------------------------------
// Public types
// ---------------------------------------------------------------------------

/// 7-bit I2C address with the SDO pin tied to GND, `0x76`.
pub const ADDR_SDO_LOW: u8 = 0x76;
/// 7-bit I2C address with the SDO pin tied to VDDIO, `0x77`.
pub const ADDR_SDO_HIGH: u8 = 0x77;

// ---------------------------------------------------------------------------
// Calibration
// ---------------------------------------------------------------------------

// Compensation in `f64`, from the datasheet's formulas: trim parsing and the
// temperature / pressure polynomials live in `comp_float`.
mod comp_float;
use comp_float::Calib;

impl Calib {
    /// The [`Measurement`] in a 6-byte burst from `REG_DATA`.
    fn measurement(&self, buf: &[u8; 6]) -> Measurement {
        let (raw_t, raw_p) = parse_data(buf);
        self.measurement_raw(raw_t, raw_p)
    }

    /// The compensated [`Measurement`] for a raw sample pair.
    fn measurement_raw(&self, raw_t: u32, raw_p: u32) -> Measurement {
        let (temperature, pressure) = self.compensate(raw_t, raw_p);
        Measurement {
            temperature,
            pressure,
        }
    }
}

/// Parses a burst read of `FIFO_DATA` into `out`, one [`Measurement`] per
/// pressure + temperature frame (`measure` compensates its raw
/// `(raw_t, raw_p)`), skipping the other frame types. Stops at an empty
/// frame, an unknown header, a frame cut off by the end of `raw`, or when
/// `out` is full. Returns the number of measurements written to the front of
/// `out`.
fn parse_fifo(
    raw: &[u8],
    out: &mut [Measurement],
    measure: impl Fn(u32, u32) -> Measurement,
) -> usize {
    let mut pos = 0;
    let mut n = 0;
    while n < out.len() {
        let Some(&header) = raw.get(pos) else { break };
        let Some(len) = fifo_body_len(header) else {
            break;
        };
        let Some(body) = raw.get(pos + 1..pos + 1 + len) else {
            break;
        };
        if let (FIFO_HDR_PRESS_TEMP, Ok(body)) = (header, <&[u8; 6]>::try_from(body)) {
            let (raw_t, raw_p) = parse_fifo_frame(body);
            out[n] = measure(raw_t, raw_p);
            n += 1;
        }
        pos += 1 + len;
    }
    n
}

// ---------------------------------------------------------------------------
// Driver
// ---------------------------------------------------------------------------

/// Settings a forced read applies: pressure and temperature oversampling,
/// IIR filter.
type ForcedConfig = (OsrP, OsrT, IirFilter);

/// BMP390 (or BMP388) driver over a bus interface `B` and a delay provider `D`.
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
    doc = "for ~15 ms across power-up and the soft reset,",
    doc = "and on an executor that is a busy-wait with every other task starved."
)]
pub struct Bmp390<B, D> {
    bus: B,
    delay: D,
    calib: Calib,
    /// The settings the last successful `read_forced` wrote, while the chip
    /// still holds them in sleep; `None` after construction, a failed read,
    /// `start_normal`, `start_fifo`, `read_temperature` or `soft_reset`.
    forced: Option<ForcedConfig>,
    /// Whether `start_fifo` may have left the FIFO on (`FIFO_CONFIG_1`
    /// written); the next non-FIFO start switches it off.
    fifo_on: bool,
    /// The INT pin setting the next configuration write sends; `None`
    /// (nothing on the pin) after construction and `soft_reset`.
    int: Option<IntConfig>,
    /// The `INT_CTRL` value the chip holds: its reset value after
    /// construction and `soft_reset`, `None` when unknown (a write failed).
    /// A configuration write sends `INT_CTRL` only when it wants another.
    int_ctrl: Option<u8>,
    /// What the pin signals, when the chip holds a latched setting from the
    /// last configuration write; `None` otherwise, which makes the pin reads
    /// return [`Error::InvalidConfig`].
    int_armed: Option<IntArmed>,
    /// The FIFO bits read from `INT_STATUS` (which clears on read) and not
    /// yet taken by `fifo_status`.
    int_status: u8,
}

/// Shows the bus interface only (the I2C address, if any), so it needs no
/// `Debug` on the bus or delay type.
impl<B: core::fmt::Debug, D> core::fmt::Debug for Bmp390<B, D> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Bmp390")
            .field("bus", &self.bus)
            .finish_non_exhaustive()
    }
}

impl<B, D> Bmp390<B, D> {
    /// Sets the INT pin's polarity, drive and mode, or maps nothing to the
    /// pin with `None`.
    ///
    /// Touches neither the bus nor the chip: the next call that writes the
    /// configuration ([`start_normal`](Self::start_normal),
    /// [`start_fifo`](Self::start_fifo),
    /// [`read_temperature`](Self::read_temperature) or
    /// [`read_forced`](Self::read_forced)) writes it, in sleep mode. The
    /// driver picks what the pin signals from the mode: data-ready in normal
    /// mode and for one-shot conversions; FIFO full, and the watermark when
    /// it isn't 0, in FIFO mode.
    ///
    /// [`read_normal_irq`](Self::read_normal_irq) and
    /// [`read_fifo_irq`](Self::read_fifo_irq) need an [`IntMode::Latched`]
    /// setting written by a start call since.
    /// [`soft_reset`](Self::soft_reset) forgets the setting.
    pub fn set_interrupt(&mut self, int: Option<IntConfig>) {
        self.int = int;
        self.int_armed = None;
        self.forced = None;
    }

    /// The pin's active level for a pin read that needs the pin to signal
    /// `want`; [`Error::InvalidConfig`] if the chip holds no latched setting
    /// with those sources.
    fn armed_active_high<E>(&self, want: IntArmed) -> Result<bool, Error<E>> {
        match self.int {
            Some(c) if self.int_armed == Some(want) => Ok(c.polarity == IntPolarity::ActiveHigh),
            _ => Err(Error::InvalidConfig),
        }
    }

    /// Keeps the FIFO bits of an `INT_STATUS` read for `fifo_status`.
    fn keep_int_status(&mut self, bits: u8) {
        self.int_status |= bits & INT_STATUS_FIFO;
    }

    /// Takes the FIFO flags kept from `INT_STATUS` reads, leaving them clear.
    fn take_fifo_status(&mut self) -> FifoStatus {
        let bits = core::mem::take(&mut self.int_status);
        FifoStatus {
            watermark: bits & INT_STATUS_FWM != 0,
            full: bits & INT_STATUS_FFULL != 0,
        }
    }
}

impl<I2C, D> Bmp390<I2cInterface<I2C>, D> {
    /// Consumes the driver and returns the I2C bus and the delay provider.
    ///
    /// Touches neither the bus nor the chip: the sensor stays in whatever
    /// mode it is in. Call `sleep` first to leave it in low power.
    pub fn release(self) -> (I2C, D) {
        (self.bus.release(), self.delay)
    }
}

impl<SPI, D> Bmp390<SpiInterface<SPI>, D> {
    /// Consumes the driver and returns the SPI device and the delay provider.
    ///
    /// Touches neither the bus nor the chip: the sensor stays in whatever
    /// mode it is in. Call `sleep` first to leave it in low power.
    pub fn release(self) -> (SPI, D) {
        (self.bus.release(), self.delay)
    }
}

/// Parse the 6-byte data burst from REG_DATA into `(raw_t, raw_p)`.
///
/// Byte order: pressure XLSB/LSB/MSB then temperature XLSB/LSB/MSB.
fn parse_data(buf: &[u8; 6]) -> (u32, u32) {
    let raw_p = buf[0] as u32 | (buf[1] as u32) << 8 | (buf[2] as u32) << 16;
    let raw_t = buf[3] as u32 | (buf[4] as u32) << 8 | (buf[5] as u32) << 16;
    (raw_t, raw_p)
}

/// The raw temperature in a 3-byte burst from `REG_TEMP_DATA`, LSB first.
fn parse_temp(buf: &[u8; 3]) -> u32 {
    buf[0] as u32 | (buf[1] as u32) << 8 | (buf[2] as u32) << 16
}

/// Tests for the BMP390 data and FIFO parsing and the register encodings.
/// The compensation tests are in `comp_float`; the end-to-end vector (trim
/// and raw bytes through `new` + `read_forced`, checked against the
/// datasheet's formulas) is in `tests/io/bmp390.rs`.
#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_unpacks_24bit_little_endian() {
        // Bytes 0-2 = pressure, 3-5 = temperature, each LSB first.
        let buf = [0x40, 0xE2, 0x01, 0x80, 0x96, 0x02]; // p = 0x01E240, t = 0x029680
        let (raw_t, raw_p) = parse_data(&buf);
        assert_eq!(raw_p, 0x01_E240);
        assert_eq!(raw_t, 0x02_9680);
    }

    /// Every `Odr`, fastest first.
    const ODRS: [Odr; 18] = [
        Odr::Hz200,
        Odr::Hz100,
        Odr::Hz50,
        Odr::Hz25,
        Odr::Hz12_5,
        Odr::Hz6_25,
        Odr::Hz3_1,
        Odr::Hz1_5,
        Odr::Hz0_78,
        Odr::Hz0_39,
        Odr::Hz0_2,
        Odr::Hz0_1,
        Odr::Hz0_05,
        Odr::Hz0_02,
        Odr::Hz0_01,
        Odr::Hz0_006,
        Odr::Hz0_003,
        Odr::Hz0_0015,
    ];

    #[test]
    fn odr_period_doubles_from_5ms() {
        assert_eq!(Odr::Hz200.period_us(), 5_000);
        assert_eq!(Odr::Hz12_5.period_us(), 80_000);
        assert_eq!(Odr::Hz0_0015.period_us(), 655_360_000);
    }

    #[test]
    fn odr_fits_matches_bosch_rule() {
        // (P, T, fastest ODR accepted), from 234 + (392 + 2000·2^osr_p)
        // + (313 + 2000·2^osr_t) < period µs; every faster ODR is rejected,
        // every slower one accepted.
        let cases = [
            (OsrP::X1, OsrT::X1, Odr::Hz200),    // 4 939 µs < 5 000
            (OsrP::X2, OsrT::X1, Odr::Hz100),    // 6 939 µs
            (OsrP::X4, OsrT::X1, Odr::Hz50),     // 10 939 µs
            (OsrP::X8, OsrT::X1, Odr::Hz50),     // 18 939 µs
            (OsrP::X16, OsrT::X2, Odr::Hz25),    // 36 939 µs
            (OsrP::X32, OsrT::X2, Odr::Hz12_5),  // 68 939 µs
            (OsrP::X32, OsrT::X32, Odr::Hz6_25), // 128 939 µs
        ];
        for (p, t, fastest) in cases {
            let first = ODRS.iter().position(|&o| o == fastest).unwrap();
            for (i, &odr) in ODRS.iter().enumerate() {
                assert_eq!(odr_fits(odr, p, t), i >= first, "{p:?} / {t:?} at {odr:?}");
            }
        }
    }

    #[test]
    fn register_bytes_match_the_datasheet_layout() {
        // OSR: osr_t ×2 (001) in 5:3, osr_p ×16 (100) in 2:0.
        assert_eq!(osr_reg(OsrP::X16, OsrT::X2), 0x0C);
        assert_eq!(osr_reg(OsrP::X32, OsrT::X32), 0x2D);
        // CONFIG: iir_filter coefficient 3 (010) in 3:1.
        assert_eq!(config_reg(IirFilter::Coeff3), 0x04);
        assert_eq!(config_reg(IirFilter::Coeff127), 0x0E);
        // PWR_CTRL: press_en | temp_en, mode in 5:4.
        assert_eq!(PWR_CTRL_SLEEP, 0x03);
        assert_eq!(PWR_CTRL_FORCED, 0x13);
        assert_eq!(PWR_CTRL_NORMAL, 0x33);
    }

    #[test]
    fn data_ready_needs_both_bits() {
        // STATUS: drdy_press bit 5, drdy_temp bit 6; cmd_rdy (bit 4) ignored.
        assert!(data_ready(0x60));
        assert!(data_ready(0x70));
        assert!(!data_ready(0x20));
        assert!(!data_ready(0x40));
        assert!(!data_ready(0x10));
    }

    #[test]
    fn temp_ready_needs_only_drdy_temp() {
        assert!(temp_ready(0x40));
        assert!(temp_ready(0x60));
        assert!(!temp_ready(0x20));
        assert!(!temp_ready(0x10));
    }

    #[test]
    fn temperature_only_bytes_and_wait() {
        // PWR_CTRL: temp_en (bit 1), press_en clear, forced (01 in 5:4).
        assert_eq!(PWR_CTRL_FORCED_TEMP, 0x12);
        // 234 + 163 + 2020·2^osr_t µs → ms, + 2.
        assert_eq!(OsrT::X1.temp_conversion_ms(), 4); // 2 417 µs
        assert_eq!(OsrT::X2.temp_conversion_ms(), 6); // 4 437 µs
        assert_eq!(OsrT::X32.temp_conversion_ms(), 67); // 65 037 µs
        assert_eq!(parse_temp(&[0x80, 0x96, 0x02]), 0x02_9680);
        // The temperature half of the data burst is the temperature-only read.
        let buf = [0x40, 0xE2, 0x01, 0x80, 0x96, 0x02];
        assert_eq!(parse_data(&buf).0, parse_temp(&[0x80, 0x96, 0x02]));
    }

    #[test]
    fn conf_err_is_bit_2() {
        assert!(conf_err(0x04));
        assert!(conf_err(0x07));
        // fatal_err (bit 0) and cmd_err (bit 1) alone are not conf_err.
        assert!(!conf_err(0x03));
    }

    #[test]
    fn measurement_parses_then_compensates() {
        // `DATA` holds the test vector's raw pressure, then raw temperature.
        const DATA: [u8; 6] = [0xCD, 0x29, 0x63, 0xB2, 0xAA, 0x7E];
        let calib = Calib::from_raw(&test_vector::TRIM);
        let m = calib.measurement(&DATA);
        let want = calib.compensate(test_vector::RAW_T, test_vector::RAW_P);
        assert_eq!((m.temperature, m.pressure), want);
    }

    #[test]
    fn preset_maps_each_quality_level() {
        use IirFilter as F;
        assert_eq!(preset(SampleSettings::Fast), (OsrP::X1, OsrT::X1, F::Off));
        assert_eq!(
            preset(SampleSettings::Balanced),
            (OsrP::X4, OsrT::X1, F::Coeff3)
        );
        assert_eq!(
            preset(SampleSettings::HighRes),
            (OsrP::X16, OsrT::X2, F::Coeff31)
        );
        assert_eq!(
            preset(SampleSettings::UltraHighRes),
            (OsrP::X32, OsrT::X4, F::Coeff127)
        );
    }

    /// A pressure + temperature FIFO frame for `raw_t` / `raw_p`.
    fn frame(raw_t: u32, raw_p: u32) -> [u8; 7] {
        let [t0, t1, t2, _] = raw_t.to_le_bytes();
        let [p0, p1, p2, _] = raw_p.to_le_bytes();
        [0x94, t0, t1, t2, p0, p1, p2]
    }

    /// Parses `raw` into the first `room` slots of an 8-slot buffer, with raw
    /// samples passed through as `(temperature, pressure)`, returning the
    /// pairs stored.
    fn parse(raw: &[u8], room: usize) -> Vec<(f32, f32)> {
        let mut out = [Measurement::default(); 8];
        let n = parse_fifo(raw, &mut out[..room], |t, p| Measurement {
            temperature: t as f32,
            pressure: p as f32,
        });
        out[..n]
            .iter()
            .map(|m| (m.temperature, m.pressure))
            .collect()
    }

    #[test]
    fn fifo_register_bytes_match_the_datasheet_layout() {
        // FIFO_CONFIG_1: fifo_mode (0), fifo_press_en (3), fifo_temp_en (4);
        // fifo_stop_on_full (1) for stop-on-full.
        assert_eq!(fifo_config_1(FifoMode::Streaming), 0x19);
        assert_eq!(fifo_config_1(FifoMode::StopOnFull), 0x1B);
        assert_eq!(FIFO_CONFIG_1_OFF, 0x02);
        // FIFO_CONFIG_2: fifo_subsampling in 2:0, data_select 01 (filtered)
        // in 4:3 with the IIR filter on.
        assert_eq!(fifo_config_2(FifoSubsampling::None, IirFilter::Off), 0x00);
        assert_eq!(fifo_config_2(FifoSubsampling::X4, IirFilter::Off), 0x02);
        assert_eq!(
            fifo_config_2(FifoSubsampling::X128, IirFilter::Coeff3),
            0x0F
        );
        assert_eq!(
            fifo_config_2(FifoSubsampling::None, IirFilter::Coeff1),
            0x08
        );
        assert_eq!(CMD_FIFO_FLUSH, 0xB0);
    }

    #[test]
    fn fifo_config_defaults_to_streaming_without_subsampling() {
        let c = FifoConfig::default();
        assert_eq!(c.mode, FifoMode::Streaming);
        assert_eq!(c.subsampling, FifoSubsampling::None);
        assert_eq!(c.watermark, 0);
    }

    #[test]
    fn fifo_watermark_is_frames_times_7_in_9_bits() {
        assert_eq!(fifo_watermark_bytes(0), [0x00, 0x00]);
        assert_eq!(fifo_watermark_bytes(1), [0x07, 0x00]);
        assert_eq!(fifo_watermark_bytes(36), [0xFC, 0x00]); // 252
        assert_eq!(fifo_watermark_bytes(37), [0x03, 0x01]); // 259
        assert_eq!(fifo_watermark_bytes(40), [0x18, 0x01]); // 280
        assert_eq!(fifo_watermark_bytes(FIFO_WATERMARK_MAX), [0xF8, 0x01]); // 504, full
    }

    #[test]
    fn int_status_bits() {
        // INT_STATUS: fwm_int bit 0, ffull_int bit 1, drdy bit 3.
        assert_eq!(INT_STATUS_FWM, 0x01);
        assert_eq!(INT_STATUS_FFULL, 0x02);
        assert_eq!(INT_STATUS_DRDY, 0x08);
    }

    #[test]
    fn int_ctrl_encodes_the_pin_setting_and_sources() {
        // No interrupt: the reset value (int_level), or in FIFO mode
        // int_latch | int_level with nothing mapped.
        assert_eq!(int_ctrl(None, None), 0x02);
        assert_eq!(int_ctrl(None, Some(0)), 0x06);
        assert_eq!(int_ctrl(None, Some(40)), 0x06);
        // Default setting: int_latch (2) | int_level (1), plus drdy_en (6),
        // or ffull_en (4) and fwtm_en (3) with a watermark.
        let d = Some(IntConfig::default());
        assert_eq!(int_ctrl(d, None), 0x46);
        assert_eq!(int_ctrl(d, Some(0)), 0x16);
        assert_eq!(int_ctrl(d, Some(12)), 0x1E);
        let c = |polarity, drive, mode| {
            int_ctrl(
                Some(IntConfig {
                    polarity,
                    drive,
                    mode,
                }),
                None,
            )
        };
        use {IntDrive as D, IntMode as M, IntPolarity as P};
        assert_eq!(c(P::ActiveLow, D::PushPull, M::Latched), 0x44);
        assert_eq!(c(P::ActiveHigh, D::OpenDrain, M::Latched), 0x47);
        assert_eq!(c(P::ActiveHigh, D::PushPull, M::NonLatched), 0x42);
        assert_eq!(c(P::ActiveLow, D::OpenDrain, M::NonLatched), 0x41);
    }

    #[test]
    fn fifo_length_is_9_bits_lsb_first() {
        assert_eq!(fifo_length(&[0x07, 0x00]), 7);
        assert_eq!(fifo_length(&[0xF8, 0x01]), 504);
        // Bits 7:1 of FIFO_LENGTH_1 are reserved.
        assert_eq!(fifo_length(&[0x0E, 0xFE]), 14);
        // 504 bytes (full) is 72 frames; the 9-bit maximum fits 73.
        assert_eq!(504 / FIFO_FRAME_LEN, 72);
        assert_eq!(511 / FIFO_FRAME_LEN, FIFO_MAX_FRAMES);
    }

    #[test]
    fn fifo_frame_is_temperature_first() {
        let f = frame(0x02_9680, 0x01_E240);
        assert_eq!(f, [0x94, 0x80, 0x96, 0x02, 0x40, 0xE2, 0x01]);
        let body: &[u8; 6] = f[1..].try_into().unwrap();
        assert_eq!(parse_fifo_frame(body), (0x02_9680, 0x01_E240));
    }

    #[test]
    fn parse_fifo_reads_each_press_temp_frame() {
        let mut raw = frame(100, 200).to_vec();
        raw.extend(frame(300, 400));
        assert_eq!(parse(&raw, 8), [(100.0, 200.0), (300.0, 400.0)]);
    }

    #[test]
    fn parse_fifo_skips_other_frames() {
        let mut raw = vec![0x48, 0x00]; // configuration change, 1 byte
        raw.extend(frame(1, 2));
        raw.extend([0x44, 0x01]); // configuration error, 1 byte
        raw.extend([0x90, 0xAA, 0xBB, 0xCC]); // temperature only
        raw.extend([0x84, 0xAA, 0xBB, 0xCC]); // pressure only
        raw.extend([0xA0, 0x11, 0x22, 0x33]); // sensor time
        raw.extend(frame(3, 4));
        assert_eq!(parse(&raw, 8), [(1.0, 2.0), (3.0, 4.0)]);
    }

    #[test]
    fn parse_fifo_stops_at_empty_frame() {
        let mut raw = frame(1, 2).to_vec();
        raw.extend([0x80, 0x00]);
        raw.extend(frame(3, 4));
        assert_eq!(parse(&raw, 8), [(1.0, 2.0)]);
    }

    #[test]
    fn parse_fifo_stops_at_unknown_header() {
        let mut raw = frame(1, 2).to_vec();
        raw.push(0x95);
        raw.extend(frame(3, 4));
        assert_eq!(parse(&raw, 8), [(1.0, 2.0)]);
    }

    #[test]
    fn parse_fifo_stops_at_cut_off_frame() {
        let mut raw = frame(1, 2).to_vec();
        raw.extend(&frame(3, 4)[..6]);
        assert_eq!(parse(&raw, 8), [(1.0, 2.0)]);
        // A cut-off control frame too.
        assert_eq!(parse(&[0x48], 8), []);
        assert_eq!(parse(&[], 8), []);
    }

    #[test]
    fn parse_fifo_stops_when_out_is_full() {
        let mut raw = frame(1, 2).to_vec();
        raw.extend(frame(3, 4));
        raw.extend(frame(5, 6));
        assert_eq!(parse(&raw, 2), [(1.0, 2.0), (3.0, 4.0)]);
        assert_eq!(parse(&raw, 0), []);
    }
}

/// The end-to-end vector of `tests/io/bmp390.rs` as raw values, for the
/// compensation unit tests: trim, raw temperature, raw pressure.
#[cfg(test)]
mod test_vector {
    /// The 21 trim bytes at `NVM_PAR_T1`.
    pub const TRIM: [u8; 21] = [
        0x82, 0x6B, 0x22, 0x4B, 0xF9, 0x4D, 0xFB, 0x1B, 0xF4, 0x23, 0x01, 0x3B, 0x62, 0xB1, 0x75,
        0x03, 0xFA, 0x8C, 0x3E, 0x13, 0xC7,
    ];
    /// Raw 24-bit temperature.
    pub const RAW_T: u32 = 8_301_234;
    /// Raw 24-bit pressure.
    pub const RAW_P: u32 = 6_498_765;
}
