//! BMP581 and BMP585 driver: forced (one-shot), normal mode and FIFO
//! batching, polled or waiting on the INT pin, FIFO watermark and status,
//! polled out-of-range detection and deep standby; no NVM access.
//!
//! The BMP585 (chip ID `0x51`) shares the BMP581's register map and
//! hardware-compensated output format, so [`Bmp581`] drives both; Bosch's
//! BMP5 SensorAPI accepts the two IDs and treats them alike.
//!
//! The driver runs over I2C ([`Bmp581::new`]) or 4-wire SPI
//! ([`Bmp581::new_spi`]). The chip comes up in I2C/I3C mode after power-up
//! and after every soft reset, and its first SPI access only switches the
//! interface, so the SPI constructor discards one read after the reset.
//!
//! The INT pin is off until [`Bmp581::set_interrupt`] stores a setting; the
//! next start call writes it, and [`Bmp581::read_normal_irq`] /
//! [`Bmp581::read_fifo_irq`] then wait on the pin instead of polling the bus.
//! The driver picks what the pin signals from the mode: data-ready in normal
//! mode, FIFO full and the watermark in FIFO mode.
//!
//! # Timing
//!
//! A forced conversion waits the datasheet's typical pressure and
//! temperature conversion times for the oversampling, summed, plus 5 %,
//! rounded up to a ms (pressure ×1 … ×128: 1.0, 1.7, 2.9, 5.4, 10.4, 20.4,
//! 40.4, 80.4 ms; temperature: 1.0, 1.1, 1.5, 2.1, 3.3, 5.8, 10.8, 20.8 ms);
//! then data-ready is checked up to 10 times, 1 ms apart, before
//! [`Error::Timeout`]. A call that writes the configuration goes to standby
//! first, a 3 ms wait.
//!
//! | Call | Waits |
//! |------|-------|
//! | `new`, `new_spi` | 22 ms: 20 ms power-up, 2 ms after the soft reset |
//! | `soft_reset` | 2 ms |
//! | `read_forced`, `get_measurement` | the conversion wait, then up to 10 checks: e.g. 12 ms at P ×16 / T ×1, 87 ms at P ×128 / T ×8; plus 3 ms when it writes the configuration (the first call, new settings, or after another call reconfigured the chip) |
//! | `read_temperature` | 3 ms standby, then the temperature conversion time plus 5 % (2 ms at ×1), then up to 10 checks |
//! | `start_normal`, `start_fifo` | 6 ms: 3 ms standby, 3 ms start-up before `OSR_EFF` is read |
//! | `sleep`, `deep_standby` | 3 ms |
//! | `read_normal(timeout_ms)` | data-ready checked at once, then after each 1 ms wait, up to `timeout_ms` waits |
//! | `read_normal_irq`, `read_fifo_irq` | until the INT pin is active, up to `timeout_ms`: blocking, the level checked at once and after each 1 ms wait; async, one pin wait raced against a `timeout_ms` delay |
//! | `out_of_range`, `fifo_count`, `read_fifo`, `fifo_status`, `set_interrupt`, `set_out_of_range`, `release` | none |
//!
//! Over SPI, a write of the INT pin setting adds 1 µs of chip-select idle
//! time.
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

const REG_CHIP_ID: u8 = 0x01;
const REG_INT_CONFIG: u8 = 0x14;
const REG_INT_SOURCE: u8 = 0x15;
const REG_FIFO_CONFIG: u8 = 0x16;
const REG_FIFO_COUNT: u8 = 0x17;
const REG_FIFO_SEL: u8 = 0x18;
const REG_FIFO_DATA: u8 = 0x29;
const REG_INT_STATUS: u8 = 0x27;
const REG_STATUS: u8 = 0x28;
const REG_DSP_CONFIG: u8 = 0x30;
const REG_DSP_IIR: u8 = 0x31;
const REG_OOR_THR_P_LSB: u8 = 0x32;
const REG_OOR_THR_P_MSB: u8 = 0x33;
const REG_OOR_RANGE: u8 = 0x34;
const REG_OOR_CONFIG: u8 = 0x35;
const REG_OSR: u8 = 0x36;
const REG_ODR: u8 = 0x37;
const REG_OSR_EFF: u8 = 0x38;
const REG_DATA: u8 = 0x1D;
const REG_CMD: u8 = 0x7E;

/// The value a BMP581 reports in `CHIP_ID`.
const CHIP_ID_BMP581: u8 = 0x50;
/// The value a BMP585 reports in `CHIP_ID`.
const CHIP_ID_BMP585: u8 = 0x51;

/// Whether `id` is the `CHIP_ID` of a chip this driver supports.
fn is_supported_chip(id: u8) -> bool {
    matches!(id, CHIP_ID_BMP581 | CHIP_ID_BMP585)
}

/// `OSR_EFF` bit 7, `odr_is_valid`: the conversion at the configured
/// oversampling fits in the normal-mode ODR period.
const OSR_EFF_ODR_IS_VALID: u8 = 1 << 7;

/// `STATUS` bit 1, `status_nvm_rdy`: the NVM is ready.
const STATUS_NVM_RDY: u8 = 1 << 1;
/// `STATUS` bit 2, `status_nvm_err`: the NVM reported an error.
const STATUS_NVM_ERR: u8 = 1 << 2;

/// `INT_STATUS` bit 0, `drdy_data_reg`: new data in the data registers.
/// Clears on read.
const INT_STATUS_DRDY: u8 = 1 << 0;
/// `INT_STATUS` bit 1, `fifo_full`: the FIFO is full. Clears on read once
/// the FIFO is below full.
const INT_STATUS_FIFO_FULL: u8 = 1 << 1;
/// `INT_STATUS` bit 2, `fifo_ths`: the FIFO reached its threshold. Clears on
/// read once the FIFO is below it.
const INT_STATUS_FIFO_THS: u8 = 1 << 2;
/// `INT_STATUS` bit 3, `oor_p`: pressure out of range. Clears on read.
const INT_STATUS_OOR_P: u8 = 1 << 3;
/// `INT_SOURCE` bit 0, `drdy_data_reg_en`: raise `INT_STATUS_DRDY`.
const INT_SOURCE_DRDY_EN: u8 = 1 << 0;
/// `INT_SOURCE` bit 1, `fifo_full_en`: raise `INT_STATUS_FIFO_FULL`.
const INT_SOURCE_FIFO_FULL_EN: u8 = 1 << 1;
/// `INT_SOURCE` bit 2, `fifo_ths_en`: raise `INT_STATUS_FIFO_THS`.
const INT_SOURCE_FIFO_THS_EN: u8 = 1 << 2;
/// `INT_SOURCE` bit 3, `oor_p_en`: raise `INT_STATUS_OOR_P`.
const INT_SOURCE_OOR_P_EN: u8 = 1 << 3;
/// `INT_SOURCE` with every source off: required before `INT_CONFIG` changes.
const INT_SOURCE_NONE: u8 = 0x00;

/// `INT_CONFIG` at reset: `pad_int_drv` = 3 (bits 7:4), `int_od` (bit 2,
/// open-drain), `int_mode` (bit 0, latched), `int_en` (bit 3) clear: the pin
/// is off.
const INT_CONFIG_RESET: u8 = 0x35;
/// `INT_CONFIG.pad_int_drv` (bits 7:4) at its reset value.
const INT_CONFIG_PAD_DRV: u8 = 0x30;
/// `INT_CONFIG` bit 3, `int_en`: drive the INT pin.
const INT_CONFIG_INT_EN: u8 = 1 << 3;
/// `INT_CONFIG` bit 2, `int_od`: open-drain output.
const INT_CONFIG_OD: u8 = 1 << 2;
/// `INT_CONFIG` bit 1, `int_pol`: active high.
const INT_CONFIG_POL_HIGH: u8 = 1 << 1;
/// `INT_CONFIG` bit 0, `int_mode`: latched.
const INT_CONFIG_LATCHED: u8 = 1 << 0;
/// CSB idle time after an `INT_CONFIG` write over SPI, before the next read
/// (BST-BMP581-DS004 §5.5.4), in µs.
const INT_CONFIG_SPI_IDLE_US: u32 = 1;

/// `OSR_CONFIG` bit 6, `press_en`: measure pressure as well as temperature.
const OSR_PRESS_EN: u8 = 1 << 6;

/// `ODR_CONFIG.pwr_mode` (bits 1:0): standby.
const PWR_MODE_STANDBY: u8 = 0b00;
/// `ODR_CONFIG.pwr_mode`: normal (continuous at the ODR).
const PWR_MODE_NORMAL: u8 = 0b01;
/// `ODR_CONFIG.pwr_mode`: forced (one conversion, then back to standby).
const PWR_MODE_FORCED: u8 = 0b10;

/// `FIFO_SEL.fifo_frame_sel` (bits 1:0): pressure and temperature frames.
const FIFO_FRAME_SEL_PRESS_TEMP: u8 = 0b11;
/// `FIFO_SEL` with the FIFO disabled (`fifo_frame_sel` = 0).
const FIFO_SEL_DISABLED: u8 = 0x00;
/// `DSP_IIR` with both the pressure and temperature IIR bypassed.
const DSP_IIR_BYPASS: u8 = 0x00;
/// `FIFO_COUNT.fifo_count` (bits 5:0).
const FIFO_COUNT_MASK: u8 = 0x3F;

/// `CMD` value that triggers a soft reset.
const CMD_SOFT_RESET: u8 = 0xB6;
/// Dummy bytes between the SPI control byte and read data: none
/// (BST-BMP581-DS004 §5.5).
const SPI_READ_DUMMY_BYTES: usize = 0;
/// Wait before the first access, for a chip that has only just powered up.
const POWERUP_MS: u32 = 20;
/// Wait after the soft reset before the chip is accessed again (Bosch's
/// reference driver waits 2 ms).
const SOFT_RESET_MS: u32 = 2;
/// Wait after entering standby, before the next mode change (Bosch's
/// reference driver waits 2.5 ms).
const STANDBY_MS: u32 = 3;
/// Wait after entering normal mode before `OSR_EFF` is read (t_startup).
const NORMAL_STARTUP_MS: u32 = 3;
/// Data-ready checks after a forced conversion's worst-case time, 1 ms apart.
const FORCED_POLLS: u32 = 10;

/// Whether `STATUS` says the NVM is ready and reported no error.
fn nvm_ok(status: u8) -> bool {
    status & STATUS_NVM_RDY != 0 && status & STATUS_NVM_ERR == 0
}

/// `INT_SOURCE` for the mode: outside FIFO mode (`fifo` `None`), data-ready.
/// In FIFO mode (`fifo` the watermark), FIFO full, plus the threshold when
/// the watermark isn't 0, plus data-ready unless an interrupt is set (`pin`):
/// with the pin on, it would drown the FIFO interrupts. Out-of-range is added
/// with `oor`, a window stored.
///
/// On this chip a source enable also gates its `INT_STATUS` bit, so the FIFO
/// sources are on in FIFO mode with the pin off too, for `fifo_status`.
fn int_source(oor: bool, fifo: Option<u8>, pin: bool) -> u8 {
    let mut v = match fifo {
        None => INT_SOURCE_DRDY_EN,
        Some(watermark) => {
            let mut v = INT_SOURCE_FIFO_FULL_EN;
            if watermark != 0 {
                v |= INT_SOURCE_FIFO_THS_EN;
            }
            if !pin {
                v |= INT_SOURCE_DRDY_EN;
            }
            v
        }
    };
    if oor {
        v |= INT_SOURCE_OOR_P_EN;
    }
    v
}

/// `INT_CONFIG` for `int`: the reset value (pin off) for `None`; otherwise
/// `int_en` with the setting's drive, polarity and mode, `pad_int_drv` kept
/// at its reset value.
fn int_config(int: Option<IntConfig>) -> u8 {
    let Some(c) = int else {
        return INT_CONFIG_RESET;
    };
    let mut v = INT_CONFIG_PAD_DRV | INT_CONFIG_INT_EN;
    if c.drive == IntDrive::OpenDrain {
        v |= INT_CONFIG_OD;
    }
    if c.polarity == IntPolarity::ActiveHigh {
        v |= INT_CONFIG_POL_HIGH;
    }
    if c.mode == IntMode::Latched {
        v |= INT_CONFIG_LATCHED;
    }
    v
}

/// Whether `OSR_EFF` has `odr_is_valid` set.
fn odr_is_valid(osr_eff: u8) -> bool {
    osr_eff & OSR_EFF_ODR_IS_VALID != 0
}

// ---------------------------------------------------------------------------
// ODR values (bits [6:2] of ODR_CONFIG)
// ---------------------------------------------------------------------------

/// Output data rate in normal mode: the datasheet's 32 values, each
/// discriminant the `ODR_CONFIG.odr` field value. Whether a rate fits the
/// oversampling is the chip's call ([`Error::InvalidConfig`] from the start
/// calls).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum Odr {
    /// 240 Hz.
    Hz240 = 0x00,
    /// 218.5 Hz.
    Hz218_5 = 0x01,
    /// 199.1 Hz.
    Hz199_1 = 0x02,
    /// 179.2 Hz.
    Hz179_2 = 0x03,
    /// 160 Hz.
    Hz160 = 0x04,
    /// 149.3 Hz.
    Hz149_3 = 0x05,
    /// 140 Hz.
    Hz140 = 0x06,
    /// 129.8 Hz.
    Hz129_8 = 0x07,
    /// 120 Hz.
    Hz120 = 0x08,
    /// 110.1 Hz.
    Hz110_1 = 0x09,
    /// 100.2 Hz.
    Hz100_2 = 0x0A,
    /// 89.6 Hz.
    Hz89_6 = 0x0B,
    /// 80 Hz.
    Hz80 = 0x0C,
    /// 70 Hz.
    Hz70 = 0x0D,
    /// 60 Hz.
    Hz60 = 0x0E,
    /// 50 Hz.
    Hz50 = 0x0F,
    /// 45 Hz.
    Hz45 = 0x10,
    /// 40 Hz.
    Hz40 = 0x11,
    /// 35 Hz.
    Hz35 = 0x12,
    /// 30 Hz.
    Hz30 = 0x13,
    /// 25 Hz.
    Hz25 = 0x14,
    /// 20 Hz.
    Hz20 = 0x15,
    /// 15 Hz.
    Hz15 = 0x16,
    /// 10 Hz.
    Hz10 = 0x17,
    /// 5 Hz.
    Hz5 = 0x18,
    /// 4 Hz.
    Hz4 = 0x19,
    /// 3 Hz.
    Hz3 = 0x1A,
    /// 2 Hz.
    Hz2 = 0x1B,
    /// 1 Hz.
    Hz1 = 0x1C,
    /// 0.5 Hz.
    Hz0_5 = 0x1D,
    /// 0.25 Hz.
    Hz0_25 = 0x1E,
    /// 0.125 Hz.
    Hz0_125 = 0x1F,
}

// ---------------------------------------------------------------------------
// Oversampling (OSR_CONFIG: osr_p bits [5:3], osr_t bits [2:0])
// ---------------------------------------------------------------------------

/// Pressure oversampling.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum OsrP {
    /// ×1 oversampling: lowest power, about 0.78 Pa RMS noise.
    X1 = 0,
    /// ×2 oversampling.
    X2 = 1,
    /// ×4 oversampling: the datasheet's standard setting.
    X4 = 2,
    /// ×8 oversampling.
    X8 = 3,
    /// ×16 oversampling: the datasheet's high-resolution setting.
    X16 = 4,
    /// ×32 oversampling.
    X32 = 5,
    /// ×64 oversampling.
    X64 = 6,
    /// ×128 oversampling: highest resolution, about 0.08 Pa RMS noise.
    X128 = 7,
}

impl OsrP {
    /// Typical pressure conversion time in tenths of a ms (datasheet table
    /// "Pressure conversion time").
    fn conversion_tenths_ms(self) -> u32 {
        match self {
            OsrP::X1 => 10,
            OsrP::X2 => 17,
            OsrP::X4 => 29,
            OsrP::X8 => 54,
            OsrP::X16 => 104,
            OsrP::X32 => 204,
            OsrP::X64 => 404,
            OsrP::X128 => 804,
        }
    }

    /// Wait after triggering a forced conversion at `self` / `osr_t`, before
    /// data-ready is first checked: the two conversion times summed, plus
    /// the datasheet's 5 % tolerance, rounded up to a ms.
    fn forced_wait_ms(self, osr_t: OsrT) -> u32 {
        with_tolerance_ms(self.conversion_tenths_ms() + osr_t.conversion_tenths_ms())
    }
}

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
    /// ×64 oversampling.
    X64 = 6,
    /// ×128 oversampling.
    X128 = 7,
}

impl OsrT {
    /// Typical temperature conversion time in tenths of a ms (datasheet table
    /// "Temperature conversion time").
    fn conversion_tenths_ms(self) -> u32 {
        match self {
            OsrT::X1 => 10,
            OsrT::X2 => 11,
            OsrT::X4 => 15,
            OsrT::X8 => 21,
            OsrT::X16 => 33,
            OsrT::X32 => 58,
            OsrT::X64 => 108,
            OsrT::X128 => 208,
        }
    }

    /// Wait after triggering a temperature-only forced conversion, before
    /// data-ready is first checked: the temperature conversion time plus 5 %,
    /// rounded up to a ms.
    fn temp_wait_ms(self) -> u32 {
        with_tolerance_ms(self.conversion_tenths_ms())
    }
}

/// `tenths` of a ms plus 5 %, rounded up to a whole ms.
fn with_tolerance_ms(tenths: u32) -> u32 {
    (tenths * 105).div_ceil(1000)
}

// ---------------------------------------------------------------------------
// IIR filter coefficient (DSP_IIR: set_iir_p bits [5:3], set_iir_t bits [2:0])
//
// Variant numeric value is the register field value (0..=7); the variant
// *name* reflects the actual coefficient (datasheet table: the same
// progression as the BMP390, unlike the BMP280's 2, 4, 8, 16).
// ---------------------------------------------------------------------------

/// IIR filter coefficient, for pressure or temperature (normal and FIFO
/// modes only).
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

/// 7-bit I2C address with the SDO pin tied to GND, `0x46`.
pub const ADDR_SDO_LOW: u8 = 0x46;
/// 7-bit I2C address with the SDO pin tied to VDDIO, `0x47`.
pub const ADDR_SDO_HIGH: u8 = 0x47;

// ---------------------------------------------------------------------------
// FIFO configuration
// ---------------------------------------------------------------------------

/// Behavior when the FIFO fills up (FIFO_CONFIG bit 5, `fifo_mode`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum FifoMode {
    /// Keep sampling, overwriting the oldest frame when full.
    #[default]
    Streaming = 0,
    /// Stop accepting new frames once full; the oldest data is preserved.
    StopOnFull = 1,
}

/// FIFO input decimation (FIFO_SEL bits `[4:2]`, `fifo_dec_sel`).
///
/// Stores only every Nth sample, stretching a fixed-depth FIFO across a longer
/// time span without lowering the underlying ODR.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum FifoDecimation {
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
/// streaming with no decimation and no watermark. Take the default and set
/// the fields you want: the struct is `#[non_exhaustive]`, so a field added
/// later breaks no caller.
///
/// ```
/// # use bmp_drivers::bmp581::FifoConfig;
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
    pub decimation: FifoDecimation,
    /// Frames in the FIFO that raise the watermark flag (and, with an
    /// interrupt set, the INT pin); 0 for none. At most
    /// [`FIFO_WATERMARK_MAX`].
    pub watermark: u8,
}

/// The largest [`FifoConfig::watermark`]: one frame short of the
/// [`FIFO_MAX_FRAMES`] the FIFO holds (`FIFO_CONFIG.fifo_threshold` with
/// pressure + temperature frames).
pub const FIFO_WATERMARK_MAX: u8 = 15;

/// FIFO flags since they were last taken
/// ([`fifo_status`](Bmp581::fifo_status)).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct FifoStatus {
    /// The fill level reached [`FifoConfig::watermark`].
    pub watermark: bool,
    /// The FIFO filled up: frames were dropped ([`FifoMode::StopOnFull`])
    /// or overwritten ([`FifoMode::Streaming`]).
    pub full: bool,
}

// ---------------------------------------------------------------------------
// INT pin configuration (INT_CONFIG)
// ---------------------------------------------------------------------------

/// Level of the INT pin while an interrupt is active (`INT_CONFIG.int_pol`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum IntPolarity {
    /// Low while an interrupt is active.
    ActiveLow,
    /// High while an interrupt is active.
    #[default]
    ActiveHigh,
}

/// Output stage of the INT pin (`INT_CONFIG.int_od`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum IntDrive {
    /// Drives the pin both high and low.
    #[default]
    PushPull,
    /// Needs a pull-up.
    OpenDrain,
}

/// When the INT pin releases (`INT_CONFIG.int_mode`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum IntMode {
    /// Active until the driver reads `INT_STATUS` (data-ready), or until the
    /// FIFO is read below the level (FIFO interrupts). What
    /// [`read_normal_irq`](Bmp581::read_normal_irq) and
    /// [`read_fifo_irq`](Bmp581::read_fifo_irq) need.
    #[default]
    Latched,
    /// One pulse of about 100 µs per event, for an application that catches
    /// the edge itself; the driver's pin reads refuse it.
    Pulsed,
}

/// INT pin settings for [`set_interrupt`](Bmp581::set_interrupt). The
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
    /// When the pin releases: latched or pulsed.
    pub mode: IntMode,
}

/// Compile-time check that code outside the crate can't build `FifoConfig`
/// or `IntConfig` with a struct expression, `..Default::default()` included;
/// the first block is the control that setting fields on a default compiles.
///
/// ```
/// use bmp_drivers::bmp581::{FifoConfig, IntConfig, IntDrive};
/// let mut fifo = FifoConfig::default();
/// fifo.watermark = 12;
/// let mut int = IntConfig::default();
/// int.drive = IntDrive::OpenDrain;
/// ```
///
/// ```compile_fail,E0639
/// use bmp_drivers::bmp581::FifoConfig;
/// let _ = FifoConfig { watermark: 12, ..Default::default() };
/// ```
///
/// ```compile_fail,E0639
/// use bmp_drivers::bmp581::{IntConfig, IntDrive, IntMode, IntPolarity};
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

/// Maximum frames the FIFO holds in combined pressure+temperature mode
/// (16 × 6-byte frames). Single-quantity FIFO modes are not exposed, since a
/// [`Measurement`] needs both channels.
pub const FIFO_MAX_FRAMES: usize = 16;

/// Byte value marking an empty FIFO slot (`BMP5_FIFO_EMPTY`); every byte of an
/// empty frame reads as this.
const FIFO_EMPTY: u8 = 0x7F;

/// Bytes per FIFO frame in combined pressure+temperature mode.
const FIFO_FRAME_LEN: usize = 6;

/// Parses a burst read of `FIFO_DATA` into `out`, one [`Measurement`] per
/// 6-byte frame, stopping at the first empty frame or when `out` is full.
/// Returns the number of measurements written to the front of `out`.
fn parse_fifo(raw: &[u8], out: &mut [Measurement]) -> usize {
    let (frames, _) = raw.as_chunks::<FIFO_FRAME_LEN>();
    for (i, (frame, slot)) in frames.iter().zip(out.iter_mut()).enumerate() {
        if frame.iter().all(|&b| b == FIFO_EMPTY) {
            return i;
        }
        *slot = parse_data(frame);
    }
    frames.len().min(out.len())
}

/// `ODR_CONFIG` for deep standby: `deep_dis = 0`, ODR = 1 Hz (below the 5 Hz
/// the datasheet requires), `pwr_mode` = standby. Also the register's reset value.
const ODR_DEEP_STANDBY: u8 = ((Odr::Hz1 as u8) << 2) | PWR_MODE_STANDBY;

/// `ODR_CONFIG` for (shallow) standby: `deep_dis = 0`, ODR = 240 Hz (the 0
/// field value), which keeps the part out of deep standby.
const ODR_STANDBY: u8 = ((Odr::Hz240 as u8) << 2) | PWR_MODE_STANDBY;

/// `ODR_CONFIG` that triggers a forced conversion (ODR field unused).
const ODR_FORCED: u8 = ((Odr::Hz240 as u8) << 2) | PWR_MODE_FORCED;

/// `ODR_CONFIG` for normal mode at `odr`: `deep_dis = 0`, `odr` in bits 6:2.
fn odr_config_normal(odr: Odr) -> u8 {
    ((odr as u8 & 0x1F) << 2) | PWR_MODE_NORMAL
}

/// `OSR_CONFIG` for a pressure + temperature conversion: `press_en` set,
/// `osr_p` in bits 5:3, `osr_t` in bits 2:0.
fn osr_config(osr_p: OsrP, osr_t: OsrT) -> u8 {
    OSR_PRESS_EN | osr_config_temp_only(osr_t) | ((osr_p as u8 & 0x07) << 3)
}

/// `OSR_CONFIG` for a temperature-only conversion: `press_en` clear,
/// `osr_t` in bits 2:0 (`osr_p` 0, unused).
fn osr_config_temp_only(osr_t: OsrT) -> u8 {
    osr_t as u8 & 0x07
}

/// `FIFO_SEL` for combined pressure+temperature frames at `decimation`
/// (`fifo_dec_sel` in bits 4:2).
fn fifo_sel(decimation: FifoDecimation) -> u8 {
    ((decimation as u8 & 0x07) << 2) | FIFO_FRAME_SEL_PRESS_TEMP
}

/// The number of frames in a `FIFO_COUNT` value (`fifo_count`, bits 5:0).
fn fifo_count_field(reg: u8) -> u8 {
    reg & FIFO_COUNT_MASK
}

/// How many frames to read in one burst: what the FIFO holds, capped by the
/// room in the caller's buffer and by the FIFO depth.
fn fifo_frames_to_read(available: u8, room: usize) -> usize {
    usize::from(available).min(room).min(FIFO_MAX_FRAMES)
}

/// `FIFO_CONFIG`: `fifo_mode` (bit 5) and `fifo_threshold` (bits 4:0), in
/// frames.
fn fifo_config(fifo: FifoConfig) -> u8 {
    ((fifo.mode as u8 & 0x01) << 5) | (fifo.watermark & 0x1F)
}

/// `DSP_IIR`: `set_iir_p` in bits 5:3, `set_iir_t` in bits 2:0.
fn dsp_iir(iir_p: IirFilter, iir_t: IirFilter) -> u8 {
    ((iir_p as u8 & 0x07) << 3) | (iir_t as u8 & 0x07)
}

/// `DSP_CONFIG` value for the pressure and temperature IIR settings.
///
/// `comp_pt_en` (bits 1:0) is always `0b11`, the reset value: writing 0 there
/// turns compensation off. With a pressure coefficient set, `shdw_sel_iir_p`
/// (bit 5) and `fifo_sel_iir_p` (bit 6) switch the data registers and the
/// FIFO to the filtered pressure; with a temperature coefficient set,
/// `shdw_sel_iir_t` (bit 3) and `fifo_sel_iir_t` (bit 4) do the same for
/// temperature. At reset all four carry the value from before the filter.
/// `iir_flush_forced_en` (bit 2) is never set. With `oor` (an out-of-range
/// setting stored) and a pressure coefficient set, `oor_sel_iir_p` (bit 7)
/// checks the window against the filtered pressure.
fn dsp_config(iir_p: IirFilter, iir_t: IirFilter, oor: bool) -> u8 {
    const COMP_PT_EN: u8 = 0b11;
    const SHDW_SEL_IIR_T: u8 = 1 << 3;
    const FIFO_SEL_IIR_T: u8 = 1 << 4;
    const SHDW_SEL_IIR_P: u8 = 1 << 5;
    const FIFO_SEL_IIR_P: u8 = 1 << 6;
    const OOR_SEL_IIR_P: u8 = 1 << 7;
    let mut v = COMP_PT_EN;
    if iir_p != IirFilter::Off {
        v |= SHDW_SEL_IIR_P | FIFO_SEL_IIR_P;
        if oor {
            v |= OOR_SEL_IIR_P;
        }
    }
    if iir_t != IirFilter::Off {
        v |= SHDW_SEL_IIR_T | FIFO_SEL_IIR_T;
    }
    v
}

// ---------------------------------------------------------------------------
// Out-of-range detection (OOR_THR_P_LSB/MSB, OOR_RANGE, OOR_CONFIG)
// ---------------------------------------------------------------------------

/// How many consecutive pressure samples outside the window it takes to raise
/// the out-of-range flag (`OOR_CONFIG.cnt_lim`, bits 7:6).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum OorCountLimit {
    /// Every sample outside the window.
    #[default]
    X1 = 0,
    /// 3 consecutive samples outside the window.
    X3 = 1,
    /// 7 consecutive samples outside the window.
    X7 = 2,
    /// 15 consecutive samples outside the window.
    X15 = 3,
}

/// The largest out-of-range reference the chip takes: 17 bits, in Pa.
const OOR_REFERENCE_MAX_PA: u32 = (1 << 17) - 1;

/// An out-of-range window for [`Bmp581::set_out_of_range`]: the chip raises a
/// flag once `count_limit` consecutive pressure samples fall outside
/// `reference_pa ± range_pa`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct OutOfRange {
    reference_pa: u32,
    range_pa: u8,
    count_limit: OorCountLimit,
}

impl OutOfRange {
    /// The window `reference_pa ± range_pa`, flagged after `count_limit`
    /// consecutive samples outside it; `None` if `reference_pa` is above
    /// 131 071 (the register holds 17 bits).
    pub const fn new(reference_pa: u32, range_pa: u8, count_limit: OorCountLimit) -> Option<Self> {
        if reference_pa > OOR_REFERENCE_MAX_PA {
            return None;
        }
        Some(Self {
            reference_pa,
            range_pa,
            count_limit,
        })
    }

    /// `OOR_THR_P_LSB`, `OOR_THR_P_MSB`, `OOR_RANGE` and `OOR_CONFIG` (count
    /// limit in bits 7:6, reference bit 16 in bit 0), in register order.
    fn registers(&self) -> [u8; 4] {
        let [lsb, msb, bit16, _] = self.reference_pa.to_le_bytes();
        [
            lsb,
            msb,
            self.range_pa,
            ((self.count_limit as u8 & 0x03) << 6) | (bit16 & 0x01),
        ]
    }
}

/// Pressure and temperature oversampling for each [`SampleSettings`] preset.
/// `UltraHighRes` pairs P ×128 with T ×8, as the datasheet recommends.
/// Presets never set the IIR filter, since one-shot reads are always
/// unfiltered.
fn preset_osr(settings: SampleSettings) -> (OsrP, OsrT) {
    match settings {
        SampleSettings::Fast => (OsrP::X1, OsrT::X1),
        SampleSettings::Balanced => (OsrP::X4, OsrT::X1),
        SampleSettings::HighRes => (OsrP::X16, OsrT::X1),
        SampleSettings::UltraHighRes => (OsrP::X128, OsrT::X8),
    }
}

// ---------------------------------------------------------------------------
// Driver
// ---------------------------------------------------------------------------

/// BMP581 (or BMP585) driver over a bus interface `B` and a delay provider `D`.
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
    doc = "for ~22 ms across power-up and the soft reset,",
    doc = "and on an executor that is a busy-wait with every other task starved."
)]
pub struct Bmp581<B, D> {
    bus: B,
    delay: D,
    /// The oversampling the last successful `read_forced` wrote, while the
    /// chip still holds it in standby; `None` after construction, a failed
    /// read, `start_normal`, `start_fifo`, `read_temperature`,
    /// `deep_standby` or `soft_reset`.
    forced: Option<(OsrP, OsrT)>,
    /// Whether `start_fifo` may have left the FIFO on (`FIFO_SEL` non-zero).
    /// The next `read_forced`, `start_normal` or `read_temperature` switches
    /// it off and clears this; so do `deep_standby` and `soft_reset`.
    fifo_on: bool,
    /// The out-of-range setting the next configuration write sends; `None`
    /// (no detection) after construction and `soft_reset`.
    oor: Option<OutOfRange>,
    /// `INT_STATUS` bits read but not yet taken. The register clears on
    /// read and holds both data-ready and out-of-range, so every read ORs
    /// into this, and each caller takes only its own bit. Cleared by every
    /// configuration write and by the reset; a forced trigger clears
    /// data-ready.
    int_status: u8,
    /// The INT pin setting the next configuration write sends; `None` (pin
    /// off) after construction and `soft_reset`.
    int: Option<IntConfig>,
    /// Whether the chip may not hold `int` yet: set by `set_interrupt` when
    /// the setting changes, cleared once a configuration write has written
    /// `INT_CONFIG`.
    int_dirty: bool,
    /// What the pin signals, when the chip holds a latched setting from the
    /// last configuration write; `None` otherwise, which makes the pin reads
    /// return [`Error::InvalidConfig`].
    int_armed: Option<IntArmed>,
}

/// Shows the bus interface only (the I2C address, if any), so it needs no
/// `Debug` on the bus or delay type.
impl<B: core::fmt::Debug, D> core::fmt::Debug for Bmp581<B, D> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Bmp581")
            .field("bus", &self.bus)
            .finish_non_exhaustive()
    }
}

impl<B, D> Bmp581<B, D> {
    /// Sets the out-of-range window, or turns detection off with `None`.
    ///
    /// Touches neither the bus nor the chip: the next
    /// [`read_forced`](Self::read_forced), [`start_normal`](Self::start_normal)
    /// or [`start_fifo`](Self::start_fifo) writes it with the rest of the
    /// configuration, while the chip is in standby. With a pressure IIR on,
    /// the window is checked against the filtered pressure.
    /// [`read_temperature`](Self::read_temperature) measures no pressure, so
    /// it leaves detection off. Poll the flag with
    /// [`out_of_range`](Self::out_of_range); the INT pin stays off.
    pub fn set_out_of_range(&mut self, oor: Option<OutOfRange>) {
        self.oor = oor;
        self.forced = None;
    }

    /// Sets the INT pin's polarity, drive and mode, or switches the pin off
    /// with `None`.
    ///
    /// Touches neither the bus nor the chip: the next call that writes the
    /// configuration ([`start_normal`](Self::start_normal),
    /// [`start_fifo`](Self::start_fifo),
    /// [`read_temperature`](Self::read_temperature) or
    /// [`read_forced`](Self::read_forced)) writes it, in standby, with every
    /// interrupt source off while it changes. The driver picks what the pin
    /// signals from the mode: data-ready in normal mode and for one-shot
    /// conversions; FIFO full, and the watermark when it isn't 0, in FIFO
    /// mode; plus out-of-range in both when a window is set
    /// ([`set_out_of_range`](Self::set_out_of_range)).
    ///
    /// [`read_normal_irq`](Self::read_normal_irq) and
    /// [`read_fifo_irq`](Self::read_fifo_irq) need a [`IntMode::Latched`]
    /// setting written by a start call since. Leave the pin off (the reset
    /// state) when it is tied to GND (BST-BMP581-DS004 §6.2).
    /// [`soft_reset`](Self::soft_reset) forgets the setting.
    pub fn set_interrupt(&mut self, int: Option<IntConfig>) {
        if int != self.int {
            self.int = int;
            self.int_dirty = true;
        }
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

    /// Takes the FIFO flags from the `int_status` field.
    fn take_fifo_status(&mut self) -> FifoStatus {
        FifoStatus {
            watermark: self.take_int_flag(INT_STATUS_FIFO_THS),
            full: self.take_int_flag(INT_STATUS_FIFO_FULL),
        }
    }

    /// Takes the `INT_STATUS` bit `mask` from the `int_status` field:
    /// whether it was set, leaving it clear.
    fn take_int_flag(&mut self, mask: u8) -> bool {
        let set = self.int_status & mask != 0;
        self.int_status &= !mask;
        set
    }
}

impl<I2C, D> Bmp581<I2cInterface<I2C>, D> {
    /// Consumes the driver and returns the I2C bus and the delay provider.
    ///
    /// Touches neither the bus nor the chip: the sensor stays in whatever
    /// mode it is in (a running normal mode or FIFO keeps running). Call
    /// `sleep` first to leave it in low power.
    pub fn release(self) -> (I2C, D) {
        (self.bus.release(), self.delay)
    }
}

impl<SPI, D> Bmp581<SpiInterface<SPI>, D> {
    /// Consumes the driver and returns the SPI device and the delay provider.
    ///
    /// Touches neither the bus nor the chip: the sensor stays in whatever
    /// mode it is in (a running normal mode or FIFO keeps running). Call
    /// `sleep` first to leave it in low power.
    pub fn release(self) -> (SPI, D) {
        (self.bus.release(), self.delay)
    }
}

/// Parse a 6-byte data burst (or FIFO frame) into a [`Measurement`].
///
/// Layout: bytes 0-2 = temperature (24-bit signed, LSB first),
///         bytes 3-5 = pressure   (24-bit unsigned, LSB first).
///
/// Pressure is read unsigned, as Bosch's driver does: it is never
/// negative, and a sign extension would turn 131 072 Pa and up negative.
fn parse_data(buf: &[u8; 6]) -> Measurement {
    let raw_p = (buf[5] as u32) << 16 | (buf[4] as u32) << 8 | buf[3] as u32;
    Measurement {
        temperature: parse_temp(&[buf[0], buf[1], buf[2]]),
        pressure: raw_p as f32 / 64.0,
    }
}

/// Parse the 3 temperature bytes (24-bit signed, LSB first) into °C.
fn parse_temp(buf: &[u8; 3]) -> f32 {
    let raw_t = (buf[2] as u32) << 16 | (buf[1] as u32) << 8 | buf[0] as u32;
    let temp_raw = if raw_t & 0x800000 != 0 {
        raw_t as i32 - 0x1000000
    } else {
        raw_t as i32
    };
    temp_raw as f32 / 65536.0
}

/// Tests for the BMP581 data parsing and register encoding. The part outputs
/// already-compensated values, so the only math is fixed-point scaling:
/// temperature = raw / 2^16 °C (24-bit two's complement), pressure = raw / 2^6 Pa
/// (24-bit unsigned).
#[cfg(test)]
mod tests {
    use super::*;

    /// Packs a 24-bit value LSB-first (the sensor's register order).
    fn pack24_le(u: u32) -> [u8; 3] {
        [
            (u & 0xFF) as u8,
            ((u >> 8) & 0xFF) as u8,
            ((u >> 16) & 0xFF) as u8,
        ]
    }

    /// Builds the 6-byte burst: bytes 0-2 temperature, 3-5 pressure.
    fn data(temp_raw: i32, press_raw: u32) -> [u8; 6] {
        let mut buf = [0u8; 6];
        buf[0..3].copy_from_slice(&pack24_le(temp_raw as u32));
        buf[3..6].copy_from_slice(&pack24_le(press_raw));
        buf
    }

    #[test]
    fn parse_scales_positive_values() {
        // 25 °C → raw 25 * 65536; 101325 Pa → raw 101325 * 64.
        let m = parse_data(&data(25 * 65536, 101325 * 64));
        assert_eq!(m.temperature, 25.0);
        assert_eq!(m.pressure, 101325.0);
    }

    #[test]
    fn parse_sign_extends_negative_temperature() {
        // -10 °C → raw -10 * 65536, stored as 24-bit two's complement.
        let m = parse_data(&data(-10 * 65536, 90000 * 64));
        assert_eq!(m.temperature, -10.0);
        assert_eq!(m.pressure, 90000.0);
    }

    #[test]
    fn parse_reads_pressure_unsigned() {
        // Bit 23 set: 0x800000 / 64 = 131 072 Pa, not a negative value.
        let m = parse_data(&data(0, 0x80_0000));
        assert_eq!(m.pressure, 131_072.0);
        // Full scale: 0xFFFFFF / 64 = 2^18 - 2^-6 Pa, exact in f32.
        let m = parse_data(&data(0, 0xFF_FFFF));
        assert_eq!(m.pressure, 262_144.0 - 1.0 / 64.0);
    }

    #[test]
    fn status_tests_read_the_datasheet_bits() {
        // STATUS: status_nvm_rdy bit 1, status_nvm_err bit 2.
        assert!(nvm_ok(0x02));
        assert!(nvm_ok(0x03));
        assert!(!nvm_ok(0x00));
        assert!(!nvm_ok(0x06));
        assert!(!nvm_ok(0x04));
        // INT_STATUS: drdy_data_reg bit 0, oor_p bit 3; INT_SOURCE alike.
        assert_eq!(INT_STATUS_DRDY, 0x01);
        assert_eq!(INT_STATUS_OOR_P, 0x08);
        assert_eq!(INT_STATUS_FIFO_FULL, 0x02);
        assert_eq!(INT_STATUS_FIFO_THS, 0x04);
        // Outside FIFO mode: data-ready, with or without the pin.
        assert_eq!(int_source(false, None, false), 0x01);
        assert_eq!(int_source(true, None, false), 0x09);
        assert_eq!(int_source(false, None, true), 0x01);
        assert_eq!(int_source(true, None, true), 0x09);
        // OSR_EFF: odr_is_valid bit 7, effective OSRs in bits 5:0.
        assert!(odr_is_valid(0x80));
        assert!(odr_is_valid(0xBF));
        assert!(!odr_is_valid(0x3F));
    }

    #[test]
    fn int_source_in_fifo_mode() {
        // fifo_full_en (1), fifo_ths_en (2) with a watermark; drdy_data_reg_en
        // (0) only with the pin off; oor_p_en (3) with a window.
        assert_eq!(int_source(false, Some(0), false), 0x03);
        assert_eq!(int_source(false, Some(12), false), 0x07);
        assert_eq!(int_source(false, Some(0), true), 0x02);
        assert_eq!(int_source(false, Some(12), true), 0x06);
        assert_eq!(int_source(true, Some(12), true), 0x0E);
        assert_eq!(int_source(true, Some(0), false), 0x0B);
    }

    #[test]
    fn int_config_encodes_the_pin_setting() {
        // Reset value: pad_int_drv 3, open-drain, latched, int_en clear.
        assert_eq!(int_config(None), 0x35);
        // pad_int_drv 3 | int_en (3) | int_od (2) | int_pol (1) | int_mode (0)
        assert_eq!(int_config(Some(IntConfig::default())), 0x3B);
        let c = |polarity, drive, mode| {
            int_config(Some(IntConfig {
                polarity,
                drive,
                mode,
            }))
        };
        use {IntDrive as D, IntMode as M, IntPolarity as P};
        assert_eq!(c(P::ActiveLow, D::PushPull, M::Latched), 0x39);
        assert_eq!(c(P::ActiveHigh, D::OpenDrain, M::Latched), 0x3F);
        assert_eq!(c(P::ActiveHigh, D::PushPull, M::Pulsed), 0x3A);
        assert_eq!(c(P::ActiveLow, D::OpenDrain, M::Pulsed), 0x3C);
    }

    #[test]
    #[allow(clippy::unusual_byte_groupings)] // grouped by register field
    fn fifo_config_packs_mode_and_threshold() {
        let f = |mode, watermark| {
            fifo_config(FifoConfig {
                mode,
                watermark,
                ..Default::default()
            })
        };
        assert_eq!(f(FifoMode::Streaming, 0), 0b00_0_00000);
        assert_eq!(f(FifoMode::StopOnFull, 0), 0b00_1_00000);
        assert_eq!(f(FifoMode::Streaming, 12), 0b00_0_01100);
        assert_eq!(f(FifoMode::StopOnFull, 15), 0b00_1_01111);
    }

    #[test]
    fn forced_wait_sums_both_conversion_times_plus_5_percent() {
        // At T ×1: (P + 1.0 ms) × 1.05, rounded up.
        let t1 = [
            (OsrP::X1, 3),    // 2.0 → 2.1
            (OsrP::X2, 3),    // 2.7 → 2.835
            (OsrP::X4, 5),    // 3.9 → 4.095
            (OsrP::X8, 7),    // 6.4 → 6.72
            (OsrP::X16, 12),  // 11.4 → 11.97
            (OsrP::X32, 23),  // 21.4 → 22.47
            (OsrP::X64, 44),  // 41.4 → 43.47
            (OsrP::X128, 86), // 81.4 → 85.47
        ];
        for (p, ms) in t1 {
            assert_eq!(p.forced_wait_ms(OsrT::X1), ms, "{p:?}");
        }
        assert_eq!(OsrP::X128.forced_wait_ms(OsrT::X8), 87); // 82.5 → 86.625
        assert_eq!(OsrP::X128.forced_wait_ms(OsrT::X128), 107); // 101.2 → 106.26
        assert_eq!(OsrP::X1.forced_wait_ms(OsrT::X16), 5); // 4.3 → 4.515
    }

    #[test]
    fn temp_wait_is_the_temperature_conversion_time_plus_5_percent() {
        assert_eq!(OsrT::X1.temp_wait_ms(), 2); // 1.0 → 1.05
        assert_eq!(OsrT::X8.temp_wait_ms(), 3); // 2.1 → 2.205
        assert_eq!(OsrT::X32.temp_wait_ms(), 7); // 5.8 → 6.09
        assert_eq!(OsrT::X128.temp_wait_ms(), 22); // 20.8 → 21.84
    }

    #[test]
    #[allow(clippy::unusual_byte_groupings)] // grouped by register field
    fn osr_config_packs_press_en_osr_p_and_osr_t() {
        assert_eq!(osr_config(OsrP::X1, OsrT::X1), 0b0_1_000_000);
        assert_eq!(osr_config(OsrP::X128, OsrT::X8), 0b0_1_111_011);
        assert_eq!(osr_config(OsrP::X4, OsrT::X128), 0b0_1_010_111);
        assert_eq!(osr_config_temp_only(OsrT::X1), 0b0_0_000_000);
        assert_eq!(osr_config_temp_only(OsrT::X16), 0b0_0_000_100);
    }

    #[test]
    #[allow(clippy::unusual_byte_groupings)] // grouped by register field
    fn dsp_iir_puts_pressure_in_bits_5_3_and_temperature_in_2_0() {
        assert_eq!(dsp_iir(IirFilter::Off, IirFilter::Off), 0x00);
        assert_eq!(dsp_iir(IirFilter::Coeff3, IirFilter::Off), 0b00_010_000);
        assert_eq!(dsp_iir(IirFilter::Coeff127, IirFilter::Off), 0b00_111_000);
        assert_eq!(dsp_iir(IirFilter::Off, IirFilter::Coeff7), 0b00_000_011);
        assert_eq!(dsp_iir(IirFilter::Coeff31, IirFilter::Coeff1), 0b00_101_001);
    }

    #[test]
    fn odr_discriminants_are_the_datasheet_field_values() {
        // ODR_CONFIG.odr table, 0x00 to 0x1F.
        let table = [
            Odr::Hz240,
            Odr::Hz218_5,
            Odr::Hz199_1,
            Odr::Hz179_2,
            Odr::Hz160,
            Odr::Hz149_3,
            Odr::Hz140,
            Odr::Hz129_8,
            Odr::Hz120,
            Odr::Hz110_1,
            Odr::Hz100_2,
            Odr::Hz89_6,
            Odr::Hz80,
            Odr::Hz70,
            Odr::Hz60,
            Odr::Hz50,
            Odr::Hz45,
            Odr::Hz40,
            Odr::Hz35,
            Odr::Hz30,
            Odr::Hz25,
            Odr::Hz20,
            Odr::Hz15,
            Odr::Hz10,
            Odr::Hz5,
            Odr::Hz4,
            Odr::Hz3,
            Odr::Hz2,
            Odr::Hz1,
            Odr::Hz0_5,
            Odr::Hz0_25,
            Odr::Hz0_125,
        ];
        for (field, odr) in table.into_iter().enumerate() {
            assert_eq!(odr as usize, field, "{odr:?}");
        }
        // Into bits 6:2, normal mode in bits 1:0.
        assert_eq!(odr_config_normal(Odr::Hz0_125), 0x7D);
        assert_eq!(odr_config_normal(Odr::Hz218_5), 0x05);
    }

    #[test]
    fn presets_pair_p_x128_with_t_x8_at_ultra_high_res() {
        use SampleSettings as S;
        assert_eq!(preset_osr(S::Fast), (OsrP::X1, OsrT::X1));
        assert_eq!(preset_osr(S::Balanced), (OsrP::X4, OsrT::X1));
        assert_eq!(preset_osr(S::HighRes), (OsrP::X16, OsrT::X1));
        assert_eq!(preset_osr(S::UltraHighRes), (OsrP::X128, OsrT::X8));
    }

    #[test]
    fn fifo_config_defaults_to_streaming_without_decimation() {
        let c = FifoConfig::default();
        assert_eq!(
            (c.mode, c.decimation, c.watermark),
            (FifoMode::Streaming, FifoDecimation::None, 0)
        );
    }

    #[test]
    fn parse_temp_matches_the_temperature_half_of_parse_data() {
        let buf = data(-10 * 65536 + 1234, 90000 * 64);
        assert_eq!(
            parse_temp(&[buf[0], buf[1], buf[2]]),
            parse_data(&buf).temperature
        );
    }

    #[test]
    fn fifo_count_and_frames_to_read() {
        // FIFO_COUNT: fifo_count in bits 5:0; bits 7:6 reserved.
        assert_eq!(fifo_count_field(0xC5), 5);
        assert_eq!(fifo_count_field(0x10), 16);
        // Capped by the buffer and by the 16-frame depth.
        assert_eq!(fifo_frames_to_read(5, 8), 5);
        assert_eq!(fifo_frames_to_read(5, 3), 3);
        assert_eq!(fifo_frames_to_read(0, 8), 0);
        assert_eq!(fifo_frames_to_read(63, 100), 16);
    }

    #[test]
    fn dsp_config_keeps_compensation_and_selects_the_filtered_outputs() {
        let off = IirFilter::Off;
        assert_eq!(dsp_config(off, off, false), 0b0000_0011);
        // An out-of-range check with no pressure IIR has nothing to select.
        assert_eq!(dsp_config(off, off, true), 0b0000_0011);
        for iir in [IirFilter::Coeff1, IirFilter::Coeff31, IirFilter::Coeff127] {
            // Pressure: shdw_sel_iir_p (5), fifo_sel_iir_p (6).
            assert_eq!(dsp_config(iir, off, false), 0b0110_0011, "{iir:?}");
            // Temperature: shdw_sel_iir_t (3), fifo_sel_iir_t (4).
            assert_eq!(dsp_config(off, iir, false), 0b0001_1011, "{iir:?}");
            assert_eq!(dsp_config(iir, iir, false), 0b0111_1011, "{iir:?}");
            // Out-of-range on filtered pressure: oor_sel_iir_p (7).
            assert_eq!(dsp_config(iir, off, true), 0b1110_0011, "{iir:?}");
            assert_eq!(dsp_config(off, iir, true), 0b0001_1011, "{iir:?}");
        }
    }

    #[test]
    fn out_of_range_registers_for_the_datasheet_example() {
        // 97 150 Pa ± 50 Pa: 97 150 = 0x1_7B7E.
        let oor = OutOfRange::new(97_150, 50, OorCountLimit::X1).unwrap();
        assert_eq!(oor.registers(), [0x7E, 0x7B, 0x32, 0x01]);
    }

    #[test]
    fn out_of_range_count_limit_goes_in_bits_7_6() {
        let cases = [
            (OorCountLimit::X1, 0x00),
            (OorCountLimit::X3, 0x40),
            (OorCountLimit::X7, 0x80),
            (OorCountLimit::X15, 0xC0),
        ];
        for (limit, config) in cases {
            // Reference below 2^16: bit 16 clear.
            let oor = OutOfRange::new(0xABCD, 7, limit).unwrap();
            assert_eq!(oor.registers(), [0xCD, 0xAB, 7, config], "{limit:?}");
        }
    }

    #[test]
    fn out_of_range_reference_is_17_bits() {
        let max = OutOfRange::new(131_071, 255, OorCountLimit::X15).unwrap();
        assert_eq!(max.registers(), [0xFF, 0xFF, 0xFF, 0xC1]);
        assert!(OutOfRange::new(0, 0, OorCountLimit::X1).is_some());
        assert_eq!(OutOfRange::new(131_072, 50, OorCountLimit::X1), None);
        assert_eq!(OutOfRange::new(u32::MAX, 50, OorCountLimit::X1), None);
    }
}
