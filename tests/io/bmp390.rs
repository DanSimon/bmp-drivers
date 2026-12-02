//! BMP390 sequence tests, including the INT pin reads, and an end-to-end
//! compensation vector. Registers and
//! bytes are from the BMP390 datasheet (BST-BMP390-DS002, section 5 register
//! map), not the driver's constants.

use bmp_drivers::bmp390::{
    Bmp390, FIFO_MAX_FRAMES, FifoConfig, FifoMode, FifoStatus, FifoSubsampling, IirFilter,
    IntConfig, IntDrive, IntMode, IntPolarity, Odr, OsrP, OsrT,
};
#[cfg(feature = "async")]
use bmp_drivers::generic::GetMeasurementAsync;
use bmp_drivers::generic::{GetMeasurement, SampleSettings};
use bmp_drivers::{Error, Measurement};

use crate::mock::*;

/// I2C address with SDO tied to VDDIO.
const ADDR: u8 = 0x77;
/// `CHIP_ID` register and the value a BMP390 reports in it.
const REG_CHIP_ID: u8 = 0x00;
const CHIP_ID: u8 = 0x60;
/// The value a BMP388 reports in `CHIP_ID`.
const CHIP_ID_BMP388: u8 = 0x50;
/// `ERR_REG`: `conf_err[2] cmd_err[1] fatal_err[0]`, cleared on read.
const REG_ERR_REG: u8 = 0x02;
const CONF_ERR: u8 = 1 << 2;
/// `STATUS` register: `drdy_press[5]`, `drdy_temp[6]`.
const REG_STATUS: u8 = 0x03;
const DRDY_PRESS: u8 = 1 << 5;
const DRDY_TEMP: u8 = 1 << 6;
/// `DATA_0`, start of the 6-byte press + temp burst (XLSB first).
const REG_DATA: u8 = 0x04;
/// `DATA_3`, start of the 3 temperature bytes (XLSB first).
const REG_DATA_3: u8 = 0x07;
/// `INT_STATUS`: `drdy[3] ffull_int[1] fwm_int[0]`, cleared on read.
const REG_INT_STATUS: u8 = 0x11;
/// `FIFO_LENGTH_0`: `fifo_byte_counter[7:0]`; `FIFO_LENGTH_1` bit 0 is bit 8.
const REG_FIFO_LENGTH_0: u8 = 0x12;
/// `FIFO_DATA`: the FIFO read port.
const REG_FIFO_DATA: u8 = 0x14;
/// `FIFO_WTM_0`: `fifo_water_mark[7:0]`; `FIFO_WTM_1` bit 0 is bit 8.
const REG_FIFO_WTM_0: u8 = 0x15;
const REG_FIFO_WTM_1: u8 = 0x16;
/// `FIFO_CONFIG_1`: `fifo_temp_en[4] fifo_press_en[3] fifo_time_en[2]
/// fifo_stop_on_full[1] fifo_mode[0]`; reset value `0x02` (FIFO off).
const REG_FIFO_CONFIG_1: u8 = 0x17;
const FIFO_CONFIG_1_RESET: u8 = 0x02;
/// `FIFO_CONFIG_2`: `data_select[4:3] fifo_subsampling[2:0]`.
const REG_FIFO_CONFIG_2: u8 = 0x18;
/// `INT_CTRL`: `drdy_en[6] int_ds[5] ffull_en[4] fwtm_en[3] int_latch[2]
/// int_level[1] int_od[0]`; reset value `0x02` (push-pull, active high, not
/// latched, nothing mapped).
const REG_INT_CTRL: u8 = 0x19;
const INT_CTRL_RESET: u8 = 0b0000_0010;
/// `INT_CTRL` in FIFO mode with no interrupt set: `int_latch | int_level`,
/// nothing mapped to the pin.
const INT_CTRL_FIFO_NO_PIN: u8 = 0b0000_0110;
/// `CMD` value `fifo_flush`.
const FIFO_FLUSH: u8 = 0xB0;
/// `PWR_CTRL`: `mode[5:4] temp_en[1] press_en[0]`.
const REG_PWR_CTRL: u8 = 0x1B;
/// `OSR`: `osr_t[5:3] osr_p[2:0]`.
const REG_OSR: u8 = 0x1C;
/// `ODR`: `odr_sel[4:0]`.
const REG_ODR: u8 = 0x1D;
/// `CONFIG`: `iir_filter[3:1]`.
const REG_CONFIG: u8 = 0x1F;
/// `NVM_PAR_T1`, start of the 21-byte trim block.
const REG_NVM_PAR: u8 = 0x31;
/// `CMD` register and the soft-reset command.
const REG_CMD: u8 = 0x7E;
const SOFT_RESET: u8 = 0xB6;

/// `PWR_CTRL` values: both sensors enabled, in sleep / forced / normal mode.
const PWR_SLEEP: u8 = 0b00_00_0011;
const PWR_FORCED: u8 = 0b00_01_0011;
const PWR_NORMAL: u8 = 0b00_11_0011;
/// `PWR_CTRL`: temperature only (`press_en` clear), forced mode.
const PWR_FORCED_TEMP: u8 = 0b00_01_0010;

/// The driver over transport `B`.
type Dev<B> = Bmp390<B, MockDelay>;

/// What differs by transport: the constructor, and the handle `release`
/// returns. Everything else a test calls is shared.
trait Make: Transport + Sized + core::fmt::Debug {
    /// The bus handle `release` returns.
    type Raw: Raw;
    /// Runs the transport's constructor in `mode`.
    fn new(m: &Mock, mode: Mode) -> Result<Dev<Self>, Error<MockError>>;
    /// Runs the transport's `release`.
    fn release(dev: Dev<Self>) -> (Self::Raw, MockDelay);
}

impl Make for I2cBus {
    type Raw = MockI2c;
    fn new(m: &Mock, mode: Mode) -> Result<Dev<Self>, Error<MockError>> {
        dispatch!(
            mode,
            Bmp390::new(m.i2c(), m.delay(), ADDR),
            Bmp390::new_async(m.i2c(), m.delay(), ADDR),
        )
    }
    fn release(dev: Dev<Self>) -> (MockI2c, MockDelay) {
        dev.release()
    }
}

impl Make for SpiBus {
    type Raw = MockSpi;
    fn new(m: &Mock, mode: Mode) -> Result<Dev<Self>, Error<MockError>> {
        dispatch!(
            mode,
            Bmp390::new_spi(m.spi(), m.delay()),
            Bmp390::new_spi_async(m.spi(), m.delay())
        )
    }
    fn release(dev: Dev<Self>) -> (MockSpi, MockDelay) {
        dev.release()
    }
}

/// Made-up but realistic trim registers, every coefficient non-zero (no
/// public BMP390 register dump was found):
///
/// | par | raw    | par | raw    | par | raw   |
/// |-----|--------|-----|--------|-----|-------|
/// | T1  | 27522  | P2  | -3045  | P7  | 3     |
/// | T2  | 19234  | P3  | 35     | P8  | -6    |
/// | T3  | -7     | P4  | 1      | P9  | 16012 |
/// | P1  | -1203  | P5  | 25147  | P10 | 19    |
/// |     |        | P6  | 30129  | P11 | -57   |
const TRIM: [u8; 21] = [
    0x82, 0x6B, 0x22, 0x4B, 0xF9, 0x4D, 0xFB, 0x1B, 0xF4, 0x23, 0x01, 0x3B, 0x62, 0xB1, 0x75, 0x03,
    0xFA, 0x8C, 0x3E, 0x13, 0xC7,
];

/// Raw pressure 6498765 then raw temperature 8301234, each 24-bit XLSB first.
const DATA: [u8; 6] = [0xCD, 0x29, 0x63, 0xB2, 0xAA, 0x7E];

/// What `TRIM` and `DATA` compensate to: the BMP390 datasheet's
/// (BST-BMP390-DS002) section 8.4-8.6 formulas, evaluated in double precision
/// outside this crate, give 22.4524651 °C and 99539.84969 Pa. Temperature
/// (°C), pressure (Pa), and the margin each is checked to.
const REF_T: f32 = 22.452_465;
const REF_P: f32 = 99_539.85;
const REF_T_TOL: f32 = 0.001;
const REF_P_TOL: f32 = 0.05;

/// Builds the driver over transport `B` in `mode`.
fn new<B: Make>(m: &Mock, mode: Mode) -> Result<Dev<B>, Error<MockError>> {
    B::new(m, mode)
}

/// A chip that answers the constructor and reports data ready, the driver
/// built on it, and the log drained.
fn setup<B: Make>(mode: Mode) -> (Mock, Dev<B>) {
    let m = Mock::new(ADDR);
    m.script(REG_CHIP_ID, [[CHIP_ID]]);
    m.script(REG_NVM_PAR, [TRIM]);
    m.script(REG_STATUS, [[DRDY_PRESS | DRDY_TEMP]]);
    m.script(REG_DATA, [DATA]);
    m.script(REG_ERR_REG, [[0x00]]);
    m.script(REG_INT_STATUS, [[0x00]]);
    let dev = new::<B>(&m, mode).unwrap();
    m.take();
    (m, dev)
}

/// The writes that put the chip to sleep and apply `osr` / `config`.
fn sleep_and_configure(osr: u8, config: u8) -> [Event; 3] {
    [
        write(REG_PWR_CTRL, &[PWR_SLEEP]),
        write(REG_OSR, &[osr]),
        write(REG_CONFIG, &[config]),
    ]
}

/// What a successful constructor does: wait out power-up, identify the chip,
/// reset it, wait out the start-up time, read the trim registers.
fn new_events() -> [Event; 5] {
    [
        delay_ms(10), // power-up
        read(REG_CHIP_ID, 1),
        write(REG_CMD, &[SOFT_RESET]),
        delay_ms(5), // start-up time (2 ms) after the reset, with margin
        read(REG_NVM_PAR, 21),
    ]
}

fn new_trace<B: Make>(mode: Mode) {
    let m = Mock::new(ADDR);
    m.script(REG_CHIP_ID, [[CHIP_ID]]);
    m.script(REG_NVM_PAR, [TRIM]);
    assert!(new::<B>(&m, mode).is_ok());
    assert_eq!(m.take(), new_events());
}

/// A BMP388 shares the BMP390's register map: it is accepted, and set up the
/// same way.
fn new_bmp388<B: Make>(mode: Mode) {
    let m = Mock::new(ADDR);
    m.script(REG_CHIP_ID, [[CHIP_ID_BMP388]]);
    m.script(REG_NVM_PAR, [TRIM]);
    assert!(new::<B>(&m, mode).is_ok());
    assert_eq!(m.take(), new_events());
}

/// Another chip is identified before anything is written to it.
fn new_wrong_chip_id<B: Make>(mode: Mode) {
    let m = Mock::new(ADDR);
    m.script(REG_CHIP_ID, [[0x58]]); // a BMP280's ID, not a BMP3 one
    assert_eq!(new::<B>(&m, mode).unwrap_err(), Error::InvalidChipId(0x58));
    assert_eq!(m.take(), [delay_ms(10), read(REG_CHIP_ID, 1)]);
}

/// End-to-end vector: trim and raw bytes through `new` + `read_forced`, to
/// the datasheet formulas' result (`REF_T`, `REF_P`).
fn read_forced_reference_vector<B: Make>(mode: Mode) {
    let (_m, mut dev) = setup::<B>(mode);
    let r = dispatch!(
        mode,
        dev.read_forced(OsrP::X1, OsrT::X1, IirFilter::Off),
        dev.read_forced_async(OsrP::X1, OsrT::X1, IirFilter::Off),
    );
    let meas = r.unwrap();
    assert!((meas.temperature - REF_T).abs() <= REF_T_TOL, "{meas:?}");
    assert!((meas.pressure - REF_P).abs() <= REF_P_TOL, "{meas:?}");
}

/// Runs `read_forced` through the mode under test.
fn forced<B: Make>(
    mode: Mode,
    dev: &mut Dev<B>,
    p: OsrP,
    t: OsrT,
    iir: IirFilter,
) -> Result<bmp_drivers::Measurement, Error<MockError>> {
    dispatch!(
        mode,
        dev.read_forced(p, t, iir),
        dev.read_forced_async(p, t, iir),
    )
}

/// The full `read_forced` trace at T ×1, P ×1 (7 ms wait), data ready at once.
fn forced_x1_full(config: u8) -> Vec<Event> {
    let mut expected = sleep_and_configure(0x00, config).to_vec();
    expected.extend(forced_x1_trigger());
    expected
}

/// `read_forced` at T ×1, P ×1 without the reconfiguration: the forced
/// write, the 7 ms wait, one status check and the data.
fn forced_x1_trigger() -> [Event; 4] {
    [
        write(REG_PWR_CTRL, &[PWR_FORCED]),
        delay_ms(7),
        read(REG_STATUS, 1),
        read(REG_DATA, 6),
    ]
}

/// A repeat `read_forced` with unchanged settings only starts the
/// conversion: the chip still holds `OSR` and `CONFIG` from the last read.
fn read_forced_repeat_skips_config<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    let (p, t, iir) = (OsrP::X1, OsrT::X1, IirFilter::Coeff3);
    assert!(forced(mode, &mut dev, p, t, iir).is_ok());
    assert_eq!(m.take(), forced_x1_full(0b0000_010_0));
    let meas = forced(mode, &mut dev, p, t, iir).unwrap();
    assert!((meas.temperature - REF_T).abs() <= REF_T_TOL, "{meas:?}");
    assert_eq!(m.take(), forced_x1_trigger());
}

/// Changing any setting rewrites the configuration.
fn read_forced_new_settings_rewrite_config<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    let (p, t) = (OsrP::X1, OsrT::X1);
    assert!(forced(mode, &mut dev, p, t, IirFilter::Coeff3).is_ok());
    m.take();
    assert!(forced(mode, &mut dev, p, t, IirFilter::Off).is_ok());
    assert_eq!(m.take(), forced_x1_full(0x00));
}

/// After a failed read the chip's state is unknown: the next read rewrites
/// everything, even with the same settings.
fn read_forced_after_timeout_rewrites_config<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    let (p, t, iir) = (OsrP::X1, OsrT::X1, IirFilter::Off);
    assert!(forced(mode, &mut dev, p, t, iir).is_ok());
    m.script(REG_STATUS, [[DRDY_PRESS]]);
    let r = forced(mode, &mut dev, p, t, iir);
    assert!(matches!(r, Err(Error::Timeout)), "{r:?}");
    m.script(REG_STATUS, [[DRDY_PRESS | DRDY_TEMP]]);
    m.take();
    assert!(forced(mode, &mut dev, p, t, iir).is_ok());
    assert_eq!(m.take(), forced_x1_full(0x00));
}

/// `start_normal` reconfigures the chip: the next forced read rewrites
/// everything. One rejected up front writes nothing, so it doesn't.
fn read_forced_after_start_normal<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    let (p, t, iir) = (OsrP::X1, OsrT::X1, IirFilter::Off);
    assert!(forced(mode, &mut dev, p, t, iir).is_ok());
    let (odr, bad_p) = (Odr::Hz200, OsrP::X32);
    let r = dispatch!(
        mode,
        dev.start_normal(odr, bad_p, t, iir),
        dev.start_normal_async(odr, bad_p, t, iir),
    );
    assert!(matches!(r, Err(Error::InvalidConfig)), "{r:?}");
    m.take();
    assert!(forced(mode, &mut dev, p, t, iir).is_ok());
    assert_eq!(m.take(), forced_x1_trigger());
    assert!(start_normal_12_5hz(mode, &mut dev).is_ok());
    m.take();
    assert!(forced(mode, &mut dev, p, t, iir).is_ok());
    assert_eq!(m.take(), forced_x1_full(0x00));
}

fn read_forced_polls_until_ready<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_STATUS, [[0x00], [DRDY_PRESS | DRDY_TEMP]]);
    let r = dispatch!(
        mode,
        dev.read_forced(OsrP::X8, OsrT::X2, IirFilter::Coeff7),
        dev.read_forced_async(OsrP::X8, OsrT::X2, IirFilter::Coeff7),
    );
    assert!(r.is_ok());
    let mut expected = sleep_and_configure(0b00_001_011, 0b0000_011_0).to_vec(); // T ×2, P ×8; iir_filter 3 (coef_7)
    expected.extend([
        write(REG_PWR_CTRL, &[PWR_FORCED]),
        delay_ms(23), // (234 + 392 + 2020·2 + 392 + 2020·8) µs, + 2 ms margin
        read(REG_STATUS, 1),
        delay_ms(1),
        read(REG_STATUS, 1),
        read(REG_DATA, 6),
    ]);
    assert_eq!(m.take(), expected);
}

fn read_forced_needs_both_ready_bits<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(
        REG_STATUS,
        [[DRDY_PRESS], [DRDY_TEMP], [DRDY_PRESS | DRDY_TEMP]],
    );
    let r = dispatch!(
        mode,
        dev.read_forced(OsrP::X1, OsrT::X1, IirFilter::Off),
        dev.read_forced_async(OsrP::X1, OsrT::X1, IirFilter::Off),
    );
    assert!(r.is_ok());
    let mut expected = polls(REG_STATUS, 2);
    expected.extend([read(REG_STATUS, 1), read(REG_DATA, 6)]);
    assert_ends_with(&m.take(), &expected);
}

fn read_forced_timeout<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_STATUS, [[DRDY_PRESS]]);
    let r = dispatch!(
        mode,
        dev.read_forced(OsrP::X1, OsrT::X1, IirFilter::Off),
        dev.read_forced_async(OsrP::X1, OsrT::X1, IirFilter::Off),
    );
    assert!(matches!(r, Err(Error::Timeout)), "{r:?}");
    let mut expected = sleep_and_configure(0x00, 0x00).to_vec();
    expected.extend([write(REG_PWR_CTRL, &[PWR_FORCED]), delay_ms(7)]);
    expected.extend(polls(REG_STATUS, 10));
    assert_eq!(m.take(), expected);
}

/// Runs `start_normal` at 12.5 Hz, P ×16, T ×1, coef_15 (a combination that
/// fits: 34 939 µs of 80 000 µs) through the mode under test.
fn start_normal_12_5hz<B: Make>(mode: Mode, dev: &mut Dev<B>) -> Result<(), Error<MockError>> {
    let (odr, p, t, iir) = (Odr::Hz12_5, OsrP::X16, OsrT::X1, IirFilter::Coeff15);
    dispatch!(
        mode,
        dev.start_normal(odr, p, t, iir),
        dev.start_normal_async(odr, p, t, iir),
    )
}

/// The trace of `start_normal_12_5hz` up to and including its final
/// `ERR_REG` read.
fn start_normal_12_5hz_trace() -> Vec<Event> {
    let [sleep, osr, config] = sleep_and_configure(0b00_000_100, 0b0000_100_0); // T ×1, P ×16; iir_filter 4 (coef_15)
    vec![
        sleep,
        read(REG_ERR_REG, 1), // drops a stale conf_err
        osr,
        config,
        write(REG_ODR, &[0x04]), // 12.5 Hz
        write(REG_PWR_CTRL, &[PWR_NORMAL]),
        delay_ms(3),
        read(REG_ERR_REG, 1),
    ]
}

fn start_normal<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    assert!(start_normal_12_5hz(mode, &mut dev).is_ok());
    assert_eq!(m.take(), start_normal_12_5hz_trace());
}

/// The chip flags the configuration: the driver puts it to sleep and fails.
fn start_normal_conf_err<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_ERR_REG, [[0x00], [CONF_ERR]]);
    let r = start_normal_12_5hz(mode, &mut dev);
    assert!(matches!(r, Err(Error::InvalidConfig)), "{r:?}");
    let mut expected = start_normal_12_5hz_trace();
    expected.push(write(REG_PWR_CTRL, &[PWR_SLEEP]));
    assert_eq!(m.take(), expected);
}

/// A `conf_err` left from before the call is read away before configuring.
fn start_normal_stale_conf_err<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_ERR_REG, [[CONF_ERR], [0x00]]);
    assert!(start_normal_12_5hz(mode, &mut dev).is_ok());
    assert_eq!(m.take(), start_normal_12_5hz_trace());
}

/// `fatal_err` and `cmd_err` don't fail the call.
fn start_normal_ignores_other_errors<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_ERR_REG, [[0x00], [0b0000_0011]]);
    assert!(start_normal_12_5hz(mode, &mut dev).is_ok());
    assert_eq!(m.take(), start_normal_12_5hz_trace());
}

/// 200 Hz is too fast for P ×32 / T ×1 (66 939 µs of 5 000 µs): rejected
/// before any bus traffic.
fn start_normal_rejected_up_front<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    let (odr, p, t, iir) = (Odr::Hz200, OsrP::X32, OsrT::X1, IirFilter::Off);
    let r = dispatch!(
        mode,
        dev.start_normal(odr, p, t, iir),
        dev.start_normal_async(odr, p, t, iir),
    );
    assert!(matches!(r, Err(Error::InvalidConfig)), "{r:?}");
    assert_eq!(m.take(), []);
}

fn read_normal<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_STATUS, [[0x00], [DRDY_TEMP], [DRDY_PRESS | DRDY_TEMP]]);
    let r = dispatch!(mode, dev.read_normal(5), dev.read_normal_async(5));
    let meas = r.unwrap();
    assert!((meas.temperature - REF_T).abs() <= REF_T_TOL, "{meas:?}");
    let mut expected = polls(REG_STATUS, 2);
    expected.extend([read(REG_STATUS, 1), read(REG_DATA, 6)]);
    assert_eq!(m.take(), expected);
}

fn read_normal_timeout<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_STATUS, [[0x00]]);
    let r = dispatch!(mode, dev.read_normal(5), dev.read_normal_async(5));
    assert!(matches!(r, Err(Error::Timeout)), "{r:?}");
    assert_eq!(m.take(), timed_out(REG_STATUS, 5));
}

/// A zero timeout still checks once: a ready sample is read.
fn read_normal_zero_timeout_ready<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    let r = dispatch!(mode, dev.read_normal(0), dev.read_normal_async(0));
    let meas = r.unwrap();
    assert!((meas.temperature - REF_T).abs() <= REF_T_TOL, "{meas:?}");
    assert_eq!(m.take(), [read(REG_STATUS, 1), read(REG_DATA, 6)]);
}

/// A zero timeout with no sample ready times out without waiting.
fn read_normal_zero_timeout_not_ready<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_STATUS, [[DRDY_PRESS]]);
    let r = dispatch!(mode, dev.read_normal(0), dev.read_normal_async(0));
    assert!(matches!(r, Err(Error::Timeout)), "{r:?}");
    assert_eq!(m.take(), [read(REG_STATUS, 1)]);
}

fn sleep<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    assert!(dispatch!(mode, dev.sleep(), dev.sleep_async()).is_ok());
    assert_eq!(m.take(), [write(REG_PWR_CTRL, &[PWR_SLEEP])]);
}

/// `release` hands back the bus and delay the driver was built on, and
/// touches neither.
fn release<B: Make>(mode: Mode) {
    let (m, dev) = setup::<B>(mode);
    assert_released(&m, B::release(dev));
}

fn get_measurement_presets<B: Make>(mode: Mode) {
    // (preset, OSR, CONFIG, conversion wait in ms)
    let cases = [
        (SampleSettings::Fast, 0b00_000_000, 0b0000_000_0, 7), // T ×1, P ×1, IIR off
        (SampleSettings::Balanced, 0b00_000_010, 0b0000_010_0, 13), // T ×1, P ×4, coef_3
        (SampleSettings::HighRes, 0b00_001_100, 0b0000_101_0, 39), // T ×2, P ×16, coef_31
        (SampleSettings::UltraHighRes, 0b00_010_101, 0b0000_111_0, 75), // T ×4, P ×32, coef_127
    ];
    for (preset, osr, config, wait) in cases {
        let (m, mut dev) = setup::<B>(mode);
        let r = dispatch!(
            mode,
            dev.get_measurement(preset),
            dev.get_measurement_async(preset),
        );
        assert!(r.is_ok(), "{preset:?}");
        let mut expected = sleep_and_configure(osr, config).to_vec();
        expected.extend([
            write(REG_PWR_CTRL, &[PWR_FORCED]),
            delay_ms(wait),
            read(REG_STATUS, 1),
            read(REG_DATA, 6),
        ]);
        assert_eq!(m.take(), expected, "{preset:?}");
    }
}

/// The constructor over SPI, in raw bytes (BST-BMP390-DS002 §5.3): a read
/// sets bit 7 and is followed by one dummy byte before the data; a write
/// sends the address as it is. CSB going low selects SPI at once.
fn new_spi_wire(mode: Mode) {
    let m = Mock::new(ADDR);
    m.script(REG_CHIP_ID, [[CHIP_ID]]);
    m.script(REG_NVM_PAR, [TRIM]);
    assert!(new::<SpiBus>(&m, mode).is_ok());
    assert_eq!(
        m.take(),
        [
            delay_ms(10),
            spi(&[0x80, 0x00], 1), // read CHIP_ID
            spi(&[0x7E, 0xB6], 0), // write CMD: soft reset
            delay_ms(5),
            spi(&[0xB1, 0x00], 21), // read NVM_PAR_T1..NVM_PAR_P11
        ]
    );
}

/// Runs `soft_reset` through the mode under test.
fn soft_reset_call<B: Make>(mode: Mode, dev: &mut Dev<B>) -> Result<(), Error<MockError>> {
    dispatch!(mode, dev.soft_reset(), dev.soft_reset_async())
}

/// `soft_reset` is the constructor's reset: the command and the start-up
/// wait. The trim registers are not read again.
fn soft_reset<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    assert!(soft_reset_call(mode, &mut dev).is_ok());
    assert_eq!(m.take(), [write(REG_CMD, &[SOFT_RESET]), delay_ms(5)]);
}

/// The reset puts every register back to its reset value: the next forced
/// read writes its whole configuration, even with unchanged settings.
fn read_forced_after_soft_reset<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    let (p, t, iir) = (OsrP::X1, OsrT::X1, IirFilter::Off);
    assert!(forced(mode, &mut dev, p, t, iir).is_ok());
    assert!(soft_reset_call(mode, &mut dev).is_ok());
    m.take();
    assert!(forced(mode, &mut dev, p, t, iir).is_ok());
    assert_eq!(m.take(), forced_x1_full(0x00));
}

/// Runs `read_temperature` through the mode under test.
fn temperature<B: Make>(mode: Mode, dev: &mut Dev<B>, t: OsrT) -> Result<f32, Error<MockError>> {
    dispatch!(mode, dev.read_temperature(t), dev.read_temperature_async(t))
}

/// The `read_temperature` trace at `osr` with a `wait_ms` conversion wait,
/// `drdy_temp` set at the first check.
fn temperature_trace(osr: u8, wait_ms: u32) -> Vec<Event> {
    let mut expected = sleep_and_configure(osr, 0x00).to_vec();
    expected.extend([
        write(REG_PWR_CTRL, &[PWR_FORCED_TEMP]),
        delay_ms(wait_ms),
        read(REG_STATUS, 1),
        read(REG_DATA_3, 3),
    ]);
    expected
}

/// `read_temperature` runs one forced conversion with the pressure sensor
/// off and the filter off, waits on `drdy_temp` alone, and reads only the 3
/// temperature bytes; the reference vector's temperature comes back.
fn read_temperature<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_DATA_3, [&DATA[3..]]);
    // drdy_press never sets: the pressure sensor is off.
    m.script(REG_STATUS, [[0x00], [DRDY_TEMP]]);
    let t = temperature(mode, &mut dev, OsrT::X2).unwrap();
    assert!((t - REF_T).abs() <= REF_T_TOL, "{t}");
    let mut expected = sleep_and_configure(0b00_001_000, 0x00).to_vec(); // T ×2
    expected.extend([
        write(REG_PWR_CTRL, &[PWR_FORCED_TEMP]),
        delay_ms(6), // (234 + 163 + 2020·2) µs, + 2 ms margin
        read(REG_STATUS, 1),
        delay_ms(1),
        read(REG_STATUS, 1),
        read(REG_DATA_3, 3),
    ]);
    assert_eq!(m.take(), expected);
}

/// A repeat writes its configuration again, and so does the next
/// `read_forced`, even with the settings of the last one.
fn read_temperature_clears_forced_cache<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_DATA_3, [&DATA[3..]]);
    let (p, t, iir) = (OsrP::X1, OsrT::X1, IirFilter::Coeff3);
    assert!(forced(mode, &mut dev, p, t, iir).is_ok());
    m.take();
    for _ in 0..2 {
        assert!(temperature(mode, &mut dev, OsrT::X1).is_ok());
        assert_eq!(m.take(), temperature_trace(0x00, 4)); // (234 + 163 + 2020) µs
    }
    assert!(forced(mode, &mut dev, p, t, iir).is_ok());
    assert_eq!(m.take(), forced_x1_full(0b0000_010_0));
}

fn read_temperature_timeout<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_STATUS, [[DRDY_PRESS]]);
    let r = temperature(mode, &mut dev, OsrT::X32);
    assert!(matches!(r, Err(Error::Timeout)), "{r:?}");
    let mut expected = sleep_and_configure(0b00_101_000, 0x00).to_vec();
    // (234 + 163 + 2020·32) µs, + 2 ms margin
    expected.extend([write(REG_PWR_CTRL, &[PWR_FORCED_TEMP]), delay_ms(67)]);
    expected.extend(polls(REG_STATUS, 10));
    assert_eq!(m.take(), expected);
}

// ---------------------------------------------------------------------------
// FIFO
// ---------------------------------------------------------------------------

/// Runs `start_fifo` through the mode under test.
fn start_fifo_call<B: Make>(
    mode: Mode,
    dev: &mut Dev<B>,
    odr: Odr,
    p: OsrP,
    iir: IirFilter,
    fifo: FifoConfig,
) -> Result<(), Error<MockError>> {
    let t = OsrT::X1;
    dispatch!(
        mode,
        dev.start_fifo(odr, p, t, iir, fifo),
        dev.start_fifo_async(odr, p, t, iir, fifo),
    )
}

/// Runs `start_fifo` at 12.5 Hz, P ×16, T ×1, IIR off, streaming, no
/// subsampling.
fn start_fifo_12_5hz<B: Make>(mode: Mode, dev: &mut Dev<B>) -> Result<(), Error<MockError>> {
    let fifo = FifoConfig::default();
    start_fifo_call(mode, dev, Odr::Hz12_5, OsrP::X16, IirFilter::Off, fifo)
}

/// The `start_fifo` trace up to and including its final `ERR_REG` read, for
/// the first FIFO start after construction with no interrupt set and no
/// watermark: `start_normal`'s, with `INT_CTRL` latching the FIFO flags, and
/// the FIFO configuration, a flush and a discarded `INT_STATUS` read before
/// normal mode is entered.
fn start_fifo_trace(osr: u8, config: u8, odr: u8, fifo_2: u8, fifo_1: u8) -> Vec<Event> {
    let int_ctrl = Some(INT_CTRL_FIFO_NO_PIN);
    start_fifo_trace_with(int_ctrl, [0x00, 0x00], osr, config, odr, fifo_2, fifo_1)
}

/// The `start_fifo` trace, with an `INT_CTRL` write of `int_ctrl` (`None`:
/// the chip holds the value already) and the watermark bytes `wtm`
/// (`FIFO_WTM_0`, `FIFO_WTM_1`).
fn start_fifo_trace_with(
    int_ctrl: Option<u8>,
    wtm: [u8; 2],
    osr: u8,
    config: u8,
    odr: u8,
    fifo_2: u8,
    fifo_1: u8,
) -> Vec<Event> {
    let [sleep, osr, config] = sleep_and_configure(osr, config);
    let mut ev = vec![sleep, read(REG_ERR_REG, 1), osr, config];
    ev.extend(int_ctrl.map(|v| write(REG_INT_CTRL, &[v])));
    ev.extend([
        write(REG_ODR, &[odr]),
        write(REG_FIFO_CONFIG_2, &[fifo_2]),
        write(REG_FIFO_WTM_0, &[wtm[0]]),
        write(REG_FIFO_WTM_1, &[wtm[1]]),
        write(REG_FIFO_CONFIG_1, &[fifo_1]),
        write(REG_CMD, &[FIFO_FLUSH]),
        delay_ms(2),
        read(REG_INT_STATUS, 1), // discarded
        write(REG_PWR_CTRL, &[PWR_NORMAL]),
        delay_ms(3),
        read(REG_ERR_REG, 1),
    ]);
    ev
}

/// The trace of `start_fifo_12_5hz`, the first FIFO start.
fn start_fifo_12_5hz_trace() -> Vec<Event> {
    // T ×1, P ×16; IIR off; 12.5 Hz; unfiltered, no subsampling;
    // fifo_temp_en | fifo_press_en | fifo_mode.
    start_fifo_trace(0b00_000_100, 0x00, 0x04, 0x00, 0b0001_1001)
}

fn start_fifo_streaming<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    assert!(start_fifo_12_5hz(mode, &mut dev).is_ok());
    assert_eq!(m.take(), start_fifo_12_5hz_trace());
}

/// Stop-on-full sets `fifo_stop_on_full`; with the IIR filter on the frames
/// carry filtered data (`data_select = 01`); subsampling goes in bits 2:0.
fn start_fifo_stop_on_full_filtered<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    let mut fifo = FifoConfig::default();
    fifo.mode = FifoMode::StopOnFull;
    fifo.subsampling = FifoSubsampling::X8;
    let r = start_fifo_call(mode, &mut dev, Odr::Hz25, OsrP::X4, IirFilter::Coeff3, fifo);
    assert!(r.is_ok());
    assert_eq!(
        m.take(),
        // T ×1, P ×4; iir_filter 2 (coef_3); 25 Hz; data_select 01,
        // subsampling 3 (×8); fifo_temp_en | fifo_press_en |
        // fifo_stop_on_full | fifo_mode.
        start_fifo_trace(0b00_000_010, 0b0000_010_0, 0x03, 0b000_01_011, 0b0001_1011)
    );
}

/// An ODR too fast for the oversampling is rejected before any bus traffic.
fn start_fifo_rejected_up_front<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    let fifo = FifoConfig::default();
    let r = start_fifo_call(mode, &mut dev, Odr::Hz200, OsrP::X32, IirFilter::Off, fifo);
    assert!(matches!(r, Err(Error::InvalidConfig)), "{r:?}");
    assert_eq!(m.take(), []);
}

/// The chip flags the configuration: back to sleep, and fails. The FIFO may
/// be on, so the next `start_normal` switches it off.
fn start_fifo_conf_err<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_ERR_REG, [[0x00], [CONF_ERR]]);
    let r = start_fifo_12_5hz(mode, &mut dev);
    assert!(matches!(r, Err(Error::InvalidConfig)), "{r:?}");
    let mut expected = start_fifo_12_5hz_trace();
    expected.push(write(REG_PWR_CTRL, &[PWR_SLEEP]));
    assert_eq!(m.take(), expected);
    m.script(REG_ERR_REG, [[0x00]]);
    assert!(start_normal_12_5hz(mode, &mut dev).is_ok());
    assert_eq!(m.take(), fifo_off(start_normal_12_5hz_trace()));
}

/// `trace` as the first start after a FIFO session has it: the FIFO
/// switched off (`FIFO_CONFIG_1` back to its reset value) right after its
/// first event, the sleep write, and `INT_CTRL` back to its reset value
/// right after the `CONFIG` write.
fn fifo_off(trace: Vec<Event>) -> Vec<Event> {
    assert_eq!(trace[0], write(REG_PWR_CTRL, &[PWR_SLEEP]));
    let mut out = vec![
        trace[0].clone(),
        write(REG_FIFO_CONFIG_1, &[FIFO_CONFIG_1_RESET]),
    ];
    for e in &trace[1..] {
        // Over SPI a write's first byte is the register with bit 7 clear.
        let is_config = matches!(e, Event::Write { reg, .. } if *reg == REG_CONFIG)
            || matches!(e, Event::Spi { tx, .. } if tx[0] == REG_CONFIG);
        out.push(e.clone());
        if is_config {
            out.push(write(REG_INT_CTRL, &[INT_CTRL_RESET]));
        }
    }
    out
}

/// After `start_fifo`, each non-FIFO start switches the FIFO off after going
/// to sleep, once: the call after it has the usual trace.
fn fifo_off_after_start_fifo<B: Make>(mode: Mode) {
    let (p, t, iir) = (OsrP::X1, OsrT::X1, IirFilter::Off);

    let (m, mut dev) = setup::<B>(mode);
    assert!(start_fifo_12_5hz(mode, &mut dev).is_ok());
    m.take();
    assert!(forced(mode, &mut dev, p, t, iir).is_ok());
    assert_eq!(m.take(), fifo_off(forced_x1_full(0x00)), "read_forced");
    assert!(forced(mode, &mut dev, p, t, iir).is_ok());
    assert_eq!(m.take(), forced_x1_trigger(), "read_forced again");

    let (m, mut dev) = setup::<B>(mode);
    assert!(start_fifo_12_5hz(mode, &mut dev).is_ok());
    m.take();
    assert!(start_normal_12_5hz(mode, &mut dev).is_ok());
    assert_eq!(
        m.take(),
        fifo_off(start_normal_12_5hz_trace()),
        "start_normal"
    );
    assert!(start_normal_12_5hz(mode, &mut dev).is_ok());
    assert_eq!(m.take(), start_normal_12_5hz_trace(), "start_normal again");

    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_DATA_3, [&DATA[3..]]);
    assert!(start_fifo_12_5hz(mode, &mut dev).is_ok());
    m.take();
    assert!(temperature(mode, &mut dev, OsrT::X1).is_ok());
    assert_eq!(
        m.take(),
        fifo_off(temperature_trace(0x00, 4)),
        "read_temperature"
    );
    assert!(temperature(mode, &mut dev, OsrT::X1).is_ok());
    assert_eq!(
        m.take(),
        temperature_trace(0x00, 4),
        "read_temperature again"
    );
}

/// `soft_reset` turns the FIFO off in the chip, so the next start doesn't
/// write it; `sleep` leaves it on, so the next start does.
fn fifo_flag_after_soft_reset_and_sleep<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    assert!(start_fifo_12_5hz(mode, &mut dev).is_ok());
    assert!(soft_reset_call(mode, &mut dev).is_ok());
    m.take();
    assert!(start_normal_12_5hz(mode, &mut dev).is_ok());
    assert_eq!(m.take(), start_normal_12_5hz_trace(), "after soft_reset");

    assert!(start_fifo_12_5hz(mode, &mut dev).is_ok());
    m.take();
    assert!(dispatch!(mode, dev.sleep(), dev.sleep_async()).is_ok());
    assert_eq!(m.take(), [write(REG_PWR_CTRL, &[PWR_SLEEP])], "sleep");
    assert!(start_normal_12_5hz(mode, &mut dev).is_ok());
    assert_eq!(
        m.take(),
        fifo_off(start_normal_12_5hz_trace()),
        "after sleep"
    );
}

/// A second `start_fifo` rewrites `FIFO_CONFIG_1` itself and flushes again:
/// no separate switch-off.
/// `INT_CTRL` is not rewritten either: the chip holds the value.
fn start_fifo_twice<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    assert!(start_fifo_12_5hz(mode, &mut dev).is_ok());
    m.take();
    assert!(start_fifo_12_5hz(mode, &mut dev).is_ok());
    assert_eq!(
        m.take(),
        start_fifo_trace_with(None, [0, 0], 0b00_000_100, 0x00, 0x04, 0x00, 0b0001_1001)
    );
}

/// `FIFO_LENGTH` as the chip reports `bytes`: 9 bits, LSB first.
fn fifo_length(bytes: u16) -> [u8; 2] {
    bytes.to_le_bytes()
}

/// The reference vector's sample as a FIFO frame: header `0x94`, then
/// temperature, then pressure (the reverse of the data registers).
const FRAME: [u8; 7] = [0x94, 0xB2, 0xAA, 0x7E, 0xCD, 0x29, 0x63];

/// `n` copies of [`FRAME`] back to back, as one burst read returns them.
fn frames(n: usize) -> Vec<u8> {
    FRAME.repeat(n)
}

/// `fifo_count` is the byte count over 7, the frame length.
fn fifo_count<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    for (bytes, count) in [(0, 0), (21, 3), (504, 72), (511, 73)] {
        m.script(REG_FIFO_LENGTH_0, [fifo_length(bytes)]);
        let n = dispatch!(mode, dev.fifo_count(), dev.fifo_count_async()).unwrap();
        assert_eq!(n, count, "{bytes} bytes");
        assert_eq!(m.take(), [read(REG_FIFO_LENGTH_0, 2)]);
    }
}

/// Runs `read_fifo` through the mode under test.
fn read_fifo<B: Make>(mode: Mode, dev: &mut Dev<B>, out: &mut [Measurement]) -> usize {
    dispatch!(mode, dev.read_fifo(out), dev.read_fifo_async(out)).unwrap()
}

/// Asserts that `m` is the reference vector's measurement.
#[track_caller]
fn assert_reference(m: &Measurement) {
    assert!((m.temperature - REF_T).abs() <= REF_T_TOL, "{m:?}");
    assert!((m.pressure - REF_P).abs() <= REF_P_TOL, "{m:?}");
}

/// Every frame waiting is read in one burst, and each compensates to the
/// reference vector: the frame's temperature-first order is honored.
fn read_fifo_partial<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_FIFO_LENGTH_0, [fifo_length(14)]);
    m.script(REG_FIFO_DATA, [frames(2)]);
    let mut out = [Measurement::default(); FIFO_MAX_FRAMES];
    assert_eq!(read_fifo(mode, &mut dev, &mut out), 2);
    assert_reference(&out[0]);
    assert_reference(&out[1]);
    assert_eq!(out[2], Measurement::default());
    assert_eq!(
        m.take(),
        [read(REG_FIFO_LENGTH_0, 2), read(REG_FIFO_DATA, 14)]
    );
}

/// A full FIFO (504 bytes, 72 frames) drains into a `FIFO_MAX_FRAMES`
/// buffer in one burst.
fn read_fifo_full<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_FIFO_LENGTH_0, [fifo_length(504)]);
    m.script(REG_FIFO_DATA, [frames(72)]);
    let mut out = [Measurement::default(); FIFO_MAX_FRAMES];
    assert_eq!(read_fifo(mode, &mut dev, &mut out), 72);
    assert_reference(&out[71]);
    assert_eq!(
        m.take(),
        [read(REG_FIFO_LENGTH_0, 2), read(REG_FIFO_DATA, 504)]
    );
}

/// With less room in `out` than the FIFO holds, the burst is 7 bytes per
/// slot.
fn read_fifo_clamps_to_output_buffer<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_FIFO_LENGTH_0, [fifo_length(35)]);
    m.script(REG_FIFO_DATA, [frames(2)]);
    let mut out = [Measurement::default(); 2];
    assert_eq!(read_fifo(mode, &mut dev, &mut out), 2);
    assert_eq!(
        m.take(),
        [read(REG_FIFO_LENGTH_0, 2), read(REG_FIFO_DATA, 14)]
    );
}

/// A configuration-change frame ahead of the data is skipped; the frame it
/// pushed past the end of the burst is not stored.
fn read_fifo_skips_control_frame<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_FIFO_LENGTH_0, [fifo_length(16)]);
    let mut raw = vec![0x48, 0x00];
    raw.extend(frames(2));
    m.script(REG_FIFO_DATA, [&raw[..14]]);
    let mut out = [Measurement::default(); 2];
    assert_eq!(read_fifo(mode, &mut dev, &mut out), 1);
    assert_reference(&out[0]);
    assert_eq!(out[1], Measurement::default());
    assert_eq!(
        m.take(),
        [read(REG_FIFO_LENGTH_0, 2), read(REG_FIFO_DATA, 14)]
    );
}

/// An empty FIFO, or no room in `out`, reads only the byte count.
fn read_fifo_empty<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_FIFO_LENGTH_0, [fifo_length(0)]);
    let mut out = [Measurement::default(); FIFO_MAX_FRAMES];
    assert_eq!(read_fifo(mode, &mut dev, &mut out), 0);
    assert_eq!(m.take(), [read(REG_FIFO_LENGTH_0, 2)]);
    m.script(REG_FIFO_LENGTH_0, [fifo_length(21)]);
    assert_eq!(read_fifo(mode, &mut dev, &mut []), 0);
    assert_eq!(m.take(), [read(REG_FIFO_LENGTH_0, 2)]);
}

/// The burst stops at the empty-frame header even when the count says more.
fn read_fifo_stops_at_empty_frame<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_FIFO_LENGTH_0, [fifo_length(14)]);
    let mut raw = FRAME.to_vec();
    raw.extend([0x80, 0, 0, 0, 0, 0, 0]);
    m.script(REG_FIFO_DATA, [raw]);
    let mut out = [Measurement::default(); FIFO_MAX_FRAMES];
    assert_eq!(read_fifo(mode, &mut dev, &mut out), 1);
}

/// A bus failure is reported, not a short count.
fn read_fifo_bus_error<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.fail();
    let mut out = [Measurement::default(); 4];
    let r = dispatch!(mode, dev.read_fifo(&mut out), dev.read_fifo_async(&mut out));
    assert!(matches!(r, Err(Error::Bus(MockError))), "{r:?}");
}

// ---------------------------------------------------------------------------
// INT pin (BST-BMP390-DS002 §3.7 and §4.3: INT_STATUS 0x11, FIFO_WTM_0/1
// 0x15/0x16 in bytes, INT_CTRL 0x19)
// ---------------------------------------------------------------------------

/// `INT_CTRL` for the default setting in normal mode: `drdy_en`,
/// `int_latch`, `int_level` (push-pull, active high).
const INT_CTRL_DEFAULT: u8 = 0b0100_0110;
/// `INT_STATUS.fwm_int` (bit 0), `ffull_int` (bit 1) and `drdy` (bit 3).
const FWM_INT: u8 = 1 << 0;
const FFULL_INT: u8 = 1 << 1;
const DRDY: u8 = 1 << 3;

/// The `start_normal_12_5hz` trace with an interrupt set: an `INT_CTRL`
/// write of `int_ctrl` after `CONFIG` (`None`: the chip holds it already),
/// and a discarded `INT_STATUS` read before normal mode.
fn start_normal_12_5hz_pin_trace(int_ctrl: Option<u8>) -> Vec<Event> {
    let [sleep, osr, config] = sleep_and_configure(0b00_000_100, 0b0000_100_0);
    let mut ev = vec![sleep, read(REG_ERR_REG, 1), osr, config];
    ev.extend(int_ctrl.map(|v| write(REG_INT_CTRL, &[v])));
    ev.extend([
        write(REG_ODR, &[0x04]),
        read(REG_INT_STATUS, 1), // discarded
        write(REG_PWR_CTRL, &[PWR_NORMAL]),
        delay_ms(3),
        read(REG_ERR_REG, 1),
    ]);
    ev
}

/// Runs `start_fifo` at 12.5 Hz, P ×16, IIR off, streaming, with
/// `watermark`.
fn start_fifo_watermark<B: Make>(
    mode: Mode,
    dev: &mut Dev<B>,
    watermark: u8,
) -> Result<(), Error<MockError>> {
    let mut fifo = FifoConfig::default();
    fifo.watermark = watermark;
    start_fifo_call(mode, dev, Odr::Hz12_5, OsrP::X16, IirFilter::Off, fifo)
}

/// The `start_fifo_watermark` trace with `int_ctrl` and watermark bytes
/// `wtm`.
fn start_fifo_watermark_trace(int_ctrl: Option<u8>, wtm: [u8; 2]) -> Vec<Event> {
    // T ×1, P ×16; IIR off; 12.5 Hz; unfiltered, no subsampling; streaming.
    start_fifo_trace_with(int_ctrl, wtm, 0b00_000_100, 0x00, 0x04, 0x00, 0b0001_1001)
}

/// A driver with `int` set and normal mode started, the log drained.
fn armed<B: Make>(mode: Mode, int: IntConfig) -> (Mock, Dev<B>) {
    let (m, mut dev) = setup::<B>(mode);
    dev.set_interrupt(Some(int));
    assert!(start_normal_12_5hz(mode, &mut dev).is_ok());
    m.take();
    (m, dev)
}

/// A driver with the default setting and FIFO mode started with
/// `watermark`, the log drained.
fn armed_fifo<B: Make>(mode: Mode, watermark: u8) -> (Mock, Dev<B>) {
    let (m, mut dev) = setup::<B>(mode);
    dev.set_interrupt(Some(IntConfig::default()));
    assert!(start_fifo_watermark(mode, &mut dev, watermark).is_ok());
    m.take();
    (m, dev)
}

/// Runs `read_normal_irq` with a 5 ms timeout through the mode under test.
fn normal_irq<B: Make>(
    mode: Mode,
    dev: &mut Dev<B>,
    m: &Mock,
) -> Result<Measurement, Error<MockError>> {
    let mut pin = m.pin();
    dispatch!(
        mode,
        dev.read_normal_irq(&mut pin, 5),
        dev.read_normal_irq_async(&mut pin, 5),
    )
}

/// Runs `read_fifo_irq` with a 5 ms timeout through the mode under test.
fn fifo_irq<B: Make>(
    mode: Mode,
    dev: &mut Dev<B>,
    m: &Mock,
    out: &mut [Measurement],
) -> Result<usize, Error<MockError>> {
    let mut pin = m.pin();
    dispatch!(
        mode,
        dev.read_fifo_irq(&mut pin, out, 5),
        dev.read_fifo_irq_async(&mut pin, out, 5),
    )
}

/// Runs `fifo_status` through the mode under test.
fn fifo_status_call<B: Make>(mode: Mode, dev: &mut Dev<B>) -> FifoStatus {
    dispatch!(mode, dev.fifo_status(), dev.fifo_status_async()).unwrap()
}

/// `set_interrupt` does no I/O; the next start writes `INT_CTRL` after
/// `CONFIG`, and drops stale flags before entering normal mode.
fn set_interrupt_then_start_normal<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    dev.set_interrupt(Some(IntConfig::default()));
    assert_eq!(m.take(), []);
    assert!(start_normal_12_5hz(mode, &mut dev).is_ok());
    assert_eq!(
        m.take(),
        start_normal_12_5hz_pin_trace(Some(INT_CTRL_DEFAULT))
    );
}

/// Each field on its own: active low clears `int_level`, open-drain sets
/// `int_od`, not latched clears `int_latch`.
fn int_config_fields<B: Make>(mode: Mode) {
    let with = |set: fn(&mut IntConfig)| {
        let mut c = IntConfig::default();
        set(&mut c);
        c
    };
    let cases = [
        (with(|c| c.polarity = IntPolarity::ActiveLow), 0b0100_0100),
        (with(|c| c.drive = IntDrive::OpenDrain), 0b0100_0111),
        (with(|c| c.mode = IntMode::NonLatched), 0b0100_0010),
    ];
    for (int, ctrl) in cases {
        let (m, mut dev) = setup::<B>(mode);
        dev.set_interrupt(Some(int));
        assert!(start_normal_12_5hz(mode, &mut dev).is_ok());
        assert_eq!(
            m.take(),
            start_normal_12_5hz_pin_trace(Some(ctrl)),
            "{int:?}"
        );
    }
}

/// `INT_CTRL` is written once, and not again while the value stays the
/// same: a second start, a forced read, a third start.
fn int_ctrl_written_once<B: Make>(mode: Mode) {
    let (m, mut dev) = armed::<B>(mode, IntConfig::default());
    dev.set_interrupt(Some(IntConfig::default())); // unchanged
    assert!(start_normal_12_5hz(mode, &mut dev).is_ok());
    assert_eq!(
        m.take(),
        start_normal_12_5hz_pin_trace(None),
        "second start"
    );
    let (p, t, iir) = (OsrP::X1, OsrT::X1, IirFilter::Off);
    assert!(forced(mode, &mut dev, p, t, iir).is_ok());
    assert_eq!(m.take(), forced_x1_full(0x00), "read_forced");
    assert!(start_normal_12_5hz(mode, &mut dev).is_ok());
    assert_eq!(m.take(), start_normal_12_5hz_pin_trace(None), "third start");
}

/// `set_interrupt` drops the forced-read cache, so the next forced read
/// writes the whole configuration, `INT_CTRL` with it.
fn set_interrupt_rewrites_forced_config<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    let (p, t, iir) = (OsrP::X1, OsrT::X1, IirFilter::Off);
    assert!(forced(mode, &mut dev, p, t, iir).is_ok());
    m.take();
    dev.set_interrupt(Some(IntConfig::default()));
    assert!(forced(mode, &mut dev, p, t, iir).is_ok());
    let mut expected = sleep_and_configure(0x00, 0x00).to_vec();
    expected.push(write(REG_INT_CTRL, &[INT_CTRL_DEFAULT]));
    expected.extend(forced_x1_trigger());
    assert_eq!(m.take(), expected);
}

/// `set_interrupt(None)` writes the reset value back at the next start; the
/// start after that is the trace with no interrupt again.
fn set_interrupt_none_unmaps_the_pin<B: Make>(mode: Mode) {
    let (m, mut dev) = armed::<B>(mode, IntConfig::default());
    dev.set_interrupt(None);
    assert!(start_normal_12_5hz(mode, &mut dev).is_ok());
    let mut expected = start_normal_12_5hz_trace();
    expected.insert(4, write(REG_INT_CTRL, &[INT_CTRL_RESET]));
    assert_eq!(m.take(), expected);
    assert!(start_normal_12_5hz(mode, &mut dev).is_ok());
    assert_eq!(m.take(), start_normal_12_5hz_trace());
}

/// `soft_reset` forgets the setting: the chip is back at the reset value,
/// so the next start is the trace with no interrupt, and the pin reads
/// refuse.
fn soft_reset_forgets_the_interrupt<B: Make>(mode: Mode) {
    let (m, mut dev) = armed::<B>(mode, IntConfig::default());
    assert!(soft_reset_call(mode, &mut dev).is_ok());
    m.take();
    assert!(start_normal_12_5hz(mode, &mut dev).is_ok());
    assert_eq!(m.take(), start_normal_12_5hz_trace());
    let r = normal_irq(mode, &mut dev, &m);
    assert!(matches!(r, Err(Error::InvalidConfig)), "{r:?}");
}

/// A watermark of 40 frames with no interrupt set: 280 bytes, `0x18` to
/// `FIFO_WTM_0` and `0x01` to `FIFO_WTM_1`; `INT_CTRL` latches the flags
/// with nothing on the pin.
fn start_fifo_watermark_no_pin<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    assert!(start_fifo_watermark(mode, &mut dev, 40).is_ok());
    assert_eq!(
        m.take(),
        start_fifo_watermark_trace(Some(INT_CTRL_FIFO_NO_PIN), [0x18, 0x01])
    );
}

/// With an interrupt set, FIFO mode maps full and the watermark to the pin,
/// and not data-ready; with no watermark, full alone.
fn start_fifo_watermark_with_pin<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    dev.set_interrupt(Some(IntConfig::default()));
    assert!(start_fifo_watermark(mode, &mut dev, 12).is_ok());
    // ffull_en | fwtm_en | int_latch | int_level; 84 bytes.
    assert_eq!(
        m.take(),
        start_fifo_watermark_trace(Some(0b0001_1110), [0x54, 0x00])
    );
    assert!(start_fifo_watermark(mode, &mut dev, 0).is_ok());
    // ffull_en | int_latch | int_level; no watermark.
    assert_eq!(
        m.take(),
        start_fifo_watermark_trace(Some(0b0001_0110), [0x00, 0x00])
    );
}

/// A watermark above 72 frames is refused before any I/O.
fn start_fifo_watermark_too_high<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    let r = start_fifo_watermark(mode, &mut dev, 73);
    assert!(matches!(r, Err(Error::InvalidConfig)), "{r:?}");
    assert_eq!(m.take(), []);
    // 72 (504 bytes, the full level) is accepted.
    assert!(start_fifo_watermark(mode, &mut dev, 72).is_ok());
    let trace = m.take();
    assert!(
        trace.contains(&write(REG_FIFO_WTM_0, &[0xF8])),
        "{trace:#?}"
    );
    assert!(
        trace.contains(&write(REG_FIFO_WTM_1, &[0x01])),
        "{trace:#?}"
    );
}

/// The pin goes active after two checks: `INT_STATUS` (which releases it),
/// then the sample, compensated to the reference vector. No bus traffic
/// while waiting.
fn read_normal_irq_pin_active<B: Make>(mode: Mode) {
    let (m, mut dev) = armed::<B>(mode, IntConfig::default());
    m.script_pin([false, false, true]);
    m.script(REG_INT_STATUS, [[DRDY]]);
    let meas = normal_irq(mode, &mut dev, &m).unwrap();
    assert_reference(&meas);
    let mut expected = pin_active(mode, true, 2);
    expected.extend([read(REG_INT_STATUS, 1), read(REG_DATA, 6)]);
    assert_eq!(m.take(), expected);
}

/// Active low: the wait is for the low level.
fn read_normal_irq_active_low<B: Make>(mode: Mode) {
    let mut int = IntConfig::default();
    int.polarity = IntPolarity::ActiveLow;
    let (m, mut dev) = armed::<B>(mode, int);
    m.script_pin([true, false]);
    m.script(REG_INT_STATUS, [[DRDY]]);
    assert!(normal_irq(mode, &mut dev, &m).is_ok());
    let mut expected = pin_active(mode, false, 1);
    expected.extend([read(REG_INT_STATUS, 1), read(REG_DATA, 6)]);
    assert_eq!(m.take(), expected);
}

/// The pin never goes active: `Timeout`, and no bus traffic.
fn read_normal_irq_timeout<B: Make>(mode: Mode) {
    let (m, mut dev) = armed::<B>(mode, IntConfig::default());
    m.script_pin([false]);
    let r = normal_irq(mode, &mut dev, &m);
    assert!(matches!(r, Err(Error::Timeout)), "{r:?}");
    assert_eq!(m.take(), pin_timeout(mode, true, 5));
}

/// The pin is active but the chip flagged no data-ready: `Pin`, after one
/// status read and no data read.
fn read_normal_irq_nothing_flagged<B: Make>(mode: Mode) {
    let (m, mut dev) = armed::<B>(mode, IntConfig::default());
    m.script_pin([true]);
    m.script(REG_INT_STATUS, [[0x00]]);
    let r = normal_irq(mode, &mut dev, &m);
    assert!(matches!(r, Err(Error::Pin)), "{r:?}");
    let mut expected = pin_active(mode, true, 0);
    expected.push(read(REG_INT_STATUS, 1));
    assert_eq!(m.take(), expected);
}

/// The pin's HAL fails: `Pin`, and no bus traffic.
fn read_normal_irq_pin_error<B: Make>(mode: Mode) {
    let (m, mut dev) = armed::<B>(mode, IntConfig::default());
    m.fail_pin();
    let r = normal_irq(mode, &mut dev, &m);
    assert!(matches!(r, Err(Error::Pin)), "{r:?}");
    assert_eq!(m.take(), []);
}

/// The pin reads refuse with no I/O: never set; set with no start since;
/// not latched; `read_fifo_irq` in normal mode; `read_normal_irq` in FIFO
/// mode.
fn pin_reads_invalid_config<B: Make>(mode: Mode) {
    let invalid = |r: Result<(), Error<MockError>>| matches!(r, Err(Error::InvalidConfig));
    let mut out = [Measurement::default(); 4];

    let (m, mut dev) = setup::<B>(mode);
    assert!(
        invalid(normal_irq(mode, &mut dev, &m).map(drop)),
        "never set"
    );
    assert!(start_normal_12_5hz(mode, &mut dev).is_ok());
    m.take();
    dev.set_interrupt(Some(IntConfig::default()));
    assert!(
        invalid(normal_irq(mode, &mut dev, &m).map(drop)),
        "no start since"
    );

    let mut non_latched = IntConfig::default();
    non_latched.mode = IntMode::NonLatched;
    let (m, mut dev) = armed::<B>(mode, non_latched);
    assert!(
        invalid(normal_irq(mode, &mut dev, &m).map(drop)),
        "not latched"
    );

    let (m, mut dev) = armed::<B>(mode, IntConfig::default());
    let r = fifo_irq(mode, &mut dev, &m, &mut out);
    assert!(invalid(r.map(drop)), "read_fifo_irq in normal mode");

    let (m, mut dev) = armed_fifo::<B>(mode, 4);
    assert!(
        invalid(normal_irq(mode, &mut dev, &m).map(drop)),
        "read_normal_irq in FIFO mode"
    );
    assert_eq!(m.take(), []);
}

/// `read_fifo_irq`: the pin, the byte count, one burst, then `INT_STATUS`,
/// whose FIFO flags `fifo_status` then reports once. The frames compensate
/// to the reference vector.
fn read_fifo_irq_order<B: Make>(mode: Mode) {
    let (m, mut dev) = armed_fifo::<B>(mode, 2);
    m.script_pin([false, true]);
    m.script(REG_FIFO_LENGTH_0, [fifo_length(14)]);
    m.script(REG_FIFO_DATA, [frames(2)]);
    m.script(REG_INT_STATUS, [[FWM_INT], [0x00]]);
    let mut out = [Measurement::default(); FIFO_MAX_FRAMES];
    assert_eq!(fifo_irq(mode, &mut dev, &m, &mut out).unwrap(), 2);
    assert_reference(&out[0]);
    assert_reference(&out[1]);
    let mut expected = pin_active(mode, true, 1);
    expected.extend([
        read(REG_FIFO_LENGTH_0, 2),
        read(REG_FIFO_DATA, 14),
        read(REG_INT_STATUS, 1),
    ]);
    assert_eq!(m.take(), expected);
    let status = fifo_status_call(mode, &mut dev);
    assert_eq!(
        status,
        FifoStatus {
            watermark: true,
            full: false
        }
    );
    assert_eq!(m.take(), [read(REG_INT_STATUS, 1)]);
    assert_eq!(fifo_status_call(mode, &mut dev), FifoStatus::default());
}

/// `out` smaller than the FIFO: as many frames as fit, in one burst.
fn read_fifo_irq_small_out<B: Make>(mode: Mode) {
    let (m, mut dev) = armed_fifo::<B>(mode, 4);
    m.script_pin([true]);
    m.script(REG_FIFO_LENGTH_0, [fifo_length(35)]);
    m.script(REG_FIFO_DATA, [frames(2)]);
    m.script(REG_INT_STATUS, [[FWM_INT]]);
    let mut out = [Measurement::default(); 2];
    assert_eq!(fifo_irq(mode, &mut dev, &m, &mut out).unwrap(), 2);
    let mut expected = pin_active(mode, true, 0);
    expected.extend([
        read(REG_FIFO_LENGTH_0, 2),
        read(REG_FIFO_DATA, 14),
        read(REG_INT_STATUS, 1),
    ]);
    assert_eq!(m.take(), expected);
}

/// An empty FIFO after the pin: 0 frames, no burst, the status still read.
fn read_fifo_irq_empty<B: Make>(mode: Mode) {
    let (m, mut dev) = armed_fifo::<B>(mode, 4);
    m.script_pin([true]);
    m.script(REG_FIFO_LENGTH_0, [fifo_length(0)]);
    m.script(REG_INT_STATUS, [[0x00]]);
    let mut out = [Measurement::default(); 4];
    assert_eq!(fifo_irq(mode, &mut dev, &m, &mut out).unwrap(), 0);
    let mut expected = pin_active(mode, true, 0);
    expected.extend([read(REG_FIFO_LENGTH_0, 2), read(REG_INT_STATUS, 1)]);
    assert_eq!(m.take(), expected);
}

/// The pin never goes active in FIFO mode: `Timeout`, no bus traffic.
fn read_fifo_irq_timeout<B: Make>(mode: Mode) {
    let (m, mut dev) = armed_fifo::<B>(mode, 4);
    m.script_pin([false]);
    let mut out = [Measurement::default(); 4];
    let r = fifo_irq(mode, &mut dev, &m, &mut out);
    assert!(matches!(r, Err(Error::Timeout)), "{r:?}");
    assert_eq!(m.take(), pin_timeout(mode, true, 5));
}

/// `fifo_status` with no interrupt set: one `INT_STATUS` read per call,
/// each flag reported once, data-ready ignored.
fn fifo_status_flags<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    assert!(start_fifo_watermark(mode, &mut dev, 4).is_ok());
    m.take();
    m.script(REG_INT_STATUS, [[FFULL_INT | DRDY], [FWM_INT], [0x00]]);
    let full = FifoStatus {
        watermark: false,
        full: true,
    };
    assert_eq!(fifo_status_call(mode, &mut dev), full);
    assert_eq!(m.take(), [read(REG_INT_STATUS, 1)]);
    let watermark = FifoStatus {
        watermark: true,
        full: false,
    };
    assert_eq!(fifo_status_call(mode, &mut dev), watermark);
    assert_eq!(fifo_status_call(mode, &mut dev), FifoStatus::default());
}

/// Flags `read_fifo_irq` read are kept, and ORed with the next read.
fn fifo_status_keeps_flags_from_read_fifo_irq<B: Make>(mode: Mode) {
    let (m, mut dev) = armed_fifo::<B>(mode, 4);
    m.script_pin([true]);
    m.script(REG_FIFO_LENGTH_0, [fifo_length(0)]);
    m.script(REG_INT_STATUS, [[FFULL_INT], [FWM_INT], [0x00]]);
    let mut out = [Measurement::default(); 4];
    assert_eq!(fifo_irq(mode, &mut dev, &m, &mut out).unwrap(), 0);
    let both = FifoStatus {
        watermark: true,
        full: true,
    };
    assert_eq!(fifo_status_call(mode, &mut dev), both);
    assert_eq!(fifo_status_call(mode, &mut dev), FifoStatus::default());
}

/// A new start drops the flags kept from before it.
fn start_drops_kept_fifo_flags<B: Make>(mode: Mode) {
    let (m, mut dev) = armed_fifo::<B>(mode, 4);
    m.script_pin([true]);
    m.script(REG_FIFO_LENGTH_0, [fifo_length(0)]);
    m.script(REG_INT_STATUS, [[FFULL_INT], [0x00]]);
    let mut out = [Measurement::default(); 4];
    assert_eq!(fifo_irq(mode, &mut dev, &m, &mut out).unwrap(), 0);
    assert!(start_fifo_watermark(mode, &mut dev, 4).is_ok());
    assert_eq!(fifo_status_call(mode, &mut dev), FifoStatus::default());
}

/// A failed bus transaction surfaces as `Error::Bus`, on either transport.
fn bus_error<B: Make>(mode: Mode) {
    let m = Mock::new(ADDR);
    m.fail();
    let r = new::<B>(&m, mode);
    assert!(matches!(r, Err(Error::Bus(MockError))), "{:?}", r.err());
}

/// `Debug` shows the driver and its interface (the I2C address) and nothing
/// else; the mock bus and delay don't implement `Debug`, so it needs neither.
fn debug_shows_the_interface<B: Make + core::fmt::Debug>(mode: Mode) {
    let (_m, dev) = setup::<B>(mode);
    let want = if on_spi() {
        "Bmp390 { bus: SpiInterface { .. }, .. }"
    } else {
        "Bmp390 { bus: I2cInterface { addr: 0x77, .. }, .. }"
    };
    assert_eq!(format!("{dev:?}"), want);
}

transports!(
    spi_dummy = 1;
    bus_error,
    debug_shows_the_interface,
    new_trace,
    new_bmp388,
    new_wrong_chip_id,
    read_forced_reference_vector,
    read_forced_polls_until_ready,
    read_forced_needs_both_ready_bits,
    read_forced_timeout,
    read_forced_repeat_skips_config,
    read_forced_new_settings_rewrite_config,
    read_forced_after_timeout_rewrites_config,
    read_forced_after_start_normal,
    start_normal,
    start_normal_conf_err,
    start_normal_stale_conf_err,
    start_normal_ignores_other_errors,
    start_normal_rejected_up_front,
    read_normal,
    read_normal_timeout,
    read_normal_zero_timeout_ready,
    read_normal_zero_timeout_not_ready,
    sleep,
    soft_reset,
    read_forced_after_soft_reset,
    read_temperature,
    read_temperature_clears_forced_cache,
    read_temperature_timeout,
    release,
    get_measurement_presets,
    start_fifo_streaming,
    start_fifo_stop_on_full_filtered,
    start_fifo_rejected_up_front,
    start_fifo_conf_err,
    start_fifo_twice,
    fifo_off_after_start_fifo,
    fifo_flag_after_soft_reset_and_sleep,
    fifo_count,
    read_fifo_partial,
    read_fifo_full,
    read_fifo_clamps_to_output_buffer,
    read_fifo_skips_control_frame,
    read_fifo_empty,
    read_fifo_stops_at_empty_frame,
    read_fifo_bus_error,
    set_interrupt_then_start_normal,
    int_config_fields,
    int_ctrl_written_once,
    set_interrupt_rewrites_forced_config,
    set_interrupt_none_unmaps_the_pin,
    soft_reset_forgets_the_interrupt,
    start_fifo_watermark_no_pin,
    start_fifo_watermark_with_pin,
    start_fifo_watermark_too_high,
    read_normal_irq_pin_active,
    read_normal_irq_active_low,
    read_normal_irq_timeout,
    read_normal_irq_nothing_flagged,
    read_normal_irq_pin_error,
    pin_reads_invalid_config,
    read_fifo_irq_order,
    read_fifo_irq_small_out,
    read_fifo_irq_empty,
    read_fifo_irq_timeout,
    fifo_status_flags,
    fifo_status_keeps_flags_from_read_fifo_irq,
    start_drops_kept_fifo_flags,
);

// SPI only: the wire bytes, written out with no framing helper.
both_modes!(new_spi_wire);
