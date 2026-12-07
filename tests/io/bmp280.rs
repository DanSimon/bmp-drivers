//! BMP280 sequence tests. Registers and bytes are from the BMP280 datasheet
//! (BST-BMP280-DS001, section 4.3 memory map), not the driver's constants.

use bmp_drivers::Error;
use bmp_drivers::bmp280::{Bmp280, IirFilter, OsrP, OsrT, StandbyTime};
#[cfg(feature = "async")]
use bmp_drivers::generic::GetMeasurementAsync;
use bmp_drivers::generic::{GetMeasurement, SampleSettings};

use crate::mock::*;

/// I2C address with SDO tied to GND.
const ADDR: u8 = 0x76;
/// `id` register and the value a BMP280 reports in it.
const REG_ID: u8 = 0xD0;
const CHIP_ID: u8 = 0x58;
/// `reset` register and the soft-reset word.
const REG_RESET: u8 = 0xE0;
const RESET_WORD: u8 = 0xB6;
/// `status` register, its `measuring[3]` bit and its `im_update[0]` bit.
const REG_STATUS: u8 = 0xF3;
const MEASURING: u8 = 0x08;
const IM_UPDATE: u8 = 0x01;
/// `ctrl_meas`: `osrs_t[7:5] osrs_p[4:2] mode[1:0]`; mode 00 is Sleep.
const REG_CTRL_MEAS: u8 = 0xF4;
/// `ctrl_meas` with mode Sleep (and both measurements skipped).
const SLEEP: u8 = 0b000_000_00;
/// `config`: `t_sb[7:5] filter[4:2] spi3w_en[0]`.
const REG_CONFIG: u8 = 0xF5;
/// `press_msb`, start of the 6-byte press + temp burst.
const REG_PRESS_MSB: u8 = 0xF7;
/// `temp_msb`, start of the 3 temperature bytes.
const REG_TEMP_MSB: u8 = 0xFA;
/// `calib00`, start of the 24-byte trim block (`dig_T1` … `dig_P9`).
const REG_CALIB00: u8 = 0x88;

/// The driver over transport `B`.
type Dev<B> = Bmp280<B, MockDelay>;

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
            Bmp280::new(m.i2c(), m.delay(), ADDR),
            Bmp280::new_async(m.i2c(), m.delay(), ADDR),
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
            Bmp280::new_spi(m.spi(), m.delay()),
            Bmp280::new_spi_async(m.spi(), m.delay())
        )
    }
    fn release(dev: Dev<Self>) -> (MockSpi, MockDelay) {
        dev.release()
    }
}

/// The datasheet's worked-example trim values (section 8.2), little-endian.
fn datasheet_calib() -> [u8; 24] {
    let words: [u16; 12] = [
        27504,
        26435,
        -1000i16 as u16,
        36477,
        -10685i16 as u16,
        3024,
        2855,
        140,
        -7i16 as u16,
        15500,
        -14600i16 as u16,
        6000,
    ];
    let mut buf = [0u8; 24];
    for (i, w) in words.iter().enumerate() {
        buf[2 * i..2 * i + 2].copy_from_slice(&w.to_le_bytes());
    }
    buf
}

/// The datasheet's worked-example raw values (adc_P = 415148, adc_T = 519888)
/// as the sensor reports them: 20-bit values, MSB / LSB / XLSB[7:4].
fn datasheet_data() -> [u8; 6] {
    let pack = |v: u32| [(v >> 12) as u8, (v >> 4) as u8, ((v & 0xF) << 4) as u8];
    let (p, t) = (pack(415148), pack(519888));
    [p[0], p[1], p[2], t[0], t[1], t[2]]
}

/// Builds the driver over transport `B` in `mode`.
fn new<B: Make>(m: &Mock, mode: Mode) -> Result<Dev<B>, Error<MockError>> {
    B::new(m, mode)
}

/// Returns a chip that answers the constructor and reports no conversion
/// running, and the driver built on it, with the log drained.
fn setup<B: Make>(mode: Mode) -> (Mock, Dev<B>) {
    let m = Mock::new(ADDR);
    m.script(REG_ID, [[CHIP_ID]]);
    m.script(REG_CALIB00, [datasheet_calib()]);
    m.script(REG_STATUS, [[0x00]]);
    m.script(REG_PRESS_MSB, [datasheet_data()]);
    let dev = new::<B>(&m, mode).unwrap();
    m.take();
    (m, dev)
}

fn new_trace<B: Make>(mode: Mode) {
    let m = Mock::new(ADDR);
    m.script(REG_ID, [[CHIP_ID]]);
    m.script(REG_STATUS, [[0x00]]);
    m.script(REG_CALIB00, [datasheet_calib()]);
    assert!(new::<B>(&m, mode).is_ok());
    assert_eq!(
        m.take(),
        [
            read(REG_ID, 1),
            write(REG_RESET, &[RESET_WORD]),
            delay_ms(2), // t_startup
            read(REG_STATUS, 1),
            read(REG_CALIB00, 24),
        ]
    );
}

/// The trim registers are read only once `im_update` has cleared.
fn new_waits_for_nvm_copy<B: Make>(mode: Mode) {
    let m = Mock::new(ADDR);
    m.script(REG_ID, [[CHIP_ID]]);
    m.script(REG_STATUS, [[IM_UPDATE], [IM_UPDATE], [IM_UPDATE], [0x00]]);
    m.script(REG_CALIB00, [datasheet_calib()]);
    assert!(new::<B>(&m, mode).is_ok());
    let mut expected = vec![
        read(REG_ID, 1),
        write(REG_RESET, &[RESET_WORD]),
        delay_ms(2),
    ];
    expected.extend(polls(REG_STATUS, 3));
    expected.extend([read(REG_STATUS, 1), read(REG_CALIB00, 24)]);
    assert_eq!(m.take(), expected);
}

/// A copy that never finishes is an error, and the trim registers are never
/// read.
fn new_nvm_copy_stuck<B: Make>(mode: Mode) {
    let m = Mock::new(ADDR);
    m.script(REG_ID, [[CHIP_ID]]);
    m.script(REG_STATUS, [[IM_UPDATE]]);
    let r = new::<B>(&m, mode);
    assert!(matches!(r, Err(Error::NvmError)), "{:?}", r.err());
    let mut expected = vec![
        read(REG_ID, 1),
        write(REG_RESET, &[RESET_WORD]),
        delay_ms(2),
    ];
    expected.extend(timed_out(REG_STATUS, 10));
    assert_eq!(m.take(), expected);
}

/// `measuring` doesn't hold up the constructor: only `im_update` does.
fn new_ignores_measuring<B: Make>(mode: Mode) {
    let m = Mock::new(ADDR);
    m.script(REG_ID, [[CHIP_ID]]);
    m.script(REG_STATUS, [[MEASURING]]);
    m.script(REG_CALIB00, [datasheet_calib()]);
    assert!(new::<B>(&m, mode).is_ok());
    assert!(
        m.take()
            .ends_with(&[read(REG_STATUS, 1), read(REG_CALIB00, 24)])
    );
}

fn new_wrong_chip_id<B: Make>(mode: Mode) {
    let m = Mock::new(ADDR);
    m.script(REG_ID, [[0x60]]); // a BME280
    assert_eq!(new::<B>(&m, mode).unwrap_err(), Error::InvalidChipId(0x60));
    assert_eq!(m.take(), [read(REG_ID, 1)]);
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

/// Returns the full `read_forced` trace with no wait for `measuring`: Sleep,
/// `config`, then the forced `ctrl_meas`.
fn forced_full(config: u8, ctrl_meas: u8) -> Vec<Event> {
    vec![
        write(REG_CTRL_MEAS, &[SLEEP]),
        write(REG_CONFIG, &[config]),
        write(REG_CTRL_MEAS, &[ctrl_meas]),
        delay_ms(2),
        read(REG_STATUS, 1),
        read(REG_PRESS_MSB, 6),
    ]
}

/// A repeat `read_forced` with unchanged settings only starts the
/// conversion: the chip still holds `config` from the last read.
fn read_forced_repeat_skips_config<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    let (p, t, iir) = (OsrP::X4, OsrT::X1, IirFilter::Coeff4);
    assert!(forced(mode, &mut dev, p, t, iir).is_ok());
    assert_eq!(m.take(), forced_full(0b000_010_00, 0b001_011_01));
    let meas = forced(mode, &mut dev, p, t, iir).unwrap();
    assert!((meas.temperature - 25.08).abs() < 0.01, "{meas:?}");
    assert_eq!(
        m.take(),
        [
            write(REG_CTRL_MEAS, &[0b001_011_01]), // T ×1, P ×4, forced
            delay_ms(2),
            read(REG_STATUS, 1),
            read(REG_PRESS_MSB, 6),
        ]
    );
}

/// Changing any setting rewrites the configuration.
fn read_forced_new_settings_rewrite_config<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    let (p, t) = (OsrP::X4, OsrT::X1);
    assert!(forced(mode, &mut dev, p, t, IirFilter::Coeff4).is_ok());
    m.take();
    assert!(forced(mode, &mut dev, p, t, IirFilter::Coeff2).is_ok());
    assert_eq!(m.take(), forced_full(0b000_001_00, 0b001_011_01)); // filter ×2
    assert!(forced(mode, &mut dev, OsrP::X8, t, IirFilter::Coeff2).is_ok());
    assert_eq!(m.take(), forced_full(0b000_001_00, 0b001_100_01)); // P ×8
}

/// After a failed read the chip's state is unknown: the next read rewrites
/// everything, even with the same settings.
fn read_forced_after_timeout_rewrites_config<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    let (p, t, iir) = (OsrP::X1, OsrT::X1, IirFilter::Off);
    assert!(forced(mode, &mut dev, p, t, iir).is_ok());
    m.script(REG_STATUS, [[MEASURING]]);
    let r = forced(mode, &mut dev, p, t, iir);
    assert!(matches!(r, Err(Error::Timeout)), "{r:?}");
    m.script(REG_STATUS, [[0x00]]);
    m.take();
    assert!(forced(mode, &mut dev, p, t, iir).is_ok());
    assert_eq!(m.take(), forced_full(0b000_000_00, 0b001_001_01));
}

fn read_forced_polls_until_ready<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_STATUS, [[MEASURING], [MEASURING], [0x00]]);
    let r = dispatch!(
        mode,
        dev.read_forced(OsrP::X4, OsrT::X1, IirFilter::Coeff4),
        dev.read_forced_async(OsrP::X4, OsrT::X1, IirFilter::Coeff4),
    );
    assert!(r.is_ok());
    assert_eq!(
        m.take(),
        [
            write(REG_CTRL_MEAS, &[SLEEP]),
            write(REG_CONFIG, &[0b000_010_00]),    // filter ×4
            write(REG_CTRL_MEAS, &[0b001_011_01]), // T ×1, P ×4, forced
            delay_ms(2),
            read(REG_STATUS, 1),
            delay_ms(1),
            read(REG_STATUS, 1),
            delay_ms(1),
            read(REG_STATUS, 1),
            read(REG_PRESS_MSB, 6),
        ]
    );
}

fn read_forced_datasheet_example<B: Make>(mode: Mode) {
    let (_m, mut dev) = setup::<B>(mode);
    let r = dispatch!(
        mode,
        dev.read_forced(OsrP::X1, OsrT::X1, IirFilter::Off),
        dev.read_forced_async(OsrP::X1, OsrT::X1, IirFilter::Off),
    );
    let meas = r.unwrap();
    // Datasheet section 8.2 worked example, same tolerance as the unit test.
    assert!((meas.temperature - 25.08).abs() < 0.01, "{meas:?}");
    assert!((meas.pressure - 100653.25).abs() < 0.5, "{meas:?}");
}

fn read_forced_timeout<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_STATUS, [[MEASURING]]);
    let r = dispatch!(
        mode,
        dev.read_forced(OsrP::X1, OsrT::X1, IirFilter::Off),
        dev.read_forced_async(OsrP::X1, OsrT::X1, IirFilter::Off),
    );
    assert!(matches!(r, Err(Error::Timeout)), "{r:?}");
    let mut expected = vec![
        write(REG_CTRL_MEAS, &[SLEEP]),
        write(REG_CONFIG, &[0b000_000_00]),
        write(REG_CTRL_MEAS, &[0b001_001_01]),
        delay_ms(2),
    ];
    expected.extend(timed_out(REG_STATUS, 200));
    assert_eq!(m.take(), expected);
}

fn start_normal<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    let (sb, p, t, iir) = (StandbyTime::Ms250, OsrP::X16, OsrT::X2, IirFilter::Coeff16);
    let r = dispatch!(
        mode,
        dev.start_normal(sb, p, t, iir),
        dev.start_normal_async(sb, p, t, iir),
    );
    assert!(r.is_ok());
    assert_eq!(
        m.take(),
        [
            write(REG_CTRL_MEAS, &[SLEEP]),
            write(REG_CONFIG, &[0b011_100_00]), // t_sb 250 ms, filter ×16
            write(REG_CTRL_MEAS, &[0b010_101_11]), // T ×2, P ×16, normal
        ]
    );
}

/// Starts Normal mode with t_sb 250 ms, T ×2, P ×16, filter ×16, for the
/// reconfiguration tests, and drains the log.
fn start_normal_default<B: Make>(m: &Mock, dev: &mut Dev<B>, mode: Mode) {
    let (sb, p, t, iir) = (StandbyTime::Ms250, OsrP::X16, OsrT::X2, IirFilter::Coeff16);
    let r = dispatch!(
        mode,
        dev.start_normal(sb, p, t, iir),
        dev.start_normal_async(sb, p, t, iir),
    );
    assert!(r.is_ok());
    m.take();
}

/// Reconfiguring a running Normal mode goes through Sleep before `config`.
fn start_normal_after_start_normal<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    start_normal_default(&m, &mut dev, mode);
    let (sb, p, t, iir) = (StandbyTime::Ms1000, OsrP::X4, OsrT::X1, IirFilter::Coeff2);
    let r = dispatch!(
        mode,
        dev.start_normal(sb, p, t, iir),
        dev.start_normal_async(sb, p, t, iir),
    );
    assert!(r.is_ok());
    assert_eq!(
        m.take(),
        [
            write(REG_CTRL_MEAS, &[SLEEP]),
            write(REG_CONFIG, &[0b101_001_00]), // t_sb 1000 ms, filter ×2
            write(REG_CTRL_MEAS, &[0b001_011_11]), // T ×1, P ×4, normal
        ]
    );
}

/// A one-shot read out of a running Normal mode goes through Sleep before
/// `config`, even with the settings of a forced read before `start_normal`.
fn read_forced_after_start_normal<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    let (p, t, iir) = (OsrP::X1, OsrT::X1, IirFilter::Off);
    assert!(forced(mode, &mut dev, p, t, iir).is_ok());
    start_normal_default(&m, &mut dev, mode);
    assert!(forced(mode, &mut dev, p, t, iir).is_ok());
    // Filter off; T ×1, P ×1, forced.
    assert_eq!(m.take(), forced_full(0b000_000_00, 0b001_001_01));
}

fn read_normal<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_STATUS, [[MEASURING], [0x00]]);
    let r = dispatch!(mode, dev.read_normal(5), dev.read_normal_async(5));
    let meas = r.unwrap();
    assert!((meas.temperature - 25.08).abs() < 0.01, "{meas:?}");
    assert_eq!(
        m.take(),
        [
            read(REG_STATUS, 1),
            delay_ms(1),
            read(REG_STATUS, 1),
            read(REG_PRESS_MSB, 6),
        ]
    );
}

fn read_normal_timeout<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_STATUS, [[MEASURING]]);
    let r = dispatch!(mode, dev.read_normal(5), dev.read_normal_async(5));
    assert!(matches!(r, Err(Error::Timeout)), "{r:?}");
    assert_eq!(m.take(), timed_out(REG_STATUS, 5));
}

/// A zero timeout still checks once: a sample is read if no conversion is
/// running right now.
fn read_normal_zero_timeout_ready<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_STATUS, [[0x00]]);
    let r = dispatch!(mode, dev.read_normal(0), dev.read_normal_async(0));
    assert!(r.is_ok(), "{r:?}");
    assert_eq!(m.take(), [read(REG_STATUS, 1), read(REG_PRESS_MSB, 6)]);
}

/// A zero timeout with a conversion running times out without waiting.
fn read_normal_zero_timeout_busy<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_STATUS, [[MEASURING]]);
    let r = dispatch!(mode, dev.read_normal(0), dev.read_normal_async(0));
    assert!(matches!(r, Err(Error::Timeout)), "{r:?}");
    assert_eq!(m.take(), [read(REG_STATUS, 1)]);
}

fn sleep<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_CTRL_MEAS, [[0b101_011_11]]);
    let r = dispatch!(mode, dev.sleep(), dev.sleep_async());
    assert!(r.is_ok());
    // Mode bits cleared, oversampling kept.
    assert_eq!(
        m.take(),
        [
            read(REG_CTRL_MEAS, 1),
            write(REG_CTRL_MEAS, &[0b101_011_00])
        ]
    );
}

/// `release` hands back the bus and delay the driver was built on, and
/// touches neither.
fn release<B: Make>(mode: Mode) {
    let (m, dev) = setup::<B>(mode);
    assert_released(&m, B::release(dev));
}

fn get_measurement_presets<B: Make>(mode: Mode) {
    // (preset, config, ctrl_meas)
    let cases = [
        (SampleSettings::Fast, 0b000_000_00, 0b001_001_01), // T ×1, P ×1, filter off
        (SampleSettings::Balanced, 0b000_010_00, 0b001_011_01), // T ×1, P ×4, filter ×4
        (SampleSettings::HighRes, 0b000_011_00, 0b010_100_01), // T ×2, P ×8, filter ×8
        (SampleSettings::UltraHighRes, 0b000_100_00, 0b011_101_01), // T ×4, P ×16, filter ×16
    ];
    for (preset, config, ctrl_meas) in cases {
        let (m, mut dev) = setup::<B>(mode);
        let r = dispatch!(
            mode,
            dev.get_measurement(preset),
            dev.get_measurement_async(preset),
        );
        assert!(r.is_ok(), "{preset:?}");
        assert_eq!(
            m.take(),
            [
                write(REG_CTRL_MEAS, &[SLEEP]),
                write(REG_CONFIG, &[config]),
                write(REG_CTRL_MEAS, &[ctrl_meas]),
                delay_ms(2),
                read(REG_STATUS, 1),
                read(REG_PRESS_MSB, 6),
            ],
            "{preset:?}"
        );
    }
}

/// The constructor over SPI, in raw bytes (BST-BMP280-DS001 §5.3): a read
/// sends the register address as it is (every one is `0x80` or above), a
/// write clears bit 7, and no dummy byte follows. Nothing comes before the
/// chip ID read: CSB going low selects SPI at once.
fn new_spi_wire(mode: Mode) {
    let m = Mock::new(ADDR);
    m.script(REG_ID, [[CHIP_ID]]);
    m.script(REG_STATUS, [[0x00]]);
    m.script(REG_CALIB00, [datasheet_calib()]);
    assert!(new::<SpiBus>(&m, mode).is_ok());
    assert_eq!(
        m.take(),
        [
            spi(&[0xD0], 1),       // read id
            spi(&[0x60, 0xB6], 0), // write reset
            delay_ms(2),
            spi(&[0xF3], 1),  // read status
            spi(&[0x88], 24), // read calib00..calib23
        ]
    );
}

/// Runs `soft_reset` through the mode under test.
fn soft_reset_call<B: Make>(mode: Mode, dev: &mut Dev<B>) -> Result<(), Error<MockError>> {
    dispatch!(mode, dev.soft_reset(), dev.soft_reset_async())
}

/// `soft_reset` is the constructor's reset: the reset word, the start-up
/// time, then the wait for the NVM copy. The calibration is not read again.
fn soft_reset<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    assert!(soft_reset_call(mode, &mut dev).is_ok());
    assert_eq!(
        m.take(),
        [
            write(REG_RESET, &[RESET_WORD]),
            delay_ms(2), // t_startup
            read(REG_STATUS, 1),
        ]
    );
}

/// A copy that never finishes is an error, as in the constructor.
fn soft_reset_nvm_copy_stuck<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_STATUS, [[IM_UPDATE]]);
    let r = soft_reset_call(mode, &mut dev);
    assert!(matches!(r, Err(Error::NvmError)), "{r:?}");
    let mut expected = vec![write(REG_RESET, &[RESET_WORD]), delay_ms(2)];
    expected.extend(timed_out(REG_STATUS, 10));
    assert_eq!(m.take(), expected);
}

/// The reset puts every register back to its reset value: the next forced
/// read writes its whole configuration, even with unchanged settings.
fn read_forced_after_soft_reset<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    let (p, t, iir) = (OsrP::X4, OsrT::X1, IirFilter::Coeff4);
    assert!(forced(mode, &mut dev, p, t, iir).is_ok());
    assert!(soft_reset_call(mode, &mut dev).is_ok());
    m.take();
    assert!(forced(mode, &mut dev, p, t, iir).is_ok());
    assert_eq!(m.take(), forced_full(0b000_010_00, 0b001_011_01));
}

/// Runs `read_temperature` through the mode under test.
fn temperature<B: Make>(mode: Mode, dev: &mut Dev<B>, t: OsrT) -> Result<f32, Error<MockError>> {
    dispatch!(mode, dev.read_temperature(t), dev.read_temperature_async(t),)
}

/// `read_temperature` runs one forced conversion with `osrs_p = 000`
/// (pressure skipped) and the filter off, then reads only the 3 temperature
/// bytes.
fn read_temperature<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_TEMP_MSB, [&datasheet_data()[3..]]);
    m.script(REG_STATUS, [[MEASURING], [0x00]]);
    let t = temperature(mode, &mut dev, OsrT::X2).unwrap();
    assert!((t - 25.08).abs() < 0.01, "{t}");
    assert_eq!(
        m.take(),
        [
            write(REG_CTRL_MEAS, &[SLEEP]),
            write(REG_CONFIG, &[0b000_000_00]),    // filter off
            write(REG_CTRL_MEAS, &[0b010_000_01]), // T ×2, P skipped, forced
            delay_ms(2),
            read(REG_STATUS, 1),
            delay_ms(1),
            read(REG_STATUS, 1),
            read(REG_TEMP_MSB, 3),
        ]
    );
}

/// A repeat writes its configuration again, and so does the next
/// `read_forced`, even with the settings of the last one.
fn read_temperature_clears_forced_cache<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_TEMP_MSB, [&datasheet_data()[3..]]);
    let (p, t, iir) = (OsrP::X4, OsrT::X1, IirFilter::Coeff4);
    assert!(forced(mode, &mut dev, p, t, iir).is_ok());
    m.take();
    for _ in 0..2 {
        assert!(temperature(mode, &mut dev, OsrT::X1).is_ok());
        assert_eq!(
            m.take(),
            [
                write(REG_CTRL_MEAS, &[SLEEP]),
                write(REG_CONFIG, &[0b000_000_00]),
                write(REG_CTRL_MEAS, &[0b001_000_01]),
                delay_ms(2),
                read(REG_STATUS, 1),
                read(REG_TEMP_MSB, 3),
            ]
        );
    }
    assert!(forced(mode, &mut dev, p, t, iir).is_ok());
    assert_eq!(m.take(), forced_full(0b000_010_00, 0b001_011_01));
}

fn read_temperature_timeout<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_STATUS, [[MEASURING]]);
    let r = temperature(mode, &mut dev, OsrT::X1);
    assert!(matches!(r, Err(Error::Timeout)), "{r:?}");
    let mut expected = vec![
        write(REG_CTRL_MEAS, &[SLEEP]),
        write(REG_CONFIG, &[0b000_000_00]),
        write(REG_CTRL_MEAS, &[0b001_000_01]),
        delay_ms(2),
    ];
    expected.extend(timed_out(REG_STATUS, 200));
    assert_eq!(m.take(), expected);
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
        "Bmp280 { bus: SpiInterface { .. }, .. }"
    } else {
        "Bmp280 { bus: I2cInterface { addr: 0x76, .. }, .. }"
    };
    assert_eq!(format!("{dev:?}"), want);
}

transports!(
    spi_dummy = 0;
    bus_error,
    debug_shows_the_interface,
    new_trace,
    new_waits_for_nvm_copy,
    new_nvm_copy_stuck,
    new_ignores_measuring,
    new_wrong_chip_id,
    read_forced_polls_until_ready,
    read_forced_datasheet_example,
    read_forced_timeout,
    read_forced_repeat_skips_config,
    read_forced_new_settings_rewrite_config,
    read_forced_after_timeout_rewrites_config,
    start_normal,
    start_normal_after_start_normal,
    read_forced_after_start_normal,
    read_normal,
    read_normal_timeout,
    read_normal_zero_timeout_ready,
    read_normal_zero_timeout_busy,
    sleep,
    soft_reset,
    soft_reset_nvm_copy_stuck,
    read_forced_after_soft_reset,
    read_temperature,
    read_temperature_clears_forced_cache,
    read_temperature_timeout,
    release,
    get_measurement_presets,
);

// SPI only: the wire bytes, written out with no framing helper.
both_modes!(new_spi_wire);
