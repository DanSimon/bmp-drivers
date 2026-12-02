//! BMP581 sequence tests, including FIFO draining and the INT pin reads. Registers and bytes are
//! from the BMP581 datasheet (BST-BMP581-DS004, section 7 register map), not
//! the driver's constants.

use bmp_drivers::bmp581::{
    Bmp581, FIFO_MAX_FRAMES, FifoConfig, FifoDecimation, FifoMode, FifoStatus, IirFilter,
    IntConfig, IntDrive, IntMode, IntPolarity, Odr, OorCountLimit, OsrP, OsrT, OutOfRange,
};
#[cfg(feature = "async")]
use bmp_drivers::generic::GetMeasurementAsync;
use bmp_drivers::generic::{GetMeasurement, SampleSettings};
use bmp_drivers::{Error, Measurement};

use crate::mock::*;

/// I2C address with SDO tied to GND.
const ADDR: u8 = 0x46;
/// `CHIP_ID` register and the value a BMP581 reports in it.
const REG_CHIP_ID: u8 = 0x01;
const CHIP_ID: u8 = 0x50;
/// The value a BMP585 reports in `CHIP_ID`.
const CHIP_ID_BMP585: u8 = 0x51;
/// `CMD` register and the soft-reset command.
const REG_CMD: u8 = 0x7E;
const SOFT_RESET: u8 = 0xB6;
/// `TEMP_DATA_XLSB`, start of the 6-byte temp + press burst (XLSB first).
const REG_TEMP_DATA_XLSB: u8 = 0x1D;
/// `INT_SOURCE`: `oor_p_en[3] fifo_ths_en[2] fifo_full_en[1]
/// drdy_data_reg_en[0]`.
const REG_INT_SOURCE: u8 = 0x15;
/// `FIFO_CONFIG`: `fifo_mode[5] fifo_threshold[4:0]`.
const REG_FIFO_CONFIG: u8 = 0x16;
/// `FIFO_COUNT`: `fifo_count[5:0]`.
const REG_FIFO_COUNT: u8 = 0x17;
/// `FIFO_SEL`: `fifo_dec_sel[4:2] fifo_frame_sel[1:0]`.
const REG_FIFO_SEL: u8 = 0x18;
/// `INT_STATUS`: `por[4] oor_p[3] fifo_ths[2] fifo_full[1] drdy_data_reg[0]`.
const REG_INT_STATUS: u8 = 0x27;
const DRDY: u8 = 0x01;
const OOR_P: u8 = 1 << 3;
/// `STATUS`: `status_nvm_err[2] status_nvm_rdy[1]`.
const REG_STATUS: u8 = 0x28;
const NVM_RDY: u8 = 1 << 1;
const NVM_ERR: u8 = 1 << 2;
/// `FIFO_DATA`: 6-byte frames, read back to back in one burst.
const REG_FIFO_DATA: u8 = 0x29;
/// `DSP_CONFIG`: `oor_sel_iir_p[7] fifo_sel_iir_p[6] shdw_sel_iir_p[5]
/// fifo_sel_iir_t[4] shdw_sel_iir_t[3] iir_flush_forced_en[2] comp_pt_en[1:0]`.
const REG_DSP_CONFIG: u8 = 0x30;
/// `DSP_CONFIG` with compensation on and every output taken before the IIR
/// (the reset value).
const DSP_UNFILTERED: u8 = 0b0000_0011;
/// `DSP_CONFIG` with compensation on and filtered pressure in the data
/// registers and the FIFO.
const DSP_FILTERED_P: u8 = 0b0110_0011;
/// `DSP_CONFIG` with compensation on and filtered temperature in the data
/// registers and the FIFO.
const DSP_FILTERED_T: u8 = 0b0001_1011;
/// `DSP_IIR`: `set_iir_p[5:3] set_iir_t[2:0]`.
const REG_DSP_IIR: u8 = 0x31;
/// `OOR_THR_P_LSB`, `OOR_THR_P_MSB`: the out-of-range reference, bits 15:0.
const REG_OOR_THR_P_LSB: u8 = 0x32;
const REG_OOR_THR_P_MSB: u8 = 0x33;
/// `OOR_RANGE`: the window half-width in Pa.
const REG_OOR_RANGE: u8 = 0x34;
/// `OOR_CONFIG`: `cnt_lim[7:6] oor_thr_p_16[0]`.
const REG_OOR_CONFIG: u8 = 0x35;
/// `OSR_CONFIG`: `press_en[6] osr_p[5:3] osr_t[2:0]`.
const REG_OSR_CONFIG: u8 = 0x36;
/// `ODR_CONFIG`: `deep_dis[7] odr[6:2] pwr_mode[1:0]`.
const REG_ODR_CONFIG: u8 = 0x37;
/// `OSR_EFF`: `odr_is_valid[7] osr_p_eff[5:3] osr_t_eff[2:0]`.
const REG_OSR_EFF: u8 = 0x38;
const ODR_IS_VALID: u8 = 1 << 7;
/// `ODR_CONFIG` in standby with deep standby allowed, as `sleep` writes it.
const ODR_STANDBY: u8 = 0b0_00000_00;
/// An empty FIFO slot reads as all `0x7F`.
const FIFO_EMPTY_FRAME: [u8; 6] = [0x7F; 6];

/// The driver over transport `B`.
type Dev<B> = Bmp581<B, MockDelay>;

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
            Bmp581::new(m.i2c(), m.delay(), ADDR),
            Bmp581::new_async(m.i2c(), m.delay(), ADDR),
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
            Bmp581::new_spi(m.spi(), m.delay()),
            Bmp581::new_spi_async(m.spi(), m.delay())
        )
    }
    fn release(dev: Dev<Self>) -> (MockSpi, MockDelay) {
        dev.release()
    }
}

/// A 6-byte temp + press frame (each 24-bit, XLSB first) for `temp_c` /
/// `press_pa`: temperature in 1/2^16 °C, pressure in 1/2^6 Pa.
fn frame(temp_c: i32, press_pa: i32) -> [u8; 6] {
    let t = ((temp_c * 65536) as u32).to_le_bytes();
    let p = ((press_pa * 64) as u32).to_le_bytes();
    [t[0], t[1], t[2], p[0], p[1], p[2]]
}

/// Builds the driver over transport `B` in `mode`.
fn new<B: Make>(m: &Mock, mode: Mode) -> Result<Dev<B>, Error<MockError>> {
    B::new(m, mode)
}

/// A mock whose chip answers the constructor successfully.
fn chip() -> Mock {
    let m = Mock::new(ADDR);
    m.script(REG_CHIP_ID, [[CHIP_ID]]);
    m.script(REG_STATUS, [[NVM_RDY]]);
    m.script(REG_INT_STATUS, [[DRDY]]);
    m.script(REG_TEMP_DATA_XLSB, [frame(21, 100_000)]);
    m.script(REG_OSR_EFF, [[ODR_IS_VALID]]);
    m
}

/// A chip that answers the constructor and reports data ready, the driver
/// built on it, and the log drained.
fn setup<B: Make>(mode: Mode) -> (Mock, Dev<B>) {
    let m = chip();
    let dev = new::<B>(&m, mode).unwrap();
    m.take();
    (m, dev)
}

/// What `sleep` does: standby, then 3 ms.
fn sleep_events() -> [Event; 2] {
    [write(REG_ODR_CONFIG, &[ODR_STANDBY]), delay_ms(3)]
}

/// `sleep`, then the OSR / DSP config / IIR / interrupt-source writes.
fn sleep_and_configure(osr: u8, dsp: u8, iir: u8) -> Vec<Event> {
    let mut ev = sleep_events().to_vec();
    ev.extend([
        write(REG_OSR_CONFIG, &[osr]),
        write(REG_DSP_CONFIG, &[dsp]),
        write(REG_DSP_IIR, &[iir]),
        write(REG_INT_SOURCE, &[0x01]),
    ]);
    ev
}

/// `sleep`, then the OSR / DSP config / IIR writes and the FIFO-mode
/// interrupt sources `src`, after the discarded `INT_STATUS` read that drops
/// flags from before the start.
fn sleep_and_configure_fifo(osr: u8, dsp: u8, iir: u8, src: u8) -> Vec<Event> {
    let mut ev = sleep_events().to_vec();
    ev.extend([
        write(REG_OSR_CONFIG, &[osr]),
        write(REG_DSP_CONFIG, &[dsp]),
        write(REG_DSP_IIR, &[iir]),
        read(REG_INT_STATUS, 1),
        write(REG_INT_SOURCE, &[src]),
    ]);
    ev
}

/// `INT_SOURCE` in FIFO mode with no interrupt set and no watermark:
/// data-ready and FIFO full.
const SRC_FIFO_NO_PIN: u8 = 0b0000_0011;

/// `sleep`, then the configuration with the datasheet's out-of-range example
/// (97 150 Pa ± 50 Pa, count limit 1): the OOR registers after `DSP_IIR`,
/// and both status sources enabled.
fn sleep_and_configure_oor(osr: u8, dsp: u8, iir: u8) -> Vec<Event> {
    let mut ev = sleep_events().to_vec();
    ev.extend([
        write(REG_OSR_CONFIG, &[osr]),
        write(REG_DSP_CONFIG, &[dsp]),
        write(REG_DSP_IIR, &[iir]),
        write(REG_OOR_THR_P_LSB, &[0x7E]), // 97 150 = 0x1_7B7E
        write(REG_OOR_THR_P_MSB, &[0x7B]),
        write(REG_OOR_RANGE, &[0x32]),          // ± 50 Pa
        write(REG_OOR_CONFIG, &[0b00_00000_1]), // count limit 1, bit 16 set
        write(REG_INT_SOURCE, &[0x09]),         // data-ready and out-of-range
    ]);
    ev
}

/// What a successful constructor does: wait out power-up, identify the chip,
/// reset it, check the NVM status, clear the reset flag. Over SPI it also
/// re-selects SPI after the reset (§5.1: a reset returns the chip to I2C/I3C
/// mode, and the first SPI access only switches it).
fn new_events() -> Vec<Event> {
    let mut ev = vec![
        delay_ms(20),         // power-up
        read(REG_CHIP_ID, 1), // discarded: selects SPI after power-up
        read(REG_CHIP_ID, 1),
        write(REG_CMD, &[SOFT_RESET]),
        delay_ms(2), // after the soft reset
    ];
    if on_spi() {
        ev.push(read(REG_CHIP_ID, 1)); // discarded: re-selects SPI
    }
    ev.extend([
        read(REG_STATUS, 1),
        read(REG_INT_STATUS, 1), // clears the POR / soft-reset flag
    ]);
    ev
}

fn new_trace<B: Make>(mode: Mode) {
    let m = chip();
    assert!(new::<B>(&m, mode).is_ok());
    assert_eq!(m.take(), new_events());
}

/// A BMP585 shares the BMP581's register map: it is accepted, and set up the
/// same way.
fn new_bmp585<B: Make>(mode: Mode) {
    let m = chip();
    m.script(REG_CHIP_ID, [[CHIP_ID_BMP585]]);
    assert!(new::<B>(&m, mode).is_ok());
    assert_eq!(m.take(), new_events());
}

fn new_wrong_chip_id<B: Make>(mode: Mode) {
    let m = chip();
    m.script(REG_CHIP_ID, [[0x52]]); // next to the BMP5 IDs, but not one
    assert_eq!(new::<B>(&m, mode).unwrap_err(), Error::InvalidChipId(0x52));
    assert_eq!(
        m.take(),
        [delay_ms(20), read(REG_CHIP_ID, 1), read(REG_CHIP_ID, 1)]
    );
}

fn new_nvm_not_ready<B: Make>(mode: Mode) {
    let m = chip();
    m.script(REG_STATUS, [[0x00]]);
    assert!(matches!(new::<B>(&m, mode), Err(Error::NvmError)));
}

fn new_nvm_error<B: Make>(mode: Mode) {
    let m = chip();
    m.script(REG_STATUS, [[NVM_RDY | NVM_ERR]]);
    assert!(matches!(new::<B>(&m, mode), Err(Error::NvmError)));
}

fn sleep<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    assert!(dispatch!(mode, dev.sleep(), dev.sleep_async()).is_ok());
    assert_eq!(m.take(), sleep_events());
}

fn read_forced<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_INT_STATUS, [[0x00], [0x00], [DRDY]]);
    let (p, t) = (OsrP::X8, OsrT::X1);
    let r = dispatch!(mode, dev.read_forced(p, t), dev.read_forced_async(p, t));
    let meas = r.unwrap();
    assert_eq!((meas.temperature, meas.pressure), (21.0, 100_000.0));
    // P ×8; one-shot reads always bypass the IIR.
    let mut expected = sleep_and_configure(0b0_1_011_000, DSP_UNFILTERED, 0x00);
    expected.extend([
        write(REG_ODR_CONFIG, &[0b0_00000_10]), // forced
        delay_ms(7),                            // (5.4 + 1.0) ms + 5 %
    ]);
    expected.extend(polls(REG_INT_STATUS, 2));
    expected.extend([read(REG_INT_STATUS, 1), read(REG_TEMP_DATA_XLSB, 6)]);
    assert_eq!(m.take(), expected);
}

fn read_forced_timeout<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_INT_STATUS, [[0x00]]);
    let r = forced(mode, &mut dev, OsrP::X1);
    assert!(matches!(r, Err(Error::Timeout)), "{r:?}");
    let mut expected = sleep_and_configure(0b0_1_000_000, DSP_UNFILTERED, 0x00);
    expected.extend([write(REG_ODR_CONFIG, &[0b0_00000_10]), delay_ms(3)]);
    expected.extend(polls(REG_INT_STATUS, 10));
    assert_eq!(m.take(), expected);
}

/// Runs `read_forced` at `p` / `t` through the mode under test.
fn forced_pt<B: Make>(
    mode: Mode,
    dev: &mut Dev<B>,
    p: OsrP,
    t: OsrT,
) -> Result<Measurement, Error<MockError>> {
    dispatch!(mode, dev.read_forced(p, t), dev.read_forced_async(p, t))
}

/// Runs `read_forced` at `p`, T ×1, through the mode under test.
fn forced<B: Make>(mode: Mode, dev: &mut Dev<B>, p: OsrP) -> Result<Measurement, Error<MockError>> {
    forced_pt(mode, dev, p, OsrT::X1)
}

/// `read_forced` at P ×1, T ×1 without the standby and configuration: the
/// forced write, the 3 ms wait ((1.0 + 1.0) ms + 5 %), one data-ready check
/// and the data.
fn forced_x1_trigger() -> [Event; 4] {
    [
        write(REG_ODR_CONFIG, &[0b0_00000_10]), // forced
        delay_ms(3),
        read(REG_INT_STATUS, 1),
        read(REG_TEMP_DATA_XLSB, 6),
    ]
}

/// The full `read_forced` trace at P ×1, T ×1, data ready at once.
fn forced_x1_full() -> Vec<Event> {
    let mut expected = sleep_and_configure(0b0_1_000_000, DSP_UNFILTERED, 0x00);
    expected.extend(forced_x1_trigger());
    expected
}

/// A repeat `read_forced` with unchanged oversampling only starts the
/// conversion: no standby wait and no configuration writes.
fn read_forced_repeat_skips_config<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    assert!(forced(mode, &mut dev, OsrP::X1).is_ok());
    assert_eq!(m.take(), forced_x1_full());
    let meas = forced(mode, &mut dev, OsrP::X1).unwrap();
    assert_eq!((meas.temperature, meas.pressure), (21.0, 100_000.0));
    assert_eq!(m.take(), forced_x1_trigger());
    // `sleep` keeps the configuration and leaves the chip in standby.
    assert!(dispatch!(mode, dev.sleep(), dev.sleep_async()).is_ok());
    m.take();
    assert!(forced(mode, &mut dev, OsrP::X1).is_ok());
    assert_eq!(m.take(), forced_x1_trigger());
}

/// A different oversampling rewrites the configuration.
fn read_forced_new_osr_rewrites_config<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    assert!(forced(mode, &mut dev, OsrP::X4).is_ok());
    m.take();
    assert!(forced(mode, &mut dev, OsrP::X1).is_ok());
    assert_eq!(m.take(), forced_x1_full());
}

/// A different temperature oversampling alone rewrites the configuration
/// too, and lengthens the wait.
fn read_forced_new_osr_t_rewrites_config<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    assert!(forced(mode, &mut dev, OsrP::X1).is_ok());
    m.take();
    assert!(forced_pt(mode, &mut dev, OsrP::X1, OsrT::X16).is_ok());
    let mut expected = sleep_and_configure(0b0_1_000_100, DSP_UNFILTERED, 0x00); // T ×16
    expected.extend([
        write(REG_ODR_CONFIG, &[0b0_00000_10]),
        delay_ms(5), // (1.0 + 3.3) ms + 5 %
        read(REG_INT_STATUS, 1),
        read(REG_TEMP_DATA_XLSB, 6),
    ]);
    assert_eq!(m.take(), expected);
}

/// After a failed read the chip's state is unknown: the next read rewrites
/// everything, even with the same oversampling.
fn read_forced_after_timeout_rewrites_config<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    assert!(forced(mode, &mut dev, OsrP::X1).is_ok());
    m.script(REG_INT_STATUS, [[0x00]]);
    let r = forced(mode, &mut dev, OsrP::X1);
    assert!(matches!(r, Err(Error::Timeout)), "{r:?}");
    m.script(REG_INT_STATUS, [[DRDY]]);
    m.take();
    assert!(forced(mode, &mut dev, OsrP::X1).is_ok());
    assert_eq!(m.take(), forced_x1_full());
}

/// `start_normal`, `start_fifo` and `deep_standby` each change the
/// configuration or the power mode: the next forced read rewrites everything
/// (after `start_fifo`, switching the FIFO off first).
fn read_forced_after_other_modes_rewrites_config<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    assert!(forced(mode, &mut dev, OsrP::X1).is_ok());
    assert!(start_normal_25hz(mode, &mut dev).is_ok());
    m.take();
    assert!(forced(mode, &mut dev, OsrP::X1).is_ok());
    assert_eq!(m.take(), forced_x1_full(), "after start_normal");

    assert!(start_fifo_10hz(mode, &mut dev).is_ok());
    m.take();
    assert!(forced(mode, &mut dev, OsrP::X1).is_ok());
    assert_eq!(m.take(), fifo_off(forced_x1_full()), "after start_fifo");

    assert!(dispatch!(mode, dev.deep_standby(), dev.deep_standby_async()).is_ok());
    m.take();
    assert!(forced(mode, &mut dev, OsrP::X1).is_ok());
    assert_eq!(m.take(), forced_x1_full(), "after deep_standby");
}

/// `trace`, a sequence that starts with `sleep`, with the `FIFO_SEL = 0`
/// write (FIFO off) right after the standby wait.
fn fifo_off(trace: Vec<Event>) -> Vec<Event> {
    let mut ev = sleep_events().to_vec();
    assert_eq!(trace[..2], ev[..], "trace starts with sleep");
    ev.push(write(REG_FIFO_SEL, &[0x00]));
    ev.extend_from_slice(&trace[2..]);
    ev
}

/// Runs `start_normal` at 25 Hz, P ×32, T ×1, pressure IIR coef 31 through
/// the mode under test.
fn start_normal_25hz<B: Make>(mode: Mode, dev: &mut Dev<B>) -> Result<(), Error<MockError>> {
    let (odr, p, t) = (Odr::Hz25, OsrP::X32, OsrT::X1);
    let (iir_p, iir_t) = (IirFilter::Coeff31, IirFilter::Off);
    dispatch!(
        mode,
        dev.start_normal(odr, p, t, iir_p, iir_t),
        dev.start_normal_async(odr, p, t, iir_p, iir_t),
    )
}

/// Runs `start_fifo` with the settings of `start_fifo_streaming_trace`
/// through the mode under test.
fn start_fifo_10hz<B: Make>(mode: Mode, dev: &mut Dev<B>) -> Result<(), Error<MockError>> {
    let mut fifo = FifoConfig::default();
    fifo.mode = FifoMode::Streaming;
    fifo.decimation = FifoDecimation::X4;
    start_fifo_call(mode, dev, Odr::Hz10, OsrP::X4, IirFilter::Off, fifo)
}

/// Runs `start_fifo` at `odr`, `p`, T ×1, pressure IIR `iir`, temperature
/// IIR off, through the mode under test.
fn start_fifo_call<B: Make>(
    mode: Mode,
    dev: &mut Dev<B>,
    odr: Odr,
    p: OsrP,
    iir: IirFilter,
    fifo: FifoConfig,
) -> Result<(), Error<MockError>> {
    let (t, iir_t) = (OsrT::X1, IirFilter::Off);
    dispatch!(
        mode,
        dev.start_fifo(odr, p, t, iir, iir_t, fifo),
        dev.start_fifo_async(odr, p, t, iir, iir_t, fifo),
    )
}

/// The trace of `start_normal_25hz`, ending with the `OSR_EFF` read.
fn start_normal_25hz_trace() -> Vec<Event> {
    // P ×32; IIR coef 31, filtered pressure read out.
    let mut expected = sleep_and_configure(0b0_1_101_000, DSP_FILTERED_P, 0b00_101_000);
    expected.extend([
        write(REG_ODR_CONFIG, &[0b0_10100_01]), // 25 Hz, normal
        delay_ms(3),
        read(REG_OSR_EFF, 1),
    ]);
    expected
}

fn start_normal<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    assert!(start_normal_25hz(mode, &mut dev).is_ok());
    assert_eq!(m.take(), start_normal_25hz_trace());
}

/// Temperature oversampling goes in `OSR_CONFIG` bits 2:0, and a temperature
/// IIR in `DSP_IIR` bits 2:0, with filtered temperature selected in
/// `DSP_CONFIG`.
fn start_normal_osr_t_and_iir_t<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    let (odr, p, t) = (Odr::Hz4, OsrP::X8, OsrT::X4);
    let (iir_p, iir_t) = (IirFilter::Off, IirFilter::Coeff7);
    let r = dispatch!(
        mode,
        dev.start_normal(odr, p, t, iir_p, iir_t),
        dev.start_normal_async(odr, p, t, iir_p, iir_t),
    );
    assert!(r.is_ok());
    // P ×8, T ×4; temperature IIR coef 7, pressure unfiltered.
    let mut expected = sleep_and_configure(0b0_1_011_010, DSP_FILTERED_T, 0b00_000_011);
    expected.extend([
        write(REG_ODR_CONFIG, &[0b0_11001_01]), // 4 Hz, normal
        delay_ms(3),
        read(REG_OSR_EFF, 1),
    ]);
    assert_eq!(m.take(), expected);
}

/// After `start_fifo`, the next `start_normal` switches the FIFO off after
/// going to standby; the one after that doesn't write it again.
fn start_normal_after_start_fifo_turns_fifo_off<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    assert!(start_fifo_10hz(mode, &mut dev).is_ok());
    m.take();
    assert!(start_normal_25hz(mode, &mut dev).is_ok());
    assert_eq!(m.take(), fifo_off(start_normal_25hz_trace()));
    assert!(start_normal_25hz(mode, &mut dev).is_ok());
    assert_eq!(m.take(), start_normal_25hz_trace());
}

/// A rejected `start_fifo` may still have switched the FIFO on: the next
/// start switches it off.
fn start_normal_after_rejected_start_fifo_turns_fifo_off<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_OSR_EFF, [[0x00]]);
    let r = start_fifo_10hz(mode, &mut dev);
    assert!(matches!(r, Err(Error::InvalidConfig)), "{r:?}");
    m.script(REG_OSR_EFF, [[ODR_IS_VALID]]);
    m.take();
    assert!(start_normal_25hz(mode, &mut dev).is_ok());
    assert_eq!(m.take(), fifo_off(start_normal_25hz_trace()));
}

/// `soft_reset` and `deep_standby` both leave the FIFO off: no extra write
/// on the next start.
fn fifo_off_after_soft_reset_and_deep_standby<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    assert!(start_fifo_10hz(mode, &mut dev).is_ok());
    assert!(soft_reset_call(mode, &mut dev).is_ok());
    m.take();
    assert!(start_normal_25hz(mode, &mut dev).is_ok());
    assert_eq!(m.take(), start_normal_25hz_trace(), "after soft_reset");

    assert!(start_fifo_10hz(mode, &mut dev).is_ok());
    assert!(dispatch!(mode, dev.deep_standby(), dev.deep_standby_async()).is_ok());
    m.take();
    assert!(start_normal_25hz(mode, &mut dev).is_ok());
    assert_eq!(m.take(), start_normal_25hz_trace(), "after deep_standby");
}

/// `odr_is_valid` set, with effective-oversampling bits too: accepted.
fn start_normal_valid_with_osr_bits<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_OSR_EFF, [[ODR_IS_VALID | 0b00_101_101]]);
    assert!(start_normal_25hz(mode, &mut dev).is_ok());
    assert_eq!(m.take(), start_normal_25hz_trace());
}

/// `odr_is_valid` clear: the driver goes back to standby and fails.
fn start_normal_odr_invalid<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_OSR_EFF, [[0b00_101_101]]); // effective OSR bits only
    let r = start_normal_25hz(mode, &mut dev);
    assert!(matches!(r, Err(Error::InvalidConfig)), "{r:?}");
    let mut expected = start_normal_25hz_trace();
    expected.extend(sleep_events());
    assert_eq!(m.take(), expected);
}

fn read_normal<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_INT_STATUS, [[0x00], [DRDY]]);
    let meas = dispatch!(mode, dev.read_normal(5), dev.read_normal_async(5)).unwrap();
    assert_eq!((meas.temperature, meas.pressure), (21.0, 100_000.0));
    let mut expected = polls(REG_INT_STATUS, 1);
    expected.extend([read(REG_INT_STATUS, 1), read(REG_TEMP_DATA_XLSB, 6)]);
    assert_eq!(m.take(), expected);
}

fn read_normal_timeout<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_INT_STATUS, [[0x00]]);
    let r = dispatch!(mode, dev.read_normal(5), dev.read_normal_async(5));
    assert!(matches!(r, Err(Error::Timeout)), "{r:?}");
    assert_eq!(m.take(), timed_out(REG_INT_STATUS, 5));
}

/// A zero timeout still checks once: a ready sample is read.
fn read_normal_zero_timeout_ready<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    let meas = dispatch!(mode, dev.read_normal(0), dev.read_normal_async(0)).unwrap();
    assert_eq!((meas.temperature, meas.pressure), (21.0, 100_000.0));
    assert_eq!(
        m.take(),
        [read(REG_INT_STATUS, 1), read(REG_TEMP_DATA_XLSB, 6)]
    );
}

/// A zero timeout with no sample ready times out without waiting.
fn read_normal_zero_timeout_not_ready<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_INT_STATUS, [[0x00]]);
    let r = dispatch!(mode, dev.read_normal(0), dev.read_normal_async(0));
    assert!(matches!(r, Err(Error::Timeout)), "{r:?}");
    assert_eq!(m.take(), [read(REG_INT_STATUS, 1)]);
}

fn deep_standby<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    assert!(dispatch!(mode, dev.deep_standby(), dev.deep_standby_async()).is_ok());
    let mut expected = sleep_events().to_vec();
    expected.extend([
        write(REG_FIFO_SEL, &[0x00]),           // FIFO off
        write(REG_DSP_IIR, &[0x00]),            // IIR bypassed
        write(REG_ODR_CONFIG, &[0b0_11100_00]), // deep_dis 0, 1 Hz, standby
    ]);
    assert_eq!(m.take(), expected);
}

/// Runs `start_fifo` through the mode under test and returns its trace.
fn start_fifo_trace<B: Make>(
    mode: Mode,
    odr: Odr,
    p: OsrP,
    iir: IirFilter,
    fifo: FifoConfig,
) -> Vec<Event> {
    let (m, mut dev) = setup::<B>(mode);
    assert!(start_fifo_call(mode, &mut dev, odr, p, iir, fifo).is_ok());
    m.take()
}

/// The `start_fifo` trace for 10 Hz, P ×4, IIR off, streaming, ×4
/// decimation, ending with the `OSR_EFF` read.
fn start_fifo_streaming_trace() -> Vec<Event> {
    // P ×4; IIR off
    let mut expected =
        sleep_and_configure_fifo(0b0_1_010_000, DSP_UNFILTERED, 0x00, SRC_FIFO_NO_PIN);
    expected.extend([
        write(REG_FIFO_SEL, &[0b000_010_11]), // decimate ×4, press + temp
        write(REG_FIFO_CONFIG, &[0b00_0_00000]), // streaming, threshold 0
        write(REG_ODR_CONFIG, &[0b0_10111_01]), // 10 Hz, normal
        delay_ms(3),
        read(REG_OSR_EFF, 1),
    ]);
    expected
}

fn start_fifo_streaming<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    assert!(start_fifo_10hz(mode, &mut dev).is_ok());
    assert_eq!(m.take(), start_fifo_streaming_trace());
}

/// A second `start_fifo` rewrites the FIFO registers itself: no separate
/// FIFO-off write first.
fn start_fifo_twice<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    assert!(start_fifo_10hz(mode, &mut dev).is_ok());
    m.take();
    assert!(start_fifo_10hz(mode, &mut dev).is_ok());
    assert_eq!(m.take(), start_fifo_streaming_trace());
}

/// The default `FifoConfig` is streaming with no decimation.
fn start_fifo_default_config<B: Make>(mode: Mode) {
    let fifo = FifoConfig::default();
    let trace = start_fifo_trace::<B>(mode, Odr::Hz10, OsrP::X4, IirFilter::Off, fifo);
    let mut expected =
        sleep_and_configure_fifo(0b0_1_010_000, DSP_UNFILTERED, 0x00, SRC_FIFO_NO_PIN);
    expected.extend([
        write(REG_FIFO_SEL, &[0b000_000_11]), // no decimation, press + temp
        write(REG_FIFO_CONFIG, &[0b00_0_00000]), // streaming, threshold 0
        write(REG_ODR_CONFIG, &[0b0_10111_01]), // 10 Hz, normal
        delay_ms(3),
        read(REG_OSR_EFF, 1),
    ]);
    assert_eq!(trace, expected);
}

/// Both IIRs and a temperature oversampling in FIFO mode: filtered pressure
/// and temperature selected for the FIFO and the data registers.
fn start_fifo_both_iirs<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    let (odr, p, t) = (Odr::Hz2, OsrP::X2, OsrT::X128);
    let (iir_p, iir_t) = (IirFilter::Coeff15, IirFilter::Coeff63);
    let fifo = FifoConfig::default();
    let r = dispatch!(
        mode,
        dev.start_fifo(odr, p, t, iir_p, iir_t, fifo),
        dev.start_fifo_async(odr, p, t, iir_p, iir_t, fifo),
    );
    assert!(r.is_ok());
    // P ×2, T ×128; pressure coef 15, temperature coef 63.
    let mut expected =
        sleep_and_configure_fifo(0b0_1_001_111, 0b0111_1011, 0b00_100_110, SRC_FIFO_NO_PIN);
    expected.extend([
        write(REG_FIFO_SEL, &[0b000_000_11]),
        write(REG_FIFO_CONFIG, &[0b00_0_00000]),
        write(REG_ODR_CONFIG, &[0b0_11011_01]), // 2 Hz, normal
        delay_ms(3),
        read(REG_OSR_EFF, 1),
    ]);
    assert_eq!(m.take(), expected);
}

/// `odr_is_valid` clear after `start_fifo`: back to standby, and fails.
fn start_fifo_odr_invalid<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_OSR_EFF, [[0b00_010_010]]); // effective OSR bits only
    let r = start_fifo_10hz(mode, &mut dev);
    assert!(matches!(r, Err(Error::InvalidConfig)), "{r:?}");
    let mut expected = start_fifo_streaming_trace();
    expected.extend(sleep_events());
    assert_eq!(m.take(), expected);
}

fn start_fifo_stop_on_full<B: Make>(mode: Mode) {
    let mut fifo = FifoConfig::default();
    fifo.mode = FifoMode::StopOnFull;
    let trace = start_fifo_trace::<B>(mode, Odr::Hz1, OsrP::X16, IirFilter::Coeff3, fifo);
    // P ×16; IIR coef 3, filtered pressure into the FIFO.
    let mut expected =
        sleep_and_configure_fifo(0b0_1_100_000, DSP_FILTERED_P, 0b00_010_000, SRC_FIFO_NO_PIN);
    expected.extend([
        write(REG_FIFO_SEL, &[0b000_000_11]), // no decimation, press + temp
        write(REG_FIFO_CONFIG, &[0b00_1_00000]), // stop-on-full, threshold 0
        write(REG_ODR_CONFIG, &[0b0_11100_01]), // 1 Hz, normal
        delay_ms(3),
        read(REG_OSR_EFF, 1),
    ]);
    assert_eq!(trace, expected);
}

fn fifo_count<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_FIFO_COUNT, [[0b1100_0101]]); // bits 7:6 are not part of the count
    let n = dispatch!(mode, dev.fifo_count(), dev.fifo_count_async()).unwrap();
    assert_eq!(n, 5);
    assert_eq!(m.take(), [read(REG_FIFO_COUNT, 1)]);
}

/// Drains the FIFO into `out` through the mode under test.
fn read_fifo<B: Make>(mode: Mode, dev: &mut Dev<B>, out: &mut [Measurement]) -> usize {
    dispatch!(mode, dev.read_fifo(out), dev.read_fifo_async(out)).unwrap()
}

/// `frames` back to back, as one burst read of `FIFO_DATA` returns them.
fn burst(frames: &[[u8; 6]]) -> Vec<u8> {
    frames.concat()
}

fn read_fifo_returns_available_frames<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_FIFO_COUNT, [[2]]);
    m.script(
        REG_FIFO_DATA,
        [burst(&[frame(20, 100_000), frame(21, 99_000)])],
    );
    let mut out = [Measurement::default(); FIFO_MAX_FRAMES];
    assert_eq!(read_fifo(mode, &mut dev, &mut out), 2);
    assert_eq!((out[0].temperature, out[0].pressure), (20.0, 100_000.0));
    assert_eq!((out[1].temperature, out[1].pressure), (21.0, 99_000.0));
    // Both frames in one transaction.
    assert_eq!(m.take(), [read(REG_FIFO_COUNT, 1), read(REG_FIFO_DATA, 12)]);
}

fn read_fifo_clamps_to_output_buffer<B: Make>(mode: Mode) {
    // The sensor reports 5 frames but the caller only offers room for 2.
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_FIFO_COUNT, [[5]]);
    m.script(REG_FIFO_DATA, [burst(&[frame(1, 1_000), frame(2, 2_000)])]);
    let mut out = [Measurement::default(); 2];
    assert_eq!(read_fifo(mode, &mut dev, &mut out), 2);
    assert_eq!(out[1].temperature, 2.0);
    assert_eq!(m.take(), [read(REG_FIFO_COUNT, 1), read(REG_FIFO_DATA, 12)]);
}

/// A count above the 16 frames the FIFO holds (bits 5:0 go up to 63) reads
/// 16 frames, not past the end of the FIFO.
fn read_fifo_clamps_to_fifo_depth<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_FIFO_COUNT, [[40]]);
    let frames: Vec<[u8; 6]> = (0..16).map(|i| frame(i, 90_000 + i)).collect();
    m.script(REG_FIFO_DATA, [burst(&frames)]);
    let mut out = [Measurement::default(); 32];
    assert_eq!(read_fifo(mode, &mut dev, &mut out), 16);
    assert_eq!((out[15].temperature, out[15].pressure), (15.0, 90_015.0));
    assert_eq!(m.take(), [read(REG_FIFO_COUNT, 1), read(REG_FIFO_DATA, 96)]);
}

/// An empty FIFO, or no room in `out`, reads only the count.
fn read_fifo_nothing_to_read<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_FIFO_COUNT, [[0]]);
    let mut out = [Measurement::default(); FIFO_MAX_FRAMES];
    assert_eq!(read_fifo(mode, &mut dev, &mut out), 0);
    assert_eq!(m.take(), [read(REG_FIFO_COUNT, 1)]);
    m.script(REG_FIFO_COUNT, [[4]]);
    assert_eq!(read_fifo(mode, &mut dev, &mut []), 0);
    assert_eq!(m.take(), [read(REG_FIFO_COUNT, 1)]);
}

fn read_fifo_stops_at_empty_frame<B: Make>(mode: Mode) {
    // The count claims 3, but the second frame is the empty marker.
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_FIFO_COUNT, [[3]]);
    m.script(
        REG_FIFO_DATA,
        [burst(&[
            frame(15, 95_000),
            FIFO_EMPTY_FRAME,
            frame(16, 96_000),
        ])],
    );
    let mut out = [Measurement::default(); FIFO_MAX_FRAMES];
    assert_eq!(read_fifo(mode, &mut dev, &mut out), 1);
    assert_eq!(out[0].temperature, 15.0);
    assert_eq!(out[1], Measurement::default()); // left as it was
    assert_eq!(m.take(), [read(REG_FIFO_COUNT, 1), read(REG_FIFO_DATA, 18)]);
}

/// `release` hands back the bus and delay the driver was built on, and
/// touches neither.
fn release<B: Make>(mode: Mode) {
    let (m, dev) = setup::<B>(mode);
    assert_released(&m, B::release(dev));
}

fn get_measurement_presets<B: Make>(mode: Mode) {
    // (preset, OSR_CONFIG, conversion wait in ms); presets are one-shot reads,
    // so the IIR is always bypassed. Waits: (P + T conversion time) + 5 %.
    let cases = [
        (SampleSettings::Fast, 0b0_1_000_000, 3), // P ×1, T ×1: 2.0 ms
        (SampleSettings::Balanced, 0b0_1_010_000, 5), // P ×4, T ×1: 3.9 ms
        (SampleSettings::HighRes, 0b0_1_100_000, 12), // P ×16, T ×1: 11.4 ms
        (SampleSettings::UltraHighRes, 0b0_1_111_011, 87), // P ×128, T ×8: 82.5 ms
    ];
    for (preset, osr, wait) in cases {
        let (m, mut dev) = setup::<B>(mode);
        let r = dispatch!(
            mode,
            dev.get_measurement(preset),
            dev.get_measurement_async(preset),
        );
        assert!(r.is_ok(), "{preset:?}");
        let mut expected = sleep_and_configure(osr, DSP_UNFILTERED, 0x00);
        expected.extend([
            write(REG_ODR_CONFIG, &[0b0_00000_10]),
            delay_ms(wait),
            read(REG_INT_STATUS, 1),
            read(REG_TEMP_DATA_XLSB, 6),
        ]);
        assert_eq!(m.take(), expected, "{preset:?}");
    }
}

/// Runs `read_temperature` through the mode under test.
fn temperature<B: Make>(mode: Mode, dev: &mut Dev<B>, t: OsrT) -> Result<f32, Error<MockError>> {
    dispatch!(mode, dev.read_temperature(t), dev.read_temperature_async(t))
}

/// The 3 temperature bytes of `frame(21, _)`: 21 °C.
const TEMP_21C: [u8; 3] = [0x00, 0x00, 0x15];

/// The `read_temperature` trace up to the conversion wait: standby, FIFO off,
/// pressure off with `osr_t` in `OSR_CONFIG` bits 2:0, IIR off, the forced
/// trigger.
fn temperature_start(osr: u8, wait_ms: u32) -> Vec<Event> {
    let mut expected = fifo_off(sleep_and_configure(osr, DSP_UNFILTERED, 0x00));
    expected.extend([write(REG_ODR_CONFIG, &[0b0_00000_10]), delay_ms(wait_ms)]);
    expected
}

/// `read_temperature` turns pressure and the FIFO off, waits the temperature
/// conversion time, polls data-ready and reads only the 3 temperature bytes.
fn read_temperature<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_TEMP_DATA_XLSB, [TEMP_21C]);
    m.script(REG_INT_STATUS, [[0x00], [DRDY]]);
    let t = temperature(mode, &mut dev, OsrT::X8).unwrap();
    assert_eq!(t, 21.0);
    let mut expected = temperature_start(0b0_0_000_011, 3); // T ×8: 2.1 ms + 5 %
    expected.extend(polls(REG_INT_STATUS, 1));
    expected.extend([read(REG_INT_STATUS, 1), read(REG_TEMP_DATA_XLSB, 3)]);
    assert_eq!(m.take(), expected);
}

/// A negative temperature comes back sign-extended.
fn read_temperature_negative<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    // -10.5 °C = -688 128 / 2^16 = 0xF5_8000 in 24-bit two's complement.
    m.script(REG_TEMP_DATA_XLSB, [[0x00, 0x80, 0xF5]]);
    assert_eq!(temperature(mode, &mut dev, OsrT::X1).unwrap(), -10.5);
}

/// A repeat writes its whole configuration again (with the FIFO-off write),
/// and so does the next `read_forced`, even with the last one's settings.
fn read_temperature_clears_forced_cache<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    assert!(forced(mode, &mut dev, OsrP::X1).is_ok());
    m.script(REG_TEMP_DATA_XLSB, [TEMP_21C]);
    m.take();
    for _ in 0..2 {
        assert!(temperature(mode, &mut dev, OsrT::X1).is_ok());
        let mut expected = temperature_start(0x00, 2); // T ×1: 1.0 ms + 5 %
        expected.extend([read(REG_INT_STATUS, 1), read(REG_TEMP_DATA_XLSB, 3)]);
        assert_eq!(m.take(), expected);
    }
    m.script(REG_TEMP_DATA_XLSB, [frame(21, 100_000)]);
    assert!(forced(mode, &mut dev, OsrP::X1).is_ok());
    assert_eq!(m.take(), forced_x1_full());
}

/// After `start_fifo`, `read_temperature` switches the FIFO off (as it always
/// does), and the next start call does not write it again.
fn read_temperature_after_start_fifo<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_TEMP_DATA_XLSB, [TEMP_21C]);
    assert!(start_fifo_10hz(mode, &mut dev).is_ok());
    m.take();
    assert!(temperature(mode, &mut dev, OsrT::X1).is_ok());
    let mut expected = temperature_start(0x00, 2);
    expected.extend([read(REG_INT_STATUS, 1), read(REG_TEMP_DATA_XLSB, 3)]);
    assert_eq!(m.take(), expected);
    assert!(start_normal_25hz(mode, &mut dev).is_ok());
    assert_eq!(m.take(), start_normal_25hz_trace());
}

fn read_temperature_timeout<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_INT_STATUS, [[0x00]]);
    let r = temperature(mode, &mut dev, OsrT::X128);
    assert!(matches!(r, Err(Error::Timeout)), "{r:?}");
    let mut expected = temperature_start(0b0_0_000_111, 22); // T ×128: 20.8 ms + 5 %
    expected.extend(polls(REG_INT_STATUS, 10));
    assert_eq!(m.take(), expected);
}

/// The constructor over SPI, in raw bytes (BST-BMP581-DS004 §5.5; interface selection §5.1): a read
/// sets bit 7, with no dummy byte; a write sends the address as it is. The
/// chip starts in I2C/I3C mode after power-up and after the soft reset, so a
/// discarded `CHIP_ID` read selects SPI each time.
fn new_spi_wire(mode: Mode) {
    let m = chip();
    assert!(new::<SpiBus>(&m, mode).is_ok());
    assert_eq!(
        m.take(),
        [
            delay_ms(20),
            spi(&[0x81], 1),       // read CHIP_ID, discarded
            spi(&[0x81], 1),       // read CHIP_ID
            spi(&[0x7E, 0xB6], 0), // write CMD: soft reset
            delay_ms(2),
            spi(&[0x81], 1), // read CHIP_ID, discarded
            spi(&[0xA8], 1), // read STATUS
            spi(&[0xA7], 1), // read INT_STATUS
        ]
    );
}

/// Runs `soft_reset` through the mode under test.
fn soft_reset_call<B: Make>(mode: Mode, dev: &mut Dev<B>) -> Result<(), Error<MockError>> {
    dispatch!(mode, dev.soft_reset(), dev.soft_reset_async())
}

/// `soft_reset` is the constructor's reset: the command, the wait, over SPI
/// the read that re-selects SPI, the NVM check and the reset-flag clear.
fn soft_reset<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    assert!(soft_reset_call(mode, &mut dev).is_ok());
    let mut expected = vec![write(REG_CMD, &[SOFT_RESET]), delay_ms(2)];
    if on_spi() {
        expected.push(read(REG_CHIP_ID, 1)); // discarded: re-selects SPI
    }
    expected.extend([read(REG_STATUS, 1), read(REG_INT_STATUS, 1)]);
    assert_eq!(m.take(), expected);
}

/// The NVM check after the reset fails as in the constructor.
fn soft_reset_nvm_error<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_STATUS, [[NVM_RDY | NVM_ERR]]);
    let r = soft_reset_call(mode, &mut dev);
    assert!(matches!(r, Err(Error::NvmError)), "{r:?}");
}

/// The reset puts every register back to its reset value: the next forced
/// read writes its whole configuration, even with unchanged oversampling.
fn read_forced_after_soft_reset<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    assert!(forced(mode, &mut dev, OsrP::X1).is_ok());
    assert!(soft_reset_call(mode, &mut dev).is_ok());
    m.take();
    assert!(forced(mode, &mut dev, OsrP::X1).is_ok());
    assert_eq!(m.take(), forced_x1_full());
}

/// `soft_reset` over SPI, in raw bytes: the reset returns the chip to
/// I2C/I3C mode (§5.1), so a discarded `CHIP_ID` read re-selects SPI.
fn soft_reset_spi_wire(mode: Mode) {
    let m = chip();
    let mut dev = new::<SpiBus>(&m, mode).unwrap();
    m.take();
    assert!(soft_reset_call(mode, &mut dev).is_ok());
    assert_eq!(
        m.take(),
        [
            spi(&[0x7E, 0xB6], 0), // write CMD: soft reset
            delay_ms(2),
            spi(&[0x81], 1), // read CHIP_ID, discarded
            spi(&[0xA8], 1), // read STATUS
            spi(&[0xA7], 1), // read INT_STATUS
        ]
    );
}

/// The datasheet's out-of-range example: 97 150 Pa ± 50 Pa, count limit 1.
fn oor_example() -> OutOfRange {
    OutOfRange::new(97_150, 50, OorCountLimit::X1).unwrap()
}

/// Runs `out_of_range` through the mode under test.
fn oor_call<B: Make>(mode: Mode, dev: &mut Dev<B>) -> Result<bool, Error<MockError>> {
    dispatch!(mode, dev.out_of_range(), dev.out_of_range_async())
}

/// `set_out_of_range` does no I/O. The next `read_forced` writes the window
/// with its configuration, even with the last read's oversampling, and so
/// does the one after `set_out_of_range(None)`, without it.
fn set_out_of_range_rewrites_forced_config<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    assert!(forced(mode, &mut dev, OsrP::X1).is_ok());
    m.take();
    dev.set_out_of_range(Some(oor_example()));
    assert_eq!(m.take(), []);
    assert!(forced(mode, &mut dev, OsrP::X1).is_ok());
    // Forced reads are unfiltered: no oor_sel_iir_p.
    let mut expected = sleep_and_configure_oor(0b0_1_000_000, DSP_UNFILTERED, 0x00);
    expected.extend(forced_x1_trigger());
    assert_eq!(m.take(), expected);
    // A repeat only triggers.
    assert!(forced(mode, &mut dev, OsrP::X1).is_ok());
    assert_eq!(m.take(), forced_x1_trigger());
    dev.set_out_of_range(None);
    assert!(forced(mode, &mut dev, OsrP::X1).is_ok());
    assert_eq!(m.take(), forced_x1_full());
}

/// With a pressure IIR, `start_normal` checks the window against the
/// filtered pressure (`oor_sel_iir_p`).
fn start_normal_with_out_of_range<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    dev.set_out_of_range(Some(oor_example()));
    assert!(start_normal_25hz(mode, &mut dev).is_ok());
    // P ×32; IIR coef 31; filtered pressure read out and range-checked.
    let mut expected = sleep_and_configure_oor(0b0_1_101_000, 0b1110_0011, 0b00_101_000);
    expected.extend([
        write(REG_ODR_CONFIG, &[0b0_10100_01]), // 25 Hz, normal
        delay_ms(3),
        read(REG_OSR_EFF, 1),
    ]);
    assert_eq!(m.take(), expected);
}

/// `start_fifo` writes the window too; with only a temperature IIR the
/// check stays on the unfiltered pressure.
fn start_fifo_with_out_of_range<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    let oor = OutOfRange::new(100_000, 200, OorCountLimit::X15).unwrap();
    dev.set_out_of_range(Some(oor));
    let (odr, p, t) = (Odr::Hz10, OsrP::X4, OsrT::X1);
    let (iir_p, iir_t) = (IirFilter::Off, IirFilter::Coeff3);
    let fifo = FifoConfig::default();
    let r = dispatch!(
        mode,
        dev.start_fifo(odr, p, t, iir_p, iir_t, fifo),
        dev.start_fifo_async(odr, p, t, iir_p, iir_t, fifo),
    );
    assert!(r.is_ok());
    let mut expected = sleep_events().to_vec();
    expected.extend([
        write(REG_OSR_CONFIG, &[0b0_1_010_000]),
        write(REG_DSP_CONFIG, &[DSP_FILTERED_T]),
        write(REG_DSP_IIR, &[0b00_000_010]),
        write(REG_OOR_THR_P_LSB, &[0xA0]), // 100 000 = 0x1_86A0
        write(REG_OOR_THR_P_MSB, &[0x86]),
        write(REG_OOR_RANGE, &[200]),
        write(REG_OOR_CONFIG, &[0b11_00000_1]), // count limit 15, bit 16 set
        read(REG_INT_STATUS, 1),                // discarded
        write(REG_INT_SOURCE, &[0b0000_1011]),  // out-of-range, data-ready, full
        write(REG_FIFO_SEL, &[0b000_000_11]),
        write(REG_FIFO_CONFIG, &[0b00_0_00000]),
        write(REG_ODR_CONFIG, &[0b0_10111_01]), // 10 Hz, normal
        delay_ms(3),
        read(REG_OSR_EFF, 1),
    ]);
    assert_eq!(m.take(), expected);
}

/// `read_temperature` measures no pressure: no window, data-ready only.
fn read_temperature_ignores_out_of_range<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_TEMP_DATA_XLSB, [TEMP_21C]);
    dev.set_out_of_range(Some(oor_example()));
    assert!(temperature(mode, &mut dev, OsrT::X1).is_ok());
    let mut expected = temperature_start(0x00, 2);
    expected.extend([read(REG_INT_STATUS, 1), read(REG_TEMP_DATA_XLSB, 3)]);
    assert_eq!(m.take(), expected);
}

/// `out_of_range` reads `INT_STATUS` once and reports `oor_p`; the flag is
/// taken, so the next call reports only a new one.
fn out_of_range_reads_int_status<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_INT_STATUS, [[OOR_P], [0x00], [DRDY]]);
    assert!(oor_call(mode, &mut dev).unwrap());
    assert_eq!(m.take(), [read(REG_INT_STATUS, 1)]);
    assert!(!oor_call(mode, &mut dev).unwrap());
    assert!(!oor_call(mode, &mut dev).unwrap()); // data-ready alone is not it
}

/// `out_of_range` clears data-ready on the chip, but the driver keeps it:
/// `read_normal(0)` still reads the sample.
fn out_of_range_then_read_normal_keeps_the_sample<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_INT_STATUS, [[OOR_P | DRDY], [0x00]]);
    assert!(oor_call(mode, &mut dev).unwrap());
    m.take();
    let meas = dispatch!(mode, dev.read_normal(0), dev.read_normal_async(0)).unwrap();
    assert_eq!((meas.temperature, meas.pressure), (21.0, 100_000.0));
    assert_eq!(
        m.take(),
        [read(REG_INT_STATUS, 1), read(REG_TEMP_DATA_XLSB, 6)]
    );
    // Taken: the next check finds nothing.
    let r = dispatch!(mode, dev.read_normal(0), dev.read_normal_async(0));
    assert!(matches!(r, Err(Error::Timeout)), "{r:?}");
}

/// `read_normal` takes data-ready and keeps the out-of-range bit it read
/// with it for `out_of_range`.
fn read_normal_then_out_of_range_keeps_the_flag<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_INT_STATUS, [[OOR_P | DRDY], [0x00]]);
    assert!(dispatch!(mode, dev.read_normal(0), dev.read_normal_async(0)).is_ok());
    m.take();
    assert!(oor_call(mode, &mut dev).unwrap());
    assert_eq!(m.take(), [read(REG_INT_STATUS, 1)]);
}

/// The same through forced reads: a flag read by the data-ready poll stays
/// for `out_of_range`.
fn read_forced_keeps_the_out_of_range_flag<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    dev.set_out_of_range(Some(oor_example()));
    m.script(REG_INT_STATUS, [[OOR_P | DRDY], [0x00]]);
    assert!(forced(mode, &mut dev, OsrP::X1).is_ok());
    m.take();
    assert!(oor_call(mode, &mut dev).unwrap());
    assert_eq!(m.take(), [read(REG_INT_STATUS, 1)]);
}

/// A start call drops the bits kept from before: they belong to the old
/// configuration.
fn start_normal_clears_kept_flags<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    m.script(REG_INT_STATUS, [[OOR_P | DRDY]]);
    assert!(oor_call(mode, &mut dev).unwrap()); // data-ready kept
    m.script(REG_INT_STATUS, [[OOR_P]]);
    assert!(dispatch!(mode, dev.read_normal(0), dev.read_normal_async(0)).is_ok()); // OOR kept
    assert!(start_normal_25hz(mode, &mut dev).is_ok());
    m.script(REG_INT_STATUS, [[0x00]]);
    m.take();
    assert!(!oor_call(mode, &mut dev).unwrap());
    let r = dispatch!(mode, dev.read_normal(0), dev.read_normal_async(0));
    assert!(matches!(r, Err(Error::Timeout)), "{r:?}");
    assert_eq!(m.take(), [read(REG_INT_STATUS, 1), read(REG_INT_STATUS, 1)]);
}

/// A forced trigger drops a kept data-ready bit, so the poll waits for the
/// new conversion rather than returning the old sample at once.
fn forced_trigger_clears_kept_data_ready<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    assert!(forced(mode, &mut dev, OsrP::X1).is_ok());
    m.script(REG_INT_STATUS, [[DRDY]]);
    assert!(!oor_call(mode, &mut dev).unwrap()); // data-ready kept
    m.script(REG_INT_STATUS, [[0x00], [DRDY]]);
    m.take();
    assert!(forced(mode, &mut dev, OsrP::X1).is_ok());
    let mut expected = forced_x1_trigger()[..2].to_vec();
    expected.extend(polls(REG_INT_STATUS, 1));
    expected.extend([read(REG_INT_STATUS, 1), read(REG_TEMP_DATA_XLSB, 6)]);
    assert_eq!(m.take(), expected);
}

/// `soft_reset` leaves the driver as `new` does: no out-of-range setting,
/// and no kept flag.
fn soft_reset_clears_out_of_range<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    dev.set_out_of_range(Some(oor_example()));
    m.script(REG_INT_STATUS, [[OOR_P | DRDY]]);
    assert!(dispatch!(mode, dev.read_normal(0), dev.read_normal_async(0)).is_ok()); // OOR kept
    m.script(REG_INT_STATUS, [[0x00]]);
    assert!(soft_reset_call(mode, &mut dev).is_ok());
    assert!(!oor_call(mode, &mut dev).unwrap());
    m.script(REG_INT_STATUS, [[DRDY]]);
    m.take();
    assert!(forced(mode, &mut dev, OsrP::X1).is_ok());
    assert_eq!(m.take(), forced_x1_full());
}

/// A failed bus transaction surfaces as `Error::Bus`, on either transport.
fn bus_error<B: Make>(mode: Mode) {
    let m = Mock::new(ADDR);
    m.fail();
    let r = new::<B>(&m, mode);
    assert!(matches!(r, Err(Error::Bus(MockError))), "{:?}", r.err());
}

// ---------------------------------------------------------------------------
// INT pin (BST-BMP581-DS004 §4.7: INT_CONFIG 0x14, INT_SOURCE 0x15,
// INT_STATUS 0x27; §5.5.4: 1 µs CSB idle after an INT_CONFIG write over SPI)
// ---------------------------------------------------------------------------

/// `INT_CONFIG`: `pad_int_drv[7:4] int_en[3] int_od[2] int_pol[1]
/// int_mode[0]`.
const REG_INT_CONFIG: u8 = 0x14;
/// `INT_CONFIG` at reset: `pad_int_drv` 3, open-drain, active low, latched,
/// pin off.
const INT_CONFIG_RESET: u8 = 0b0011_0101;
/// `INT_CONFIG` for the default setting: `pad_int_drv` 3, pin on,
/// push-pull, active high, latched.
const INT_CONFIG_DEFAULT: u8 = 0b0011_1011;
/// `INT_STATUS.fifo_full` (bit 1) and `fifo_ths` (bit 2).
const FIFO_FULL: u8 = 1 << 1;
const FIFO_THS: u8 = 1 << 2;

/// Expected `delay_us(us)`.
fn delay_us(us: u32) -> Event {
    Event::Delay {
        ns: u64::from(us) * 1_000,
    }
}

/// The pin-setting change at the end of a configuration write: every source
/// off, `INT_STATUS` read, `INT_CONFIG` = `config`, over SPI 1 µs of CSB
/// idle time, then the sources `src`.
fn pin_change(config: u8, src: u8) -> Vec<Event> {
    let mut ev = vec![
        write(REG_INT_SOURCE, &[0x00]),
        read(REG_INT_STATUS, 1),
        write(REG_INT_CONFIG, &[config]),
    ];
    if on_spi() {
        ev.push(delay_us(1));
    }
    ev.push(write(REG_INT_SOURCE, &[src]));
    ev
}

/// The `start_normal_25hz` trace with the pin setting `config` written.
fn start_normal_25hz_pin_trace(config: u8) -> Vec<Event> {
    let mut ev = sleep_events().to_vec();
    ev.extend([
        write(REG_OSR_CONFIG, &[0b0_1_101_000]), // P ×32
        write(REG_DSP_CONFIG, &[DSP_FILTERED_P]),
        write(REG_DSP_IIR, &[0b00_101_000]), // pressure coef 31
    ]);
    ev.extend(pin_change(config, 0x01)); // data-ready
    ev.extend([
        write(REG_ODR_CONFIG, &[0b0_10100_01]), // 25 Hz, normal
        delay_ms(3),
        read(REG_OSR_EFF, 1),
    ]);
    ev
}

/// Runs `start_fifo` at 10 Hz, P ×4, IIR off, streaming, with `watermark`.
fn start_fifo_watermark<B: Make>(
    mode: Mode,
    dev: &mut Dev<B>,
    watermark: u8,
) -> Result<(), Error<MockError>> {
    let mut fifo = FifoConfig::default();
    fifo.watermark = watermark;
    start_fifo_call(mode, dev, Odr::Hz10, OsrP::X4, IirFilter::Off, fifo)
}

/// The tail of a `start_fifo_watermark` trace after the interrupt sources:
/// the FIFO registers with threshold `watermark`, then the start.
fn fifo_watermark_tail(watermark: u8) -> [Event; 5] {
    [
        write(REG_FIFO_SEL, &[0b000_000_11]), // no decimation, press + temp
        write(REG_FIFO_CONFIG, &[watermark]), // streaming, threshold in bits 4:0
        write(REG_ODR_CONFIG, &[0b0_10111_01]), // 10 Hz, normal
        delay_ms(3),
        read(REG_OSR_EFF, 1),
    ]
}

/// A driver with `int` set and normal mode started, the log drained.
fn armed<B: Make>(mode: Mode, int: IntConfig) -> (Mock, Dev<B>) {
    let (m, mut dev) = setup::<B>(mode);
    dev.set_interrupt(Some(int));
    assert!(start_normal_25hz(mode, &mut dev).is_ok());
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

/// `set_interrupt` does no I/O; the next start changes the pin setting with
/// every source off (§4.7.3.2), then enables data-ready.
fn set_interrupt_then_start_normal<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    dev.set_interrupt(Some(IntConfig::default()));
    assert_eq!(m.take(), []);
    assert!(start_normal_25hz(mode, &mut dev).is_ok());
    assert_eq!(m.take(), start_normal_25hz_pin_trace(INT_CONFIG_DEFAULT));
}

/// Each field on its own: active low clears `int_pol`, open-drain sets
/// `int_od`, pulsed clears `int_mode`.
fn int_config_fields<B: Make>(mode: Mode) {
    let with = |set: fn(&mut IntConfig)| {
        let mut c = IntConfig::default();
        set(&mut c);
        c
    };
    let cases = [
        (with(|c| c.polarity = IntPolarity::ActiveLow), 0b0011_1001),
        (with(|c| c.drive = IntDrive::OpenDrain), 0b0011_1111),
        (with(|c| c.mode = IntMode::Pulsed), 0b0011_1010),
    ];
    for (int, config) in cases {
        let (m, mut dev) = setup::<B>(mode);
        dev.set_interrupt(Some(int));
        assert!(start_normal_25hz(mode, &mut dev).is_ok());
        assert_eq!(m.take(), start_normal_25hz_pin_trace(config), "{int:?}");
    }
}

/// A second start with the same setting doesn't rewrite `INT_CONFIG`, but
/// still drops stale flags with a discarded `INT_STATUS` read.
fn second_start_keeps_the_pin_setting<B: Make>(mode: Mode) {
    let (m, mut dev) = armed::<B>(mode, IntConfig::default());
    dev.set_interrupt(Some(IntConfig::default())); // unchanged
    assert!(start_normal_25hz(mode, &mut dev).is_ok());
    let mut expected = start_normal_25hz_trace();
    let src = expected
        .iter()
        .position(|e| *e == write(REG_INT_SOURCE, &[0x01]))
        .unwrap();
    expected.insert(src, read(REG_INT_STATUS, 1));
    assert_eq!(m.take(), expected);
}

/// `set_interrupt(None)` writes the reset value back at the next start; the
/// start after that is today's trace again.
fn set_interrupt_none_turns_the_pin_off<B: Make>(mode: Mode) {
    let (m, mut dev) = armed::<B>(mode, IntConfig::default());
    dev.set_interrupt(None);
    assert!(start_normal_25hz(mode, &mut dev).is_ok());
    assert_eq!(m.take(), start_normal_25hz_pin_trace(INT_CONFIG_RESET));
    assert!(start_normal_25hz(mode, &mut dev).is_ok());
    assert_eq!(m.take(), start_normal_25hz_trace());
}

/// `soft_reset` forgets the setting: the next start is today's trace, and
/// the pin reads refuse.
fn soft_reset_forgets_the_interrupt<B: Make>(mode: Mode) {
    let (m, mut dev) = armed::<B>(mode, IntConfig::default());
    assert!(soft_reset_call(mode, &mut dev).is_ok());
    m.take();
    assert!(start_normal_25hz(mode, &mut dev).is_ok());
    assert_eq!(m.take(), start_normal_25hz_trace());
    let r = normal_irq(mode, &mut dev, &m);
    assert!(matches!(r, Err(Error::InvalidConfig)), "{r:?}");
}

/// A watermark with no interrupt set: the threshold in `FIFO_CONFIG`, and
/// the threshold source on (it gates the status bit `fifo_status` reads),
/// the pin left off.
fn start_fifo_watermark_no_pin<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    assert!(start_fifo_watermark(mode, &mut dev, 12).is_ok());
    // data-ready, full, threshold
    let mut expected = sleep_and_configure_fifo(0b0_1_010_000, DSP_UNFILTERED, 0x00, 0b0000_0111);
    expected.extend(fifo_watermark_tail(12));
    assert_eq!(m.take(), expected);
}

/// With an interrupt set, FIFO mode puts full and the threshold on the pin,
/// and not data-ready.
fn start_fifo_watermark_with_pin<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    dev.set_interrupt(Some(IntConfig::default()));
    assert!(start_fifo_watermark(mode, &mut dev, 15).is_ok());
    let mut expected = sleep_events().to_vec();
    expected.extend([
        write(REG_OSR_CONFIG, &[0b0_1_010_000]),
        write(REG_DSP_CONFIG, &[DSP_UNFILTERED]),
        write(REG_DSP_IIR, &[0x00]),
    ]);
    expected.extend(pin_change(INT_CONFIG_DEFAULT, 0b0000_0110)); // full, threshold
    expected.extend(fifo_watermark_tail(15));
    assert_eq!(m.take(), expected);
    // No watermark: full only.
    assert!(start_fifo_watermark(mode, &mut dev, 0).is_ok());
    let trace = m.take();
    assert!(
        trace.contains(&write(REG_INT_SOURCE, &[0b0000_0010])),
        "{trace:#?}"
    );
}

/// A watermark above 15 frames is refused before any I/O.
fn start_fifo_watermark_too_high<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    let r = start_fifo_watermark(mode, &mut dev, 16);
    assert!(matches!(r, Err(Error::InvalidConfig)), "{r:?}");
    assert_eq!(m.take(), []);
}

/// The pin goes active after two checks: `INT_STATUS` (which releases it),
/// then the sample. No bus traffic while waiting.
fn read_normal_irq_pin_active<B: Make>(mode: Mode) {
    let (m, mut dev) = armed::<B>(mode, IntConfig::default());
    m.script_pin([false, false, true]);
    m.script(REG_INT_STATUS, [[DRDY]]);
    let meas = normal_irq(mode, &mut dev, &m).unwrap();
    assert_eq!((meas.temperature, meas.pressure), (21.0, 100_000.0));
    let mut expected = pin_active(mode, true, 2);
    expected.extend([read(REG_INT_STATUS, 1), read(REG_TEMP_DATA_XLSB, 6)]);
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
    expected.extend([read(REG_INT_STATUS, 1), read(REG_TEMP_DATA_XLSB, 6)]);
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

/// The pin is active but the chip flagged nothing: `Pin`, after one status
/// read.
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
/// pulsed; `read_normal_irq` in FIFO mode; `read_fifo_irq` outside it.
fn pin_reads_invalid_config<B: Make>(mode: Mode) {
    let invalid = |r: Result<(), Error<MockError>>| matches!(r, Err(Error::InvalidConfig));
    let mut out = [Measurement::default(); 4];

    let (m, mut dev) = setup::<B>(mode);
    assert!(
        invalid(normal_irq(mode, &mut dev, &m).map(drop)),
        "never set"
    );
    assert!(start_normal_25hz(mode, &mut dev).is_ok());
    m.take();
    dev.set_interrupt(Some(IntConfig::default()));
    assert!(
        invalid(normal_irq(mode, &mut dev, &m).map(drop)),
        "no start since"
    );

    let mut pulsed = IntConfig::default();
    pulsed.mode = IntMode::Pulsed;
    let (m, mut dev) = armed::<B>(mode, pulsed);
    assert!(invalid(normal_irq(mode, &mut dev, &m).map(drop)), "pulsed");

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

/// A data-ready bit `out_of_range` already read is taken without waiting on
/// the pin (the read released it).
fn read_normal_irq_takes_a_kept_flag<B: Make>(mode: Mode) {
    let (m, mut dev) = armed::<B>(mode, IntConfig::default());
    m.script(REG_INT_STATUS, [[DRDY]]);
    assert!(!oor_call(mode, &mut dev).unwrap());
    m.take();
    assert!(normal_irq(mode, &mut dev, &m).is_ok());
    assert_eq!(m.take(), [read(REG_TEMP_DATA_XLSB, 6)]);
}

/// With an out-of-range window, the pin also signals out-of-range: a pin
/// raised by it alone keeps the flag for `out_of_range` and waits again.
fn read_normal_irq_with_out_of_range<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    dev.set_out_of_range(Some(oor_example()));
    dev.set_interrupt(Some(IntConfig::default()));
    assert!(start_normal_25hz(mode, &mut dev).is_ok());
    // Pressure IIR coef 31, range-checked on the filtered pressure; then
    // data-ready and out-of-range on the pin.
    let mut expected = sleep_events().to_vec();
    expected.extend([
        write(REG_OSR_CONFIG, &[0b0_1_101_000]),
        write(REG_DSP_CONFIG, &[0b1110_0011]),
        write(REG_DSP_IIR, &[0b00_101_000]),
        write(REG_OOR_THR_P_LSB, &[0x7E]),
        write(REG_OOR_THR_P_MSB, &[0x7B]),
        write(REG_OOR_RANGE, &[0x32]),
        write(REG_OOR_CONFIG, &[0b00_00000_1]),
    ]);
    expected.extend(pin_change(INT_CONFIG_DEFAULT, 0b0000_1001));
    expected.extend([
        write(REG_ODR_CONFIG, &[0b0_10100_01]),
        delay_ms(3),
        read(REG_OSR_EFF, 1),
    ]);
    assert_eq!(m.take(), expected);
    m.script_pin([true]);
    m.script(REG_INT_STATUS, [[OOR_P], [DRDY]]);
    assert!(normal_irq(mode, &mut dev, &m).is_ok());
    let mut expected = pin_active(mode, true, 0);
    expected.push(read(REG_INT_STATUS, 1));
    expected.extend(pin_active(mode, true, 0));
    expected.extend([read(REG_INT_STATUS, 1), read(REG_TEMP_DATA_XLSB, 6)]);
    assert_eq!(m.take(), expected);
    m.script(REG_INT_STATUS, [[0x00]]);
    assert!(oor_call(mode, &mut dev).unwrap());
}

/// `read_fifo_irq`: the pin, the count, one burst, then `INT_STATUS`,
/// whose FIFO flags `fifo_status` then reports once.
fn read_fifo_irq_order<B: Make>(mode: Mode) {
    let (m, mut dev) = armed_fifo::<B>(mode, 2);
    m.script_pin([false, true]);
    m.script(REG_FIFO_COUNT, [[2]]);
    m.script(
        REG_FIFO_DATA,
        [burst(&[frame(20, 100_000), frame(21, 99_000)])],
    );
    m.script(REG_INT_STATUS, [[FIFO_THS], [0x00]]);
    let mut out = [Measurement::default(); FIFO_MAX_FRAMES];
    assert_eq!(fifo_irq(mode, &mut dev, &m, &mut out).unwrap(), 2);
    assert_eq!((out[1].temperature, out[1].pressure), (21.0, 99_000.0));
    let mut expected = pin_active(mode, true, 1);
    expected.extend([
        read(REG_FIFO_COUNT, 1),
        read(REG_FIFO_DATA, 12),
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
    m.script(REG_FIFO_COUNT, [[5]]);
    m.script(REG_FIFO_DATA, [burst(&[frame(1, 1_000), frame(2, 2_000)])]);
    m.script(REG_INT_STATUS, [[FIFO_THS]]);
    let mut out = [Measurement::default(); 2];
    assert_eq!(fifo_irq(mode, &mut dev, &m, &mut out).unwrap(), 2);
    let mut expected = pin_active(mode, true, 0);
    expected.extend([
        read(REG_FIFO_COUNT, 1),
        read(REG_FIFO_DATA, 12),
        read(REG_INT_STATUS, 1),
    ]);
    assert_eq!(m.take(), expected);
}

/// An empty FIFO after the pin: 0 frames, no burst, the status still read.
fn read_fifo_irq_empty<B: Make>(mode: Mode) {
    let (m, mut dev) = armed_fifo::<B>(mode, 4);
    m.script_pin([true]);
    m.script(REG_FIFO_COUNT, [[0]]);
    m.script(REG_INT_STATUS, [[0x00]]);
    let mut out = [Measurement::default(); 4];
    assert_eq!(fifo_irq(mode, &mut dev, &m, &mut out).unwrap(), 0);
    let mut expected = pin_active(mode, true, 0);
    expected.extend([read(REG_FIFO_COUNT, 1), read(REG_INT_STATUS, 1)]);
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

/// `fifo_status` reads each flag, needs no pin, and takes only its own
/// bits: data-ready and out-of-range stay for their callers, and
/// `out_of_range` leaves the FIFO flags.
fn fifo_status_flags<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    assert!(start_fifo_watermark(mode, &mut dev, 4).is_ok());
    m.take();
    m.script(REG_INT_STATUS, [[FIFO_FULL | DRDY | OOR_P], [0x00]]);
    let status = fifo_status_call(mode, &mut dev);
    assert_eq!(
        status,
        FifoStatus {
            watermark: false,
            full: true
        }
    );
    assert_eq!(m.take(), [read(REG_INT_STATUS, 1)]);
    assert!(oor_call(mode, &mut dev).unwrap());
    assert!(dispatch!(mode, dev.read_normal(0), dev.read_normal_async(0)).is_ok());
    m.script(REG_INT_STATUS, [[FIFO_THS | OOR_P], [0x00]]);
    assert!(oor_call(mode, &mut dev).unwrap());
    let status = fifo_status_call(mode, &mut dev);
    assert_eq!(
        status,
        FifoStatus {
            watermark: true,
            full: false
        }
    );
    assert_eq!(fifo_status_call(mode, &mut dev), FifoStatus::default());
}

/// FIFO mode with an out-of-range window and an interrupt: full, threshold
/// and out-of-range on the pin.
fn start_fifo_with_out_of_range_and_pin<B: Make>(mode: Mode) {
    let (m, mut dev) = setup::<B>(mode);
    dev.set_out_of_range(Some(oor_example()));
    dev.set_interrupt(Some(IntConfig::default()));
    assert!(start_fifo_watermark(mode, &mut dev, 12).is_ok());
    let trace = m.take();
    let tail = fifo_watermark_tail(12);
    let head = &trace[..trace.len() - tail.len()];
    assert_ends_with(head, &[write(REG_INT_SOURCE, &[0b0000_1110])]);
    assert_eq!(trace[trace.len() - tail.len()..], tail);
}

/// The pin-setting change over SPI in raw bytes: sources off, `INT_STATUS`
/// read, `INT_CONFIG`, 1 µs of CSB idle time (§5.5.4), sources on.
fn set_interrupt_spi_wire(mode: Mode) {
    let m = chip();
    let mut dev = new::<SpiBus>(&m, mode).unwrap();
    m.take();
    dev.set_interrupt(Some(IntConfig::default()));
    assert!(start_normal_25hz(mode, &mut dev).is_ok());
    let trace = m.take();
    let at = trace
        .iter()
        .position(|e| *e == spi(&[0x15, 0x00], 0))
        .unwrap();
    assert_eq!(
        trace[at..at + 5],
        [
            spi(&[0x15, 0x00], 0), // write INT_SOURCE: all off
            spi(&[0xA7], 1),       // read INT_STATUS
            spi(&[0x14, 0x3B], 0), // write INT_CONFIG
            Event::Delay { ns: 1_000 },
            spi(&[0x15, 0x01], 0), // write INT_SOURCE: data-ready
        ]
    );
}

/// `Debug` shows the driver and its interface (the I2C address) and nothing
/// else; the mock bus and delay don't implement `Debug`, so it needs neither.
fn debug_shows_the_interface<B: Make + core::fmt::Debug>(mode: Mode) {
    let (_m, dev) = setup::<B>(mode);
    let want = if on_spi() {
        "Bmp581 { bus: SpiInterface { .. }, .. }"
    } else {
        "Bmp581 { bus: I2cInterface { addr: 0x46, .. }, .. }"
    };
    assert_eq!(format!("{dev:?}"), want);
}

transports!(
    spi_dummy = 0;
    bus_error,
    debug_shows_the_interface,
    new_trace,
    new_bmp585,
    new_wrong_chip_id,
    new_nvm_not_ready,
    new_nvm_error,
    sleep,
    read_forced,
    read_forced_timeout,
    read_forced_repeat_skips_config,
    read_forced_new_osr_rewrites_config,
    read_forced_new_osr_t_rewrites_config,
    read_forced_after_timeout_rewrites_config,
    read_forced_after_other_modes_rewrites_config,
    start_normal,
    start_normal_osr_t_and_iir_t,
    start_normal_after_start_fifo_turns_fifo_off,
    start_normal_after_rejected_start_fifo_turns_fifo_off,
    fifo_off_after_soft_reset_and_deep_standby,
    start_normal_valid_with_osr_bits,
    start_normal_odr_invalid,
    read_normal,
    read_normal_timeout,
    read_normal_zero_timeout_ready,
    read_normal_zero_timeout_not_ready,
    deep_standby,
    start_fifo_streaming,
    start_fifo_twice,
    start_fifo_default_config,
    start_fifo_both_iirs,
    start_fifo_stop_on_full,
    start_fifo_odr_invalid,
    fifo_count,
    read_fifo_returns_available_frames,
    read_fifo_clamps_to_output_buffer,
    read_fifo_clamps_to_fifo_depth,
    read_fifo_nothing_to_read,
    read_fifo_stops_at_empty_frame,
    soft_reset,
    soft_reset_nvm_error,
    read_forced_after_soft_reset,
    release,
    get_measurement_presets,
    read_temperature,
    read_temperature_negative,
    read_temperature_clears_forced_cache,
    read_temperature_after_start_fifo,
    read_temperature_timeout,
    set_out_of_range_rewrites_forced_config,
    start_normal_with_out_of_range,
    start_fifo_with_out_of_range,
    read_temperature_ignores_out_of_range,
    out_of_range_reads_int_status,
    out_of_range_then_read_normal_keeps_the_sample,
    read_normal_then_out_of_range_keeps_the_flag,
    read_forced_keeps_the_out_of_range_flag,
    start_normal_clears_kept_flags,
    forced_trigger_clears_kept_data_ready,
    soft_reset_clears_out_of_range,
    set_interrupt_then_start_normal,
    int_config_fields,
    second_start_keeps_the_pin_setting,
    set_interrupt_none_turns_the_pin_off,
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
    read_normal_irq_takes_a_kept_flag,
    read_normal_irq_with_out_of_range,
    read_fifo_irq_order,
    read_fifo_irq_small_out,
    read_fifo_irq_empty,
    read_fifo_irq_timeout,
    fifo_status_flags,
    start_fifo_with_out_of_range_and_pin,
);

// SPI only: the wire bytes, written out with no framing helper.
both_modes!(new_spi_wire, soft_reset_spi_wire, set_interrupt_spi_wire);
