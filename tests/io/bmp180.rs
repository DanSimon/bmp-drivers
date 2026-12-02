//! BMP180 sequence tests. Registers and bytes are from the BMP180 datasheet
//! (BST-BMP180-DS000, sections 3.3–3.5 and 5), not the driver's constants.
//!
//! Read traces include the conversion waits: the datasheet maximum conversion
//! times (section 3.3.1: 4.5 ms for temperature, 4.5 / 7.5 / 13.5 / 25.5 ms for
//! pressure at oss 0–3) rounded up to whole milliseconds.

use bmp_drivers::Error;
use bmp_drivers::bmp180::{Bmp180, OversampleSetting};
#[cfg(feature = "async")]
use bmp_drivers::generic::GetMeasurementAsync;
use bmp_drivers::generic::{GetMeasurement, SampleSettings};

use crate::mock::*;

/// The BMP180's fixed I2C address.
const ADDR: u8 = 0x77;
/// `id` register and the value a BMP180 reports in it.
const REG_ID: u8 = 0xD0;
const CHIP_ID: u8 = 0x55;
/// `soft reset` register and the reset command.
const REG_SOFT_RESET: u8 = 0xE0;
const SOFT_RESET: u8 = 0xB6;
/// Start-up time after a reset (datasheet `t_Startup`, 10 ms), before the next
/// access.
const STARTUP_MS: u32 = 10;
/// `ctrl_meas` register and its commands.
const REG_CTRL_MEAS: u8 = 0xF4;
const CMD_TEMP: u8 = 0x2E;
/// Pressure command for oss = 0..=3: `0x34 + (oss << 6)`.
const CMD_PRESS: [u8; 4] = [0x34, 0x74, 0xB4, 0xF4];
/// Waits after the temperature and the oss = 0..=3 pressure commands, in ms.
const TEMP_WAIT_MS: u32 = 5;
const PRESS_WAIT_MS: [u32; 4] = [5, 8, 14, 26];
/// `out_msb`, start of the 2-byte UT / 3-byte UP result.
const REG_OUT_MSB: u8 = 0xF6;
/// Start of the 22-byte calibration EEPROM (AC1 … MD, big-endian).
const REG_CALIB: u8 = 0xAA;

const OSS: [OversampleSetting; 4] = [
    OversampleSetting::UltraLowPower,
    OversampleSetting::Standard,
    OversampleSetting::HighRes,
    OversampleSetting::UltraHighRes,
];

type Dev = Bmp180<MockI2c, MockDelay>;

/// The datasheet's example calibration (section 3.5), big-endian.
fn datasheet_calib() -> [u8; 22] {
    let words: [i32; 11] = [
        408, -72, -14383, 32741, 32757, 23153, 6190, 4, -32768, -8711, 2868,
    ];
    let mut buf = [0u8; 22];
    for (i, w) in words.iter().enumerate() {
        buf[2 * i..2 * i + 2].copy_from_slice(&(*w as u16).to_be_bytes());
    }
    buf
}

/// UT as `out_msb, out_lsb`.
fn ut_bytes(ut: u16) -> [u8; 2] {
    ut.to_be_bytes()
}

/// UP as `out_msb, out_lsb, out_xlsb` for `oss`: UP sits in the top
/// `16 + oss` bits; the bits below are filled with ones the driver must drop.
fn up_bytes(up: u32, oss: usize) -> [u8; 3] {
    let shift = 8 - oss;
    let v = (up << shift) | ((1 << shift) - 1);
    let [_, a, b, c] = v.to_be_bytes();
    [a, b, c]
}

/// Scripts the next `read`'s two results (UT, then UP).
fn script_sample(m: &Mock, ut: u16, up: u32, oss: usize) {
    m.script(REG_OUT_MSB, [&ut_bytes(ut)[..], &up_bytes(up, oss)[..]]);
}

fn new(m: &Mock, mode: Mode, oss: OversampleSetting) -> Result<Dev, Error<MockError>> {
    dispatch!(
        mode,
        Bmp180::new(m.i2c(), m.delay(), ADDR, oss),
        Bmp180::new_async(m.i2c(), m.delay(), ADDR, oss),
    )
}

/// A chip that answers the constructor, the driver built on it, and the log
/// drained.
fn setup(mode: Mode, oss: OversampleSetting) -> (Mock, Dev) {
    let m = Mock::new(ADDR);
    m.script(REG_ID, [[CHIP_ID]]);
    m.script(REG_CALIB, [datasheet_calib()]);
    let dev = new(&m, mode, oss).unwrap();
    m.take();
    (m, dev)
}

/// The trace of one `read` at `oss`: each command, its conversion wait, then
/// the result read.
fn read_trace(oss: usize) -> [Event; 6] {
    [
        write(REG_CTRL_MEAS, &[CMD_TEMP]),
        delay_ms(TEMP_WAIT_MS),
        read(REG_OUT_MSB, 2),
        write(REG_CTRL_MEAS, &[CMD_PRESS[oss]]),
        delay_ms(PRESS_WAIT_MS[oss]),
        read(REG_OUT_MSB, 3),
    ]
}

fn new_trace(mode: Mode) {
    let m = Mock::new(ADDR);
    m.script(REG_ID, [[CHIP_ID]]);
    m.script(REG_CALIB, [datasheet_calib()]);
    assert!(new(&m, mode, OversampleSetting::Standard).is_ok());
    assert_eq!(m.take(), new_events());
}

/// What a successful constructor does: identify the chip, reset it, wait out
/// the start-up time, read the calibration.
fn new_events() -> [Event; 4] {
    [
        read(REG_ID, 1),
        write(REG_SOFT_RESET, &[SOFT_RESET]),
        delay_ms(STARTUP_MS),
        read(REG_CALIB, 22),
    ]
}

fn new_wrong_chip_id(mode: Mode) {
    let m = Mock::new(ADDR);
    m.script(REG_ID, [[0x58]]); // a BMP280
    assert_eq!(
        new(&m, mode, OversampleSetting::Standard).unwrap_err(),
        Error::InvalidChipId(0x58)
    );
    assert_eq!(m.take(), [read(REG_ID, 1)]);
}

fn new_invalid_calibration(mode: Mode) {
    let mut cases = vec![[0x00; 22], [0xFF; 22]];
    // One bad word anywhere, MB included, is enough.
    for word in [0, 8, 10] {
        for bad in [[0x00, 0x00], [0xFF, 0xFF]] {
            let mut calib = datasheet_calib();
            calib[2 * word..2 * word + 2].copy_from_slice(&bad);
            cases.push(calib);
        }
    }
    for calib in cases {
        let m = Mock::new(ADDR);
        m.script(REG_ID, [[CHIP_ID]]);
        m.script(REG_CALIB, [calib]);
        assert!(
            matches!(
                new(&m, mode, OversampleSetting::Standard),
                Err(Error::InvalidCalibration)
            ),
            "{calib:02x?}"
        );
        assert_eq!(m.take(), new_events());
    }
}

fn read_above_25_c(mode: Mode) {
    // UT 37700 is +84.5 °C with the datasheet calibration; X3 in B4 is
    // negative here. Expected values from the unit-test reference table.
    let (m, mut dev) = setup(mode, OversampleSetting::UltraHighRes);
    script_sample(&m, 37700, 274643, 3);
    let meas = dispatch!(mode, dev.read(), dev.read_async()).unwrap();
    assert_eq!(meas.temperature, 84.5);
    assert_eq!(meas.pressure, 116889.0);
    assert_eq!(m.take(), read_trace(3));
}

fn read_invalid_sample(mode: Mode) {
    let (m, mut dev) = setup(mode, OversampleSetting::Standard);
    // UT 20285 makes the temperature divisor X1 + MD zero.
    script_sample(&m, 20285, 23843 << 1, 1);
    let r = dispatch!(mode, dev.read(), dev.read_async());
    assert!(matches!(r, Err(Error::InvalidSample)));
    assert_eq!(m.take(), read_trace(1));
    // UP = 0 is below B3.
    script_sample(&m, 27898, 0, 1);
    let r = dispatch!(mode, dev.read(), dev.read_async());
    assert!(matches!(r, Err(Error::InvalidSample)));
}

fn read_each_oversampling(mode: Mode) {
    // UT / UP for 11.5 °C and about 100.5 kPa at each oss, with the expected
    // pressure from the same datasheet transcription as the unit-test table.
    let cases = [
        (34331, 100524.0),
        (68662, 100526.0),
        (137322, 100524.0),
        (274643, 100524.0),
    ];
    for (oss, (up, pressure)) in cases.into_iter().enumerate() {
        let (m, mut dev) = setup(mode, OSS[oss]);
        script_sample(&m, 17801, up, oss);
        let r = dispatch!(mode, dev.read(), dev.read_async());
        let meas = r.unwrap();
        assert_eq!(meas.temperature, 11.5, "oss {oss}");
        assert_eq!(meas.pressure, pressure, "oss {oss}");
        assert_eq!(m.take(), read_trace(oss), "oss {oss}");
    }
}

fn read_datasheet_example(mode: Mode) {
    let (m, mut dev) = setup(mode, OversampleSetting::UltraLowPower);
    script_sample(&m, 27898, 23843, 0);
    let meas = dispatch!(mode, dev.read(), dev.read_async()).unwrap();
    assert_eq!(meas.temperature, 15.0);
    assert_eq!(meas.pressure, 69964.0);
}

fn set_oversample_changes_next_read(mode: Mode) {
    let (m, mut dev) = setup(mode, OversampleSetting::UltraLowPower);
    script_sample(&m, 27898, 23843, 0);
    assert!(dispatch!(mode, dev.read(), dev.read_async()).is_ok());
    assert_eq!(m.take(), read_trace(0));

    dev.set_oversample(OversampleSetting::UltraHighRes);
    script_sample(&m, 27898, 23843 << 3, 3);
    assert!(dispatch!(mode, dev.read(), dev.read_async()).is_ok());
    assert_eq!(m.take(), read_trace(3));
}

fn sleep(mode: Mode) {
    let (m, mut dev) = setup(mode, OversampleSetting::Standard);
    assert!(dispatch!(mode, dev.sleep(), dev.sleep_async()).is_ok());
    assert_eq!(m.take(), [write(REG_CTRL_MEAS, &[0x00])]);
}

/// `soft_reset` resets and waits out the start-up time, as the constructor
/// does; the calibration is not read again, and the oversampling is kept.
fn soft_reset(mode: Mode) {
    let (m, mut dev) = setup(mode, OversampleSetting::HighRes);
    assert!(dispatch!(mode, dev.soft_reset(), dev.soft_reset_async()).is_ok());
    assert_eq!(
        m.take(),
        [write(REG_SOFT_RESET, &[SOFT_RESET]), delay_ms(STARTUP_MS)]
    );
    script_sample(&m, 27898, 23843 << 2, 2);
    assert!(dispatch!(mode, dev.read(), dev.read_async()).is_ok());
    assert_eq!(m.take(), read_trace(2));
}

/// `read_temperature` runs only the temperature conversion, and does not
/// disturb the pressure setting of the next `read`.
fn read_temperature(mode: Mode) {
    let (m, mut dev) = setup(mode, OversampleSetting::HighRes);
    m.script(REG_OUT_MSB, [ut_bytes(27898)]);
    let t = dispatch!(mode, dev.read_temperature(), dev.read_temperature_async()).unwrap();
    assert_eq!(t, 15.0);
    assert_eq!(
        m.take(),
        [
            write(REG_CTRL_MEAS, &[CMD_TEMP]),
            delay_ms(TEMP_WAIT_MS),
            read(REG_OUT_MSB, 2),
        ]
    );
    script_sample(&m, 27898, 23843 << 2, 2);
    assert!(dispatch!(mode, dev.read(), dev.read_async()).is_ok());
    assert_eq!(m.take(), read_trace(2));
}

fn read_temperature_invalid_sample(mode: Mode) {
    let (m, mut dev) = setup(mode, OversampleSetting::Standard);
    // UT 20285 makes the temperature divisor X1 + MD zero.
    m.script(REG_OUT_MSB, [ut_bytes(20285)]);
    let r = dispatch!(mode, dev.read_temperature(), dev.read_temperature_async());
    assert!(matches!(r, Err(Error::InvalidSample)));
}

/// `release` hands back the bus and delay the driver was built on, and
/// touches neither.
fn release(mode: Mode) {
    let (m, dev) = setup(mode, OversampleSetting::Standard);
    assert_released(&m, dev.release());
}

fn get_measurement_presets(mode: Mode) {
    let presets = [
        SampleSettings::Fast,
        SampleSettings::Balanced,
        SampleSettings::HighRes,
        SampleSettings::UltraHighRes,
    ];
    for (oss, preset) in presets.into_iter().enumerate() {
        // Construct at a different setting so the preset has to change it.
        let (m, mut dev) = setup(mode, OSS[3 - oss]);
        script_sample(&m, 27898, 23843 << oss, oss);
        let r = dispatch!(
            mode,
            dev.get_measurement(preset),
            dev.get_measurement_async(preset),
        );
        assert!(r.is_ok(), "{preset:?}");
        assert_eq!(m.take(), read_trace(oss), "{preset:?}");
    }
}

/// `Debug` shows the driver and its I2C address and nothing else; the mock
/// bus and delay don't implement `Debug`, so it needs neither.
fn debug_shows_the_interface(mode: Mode) {
    let (_m, dev) = setup(mode, OversampleSetting::Standard);
    assert_eq!(
        format!("{dev:?}"),
        "Bmp180 { bus: I2cInterface { addr: 0x77, .. }, .. }"
    );
}

both_modes!(
    debug_shows_the_interface,
    new_trace,
    new_wrong_chip_id,
    new_invalid_calibration,
    read_each_oversampling,
    read_above_25_c,
    read_invalid_sample,
    read_datasheet_example,
    set_oversample_changes_next_read,
    read_temperature,
    read_temperature_invalid_sample,
    sleep,
    soft_reset,
    release,
    get_measurement_presets,
);
