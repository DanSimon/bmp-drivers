//! BMP280 over 4-wire SPI, blocking: a one-shot read, then Normal mode.
//! Runs on the host against a simulated chip (`common`); on a board, pass
//! your HAL's `SpiDevice` (which owns chip select) and delay instead.

mod common;

use bmp_drivers::bmp280::{Bmp280, IirFilter, OsrP, OsrT, StandbyTime};
use common::{Sim, SimDelay};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    // The datasheet's worked example: its calibration and raw readings,
    // which compensate to 25.08 °C and 100 653 Pa.
    let chip = Sim::new(&[
        (0xD0, &[0x58]), // chip ID
        (0x88, &calibration()),
        (0xF7, &[0x65, 0x5A, 0xC0, 0x7E, 0xED, 0x00]), // press, temp
    ]);
    let delay = SimDelay::default();

    // The simulated chip finishes a conversion at once; a real one takes the
    // datasheet's conversion time, which the driver polls for in 1 ms steps.
    let mut sensor = Bmp280::new_spi(chip, delay)?;

    let m = sensor.read_forced(OsrP::X4, OsrT::X1, IirFilter::Off)?;
    println!(
        "read_forced: {:.2} °C, {:.0} Pa, {:.1} m",
        m.temperature,
        m.pressure,
        m.altitude_m()
    );

    // Normal mode: the chip samples on its own, about every
    // conversion time + standby time (here ~13 ms + 62.5 ms).
    sensor.start_normal(StandbyTime::Ms62_5, OsrP::X4, OsrT::X1, IirFilter::Coeff4)?;
    for _ in 0..3 {
        // The BMP280 has no data-ready flag: this returns the latest sample
        // once no conversion is running, so call it at most once per period
        // or it can return the same sample again.
        let m = sensor.read_normal(100)?;
        println!("read_normal: {:.2} °C, {:.0} Pa", m.temperature, m.pressure);
    }

    sensor.sleep()?;
    let (_spi, _delay) = sensor.release();
    Ok(())
}

/// Returns the datasheet example's trim values `dig_T1` … `dig_P9`, as the
/// 24 little-endian bytes from register `0x88`.
fn calibration() -> [u8; 24] {
    let words: [i32; 12] = [
        27504, 26435, -1000, 36477, -10685, 3024, 2855, 140, -7, 15500, -14600, 6000,
    ];
    let mut out = [0u8; 24];
    for (i, w) in words.iter().enumerate() {
        out[2 * i..2 * i + 2].copy_from_slice(&(*w as u16).to_le_bytes());
    }
    out
}
