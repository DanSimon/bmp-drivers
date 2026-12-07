//! BMP180 over I2C, blocking: reads at a fixed oversampling, and how a
//! `get_measurement` preset changes it. Runs on the host against a simulated
//! chip (`common`); on a board, pass your HAL's I2C bus and delay instead.

mod common;

use bmp_drivers::bmp180::{ADDR, Bmp180, OversampleSetting};
use bmp_drivers::generic::{GetMeasurement, SampleSettings};
use common::{Sim, SimDelay};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    // The datasheet's worked example: its calibration and raw readings,
    // which compensate to 15.0 °C and 69 964 Pa.
    let chip = Sim::new(&[(0xD0, &[0x55]), (0xAA, &calibration())]).on_write(|regs, reg, val| {
        // The BMP180 puts a conversion's result in 0xF6.. according to the
        // command written to the control register 0xF4.
        if reg == 0xF4 & 0x7F {
            let out: &[u8] = if val == 0x2E {
                &[0x6C, 0xFA] // UT = 27898
            } else {
                &[0x5D, 0x23, 0x00] // UP = 23843 << oss
            };
            regs[0x76..0x76 + out.len()].copy_from_slice(out);
        }
    });
    let delay = SimDelay::default();

    let mut sensor = Bmp180::new(chip, delay.clone(), ADDR, OversampleSetting::UltraLowPower)?;
    println!("new: waited {} ms", delay.lap_ms());

    let m = sensor.read()?;
    println!(
        "read (UltraLowPower): {:.1} °C, {:.0} Pa (waited {} ms)",
        m.temperature,
        m.pressure,
        delay.lap_ms()
    );

    // The BMP180 keeps its oversampling as driver state: a preset read sets
    // it, and later `read()` calls keep using it.
    sensor.get_measurement(SampleSettings::UltraHighRes)?;
    println!(
        "get_measurement(UltraHighRes): waited {} ms",
        delay.lap_ms()
    );
    sensor.read()?;
    println!("read (still UltraHighRes): waited {} ms", delay.lap_ms());
    sensor.set_oversample(OversampleSetting::UltraLowPower);
    sensor.read()?;
    println!("read (UltraLowPower again): waited {} ms", delay.lap_ms());

    let t = sensor.read_temperature()?;
    println!("read_temperature: {t:.1} °C (waited {} ms)", delay.lap_ms());
    Ok(())
}

/// Returns the datasheet example's `AC1` … `MD`, as the 22 big-endian bytes
/// from register `0xAA`.
fn calibration() -> [u8; 22] {
    let words: [i32; 11] = [
        408, -72, -14383, 32741, 32757, 23153, 6190, 4, -32768, -8711, 2868,
    ];
    let mut out = [0u8; 22];
    for (i, w) in words.iter().enumerate() {
        out[2 * i..2 * i + 2].copy_from_slice(&(*w as u16).to_be_bytes());
    }
    out
}
