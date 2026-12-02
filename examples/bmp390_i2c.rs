//! BMP390 over I2C, blocking: a one-shot read, a read through the
//! model-agnostic `GetMeasurement` trait, then Normal mode. Runs on the host
//! against a simulated chip (`common`); on a board, pass your HAL's I2C bus
//! and delay instead.

mod common;

use bmp_drivers::Measurement;
use bmp_drivers::bmp390::{ADDR_SDO_HIGH, Bmp390, IirFilter, Odr, OsrP, OsrT};
use bmp_drivers::generic::{GetMeasurement, SampleSettings};
use common::{Sim, SimDelay};

/// Works with any sensor in the crate.
fn sample<S: GetMeasurement>(sensor: &mut S) -> Result<Measurement, S::Error> {
    sensor.get_measurement(SampleSettings::HighRes)
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    // Trim and raw readings that compensate to about 22.45 °C and 99 540 Pa.
    let chip = Sim::new(&[
        (0x00, &[0x60]),                               // chip ID
        (0x03, &[0x70]), // STATUS: command ready, pressure and temperature data ready
        (0x04, &[0xCD, 0x29, 0x63, 0xB2, 0xAA, 0x7E]), // press, temp
        (
            0x31,
            &[
                0x82, 0x6B, 0x22, 0x4B, 0xF9, 0x4D, 0xFB, 0x1B, 0xF4, 0x23, 0x01, 0x3B, 0x62, 0xB1,
                0x75, 0x03, 0xFA, 0x8C, 0x3E, 0x13, 0xC7,
            ],
        ),
    ]);
    let delay = SimDelay::default();

    let mut sensor = Bmp390::new(chip, delay.clone(), ADDR_SDO_HIGH)?;
    println!("new: waited {} ms", delay.lap_ms());

    let m = sensor.read_forced(OsrP::X8, OsrT::X1, IirFilter::Off)?;
    println!(
        "read_forced: {:.2} °C, {:.2} Pa (waited {} ms)",
        m.temperature,
        m.pressure,
        delay.lap_ms()
    );

    let m = sample(&mut sensor)?;
    println!(
        "get_measurement(HighRes): {:.2} °C, {:.2} Pa (waited {} ms)",
        m.temperature,
        m.pressure,
        delay.lap_ms()
    );

    // Normal mode at 25 Hz; `read_normal` polls the data-ready bits every
    // 1 ms, up to 100 ms.
    sensor.start_normal(Odr::Hz25, OsrP::X4, OsrT::X1, IirFilter::Coeff3)?;
    let m = sensor.read_normal(100)?;
    println!("read_normal: {:.2} °C, {:.2} Pa", m.temperature, m.pressure);

    // Knowing the altitude, calibrate the altitude baseline.
    let p0 = m.sea_level_pressure(120.0);
    println!("sea-level pressure at 120 m: {p0:.0} Pa");

    sensor.sleep()?;
    Ok(())
}
