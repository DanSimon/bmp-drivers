//! BMP581 with the async API, over I2C and over SPI: one-shot reads, a
//! temperature-only read, and Normal mode. Runs on the host against a
//! simulated chip (`common`) with a minimal executor; on a board, pass your
//! HAL's async I2C bus or `SpiDevice` and delay, and run it on your executor.

mod common;

use bmp_drivers::bmp581::{ADDR_SDO_LOW, Bmp581, IirFilter, Odr, OsrP, OsrT};
use bmp_drivers::generic::{GetMeasurementAsync, SampleSettings};
use common::{Sim, SimDelay, block_on};

/// A chip reading 22.5 °C and 100 000 Pa (the BMP581 needs no calibration).
fn chip() -> Sim {
    Sim::new(&[
        (0x01, &[0x50]),                               // chip ID
        (0x1D, &[0x00, 0x80, 0x16, 0x00, 0xA8, 0x61]), // temp, press
        (0x27, &[0x01]),                               // INT_STATUS: data ready
        (0x28, &[0x02]),                               // STATUS: NVM ready
        (0x38, &[0x80]),                               // OSR_EFF: the ODR fits the oversampling
    ])
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    block_on(run())
}

async fn run() -> Result<(), Box<dyn std::error::Error>> {
    let delay = SimDelay::default();

    // I2C. Use the `_async` constructor in an async application: `new()`
    // would spend its ~22 ms start-up in a blocking delay.
    let mut sensor = Bmp581::new_async(chip(), delay.clone(), ADDR_SDO_LOW).await?;
    println!("new_async: waited {} ms", delay.lap_ms());

    let m = sensor.read_forced_async(OsrP::X16, OsrT::X1).await?;
    println!(
        "read_forced_async: {:.2} °C, {:.0} Pa (waited {} ms)",
        m.temperature,
        m.pressure,
        delay.lap_ms()
    );
    // The same settings again: only the conversion is triggered.
    sensor.read_forced_async(OsrP::X16, OsrT::X1).await?;
    println!("read_forced_async again: waited {} ms", delay.lap_ms());

    let m = sensor
        .get_measurement_async(SampleSettings::Balanced)
        .await?;
    println!(
        "get_measurement_async(Balanced): {:.0} Pa (waited {} ms)",
        m.pressure,
        delay.lap_ms()
    );
    let (_i2c, _delay) = sensor.release();

    // SPI: the `SpiDevice` owns chip select.
    let mut sensor = Bmp581::new_spi_async(chip(), delay.clone()).await?;
    println!("new_spi_async: waited {} ms", delay.lap_ms());

    let t = sensor.read_temperature_async(OsrT::X1).await?;
    println!(
        "read_temperature_async: {t:.2} °C (waited {} ms)",
        delay.lap_ms()
    );

    sensor
        .start_normal_async(
            Odr::Hz10,
            OsrP::X16,
            OsrT::X1,
            IirFilter::Coeff3,
            IirFilter::Off,
        )
        .await?;
    println!("start_normal_async: waited {} ms", delay.lap_ms());
    let m = sensor.read_normal_async(150).await?;
    println!(
        "read_normal_async: {:.2} °C, {:.0} Pa",
        m.temperature, m.pressure
    );

    sensor.sleep_async().await?;
    Ok(())
}
