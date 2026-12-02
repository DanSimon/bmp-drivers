# bmp-drivers

Embedded Rust drivers for Bosch BMP barometric pressure and temperature sensors, built on [`embedded-hal`](https://github.com/rust-embedded/embedded-hal) v1.0.

| Sensor | Interface | Temperature | Pressure | Notes |
|--------|-----------|-------------|----------|-------|
| [BMP180](https://www.bosch-sensortec.com/products/environmental-sensors/pressure-sensors/bmp180/) | I2C | ✓ | ✓ | Legacy sensor, integer compensation |
| [BMP280](https://www.bosch-sensortec.com/products/environmental-sensors/pressure-sensors/bmp280/) | I2C, SPI | ✓ | ✓ | Forced and Normal modes |
| [BMP390](https://www.bosch-sensortec.com/products/environmental-sensors/pressure-sensors/bmp390/) | I2C, SPI | ✓ | ✓ | High accuracy, FIFO, INT pin |
| BMP388 | I2C, SPI | ✓ | ✓ | Predecessor of the BMP390, driven by `bmp390::Bmp390` |
| [BMP581](https://www.bosch-sensortec.com/products/environmental-sensors/pressure-sensors/bmp581/) | I2C, SPI | ✓ | ✓ | Hardware-compensated output, FIFO, INT pin |
| [BMP585](https://www.bosch-sensortec.com/products/environmental-sensors/pressure-sensors/bmp585/) | I2C, SPI | ✓ | ✓ | Driven by `bmp581::Bmp581` |

The BMP388 shares the BMP390's register map and compensation, and the BMP585
the BMP581's, so each pair uses one driver, which accepts either chip ID.

## Features

- `#![no_std]`, for bare-metal embedded targets
- Both **blocking** (`embedded-hal`) and **async** (`embedded-hal-async`) APIs
- I2C on every model; 4-wire SPI (`SpiDevice`) on the BMP280, BMP390 and BMP581
- One `Measurement` type for every sensor, with altitude and sea-level-pressure helpers
- One-shot reads, temperature-only reads and a soft reset on every model; continuous
  (Normal mode) reads on the BMP280, BMP390 and BMP581
- Sensor-specific configuration enums (oversampling, IIR filter, ODR, standby time)
- A model-agnostic `GetMeasurement` trait with `SampleSettings` quality presets
- BMP390 and BMP581: FIFO batching with a configurable watermark, and reads
  that wait on the INT pin instead of polling the bus

## Quickstart

Add to `Cargo.toml`:

```toml
[dependencies]
bmp-drivers = "0.1"
```

To leave out the async API:

```toml
bmp-drivers = { version = "0.1", default-features = false }
```

The drivers take any `embedded-hal` bus and delay, so the examples are written
against the traits; pass your HAL's I2C bus (or `SpiDevice`) and delay.

A BMP390 over I2C, blocking:

```rust
use bmp_drivers::Error;
use bmp_drivers::bmp390::{ADDR_SDO_HIGH, Bmp390, IirFilter, Odr, OsrP, OsrT};
use embedded_hal::{delay::DelayNs, i2c::I2c};

fn run<I2C: I2c, D: DelayNs>(i2c: I2C, delay: D) -> Result<(), Error<I2C::Error>> {
    let mut sensor = Bmp390::new(i2c, delay, ADDR_SDO_HIGH)?;

    // One-shot measurement
    let m = sensor.read_forced(OsrP::X8, OsrT::X1, IirFilter::Off)?;
    // m.temperature (°C), m.pressure (Pa), m.altitude_m() (meters)

    // Continuous normal mode
    sensor.start_normal(Odr::Hz25, OsrP::X4, OsrT::X1, IirFilter::Coeff3)?;
    for _ in 0..10 {
        let m = sensor.read_normal(100)?;
        // process m ...
    }
    Ok(())
}
```

A BMP581 over I2C, async. Every method has an `_async` twin, the constructors
too: an async application should use them, since `new()` waits in `DelayNs`.

```rust
use bmp_drivers::{Error, Measurement};
use bmp_drivers::bmp581::{ADDR_SDO_LOW, Bmp581, OsrP, OsrT};
use embedded_hal_async::{delay::DelayNs, i2c::I2c};

async fn read<I2C: I2c, D: DelayNs>(i2c: I2C, delay: D) -> Result<Measurement, Error<I2C::Error>> {
    let mut sensor = Bmp581::new_async(i2c, delay, ADDR_SDO_LOW).await?;
    sensor.read_forced_async(OsrP::X16, OsrT::X1).await
}
```

Over SPI, construct with `new_spi(spi, delay)` instead; every other method is
the same.

The [`examples/`](examples) directory in the repository has a complete
program per sensor that runs on the host against a simulated chip:

```bash
cargo run --example bmp390_i2c
```

## Hardware status

Every driver is tested against simulated buses. These have also run on real
sensors, through the hardware test suite in [`hwtests/`](https://github.com/DanSimon/bmp-drivers/tree/master/hwtests), blocking and
async:

| Sensor | Transport | On hardware | Host MCU |
|--------|-----------|-------------|----------|
| BMP180 | I2C | ✓ | nRF52840 |
| BMP280 | I2C | ✓ | nRF52840 |
| BMP390 | I2C | ✓ | nRF52840 |
| BMP581 | I2C | ✓ | nRF54L15 |

On hardware, the suite covers one-shot reads at every oversampling setting, the
`SampleSettings` presets and their timing, temperature-only reads, Normal mode,
FIFO batching (BMP390, BMP581), sleep and soft reset, deep standby (BMP581),
and out-of-range detection (BMP581).

Verified against simulated buses only: SPI on every model, the INT pin, and the
BMP388 and BMP585.

## Documentation

The [API documentation](https://docs.rs/bmp-drivers) covers each driver's
calls, the I2C addresses and SPI settings, the FIFO and INT pin, the
model-agnostic `generic` module, and the time every call waits. Changes in
each release are in [CHANGELOG.md](CHANGELOG.md), and how a release is made is
in [docs/releasing.md](https://github.com/DanSimon/bmp-drivers/blob/master/docs/releasing.md).

## Cargo features

| Feature | Default | Description |
|---------|---------|-------------|
| `async`  | ✓ | Enables async API via `embedded-hal-async` |
| `defmt`  |   | Derives `defmt::Format` on `Error`, `Measurement` and the configuration enums (for `Error`, the I2C or SPI error type must also implement `defmt::Format`) |

## Minimum supported Rust version

Rust **1.88**. Raising it is a minor release.

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or [MIT license](LICENSE-MIT) at your option.

`bmp-drivers` is an independent project. It is not affiliated with or endorsed
by Bosch Sensortec.

### Contribution

Unless you explicitly state otherwise, any contribution intentionally submitted
for inclusion in the work by you, as defined in the Apache-2.0 license, shall be
dual licensed as above, without any additional terms or conditions.

See [CONTRIBUTING.md](https://github.com/DanSimon/bmp-drivers/blob/master/CONTRIBUTING.md) for how to build, test and submit changes.
