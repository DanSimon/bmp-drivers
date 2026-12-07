//! Bus interfaces: the I2C and SPI register access a driver is generic over,
//! and the only code in the crate that calls the `embedded-hal` I2C and SPI
//! traits. The register methods are in `io_async.rs` (hand-written) and
//! `io_blocking.rs` (generated from it).
//!
//! A driver's type names its interface: `Bmp280<I2cInterface<I2C>, D>` is
//! built by `Bmp280::new`, `Bmp280<SpiInterface<SPI>, D>` by
//! `Bmp280::new_spi`. The interface types have no public constructor or
//! methods; the driver builds its own.
//!
//! # I2C
//!
//! The address follows the level of the chip's SDO pin: each sensor module
//! defines `ADDR_SDO_LOW` (SDO to GND) and `ADDR_SDO_HIGH` (SDO to VDDIO).
//! The BMP180's address is fixed, [`bmp180::ADDR`](crate::bmp180::ADDR).
//!
//! # SPI
//!
//! - 4-wire only (SCK, SDI, SDO, CSB); the chips' 3-wire mode isn't
//!   supported.
//! - SPI mode 0 or 3, MSB first. Clock limits: BMP280 10 MHz, BMP390
//!   10 MHz, BMP581 12 MHz (7 MHz at VDDIO ≤ 1.62 V).
//! - The `SpiDevice` owns chip select, one device per sensor
//!   (`embedded-hal-bus` provides `ExclusiveDevice` and shared-bus devices).
//!   Each register access is one `SpiDevice` transaction.
//! - The BMP280 and BMP390 switch to SPI the first time CSB goes low and stay
//!   in SPI mode until power-on reset. The BMP581 returns to I2C/I3C after
//!   every power-up and soft reset; its `new_spi` and `soft_reset` make the
//!   switch with a discarded read.
//! - Bus failures come back as [`Error::Bus`] carrying the `SpiDevice` error.

use crate::Error;

// The public `InterfaceAsync` trait's `async fn`s trip `async_fn_in_trait`.
// The lint is allowed here, not in `io_async.rs`, because the generator
// rejects the word anywhere in its output. The futures needn't be `Send`; see
// `generic::GetMeasurementAsync`.
#[cfg(feature = "async")]
#[allow(async_fn_in_trait)]
mod io_async;
mod io_blocking;

#[cfg(feature = "async")]
pub use io_async::InterfaceAsync;
pub use io_blocking::Interface;

/// Keeps [`Interface`] and `InterfaceAsync` implementable only in this crate.
mod sealed {
    /// Supertrait of the interface traits; implemented by the two interfaces.
    pub trait Sealed {}
}

/// A driver's I2C register access: the bus and the device's 7-bit address.
///
/// Built by a driver's `new` / `new_async`; it appears only in the driver's
/// type, as in `Bmp280<I2cInterface<I2C>, D>`.
pub struct I2cInterface<I2C> {
    i2c: I2C,
    addr: u8,
}

impl<I2C> I2cInterface<I2C> {
    /// Wraps `i2c` for the device at 7-bit address `addr`. Does no I/O.
    pub(crate) fn new(i2c: I2C, addr: u8) -> Self {
        Self { i2c, addr }
    }

    /// Returns the bus handle. Does no I/O.
    pub(crate) fn release(self) -> I2C {
        self.i2c
    }
}

impl<I2C> sealed::Sealed for I2cInterface<I2C> {}

/// Shows the address only, so it needs no `Debug` on the bus type.
impl<I2C> core::fmt::Debug for I2cInterface<I2C> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("I2cInterface")
            .field("addr", &format_args!("{:#04x}", self.addr))
            .finish_non_exhaustive()
    }
}

/// Bit 7 of an SPI control byte: set to read, clear to write. It takes the
/// place of bit 7 of the register address on every SPI-capable chip here.
const SPI_READ: u8 = 0x80;

/// A driver's 4-wire SPI register access: the `SpiDevice` (which owns chip
/// select) and how many dummy bytes the chip sends between the control byte
/// and the data on a read.
///
/// Built by a driver's `new_spi` / `new_spi_async`, which picks the dummy
/// byte count for its chip; it appears only in the driver's type, as in
/// `Bmp280<SpiInterface<SPI>, D>`.
pub struct SpiInterface<SPI> {
    spi: SPI,
    read_dummy_bytes: usize,
}

impl<SPI> SpiInterface<SPI> {
    /// Wraps `spi` for a chip that sends `read_dummy_bytes` (0 or 1) dummy
    /// bytes before read data. Does no I/O.
    pub(crate) fn new(spi: SPI, read_dummy_bytes: usize) -> Self {
        debug_assert!(read_dummy_bytes <= 1);
        Self {
            spi,
            read_dummy_bytes,
        }
    }

    /// Returns the SPI device. Does no I/O.
    pub(crate) fn release(self) -> SPI {
        self.spi
    }

    /// Returns the bytes written before a read of `reg`, and how many: the
    /// control byte with the read bit set, then the dummy bytes.
    fn read_header(&self, reg: u8) -> ([u8; 2], usize) {
        ([reg | SPI_READ, 0x00], 1 + self.read_dummy_bytes)
    }

    /// Returns the two bytes of a write of `val` to `reg`: the control byte
    /// with the read bit clear, then the value.
    fn write_frame(reg: u8, val: u8) -> [u8; 2] {
        [reg & !SPI_READ, val]
    }
}

impl<SPI> sealed::Sealed for SpiInterface<SPI> {}

/// Shows the type name only, so it needs no `Debug` on the SPI device type.
impl<SPI> core::fmt::Debug for SpiInterface<SPI> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("SpiInterface").finish_non_exhaustive()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Read sets bit 7 and appends the dummy bytes; write clears bit 7.
    /// Expected bytes per the BMP280 / BMP390 datasheets' SPI sections (§5.3).
    #[test]
    fn spi_framing() {
        let no_dummy = SpiInterface::new((), 0);
        let (h, n) = no_dummy.read_header(0xD0); // BMP280 `id`: bit 7 already set
        assert_eq!(&h[..n], [0xD0]);
        let one_dummy = SpiInterface::new((), 1);
        let (h, n) = one_dummy.read_header(0x31); // BMP390 `CALIB_DATA`
        assert_eq!(&h[..n], [0xB1, 0x00]);
        assert_eq!(SpiInterface::<()>::write_frame(0xE0, 0xB6), [0x60, 0xB6]); // BMP280 `reset`
        assert_eq!(SpiInterface::<()>::write_frame(0x7E, 0xB6), [0x7E, 0xB6]); // BMP390 `CMD`
    }
}
