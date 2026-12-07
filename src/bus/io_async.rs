//! `InterfaceAsync` and its impls. Hand-written source; `tools/unasync.py`
//! generates the blocking twin, `io_blocking.rs`, from it.

use super::*;
use embedded_hal_async::i2c::I2c;
use embedded_hal_async::spi::{Operation, SpiDevice};

/// Register access to one device: the three operations every driver sequence
/// is written in. Sealed: implemented only by this module's interface types.
///
/// It is public because it bounds the drivers' public `impl` blocks; its
/// methods are hidden, and outside code never holds an interface to call them
/// on.
pub trait InterfaceAsync: sealed::Sealed {
    /// The underlying bus error, carried in [`Error::Bus`].
    type Error;

    /// Whether the transport is SPI: for the one sequence step that differs
    /// by transport (the BMP581's read after a soft reset).
    #[doc(hidden)]
    const IS_SPI: bool;

    /// Reads `buf.len()` bytes starting at register `reg`.
    #[doc(hidden)]
    async fn read_async(&mut self, reg: u8, buf: &mut [u8]) -> Result<(), Error<Self::Error>>;

    /// Reads the one-byte register `reg`.
    #[doc(hidden)]
    async fn read_reg_async(&mut self, reg: u8) -> Result<u8, Error<Self::Error>> {
        let mut buf = [0u8; 1];
        self.read_async(reg, &mut buf).await?;
        Ok(buf[0])
    }

    /// Writes `val` to register `reg`.
    #[doc(hidden)]
    async fn write_reg_async(&mut self, reg: u8, val: u8) -> Result<(), Error<Self::Error>>;
}

impl<I2C: I2c> InterfaceAsync for I2cInterface<I2C> {
    type Error = I2C::Error;
    const IS_SPI: bool = false;

    async fn read_async(&mut self, reg: u8, buf: &mut [u8]) -> Result<(), Error<I2C::Error>> {
        self.i2c
            .write_read(self.addr, &[reg], buf)
            .await
            .map_err(Error::Bus)
    }

    async fn write_reg_async(&mut self, reg: u8, val: u8) -> Result<(), Error<I2C::Error>> {
        self.i2c
            .write(self.addr, &[reg, val])
            .await
            .map_err(Error::Bus)
    }
}

impl<SPI: SpiDevice> InterfaceAsync for SpiInterface<SPI> {
    type Error = SPI::Error;
    const IS_SPI: bool = true;

    /// Reads in one transaction, chip select held throughout: the control
    /// byte and any dummy bytes out, then `buf` in, the address
    /// auto-incrementing.
    async fn read_async(&mut self, reg: u8, buf: &mut [u8]) -> Result<(), Error<SPI::Error>> {
        let (header, len) = self.read_header(reg);
        self.spi
            .transaction(&mut [Operation::Write(&header[..len]), Operation::Read(buf)])
            .await
            .map_err(Error::Bus)
    }

    async fn write_reg_async(&mut self, reg: u8, val: u8) -> Result<(), Error<SPI::Error>> {
        self.spi
            .write(&Self::write_frame(reg, val))
            .await
            .map_err(Error::Bus)
    }
}
