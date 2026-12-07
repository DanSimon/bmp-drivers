//! A simulated sensor for the examples: an I2C bus / SPI device backed by a
//! register file, a delay that only adds up the time asked for, and a
//! minimal executor, so the examples run on the host with no hardware. On a
//! real board, pass your HAL's I2C bus or `SpiDevice` and its delay instead.

// Each example uses only part of this module.
#![allow(dead_code)]

use core::convert::Infallible;
use embedded_hal::delay::DelayNs;
use embedded_hal::i2c::{self, I2c};
use embedded_hal::spi::{self, SpiDevice};
use std::cell::Cell;
use std::rc::Rc;

/// Called after every register write with the register file, the register
/// (bit 7 clear) and the value: how a chip whose data depends on the last
/// command (the BMP180) updates its output registers.
pub type OnWrite = fn(&mut [u8; 128], u8, u8);

/// A chip's register file behind an I2C bus or a 4-wire SPI device.
///
/// Registers are indexed by address with bit 7 cleared, which is how the
/// BMP280's SPI frames address them and leaves every other chip's addresses
/// unchanged, so one file serves both buses. Reads auto-increment; writes
/// store the value, then call the chip's [`OnWrite`] hook.
pub struct Sim {
    regs: [u8; 128],
    on_write: OnWrite,
    /// Dummy bytes the chip sends before SPI read data (the BMP390's one).
    spi_dummy: usize,
}

impl Sim {
    /// Returns a chip with the given `(register, bytes)` contents, every
    /// other register 0.
    pub fn new(contents: &[(u8, &[u8])]) -> Self {
        let mut regs = [0u8; 128];
        for (reg, bytes) in contents {
            let start = usize::from(reg & 0x7F);
            regs[start..start + bytes.len()].copy_from_slice(bytes);
        }
        Self {
            regs,
            on_write: |_, _, _| {},
            spi_dummy: 0,
        }
    }

    /// Sets the hook called after every register write.
    pub fn on_write(mut self, hook: OnWrite) -> Self {
        self.on_write = hook;
        self
    }

    /// Sets the number of dummy bytes the chip sends before SPI read data.
    pub fn spi_dummy(mut self, n: usize) -> Self {
        self.spi_dummy = n;
        self
    }

    /// Copies registers from `reg` on into `buf`.
    fn read_regs(&self, reg: u8, buf: &mut [u8]) {
        let start = usize::from(reg & 0x7F);
        buf.copy_from_slice(&self.regs[start..start + buf.len()]);
    }

    /// Stores `val` in `reg`, then runs the chip's hook.
    fn write_reg(&mut self, reg: u8, val: u8) {
        let reg = reg & 0x7F;
        self.regs[usize::from(reg)] = val;
        (self.on_write)(&mut self.regs, reg, val);
    }

    /// Handles one I2C transaction: a write of `[reg, data…]` stores the data
    /// from `reg` on; a write of `[reg]` then a read reads from `reg`.
    fn i2c_transaction(&mut self, ops: &mut [i2c::Operation<'_>]) {
        let mut reg = 0;
        for op in ops {
            match op {
                i2c::Operation::Write(bytes) => {
                    reg = bytes[0];
                    for (i, &val) in bytes[1..].iter().enumerate() {
                        self.write_reg(reg + i as u8, val);
                    }
                }
                i2c::Operation::Read(buf) => self.read_regs(reg, buf),
            }
        }
    }

    /// Handles one SPI transaction: a control byte with bit 7 set, then the
    /// dummy bytes, then the read; or `[reg, val]` pairs with bit 7 clear.
    fn spi_transaction(&mut self, ops: &mut [spi::Operation<'_, u8>]) {
        let mut read_reg = None;
        for op in ops {
            match op {
                spi::Operation::Write(bytes) if bytes[0] & 0x80 != 0 => {
                    assert_eq!(bytes.len(), 1 + self.spi_dummy, "dummy bytes");
                    read_reg = Some(bytes[0]);
                }
                spi::Operation::Write(bytes) => {
                    for pair in bytes.chunks(2) {
                        self.write_reg(pair[0], pair[1]);
                    }
                }
                spi::Operation::Read(buf) => {
                    self.read_regs(read_reg.expect("read before control byte"), buf)
                }
                _ => unimplemented!("the drivers use only Write and Read"),
            }
        }
    }
}

impl i2c::ErrorType for Sim {
    type Error = Infallible;
}

impl I2c for Sim {
    fn transaction(&mut self, _addr: u8, ops: &mut [i2c::Operation<'_>]) -> Result<(), Infallible> {
        self.i2c_transaction(ops);
        Ok(())
    }
}

#[cfg(feature = "async")]
impl embedded_hal_async::i2c::I2c for Sim {
    async fn transaction(
        &mut self,
        _addr: u8,
        ops: &mut [i2c::Operation<'_>],
    ) -> Result<(), Infallible> {
        self.i2c_transaction(ops);
        Ok(())
    }
}

impl spi::ErrorType for Sim {
    type Error = Infallible;
}

impl SpiDevice for Sim {
    fn transaction(&mut self, ops: &mut [spi::Operation<'_, u8>]) -> Result<(), Infallible> {
        self.spi_transaction(ops);
        Ok(())
    }
}

#[cfg(feature = "async")]
impl embedded_hal_async::spi::SpiDevice for Sim {
    async fn transaction(&mut self, ops: &mut [spi::Operation<'_, u8>]) -> Result<(), Infallible> {
        self.spi_transaction(ops);
        Ok(())
    }
}

/// A delay that returns at once and adds up the time it was asked for: the
/// time the driver would have spent waiting on a real board. Clones share
/// one total, so the example keeps a clone to read it while the driver owns
/// the other.
#[derive(Clone, Default)]
pub struct SimDelay(Rc<Cell<u64>>);

impl SimDelay {
    /// Returns the time asked for since the last call, in ms.
    pub fn lap_ms(&self) -> f64 {
        self.0.take() as f64 / 1e6
    }
}

impl DelayNs for SimDelay {
    fn delay_ns(&mut self, ns: u32) {
        self.0.set(self.0.get() + u64::from(ns));
    }
}

#[cfg(feature = "async")]
impl embedded_hal_async::delay::DelayNs for SimDelay {
    async fn delay_ns(&mut self, ns: u32) {
        self.0.set(self.0.get() + u64::from(ns));
    }
}

/// Runs a future to completion on this thread. The simulated bus and delay
/// never wait, so it polls in a loop; on a board, use your executor
/// (Embassy, RTIC, …).
#[cfg(feature = "async")]
pub fn block_on<F: core::future::Future>(fut: F) -> F::Output {
    let mut fut = core::pin::pin!(fut);
    let mut cx = core::task::Context::from_waker(core::task::Waker::noop());
    loop {
        if let core::task::Poll::Ready(out) = fut.as_mut().poll(&mut cx) {
            return out;
        }
    }
}
