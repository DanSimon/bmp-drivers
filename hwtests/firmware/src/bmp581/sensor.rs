//! Wraps the BMP581 driver so each call takes the blocking or the `_async`
//! method by the mode `M` (see `mode.rs`).

use crate::mode::{Mode, either};
use bmp_drivers::Measurement;
use bmp_drivers::bmp581::{Bmp581, FifoConfig, FifoStatus, IirFilter, Odr, OsrP, OsrT, OutOfRange};
use bmp_drivers::bus::I2cInterface;
use bmp_drivers::generic::SampleSettings;
use core::marker::PhantomData;
use embassy_nrf::twim::{self, Twim};
use embassy_time::Delay;

/// What every call returns on failure.
pub type Error = bmp_drivers::Error<twim::Error>;

/// A BMP581 driver, driven in the mode `M`.
pub struct Sensor<'d, M> {
    drv: Bmp581<I2cInterface<Twim<'d>>, Delay>,
    mode: PhantomData<M>,
}

impl<'d, M: Mode> Sensor<'d, M> {
    /// Builds the driver with `new` or `new_async` at `addr` on `bus`.
    pub async fn new(bus: Twim<'d>, addr: u8) -> Result<Self, Error> {
        let drv = either!(
            M,
            Bmp581::new(bus, Delay, addr),
            Bmp581::new_async(bus, Delay, addr)
        )?;
        Ok(Self {
            drv,
            mode: PhantomData,
        })
    }

    pub async fn read_forced(&mut self, osr_p: OsrP, osr_t: OsrT) -> Result<Measurement, Error> {
        either!(
            M,
            self.drv.read_forced(osr_p, osr_t),
            self.drv.read_forced_async(osr_p, osr_t)
        )
    }

    pub async fn read_temperature(&mut self, osr_t: OsrT) -> Result<f32, Error> {
        either!(
            M,
            self.drv.read_temperature(osr_t),
            self.drv.read_temperature_async(osr_t)
        )
    }

    /// Reads through `GetMeasurement` or `GetMeasurementAsync`, from a
    /// function generic over the trait.
    pub async fn get_measurement(
        &mut self,
        settings: SampleSettings,
    ) -> Result<Measurement, Error> {
        either!(
            M,
            crate::check::measure(&mut self.drv, settings),
            crate::check::measure_async(&mut self.drv, settings)
        )
    }

    pub async fn start_normal(
        &mut self,
        odr: Odr,
        osr_p: OsrP,
        osr_t: OsrT,
        iir_p: IirFilter,
        iir_t: IirFilter,
    ) -> Result<(), Error> {
        either!(
            M,
            self.drv.start_normal(odr, osr_p, osr_t, iir_p, iir_t),
            self.drv.start_normal_async(odr, osr_p, osr_t, iir_p, iir_t)
        )
    }

    pub async fn read_normal(&mut self, timeout_ms: u32) -> Result<Measurement, Error> {
        either!(
            M,
            self.drv.read_normal(timeout_ms),
            self.drv.read_normal_async(timeout_ms)
        )
    }

    pub async fn start_fifo(
        &mut self,
        odr: Odr,
        osr_p: OsrP,
        osr_t: OsrT,
        iir_p: IirFilter,
        iir_t: IirFilter,
        fifo: FifoConfig,
    ) -> Result<(), Error> {
        either!(
            M,
            self.drv.start_fifo(odr, osr_p, osr_t, iir_p, iir_t, fifo),
            self.drv
                .start_fifo_async(odr, osr_p, osr_t, iir_p, iir_t, fifo)
        )
    }

    pub async fn fifo_count(&mut self) -> Result<u8, Error> {
        either!(M, self.drv.fifo_count(), self.drv.fifo_count_async())
    }

    pub async fn read_fifo(&mut self, out: &mut [Measurement]) -> Result<usize, Error> {
        either!(M, self.drv.read_fifo(out), self.drv.read_fifo_async(out))
    }

    pub async fn fifo_status(&mut self) -> Result<FifoStatus, Error> {
        either!(M, self.drv.fifo_status(), self.drv.fifo_status_async())
    }

    pub fn set_out_of_range(&mut self, oor: Option<OutOfRange>) {
        self.drv.set_out_of_range(oor);
    }

    pub async fn out_of_range(&mut self) -> Result<bool, Error> {
        either!(M, self.drv.out_of_range(), self.drv.out_of_range_async())
    }

    pub async fn deep_standby(&mut self) -> Result<(), Error> {
        either!(M, self.drv.deep_standby(), self.drv.deep_standby_async())
    }

    pub async fn sleep(&mut self) -> Result<(), Error> {
        either!(M, self.drv.sleep(), self.drv.sleep_async())
    }

    pub async fn soft_reset(&mut self) -> Result<(), Error> {
        either!(M, self.drv.soft_reset(), self.drv.soft_reset_async())
    }

    /// Returns the bus, for another driver.
    pub fn release(self) -> Twim<'d> {
        self.drv.release().0
    }
}
