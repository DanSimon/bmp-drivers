//! Wraps the BMP280 driver so each call takes the blocking or the `_async`
//! method by the mode `M` (see `mode.rs`).

use crate::mode::{Mode, either};
use bmp_drivers::Measurement;
use bmp_drivers::bmp280::{Bmp280, IirFilter, OsrP, OsrT, StandbyTime};
use bmp_drivers::bus::I2cInterface;
use bmp_drivers::generic::SampleSettings;
use core::marker::PhantomData;
use embassy_nrf::twim::{self, Twim};
use embassy_time::Delay;

/// What every call returns on failure.
pub type Error = bmp_drivers::Error<twim::Error>;

/// A BMP280 driver, driven in the mode `M`.
pub struct Sensor<'d, M> {
    drv: Bmp280<I2cInterface<Twim<'d>>, Delay>,
    mode: PhantomData<M>,
}

impl<'d, M: Mode> Sensor<'d, M> {
    /// Builds the driver with `new` or `new_async` at `addr` on `bus`.
    pub async fn new(bus: Twim<'d>, addr: u8) -> Result<Self, Error> {
        let drv = either!(
            M,
            Bmp280::new(bus, Delay, addr),
            Bmp280::new_async(bus, Delay, addr)
        )?;
        Ok(Self {
            drv,
            mode: PhantomData,
        })
    }

    pub async fn read_forced(
        &mut self,
        osr_p: OsrP,
        osr_t: OsrT,
        iir: IirFilter,
    ) -> Result<Measurement, Error> {
        either!(
            M,
            self.drv.read_forced(osr_p, osr_t, iir),
            self.drv.read_forced_async(osr_p, osr_t, iir)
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
        standby: StandbyTime,
        osr_p: OsrP,
        osr_t: OsrT,
        iir: IirFilter,
    ) -> Result<(), Error> {
        either!(
            M,
            self.drv.start_normal(standby, osr_p, osr_t, iir),
            self.drv.start_normal_async(standby, osr_p, osr_t, iir)
        )
    }

    pub async fn read_normal(&mut self, timeout_ms: u32) -> Result<Measurement, Error> {
        either!(
            M,
            self.drv.read_normal(timeout_ms),
            self.drv.read_normal_async(timeout_ms)
        )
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
