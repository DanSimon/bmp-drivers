//! Wraps the BMP180 driver so each call takes the blocking or the `_async`
//! method by the mode `M` (see `mode.rs`).

use crate::mode::{Mode, either};
use bmp_drivers::Measurement;
use bmp_drivers::bmp180::{Bmp180, OversampleSetting};
use bmp_drivers::generic::SampleSettings;
use core::marker::PhantomData;
use embassy_nrf::twim::{self, Twim};
use embassy_time::Delay;

/// What every call returns on failure.
pub type Error = bmp_drivers::Error<twim::Error>;

/// A BMP180 driver, driven in the mode `M`.
pub struct Sensor<'d, M> {
    drv: Bmp180<Twim<'d>, Delay>,
    mode: PhantomData<M>,
}

impl<'d, M: Mode> Sensor<'d, M> {
    /// Builds the driver with `new` or `new_async` at `addr` on `bus`.
    pub async fn new(bus: Twim<'d>, addr: u8, oss: OversampleSetting) -> Result<Self, Error> {
        let drv = either!(
            M,
            Bmp180::new(bus, Delay, addr, oss),
            Bmp180::new_async(bus, Delay, addr, oss)
        )?;
        Ok(Self {
            drv,
            mode: PhantomData,
        })
    }

    pub fn set_oversample(&mut self, oss: OversampleSetting) {
        self.drv.set_oversample(oss);
    }

    pub async fn read(&mut self) -> Result<Measurement, Error> {
        either!(M, self.drv.read(), self.drv.read_async())
    }

    pub async fn read_temperature(&mut self) -> Result<f32, Error> {
        either!(
            M,
            self.drv.read_temperature(),
            self.drv.read_temperature_async()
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
