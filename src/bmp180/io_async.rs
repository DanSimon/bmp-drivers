//! BMP180 I/O: the register sequences behind every bus-touching method, and
//! the `GetMeasurementAsync` impl. The source of `io_blocking.rs` (see
//! `tools/unasync.py`).

use super::*;
use crate::bus::InterfaceAsync;
use crate::generic::GetMeasurementAsync;
use embedded_hal_async::{delay::DelayNs, i2c::I2c};

/// Soft-resets the chip and waits out its start-up time: the reset half of
/// the constructor, and all of [`Bmp180::soft_reset_async`].
///
/// A free function, so the constructor can reset before the driver exists.
async fn reset_async<B: InterfaceAsync, D: DelayNs>(
    bus: &mut B,
    delay: &mut D,
) -> Result<(), Error<B::Error>> {
    bus.write_reg_async(REG_SOFT_RESET, CMD_SOFT_RESET).await?;
    delay.delay_ms(STARTUP_MS).await;
    Ok(())
}

impl<I2C, D> Bmp180<I2C, D>
where
    I2C: I2c,
    D: DelayNs,
{
    /// Initialize the driver for the chip at 7-bit I2C address `addr`: the
    /// chip-ID check and soft reset of every constructor (see the [crate
    /// docs](crate)), then the calibration read. Waits 10 ms.
    ///
    /// Returns [`Error::InvalidCalibration`] if the calibration read back is
    /// implausible.
    pub async fn new_async(
        i2c: I2C,
        mut delay: D,
        addr: u8,
        oversample: OversampleSetting,
    ) -> Result<Self, Error<I2C::Error>> {
        let mut bus = I2cInterface::new(i2c, addr);
        let chip_id = bus.read_reg_async(REG_CHIP_ID).await?;
        if chip_id != CHIP_ID {
            return Err(Error::InvalidChipId(chip_id));
        }
        reset_async(&mut bus, &mut delay).await?;
        let mut raw = [0u8; 22];
        bus.read_async(CALIB_START, &mut raw).await?;
        if !calib_words_valid(&raw) {
            return Err(Error::InvalidCalibration);
        }
        Ok(Self {
            bus,
            delay,
            calib: CalibrationData::from_bytes(&raw),
            oversample,
        })
    }

    /// Soft-reset the chip, as the constructor does: the same sequence as a
    /// power-on reset, then the ~10 ms start-up time.
    ///
    /// The calibration is not read again (it is in NVM, which a reset does
    /// not change), and the oversampling setting is kept: it is driver state,
    /// not a chip register.
    pub async fn soft_reset_async(&mut self) -> Result<(), Error<I2C::Error>> {
        reset_async(&mut self.bus, &mut self.delay).await
    }

    /// Cancel any in-flight conversion and return the device to standby (minimum power).
    pub async fn sleep_async(&mut self) -> Result<(), Error<I2C::Error>> {
        self.bus.write_reg_async(REG_CONTROL, CMD_SLEEP).await
    }

    /// Runs a temperature conversion and returns the raw `UT`.
    async fn read_ut_async(&mut self) -> Result<u16, Error<I2C::Error>> {
        self.bus.write_reg_async(REG_CONTROL, CMD_TEMP).await?;
        self.delay.delay_ms(TEMP_WAIT_MS).await;
        let mut tbuf = [0u8; 2];
        self.bus.read_async(REG_DATA, &mut tbuf).await?;
        Ok(u16::from_be_bytes(tbuf))
    }

    /// Take a single temperature measurement, in °C, without the pressure
    /// conversion. Waits 5 ms.
    ///
    /// Returns [`Error::InvalidSample`] if the sample can't be compensated.
    pub async fn read_temperature_async(&mut self) -> Result<f32, Error<I2C::Error>> {
        let ut = self.read_ut_async().await?;
        compensate_temp(&self.calib, ut).ok_or(Error::InvalidSample)
    }

    /// Take a single temperature + pressure measurement at the driver's
    /// [`OversampleSetting`].
    ///
    /// Returns [`Error::InvalidSample`] if the sample can't be compensated.
    pub async fn read_async(&mut self) -> Result<Measurement, Error<I2C::Error>> {
        let ut = self.read_ut_async().await?;

        // Pressure conversion
        let oss = self.oversample;
        self.bus
            .write_reg_async(REG_CONTROL, oss.pressure_cmd())
            .await?;
        self.delay.delay_ms(oss.pressure_wait_ms()).await;
        let mut pbuf = [0u8; 3];
        self.bus.read_async(REG_DATA, &mut pbuf).await?;
        let up_raw = parse_up(&pbuf, oss);

        compensate(&self.calib, ut, up_raw, oss as u8).ok_or(Error::InvalidSample)
    }
}

/// Maps [`SampleSettings`] presets to BMP180 oversampling settings, and
/// leaves the preset's setting in place for later reads (see the [module
/// docs](crate::bmp180)).
impl<I2C, D> GetMeasurementAsync for Bmp180<I2C, D>
where
    I2C: I2c,
    D: DelayNs,
{
    type Error = Error<I2C::Error>;

    async fn get_measurement_async(
        &mut self,
        settings: SampleSettings,
    ) -> Result<Measurement, Self::Error> {
        self.set_oversample(sample_settings_to_oversample(settings));
        self.read_async().await
    }
}
