//! BMP280 I/O: the register sequences behind every bus-touching method, and
//! the `GetMeasurementAsync` impl. Hand-written source; `tools/unasync.py`
//! generates the blocking twin, `io_blocking.rs`, from it.

use super::*;
use crate::bus::{I2cInterface, InterfaceAsync, SpiInterface};
use crate::generic::GetMeasurementAsync;
use embedded_hal_async::{delay::DelayNs, i2c::I2c, spi::SpiDevice};

/// Checks `status` at once, then after each 1 ms wait, up to `timeout_ms`
/// waits, until every bit in `mask` is clear; returns whether they cleared.
///
/// A free function, so the constructor can poll before the driver exists.
async fn wait_status_clear_async<B: InterfaceAsync, D: DelayNs>(
    bus: &mut B,
    delay: &mut D,
    mask: u8,
    timeout_ms: u32,
) -> Result<bool, Error<B::Error>> {
    let mut waited = 0;
    loop {
        if bus.read_reg_async(REG_STATUS).await? & mask == 0 {
            return Ok(true);
        }
        if waited == timeout_ms {
            return Ok(false);
        }
        delay.delay_ms(1).await;
        waited += 1;
    }
}

/// Soft-resets the chip, waits out its start-up time, then waits for the copy
/// of the NVM trim data to finish ([`Error::NvmError`] if it never does): the
/// reset half of the constructor, and all of [`Bmp280::soft_reset_async`].
///
/// A free function, so the constructor can reset before the driver exists.
async fn reset_async<B: InterfaceAsync, D: DelayNs>(
    bus: &mut B,
    delay: &mut D,
) -> Result<(), Error<B::Error>> {
    bus.write_reg_async(REG_RESET, RESET_WORD).await?;
    delay.delay_ms(STARTUP_MS).await;
    // The trim registers are valid only once the NVM copy has finished.
    if !wait_status_clear_async(bus, delay, STATUS_IM_UPDATE, NVM_COPY_TIMEOUT_MS).await? {
        return Err(Error::NvmError);
    }
    Ok(())
}

impl<I2C: I2c, D: DelayNs> Bmp280<I2cInterface<I2C>, D> {
    /// Initialize the driver over I2C, for the chip at 7-bit address `addr`:
    /// verify chip ID, soft-reset, read calibration.
    pub async fn new_async(i2c: I2C, delay: D, addr: u8) -> Result<Self, Error<I2C::Error>> {
        Self::init_async(I2cInterface::new(i2c, addr), delay).await
    }
}

impl<SPI: SpiDevice, D: DelayNs> Bmp280<SpiInterface<SPI>, D> {
    /// Initialize the driver over 4-wire SPI: verify chip ID, soft-reset,
    /// read calibration.
    ///
    /// `spi` owns chip select. The chip selects SPI the first time CSB goes
    /// low, and stays in SPI mode until the next power-on reset.
    pub async fn new_spi_async(spi: SPI, delay: D) -> Result<Self, Error<SPI::Error>> {
        Self::init_async(SpiInterface::new(spi, SPI_READ_DUMMY_BYTES), delay).await
    }
}

impl<B: InterfaceAsync, D: DelayNs> Bmp280<B, D> {
    /// The constructors' sequence, over a built interface: verify chip ID,
    /// soft-reset, wait for the NVM copy, read calibration.
    async fn init_async(mut bus: B, mut delay: D) -> Result<Self, Error<B::Error>> {
        let chip_id = bus.read_reg_async(REG_CHIP_ID).await?;
        if chip_id != CHIP_ID {
            return Err(Error::InvalidChipId(chip_id));
        }
        reset_async(&mut bus, &mut delay).await?;
        let mut raw = [0u8; 24];
        bus.read_async(CALIB_START, &mut raw).await?;
        Ok(Self {
            bus,
            delay,
            calib: CalibrationData::from_bytes(&raw),
            forced: None,
        })
    }

    async fn wait_not_measuring_async(&mut self, timeout_ms: u32) -> Result<(), Error<B::Error>> {
        if wait_status_clear_async(&mut self.bus, &mut self.delay, STATUS_MEASURING, timeout_ms)
            .await?
        {
            Ok(())
        } else {
            Err(Error::Timeout)
        }
    }

    /// Trigger a one-shot measurement in Forced mode and return the result.
    ///
    /// The device returns to Sleep automatically after the measurement.
    ///
    /// The first call, a call with settings other than the last successful
    /// one's, and the first call after
    /// [`start_normal_async`](Self::start_normal_async),
    /// [`read_temperature_async`](Self::read_temperature_async),
    /// [`soft_reset_async`](Self::soft_reset_async) or an error enter
    /// Sleep and write `config` before the conversion, so the new settings
    /// take even if the device was in Normal mode. Otherwise the chip still
    /// holds the settings, and the call only starts the conversion (one write
    /// instead of three). `config` is then not rewritten, so the chip's IIR
    /// filter state is left as it is between calls.
    pub async fn read_forced_async(
        &mut self,
        osr_p: OsrP,
        osr_t: OsrT,
        iir: IirFilter,
    ) -> Result<Measurement, Error<B::Error>> {
        let settings = (osr_p, osr_t, iir);
        // Taken, not read: an error below leaves `None`, so the next call
        // rewrites everything.
        if self.forced.take() != Some(settings) {
            self.configure_forced_async(iir).await?;
        }
        self.run_forced_async(ctrl_meas(osr_p, osr_t, MODE_FORCED))
            .await?;
        let mut buf = [0u8; 6];
        self.bus.read_async(REG_DATA, &mut buf).await?;
        self.forced = Some(settings);
        Ok(measurement(&self.calib, &buf))
    }

    /// Enters Sleep, then writes `config` for a forced conversion with `iir`.
    async fn configure_forced_async(&mut self, iir: IirFilter) -> Result<(), Error<B::Error>> {
        // `config` writes may be ignored outside Sleep.
        self.bus
            .write_reg_async(REG_CTRL_MEAS, CTRL_MEAS_SLEEP)
            .await?;
        // t_sb only matters in Normal mode; leave it at 0.
        self.bus
            .write_reg_async(REG_CONFIG, config(StandbyTime::Ms0_5, iir))
            .await
    }

    /// Starts a forced conversion with `ctrl` (a Forced-mode `ctrl_meas`) and
    /// waits until it has finished.
    async fn run_forced_async(&mut self, ctrl: u8) -> Result<(), Error<B::Error>> {
        self.bus.write_reg_async(REG_CTRL_MEAS, ctrl).await?;
        self.delay.delay_ms(FORCED_SETTLE_MS).await;
        self.wait_not_measuring_async(FORCED_TIMEOUT_MS).await
    }

    /// Take a one-shot temperature measurement, in °C, with the pressure
    /// conversion skipped (`osrs_p = 000`): faster and lower-power than a
    /// [`read_forced_async`](Self::read_forced_async).
    ///
    /// Enters Sleep and writes `config` with the IIR filter off every time,
    /// then runs one Forced conversion as `read_forced_async` does and reads
    /// the 3 temperature bytes. The next `read_forced_async` writes its whole
    /// configuration again.
    pub async fn read_temperature_async(&mut self, osr_t: OsrT) -> Result<f32, Error<B::Error>> {
        self.forced = None;
        self.configure_forced_async(IirFilter::Off).await?;
        self.run_forced_async(ctrl_meas_temp_only(osr_t, MODE_FORCED))
            .await?;
        let mut buf = [0u8; 3];
        self.bus.read_async(REG_TEMP_DATA, &mut buf).await?;
        Ok(compensate_temp(&self.calib, parse_adc20(&buf)))
    }

    /// Start continuous Normal-mode sampling.
    ///
    /// Enters Sleep first, so the new settings take even if the device was
    /// already in Normal mode. Call `read_normal_async()` to retrieve each new
    /// sample.
    pub async fn start_normal_async(
        &mut self,
        standby: StandbyTime,
        osr_p: OsrP,
        osr_t: OsrT,
        iir: IirFilter,
    ) -> Result<(), Error<B::Error>> {
        self.forced = None;
        // `config` writes may be ignored outside Sleep.
        self.bus
            .write_reg_async(REG_CTRL_MEAS, CTRL_MEAS_SLEEP)
            .await?;
        self.bus
            .write_reg_async(REG_CONFIG, config(standby, iir))
            .await?;
        self.bus
            .write_reg_async(REG_CTRL_MEAS, ctrl_meas(osr_p, osr_t, MODE_NORMAL))
            .await?;
        Ok(())
    }

    /// Read the latest measurement in Normal mode.
    ///
    /// Waits until no conversion is in progress, then reads the output
    /// registers, which hold the last complete sample. The BMP280 has no
    /// data-ready flag, so this can't tell a new sample from one it has
    /// already returned: called again before the next conversion has ended,
    /// it returns the same sample. Call it at most once per sample period
    /// (the conversion time plus the [`StandbyTime`]) for a new sample each
    /// time.
    ///
    /// The `measuring` bit is checked at once, then after each 1 ms wait, up
    /// to `timeout_ms` waits; `read_normal_async(0)` reads only if no
    /// conversion is running right now, and returns [`Error::Timeout`]
    /// otherwise. Each check is a bus transaction, so the call can take
    /// longer than `timeout_ms` by the bus time.
    pub async fn read_normal_async(
        &mut self,
        timeout_ms: u32,
    ) -> Result<Measurement, Error<B::Error>> {
        self.wait_not_measuring_async(timeout_ms).await?;
        let mut buf = [0u8; 6];
        self.bus.read_async(REG_DATA, &mut buf).await?;
        Ok(measurement(&self.calib, &buf))
    }

    /// Soft-reset the chip, as the constructor does: every register back to
    /// its reset value (Sleep mode), then wait for the NVM copy.
    ///
    /// Returns [`Error::NvmError`] if the copy never finishes. The
    /// calibration is not read again: it is in NVM, which a reset does not
    /// change. The next [`read_forced_async`](Self::read_forced_async) writes
    /// its whole configuration.
    pub async fn soft_reset_async(&mut self) -> Result<(), Error<B::Error>> {
        self.forced = None;
        reset_async(&mut self.bus, &mut self.delay).await
    }

    /// Return to Sleep mode (lowest power, ~0.1 µA).
    pub async fn sleep_async(&mut self) -> Result<(), Error<B::Error>> {
        let ctrl = self.bus.read_reg_async(REG_CTRL_MEAS).await?;
        self.bus
            .write_reg_async(REG_CTRL_MEAS, ctrl_meas_sleep(ctrl))
            .await
    }
}

/// Maps [`SampleSettings`] presets to BMP280 oversampling / IIR settings.
impl<B: InterfaceAsync, D: DelayNs> GetMeasurementAsync for Bmp280<B, D> {
    type Error = Error<B::Error>;

    async fn get_measurement_async(
        &mut self,
        settings: SampleSettings,
    ) -> Result<Measurement, Self::Error> {
        let (osr_p, osr_t, iir) = preset(settings);
        self.read_forced_async(osr_p, osr_t, iir).await
    }
}
