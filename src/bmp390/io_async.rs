//! BMP390 I/O: the register sequences behind every bus-touching method, and
//! the `GetMeasurementAsync` impl. Hand-written source; `tools/unasync.py`
//! generates the blocking twin, `io_blocking.rs`, from it.

use super::*;
use crate::bus::{I2cInterface, InterfaceAsync, SpiInterface};
use crate::generic::GetMeasurementAsync;
use embedded_hal_async::{delay::DelayNs, i2c::I2c, spi::SpiDevice};

/// Soft-resets the chip and waits out its start-up time: the reset half of
/// the constructor, and all of [`Bmp390::soft_reset_async`].
///
/// A free function, so the constructor can reset before the driver exists.
async fn reset_async<B: InterfaceAsync, D: DelayNs>(
    bus: &mut B,
    delay: &mut D,
) -> Result<(), Error<B::Error>> {
    bus.write_reg_async(REG_CMD, CMD_SOFT_RESET).await?;
    delay.delay_ms(SOFT_RESET_MS).await;
    Ok(())
}

impl<I2C: I2c, D: DelayNs> Bmp390<I2cInterface<I2C>, D> {
    /// Creates the driver over I2C, for the chip at 7-bit address `addr`.
    ///
    /// Checks the chip ID and soft-resets the chip as every constructor does
    /// (see the [crate docs](crate)), then reads the trim registers.
    pub async fn new_async(i2c: I2C, delay: D, addr: u8) -> Result<Self, Error<I2C::Error>> {
        Self::init_async(I2cInterface::new(i2c, addr), delay).await
    }
}

impl<SPI: SpiDevice, D: DelayNs> Bmp390<SpiInterface<SPI>, D> {
    /// Creates the driver over 4-wire SPI.
    ///
    /// Checks the chip ID and soft-resets the chip as every constructor does
    /// (see the [crate docs](crate)), then reads the trim registers. The chip
    /// selects SPI the first time CSB goes low, and stays in SPI mode until
    /// the next power-on reset.
    pub async fn new_spi_async(spi: SPI, delay: D) -> Result<Self, Error<SPI::Error>> {
        Self::init_async(SpiInterface::new(spi, SPI_READ_DUMMY_BYTES), delay).await
    }
}

impl<B: InterfaceAsync, D: DelayNs> Bmp390<B, D> {
    /// Runs the constructors' sequence over a built interface.
    async fn init_async(mut bus: B, mut delay: D) -> Result<Self, Error<B::Error>> {
        delay.delay_ms(POWERUP_MS).await;

        let chip_id = bus.read_reg_async(REG_CHIP_ID).await?;
        if !is_supported_chip(chip_id) {
            return Err(Error::InvalidChipId(chip_id));
        }

        reset_async(&mut bus, &mut delay).await?;

        let mut raw = [0u8; 21];
        bus.read_async(REG_CALIB, &mut raw).await?;
        let calib = Calib::from_raw(&raw);

        Ok(Self {
            bus,
            delay,
            calib,
            forced: None,
            fifo_on: false,
            int: None,
            int_ctrl: Some(INT_CTRL_RESET),
            int_armed: None,
            int_status: 0,
        })
    }

    /// Soft-resets the chip, as the constructor does: every register back to
    /// its reset value (sleep mode, FIFO off), then a 5 ms wait.
    ///
    /// The calibration is not read again: it is in NVM, which a reset does
    /// not change. The next [`read_forced_async`](Self::read_forced_async)
    /// writes its whole configuration, and the interrupt setting is gone
    /// (nothing is mapped to the INT pin).
    pub async fn soft_reset_async(&mut self) -> Result<(), Error<B::Error>> {
        self.forced = None;
        self.fifo_on = false;
        self.int = None;
        self.int_armed = None;
        self.int_status = 0;
        // Unknown until the reset is known to have happened.
        self.int_ctrl = None;
        reset_async(&mut self.bus, &mut self.delay).await?;
        self.int_ctrl = Some(INT_CTRL_RESET);
        Ok(())
    }

    /// Puts the device into sleep mode (~2 µA).
    ///
    /// After [`start_fifo_async`](Self::start_fifo_async) this only stops
    /// sampling: the FIFO stays on and its frames stay readable.
    pub async fn sleep_async(&mut self) -> Result<(), Error<B::Error>> {
        self.bus.write_reg_async(REG_PWR_CTRL, PWR_CTRL_SLEEP).await
    }

    /// Goes to sleep, then switches the FIFO off if `start_fifo` left it on:
    /// the first step of every non-FIFO start.
    async fn sleep_fifo_off_async(&mut self) -> Result<(), Error<B::Error>> {
        self.sleep_async().await?;
        if self.fifo_on {
            self.bus
                .write_reg_async(REG_FIFO_CONFIG_1, FIFO_CONFIG_1_OFF)
                .await?;
            self.fifo_on = false;
        }
        Ok(())
    }

    /// Writes `OSR`, `CONFIG`, and `INT_CTRL` for the interrupt setting and
    /// the mode (`fifo`: the watermark in FIFO mode, `None` otherwise; see
    /// `int_ctrl`) when the chip holds another value. Drops the kept FIFO
    /// flags: they belong to the previous configuration.
    async fn configure_async(
        &mut self,
        osr_p: OsrP,
        osr_t: OsrT,
        iir: IirFilter,
        fifo: Option<u8>,
    ) -> Result<(), Error<B::Error>> {
        self.int_status = 0;
        self.int_armed = None;
        self.bus
            .write_reg_async(REG_OSR, osr_reg(osr_p, osr_t))
            .await?;
        self.bus
            .write_reg_async(REG_CONFIG, config_reg(iir))
            .await?;
        let int = self.int;
        let want = int_ctrl(int, fifo);
        if self.int_ctrl != Some(want) {
            // Unknown until the write succeeds.
            self.int_ctrl = None;
            self.bus.write_reg_async(REG_INT_CTRL, want).await?;
            self.int_ctrl = Some(want);
        }
        if int.is_some_and(|c| c.mode == IntMode::Latched) {
            self.int_armed = Some(match fifo {
                None => IntArmed::DataReady,
                Some(_) => IntArmed::Fifo,
            });
        }
        Ok(())
    }

    /// Takes one forced-mode (one-shot) measurement; the chip goes back to
    /// sleep on its own.
    ///
    /// A call that repeats the last successful call's settings only starts
    /// the conversion, so `CONFIG` is not rewritten and the chip's IIR filter
    /// state carries over between calls. Any other call puts the chip to
    /// sleep and writes the configuration first, as does the first call after
    /// an error, [`start_normal_async`](Self::start_normal_async),
    /// [`read_temperature_async`](Self::read_temperature_async),
    /// [`start_fifo_async`](Self::start_fifo_async) (whose FIFO it switches
    /// off), [`soft_reset_async`](Self::soft_reset_async) or
    /// [`set_interrupt`](Self::set_interrupt).
    ///
    /// [`Error::Timeout`] if data-ready isn't set after the conversion wait
    /// and its checks (see [Timing](crate::bmp390#timing)).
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
            self.sleep_fifo_off_async().await?;
            self.configure_async(osr_p, osr_t, iir, None).await?;
        }
        self.bus
            .write_reg_async(REG_PWR_CTRL, PWR_CTRL_FORCED)
            .await?;

        self.delay.delay_ms(osr_p.conversion_ms(osr_t)).await;
        self.poll_forced_async(data_ready).await?;
        let mut buf = [0u8; 6];
        self.bus.read_async(REG_DATA, &mut buf).await?;
        self.forced = Some(settings);
        Ok(self.calib.measurement(&buf))
    }

    /// Checks `STATUS` up to [`FORCED_POLLS`] times, 1 ms apart, until
    /// `ready` accepts it; [`Error::Timeout`] if it never does.
    async fn poll_forced_async(&mut self, ready: fn(u8) -> bool) -> Result<(), Error<B::Error>> {
        for _ in 0..FORCED_POLLS {
            if ready(self.bus.read_reg_async(REG_STATUS).await?) {
                return Ok(());
            }
            self.delay.delay_ms(1).await;
        }
        Err(Error::Timeout)
    }

    /// Takes one forced temperature measurement, in °C, with the pressure
    /// sensor off (`PWR_CTRL.press_en` clear): faster and lower-power than a
    /// [`read_forced_async`](Self::read_forced_async).
    ///
    /// Writes its configuration (IIR filter off) on every call, so the next
    /// `read_forced_async` writes its whole configuration again. If
    /// [`start_fifo_async`](Self::start_fifo_async) left the FIFO on, this
    /// switches it off. [`Error::Timeout`] if `drdy_temp` isn't set after the
    /// conversion wait and its checks.
    pub async fn read_temperature_async(&mut self, osr_t: OsrT) -> Result<f32, Error<B::Error>> {
        self.forced = None;
        self.sleep_fifo_off_async().await?;
        self.configure_async(OsrP::X1, osr_t, IirFilter::Off, None)
            .await?;
        self.bus
            .write_reg_async(REG_PWR_CTRL, PWR_CTRL_FORCED_TEMP)
            .await?;
        self.delay.delay_ms(osr_t.temp_conversion_ms()).await;
        self.poll_forced_async(temp_ready).await?;
        let mut buf = [0u8; 3];
        self.bus.read_async(REG_TEMP_DATA, &mut buf).await?;
        Ok(self.calib.compensate_temp(parse_temp(&buf)))
    }

    /// Starts continuous normal-mode sampling, for
    /// [`read_normal_async`](Self::read_normal_async) to read.
    ///
    /// Returns [`Error::InvalidConfig`] when `odr` is too fast for the
    /// oversampling (a conversion at `osr_p` / `osr_t` doesn't fit in the
    /// sample period). The combination is checked before anything is written,
    /// so the chip is left as it was; if the chip itself then flags the
    /// configuration (`ERR_REG.conf_err`), the driver puts it to sleep before
    /// returning the error.
    ///
    /// If [`start_fifo_async`](Self::start_fifo_async) left the FIFO on, this
    /// switches it off. With an interrupt set
    /// ([`set_interrupt`](Self::set_interrupt)), the call reads `INT_STATUS`
    /// once before entering normal mode, so a stale flag can't release
    /// [`read_normal_irq_async`](Self::read_normal_irq_async) early.
    pub async fn start_normal_async(
        &mut self,
        odr: Odr,
        osr_p: OsrP,
        osr_t: OsrT,
        iir: IirFilter,
    ) -> Result<(), Error<B::Error>> {
        self.start_async(odr, osr_p, osr_t, iir, None).await
    }

    /// Starts normal-mode sampling into the on-chip FIFO, which batches
    /// pressure + temperature frames for [`read_fifo_async`](Self::read_fifo_async).
    ///
    /// This is [`start_normal_async`](Self::start_normal_async), with the
    /// same up-front ODR check and `conf_err` handling, plus the FIFO
    /// configuration. It flushes the FIFO and reads `INT_STATUS` before
    /// entering normal mode, so no earlier frame or flag is left. A
    /// `fifo.watermark` above [`FIFO_WATERMARK_MAX`] also returns
    /// [`Error::InvalidConfig`] with no I/O.
    ///
    /// The FIFO stays on until the next
    /// [`read_forced_async`](Self::read_forced_async),
    /// [`start_normal_async`](Self::start_normal_async) or
    /// [`read_temperature_async`](Self::read_temperature_async) switches it
    /// off, or [`soft_reset_async`](Self::soft_reset_async) resets it;
    /// [`sleep_async`](Self::sleep_async) only stops sampling.
    pub async fn start_fifo_async(
        &mut self,
        odr: Odr,
        osr_p: OsrP,
        osr_t: OsrT,
        iir: IirFilter,
        fifo: FifoConfig,
    ) -> Result<(), Error<B::Error>> {
        self.start_async(odr, osr_p, osr_t, iir, Some(fifo)).await
    }

    /// Runs the shared body of `start_normal` (`fifo` `None`) and
    /// `start_fifo`.
    async fn start_async(
        &mut self,
        odr: Odr,
        osr_p: OsrP,
        osr_t: OsrT,
        iir: IirFilter,
        fifo: Option<FifoConfig>,
    ) -> Result<(), Error<B::Error>> {
        if !odr_fits(odr, osr_p, osr_t) || fifo.is_some_and(|f| f.watermark > FIFO_WATERMARK_MAX) {
            return Err(Error::InvalidConfig);
        }
        self.forced = None;
        if fifo.is_some() {
            // FIFO_CONFIG_1 is rewritten below.
            self.sleep_async().await?;
        } else {
            self.sleep_fifo_off_async().await?;
        }
        // conf_err clears on read: drop a stale flag.
        self.bus.read_reg_async(REG_ERR).await?;
        self.configure_async(osr_p, osr_t, iir, fifo.map(|f| f.watermark))
            .await?;
        self.bus.write_reg_async(REG_ODR, odr as u8).await?;
        if let Some(fifo) = fifo {
            self.configure_fifo_async(fifo, iir).await?;
        }
        if fifo.is_some() || self.int.is_some() {
            // INT_STATUS clears on read: drop stale flags.
            self.bus.read_reg_async(REG_INT_STATUS).await?;
        }
        self.bus
            .write_reg_async(REG_PWR_CTRL, PWR_CTRL_NORMAL)
            .await?;
        self.delay.delay_ms(NORMAL_STARTUP_MS).await;
        if conf_err(self.bus.read_reg_async(REG_ERR).await?) {
            self.sleep_async().await?;
            return Err(Error::InvalidConfig);
        }
        Ok(())
    }

    /// Writes the FIFO configuration and flushes the FIFO.
    ///
    /// The watermark goes in two single-register writes, where the datasheet
    /// asks for one burst: in sleep mode, before the FIFO is switched on and
    /// flushed, an intermediate value can't raise anything.
    async fn configure_fifo_async(
        &mut self,
        fifo: FifoConfig,
        iir: IirFilter,
    ) -> Result<(), Error<B::Error>> {
        self.bus
            .write_reg_async(REG_FIFO_CONFIG_2, fifo_config_2(fifo.subsampling, iir))
            .await?;
        let [wtm_0, wtm_1] = fifo_watermark_bytes(fifo.watermark);
        self.bus.write_reg_async(REG_FIFO_WTM_0, wtm_0).await?;
        self.bus.write_reg_async(REG_FIFO_WTM_1, wtm_1).await?;
        // Set before the write: a failed write may still have reached the chip.
        self.fifo_on = true;
        self.bus
            .write_reg_async(REG_FIFO_CONFIG_1, fifo_config_1(fifo.mode))
            .await?;
        self.bus.write_reg_async(REG_CMD, CMD_FIFO_FLUSH).await?;
        self.delay.delay_ms(FIFO_FLUSH_MS).await;
        Ok(())
    }

    /// Reads the FIFO byte count (`FIFO_LENGTH`, 9 bits).
    async fn fifo_length_async(&mut self) -> Result<usize, Error<B::Error>> {
        let mut buf = [0u8; 2];
        self.bus.read_async(REG_FIFO_LENGTH, &mut buf).await?;
        Ok(fifo_length(&buf))
    }

    /// Returns the number of pressure + temperature frames waiting in the
    /// FIFO, 0..=[`FIFO_MAX_FRAMES`]. The chip counts complete frames only.
    pub async fn fifo_count_async(&mut self) -> Result<u8, Error<B::Error>> {
        // At most 511 / 7 = 73: always fits.
        Ok((self.fifo_length_async().await? / FIFO_FRAME_LEN) as u8)
    }

    /// Drains buffered frames into `out`, returning the number of
    /// measurements written to its front.
    ///
    /// Reads up to `out.len()` frames in one burst. Each pressure +
    /// temperature frame becomes one compensated [`Measurement`]; the other
    /// frame types are skipped, and parsing stops at an empty frame or an
    /// unknown header. An `out` of [`FIFO_MAX_FRAMES`] always takes
    /// everything.
    ///
    /// The chip removes a frame only once it has been read completely, so a
    /// frame cut off at the end of the burst is read again next time: no
    /// sample is lost. The burst goes through a 512-byte buffer on the stack.
    pub async fn read_fifo_async(
        &mut self,
        out: &mut [Measurement],
    ) -> Result<usize, Error<B::Error>> {
        let room = out.len().saturating_mul(FIFO_FRAME_LEN);
        let n = self.fifo_length_async().await?.min(room).min(FIFO_BYTES);
        if n == 0 {
            return Ok(0);
        }
        let mut raw = [0u8; FIFO_BYTES];
        let raw = &mut raw[..n];
        self.bus.read_async(REG_FIFO_DATA, raw).await?;
        Ok(parse_fifo(raw, out, |t, p| {
            self.calib.measurement_raw(t, p)
        }))
    }

    /// Waits for a new normal-mode sample by polling the data-ready bits, then
    /// reads it.
    ///
    /// The bits are checked at once, then after each 1 ms wait, up to
    /// `timeout_ms` waits, so `read_normal_async(0)` returns a sample only if
    /// one is ready; [`Error::Timeout`] if none is. Each check is a bus
    /// transaction, so the call can take longer than `timeout_ms` by the bus
    /// time.
    pub async fn read_normal_async(
        &mut self,
        timeout_ms: u32,
    ) -> Result<Measurement, Error<B::Error>> {
        let mut waited = 0;
        loop {
            let status = self.bus.read_reg_async(REG_STATUS).await?;
            if data_ready(status) {
                let mut buf = [0u8; 6];
                self.bus.read_async(REG_DATA, &mut buf).await?;
                return Ok(self.calib.measurement(&buf));
            }
            if waited == timeout_ms {
                return Err(Error::Timeout);
            }
            self.delay.delay_ms(1).await;
            waited += 1;
        }
    }

    /// Reads `INT_STATUS`, which clears on read, keeping its FIFO bits for
    /// [`fifo_status_async`](Self::fifo_status_async). Returns the bits read.
    async fn read_int_status_async(&mut self) -> Result<u8, Error<B::Error>> {
        let bits = self.bus.read_reg_async(REG_INT_STATUS).await?;
        self.keep_int_status(bits);
        Ok(bits)
    }

    /// Waits on the INT pin `int` for a sample in normal mode, then reads it:
    /// [`read_normal_async`](Self::read_normal_async) without polling the
    /// bus.
    ///
    /// Needs an [`IntMode::Latched`] setting from
    /// [`set_interrupt`](Self::set_interrupt), written by
    /// [`start_normal_async`](Self::start_normal_async) (or a one-shot read)
    /// since: [`Error::InvalidConfig`] otherwise, and in FIFO mode, with no
    /// I/O. The pin is waited on at its active level from that setting.
    ///
    /// Once the pin is active, the call reads `INT_STATUS`, which releases
    /// the pin, then the sample. [`Error::Timeout`] if the pin isn't active
    /// within `timeout_ms`; [`Error::Pin`] if the pin's HAL fails, or if the
    /// pin was active but the chip flagged no data-ready (a floating, stuck
    /// or wrong-polarity pin).
    ///
    /// If the call is cancelled while it waits on the pin (its future
    /// dropped), no bus transaction is in flight and the driver's state is
    /// unchanged.
    pub async fn read_normal_irq_async<P: embedded_hal_async::digital::Wait>(
        &mut self,
        int: &mut P,
        timeout_ms: u32,
    ) -> Result<Measurement, Error<B::Error>> {
        let active_high = self.armed_active_high(IntArmed::DataReady)?;
        crate::int_pin::wait_active_async(int, &mut self.delay, active_high, timeout_ms).await?;
        if self.read_int_status_async().await? & INT_STATUS_DRDY == 0 {
            return Err(Error::Pin);
        }
        let mut buf = [0u8; 6];
        self.bus.read_async(REG_DATA, &mut buf).await?;
        Ok(self.calib.measurement(&buf))
    }

    /// Waits on the INT pin `int` for the FIFO watermark or FIFO full, then
    /// drains frames into `out` as [`read_fifo_async`](Self::read_fifo_async)
    /// does, returning how many were written.
    ///
    /// Needs an [`IntMode::Latched`] setting from
    /// [`set_interrupt`](Self::set_interrupt), written by
    /// [`start_fifo_async`](Self::start_fifo_async) since:
    /// [`Error::InvalidConfig`] otherwise, and outside FIFO mode, with no I/O.
    /// [`Error::Timeout`] if the pin isn't active within `timeout_ms`;
    /// [`Error::Pin`] if its HAL fails.
    ///
    /// After the burst the call reads `INT_STATUS`, keeping the FIFO flags
    /// for [`fifo_status_async`](Self::fifo_status_async). The pin stays
    /// active while the FIFO is at or over the level, so if `out` is too
    /// small to take it below, the next call returns at once with more
    /// frames. The call can return 0 (no complete frame in the FIFO), so
    /// call it in a loop. It can be cancelled while it waits on the pin, as
    /// [`read_normal_irq_async`](Self::read_normal_irq_async) can.
    pub async fn read_fifo_irq_async<P: embedded_hal_async::digital::Wait>(
        &mut self,
        int: &mut P,
        out: &mut [Measurement],
        timeout_ms: u32,
    ) -> Result<usize, Error<B::Error>> {
        let active_high = self.armed_active_high(IntArmed::Fifo)?;
        crate::int_pin::wait_active_async(int, &mut self.delay, active_high, timeout_ms).await?;
        let n = self.read_fifo_async(out).await?;
        self.read_int_status_async().await?;
        Ok(n)
    }

    /// Returns the FIFO watermark and full flags set since they were last
    /// taken.
    ///
    /// Reads `INT_STATUS` once. A flag stays set on the chip while the
    /// condition holds, so take it after a FIFO read to learn whether the
    /// watermark or the limit was reached. Needs no INT pin: in FIFO mode
    /// the driver latches the flags with or without an interrupt set.
    pub async fn fifo_status_async(&mut self) -> Result<FifoStatus, Error<B::Error>> {
        self.read_int_status_async().await?;
        Ok(self.take_fifo_status())
    }
}

/// Maps [`SampleSettings`] presets to BMP390 oversampling / IIR settings.
impl<B: InterfaceAsync, D: DelayNs> GetMeasurementAsync for Bmp390<B, D> {
    type Error = Error<B::Error>;

    async fn get_measurement_async(
        &mut self,
        settings: SampleSettings,
    ) -> Result<Measurement, Self::Error> {
        let (osr_p, osr_t, iir) = preset(settings);
        self.read_forced_async(osr_p, osr_t, iir).await
    }
}
