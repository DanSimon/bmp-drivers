//! BMP581 I/O: the register sequences behind every bus-touching method, and
//! the `GetMeasurementAsync` impl. Hand-written source; `tools/unasync.py`
//! generates the blocking twin, `io_blocking.rs`, from it.

use super::*;
use crate::bus::{I2cInterface, InterfaceAsync, SpiInterface};
use crate::generic::GetMeasurementAsync;
use embedded_hal_async::{delay::DelayNs, i2c::I2c, spi::SpiDevice};

impl<I2C: I2c, D: DelayNs> Bmp581<I2cInterface<I2C>, D> {
    /// Create and initialize the driver over I2C, for the chip at 7-bit
    /// address `addr`.
    ///
    /// Verifies the chip ID (writing nothing to a device that isn't a BMP581
    /// or BMP585), issues a soft reset so no configuration from before (a
    /// running FIFO, an IIR setting) survives, then checks the NVM status.
    /// Takes ~22 ms across power-up and the soft reset.
    pub async fn new_async(i2c: I2C, delay: D, addr: u8) -> Result<Self, Error<I2C::Error>> {
        let mut dev = Self {
            bus: I2cInterface::new(i2c, addr),
            delay,
            forced: None,
            fifo_on: false,
            oor: None,
            int_status: 0,
            int: None,
            int_dirty: false,
            int_armed: None,
        };
        dev.init_async().await?;
        Ok(dev)
    }
}

impl<SPI: SpiDevice, D: DelayNs> Bmp581<SpiInterface<SPI>, D> {
    /// Create and initialize the driver over 4-wire SPI.
    ///
    /// The same sequence as [`new_async`](Bmp581::new_async), plus one
    /// discarded read after the soft reset: the reset puts the chip back in
    /// I2C/I3C mode, and the first SPI access only switches it to SPI.
    /// `spi` owns chip select.
    pub async fn new_spi_async(spi: SPI, delay: D) -> Result<Self, Error<SPI::Error>> {
        let mut dev = Self {
            bus: SpiInterface::new(spi, SPI_READ_DUMMY_BYTES),
            delay,
            forced: None,
            fifo_on: false,
            oor: None,
            int_status: 0,
            int: None,
            int_dirty: false,
            int_armed: None,
        };
        dev.init_async().await?;
        Ok(dev)
    }
}

impl<B: InterfaceAsync, D: DelayNs> Bmp581<B, D> {
    /// The constructors' sequence: wait out power-up, verify chip ID, then
    /// [`reset_async`](Self::reset_async).
    async fn init_async(&mut self) -> Result<(), Error<B::Error>> {
        self.delay.delay_ms(POWERUP_MS).await;
        // Discarded read: after power-up the interface is in I2C/I3C mode,
        // and over SPI this first access only switches it to SPI (its data is
        // invalid). Over I2C it is a harmless extra read. Result ignored.
        let _ = self.bus.read_reg_async(REG_CHIP_ID).await;
        let chip_id = self.bus.read_reg_async(REG_CHIP_ID).await?;
        if !is_supported_chip(chip_id) {
            return Err(Error::InvalidChipId(chip_id));
        }
        self.reset_async().await
    }

    /// Soft-reset (then, over SPI, switch the interface back to SPI), check
    /// the NVM status, clear the reset flag: the reset half of the
    /// constructor, and all of [`soft_reset_async`](Self::soft_reset_async).
    async fn reset_async(&mut self) -> Result<(), Error<B::Error>> {
        // The reset leaves the chip in standby with its reset configuration.
        self.bus.write_reg_async(REG_CMD, CMD_SOFT_RESET).await?;
        self.delay.delay_ms(SOFT_RESET_MS).await;
        if B::IS_SPI {
            // The reset put the interface back in I2C/I3C mode: the first SPI
            // access only switches it to SPI, and returns invalid data.
            self.bus.read_reg_async(REG_CHIP_ID).await?;
        }
        let status = self.bus.read_reg_async(REG_STATUS).await?;
        if !nvm_ok(status) {
            return Err(Error::NvmError);
        }
        self.bus.read_reg_async(REG_INT_STATUS).await?; // clear the POR / soft-reset flag
        self.int_status = 0;
        Ok(())
    }

    /// Soft-reset the chip, as the constructor does: every register back to
    /// its reset value (standby, FIFO off), a 2 ms wait, and the NVM check
    /// ([`Error::NvmError`] if the NVM is not ready or reports an error).
    ///
    /// Over SPI it also does the constructor's discarded read: the reset puts
    /// the chip back in I2C/I3C mode. The driver is left as the constructor
    /// leaves it: the next [`read_forced_async`](Self::read_forced_async)
    /// writes its whole configuration, and the out-of-range and interrupt
    /// settings are gone (the INT pin is off).
    pub async fn soft_reset_async(&mut self) -> Result<(), Error<B::Error>> {
        self.forced = None;
        self.fifo_on = false;
        self.oor = None;
        self.int_armed = None;
        // Until the reset is known to have happened, the chip may still hold
        // a pin setting: the next configuration write turns it off.
        self.int_dirty |= self.int.is_some();
        self.int = None;
        self.reset_async().await?;
        self.int_dirty = false;
        Ok(())
    }

    /// Put the device into shallow standby (~1.5 µA). Configuration is preserved.
    pub async fn sleep_async(&mut self) -> Result<(), Error<B::Error>> {
        self.bus.write_reg_async(REG_ODR, ODR_STANDBY).await?;
        self.delay.delay_ms(STANDBY_MS).await;
        Ok(())
    }

    /// Goes to standby, then switches the FIFO off if `start_fifo` left it on:
    /// the first step of every non-FIFO start.
    async fn standby_fifo_off_async(&mut self) -> Result<(), Error<B::Error>> {
        self.sleep_async().await?;
        if self.fifo_on {
            self.bus
                .write_reg_async(REG_FIFO_SEL, FIFO_SEL_DISABLED)
                .await?;
            self.fifo_on = false;
        }
        Ok(())
    }

    /// Writes `OSR_CONFIG` (the value given), the IIR settings, the
    /// out-of-range window if `oor` is set, the INT pin setting if it
    /// changed, and the interrupt sources for the mode (`fifo`: the
    /// watermark in FIFO mode, `None` otherwise; see `int_source`). Clears
    /// the `INT_STATUS` bits kept from before: they belong to the old
    /// configuration.
    ///
    /// The pin setting changes as §4.7.3.2 asks: every source off, a read of
    /// `INT_STATUS`, then `INT_CONFIG` (and over SPI, 1 µs of CSB idle time
    /// after it, §5.5.4). With an interrupt set or in FIFO mode the
    /// `INT_STATUS` read happens anyway, so no flag from before this call
    /// survives for the pin reads or `fifo_status`.
    async fn configure_async(
        &mut self,
        osr_config: u8,
        iir_p: IirFilter,
        iir_t: IirFilter,
        oor: Option<OutOfRange>,
        fifo: Option<u8>,
    ) -> Result<(), Error<B::Error>> {
        self.int_status = 0;
        self.int_armed = None;
        self.bus.write_reg_async(REG_OSR, osr_config).await?;
        // DSP_CONFIG: compensation on; read out the filtered values of the
        // channels with an IIR set
        self.bus
            .write_reg_async(REG_DSP_CONFIG, dsp_config(iir_p, iir_t, oor.is_some()))
            .await?;
        self.bus
            .write_reg_async(REG_DSP_IIR, dsp_iir(iir_p, iir_t))
            .await?;
        if let Some(oor) = oor {
            let [thr_lsb, thr_msb, range, config] = oor.registers();
            self.bus.write_reg_async(REG_OOR_THR_P_LSB, thr_lsb).await?;
            self.bus.write_reg_async(REG_OOR_THR_P_MSB, thr_msb).await?;
            self.bus.write_reg_async(REG_OOR_RANGE, range).await?;
            self.bus.write_reg_async(REG_OOR_CONFIG, config).await?;
        }
        let int = self.int;
        if self.int_dirty {
            self.bus
                .write_reg_async(REG_INT_SOURCE, INT_SOURCE_NONE)
                .await?;
        }
        if self.int_dirty || int.is_some() || fifo.is_some() {
            self.bus.read_reg_async(REG_INT_STATUS).await?; // discarded
        }
        if self.int_dirty {
            self.bus
                .write_reg_async(REG_INT_CONFIG, int_config(int))
                .await?;
            self.int_dirty = false;
            if B::IS_SPI {
                self.delay.delay_us(INT_CONFIG_SPI_IDLE_US).await;
            }
        }
        // The status bits, and with `int_en` the pin
        self.bus
            .write_reg_async(
                REG_INT_SOURCE,
                int_source(oor.is_some(), fifo, int.is_some()),
            )
            .await?;
        if int.is_some_and(|c| c.mode == IntMode::Latched) {
            self.int_armed = Some(match fifo {
                None => IntArmed::DataReady,
                Some(_) => IntArmed::Fifo,
            });
        }
        Ok(())
    }

    /// Reads `INT_STATUS`, which clears on read, and ORs it into the
    /// `int_status` field, so a bit one caller does not take survives for
    /// another. Returns the bits read.
    async fn read_int_status_async(&mut self) -> Result<u8, Error<B::Error>> {
        let bits = self.bus.read_reg_async(REG_INT_STATUS).await?;
        self.int_status |= bits;
        Ok(bits)
    }

    /// Triggers a forced conversion, after dropping any data-ready bit kept
    /// from an earlier sample.
    async fn trigger_forced_async(&mut self) -> Result<(), Error<B::Error>> {
        self.int_status &= !INT_STATUS_DRDY;
        self.bus.write_reg_async(REG_ODR, ODR_FORCED).await
    }

    /// Checks `INT_STATUS.drdy_data_reg` up to [`FORCED_POLLS`] times, 1 ms
    /// apart, after a forced conversion's wait; [`Error::Timeout`] if it
    /// never sets.
    async fn poll_forced_async(&mut self) -> Result<(), Error<B::Error>> {
        for _ in 0..FORCED_POLLS {
            self.read_int_status_async().await?;
            if self.take_int_flag(INT_STATUS_DRDY) {
                return Ok(());
            }
            self.delay.delay_ms(1).await;
        }
        Err(Error::Timeout)
    }

    /// Single one-shot measurement (Forced mode).
    ///
    /// Triggers a conversion, waits for data-ready, returns the result.
    /// The device returns to STANDBY automatically after the measurement.
    ///
    /// One-shot reads are always unfiltered: the IIR filter is bypassed. In
    /// forced mode the filter would run across calls however far apart they
    /// are, so use [`start_normal_async`](Self::start_normal_async) for
    /// filtered samples.
    ///
    /// The wait after the trigger is the datasheet's pressure and
    /// temperature conversion times for `osr_p` / `osr_t`, plus 5 %; then
    /// data-ready is checked up to 10 times, 1 ms apart.
    ///
    /// The first call, a call with settings other than the last successful
    /// one's, and the first call after
    /// [`start_normal_async`](Self::start_normal_async),
    /// [`start_fifo_async`](Self::start_fifo_async),
    /// [`read_temperature_async`](Self::read_temperature_async),
    /// [`deep_standby_async`](Self::deep_standby_async),
    /// [`soft_reset_async`](Self::soft_reset_async),
    /// [`set_out_of_range`](Self::set_out_of_range),
    /// [`set_interrupt`](Self::set_interrupt)
    /// or an error go to standby (a 3 ms wait) and write the configuration
    /// (with the out-of-range window, if one is set) before the conversion;
    /// after `start_fifo_async` that includes switching the FIFO off.
    /// Otherwise the chip is still in standby with the configuration, and the
    /// call only starts the conversion (one write, and no standby wait).
    pub async fn read_forced_async(
        &mut self,
        osr_p: OsrP,
        osr_t: OsrT,
    ) -> Result<Measurement, Error<B::Error>> {
        // Taken, not read: an error below leaves `None`, so the next call
        // rewrites everything.
        if self.forced.take() != Some((osr_p, osr_t)) {
            self.standby_fifo_off_async().await?;
            let oor = self.oor;
            self.configure_async(
                osr_config(osr_p, osr_t),
                IirFilter::Off,
                IirFilter::Off,
                oor,
                None,
            )
            .await?;
        }
        self.trigger_forced_async().await?;
        self.delay.delay_ms(osr_p.forced_wait_ms(osr_t)).await;
        self.poll_forced_async().await?;
        let mut buf = [0u8; 6];
        self.bus.read_async(REG_DATA, &mut buf).await?;
        self.forced = Some((osr_p, osr_t));
        Ok(parse_data(&buf))
    }

    /// One-shot temperature reading in °C, with the pressure measurement
    /// off: faster and lower-power than
    /// [`read_forced_async`](Self::read_forced_async).
    ///
    /// Goes to standby and writes its whole configuration every time
    /// (`press_en` clear, IIR off, and the FIFO off: the chip measures
    /// pressure whenever FIFO frames include it), triggers a forced
    /// conversion, waits the temperature conversion time for `osr_t` plus
    /// 5 %, then checks data-ready up to 10 times, 1 ms apart
    /// ([`Error::Timeout`] if it never sets). The next
    /// [`read_forced_async`](Self::read_forced_async) writes its whole
    /// configuration.
    pub async fn read_temperature_async(&mut self, osr_t: OsrT) -> Result<f32, Error<B::Error>> {
        self.forced = None;
        self.sleep_async().await?;
        self.bus
            .write_reg_async(REG_FIFO_SEL, FIFO_SEL_DISABLED)
            .await?;
        self.fifo_on = false;
        // No pressure measured, so no out-of-range check either.
        let (off, no_oor) = (IirFilter::Off, None);
        self.configure_async(osr_config_temp_only(osr_t), off, off, no_oor, None)
            .await?;
        self.trigger_forced_async().await?;
        self.delay.delay_ms(osr_t.temp_wait_ms()).await;
        self.poll_forced_async().await?;
        let mut buf = [0u8; 3];
        self.bus.read_async(REG_DATA, &mut buf).await?;
        Ok(parse_temp(&buf))
    }

    /// Start continuous Normal-mode sampling.
    ///
    /// Call `read_normal_async()` to retrieve each new sample. With `iir_p`
    /// set, the samples read hold IIR-filtered pressure, and with `iir_t` set
    /// filtered temperature; the chip seeds each filter with the first sample
    /// after this call. If [`start_fifo_async`](Self::start_fifo_async) left
    /// the FIFO on, this switches it off.
    ///
    /// Returns [`Error::InvalidConfig`] when the chip reports `odr` too fast
    /// for `osr_p` / `osr_t` (`OSR_EFF.odr_is_valid` clear after start-up);
    /// the driver puts the chip back in standby before returning the error.
    pub async fn start_normal_async(
        &mut self,
        odr: Odr,
        osr_p: OsrP,
        osr_t: OsrT,
        iir_p: IirFilter,
        iir_t: IirFilter,
    ) -> Result<(), Error<B::Error>> {
        self.forced = None;
        self.standby_fifo_off_async().await?;
        let oor = self.oor;
        self.configure_async(osr_config(osr_p, osr_t), iir_p, iir_t, oor, None)
            .await?;
        self.bus
            .write_reg_async(REG_ODR, odr_config_normal(odr))
            .await?;
        self.delay.delay_ms(NORMAL_STARTUP_MS).await;
        self.check_odr_valid_async().await
    }

    /// Reads `OSR_EFF.odr_is_valid` after a start call; clear → standby, then
    /// [`Error::InvalidConfig`].
    async fn check_odr_valid_async(&mut self) -> Result<(), Error<B::Error>> {
        if !odr_is_valid(self.bus.read_reg_async(REG_OSR_EFF).await?) {
            self.sleep_async().await?;
            return Err(Error::InvalidConfig);
        }
        Ok(())
    }

    /// Poll for new data in Normal mode.
    ///
    /// Waits until data-ready is asserted or `timeout_ms` elapses.
    ///
    /// Data-ready is checked at once, then after each 1 ms wait, up to
    /// `timeout_ms` waits; `read_normal_async(0)` returns the sample if one is
    /// ready right now, and [`Error::Timeout`] otherwise. Each check is a
    /// bus transaction, so the call can take longer than `timeout_ms` by the
    /// bus time.
    pub async fn read_normal_async(
        &mut self,
        timeout_ms: u32,
    ) -> Result<Measurement, Error<B::Error>> {
        let mut waited = 0;
        loop {
            self.read_int_status_async().await?;
            if self.take_int_flag(INT_STATUS_DRDY) {
                let mut buf = [0u8; 6];
                self.bus.read_async(REG_DATA, &mut buf).await?;
                return Ok(parse_data(&buf));
            }
            if waited == timeout_ms {
                return Err(Error::Timeout);
            }
            self.delay.delay_ms(1).await;
            waited += 1;
        }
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
    /// A data-ready flag the driver already holds (read by
    /// [`out_of_range_async`](Self::out_of_range_async)) is taken without
    /// waiting. Otherwise, once the pin is active, the call reads
    /// `INT_STATUS`, which releases the pin, then the sample.
    /// [`Error::Timeout`] if the pin isn't active within `timeout_ms`;
    /// [`Error::Pin`] if the pin's HAL fails, or if the pin was active but
    /// the chip flagged nothing (a floating, stuck or wrong-polarity pin).
    /// When the pin was raised by out-of-range alone, the flag is kept for
    /// `out_of_range_async` and the call waits again, up to `timeout_ms`
    /// once more.
    ///
    /// The future can be dropped while it waits on the pin: no bus
    /// transaction is in flight then, and the driver's state is unchanged.
    pub async fn read_normal_irq_async<P: embedded_hal_async::digital::Wait>(
        &mut self,
        int: &mut P,
        timeout_ms: u32,
    ) -> Result<Measurement, Error<B::Error>> {
        let active_high = self.armed_active_high(IntArmed::DataReady)?;
        while !self.take_int_flag(INT_STATUS_DRDY) {
            crate::int_pin::wait_active_async(int, &mut self.delay, active_high, timeout_ms)
                .await?;
            if self.read_int_status_async().await? == 0 {
                return Err(Error::Pin);
            }
        }
        let mut buf = [0u8; 6];
        self.bus.read_async(REG_DATA, &mut buf).await?;
        Ok(parse_data(&buf))
    }

    /// Whether the chip has flagged the pressure out of range (the window set
    /// by [`set_out_of_range`](Self::set_out_of_range)) since the last call,
    /// or since the last call that wrote the configuration.
    ///
    /// Reads `INT_STATUS` once. That read also clears data-ready on the chip,
    /// but the driver keeps the bit, so the next
    /// [`read_normal_async`](Self::read_normal_async) still returns the
    /// sample; likewise a data-ready check keeps the out-of-range bit for this
    /// call. Without a setting stored the chip never raises the flag.
    pub async fn out_of_range_async(&mut self) -> Result<bool, Error<B::Error>> {
        self.read_int_status_async().await?;
        Ok(self.take_int_flag(INT_STATUS_OOR_P))
    }

    /// Enter deep standby (~0.55 µA).
    ///
    /// The chip enters deep standby only in standby mode with `deep_dis = 0`,
    /// an ODR setting below 5 Hz, the FIFO disabled, and both IIR filters
    /// bypassed. This goes to standby first, then disables the FIFO, bypasses
    /// the IIR and writes `ODR_CONFIG` for 1 Hz standby with deep standby
    /// allowed. Configuration is kept; the next read or start call wakes the
    /// part (its `sleep_async()` sets a 240 Hz ODR, which leaves deep standby).
    pub async fn deep_standby_async(&mut self) -> Result<(), Error<B::Error>> {
        self.forced = None;
        self.sleep_async().await?;
        self.bus
            .write_reg_async(REG_FIFO_SEL, FIFO_SEL_DISABLED)
            .await?; // required for deep standby
        self.fifo_on = false;
        self.bus
            .write_reg_async(REG_DSP_IIR, DSP_IIR_BYPASS)
            .await?;
        self.bus.write_reg_async(REG_ODR, ODR_DEEP_STANDBY).await?; // deep_dis=0, ODR 1 Hz, standby
        Ok(())
    }

    /// Writes FIFO_SEL / FIFO_CONFIG for combined pressure+temperature
    /// capture, with the watermark as the frame threshold.
    async fn configure_fifo_async(&mut self, fifo: FifoConfig) -> Result<(), Error<B::Error>> {
        // Set before the write: a failed write may still have reached the chip.
        self.fifo_on = true;
        self.bus
            .write_reg_async(REG_FIFO_SEL, fifo_sel(fifo.decimation))
            .await?;
        self.bus
            .write_reg_async(REG_FIFO_CONFIG, fifo_config(fifo))
            .await?;
        Ok(())
    }

    /// Start Normal-mode sampling with the FIFO batching frames.
    ///
    /// Each stored frame holds both pressure and temperature (6 bytes); up to
    /// [`FIFO_MAX_FRAMES`] accumulate before `fifo.mode` decides whether newer
    /// samples are dropped ([`FifoMode::StopOnFull`]) or overwrite the oldest
    /// ([`FifoMode::Streaming`]). Drain frames with
    /// [`read_fifo_async`](Self::read_fifo_async), or wait for the watermark
    /// with [`read_fifo_irq_async`](Self::read_fifo_irq_async).
    /// With `iir_p` / `iir_t` set, the frames hold IIR-filtered pressure /
    /// temperature.
    ///
    /// `fifo.watermark` frames (0 for none) raise the watermark flag that
    /// [`fifo_status_async`](Self::fifo_status_async) reports; with an
    /// interrupt set ([`set_interrupt`](Self::set_interrupt)) the watermark
    /// and FIFO full drive the INT pin, and data-ready doesn't. A watermark
    /// above [`FIFO_WATERMARK_MAX`] returns [`Error::InvalidConfig`] with no
    /// I/O.
    ///
    /// The FIFO stays on until the next
    /// [`read_forced_async`](Self::read_forced_async),
    /// [`start_normal_async`](Self::start_normal_async),
    /// [`read_temperature_async`](Self::read_temperature_async) or
    /// [`deep_standby_async`](Self::deep_standby_async) switches it off;
    /// `sleep_async` only stops sampling, and the stored frames stay readable.
    ///
    /// Returns [`Error::InvalidConfig`] as
    /// [`start_normal_async`](Self::start_normal_async) does, with the chip
    /// back in standby. The FIFO registers keep the rejected settings until
    /// the next start call rewrites them.
    pub async fn start_fifo_async(
        &mut self,
        odr: Odr,
        osr_p: OsrP,
        osr_t: OsrT,
        iir_p: IirFilter,
        iir_t: IirFilter,
        fifo: FifoConfig,
    ) -> Result<(), Error<B::Error>> {
        if fifo.watermark > FIFO_WATERMARK_MAX {
            return Err(Error::InvalidConfig);
        }
        self.forced = None;
        self.sleep_async().await?;
        let oor = self.oor;
        let watermark = Some(fifo.watermark);
        self.configure_async(osr_config(osr_p, osr_t), iir_p, iir_t, oor, watermark)
            .await?;
        self.configure_fifo_async(fifo).await?;
        self.bus
            .write_reg_async(REG_ODR, odr_config_normal(odr))
            .await?;
        self.delay.delay_ms(NORMAL_STARTUP_MS).await;
        self.check_odr_valid_async().await
    }

    /// Number of complete frames currently waiting in the FIFO
    /// (0..=[`FIFO_MAX_FRAMES`]).
    pub async fn fifo_count_async(&mut self) -> Result<u8, Error<B::Error>> {
        Ok(fifo_count_field(
            self.bus.read_reg_async(REG_FIFO_COUNT).await?,
        ))
    }

    /// Drain buffered frames into `out`, returning how many were written.
    ///
    /// Reads at most `out.len()` frames (or however many are available, if
    /// fewer, and never more than [`FIFO_MAX_FRAMES`]) in one burst from
    /// `FIFO_DATA`, as Bosch's reference driver does. Each frame becomes one
    /// [`Measurement`]. Stops early if an empty-frame marker is hit, so the
    /// returned count is always the number of valid measurements written to
    /// the front of `out`.
    pub async fn read_fifo_async(
        &mut self,
        out: &mut [Measurement],
    ) -> Result<usize, Error<B::Error>> {
        let n = fifo_frames_to_read(self.fifo_count_async().await?, out.len());
        if n == 0 {
            return Ok(0);
        }
        let mut raw = [0u8; FIFO_MAX_FRAMES * FIFO_FRAME_LEN];
        let raw = &mut raw[..n * FIFO_FRAME_LEN];
        self.bus.read_async(REG_FIFO_DATA, raw).await?;
        Ok(parse_fifo(raw, out))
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
    /// frames. The call can return 0: the chip may raise a FIFO interrupt
    /// again while the FIFO is being read (§4.7.3.2). The future can be
    /// dropped while it waits on the pin, as with
    /// [`read_normal_irq_async`](Self::read_normal_irq_async).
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

    /// The FIFO watermark and full flags since they were last taken.
    ///
    /// Reads `INT_STATUS` once, keeping the bits other callers take
    /// (data-ready, out-of-range). A flag stays set on the chip while the
    /// condition holds, so take it after a FIFO read to learn whether the
    /// watermark or the limit was reached. Needs no INT pin: the flags are
    /// raised in FIFO mode with or without an interrupt set; outside FIFO
    /// mode both stay clear.
    pub async fn fifo_status_async(&mut self) -> Result<FifoStatus, Error<B::Error>> {
        self.read_int_status_async().await?;
        Ok(self.take_fifo_status())
    }
}

/// Maps [`SampleSettings`] presets to BMP581 pressure and temperature
/// oversampling and takes a one-shot, unfiltered reading.
impl<B: InterfaceAsync, D: DelayNs> GetMeasurementAsync for Bmp581<B, D> {
    type Error = Error<B::Error>;

    async fn get_measurement_async(
        &mut self,
        settings: SampleSettings,
    ) -> Result<Measurement, Self::Error> {
        let (osr_p, osr_t) = preset_osr(settings);
        self.read_forced_async(osr_p, osr_t).await
    }
}
