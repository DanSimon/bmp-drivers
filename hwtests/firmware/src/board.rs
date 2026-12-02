//! The board's glue, from its spec (through build.rs's `spec_*` flags and
//! boardspec-macros): the chip's embassy config, the start of every case
//! (with a power cycle of the sensors, where the spec has a VCC switch), and
//! one module per BMP group with its I2C address and its bus.

use boardspec_macros::{spec_field, spec_tokens};
use embassy_nrf::interrupt::typelevel::Binding;
use embassy_nrf::twim::{self, Twim};
use embassy_nrf::{Peri, Peripherals, bind_interrupts, peripherals};

// Every BMP group names the same TWIM (build.rs checks): bind it from the
// first group the spec has.
#[cfg(spec_bmp180)]
spec_tokens! {
    bind_interrupts!(pub struct Irqs {
        #(bmp180.irq) => twim::InterruptHandler<peripherals::#(bmp180.instance)>;
    });
}
#[cfg(all(not(spec_bmp180), spec_bmp280))]
spec_tokens! {
    bind_interrupts!(pub struct Irqs {
        #(bmp280.irq) => twim::InterruptHandler<peripherals::#(bmp280.instance)>;
    });
}
#[cfg(all(not(spec_bmp180), not(spec_bmp280), spec_bmp390))]
spec_tokens! {
    bind_interrupts!(pub struct Irqs {
        #(bmp390.irq) => twim::InterruptHandler<peripherals::#(bmp390.instance)>;
    });
}
#[cfg(all(not(spec_bmp180), not(spec_bmp280), not(spec_bmp390), spec_bmp581))]
spec_tokens! {
    bind_interrupts!(pub struct Irqs {
        #(bmp581.irq) => twim::InterruptHandler<peripherals::#(bmp581.instance)>;
    });
}

/// The embassy config for this board.
pub fn config() -> embassy_nrf::config::Config {
    #[allow(unused_mut)]
    let mut config = embassy_nrf::config::Config::default();
    // embassy-nrf's APPROTECT steps end in a reset, which would end the
    // runner's case: the firmware's `setup` takes them instead.
    #[cfg(spec_chip_series = "nrf52")]
    {
        config.debug = embassy_nrf::config::Debug::NotConfigured;
    }
    // On USB or battery the nRF52840 is fed through VDDH, where an erased UICR
    // leaves REG0 at 1.8 V.
    #[cfg(spec_power_reg0_voltage)]
    {
        config.dcdc.reg0_voltage = Some(boardspec_macros::spec!(
            "embassy_nrf::config::Reg0Voltage::_",
            power.reg0_voltage
        ));
    }
    config
}

/// How long the sensors' supply stays off: long enough for their rails to
/// fall below their power-on-reset threshold.
#[cfg(spec_vcc_switch)]
const VCC_OFF: embassy_time::Duration = embassy_time::Duration::from_millis(50);

/// From power-on to the first bus access: the longest start-up time of the
/// four sensors (the BMP180's 10 ms), doubled.
#[cfg(spec_vcc_switch)]
const VCC_SETTLE: embassy_time::Duration = embassy_time::Duration::from_millis(20);

/// The start of every case: the chip's peripherals, after a power cycle of
/// the sensors where the spec has a VCC switch, so every case starts from
/// their power-on reset.
pub fn init() -> Peripherals {
    #[allow(unused_mut)]
    let mut p = embassy_nrf::init(config());
    #[cfg(spec_vcc_switch)]
    {
        use embassy_nrf::gpio::{Level, Output, OutputDrive};
        #[cfg(spec_vcc_switch_active = "high")]
        let (on, off) = (Level::High, Level::Low);
        #[cfg(spec_vcc_switch_active = "low")]
        let (on, off) = (Level::Low, Level::High);

        let pin = &mut spec_field!(p, vcc_switch.pin);
        let vcc = Output::new(pin.reborrow(), off, OutputDrive::Standard);
        embassy_time::block_for(VCC_OFF);
        drop(vcc);
        // Held for the whole case: dropping the Output would disconnect the
        // pin and leave VCC to the board.
        core::mem::forget(Output::new(pin.reborrow(), on, OutputDrive::Standard));
        embassy_time::block_for(VCC_SETTLE);
    }
    p
}

/// A TWIM at 100 kHz with the nRF's internal pull-ups on (whether or not the
/// breakout carries its own).
#[allow(dead_code)]
fn bus<'d, T: twim::Instance>(
    twim: Peri<'d, T>,
    sda: Peri<'d, impl embassy_nrf::gpio::Pin>,
    scl: Peri<'d, impl embassy_nrf::gpio::Pin>,
    buf: &'d mut [u8],
) -> Twim<'d>
where
    Irqs: Binding<T::Interrupt, twim::InterruptHandler<T>>,
{
    let mut config = twim::Config::default();
    config.frequency = twim::Frequency::K100;
    config.sda_pullup = true;
    config.scl_pullup = true;
    Twim::new(twim, Irqs, sda, scl, config, buf)
}

/// A module for one BMP group: its address, and its bus.
macro_rules! sensor {
    ($model:ident, $flag:meta) => {
        #[cfg($flag)]
        #[allow(dead_code)]
        pub mod $model {
            use super::*;

            /// The sensor's 7-bit I2C address.
            pub const ADDR: u8 = boardspec_macros::spec!($model.addr);

            /// The sensor's I2C bus, borrowing the TWIM and pins from `p`, so
            /// a case can drop it and build another on the same TWIM.
            pub fn bus<'d>(p: &'d mut Peripherals, buf: &'d mut [u8]) -> Twim<'d> {
                super::bus(
                    spec_field!(p, $model.instance).reborrow(),
                    spec_field!(p, $model.sda_pin).reborrow(),
                    spec_field!(p, $model.scl_pin).reborrow(),
                    buf,
                )
            }
        }
    };
}

sensor!(bmp180, spec_bmp180);
sensor!(bmp280, spec_bmp280);
sensor!(bmp390, spec_bmp390);
sensor!(bmp581, spec_bmp581);
