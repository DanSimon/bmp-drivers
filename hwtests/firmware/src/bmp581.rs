//! The BMP581's cases, on the bus and address its spec group gives: the
//! smoke areas here, the comprehensive ones' bodies in `full.rs`.

mod full;
mod sensor;

pub use sensor::Sensor;

use crate::board::bmp581::{ADDR, bus};
use crate::check::{self, ok};
use bmp_drivers::bmp581::{Bmp581, OsrP, OsrT};
use embassy_nrf::Peripherals;
use embassy_time::Delay;

/// The settings the smoke cases read at: the datasheet's standard resolution (pressure ×4, temperature ×1); its one-shot reads are always unfiltered.
const SMOKE: (OsrP, OsrT) = (OsrP::X4, OsrT::X1);

/// The constructor finds the chip at the spec's address (chip ID, soft reset).
#[embedded_test::tests]
mod detect {
    use super::*;

    #[init]
    fn init() -> Peripherals {
        crate::board::init()
    }

    #[test]
    fn new_blocking(mut p: Peripherals) {
        let mut buf = [0u8; 16];
        ok("new", Bmp581::new(bus(&mut p, &mut buf), Delay, ADDR));
    }

    #[test]
    async fn new_async(mut p: Peripherals) {
        let mut buf = [0u8; 16];
        ok(
            "new_async",
            Bmp581::new_async(bus(&mut p, &mut buf), Delay, ADDR).await,
        );
    }
}

/// One forced reading is plausible.
#[embedded_test::tests]
mod reads {
    use super::*;

    #[init]
    fn init() -> Peripherals {
        crate::board::init()
    }

    #[test]
    fn forced_blocking(mut p: Peripherals) {
        let mut buf = [0u8; 16];
        let mut s = ok("new", Bmp581::new(bus(&mut p, &mut buf), Delay, ADDR));
        check::plausible(
            "read_forced",
            &ok("read_forced", s.read_forced(SMOKE.0, SMOKE.1)),
        );
    }

    #[test]
    async fn forced_async(mut p: Peripherals) {
        let mut buf = [0u8; 16];
        let mut s = ok(
            "new_async",
            Bmp581::new_async(bus(&mut p, &mut buf), Delay, ADDR).await,
        );
        let m = ok(
            "read_forced_async",
            s.read_forced_async(SMOKE.0, SMOKE.1).await,
        );
        check::plausible("read_forced_async", &m);
    }
}

/// Back-to-back forced readings agree with each other.
#[embedded_test::tests]
mod stable {
    use super::*;
    use crate::check::{STABLE_READS, STABLE_SPREAD_C, STABLE_SPREAD_PA, STABLE_WITHIN, Spread};

    #[init]
    fn init() -> Peripherals {
        crate::board::init()
    }

    #[test]
    fn forced_blocking(mut p: Peripherals) {
        let mut buf = [0u8; 16];
        let mut s = ok("new", Bmp581::new(bus(&mut p, &mut buf), Delay, ADDR));
        let mut spread = Spread::new();
        for _ in 0..STABLE_READS {
            spread.add(
                "read_forced",
                &ok("read_forced", s.read_forced(SMOKE.0, SMOKE.1)),
            );
        }
        spread.check(
            "read_forced",
            STABLE_WITHIN,
            STABLE_SPREAD_PA,
            STABLE_SPREAD_C,
        );
    }

    #[test]
    async fn forced_async(mut p: Peripherals) {
        let mut buf = [0u8; 16];
        let mut s = ok(
            "new_async",
            Bmp581::new_async(bus(&mut p, &mut buf), Delay, ADDR).await,
        );
        let mut spread = Spread::new();
        for _ in 0..STABLE_READS {
            let m = ok(
                "read_forced_async",
                s.read_forced_async(SMOKE.0, SMOKE.1).await,
            );
            spread.add("read_forced_async", &m);
        }
        spread.check(
            "read_forced_async",
            STABLE_WITHIN,
            STABLE_SPREAD_PA,
            STABLE_SPREAD_C,
        );
    }
}

crate::mode::area! {
    /// Every oversampling, the cached path, and a change of settings.
    forced: every_osr_blocking, every_osr_async => super::full::every_osr
}

crate::mode::area! {
    /// `GetMeasurement` with each preset, in its documented time.
    presets: each_preset_blocking, each_preset_async => super::full::each_preset
}

crate::mode::area! {
    /// `read_temperature` against a full read's temperature.
    temperature: agrees_blocking, agrees_async => super::full::agrees
}

crate::mode::area! {
    /// Normal mode: samples at the ODR, then forced again.
    normal: rate_blocking, rate_async => super::full::rate
}

crate::mode::area! {
    /// The FIFO: its count, watermark flag and frames.
    fifo: batches_blocking, batches_async => super::full::batches
}

crate::mode::area! {
    /// Out-of-range detection against a window.
    out_of_range: window_blocking, window_async => super::full::window
}

crate::mode::area! {
    /// Sleep, soft reset, deep standby, a second driver, and release.
    power: states_blocking, states_async => super::full::states
}
