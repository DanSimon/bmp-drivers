//! The BMP180's cases, on the bus and address its spec group gives: the
//! smoke areas here, the comprehensive ones' bodies in `full.rs`.

mod full;
mod sensor;

pub use sensor::Sensor;

use crate::board::bmp180::{ADDR, bus};
use crate::check::{self, ok};
use bmp_drivers::bmp180::{Bmp180, OversampleSetting};
use embassy_nrf::Peripherals;
use embassy_time::Delay;

/// The setting the smoke cases read at: the datasheet's standard mode.
const SMOKE_OSS: OversampleSetting = OversampleSetting::Standard;

/// The constructor finds the chip at the spec's address (chip ID, soft reset,
/// calibration read and checked).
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
        ok(
            "new",
            Bmp180::new(bus(&mut p, &mut buf), Delay, ADDR, SMOKE_OSS),
        );
    }

    #[test]
    async fn new_async(mut p: Peripherals) {
        let mut buf = [0u8; 16];
        ok(
            "new_async",
            Bmp180::new_async(bus(&mut p, &mut buf), Delay, ADDR, SMOKE_OSS).await,
        );
    }
}

/// One reading is plausible.
#[embedded_test::tests]
mod reads {
    use super::*;

    #[init]
    fn init() -> Peripherals {
        crate::board::init()
    }

    #[test]
    fn read_blocking(mut p: Peripherals) {
        let mut buf = [0u8; 16];
        let mut s = ok(
            "new",
            Bmp180::new(bus(&mut p, &mut buf), Delay, ADDR, SMOKE_OSS),
        );
        check::plausible("read", &ok("read", s.read()));
    }

    #[test]
    async fn read_async(mut p: Peripherals) {
        let mut buf = [0u8; 16];
        let mut s = ok(
            "new_async",
            Bmp180::new_async(bus(&mut p, &mut buf), Delay, ADDR, SMOKE_OSS).await,
        );
        check::plausible("read_async", &ok("read_async", s.read_async().await));
    }
}

/// Back-to-back readings agree with each other.
#[embedded_test::tests]
mod stable {
    use super::*;
    use crate::check::{STABLE_READS, STABLE_SPREAD_C, STABLE_SPREAD_PA, STABLE_WITHIN, Spread};

    #[init]
    fn init() -> Peripherals {
        crate::board::init()
    }

    #[test]
    fn read_blocking(mut p: Peripherals) {
        let mut buf = [0u8; 16];
        let mut s = ok(
            "new",
            Bmp180::new(bus(&mut p, &mut buf), Delay, ADDR, SMOKE_OSS),
        );
        let mut spread = Spread::new();
        for _ in 0..STABLE_READS {
            spread.add("read", &ok("read", s.read()));
        }
        spread.check("read", STABLE_WITHIN, STABLE_SPREAD_PA, STABLE_SPREAD_C);
    }

    #[test]
    async fn read_async(mut p: Peripherals) {
        let mut buf = [0u8; 16];
        let mut s = ok(
            "new_async",
            Bmp180::new_async(bus(&mut p, &mut buf), Delay, ADDR, SMOKE_OSS).await,
        );
        let mut spread = Spread::new();
        for _ in 0..STABLE_READS {
            spread.add("read_async", &ok("read_async", s.read_async().await));
        }
        spread.check(
            "read_async",
            STABLE_WITHIN,
            STABLE_SPREAD_PA,
            STABLE_SPREAD_C,
        );
    }
}

crate::mode::area! {
    /// Every oversampling setting, and `set_oversample` taking effect.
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
    /// Sleep, soft reset, a second driver, and release.
    power: states_blocking, states_async => super::full::states
}
