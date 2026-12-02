//! The BMP180's comprehensive areas, each written once over the mode `M`
//! (`bmp180.rs` runs each blocking and async).

use super::Sensor;
use crate::board::bmp180::{ADDR, bus};
use crate::check::{self, ok};
use crate::mode::Mode;
use bmp_drivers::Measurement;
use bmp_drivers::bmp180::OversampleSetting;
use bmp_drivers::generic::SampleSettings;
use embassy_nrf::Peripherals;
use embassy_time::Instant;

/// Each setting, with what a `read` waits at it (the module's `# Timing`:
/// 5 ms for the temperature, then the pressure conversion's maximum).
const SETTINGS: [(OversampleSetting, u64); 4] = [
    (OversampleSetting::UltraLowPower, 10),
    (OversampleSetting::Standard, 13),
    (OversampleSetting::HighRes, 19),
    (OversampleSetting::UltraHighRes, 31),
];

/// What a read may take beyond its waits: two command writes and two data
/// reads on the bus.
const READ_EXTRA_MS: u64 = 5;

/// How far a reading at any setting may be from one at ultra-high
/// resolution: ten times the noisiest setting's 0.06 hPa RMS (ultra low
/// power; datasheet table "operating modes"), for its noise and the bench's
/// own drift over the case.
const FORCED_PA: f32 = 60.0;
/// The temperature: its 0.1 °C resolution, self-heating over the case's
/// back-to-back conversions, and the room.
const FORCED_C: f32 = 0.5;

/// Every setting, twice each, reads within tolerance of ultra-high
/// resolution, and in that setting's time: `set_oversample` takes effect.
pub async fn every_osr<M: Mode>(p: &mut Peripherals) {
    let mut buf = [0u8; 16];
    let best = OversampleSetting::UltraHighRes;
    let mut s = ok("new", Sensor::<M>::new(bus(p, &mut buf), ADDR, best).await);
    let reference = ok("read", s.read().await);
    check::plausible("reference", &reference);
    for (oss, wait) in SETTINGS.into_iter().chain(SETTINGS.into_iter().rev()) {
        s.set_oversample(oss);
        for _ in 0..2 {
            defmt::info!("{}", oss);
            let start = Instant::now();
            let m = ok("read", s.read().await);
            check::took("read", start.elapsed(), wait, wait + READ_EXTRA_MS);
            check::near("read", &m, &reference, FORCED_PA, FORCED_C);
        }
    }
}

/// `GetMeasurement` / `GetMeasurementAsync` with each preset, in the time
/// its setting waits (`generic::SampleSettings`'s table); a plain `read`
/// after it keeps the preset's setting, as the module documents.
pub async fn each_preset<M: Mode>(p: &mut Peripherals) {
    let mut buf = [0u8; 16];
    let oss = OversampleSetting::Standard;
    let mut s = ok("new", Sensor::<M>::new(bus(p, &mut buf), ADDR, oss).await);
    let presets = [
        SampleSettings::Fast,
        SampleSettings::Balanced,
        SampleSettings::HighRes,
        SampleSettings::UltraHighRes,
    ];
    for (settings, (_, wait)) in presets.into_iter().zip(SETTINGS) {
        defmt::info!("{}", settings);
        let start = Instant::now();
        let m = ok("get_measurement", s.get_measurement(settings).await);
        check::took(
            "get_measurement",
            start.elapsed(),
            wait,
            wait + READ_EXTRA_MS,
        );
        check::plausible("get_measurement", &m);

        let start = Instant::now();
        let m = ok("read", s.read().await);
        check::took("read after it", start.elapsed(), wait, wait + READ_EXTRA_MS);
        check::plausible("read after it", &m);
    }
}

/// How far `read_temperature` may be from a full read's temperature, taken
/// just before: the same conversion.
const TEMPERATURE_C: f32 = 0.5;

/// `read_temperature` agrees with a full read's temperature, and a full
/// read after it is plausible again.
pub async fn agrees<M: Mode>(p: &mut Peripherals) {
    let mut buf = [0u8; 16];
    let oss = OversampleSetting::Standard;
    let mut s = ok("new", Sensor::<M>::new(bus(p, &mut buf), ADDR, oss).await);
    let full = ok("read", s.read().await);
    check::plausible("read", &full);
    let t = ok("read_temperature", s.read_temperature().await);
    let dc = t - full.temperature;
    defmt::info!(
        "read_temperature: {=f32} °C, {=f32} from the full read",
        t,
        dc
    );
    defmt::assert!(
        dc.abs() <= TEMPERATURE_C,
        "read_temperature off by {=f32} °C",
        dc
    );
    let after = ok("read", s.read().await);
    check::near("read after", &after, &full, FORCED_PA, FORCED_C);
}

/// A read through `s`, checked against `reference`.
async fn read_near<M: Mode>(what: &str, s: &mut Sensor<'_, M>, reference: &Measurement) {
    let m = ok(what, s.read().await);
    check::near(what, &m, reference, FORCED_PA, FORCED_C);
}

/// Reads after `sleep`, after `soft_reset`, from a second driver built on
/// the same chip, and from one built on the bus `release` gave back.
pub async fn states<M: Mode>(p: &mut Peripherals) {
    let mut buf = [0u8; 16];
    let oss = OversampleSetting::Standard;
    let reference = {
        let mut s = ok("new", Sensor::<M>::new(bus(p, &mut buf), ADDR, oss).await);
        let reference = ok("read", s.read().await);
        check::plausible("reference", &reference);
        ok("sleep", s.sleep().await);
        read_near("read after sleep", &mut s, &reference).await;
        ok("soft_reset", s.soft_reset().await);
        read_near("read after soft_reset", &mut s, &reference).await;
        reference
    };

    let mut s = ok(
        "second new",
        Sensor::<M>::new(bus(p, &mut buf), ADDR, oss).await,
    );
    read_near("read, second driver", &mut s, &reference).await;

    let mut s = ok(
        "new after release",
        Sensor::<M>::new(s.release(), ADDR, oss).await,
    );
    read_near("read after release", &mut s, &reference).await;
}
