//! The BMP280's comprehensive areas, each written once over the mode `M`
//! (`bmp280.rs` runs each blocking and async).

use super::Sensor;
use crate::board::bmp280::{ADDR, bus};
use crate::check::{self, ok};
use crate::mode::{Mode, pause};
use bmp_drivers::bmp280::{IirFilter, OsrP, OsrT, StandbyTime};
use bmp_drivers::generic::SampleSettings;
use embassy_nrf::Peripherals;
use embassy_time::{Duration, Instant};

const OSR_P: [OsrP; 5] = [OsrP::X1, OsrP::X2, OsrP::X4, OsrP::X8, OsrP::X16];
const OSR_T: [OsrT; 5] = [OsrT::X1, OsrT::X2, OsrT::X4, OsrT::X8, OsrT::X16];

/// The datasheet's ultra-high-resolution setting, which every other one is
/// compared with.
const BEST: (OsrP, OsrT) = (OsrP::X16, OsrT::X2);

/// How far a reading at any oversampling may be from one at [`BEST`]: the
/// coarsest setting's resolution is 2.62 Pa (×1, 16 bits; datasheet table
/// "pressure oversampling"), and 30 Pa leaves ten times that for its noise
/// and the bench's own drift over the case.
const FORCED_PA: f32 = 30.0;
/// The temperature: the 0.01 °C resolution, self-heating over the case's
/// back-to-back conversions, and the room.
const FORCED_C: f32 = 0.5;

/// The datasheet's maximum measurement time, `1.25 + 2.3·T + 2.3·P + 0.575`
/// ms: 6.4 ms at ×1 / ×1, 75.4 ms at ×16 / ×16. The driver polls the
/// chip's `measuring` bit, so a read's duration is the chip's own. These
/// bounds tell the two apart with room for the polls' bus time.
const FASTEST_MAX_MS: u64 = 20;
const SLOWEST_MIN_MS: u64 = 40;

/// Every oversampling pair reads within tolerance of the best one; the same
/// settings again (the cached path, which only starts the conversion) read
/// the same; a change of settings takes effect, as the chip's own
/// conversion time shows; the IIR filter in forced mode reads the same.
pub async fn every_osr<M: Mode>(p: &mut Peripherals) {
    let mut buf = [0u8; 16];
    let mut s = ok("new", Sensor::<M>::new(bus(p, &mut buf), ADDR).await);
    let reference = ok(
        "read_forced",
        s.read_forced(BEST.0, BEST.1, IirFilter::Off).await,
    );
    check::plausible("reference", &reference);
    for osr_p in OSR_P {
        for osr_t in OSR_T {
            defmt::info!("{} / {}", osr_p, osr_t);
            let m = ok(
                "read_forced",
                s.read_forced(osr_p, osr_t, IirFilter::Off).await,
            );
            check::near("read_forced", &m, &reference, FORCED_PA, FORCED_C);
        }
    }

    let (lo_p, lo_t) = (OsrP::X1, OsrT::X1);
    let (hi_p, hi_t) = (OsrP::X16, OsrT::X16);
    for (osr_p, osr_t, lo, hi) in [
        (hi_p, hi_t, SLOWEST_MIN_MS, 200),
        (hi_p, hi_t, SLOWEST_MIN_MS, 200),
        (lo_p, lo_t, 0, FASTEST_MAX_MS),
        (lo_p, lo_t, 0, FASTEST_MAX_MS),
        (hi_p, hi_t, SLOWEST_MIN_MS, 200),
    ] {
        defmt::info!("{} / {}", osr_p, osr_t);
        let start = Instant::now();
        let m = ok(
            "read_forced",
            s.read_forced(osr_p, osr_t, IirFilter::Off).await,
        );
        check::took("read_forced", start.elapsed(), lo, hi);
        check::near("read_forced", &m, &reference, FORCED_PA, FORCED_C);
    }

    for iir in [IirFilter::Coeff16, IirFilter::Coeff16, IirFilter::Coeff2] {
        defmt::info!("{}", iir);
        let m = ok("read_forced", s.read_forced(BEST.0, BEST.1, iir).await);
        check::near("read_forced", &m, &reference, FORCED_PA, FORCED_C);
    }
}

/// Each preset's time in `DelayNs`, from `generic::SampleSettings`'s table
/// (the datasheet's maximum conversion time, rounded up to a ms).
const PRESETS: [(SampleSettings, u64); 4] = [
    (SampleSettings::Fast, 7),
    (SampleSettings::Balanced, 14),
    (SampleSettings::HighRes, 25),
    (SampleSettings::UltraHighRes, 48),
];

/// The least a read waits: the driver's 2 ms before its first poll.
const PRESET_MIN_MS: u64 = 2;

/// What a read may take beyond its table time: a poll of `measuring` (a
/// two-byte write and a one-byte read at 100 kHz, about 0.5 ms) every 1 ms
/// wait, and the configuration writes and the data read.
fn preset_max_ms(table_ms: u64) -> u64 {
    table_ms + table_ms / 2 + 5
}

/// `GetMeasurement` / `GetMeasurementAsync` with each preset, twice (a
/// configuration change, then the cached path): a plausible reading, in the
/// time the module's `# Timing` table gives plus bus time.
pub async fn each_preset<M: Mode>(p: &mut Peripherals) {
    let mut buf = [0u8; 16];
    let mut s = ok("new", Sensor::<M>::new(bus(p, &mut buf), ADDR).await);
    for (settings, table_ms) in PRESETS {
        for _ in 0..2 {
            defmt::info!("{}", settings);
            let start = Instant::now();
            let m = ok("get_measurement", s.get_measurement(settings).await);
            let elapsed = start.elapsed();
            check::plausible("get_measurement", &m);
            check::took(
                "get_measurement",
                elapsed,
                PRESET_MIN_MS,
                preset_max_ms(table_ms),
            );
        }
    }
}

/// How far `read_temperature` may be from a full read's temperature, taken
/// just before: the same conversion with the pressure skipped.
const TEMPERATURE_C: f32 = 0.5;

/// `read_temperature` agrees with a full read's temperature at the lowest
/// and the highest oversampling, and the full read after it (which must
/// write its configuration back, pressure included) is plausible again.
pub async fn agrees<M: Mode>(p: &mut Peripherals) {
    let mut buf = [0u8; 16];
    let mut s = ok("new", Sensor::<M>::new(bus(p, &mut buf), ADDR).await);
    for osr_t in [OsrT::X1, OsrT::X16] {
        let full = ok(
            "read_forced",
            s.read_forced(OsrP::X4, osr_t, IirFilter::Off).await,
        );
        check::plausible("read_forced", &full);
        let t = ok("read_temperature", s.read_temperature(osr_t).await);
        let dc = t - full.temperature;
        defmt::info!(
            "read_temperature({}): {=f32} °C, {=f32} from the full read",
            osr_t,
            t,
            dc
        );
        defmt::assert!(
            dc.abs() <= TEMPERATURE_C,
            "read_temperature off by {=f32} °C",
            dc
        );
        let after = ok(
            "read_forced",
            s.read_forced(OsrP::X4, osr_t, IirFilter::Off).await,
        );
        check::near("read_forced after", &after, &full, FORCED_PA, FORCED_C);
    }
}

/// The normal-mode settings: ×4 / ×1 converts in at most 13.3 ms, then
/// 62.5 ms standby, so a sample about every 76 ms.
const NORMAL: (StandbyTime, OsrP, OsrT, IirFilter) =
    (StandbyTime::Ms62_5, OsrP::X4, OsrT::X1, IirFilter::Coeff4);
/// How long the case samples, and how often: longer than a sample period, so
/// each read sees a new one.
const NORMAL_FOR: Duration = Duration::from_secs(2);
const NORMAL_EVERY: Duration = Duration::from_millis(100);
/// `read_normal`'s timeout: the longest conversion of these settings.
const NORMAL_TIMEOUT_MS: u32 = 20;

/// `start_normal` with a standby time and the IIR filter, then
/// `read_normal` every 100 ms for 2 s: every sample is plausible, and they
/// change (the BMP280 has no data-ready flag, so a rate can't be counted).
/// Then back to forced reads.
pub async fn changes<M: Mode>(p: &mut Peripherals) {
    let mut buf = [0u8; 16];
    let mut s = ok("new", Sensor::<M>::new(bus(p, &mut buf), ADDR).await);
    let (standby, osr_p, osr_t, iir) = NORMAL;
    ok(
        "start_normal",
        s.start_normal(standby, osr_p, osr_t, iir).await,
    );
    pause::<M>(NORMAL_EVERY).await;
    let first = ok("read_normal", s.read_normal(NORMAL_TIMEOUT_MS).await);
    check::plausible("first", &first);
    let (mut count, mut changed) = (1u32, 0u32);
    let mut last = first;
    let start = Instant::now();
    while start.elapsed() < NORMAL_FOR {
        pause::<M>(NORMAL_EVERY).await;
        let m = ok("read_normal", s.read_normal(NORMAL_TIMEOUT_MS).await);
        check::bounded("read_normal", &m);
        count += 1;
        if m != last {
            changed += 1;
        }
        last = m;
    }
    defmt::info!(
        "{=u32} samples, {=u32} changed from the one before; last {}",
        count,
        changed,
        last
    );
    defmt::assert!(changed > 0, "normal-mode samples never changed");

    let m = ok(
        "read_forced",
        s.read_forced(OsrP::X4, OsrT::X1, IirFilter::Off).await,
    );
    check::near("read_forced after normal", &m, &last, FORCED_PA, FORCED_C);
}

/// The smoke settings, for the reads around each power-state change.
const READ: (OsrP, OsrT, IirFilter) = (OsrP::X4, OsrT::X1, IirFilter::Off);

/// A forced read through `s`, checked against `reference`.
async fn read_near<M: Mode>(
    what: &str,
    s: &mut Sensor<'_, M>,
    reference: &bmp_drivers::Measurement,
) {
    let m = ok(what, s.read_forced(READ.0, READ.1, READ.2).await);
    check::near(what, &m, reference, FORCED_PA, FORCED_C);
}

/// Reads after `sleep` (from normal mode), after `soft_reset`, from a second
/// driver built on the same chip, and from one built on the bus `release`
/// gave back.
pub async fn states<M: Mode>(p: &mut Peripherals) {
    let mut buf = [0u8; 16];
    let reference = {
        let mut s = ok("new", Sensor::<M>::new(bus(p, &mut buf), ADDR).await);
        let reference = ok("read_forced", s.read_forced(READ.0, READ.1, READ.2).await);
        check::plausible("reference", &reference);

        let (standby, osr_p, osr_t, iir) = NORMAL;
        ok(
            "start_normal",
            s.start_normal(standby, osr_p, osr_t, iir).await,
        );
        ok("sleep", s.sleep().await);
        read_near("read_forced after sleep", &mut s, &reference).await;

        ok("soft_reset", s.soft_reset().await);
        read_near("read_forced after soft_reset", &mut s, &reference).await;
        reference
    };

    let mut s = ok("second new", Sensor::<M>::new(bus(p, &mut buf), ADDR).await);
    read_near("read_forced, second driver", &mut s, &reference).await;

    let mut s = ok(
        "new after release",
        Sensor::<M>::new(s.release(), ADDR).await,
    );
    read_near("read_forced after release", &mut s, &reference).await;
}
