//! The BMP390's comprehensive areas, each written once over the mode `M`
//! (`bmp390.rs` runs each blocking and async).

use super::Sensor;
use crate::board::bmp390::{ADDR, bus};
use crate::check::{self, ok};
use crate::mode::{Mode, pause};
use bmp_drivers::Measurement;
use bmp_drivers::bmp390::{FIFO_MAX_FRAMES, FifoConfig, IirFilter, Odr, OsrP, OsrT};
use bmp_drivers::generic::SampleSettings;
use embassy_nrf::Peripherals;
use embassy_time::{Duration, Instant};

const OSR_P: [OsrP; 6] = [OsrP::X1, OsrP::X2, OsrP::X4, OsrP::X8, OsrP::X16, OsrP::X32];
const OSR_T: [OsrT; 6] = [OsrT::X1, OsrT::X2, OsrT::X4, OsrT::X8, OsrT::X16, OsrT::X32];

/// The datasheet's highest-resolution setting (pressure ×32, temperature
/// ×2), which every other one is compared with.
const BEST: (OsrP, OsrT) = (OsrP::X32, OsrT::X2);

/// How far a reading at any oversampling may be from one at [`BEST`]. The
/// coarsest setting (×1) resolves 16 bits of pressure, a few Pa, but the
/// bench's BMP390 also shifts with the setting (2026-12-01): at ×32
/// pressure its readings fell by about 20 Pa as the temperature
/// oversampling rose from ×1 to ×32, and its first reading after power-up
/// sat about 10 Pa above the rest, 29 Pa apart in all. A compensation error
/// at one setting would be hundreds of Pa off.
const FORCED_PA: f32 = 50.0;
/// The temperature: self-heating over the case's back-to-back conversions,
/// and the room.
const FORCED_C: f32 = 0.5;

/// The driver's forced waits (its `# Timing`: `1018 + 2020·(P + T)` µs,
/// rounded down, plus 2 ms): 132 ms at ×32 / ×32, 7 ms at ×1 / ×1.
const SLOWEST_MS: u64 = 132;
const FASTEST_MS: u64 = 7;
/// What a forced read may take beyond its wait: up to 10 data-ready checks
/// 1 ms apart, and the configuration writes, the checks and the data read on
/// the bus.
const FORCED_EXTRA_MS: u64 = 20;

/// The smoke settings, for reads around a mode change.
const READ: (OsrP, OsrT, IirFilter) = (OsrP::X4, OsrT::X1, IirFilter::Off);

/// Every oversampling pair reads within tolerance of the best one; the same
/// settings again (the cached path) read the same; a change from the
/// slowest settings to the fastest takes effect (were the chip still on the
/// slowest, the fast read's data-ready checks would end before its
/// conversion did, in `Timeout`); the IIR filter in forced mode reads the
/// same.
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
    let (hi_p, hi_t) = (OsrP::X32, OsrT::X32);
    for (osr_p, osr_t, wait) in [
        (hi_p, hi_t, SLOWEST_MS),
        (hi_p, hi_t, SLOWEST_MS),
        (lo_p, lo_t, FASTEST_MS),
        (lo_p, lo_t, FASTEST_MS),
        (hi_p, hi_t, SLOWEST_MS),
    ] {
        defmt::info!("{} / {}", osr_p, osr_t);
        let start = Instant::now();
        let m = ok(
            "read_forced",
            s.read_forced(osr_p, osr_t, IirFilter::Off).await,
        );
        check::took("read_forced", start.elapsed(), wait, wait + FORCED_EXTRA_MS);
        check::near("read_forced", &m, &reference, FORCED_PA, FORCED_C);
    }

    for iir in [IirFilter::Coeff127, IirFilter::Coeff127, IirFilter::Coeff3] {
        defmt::info!("{}", iir);
        let m = ok("read_forced", s.read_forced(BEST.0, BEST.1, iir).await);
        check::near("read_forced", &m, &reference, FORCED_PA, FORCED_C);
    }
}

/// Each preset's wait, from `generic::SampleSettings`'s table.
const PRESETS: [(SampleSettings, u64); 4] = [
    (SampleSettings::Fast, 7),
    (SampleSettings::Balanced, 13),
    (SampleSettings::HighRes, 39),
    (SampleSettings::UltraHighRes, 75),
];

/// `GetMeasurement` / `GetMeasurementAsync` with each preset, twice (a
/// configuration change, then the cached path): a plausible reading, in the
/// time the module's `# Timing` table gives plus bus time.
pub async fn each_preset<M: Mode>(p: &mut Peripherals) {
    let mut buf = [0u8; 16];
    let mut s = ok("new", Sensor::<M>::new(bus(p, &mut buf), ADDR).await);
    for (settings, wait) in PRESETS {
        for _ in 0..2 {
            defmt::info!("{}", settings);
            let start = Instant::now();
            let m = ok("get_measurement", s.get_measurement(settings).await);
            let elapsed = start.elapsed();
            check::plausible("get_measurement", &m);
            check::took("get_measurement", elapsed, wait, wait + FORCED_EXTRA_MS);
        }
    }
}

/// How far `read_temperature` may be from a full read's temperature, taken
/// just before.
const TEMPERATURE_C: f32 = 0.5;

/// `read_temperature` agrees with a full read's temperature at the lowest
/// and the highest oversampling, and the full read after it (which must
/// write its configuration back, pressure included) is plausible again.
pub async fn agrees<M: Mode>(p: &mut Peripherals) {
    let mut buf = [0u8; 16];
    let mut s = ok("new", Sensor::<M>::new(bus(p, &mut buf), ADDR).await);
    for osr_t in [OsrT::X1, OsrT::X32] {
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

/// The normal-mode settings: 50 Hz, which ×4 / ×1 (12.9 ms by Bosch's
/// rule) fits, with the IIR filter on.
const NORMAL: (Odr, OsrP, OsrT, IirFilter) = (Odr::Hz50, OsrP::X4, OsrT::X1, IirFilter::Coeff3);
const NORMAL_HZ: f32 = 50.0;
/// How long the samples are counted, and how far their rate may be from the
/// ODR: the chip's own oscillator sets it.
const NORMAL_FOR: Duration = Duration::from_secs(2);
const RATE_TOLERANCE: f32 = 0.15;
/// `read_normal`'s timeout: two sample periods.
const NORMAL_TIMEOUT_MS: u32 = 40;

/// `start_normal` at 50 Hz with the IIR filter, then `read_normal` back to
/// back for 2 s: every sample is plausible and they come at the ODR. Then
/// back to forced reads.
pub async fn rate<M: Mode>(p: &mut Peripherals) {
    let mut buf = [0u8; 16];
    let mut s = ok("new", Sensor::<M>::new(bus(p, &mut buf), ADDR).await);
    let reference = ok("read_forced", s.read_forced(READ.0, READ.1, READ.2).await);
    check::plausible("reference", &reference);
    let (odr, osr_p, osr_t, iir) = NORMAL;
    ok("start_normal", s.start_normal(odr, osr_p, osr_t, iir).await);
    let first = ok("read_normal", s.read_normal(NORMAL_TIMEOUT_MS).await);
    check::near("first", &first, &reference, FORCED_PA, FORCED_C);
    let start = Instant::now();
    let mut count = 0u32;
    let mut last = first;
    while start.elapsed() < NORMAL_FOR {
        last = ok("read_normal", s.read_normal(NORMAL_TIMEOUT_MS).await);
        check::bounded("read_normal", &last);
        count += 1;
    }
    check::rate(
        "read_normal",
        count,
        start.elapsed(),
        NORMAL_HZ,
        RATE_TOLERANCE,
    );
    check::near("last", &last, &reference, FORCED_PA, FORCED_C);

    let m = ok("read_forced", s.read_forced(READ.0, READ.1, READ.2).await);
    check::near(
        "read_forced after normal",
        &m,
        &reference,
        FORCED_PA,
        FORCED_C,
    );
}

/// The FIFO settings: 25 Hz, so a second's frames (25) stay well under the
/// 72 the FIFO holds, and the watermark is passed within the second.
const FIFO: (Odr, OsrP, OsrT, IirFilter) = (Odr::Hz25, OsrP::X4, OsrT::X1, IirFilter::Coeff3);
const FIFO_HZ: f32 = 25.0;
const FIFO_WATERMARK: u8 = 20;
/// When the frames are first counted, and how long they're counted for.
const FIFO_SETTLE: Duration = Duration::from_millis(200);
const FIFO_FOR: Duration = Duration::from_secs(1);

/// `start_fifo` with a watermark: `fifo_count` grows at the ODR,
/// `fifo_status` shows the watermark once the count has passed it (and not
/// before), and `read_fifo` returns plausible frames, as many as counted,
/// leaving the FIFO empty. Then back to forced reads, which switch the FIFO
/// off.
pub async fn batches<M: Mode>(p: &mut Peripherals) {
    let mut buf = [0u8; 16];
    let mut s = ok("new", Sensor::<M>::new(bus(p, &mut buf), ADDR).await);
    let reference = ok("read_forced", s.read_forced(READ.0, READ.1, READ.2).await);
    check::plausible("reference", &reference);

    let mut fifo = FifoConfig::default();
    fifo.watermark = FIFO_WATERMARK;
    let (odr, osr_p, osr_t, iir) = FIFO;
    ok(
        "start_fifo",
        s.start_fifo(odr, osr_p, osr_t, iir, fifo).await,
    );
    let status = ok("fifo_status", s.fifo_status().await);
    defmt::info!("at the start: {}", status);
    defmt::assert!(
        !status.watermark && !status.full,
        "FIFO flags set at the start"
    );

    pause::<M>(FIFO_SETTLE).await;
    let first = ok("fifo_count", s.fifo_count().await);
    let start = Instant::now();
    pause::<M>(FIFO_FOR).await;
    let counted = ok("fifo_count", s.fifo_count().await);
    let elapsed = start.elapsed();
    defmt::info!("fifo_count: {=u8}, then {=u8}", first, counted);
    check::rate(
        "fifo_count",
        u32::from(counted - first),
        elapsed,
        FIFO_HZ,
        RATE_TOLERANCE,
    );
    defmt::assert!(
        counted >= FIFO_WATERMARK,
        "{=u8} frames, under the watermark",
        counted
    );

    let status = ok("fifo_status", s.fifo_status().await);
    defmt::info!("past the watermark: {}", status);
    defmt::assert!(
        status.watermark && !status.full,
        "expected the watermark flag alone"
    );

    let mut out = [Measurement::default(); FIFO_MAX_FRAMES];
    let n = ok("read_fifo", s.read_fifo(&mut out).await);
    defmt::info!(
        "read_fifo: {=usize} frames, {=u8} counted just before",
        n,
        counted
    );
    // A frame may land between the count and the read.
    defmt::assert!(
        (usize::from(counted)..=usize::from(counted) + 2).contains(&n),
        "read_fifo returned {=usize} frames, {=u8} counted",
        n,
        counted
    );
    for m in &out[..n] {
        check::bounded("frame", m);
    }
    check::near("first frame", &out[0], &reference, FORCED_PA, FORCED_C);
    check::near("last frame", &out[n - 1], &reference, FORCED_PA, FORCED_C);
    let left = ok("fifo_count", s.fifo_count().await);
    defmt::assert!(left <= 1, "{=u8} frames left after read_fifo", left);

    let m = ok("read_forced", s.read_forced(READ.0, READ.1, READ.2).await);
    check::near(
        "read_forced after FIFO",
        &m,
        &reference,
        FORCED_PA,
        FORCED_C,
    );
    pause::<M>(Duration::from_millis(200)).await;
    let left = ok("fifo_count", s.fifo_count().await);
    defmt::assert!(
        left == 0,
        "{=u8} frames after the FIFO was switched off",
        left
    );
}

/// A forced read through `s`, checked against `reference`.
async fn read_near<M: Mode>(what: &str, s: &mut Sensor<'_, M>, reference: &Measurement) {
    let m = ok(what, s.read_forced(READ.0, READ.1, READ.2).await);
    check::near(what, &m, reference, FORCED_PA, FORCED_C);
}

/// Reads after `sleep` (from normal mode), after `soft_reset` (from FIFO
/// mode), from a second driver built on the same chip, and from one built
/// on the bus `release` gave back.
pub async fn states<M: Mode>(p: &mut Peripherals) {
    let mut buf = [0u8; 16];
    let reference = {
        let mut s = ok("new", Sensor::<M>::new(bus(p, &mut buf), ADDR).await);
        let reference = ok("read_forced", s.read_forced(READ.0, READ.1, READ.2).await);
        check::plausible("reference", &reference);

        let (odr, osr_p, osr_t, iir) = NORMAL;
        ok("start_normal", s.start_normal(odr, osr_p, osr_t, iir).await);
        ok("sleep", s.sleep().await);
        read_near("read_forced after sleep", &mut s, &reference).await;

        let (odr, osr_p, osr_t, iir) = FIFO;
        let fifo = FifoConfig::default();
        ok(
            "start_fifo",
            s.start_fifo(odr, osr_p, osr_t, iir, fifo).await,
        );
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
