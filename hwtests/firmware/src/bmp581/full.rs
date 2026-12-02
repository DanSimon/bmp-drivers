//! The BMP581's comprehensive areas, each written once over the mode `M`
//! (`bmp581.rs` runs each blocking and async).

use super::Sensor;
use crate::board::bmp581::{ADDR, bus};
use crate::check::{self, ok};
use crate::mode::{Mode, pause};
use bmp_drivers::Measurement;
use bmp_drivers::bmp581::{
    FIFO_MAX_FRAMES, FifoConfig, IirFilter, Odr, OorCountLimit, OsrP, OsrT, OutOfRange,
};
use bmp_drivers::generic::SampleSettings;
use embassy_nrf::Peripherals;
use embassy_time::{Duration, Instant};

const OSR_P: [OsrP; 8] = [
    OsrP::X1,
    OsrP::X2,
    OsrP::X4,
    OsrP::X8,
    OsrP::X16,
    OsrP::X32,
    OsrP::X64,
    OsrP::X128,
];
const OSR_T: [OsrT; 8] = [
    OsrT::X1,
    OsrT::X2,
    OsrT::X4,
    OsrT::X8,
    OsrT::X16,
    OsrT::X32,
    OsrT::X64,
    OsrT::X128,
];

/// The driver's ultra-high-resolution preset (pressure ×128, temperature
/// ×8), which every other setting is compared with.
const BEST: (OsrP, OsrT) = (OsrP::X128, OsrT::X8);

/// How far a reading at any oversampling may be from one at [`BEST`]: the
/// noisiest setting is about 0.78 Pa RMS (×1, datasheet table "pressure
/// noise"), and 30 Pa leaves room for the bench's own drift over the case
/// and for an offset between settings like the BMP390's.
const FORCED_PA: f32 = 30.0;
/// The temperature: self-heating over the case's back-to-back conversions,
/// and the room.
const FORCED_C: f32 = 0.5;

/// The driver's forced waits (its `# Timing`: the typical conversion times
/// summed, plus 5 %, rounded up): 107 ms at ×128 / ×128, 3 ms at ×1 / ×1.
const SLOWEST_MS: u64 = 107;
const FASTEST_MS: u64 = 3;
/// What a forced read may take beyond its wait: 3 ms standby when it writes
/// the configuration, up to 10 data-ready checks 1 ms apart, and the bus
/// time of the writes, the checks and the data read.
const FORCED_EXTRA_MS: u64 = 20;

/// The smoke settings, for reads around a mode change.
const READ: (OsrP, OsrT) = (OsrP::X4, OsrT::X1);

/// Every oversampling pair reads within tolerance of the best one; the same
/// settings again (the cached path) read the same; a change from the
/// slowest settings to the fastest takes effect (were the chip still on the
/// slowest, the fast read's data-ready checks would end before its
/// conversion did, in `Timeout`).
pub async fn every_osr<M: Mode>(p: &mut Peripherals) {
    let mut buf = [0u8; 16];
    let mut s = ok("new", Sensor::<M>::new(bus(p, &mut buf), ADDR).await);
    let reference = ok("read_forced", s.read_forced(BEST.0, BEST.1).await);
    check::plausible("reference", &reference);
    for osr_p in OSR_P {
        for osr_t in OSR_T {
            defmt::info!("{} / {}", osr_p, osr_t);
            let m = ok("read_forced", s.read_forced(osr_p, osr_t).await);
            check::near("read_forced", &m, &reference, FORCED_PA, FORCED_C);
        }
    }

    let (lo_p, lo_t) = (OsrP::X1, OsrT::X1);
    let (hi_p, hi_t) = (OsrP::X128, OsrT::X128);
    for (osr_p, osr_t, wait) in [
        (hi_p, hi_t, SLOWEST_MS),
        (hi_p, hi_t, SLOWEST_MS),
        (lo_p, lo_t, FASTEST_MS),
        (lo_p, lo_t, FASTEST_MS),
        (hi_p, hi_t, SLOWEST_MS),
    ] {
        defmt::info!("{} / {}", osr_p, osr_t);
        let start = Instant::now();
        let m = ok("read_forced", s.read_forced(osr_p, osr_t).await);
        check::took("read_forced", start.elapsed(), wait, wait + FORCED_EXTRA_MS);
        check::near("read_forced", &m, &reference, FORCED_PA, FORCED_C);
    }
}

/// Each preset's wait, from `generic::SampleSettings`'s table.
const PRESETS: [(SampleSettings, u64); 4] = [
    (SampleSettings::Fast, 3),
    (SampleSettings::Balanced, 5),
    (SampleSettings::HighRes, 12),
    (SampleSettings::UltraHighRes, 87),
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
    for osr_t in [OsrT::X1, OsrT::X128] {
        let full = ok("read_forced", s.read_forced(OsrP::X4, osr_t).await);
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
        let after = ok("read_forced", s.read_forced(OsrP::X4, osr_t).await);
        check::near("read_forced after", &after, &full, FORCED_PA, FORCED_C);
    }
}

/// The normal-mode settings: 50 Hz with the pressure IIR filter on.
const NORMAL: (Odr, OsrP, OsrT, IirFilter, IirFilter) = (
    Odr::Hz50,
    OsrP::X4,
    OsrT::X1,
    IirFilter::Coeff3,
    IirFilter::Off,
);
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
    let reference = ok("read_forced", s.read_forced(READ.0, READ.1).await);
    check::plausible("reference", &reference);
    let (odr, osr_p, osr_t, iir_p, iir_t) = NORMAL;
    ok(
        "start_normal",
        s.start_normal(odr, osr_p, osr_t, iir_p, iir_t).await,
    );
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

    let m = ok("read_forced", s.read_forced(READ.0, READ.1).await);
    check::near(
        "read_forced after normal",
        &m,
        &reference,
        FORCED_PA,
        FORCED_C,
    );
}

/// The FIFO settings: 10 Hz, so the frames counted (about 12) stay under
/// the 16 the FIFO holds, and the watermark is passed within the count.
const FIFO: (Odr, OsrP, OsrT, IirFilter, IirFilter) = (
    Odr::Hz10,
    OsrP::X4,
    OsrT::X1,
    IirFilter::Coeff3,
    IirFilter::Off,
);
const FIFO_HZ: f32 = 10.0;
const FIFO_WATERMARK: u8 = 10;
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
    let reference = ok("read_forced", s.read_forced(READ.0, READ.1).await);
    check::plausible("reference", &reference);

    let mut fifo = FifoConfig::default();
    fifo.watermark = FIFO_WATERMARK;
    let (odr, osr_p, osr_t, iir_p, iir_t) = FIFO;
    ok(
        "start_fifo",
        s.start_fifo(odr, osr_p, osr_t, iir_p, iir_t, fifo).await,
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
        (usize::from(counted)..=usize::from(counted) + 1).contains(&n),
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

    let m = ok("read_forced", s.read_forced(READ.0, READ.1).await);
    check::near(
        "read_forced after FIFO",
        &m,
        &reference,
        FORCED_PA,
        FORCED_C,
    );
}

/// The window that must not be flagged: the reference pressure ± 200 Pa,
/// far wider than the noise and the bench's drift over a second.
const OOR_INSIDE_PA: u8 = 200;
/// The window that must be: 1000 Pa above the reference, ± 100 Pa.
const OOR_OUTSIDE_OFFSET_PA: u32 = 1000;
const OOR_OUTSIDE_PA: u8 = 100;
/// Normal mode at 10 Hz for a second: ten samples against the window.
const OOR_NORMAL: (Odr, OsrP, OsrT) = (Odr::Hz10, OsrP::X4, OsrT::X1);
const OOR_FOR: Duration = Duration::from_secs(1);

/// Sample in normal mode for a second with the window `oor` written by the
/// start call, and return what `out_of_range` says.
async fn flagged<M: Mode>(s: &mut Sensor<'_, M>, oor: Option<OutOfRange>) -> bool {
    s.set_out_of_range(oor);
    let (odr, osr_p, osr_t) = OOR_NORMAL;
    let off = IirFilter::Off;
    ok(
        "start_normal",
        s.start_normal(odr, osr_p, osr_t, off, off).await,
    );
    pause::<M>(OOR_FOR).await;
    let flagged = ok("out_of_range", s.out_of_range().await);
    defmt::info!("{}: out_of_range {=bool}", oor, flagged);
    flagged
}

/// Out-of-range detection in normal mode: a window around the current
/// pressure isn't flagged, one that excludes it is, and with no window
/// nothing is.
pub async fn window<M: Mode>(p: &mut Peripherals) {
    let mut buf = [0u8; 16];
    let mut s = ok("new", Sensor::<M>::new(bus(p, &mut buf), ADDR).await);
    let reference = ok("read_forced", s.read_forced(READ.0, READ.1).await);
    check::plausible("reference", &reference);
    let pa = reference.pressure as u32;
    let count = OorCountLimit::X1;

    let inside = OutOfRange::new(pa, OOR_INSIDE_PA, count);
    defmt::assert!(!flagged(&mut s, inside).await, "flagged inside the window");

    let outside = OutOfRange::new(pa + OOR_OUTSIDE_OFFSET_PA, OOR_OUTSIDE_PA, count);
    defmt::assert!(
        flagged(&mut s, outside).await,
        "not flagged outside the window"
    );

    defmt::assert!(!flagged(&mut s, None).await, "flagged with no window");
}

/// A forced read through `s`, checked against `reference`.
async fn read_near<M: Mode>(what: &str, s: &mut Sensor<'_, M>, reference: &Measurement) {
    let m = ok(what, s.read_forced(READ.0, READ.1).await);
    check::near(what, &m, reference, FORCED_PA, FORCED_C);
}

/// Reads after `sleep` (from normal mode), after `soft_reset` (from FIFO
/// mode), after `deep_standby` (the read wakes it), after `deep_standby`
/// and a `soft_reset`, from a second driver built on the same chip, and
/// from one built on the bus `release` gave back.
pub async fn states<M: Mode>(p: &mut Peripherals) {
    let mut buf = [0u8; 16];
    let reference = {
        let mut s = ok("new", Sensor::<M>::new(bus(p, &mut buf), ADDR).await);
        let reference = ok("read_forced", s.read_forced(READ.0, READ.1).await);
        check::plausible("reference", &reference);

        let (odr, osr_p, osr_t, iir_p, iir_t) = NORMAL;
        ok(
            "start_normal",
            s.start_normal(odr, osr_p, osr_t, iir_p, iir_t).await,
        );
        ok("sleep", s.sleep().await);
        read_near("read_forced after sleep", &mut s, &reference).await;

        let (odr, osr_p, osr_t, iir_p, iir_t) = FIFO;
        let fifo = FifoConfig::default();
        ok(
            "start_fifo",
            s.start_fifo(odr, osr_p, osr_t, iir_p, iir_t, fifo).await,
        );
        ok("soft_reset", s.soft_reset().await);
        read_near("read_forced after soft_reset", &mut s, &reference).await;

        ok("deep_standby", s.deep_standby().await);
        read_near("read_forced after deep_standby", &mut s, &reference).await;

        ok("deep_standby", s.deep_standby().await);
        ok("soft_reset", s.soft_reset().await);
        read_near(
            "read_forced after deep_standby and soft_reset",
            &mut s,
            &reference,
        )
        .await;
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
