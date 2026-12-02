//! Checks the cases share: a driver result that must be `Ok`, a plausible
//! reading, readings that agree, the spread of a series of readings, a call's
//! duration and a sample rate. Each logs what it saw before asserting, since
//! embedded-test reports only a panic's location.

use bmp_drivers::Measurement;
use bmp_drivers::generic::{GetMeasurement, GetMeasurementAsync, SampleSettings};
use embassy_time::{Duration, Instant};

/// An indoor bench's temperature, °C.
pub const TEMP_C: (f32, f32) = (5.0, 45.0);

/// Station pressure on a bench anywhere from sea level to about 2500 m, in
/// any weather, Pa.
pub const PRESSURE_PA: (f32, f32) = (70_000.0, 108_000.0);

/// How many readings a stability case takes, and how long they may take.
pub const STABLE_READS: usize = 16;
pub const STABLE_WITHIN: Duration = Duration::from_secs(1);

/// The largest spread a series of [`STABLE_READS`] at the smoke settings may
/// have. The noisiest of them is the BMP180's standard mode, 0.05 hPa RMS
/// (its datasheet's oversampling table); 16 readings span about 4 σ, so 60 Pa
/// leaves room for the bench's own pressure changes (a door, air
/// conditioning).
pub const STABLE_SPREAD_PA: f32 = 60.0;
/// The temperature over the same second: the resolution of the coarsest
/// sensor (BMP180, 0.1 °C) plus self-heating while it's read back to back.
pub const STABLE_SPREAD_C: f32 = 0.5;

/// The value of a driver call that must succeed, or a failure naming `what`
/// and the error.
pub fn ok<T, E: defmt::Format>(what: &str, result: Result<T, E>) -> T {
    match result {
        Ok(value) => value,
        Err(e) => defmt::panic!("{=str} failed: {}", what, e),
    }
}

/// Check a reading is one a bench could give, after logging it.
pub fn plausible(what: &str, m: &Measurement) {
    defmt::info!("{=str}: {}", what, m);
    bounded(what, m);
}

/// [`plausible`] without the log line, for a long series; a failure still
/// names the value.
pub fn bounded(what: &str, m: &Measurement) {
    defmt::assert!(
        (TEMP_C.0..=TEMP_C.1).contains(&m.temperature),
        "{=str}: temperature {=f32} °C outside {=f32}..{=f32}",
        what,
        m.temperature,
        TEMP_C.0,
        TEMP_C.1
    );
    defmt::assert!(
        (PRESSURE_PA.0..=PRESSURE_PA.1).contains(&m.pressure),
        "{=str}: pressure {=f32} Pa outside {=f32}..{=f32}",
        what,
        m.pressure,
        PRESSURE_PA.0,
        PRESSURE_PA.1
    );
}

/// The range of a series of readings, and how long it took.
pub struct Spread {
    start: Instant,
    count: usize,
    pressure: (f32, f32),
    temperature: (f32, f32),
}

impl Spread {
    /// An empty series, starting now.
    pub fn new() -> Self {
        Self {
            start: Instant::now(),
            count: 0,
            pressure: (f32::MAX, f32::MIN),
            temperature: (f32::MAX, f32::MIN),
        }
    }

    /// Add a reading, which must itself be plausible.
    pub fn add(&mut self, what: &str, m: &Measurement) {
        plausible(what, m);
        self.count += 1;
        self.pressure = (
            self.pressure.0.min(m.pressure),
            self.pressure.1.max(m.pressure),
        );
        self.temperature = (
            self.temperature.0.min(m.temperature),
            self.temperature.1.max(m.temperature),
        );
    }

    /// Check the series took no longer than `within`, and stayed within
    /// `max_pa` and `max_c`.
    pub fn check(&self, what: &str, within: Duration, max_pa: f32, max_c: f32) {
        let elapsed = self.start.elapsed();
        let pa = self.pressure.1 - self.pressure.0;
        let c = self.temperature.1 - self.temperature.0;
        defmt::info!(
            "{=str}: {=usize} readings in {=u64} ms, spread {=f32} Pa, {=f32} °C",
            what,
            self.count,
            elapsed.as_millis(),
            pa,
            c
        );
        defmt::assert!(elapsed <= within, "{=str}: readings too slow", what);
        defmt::assert!(pa < max_pa, "{=str}: pressure spread {=f32} Pa", what, pa);
        defmt::assert!(c < max_c, "{=str}: temperature spread {=f32} °C", what, c);
    }
}

/// Check a plausible reading is within `pa` and `c` of `reference`, after
/// logging it and the difference.
pub fn near(what: &str, m: &Measurement, reference: &Measurement, pa: f32, c: f32) {
    let dp = m.pressure - reference.pressure;
    let dc = m.temperature - reference.temperature;
    defmt::info!(
        "{=str}: {}, {=f32} Pa / {=f32} °C from the reference",
        what,
        m,
        dp,
        dc
    );
    bounded(what, m);
    defmt::assert!(
        dp.abs() <= pa,
        "{=str}: pressure {=f32} Pa from the reference (allowed ±{=f32})",
        what,
        dp,
        pa
    );
    defmt::assert!(
        dc.abs() <= c,
        "{=str}: temperature {=f32} °C from the reference (allowed ±{=f32})",
        what,
        dc,
        c
    );
}

/// Check a call took `lo_ms..=hi_ms`, after logging how long.
pub fn took(what: &str, elapsed: Duration, lo_ms: u64, hi_ms: u64) {
    let ms = elapsed.as_micros() as f32 / 1000.0;
    defmt::info!(
        "{=str}: {=f32} ms (allowed {=u64}..{=u64})",
        what,
        ms,
        lo_ms,
        hi_ms
    );
    defmt::assert!(
        (lo_ms * 1000..=hi_ms * 1000).contains(&elapsed.as_micros()),
        "{=str}: took {=f32} ms, outside {=u64}..{=u64}",
        what,
        ms,
        lo_ms,
        hi_ms
    );
}

/// Check `count` events over `elapsed` came at `hz` within the fraction
/// `tolerance` (plus one event, for where the window cuts the series), after
/// logging the rate.
pub fn rate(what: &str, count: u32, elapsed: Duration, hz: f32, tolerance: f32) {
    let secs = elapsed.as_micros() as f32 / 1e6;
    let expected = hz * secs;
    let slack = expected * tolerance + 1.0;
    defmt::info!(
        "{=str}: {=u32} in {=f32} s, {=f32} Hz (expected {=f32} ± {=f32})",
        what,
        count,
        secs,
        count as f32 / secs,
        expected,
        slack
    );
    defmt::assert!(
        (count as f32 - expected).abs() <= slack,
        "{=str}: {=u32} in {=f32} s, expected {=f32} ± {=f32}",
        what,
        count,
        secs,
        expected,
        slack
    );
}

/// A reading through the blocking model-agnostic trait, as application code
/// generic over the sensor would take it.
pub fn measure<S: GetMeasurement>(
    sensor: &mut S,
    settings: SampleSettings,
) -> Result<Measurement, S::Error> {
    sensor.get_measurement(settings)
}

/// A reading through the async model-agnostic trait, as application code
/// generic over the sensor would take it.
pub async fn measure_async<S: GetMeasurementAsync>(
    sensor: &mut S,
    settings: SampleSettings,
) -> Result<Measurement, S::Error> {
    sensor.get_measurement_async(settings).await
}
