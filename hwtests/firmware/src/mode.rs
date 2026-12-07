//! Blocking or async, as a type parameter: each model's `Sensor<M>` calls the
//! driver's blocking methods or its `_async` ones by `M`, so a comprehensive
//! area's checks are written once and run in both modes (`area!`).

use embassy_time::{Duration, Timer};

/// Which of the driver's two APIs a case drives.
pub trait Mode {
    /// Whether a case calls the blocking methods (`read_forced`) rather than
    /// the async ones (`read_forced_async`).
    const BLOCKING: bool;
}

/// The blocking API: its waits spin in `DelayNs`.
pub enum Blocking {}

impl Mode for Blocking {
    const BLOCKING: bool = true;
}

/// The async API, on embedded-test's embassy executor.
pub enum Async {}

impl Mode for Async {
    const BLOCKING: bool = false;
}

/// Wait `d` as the mode would: spinning, or on the executor's timer.
pub async fn pause<M: Mode>(d: Duration) {
    if M::BLOCKING {
        embassy_time::block_for(d);
    } else {
        Timer::after(d).await;
    }
}

/// Evaluates `$blocking` when the mode `$m` is blocking, else awaits `$async`.
macro_rules! either {
    ($m:ty, $blocking:expr, $async:expr) => {
        if <$m as $crate::mode::Mode>::BLOCKING {
            $blocking
        } else {
            $async.await
        }
    };
}
pub(crate) use either;

/// Defines an area's cases (`<model>::<area>::<case>_blocking` and `…_async`),
/// each running `$body::<Mode>(&mut peripherals)` from a fresh start of the
/// board.
macro_rules! area {
    ($(#[$doc:meta])* $area:ident: $blocking:ident, $async:ident => $($body:ident)::+) => {
        $(#[$doc])*
        #[embedded_test::tests]
        mod $area {
            use embassy_nrf::Peripherals;

            #[init]
            fn init() -> Peripherals {
                crate::board::init()
            }

            #[test]
            async fn $blocking(mut p: Peripherals) {
                $($body)::+::<crate::mode::Blocking>(&mut p).await
            }

            #[test]
            async fn $async(mut p: Peripherals) {
                $($body)::+::<crate::mode::Async>(&mut p).await
            }
        }
    };
}
pub(crate) use area;
