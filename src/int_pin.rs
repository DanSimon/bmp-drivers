//! Waits on a sensor's INT pin, with a timeout: the one step of the
//! interrupt-driven reads whose blocking and async bodies differ in kind
//! (polling the level vs. racing a level wait against a delay), so both are
//! hand-written here rather than generated.

use crate::Error;
use embedded_hal::delay::DelayNs;
use embedded_hal::digital::InputPin;

/// Waits until `pin` is at its active level (high if `active_high`). Checks
/// at once, then after each 1 ms wait, up to `timeout_ms` waits:
/// [`Error::Timeout`] once they run out, [`Error::Pin`] if the pin's HAL
/// returns an error.
pub(crate) fn wait_active<P: InputPin, D: DelayNs, E>(
    pin: &mut P,
    delay: &mut D,
    active_high: bool,
    timeout_ms: u32,
) -> Result<(), Error<E>> {
    let mut waited = 0;
    loop {
        let active = if active_high {
            pin.is_high()
        } else {
            pin.is_low()
        };
        if active.map_err(|_| Error::Pin)? {
            return Ok(());
        }
        if waited == timeout_ms {
            return Err(Error::Timeout);
        }
        delay.delay_ms(1);
        waited += 1;
    }
}

/// Waits until `pin` is at its active level (high if `active_high`), or
/// `timeout_ms` passes ([`Error::Timeout`]). [`Error::Pin`] if the pin's HAL
/// returns an error.
///
/// The pin wait and one `delay_ms(timeout_ms)` are polled together, the pin
/// first, so a pin that is already active wins even against a timeout that
/// is ready at once. Dropping the future drops both waits.
#[cfg(feature = "async")]
pub(crate) async fn wait_active_async<P, D, E>(
    pin: &mut P,
    delay: &mut D,
    active_high: bool,
    timeout_ms: u32,
) -> Result<(), Error<E>>
where
    P: embedded_hal_async::digital::Wait,
    D: embedded_hal_async::delay::DelayNs,
{
    use core::future::{Future, poll_fn};
    use core::pin::pin;
    use core::task::Poll;

    let mut wait = pin!(async {
        if active_high {
            pin.wait_for_high().await
        } else {
            pin.wait_for_low().await
        }
    });
    let mut timeout = pin!(delay.delay_ms(timeout_ms));
    poll_fn(|cx| {
        if let Poll::Ready(r) = wait.as_mut().poll(cx) {
            return Poll::Ready(r.map_err(|_| Error::Pin));
        }
        timeout.as_mut().poll(cx).map(|()| Err(Error::Timeout))
    })
    .await
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::convert::Infallible;
    use embedded_hal::digital::ErrorType;
    use std::vec::Vec;

    /// A pin that reads the scripted levels in turn (the last repeats), and
    /// a delay that counts its milliseconds.
    struct Levels(Vec<bool>, usize);
    struct Ms(u32);

    impl ErrorType for Levels {
        type Error = Infallible;
    }
    impl InputPin for Levels {
        fn is_high(&mut self) -> Result<bool, Infallible> {
            let level = self.0[self.1.min(self.0.len() - 1)];
            self.1 += 1;
            Ok(level)
        }
        fn is_low(&mut self) -> Result<bool, Infallible> {
            self.is_high().map(|h| !h)
        }
    }
    impl DelayNs for Ms {
        fn delay_ns(&mut self, ns: u32) {
            assert_eq!(ns % 1_000_000, 0);
            self.0 += ns / 1_000_000;
        }
    }

    #[test]
    fn blocking_checks_at_once_then_each_ms() {
        let (mut pin, mut d) = (Levels(vec![false, false, true], 0), Ms(0));
        assert_eq!(wait_active::<_, _, ()>(&mut pin, &mut d, true, 5), Ok(()));
        assert_eq!((pin.1, d.0), (3, 2));
    }

    #[test]
    fn blocking_active_low() {
        let (mut pin, mut d) = (Levels(vec![true, false], 0), Ms(0));
        assert_eq!(wait_active::<_, _, ()>(&mut pin, &mut d, false, 5), Ok(()));
        assert_eq!((pin.1, d.0), (2, 1));
    }

    #[test]
    fn blocking_times_out_after_timeout_ms_waits() {
        let (mut pin, mut d) = (Levels(vec![false], 0), Ms(0));
        let r = wait_active::<_, _, ()>(&mut pin, &mut d, true, 3);
        assert_eq!(r, Err(Error::Timeout));
        assert_eq!((pin.1, d.0), (4, 3));
        // Zero: one check, no wait.
        let (mut pin, mut d) = (Levels(vec![false], 0), Ms(0));
        let r = wait_active::<_, _, ()>(&mut pin, &mut d, true, 0);
        assert_eq!(r, Err(Error::Timeout));
        assert_eq!((pin.1, d.0), (1, 0));
    }

    /// An async pin whose level wait is ready or never resolves, or fails,
    /// and an async delay that logs whether it was polled.
    #[cfg(feature = "async")]
    mod asynch {
        use super::super::*;
        use core::future::{Future, pending};
        use core::task::{Context, Poll, Waker};
        use embedded_hal::digital::ErrorType;

        #[derive(Debug)]
        struct PinError;
        impl embedded_hal::digital::Error for PinError {
            fn kind(&self) -> embedded_hal::digital::ErrorKind {
                embedded_hal::digital::ErrorKind::Other
            }
        }

        /// `Some(high)`: the pin sits at that level; `None`: every call fails.
        struct Pin(Option<bool>);
        impl ErrorType for Pin {
            type Error = PinError;
        }
        impl Pin {
            async fn level(&mut self, want: bool) -> Result<(), PinError> {
                match self.0 {
                    None => Err(PinError),
                    Some(l) if l == want => Ok(()),
                    Some(_) => pending().await,
                }
            }
        }
        impl embedded_hal_async::digital::Wait for Pin {
            async fn wait_for_high(&mut self) -> Result<(), PinError> {
                self.level(true).await
            }
            async fn wait_for_low(&mut self) -> Result<(), PinError> {
                self.level(false).await
            }
            async fn wait_for_rising_edge(&mut self) -> Result<(), PinError> {
                unimplemented!()
            }
            async fn wait_for_falling_edge(&mut self) -> Result<(), PinError> {
                unimplemented!()
            }
            async fn wait_for_any_edge(&mut self) -> Result<(), PinError> {
                unimplemented!()
            }
        }

        /// Ready at once; records the last wait it was polled for.
        struct Delay(Option<u32>);
        impl embedded_hal_async::delay::DelayNs for Delay {
            async fn delay_ns(&mut self, ns: u32) {
                self.0 = Some(ns / 1_000_000);
            }
        }

        fn run<F: Future>(fut: F) -> F::Output {
            let mut fut = core::pin::pin!(fut);
            match fut.as_mut().poll(&mut Context::from_waker(Waker::noop())) {
                Poll::Ready(out) => out,
                Poll::Pending => panic!("pending"),
            }
        }

        #[test]
        fn active_pin_wins_without_polling_the_delay() {
            let mut d = Delay(None);
            let r = run(wait_active_async::<_, _, ()>(
                &mut Pin(Some(true)),
                &mut d,
                true,
                9,
            ));
            assert_eq!((r, d.0), (Ok(()), None));
            let r = run(wait_active_async::<_, _, ()>(
                &mut Pin(Some(false)),
                &mut d,
                false,
                9,
            ));
            assert_eq!((r, d.0), (Ok(()), None));
        }

        #[test]
        fn inactive_pin_times_out_after_one_delay() {
            let mut d = Delay(None);
            let r = run(wait_active_async::<_, _, ()>(
                &mut Pin(Some(false)),
                &mut d,
                true,
                9,
            ));
            assert_eq!((r, d.0), (Err(Error::Timeout), Some(9)));
        }

        #[test]
        fn pin_error_is_error_pin() {
            let mut d = Delay(None);
            let r = run(wait_active_async::<_, _, ()>(
                &mut Pin(None),
                &mut d,
                true,
                9,
            ));
            assert_eq!(r, Err(Error::Pin));
        }
    }
}
