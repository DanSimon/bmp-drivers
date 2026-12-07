//! Recording I2C bus, SPI device, delay and INT pin shared by the driver
//! sequence tests: all four write into one ordered event log, so a trace
//! shows bus traffic, waits and pin checks in the order the driver did them,
//! for the blocking and the async traits alike.

use std::cell::{Cell, RefCell};
use std::collections::{HashMap, VecDeque};
use std::rc::Rc;

use embedded_hal::digital;
use embedded_hal::i2c::{self, Operation};
use embedded_hal::spi;

#[cfg(feature = "async")]
use bmp_drivers::bus::InterfaceAsync;
use bmp_drivers::bus::{I2cInterface, Interface, SpiInterface};

/// One thing the driver did, in the order it did it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Event {
    /// I2C `write(addr, [reg, data…])`.
    Write { reg: u8, data: Vec<u8> },
    /// I2C `write_read(addr, [reg], buf)` with `buf.len() == len`.
    Read { reg: u8, len: usize },
    /// One SPI transaction, raw: the bytes written (`tx`), then the number of
    /// bytes read (`rx`, 0 for a write-only transaction).
    Spi { tx: Vec<u8>, rx: usize },
    /// A `DelayNs` call, normalized to nanoseconds.
    Delay { ns: u64 },
    /// A blocking pin check: `is_high` (`high`) or `is_low`.
    PinRead { high: bool },
    /// An async pin wait: `wait_for_high` (`high`) or `wait_for_low`.
    #[cfg_attr(not(feature = "async"), allow(dead_code))]
    PinWait { high: bool },
}

/// The transport the expected events in this test are framed for.
#[derive(Clone, Copy, Debug)]
pub enum Wire {
    I2c,
    /// SPI, for a chip that sends `dummy` bytes before read data.
    Spi {
        dummy: usize,
    },
}

thread_local! {
    /// Set by each generated test before it runs (libtest runs every test on
    /// its own thread); I2C unless a test says otherwise.
    static WIRE: Cell<Wire> = const { Cell::new(Wire::I2c) };
}

/// Sets the framing [`read`] and [`write`] use for the rest of this test.
pub fn set_wire(wire: Wire) {
    WIRE.with(|w| w.set(wire));
}

/// Returns whether this test's expected events are SPI-framed.
pub fn on_spi() -> bool {
    matches!(WIRE.with(Cell::get), Wire::Spi { .. })
}

/// Returns the expected write of `data` to `reg`: I2C `write(addr, [reg,
/// data…])`, or one SPI transaction sending `reg` with bit 7 (the read bit)
/// clear, then `data`.
pub fn write(reg: u8, data: &[u8]) -> Event {
    match WIRE.with(Cell::get) {
        Wire::I2c => Event::Write {
            reg,
            data: data.to_vec(),
        },
        Wire::Spi { .. } => {
            let mut tx = vec![reg & 0x7F];
            tx.extend_from_slice(data);
            Event::Spi { tx, rx: 0 }
        }
    }
}

/// Returns the expected read of `len` bytes from `reg`: I2C
/// `write_read(addr, [reg], buf)`, or one SPI transaction sending `reg` with
/// bit 7 set and the chip's dummy bytes, then reading `len` bytes.
pub fn read(reg: u8, len: usize) -> Event {
    match WIRE.with(Cell::get) {
        Wire::I2c => Event::Read { reg, len },
        Wire::Spi { dummy } => {
            let mut tx = vec![reg | 0x80];
            tx.resize(1 + dummy, 0x00);
            Event::Spi { tx, rx: len }
        }
    }
}

/// Returns the expected SPI transaction, raw: write `tx`, then read `rx`
/// bytes.
/// The `new_spi_wire` tests write their bytes with this rather than [`read`]
/// and [`write`]: those helpers frame SPI the same way the driver's
/// interface does, so a framing mistake shared by both would pass unseen.
pub fn spi(tx: &[u8], rx: usize) -> Event {
    Event::Spi {
        tx: tx.to_vec(),
        rx,
    }
}

/// The error every mock transport returns, once [`Mock::fail`] is called. It
/// is both an I2C and an SPI error, so a test sees `Error<MockError>` on
/// either transport.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MockError;

impl i2c::Error for MockError {
    fn kind(&self) -> i2c::ErrorKind {
        i2c::ErrorKind::Other
    }
}

impl spi::Error for MockError {
    fn kind(&self) -> spi::ErrorKind {
        spi::ErrorKind::Other
    }
}

impl digital::Error for MockError {
    fn kind(&self) -> digital::ErrorKind {
        digital::ErrorKind::Other
    }
}

/// Returns the expected `delay_ms(ms)`.
pub fn delay_ms(ms: u32) -> Event {
    Event::Delay {
        ns: u64::from(ms) * 1_000_000,
    }
}

/// Bus, delay and pin state shared between the test's [`Mock`] handle and
/// the [`MockI2c`] / [`MockSpi`] / [`MockDelay`] the driver owns and the
/// [`MockPin`] it borrows.
struct State {
    addr: u8,
    log: Vec<Event>,
    scripts: HashMap<u8, VecDeque<Vec<u8>>>,
    /// Every bus transaction fails, logging nothing.
    fail: bool,
    /// The pin's electrical levels (`true` = high), one per check; the last
    /// one repeats.
    pin: VecDeque<bool>,
    /// Every pin call fails, logging nothing.
    pin_fail: bool,
}

impl State {
    /// Pops the next scripted response for a read of `len` bytes from `reg`
    /// (the last one repeats). `what` names the read in panic messages.
    fn respond(&mut self, reg: u8, what: u8, len: usize) -> Vec<u8> {
        let queue = self
            .scripts
            .get_mut(&reg)
            .unwrap_or_else(|| panic!("read of unscripted register {what:#04x}"));
        let resp = if queue.len() > 1 {
            queue.pop_front().unwrap()
        } else {
            queue[0].clone()
        };
        assert_eq!(
            resp.len(),
            len,
            "read of {what:#04x}: {len} bytes requested, {} scripted",
            resp.len()
        );
        resp
    }
}

/// The test's handle on the mock: scripts register reads and drains the log
/// after the driver has taken ownership of the bus and delay.
#[derive(Clone)]
pub struct Mock(Rc<RefCell<State>>);

impl Mock {
    /// Returns a mock that accepts traffic for `addr` only.
    pub fn new(addr: u8) -> Self {
        Self(Rc::new(RefCell::new(State {
            addr,
            log: Vec::new(),
            scripts: HashMap::new(),
            fail: false,
            pin: VecDeque::new(),
            pin_fail: false,
        })))
    }

    /// Returns the INT pin to hand to the driver's interrupt reads.
    pub fn pin(&self) -> MockPin {
        MockPin(self.clone())
    }

    /// Replaces the pin's levels (`true` = high): each blocking check takes
    /// one, the last one repeating; an async level wait takes them up to the
    /// first at the wanted level.
    pub fn script_pin(&self, levels: impl IntoIterator<Item = bool>) {
        let levels: VecDeque<bool> = levels.into_iter().collect();
        assert!(!levels.is_empty(), "script_pin: no levels");
        self.0.borrow_mut().pin = levels;
    }

    /// Makes every later pin call fail with [`MockError`], logging nothing.
    pub fn fail_pin(&self) {
        self.0.borrow_mut().pin_fail = true;
    }

    /// Returns the I2C bus to hand to the driver.
    pub fn i2c(&self) -> MockI2c {
        MockI2c(self.clone())
    }

    /// Returns the SPI device to hand to the driver (the address is unused).
    pub fn spi(&self) -> MockSpi {
        MockSpi(self.clone())
    }

    /// Makes every later bus transaction fail with [`MockError`], logging
    /// nothing.
    pub fn fail(&self) {
        self.0.borrow_mut().fail = true;
    }

    /// Returns the delay provider to hand to the driver.
    pub fn delay(&self) -> MockDelay {
        MockDelay(self.clone())
    }

    /// Replaces the responses for reads of `reg`: each read pops one, and the
    /// last one repeats. Over SPI `reg` is matched on its low 7 bits.
    pub fn script<R: AsRef<[u8]>>(&self, reg: u8, responses: impl IntoIterator<Item = R>) {
        let queue: VecDeque<Vec<u8>> = responses.into_iter().map(|r| r.as_ref().to_vec()).collect();
        assert!(!queue.is_empty(), "script({reg:#04x}): no responses");
        self.0.borrow_mut().scripts.insert(reg, queue);
    }

    /// Returns the events logged so far and clears the log.
    pub fn take(&self) -> Vec<Event> {
        std::mem::take(&mut self.0.borrow_mut().log)
    }

    /// Logs a delay of `ns` nanoseconds.
    fn delay_event(&self, ns: u64) {
        self.0.borrow_mut().log.push(Event::Delay { ns });
    }

    /// Logs and answers one I2C transaction, for the blocking and the async
    /// trait alike.
    fn i2c_transaction(&self, addr: u8, ops: &mut [Operation<'_>]) -> Result<(), MockError> {
        let mut st = self.0.borrow_mut();
        if st.fail {
            return Err(MockError);
        }
        assert_eq!(
            addr, st.addr,
            "I2C transaction to {addr:#04x}, expected {:#04x}",
            st.addr
        );
        match ops {
            [Operation::Write(bytes)] => {
                let [reg, data @ ..] = bytes else {
                    panic!("empty I2C write");
                };
                assert!(!data.is_empty(), "write to {reg:#04x} with no data");
                st.log.push(Event::Write {
                    reg: *reg,
                    data: data.to_vec(),
                });
            }
            [Operation::Write([reg]), Operation::Read(buf)] => {
                let reg = *reg;
                st.log.push(Event::Read {
                    reg,
                    len: buf.len(),
                });
                let resp = st.respond(reg, reg, buf.len());
                buf.copy_from_slice(&resp);
            }
            other => panic!("unsupported I2C transaction shape: {other:?}"),
        }
        Ok(())
    }

    /// Logs and answers one SPI transaction, for the blocking and the async
    /// trait alike. It accepts the two shapes a register access takes: a
    /// header written then data read, or a control byte and one value written.
    fn spi_transaction(&self, ops: &mut [spi::Operation<'_, u8>]) -> Result<(), MockError> {
        let mut st = self.0.borrow_mut();
        if st.fail {
            return Err(MockError);
        }
        match ops {
            [spi::Operation::Write(header), spi::Operation::Read(buf)] => {
                assert!(!header.is_empty(), "SPI read with no control byte");
                st.log.push(spi(header, buf.len()));
                let addr = header[0] & 0x7F;
                let keys: Vec<u8> = st
                    .scripts
                    .keys()
                    .copied()
                    .filter(|k| k & 0x7F == addr)
                    .collect();
                let key = match keys[..] {
                    [] => addr,
                    [k] => k,
                    _ => panic!("scripts {keys:#04x?} share SPI address {addr:#04x}"),
                };
                let resp = st.respond(key, header[0], buf.len());
                buf.copy_from_slice(&resp);
            }
            [spi::Operation::Write(bytes @ [_, _])] => {
                st.log.push(spi(bytes, 0));
            }
            other => panic!("unsupported SPI transaction shape: {other:?}"),
        }
        Ok(())
    }
}

/// The I2C bus half of the mock.
pub struct MockI2c(Mock);

impl i2c::ErrorType for MockI2c {
    type Error = MockError;
}

impl i2c::I2c for MockI2c {
    fn transaction(&mut self, addr: u8, ops: &mut [Operation<'_>]) -> Result<(), MockError> {
        self.0.i2c_transaction(addr, ops)
    }
}

#[cfg(feature = "async")]
impl embedded_hal_async::i2c::I2c for MockI2c {
    async fn transaction(&mut self, addr: u8, ops: &mut [Operation<'_>]) -> Result<(), MockError> {
        self.0.i2c_transaction(addr, ops)
    }
}

/// The SPI device half of the mock (chip select is implied by each
/// transaction).
pub struct MockSpi(Mock);

impl spi::ErrorType for MockSpi {
    type Error = MockError;
}

impl spi::SpiDevice for MockSpi {
    fn transaction(&mut self, ops: &mut [spi::Operation<'_, u8>]) -> Result<(), MockError> {
        self.0.spi_transaction(ops)
    }
}

#[cfg(feature = "async")]
impl embedded_hal_async::spi::SpiDevice for MockSpi {
    async fn transaction(&mut self, ops: &mut [spi::Operation<'_, u8>]) -> Result<(), MockError> {
        self.0.spi_transaction(ops)
    }
}

/// A driver interface over a mock transport: what a test generic over the
/// transport needs to call both the blocking and the async driver methods.
#[cfg(feature = "async")]
pub trait Transport: Interface<Error = MockError> + InterfaceAsync<Error = MockError> {}
#[cfg(feature = "async")]
impl<B: Interface<Error = MockError> + InterfaceAsync<Error = MockError>> Transport for B {}

/// A driver interface over a mock transport: what a test generic over the
/// transport needs to call the driver methods.
#[cfg(not(feature = "async"))]
pub trait Transport: Interface<Error = MockError> {}
#[cfg(not(feature = "async"))]
impl<B: Interface<Error = MockError>> Transport for B {}

/// The interface type a driver built on [`MockI2c`] holds.
pub type I2cBus = I2cInterface<MockI2c>;
/// The interface type a driver built on [`MockSpi`] holds.
pub type SpiBus = SpiInterface<MockSpi>;

/// A released bus handle the release tests can send one raw write through.
pub trait Raw {
    /// Writes `val` to `reg` (`reg` below `0x80`), bypassing the driver.
    fn poke(&mut self, addr: u8, reg: u8, val: u8);
}

impl Raw for MockI2c {
    fn poke(&mut self, addr: u8, reg: u8, val: u8) {
        i2c::I2c::write(self, addr, &[reg, val]).unwrap();
    }
}

impl Raw for MockSpi {
    fn poke(&mut self, _addr: u8, reg: u8, val: u8) {
        spi::SpiDevice::write(self, &[reg, val]).unwrap();
    }
}

/// The INT pin half of the mock: reports the scripted levels and logs every
/// check or wait.
pub struct MockPin(Mock);

impl MockPin {
    /// Logs one blocking check, asking `is_high` (`high`) or `is_low`, and
    /// answers it from the script.
    fn check(&mut self, high: bool) -> Result<bool, MockError> {
        let mut st = self.0.0.borrow_mut();
        if st.pin_fail {
            return Err(MockError);
        }
        st.log.push(Event::PinRead { high });
        let level = match st.pin.len() {
            0 => panic!("pin check with no level scripted"),
            1 => st.pin[0],
            _ => st.pin.pop_front().unwrap(),
        };
        Ok(level == high)
    }

    /// Logs an async level wait for `high`, then is ready if that level is
    /// still to come in the script (taking the levels up to it), or pends for
    /// ever if it isn't.
    #[cfg(feature = "async")]
    async fn wait_level(&mut self, high: bool) -> Result<(), MockError> {
        let found = {
            let mut st = self.0.0.borrow_mut();
            if st.pin_fail {
                return Err(MockError);
            }
            st.log.push(Event::PinWait { high });
            assert!(!st.pin.is_empty(), "pin wait with no level scripted");
            match st.pin.iter().position(|&l| l == high) {
                Some(i) => {
                    let keep_last = i == st.pin.len() - 1;
                    st.pin.drain(..if keep_last { i } else { i + 1 });
                    true
                }
                None => false,
            }
        };
        if !found {
            core::future::pending::<()>().await;
        }
        Ok(())
    }
}

impl digital::ErrorType for MockPin {
    type Error = MockError;
}

impl digital::InputPin for MockPin {
    fn is_high(&mut self) -> Result<bool, MockError> {
        self.check(true)
    }
    fn is_low(&mut self) -> Result<bool, MockError> {
        self.check(false)
    }
}

#[cfg(feature = "async")]
impl embedded_hal_async::digital::Wait for MockPin {
    async fn wait_for_high(&mut self) -> Result<(), MockError> {
        self.wait_level(true).await
    }
    async fn wait_for_low(&mut self) -> Result<(), MockError> {
        self.wait_level(false).await
    }
    async fn wait_for_rising_edge(&mut self) -> Result<(), MockError> {
        panic!("the drivers wait on levels, not edges")
    }
    async fn wait_for_falling_edge(&mut self) -> Result<(), MockError> {
        panic!("the drivers wait on levels, not edges")
    }
    async fn wait_for_any_edge(&mut self) -> Result<(), MockError> {
        panic!("the drivers wait on levels, not edges")
    }
}

/// The delay half of the mock: returns at once and logs the requested wait.
pub struct MockDelay(Mock);

impl embedded_hal::delay::DelayNs for MockDelay {
    fn delay_ns(&mut self, ns: u32) {
        self.0.delay_event(u64::from(ns));
    }
    fn delay_us(&mut self, us: u32) {
        self.0.delay_event(u64::from(us) * 1_000);
    }
    fn delay_ms(&mut self, ms: u32) {
        self.0.delay_event(u64::from(ms) * 1_000_000);
    }
}

#[cfg(feature = "async")]
impl embedded_hal_async::delay::DelayNs for MockDelay {
    async fn delay_ns(&mut self, ns: u32) {
        self.0.delay_event(u64::from(ns));
    }
    async fn delay_us(&mut self, us: u32) {
        self.0.delay_event(u64::from(us) * 1_000);
    }
    async fn delay_ms(&mut self, ms: u32) {
        self.0.delay_event(u64::from(ms) * 1_000_000);
    }
}

/// Which half of a driver's API a test exercises.
#[derive(Clone, Copy, Debug)]
pub enum Mode {
    Blocking,
    #[cfg(feature = "async")]
    Async,
}

/// Polls `fut` once to completion. The mock's bus and delay never pend, and
/// a pin wait that pends loses the race to its timeout delay, so `Pending`
/// is a bug.
#[cfg(feature = "async")]
pub fn block_on<F: Future>(fut: F) -> F::Output {
    use std::task::{Context, Poll, Waker};
    let mut fut = std::pin::pin!(fut);
    match fut.as_mut().poll(&mut Context::from_waker(Waker::noop())) {
        Poll::Ready(out) => out,
        Poll::Pending => panic!("future returned Pending; the mock never pends"),
    }
}

/// Runs the blocking expression in [`Mode::Blocking`] and the async one (via
/// [`block_on`]) in [`Mode::Async`].
macro_rules! dispatch {
    ($mode:expr, $blocking:expr, $asynch:expr $(,)?) => {
        match $mode {
            $crate::mock::Mode::Blocking => $blocking,
            #[cfg(feature = "async")]
            $crate::mock::Mode::Async => $crate::mock::block_on($asynch),
        }
    };
}

/// For each `fn name(mode: Mode)` listed, generates `name::blocking` and (with
/// the `async` feature) `name::r#async` tests, so one expected trace covers
/// both. For a driver with one transport (the BMP180).
macro_rules! both_modes {
    ($($name:ident),* $(,)?) => {
        $(
            mod $name {
                #[test]
                fn blocking() {
                    super::$name($crate::mock::Mode::Blocking)
                }
                #[cfg(feature = "async")]
                #[test]
                fn r#async() {
                    super::$name($crate::mock::Mode::Async)
                }
            }
        )*
    };
}

/// For each `fn name<B: Make>(mode: Mode)` listed, generates
/// `name::{i2c,spi}::{blocking,async}` tests: one expected trace covers both
/// transports and both modes. `spi_dummy` is the chip's dummy byte count on
/// SPI reads, from its datasheet.
macro_rules! transports {
    (spi_dummy = $dummy:literal; $($name:ident),* $(,)?) => {
        $(
            mod $name {
                mod i2c {
                    use $crate::mock::{I2cBus, Mode, Wire, set_wire};
                    #[test]
                    fn blocking() {
                        set_wire(Wire::I2c);
                        super::super::$name::<I2cBus>(Mode::Blocking)
                    }
                    #[cfg(feature = "async")]
                    #[test]
                    fn r#async() {
                        set_wire(Wire::I2c);
                        super::super::$name::<I2cBus>(Mode::Async)
                    }
                }
                mod spi {
                    use $crate::mock::{Mode, SpiBus, Wire, set_wire};
                    #[test]
                    fn blocking() {
                        set_wire(Wire::Spi { dummy: $dummy });
                        super::super::$name::<SpiBus>(Mode::Blocking)
                    }
                    #[cfg(feature = "async")]
                    #[test]
                    fn r#async() {
                        set_wire(Wire::Spi { dummy: $dummy });
                        super::super::$name::<SpiBus>(Mode::Async)
                    }
                }
            }
        )*
    };
}

/// Asserts that `actual` ends with `expected`, printing both on failure.
#[track_caller]
pub fn assert_ends_with(actual: &[Event], expected: &[Event]) {
    assert!(
        actual.ends_with(expected),
        "trace does not end with the expected events\n  actual: {actual:#?}\nexpected suffix: {expected:#?}"
    );
}

/// Returns `n` polls of the one-byte `reg`, with a 1 ms wait after each: the
/// shape of every driver's data-ready loop.
pub fn polls(reg: u8, n: usize) -> Vec<Event> {
    (0..n).flat_map(|_| [read(reg, 1), delay_ms(1)]).collect()
}

/// Returns a poll of the one-byte `reg` that gives up after `timeout_ms` 1 ms
/// waits: a check at once, then a wait and a check per millisecond. This is
/// the shape of a timed-out `read_normal(timeout_ms)`.
pub fn timed_out(reg: u8, timeout_ms: usize) -> Vec<Event> {
    let mut ev = vec![read(reg, 1)];
    ev.extend((0..timeout_ms).flat_map(|_| [delay_ms(1), read(reg, 1)]));
    ev
}

/// Returns the pin part of an interrupt read whose pin becomes active (high
/// if `high`) after `inactive` inactive checks. Blocking: the inactive
/// checks, each followed by a 1 ms wait, then the active one. Async: one
/// level wait, and no timeout delay (the pin wins the race).
pub fn pin_active(mode: Mode, high: bool, inactive: usize) -> Vec<Event> {
    match mode {
        Mode::Blocking => {
            let mut ev: Vec<Event> = (0..inactive)
                .flat_map(|_| [Event::PinRead { high }, delay_ms(1)])
                .collect();
            ev.push(Event::PinRead { high });
            ev
        }
        #[cfg(feature = "async")]
        Mode::Async => vec![Event::PinWait { high }],
    }
}

/// Returns the pin part of an interrupt read whose pin never goes active
/// (high if `high`) within `timeout_ms`. Blocking: a check at once, then a
/// 1 ms wait and a check per millisecond. Async: one level wait, then the
/// timeout delay, which wins.
pub fn pin_timeout(mode: Mode, high: bool, timeout_ms: u32) -> Vec<Event> {
    match mode {
        Mode::Blocking => {
            let mut ev = vec![Event::PinRead { high }];
            ev.extend((0..timeout_ms).flat_map(|_| [delay_ms(1), Event::PinRead { high }]));
            ev
        }
        #[cfg(feature = "async")]
        Mode::Async => vec![Event::PinWait { high }, delay_ms(timeout_ms)],
    }
}

/// Asserts that `parts`, as a driver's `release` returned them, are the bus
/// and delay behind `m` (traffic on them lands in its log), and that the
/// release itself logged nothing.
#[track_caller]
pub fn assert_released(m: &Mock, parts: (impl Raw, MockDelay)) {
    use embedded_hal::delay::DelayNs;

    assert_eq!(m.take(), [], "release touched the bus or the delay");
    let (mut bus, mut delay) = parts;
    let addr = m.0.borrow().addr;
    bus.poke(addr, 0x42, 0xA5);
    delay.delay_ms(7);
    assert_eq!(m.take(), [write(0x42, &[0xA5]), delay_ms(7)]);
}

/// The mock's own contract: strict address, scripted reads only, exact
/// lengths, and the last response repeating.
mod tests {
    use super::*;
    use embedded_hal::i2c::I2c;
    use embedded_hal::spi::SpiDevice;

    #[test]
    fn last_response_repeats() {
        let m = Mock::new(0x10);
        m.script(0x03, [[1], [2]]);
        let mut bus = m.i2c();
        let mut buf = [0u8; 1];
        let got: Vec<u8> = (0..3)
            .map(|_| {
                bus.write_read(0x10, &[0x03], &mut buf).unwrap();
                buf[0]
            })
            .collect();
        assert_eq!(got, [1, 2, 2]);
        assert_eq!(m.take(), [read(0x03, 1), read(0x03, 1), read(0x03, 1)]);
        assert_eq!(m.take(), []);
    }

    #[test]
    #[should_panic(expected = "expected 0x10")]
    fn wrong_address_panics() {
        let m = Mock::new(0x10);
        let _ = m.i2c().write(0x11, &[0x00, 0x00]);
    }

    #[test]
    #[should_panic(expected = "unscripted register 0x03")]
    fn unscripted_read_panics() {
        let m = Mock::new(0x10);
        let _ = m.i2c().write_read(0x10, &[0x03], &mut [0u8; 1]);
    }

    #[test]
    #[should_panic(expected = "read of 0x03: 2 bytes requested, 1 scripted")]
    fn length_mismatch_panics() {
        let m = Mock::new(0x10);
        m.script(0x03, [[0]]);
        let _ = m.i2c().write_read(0x10, &[0x03], &mut [0u8; 2]);
    }

    #[test]
    #[should_panic(expected = "unsupported I2C transaction shape")]
    fn other_shapes_panic() {
        let m = Mock::new(0x10);
        let _ = m.i2c().read(0x10, &mut [0u8; 1]);
    }

    /// Over SPI a script is found by the 7-bit address, whatever bit 7 of
    /// the control byte or the script key; the log keeps the raw bytes.
    #[test]
    fn spi_reads_match_low_seven_bits() {
        let m = Mock::new(0x10);
        m.script(0xD0, [[0x58]]);
        m.script(0x01, [[0x50]]);
        let mut dev = m.spi();
        let mut buf = [0u8; 1];
        dev.transaction(&mut [
            spi::Operation::Write(&[0xD0]),
            spi::Operation::Read(&mut buf),
        ])
        .unwrap();
        assert_eq!(buf, [0x58]);
        dev.transaction(&mut [
            spi::Operation::Write(&[0x81, 0x00]),
            spi::Operation::Read(&mut buf),
        ])
        .unwrap();
        assert_eq!(buf, [0x50]);
        dev.write(&[0x60, 0xB6]).unwrap();
        assert_eq!(
            m.take(),
            [
                spi(&[0xD0], 1),
                spi(&[0x81, 0x00], 1),
                spi(&[0x60, 0xB6], 0)
            ]
        );
    }

    #[test]
    #[should_panic(expected = "unscripted register 0x83")]
    fn spi_unscripted_read_panics() {
        let m = Mock::new(0x10);
        let _ = m.spi().transaction(&mut [
            spi::Operation::Write(&[0x83]),
            spi::Operation::Read(&mut [0u8; 1]),
        ]);
    }

    #[test]
    #[should_panic(expected = "read of 0x83: 2 bytes requested, 1 scripted")]
    fn spi_length_mismatch_panics() {
        let m = Mock::new(0x10);
        m.script(0x03, [[0]]);
        let _ = m.spi().transaction(&mut [
            spi::Operation::Write(&[0x83]),
            spi::Operation::Read(&mut [0u8; 2]),
        ]);
    }

    #[test]
    #[should_panic(expected = "share SPI address 0x03")]
    fn spi_ambiguous_script_panics() {
        let m = Mock::new(0x10);
        m.script(0x03, [[0]]);
        m.script(0x83, [[0]]);
        let _ = m.spi().transaction(&mut [
            spi::Operation::Write(&[0x83]),
            spi::Operation::Read(&mut [0u8; 1]),
        ]);
    }

    #[test]
    #[should_panic(expected = "unsupported SPI transaction shape")]
    fn spi_other_shapes_panic() {
        let m = Mock::new(0x10);
        let _ = m.spi().write(&[0x60, 0xB6, 0x00]);
    }

    /// [`read`] and [`write`] frame for the wire this test set.
    #[test]
    fn expected_events_follow_the_wire() {
        set_wire(Wire::Spi { dummy: 1 });
        assert_eq!(read(0x31, 21), spi(&[0xB1, 0x00], 21));
        assert_eq!(write(0xE0, &[0xB6]), spi(&[0x60, 0xB6], 0));
        set_wire(Wire::I2c);
        assert_eq!(read(0x31, 21), Event::Read { reg: 0x31, len: 21 });
    }

    /// Blocking checks take one level each, the last repeating, and log the
    /// method asked.
    #[test]
    fn pin_checks_take_levels_in_turn() {
        use embedded_hal::digital::InputPin;
        let m = Mock::new(0x10);
        m.script_pin([false, true]);
        let mut pin = m.pin();
        assert_eq!(pin.is_high(), Ok(false));
        assert_eq!(pin.is_low(), Ok(false));
        assert_eq!(pin.is_high(), Ok(true));
        assert_eq!(
            m.take(),
            [
                Event::PinRead { high: true },
                Event::PinRead { high: false },
                Event::PinRead { high: true },
            ]
        );
    }

    /// An async wait is ready if its level is still to come (taking the
    /// levels up to it, the last one kept), and pends if it never comes.
    #[cfg(feature = "async")]
    #[test]
    fn pin_waits_resolve_or_pend() {
        use embedded_hal_async::digital::Wait;
        use std::task::{Context, Waker};
        let m = Mock::new(0x10);
        m.script_pin([false, false, true, false]);
        let mut pin = m.pin();
        assert_eq!(block_on(pin.wait_for_high()), Ok(()));
        // Only the last level, low, is left, and it repeats.
        assert_eq!(block_on(pin.wait_for_low()), Ok(()));
        assert_eq!(block_on(pin.wait_for_low()), Ok(()));
        let mut fut = std::pin::pin!(pin.wait_for_high());
        let poll = fut.as_mut().poll(&mut Context::from_waker(Waker::noop()));
        assert!(poll.is_pending());
        assert_eq!(
            m.take(),
            [
                Event::PinWait { high: true },
                Event::PinWait { high: false },
                Event::PinWait { high: false },
                Event::PinWait { high: true },
            ]
        );
    }

    #[test]
    #[should_panic(expected = "no level scripted")]
    fn unscripted_pin_panics() {
        use embedded_hal::digital::InputPin;
        let _ = Mock::new(0x10).pin().is_high();
    }

    /// Once failing, every pin call errors and logs nothing.
    #[test]
    fn fail_pin_errors_every_call() {
        use embedded_hal::digital::InputPin;
        let m = Mock::new(0x10);
        m.script_pin([true]);
        m.fail_pin();
        assert_eq!(m.pin().is_high(), Err(MockError));
        #[cfg(feature = "async")]
        {
            use embedded_hal_async::digital::Wait;
            assert_eq!(block_on(m.pin().wait_for_high()), Err(MockError));
        }
        assert_eq!(m.take(), []);
    }

    /// Once failing, every transport errors and logs nothing.
    #[test]
    fn fail_errors_both_transports() {
        let m = Mock::new(0x10);
        m.fail();
        assert_eq!(m.i2c().write(0x10, &[0x00, 0x00]), Err(MockError));
        assert_eq!(m.spi().write(&[0x00, 0x00]), Err(MockError));
        assert_eq!(m.take(), []);
    }
}
