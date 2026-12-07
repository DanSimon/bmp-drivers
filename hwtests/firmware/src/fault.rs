//! What a fault does to a case: the HardFault handler logs the stacked frame,
//! the fault status registers and how much of the stack the case used, waits
//! for a debugger, then panics, so the debugger gets the log and a backtrace
//! through the fault.

use cortex_m_rt::{ExceptionFrame, exception};

unsafe extern "C" {
    static _stack_start: u32;
    static _stack_end: u32;
}

/// Returns the bytes of stack used since reset, and the stack's size.
/// cortex-m-rt's `paint-stack` fills the stack at reset; the lowest word whose
/// paint was overwritten marks the deepest point the stack reached.
pub fn stack_used() -> (usize, usize) {
    let top = (&raw const _stack_start) as usize;
    let mut word = &raw const _stack_end;
    let size = top - word as usize;
    // SAFETY: every word between the linker's `_stack_end` and `_stack_start`
    // is RAM.
    while (word as usize) < top && unsafe { word.read_volatile() } == cortex_m_rt::STACK_PAINT_VALUE
    {
        word = unsafe { word.add(1) };
    }
    (top - word as usize, size)
}

/// Escalated faults land here too: MemManage, BusFault and UsageFault aren't
/// enabled, so CFSR says which one it was.
#[exception]
unsafe fn HardFault(frame: &ExceptionFrame) -> ! {
    // SAFETY: reading the SCB's fault status registers has no side effects.
    let scb = unsafe { &*cortex_m::peripheral::SCB::PTR };
    let (used, size) = stack_used();
    defmt::error!(
        "HardFault: pc={=u32:#010x} lr={=u32:#010x} xpsr={=u32:#010x} cfsr={=u32:#010x} hfsr={=u32:#010x} mmfar={=u32:#010x} bfar={=u32:#010x} stack={=usize}/{=usize}",
        frame.pc(),
        frame.lr(),
        frame.xpsr(),
        scb.cfsr.read(),
        scb.hfsr.read(),
        scb.mmfar.read(),
        scb.bfar.read(),
        used,
        size,
    );
    // probe-rs's test runner catches the HardFault vector and ends the run,
    // and its detach resumes the core here with the debugger gone: a panic now
    // would lock up and reset the chip. Wait for the harness's `probe-rs
    // attach` instead, which reads the log above and the panic's backtrace.
    while !cortex_m::peripheral::DCB::is_debugger_attached() {}
    panic!("HardFault");
}
