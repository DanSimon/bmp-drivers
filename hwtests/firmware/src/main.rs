//! The on-target test firmware: an embedded-test binary whose cases drive
//! bmp-drivers against the board's real sensors, blocking and async, one
//! module per model (`<model>::<area>::<case>`), with the smoke areas in the
//! module and the comprehensive areas' bodies in its `full.rs`. `probe-rs run`
//! runs the cases one by one, with a reset between them; a board's binary
//! holds only its own sensors' cases. A fault reports itself (`fault.rs`).

#![no_std]
#![no_main]

use defmt_rtt as _;

mod board;
mod check;
mod fault;
mod mode;

#[cfg(spec_bmp180)]
mod bmp180;
#[cfg(spec_bmp280)]
mod bmp280;
#[cfg(spec_bmp390)]
mod bmp390;
#[cfg(spec_bmp581)]
mod bmp581;

/// Before every case, ahead of the runner's first semihosting call: keep the
/// debug port open across the resets between cases. On an nRF52 build code
/// with hardware-and-software APPROTECT (nRF52833 B, nRF52840 F, and later)
/// the AHB-AP locks at every reset unless `UICR.APPROTECT` is HwDisabled and
/// the firmware writes `APPROTECT.DISABLE` on each boot. embassy-nrf's init
/// does the same, but only after the runner has started the case, and ends in
/// a reset; the first write to `UICR.APPROTECT` only applies at the next reset.
#[embedded_test::setup]
fn setup() {
    #[cfg(any(feature = "nrf52833", feature = "nrf52840"))]
    {
        const FICR_INFO_VARIANT: *const u32 = 0x1000_0104 as *const u32;
        const UICR_APPROTECT: *mut u32 = 0x1000_1208 as *mut u32;
        const APPROTECT_DISABLE: *mut u32 = 0x4000_0558 as *mut u32;
        const DISABLED: u32 = 0x0000_005A;
        #[cfg(feature = "nrf52833")]
        const GATE: u8 = b'B';
        #[cfg(feature = "nrf52840")]
        const GATE: u8 = b'F';

        let build_code = (unsafe { FICR_INFO_VARIANT.read_volatile() } >> 8) as u8;
        if build_code >= GATE {
            let _ = unsafe { embassy_nrf::uicr_write(UICR_APPROTECT, DISABLED) };
            unsafe { APPROTECT_DISABLE.write_volatile(DISABLED) };
        }
    }
}
