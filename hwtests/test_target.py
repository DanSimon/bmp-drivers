"""The `probe-rs run --format json` parser and the fault report, on output
captured from probe-rs 0.32 and embedded-test 0.7.3 (trimmed). Needs no rig."""

from .target import Case, fault_report, parse

PASSED = """\
     Finished in 2.26s
{ "type": "suite", "event": "started", "test_count": 2 }
{ "type": "test", "event": "started", "name": "bmp180::detect::new_async" }
[INFO ] Test exited with () or Ok(..) (embedded_test embedded-test-0.7.3/src/fmt.rs:36)
{ "type": "test", "name": "bmp180::detect::new_async", "event": "ok" }
{ "type": "test", "event": "started", "name": "bmp180::detect::new_blocking" }
[INFO ] Test exited with () or Ok(..) (embedded_test embedded-test-0.7.3/src/fmt.rs:36)
{ "type": "test", "name": "bmp180::detect::new_blocking", "event": "ok" }
{ "type": "suite", "event": "ok", "passed": 2, "failed": 0, "ignored": 0, "measured": 0, \
"filtered_out": 18, "exec_time": 0.475788578 }
"""

FAILED = """\
{ "type": "suite", "event": "started", "test_count": 2 }
{ "type": "test", "event": "started", "name": "bmp280::stable::forced_async" }
\x1b[32m[INFO ] read_forced_async: Measurement { temperature: 24.93, pressure: 101054.22 } \
(bmp_hwtest firmware/src/check.rs:40)\x1b[0m
[INFO ] read_forced_async: 16 readings in 226 ms, spread 7.75 Pa, 0.15999985 °C \
(bmp_hwtest firmware/src/check.rs:98)
[ERROR] panicked at 'read_forced_async: pressure spread 7.75 Pa' \
(bmp_hwtest firmware/src/check.rs:107)
[ERROR] ====================== PANIC ====================== \
(embedded_test embedded-test-0.7.3/src/fmt.rs:62)
Core 0
    Frame 0: syscall_readonly @ 0x8d72 inline
        semihosting-0.1.26/src/sys/arm_compat/syscall/arm.rs:93:9
{ "type": "test", "name": "bmp280::stable::forced_async", "event": "failed", \
"stdout": "Error: \\"Test should Pass but it did Panic\\"\\n" }
{ "type": "test", "event": "started", "name": "bmp280::stable::forced_blocking" }
[INFO ] read_forced: 16 readings in 222 ms, spread 6.796875 Pa, 0.1400013 °C \
(bmp_hwtest firmware/src/check.rs:98)
{ "type": "test", "name": "bmp280::stable::forced_blocking", "event": "ok" }
{ "type": "suite", "event": "failed", "passed": 1, "failed": 1, "ignored": 0, "measured": 0, \
"filtered_out": 18, "exec_time": 0.983020798 }
"""


def test_parse_passed() -> None:
    cases = parse(PASSED)
    assert [(c.name, c.outcome) for c in cases] == [
        ("bmp180::detect::new_async", "ok"),
        ("bmp180::detect::new_blocking", "ok"),
    ]
    assert cases[0].output == [
        "[INFO ] Test exited with () or Ok(..) (embedded_test embedded-test-0.7.3/src/fmt.rs:36)"
    ]


def test_parse_failed() -> None:
    cases = parse(FAILED)
    assert [(c.name, c.outcome) for c in cases] == [
        ("bmp280::stable::forced_async", "failed"),
        ("bmp280::stable::forced_blocking", "ok"),
    ]
    summary = cases[0].summary()
    assert "panicked at 'read_forced_async: pressure spread 7.75 Pa'" in summary
    assert "temperature: 24.93" in summary
    assert "Frame 0" not in summary
    assert summary.endswith('Error: "Test should Pass but it did Panic"')


def test_parse_cut_short() -> None:
    """A run that ends inside a case (a probe error, a timeout) leaves it
    running, which counts as failed."""
    cases = parse(PASSED.split('{ "type": "test", "name": "bmp180::detect::new_async"')[0])
    assert cases == [Case("bmp180::detect::new_async", "running", cases[0].output)]


ATTACHED = """\
[ERROR] HardFault: pc=0x00000f42 lr=0x000088c3 xpsr=0x61000000 cfsr=0x00008200 hfsr=0x40000000 \
mmfar=0x20040000 bfar=0x20040000 stack=2772/239940 (bmp_hwtest firmware/src/fault.rs:35)
[ERROR] ====================== PANIC ====================== \
(embedded_test embedded-test-0.7.3/src/fmt.rs:62)
[ERROR] panicked at src/fault.rs:52:5 (embedded_test embedded-test-0.7.3/src/fmt.rs:62)
Firmware exited with: Application exit (Aborted)
Core 0
    Frame 0: syscall_readonly @ 0x19470 inline
        semihosting-0.1.26/src/sys/arm_compat/syscall/arm.rs:93:9
    Frame 7: __cortex_m_rt_HardFault @ 0xf08
        firmware/src/fault.rs:52:5
    Frame 9: HardFault <Cause: Escalated BusFault <Cause: Precise data access error at location: \
0x20040000>> @ 0xf42
    Frame 12: deliberate_fault @ 0xf42
        firmware/src/bmp180/full.rs:157:50
Error: Application exit
"""


def test_fault_report() -> None:
    """The report keeps the firmware's HardFault line and the backtrace from
    the faulting frame on, dropping the handler's own panic."""
    report = fault_report(ATTACHED).splitlines()
    assert report[0].startswith("[ERROR] HardFault: pc=0x00000f42")
    assert report[1].strip().startswith("Frame 9: HardFault <Cause: Escalated BusFault")
    assert report[-1].strip() == "firmware/src/bmp180/full.rs:157:50"
    assert not any("PANIC" in line or "Frame 7" in line for line in report)


def test_fault_report_no_handler() -> None:
    """Output without the firmware's HardFault line reports a reset and the
    output's tail."""
    attached = (
        "[ERROR] panicked at embedded-test-0.7.3/src/export.rs:62:41\nError: Application exit"
    )
    report = fault_report(attached)
    assert report.startswith("no HardFault report: the chip reset.")
    assert report.endswith("Error: Application exit")
