"""The `probe-rs run --format json` parser, on output captured from probe-rs
0.32 and embedded-test 0.7.3 on the bench (trimmed). Needs no rig."""

from .target import Case, parse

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
