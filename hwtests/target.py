"""A leased board as the tests drive it: its spec, its probe, and the test
firmware built for it. `Target.check` runs one area's cases with `probe-rs run`
(one filter per run: probe-rs 0.32 runs nothing when given two) and fails
naming the cases that failed, with their defmt output, and for a case that
faulted, the fault decoded by the firmware and by `probe-rs attach`."""

import json
import os
import re
import subprocess
import time
from dataclasses import dataclass, field
from pathlib import Path

from pytest_hwi import Spec

PROBE_RS_ENV = "PROBECTL_PROBE_RS"
"""The probe-rs binary probectl uses, which the tests use too."""

FLASH_TIMEOUT_SECS = 120
RUN_TIMEOUT_SECS = 300
"""One area's run: flashing, then each case (embedded-test's own timeout, 60 s
by default, ends a stuck one)."""

FIRST_BOOT_SECS = 2.0
"""After the first download to a board, how long its first boot may take: on
an erased nRF52 the firmware writes UICR (REG0, APPROTECT), which the chip
applies with a reset, and the runner's first case needs the debug port open
across it."""

ANSI = re.compile(r"\x1b\[[0-9;]*m")

_prepared: set[tuple[str, Path]] = set()
"""The (probe selector, ELF) pairs this process has booted once."""


def probe_rs() -> str:
    """The probe-rs binary: probectl's, else the one on `PATH`."""
    return os.environ.get(PROBE_RS_ENV) or "probe-rs"


def _run(cmd: list[str], timeout: float) -> subprocess.CompletedProcess[str]:
    """Run a command with no stdin (so probe-rs fails instead of asking which
    probe to use), capturing its output."""
    return subprocess.run(
        cmd, stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=timeout
    )


def _tail(text: str, lines: int = 30) -> str:
    return "\n".join(ANSI.sub("", text).strip().splitlines()[-lines:])


HALTED = "The CPU halted unexpectedly"
"""How probe-rs 0.32's test runner ends a run whose case faulted or reset the
chip: it catches the HardFault and reset vectors itself (`run`'s
`--no-catch-hardfault` doesn't reach it), and stops before reading the case's
last defmt lines."""

ATTACH_TIMEOUT_SECS = 30
"""After a fault, how long `probe-rs attach` may take to collect the
firmware's HardFault report and backtrace."""

FAULT_LINES = 30
"""How much of the backtrace, from the faulting frame on, a fault shows."""


def fault_report(output: str) -> str:
    """The fault in `probe-rs attach` output after a run ended in one: the
    firmware's `HardFault:` line (PC, LR, fault status registers, stack used)
    and probe-rs's backtrace from the faulting frame on (the frames above it
    are the handler's own panic). Without the firmware's line, the handler
    never ran: the chip reset (or a fault in the handler locked it up, which
    resets it too), and the output's tail shows where it started over."""
    lines = ANSI.sub("", output).strip().splitlines()
    report = [line for line in lines if "HardFault: " in line]
    if not report:
        return "no HardFault report: the chip reset. `probe-rs attach` saw:\n" + _tail(output)
    start = next((i for i, line in enumerate(lines) if "HardFault <Cause" in line), len(lines))
    frames = [line for line in lines[start:] if not line.startswith("Error: ")]
    return "\n".join(report + frames[:FAULT_LINES])


LOG_LINES = 15
"""How many of a failed case's last defmt lines its failure shows."""


@dataclass
class Case:
    """One case's outcome (`ok`, `failed` or `ignored`), the lines printed
    while it ran (defmt, and a panic's backtrace), and the result's own text
    (embedded-test's verdict, for a failure)."""

    name: str
    outcome: str = "running"
    output: list[str] = field(default_factory=list)
    result: str = ""

    def summary(self) -> str:
        """The case's name and outcome, its last defmt lines (a failed
        `defmt::assert!` logs its message as the last), and the result's
        text."""
        log = [line for line in self.output if line.startswith("[")]
        lines = [f"--- {self.name} ({self.outcome})", *log[-LOG_LINES:]]
        if self.result:
            lines.append(self.result.strip())
        return "\n".join(lines)


@dataclass
class Run:
    """The cases one `probe-rs run` ran, in order, its whole output, and the
    fault it ended in (`fault_report`), if any."""

    cases: list[Case]
    returncode: int
    output: str
    fault: str = ""

    def failed(self) -> list[Case]:
        """The cases that didn't pass, including one the run ended inside."""
        return [c for c in self.cases if c.outcome not in ("ok", "ignored")]


def parse(stdout: str) -> list[Case]:
    """The cases in `probe-rs run --format json` output: a JSON event per line
    (`{"type": "test", "event": "started" | "ok" | "failed" | "ignored",
    "name": …}`), with each case's defmt lines between its start and its
    result."""
    cases: list[Case] = []
    current: Case | None = None
    for line in ANSI.sub("", stdout).splitlines():
        event = None
        if line.startswith("{"):
            try:
                event = json.loads(line)
            except json.JSONDecodeError:
                event = None
        if not isinstance(event, dict) or event.get("type") != "test":
            if current is not None and event is None:
                current.output.append(line)
            continue
        name = str(event.get("name", "?"))
        if event.get("event") == "started":
            current = Case(name)
            cases.append(current)
            continue
        case = current if current is not None and current.name == name else None
        if case is None:
            case = Case(name)
            cases.append(case)
        case.outcome = str(event.get("event"))
        case.result = str(event.get("stdout", ""))
        current = None
    return cases


class Target:
    """A board under test: the spec it was leased by, the probe-rs selector
    of its port, the test firmware built for that spec, and `leased`, the
    board as the run's summary names it (`nrf52840-2 on swd4.3 (nice_nano_bmp)`)."""

    def __init__(self, spec: Spec, selector: str, elf: Path, leased: str) -> None:
        self.spec = spec
        self.selector = selector
        self.elf = elf
        self.leased = leased
        self.chip = spec["probe.chip"]

    def _probe(self, *args: str) -> list[str]:
        return [probe_rs(), *args, "--chip", self.chip, "--probe", self.selector]

    @staticmethod
    def detect(chip: str, selector: str) -> bool:
        """Whether a `chip` answers on the probe at `selector`: a word of RAM
        reads back. Raises with probe-rs's reason when it doesn't."""
        cmd = [probe_rs(), "read", "--chip", chip, "--probe", selector, "b32", "0x20000000", "1"]
        result = _run(cmd, timeout=30)
        if result.returncode != 0:
            raise RuntimeError(f"{chip} not readable on {selector}: {_tail(result.stderr, 1)}")
        return True

    def _check(self, cmd: list[str], timeout: float) -> None:
        result = _run(cmd, timeout)
        assert result.returncode == 0, f"`{' '.join(cmd)}` failed ({result.returncode}):\n" + _tail(
            result.stdout + result.stderr
        )

    def prepare(self) -> None:
        """Once per process and board: download the firmware, reset, and let
        its first boot finish, so the runner's first case doesn't start
        across the reset a first boot's UICR writes end in. A locked chip is
        unlocked by a full erase."""
        key = (self.selector, self.elf)
        if key in _prepared:
            return
        self._check(
            [*self._probe("download", "--allow-erase-all"), str(self.elf)], FLASH_TIMEOUT_SECS
        )
        self._check(self._probe("reset"), FLASH_TIMEOUT_SECS)
        time.sleep(FIRST_BOOT_SECS)
        _prepared.add(key)

    def run(self, filter: str) -> Run:
        """Flash the firmware and run the cases whose names contain
        `filter`."""
        self.prepare()
        cmd = [*self._probe("run", "--format", "json"), str(self.elf), filter]
        result = _run(cmd, RUN_TIMEOUT_SECS)
        output = result.stdout + result.stderr
        print(ANSI.sub("", output))
        run = Run(parse(result.stdout), result.returncode, output)
        if HALTED in output:
            run.fault = self.attach()
            print(run.fault)
        return run

    def attach(self) -> str:
        """After a run that ended in a fault: attach to the core, which waits
        in the firmware's HardFault handler, and return the fault it reports
        (`fault_report`)."""
        cmd = [*self._probe("attach"), str(self.elf)]
        try:
            result = _run(cmd, ATTACH_TIMEOUT_SECS)
            output = result.stdout + result.stderr
        except subprocess.TimeoutExpired as e:
            output = "".join(
                part.decode(errors="replace") if isinstance(part, bytes) else part or ""
                for part in (e.stdout, e.stderr)
            )
        return fault_report(output)

    def check(self, area: str) -> None:
        """Run an area's cases (`<model>::<area>::`): pass when at least one
        ran and all passed, else fail naming the failed ones with their
        output."""
        run = self.run(area)
        assert run.cases, f"no case matched {area!r}:\n{_tail(run.output)}"
        failed = run.failed()
        assert not failed, (
            f"{len(failed)} of {len(run.cases)} cases in {area} failed:\n"
            + "\n".join(c.summary() for c in failed)
            + (f"\nfault:\n{run.fault}" if run.fault else "")
        )
        assert run.returncode == 0, (
            f"probe-rs exited {run.returncode} with every case passed:\n{_tail(run.output)}"
        )
