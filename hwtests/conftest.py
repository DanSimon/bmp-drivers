"""The fixture the hardware tests take: `board`, the rig fixture over both
rigs. A test that runs per sensor takes `board` and `sensor` together
through `on` (some sensors) or `every_sensor`, which parametrize them over
(rig, sensor) pairs: `test_x[trio-bmp280]`, `test_x[bmp581-bmp581]`. The
run's summary ends with the boards the tests ran on."""

import pytest
from pytest_hwi import rig_fixture

from .rigs import RIGS
from .target import Target

board = rig_fixture(*RIGS)


def on(*models: str) -> pytest.MarkDecorator:
    """Run a test once per sensor among `models`, on the rig carrying it
    (`board` indirectly, by rig name); the other sensors never see the test,
    rather than skipping it."""
    known = {sensor for rig in RIGS for sensor in rig.sensors}
    unknown = set(models) - known
    if unknown:
        raise ValueError(f"no rig carries {', '.join(sorted(unknown))}")
    pairs = [(rig.name, sensor) for rig in RIGS for sensor in rig.sensors if sensor in models]
    return pytest.mark.parametrize(("board", "sensor"), pairs, indirect=["board"])


every_sensor = on(*(sensor for rig in RIGS for sensor in rig.sensors))
"""Run a test once per sensor, on the rig carrying it."""


@pytest.fixture(autouse=True)
def _record_board(request: pytest.FixtureRequest) -> None:
    """Record the board a rig test ran on, as a user property, which xdist
    carries back to the controller for the summary."""
    if "board" in request.fixturenames:
        target = request.getfixturevalue("board")
        assert isinstance(target, Target)
        request.node.user_properties.append(("leased", target.leased))


def pytest_terminal_summary(terminalreporter: pytest.TerminalReporter) -> None:
    """List the boards the run's tests ran on (a review pastes them)."""
    leased = {
        value
        for reports in terminalreporter.stats.values()
        for report in reports
        for key, value in getattr(report, "user_properties", ())
        if key == "leased"
    }
    if leased:
        terminalreporter.write_sep("-", "boards")
        for line in sorted(leased):
            terminalreporter.write_line(line)
