"""The comprehensive set, across the I2C API. Each test runs one area of the
firmware's cases (`<model>::<area>::`, bodies in firmware/src/<model>/full.rs),
each case once blocking and once async; tolerances and the datasheet figures
they rest on are at the top of each body's file."""

import pytest

from .conftest import every_sensor, on
from .target import Target

pytestmark = pytest.mark.full


@every_sensor
def test_forced(board: Target, sensor: str) -> None:
    """Every oversampling setting reads within tolerance of the
    highest-resolution one; a repeat with the same settings (the cached
    path) matches; a change of settings takes effect, by the conversion's
    duration or (BMP390, BMP581) a fast read that would time out on stale
    settings."""
    board.check(f"{sensor}::forced::")


@every_sensor
def test_presets(board: Target, sensor: str) -> None:
    """`GetMeasurement` and `GetMeasurementAsync`, through a function generic
    over the trait, with each `SampleSettings`: plausible readings, in the
    time the module's `# Timing` table gives plus bus time."""
    board.check(f"{sensor}::presets::")


@every_sensor
def test_temperature(board: Target, sensor: str) -> None:
    """`read_temperature` agrees with a full read's temperature within
    0.5 °C, and the full read after it is plausible again."""
    board.check(f"{sensor}::temperature::")


@on("bmp280", "bmp390", "bmp581")
def test_normal(board: Target, sensor: str) -> None:
    """Normal mode with the IIR filter: plausible samples, at the ODR within
    15 % (BMP390, BMP581) or changing over 2 s (BMP280, which has no
    data-ready flag to count by); then forced reads again."""
    board.check(f"{sensor}::normal::")


@on("bmp390", "bmp581")
def test_fifo(board: Target, sensor: str) -> None:
    """FIFO mode with a watermark: the count grows at the ODR, the watermark
    flag is raised once it's passed, and `read_fifo` returns as many
    plausible frames as counted; then forced reads again."""
    board.check(f"{sensor}::fifo::")


@every_sensor
def test_power(board: Target, sensor: str) -> None:
    """Reads after `sleep`, after `soft_reset`, from a second driver on the
    same chip, and from one built on the bus `release` gave back; on the
    BMP581, after `deep_standby` too."""
    board.check(f"{sensor}::power::")


@on("bmp581")
def test_out_of_range(board: Target, sensor: str) -> None:
    """Out-of-range detection in normal mode: a window around the current
    pressure isn't flagged, one that excludes it is, and with none set
    nothing is."""
    board.check(f"{sensor}::out_of_range::")
