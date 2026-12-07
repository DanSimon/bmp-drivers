"""The smoke set: each sensor is found and reads plausible, steady values.
Each test runs one area of the firmware's cases (`<model>::<area>::`, see
firmware/src/<model>.rs)."""

import pytest

from .conftest import every_sensor
from .target import Target

pytestmark = pytest.mark.smoke


@every_sensor
def test_detect(board: Target, sensor: str) -> None:
    """`new` and `new_async` find the sensor at its spec's address."""
    board.check(f"{sensor}::detect::")


@every_sensor
def test_reads(board: Target, sensor: str) -> None:
    """One forced reading at the datasheet's standard settings (`read` on
    the BMP180) is plausible (`check::plausible` in the firmware)."""
    board.check(f"{sensor}::reads::")


@every_sensor
def test_stable(board: Target, sensor: str) -> None:
    """Back-to-back readings stay within the time and spread limits in
    firmware/src/check.rs."""
    board.check(f"{sensor}::stable::")
