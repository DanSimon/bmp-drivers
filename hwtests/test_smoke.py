"""The smoke set: each sensor is found and reads plausible, steady values.
Each test runs one area of the firmware's cases (`<model>::<area>::`, see
firmware/src/<model>.rs), each case once blocking and once async."""

import pytest

from .conftest import every_sensor
from .target import Target

pytestmark = pytest.mark.smoke


@every_sensor
def test_detect(board: Target, sensor: str) -> None:
    """`new` and `new_async` find the sensor at its spec's address: chip ID,
    soft reset, and the calibration read."""
    board.check(f"{sensor}::detect::")


@every_sensor
def test_reads(board: Target, sensor: str) -> None:
    """One forced reading at the datasheet's standard settings (`read` on
    the BMP180) is 5 to 45 °C and 70 to 108 kPa."""
    board.check(f"{sensor}::reads::")


@every_sensor
def test_stable(board: Target, sensor: str) -> None:
    """16 back-to-back readings take under a second and spread under 60 Pa
    and 0.5 °C."""
    board.check(f"{sensor}::stable::")
