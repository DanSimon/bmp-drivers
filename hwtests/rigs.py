"""The rigs: needs rigs that lease any free bench board whose board spec has
the facts they name, one rig per kind of board, with the sensors it carries
as a test parameter (rigs with different needs each take a board of their
own, so one rig per sensor would want a board per sensor)."""

from pytest_hwi import BenchRig

from .firmware import firmware_for
from .target import Target

PROJECT = "bmp-drivers"
"""The project the rigs' leases are recorded under."""


class Board(BenchRig[Target]):
    """A board whose spec has `needs`, carrying `sensors` (the models, as
    the spec's groups and the firmware's modules name them)."""

    def __init__(self, name: str, needs: str, sensors: tuple[str, ...], description: str) -> None:
        super().__init__(name, project=PROJECT, needs=needs, description=description)
        self.sensors = sensors

    def detect(self) -> bool:
        """Check that the spec's chip answers on the leased board's port."""
        return Target.detect(self.spec["probe.chip"], self.selector)

    def open(self) -> Target:
        """Return the board, with the test firmware built for its spec."""
        board = self.board
        assert board is not None
        leased = f"{board.name} on {self.port} ({self.spec.name})"
        return Target(self.spec, self.selector, firmware_for(self.spec), leased)


trio = Board(
    "trio",
    needs="bmp180.interface=I2C bmp280.interface=I2C bmp390.interface=I2C",
    sensors=("bmp180", "bmp280", "bmp390"),
    description="a board with a BMP180, a BMP280 and a BMP390 on I2C",
)
bmp581 = Board(
    "bmp581",
    needs="bmp581.interface=I2C",
    sensors=("bmp581",),
    description="a board with a BMP581 on I2C",
)

RIGS = (trio, bmp581)
