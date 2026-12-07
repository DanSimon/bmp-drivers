"""Builds the test firmware (`firmware/`) for a board spec with edeploy, as
`edeploy build --spec <name>` would, once per spec per process (so once per
xdist worker). Each spec builds into its own cargo target directory: two specs
with one Rust target would otherwise overwrite each other's ELF."""

from pathlib import Path

from edeploy import BuildPlan, build
from pytest_hwi import Spec

FIRMWARE = Path(__file__).resolve().parent / "firmware"
"""The firmware's cargo package."""

_built: dict[str, Path] = {}


def firmware_for(spec: Spec) -> Path:
    """Return the test firmware's ELF for `spec`, built on first use."""
    if spec.name not in _built:
        plan = BuildPlan.from_spec(spec, FIRMWARE)
        plan.env["CARGO_TARGET_DIR"] = str(FIRMWARE / "target" / "specs" / spec.name)
        _built[spec.name] = build(plan)
    return _built[spec.name]
