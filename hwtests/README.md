<!-- The hardware tests: what running them does to the bench's boards, what they
     need, how to run them, and the board-spec facts the test firmware reads. -->

# Hardware tests

> **This suite erases and reflashes every bench board whose board spec has a BMP group**, product boards included.
> Whatever was on them is lost until it's deployed again.
>
> **It needs the bench hardware, not just this repository.** It takes pytest-hwi, probectl, edeploy and boardspec from
> the [embedded-tools](https://github.com/DanSimon/embedded-tools) v0.1.0 release, so anyone with the boards can run
> it. The crate builds and tests without them; nothing here is part of its build, package or CI.

A [pytest-hwi](https://github.com/DanSimon/embedded-tools/tree/v0.1.0/pytest-hwi) suite that runs the drivers on real
sensors. Each test leases a bench board by the facts in its board spec, builds an on-target test firmware (`firmware/`)
for that spec, and runs one area of its cases with `probe-rs run`. Every case runs once blocking and once async, over
I2C.

This directory is a uv project of its own, with its own lock file, so run everything from here:

```bash
uv run pytest -n 2                 # the whole suite, both rigs in parallel
uv run pytest -m smoke             # each sensor found, plausible and steady readings
uv run pytest -m full              # the comprehensive set, across the I2C API
uv run pytest -k bmp280            # one sensor
uv run pytest --collect-only       # no hardware, specs or inventory needed
uv run pytest --hwi-rigs '?'       # which boards the rigs would lease, and why
uv run hwi publish                 # after a complete run: commit statuses on HEAD
```

## What it needs

- The probectl bench inventory of the machine, with `probe-rs` (probectl's, `$PROBECTL_PROBE_RS`, else the one on
  `PATH`).
- `BOARDSPEC_DIR`: the absolute path of a directory of board specs.
- Each board labeled with its spec: `probectl board set <board> --profile boardspec=<spec>`.
- The Rust toolchain in `firmware/rust-toolchain.toml`, with the targets it lists.

## Rigs

Two needs rigs, one per kind of board; the sensor is a test parameter (`test_reads[trio-bmp280]`).

| Rig      | Needs                                                              | Sensors                |
|----------|--------------------------------------------------------------------|------------------------|
| `trio`   | `bmp180.interface=I2C bmp280.interface=I2C bmp390.interface=I2C` | BMP180, BMP280, BMP390 |
| `bmp581` | `bmp581.interface=I2C`                                             | BMP581                 |

## Board facts

The firmware reads these facts from the leased board's spec (through `boardspec::build` and boardspec-macros). They
are the suite's contract with the specs directory.

| Fact | Required | Meaning |
|------|----------|---------|
| `rust.target`, `rust.features` | yes | The Rust target, and the chip feature: `nrf52833`, `nrf52840` or `nrf54l15` |
| `probe.chip` | yes | probe-rs's `--chip` |
| `chip.series` | yes | `nrf52`: the firmware keeps the debug port open across resets itself |
| `memory.flash_origin`, `memory.flash_length`, `memory.ram_origin`, `memory.ram_length` | yes | The memory map |
| `power.reg0_voltage` | no | REG0's output (`3V3`), for an nRF52840 fed through VDDH |
| `vcc_switch.pin`, `vcc_switch.active` | no | A GPIO switching the sensors' supply (`high` or `low` for on): each case power-cycles them |
| `<model>.interface` | per sensor | `I2C`. `<model>` is `bmp180`, `bmp280`, `bmp390` or `bmp581`: one group per sensor on the board |
| `<model>.instance`, `<model>.irq` | per sensor | The TWIM driving its bus. Every group on a board names the same one: the firmware drives one bus at a time |
| `<model>.sda_pin`, `<model>.scl_pin` | per sensor | embassy-nrf pin names (`P0_22`) |
| `<model>.addr` | per sensor | The 7-bit I2C address, in hex |

`specs/` holds two example specs with made-up wiring, for building the firmware without a bench. No rig leases a board
by them.

## The firmware

`firmware/` is an [embedded-test](https://github.com/probe-rs/embedded-test) binary, a cargo package of its own. Its
cases are named `<model>::<area>::<case>`, and a board's binary holds only the cases for the sensors its spec has. A
pytest test runs one area's cases, flashing once, and fails naming the failed cases with their defmt output. A run's
summary ends with a `boards` section naming each board the tests ran on, with its port and spec. Cases log what they
read before asserting, so a failure shows the values.

A case that faults or resets the chip ends the run: probe-rs reports `The CPU halted unexpectedly` for both, and may
not have read the case's last defmt lines. The test then attaches to the board with `probe-rs attach`, and its failure
shows a `fault:` section with:

- the firmware's `HardFault:` line: the stacked PC and LR, xPSR, the fault status registers (CFSR, HFSR, MMFAR,
  BFAR), and `stack=<used>/<size>`, the most stack the case used, in bytes;
- probe-rs's backtrace from the faulting frame on, with the fault's cause, and the function and source line it
  happened in.

If the section starts `no HardFault report`, the handler never ran: the chip reset, by software, by its watchdog, or
because a fault inside the handler locked the core up. What `probe-rs attach` printed follows, typically the firmware
starting over (a backtrace in `__embedded_test_start`).

The smoke areas (`detect`, `reads`, `stable`) are in `src/<model>.rs`. The comprehensive areas' bodies are in
`src/<model>/full.rs`, each written once over a mode type parameter (`src/mode.rs`) and run as a `…_blocking` and an
`…_async` case; `src/<model>/sensor.rs` wraps the driver so each call takes the blocking or the `_async` method by that
mode. Each area's tolerances are constants at the top of its body's file, with the datasheet figure they rest on.

Some tolerances are wider than the datasheet figure alone, to cover what a bench part showed:

- BMP390 (2026-12-01): its readings shift with the oversampling setting. At ×32 pressure they fell by about 20 Pa as
  the temperature oversampling rose from ×1 to ×32, and its first reading after power-up sat about 10 Pa above the
  rest, 29 Pa apart in all. The BMP390's and BMP581's `forced` pressure tolerances leave room for such an offset.

To build it for an example spec, from `firmware/`:

```bash
uv run --project .. edeploy build --spec-dir ../specs --spec example_trio
```

## Checks

The repository's pre-commit hooks run the firmware's `cargo fmt --check`, ruff and mypy on every commit that touches
`hwtests/`, syncing this project first. The rest are run by hand.

With no hardware, from this directory:

```bash
uv run ruff check && uv run ruff format --check
uv run mypy
uv run pytest --collect-only
uv run pytest --hwi-rigs none      # the tests that need no rig
```

And from `firmware/`, for each example spec (`example_bmp581` builds for `thumbv8m.main-none-eabihf`, feature
`nrf54l15`):

```bash
cargo fmt --check
BOARDSPEC_DIR=$PWD/../specs BOARDSPEC_BOARD=example_trio \
  cargo clippy --release --target thumbv7em-none-eabi --no-default-features --features nrf52840 -- -D warnings
```
