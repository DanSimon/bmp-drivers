<!-- How to contribute to bmp-drivers: setup, the checks CI runs, what a change
     updates, the code conventions, hardware, and the commit, pull request and
     license rules. -->

# Contributing

Issues and pull requests are welcome: bug reports, fixes and new sensor
support alike. To report a security issue, don't open an issue: see
[SECURITY.md](SECURITY.md).

## Setup

You need:

- Rust 1.88 or later (`rust-version` in `Cargo.toml`), with the `rustfmt` and
  `clippy` components: `rustup component add rustfmt clippy`
- Python 3, for `tools/unasync.py`
- [pre-commit](https://pre-commit.com)
- [uv](https://docs.astral.sh/uv/), only for commits that touch `hwtests/`

Then:

```bash
git clone https://github.com/DanSimon/bmp-drivers
cd bmp-drivers
cargo build
cargo test
```

The crate is `#![no_std]`; tests link `std` via `#![cfg_attr(not(test), no_std)]`
and run on the host, so no hardware is required: driver I/O is tested against
a recording I2C bus, SPI device, delay and INT pin in `tests/io/mock.rs`, which
share one ordered event log.

## Checks

Install the pre-commit hooks once per clone:

```bash
pre-commit install
```

Each commit then runs the fast checks: `cargo fmt`, the check that the
generated blocking I/O is up to date, and, for a commit that touches
`hwtests/`, its firmware's `cargo fmt` and ruff and mypy on its Python.

CI runs these on every pull request, with warnings as errors; run them before
you open one:

```bash
export RUSTFLAGS="-D warnings"

cargo fmt --all -- --check
python3 tools/unasync.py --check
cargo clippy --all-targets --all-features -- -D warnings
RUSTDOCFLAGS="-D warnings" cargo doc --no-deps --all-features
RUSTDOCFLAGS="-D warnings" cargo doc --no-deps --no-default-features
cargo build
cargo build --no-default-features
cargo build --all-features
cargo test
cargo test --all-features
cargo test --no-default-features
for f in examples/*.rs; do cargo run --example "$(basename "$f" .rs)"; done
cargo publish --dry-run

# The bare-metal cross build, which keeps the crate no_std
rustup target add thumbv7em-none-eabihf
cargo build --target thumbv7em-none-eabihf
cargo build --target thumbv7em-none-eabihf --no-default-features
cargo build --target thumbv7em-none-eabihf --all-features

# The minimum supported Rust version
rustup toolchain install 1.88
cargo +1.88 build --all-features
cargo +1.88 build --no-default-features
cargo +1.88 test
cargo +1.88 test --all-features
cargo +1.88 test --no-default-features

# The dependency audit against deny.toml (advisories, licenses, sources),
# which CI also runs weekly. cargo-deny 0.22 needs Rust 1.95 or later to
# build, so install it with the stable toolchain.
rustup toolchain install stable
cargo +stable install --locked "cargo-deny@^0.22"
cargo deny check
```

`pre-commit run --all-files --hook-stage manual` runs the same checks except
the minimum supported Rust version, the publish dry run and the audit. It skips
the cross build when the `thumbv7em-none-eabihf` target isn't installed.

## What a change updates

- A user-visible change (API, behavior, features, MSRV) adds a line under
  `## [Unreleased]` in `CHANGELOG.md`.
- The docs the change affects, in the same pull request. The README stays a
  summary and quickstart; API detail (timing, SPI, FIFO, the INT pin) goes in
  the rustdoc. A change to a wait updates the sensor module's `# Timing` table,
  and the per-preset table in `src/generic.rs`.
- The generated blocking I/O: edit `src/<module>/io_async.rs`, then run
  `python3 tools/unasync.py` to regenerate its sibling `io_blocking.rs`.
- `Cargo.toml`'s `include` list, for a new top-level file: the crate ships only
  what that list names.
- A sequence test in `tests/io/<driver>.rs`, for a new or changed driver method
  (see Conventions).

## Conventions

- **Rustdoc**: every public item has a doc comment, enum variants included:
  the crate is `#![warn(missing_docs)]` and CI fails on warnings. A doc link
  to an `async`-only item must still resolve without the feature (CI runs
  rustdoc both ways). Feature-gated items get their docs.rs feature label from
  the crate-level `doc_cfg`, so they need no `doc(cfg)` of their own.
- **Crate attributes**: the crate is `#![forbid(unsafe_code)]` and
  `#![warn(missing_debug_implementations)]`: every public type implements
  `Debug`.
- **Shared types**: `Measurement`, `Error` and `BASELINE_PA` live at the
  crate root; sensor modules `use` them and don't re-export them.
- **Examples**: the README's Rust blocks are compiled as doctests: write
  them as functions generic over the `embedded-hal` traits (or mark a
  non-code block `rust,ignore`). The programs in `examples/` run on the host
  against the simulated chips in `examples/common`; CI runs them.
- **Blocking/async parity**: driver methods exist in both a blocking and an
  async form, written once in the async source. Never edit a generated
  `io_blocking.rs` by hand. Docs in the source must read correctly for both
  paths ("waits", not "blocks"), since the generator fails on any
  `async`/`await` it leaves behind. Name every `async fn` there `…_async`,
  private helpers included, so its blocking twin gets the bare name, and write
  the INT pin bound as the full path `embedded_hal_async::digital::Wait` on
  each method (not through a `use`), which the generator turns into
  `embedded_hal::digital::InputPin`.
- **Single-path methods**: a method that exists only in one path (an
  async-only wait, say) goes in a hand-written `impl` block in the parent file,
  `src/<module>.rs`, not in `io_async.rs`.
- **Register access**: drivers read and write registers only through their
  bus interface, the sealed `Interface` / `InterfaceAsync` traits in
  `src/bus.rs` (implemented by `I2cInterface` and `SpiInterface`); don't call
  the I2C or SPI traits directly. SPI framing (the read bit, dummy bytes)
  lives in the interface, not in the drivers.
- **Sequence tests**: a driver method's sequence test runs for both the
  blocking and the async method against one expected trace. On an SPI-capable
  chip, write the test generic over the transport (`fn name<B: Make>`) and
  register it with `transports!`, which runs it over I2C and SPI. Write
  registers and bytes as literals from the datasheet, not the driver's
  constants.
- **INT pin tests**: the pin wait differs by mode, so build that part of an
  expected trace with `pin_active` / `pin_timeout` from `tests/io/mock.rs`,
  which also has the scripted mock pin; the rest of the trace is shared as
  usual.
- **Compensation math**: keep the pure `compensate` / `parse` functions free of
  I/O so they stay unit-testable, and add a test for any new sensor or formula
  (ideally against a datasheet reference value).

### Comments

Comments say what the code guarantees and why, to a reader who has only the
code.

- Each source file opens with a one- or two-sentence summary (`//!` in Rust).
  Each public item's doc comment gives its contract, what it returns,
  guarantees or raises.
- Explain a mechanism once, at the code that has the constraint or in `docs/`,
  and point to it from everywhere else.
- State the constraint, not how the code got there: no debugging stories,
  rejected alternatives or words like "currently" and "the bug"; those go in
  the commit message.

## Hardware

The tests above check the bytes each driver sends and expects against a
recording mock, not what a real sensor does. `hwtests/` runs the drivers on
real sensors on a bench of boards; it isn't part of the crate's build or CI.
[hwtests/README.md](hwtests/README.md) says what it needs and which checks a
change there passes. The pre-commit hooks for `hwtests/` sync that project's
dependencies first, as its README describes.

A pull request that changes a driver's behavior says what it ran on (board,
sensor and transport), or that it is untested on hardware.

## Commits and pull requests

Commit messages and pull requests describe the change in the project's own terms. Don't reference private trackers or documents. Keep each pull request to one change, with a message that says what it does and why.

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or
[MIT license](LICENSE-MIT) at your option.

Unless you explicitly state otherwise, any contribution intentionally submitted
for inclusion in the work by you, as defined in the Apache-2.0 license, shall be
dual licensed as above, without any additional terms or conditions.
