<!-- Agent guide: where things live in bmp-drivers and the few rules that are easy to break. -->

# AGENTS.md

- Follow the repo's `CONTRIBUTING.md`.
- See `README.md` for an overview.
- Use `docs/` to understand concepts, but only rely on the code itself.

## Layout

- `docs/`: the release procedure.
- `examples/`: one host-run program per sensor, against the simulated chips in `examples/common`.
- `hwtests/`: the bench hardware test suite (its own uv project and firmware), run by hand, never in CI.
- `src/`: the crate: one module per sensor, the bus interfaces, the INT pin waits and the model-agnostic traits.
- `tests/`: the I/O sequence tests, which drive each driver against a recording mock bus.
- `tools/`: `unasync.py`, which generates the blocking I/O from the async source.

## Notes

- Every `src/**/io_blocking.rs` is generated from its `io_async.rs` sibling by `tools/unasync.py`: edit the async source, write its docs for both modes, and keep the `embedded_hal_async::digital::Wait` bound as a full path on each method.
- Expected registers and bytes in `tests/io/` are datasheet literals, never the driver's own constants.
- CI treats warnings as errors: `missing_docs`, `missing_debug_implementations` and broken rustdoc links, in both the all-features and no-default-features builds.
