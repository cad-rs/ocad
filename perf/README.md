# cadperf

Cross-kernel CAD operation and STEP I/O performance comparison harness. The design and
measurement rules live in `docs/perf-compare-design.md`.

The driver is the `perf` subcommand of the repository tooling:

```sh
cargo xtask perf list
cargo xtask perf fetch --id springrep  # ocad is local=true and needs no fetch
cargo xtask perf doctor
cargo xtask perf build --id springrep
cargo xtask perf cases validate
cargo xtask perf run --kernel springrep --baseline springrep
cargo xtask perf run --kernel solidcore,springrep --baseline solidcore --memory  # fresh-process peak RSS
cargo xtask perf report --run temp/perf/results/run-<stamp> --format md
```

Adapters with a non-empty `toolchain` in `kernel.toml` need that toolchain installed; for
example `scx` builds with `cargo +1.100.0` (`rustup toolchain install 1.100.0`).

Layout:

- `perf/crates/cadperf-protocol`: JSON-line wire types shared by driver and adapters.
- `perf/crates/cadperf-adapter-sdk`: serve loop, handle table, timing loop and panic capture.
- `perf/adapters/<id>/`: one isolated Cargo package per kernel. The kernel crate is in
  `[dev-dependencies]` and the adapter is the `[[example]] adapter` target; `kernel.toml` pins the
  upstream commit, toolchain and build configuration.
- `perf/cases/`: declarative cases with closed-form or invariant expectations.
- Fetched kernel sources, adapter build trees, corpus caches and run results live under the
  git-ignored `temp/perf/`.

Adding or removing a kernel only touches `perf/adapters/<id>/`; the driver discovers adapters by
reading `perf/adapters/*/kernel.toml`.
