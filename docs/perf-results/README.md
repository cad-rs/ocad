# perf-results

`cadperf` 跨内核性能比较的摘要台账。原始 JSON/JSONL/TSV 结果保存在本机 git 忽略的
`temp/perf/results/`，这里只提交按运行整理、带环境与 pin 说明的 Markdown 摘要。

- `2026-12-24-macos-aarch64-ten-kernels.md`: 9 个 Rust 内核（新增 `occtrust`，`Thrivima-Labs/OCCT-Rust` 纯 Rust 内核）加 OCCT 8.0.2 参考列（`occt`，cadrum 0.9.3）的计时与峰值 RSS 摘要。
- `2026-12-24-macos-aarch64-nine-kernels.md`: 8 个 Rust 内核加 OCCT 8.0.2 参考列（`occt`，cadrum 0.9.3）的计时与峰值 RSS 摘要。
- `2026-12-24-macos-aarch64.md`: 首批 8 个内核（`ocad`、`solidcore`、`scx`、`cadrs`、`brepkit`、`popkern`、`springrep`、`workpiece`）的计时与峰值 RSS 摘要。
