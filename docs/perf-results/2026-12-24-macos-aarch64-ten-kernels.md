# cadperf results — 2026-12-24 macOS aarch64（十内核：9 个 Rust 内核 + OCCT 8.0.2 参考列）

- 运行时间（UTC）: 2026-12-24T02:45:33Z
- 提交: `1544a15db0d0c9abc0b44b9171c919e887110646`（工作区干净: True）
- 平台: `macos/aarch64`，`Darwin alexdeMacBook-Pro.local 24.6.0 Darwin Kernel Version 24.6.0: Mon Jan 19 22:00:55 PST 2026; root:xnu-11417.140.69.708.3~1/RELEASE_ARM64_T6000 arm64`
- 驱动工具链: `rustc 1.99.1 (58cf8f9c3 2026-10-13)`（`scx` 适配器按 `kernel.toml` 使用 Rust 1.100.0 构建）
- 用例集哈希: `bad581fbbd55f159589bacd6fd1e507b9e0acde1fdb693dccbe0ed07996ca613`
- 线程基线: 1 线程；环境变量 `RAYON_NUM_THREADS=1`, `OMP_NUM_THREADS=1`, `OPENBLAS_NUM_THREADS=1`
- 内核: `solidcore`, `springrep`, `scx`, `workpiece`, `brepkit`, `cadrs`, `popkern`, `ocad`, `occtrust`, `occt`
- 说明: 五个通过本地快照路径接入的内核（`solidcore`、`brepkit`、`cadrs`、`popkern`、`workpiece`）由 `docs/perf-compare-design.md` 记录上游 pin，`doctor` 在该工作区显示为 local snapshot (pin unverified)；`ocad` 为本地工作树；`springrep`、`scx`、`occtrust` 与 `occt` 为按 pin 拉取的 checkout。
- `occt` 参考列: `lzpel/cadrum` 0.9.3 封装 OCCT 8.0.2（预编译静态库，独立进程，不链接进 ocad）；cadrum 不暴露 BRepCheck，验证以体积/面积/包围盒有限且非零、拓扑计数非空与闭式真值为准，顶点数缺失。
- `occtrust` 列: `Thrivima-Labs/OCCT-Rust`（`occt-rs`）纯 Rust 移植 OCCT 8.0.2 内核，独立 pin 与独立适配器；macOS 链接 shim 与有效性检查回退见 `docs/perf-compare-design.md` §5。
- 原始结果: 本机 `temp/perf/results/ten-kernels/` 与 `temp/perf/results/ten-kernels-memory/`（不随仓库发布；可从本摘要底部的命令复现）。

内核 pin：

  - `solidcore`: `322d81e9dc9ddb5bb946b9bf71af5c892e441794` (Apache-2.0)
  - `springrep`: `8d83a7c4c439da43a594cc2c40150588430a01b6` (MIT OR Apache-2.0)
  - `scx`: `36d592fedeef90859dbf9ffeb058c219f1e52741` (Apache-2.0)
  - `workpiece`: `d952a26cf8a53269cd1fc3c45b6493511156b4a2` (MIT OR Apache-2.0)
  - `brepkit`: `73430e18499116f8d37a69c6c7d6b704e551fb07` (AGPL-3.0-only)
  - `cadrs`: `ab8ddd640ee37b10dc2685bfc239caee9fea5825` (MIT OR Apache-2.0)
  - `popkern`: `f73c97029b0c78c6f6506984a204b87b6585f5a2` (AGPL-3.0-only)
  - `ocad`: `working-tree` (MIT)
  - `occtrust`: `0225436fec7d8786bdc011a1c1d16bfce424457e` (LGPL-2.1-only WITH OCCT-exception-1.0)
  - `occt`: `eec78062bae679cbf4b6645b507fda57005c6253` (MIT + LGPL-2.1-with-OCCT-exception)

## 计时（3 轮，基线 `solidcore`）

复现：

```sh
cargo xtask perf build --id solidcore --id springrep --id scx --id workpiece --id brepkit --id cadrs --id popkern --id ocad --id occtrust --id occt
cargo xtask perf run --kernel solidcore,springrep,scx,workpiece,brepkit,cadrs,popkern,ocad,occtrust,occt --baseline solidcore --rounds 3 --out temp/perf/results/ten-kernels
```

| group | case | kernel | status | median ms | p99 ms | n | ratio | volume | area | faces | rss mb | detail |
|---|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| primitive | primitive/box | solidcore | ok | 0.9095 | 4.2900 | 279 | 1.000 | 24000.000000 | 5200.000000 | 6 |  |  |
| primitive | primitive/box | springrep | ok | 0.0546 | 0.2049 | 4423 | 0.060 | 24000.000000 | 5200.000000 | 6 |  |  |
| primitive | primitive/box | scx | ok | 0.0310 | 0.1143 | 7597 | 0.034 | 24000.000000 | 5200.000000 | 6 |  |  |
| primitive | primitive/box | workpiece | ok | 0.1695 | 0.4417 | 1407 | 0.186 | 24000.000000 | 5200.000000 | 6 |  |  |
| primitive | primitive/box | brepkit | ok | 0.0011 | 0.0032 | 30000 | 0.001 | 24000.000000 | 5200.000000 | 6 |  |  |
| primitive | primitive/box | cadrs | ok | 0.0100 | 0.0318 | 24353 | 0.011 | 24000.000000 | 5200.000000 | 6 |  |  |
| primitive | primitive/box | popkern | ok | 0.0453 | 0.1393 | 5518 | 0.050 | 24000.000000 | 5200.000000 | 6 |  |  |
| primitive | primitive/box | ocad | ok | 0.0024 | 0.0069 | 30000 | 0.003 | 24000.000000 | 5200.000000 | 6 |  |  |
| primitive | primitive/box | occtrust | ok | 0.0168 | 0.0475 | 11731 | 0.019 | 24000.000000 | 5200.000000 | 6 |  |  |
| primitive | primitive/box | occt | ok | 0.0163 | 0.0482 | 11418 | 0.018 | 24000.000000 | 5200.000000 | 6 |  |  |
| boolean | boolean/box-cut-through-cylinder | solidcore | ok | 4.2164 |  | 66 | 1.000 | 22429.203673 | 5671.238898 | 7 |  |  |
| boolean | boolean/box-cut-through-cylinder | springrep | ok | 0.3108 | 0.9363 | 825 | 0.074 | 22429.203673 | 5671.238898 | 7 |  |  |
| boolean | boolean/box-cut-through-cylinder | scx | ok | 0.2418 | 1.0934 | 892 | 0.057 | 22429.203673 | 5671.238898 | 7 |  |  |
| boolean | boolean/box-cut-through-cylinder | workpiece | ok | 1.3255 | 8.2263 | 167 | 0.314 | 22429.203673 | 5671.238898 | 7 |  |  |
| boolean | boolean/box-cut-through-cylinder | brepkit | ok | 1.0571 | 10.1575 | 148 | 0.251 | 22429.203673 | 5671.238898 | 7 |  |  |
| boolean | boolean/box-cut-through-cylinder | cadrs | ok | 0.0427 | 0.1475 | 6079 | 0.010 | 22429.203673 | 5671.238898 | 7 |  |  |
| boolean | boolean/box-cut-through-cylinder | popkern | ok | 9.7746 |  | 27 | 2.318 | 22429.203673 | 5671.238898 | 7 |  |  |
| boolean | boolean/box-cut-through-cylinder | ocad | ok | 0.9085 | 7.1875 | 258 | 0.215 | 22429.203673 | 5671.238898 | 7 |  |  |
| boolean | boolean/box-cut-through-cylinder | occtrust | ok | 0.5708 | 1.7717 | 464 | 0.135 | 22429.203673 | 5671.238898 | 7 |  |  |
| boolean | boolean/box-cut-through-cylinder | occt | ok | 1.6701 | 4.5086 | 157 | 0.396 | 22429.203673 | 5671.238898 | 7 |  |  |
| boolean | boolean/difference-box-torus | solidcore | ok | 42.1389 |  | 9 | 1.000 | 23111.735604 | 5415.185146 | 8 |  |  |
| boolean | boolean/difference-box-torus | springrep | ok | 0.3102 | 1.7576 | 748 | 0.007 | 23111.735604 | 5415.185146 | 8 |  |  |
| boolean | boolean/difference-box-torus | scx | ok | 0.4314 | 1.7865 | 551 | 0.010 | 23111.735604 | 5415.185146 | 8 |  |  |
| boolean | boolean/difference-box-torus | workpiece | ok | 12.7662 |  | 23 | 0.303 | 23111.735604 | 5415.185146 | 8 |  |  |
| boolean | boolean/difference-box-torus | brepkit | ok | 0.8580 | 10.8461 | 139 | 0.020 | 23111.735604 | 5415.185146 | 8 |  |  |
| boolean | boolean/difference-box-torus | cadrs | ok | 0.2429 | 0.7028 | 1107 | 0.006 | 23111.735604 | 5415.185146 | 8 |  |  |
| boolean | boolean/difference-box-torus | popkern | ok | 125.2048 |  | 3 | 2.971 | 23111.735604 | 5415.185146 | 9 |  |  |
| boolean | boolean/difference-box-torus | ocad | ok | 1.1834 | 2.8272 | 238 | 0.028 | 23111.735604 | 5415.185146 | 8 |  |  |
| boolean | boolean/difference-box-torus | occtrust | ok | 0.7830 | 2.2339 | 339 | 0.019 | 23111.735604 | 5415.185146 | 8 |  |  |
| boolean | boolean/difference-box-torus | occt | ok | 1.5640 | 4.5124 | 173 | 0.037 | 23111.735604 | 5415.185146 | 8 |  |  |
| blend | blend/chamfer-box-edge | solidcore | ok | 5.4535 |  | 52 | 1.000 | 23920.000000 | 5149.137085 | 7 |  |  |
| blend | blend/chamfer-box-edge | springrep | ok | 0.1257 | 0.4400 | 2023 | 0.023 | 23920.000000 | 5149.137085 | 7 |  |  |
| blend | blend/chamfer-box-edge | scx | ok | 0.3509 | 1.5576 | 658 | 0.064 | 23920.000000 | 5149.137085 | 7 |  |  |
| blend | blend/chamfer-box-edge | workpiece | ok | 1.2453 | 5.8764 | 195 | 0.228 | 23920.000000 | 5149.137085 | 7 |  |  |
| blend | blend/chamfer-box-edge | brepkit | unsupported |  |  | 0 |  |  |  |  |  | missing operations: chamfer |
| blend | blend/chamfer-box-edge | cadrs | unsupported |  |  | 0 |  |  |  |  |  | missing operations: chamfer |
| blend | blend/chamfer-box-edge | popkern | unsupported |  |  | 0 |  |  |  |  |  | missing operations: chamfer |
| blend | blend/chamfer-box-edge | ocad | unsupported |  |  | 0 |  |  |  |  |  | missing operations: chamfer |
| blend | blend/chamfer-box-edge | occtrust | ok | 0.1114 | 0.3600 | 1825 | 0.020 | 23920.000000 | 5149.137085 | 7 |  |  |
| blend | blend/chamfer-box-edge | occt | ok | 0.5242 | 4.2418 | 413 | 0.096 | 23920.000000 | 5149.137085 | 7 |  |  |
| primitive | primitive/cone-frustum | solidcore | ok | 4.9185 |  | 59 | 1.000 | 3665.191429 | 1364.182957 | 3 |  |  |
| primitive | primitive/cone-frustum | springrep | ok | 0.0351 | 0.1120 | 7106 | 0.007 | 3665.191429 | 1364.182957 | 3 |  |  |
| primitive | primitive/cone-frustum | scx | ok | 0.0554 | 0.1701 | 4754 | 0.011 | 3665.191429 | 1364.182957 | 3 |  |  |
| primitive | primitive/cone-frustum | workpiece | ok | 0.1347 | 0.3692 | 1815 | 0.027 | 3665.191429 | 1364.182957 | 3 |  |  |
| primitive | primitive/cone-frustum | brepkit | ok | 0.0006 | 0.0016 | 30000 | 0.000 | 3665.191429 | 1364.182957 | 3 |  |  |
| primitive | primitive/cone-frustum | cadrs | ok | 0.0085 | 0.0269 | 28836 | 0.002 | 3665.191429 | 1364.182957 | 3 |  |  |
| primitive | primitive/cone-frustum | popkern | unsupported |  |  | 0 |  |  |  |  |  | missing operations: cone |
| primitive | primitive/cone-frustum | ocad | ok | 0.0009 | 0.0025 | 30000 | 0.000 | 3665.191429 | 1364.182957 | 3 |  |  |
| primitive | primitive/cone-frustum | occtrust | ok | 0.0055 | 0.0155 | 30000 | 0.001 | 3665.191429 | 1364.182957 | 3 |  |  |
| primitive | primitive/cone-frustum | occt | ok | 0.0053 | 0.0160 | 27987 | 0.001 | 3665.191429 | 1364.182957 | 3 |  |  |
| primitive | primitive/cylinder | solidcore | ok | 3.4416 |  | 59 | 1.000 | 1570.796327 | 785.398163 | 3 |  |  |
| primitive | primitive/cylinder | springrep | ok | 0.0283 | 0.0907 | 8779 | 0.008 | 1570.796327 | 785.398163 | 3 |  |  |
| primitive | primitive/cylinder | scx | ok | 0.0401 | 0.1203 | 6494 | 0.012 | 1570.796327 | 785.398163 | 3 |  |  |
| primitive | primitive/cylinder | workpiece | ok | 0.1159 | 0.4110 | 2078 | 0.034 | 1570.796327 | 785.398163 | 3 |  |  |
| primitive | primitive/cylinder | brepkit | ok | 0.0005 | 0.0016 | 30000 | 0.000 | 1570.796327 | 785.398163 | 3 |  |  |
| primitive | primitive/cylinder | cadrs | ok | 0.0038 | 0.0113 | 30000 | 0.001 | 1570.796327 | 785.398163 | 3 |  |  |
| primitive | primitive/cylinder | popkern | ok | 0.0037 | 0.0101 | 30000 | 0.001 | 1570.796327 | 785.398163 | 3 |  |  |
| primitive | primitive/cylinder | ocad | ok | 0.0009 | 0.0012 | 30000 | 0.000 | 1570.796327 | 785.398163 | 3 |  |  |
| primitive | primitive/cylinder | occtrust | ok | 0.0054 | 0.0110 | 30000 | 0.002 | 1570.796327 | 785.398163 | 3 |  |  |
| primitive | primitive/cylinder | occt | ok | 0.0053 | 0.0151 | 30000 | 0.002 | 1570.796327 | 785.398163 | 3 |  |  |
| boolean | boolean/difference-cylinder-tube | solidcore | ok | 4.2951 |  | 61 | 1.000 | 4712.388980 | 2356.194490 | 4 |  |  |
| boolean | boolean/difference-cylinder-tube | springrep | ok | 0.4884 | 1.2111 | 560 | 0.114 | 4712.388980 | 2356.194490 | 4 |  |  |
| boolean | boolean/difference-cylinder-tube | scx | ok | 0.2552 | 0.7612 | 1023 | 0.059 | 4712.388980 | 2356.194490 | 4 |  |  |
| boolean | boolean/difference-cylinder-tube | workpiece | ok | 1.5487 | 3.0584 | 182 | 0.361 | 4712.388980 | 2356.194490 | 4 |  |  |
| boolean | boolean/difference-cylinder-tube | brepkit | ok | 0.6232 | 6.3971 | 292 | 0.145 | 4712.388980 | 2356.194490 | 4 |  |  |
| boolean | boolean/difference-cylinder-tube | cadrs | ok | 0.3374 | 1.1705 | 774 | 0.079 | 4712.388980 | 2356.194490 | 4 |  |  |
| boolean | boolean/difference-cylinder-tube | popkern | ok | 10.0663 |  | 27 | 2.344 | 4712.388980 | 2356.194490 | 4 |  |  |
| boolean | boolean/difference-cylinder-tube | ocad | ok | 0.8110 | 1.9777 | 333 | 0.189 | 4712.388980 | 2356.194490 | 4 |  |  |
| boolean | boolean/difference-cylinder-tube | occtrust | ok | 0.5736 | 2.4469 | 426 | 0.134 | 4712.388980 | 2356.194490 | 4 |  |  |
| boolean | boolean/difference-cylinder-tube | occt | ok | 1.4987 | 3.3617 | 182 | 0.349 | 4712.388980 | 2356.194490 | 4 |  |  |
| blend | blend/fillet-box-edge | solidcore | ok | 1.4973 | 6.3095 | 169 | 1.000 | 23965.663706 | 5163.946891 | 7 |  |  |
| blend | blend/fillet-box-edge | springrep | ok | 0.1535 | 0.5501 | 1630 | 0.103 | 23965.663706 | 5163.946891 | 7 |  |  |
| blend | blend/fillet-box-edge | scx | ok | 0.4105 | 1.7908 | 572 | 0.274 | 23965.663706 | 5163.946891 | 7 |  |  |
| blend | blend/fillet-box-edge | workpiece | ok | 1.3234 | 3.3562 | 194 | 0.884 | 23965.663706 | 5163.946891 | 7 |  |  |
| blend | blend/fillet-box-edge | brepkit | unsupported |  |  | 0 |  |  |  |  |  | missing operations: fillet |
| blend | blend/fillet-box-edge | cadrs | unsupported |  |  | 0 |  |  |  |  |  | missing operations: fillet |
| blend | blend/fillet-box-edge | popkern | unsupported |  |  | 0 |  |  |  |  |  | missing operations: fillet |
| blend | blend/fillet-box-edge | ocad | unsupported |  |  | 0 |  |  |  |  |  | missing operations: fillet |
| blend | blend/fillet-box-edge | occtrust | ok | 0.1658 | 0.6960 | 1143 | 0.111 | 23965.663706 | 5163.946891 | 7 |  |  |
| blend | blend/fillet-box-edge | occt | ok | 0.5470 | 2.2920 | 434 | 0.365 | 23965.663706 | 5163.946891 | 7 |  |  |
| primitive | primitive/sphere | solidcore | ok | 5.9018 |  | 49 | 1.000 | 4188.790205 | 1256.637061 | 1 |  |  |
| primitive | primitive/sphere | springrep | ok | 0.0180 | 0.0723 | 13844 | 0.003 | 4188.790205 | 1256.637061 | 1 |  |  |
| primitive | primitive/sphere | scx | ok | 0.0264 | 0.0864 | 9773 | 0.004 | 4188.790205 | 1256.637061 | 1 |  |  |
| primitive | primitive/sphere | workpiece | ok | 0.0833 | 0.2312 | 2995 | 0.014 | 4188.790205 | 1256.637061 | 1 |  |  |
| primitive | primitive/sphere | brepkit | ok | 0.0005 | 0.0014 | 30000 | 0.000 | 4188.790205 | 1256.637061 | 2 |  |  |
| primitive | primitive/sphere | cadrs | ok | 0.0036 | 0.0074 | 30000 | 0.001 | 4188.790205 | 1256.637061 | 1 |  |  |
| primitive | primitive/sphere | popkern | ok | 0.0038 | 0.0106 | 30000 | 0.001 | 4188.790205 | 1256.637061 | 1 |  |  |
| primitive | primitive/sphere | ocad | ok | 0.0006 | 0.0008 | 30000 | 0.000 | 4188.790205 | 1256.637061 | 1 |  |  |
| primitive | primitive/sphere | occtrust | ok | 0.0038 | 0.0063 | 30000 | 0.001 | 4188.790205 | 1256.637061 | 1 |  |  |
| primitive | primitive/sphere | occt | ok | 0.0037 | 0.0109 | 30000 | 0.001 | 4188.790205 | 1256.637061 | 1 |  |  |
| boolean | boolean/intersection-sphere-box | solidcore | ok | 17.9454 |  | 17 | 1.000 | 523.598776 | 392.699082 | 4 |  |  |
| boolean | boolean/intersection-sphere-box | springrep | ok | 0.3224 | 0.6872 | 851 | 0.018 | 523.598776 | 392.699082 | 4 |  |  |
| boolean | boolean/intersection-sphere-box | scx | ok | 0.6365 | 1.7384 | 422 | 0.035 | 523.598776 | 392.699082 | 4 |  |  |
| boolean | boolean/intersection-sphere-box | workpiece | ok | 4.1625 |  | 65 | 0.232 | 523.598776 | 392.699082 | 4 |  |  |
| boolean | boolean/intersection-sphere-box | brepkit | ok | 0.0098 | 0.0300 | 15391 | 0.001 | 523.598776 | 392.699082 | 4 |  |  |
| boolean | boolean/intersection-sphere-box | cadrs | ok | 0.3060 | 1.0613 | 849 | 0.017 | 523.598776 | 392.699082 | 4 |  |  |
| boolean | boolean/intersection-sphere-box | popkern | ok | 21.4691 |  | 14 | 1.196 | 523.598776 | 392.699082 | 4 |  |  |
| boolean | boolean/intersection-sphere-box | ocad | ok | 2.0454 | 17.3005 | 114 | 0.114 | 523.598776 | 392.699082 | 4 |  |  |
| boolean | boolean/intersection-sphere-box | occtrust | ok | 1.5138 | 15.6935 | 147 | 0.084 | 523.598776 | 392.699082 | 4 |  |  |
| boolean | boolean/intersection-sphere-box | occt | ok | 2.1977 | 12.8092 | 117 | 0.122 | 523.598776 | 392.699082 | 4 |  |  |
| boolean | boolean/difference-sphere-cylinder | solidcore | ok | 6.2220 |  | 41 | 1.000 | 2720.699046 | 1632.419428 | 2 |  |  |
| boolean | boolean/difference-sphere-cylinder | springrep | ok | 0.2510 | 0.7123 | 1055 | 0.040 | 2720.699046 | 1632.419428 | 2 |  |  |
| boolean | boolean/difference-sphere-cylinder | scx | ok | 0.6174 | 1.1905 | 444 | 0.099 | 2720.699046 | 1632.419428 | 2 |  |  |
| boolean | boolean/difference-sphere-cylinder | workpiece | ok | 3.8131 |  | 76 | 0.613 | 2720.699046 | 1632.419428 | 2 |  |  |
| boolean | boolean/difference-sphere-cylinder | brepkit | ok | 1.3560 | 9.8846 | 146 | 0.218 | 2720.699046 | 1632.419428 | 3 |  |  |
| boolean | boolean/difference-sphere-cylinder | cadrs | ok | 0.1402 | 0.4119 | 1948 | 0.023 | 2720.699046 | 1632.419428 | 2 |  |  |
| boolean | boolean/difference-sphere-cylinder | popkern | ok | 18.4714 |  | 17 | 2.969 | 2720.699046 | 1632.419428 | 2 |  |  |
| boolean | boolean/difference-sphere-cylinder | ocad | ok | 2.4422 | 5.1955 | 114 | 0.393 | 2720.699046 | 1632.419428 | 2 |  |  |
| boolean | boolean/difference-sphere-cylinder | occtrust | ok | 1.0270 | 10.7425 | 217 | 0.165 | 2720.699046 | 1632.419428 | 2 |  |  |
| boolean | boolean/difference-sphere-cylinder | occt | ok | 1.5412 | 3.7501 | 180 | 0.248 | 2720.699046 | 1632.419428 | 2 |  |  |
| boolean | boolean/intersection-sphere-cylinder | solidcore | ok | 6.0709 |  | 49 | 1.000 | 1468.091158 | 712.497252 | 3 |  |  |
| boolean | boolean/intersection-sphere-cylinder | springrep | ok | 0.4149 | 0.8668 | 662 | 0.068 | 1468.091158 | 712.497252 | 3 |  |  |
| boolean | boolean/intersection-sphere-cylinder | scx | ok | 0.6425 | 1.4708 | 432 | 0.106 | 1468.091158 | 712.497252 | 3 |  |  |
| boolean | boolean/intersection-sphere-cylinder | workpiece | ok | 3.8801 |  | 75 | 0.639 | 1468.091158 | 712.497252 | 3 |  |  |
| boolean | boolean/intersection-sphere-cylinder | brepkit | ok | 0.5107 | 10.0722 | 229 | 0.084 | 1468.091158 | 712.497252 | 3 |  |  |
| boolean | boolean/intersection-sphere-cylinder | cadrs | ok | 0.1532 | 1.0198 | 1558 | 0.025 | 1468.091158 | 712.497252 | 3 |  |  |
| boolean | boolean/intersection-sphere-cylinder | popkern | ok | 16.6805 |  | 19 | 2.748 | 1468.091158 | 712.497252 | 3 |  |  |
| boolean | boolean/intersection-sphere-cylinder | ocad | ok | 2.3295 | 3.1327 | 125 | 0.384 | 1468.091158 | 712.497252 | 3 |  |  |
| boolean | boolean/intersection-sphere-cylinder | occtrust | ok | 0.9281 | 3.0118 | 285 | 0.153 | 1468.091158 | 712.497252 | 3 |  |  |
| boolean | boolean/intersection-sphere-cylinder | occt | ok | 1.5209 | 4.1004 | 180 | 0.251 | 1468.091158 | 712.497252 | 3 |  |  |
| boolean | boolean/difference-sphere-sphere | solidcore | ok | 73.7796 |  | 6 | 1.000 | 2879.793266 | 1256.637061 | 2 |  |  |
| boolean | boolean/difference-sphere-sphere | springrep | ok | 0.2227 | 0.6237 | 1208 | 0.003 | 2879.793266 | 1256.637061 | 2 |  |  |
| boolean | boolean/difference-sphere-sphere | scx | ok | 1.3017 | 3.0611 | 207 | 0.018 | 2879.793266 | 1256.637061 | 2 |  |  |
| boolean | boolean/difference-sphere-sphere | workpiece | ok | 14.7551 |  | 21 | 0.200 | 2879.793266 | 1256.637061 | 2 |  |  |
| boolean | boolean/difference-sphere-sphere | brepkit | ok | 2.0514 | 8.0775 | 108 | 0.028 | 2879.793266 | 1256.637061 | 4 |  |  |
| boolean | boolean/difference-sphere-sphere | cadrs | ok | 0.0900 | 0.3715 | 2831 | 0.001 | 2879.793266 | 1256.637061 | 2 |  |  |
| boolean | boolean/difference-sphere-sphere | popkern | ok | 16.4387 |  | 19 | 0.223 | 2879.793266 | 1256.637061 | 2 |  |  |
| boolean | boolean/difference-sphere-sphere | ocad | ok | 6.3881 |  | 47 | 0.087 | 2879.793266 | 1256.637061 | 2 |  |  |
| boolean | boolean/difference-sphere-sphere | occtrust | ok | 5.7038 |  | 51 | 0.077 | 2879.793267 | 1256.637062 | 2 |  |  |
| boolean | boolean/difference-sphere-sphere | occt | ok | 8.6404 |  | 32 | 0.117 | 2879.793267 | 1256.637062 | 2 |  |  |
| boolean | boolean/intersection-sphere-sphere | solidcore | ok | 68.2746 |  | 6 | 1.000 | 1308.996939 | 628.318557 | 3 |  |  |
| boolean | boolean/intersection-sphere-sphere | springrep | ok | 0.2157 | 0.5730 | 1262 | 0.003 | 1308.996939 | 628.318531 | 2 |  |  |
| boolean | boolean/intersection-sphere-sphere | scx | ok | 1.8106 | 2.9634 | 159 | 0.027 | 1308.996939 | 628.318531 | 2 |  |  |
| boolean | boolean/intersection-sphere-sphere | workpiece | ok | 14.5407 |  | 21 | 0.213 | 1308.996939 | 628.318531 | 3 |  |  |
| boolean | boolean/intersection-sphere-sphere | brepkit | ok | 2.1089 |  | 90 | 0.031 | 1308.996939 | 628.318531 | 4 |  |  |
| boolean | boolean/intersection-sphere-sphere | cadrs | ok | 0.0907 | 0.3591 | 2851 | 0.001 | 1308.996939 | 628.318531 | 2 |  |  |
| boolean | boolean/intersection-sphere-sphere | popkern | ok | 17.0874 |  | 18 | 0.250 | 1308.996939 | 628.318531 | 2 |  |  |
| boolean | boolean/intersection-sphere-sphere | ocad | ok | 6.5985 |  | 45 | 0.097 | 1308.996939 | 628.318531 | 3 |  |  |
| boolean | boolean/intersection-sphere-sphere | occtrust | ok | 6.0396 |  | 48 | 0.088 | 1308.996939 | 628.318531 | 3 |  |  |
| boolean | boolean/intersection-sphere-sphere | occt | ok | 9.0189 |  | 32 | 0.132 | 1308.996939 | 628.318531 | 3 |  |  |
| boolean | boolean/union-sphere-sphere | solidcore | ok | 75.6054 |  | 5 | 1.000 | 7068.583471 | 1884.955566 | 2 |  |  |
| boolean | boolean/union-sphere-sphere | springrep | ok | 0.2358 | 0.8581 | 1091 | 0.003 | 7068.583471 | 1884.955592 | 2 |  |  |
| boolean | boolean/union-sphere-sphere | scx | ok | 1.3516 | 4.8557 | 197 | 0.018 | 7068.583471 | 1884.955592 | 2 |  |  |
| boolean | boolean/union-sphere-sphere | workpiece | ok | 15.1845 |  | 21 | 0.201 | 7068.583471 | 1884.955592 | 2 |  |  |
| boolean | boolean/union-sphere-sphere | brepkit | ok | 2.1381 | 7.4182 | 115 | 0.028 | 7068.583471 | 1884.955592 | 4 |  |  |
| boolean | boolean/union-sphere-sphere | cadrs | ok | 0.0985 | 0.4474 | 2399 | 0.001 | 7068.583471 | 1884.955592 | 2 |  |  |
| boolean | boolean/union-sphere-sphere | popkern | ok | 18.1127 |  | 17 | 0.240 | 7068.583471 | 1884.955592 | 2 |  |  |
| boolean | boolean/union-sphere-sphere | ocad | ok | 6.3259 |  | 38 | 0.084 | 7068.583471 | 1884.955592 | 2 |  |  |
| boolean | boolean/union-sphere-sphere | occtrust | ok | 5.9261 |  | 43 | 0.078 | 7068.583472 | 1884.955593 | 2 |  |  |
| boolean | boolean/union-sphere-sphere | occt | ok | 9.7777 |  | 25 | 0.129 | 7068.583472 | 1884.955593 | 2 |  |  |
| step | step/read-cylinder | solidcore | ok | 2.2192 | 16.7610 | 110 | 1.000 | 9424.777961 | 2513.274123 | 3 |  |  |
| step | step/read-cylinder | springrep | ok | 0.1892 | 1.1867 | 1186 | 0.085 | 9424.777961 | 2513.274123 | 3 |  |  |
| step | step/read-cylinder | scx | ok | 1.1776 | 4.0091 | 222 | 0.531 | 9424.777961 | 2513.274123 | 3 |  |  |
| step | step/read-cylinder | workpiece | ok | 0.1871 | 0.7862 | 1315 | 0.084 | 9424.777961 | 2513.274123 | 3 |  |  |
| step | step/read-cylinder | brepkit | ok | 0.0480 | 0.3196 | 4319 | 0.022 | 9424.777961 | 2513.274123 | 3 |  |  |
| step | step/read-cylinder | cadrs | ok | 0.2420 | 4.6192 | 560 | 0.109 | 9424.777961 | 2513.274123 | 3 |  |  |
| step | step/read-cylinder | popkern | ok | 0.2597 | 0.9609 | 1011 | 0.117 | 9424.777961 | 2513.274123 | 3 |  |  |
| step | step/read-cylinder | ocad | ok | 0.0973 | 0.4448 | 2513 | 0.044 | 9424.777961 | 2513.274123 | 3 |  |  |
| step | step/read-cylinder | occtrust | ok | 0.1238 | 0.8952 | 1726 | 0.056 | 9424.777961 | 2513.274123 | 3 |  |  |
| step | step/read-cylinder | occt | ok | 1.1444 | 12.0742 | 188 | 0.516 | 9424.777961 | 2513.274123 | 3 |  |  |
| step | step/write-box | solidcore | ok | 0.2333 | 1.8730 | 970 | 1.000 | 24000.000000 | 5200.000000 | 6 |  |  |
| step | step/write-box | springrep | ok | 0.1041 | 0.6342 | 2107 | 0.446 | 24000.000000 | 5200.000000 | 6 |  |  |
| step | step/write-box | scx | ok | 0.1191 | 1.2212 | 1474 | 0.510 | 24000.000000 | 5200.000000 | 6 |  |  |
| step | step/write-box | workpiece | ok | 0.1224 | 1.2807 | 1550 | 0.525 | 24000.000000 | 5200.000000 | 6 |  |  |
| step | step/write-box | brepkit | ok | 0.0557 | 0.2413 | 3767 | 0.239 | 24000.000000 | 5200.000000 | 6 |  |  |
| step | step/write-box | cadrs | ok | 0.0170 | 0.0610 | 11721 | 0.073 | 24000.000000 | 5200.000000 | 6 |  |  |
| step | step/write-box | popkern | ok | 0.2493 | 6.5464 | 659 | 1.069 | 24000.000000 | 5200.000000 | 6 |  |  |
| step | step/write-box | ocad | ok | 0.0569 | 0.7438 | 3010 | 0.244 | 24000.000000 | 5200.000000 | 6 |  |  |
| step | step/write-box | occtrust | ok | 0.0525 | 0.3814 | 3225 | 0.225 | 24000.000000 | 5200.000000 | 6 |  |  |
| step | step/write-box | occt | ok | 1.1070 | 11.7686 | 158 | 4.745 | 24000.000000 | 5200.000000 | 6 |  |  |
| primitive | primitive/torus | solidcore | ok | 8.7650 |  | 27 | 1.000 | 9869.604401 | 3947.841760 | 1 |  |  |
| primitive | primitive/torus | springrep | ok | 0.0265 | 0.0862 | 7757 | 0.003 | 9869.604401 | 3947.841760 | 1 |  |  |
| primitive | primitive/torus | scx | ok | 0.0278 | 0.1106 | 7263 | 0.003 | 9869.604401 | 3947.841760 | 1 |  |  |
| primitive | primitive/torus | workpiece | ok | 0.0875 | 0.4168 | 2167 | 0.010 | 9869.604401 | 3947.841760 | 1 |  |  |
| primitive | primitive/torus | brepkit | ok | 0.0004 | 0.0010 | 30000 | 0.000 | 9869.604401 | 3947.841760 | 1 |  |  |
| primitive | primitive/torus | cadrs | ok | 0.0057 | 0.0184 | 24555 | 0.001 | 9869.604401 | 3947.841760 | 1 |  |  |
| primitive | primitive/torus | popkern | ok | 0.1751 | 0.6663 | 1304 | 0.020 | 9869.604401 | 3947.841760 | 16 |  |  |
| primitive | primitive/torus | ocad | ok | 0.0006 | 0.0008 | 30000 | 0.000 | 9869.604401 | 3947.841760 | 1 |  |  |
| primitive | primitive/torus | occtrust | ok | 0.0033 | 0.0098 | 30000 | 0.000 | 9869.604401 | 3947.841760 | 1 |  |  |
| primitive | primitive/torus | occt | ok | 0.0032 | 0.0068 | 30000 | 0.000 | 9869.604401 | 3947.841760 | 1 |  |  |

## 峰值 RSS（独立进程，`--memory`，1 轮）

复现：

```sh
cargo xtask perf run --kernel solidcore,springrep,scx,workpiece,brepkit,cadrs,popkern,ocad,occtrust,occt --rounds 1 --memory --out temp/perf/results/ten-kernels-memory
```

| group | case | kernel | status | median ms | p99 ms | n | ratio | volume | area | faces | rss mb | detail |
|---|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| primitive | primitive/box | solidcore | ok | 1.0096 |  | 85 |  | 24000.000000 | 5200.000000 | 6 | 15.17 |  |
| primitive | primitive/box | springrep | ok | 0.0553 | 0.1469 | 1498 |  | 24000.000000 | 5200.000000 | 6 | 4.92 |  |
| primitive | primitive/box | scx | ok | 0.0315 | 0.1348 | 2489 |  | 24000.000000 | 5200.000000 | 6 | 6.92 |  |
| primitive | primitive/box | workpiece | ok | 0.1726 | 0.4079 | 447 |  | 24000.000000 | 5200.000000 | 6 | 4.28 |  |
| primitive | primitive/box | brepkit | ok | 0.0011 | 0.0018 | 10000 |  | 24000.000000 | 5200.000000 | 6 | 3.73 |  |
| primitive | primitive/box | cadrs | ok | 0.0103 | 0.0364 | 7882 |  | 24000.000000 | 5200.000000 | 6 | 4.34 |  |
| primitive | primitive/box | popkern | ok | 0.0458 | 0.1266 | 1851 |  | 24000.000000 | 5200.000000 | 6 | 4.34 |  |
| primitive | primitive/box | ocad | ok | 0.0025 | 0.0070 | 10000 |  | 24000.000000 | 5200.000000 | 6 | 3.80 |  |
| primitive | primitive/box | occtrust | ok | 0.0170 | 0.0460 | 3904 |  | 24000.000000 | 5200.000000 | 6 | 4.50 |  |
| primitive | primitive/box | occt | ok | 0.0164 | 0.0591 | 3748 |  | 24000.000000 | 5200.000000 | 6 | 5.23 |  |
| boolean | boolean/box-cut-through-cylinder | solidcore | ok | 4.6488 |  | 21 |  | 22429.203673 | 5671.238898 | 7 | 22.78 |  |
| boolean | boolean/box-cut-through-cylinder | springrep | ok | 0.3192 | 9.4987 | 135 |  | 22429.203673 | 5671.238898 | 7 | 6.47 |  |
| boolean | boolean/box-cut-through-cylinder | scx | ok | 0.2687 | 1.9992 | 264 |  | 22429.203673 | 5671.238898 | 7 | 11.45 |  |
| boolean | boolean/box-cut-through-cylinder | workpiece | ok | 1.4186 |  | 67 |  | 22429.203673 | 5671.238898 | 7 | 4.94 |  |
| boolean | boolean/box-cut-through-cylinder | brepkit | ok | 0.7534 | 1.2406 | 124 |  | 22429.203673 | 5671.238898 | 7 | 8.23 |  |
| boolean | boolean/box-cut-through-cylinder | cadrs | ok | 0.0435 | 0.1629 | 1975 |  | 22429.203673 | 5671.238898 | 7 | 5.81 |  |
| boolean | boolean/box-cut-through-cylinder | popkern | ok | 7.6324 |  | 13 |  | 22429.203673 | 5671.238898 | 7 | 12.31 |  |
| boolean | boolean/box-cut-through-cylinder | ocad | ok | 0.9777 |  | 96 |  | 22429.203673 | 5671.238898 | 7 | 5.97 |  |
| boolean | boolean/box-cut-through-cylinder | occtrust | ok | 0.6485 | 1.4227 | 144 |  | 22429.203673 | 5671.238898 | 7 | 8.97 |  |
| boolean | boolean/box-cut-through-cylinder | occt | ok | 1.8865 |  | 44 |  | 22429.203673 | 5671.238898 | 7 | 10.81 |  |
| boolean | boolean/difference-box-torus | solidcore | ok | 36.7604 |  | 3 |  | 23111.735604 | 5415.185146 | 8 | 26.03 |  |
| boolean | boolean/difference-box-torus | springrep | ok | 0.3196 | 1.1710 | 246 |  | 23111.735604 | 5415.185146 | 8 | 6.67 |  |
| boolean | boolean/difference-box-torus | scx | ok | 0.4304 | 1.1643 | 200 |  | 23111.735604 | 5415.185146 | 8 | 11.44 |  |
| boolean | boolean/difference-box-torus | workpiece | ok | 13.0072 |  | 8 |  | 23111.735604 | 5415.185146 | 8 | 4.59 |  |
| boolean | boolean/difference-box-torus | brepkit | ok | 0.6877 | 1.2146 | 135 |  | 23111.735604 | 5415.185146 | 8 | 8.11 |  |
| boolean | boolean/difference-box-torus | cadrs | ok | 0.2501 | 0.5652 | 364 |  | 23111.735604 | 5415.185146 | 8 | 7.20 |  |
| boolean | boolean/difference-box-torus | popkern | ok | 115.0693 |  | 1 |  | 23111.735604 | 5415.185146 | 9 | 130.94 |  |
| boolean | boolean/difference-box-torus | ocad | ok | 1.2225 |  | 77 |  | 23111.735604 | 5415.185146 | 8 | 5.95 |  |
| boolean | boolean/difference-box-torus | occtrust | ok | 0.8059 | 1.7716 | 114 |  | 23111.735604 | 5415.185146 | 8 | 9.56 |  |
| boolean | boolean/difference-box-torus | occt | ok | 1.6905 |  | 57 |  | 23111.735604 | 5415.185146 | 8 | 10.66 |  |
| blend | blend/chamfer-box-edge | solidcore | ok | 6.1431 |  | 17 |  | 23920.000000 | 5149.137085 | 7 | 25.77 |  |
| blend | blend/chamfer-box-edge | springrep | ok | 0.1281 | 0.4929 | 627 |  | 23920.000000 | 5149.137085 | 7 | 6.25 |  |
| blend | blend/chamfer-box-edge | scx | ok | 0.3712 | 4.2906 | 151 |  | 23920.000000 | 5149.137085 | 7 | 14.91 |  |
| blend | blend/chamfer-box-edge | workpiece | ok | 1.2842 |  | 58 |  | 23920.000000 | 5149.137085 | 7 | 5.81 |  |
| blend | blend/chamfer-box-edge | brepkit | unsupported |  |  | 0 |  |  |  |  | 1.66 | missing operations: chamfer |
| blend | blend/chamfer-box-edge | cadrs | unsupported |  |  | 0 |  |  |  |  | 1.67 | missing operations: chamfer |
| blend | blend/chamfer-box-edge | popkern | unsupported |  |  | 0 |  |  |  |  | 1.69 | missing operations: chamfer |
| blend | blend/chamfer-box-edge | ocad | unsupported |  |  | 0 |  |  |  |  | 2.44 | missing operations: chamfer |
| blend | blend/chamfer-box-edge | occtrust | ok | 0.1119 | 0.3683 | 611 |  | 23920.000000 | 5149.137085 | 7 | 5.39 |  |
| blend | blend/chamfer-box-edge | occt | ok | 0.5363 | 1.6886 | 157 |  | 23920.000000 | 5149.137085 | 7 | 7.62 |  |
| primitive | primitive/cone-frustum | solidcore | ok | 4.7236 |  | 21 |  | 3665.191429 | 1364.182957 | 3 | 25.23 |  |
| primitive | primitive/cone-frustum | springrep | ok | 0.0351 | 0.1246 | 2360 |  | 3665.191429 | 1364.182957 | 3 | 4.80 |  |
| primitive | primitive/cone-frustum | scx | ok | 0.0555 | 0.1795 | 1565 |  | 3665.191429 | 1364.182957 | 3 | 7.19 |  |
| primitive | primitive/cone-frustum | workpiece | ok | 0.1358 | 0.3190 | 598 |  | 3665.191429 | 1364.182957 | 3 | 4.14 |  |
| primitive | primitive/cone-frustum | brepkit | ok | 0.0006 | 0.0008 | 10000 |  | 3665.191429 | 1364.182957 | 3 | 3.62 |  |
| primitive | primitive/cone-frustum | cadrs | ok | 0.0094 | 0.0423 | 5542 |  | 3665.191429 | 1364.182957 | 3 | 4.33 |  |
| primitive | primitive/cone-frustum | popkern | unsupported |  |  | 0 |  |  |  |  | 1.84 | missing operations: cone |
| primitive | primitive/cone-frustum | ocad | ok | 0.0009 | 0.0012 | 10000 |  | 3665.191429 | 1364.182957 | 3 | 3.67 |  |
| primitive | primitive/cone-frustum | occtrust | ok | 0.0055 | 0.0096 | 10000 |  | 3665.191429 | 1364.182957 | 3 | 4.75 |  |
| primitive | primitive/cone-frustum | occt | ok | 0.0053 | 0.0121 | 10000 |  | 3665.191429 | 1364.182957 | 3 | 5.53 |  |
| primitive | primitive/cylinder | solidcore | ok | 3.0878 |  | 33 |  | 1570.796327 | 785.398163 | 3 | 23.52 |  |
| primitive | primitive/cylinder | springrep | ok | 0.0286 | 0.1116 | 2793 |  | 1570.796327 | 785.398163 | 3 | 4.70 |  |
| primitive | primitive/cylinder | scx | ok | 0.0402 | 0.1056 | 2193 |  | 1570.796327 | 785.398163 | 3 | 7.20 |  |
| primitive | primitive/cylinder | workpiece | ok | 0.1164 | 0.2336 | 729 |  | 1570.796327 | 785.398163 | 3 | 4.05 |  |
| primitive | primitive/cylinder | brepkit | ok | 0.0006 | 0.0008 | 10000 |  | 1570.796327 | 785.398163 | 3 | 3.75 |  |
| primitive | primitive/cylinder | cadrs | ok | 0.0039 | 0.0110 | 10000 |  | 1570.796327 | 785.398163 | 3 | 4.58 |  |
| primitive | primitive/cylinder | popkern | ok | 0.0037 | 0.0103 | 10000 |  | 1570.796327 | 785.398163 | 3 | 6.88 |  |
| primitive | primitive/cylinder | ocad | ok | 0.0009 | 0.0011 | 10000 |  | 1570.796327 | 785.398163 | 3 | 3.53 |  |
| primitive | primitive/cylinder | occtrust | ok | 0.0055 | 0.0102 | 10000 |  | 1570.796327 | 785.398163 | 3 | 4.67 |  |
| primitive | primitive/cylinder | occt | ok | 0.0053 | 0.0160 | 10000 |  | 1570.796327 | 785.398163 | 3 | 5.48 |  |
| boolean | boolean/difference-cylinder-tube | solidcore | ok | 4.1399 |  | 24 |  | 4712.388980 | 2356.194490 | 4 | 22.17 |  |
| boolean | boolean/difference-cylinder-tube | springrep | ok | 0.4975 | 0.9477 | 184 |  | 4712.388980 | 2356.194490 | 4 | 6.56 |  |
| boolean | boolean/difference-cylinder-tube | scx | ok | 0.2620 | 0.6251 | 337 |  | 4712.388980 | 2356.194490 | 4 | 10.84 |  |
| boolean | boolean/difference-cylinder-tube | workpiece | ok | 1.5679 |  | 61 |  | 4712.388980 | 2356.194490 | 4 | 4.64 |  |
| boolean | boolean/difference-cylinder-tube | brepkit | ok | 0.6171 | 1.8945 | 144 |  | 4712.388980 | 2356.194490 | 4 | 7.95 |  |
| boolean | boolean/difference-cylinder-tube | cadrs | ok | 0.3397 | 0.7123 | 270 |  | 4712.388980 | 2356.194490 | 4 | 7.97 |  |
| boolean | boolean/difference-cylinder-tube | popkern | ok | 8.1795 |  | 13 |  | 4712.388980 | 2356.194490 | 4 | 13.03 |  |
| boolean | boolean/difference-cylinder-tube | ocad | ok | 0.7912 | 1.3410 | 119 |  | 4712.388980 | 2356.194490 | 4 | 5.38 |  |
| boolean | boolean/difference-cylinder-tube | occtrust | ok | 0.5779 | 1.0025 | 160 |  | 4712.388980 | 2356.194490 | 4 | 8.98 |  |
| boolean | boolean/difference-cylinder-tube | occt | ok | 1.5467 |  | 63 |  | 4712.388980 | 2356.194490 | 4 | 10.88 |  |
| blend | blend/fillet-box-edge | solidcore | ok | 1.5017 |  | 56 |  | 23965.663706 | 5163.946891 | 7 | 20.09 |  |
| blend | blend/fillet-box-edge | springrep | ok | 0.1544 | 0.4768 | 550 |  | 23965.663706 | 5163.946891 | 7 | 6.41 |  |
| blend | blend/fillet-box-edge | scx | ok | 0.4277 | 8.3827 | 123 |  | 23965.663706 | 5163.946891 | 7 | 14.92 |  |
| blend | blend/fillet-box-edge | workpiece | ok | 1.3124 |  | 68 |  | 23965.663706 | 5163.946891 | 7 | 5.77 |  |
| blend | blend/fillet-box-edge | brepkit | unsupported |  |  | 0 |  |  |  |  | 1.66 | missing operations: fillet |
| blend | blend/fillet-box-edge | cadrs | unsupported |  |  | 0 |  |  |  |  | 1.64 | missing operations: fillet |
| blend | blend/fillet-box-edge | popkern | unsupported |  |  | 0 |  |  |  |  | 1.69 | missing operations: fillet |
| blend | blend/fillet-box-edge | ocad | unsupported |  |  | 0 |  |  |  |  | 2.38 | missing operations: fillet |
| blend | blend/fillet-box-edge | occtrust | ok | 0.1797 | 0.3718 | 433 |  | 23965.663706 | 5163.946891 | 7 | 5.50 |  |
| blend | blend/fillet-box-edge | occt | ok | 0.5412 | 0.9284 | 169 |  | 23965.663706 | 5163.946891 | 7 | 7.64 |  |
| primitive | primitive/sphere | solidcore | ok | 5.6791 |  | 18 |  | 4188.790205 | 1256.637061 | 1 | 25.55 |  |
| primitive | primitive/sphere | springrep | ok | 0.0179 | 0.0538 | 4759 |  | 4188.790205 | 1256.637061 | 1 | 4.59 |  |
| primitive | primitive/sphere | scx | ok | 0.0264 | 0.0653 | 3378 |  | 4188.790205 | 1256.637061 | 1 | 6.27 |  |
| primitive | primitive/sphere | workpiece | ok | 0.0838 | 0.3041 | 970 |  | 4188.790205 | 1256.637061 | 1 | 4.03 |  |
| primitive | primitive/sphere | brepkit | ok | 0.0005 | 0.0007 | 10000 |  | 4188.790205 | 1256.637061 | 2 | 3.64 |  |
| primitive | primitive/sphere | cadrs | ok | 0.0040 | 0.0079 | 10000 |  | 4188.790205 | 1256.637061 | 1 | 4.33 |  |
| primitive | primitive/sphere | popkern | ok | 0.0039 | 0.0079 | 10000 |  | 4188.790205 | 1256.637061 | 1 | 143.53 |  |
| primitive | primitive/sphere | ocad | ok | 0.0007 | 0.0009 | 10000 |  | 4188.790205 | 1256.637061 | 1 | 3.59 |  |
| primitive | primitive/sphere | occtrust | ok | 0.0039 | 0.0062 | 10000 |  | 4188.790205 | 1256.637061 | 1 | 4.56 |  |
| primitive | primitive/sphere | occt | ok | 0.0037 | 0.0112 | 10000 |  | 4188.790205 | 1256.637061 | 1 | 5.38 |  |
| boolean | boolean/intersection-sphere-box | solidcore | ok | 17.6289 |  | 6 |  | 523.598776 | 392.699082 | 4 | 25.56 |  |
| boolean | boolean/intersection-sphere-box | springrep | ok | 0.3222 | 0.7090 | 285 |  | 523.598776 | 392.699082 | 4 | 6.14 |  |
| boolean | boolean/intersection-sphere-box | scx | ok | 0.6600 | 1.5420 | 135 |  | 523.598776 | 392.699082 | 4 | 11.45 |  |
| boolean | boolean/intersection-sphere-box | workpiece | ok | 4.3008 |  | 24 |  | 523.598776 | 392.699082 | 4 | 4.62 |  |
| boolean | boolean/intersection-sphere-box | brepkit | ok | 0.0100 | 0.0310 | 5038 |  | 523.598776 | 392.699082 | 4 | 5.73 |  |
| boolean | boolean/intersection-sphere-box | cadrs | ok | 0.3066 | 0.8189 | 273 |  | 523.598776 | 392.699082 | 4 | 6.62 |  |
| boolean | boolean/intersection-sphere-box | popkern | ok | 17.1123 |  | 6 |  | 523.598776 | 392.699082 | 4 | 55.69 |  |
| boolean | boolean/intersection-sphere-box | ocad | ok | 2.0814 |  | 49 |  | 523.598776 | 392.699082 | 4 | 7.39 |  |
| boolean | boolean/intersection-sphere-box | occtrust | ok | 1.4863 |  | 65 |  | 523.598776 | 392.699082 | 4 | 9.95 |  |
| boolean | boolean/intersection-sphere-box | occt | ok | 2.2793 |  | 43 |  | 523.598776 | 392.699082 | 4 | 10.78 |  |
| boolean | boolean/difference-sphere-cylinder | solidcore | ok | 6.1720 |  | 16 |  | 2720.699046 | 1632.419428 | 2 | 25.66 |  |
| boolean | boolean/difference-sphere-cylinder | springrep | ok | 0.2551 | 0.5152 | 355 |  | 2720.699046 | 1632.419428 | 2 | 5.67 |  |
| boolean | boolean/difference-sphere-cylinder | scx | ok | 0.6354 | 1.1774 | 143 |  | 2720.699046 | 1632.419428 | 2 | 11.17 |  |
| boolean | boolean/difference-sphere-cylinder | workpiece | ok | 3.9611 |  | 25 |  | 2720.699046 | 1632.419428 | 2 | 4.47 |  |
| boolean | boolean/difference-sphere-cylinder | brepkit | ok | 1.0685 |  | 85 |  | 2720.699046 | 1632.419428 | 3 | 7.91 |  |
| boolean | boolean/difference-sphere-cylinder | cadrs | ok | 0.1466 | 0.4042 | 611 |  | 2720.699046 | 1632.419428 | 2 | 5.52 |  |
| boolean | boolean/difference-sphere-cylinder | popkern | ok | 16.6547 |  | 6 |  | 2720.699046 | 1632.419428 | 2 | 129.58 |  |
| boolean | boolean/difference-sphere-cylinder | ocad | ok | 2.7052 |  | 28 |  | 2720.699046 | 1632.419428 | 2 | 8.78 |  |
| boolean | boolean/difference-sphere-cylinder | occtrust | ok | 0.8935 | 1.8022 | 101 |  | 2720.699046 | 1632.419428 | 2 | 9.52 |  |
| boolean | boolean/difference-sphere-cylinder | occt | ok | 1.4919 |  | 46 |  | 2720.699046 | 1632.419428 | 2 | 10.59 |  |
| boolean | boolean/intersection-sphere-cylinder | solidcore | ok | 6.2002 |  | 16 |  | 1468.091158 | 712.497252 | 3 | 27.34 |  |
| boolean | boolean/intersection-sphere-cylinder | springrep | ok | 0.4030 | 0.8825 | 232 |  | 1468.091158 | 712.497252 | 3 | 6.47 |  |
| boolean | boolean/intersection-sphere-cylinder | scx | ok | 0.6248 | 1.5137 | 147 |  | 1468.091158 | 712.497252 | 3 | 11.20 |  |
| boolean | boolean/intersection-sphere-cylinder | workpiece | ok | 3.7459 |  | 26 |  | 1468.091158 | 712.497252 | 3 | 4.50 |  |
| boolean | boolean/intersection-sphere-cylinder | brepkit | ok | 1.0940 |  | 39 |  | 1468.091158 | 712.497252 | 3 | 7.66 |  |
| boolean | boolean/intersection-sphere-cylinder | cadrs | ok | 0.1515 | 0.3637 | 604 |  | 1468.091158 | 712.497252 | 3 | 5.56 |  |
| boolean | boolean/intersection-sphere-cylinder | popkern | ok | 16.2203 |  | 7 |  | 1468.091158 | 712.497252 | 3 | 24.80 |  |
| boolean | boolean/intersection-sphere-cylinder | ocad | ok | 2.3191 |  | 42 |  | 1468.091158 | 712.497252 | 3 | 9.05 |  |
| boolean | boolean/intersection-sphere-cylinder | occtrust | ok | 0.8962 | 1.8126 | 101 |  | 1468.091158 | 712.497252 | 3 | 9.66 |  |
| boolean | boolean/intersection-sphere-cylinder | occt | ok | 1.4286 |  | 66 |  | 1468.091158 | 712.497252 | 3 | 10.81 |  |
| boolean | boolean/difference-sphere-sphere | solidcore | ok | 78.4806 |  | 2 |  | 2879.793266 | 1256.637061 | 2 | 29.02 |  |
| boolean | boolean/difference-sphere-sphere | springrep | ok | 0.2204 | 1.2645 | 362 |  | 2879.793266 | 1256.637061 | 2 | 5.78 |  |
| boolean | boolean/difference-sphere-sphere | scx | ok | 1.2621 |  | 63 |  | 2879.793266 | 1256.637061 | 2 | 11.52 |  |
| boolean | boolean/difference-sphere-sphere | workpiece | ok | 15.5840 |  | 7 |  | 2879.793266 | 1256.637061 | 2 | 8.56 |  |
| boolean | boolean/difference-sphere-sphere | brepkit | ok | 2.3020 |  | 37 |  | 2879.793266 | 1256.637061 | 4 | 11.00 |  |
| boolean | boolean/difference-sphere-sphere | cadrs | ok | 0.0966 | 0.2894 | 938 |  | 2879.793266 | 1256.637061 | 2 | 5.52 |  |
| boolean | boolean/difference-sphere-sphere | popkern | ok | 16.9565 |  | 4 |  | 2879.793266 | 1256.637061 | 2 | 151.03 |  |
| boolean | boolean/difference-sphere-sphere | ocad | ok | 6.4582 |  | 16 |  | 2879.793266 | 1256.637061 | 2 | 10.02 |  |
| boolean | boolean/difference-sphere-sphere | occtrust | ok | 5.9211 |  | 17 |  | 2879.793267 | 1256.637062 | 2 | 10.36 |  |
| boolean | boolean/difference-sphere-sphere | occt | ok | 9.5563 |  | 11 |  | 2879.793267 | 1256.637062 | 2 | 10.19 |  |
| boolean | boolean/intersection-sphere-sphere | solidcore | ok | 78.4778 |  | 2 |  | 1308.996939 | 628.318557 | 3 | 28.08 |  |
| boolean | boolean/intersection-sphere-sphere | springrep | ok | 0.2160 | 0.6075 | 412 |  | 1308.996939 | 628.318531 | 2 | 5.61 |  |
| boolean | boolean/intersection-sphere-sphere | scx | ok | 1.9058 |  | 49 |  | 1308.996939 | 628.318531 | 2 | 11.17 |  |
| boolean | boolean/intersection-sphere-sphere | workpiece | ok | 15.7127 |  | 6 |  | 1308.996939 | 628.318531 | 3 | 7.55 |  |
| boolean | boolean/intersection-sphere-sphere | brepkit | ok | 19.9754 |  | 7 |  | 1308.996939 | 628.318531 | 4 | 9.42 |  |
| boolean | boolean/intersection-sphere-sphere | cadrs | ok | 0.1005 | 1.2948 | 357 |  | 1308.996939 | 628.318531 | 2 | 5.45 |  |
| boolean | boolean/intersection-sphere-sphere | popkern | ok | 48.1056 |  | 3 |  | 1308.996939 | 628.318531 | 2 | 87.72 |  |
| boolean | boolean/intersection-sphere-sphere | ocad | ok | 5.9662 |  | 17 |  | 1308.996939 | 628.318531 | 3 | 9.64 |  |
| boolean | boolean/intersection-sphere-sphere | occtrust | ok | 6.0268 |  | 16 |  | 1308.996939 | 628.318531 | 3 | 10.61 |  |
| boolean | boolean/intersection-sphere-sphere | occt | ok | 10.8906 |  | 9 |  | 1308.996939 | 628.318531 | 3 | 10.17 |  |
| boolean | boolean/union-sphere-sphere | solidcore | ok | 74.1505 |  | 2 |  | 7068.583471 | 1884.955566 | 2 | 28.80 |  |
| boolean | boolean/union-sphere-sphere | springrep | ok | 0.2331 | 0.7638 | 377 |  | 7068.583471 | 1884.955592 | 2 | 5.80 |  |
| boolean | boolean/union-sphere-sphere | scx | ok | 1.4450 |  | 67 |  | 7068.583471 | 1884.955592 | 2 | 11.62 |  |
| boolean | boolean/union-sphere-sphere | workpiece | ok | 15.0482 |  | 7 |  | 7068.583471 | 1884.955592 | 2 | 8.33 |  |
| boolean | boolean/union-sphere-sphere | brepkit | ok | 1.9122 |  | 50 |  | 7068.583471 | 1884.955592 | 4 | 9.84 |  |
| boolean | boolean/union-sphere-sphere | cadrs | ok | 0.1015 | 0.3354 | 897 |  | 7068.583471 | 1884.955592 | 2 | 5.45 |  |
| boolean | boolean/union-sphere-sphere | popkern | ok | 17.1227 |  | 6 |  | 7068.583471 | 1884.955592 | 2 | 201.45 |  |
| boolean | boolean/union-sphere-sphere | ocad | ok | 6.5065 |  | 16 |  | 7068.583471 | 1884.955592 | 2 | 10.39 |  |
| boolean | boolean/union-sphere-sphere | occtrust | ok | 6.0289 |  | 17 |  | 7068.583472 | 1884.955593 | 2 | 10.47 |  |
| boolean | boolean/union-sphere-sphere | occt | ok | 9.5809 |  | 11 |  | 7068.583472 | 1884.955593 | 2 | 10.30 |  |
| step | step/read-cylinder | solidcore | ok | 2.1879 |  | 44 |  | 9424.777961 | 2513.274123 | 3 | 19.27 |  |
| step | step/read-cylinder | springrep | ok | 0.1910 | 0.4662 | 463 |  | 9424.777961 | 2513.274123 | 3 | 5.91 |  |
| step | step/read-cylinder | scx | ok | 1.1769 |  | 81 |  | 9424.777961 | 2513.274123 | 3 | 9.48 |  |
| step | step/read-cylinder | workpiece | ok | 0.1866 | 0.5268 | 477 |  | 9424.777961 | 2513.274123 | 3 | 3.30 |  |
| step | step/read-cylinder | brepkit | ok | 0.0480 | 0.1316 | 1875 |  | 9424.777961 | 2513.274123 | 3 | 4.14 |  |
| step | step/read-cylinder | cadrs | ok | 0.1410 | 0.3397 | 638 |  | 9424.777961 | 2513.274123 | 3 | 4.95 |  |
| step | step/read-cylinder | popkern | ok | 0.2628 | 0.6669 | 351 |  | 9424.777961 | 2513.274123 | 3 | 23.98 |  |
| step | step/read-cylinder | ocad | ok | 0.1047 | 0.6793 | 696 |  | 9424.777961 | 2513.274123 | 3 | 6.45 |  |
| step | step/read-cylinder | occtrust | ok | 0.1268 | 0.3170 | 715 |  | 9424.777961 | 2513.274123 | 3 | 5.77 |  |
| step | step/read-cylinder | occt | ok | 1.2188 |  | 75 |  | 9424.777961 | 2513.274123 | 3 | 11.70 |  |
| step | step/write-box | solidcore | ok | 0.2480 | 0.7773 | 365 |  | 24000.000000 | 5200.000000 | 6 | 16.94 |  |
| step | step/write-box | springrep | ok | 0.1069 | 0.2493 | 836 |  | 24000.000000 | 5200.000000 | 6 | 6.00 |  |
| step | step/write-box | scx | ok | 0.1193 | 0.2545 | 679 |  | 24000.000000 | 5200.000000 | 6 | 9.28 |  |
| step | step/write-box | workpiece | ok | 0.1245 | 0.2501 | 737 |  | 24000.000000 | 5200.000000 | 6 | 4.78 |  |
| step | step/write-box | brepkit | ok | 0.0560 | 0.1198 | 1689 |  | 24000.000000 | 5200.000000 | 6 | 4.27 |  |
| step | step/write-box | cadrs | ok | 0.0169 | 0.0362 | 5577 |  | 24000.000000 | 5200.000000 | 6 | 5.48 |  |
| step | step/write-box | popkern | ok | 0.2580 | 0.4316 | 363 |  | 24000.000000 | 5200.000000 | 6 | 5.72 |  |
| step | step/write-box | ocad | ok | 0.0577 | 0.1320 | 1596 |  | 24000.000000 | 5200.000000 | 6 | 6.06 |  |
| step | step/write-box | occtrust | ok | 0.0537 | 0.1278 | 1742 |  | 24000.000000 | 5200.000000 | 6 | 5.05 |  |
| step | step/write-box | occt | ok | 1.1279 |  | 85 |  | 24000.000000 | 5200.000000 | 6 | 13.25 |  |
| primitive | primitive/torus | solidcore | ok | 8.0245 |  | 13 |  | 9869.604401 | 3947.841760 | 1 | 30.05 |  |
| primitive | primitive/torus | springrep | ok | 0.0266 | 0.0650 | 3368 |  | 9869.604401 | 3947.841760 | 1 | 4.39 |  |
| primitive | primitive/torus | scx | ok | 0.0280 | 0.0635 | 3225 |  | 9869.604401 | 3947.841760 | 1 | 6.27 |  |
| primitive | primitive/torus | workpiece | ok | 0.0892 | 0.1703 | 972 |  | 9869.604401 | 3947.841760 | 1 | 4.08 |  |
| primitive | primitive/torus | brepkit | ok | 0.0004 | 0.0013 | 10000 |  | 9869.604401 | 3947.841760 | 1 | 3.44 |  |
| primitive | primitive/torus | cadrs | ok | 0.0059 | 0.0168 | 10000 |  | 9869.604401 | 3947.841760 | 1 | 4.44 |  |
| primitive | primitive/torus | popkern | ok | 0.1800 | 0.3649 | 500 |  | 9869.604401 | 3947.841760 | 16 | 244.30 |  |
| primitive | primitive/torus | ocad | ok | 0.0006 | 0.0008 | 10000 |  | 9869.604401 | 3947.841760 | 1 | 3.59 |  |
| primitive | primitive/torus | occtrust | ok | 0.0033 | 0.0145 | 10000 |  | 9869.604401 | 3947.841760 | 1 | 4.53 |  |
| primitive | primitive/torus | occt | ok | 0.0033 | 0.0095 | 10000 |  | 9869.604401 | 3947.841760 | 1 | 5.31 |  |

## 备注

- `unsupported` 行表示该内核未实现对应用例所需操作；`n` 为完成的计时迭代数，`ratio` 为该内核中位数除以基线中位数。
- 所有 `ok` 行都通过了用例声明的闭式体积/面积真值与有效性/闭合性检查；拓扑计数只作记录。
- 该台账来自一次本地 macOS 运行，用于记录 9 个 Rust 内核加 OCCT 8.0.2 参考列同轮跑通；Linux 实测与 STEP 写出的独立/交叉读取器验证仍待完成。
- `occtrust` 的 `verify` 在遇到上游未移植的精确 pcurve 自交检查时按上游测试惯例退回仅拓扑控制并在 `check_notes` 记录跳过项（见 `docs/perf-compare-design.md` §5）。
