# cadperf results — 2026-12-24 macOS aarch64（含 OCCT 8.0.2 参考列）

- 运行时间（UTC）: 2026-12-23T17:32:45Z
- 提交: `793af9a2161e330606517a2558753d736a28823e`（工作区干净: True）
- 平台: `macos/aarch64`，`Darwin alexdeMacBook-Pro.local 24.6.0 Darwin Kernel Version 24.6.0: Mon Jan 19 22:00:55 PST 2026; root:xnu-11417.140.69.708.3~1/RELEASE_ARM64_T6000 arm64`
- 驱动工具链: `rustc 1.99.1 (58cf8f9c3 2026-10-13)`（`scx` 适配器按 `kernel.toml` 使用 Rust 1.100.0 构建）
- 用例集哈希: `d072938097188b42d2ad374a4a484a90f02a6c1cc209e8431363e5e23008f23a`
- 线程基线: 1 线程；环境变量 `RAYON_NUM_THREADS=1`, `OMP_NUM_THREADS=1`, `OPENBLAS_NUM_THREADS=1`
- 内核: `solidcore`, `springrep`, `scx`, `workpiece`, `brepkit`, `cadrs`, `popkern`, `ocad`, `occt`
- 说明: 五个通过本地快照路径接入的内核（`solidcore`、`brepkit`、`cadrs`、`popkern`、`workpiece`）由 `docs/perf-compare-design.md` 记录上游 pin，`doctor` 在该工作区显示为 local snapshot (pin unverified)；`ocad` 为本地工作树；`springrep`、`scx` 与 `occt` 为按 pin 拉取的 checkout。
- `occt` 参考列: `lzpel/cadrum` 0.9.3 封装 OCCT 8.0.2（预编译静态库，独立进程，不链接进 ocad）；cadrum 不暴露 BRepCheck，验证以体积/面积/包围盒有限且非零、拓扑计数非空与闭式真值为准，顶点数缺失。
- 原始结果: 本机 `temp/perf/results/nine-kernels/` 与 `temp/perf/results/nine-kernels-memory/`（不随仓库发布；可从本摘要底部的命令复现）。

内核 pin：

  - `solidcore`: `322d81e9dc9ddb5bb946b9bf71af5c892e441794` (Apache-2.0)
  - `springrep`: `8d83a7c4c439da43a594cc2c40150588430a01b6` (MIT OR Apache-2.0)
  - `scx`: `36d592fedeef90859dbf9ffeb058c219f1e52741` (Apache-2.0)
  - `workpiece`: `d952a26cf8a53269cd1fc3c45b6493511156b4a2` (MIT OR Apache-2.0)
  - `brepkit`: `73430e18499116f8d37a69c6c7d6b704e551fb07` (AGPL-3.0-only)
  - `cadrs`: `ab8ddd640ee37b10dc2685bfc239caee9fea5825` (MIT OR Apache-2.0)
  - `popkern`: `f73c97029b0c78c6f6506984a204b87b6585f5a2` (AGPL-3.0-only)
  - `ocad`: `working-tree` (MIT)
  - `occt`: `eec78062bae679cbf4b6645b507fda57005c6253` (MIT + LGPL-2.1-with-OCCT-exception)

## 计时（3 轮，基线 `solidcore`）

复现：

```sh
cargo xtask perf build --id solidcore --id springrep --id scx --id workpiece --id brepkit --id cadrs --id popkern --id ocad --id occt
cargo xtask perf run --kernel solidcore,springrep,scx,workpiece,brepkit,cadrs,popkern,ocad,occt --baseline solidcore --rounds 3 --out temp/perf/results/nine-kernels
```

| group | case | kernel | status | median ms | p99 ms | n | ratio | volume | area | faces | rss mb | detail |
|---|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| primitive | primitive/box | solidcore | ok | 0.8863 | 1.0950 | 326 | 1.000 | 24000.000000 | 5200.000000 | 6 |  |  |
| primitive | primitive/box | springrep | ok | 0.0542 | 0.0751 | 4990 | 0.061 | 24000.000000 | 5200.000000 | 6 |  |  |
| primitive | primitive/box | scx | ok | 0.0309 | 0.0415 | 8569 | 0.035 | 24000.000000 | 5200.000000 | 6 |  |  |
| primitive | primitive/box | workpiece | ok | 0.1716 | 0.2158 | 1459 | 0.194 | 24000.000000 | 5200.000000 | 6 |  |  |
| primitive | primitive/box | brepkit | ok | 0.0011 | 0.0015 | 30000 | 0.001 | 24000.000000 | 5200.000000 | 6 |  |  |
| primitive | primitive/box | cadrs | ok | 0.0101 | 0.0135 | 26437 | 0.011 | 24000.000000 | 5200.000000 | 6 |  |  |
| primitive | primitive/box | popkern | ok | 0.0454 | 0.0624 | 5971 | 0.051 | 24000.000000 | 5200.000000 | 6 |  |  |
| primitive | primitive/box | ocad | ok | 0.0024 | 0.0034 | 30000 | 0.003 | 24000.000000 | 5200.000000 | 6 |  |  |
| primitive | primitive/box | occt | ok | 0.0163 | 0.0220 | 12322 | 0.018 | 24000.000000 | 5200.000000 | 6 |  |  |
| boolean | boolean/box-cut-through-cylinder | solidcore | ok | 3.9390 |  | 74 | 1.000 | 22429.203673 | 5671.238898 | 7 |  |  |
| boolean | boolean/box-cut-through-cylinder | springrep | ok | 0.3056 | 0.3946 | 944 | 0.078 | 22429.203673 | 5671.238898 | 7 |  |  |
| boolean | boolean/box-cut-through-cylinder | scx | ok | 0.2404 | 0.3644 | 1180 | 0.061 | 22429.203673 | 5671.238898 | 7 |  |  |
| boolean | boolean/box-cut-through-cylinder | workpiece | ok | 1.2983 | 1.4239 | 230 | 0.330 | 22429.203673 | 5671.238898 | 7 |  |  |
| boolean | boolean/box-cut-through-cylinder | brepkit | ok | 0.6680 | 2.3831 | 391 | 0.170 | 22429.203673 | 5671.238898 | 7 |  |  |
| boolean | boolean/box-cut-through-cylinder | cadrs | ok | 0.0423 | 0.0624 | 6223 | 0.011 | 22429.203673 | 5671.238898 | 7 |  |  |
| boolean | boolean/box-cut-through-cylinder | popkern | ok | 6.9457 |  | 42 | 1.763 | 22429.203673 | 5671.238898 | 7 |  |  |
| boolean | boolean/box-cut-through-cylinder | ocad | ok | 0.9010 | 1.0374 | 329 | 0.229 | 22429.203673 | 5671.238898 | 7 |  |  |
| boolean | boolean/box-cut-through-cylinder | occt | ok | 1.5727 | 1.8133 | 188 | 0.399 | 22429.203673 | 5671.238898 | 7 |  |  |
| blend | blend/chamfer-box-edge | solidcore | ok | 5.2665 |  | 57 | 1.000 | 23920.000000 | 5149.137085 | 7 |  |  |
| blend | blend/chamfer-box-edge | springrep | ok | 0.1254 | 0.1819 | 2225 | 0.024 | 23920.000000 | 5149.137085 | 7 |  |  |
| blend | blend/chamfer-box-edge | scx | ok | 0.3501 | 0.4909 | 818 | 0.066 | 23920.000000 | 5149.137085 | 7 |  |  |
| blend | blend/chamfer-box-edge | workpiece | ok | 1.2388 | 1.4028 | 224 | 0.235 | 23920.000000 | 5149.137085 | 7 |  |  |
| blend | blend/chamfer-box-edge | brepkit | unsupported |  |  | 0 |  |  |  |  |  | missing operations: chamfer |
| blend | blend/chamfer-box-edge | cadrs | unsupported |  |  | 0 |  |  |  |  |  | missing operations: chamfer |
| blend | blend/chamfer-box-edge | popkern | unsupported |  |  | 0 |  |  |  |  |  | missing operations: chamfer |
| blend | blend/chamfer-box-edge | ocad | unsupported |  |  | 0 |  |  |  |  |  | missing operations: chamfer |
| blend | blend/chamfer-box-edge | occt | ok | 0.5137 | 0.6458 | 568 | 0.098 | 23920.000000 | 5149.137085 | 7 |  |  |
| primitive | primitive/cone-frustum | solidcore | ok | 4.0198 |  | 76 | 1.000 | 3665.191429 | 1364.182957 | 3 |  |  |
| primitive | primitive/cone-frustum | springrep | ok | 0.0358 | 0.0567 | 7489 | 0.009 | 3665.191429 | 1364.182957 | 3 |  |  |
| primitive | primitive/cone-frustum | scx | ok | 0.0553 | 0.0763 | 5128 | 0.014 | 3665.191429 | 1364.182957 | 3 |  |  |
| primitive | primitive/cone-frustum | workpiece | ok | 0.1349 | 0.1800 | 1935 | 0.034 | 3665.191429 | 1364.182957 | 3 |  |  |
| primitive | primitive/cone-frustum | brepkit | ok | 0.0006 | 0.0008 | 30000 | 0.000 | 3665.191429 | 1364.182957 | 3 |  |  |
| primitive | primitive/cone-frustum | cadrs | ok | 0.0088 | 0.0120 | 29710 | 0.002 | 3665.191429 | 1364.182957 | 3 |  |  |
| primitive | primitive/cone-frustum | popkern | unsupported |  |  | 0 |  |  |  |  |  | missing operations: cone |
| primitive | primitive/cone-frustum | ocad | unsupported |  |  | 0 |  |  |  |  |  | missing operations: cone |
| primitive | primitive/cone-frustum | occt | ok | 0.0053 | 0.0064 | 30000 | 0.001 | 3665.191429 | 1364.182957 | 3 |  |  |
| primitive | primitive/cylinder | solidcore | ok | 2.6968 | 2.9356 | 112 | 1.000 | 1570.796327 | 785.398163 | 3 |  |  |
| primitive | primitive/cylinder | springrep | ok | 0.0282 | 0.0411 | 9352 | 0.010 | 1570.796327 | 785.398163 | 3 |  |  |
| primitive | primitive/cylinder | scx | ok | 0.0402 | 0.0577 | 6965 | 0.015 | 1570.796327 | 785.398163 | 3 |  |  |
| primitive | primitive/cylinder | workpiece | ok | 0.1158 | 0.1466 | 2315 | 0.043 | 1570.796327 | 785.398163 | 3 |  |  |
| primitive | primitive/cylinder | brepkit | ok | 0.0006 | 0.0007 | 30000 | 0.000 | 1570.796327 | 785.398163 | 3 |  |  |
| primitive | primitive/cylinder | cadrs | ok | 0.0038 | 0.0050 | 30000 | 0.001 | 1570.796327 | 785.398163 | 3 |  |  |
| primitive | primitive/cylinder | popkern | ok | 0.0037 | 0.0049 | 30000 | 0.001 | 1570.796327 | 785.398163 | 3 |  |  |
| primitive | primitive/cylinder | ocad | ok | 0.0009 | 0.0012 | 30000 | 0.000 | 1570.796327 | 785.398163 | 3 |  |  |
| primitive | primitive/cylinder | occt | ok | 0.0053 | 0.0073 | 30000 | 0.002 | 1570.796327 | 785.398163 | 3 |  |  |
| blend | blend/fillet-box-edge | solidcore | ok | 1.3990 | 1.6765 | 197 | 1.000 | 23965.663706 | 5163.946891 | 7 |  |  |
| blend | blend/fillet-box-edge | springrep | ok | 0.1508 | 0.2143 | 1868 | 0.108 | 23965.663706 | 5163.946891 | 7 |  |  |
| blend | blend/fillet-box-edge | scx | ok | 0.3999 | 0.5547 | 722 | 0.286 | 23965.663706 | 5163.946891 | 7 |  |  |
| blend | blend/fillet-box-edge | workpiece | ok | 1.2648 | 1.3815 | 221 | 0.904 | 23965.663706 | 5163.946891 | 7 |  |  |
| blend | blend/fillet-box-edge | brepkit | unsupported |  |  | 0 |  |  |  |  |  | missing operations: fillet |
| blend | blend/fillet-box-edge | cadrs | unsupported |  |  | 0 |  |  |  |  |  | missing operations: fillet |
| blend | blend/fillet-box-edge | popkern | unsupported |  |  | 0 |  |  |  |  |  | missing operations: fillet |
| blend | blend/fillet-box-edge | ocad | unsupported |  |  | 0 |  |  |  |  |  | missing operations: fillet |
| blend | blend/fillet-box-edge | occt | ok | 0.5356 | 0.6480 | 540 | 0.383 | 23965.663706 | 5163.946891 | 7 |  |  |
| primitive | primitive/sphere | solidcore | ok | 4.5354 |  | 66 | 1.000 | 4188.790205 | 1256.637061 | 1 |  |  |
| primitive | primitive/sphere | springrep | ok | 0.0177 | 0.0244 | 15475 | 0.004 | 4188.790205 | 1256.637061 | 1 |  |  |
| primitive | primitive/sphere | scx | ok | 0.0263 | 0.0364 | 10840 | 0.006 | 4188.790205 | 1256.637061 | 1 |  |  |
| primitive | primitive/sphere | workpiece | ok | 0.0828 | 0.1091 | 3275 | 0.018 | 4188.790205 | 1256.637061 | 1 |  |  |
| primitive | primitive/sphere | brepkit | ok | 0.0005 | 0.0007 | 30000 | 0.000 | 4188.790205 | 1256.637061 | 2 |  |  |
| primitive | primitive/sphere | cadrs | ok | 0.0038 | 0.0053 | 30000 | 0.001 | 4188.790205 | 1256.637061 | 1 |  |  |
| primitive | primitive/sphere | popkern | ok | 0.0038 | 0.0053 | 30000 | 0.001 | 4188.790205 | 1256.637061 | 1 |  |  |
| primitive | primitive/sphere | ocad | ok | 0.0006 | 0.0008 | 30000 | 0.000 | 4188.790205 | 1256.637061 | 1 |  |  |
| primitive | primitive/sphere | occt | ok | 0.0037 | 0.0050 | 30000 | 0.001 | 4188.790205 | 1256.637061 | 1 |  |  |
| step | step/read-cylinder | solidcore | ok | 2.0190 | 2.1943 | 149 | 1.000 | 9424.777961 | 2513.274123 | 3 |  |  |
| step | step/read-cylinder | springrep | ok | 0.1857 | 0.2455 | 1559 | 0.092 | 9424.777961 | 2513.274123 | 3 |  |  |
| step | step/read-cylinder | scx | ok | 1.0536 | 1.2146 | 284 | 0.522 | 9424.777961 | 2513.274123 | 3 |  |  |
| step | step/read-cylinder | workpiece | ok | 0.1836 | 0.2354 | 1589 | 0.091 | 9424.777961 | 2513.274123 | 3 |  |  |
| step | step/read-cylinder | brepkit | ok | 0.0479 | 0.0669 | 6014 | 0.024 | 9424.777961 | 2513.274123 | 3 |  |  |
| step | step/read-cylinder | cadrs | ok | 0.1879 | 0.2313 | 1571 | 0.093 | 9424.777961 | 2513.274123 | 3 |  |  |
| step | step/read-cylinder | popkern | ok | 0.2579 | 0.3023 | 1148 | 0.128 | 9424.777961 | 2513.274123 | 3 |  |  |
| step | step/read-cylinder | ocad | ok | 0.1052 | 0.1663 | 2695 | 0.052 | 9424.777961 | 2513.274123 | 3 |  |  |
| step | step/read-cylinder | occt | ok | 0.9980 | 1.2184 | 297 | 0.494 | 9424.777961 | 2513.274123 | 3 |  |  |
| step | step/write-box | solidcore | ok | 0.2281 | 0.2918 | 1288 | 1.000 | 24000.000000 | 5200.000000 | 6 |  |  |
| step | step/write-box | springrep | ok | 0.1032 | 0.1326 | 2881 | 0.453 | 24000.000000 | 5200.000000 | 6 |  |  |
| step | step/write-box | scx | ok | 0.1189 | 0.1583 | 2160 | 0.521 | 24000.000000 | 5200.000000 | 6 |  |  |
| step | step/write-box | workpiece | ok | 0.1204 | 0.1566 | 2392 | 0.528 | 24000.000000 | 5200.000000 | 6 |  |  |
| step | step/write-box | brepkit | ok | 0.0563 | 0.0718 | 5291 | 0.247 | 24000.000000 | 5200.000000 | 6 |  |  |
| step | step/write-box | cadrs | ok | 0.0169 | 0.0205 | 17419 | 0.074 | 24000.000000 | 5200.000000 | 6 |  |  |
| step | step/write-box | popkern | ok | 0.2452 | 0.2902 | 1195 | 1.075 | 24000.000000 | 5200.000000 | 6 |  |  |
| step | step/write-box | ocad | ok | 0.0567 | 0.0827 | 5168 | 0.249 | 24000.000000 | 5200.000000 | 6 |  |  |
| step | step/write-box | occt | ok | 0.9935 | 1.1282 | 303 | 4.356 | 24000.000000 | 5200.000000 | 6 |  |  |
| primitive | primitive/torus | solidcore | ok | 7.2221 |  | 42 | 1.000 | 9869.604401 | 3947.841760 | 1 |  |  |
| primitive | primitive/torus | springrep | ok | 0.0263 | 0.0318 | 10825 | 0.004 | 9869.604401 | 3947.841760 | 1 |  |  |
| primitive | primitive/torus | scx | ok | 0.0276 | 0.0305 | 10495 | 0.004 | 9869.604401 | 3947.841760 | 1 |  |  |
| primitive | primitive/torus | workpiece | ok | 0.0877 | 0.1083 | 3104 | 0.012 | 9869.604401 | 3947.841760 | 1 |  |  |
| primitive | primitive/torus | brepkit | ok | 0.0004 | 0.0005 | 30000 | 0.000 | 9869.604401 | 3947.841760 | 1 |  |  |
| primitive | primitive/torus | cadrs | ok | 0.0057 | 0.0076 | 30000 | 0.001 | 9869.604401 | 3947.841760 | 1 |  |  |
| primitive | primitive/torus | popkern | ok | 0.1765 | 0.2106 | 1620 | 0.024 | 9869.604401 | 3947.841760 | 16 |  |  |
| primitive | primitive/torus | ocad | unsupported |  |  | 0 |  |  |  |  |  | missing operations: torus |
| primitive | primitive/torus | occt | ok | 0.0032 | 0.0040 | 30000 | 0.000 | 9869.604401 | 3947.841760 | 1 |  |  |

## 峰值 RSS（独立进程，`--memory`，1 轮）

复现：

```sh
cargo xtask perf run --kernel solidcore,springrep,scx,workpiece,brepkit,cadrs,popkern,ocad,occt --rounds 1 --memory --out temp/perf/results/nine-kernels-memory
```

| group | case | kernel | status | median ms | p99 ms | n | ratio | volume | area | faces | rss mb | detail |
|---|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| primitive | primitive/box | solidcore | ok | 0.8910 | 1.1202 | 109 |  | 24000.000000 | 5200.000000 | 6 | 14.72 |  |
| primitive | primitive/box | springrep | ok | 0.0540 | 0.0647 | 1689 |  | 24000.000000 | 5200.000000 | 6 | 4.34 |  |
| primitive | primitive/box | scx | ok | 0.0309 | 0.0350 | 2867 |  | 24000.000000 | 5200.000000 | 6 | 6.44 |  |
| primitive | primitive/box | workpiece | ok | 0.1705 | 0.2088 | 494 |  | 24000.000000 | 5200.000000 | 6 | 3.94 |  |
| primitive | primitive/box | brepkit | ok | 0.0011 | 0.0016 | 10000 |  | 24000.000000 | 5200.000000 | 6 | 3.41 |  |
| primitive | primitive/box | cadrs | ok | 0.0102 | 0.0120 | 8884 |  | 24000.000000 | 5200.000000 | 6 | 4.09 |  |
| primitive | primitive/box | popkern | ok | 0.0454 | 0.0515 | 2011 |  | 24000.000000 | 5200.000000 | 6 | 3.72 |  |
| primitive | primitive/box | ocad | ok | 0.0022 | 0.0030 | 10000 |  | 24000.000000 | 5200.000000 | 6 | 3.38 |  |
| primitive | primitive/box | occt | ok | 0.0163 | 0.0196 | 4144 |  | 24000.000000 | 5200.000000 | 6 | 5.06 |  |
| boolean | boolean/box-cut-through-cylinder | solidcore | ok | 3.8695 |  | 25 |  | 22429.203673 | 5671.238898 | 7 | 22.72 |  |
| boolean | boolean/box-cut-through-cylinder | springrep | ok | 0.3059 | 0.3672 | 317 |  | 22429.203673 | 5671.238898 | 7 | 5.92 |  |
| boolean | boolean/box-cut-through-cylinder | scx | ok | 0.2370 | 0.3174 | 408 |  | 22429.203673 | 5671.238898 | 7 | 10.91 |  |
| boolean | boolean/box-cut-through-cylinder | workpiece | ok | 1.2813 |  | 78 |  | 22429.203673 | 5671.238898 | 7 | 4.39 |  |
| boolean | boolean/box-cut-through-cylinder | brepkit | ok | 0.6479 | 0.7581 | 149 |  | 22429.203673 | 5671.238898 | 7 | 8.09 |  |
| boolean | boolean/box-cut-through-cylinder | cadrs | ok | 0.0422 | 0.0486 | 2277 |  | 22429.203673 | 5671.238898 | 7 | 5.33 |  |
| boolean | boolean/box-cut-through-cylinder | popkern | ok | 6.7154 |  | 15 |  | 22429.203673 | 5671.238898 | 7 | 12.20 |  |
| boolean | boolean/box-cut-through-cylinder | ocad | ok | 0.8819 | 0.9947 | 114 |  | 22429.203673 | 5671.238898 | 7 | 5.16 |  |
| boolean | boolean/box-cut-through-cylinder | occt | ok | 1.4562 |  | 66 |  | 22429.203673 | 5671.238898 | 7 | 9.19 |  |
| blend | blend/chamfer-box-edge | solidcore | ok | 5.0022 |  | 20 |  | 23920.000000 | 5149.137085 | 7 | 25.31 |  |
| blend | blend/chamfer-box-edge | springrep | ok | 0.1263 | 0.1852 | 740 |  | 23920.000000 | 5149.137085 | 7 | 6.08 |  |
| blend | blend/chamfer-box-edge | scx | ok | 0.3474 | 0.4548 | 281 |  | 23920.000000 | 5149.137085 | 7 | 14.30 |  |
| blend | blend/chamfer-box-edge | workpiece | ok | 1.2263 |  | 76 |  | 23920.000000 | 5149.137085 | 7 | 5.34 |  |
| blend | blend/chamfer-box-edge | brepkit | unsupported |  |  | 0 |  |  |  |  | 1.66 | missing operations: chamfer |
| blend | blend/chamfer-box-edge | cadrs | unsupported |  |  | 0 |  |  |  |  | 1.58 | missing operations: chamfer |
| blend | blend/chamfer-box-edge | popkern | unsupported |  |  | 0 |  |  |  |  | 1.66 | missing operations: chamfer |
| blend | blend/chamfer-box-edge | ocad | unsupported |  |  | 0 |  |  |  |  | 2.38 | missing operations: chamfer |
| blend | blend/chamfer-box-edge | occt | ok | 0.5165 | 0.6780 | 189 |  | 23920.000000 | 5149.137085 | 7 | 7.11 |  |
| primitive | primitive/cone-frustum | solidcore | ok | 4.1324 |  | 25 |  | 3665.191429 | 1364.182957 | 3 | 25.64 |  |
| primitive | primitive/cone-frustum | springrep | ok | 0.0355 | 0.0436 | 2551 |  | 3665.191429 | 1364.182957 | 3 | 4.53 |  |
| primitive | primitive/cone-frustum | scx | ok | 0.0554 | 0.0644 | 1723 |  | 3665.191429 | 1364.182957 | 3 | 6.84 |  |
| primitive | primitive/cone-frustum | workpiece | ok | 0.1332 | 0.1615 | 664 |  | 3665.191429 | 1364.182957 | 3 | 3.72 |  |
| primitive | primitive/cone-frustum | brepkit | ok | 0.0006 | 0.0007 | 10000 |  | 3665.191429 | 1364.182957 | 3 | 3.59 |  |
| primitive | primitive/cone-frustum | cadrs | ok | 0.0092 | 0.0110 | 9873 |  | 3665.191429 | 1364.182957 | 3 | 4.38 |  |
| primitive | primitive/cone-frustum | popkern | unsupported |  |  | 0 |  |  |  |  | 1.69 | missing operations: cone |
| primitive | primitive/cone-frustum | ocad | unsupported |  |  | 0 |  |  |  |  | 2.38 | missing operations: cone |
| primitive | primitive/cone-frustum | occt | ok | 0.0053 | 0.0064 | 10000 |  | 3665.191429 | 1364.182957 | 3 | 5.20 |  |
| primitive | primitive/cylinder | solidcore | ok | 2.6882 |  | 38 |  | 1570.796327 | 785.398163 | 3 | 23.92 |  |
| primitive | primitive/cylinder | springrep | ok | 0.0279 | 0.0333 | 3182 |  | 1570.796327 | 785.398163 | 3 | 4.50 |  |
| primitive | primitive/cylinder | scx | ok | 0.0399 | 0.0447 | 2358 |  | 1570.796327 | 785.398163 | 3 | 6.77 |  |
| primitive | primitive/cylinder | workpiece | ok | 0.1162 | 0.1407 | 770 |  | 1570.796327 | 785.398163 | 3 | 3.77 |  |
| primitive | primitive/cylinder | brepkit | ok | 0.0005 | 0.0008 | 10000 |  | 1570.796327 | 785.398163 | 3 | 3.75 |  |
| primitive | primitive/cylinder | cadrs | ok | 0.0038 | 0.0049 | 10000 |  | 1570.796327 | 785.398163 | 3 | 4.19 |  |
| primitive | primitive/cylinder | popkern | ok | 0.0037 | 0.0047 | 10000 |  | 1570.796327 | 785.398163 | 3 | 6.31 |  |
| primitive | primitive/cylinder | ocad | ok | 0.0009 | 0.0011 | 10000 |  | 1570.796327 | 785.398163 | 3 | 3.36 |  |
| primitive | primitive/cylinder | occt | ok | 0.0052 | 0.0065 | 10000 |  | 1570.796327 | 785.398163 | 3 | 5.09 |  |
| blend | blend/fillet-box-edge | solidcore | ok | 1.3856 |  | 66 |  | 23965.663706 | 5163.946891 | 7 | 20.47 |  |
| blend | blend/fillet-box-edge | springrep | ok | 0.1491 | 0.2068 | 637 |  | 23965.663706 | 5163.946891 | 7 | 6.02 |  |
| blend | blend/fillet-box-edge | scx | ok | 0.3955 | 0.5457 | 245 |  | 23965.663706 | 5163.946891 | 7 | 14.62 |  |
| blend | blend/fillet-box-edge | workpiece | ok | 1.2472 |  | 76 |  | 23965.663706 | 5163.946891 | 7 | 4.92 |  |
| blend | blend/fillet-box-edge | brepkit | unsupported |  |  | 0 |  |  |  |  | 1.66 | missing operations: fillet |
| blend | blend/fillet-box-edge | cadrs | unsupported |  |  | 0 |  |  |  |  | 1.58 | missing operations: fillet |
| blend | blend/fillet-box-edge | popkern | unsupported |  |  | 0 |  |  |  |  | 1.69 | missing operations: fillet |
| blend | blend/fillet-box-edge | ocad | unsupported |  |  | 0 |  |  |  |  | 2.38 | missing operations: fillet |
| blend | blend/fillet-box-edge | occt | ok | 0.5301 | 0.6330 | 185 |  | 23965.663706 | 5163.946891 | 7 | 7.16 |  |
| primitive | primitive/sphere | solidcore | ok | 4.6015 |  | 21 |  | 4188.790205 | 1256.637061 | 1 | 27.41 |  |
| primitive | primitive/sphere | springrep | ok | 0.0175 | 0.0207 | 5268 |  | 4188.790205 | 1256.637061 | 1 | 4.33 |  |
| primitive | primitive/sphere | scx | ok | 0.0263 | 0.0297 | 3633 |  | 4188.790205 | 1256.637061 | 1 | 6.11 |  |
| primitive | primitive/sphere | workpiece | ok | 0.0822 | 0.0943 | 1112 |  | 4188.790205 | 1256.637061 | 1 | 3.66 |  |
| primitive | primitive/sphere | brepkit | ok | 0.0005 | 0.0006 | 10000 |  | 4188.790205 | 1256.637061 | 2 | 3.52 |  |
| primitive | primitive/sphere | cadrs | ok | 0.0038 | 0.0048 | 10000 |  | 4188.790205 | 1256.637061 | 1 | 4.02 |  |
| primitive | primitive/sphere | popkern | ok | 0.0038 | 0.0053 | 10000 |  | 4188.790205 | 1256.637061 | 1 | 148.47 |  |
| primitive | primitive/sphere | ocad | ok | 0.0006 | 0.0008 | 10000 |  | 4188.790205 | 1256.637061 | 1 | 3.44 |  |
| primitive | primitive/sphere | occt | ok | 0.0036 | 0.0042 | 10000 |  | 4188.790205 | 1256.637061 | 1 | 4.95 |  |
| step | step/read-cylinder | solidcore | ok | 1.9142 |  | 51 |  | 9424.777961 | 2513.274123 | 3 | 19.06 |  |
| step | step/read-cylinder | springrep | ok | 0.1821 | 0.2276 | 539 |  | 9424.777961 | 2513.274123 | 3 | 5.19 |  |
| step | step/read-cylinder | scx | ok | 1.0594 |  | 94 |  | 9424.777961 | 2513.274123 | 3 | 9.20 |  |
| step | step/read-cylinder | workpiece | ok | 0.1846 | 0.2430 | 530 |  | 9424.777961 | 2513.274123 | 3 | 3.14 |  |
| step | step/read-cylinder | brepkit | ok | 0.0472 | 0.0587 | 2049 |  | 9424.777961 | 2513.274123 | 3 | 3.89 |  |
| step | step/read-cylinder | cadrs | ok | 0.1384 | 0.1705 | 706 |  | 9424.777961 | 2513.274123 | 3 | 4.45 |  |
| step | step/read-cylinder | popkern | ok | 0.2552 | 0.3227 | 385 |  | 9424.777961 | 2513.274123 | 3 | 24.38 |  |
| step | step/read-cylinder | ocad | ok | 0.1053 | 0.1514 | 918 |  | 9424.777961 | 2513.274123 | 3 | 5.66 |  |
| step | step/read-cylinder | occt | ok | 0.9952 | 1.1469 | 101 |  | 9424.777961 | 2513.274123 | 3 | 10.38 |  |
| step | step/write-box | solidcore | ok | 0.2346 | 0.2898 | 423 |  | 24000.000000 | 5200.000000 | 6 | 16.41 |  |
| step | step/write-box | springrep | ok | 0.1044 | 0.1378 | 952 |  | 24000.000000 | 5200.000000 | 6 | 5.86 |  |
| step | step/write-box | scx | ok | 0.1133 | 0.1442 | 747 |  | 24000.000000 | 5200.000000 | 6 | 8.98 |  |
| step | step/write-box | workpiece | ok | 0.1204 | 0.1529 | 805 |  | 24000.000000 | 5200.000000 | 6 | 4.36 |  |
| step | step/write-box | brepkit | ok | 0.0556 | 0.0628 | 1784 |  | 24000.000000 | 5200.000000 | 6 | 3.72 |  |
| step | step/write-box | cadrs | ok | 0.0164 | 0.0187 | 5970 |  | 24000.000000 | 5200.000000 | 6 | 5.02 |  |
| step | step/write-box | popkern | ok | 0.2461 | 0.2857 | 396 |  | 24000.000000 | 5200.000000 | 6 | 4.98 |  |
| step | step/write-box | ocad | ok | 0.0571 | 0.0735 | 1715 |  | 24000.000000 | 5200.000000 | 6 | 5.83 |  |
| step | step/write-box | occt | ok | 0.9912 | 1.1936 | 100 |  | 24000.000000 | 5200.000000 | 6 | 12.83 |  |
| primitive | primitive/torus | solidcore | ok | 7.2556 |  | 14 |  | 9869.604401 | 3947.841760 | 1 | 29.59 |  |
| primitive | primitive/torus | springrep | ok | 0.0264 | 0.0299 | 3603 |  | 9869.604401 | 3947.841760 | 1 | 4.22 |  |
| primitive | primitive/torus | scx | ok | 0.0278 | 0.0332 | 3433 |  | 9869.604401 | 3947.841760 | 1 | 6.12 |  |
| primitive | primitive/torus | workpiece | ok | 0.0871 | 0.1100 | 1043 |  | 9869.604401 | 3947.841760 | 1 | 3.95 |  |
| primitive | primitive/torus | brepkit | ok | 0.0004 | 0.0005 | 10000 |  | 9869.604401 | 3947.841760 | 1 | 3.25 |  |
| primitive | primitive/torus | cadrs | ok | 0.0058 | 0.0070 | 10000 |  | 9869.604401 | 3947.841760 | 1 | 4.17 |  |
| primitive | primitive/torus | popkern | ok | 0.1757 | 0.2105 | 543 |  | 9869.604401 | 3947.841760 | 16 | 252.97 |  |
| primitive | primitive/torus | ocad | unsupported |  |  | 0 |  |  |  |  | 2.38 | missing operations: torus |
| primitive | primitive/torus | occt | ok | 0.0032 | 0.0040 | 10000 |  | 9869.604401 | 3947.841760 | 1 | 5.02 |  |

## 备注

- `unsupported` 行表示该内核未实现对应用例所需操作；`n` 为完成的计时迭代数，`ratio` 为该内核中位数除以基线中位数。
- 所有 `ok` 行都通过了用例声明的闭式体积/面积真值与有效性/闭合性检查；拓扑计数只作记录。
- 该台账来自一次本地 macOS 运行，用于记录 8 个 Rust 内核加 OCCT 8.0.2 参考列同轮跑通；Linux 实测与 STEP 写出的独立/交叉读取器验证仍待完成。
