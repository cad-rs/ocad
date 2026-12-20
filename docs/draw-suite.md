# DRAW 测试套件工具与修正覆盖层

> 2026-12-20: 初版工具链 (`ocad_draw::suite` + `cargo xtask draw-corpus`)。原版
> 测试脚本只读、原样执行；Mitcad 修正和本仓已知的 stock 期望差异通过独立的
> 覆盖清单与 epilogue 检查进入，不修改脚本本身。

## 1. 三个层次

- **official profile**: 原版脚本 + 原版 `parse.rules`，按参考日志判定规则统计
  `ok` / `failed` / `skipped`（再分 `command` / `data` / `viewer`）。兼容层未实现
  的命令和缺失数据不计入可运行通过率分母。
- **corrected profile**: 同一个原版脚本仍原样运行；命中覆盖清单的用例额外执行
  manifest 指定的 epilogue，读取 `OCAD_CHECK <name> <value>` 结构化输出并校验
  独立 oracle。stock 期望本身有误的条目可标为 `stock-divergence`，不算失败，
  单独计入 `stock_divergence`。
- **Mitcad 自建回归**: MIT 许可的 `fillet` / `chamfer` / `port` 场景改写为
  `ocad-modeling` 或私有 DRAW 回归，单独进入快速 CI；不由本工具执行上游 C++
  测试，也不复制 LGPL 补丁。

## 2. 命令

```text
cargo xtask draw-corpus list [--filter <group[/grid[/case-prefix]]>] [--json] [--stats] [--tests-root <dir>]
cargo xtask draw-corpus run --filter <group[/grid[/case-prefix]]> [--profile official|corrected] [--manifest <path>] [--out <report.json>] [--jobs N] [--verbose]
cargo xtask draw-corpus report --input <report.json> [--cases]
cargo xtask draw-corpus diff --before <before.json> --after <after.json>
```

- 语料根默认由 `OCCT_SRC_ROOT` / `CASROOT` 发现，亦可用 `--tests-root` 指向
  `<root>/tests`；执行脚本时仍需要 `OCCT_SRC_ROOT` 或 `CASROOT` 找到 DrawResources。
- `list` 按 `grids.list` 风格的目录结构枚举 `group/grid/case`；`--stats` 输出网格
  计数，`--json` 输出机器可读列表。
- `run` 默认 official；`--profile corrected` 加载 `crates/ocad-draw/mitcad_overrides.json`
  或 `--manifest`。`--jobs` 使用独立 `tclsh` 并行运行用例，结果顺序固定。
- 报告是 JSON：每个用例含 `raw`（原始日志判定）、`outcome`（套件结果）、
  `skip_kind`、`blocking_command`、`override_mode`、`reference`、`checks`；
  `diff` 按 case id 比较 outcome 与 raw。

## 3. 覆盖清单格式

仓库默认清单: `crates/ocad-draw/mitcad_overrides.json`。schema=1:

```json
{
  "schema": 1,
  "overrides": [
    {
      "case": "blend/simple/C8",
      "mode": "stock-divergence",
      "reference": "mitcad:0075",
      "note": "why the stock expectation differs",
      "epilogue": "relative/path/probe.tcl",
      "checks": [{"name": "area", "expected": 12.0, "tolerance": 0.01}]
    }
  ]
}
```

- `mode=stock-divergence`: 原版脚本期望是 stock 行为；有 `checks` 时以检查结果
  作为 corrected 判定，没有 `checks` 时原始失败记为 `stock-divergence`。
- `mode=corrected-expectation`: 必须至少有一个 `checks`；全部通过记
  `corrected-pass`，否则 `failed`。任何 `skipped` 优先级高于覆盖层，仍记 `skipped`。
- `epilogue` 相对 manifest 所在目录解析；只允许本仓受审查的 Tcl 片段，负责调用
  已有命令/探针并 `puts "OCAD_CHECK <name> <value>"`。runner 在 Rust 侧按
  `expected` 与绝对 `tolerance` 比较，不在 Tcl 里做浮点判定。
- 当前条目: `blend/simple/C8` 与 `D1`，登记 `mitcad:0075`（真滚动球截面使
  stock 参考面积期望约小 1.4%）。后续按 Mitcad 交叉表逐案补充，每个修正条目
  需要独立 oracle（闭式、几何不变量或形状有效性），不把上游数值当唯一真值。

## 4. 测试入口

- `crates/ocad-draw/src/suite.rs`: 共享的规则分类、case 枚举、manifest 解析、
  epilogue 检查解析/比较和报告汇总；`cargo test -p ocad-draw --lib suite`。
- `crates/ocad-draw/tests/corpus_case.rs`: pinned slice 保持默认；sweep 支持
  `OCAD_CORPUS_FILTER`、`OCAD_CORPUS_PROFILE=official|corrected`、
  `OCAD_CORPUS_MANIFEST` 和 `OCAD_CORPUS_CENSUS`。
- 后续接入顺序: Mitcad 补丁 → 原版用例/自建回归交叉表；先补带闭式 oracle 的
  C8/D1 epilogue，再按机制批次移植 MIT 的 overflow / corner / chamfer 场景。
