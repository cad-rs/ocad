# ADR 0026: 布尔管线参考实现核对与对齐计划

> **参考源变更 (2026-12-24 用户指令)**: rocct/rcad Rust 移植未完成且错误较多，不再作为参考来源；本文中的 rocct 记录仅作历史背景，实际对齐以 OCCT 源码与 OCCT DRAW 语料为准（见 AGENTS.md 规则 6）。

- 日期: 2026-12-24
- 状态: 调研完成，分阶段实现
- 相关需求: O-301, O-302, O-303, O-304
- 相关代码: `crates/ocad-draw/src/{booleans,boptest}.rs`,
  `crates/ocad-modeling/src/{boolean,builder}.rs`,
  `crates/ocad-topoalgo/src/{engine,ff,phases,make_blocks,pcurves,ledger}.rs`

## 问题

DRAW 布尔语料仍有约 230 个失败，集中在复杂布尔面积/拓扑、截面、选项、历史、验证与
开放体。需要确认我们的整条管线是否忠实遵循参考实现，而不是继续按单个 case 打补丁。

## 调研（规则 6，只读）

完整对照与证据见 `docs/boolean-pipeline-audit.md`。核对来源：

- OCCT `BOPAlgo_PaveFiller_*`、`BOPAlgo_Builder_*`、`BOPAlgo_BOP.cxx`、
  `BOPAlgo_BuilderSolid.cxx`、`BOPAlgo_Section.cxx`、`BOPAlgo_MakerVolume.cxx`、
  `BRepAlgoAPI_*`、`BRepTools::UVBounds/AddUVBounds`；
- ~~rocct/rcad Rust 移植~~（已停止参考，仅历史记录）：`rocct-algo/src/bop/{pave_filler,builder,builder_face,builder_solid,section}.rs`
  与 `brep_algo_api/mod.rs`；`rocct-draw/src/{booleans,bop_consumer,history}.rs`；
- springrep `src/boolean/{csi,ssi,march,arrange,classify,sew,simplify}.rs` 的分层；
- brepkit `crates/algo/src/bop.rs` 的布尔面选择真值表与 same-domain 规则。

## 决定

1. 布尔入口收敛为单一的 PaveFiller/DS → Builder/BOP 管线；现有 `boolean.rs` 的
   lower-dim、sphere frame、planar spline canonicalization、relation/sheet 规则改为共享阶段，
   不再形成两套互不一致的实现。
2. `BopOptions`（fuzzy、glue、non_destructive、run_parallel、check_inverted、
   history_needed、unify_*）贯通 DRAW → modeling → SplitEngine/Builder。
3. Builder 按参考阶段真实构建并按维度产生阶段快照，后续补 `PrepareHistory`/`PostTreat`。
4. 多实体分类与校验遍历全部 solids；`buildbop/bbop/bapibop` 采用一次 General Fuse +
   BuildBOP 状态筛选，不用顺序两两布尔替代。
5. Section 按 `BOPAlgo_Section::BuildSection` 收集 PaveBlocksSc、EF CommonBlock 代表边、
   多参数共享边/顶点，并用真实 pcurve 域裁剪替代当前的 raw-curve 补丁。
6. 结果壳面/壳定向与反转检查按 `BuilderSolid` 对齐；布尔历史按 `BRepTools_History`
   语义写入 DRAW session。

## 已落地（2026-12-24 第一批）

- `builder.rs::classify_in_body`：多实体点分类；`opensolid/A4` 全通过；
- `boolean_many(Common)`：按参考 `BuildBOP` 的 objects/tools 状态语义做两组并集求交；
- `section_with_builder`：对空 segments 接触曲线用 `point_in_domain`（含边界）真实域裁剪，
  修复 A3/C1/K6/M7/N8/P4/Q1/Q3，`bsection` 108→116、`bopsection` 31→33；
- `face_uv_window`：按 `BRepTools::UVBounds` 语义仅扩重复 seam 边的恒定周期轴（C1 修复，
  E2 保持）；
- 旋转体整周壁环 seam 分支定向修复（E3、`bfuse_simple` 102/102）。

## 验证

- `cargo test -p ocad-draw --lib booleans::tests` 6/6 通过（新增多实体 fuse 链、
  多操作数 Common 分组、相切圆柱-球截面回归）；
- `cargo test -p ocad-draw --lib boptest` 9/9 通过；
- `cargo clippy -p ocad-modeling -p ocad-draw --all-targets -- -D warnings -A missing_docs` 通过；
- `bsection` 116 ok / 17 failed / 31 skipped；`bopsection` 33 ok / 2 failed / 13 skipped；
  `opensolid/A4` ok。待下一批对齐入口/选项/多实体/历史/Section 后再跑全量语料。
