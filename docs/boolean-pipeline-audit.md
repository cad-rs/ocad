# 布尔管线参考实现核对（2026-12-24）

> **参考源变更 (2026-12-24 用户指令)**: rocct/rcad 移植线未完成且错误较多，不再作为参考来源；本文中 rocct 仅保留为当时的核对记录，结论与后续对齐以 OCCT 源码和 OCCT DRAW 语料为准（见 AGENTS.md 规则 6 与 docs/tech-selection.md 顶部说明）。

## 1. 核对范围与参考材料

本次核对覆盖仓库内整条布尔管线（DRAW 命令层 → ocad-modeling 入口 → topoalgo/geomalgo 求交与拆分 → 结果重建/校验），用作对照的开源实现包括：

- OCCT 8.x：`BOPAlgo_PaveFiller_*`、`BOPAlgo_Builder_*`、`BOPAlgo_BOP.cxx`、`BOPAlgo_BuilderSolid.cxx`、`BOPAlgo_Section.cxx`、`BOPAlgo_MakerVolume.cxx`、`BRepTools.cxx`（`UVBounds`/`AddUVBounds`）、`BRepAlgoAPI_*`。
- ~~rocct / rcad 的 Rust 1:1 移植~~（已停止参考，以下仅保留历史记录：本机 `temp/rocct/libs/rocct-algo/src/bop/**`、`rocct-draw/src/booleans.rs`、`bop_consumer.rs`、`history.rs`）：`pave_filler.rs`、`builder.rs`、`builder_face.rs`、`builder_solid.rs`、`section.rs`、`brep_algo_api/mod.rs`。
- springrep `src/boolean/`（分阶段 `csi`/`ssi`/`march`/`arrange`/`classify`/`sew`/`simplify` 的管线说明）与 brepkit `crates/algo/src/bop.rs`（同一体素分类真值表与 same-domain 选择）。
- 本仓库对应代码：`crates/ocad-draw/src/{booleans,boptest,history,intersect}.rs`、`crates/ocad-modeling/src/{boolean,builder,lower_dim}.rs`、`crates/ocad-topoalgo/src/{engine,phases,ff,make_blocks,pcurves,ledger}.rs`、`crates/ocad-draw/src/boptest.rs::face_uv_window`。

## 2. 参考管线与本地映射

参考实现的规范流程（单一管线）：

1. **PaveFiller / DS**：把全部参数（objects + tools）注册进一个 DS；做 VV/VE/EE/VF/EF/FF 干涉与解析/参数求交，形成 section curves、paves、PaveBlocks、FaceInfo（On/In/Sc）、Edge-Face CommonBlock、顶点融合与容差修正。
2. **Builder pass**：`CheckData → Prepare → FillImagesVertices/Edges/Containers/Faces/Solids/Compounds + BuildResult`；按维度逐级生成结果子形状与 images/origins/in-parts。
3. **BOP/Builder 结果构建**：General Fuse 的 `BuildBOP`（按 objects/tools 的 IN/OUT 状态筛面、`BuilderSolid` 组装/定向壳与实体）；普通布尔 `BuildShape/BuildRC/BuildSolid`。
4. **PrepareHistory / PostTreat**：由 images/in-parts 生成 `BRepTools_History`（Modified/Generated/Removed），处理内部面、容差与结果整理。
5. **Section**：独立的 `BOPAlgo_Section::BuildSection`，集合来源为 face 的 `PaveBlocksSc` + edge-face CommonBlock 的代表边 + 多参数共享边/顶点，配合 pcurve 域裁剪。
6. **多参数 / 选项**：`bop`/`bopsmt`/`bbop`/`buildbop` 均把 session 的 fuzzy/glue/non_destructive/run_parallel/check_inverted/fill_history 传入同一条 PaveFiller+Builder 管线；`buildbop` 在所有参数上做一次 General Fuse，再做状态筛选。

本地映射：

- 参考 PaveFiller/DS ↔ 我们的 `ocad-topoalgo::SplitEngine`（`engine.rs`、`ff.rs`、`phases.rs`、`make_blocks.rs`、`pcurves.rs`、`ledger.rs`）。
- 参考 Builder 阶段 ↔ 我们的 `ocad-modeling::builder::Builder`（目前 `build_general_fuse` + `build_boolean_result` 两步封装）。
- 参考 Section ↔ 我们的 `ocad-modeling::section_with_builder` 与 `ocad-draw::booleans::bsection` / `boptest::bopcurves`。
- 参考布尔入口 ↔ 我们有两套：`ocad-modeling::boolean`（独立 classify/rebuild 管线）与 `ocad-modeling::boolean_with_builder`（SplitEngine+Builder 管线）。
- 参考历史 ↔ 我们只有 offset 的 `OperationHistory::from_offset`；布尔尚未生成历史。

## 3. 核对发现（按影响排序）

### P0-1 存在两条实现不同的布尔管线（高）
- **参考**：OCCT/springrep/brepkit 都是单一 PaveFiller→Builder（或等价的预处理→求交→分割→分类→装配）入口；混合维度/特殊形状在同一 DS 中处理。
- **本地**：`boolean_with_builder` 对非 solid 或共享球面形状直接调到 `boolean`，而 `boolean` 走 `lower_dim → rebase_sphere → canonicalize_planar_splines → sheet_same_carrier → relation_dispatch → intersect_and_split → classify_regions → rebuild → validate` 的独立管线；两者在容差、分类、same-domain、multi-solid、方向与错误处理上不一致。直接 `bfuse/bcut/bcommon` 与 `bbop/buildbop/bapibop` 又都落在 `boolean_with_builder`，导致同类操作在不同命令家族表现不同。
- **影响**：复杂 case 的 面积/体/拓扑分歧与验证失败无法用单一根因解释；同一几何在不同命令下结果不同。
- **建议**：以 `SplitEngine + Builder` 为主管线，将 `boolean` 中的特殊前置/后置规则（lower_dim、sphere frame、planar spline canonicalization、relation fast path、sheet/mixed-dim 规则）收敛为共享阶段；或至少在 `boolean_with_builder` 中调用与 `boolean` 相同的预处理/分类，再统一结果重建。

### P0-2 布尔选项没有传入内核（高）
- **参考**：`FillerOptions`/session 的 fuzzy、glue、non_destructive、run_parallel、check_inverted、fill_history/unify 开关直接进入 PaveFiller/Builder；`boptions`/`bfuzzyvalue`/`bglue`/`bcheckinverted` 等改变结果。
- **本地**：`ocad-draw` 解析并保存了 `BopOptions`，但 `booleans.rs`/`boptest.rs` 调用 `boolean_with_builder` 时只用固定 `t()`；`SplitEngine::load` 固定 `vertex:1e-7, fuzzy:0.0`；`Builder` 没有 fuzzy/glue/check_inverted/history 选项；`simplify_result` 是唯一读取 `unify_*` 的地方。`history_needed` 也未驱动布尔历史收集。
- **影响**：所有含选项的 DRAW 测试都不符合参考；复杂容差/共面/glue 情形的失败无法定位。
- **建议**：给建模布尔 API 增加选项块（至少 `fuzzy`、`glue`、`non_destructive`、`run_parallel`、`check_inverted`、`fill_history`），DRAW 命令转发 session 配置；`SplitTolerance` 和 Builder 使用传入值。

### P0-3 Builder 阶段不是真分阶段构建（高）
- **参考**：`Builder::build_with_history_stage_by_stage` 实际按 VERTEX/EDGE/WIRE/FACE/SHELL/SOLID/COMPSOLID/COMPOUND 顺序执行 `FillImages* + BuildResult`，每阶段有对应的 BRep 结果；BOP 阶段再 `BuildShape`。
- **本地**：`Builder::build_with_history_stage_by_stage` 直接一次性运行 `build_general_fuse` + `build_boolean_result`，然后伪造 10 个 `StageSnapshot`（前 5 阶段全 0，后 3 阶段填 general_counts，最后填 final_counts），没有真实的按维构建，也没有失败时保留中间结果。
- **影响**：阶段级一致性/调试与错误定位失真；部分拓扑/定向/重复面问题在 `BuilderSolid` 对应阶段缺失。
- **建议**：按 OCCT `BOPAlgo_Builder`/`BOPAlgo_BOP` 的阶段顺序改造 `Builder`：先确保 `FillImagesVertices/Edges` 与 `BuildResult` 的真实分阶段装配（即便内部复用现有函数，也应真实产生每阶段 Body 快照），再把 `BuildShape/BuildSolid`、`PrepareHistory`、`PostTreat` 分出来。

### P0-4 多实体（multi-solid/multi-shell）假设仍大量存在（高）
- **参考**：DS 对整个参数体内所有 solids/shells/faces 统一注册与分类；不存在 `SolidId(0)` 特判。
- **本地**：近期只修了 `builder.rs::classify_in_body`（`build_general_fuse` 的两处分类），但 `boolean.rs` 仍有：
  - `region_kept` 中 `let solid = SolidId(0); classify_point_cached(body, solid, ...)`，多实体操作数只按第一个实体分类；
  - `probe_points`/`probe_relation`/`in_bodies` 之类的 `classify_point(body, SolidId(0), ...)`；
  - `validate` 只收集 `body.solid_faces(SolidId(0))` 的面，多实体结果只验证第一个实体；
  - `boolean_with_builder` 的 `shares_sphere_carrier` 分支仍回落到 `boolean` 的旧分类路径。
- **证据**：`opensolid/A4` 多实体桥接序列在修 `classify_in_body` 后完全通过（12000 体积、4800 面积、32 面）；说明多实体是真实高频路径。
- **建议**：在建模层抽出 `classify_point_in_body(body, p, t, cache)` 统一按所有 solids 组合 Inside/OnBoundary；`region_kept`、关系探测、`validate`（遍历所有 solids）全部替换；`sheet_*` 判定改为 `len_solids()==0` 而非 `SolidId(0)` 错误判断。

### P0-5 `buildbop`/`bbop`/`bapibop` 的多参数语义被降级为顺序两两布尔（高）
- **参考**：`buildbop` 在全部参数上先做一次 General Fuse，得到分片和 in/out 状态后按 objects/tools 状态表一次性筛面；`bbop`/`bapibop` 也基于已准备好的 filler/DS 执行 Builder/BOP 一次。
- **本地**：`boolean_many` 对 Fuse/Common/Cut/Cut21 做 `fuse_list`/`common_list`/`cut_list` 的顺序两两组合；Common 虽近期改为对象组并集 ∩ 工具组并集，但仍丢失 General Fuse 的内部面/中间壳体拓扑；Section 只取第一对对象/工具；`bbop`/`bapibop` 不复用 `bfillds` 的运行 DS 状态。
- **证据**：`opensolid/A5`–`A8` 的多工具 Common 期望含内部面/多壳，顺序布尔无法生成；`opensolid/A4` 的通过只是特例。
- **建议**：把多参数 General Fuse 作为 `SplitEngine`/Builder 的一等能力（参考 `BOPAlgo_Builder` 对任意参数列表的 General Fuse + `BuildBOP` 状态筛选）；DRAW 的 `boolean_many` 只做参数分组/状态映射，不再顺序折叠。

### P0-6 `section_with_builder` 未忠实对齐 `BOPAlgo_Section` 数据来源（高）
- **参考**：`BuildSection` 的边集合明确来自：每个 face 的 `PaveBlocksSc`；DS 中带非空 faces 的 `CommonBlock` 代表边；以及多参数共享的边/顶点。`IntTools_FaceFace` 求交时按真实面域（pcurves/TopolTool）裁剪曲线。
- **本地**：`ff.rs` 的 `clip_curve` 只用矩形 UV 边界；截面构造原本只取 `split.sections`/原始曲线，近期增加了“对空 segments 原始接触曲线做 `point_in_domain` 裁剪并补入”的补丁，修好了 `A3/C1/K6/M7/N8/P4/Q1/Q3` 并保持 `bsection` 0 回退，但仍是启发式补丁：没有实现 EF CommonBlock 代表边与多参数共享边/顶点的完整语义，且使用 1e-4 去重容差。
- **影响**：剩余 17 个 bsection 失败仍包括自由曲面求交/裁剪误差（B8、F7、F8、D4、E4、K4、K5、L7、M2、M3、O1、Q1 等）；`bopsection/A8,B6` 等也仍未对齐。
- **建议**：按参考 `BOPAlgo_Section::BuildSection` 补齐：在 `SplitTable` 中把 EF CommonBlock（group.faces 非空）代表边、共享参数边/顶点纳入 section candidate；pcurve/UV 域裁剪以真实 face pcurve 为准；保留 raw-curve 补丁只作为过渡，并在实现后移除。

### P0-7 布尔历史完全缺失（高）
- **参考**：Builder 的 `FillImages*` 填充 `myImages`/`myInParts`/`myHistShapes`，`PrepareHistory` 构造 `BRepTools_History`；`bbop`/`bfuse` 等在 `history_needed` 时把历史写入 session，`savehistory/modified/generated/isdeleted` 读取它。
- **本地**：`history.rs` 只有 offset 的 `OperationHistory::from_offset`；布尔/截面/多参数操作不设置 `session.history`，导致 `history` 7 例、`periodicity/A5,A6`、`removefeatures/G1` 全部报 “No history has been prepared yet.”。
- **建议**：让 Builder 在 result 构建过程中记录 source entity → result entity 的 images/生成/删除关系（可按参考 `BRepTools_History` 的 Modified/Generated/IsDeleted 语义），经 `boolean_with_builder` 返回到 DRAW 层；同时补齐 `bbop`/`buildbop`/`bapibop` 的 history 写入。

### P1-1 结果壳构建/定向/校验与参考 `BuilderSolid` 不一致（高影响）
- **参考**：`BuilderSolid` 从结果面按边连接性拼壳，`OrientFacesOnShell` 统一面方向，`OrientShells`/`CheckInverted` 处理壳反转与内部空腔；`BRepCheck` 再做结果检查。
- **本地**：`builder.rs::build_general_fuse` 用基于面采样和法向投票判定内外，再直接 `add_shell`/`add_solid`；没有 `OrientFacesOnShell`/壳定向/反转检查。`validate` 只检查边使用次数（且只看 solid0）；对开放壳/反向壳/重复面没有修复。
- **证据**：`opensolid/A1,A2,A3,A9` 校验报 `edge used 0+2 / 2+0`；`bcut_complex/D8,D9` 报 `2+2`；`gdml_public/B2` 多出 1 个面；`bfuse_complex`/`bopfuse_complex` 多例 validation 失败。
- **建议**：参照 `builder_solid.rs` 实现结果面的连接块分组、壳面定向与壳方向校验；`validate` 遍历所有结果 solids/shells。

### P1-2 `boolean.rs` 关系快路径与 `boolean_with_builder` 不一致（中）
- **参考**：无“先 AABB/包含关系判定直接返回”的旁路；所有结果由同一 DS/Builder 产生，关系只影响分类结果。
- **本地**：`boolean` 中用 AABB 间隙/包含探测的 `relation_dispatch` 直接返回 clone/merge/contained cut；其中 boundary/多实体/复杂曲面由简化 AABB/探测决定，可能与 Builder 结果不一致；`boolean_with_builder` 又绕过它，仅在 `shares_sphere_carrier`/非 solid 时落回 `boolean`。这造成同类非 solid/多实体/球面操作与普通 solid 操作行为分裂。
- **建议**：把关系结果作为 Builder 中的快速分类捷径（共享同一结果构造与校验），或统一移除旁路；同时给 `probe_points`/`probe_relation` 支持多实体。

### P1-3 `gdml_public` 的 `entity has no bound geometry` 例外（中）
- **现象**：`gdml_public/A1,A2,A9` 在若干次含 torus 的布尔后执行 `bfuse` 报 `BoolError::Missing`。当前审计确认不是单一命令层问题；需要定位到具体 `BoolError::Missing` 返点（builder 的 region/piece 查找或 boolean.rs 的 `own.face`/分类缺失）。
- **建议**：下一步对 `Missing` 返回值做带行号/阶段位置的临时探针，最小化失败命令，修复根因后加入回归测试。

### P1-4 自由曲面/复杂曲面求交与裁剪（中）
- **参考**：OCCT `IntPatch`/`IntTools_FaceFace` 的 pcurve + domain 裁剪、退化点与切触处理；springrep 的 `ssi/march/arrange` 分离；brepkit 的 classification/same-domain 表。
- **本地**：`geomalgo/surface_surface` 解析分支较完整，但 `ff.rs` 对 spline/swept 面的域裁剪仍依赖矩形域；`make_blocks` 对切线/边界重合块和 same-domain 的 bookkeeping 有缺口（A3 的 EF 公共块半圈缺失是例子）。`bsection` 剩余失败多为自由曲线求交/裁剪长度误差（如 B8 64.951 vs 53.6115，K5/L7 等）。
- **建议**：优先补 `IntTools_FaceFace` 对应的 pcurve-domain 裁剪和参数域分类，逐步对齐同曲面/切触/退化边规则；借助 springrep/brepkit 的 `classify`/`arrange`/`same-domain` 设计做交叉验证。

### P1-5 多参数 Section / 选项 / 状态与历史在 DRAW 层的断点（中）
- `boolean_many` 的 `Section` 只取 `(objects.first(), tools.first())`；
- `bbop`/`bapibop` 未保存运行后的历史与 DS 状态；
- `bfillds` 只保存对象列表的浅快照，不是参考的 PaveFiller 结果；
- `bapibop` 的 `simplify_result` 直接调用 `unify_same_domain`，没有按 `ShapeUpgrade_UnifySameDomain` 的 `UnifyEdges`/`UnifyFaces` 分开处理（`simplify/A2` 线框合并、`A3` 重复切割网格数量差异即来自此）。

## 4. 当前已修复并验证的局部对齐（本次会话）

- 多实体分类：`builder.rs` 增加 `classify_in_body`，`opensolid/A4` 全通过。
- 多参数 `buildbop common`：`boolean_many(Common)` 按参考 `BuildBOP` 的 objects/tools 状态语义改为两组并集求交，`A4` Common 通过（体积 4000、面积 2400、24 面/4 壳/4 实体）。
- 截面构造：补充 `bsection` 空 segments 原始接触曲线的真实域裁剪（`point_in_domain`，含边界），加入 1e-4 重复容差；修复 `bsection/A3,C1,K6,M7,N8,P4,Q1,Q3`，`bsection` 由 108→116、`bopsection` 由 31→33 且无回退。
- 面 UV 窗口：按参考 `BRepTools::UVBounds` 语义，对重复 seam 边仅扩展恒定周期轴（球面/圆柱 seam 的 u，环面 parallel 的 v）；修复 `C1` 且保持 `E2`。
- 旋转体：修复整周旋转面壁环在 seam 分支上的定向（`E3`、`bfuse_simple` 102/102）。

## 5. 核对结论与建议的下一步顺序

1. **先统一入口与选项传播**：给布尔增加 options struct 并贯通 DRAW→modeling→SplitEngine/Builder；把 `boolean` 的特殊规则并入主 Builder 管线，至少消除两套分类/校验分歧（P0-1/P0-2）。
2. **补齐多实体与多参数语义**：`boolean.rs` 中所有 `SolidId(0)` 分类/校验改为遍历全部 solids；`buildbop/bbop/bapibop` 改为一次 General Fuse + BuildBOP 状态筛选（P0-4/P0-5）。
3. **补历史**：在 Builder 阶段记录 images/in-parts，生成与 `BRepTools_History` 对齐的 Modified/Generated/Deleted 映射并接入 DRAW `history_needed`（P0-7）。
4. **重修 Section 数据源**：按 `BOPAlgo_Section::BuildSection` 纳入 PaveBlocksSc、EF CommonBlock、多参数共享边/顶点，并用真实 pcurve 域裁剪替换当前 raw-curve 补丁（P0-6）。
5. **对齐 BuilderSolid 定向与校验**：结果壳面/壳定向、反转检查、空腔处理；让 `validate` 覆盖所有 solids（P1-1）。
6. **再处理自由曲面求交/分类精度与 `gdml_public` Missing**（P1-3/P1-4）。
7. **最后处理 `ShapeUpgrade_UnifySameDomain` 的 edge/face 统一**（`simplify/A2,A3`）。

本文件作为后续修复的对照清单；每完成一项将补充对应回归测试与语料前后对比数据。
