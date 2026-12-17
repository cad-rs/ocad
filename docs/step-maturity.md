# STEP 能力成熟度台账 (对标目标: OCCT 同等成熟度)

> 依据: requirements §7 (STEP 读写全自研, 功能对标 OCCT 8.x, 测试对标 OCCT DRAW 测试网格) + 2026-12-17 决定 (STEP 目标定为 OCCT 同等成熟度: 含 tessellated / PMI / annotation / kinematics / FEA 全 schema 域, 不再以"超范围"排除).
> 更新: 每片落库时改下表数字并在底部"更新记录"加一行; 覆盖报告由 `cargo xtask step-corpus coverage` 随时重生成, 台账中的实体清单以工具报告为准、本文只摘要.

## 1. 复现与跟踪

```sh
# 实体覆盖 (逐关键字计数 × 读写支持分类; 报告写主语料 report/)
cargo run -q -p xtask -- step-corpus coverage --occt          # → report/step_coverage_occt.tsv
cargo run -q -p xtask -- step-corpus coverage --nist --dir <语料目录>  # → report/step_coverage_nist.tsv
cargo run -q -p xtask -- step-corpus coverage --dir <语料目录>          # 主库 → report/step_coverage_repo.tsv
# 读写质量 (逐件)
cargo run -q -p xtask -- step-corpus import --occt
cargo run -q -p xtask -- step-corpus write-roundtrip --occt
cargo run -q -p xtask -- step-corpus write-roundtrip --occt --assembly
cargo run -q -r -p xtask -- step-heal --corpus --occt --dir <语料目录>   # release 构建 ~5 分钟
```

分类台账在 `xtask/src/step_coverage.rs` 的四张表 (READ / GAP / IGNORE / WRITE) + 前缀规则
(OCTET 语料与 NIST 语料当前全部实体已被归类, `UNCLASSIFIED` 为空; 出现新的未分类关键字时工具会单列 "UNCLASSIFIED (extend the ledger)")。
状态含义: **Read** = 读侧已支持 (几何/拓扑/装配/单位/样式/结构); **Gap** = 存在即丢失 (几何/结构损失);
**Ignore** = 设计上跳过的非几何管理/呈现元数据; **Unknown** = 待分诊。

## 2. 当前基线 (2026-12-17, `dd3f0ce` 后)

### 2.1 语料规模与实体分类

| 语料 | 文件 | 解析 | 实体实例 | 不同关键字 | Read | Gap | Ignore | Unknown |
|---|---|---|---|---|---|---|---|---|
| OCCT 336 件 | 336 | 335 | 19460 | 404 | 13399 / 130 | 1212 / 158 | 4849 / 116 | 0 |
| 主库 27 件 | 27 | 27 | 996 | 78 | 844 / 67 | 0 | 152 / 11 | 0 |
| NIST 33 件 | 33 | 33 | 3291 | 244 | 1648 / 72 | 794 / 100 | 849 / 72 | 0 |

### 2.2 质量门 (逐件)

| 门 | 结果 |
|---|---|
| OCCT import | bodies **699** built / 1 failed; sheets 597 / 0 failed |
| OCCT write-roundtrip (flat) | **300 clean + 35 no_brep + 1 failed** (计 336 件; 剩余唯一: bug32314 损坏解析拒收) |
| OCCT write-roundtrip (`--assembly` 树写模式) | **298 clean + 35 no_brep + 3 failed** (bug32314 + trj4_s1-ai-214 + bug31292 bounds 表示差) |
| OCCT step-heal (release) | 636 例 **606 clean / 30 failed** (volume 幅值失配 ×29 + parse ×1) |
| 主库 flat / NIST flat / assembly / import / heal 56 例 | 27/27 · 32+1 no_brep · 27 clean · 0 failed · 56/56 |

OCCT flat 剩余 5 条: `bug31292.stp` (record vertex missing) · `bug33665.step` (record bound missing) ·
`trj3_s1-al-214.stp` (loop 不连接) · `bug32314_corrupted.stp` (解析拒绝) · `trj5_s1-in-214.stp` (体积往返漂移 2.99e-1)。

## 3. 域成熟度矩阵 (对标 OCCT)

| 域 | 状态 | 说明 / 缺口 |
|---|---|---|
| Part 21 语法层 | 成熟 | 流式 lexer/parser、复杂实例、name 槽归一化 |
| 解析几何 (线/圆/椭圆/抛物线/双曲线) 读+写 | 成熟 | pcurve 双向, 精确弧长/面积 |
| B 样条曲线/曲面 (with-knots/rational/uniform/quasi/bezier) 读+写 | 成熟 | 写侧只 with-knots 形态 (语义等价) |
| 解析面 (平面/柱/锥/球/环面含自交/退化环面) 读+写 | 成熟 | 0.77 放行自相交环面与 DEGENERATE_TOROIDAL_SURFACE |
| 构造曲面 (回转/拉伸/偏移/窗口) 读+写 | 成熟 | |
| B-rep 拓扑 (MSB/BWV/SBSM、壳/面/环/极点边/缝边/容差抬升) 读+写 | 成熟 | 0.80 端点间隙策略对齐参考 |
| 单位/精度 | 成熟 | 五制线性单位、角度、不确定度→precision |
| 装配 (NAUO/CDSR/IDT/SRR, CCD 子类型) 读 | 成熟 | 0.79 |
| 装配树写回 (共享定义/occurrence) | 成熟 | 0.82 修嵌套子树/occurrence 标签/几何包围盒/PDS 引用; flat 与 `--assembly` 均 296 clean / 5 failed |
| 样式 (颜色/层/名称) | 部分 | fill colour + layer; 其余呈现元数据 Ignore |
| 读侧鲁棒性 (断开环/缺失记录) | 成熟 | 0.83: 断开环回退接受 / 缺 bound 跳过 / 缺记录 solid 丢弃 (参考行为) |
| 修复链 (H-01..H-12) | 成熟 | 语料 636 例 95% clean; 剩余为幅值保真缺口 ×29 |
| **曲面构造类** `curve_bounded_surface` `polyline` `geometric_set` `geometric_curve_set` `connected_edge_set` `edge_based_wireframe_model` `boolean_result` `right_circular_cone/cylinder` `circular_closed_profile` | **缺口 (geometry)** | OCCT: 173 实例 / 14 关键字; NIST: 54 / 5 |
| **装配映射** `MAPPED_ITEM` / `REPRESENTATION_MAP` | **缺口 (assembly, 低优先)** | 95 文件出现但语料调研为标注/呈现映射 (§4.2 注), 当前无几何丢失; 参考四家均已实现 |
| **复合曲线** `composite_curve` / `composite_curve_segment` | **缺口 (geometry)** | 22 文件出现 |
| **Tessellated** `tesellated_*` `complex_triangulated_*` `coordinates_list` | **缺口 (tessellated)** | OCCT 37 实例/11 关键字, NIST 83/10 |
| **PMI/GD&T** `geometric_tolerance*` `dimensional_*` `datum*` `*_tolerance` `annotation_plane` 等 | **缺口 (pmi)** | OCCT 71 / 26, NIST **388 / 55** |
| **Annotation/Drawing** `draughting_*` `text_*` `symbol_*` `*_callout` `camera_*` 等 | **缺口 (annotation)** | OCCT 572 / 35 (draughting 字体/模型), NIST 160 / 17 |
| **设计特征/参数化历史 (AP242)** `feature_*` `parametric_*` `construction_history_*` `constructive_geometry_*` | **缺口 (feature)** | OCCT 50 / 20, NIST 60 / 9 |
| **Kinematics** | **缺口 (kinematics)** | 语料 0 出现 (schema 域仍补) |
| **FEA** `node*` `element_*` `nodal_freedom*` `structural_response_*` | **缺口 (fea)** | OCCT 90 / 45, NIST 2 / 1 |

## 4. 缺口台账 (按文件命中排序, 来自 `step_coverage_occt.tsv` / `_nist.tsv`)

### 4.1 几何/拓扑 (读侧)

| 实体 | OCCT 文件 | NIST 文件 | 族 |
|---|---|---|---|
| `geometric_curve_set` | 39 | 22 | geometry |
| `geometric_set` | 37 | — | geometry |
| `curve_bounded_surface` | 14 | — | geometry |
| `polyline` | 14 | — | geometry |
| `outer_boundary_curve` / `boundary_curve` | 10 / 9 | — | geometry |
| `edge_based_wireframe_model` | 4 | — | topology |
| `connected_edge_set` | 4 | — | geometry |
| `composite_curve` / `composite_curve_segment` | 8 / 22 | — | geometry |

### 4.2 装配机制

| 实体 | OCCT 文件 | NIST 文件 | 族 |
|---|---|---|---|
| `mapped_item` + `representation_map` | 95 | 22 | assembly |
| `camera_image&...&mapped_item&...` (complex) | 12 | — | assembly |

> 语料调研 (0.82): 95 文件出现 MAPPED_ITEM, 但 mapped rep 多为布局/标注/呈现 (parent 多为 DRAUGHTING_MODEL / PRESENTATION_VIEW / 空架 SHAPE_REPRESENTATION), 仅 4 文件在 shape rep 中引用且这些文件已 clean, 14 个 no_brep 的 MAPPED_ITEM 文件本身零 B-rep — 当前无几何丢失, 实现留待标注/呈现域或真装配映射样本。

### 4.3 Tessellated / PMI / Annotation / Feature / FEA (顶层实体摘要)

| 族 | OCCT 实例 / 关键字 / 最高文件命中 | NIST 实例 / 关键字 / 最高文件命中 |
|---|---|---|
| tessellated | 37 / 11 / `coordinates_list` 7 | 83 / 10 / `coordinates_list` 16 |
| pmi | 71 / 26 / `dimensional_characteristic_representation` 7 | **388 / 55** / `geometric_item_specific_usage` 22 |
| annotation | 572 / 35 / `draughting_pre_defined_curve_font` 128 | 160 / 17 / `annotation_plane` 22 |
| feature | 50 / 20 / `constructive_geometry_representation` 8 | 60 / 9 / `constructive_geometry_representation` 20 |
| fea | 90 / 45 / `control_linear_static_analysis_step` 3 | 2 / 1 |
| kinematics | 0 | 0 |

(全量逐关键字明细在 `temp/corpus/step/report/step_coverage_*.tsv`; 表在 `xtask/src/step_coverage.rs`。)

## 5. 后续切片 (优先级)

1. ~~装配树写回质量~~ (0.82 已修: `--assembly` 296 clean / 5 failed, 剩余 5 = flat 同 4 条 + trj4_s1-ai-214 畸形产品链)
2. **composite_curve** — 22 文件; 0.83 调研: 仅出现于 GEOMETRIC_SET / CURVE_BOUNDED_SURFACE 等松散线框容器 (无 B-rep 边引用), 参考 cadrs/popkern/solidcore 亦仅作 wireframe 拆段; 与 4 曲线/曲面族 (geometric_set/curve_bounded_surface/polyline/wireframe model) 合并为**线框/松散几何片**
3. **MAPPED_ITEM 读侧实例化** — 95 文件出现但语料调研为标注/呈现映射, 无几何丢失 (见 §4.2 注); 参考: springrep read.rs:459 / brepkit assembly.rs:526 / cadrs step.rs:2333 / popkern shape_reach.rs:164 均实现
4. **曲线/曲面族补全** (`geometric_set`/`geometric_curve_set`/`curve_bounded_surface`/`polyline`/`connected_edge_set`/wireframe model) — 面向 wireframe/geometrically-bounded 表示
5. **Tessellated 域** — `TESSELLATED_*`/`TRIANGULATED_*` 读 (OCCT 7 件含, NIST 10 关键字)
6. **PMI/GD&T 域** — 最大 NIST 缺口 (388 实例/55 关键字)
7. **Annotation/Drawing 域** — draughting/text/symbol/camera
8. **Feature/History (AP242)** — constructive geometry / feature components
9. **FEA / Kinematics** — 语料稀疏, 按 schema 补齐
10. **heal 幅值保真 ×29** — 反向源件修复后 |out|≠|ref|
11. **噪声尾** — 0.83 修 3 条 (loop 不连接 trj3_s1-al-214 / record missing bug31292 bug33665) + 0.84 修体积漂移 (`trj5_s1-in-214`, 圆柱面环首母线 u 展开); 剩余 flat 1 条: parse 拒绝 (`bug32314_corrupted` — 多处字节损坏, 拒收保留); assembly 附加 2 条: trj4_s1-ai-214 畸形产品链、bug31292 bounds 表示差 (bounds-from-bodies 片)

## 6. 与开源参考的成熟度对照

- cadrs: 唯一同跑 OCCT 数据集; known-bad 38 条 STEP (其中 18 条我们的 flat 往返已 clean, 3 条共同失败, 17 条双方都不行); 无写回验证; PMI/tessellated/kinematics 缺
- springrep/solidcore/brepkit/popkern: 覆盖几何+装配读, 写侧多数无装配树; 仅 springrep/solidcore 有部分复合曲线能力; 无 PMI/tessellated
- OCCT: 全 schema 域 (TKDESTEP 49 包, StepShape 209 / StepGeom 189 / StepBasic 293 / StepRepr 171 / StepDimTol 119 / StepVisual 281 / StepKinematics 172 / StepFEA 130 类), 唯一全面领先

## 7. 更新流程 (每片落库时)

1. 运行 `cargo xtask step-corpus coverage --occt` (及 `--nist`/主库), 更新第 1–4 节数字与缺口清单;
2. 改 `xtask/src/step_coverage.rs` 的 READ/GAP/IGNORE/WRITE 表 (新支持的实体移入 READ; 新增未分类实体归族; 保持 `write_list_stays_inside_the_read_ledger` 测试绿);
3. 跑 `step-corpus write-roundtrip --occt` 与 `step-heal --corpus --occt` (release), 更新第 2.2 节门数字;
4. 在本节下方"更新记录"追加一行 (日期 / commit / 变更摘要);
5. `cargo xtask ci` 全绿后提交 (tech-selection 新条目记 provenance)。

## 更新记录

| 日期 | commit | 变更 |
|---|---|---|
| 2026-12-17 | `d9ac7e4` | 初版: coverage 工具 + 分类台账 + 三语料零 unknown; OCCT wrt 296/5, heal 634/30; 目标定为 OCCT 同等成熟度 |
| 2026-12-17 | `33c75c1` | 0.82: 装配树写回修复 (嵌套子树/occurrence 标签/几何包围盒/PDS 引用); `--assembly` 215→296 clean, import 691→698/2; MAPPED_ITEM 语料调研注记 |
| 2026-12-17 | `0b9e1be` | 0.83: 读侧鲁棒性 (断开环面接受/缺 bound 跳过/缺记录 solid 跳过); flat 296→299/2, assembly 296→298/3, import 698→699/1, heal 633→636 例 603→606 clean; composite_curve 语料调研并线框片 |
| 2026-12-17 | `52badb3` | 0.84: 面积测量母线起环 u 展开修正; trj5_s1-in-214 flat clean → flat 299→300/1 (唯一剩余 bug32314 损坏拒收), assembly 298/3 不变, heal 636/606/30 不变 |
