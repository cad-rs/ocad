# 偏移、加厚、抽壳与切片：开源内核竞品实现调研（O-501..O-504, O-601）

**调研日期**: 2026-12-21；2026-12-23 续查（补齐 SMLib/usd-brep 流水线、SolidCore 现行 executive 与空腔事件、opennurbs、九阶段收敛与许可分层）。**性质**: 只读源码调研，为 `docs/offset-shell-design.md` 与 ADR 0006 提供依据。本文为独立调研文档；结论稳定后可并入共享台账 `docs/competitor-survey.md` 与 `docs/tech-selection.md`。

**调查方式与可信度（2026-12-23 核对）**: 源码级深读 OCCT（`~/works/OCCT`）、SMLib/usd-brep、SolidCore、brepkit、cadrs、popkern、truck、fornjot、opennurbs（McNeel 快照）；`rocct`（`temp/rocct`）与 `rcad-pro` 均按其自述为 OCCT 的 Rust 移植，只用于核对缺口，不作为算法真值。CadQuery/build123d/FreeCAD 是 OCCT 的语义包装层，Manifold/CGAL/OpenSCAD 是 2D 轮廓偏移，未作为内核实体偏移实现候选（见 §2.10）。`temp/wp0.5-pcurves-refs/opennurbs` 是一个同名旧 GPL 项目（仅点/曲线骨架，不是 McNeel openNURBS），实际核对对象是 `temp/wp0.5-pcurves-refs/opennurbs-mcneel`。

## 0. 范围、基线与核对方式

**目标操作**（`docs/requirements.md` 4.2）:

- **O-501 曲面偏移**: 面或壳沿法向偏移给定距离。
- **O-502 实体偏移**: 实体的所有面向外或向内偏移。
- **O-503 加厚**: 面或壳加厚为实体。
- **O-504 抽壳**: 移除面形成空腔（P0 等厚度，多厚度为 P1）。
- **O-601 切片**: 用面截取实体，保留一侧。

**核对范围**: 本地只读快照

| 代号 | 路径 | 说明 |
|---|---|---|
| OCCT | `~/works/OCCT` (`src/ModelingAlgorithms/TKOffset`, `TKGeomAlgo`, `TKBO`, `TKFeat`, `Draw`) | 8.0.2，HEAD `83f9abe947` |
| rcad-pro | `~/works/rcad-pro` (`rocct/libs/rocct-algo/src/offset`, `rocct/libs/rocct-kernel/src/g3d/geom`) | OCCT 1:1 Rust 移植，只用于核对缺口，不作为算法真值 |
| SolidCore | `temp/face-window-survey/repos/solidcore` | 源码与 `docs/offset-and-shell.md`；其上游为 SMLib（Apache-2.0） |
| SMLib / usd-brep | `temp/wp0.5-pcurves-refs/usd-brep` (`source/SMLib/src/SmOffsetExecutive.cpp`, `.agents/operations/offset.md`, `.agents/skills/smlib-kernel-operations/references/offset-shell-internals.md`) | NVIDIA SMLib，SolidCore 的直接上游；Apache-2.0 |
| Brepkit | `temp/face-window-survey/repos/brepkit` | `crates/offset`, `crates/operations`；AGPL-3.0-only（另有商业许可） |
| Cadrs | `temp/face-window-survey/repos/cadrs` | `crates/cadrs_kernel/src/native/offset`, `surfacing.rs` |
| Springrep | `temp/face-window-survey/repos/springrep` | `src/edit.rs`, `src/sheet/`, `src/measure/slice.rs` |
| Workpiece | `temp/face-window-survey/repos/Workpiece` | `lib/shape/src/thick.rs`, `split.rs`, `ops/faces`, `ops/bodies` |
| Popkern | `temp/face-window-survey/repos/popkern` | `crates/popkern-shell`, `crates/popkern-blend/src/offset` |
| Geop | `temp/oss-ssi-survey/data/geop` | `core/geop-core-geometry/src/nurb_surface`, `lib/geop-lib-shell`, `docs/smlib-comparison/offsets.md` |
| Truck | `temp/wp0.5-pcurves-refs/truck` | 仅几何装饰器 `Offset<T,N>`；Apache-2.0 |
| opennurbs | `temp/wp0.5-pcurves-refs/opennurbs-mcneel` | McNeel openNURBS，`ON_OffsetSurface` 距离函数装饰器；专有许可 |
| Fornjot | `temp/face-window-survey/repos/fornjot` | 早期 Rust CAD 实验；0BSD；无实体偏移流水线 |
| Mitcad | `temp/mitcad-survey/data` | OCCT 补丁与行为记录（用于核对 OCCT 已知失败模式） |

快照目录多数由拷贝得到，目录内没有独立 `.git`，因此以“路径 + 文件 + 行”作为出处；文件行号以 2026-12-21 快照为准，2026-12-23 续查新增条目以该日快照为准。

**未逐行核对、不构成候选**: SolveSpace、SISL/GoTools、IRIT、BRL-CAD 等基线名录中的非候选项目本轮没有逐行核对源码；vcad、barocss、OpenGeometry 在本地快照中按关键字检索未见通用 B-rep 偏移/抽壳/加厚实现（vcad 以布尔与网格 CSG 为主）；opencamlib 只做三角网格切片（`docs/competitor-survey.md:89`）。

---

## 1. 逐项目实现表

| 内核 | 覆盖 | 方法族与流水线 | 核心机制 / 关键边界 | 已知局限与对 ocad 的启示 | 源码出处 |
|---|---|---|---|---|---|
| **OCCT** | O-501/502/503/504 全覆盖；多厚度（`SetOffsetOnFace`）；无专用 O-601，切片由 Splitter / SplitShape / 布尔完成 | 面向 `BRepOffset_MakeOffset` 的“面偏移 → 连接（Arc 或 Intersection）→ 3D/2D 求交 → 修剪环重建 → 壳/实体装配”。`BRepOffsetAPI_MakeOffsetShape::PerformByJoin` 驱动；`PerformBySimple` 只做 `BRepTools_Modifier` 的无求交映射。 | **面偏移**: `BRepOffset::Surface` 对平面/圆柱/圆锥/球/圆环给出闭式同族曲面，其余用 `Geom_OffsetSurface`（基底 + 有符号距离），半径过零返回 Reversed/Degenerated（`BRepOffset_Status.hxx`）。`BRepOffset_Offset` 同时生成面、边（管/扫掠）、顶点（球）偏移。**连接**: `Join=GeomAbs_Arc` 在凸/凹棱边生成管、顶点生成球；`Join=GeomAbs_Intersection` 延长相邻偏移面并求交（`BuildOffsetByInter`）。**后处理**: `BRepOffset_Inter3d`/`Inter2d` 求偏移面/边相交，`MakeLoops`/`MakeFaces` 重建修剪环，`MakeShells`/`MakeSolid` 组装；`MakeThickSolid` 将原始面与偏移壳按帽子面缝合为空心体。**厚实体**: `AddFace` 指定开口面，`SetOffsetOnFace` 逐面厚度。**Complete 模式**: `BRepOffset_MakeOffset_1.cxx` 用 `BOPAlgo_Builder` + `MakerVolume` 处理自交拆分/体积，但只支持平面情形。**流程细节（2026-12-23 续查）**: `BRepOffset_MakeOffset::Build` 顺序为 `BRepOffset_Analyse`（边两侧相切/凸凹/曲率分块 + 顶点类型）→ 每面 `BRepOffset_Offset` → `Tool::EnLargeFace`（按邻面偏移的斜接距离真实延拓放大面）→ `Inter3d::CompletInt`/`ConnexIntByInt`（邻面偏移面求交；平面∩平面走 `PerformPlanes` 快路径，一般对走 BOP PaveFiller SSI；截面曲线与双侧 pcurve 存入 `BRepAlgo_AsDes` 影像表；`CheckIntersFF` 按 RefEdge 连通性过滤）→ `Inter2d::Compute`/`EdgeInter`（每面把 AsDes 内新交线 pcurve 两两 2D 求交，**顶点容差 = 交点与两侧 3D 点互距的最大值**）→ 交线按 paves 分割、无效侧丢弃 → `MakeLoops`/`MakeFaces`/`MakeShells`/`MakeSolid` 装配。另有 `BRepOffset_MakeSimpleOffset` 简化路径（不斜接/圆角延伸合并）。 `SelfInter` 调用在 `BRepOffset_MakeOffset.cxx:934` 被注释掉（见 `BRepOffset_MakeOffset.cxx:2154` 的定义）。 | 文档明示限制：输入需至少 C1；距离过大会在面内自交、非相邻偏移面相交或翻面；>3 条棱交于顶点可能失败；C0 B 样条不可用（`BRepOffsetAPI_MakeOffsetShape.hxx:63-141`）。`SelfInter` 选项注释称“尚未实现”（同文件 :87-93）。`MakeThickSolid` 在偏移失败时可能把输入体原样当作完成返回（Mitcad 记录，见 §2.4）。**启示**: 解析同族映射、Arc/Intersection 两种连接、开口面+厚度逐面接口、历史 `Generated/Modified/IsDeleted` 都是必须对齐的行为边界；但 OCCT 的老式 3D/2D 修补 + 静默失败不可照搬；其 `EdgeInter` 顶点容差纪律（容差吸收两侧 3D 互距，不做全局一致性否决）可作行为规格。 | OCCT `src/ModelingAlgorithms/TKOffset/BRepOffset/BRepOffset.cxx:44-220`, `BRepOffset_Offset.cxx`, `BRepOffset_MakeOffset.cxx:837-1056, 1083-1185, 1277-1500, 1893-1985, 2991-3160, 3691-3890`, `BRepOffset_Inter3d.cxx:91, 446`, `BRepOffset_Inter2d.cxx:416-610, 1830`, `BRepOffset_Tool.cxx:129, 3437`, `BRepOffset_MakeOffset_1.cxx:15-17, 529-...`, `BRepOffsetAPI_MakeOffsetShape.hxx:63-141`, `BRepOffsetAPI_MakeThickSolid.hxx:38-115`, `BRepOffset_MakeSimpleOffset.hxx:26-60`, `BRepOffset_Analyse.hxx:39-105`, `Geom_OffsetSurface.hxx:37-118`, `BRepAlgo_AsDes.hxx` |
| **OCCT 切片工具链** | O-601 的通用基础 | Splitter（通用 fuse 分组拆分）/ SplitShape（局部投影线切面，Left/Right 分区）/ 布尔交差 | `BOPAlgo_Splitter` 把 Objects 被 Tools 分割，只保留 Objects 的拆分结果，不区分保留哪一侧；`BRepFeat_SplitShape` 把 wire/edge 投影到面并重建，提供 `DirectLeft/Left/Right` 面列表；要“保留一侧”需再按侧分类或与半空间/工具实体做布尔。 | 没有一个 API 直接表达“用面切实体并只保留一侧”；ocad 的 O-601 应给出显式 `keep` 语义与类型化“未切穿/不分割”错误，避免调用方自行拼接后得到退化结果。 | `BOPAlgo_Splitter.hxx:31-65`, `BRepFeat_SplitShape.hxx:40-100`, `BRepAlgoAPI_Splitter.hxx` |
| **SMLib / NVIDIA usd-brep** | O-501..O-504 全覆盖（`extended_offset` 控制凸边延长求交；`self_intersection` 选项）；shell = 偏移 + 布尔差 | **两阶段式 12 步**：`SmOffsetExecutive::DoSolidOffset` → `DoExtendedOffset`（`SetExtendConvexEdges`）。面偏移（`BuildOffsetOfFaceuse`，平面特例 uv 平移映射）→ 每面自交数据（`SmSSIData`）→ 边偏移（`BuildOffsetOfEdgeuses`：邻偏移面 SSI 求交，交线即偏移边，带双侧 uv）→ `RemoveExcessFaces` → 缺口侧壁（`BuildSideWallOfEdgeuse`）→ 延拓面（`GetCreateExtendedSurface`：uv 域延伸）→ `SyncronizeOffsetEdgeuses` → 顶点偏移（`BuildOffsetOfVertex`）→ 补缺口（`FillGapEdgeuses`）→ `PiecewiseMerge` → `StitchIntoSolid` → 复检 `RemoveExcessFaces`。 | 公开 API（`SmApiBrep.h` / `.agents/operations/offset.md`）给 `distance`、`extended_offset`（True=延长/求交凸边成锐角，False=平滑但可能留缝）、`self_intersection`（True=检测并消解凹区自交）、`faces_to_shell`（开口面）、`create_solid`。源码注记说明 `extended_offset`/`self_intersection` 都不是通用有效性保证：距离过大会塌缩特征/产生非流形，输出为空时需查 merge/stitch。 | **启示**: 阶段数最全、与 SolidCore/OCCT 同构，是 SolidCore 的直接上游；Apache-2.0，可作为缺口阶段的主移植参照（保留署名；按规则 7 在代码中抽象表述、在 `docs/tech-selection.md` 记 exact provenance）。其 remove-excess/补缝属于旧式修补，不应照搬静默降级。 | `usd-brep/source/SMLib/src/SmOffsetExecutive.cpp:381-1055, 1106-1969, 2128-2231, 2238-2347, 2363-2605, 2812-2907, 2916-2968, 2975-3226, 3233-3347, 3354-3577, 3644-4086`; `usd-brep/.agents/operations/offset.md:1-100`; `usd-brep/.agents/skills/smlib-kernel-operations/references/offset-shell-internals.md:1-65`; `usd-brep/source/SM_API/inc/SmApiBrep.h` |
| **SolidCore** | O-501..O-504 全覆盖（含每面位移、抽壳/加厚/实体偏移统一）；S1–S4 源码已落地，S5 待接线 | **统一偏移构造** `OffsetSpec::{Shell, Thicken, SolidOffset, PerFace}`: S1 每面偏移片（解析闭式或认证 B 样条）→ S2 棱边斜接/切向边/台阶壁/锥顶球帽，得到闭合有向原始偏移面 Σ（允许自交）→ S3 对 ∂B ∪ Σ 求曲面排列并记录重合重数 → S4 用绕数 `(w_B, w_Σ)` 组合分类单元（Outside/Material/Cavity），输出边界片角色 → S5 提取；另保留旧 executive 路径处理局部细节/回退。 | **S1**: 解析面精确偏移；一般 B 样条按 Greville 插值成双三次网并用 Elber–Cohen 界在 Bernstein 基上逐片证明误差 `abs(G−O) ≤ abs(τ) + (abs(e)+abs(τ)²)/abs(d)`，正则性用 `det(I−dW)>0`（同源多项式），超预算或翻折即类型化拒绝并报最大安全壁厚；解析半径过零分 Regular/Inverted/Spine。**S2**: 斜接通过几何推导的 reach 延长偏移面后求交（非固定倍数）；切向边直接精确映像；不同位移面之间生成 step wall；锥/球外凸顶点生成球帽；`Spine` 面丢弃并由邻面跨接；验证 `∂Σ=0` 与边在两面容差内。**S3/S4**: 与布尔合并器共用曲面排列；重合片保存正负重数；BFS 从无界单元传播绕数并检测环路一致性；按 `OffsetSpec` 分类：抽壳内/外、实体偏移内/外、加厚、逐面偏移各有规则；`ShellLeavesNoCavity`、`WallsTouch` 等精确拒绝；不需要采样。**开口**: 抽壳开口面保留原位（位移 0），由 ∂B 与 Σ 的排列自然产生 Cavity/Outside 的 Opening 片。**现行 executive（2026-12-23 续查）**: `offset_executive/` 仍跑另一条路径——偏移 → 延拓 reach（一阶采样 + 1d 裕度、最短跨缩放）+ `Continuity::Ruled` 延伸 → 邻面 SSI 斜接（取距源边最近交线段；相切边不斜接、trim 承载、端点按接触规则读 `V+d·n(V)`）→ 合并 → 隐式偏移换认证网 → shell 布尔差 / thicken 缝合；空腔事件独立建模：lens 面消亡（`empty_lens.rs`）、chamfer strip 的直线骨架边事件（`eliminated_strip.rs`）、柱状凸台分支的 Farkas 精确空胞证书（`extinct_branches.rs`）；`wall_room.rs` 做向内前的空腔见证。 | 设计文档明确：偏移是**定义曲面的偏移**，不是网格偏移；绝不在存在定义时偏移逼近网；折叠/塌陷在构造前拒绝，不先构造再修；输入容差贯穿，只增不减；工作有界预算。源码 `construction.rs` 显示 S1–S4 已落地、S5（提取与切换主路径）尚未完成，旧 executive 仍在跑 S1 并承担圆角/局部操作等。`docs/offset-and-shell.md` 是旧设计说明（其中 §5.1 仍称 S2–S5 open），以源码为准。**启示**: S1–S5 + 绕数规则是当前最成熟、最统一的公开设计；ocad 应把它作为目标架构，但按阶段落地，不能在 M2 一口吃成；先跑通九阶段交集合并骨架（设计文档 §6.9），S3–S5 绕数体系在阶段 9 需要时接入。 | `solidcore/docs/offset-and-shell.md:28-155, 155-305, 305-565, 789-932`; `solidcore/crates/solidcore-offset/src/offset/construction.rs:1-39`; `solidcore/crates/solidcore-kernel/src/offset/construction/sheets.rs:1-136, 2545`; `solidcore/crates/solidcore-offset/src/offset/construction/mitres.rs:1-58, 90-172, 293-330, 714-724`; `arrangement.rs:1-25, 88-160, 712-724`; `labels.rs:1-28, 41-145, 202-267, 574-585`; `offset_executive/{p1,p2}.rs`, `offset_executive/{reach,merge,empty_lens,eliminated_strip,extinct_branches,wall_room}.rs`; `crates/solidcore-ops/src/offset.rs:1-24, 606, 905, 1054` |
| **Brepkit** | O-501..O-504 覆盖；O-601 为平面切两半 + 面印刻拆分 | `brepkit-offset` 9 阶段：边分类 → 偏移面 → 3D 面面求交 → 2D pcurve 求交 → 分边 → 弧连接 → 重建环 → 装配壳/体 → 去自交。模块一一对应：`analyse.rs`/`offset.rs`/`inter3d.rs`/`inter2d.rs`/`arc_joint.rs`/`loops.rs`/`assemble.rs`/`self_int.rs`；`image.rs` 是拓扑映像快捷路径（解析面且拓扑不变时直接按顶点/边/面映射，含抽壳内外面与开口 rim），对应 OCCT 的 AsDes 角色。 | 解析偏移同族闭式；NURBS 用 16×16 采样重拟合（`offset.rs` 明确日志“not an exact analytic offset”）。`shell_op.rs` 解析面片通过顶点 miter 线性方程逐面内偏；曲面失败时退回多边形壁。`thicken.rs` 平面直接拉伸，圆柱/球按径向缩放，圆锥/圆环仅当边保持线/圆。`offset_face.rs` 对 NURBS 自适应采样并按曲率提示警告（不拒绝）。`split.rs` 用包围盒工具布尔把实体切成正负两半；`imprint.rs::split_by_faces` 用 GFA 印刻并返回多个体。 | `self_int.rs` 明确“self-intersection removal not yet implemented”，调用即返回错误；NURBS 偏移无误差界且不拒绝翻折；`shell_op.rs` 曲面退回多边形壁会丢解析曲面/精度。**启示**: 9 阶段流水线与 ocad 布尔/Pave 思路接近，可借鉴“精确映像快捷路径”；但采样重拟合、无证书、静默降级为多边形都是反例。 | `brepkit/crates/offset/src/lib.rs:1-45, 128-160`; `offset.rs:1-190`; `image.rs:1-70`; `self_int.rs:1-30`; `crates/operations/src/shell_op.rs:1-220`; `thicken.rs:1-100`; `offset_face.rs:1-100`; `offset_trim.rs:1-70`; `split.rs:1-100`; `imprint.rs:55-110`; `section.rs:208-237` |
| **Cadrs** | O-501..O-504 覆盖；切片用绘图剖切（拉伸切区 + 布尔减），无独立 keep-side 切片 API | `native/offset/` 按规格分派而非固定流水线：`sharp`（移动面 + 局部拓扑事件 + 棱柱/受钻体特例；`mod.rs` 另含 `moved_by_slabs` 局部移面）、`round`（Minkowski 体积：面 `slab`、棱边 tube、顶点 ball 的并/差）、`slab`（面沿法向扫掠）、`wire`（平面轮廓精确 2D 偏移 + 自交裁剪）、`prism`（曲侧棱柱内缩）。`ShellSpec { remove, thickness, outward, hollow, sharp, nothing_hollowed }`；`OffsetSpec { distance, faces, sharp }`；`ThickenSpec { bodies, faces, profiles, along, against, sharp }`。 | 解析面精确偏移映射（平面/圆柱/圆锥/球/圆环/拉伸/旋转/滚动球）；B 样条在自身基上取偏移点网格拟合并按插值误差细分（非证书）。锐利模式优先 `replace_surfaces` 保持拓扑；拓扑变化时按事件处理（棱柱按 2D 轮廓偏移拉伸、孔被移动面穿过则去孔重钻、面被吞噬等），并检查实体有效性。圆角模式对凸体闭式构造柱面/球帽，其余用 slabs ∪ tubes ∪ balls 布尔合并；抽壳优先从支撑面定义算空腔（`cavity_of_supports`），凹边/相交/曲面时用 `inner_core`/`cavity_by_regions` 等多路径尝试；`nothing_hollowed` 显式规定“壁厚占满”时拒绝/原样返回。加厚平面/圆柱带直建，多面片先缝合成片再壳化并封边。 | 默认 `sharp` 为 false（圆角/Minkowski 语义），与 OCCT 默认 Arc 一致；锐利偏移对任意外形并不总能构造，靠特例和布尔补偿；`shell` 内部尝试多条路径与回退，行为复杂。**启示**: `nothing_hollowed` 策略应进入 ocad API；圆角/实体偏移的“精确解析特例优先 + slab/tube/ball 兜底”在 M2 务实；但“多路径回退”需类型化记录而不是暗中换语义。 | `cadrs/crates/cadrs_kernel/src/native/offset/mod.rs:1-30, 216`; `sharp.rs:18-140, 348, 507`; `round.rs:1-20, 759-800, 1705-1840`; `slab.rs:1-120`; `surfacing.rs:1-10, 65, 566`; `types.rs:1513-1546, 1992-2000, 2189-2206`; `crates/cadrs_core/src/section.rs:1-15` |
| **Springrep** | O-501..O-504 覆盖；切片是平面截线（`measure::slice`），不是保留一侧的实体切割 | 构造式布尔为主：**抽壳** `edit::shell` 先把保留面沿法线移动（open 面不动），用 `offset_faces_traced` 追踪闭面/同拓扑，再与原始体做差/配对；若沿棱边闭面/凹角无法跟随，退回 `hollowed`（按定义的近距体）或 `opened`（开面切出）；**偏移** `edit::offset` 先尝试解析特例（凸多面体、钻孔体、回转体、圆环）闭式生成，再走“移动面 + 圆角”或 Rossignac–Requicha 的 `grown`: 实体 ∪ 各面 slab ∪ 凸棱 tube ∪ 顶点 ball 布尔并；**加厚** `sheet::thicken` 分 `front/back` 两侧，`Corners::{Sharp,Rounded}`，沿自由边界加法向直纹侧壁；片偏移 `sheet::offset`。 | 特殊类闭式构造很完整：`offset_convex.rs` 对凸多面体按 Minkowski 球和逐面/逐棱/逐角精确构造；`offset_drilled.rs` 对直通孔按“无孔体偏移后重新钻孔”处理；`offset_turned.rs` 对回转体按子午线偏移/凸包处理，含圆环长过轴（apple）情形。一般抽壳对“开面在凹角”限制较多，失败时报 `Unsupported` 或明确 `InvalidInput`。切片 `measure::slice` 逐面求平面交线并链成闭合曲线，支持片体与实体，不做布尔；另与布尔 section 对拍。 | 无通用 B 样条偏移认证；一般非解析/复杂拓扑依赖布尔回退；开面/凹角/闭壁组合有特定限制与报错。**启示**: “解析特例闭式 + 布尔构造兜底 + 失败命名原因”适合作为 ocad 早期分层；`measure::slice` 的逐面链式求交可作为未来非破坏性截面查询（与 O-601 不同）的参考。 | `springrep/src/edit.rs:1-120, 346-520, 816-860`; `edit/offset_convex.rs:1-40, 199-230`; `edit/offset_drilled.rs:71-120`; `edit/offset_turned.rs:1-40, 335-350, 470-480`; `sheet/thicken.rs:1-90`; `measure/slice.rs:1-45` |
| **Workpiece** | O-501..O-504 覆盖；O-601 的“用面/平面切体保留侧”很完整（`Split` 操作） | 构造式 Minkowski 布尔：`lib/shape/src/thick.rs` 把面偏移分解为面 slab、边 tube、角 ball 并组合；`thickened` 处理生长/收缩/抽壳（开面用 `open` 列表，指定壁厚层），`shelled` 先按移动面锐接，失败时比较定义壁厚与圆角壁，特定内凹棱边直接拒绝；`faces_offset` 移动指定面并延伸相邻面；`thicken` 生成面片 slab 并在 parting 棱边补 tube 或锐接。`offset_surface` 解析同族精确，其余在自身 NURBS 基拟合/升阶到误差内。**切片**: `ops/bodies/src/split.rs` 定义 `Keep::{Both,Front,Behind}` 与 `by`（基准平面/平面面/任意贯通面/片体）；平面用外扩长方体布尔交/差，曲面片体用各面法向平均扫掠成长方体块后布尔。 | 平面/圆柱/球/圆锥/圆环边界判断直接，数值采用解析距离；`offset_surface` 高阶拟合降低节点数，但不做区间证书。`shelled` 遇到内部凹棱边且不能用锐接时明确拒绝；`split` 对“面未贯穿/穿过内部”会 `ensure` 报错；`split` 只在两侧都非空时输出，返回前检查包围/体积。`ops/faces/src/shell.rs` 标注厚度到首面；`thicken` 支持 Front/Back/Both 与 Sharp/圆角、组合方式。 | 无认证误差界；任意片体扫掠成封闭块假设片体法向一致且开边界在实体外；复杂自由曲面偏移/抽壳鲁棒性有限。**启示**: `Keep::{Both,Front,Behind}` 与“工具必须贯穿，否则明确报错”的语义可直接借鉴；`Split` 的 API 形状接近 ocad O-601。 | `Workpiece/lib/shape/src/thick.rs:1-20, 35-130, 223, 2546-2680, 4386-4560`; `ops/faces/src/shell.rs:1-100`; `ops/faces/src/thicken.rs:1-100`; `ops/bodies/src/split.rs:1-205`; `lib/shape/src/split.rs:14-95`; `ops/surface/src/surface.rs:225-380`; `lib/boolean/src/sliced.rs:1-70` |
| **Popkern** | O-501..O-504 覆盖；多厚度（`shell_variable`）；方向含 Midplane；O-601 通过布尔/单元复形 `split` 实现 | `popkern-shell` 8 阶段进度化（`offset.rs` 的 `offset_solid_impl` 配 `StageTracker`，每阶段一条进度事件，大偏移可观测/取消）：面分类 → 偏移面（解析闭式或拟合 NURBS + 实测偏差）→ 克隆内/外皮 → 面塌陷消解 → 连接分类（测地判断 smooth/resolvable/gap）→ 顶点/棱边重算 → 塌陷门控 → 应用偏移几何 + 弧形连接（圆柱/环面/球帽）→ pcurve 重算 → 全局自交修剪 → 校验。`thicken` 两侧各走一条 skin ladder 再装配封边；`shell` 支持 Direction Inward/Outward/Midplane 与 `ShellOptions { allow_partial, join_style, trim_policy, non_manifold }`。 | **偏移面**: 解析面闭式精确（含径向法向符号与 spindle torus 特判），自由曲面 degree-3 最小二乘拟合、实测最大偏差记录并在超容差时拒绝（`approximation_deviation`），曲面自交折叠用距离图/采样检测并拒绝。**连接**: `JoinStyle::Arc` 为默认（Minkowski 忠实，填 tube/canal + 球角），无法服务的角点类别降级为 `Intersection` 并附 warning；`Intersection` 延长求交。**自交/修剪**: `TrimPolicy::Trim` 在装配后做全局自交扫描、删除未实现偏移距离的区域并沿交线重闭；`Decline` 返回区域报告；自由曲面 fold 两种策略都拒绝。**折叠**: `collapse_check` 用弦投影检测反转并路由到 trim；`collision`/`max_safe` 预检三界（面消失、边塌陷、薄壁闭合）返回绑定实体与最大安全值。 | 实现极复杂（17k+ 行），并带大量“回退/降级警告”；部分类别只能降级到 Intersection；自由曲面折叠仍拒绝；`allow_partial` 会自动删除失败面并警告。**启示**: 显式的 `JoinStyle`/`TrimPolicy`/最大安全值/绑定实体/降级警告和最终校验正是 ocad 类型化错误模型需要的；但不应复制其庞杂的逐类回退，统一 S1–S5 更简洁。 | `popkern/crates/popkern-shell/src/lib.rs:1-180`; `types.rs:1-160`; `offset.rs:1-260`; `thicken.rs:1-220`; `surface_offset.rs:1-200`; `max_safe.rs:1-140`; `collapse_check.rs:1-120`; `join_classification.rs:1-160`; `global_si_trim.rs:1-180`; `crates/popkern-blend/src/offset/mod.rs:1-110`; `analytic.rs:1-220`; `nurbs.rs:1-180`; `nurbs_fit.rs:181-260`; `crates/popkern-script/src/body_partition.rs:1-80` |
| **Geop** | O-501..O-504 覆盖（直接拓扑重建式抽壳/加厚/面偏移）；多厚度 `thicker`；O-601 未见独立操作（布尔 section/切片由草图与布尔承担） | `geop-lib-shell` **直接构造空腔而非布尔**：每个保留面沿法线偏移（解析/旋转面闭式，其余用 `NurbSurface3D::offset` 拟合 + 多项式包围界），内侧面逐面重建（顶点由多偏移面 `meet` 求解，边由两面偏移求交/精确线弧/追踪），塌陷的面收缩并跨接、翻面消失，开口面生成 rim（开口在内凹角时退化为原实体减内壳的布尔），自由边加直纹侧壁；每壳逐一处理空腔/void；最后 `refuse_crossing` 检查自交。 | **认证偏移**: `core/geop-core-geometry/src/nurb_surface/offset_fit.rs` 在基底自身有理基上拟合偏移 `S + dN`，用 Bernstein 系数界和 `1/abs(m)` 多项式拟合给出控制点扩界，使网严格包含真实偏移；正则性以 `I − d II` 正定在 Bernstein 区间上判定；`offset.rs` 处理极点/锥顶闭合与局部闭合，翻折/塌陷返回错误。**多厚度**: `shell(..., thicker: &[(FaceId, Scalar)])` 已按面传厚度。**局限**: 自由曲面边/一般交线内侧边早期只能线/圆，现以 SSI 追踪补；开口切线/内凹角/void 等有明确拒绝项（见 `docs/smlib-comparison/offsets.md` §2 各节与 §6 状态）。 | 设计文档直言：直接构造无共面布尔退化，名字按实体逐个保持；早期“内壳自交不检测”是静默错误，后来加 `refuse_crossing`。**启示**: 认证偏移的**多项式界证明**与**直接重建**很值得参考；`thicker` 逐面厚度接口证明多厚度可自然进统一流水线；拒绝清单（§2）就是 ocad 的边界用例清单。 | `geop/core/geop-core-geometry/src/nurb_surface/offset.rs:1-140`; `offset_fit.rs:1-130`; `lib/geop-lib-shell/src/shell.rs:1-115, 120-355`; `ops/geop-ops-surface/src/offset.rs:15-60`; `ops/geop-ops-surface/src/thicken.rs:20-80`; `docs/smlib-comparison/offsets.md:14-78, 130-348, 362-434` |
| **Truck** | 仅几何偏移装饰器 | `truck-geometry::decorators::Offset<T,N>`：参数曲线/曲面沿法向场偏移的 `ParametricCurve/Surface` 包装（可变长度 `NormalField`），提供求值、导数、参数反查。 | 无实体偏移/抽壳/加厚/切片模块；不做拓扑连接、裁剪、自交或折叠处理。 | **启示**: `Offset` 作为“定义”的求值装饰器与 ocad 的 `Surface::Offset` 思路一致；实体级操作需另建。 | `truck/truck-geometry/src/decorators/offset/curve.rs`, `surface.rs`; `truck-geometry/tests/offset.rs` |
| **openNURBS (McNeel)** | 仅几何偏移装饰器 | `ON_OffsetSurface` 程序化偏移曲面：`ON_OffsetSurfaceFunction` 由调用方给出每参数的距离函数（bump 函数混合），提供求值/导数/参数反查；无 B-rep 级流水线（Rhino 的壳命令在应用层）。 | 距离函数化（非恒定距离）、程序化求值；不做拓扑连接、裁剪、自交或折叠处理。 | **启示**: 距离函数化是偏移定义层的另一形态，与 ocad 的 `Surface::Offset`（基底 + 有符号距离）同属“定义优先”；实体级操作仍需自建。许可为 McNeel 专有（只读）。 | `opennurbs-mcneel/opennurbs_offsetsurface.cpp:1-885`, `opennurbs_offsetsurface.h:1-362` |

**无实体偏移流水线的项目（2026-12-23 续查）**: fornjot、fidget、rocct、stepcode、pmp、libigl、geometry-central 未见内核级实体偏移流水线（网格/隐式/STEP/2D）；Workpiece 只有构造式 Minkowski 布尔（已列本表），不形成阶段化流水线；truck/openNURBS 只做几何装饰器。rocct 是 OCCT 的 Rust 移植，offset 模块按 OCCT 包名拆分（`brep_offset_*`），只用于核对缺口与行为差异，不作为独立实现来源。

---

## 2. 行业收敛、差异与坑点

### 2.1 偏移面的表示：定义优先，解析同族，其余定义 + 逼近

- **解析同族是共识**：所有实现（OCCT、SolidCore/SMLib、Brepkit、Cadrs、Springrep、Workpiece、Popkern、Geop）对平面、圆柱、圆锥、球、圆环都给出闭式同族映射（OCCT `BRepOffset.cxx:44-220`；SolidCore `docs/offset-and-shell.md:68-95`；Popkern `analytic.rs:1-220`；Cadrs `sharp.rs:18-140`）。半径过零的路径分为“翻面同族曲面（Reverse/Inverted）”与“退化为轴/点（Spine/Degenerated）”，不是统一报错（OCCT `BRepOffset_Status.hxx`；SolidCore `sheets.rs:112-136`）。
- **自由曲面两条路线**：
  1. **隐式定义 + 按需逼近**：保留 `S + d·N` 定义（OCCT `Geom_OffsetSurface`；SolidCore `OffsetSurface`；Truck `Offset`），需要求交/布尔时再替换成带误差界的网（SolidCore `replace_implicit_offsets`，`p1.rs:1459`）；最终答案尽量回到定义。
  2. **直接在基底参数域拟合并记录误差**：Cadrs/Workpiece/Popkern 用插值/拟合；Geop 进一步给出多项式包围证书；SolidCore 给出 Elber–Cohen 证书。
  Brepkit 的 16×16 均匀采样重拟合是最弱形态（`brepkit/crates/offset/src/offset.rs:150-190`），无误差界也不拒绝折叠，不能作为目标。
- **参数化陷阱**：解析映射不一定保持 `(u,v)`。圆锥沿法向偏移后，若保持同一 (u,v) 参数会需要轴向参数平移（OCCT 通过移动参考原点保持 V，`BRepOffset.cxx:78-120`；Popkern 注释明确圆锥精确臂改变轴向参数、继承 pcurve 会失效，`popkern-shell/src/offset.rs:190-210`）。因此“复制原修剪环/ pcurve 到偏移面”必须先检查参数映射；不能默认同参数。
- **可认证性的现状**：SolidCore 和 Geop 给出可证明的误差界，但阈值/做法不同——SolidCore 用双三次网 + Bernstein 上的 Elber–Cohen 界，Geop 用基底自身基 + 控制点扩界与 `I−dII` 正则性证明；其余要么实测偏差（Popkern）、要么只采样（Brepkit/Cadrs/Workpiece/OCCT）。`docs/requirements.md` 4.16 的“定义与逼近并存、误差不累积、默认证明不了就拒绝”只有 SolidCore/Geop 接近完整。

### 2.2 棱边缺口闭合：锐接（延长求交）与圆角（滚动球）是两种语义

- **Sharp / Intersection**：相邻偏移面延长到相交，形成尖角内/外角。OCCT `Join=GeomAbs_Intersection`（`BRepOffset_MakeOffset.cxx:1277`），SolidCore 的扩大偏移与 S2 mitre, Cadrs `sharp`, Springrep `Corners::Sharp`, Workpiece `sharp`, Geop 的 `meet`+重建，Popkern `JoinStyle::Intersection`。
- **Round / Arc（Minkowski 忠实）**：凸棱生成管面（直线棱→圆柱，圆棱→圆环/环面段），凸顶点生成球帽；凹向偏移对应凹棱的滚动球壁。OCCT `GeomAbs_Arc`（默认，`BRepOffsetAPI_MakeOffsetShape.hxx:87-100`，`BuildOffsetByArc`），SolidCore 的 rounded offset / 球帽、Cadrs `offset_rounded` slabs/tubes/balls、Springrep `grown`/`offset_convex`、Popkern `JoinStyle::Arc`（默认）、Geop 早期没有弧连接（其对比文档列为缺失项）。
- **延长距离（reach）不能拍脑袋**：SMLib 历史上用固定倍数被验证为脆弱；SolidCore 用切线平面求 meet 的几何 reach（`reach.rs:191`），并对 B 样条面给出 `shortest_across` 界；局部操作保留固定 2.5 倍半径是明示例外而非先例（`docs/offset-and-shell.md:220, 903-932`）。ocad 应使用几何推导 reach + 一个偏移量的交叉余量；对 B 样条要么用认证界要么在无证书模式下记录估计。
- **交点分支选择**：仅“取离原棱中点最近的交线”在多个分支/周期面上会选错；Geop 文档明确建议按拓扑端点归属选分支（`geop/docs/smlib-comparison/offsets.md:132-154`）。ocad 应优先选连接对应端点/与相邻边连续的支，距离只作 tie-break。
- **顶点**：3 个面直接求三面交点；4 个以上面或带不同偏移量时，偏移面交点可能不共点（SMLib/Geop 的“非共点顶点”问题，`offsets.md:246-256`）。SolidCore S2 用 `k>=4` 顶点 mitre 图/新边；Popkern 建 corner plan；ocad 应至少对非共点顶点给出类型化拒绝或 mitre 图求解，不得静默取最小二乘点。
- **切向/台阶边**：切向边两侧偏移后仍相切，直接取边映像；不同位移（壳开口面位移 0 与保留壁位移 t、加厚两侧 d1/d2、逐面不同厚度）在切向边上需要 **step wall**（SolidCore `SheetRole::StepWall`，`mitres.rs:141-170`；Cadrs 的 tangent strip；SMLib/OCCT 的 `MakeMissingWalls`）。锥顶尖点/球极点需要 **apex cap**（球帽或退化点），不能当普通边求解。

### 2.3 实体抽壳/加厚/偏移的总体架构：四种路线

| 路线 | 代表 | 优点 | 代价/风险 |
|---|---|---|---|
| A. 面偏移 + 布尔与原始体组合（旧式） | OCCT `MakeOffsetShape`/`MakeThickSolid`（内部修补+布尔缝合）、SMLib 旧路径、Springrep 部分、Cadrs 部分 | 直接复用布尔；实现门槛低；壳=原体−内偏体直观 | 共面/相切面与开口处布尔退化；自交靠拆除/修补；失败可能返回原体；`SelfInter` 多数未真正完成 |
| B. 直接拓扑映像/重建 | Geop `geop-lib-shell`、SolidCore 旧 executive、Springrep `offset_convex/drilled/turned` | 精确、无共面布尔、命名保持、退化可精确判断 | 拓扑变化（面消失、边塌缩、≥4 面顶点不共点、自交）需要大量特例；遇到不支持类别只能拒绝 |
| C. 构造式 Minkowski 布尔（slab/tube/ball 并差） | Cadrs `round.rs`, Springrep `grown`, Workpiece `thick.rs`, Popkern 部分 | 语义最忠实；解析解析特例易验证（Steiner 体积公式）；可作为圆角模式兜底 | 多几十次布尔，慢；曲边 tube/ball 也需拟合；自交由布尔处理但易产生大量细碎面 |
| D. 统一原始偏移面 Σ + 排列 + 绕数 | SolidCore S1–S5（当前最完整目标）、理论见 Rossignac/Requicha、Chen/McMains | 一套表达覆盖偏移/加厚/抽壳/逐面厚度；全局自交、薄壁、内外翻转、void、开口统一由单元分类解决；不依赖采样；保留定义/证书/来源 | 需要稳健的曲面排列与重合重数处理；工作量大；依赖 SSI/布尔核心成熟 |

**判断**: D 是“最合理、最成熟”的长期路线，因为它把“拓扑变化与自交”从无穷特例转化为组合判定（绕数），并且和 ocad 的布尔/分类基础设施同构；A/B/C 是它的子集或阶段实现。ocad 在 M2 可先用 A/B 的受限路径交付 P0 常见情形，但公共 API、内部角色/来源记录与误差模型必须按 D 的形状设计，避免以后返工。

### 2.4 折叠、塌陷、薄壁与自交：必须避免“静默错误结果”

- **局部折叠 vs 全局自交要分开**：
  - 解析面半径过零 ≤ 0：属于局部塌陷/翻面，不是整操作立即报错；SolidCore S1 分类 `Regular/Inverted/Spine`，Spine 丢弃 sheet 并由邻面跨接，Inverted 保留反向片交给绕数剔除（`sheets.rs:112-136`，`mitres.rs:490` 附近的 Spine 收缩）。这样“抽壳壁厚大于圆角半径”能自然得到锐内角，而不是把整个零件拒绝。
  - 自由曲面在面内出现 `det(I−dW) ≤ 0`（焦点/折叠）：SolidCore 在构造前认证拒绝并报最大安全距离（`p2.rs:529-657`）；Geop 用区间 Bernstein 判定 `I−dII` 正定，不通过即拒绝（`offset_fit.rs:75-130`）；Popkern 自由曲面 fold 两种 trim 策略都拒绝。**不要在折叠区域上构造后修补**。
  - 全局自交（不同偏移片互相穿入、薄壁闭合、细孔偏心穿壁、环面长过轴等）：SolidCore 用 S3 排列 + S4 绕数消解；Popkern 用装配后扫描+Trim（`global_si_trim.rs`）；Cadrs/Workpiece 用布尔/多路径；Geop 以 `refuse_crossing` 拒绝（早期版本曾“未检测”，是明确反例，`docs/smlib-comparison/offsets.md:202-216`）。ocad 中期可先类型化拒绝并报最薄处/最大安全厚度，最终用绕数求值。
- **薄壁/无空腔/壁相交的语义**：Cadrs `NothingHollowed::{RefuseUnlessMeeting, Refuse, Unchanged}`（`types.rs:1534-1546`）；SolidCore 在抽壳向内前做“空腔见证”room test（`wall_room.rs:333`；`docs/offset-and-shell.md:279-304`），S4 空腔/材料计数为空即 `ShellLeavesNoCavity`；壁正好相碰/非流形接触报 `WallsTouch`；Popkern `max_safe` 三界 + `OffsetTooLarge`（`max_safe.rs:1-140`）。ocad 必须在 API 中明确“厚度占满”的策略默认值并稳定报错字段，不能像 stock OCCT 那样把失败当成原体完成。
- **已知参考缺陷（反例清单）**:
  - Mitcad 记录的 stock 8.0.1 在部分 offset 失败后 `MakeThickSolid` 返回输入体且 `IsDone()==true`（Mitcad 2026-12-18 对比记录 `temp/mitcad-survey/data/docs/occt-master-comparison.md:79-90`）——ocad 必须在返回前做独立有效性/体积/拓扑验证，失败即报错。
  - Brepkit `self_int.rs` 未实现直接 Err；NURBS 偏移仅采样。
  - Geop 文档自陈早期“内壳自交未察觉”（`offsets.md:202-216`），后加 `refuse_crossing`。
  - Popkern 自陈“wrong-shape-served-clean class”风险，因此加最终 `validate_collect_structural`（`offset.rs:230-250`）。
  - OCCT Complete 模式仅支持平面；`SelfInter` 选项注释称未实现。

### 2.5 开口、内凹角、相切开口、void、极点/缝线

- **开口面（shell remove）的位置**：SMLib/OCCT 把开口面保留原位进入偏移体再做布尔减，避免偏移开口面；SolidCore `OffsetSpec::Shell` 明确开口面位移 0，由 ∂B ∪ Σ 排列产生 Opening 片；Geop 直接为开口生成 rim，内凹角处单独退化为布尔差（`shell.rs` 文档及 `offsets.md:187-201`）。
- **内凹角（pocket 底、台阶立面、凸台根部）**：抽壳开口删去一个面时，内壁会越过该面边缘，开口不是简单的“面减内偏面”，而是“空腔在面所在曲面上的截面”（Geop 文档推演，`offsets.md:187-201`）。Cadrs/SolidCore/Popkern 通过多路径或绕数单元处理；M2 若不做 S3/S4，容易在这里出错，应列入边界测试。
- **相切开口（圆角顶端与开口相切）**：保留面与开口面相切时，偏移面不再经过开口面，必须延长保留偏移面到开口面（SMLib `TrimExtendedEdge`、SolidCore tangent/open 处理、Geop 文档 2.6 作为待补项）。ocad 的 step wall/tangent 分组和排列设计需覆盖。
- **相切面与周期缝线**：相切面组只做一次边映像；圆柱/圆锥的缝线必须转到避开孔/缺口的位置，否则孔偏移跨过缝线产生未分裂边（SolidCore `shell_seams.rs`，`docs/offset-and-shell.md:789-900`）；周期面求交与裁剪需处理缝线回绕。
- **已有 void 的实体**：Geop 按壳逐个向内偏移（round3 支持）；SolidCore 用 `OffsetSpec` 和 ∂B∪Σ 处理多壳；ocad 的数据模型已有 void shells（`ocad_topo::SolidData.voids`），设计需支持多壳且开口不能开在 void 上（Geop 明确拒绝开 void 壁）。

### 2.6 切片（O-601）的语义与实现选择

- **语义收敛**：多数实现将“用面/片体切实体，保留一侧”表达为布尔分割的特例，而不是新几何算法：
  - SolidCore `split_body(tool)`：工具是面参数域上的 record surface；开 sheet 有向切分，返回 behind/front 两个体；工具封闭（球/整环面）按“内/外实体”做交/差；工具只划伤内部或一侧为空返回 None；检查两侧均为流形实体（`split.rs:360-520`）。
  - Workpiece `Split`：`Keep::{Both,Front,Behind}`；平面/平面面外扩盒体布尔；任意贯通片体沿平均法向扫掠成封闭块后布尔；工具未贯穿或贯穿内部时报错（`ops/bodies/src/split.rs`, `lib/shape/src/split.rs:14-95`）。
  - Brepkit `split`：平面→盒体布尔求交/差；`split_by_faces`：GFA 印刻按面拆分；无单侧 keep 参数。
  - Popkern：单元复形 partition 的 `Split { tools, keep: PieceRule }`，可保留规则选出的 pieces。
  - Cadrs 的 `section.rs` 是绘图剖切（拉伸切区再差），不是 O-601；Springrep/Workpiece `slice/section` 是截面曲线，不是切体。
- **共同边界**：工具未碰到实体/只在内部终止/只形成薄片或裂口，不应静默返回原体或空体；两侧体积和应等于原体体积；封闭工具要按实体内外而不是开片处理；切割面要成为结果边界上的真实面并保留解析类型（如圆柱被平面切仍保留圆柱面）。

### 2.7 溯源、命名、API 选项与容差

- **溯源**：SolidCore 在 S2 sheet 角色里携带来源（输入面、位移、开口边），Geop/Springrep/SolidCore 输出新面按来源实体命名（`shell(S,F)`, `shell(S,E,start)`，`docs/smlib-comparison/offsets.md:14-78`）；OCCT 仅 `Generated/Modified/IsDeleted`，且部分结果无历史。ocad 的 N-09 要求覆盖“面的偏移”“开口边/相遇”等来源，设计必须在数据结构阶段就带上 source，而不是事后按几何猜。
- **选项差异**: Join 类型（Arc/Intersection/Tangent 或 Sharp/Round）、方向（inward/outward/midplane/symmetric）、逐面厚度、`nothing_hollowed` 策略、是否允许部分失败、自交策略（trim/decline）。**共识**: 方向与逐面厚度是 API 核心；Silent fallback / partial自动删面都应显式策略并带警告/错误。
- **容差与精度**: 多数内核不提供严格证明，仅有容差或采样误差（Brepkit/Cadrs/Workpiece/OCCT）。SolidCore/Geop 把逼近误差上界、正则性证书与输入容差贯穿。ocad 受 G-01..G-13/TL-01..TL-06 约束，必须保留定义、记录误差、默认不静默放宽，并在 M4 打开证明；M2 按 G-13 可默认关闭认证但必须有 `Uncertified` 标记和实测误差。

### 2.8 流水线收敛：九阶段对照（2026-12-23 续查）

三个完整内核（OCCT / SMLib / SolidCore）与两个 Rust 同构实现（brepkit / cadrs）阶段高度一致，popkern 把塌缩解析提前并把阶段进度显式化；Springrep/Workpiece/Cadrs 另保留构造式 Minkowski 布尔路线。按阶段把各实现对齐如下（“—”= 该实现没有独立阶段，功能并入相邻阶段或由布尔承担）：

| # | 阶段 | OCCT | SMLib / usd-brep | SolidCore | brepkit | popkern | cadrs（按规格） |
|---|---|---|---|---|---|---|---|
| 1 | 预分析 | `BRepOffset_Analyse`（边相切/凸凹/曲率块 + 顶点类型） | `DoExtendedOffset` 前分类；`SetExtendConvexEdges` | S1/S2 折叠与正则性（`det(I−dW)`、切向判定、reach） | `analyse.rs`（凸/凹/相切 + 顶点类） | 面分类 + `collapse_check`/`max_safe` 预检 | 按规格分派（sharp/round/slab/wire/prism/moved_by_slabs） |
| 2 | 逐面偏移载体 | `BRepOffset_Offset`（解析同族/`Geom_OffsetSurface`） | `BuildOffsetOfFaceuse`（平面 uv 平移特例） | S1 `sheets`（精确/认证网） | `offset.rs`（解析闭式 + 16×16 NURBS 重拟合） | `offset_surfaces`（解析闭式/拟合 + 实测偏差） | `sharp::offset_surface` / `slab` / `round` |
| 3 | 面延拓 | `Tool::EnLargeFace` | `GetCreateExtendedSurface`（uv 域延伸） | `reach`（一阶采样 + 1d 裕度、最短跨缩放）+ `Continuity::Ruled` | —（邻面 3D 交线直接求交） | 塌陷门控推迟/拒绝 | —（布尔/`moved_by_slabs`） |
| 4 | 配对截面 Inter3d | `Inter3d::CompletInt`/`ConnexIntByInt`（AsDes、`PerformPlanes`、SSI） | `BuildOffsetOfEdgeuses`（邻偏移面 SSI，双侧 uv） | executive 邻面 SSI 斜接（最近交线段） | `inter3d.rs` | `vertex_recompute`/连接分类 | `sharp` 局部事件；`round` slab∪tube∪ball 布尔 |
| 5 | 顶点提取 Inter2d | `Inter2d::Compute`/`EdgeInter`（pcurve 2D 交，容差 = 两侧 3D 互距最大） | `BuildOffsetOfVertex` | S2 顶点 mitre 图 | `inter2d.rs` | `vertex_recompute`（收缩门） | `sharp` 顶点事件；`round` 球帽 |
| 6 | 边分割与环重建 | paves 分割 + `MakeLoops`/`MakeFaces` | `SyncronizeOffsetEdgeuses` + `FillGapEdgeuses` + `RemoveExcessFaces` | S2 trimmed sheets/loops + `verify_closed` | `loops.rs` + 分边 | 装配后 trim + pcurve 重算 | `sharp` 保持拓扑；`round` 布尔后重建 |
| 7 | 拓扑事件 | Complete 模式 `BRepOffset_MakeOffset_1`（BOPAlgo/MakerVolume，仅平面） | `RemoveExcessFaces` 复检 | `empty_lens`/`eliminated_strip`/`extinct_branches`（Farkas 精确空胞证书） | 无（`self_int.rs` 返回未实现错误） | `collapse_resolve`/`max_safe` | 面吞噬/拓扑事件 + 多路径回退 |
| 8 | 装配 | `MakeShells`/`MakeSolid` + `MakeThickSolid` | `PiecewiseMerge` + `StitchIntoSolid` | S5 提取待接线；executive merge + shell 布尔差/thicken 缝合 | `assemble.rs` | `assemble.rs` | `round` 并/差；shell = 原体 − 内偏体 |
| 9 | 全局自交清理 | `SelfInter` 调用被注释（`MakeOffset.cxx:934`）；Complete 仅平面 | `self_intersection` 选项 | S3 排列 + S4 绕数（目标）；executive 空腔事件 | `self_int.rs`（未实现） | `global_si_trim.rs`（Trim/Decline；自由曲面 fold 拒绝） | 布尔处理 + 多路径 |

#### 2.8.1 逐阶段明细：过程、算法与工具类

记法：每阶段依次写 **过程**（按执行顺序）、**算法**（数学/数值方法）、**参考工具类/函数**（各内核中的承担者）、**本仓工具与现状**（对应 `docs/offset-shell-design.md` §6.10；状态沿用该表）。详细行号见 §1 与 §2.8 表。

**阶段 1：预分析（边/顶点分类 + 可偏移界）**

- **过程**：提取全部边/顶点；在二流形边上取中点（或沿边多站采样），由两侧面自然法向与面方向算法向夹角，分成切向/凸/凹；把相邻同类的切向边归为切向组；由入射边类聚合顶点类型（凸/凹/混合）；对每个解析面算半径过零/翻面分界，对自由曲面算折叠界/最小曲率半径与最大安全偏移；相切且不同位移的边标记为 step wall 候选；周期缝/极点/锥顶标记为特殊边。
- **算法**：二面角 `α = atan2(|n_a × n_b|, n_a·n_b)`；切向阈值由偏移位移不超线性容差导出（brepkit：`tol_angle = 4 asin(min(tol/(2|d|), 1))`）；凸凹判据用材料侧测试（取面内材料见证点，检验其是否位于对方面外法向之下/之上，避免仅凭法向叉积误判）；切向组用并查集/邻接图；曲率界用主曲率 `det(I−dW) > 0` 或采样最小曲率半径；顶点类型由入射边类投票；固定相切角阈值与容差来源贯穿全程。
- **参考工具类/函数**：OCCT `BRepOffset_Analyse`（`Perform`, `Type` 返回 `BRepOffset_Interval` 序列, `Edges`, `Ancestors`, `TangentEdges`, `TreatTangentFaces`, `Generated`）、`BRepOffset_Interval`（区间 + `ChFiDS_TypeOfConcavity`）；SMLib `SmOffsetGeometryCreation::GetTangencyTolRadians`、`SmOffsetExecutive::{SetExtendConvexEdges, GetExtendConvexEdges}`；SolidCore `sheets.rs::{classify_radius, certify_regular, certify_regular_on, least_wall}`、`mitres/edges.rs::{classify_edge_pair, has_analytically_constant_dihedral}`；brepkit `analyse.rs::{analyse_edges, classify_edge}`（`EdgeClass::{Tangent, Convex, Concave}`、`VertexClass`）；popkern `classify.rs::classify_faces`、`collapse_check.rs::check_skin_collapse`、`max_safe.rs::{max_safe_offset, surface_vanish_bound, free_form_fold_bound}`；cadrs `sharp`/`round`/`slab` 分派与 `moved_by_slabs` 预检。
- **本仓工具与现状**：`classify_edges`（返回 `EdgeSector::{Tangent, Convex, Concave}`，已规格并落地）；`vertex_sector`（缺）。

**阶段 2：逐面偏移载体（Offset carrier）**

- **过程**：对每面确定带符号位移（面 sense × 外法向；开口面 0；逐面厚度按面查表）；解析面走同族闭式映射并记录参数映射；一般 B 样条/有理面保留 `S + d·N` 定义并构造认证/未认证工作网；半径过零按 `Regular`/`Inverted`/`Spine` 分类；写出精度记录（`Exact`/`Certified`/`Uncertified` + 误差界/实测误差）、来源面与容差。
- **算法**：解析同族公式——平面平移原点；圆柱/球半径 `r + d`；圆环管半径 `minor + d`；圆锥顶点沿轴平移并做轴向参数平移（`v' = v + d cos²α / sin α`）；解析偏移导数用形状算子闭式 `n_i = −W(S_i)`（禁止中心差分）；B 样条/有理 B 样条按 Greville 双三次插值成网，在 Bernstein 基上算 Elber–Cohen 误差界并自适应细分直到 `bound ≤ tol`，正则性用 `det(I−dW) > 0` 在 Bernstein 区间上证明；无证书路径记录实测最大偏差；`Spine`（偏移半径过零）丢弃 sheet，`Inverted` 保留反向片交后续绕数/分类剔除。
- **参考工具类/函数**：OCCT `BRepOffset::Surface`、`BRepOffset_Offset`（`Init(Face)`, `Face`, `Generated`, `Status`）、`Geom_OffsetSurface`、`BRepOffset_Status`；SMLib `SmOffsetGeometryCreation::FaceuseOffset`、`SmOffsetSurface`（`CreateOffsetSurface`, `Evaluate`, `EvaluateNormal`, `GetRootSurface`）、`SmOffsetExecutive::{BuildOffsetOfFaceuse, ReplaceImplicitOffsets}`；SolidCore `sheets.rs::{build_offset_sheets, offset_analytic_surface, certified_offset, sampled_offset, offset_bound, classify_radius}`、类型 `CertifiedOffset`/`SheetClass`/`SheetRole`；brepkit `offset.rs::{offset_surface, build_offset_faces}`（解析同族 + NURBS 16×16 采样重拟合）；popkern `surface_offset.rs::compute_offset_surfaces`、`analytic.rs`、`nurbs.rs`、`nurbs_fit.rs`；cadrs `sharp::offset_surface`、`round::face_slab`、`slab::face_slab`。
- **本仓工具与现状**：`offset_face`/`offset_sheet`（`offset::mod`）、`FacePlan`、`OffsetSheetRecord`、`ocad_geom::offset`（`offset_analytic`/`AnalyticOffset`/`SurfaceMap`/形状算子/主曲率）、`ocad_geomalgo::offset`（`OffsetNet`/`OffsetDefinition`/Bernstein/Elber–Cohen 界）、`ocad_brep::Surface::Offset` + `SurfaceAccuracy`；已落地（OS-A/B/C）。

**阶段 3：面延拓（reach 与延拓窗口）**

- **过程**：在每面偏移载体构造后，计算每个边/角点处邻面偏移面相交所需越过源边界的距离（reach）；取沿边采样与角点的最大值，加一个偏移量级的安全裕度；把载体按该量延拓（解析面扩自然域，样条面用端多项式/直纹延拓），确保后续求交落在求值域内；样条面若行宽收窄则重新询问 reach/缩放；记录延拓窗口。
- **算法**：等偏移时 `reach = d·cot(α/2)`；不等偏移时 `β = (dG − c dF)/(1 − c²)`、`r = β(nG·m)`（`c = nF·nG`，`m` 为面内向外副法向）；沿每边采样 8 站取最大并检查角点（解 `x·m1 = r1, x·m2 = r2`）；再加 1d 裕度（不沿用固定倍数延长）；解析面按自然参数域/母线延拓，样条面用 `Continuity::Ruled` 或端部多项式延拓；对样条面用 `shortest_across` 判断跨长是否覆盖需求；`beyond_surface` 等用于解析二次曲面/平面的精确 reach。
- **参考工具类/函数**：OCCT `BRepOffset_Tool::{EnLargeFace, ExtentFace}`；SMLib `SmOffsetExecutive::GetCreateExtendedSurface`、`SmOffsetGeometryCreation::{UpdateFaceSurfaceDomain, TrimExtendedEdge, ExtendTrimEdges}`、`SmOffsetExecutive::DoExtendedOffset` 中的延拓循环；SolidCore `offset_executive/reach.rs::{extension_reach, edge_reach, signed_reach, corner_reach, extended_by_margin, beyond_surface}`、`offset_executive/p1.rs::get_create_extended_surface`、`mitres/edges.rs::{trim_curve_between_points, trim_closed_bspline_across_seam, reanchor_closed_curve}`；brepkit 无独立阶段（直接进入 3D 交线求交）；popkern 用 `collapse_check`/`max_safe` 前置拒绝。
- **本仓工具与现状**：`edge_reach`（缺，待建）；现状用 ±25% 窗口 + 端多项式延拓；工具规格见设计 §6.10。

**阶段 4：配对截面 Inter3d（邻面求交与影像表）**

- **过程**：枚举相邻面/可能相交面片对；对每对延拓后的偏移载体求交，得到 3D 交线及其在两张面的 pcurve；存入面级影像表（键为面对/源边，保存双侧 pcurve 与离散元数据）；用源边连通性过滤无效对（只保留与共享源边相关的交线）；处理相切/同域/退化边；为后续顶点提取提供截面集合。
- **算法**：平面∩平面闭式直线（法向叉积定方向，解线性方程定一点）；平面/二次曲面/球/柱/锥/环闭式臂；挤出/旋转面按母线或轮廓降维到 2D 求交；一般对用 SSI 行走：域边界/网格/BVH 取种子，预测-校正/Newton 投影，投影回两参数域并生成 pcurve；按距源边最近/端点归属选分支；`CheckIntersFF` 式连通性过滤；3D 已交面对排除。
- **参考工具类/函数**：OCCT `BRepOffset_Inter3d::{CompletInt, ConnexIntByInt, FaceInter, ContextIntByInt, ContextIntByArc, Store, SetDone}`、`BRepOffset_Tool::{Inter3D, InterOrExtent, OrientSection, FindCommonShapes}`、`PerformPlanes`（内部用 `IntTools_FaceFace`）、`BRepAlgo_AsDes`（面/边影像表）、BOP `PaveFiller`/SSI；SMLib `SmOffsetExecutive::BuildOffsetOfEdgeuses`、`SmSSIData`（3D 曲线 + 两张面的 UV 曲线 + 交线类型 + 偏差）、`SmOffsetGeometryCreation::MateEdges`；SolidCore `mitres/edges.rs::{plane_plane_line, sharp_mitre_curves, select_curve_for_endpoints, offset_edge_curve}`、`mitres/vertices.rs::intersect_curve_with_sheet`、executive 邻面 SSI；brepkit `inter3d.rs::{intersect_faces_3d, intersect_surface_pair, try_plane_analytic, intersect_plane_plane, extract_points, surfaces_same_domain}`；popkern `edge_recompute` 与 `join_classification.rs::classify_joins`（按偏移面投影测量 gap/resolvable/smooth/irregular）；cadrs `sharp` 局部交线与 `round` slab/tube/ball 布尔。
- **本仓工具与现状**：`SectionStore`（缺）；平面∩平面/挤出对/壁帽截面已有臂（✓，收编进 SectionStore）；`surface_foot_seeded`（缺，种子 Newton + 全局扫描回退）；一般对截面行走（缺，SSI 行走规格见设计 §6.10）。

**阶段 5：顶点提取 Inter2d（pcurve 2D 交 + 顶点影像）**

- **过程**：对每张面收集本面所有截面 pcurve；对未在 3D 已共享顶点的截面两两做 2D 求交；把 2D 交点经面映射回 3D；以两侧 3D 点互距最大值作为新顶点容差；按切向方向定顶点 use 朝向；处理退化边端点、相切接触规则与多截面共点；写入顶点影像表供环重建使用。
- **算法**：2D 曲线-曲线求交（`Geom2dInt_GInter` 同类：细分/最近点残差归零 + Newton 精化）；3D 面求值 `S(u,v)`；容差 `tol = max(|P1−P|, |P2−P|, |P1−P2|)`（`EdgeInter` 纪律，不做全局一致性否决）；退化边按同一点处理；顶点方向由 2D 切向叉积符号决定；已由 3D 求交处理的边对排除，避免重复点。
- **参考工具类/函数**：OCCT `BRepOffset_Inter2d::{Compute, ConnexIntByInt, ConnexIntByIntInVert, EdgeInter, RefEdgeInter, FuseVertices, ExtentEdge}`、`Geom2dInt_GInter`、`BRepLib_MakeVertex`；SMLib `SmOffsetExecutive::BuildOffsetOfVertex`、`SmOffsetGeometryCreation::VertexOffset`、`SmOffsetExecutive::SyncronizeOffsetEdgeuses`；SolidCore `mitres/vertices.rs::{solve_vertex_mitre, build_certified_graph_edge, solve_rank2_vertex, refine_corner_on_sheets, max_residual_on_sheets, intersect_curve_with_sheet}`、`mitres.rs::contract_spine_faces`、`verify_closed`；brepkit `inter2d.rs::{intersect_pcurves_2d, create_edge_from_curve_points, fit_circle_3d}`；popkern `vertex_recompute::{recompute_vertices, recompute_vertices_with_gap_corners, solve_3_planes, solve_planes_least_squares, solve_underdetermined_planes, solve_point_on_two_planes}`；cadrs `sharp` 顶点事件/`round` 球角。
- **本仓工具与现状**：`vertices_from_sections`（缺）；2D-2D 曲线求交（部分，extrema 最近点 + 细分可构造）；其余由逐顶点角点解析临时替代，待替换。

**阶段 6：边分割与环重建（paves + loops）**

- **过程**：按顶点参数分割限制边与截面边（paves）；丢弃落在无效侧/域外的段；对每张面把保留段按共享端点接成闭环（外环与内环），统一 pcurve 方向与边 use 方向；删除零长/退化段；重建面（载体 + 环）并检查每面闭环、每边使用次数；为装配准备壳/面列表。
- **算法**：paves 参数排序分割；2D 半边/端点邻接环装配；有效性侧判定（面域点在材料侧/在有效侧）；环定向用有向面积/面法向；重复边去重与合并；零长段折叠；由曲面 + 闭环重建面；容差继承。
- **参考工具类/函数**：OCCT `BRepOffset_MakeOffset::{MakeLoops, MakeFaces}`、`BRepOffset_MakeLoops::{Build, BuildOnContext, BuildFaces}`、`BRepOffset_Inter2d::Compute`、`BRepOffset_Tool::{CorrectOrientation, Deboucle3D, ExtentEdge}`；SMLib `SmOffsetExecutive::{SyncronizeOffsetEdgeuses, FillGapEdgeuses, RemoveExcessFaces, PiecewiseMerge}`、`SmOffsetGeometryCreation::{ReplaceEdgeCurves, MateEdges, TrimExtendedEdge, ExtendTrimEdges}`；SolidCore `mitres.rs::build_raw_offset_surface` 与 `TrimmedSheet`/`MitreLoop`/`RawOffsetSurface::verify_closed`、`arrangement.rs::{raw_offset_surface_to_brep, build_arrangement}`；brepkit `loops.rs::{build_wire_loops, build_loops_for_face, try_direct_chain, build_loops_via_line_intersection, try_circle_seam_wire, build_torus_wire}`；popkern `edge_recompute::recompute_edges_with_skips`、`inner_skin::apply_offset_geometry`、`recompute_all_pcurves_winding_repaired`；cadrs `sharp` 保持原拓扑/`round` 布尔后重建。
- **本仓工具与现状**：`split_sections_at_vertices`（缺）；现有平面 Sharp 环重建与面校验（部分）；接下来以 loft fixture 接线截面网络替换逐顶点角点解析。

**阶段 7：拓扑事件（塌缩/消亡/空胞）**

- **过程**：在偏移构造中检测并处理面/边/顶点的消失、塌缩与翻面：解析半径过零→`Spine` 丢弃 sheet/邻面跨接或 `Inverted` 交绕数剔除；lens 面（两边界边、夹在两邻面间）消亡时删面并把两侧边配对；chamfer strip 宽度趋零的波前边事件；柱状分支/空腔的精确空胞判定（Farkas 证书）；薄特征溶解；自由曲面折叠/倒置在构造前拒绝并报最大安全壁厚；未能精确处理的局部塌缩路由到全局 trim 或类型化拒绝。
- **算法**：SheetClass 半径分类；lens 识别（双边界环、邻面共享边）与删除/跨接；strip 楔形条件 `n = a n1 + b n2`（`a,b > 0`）与 rails 交叉半径/子午截面求交；`component`/`plane_of`/`offset_sheet` 空胞分量与 Farkas 引理（线性半空间系统无解证书）；弦投影/反置边检测；薄特征尺寸预检；采样消失界与 `max_safe`。
- **参考工具类/函数**：OCCT `BRepOffset_MakeOffset_1` Complete 模式、`BRepOffset_Tool::{CheckBounds, Deboucle3D}`；SMLib `SmOffsetExecutive::{RemoveExcessFaces, BuildSideWallOfEdgeuse}`（lamina 边）；SolidCore `offset_executive/{empty_lens.rs, eliminated_strip.rs, extinct_branches.rs}`、`mitres.rs::contract_spine_faces`、`p1.rs::{remove_excess_faces, build_side_wall_of_edgeuse}`、`sheets.rs::{classify_radius, least_wall}`、`wall_room.rs`；popkern `collapse_resolve::resolve_face_collapse`、`collapse_check::check_skin_collapse`、`max_safe::{max_safe_offset, surface_vanish_bound, free_form_fold_bound}`；brepkit `self_int.rs` 未实现（塌缩多落 `OffsetStatus::Failed`）；cadrs `sharp::{crossed_face, collapse_face, without_vanishing, passed_through}`、`round::collapsed_round`。
- **本仓工具与现状**：`SheetClass` 分类、解析塌缩 round 配对（部分）；lens/strip/分支空胞事件未见，待按缺口阶段补。

**阶段 8：装配（壳/实体/开口/void）**

- **过程**：把保留面/片按邻接装配成壳/实体；在自由边/开口生成侧壁（step wall）、锥顶球帽、Round 管/球帽；缝合边界；抽壳按原体−内偏体布尔或直接构造内壳+底缘；加厚缝合两皮与侧壁；保持 void 壳与开口关系；统一壳/面朝向；返回前检查闭合、流形、体积与容差；写入来源/历史映射。
- **算法**：面-环到壳的装配与共享边配对；侧壁构造（边界边沿法向直纹面、解析圆柱/圆锥/环面）；Round 凸棱管面（直线棱→圆柱、圆棱→圆环）与顶点球帽；缝合/焊接容差；布尔差/并（shell = 原体 − 内偏体，外扩相反）；朝向传播（Newell/环方向/面法向）；闭合性与体积验证；来源/历史表（输入面→输出面/边、开口 rim、相遇边）。
- **参考工具类/函数**：OCCT `BRepOffset_MakeOffset::{MakeShells, MakeSolid, MakeMissingWalls, MakeThickSolid}`、`BRepOffsetAPI_MakeOffsetShape`/`BRepOffsetAPI_MakeThickSolid`、`BRepOffset_MakeSimpleOffset`、`BRepBuilderAPI_Sewing`/`BRepAlgoAPI_Cut`；SMLib `SmOffsetExecutive::{BuildSideWallOfEdgeuse, FillGapEdgeuses, PiecewiseMerge, StitchIntoSolid, ShellBrep, OffsetBrep}`、`DoSolidOffset`/`DoExtendedOffset`；SolidCore S5 提取（待接线）与 executive `merge.rs::merge_offset`、`p2.rs::{shell_brep, do_solid_offset}`、`p1.rs::{build_side_wall_of_edgeuse, fill_gap_edgeuses, piecewise_merge}`、`wall_room.rs`；brepkit `assemble.rs::{assemble_solid, build_wall_faces, make_wall_quad}`、`image.rs`、`operations::shell_op`；popkern `assemble.rs::{assemble_shell, assemble_shell_with_maps, outward_shell_out_of_material}`、`inner_skin.rs::{build_inner_skin, apply_offset_geometry}`、`side_walls.rs::{build_side_walls, build_free_rim_walls}`、`skin_ladder::offset_skin_ladder`、`arc_join::construct_arc_joins`；cadrs `round::{shell, offset_rounded, grown_convex, grown_round}`、`sharp::offset_kept`、`mod.rs::offset`。
- **本仓工具与现状**：现有 `offset_solid`/`shell`/`thicken` 装配主干（解析优先 builder + `BodyBuilder`/布尔，✓ 主干）；Round 解析类第一版已有（OS-G1）；通用 Round/历史映射待 OS-G2。

**阶段 9：全局自交清理**

- **过程**：在装配前后检测非邻接偏移面/同一面自交、薄壁闭合、环面越过轴、spindle 等全局碰撞；按策略 `Trim`（删除未实现偏移距离的区域并沿交线重闭）或 `Decline`（带区域报告拒绝）；若走绕数体系，则对 `∂B ∪ Σ` 做曲面排列并按绕数给单元分类后提取；任何情况下返回前做闭合/体积/流形校验。
- **算法**：全局面片对/自交扫描（BVH/包围盒过滤 + 精确 SSI）；源距离判据 `face_realizes_distance`（点到源实体距离应达到偏移量）；沿交线切分、删除无效环并重接；曲面排列（3D 单元复形 + 重合重数）与 BFS 绕数传播 `(w_B, w_Σ)` 及环路一致性校验（SolidCore S3/S4）；`TrimPolicy::{Trim, Decline}` 与 `max_safe` 拒绝绑定实体；体积/闭合验证。
- **参考工具类/函数**：OCCT `BRepOffset_MakeOffset::SelfInter`（调用被注释）、`BRepOffset_MakeOffset_1`（`BOPAlgo_Builder`, `BOPAlgo_MakerVolume`, `BOPAlgo_PaveFiller`, `BOPAlgo_Section`, `BOPAlgo_Splitter`, `BOPAlgo_BOP`, `BRepClass3d_SolidClassifier`, `IntTools_Context`）；SMLib `self_intersection` 选项与 `SmOffsetExecutive::RemoveExcessFaces`；SolidCore `arrangement.rs::{Arrangement, ArrangementCell, ArrangementPiece, build_arrangement, verify_winding_consistency, raw_offset_surface_to_brep}`、`labels.rs::{label_arrangement, CellLabel, PieceRole, CavityComponent, MaterialComponent, BoundaryShell, LabelledArrangement}`、`offset_executive/cavity.rs`；brepkit `self_int.rs`（未实现，直接报错）；popkern `global_si_trim.rs::{run_trim_stage, region_reports, collect_free_form_pairs, face_realizes_distance}`、`types.rs::{TrimPolicy, JoinStyle}`、`max_safe::upgrade_trim_decline`；cadrs `round` 布尔/`without_vanishing` 等。
- **本仓工具与现状**：`self_int_removal`（缺，现状以类型化拒斥替代，设计 §6.10）；S3 排列 + S4 绕数为长期方向，设计 §6.9.2 先以交集合并体系落地。

**收敛与差异**:

- 阶段 1–8 在 OCCT/SMLib/SolidCore/brepkit 高度同构：**预分析 → 逐面偏移载体 → 延拓 reach → 邻面截面（AsDes/影像表）→ 顶点提取（pcurve 2D 交/容差纪律）→ 分边与环重建 → 拓扑事件 → 装配**；差异集中在阶段 7/9 与折叠策略。
- 两套总体体系并存：**交集合并体系**（OCCT/SMLib/brepkit/SolidCore executive，改造自旧流水线、靠 trim/merge 修补）与**绕数单元体系**（SolidCore S3–S5，把局部塌缩与全局自交统一成单元分类）。popkern 走“装配后全局扫描 + Trim”；cadrs/Springrep/Workpiece 走构造式 Minkowski 布尔。
- 反例清单：Brepkit `self_int` 未实现；Popkern 回退/降级很多且自由曲面 fold 仍拒绝；Geop 早期不检测内壳自交；OCCT `SelfInter` 被注释、Complete 仅平面。ocad 不得照搬这些静默/半实现路径。
- SolidCore 源码 `construction.rs` 明言 S1–S4 已建、S5（提取与切换主路径）随后；在 S5 完成前 S1 仍在现行 executive 内运行。**移植时必须区分“目标设计（S1–S5）”与“现行可参照实现（executive 路径）”**。

### 2.9 许可分层与可移植性（技术选型硬约束，2026-12-23 核对）

许可按本地快照中的 `LICENSE*` 文件核对（不按仓库页宣传）；这是“能否直接移植代码”的门槛，与算法质量分开记录：

| 档位 | 项目 | 快照许可 | 结论 |
|---|---|---|---|
| 可移植（宽松，保留署名/NOTICE） | SolidCore | Apache-2.0 | 缺口阶段**主移植参照**（S1–S5、S2 mitres、S3 arrangement、S4 labels、S1 sheets/certificates） |
| | SMLib / usd-brep | Apache-2.0 | 与 SolidCore 同源；12 步流程、延拓与空腔规则的主对比/移植来源 |
| | cadrs | MIT / Apache-2.0 | 按需参考（Minkowski/sharp 特例、2D wire 偏移） |
| | truck | Apache-2.0 | 偏移装饰器/定义形态参考 |
| | Workpiece | Apache-2.0 / MIT | `Split`/`Keep` 语义与构造式 Minkowski 参考 |
| | springrep | MIT / Apache-2.0 | 解析特例、圆角/滚动球与截面参考 |
| | geop | MIT / Apache-2.0 | 认证偏移界与直接重建参考 |
| | fornjot | 0BSD | 极宽松；无偏移流水线，仅名录 |
| 只读（强复制-left 或专有） | OCCT | LGPL-2.1 + 异常 | 只读行为规格；不得移植代码；类名/源文件名/命令名不进代码与注释（规则 7） |
| | brepkit | AGPL-3.0-only（另有商业许可） | 只读；九阶段结构与模块划分仅作行为规格，用自己的话写规格，不抄结构/命名 |
| | popkern | AGPL-3.0-only（`LICENSE-EXCEPTION` 仅覆盖用户脚本/输出） | 只读；阶段进度、错误与 `TrimPolicy`/`max_safe` 语义作行为参考，不复制实现 |
| | opennurbs | McNeel 专有 | 只读；仅定义层距离函数形态对照 |

结论：缺口阶段移植来源 = **SolidCore / SMLib（Apache-2.0）**；OCCT/brepkit/popkern/opennurbs 只读作行为规格（自己的话写规格，不抄代码/结构/命名）；cadrs/truck/Workpiece/springrep/geop/fornjot 为宽松许可备选。所有参考出处记在 `docs/tech-selection.md` 或 ADR，代码中按规则 6/7 用抽象术语表述，不写 OCCT/AGPL 项目类名与源文件名。

### 2.10 语义层与非候选对照（2026-12-23 续查）

- **CadQuery / build123d / FreeCAD**：OCCT 的语义包装（`ARC`/`TANGENT`/`INTERSECTION` join 选项），代表用户层默认（Arc/Minkowski 语义）；不提供独立偏移算法，不作为实现候选。
- **Manifold / CGAL / OpenSCAD**：2D 轮廓偏移（clipper 的 `Round`/`Miter`/`Square`、straight-skeleton 波前边事件）；SolidCore 的 chamfer-strip 消亡事件与 CGAL 风格波前边事件同构，可作为解析退化判据的理论对照（非 B-rep 实体实现）。
- **fidget**：隐式距离场平移 `S±d` 的对照（非 B-rep）；不进入流水线候选。

---

## 3. 对 ocad 的路线结论（摘要）

1. **定位**: 目标架构采用 **SolidCore 式统一原始偏移面 + 曲面排列 + 绕数分类**，因为它是调研中唯一把偏移、加厚、抽壳、逐面厚度、自交裁剪、开口、薄壁和 void 统一到一个组合模型的设计；ocad 的布尔/分类基础设施可与之共享。当前设计文档 §6.9.2 选择先以**九阶段交集合并体系**落地（与现有 builder 同构），S3–S5 绕数体系在阶段 9 需要时再接入；长期目标仍是 S1–S5。
2. **面偏移**: 解析面保持同族解析（G-01）；拉伸/旋转按母线/轮廓能否解析偏移到同族处理；一般 B 样条保留 `S+dN` 定义 + 认证/未认证 B 样条工作网；实现解析偏移的精确导数（形状算子），禁止中心差分；处理圆锥参数平移。
3. **连接**: 默认实现 `Sharp`（延长求交 + 几何推导 reach + 拓扑分支选择），并支持 `Round`（解析直棱/圆棱的柱面/环面 tube + 球/环角帽，通用棱可扫掠圆截面并带误差界）；切向边、step wall、apex cap、Spine/Inverted、≥4 面顶点在 S2 明确分类。
4. **拓扑变化**: 局部 Radius 塌陷/翻面按 Spine/Inverted 处理；自由曲面 fold 构造前拒绝并报最大安全壁厚；全局薄壁/自交最终由 S3/S4 绕数消解；M2 阶段性对未支持全局自交给出带绑定的类型化拒绝，禁止错误几何。
5. **切片**: O-601 复用布尔的分割/分类能力实现有向片体切割，API 明确 `Keep::{Front,Behind,Both}`；平面/平面面先走半空间精确裁剪；工具未切穿、只划伤内部、两侧不全为流形体时类型化拒绝；验证体积守恒与解析保持。
6. **精度/容差/确定性**: 认证关闭时（M2 默认）拟合到实测误差满足容差并标 `Uncertified`；认证打开时用 Bernstein 区间界证明（M4），证明不了拒绝并给条件；算法经容差策略取容差，结果继承输入体容差只增不减；全部有序确定性（BTree/Vec，不依赖 HashMap 迭代，无内核线程）。
7. **溯源**: 从 S1 起给每个偏移 sheet/step wall/apex cap 记 source；结果面/边按 N-09 词表报告，壳内壁为“面的偏移”，保留/修剪面为 Modified/Kept，新边为相遇/边映像；不得事后几何猜测。
8. **接口**: 一个内部 `OffsetSpec` 驱动 `offset_face/offset_sheet/offset_solid/thicken/shell`；错误 `OffsetError` 携带实体、原因、`max_safe`/绑定实体；并暴露最大安全距离查询供交互/agent 预检（Popkern/SolidCore 做法）。
9. **许可与移植纪律**: 缺口阶段主移植参照为 SolidCore/SMLib（Apache-2.0，保留署名/NOTICE）；cadrs/truck/Workpiece/springrep/geop/fornjot 为宽松许可备选；OCCT/brepkit/popkern/opennurbs 只读作行为规格（LGPL/AGPL/专有），不得复制代码、结构或命名；所有参考出处记在 `docs/tech-selection.md` 或 ADR，代码用抽象术语（规则 6/7）。

详细设计与分阶段计划见 `docs/offset-shell-design.md`（§6.9 九阶段流水线、§6.10 每阶段工具先行计划）；决策记录见 `docs/adr/0006-offset-thicken-shell-slice.md`。
