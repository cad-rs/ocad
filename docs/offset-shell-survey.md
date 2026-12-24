# 偏移、加厚、抽壳与切片：开源内核竞品实现调研（O-501..O-504, O-601）

**调研日期**: 2026-12-21。**性质**: 只读源码调研，为 `docs/offset-shell-design.md` 与 ADR 0006 提供依据。本文为独立调研文档；结论稳定后可并入共享台账 `docs/competitor-survey.md` 与 `docs/tech-selection.md`。

> **参考源变更 (2026-12-24 用户指令)**: rocct/rcad-pro（含 rocct-algo 等）未完成且错误较多，不再作为参考来源；下方名录中的 rcad-pro 行仅保留为历史调研记录。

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
| rcad-pro | `~/works/rcad-pro` (`rocct/libs/rocct-algo/src/offset`, `rocct/libs/rocct-kernel/src/g3d/geom`) | **已停止参考（2026-12-24 用户指令：rocct 未完成且错误较多，不再查阅/引用）**；仅历史记录 |
| SC | `temp/face-window-survey/repos/solidcore` | SolidCore 源码与 `docs/offset-and-shell.md`；其上游为 SMLib |
| Brepkit | `temp/face-window-survey/repos/brepkit` | `crates/offset`, `crates/operations` |
| Cadrs | `temp/face-window-survey/repos/cadrs` | `crates/cadrs_kernel/src/native/offset`, `surfacing.rs` |
| Springrep | `temp/face-window-survey/repos/springrep` | `src/edit.rs`, `src/sheet/`, `src/measure/slice.rs` |
| Workpiece | `temp/face-window-survey/repos/Workpiece` | `lib/shape/src/thick.rs`, `split.rs`, `ops/faces`, `ops/bodies` |
| Popkern | `temp/face-window-survey/repos/popkern` | `crates/popkern-shell`, `crates/popkern-blend/src/offset` |
| Geop | `temp/oss-ssi-survey/data/geop` | `core/geop-core-geometry/src/nurb_surface`, `lib/geop-lib-shell`, `docs/smlib-comparison/offsets.md` |
| Truck | `temp/wp0.5-pcurves-refs/truck` | 仅几何装饰器 `Offset<T,N>` |
| Mitcad | `temp/mitcad-survey/data` | OCCT 补丁与行为记录（用于核对 OCCT 已知失败模式） |

快照目录多数由拷贝得到，目录内没有独立 `.git`，因此以“路径 + 文件 + 行”作为出处；文件行号以 2026-12-21 快照为准。

**未逐行核对、不构成候选**: SolveSpace、SISL/GoTools、IRIT、BRL-CAD 等基线名录中的非候选项目本轮没有逐行核对源码；Fornjot、vcad、barocss、OpenGeometry 在本地快照中按关键字检索未见通用 B-rep 偏移/抽壳/加厚实现（vcad 以布尔与网格 CSG 为主）；opencamlib 只做三角网格切片（`docs/competitor-survey.md:89`）。

---

## 1. 逐项目实现表

| 内核 | 覆盖 | 方法族与流水线 | 核心机制 / 关键边界 | 已知局限与对 ocad 的启示 | 源码出处 |
|---|---|---|---|---|---|
| **OCCT** | O-501/502/503/504 全覆盖；多厚度（`SetOffsetOnFace`）；无专用 O-601，切片由 Splitter / SplitShape / 布尔完成 | 面向 `BRepOffset_MakeOffset` 的“面偏移 → 连接（Arc 或 Intersection）→ 3D/2D 求交 → 修剪环重建 → 壳/实体装配”。`BRepOffsetAPI_MakeOffsetShape::PerformByJoin` 驱动；`PerformBySimple` 只做 `BRepTools_Modifier` 的无求交映射。 | **面偏移**: `BRepOffset::Surface` 对平面/圆柱/圆锥/球/圆环给出闭式同族曲面，其余用 `Geom_OffsetSurface`（基底 + 有符号距离），半径过零返回 Reversed/Degenerated（`BRepOffset_Status.hxx`）。`BRepOffset_Offset` 同时生成面、边（管/扫掠）、顶点（球）偏移。**连接**: `Join=GeomAbs_Arc` 在凸/凹棱边生成管、顶点生成球；`Join=GeomAbs_Intersection` 延长相邻偏移面并求交（`BuildOffsetByInter`）。**后处理**: `BRepOffset_Inter3d`/`Inter2d` 求偏移面/边相交，`MakeLoops`/`MakeFaces` 重建修剪环，`MakeShells`/`MakeSolid` 组装；`MakeThickSolid` 将原始面与偏移壳按帽子面缝合为空心体。**厚实体**: `AddFace` 指定开口面，`SetOffsetOnFace` 逐面厚度。**Complete 模式**: `BRepOffset_MakeOffset_1.cxx` 用 `BOPAlgo_Builder` + `MakerVolume` 处理自交拆分/体积，但只支持平面情形。 | 文档明示限制：输入需至少 C1；距离过大会在面内自交、非相邻偏移面相交或翻面；>3 条棱交于顶点可能失败；C0 B 样条不可用（`BRepOffsetAPI_MakeOffsetShape.hxx:63-141`）。`SelfInter` 选项注释称“尚未实现”（同文件 :87-93）。`MakeThickSolid` 在偏移失败时可能把输入体原样当作完成返回（Mitcad 记录，见 §2.4）。**启示**: 解析同族映射、Arc/Intersection 两种连接、开口面+厚度逐面接口、历史 `Generated/Modified/IsDeleted` 都是必须对齐的行为边界；但 OCCT 的老式 3D/2D 修补 + 静默失败不可照搬。 | OCCT `src/ModelingAlgorithms/TKOffset/BRepOffset/BRepOffset.cxx:44-220`, `BRepOffset_Offset.cxx`, `BRepOffset_MakeOffset.cxx:837-1056, 1083-1185, 1277-1500, 1893-1985, 2991-3160, 3691-3890`, `BRepOffset_MakeOffset_1.cxx:15-17, 529-...`, `BRepOffsetAPI_MakeOffsetShape.hxx:63-141`, `BRepOffsetAPI_MakeThickSolid.hxx:38-115`, `BRepOffset_MakeSimpleOffset.hxx:26-60`, `BRepOffset_Analyse.hxx:39-105`, `Geom_OffsetSurface.hxx:37-118` |
| **OCCT 切片工具链** | O-601 的通用基础 | Splitter（通用 fuse 分组拆分）/ SplitShape（局部投影线切面，Left/Right 分区）/ 布尔交差 | `BOPAlgo_Splitter` 把 Objects 被 Tools 分割，只保留 Objects 的拆分结果，不区分保留哪一侧；`BRepFeat_SplitShape` 把 wire/edge 投影到面并重建，提供 `DirectLeft/Left/Right` 面列表；要“保留一侧”需再按侧分类或与半空间/工具实体做布尔。 | 没有一个 API 直接表达“用面切实体并只保留一侧”；ocad 的 O-601 应给出显式 `keep` 语义与类型化“未切穿/不分割”错误，避免调用方自行拼接后得到退化结果。 | `BOPAlgo_Splitter.hxx:31-65`, `BRepFeat_SplitShape.hxx:40-100`, `BRepAlgoAPI_Splitter.hxx` |
| **SolidCore / SMLib** | O-501..O-504 全覆盖（含每面位移、抽壳/加厚/实体偏移统一）；S1–S4 源码已落地，S5 待接线 | **统一偏移构造** `OffsetSpec::{Shell, Thicken, SolidOffset, PerFace}`: S1 每面偏移片（解析闭式或认证 B 样条）→ S2 棱边斜接/切向边/台阶壁/锥顶球帽，得到闭合有向原始偏移面 Σ（允许自交）→ S3 对 ∂B ∪ Σ 求曲面排列并记录重合重数 → S4 用绕数 `(w_B, w_Σ)` 组合分类单元（Outside/Material/Cavity），输出边界片角色 → S5 提取；另保留旧 executive 路径处理局部细节/回退。 | **S1**: 解析面精确偏移；一般 B 样条按 Greville 插值成双三次网并用 Elber–Cohen 界在 Bernstein 基上逐片证明误差 `abs(G−O) ≤ abs(τ) + (abs(e)+abs(τ)²)/abs(d)`，正则性用 `det(I−dW)>0`（同源多项式），超预算或翻折即类型化拒绝并报最大安全壁厚；解析半径过零分 Regular/Inverted/Spine。**S2**: 斜接通过几何推导的 reach 延长偏移面后求交（非固定倍数）；切向边直接精确映像；不同位移面之间生成 step wall；锥/球外凸顶点生成球帽；`Spine` 面丢弃并由邻面跨接；验证 `∂Σ=0` 与边在两面容差内。**S3/S4**: 与布尔合并器共用曲面排列；重合片保存正负重数；BFS 从无界单元传播绕数并检测环路一致性；按 `OffsetSpec` 分类：抽壳内/外、实体偏移内/外、加厚、逐面偏移各有规则；`ShellLeavesNoCavity`、`WallsTouch` 等精确拒绝；不需要采样。**开口**: 抽壳开口面保留原位（位移 0），由 ∂B 与 Σ 的排列自然产生 Cavity/Outside 的 Opening 片。 | 设计文档明确：偏移是**定义曲面的偏移**，不是网格偏移；绝不在存在定义时偏移逼近网；折叠/塌陷在构造前拒绝，不先构造再修；输入容差贯穿，只增不减；工作有界预算。源码 `construction.rs` 显示 S1–S4 已落地、S5（提取与切换主路径）尚未完成，旧 executive 仍在跑 S1 并承担圆角/局部操作等。`docs/offset-and-shell.md` 是旧设计说明（其中 §5.1 仍称 S2–S5 open），以源码为准。**启示**: S1–S5 + 绕数规则是当前最成熟、最统一的公开设计；ocad 应把它作为目标架构，但按阶段落地，不能在 M2 一口吃成。 | `solidcore/docs/offset-and-shell.md:28-155, 155-305, 305-565, 789-932`; `solidcore/crates/solidcore-offset/src/offset/construction.rs:1-39`; `solidcore/crates/solidcore-kernel/src/offset/construction/sheets.rs:1-136, 2545`; `solidcore/crates/solidcore-offset/src/offset/construction/mitres.rs:1-58, 90-172, 293-330, 714-724`; `arrangement.rs:1-25, 88-160, 712-724`; `labels.rs:1-28, 41-145, 202-267, 574-585`; `crates/solidcore-ops/src/offset.rs:1-24, 606, 905, 1054`; `offset_executive/p2.rs:382-405, 529-657`; `wall_room.rs:333`; `reach.rs:191` |
| **Brepkit** | O-501..O-504 覆盖；O-601 为平面切两半 + 面印刻拆分 | `brepkit-offset` 9 阶段：边分类 → 偏移面 → 3D 面面求交 → 2D pcurve 求交 → 分边 → 弧连接 → 重建环 → 装配壳/体 → 去自交。另有 `image.rs` 的“拓扑映像”快捷路径（解析面且拓扑不变时直接按顶点/边/面映射，含抽壳内外面与开口 rim）。 | 解析偏移同族闭式；NURBS 用 16×16 采样重拟合（`offset.rs` 明确日志“not an exact analytic offset”）。`shell_op.rs` 解析面片通过顶点 miter 线性方程逐面内偏；曲面失败时退回多边形壁。`thicken.rs` 平面直接拉伸，圆柱/球按径向缩放，圆锥/圆环仅当边保持线/圆。`offset_face.rs` 对 NURBS 自适应采样并按曲率提示警告（不拒绝）。`split.rs` 用包围盒工具布尔把实体切成正负两半；`imprint.rs::split_by_faces` 用 GFA 印刻并返回多个体。 | `self_int.rs` 明确“self-intersection removal not yet implemented”，调用即返回错误；NURBS 偏移无误差界且不拒绝翻折；`shell_op.rs` 曲面退回多边形壁会丢解析曲面/精度。**启示**: 9 阶段流水线与 ocad 布尔/Pave 思路接近，可借鉴“精确映像快捷路径”；但采样重拟合、无证书、静默降级为多边形都是反例。 | `brepkit/crates/offset/src/lib.rs:1-45, 128-160`; `offset.rs:1-190`; `image.rs:1-70`; `self_int.rs:1-30`; `crates/operations/src/shell_op.rs:1-220`; `thicken.rs:1-100`; `offset_face.rs:1-100`; `offset_trim.rs:1-70`; `split.rs:1-100`; `imprint.rs:55-110`; `section.rs:208-237` |
| **Cadrs** | O-501..O-504 覆盖；切片用绘图剖切（拉伸切区 + 布尔减），无独立 keep-side 切片 API | `native/offset/` 四条轨：**sharp**（移动面 + 局部拓扑事件 + 棱柱/受钻体特例）、**round**（Minkowski 体积：面 slab、棱边 tube、顶点 ball 的并/差）、**slab**（面沿法向扫掠）、**wire**（平面轮廓 2D 偏移）。`ShellSpec { remove, thickness, outward, hollow, sharp, nothing_hollowed }`；`OffsetSpec { distance, faces, sharp }`；`ThickenSpec { bodies, faces, profiles, along, against, sharp }`。 | 解析面精确偏移映射（平面/圆柱/圆锥/球/圆环/拉伸/旋转/滚动球）；B 样条在自身基上取偏移点网格拟合并按插值误差细分（非证书）。锐利模式优先 `replace_surfaces` 保持拓扑；拓扑变化时按事件处理（棱柱按 2D 轮廓偏移拉伸、孔被移动面穿过则去孔重钻、面被吞噬等），并检查实体有效性。圆角模式对凸体闭式构造柱面/球帽，其余用 slabs ∪ tubes ∪ balls 布尔合并；抽壳优先从支撑面定义算空腔（`cavity_of_supports`），凹边/相交/曲面时用 `inner_core`/`cavity_by_regions` 等多路径尝试；`nothing_hollowed` 显式规定“壁厚占满”时拒绝/原样返回。加厚平面/圆柱带直建，多面片先缝合成片再壳化并封边。 | 默认 `sharp` 为 false（圆角/Minkowski 语义），与 OCCT 默认 Arc 一致；锐利偏移对任意外形并不总能构造，靠特例和布尔补偿；`shell` 内部尝试多条路径与回退，行为复杂。**启示**: `nothing_hollowed` 策略应进入 ocad API；圆角/实体偏移的“精确解析特例优先 + slab/tube/ball 兜底”在 M2 务实；但“多路径回退”需类型化记录而不是暗中换语义。 | `cadrs/crates/cadrs_kernel/src/native/offset/mod.rs:1-30, 216`; `sharp.rs:18-140, 348, 507`; `round.rs:1-20, 759-800, 1705-1840`; `slab.rs:1-120`; `surfacing.rs:1-10, 65, 566`; `types.rs:1513-1546, 1992-2000, 2189-2206`; `crates/cadrs_core/src/section.rs:1-15` |
| **Springrep** | O-501..O-504 覆盖；切片是平面截线（`measure::slice`），不是保留一侧的实体切割 | 构造式布尔为主：**抽壳** `edit::shell` 先把保留面沿法线移动（open 面不动），用 `offset_faces_traced` 追踪闭面/同拓扑，再与原始体做差/配对；若沿棱边闭面/凹角无法跟随，退回 `hollowed`（按定义的近距体）或 `opened`（开面切出）；**偏移** `edit::offset` 先尝试解析特例（凸多面体、钻孔体、回转体、圆环）闭式生成，再走“移动面 + 圆角”或 Rossignac–Requicha 的 `grown`: 实体 ∪ 各面 slab ∪ 凸棱 tube ∪ 顶点 ball 布尔并；**加厚** `sheet::thicken` 分 `front/back` 两侧，`Corners::{Sharp,Rounded}`，沿自由边界加法向直纹侧壁；片偏移 `sheet::offset`。 | 特殊类闭式构造很完整：`offset_convex.rs` 对凸多面体按 Minkowski 球和逐面/逐棱/逐角精确构造；`offset_drilled.rs` 对直通孔按“无孔体偏移后重新钻孔”处理；`offset_turned.rs` 对回转体按子午线偏移/凸包处理，含圆环长过轴（apple）情形。一般抽壳对“开面在凹角”限制较多，失败时报 `Unsupported` 或明确 `InvalidInput`。切片 `measure::slice` 逐面求平面交线并链成闭合曲线，支持片体与实体，不做布尔；另与布尔 section 对拍。 | 无通用 B 样条偏移认证；一般非解析/复杂拓扑依赖布尔回退；开面/凹角/闭壁组合有特定限制与报错。**启示**: “解析特例闭式 + 布尔构造兜底 + 失败命名原因”适合作为 ocad 早期分层；`measure::slice` 的逐面链式求交可作为未来非破坏性截面查询（与 O-601 不同）的参考。 | `springrep/src/edit.rs:1-120, 346-520, 816-860`; `edit/offset_convex.rs:1-40, 199-230`; `edit/offset_drilled.rs:71-120`; `edit/offset_turned.rs:1-40, 335-350, 470-480`; `sheet/thicken.rs:1-90`; `measure/slice.rs:1-45` |
| **Workpiece** | O-501..O-504 覆盖；O-601 的“用面/平面切体保留侧”很完整（`Split` 操作） | 构造式 Minkowski 布尔：`lib/shape/src/thick.rs` 把面偏移分解为面 slab、边 tube、角 ball 并组合；`thickened` 处理生长/收缩/抽壳（开面用 `open` 列表，指定壁厚层），`shelled` 先按移动面锐接，失败时比较定义壁厚与圆角壁，特定内凹棱边直接拒绝；`faces_offset` 移动指定面并延伸相邻面；`thicken` 生成面片 slab 并在 parting 棱边补 tube 或锐接。`offset_surface` 解析同族精确，其余在自身 NURBS 基拟合/升阶到误差内。**切片**: `ops/bodies/src/split.rs` 定义 `Keep::{Both,Front,Behind}` 与 `by`（基准平面/平面面/任意贯通面/片体）；平面用外扩长方体布尔交/差，曲面片体用各面法向平均扫掠成长方体块后布尔。 | 平面/圆柱/球/圆锥/圆环边界判断直接，数值采用解析距离；`offset_surface` 高阶拟合降低节点数，但不做区间证书。`shelled` 遇到内部凹棱边且不能用锐接时明确拒绝；`split` 对“面未贯穿/穿过内部”会 `ensure` 报错；`split` 只在两侧都非空时输出，返回前检查包围/体积。`ops/faces/src/shell.rs` 标注厚度到首面；`thicken` 支持 Front/Back/Both 与 Sharp/圆角、组合方式。 | 无认证误差界；任意片体扫掠成封闭块假设片体法向一致且开边界在实体外；复杂自由曲面偏移/抽壳鲁棒性有限。**启示**: `Keep::{Both,Front,Behind}` 与“工具必须贯穿，否则明确报错”的语义可直接借鉴；`Split` 的 API 形状接近 ocad O-601。 | `Workpiece/lib/shape/src/thick.rs:1-20, 35-130, 223, 2546-2680, 4386-4560`; `ops/faces/src/shell.rs:1-100`; `ops/faces/src/thicken.rs:1-100`; `ops/bodies/src/split.rs:1-205`; `lib/shape/src/split.rs:14-95`; `ops/surface/src/surface.rs:225-380`; `lib/boolean/src/sliced.rs:1-70` |
| **Popkern** | O-501..O-504 覆盖；多厚度（`shell_variable`）；方向含 Midplane；O-601 通过布尔/单元复形 `split` 实现 | `popkern-shell` 8 阶段：面分类 → 偏移面（解析闭式或拟合 NURBS + 实测偏差）→ 克隆内/外皮 → 面塌陷消解 → 连接分类（测地判断 smooth/resolvable/gap）→ 顶点/棱边重算 → 塌陷门控 → 应用偏移几何 + 弧形连接（圆柱/环面/球帽）→ pcurve 重算 → 全局自交修剪 → 校验。`thicken` 两侧各走一条 skin ladder 再装配封边；`shell` 支持 Direction Inward/Outward/Midplane 与 `ShellOptions { allow_partial, join_style, trim_policy, non_manifold }`。 | **偏移面**: 解析面闭式精确（含径向法向符号与 spindle torus 特判），自由曲面 degree-3 最小二乘拟合、实测最大偏差记录并在超容差时拒绝（`approximation_deviation`），曲面自交折叠用距离图/采样检测并拒绝。**连接**: `JoinStyle::Arc` 为默认（Minkowski 忠实，填 tube/canal + 球角），无法服务的角点类别降级为 `Intersection` 并附 warning；`Intersection` 延长求交。**自交/修剪**: `TrimPolicy::Trim` 在装配后做全局自交扫描、删除未实现偏移距离的区域并沿交线重闭；`Decline` 返回区域报告；自由曲面 fold 两种策略都拒绝。**折叠**: `collapse_check` 用弦投影检测反转并路由到 trim；`collision`/`max_safe` 预检三界（面消失、边塌陷、薄壁闭合）返回绑定实体与最大安全值。 | 实现极复杂（17k+ 行），并带大量“回退/降级警告”；部分类别只能降级到 Intersection；自由曲面折叠仍拒绝；`allow_partial` 会自动删除失败面并警告。**启示**: 显式的 `JoinStyle`/`TrimPolicy`/最大安全值/绑定实体/降级警告和最终校验正是 ocad 类型化错误模型需要的；但不应复制其庞杂的逐类回退，统一 S1–S5 更简洁。 | `popkern/crates/popkern-shell/src/lib.rs:1-180`; `types.rs:1-160`; `offset.rs:1-260`; `thicken.rs:1-220`; `surface_offset.rs:1-200`; `max_safe.rs:1-140`; `collapse_check.rs:1-120`; `join_classification.rs:1-160`; `global_si_trim.rs:1-180`; `crates/popkern-blend/src/offset/mod.rs:1-110`; `analytic.rs:1-220`; `nurbs.rs:1-180`; `nurbs_fit.rs:181-260`; `crates/popkern-script/src/body_partition.rs:1-80` |
| **Geop** | O-501..O-504 覆盖（直接拓扑重建式抽壳/加厚/面偏移）；多厚度 `thicker`；O-601 未见独立操作（布尔 section/切片由草图与布尔承担） | `geop-lib-shell` **直接构造空腔而非布尔**：每个保留面沿法线偏移（解析/旋转面闭式，其余用 `NurbSurface3D::offset` 拟合 + 多项式包围界），内侧面逐面重建（顶点由多偏移面 `meet` 求解，边由两面偏移求交/精确线弧/追踪），塌陷的面收缩并跨接、翻面消失，开口面生成 rim（开口在内凹角时退化为原实体减内壳的布尔），自由边加直纹侧壁；每壳逐一处理空腔/void；最后 `refuse_crossing` 检查自交。 | **认证偏移**: `core/geop-core-geometry/src/nurb_surface/offset_fit.rs` 在基底自身有理基上拟合偏移 `S + dN`，用 Bernstein 系数界和 `1/abs(m)` 多项式拟合给出控制点扩界，使网严格包含真实偏移；正则性以 `I − d II` 正定在 Bernstein 区间上判定；`offset.rs` 处理极点/锥顶闭合与局部闭合，翻折/塌陷返回错误。**多厚度**: `shell(..., thicker: &[(FaceId, Scalar)])` 已按面传厚度。**局限**: 自由曲面边/一般交线内侧边早期只能线/圆，现以 SSI 追踪补；开口切线/内凹角/void 等有明确拒绝项（见 `docs/smlib-comparison/offsets.md` §2 各节与 §6 状态）。 | 设计文档直言：直接构造无共面布尔退化，名字按实体逐个保持；早期“内壳自交不检测”是静默错误，后来加 `refuse_crossing`。**启示**: 认证偏移的**多项式界证明**与**直接重建**很值得参考；`thicker` 逐面厚度接口证明多厚度可自然进统一流水线；拒绝清单（§2）就是 ocad 的边界用例清单。 | `geop/core/geop-core-geometry/src/nurb_surface/offset.rs:1-140`; `offset_fit.rs:1-130`; `lib/geop-lib-shell/src/shell.rs:1-115, 120-355`; `ops/geop-ops-surface/src/offset.rs:15-60`; `ops/geop-ops-surface/src/thicken.rs:20-80`; `docs/smlib-comparison/offsets.md:14-78, 130-348, 362-434` |
| **Truck** | 仅几何偏移装饰器 | `truck-geometry::decorators::Offset<T,N>`：参数曲线/曲面沿法向场偏移的 `ParametricCurve/Surface` 包装（可变长度 `NormalField`），提供求值、导数、参数反查。 | 无实体偏移/抽壳/加厚/切片模块；不做拓扑连接、裁剪、自交或折叠处理。 | **启示**: `Offset` 作为“定义”的求值装饰器与 ocad 的 `Surface::Offset` 思路一致；实体级操作需另建。 | `truck/truck-geometry/src/decorators/offset/curve.rs`, `surface.rs`; `truck-geometry/tests/offset.rs` |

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

---

## 3. 对 ocad 的路线结论（摘要）

1. **定位**: 目标架构采用 **SolidCore 式统一原始偏移面 + 曲面排列 + 绕数分类**，因为它是调研中唯一把偏移、加厚、抽壳、逐面厚度、自交裁剪、开口、薄壁和 void 统一到一个组合模型的设计；ocad 的布尔/分类基础设施可与之共享。
2. **面偏移**: 解析面保持同族解析（G-01）；拉伸/旋转按母线/轮廓能否解析偏移到同族处理；一般 B 样条保留 `S+dN` 定义 + 认证/未认证 B 样条工作网；实现解析偏移的精确导数（形状算子），禁止中心差分；处理圆锥参数平移。
3. **连接**: 默认实现 `Sharp`（延长求交 + 几何推导 reach + 拓扑分支选择），并支持 `Round`（解析直棱/圆棱的柱面/环面 tube + 球/环角帽，通用棱可扫掠圆截面并带误差界）；切向边、step wall、apex cap、Spine/Inverted、≥4 面顶点在 S2 明确分类。
4. **拓扑变化**: 局部 Radius 塌陷/翻面按 Spine/Inverted 处理；自由曲面 fold 构造前拒绝并报最大安全壁厚；全局薄壁/自交最终由 S3/S4 绕数消解；M2 阶段性对未支持全局自交给出带绑定的类型化拒绝，禁止错误几何。
5. **切片**: O-601 复用布尔的分割/分类能力实现有向片体切割，API 明确 `Keep::{Front,Behind,Both}`；平面/平面面先走半空间精确裁剪；工具未切穿、只划伤内部、两侧不全为流形体时类型化拒绝；验证体积守恒与解析保持。
6. **精度/容差/确定性**: 认证关闭时（M2 默认）拟合到实测误差满足容差并标 `Uncertified`；认证打开时用 Bernstein 区间界证明（M4），证明不了拒绝并给条件；算法经容差策略取容差，结果继承输入体容差只增不减；全部有序确定性（BTree/Vec，不依赖 HashMap 迭代，无内核线程）。
7. **溯源**: 从 S1 起给每个偏移 sheet/step wall/apex cap 记 source；结果面/边按 N-09 词表报告，壳内壁为“面的偏移”，保留/修剪面为 Modified/Kept，新边为相遇/边映像；不得事后几何猜测。
8. **接口**: 一个内部 `OffsetSpec` 驱动 `offset_face/offset_sheet/offset_solid/thicken/shell`；错误 `OffsetError` 携带实体、原因、`max_safe`/绑定实体；并暴露最大安全距离查询供交互/agent 预检（Popkern/SolidCore 做法）。

详细设计与分阶段计划见 `docs/offset-shell-design.md`；决策记录见 `docs/adr/0006-offset-thicken-shell-slice.md`。
