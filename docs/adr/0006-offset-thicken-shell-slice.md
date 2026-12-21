# ADR 0006: 偏移、加厚、抽壳与切片的统一实现方向

- 日期: 2026-12-21
- 状态: 已采纳（设计定稿，待实现；WP2.7 起步）
- 相关需求: O-501..O-504（等厚 P0，多厚 P1）, O-601；G-01..G-13, TL-01..TL-06, N-09/N-11；5.3 确定性、5.4 健壮性
- 相关文档: `docs/offset-shell-survey.md`, `docs/offset-shell-design.md`
- 相关代码（现状）: `crates/ocad-brep`（`Surface::Offset` 定义与当前中心差分导数）, `crates/ocad-modeling`（布尔/半空间裁剪）, `crates/ocad-geom`, `crates/ocad-geomalgo`, `crates/ocad-topoalgo`

## 问题

内核需要交付 O-501 曲面偏移、O-502 实体偏移、O-503 加厚、O-504 等厚抽壳（多厚度为 P1）与 O-601 切片，同时满足项目的核心约束：解析保持（G-01）、定义与可认证逼近并存（G-02/G-05/G-13）、严格容差与确定性（5.3/TL-01..TL-06）、非破坏、全量类型化错误与 N-09 溯源。设计前需要回答：

1. 自由曲面偏移如何表示与计算，才能既保持解析面精确、又为自由曲面提供可控精度与最终回到定义的路径？
2. 抽壳/加厚/实体偏移应共用怎样的流水线，处理接缝、切向边、圆角/倒角小于壁厚、薄壁、自交、开口/内凹角、void 等拓扑变化？
3. Sharp（延长求交）与 Round（滚动球/Minkowski）两种连接语义，以及各操作默认/选项如何定义？
4. 切片是否需要独立几何算法，如何定义“保留一侧”、错误与验证？
5. 失败时返回什么，如何避免竞品中出现的“静默错误结果/原样返回输入”？
6. 实现按什么切片推进，适应当前 M2（WP2.7）与 WP2.16（认证框架）节奏？

## 调研 (规则 6, 只读)

完整竞品表与逐行出处见 `docs/offset-shell-survey.md`。核心事实：

- **OCCT**（`~/works/OCCT/src/ModelingAlgorithms/TKOffset`）：`BRepOffset_MakeOffset` 面偏移 → Arc/Intersection 连接 → 3D/2D 求交 → 修剪环 → 壳/实体；`BRepOffset::Surface` 给五种解析面同族闭式，其余 `Geom_OffsetSurface`；文档明示 C1 要求、自交/翻面、>3 棱顶点限制、`SelfInter` 未实现；Mitcad 记录其部分失败时 `MakeThickSolid` 返回输入体为 done。
- **SolidCore/SMLib**：统一 `OffsetSpec::{Shell, Thicken, SolidOffset, PerFace}`，S1 每面精确/认证网（Greville 双三次 + Bernstein Elber–Cohen 界，正则性 `det(I−dW)`）→ S2 斜接/切向/step wall/apex cap，闭合有向原始偏移面 Σ → S3 对 `∂B∪Σ` 排列并记重合重数 → S4 绕数 `(w_B,w_Σ)` 组合分类 → S5 提取。源码已落 S1–S4，S5 待接线；是唯一统一处理自交、薄壁、开口、内凹角、void、逐面厚度的公开方案。
- **Cadrs / Springrep / Workpiece**：解析精确特例 + slab/tube/ball 布尔构造（Minkowski），各有 `nothing_hollowed`、Sharp/Rounded 等策略；Workpiece 的 `Split` 定义 `Keep::{Both,Front,Behind}` 并以平面/片体布尔切分；Springrep/Workpiece 的 slice 是截面曲线而非切体。
- **Popkern**：显式 `JoinStyle`/`TrimPolicy`/`max_safe`/绑定实体/降级警告/最终校验；通过后置全局自交扫描与修剪实现 Trim，但自由曲面折叠仍拒绝，实现庞大且回退多。
- **Geop**：直接拓扑重建抽壳/加厚，多厚度 `thicker`，NURBS 偏移在自基上拟合 + 多项式包围界（`I−dII` 正定认证）；明确列出开口/内凹角/相切/void/非共点顶点/边塌缩等缺口清单；早期未检测内壳自交（反例）。
- **Brepkit**：9 阶段流水线接近 OCCT，但 NURBS 固定 16×16 重拟合且 `self_int` 未实现；说明“无证书+静默降级”不可取。
- 切片方面：SolidCore `split_body` 对有向 sheet 返回两侧，封闭工具按内/外交/差；Workpiece 要求工具贯穿否则报错；Popkern 在单元复形上 split；OCCT 只有通用 Splitter/SplitShape，没有单侧 keep API。

### 调研结论

1. 面偏移必须定义优先：解析同族闭式，自由曲面保留 `S+dN` 定义并绑定认证/未认证工作网；圆锥等解析映射会改参数，必须重映射 pcurve。
2. 拓扑变化（自交、薄壁闭合、圆角小于壁厚、开口/内凹角）用“原始偏移面 + 排列 + 绕数”统一处理最成熟，避免无穷特例；它是 SolidCore 和理论（Rossignac–Requicha、Chen–McMains）收敛方向。
3. Sharp 与 Round 是不同语义，必须显式选择；reach 由几何推导，不能固定倍数；顶点 ≥4 面不共点需 mitre 图或类型化拒绝。
4. 失败必须类型化并验证结果；最大安全距离/绑定实体是成熟 UX；不得静默返回原体或未验证几何。
5. 切片复用布尔分割/分类，显式 `Keep` 与“工具须贯穿/不分割”错误，验证体积守恒。

## 决定

1. **统一核心**: 在 `ocad-modeling::offset` 内用统一 `OffsetSpec` 驱动 O-501..O-504（及未来逐面/多厚度/局部操作）：`Faces/Sheet`, `Solid`, `Thicken`, `Shell`, `PerFace`。目标算法为五阶段：
   - S1 每面偏移片（解析精确/认证工作网 + 定义 + 参数映射/裁剪映射；分类 Regular/Inverted/Spine；自由曲面折叠前拒绝）；
   - S2 闭合原始偏移面 Σ（切向边、Sharp mitre + 几何 reach/拓扑分支选择、step wall、apex cap、Spine 跨接、≥4 面顶点求解/拒绝、可选 Round 管/球帽；强制 `∂Σ=0` 与边-面入射校验）；
   - S3 对 `∂B ∪ Σ`（抽壳/实体/逐面）或 `Σ`（片体加厚）做曲面排列，保留重合重数；
   - S4 绕数 `(w_B,w_Σ)` 组合分类 `Outside/Material/Cavity` 与边界片角色，处理开口、密闭 void、薄壁抵消、自交裁剪，拒绝 `NoCavity`/`WallsTouch`；
   - S5 提取面/壳/实体，强制验证闭合流形与朝向，保留来源/容差/精度。
2. **表示与精度**: 解析面偏移返回同族 `Surface`（G-01）；一般面保留 `Surface::Offset` 定义并生成绑定工作网；解析 `OffsetSurface` 导数用形状算子闭式（替换现有中心差分）；逼近记录 `Exact/Certified/Uncertified`（与 WP2.16 对齐），M2 默认无证书但记录实测误差，M4 认证默认开启并用 Bernstein 界证明误差与正则性，证明不了返回类型化错误。注册新增数值方法到 G-12 清单。
3. **连接语义**: 内核 API 显式 `OffsetJoin::{Sharp, Round}`；Sharp 为统一构造的主路径，Round 用解析 tube/canal/球帽实现（直棱圆柱、圆棱环面、顶点球帽优先精确；通用曲线管面带误差/拒绝）。DRAW 命令层按参考默认将 Arc 映射为 Round，显式 `i` 映射 Sharp；不静默降级。
4. **错误与验证**: 所有操作非破坏、确定性，返回前验证结果有效。类型化 `OffsetError`/`SliceError` 携带实体/原因/`max_safe`；默认拒绝无空腔/壁相碰/折叠/退化（`NothingHollowed::{Refuse, ReturnUnchanged}` 显式选择）；不返回原体冒充成功。局部解析塌陷按 Spine 跨接/绕数消解，不是整操作报错。
5. **切片 O-601**: `slice(body, SliceTool, Keep::{Front,Behind,Both})` 复用布尔分割/分类；平面/平面面走半空间裁剪；一般面/片体用有向片体分割（过渡期可用经校验的封闭工具实体法），工具未贯穿/只划伤/退化报 `SliceError::ToolDoesNotDivide`；验证两侧体积和等于原体积、解析保持、来源正确。
6. **溯源与切片落地**: S1 的 `SheetRole`（OffsetFace/StepWall/ApexCap/RoundEdge/RoundVertex）与 S3 piece 的 sources 从第一天保留，S5 直接映射 N-09 词表（内壁来源为“面的偏移”等）。实现按设计文档 §6 切片 A–G 推进：A/B 几何与工作网 → C O-501 → D S2 + O-502/503/504 解析优先过渡路径 → E S3/S4/S5 替换过渡路径 → F O-601 → G Round/多厚度/接口收口。
7. **文档与实现分离**: 本轮仅新增独立调研/设计文档与本 ADR；共享台账的并入与源码改动按 §6 切片在实现时逐片合入。

## DRAW 测试兼容性提示（2026-12-21 补充核查）

本地 `~/works/OCCT/tests/offset` 共 2,006 个用例：621 个是 `mkoffset` 平面 wire 偏移（O-105，本设计不覆盖）；129 个是带 closing faces 的抽壳类（`faces_type_*`）；803 + 40 个 `shape_type_i_c*` 依赖 Complete/Intersection、逐面 `offsetonface`（219 个文件显式）、RemoveInternalEdges、参考一致的拓扑计数与 `unifysamedom`；240 个 `with_intersect` 使用 Partial 模式并要求拓扑计数不变；76 个 `simple` 使用 `offsetshapesimple`（容差可放大到很大）；25 个 `*_type_a` 与 `compshape` 使用 Arc/Round。结论：本设计的方向本身与 DRAW 不冲突，但 **不能承诺 M2 通过整个 offset 目录**；必须把逐面偏移、Round、Partial/Simple/RemoveInternalEdges 映射、S5 规范化面合并与 DRAW 历史适配列为独立子门或前移项，详见 `docs/offset-shell-design.md` §7.4。O-601 不在 `tests/offset` 覆盖范围内，需另建切片用例。

## 与参考的分歧

- 不照搬 OCCT 老式 3D/2D 修补与静默失败；保留其解析映射与 Arc/Sharp 行为边界作对照。
- 不采用 Brepkit 的固定采样重拟合/未实现自交；不采用 Popkern 的大量回退路径与自动删面；不采用 Geop 早期忽略全局自交的做法。
- 采用 SolidCore S1–S5 目标架构，但按 ocad 的 M2 节奏先落解析优先的过渡路径，S3/S4 完成后删除过渡特例；认证方法在 M4 前定型（SolidCore Bernstein 界方法为主，Geop 自基证明作对照）。
- 内核不隐藏 DRAW 默认，连接语义必须显式；切片提供统一 `Keep` 与校验，区别于各参考零散的 Split/布尔组合。

## 后续

- 按设计文档 §6 切片 A 先落解析偏移与导数，随后 B（工作网/认证骨架）、C（O-501）、D/E（O-502/503/504）、F（O-601）、G（Round/多厚度）。
- 与 WP2.16 对齐 `SurfaceAccuracy/定义绑定` 数据模型；与布尔维护者对齐多面/开片/重合重数的 SplitEngine 扩展接口。
- WP2.7 实现后更新共享台账（`docs/competitor-survey.md`, `docs/tech-selection.md`）与需求/路线图进度；接入 `ocad-draw` 偏移命令与 SolidCraft 适配器验证。
