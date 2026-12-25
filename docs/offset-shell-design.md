# 偏移、加厚、抽壳与切片：ocad 实现路线与设计（O-501..O-504 等厚, O-601）

- 日期: 2026-12-21
- 状态: 设计定稿；OS-A1/OS-A2/OS-B/OS-C/OS-D、OS-F 平面/封闭工具/非平面开放片体扫掠、OS-G1 解析凸体 Round 第一版、OS-E 局部圆角网络 Spine 跨接与 void 实体偏移、OS-G2 DRAW offset 命令面与 offset 语料剩余命令迁移、样条偏移工作网预算耗尽降级为精确载体已落地（2026-12-22），OS-E 通用 S3/S4 排列与 OS-G1 其余部分待实现
- 对应需求: O-501, O-502, O-503, O-504（等厚度 P0；多厚度 P1）, O-601；G-01..G-13, TL-01..TL-06, K-03, K-05, N-09/N-11；5.3 确定性、5.4 健壮性
- 竞品调研依据: [`docs/offset-shell-survey.md`](offset-shell-survey.md)；决策记录: [`docs/adr/0006-offset-thicken-shell-slice.md`](adr/0006-offset-thicken-shell-slice.md)

> **参考源变更 (2026-12-24 用户指令)**: rocct（含 rocct-algo/rocct-draw）未完成且错误较多，不再作为参考来源；本文历史条目中的 rocct/rcad 引用仅保留为工作记录，参考以 OCCT 源码与 OCCT DRAW 语料为准（见 `AGENTS.md` 规则 6 与 `docs/tech-selection.md` 顶部说明）。

## 0. 范围与当前基线

本设计覆盖：

1. **O-501 曲面偏移**: 面/壳（片体）沿法向偏移给定距离，得到新的片体。
2. **O-502 实体偏移**: 实体所有面沿材料外法向偏移给定距离（向外生长/向内收缩）。
3. **O-503 加厚**: 把一个面或壳加厚为实体（单侧/双侧/对称）。
4. **O-504 抽壳**: 移除指定的开口面，其余面向内（或向外）偏移形成等厚壁；多厚度为 P1，但数据结构从第一天就按逐面位移设计。
5. **O-601 切片**: 用平面、面、片体或封闭工具截取实体，按工具朝向保留一侧（可同时返回两侧）。

**当前仓库基线**（只读核对，2026-12-21）：

- `ocad-brep` 已有 `Surface::Offset(Box<OffsetSurface>)` 定义载体（`crates/ocad-brep/src/lib.rs:826-876`）和曲线偏移载体 `Curve3::Offset`；但 `offset_surface_derivatives` 目前用中心差分求导数（`crates/ocad-brep/src/lib.rs:764-818`），不满足解析优先/确定性目标，需替换为解析公式。
- `ocad-geom` 有五种解析曲面（`Plane/Cylinder/Cone/Sphere/Torus`）、B 样条/有理样条求值与 `surface_to_bspline` 类转换；`ocad-geomalgo` 有闭式/行走面面求交和极值；`ocad-topoalgo` 有分类、定义域、度量；`ocad-modeling` 有布尔五阶段流水线和 `Builder`/`halfspace_plane`/`clip_by_halfspace_plane`（`crates/ocad-modeling/src/builder.rs:195-260`，`boolean.rs:1260` 起）。
- 尚无偏移/抽壳/加厚/切片操作，无 N-09 历史词表落地；`Tolerances` 目前只有 `linear/angular`（`crates/ocad-math/src/tolerance.rs`）；4.16 的精确定位类别/证书框架在 WP2.16 落地。本设计为这些接口预留最小钩子，但不越权改数据模型；若 WP2.16 先落地则以它为准。

**参考资料**：竞品逐项核查见 `docs/offset-shell-survey.md`；本文只记录 ocad 的选择与落地形状。

---

## 1. 目标、不变量与非目标

### 1.1 必须满足的不变量

1. **解析优先（G-01/G-09）**: 平面、圆柱、圆锥、球、圆环的偏移仍是同族解析曲面；不得先转成 B 样条再运算。解析面的导数、曲率、半径/折叠判断全部闭式。
2. **定义与逼近并存（G-02/G-05）**: 一般自由曲面的偏移保留数学定义 `O = S + d·N`（`Surface::Offset`）；需要工作网的求交/布尔/重建使用与之绑定的逼近网，并携带精确性类别与误差上界；最终答案尽量回到定义。定义比逼近网优先，绝不在存在定义时偏移逼近网。
3. **认证可开关（G-13）**: 默认（M2）认证关闭：拟合到实测误差在容差内，结果标 `Uncertified` 并记录实测值；认证打开（M4 默认开）时用区间/Bernstein 证明误差上界与正则性，证明不了就返回类型化错误并说明能通过的条件（G-04），不偷偷放宽容差。
4. **输入容差贯穿、只增不减（TL-01..TL-05）**: 所有算法经传入的 `Tolerances`/策略取容差，不散落常数；结果面/边/顶点至少继承来源容差，逼近误差计入面容差；操作不得为了成功而全局放宽模型容差（TL-03）。
5. **非破坏、确定性（规则 13/5.3）**: 输入 `Body` 不可变，结果为新体；输出与遍历顺序确定（有序容器，无 HashMap 迭代序影响，无内核线程）；超越函数经 `ocad_math::deterministic`。
6. **禁止静默错误（5.4）**: 折叠、翻面、退化、自交未支持、无空腔、壁相碰、工具未切穿等必须返回带实体/数值的类型化错误，不得返回未验证的几何或原体冒充成功；每个操作返回前必须验证结果为有效闭合流形（或片体）。
7. **溯源完整（N-09 预备）**: 从 S1 起每个偏移 sheet/step wall/apex cap 携带来源（输入面/输入边/顶点/开口面/工具面）；结果按 N-09 词表可报告面、边来源与关系，不靠几何猜测。
8. **两种连接语义**: `Sharp`（偏移面延长求交）与 `Round`（滚动球/Minkowski：直棱圆柱、圆棱环面、顶点球帽）在 API 中显式选择；不混用、不静默降级。

### 1.2 非目标（本阶段）

- 不做曲线偏移 O-105（P1）；但 S2 的边偏移与 step wall 复用其基础。
- 不做中性面拔模/分型线 O-505（P1/P2）；`PerFace` 位移模型为将来的局部操作/拔模预留接口。
- 暂不实现多厚度抽壳的公开语义（P1，WP4.4），但内部 `OffsetSpec` 支持逐面位移，公开接口只加参数即可。
- 不实现 `ocad-tess` 网格偏移；偏移全部在 B-rep 定义上进行。

---

## 2. 数据模型与几何定义

### 2.1 曲面偏移的定义与解析映射

在 `ocad-geom` 增加解析偏移映射（输入 `AnalyticSurface` + 有符号距离 `d`，输出同族解析面或分类状态），在 `ocad-brep` 中令 `Surface::Offset` 复用同一公式并提供解析导数。

**朝向约定**: 曲面参数的 `∂u × ∂v` 为自然法向 `N`；面对 `n = N`（`FaceGeometry.sense=true`）或 `-N`（`sense=false`）。所有操作最终以**面的材料外法向**为准，把符号折进有符号距离 `d_eff = sense ? d : -d`，由面的 `Surface` 映射处理；壳体/内腔面的朝向由 shell 使用方向给出。

以 `O(u,v) = S(u,v) + d_eff N(u,v)` 为准，解析同族映射为：

| 曲面 | 偏移结果 | 参数化与边界情况 |
|---|---|---|
| 平面 | 沿 `N` 平移 `d_eff` 的同平面 | `origin' = origin + d_eff N`；面内参数 `(u,v)` 不变（`Plane` 的点为 `origin + u·u_dir + v·v_dir`） |
| 圆柱 | 半径 `r' = r + d_eff`（按曲面自然径向符号折算） | `r' > 0`: 同轴圆柱，参数 `(u,v)` 不变；`r'≈0`: **Spine**（无面积）；`r'<0`: **Inverted**，半径 `abs(r')`、朝向翻转（法向反向） |
| 圆锥 | 同半角 `α`，顶点平移 `apex' = apex - axis * (d_eff / sin α)`；参数 `v' = v + d_eff * cos²α / sin α` 才保持同一点集（`α`/`d_eff` 按带符号约定代入，实现用 `abs(P+d_eff N)` 测试锁定） | 以 ocad `Cone::point = apex + v*axis + v*tanα*r̂` 推导（`ocad-geom/src/analytic.rs:352-445`）；自然法向 `N = cosα r̂ - sinα ẑ`。**圆锥偏移改变轴向参数**：若偏移面沿用原 (u,v)，必须把 pcurve/裁剪环按 `v'` 平移或记录 `SurfaceMap`；不能直接复制原 pcurve。顶点越过面域时按 `v'` 的有效区间裁剪，否则丢弃对应退化片 |
| 球 | 半径 `r' = r + d_eff`，球心不变 | `r'>0` 精确同族；`r'≈0` Spine；`r'<0` Inverted（`abs(r')`、朝向翻转） |
| 圆环 | 主半径 `R` 不变，管半径 `r' = r + d_eff` | `r'>0` 同族；`r'≥R` 为 spindle torus（参数仍有定义，`ocad-geom::Torus` 允许 spindle）；按 Inverted/全局自交交由后续 S3/S4 处理或类型化拒绝，不把 spindle 当作普通环面 |
| 拉伸面 | 若母线为平面曲线且拉伸方向垂直该平面：母线在平面内 2D 偏移后按同向拉伸；线/圆弧母线得到平面/圆柱等解析面 | 母线偏移可精确/带误差；斜拉伸或非平面母线退回隐式定义 `OffsetSurface`（不猜闭式） |
| 旋转面 | 子午线在半平面内偏移后按同一轴旋转；线/圆弧子午线得到平面/圆柱/圆锥/球/圆环 | 子午线偏移需在轴处截断（越过轴的解取轴另一侧或丢弃）；自由曲线子午线用偏移曲线拟合+误差；退回隐式定义亦可 |
| 其它（一般 B 样条等） | 保留定义 `OffsetSurface { basis, distance: d_eff }` | 定义精确；工作网由 §3.1 认证/采样逼近产生；不改变基面参数映射（`(u,v)` 同名映射） |

补充规则：

- **偏移的偏移**: 同向嵌套折叠为 `S + (d1+d2)N`（在 `d` 上相加，需检查中间翻转/退化），避免无限嵌套 `OffsetSurface`；记录原始基面与总距离；若基面朝向翻转则先归一化符号。参考 OCCT 对嵌套 offset 的合并语义，但保持 ocad 定义简单。
- **曲线/边的偏移映像**: 面偏移后，原边上 `(u,v)` 参数曲线按 `SurfaceMap` 映射到偏移面；3D 边曲线优先用解析闭式（直线/圆/圆锥曲线保持类型或用 `Curve3::Offset`/裁剪载体），无法闭式时用偏移面上的 pcurve 求值/拟合，并记录偏差。圆锥等参数平移的偏移面必须走这套映射。
- **解析偏移的导数**: `OffsetSurface` 的一阶/二阶偏导通过基面的第一、第二基本形式与形状算子 `W` 闭式得到：
  `O_u = S_u + d n_u`，`O_v = S_v + d n_v`；`n_u = -(W)(S_u)`、`n_v = -(W)(S_v)`（按法向约定），其中 `W = I^{-1} II` 由基面的一、二阶偏导解出；法向退化（`|S_u × S_v|` 为零、极点）返回错误。禁止用中心差分（替换 `ocad-brep/src/lib.rs:764-818`）。
- **曲率与折叠判定**: 主曲率由 `I - d W`（或等价的第二基本形式）得到。判定类别：
  - `Regular`: `det(I - dW) > 0` 且两主因子同号为正；
  - `Spine`: 某一主因子为 0 到容差内（解析半径变为零；B 样条面内出现零因子）；
  - `Inverted`: 主因子为负但面内未发生折叠（解析半径翻面；整片定向反转仍可交给绕数丢弃）；
  - `Folds`: 面内出现 `det(I - dW) ≤ 0` 且不是整体反向（自由曲面折叠）→ 构造前拒绝并报最大安全距离 `max_safe = 1/|κ_max|`（沿位移侧）。
  解析面直接由半径/半角/主曲率给出；自由曲面先做无证书采样估计（M2）或 Bernstein 区间认证（M4，见 §6）。

### 2.2 定义与逼近的记录

在 `ocad-brep` 为几何增加（或由 WP2.16 提供并复用）精确性记录，建议最小接口：

```rust
pub enum SurfaceAccuracy {
    Exact,
    Certified { bound: f64, definition: Option<Box<Surface>> },
    Uncertified { measured: f64, definition: Option<Box<Surface>> },
}
```

- 偏移产生的解析面为 `Exact`；隐式 `Surface::Offset` 本身是精确**定义**（`Exact` 作为定义），当其需要工作网参与求交/布尔时，工作体上承载 `Surface::Spline(net)` 且记录 `definition = Some(Offset(basis, d))`、`accuracy = Certified{bound}` 或 `Uncertified{measured}`。对最终查询（测量、投影、导出）优先从 `definition` 求值；当算法只能消费样条时显式在网表示上求，并在注册表登记（G-05/G-12）。
- **不允许**只有逼近网而无定义/类别的面进入结果。
- 结果面/边/顶点的 `tolerance` 至少为输入对应实体容差与逼近上界之和中的较大者；不得为了通过验证而放大（TL-03）。本例中 `ocad-brep` 的 `FaceGeometry.tolerance` 已有，边/顶点容差已有字段；若 WP2.16 的统一偏差记录先落地，直接接入，不新造并行字段。
- **参数映射**: `OffsetSurface` 保持基面 `(u,v)`；解析映射若改变参数（圆锥），输出 `SurfaceMap::{Identity, Affine { du,dv }}` 供 trim/pcurve 重映射；不能假定所有偏移面都可直接复用原 pcurve。

### 2.3 统一操作输入模型

内部（`ocad-modeling::offset`）用一个规格驱动所有 O-50x：

```rust
pub enum OffsetSpec {
    /// O-501: 指定面（或整张片体）偏移为片体，不封侧壁
    Faces { faces: Vec<FaceId>, distance: f64 },
    /// O-502: 闭合实体所有面按材料外法向位移
    Solid { distance: f64 },
    /// O-503: 片体/指定面加厚为实体；d1,d2 为沿面法向的有符号位移（d1 < d2）
    Thicken { faces: Vec<FaceId>, d1: f64, d2: f64 },
    /// O-504: 实体抽壳；开放面位移 0；per_face 为逐面厚度覆盖（P1 接口，内部先支持）
    Shell { open_faces: Vec<FaceId>, thickness: f64, per_face: BTreeMap<FaceId, f64>, outward: bool },
    /// 内部/将来局部操作用：逐面独立位移
    PerFace { displacements: BTreeMap<FaceId, f64> },
}

pub enum OffsetJoin { Sharp, Round }
```

- `OffsetSpec::Faces` 用于 O-501 与 O-503 的面输入；`Thicken` 的空 `faces` 表示整张片体。片体输入无“实体内部”概念，法向由片体各面的 face sense 给出；若片体朝向不一致，按片体来源的朝向或拒绝（不自动翻转单面）。
- 操作选项至少含 `join: OffsetJoin`（必填或显式默认，见 §5），`certify: bool`（由会话/策略或 `Tolerances` 扩展传入；M2 默认 `false`）。其余（是否允许部分失败、`nothing_hollowed` 策略）按 §4 的 API 显式给出，不做隐式回退。

---

## 3. 目标算法：统一偏移构造（S1–S5）

本设计采用“**原始偏移面 Σ + 排列 + 绕数**”作为统一目标架构（来源于 SolidCore S1–S5；与 Rossignac–Requicha 实体偏置集合运算和 Chen–McMains 绕数裁剪一致）。它把 O-501..O-504、逐面厚度、自交裁剪、薄壁、开口、内凹角、void 统一到同一模型；避免“先造出错误几何再修补/布尔”的静默错误。分阶段落地见 §7，M2 先落 S1–S2 与受限提取，S3–S5 随后替换中间路径。

### 3.1 S1：每面偏移片（Offset Sheet）

对每个输入面（闭壳的外壳与 void 壳、片体的面、或选中的面）：

1. 决定该面的有符号位移 `d_f`：`Solid` 全体 `distance`；`Shell` 开口面 0、其余 `thickness`（若 `outward` 取反号；`per_face` 覆盖）；`Thicken` 两侧 `d1,d2` 分别生成片；`PerFace` 查表；`Faces` 全体 `distance`。开口面仍作为 ∂B 的一部分参与 S3，不进入 Σ（或作为位移 0 的边界片，按 S3 实现定；目标语义是 ∂B∪Σ）。
2. 生成偏移曲面：
   - 解析面：按 §2.1 精确映射，得到 `Exact` 曲面；半径/曲率状态分类 `Regular/Inverted/Spine`。
   - 拉伸/旋转：先尝试解析母线/轮廓精确偏移；否则用定义 + 网。
   - B 样条/自由曲面：保留 `OffsetSurface(basis, d_f)` 定义；认证开/关按 §5.1 生成工作网（`Certified` 或 `Uncertified`），并做正则性判定。自由曲面在面域内折叠 → `OffsetError::Folds { face, distance, max_safe }`。
   - 解析 `Spine`：该面没有偏移片（记录 `dropped_spines`，供 S2 跨接与溯源）；解析 `Inverted`：保留反向片（朝向反转），后续由 S4 丢弃；不在这里全局报错。
3. 映射修剪：将面的边界环/pcurve 从基面映射到偏移面（`SurfaceMap`）；对解析映射参数改变（圆锥）必须重参数化 pcurve，3D 边曲线重算/重拟合；对新面边记录来源（原边映像）。
4. 片的数据至少含：来源 `FaceId`、位移 `d_f`、`Surface`（含精度/定义记录）、`SurfaceMap`、裁剪环（映射 pcurve 及 3D 边）、面朝向、容差、`SheetRole`（`OffsetFace { source, displacement, class }`）。

### 3.2 S2：闭合原始偏移面 Σ（斜接、台阶壁、顶点）

对输入体的每条边/顶点与片集合构造闭合有向面 Σ（允许全局自交，但 `∂Σ = 0` 且每条边几何上落在两侧片上）：

**边分类**（按相邻面位移、二面角与切向分组）:

- **切向且同位移（含同面缝线）**: 两侧偏移仍相切，边取原边的精确映像（或两偏移面求交的精确实例），不生成连接片。切向面组在顶点统一分组，避免每对边重复生成。
- **锐接 `Sharp`**:
  - 对凸/凹且产生缺口的边：分别延长两面偏移片，求交得到 mitre 边。**延长量（reach）由几何推导**：以两原面在边处的切平面、二面角与位移差求交线交点/切平面距离，再加重叠余量；对凸/凹统一使用有向 reach（不能固定用 `k·d`）。B 样条片延长使用认证界/估计并在无证书时记录。
  - 两偏移面求交优先用 `ocad-geomalgo` 的闭式分派/行走；保留**分支选择按拓扑**：优先选通过对应端点（原边端点经顶点求解的位置）且与相邻边连续的支；仅在同拓扑多支时用距原边中点最近 tie-break。不得只取最近支。
  - 修剪两片到交线；交线作为新边（来源为“相遇”：两侧来源面 + 输入边映像），并验证边上点落在两片上（容差内）。
  - 若两面切向但位移不同（不同厚度、逐面位移、壳开口面与保留壁）：生成 **step wall**（台阶壁）：两偏移轨之间沿原边扫出的直纹/解析面；解析直线/圆弧轨得到平面/圆柱/圆锥面（精确），否则扫掠+逼近并记录误差。
- **圆角 `Round`**: 对需要连接的凸/凹边（方向按位移侧决定）生成滚动球帽：
  - 直线棱 → 圆柱面（半径 `|d|`，轴为原棱线）；
  - 圆/圆弧棱 → 圆环面段（若圆半径与 `d` 构成 spindle 需按 §2.1/后续判定）；
  - 其它曲线棱 → 以原边为脊、半径 `|d|` 圆截面扫掠（管面/canal surface）；解析可建则解析，否则拟合+误差/认证；无法达标则类型化 `Unsupported`/`Folds` 拒绝，不静默降级为 Sharp；
  - 顶点 → 球面片（半径 `|d|`，由相邻管面的端弧围成；或解析球面）；退化/相切/多面顶点按拓扑裁剪；
  - 圆角面角色记 `RoundEdge { edge }`/`RoundVertex { vertex }` 来源，用于命名/溯源；圆角面与偏移面按构造即相切，连接边为共享精确/容差边。
- **自由边界（片体边缘/加厚侧壁）**: `Thicken` 中同一原面的两侧片（d1,d2）在自由边处由 **side wall** 连接：沿原边界曲线从 `P + d1 n` 到 `P + d2 n` 的直纹面（直线边→平面，圆边→圆柱/圆锥，其它→扫掠/拟合）；`Faces`（O-501）不封自由边，保持片体边界开放。
- **顶点求解**:
  - 3 个有效偏移面（去重切向组后）→ 求三面公共点（解析用闭式/线性；自由曲面用交点/极小化并验证在三面容差内）。
  - ≥4 个面或不同位移 → 先检查偏移面是否共点；不共点时生成局部 mitre 图（相邻片两两求交，按顶点扇区/半空间符号选取交点与连接边），或返回 `OffsetError::UnresolvedVertex { vertex, faces }`（M2 先拒绝，目标 S2 实现图求解）。不得仅返回最小二乘点。
  - 外凸锥/球顶点：生成 apex cap（球面帽/球面片，记为 `ApexCap { vertex }`）；凹顶点无需帽。
- **Spine 面收缩**: 被分类为 `Spine` 的解析面（如圆角半径等于壁厚）不生成片；其相邻面通过跨过该面的 mitre/求交直接相连（`AcrossSpine`），其两条切向边合并；跨过多个 Spine 面时顺序消除并重算顶点。带开口/自由边的 Spine 面若无法封边，按类型化 `Collapsed { ... }` 报错并说明边界。
- **周期/极点/缝线**: 周期面的缝线在 S1 映射后再归类；S2 对封口/极点退化边跳过零长度曲线；圆柱/圆锥/环面缝线若因孔偏移会导致跨缝，需在 S1/S2 之前按 SolidCore 的缝线旋转思路把缝移到自由角度区间（或在求交时按周期参数展开处理）；测试覆盖带孔/缺口的壳。

**闭合性验证**（S2 出口强制）：

- 每条 mitre/step 边恰好被两片以相反方向各用一次；`∂Σ = 0`；无悬空边/未匹配端点；端点坐标匹配容差。
- 每条边取样/证明落在两侧片上（容差 ≤ 面容差 + 边容差）；不满足则报 `OffsetError::UncertifiedEdge/InvalidTopology`，不得进入 S3。
- 输出 `RawOffsetSurface` 包含 `sheets`（带角色/来源/精度/容差）、`edges`（类型、曲线、区间、两侧片）、`vertices`（点、容差、来源）、`dropped_spines`。

### 3.3 S3：曲面排列（Arrangement of ∂B ∪ Σ）

对 `Shell`、`Solid`、`PerFace` 及闭合片体加厚的输出，需要组合原始体边界 `∂B` 与 `Σ`；`Thicken` 开片体仅需 `Σ`（以及自身片定义）。

1. 将 `∂B`（输入体的所有壳面）与 `Σ` 的片转换为统一的 face 表示（解析/样条/定义），保留每个面的来源角色与正负重数标识。
2. 求所有面两两相交并分割（AABB 粗筛 + `ocad-geomalgo` 面面求交 + 曲线在面域内裁剪/合并）；输出单元复形（3D cell complex）的 2D 片（arrangement pieces），每个片记录：
   - 两侧 3D cell（`pos_cell`/`neg_cell`）；
   - 来自 ∂B 的有符号重数 `mult_b`（沿片自然法向）；
   - 来自 Σ 的有符号重数 `mult_sigma`（相反重合片互相抵消为 0，保留来源列表以便溯源）；
   - 面载体（解析/工作网/定义+精度）与裁剪环。
3. 共面/同曲面重合处理必须保留重数而不是丢弃（薄壁两偏移面相向重合时 `mult_sigma=0`，正是 S4 消去内壁的依据；输入面与开口位移 0 片重合同理）。
4. 3D cell 邻接图由片的 `pos_cell/neg_cell` 构成；从无界单元（`(w_B,w_Σ)=(0,0)`）做 BFS 传播绕数，并校验每条环/路径绕数一致（否则 `OffsetError::ArrangementInconsistent`）。排列要求复用/扩展现有布尔的分割/合并基础设施（`ocad-topoalgo` 的 SplitEngine / 面面求交裁剪），不另写一套 SSI；对新增的“多面/开片/重合重数”能力做公共接口，供布尔和偏移共用。

### 3.4 S4：绕数分类与边界片角色

以传播得到的 `(w_B, w_Σ)` 组合判定每个 3D cell（不采样、不看距离阈值）：

| Spec | 条件 | 标签 |
|---|---|---|
| `Shell` 向内（`outward=false`） | `w_B==1 && w_Σ>=1` | **Cavity**（空腔，需从原体扣除） |
| | `w_B==1` 其余 | **Material**（壁） |
| | 其余 | **Outside** |
| `Shell` 向外（`outward`） | `w_B==1` | **Cavity**（原体成为被去掉的腔） |
| | `w_B==0 && w_Σ>=1` | **Material**（新增壁） |
| | 其余 | **Outside** |
| `Thicken` | `w_Σ>=1` | **Material** |
| | 否则 | **Outside** |
| `Solid` 向内（负/收缩） | `w_B==1 && w_Σ>=1` | **Material** |
| | 否则 | **Outside** |
| `Solid` 向外（正/生长） | `w_Σ>=1` | **Material** |
| | 否则 | **Outside** |
| `PerFace` | 若所有位移 ≤0：`w_B==1 && w_Σ>=1` | **Material**；否则 `w_Σ>=1` 为 **Material** |

（具体 `w_Σ` 的正号按 Σ 的统一外法向约定定义：片朝向使偏移体内部 `w_Σ>=1`；实现时用简单方块/球单元测试锁定符号。）

**边界片角色**（两侧 cell 标签组合）：

- `(Material, Outside)` 或 `(Outside, Material)` → `MaterialBoundary { flip_normal, borders_cavity:false }`；
- `(Material, Cavity)` 或 `(Cavity, Material)` → `MaterialBoundary { flip_normal, borders_cavity:true }`；
- `(Cavity, Outside)`/`(Outside, Cavity)` → **Opening**（壳开口：空腔通向外部，结果中省略该片）；
- `(Material, Material)` → `InternalMaterial`（如薄壁内相向偏移抵消后留下的内部片，省略）；
- `(Cavity, Cavity)` → `InternalCavity`（省略）；
- `(Outside, Outside)` → `ExteriorUnused`（如外部 swallowtail/折叠面，省略）。

**整体拒绝与分量分析**:

- 没有 Material cell，或 `Shell` 没有 Cavity cell → `OffsetError::NoCavity { thickness }` / `NoMaterial`（对应 SolidCore `NO_ROOM`）；这覆盖壁厚超过零件尺寸/空腔消失的情况。若调用方显式选择策略，可按 §4 返回原体并带警告（默认拒绝）。
- 边界上若一条边被 >2 个 MaterialBoundary 片使用，或顶点 link 非流形（截面分叉/捏合）→ `OffsetError::WallsTouch { faces/edge }`（对应 `SM_ERR_OFFSET_WALLS_TOUCH`）；不得输出非流形体。
- 连通分量：`Material` cell 可多个（结果多实体）；`Cavity` 分量区分 `is_open`（有 Opening 片，开到外部）与密闭 void（无 Opening）；边界壳按共享边连成 `BoundaryShell`，密闭 void 归属其外壳的 void 列表。
- 全局自交在这里自然消解：被吞没/重叠的偏移区域落入 `Outside` 或 `InternalMaterial` 被剔除；不需要“先报自交再回退”。

### 3.5 S5：结果提取

1. 对每个 `MaterialBoundary` 片，按片的面载体与裁剪环建面：朝向由 `flip_normal` 决定；同载体的相邻片按需要合并（同一来源面/同一原曲面且环可合并时）或保留分割；记录面来源/容差/精度（解析精确或认证/未认证逼近网+定义）。
2. 按共享边将材料边界片组装成 `Shell`（每个连通壳）；外表面/void 内外朝向按是否包围空腔/材料确定（检查闭合流形与正体积/材料侧）；由 `BoundaryShell` 构造 `SolidData { shell, voids }`；多材料分量输出多个体或按 API 返回集合（O-502/503/504 默认要求单实体；若结果分裂则返回 `OffsetError::DisconnectedResult` 或按选项返回多体；壳/加厚若有 void 则作为空腔壳）。
3. 边/顶点合并：共享边拓扑唯一化，周期缝线、极点退化边按既有约定处理；保留来源边的容差与映射来源顶点容差；结果容差为 `max(来源容差, 逼近上界)`（只增）。
4. 结果验证（强制，返回前）：闭合壳、每条边恰两侧使用且朝向一致（或开放片体仅 `Faces` 允许自由边）、无非流形边/捏合顶点、无零长度/零面积退化片、体积/面积有限且材料体积为正；失败返回 `OffsetError::InvalidResult { reason }`，绝不返回未经验证的体。
5. 溯源输出：每个结果面来源按 N-09 记录（见 §4.5）：保留/修改/分割的原面，`Offset { source_face, distance }`（内壁/外表面偏移片），`StepWall { edge }`，`ApexCap { vertex }`，`RoundEdge/RoundVertex`，`Opening`/新生成面；每条边记录相邻面与来源（原边映像/两片面相遇/与 ∂B 相遇）。S3/S4 的 arrangement piece 携带 `sources_b/sources_sigma`，S5 直接继承，不事后猜。
6. 输出排序确定：面/边/壳/体按稳定键（来源角色、来源 ID、参数位置）生成，保证同输入同版本输出拓扑顺序一致（5.3 与 DRAW 拓扑计数稳定）。

### 3.6 O-501 片体偏移的特例

`OffsetSpec::Faces` / 片体 O-501 只需要 Σ（无需排列与绕数）：对片体所有面做 S1 + S2（含片内棱边连接、自由边界保持开放），验证片体边界与自交情况（若片体偏移自交，按 `Sharp/Round` 或目标 S3 的片体版本裁剪；M2 先检测并类型化拒绝），输出片体 `Body`（按 ocad 数据模型：**壳是一等公民**，片体用 shell 表示、无 solid 包裹，面带方向；与 requirements 4.2 约定一致）。单个面偏移输出单面片体/壳。

---

## 4. 各操作语义与 API

### 4.1 公共 API 形状（`ocad-modeling`）

建议在 `ocad-modeling` 新增 `offset` 模块与 `slice` 模块，最终由会话层包装为类型化操作（WP2.17/3.1）。所有函数非破坏、纯计算、可确定性。

```rust
pub enum OffsetJoin { Sharp, Round }

pub struct OffsetOptions { pub join: OffsetJoin, pub certify: bool } // M2 默认 certify=false（G-13）

pub fn offset_face(
    body: &Body, face: FaceId, distance: f64, opts: &OffsetOptions, t: &Tolerances,
) -> Result<Body, OffsetError>;

pub fn offset_sheet(
    body: &Body, distance: f64, opts: &OffsetOptions, t: &Tolerances,
) -> Result<Body, OffsetError>;

pub fn offset_solid(
    body: &Body, distance: f64, opts: &OffsetOptions, t: &Tolerances,
) -> Result<Body, OffsetError>;

pub enum ThickenSide { Along, Against, Both }

pub fn thicken(
    body: &Body, faces: &[FaceId], thickness: f64, side: ThickenSide,
    opts: &OffsetOptions, t: &Tolerances,
) -> Result<Body, OffsetError>;

pub struct ShellOptions {
    pub join: OffsetJoin,
    /// P1 接口：逐面厚度覆盖；P0 只接受空表
    pub per_face: BTreeMap<FaceId, f64>,
    /// 壁厚占满/无空腔时的策略；默认 Refuse
    pub nothing_hollowed: NothingHollowed,
    /// 向外长壁（原体成为腔）
    pub outward: bool,
}
pub enum NothingHollowed { Refuse, ReturnUnchanged }

pub fn shell(
    body: &Body, open_faces: &[FaceId], thickness: f64,
    opts: &ShellOptions, t: &Tolerances,
) -> Result<Body, OffsetError>;

pub enum OffsetKind { Face, Sheet, Solid, Thicken, Shell }
pub struct SafeOffset { pub max_distance: f64, pub binding: Option<EntityRef> }

pub fn max_safe_offset(
    body: &Body, kind: OffsetKind, t: &Tolerances,
) -> Result<SafeOffset, OffsetError>;
```

切片：

```rust
pub enum SliceTool<'a> {
    Plane { origin: Point3<f64>, normal: Vector3<f64> },
    /// 面上一点+法向的平面面，或任意面（其曲面为工具面）
    Face { body: &'a Body, face: FaceId },
    /// 一个或多个面组成的连通片体（必须朝向一致或给出参考面）
    Sheet { body: &'a Body, faces: Vec<FaceId> },
}

pub enum Keep { Front, Behind, Both } // Front = 工具法向/面外法向一侧

pub struct SliceResult { pub front: Option<Body>, pub behind: Option<Body> }

pub fn slice(
    body: &Body, tool: SliceTool<'_>, keep: Keep, t: &Tolerances,
) -> Result<SliceResult, SliceError>;
```

- **默认 join 与认证**: 内核函数要求调用方显式给 `OffsetOptions { join, certify }`（或由高层封装给定文档化默认）；`ocad-draw` 命令层按参考默认（`offsetperform`/`thickshell`/`offsetshape` 的 `Arc` 默认）映射到 `Round`，显式 `i` 映射 `Sharp`。这样不把 DRAW 兼容默认强加给内核，也避免隐藏语义。
- **错误模型**（英文标识，`thiserror`，字段化）：

```rust
pub enum OffsetError {
    InvalidInput { reason: &'static str },
    UnsupportedGeometry { entity: EntityRef, kind: &'static str },
    Folded { entity: Option<EntityRef>, distance: f64, max_safe: f64 },
    Collapsed { entity: Option<EntityRef>, distance: f64, max_safe: f64 },
    WallsTouch { face: Option<FaceId>, edge: Option<EdgeId> },
    NoCavity { thickness: f64 },
    NoMaterial { distance: f64 },
    DisconnectedResult { components: usize },
    UnresolvedVertex { vertex: VertexId, faces: Vec<FaceId> },
    SelfIntersects { faces: [Option<FaceId>; 2], max_safe: Option<f64> }, // 过渡期/片体
    ApproximationExceeded { face: FaceId, bound: f64, tolerance: f64 },
    NotCertified { face: FaceId, reason: &'static str, max_safe: Option<f64> },
    InvalidResult { reason: &'static str },
    MissingGeometry { entity: EntityRef },
}

pub enum SliceError {
    NotSolid,
    DegenerateTool { reason: &'static str },
    ToolDoesNotDivide,     // 工具未贯穿/位于体内终止/只划伤
    WallOpenOrNonManifold { reason: &'static str },
    MissingGeometry { entity: EntityRef },
    InvalidResult { reason: &'static str },
}
```

- 所有错误携带可定位的实体（面/边/顶点）与数值；`max_safe` 是满足条件的安全上界（可查询，供 UI/agent 预检；数值随无证书估计/证书不同但在报告中注明类型）。`Collapsed` 只用于“解析塌陷但无法被 Spine 跨接闭环”的真正失败（如带自由边的厚度片塌陷），局部可消解的塌陷不报错。
- 结果返回：`Body` 或结果对象；历史/溯源在 `Trace`/返回值中可选暴露（与 N-09 接口对齐，详见 §4.5）。所有操作失败后不改变输入（不可变），可重试。

### 4.2 O-501 曲面偏移

- 输入：`Body` + 目标面集合（单面或同一片体的面）。正距离沿面的材料外法向（若面属于实体，沿面外法向；若为片体，按 face sense；反号向另一侧）。返回片体/壳 `Body`，不封侧边。
- 行为：解析面精确偏移；多面片按 S1+S2 连接（Sharp/Round）；自由边界保留；片体偏移若发生自交，M2 检测并报 `SelfIntersects`/`Folds`，目标版按 S3 裁剪；不修改原体。
- 验收：偏移面到基面沿法向距离等于 |d|（解析精确，误差为舍入）；类型保持 G-01；自由边 3D 曲线与 pcurve 一致；单面/平面/圆柱/球/圆环/圆锥（含参数平移检查）/拉伸/旋转/样条（误差界）测试。

### 4.3 O-502 实体偏移

- 输入闭合流形实体（单壳或多壳/void）；`distance > 0` 沿所有面的材料外法向向外（实体生长、void 收缩），`< 0` 向内收缩。返回单个实体（若结果断开/消失按错误或约定处理，见下）。
- `Sharp` 通过 S1–S5 的 mitre 构造；`Round` 通过管/球帽；两者都走同一排列/绕数。
- 实体偏移到自身消失（如球向内到球心、薄壁闭合）→ `NoMaterial { distance }`/`NoCavity`（类型化错误；可先用 `max_safe_offset` 预检）；结果多连通分量：默认 `DisconnectedResult`（或返回多体接口，M2 不做多体则报错），不静默只取一个分量。
- 验收：盒子向内/向外体积闭式；圆柱半径±d；球半径±d；圆环 R±r；圆锥平移；凸多面体 Sharp 体积（Steiner 公式/棱柱偏移）；Round 体积（Steiner 公式 `V + S d + π?` 对应具体体）；解析类型保持；自交/薄壁拒绝或（目标 S3/S4）正确裁剪。

### 4.4 O-503 加厚

- 输入：片体 `Body`（所有面）或实体上的选中面集合（内部抽取为片体）；厚度 `t>0`，`ThickenSide::{Along,Against,Both}` 或内部 `d1,d2`：
  - `Along`: 沿面法向 `[0,t]`；`Against`: `[-t,0]`；`Both`: `[-t/2,t/2]`（与参考/竞品一致的对称语义；若调用方给独立两侧距离，则 `[d1,d2]`）。
- 行为：生成两侧片（一侧可为原面本身）与自由边 side wall，形成闭合实体；若输入是闭合片体（无自由边），`Both/Along` 生成带空腔的实体（原片在内部或外部要按法向/侧确定，并做空腔检查；参考 Cadrs `thicken_sheet` 把闭合片体当作边界壳处理，Geop `thicken` 直接重建两侧）；简单面/平面优先精确。
- `Both` 两侧叠加时合并中间重复面并处理交点；圆角/锐接按 `OffsetJoin`（锐接时两侧在棱边处各自延伸或按 step wall 处理，不产生自交）。
- 厚度超过局部曲率/壁厚（内侧空腔消失、两侧片相交）→ 类型化 `NoCavity`/`Folds`/`WallsTouch`（加厚没有可返回的原体，统一按拒绝处理）；不静默产出反向实体。
- 验收：平板体积 `A·t`；圆柱壳/球壳/圆环壳体积闭式；开片体带孔洞时侧壁面积/体积；直线/圆弧自由边 side wall 为解析平面/圆柱面；闭合片体加厚为空心体（void）；解析保持；失败案例有语义化错误。

### 4.5 O-504 抽壳（等厚度 P0；多厚度接口预留）

- 输入闭合实体 + 开口面集合 `open_faces`（可为空=闭腔）+ 厚度 `t>0`（默认向内；`outward=true` 向外；`per_face` P1 覆盖个别面厚度，位移沿各自材料外法向）。开口面必须在实体外表面上（不能在 void 面上，Geop 语义；否则 `InvalidInput`）。
- 行为：
  - `Σ` 由除开口面外的所有面按位移 `-t`（向内）或 `+t`（向外）生成；开口面在 ∂B 中以位移 0 保留；
  - S3 排列 ∂B ∪ Σ，S4 按上表标 Material/Cavity/Outside，Opening 片连接 Cavity 与 Outside；S5 输出壁实体（含 sealed void 壳若出现）；
  - 壁厚占满导致无 Cavity：默认 `NothingHollowed::Refuse` → `NoCavity { thickness }`；可选 `ReturnUnchanged` 返回原体（调用方显式选择，带诊断警告，不默认）；
  - 壁/棱相碰/非流形 → `WallsTouch`；自由壁/开口处多开口相邻、内凹角开口、相切开口由 S3/S4 组合处理；
  - 局部圆角/倒角小于壁厚 → S1 Spine 丢弃 + S2 跨接/S3-S4 绕数自然消去（如圆角半径 2、壁厚 3 得到锐内角），不拒绝整个操作；
  - `per_face` 超过 P0 接口先接受空表（或返回 `Unsupported` 若给定非空且 P1 未启用）；结构与 S1/S2 step wall 已支持，P1 只开放 API/测试。
- 验收：盒子开口/闭腔体积闭式（`V_box - V_inner`），圆柱筒/球壳/圆环壳体积，多个开口/内凹角/圆角小于壁厚/薄壁/无空腔/void 实体；`WallsTouch`/`NoCavity` 错误字段；解析保持；开口面原面保留/rim 来源；多厚度 P1 单独测试。

### 4.6 O-601 切片

- **语义**：`tool` 为一个有向分割面/片体（平面用 normal 定正侧；面用其材料外法向；片体需所有面朝向一致，否则要求参考面或拒绝）。`Keep::Front` 保留工具法向侧（含工具面作为新边界面），`Behind` 保留反侧，`Both` 返回两侧。工具须把实体分成两个非空且均为流形实体的部分；封闭工具（整球面/整圆柱/整环面）按“封闭曲面内部/外部”分割处理（交/差布尔）。
- **实现路线**（复用布尔，不新写求交）：
  1. **平面 / 平面面**：复用 `ocad-modeling::builder` 现有半空间路径（`halfspace_plane`/`clip_by_halfspace_plane`，`builder.rs:195-260`），补齐“两侧都返回/开口壳/精确解析保持/结果校验”；切面作为工具平面上的新面，边为与原面的交线（解析闭式/行走）。
  2. **一般面 / 片体**：在布尔分割层增加**有向片体分割**（布尔 `SplitEngine` 扩展）：将工具面域内的工具面与实体面求交/分割，按工具面两侧（有向距离符号）给分割后的体元分类，分别重建两侧，并在工具片位于实体内部的部分生成两侧共享的切面；工具在实体内终止/只划伤（产生薄片/内部裂缝）→ `ToolDoesNotDivide`。M2 可先实现“工具为单面且贯穿实体”的受限路径；通用多面片体后续复用同一接口。
  3. **过渡期兜底**（仅在上述未覆盖时，且仍需验证）：利用片体边界向法向平均方向对侧扫掠成封闭工具实体（Workpiece `halves_by` 思路），再与实体做布尔交/差；要求片体开边界在实体外且法向一致，否则 `ToolDoesNotDivide`；结果仍走统一校验，不返回未经检查的体。
  4. **保留侧与命名**：`Front`/`Behind` 中保留的输入面继承来源（保留/修改/分割），切面来源记为 `Tool { face }` 生成；边来源按原边映像或“与原面相遇”。`Both` 两侧共享同一组切面几何与来源。
- **验证**：两侧体积之和等于原体积（容差内）；两侧均闭合流形（或按 `Keep` 单侧）；解析载体保持（圆柱/球切后仍解析）；空侧/工具不贯穿报错；工具与实体相切/仅接触面不得返回半成品。切片不修改输入，失败返回 `SliceError`。

---

## 5. 精度、容差、确定性与性能

### 5.1 偏移面的逼近与认证（`ocad-geomalgo::offset`）

**输入**: 基底有理 B 样条 `S`（或 `Surface` 转为定义）、有符号距离 `d`、允许容差 `tol`、认证标志。**输出**: `OffsetNet { surface: BSplineSurface, bound: f64, kind: Exact/Certified/Uncertified, definition }`。

- **M2（认证关闭）**:
  1. 在基底节点/Greville 参数上插值双三次网（保留节点结构的分段：基底断点按其连续性决定重数；边界/接缝处理见下）；可先复用现有 `interpolate_curve`/样条工具，补充曲面 Greville 插值。
  2. 以基底参数域自适应细分（按中点偏差最大处插入节点，预算有界），直到**实测**偏移点误差（`|G(u,v) - (S + dN)|` 在采样格点与中点）≤ `tol_fit`（取策略容差的一部分）。
  3. 记录 `Uncertified { measured }`，并按 TL-01 将 `measured` 计入面偏差；若采样发现面域内出现 `det(I-dW) ≤ 0`（折叠）→ `Folded { max_safe }`，不返回折叠网。
- **M4（认证开启）**:
  1. 采用 Bernstein 精确多项式界（SolidCore 的 Elber–Cohen 形式）：将 `S=P/w` 与网 `G` 在共同细分的 Bezier 片上用 Bernstein 系数表示，计算
     `e = |G−S|² − d²` 的界、切向分量 `|τ|² = T/(|A_u×A_v|² w²)` 的界、以及 `sign(d)·D'·(A_u×A_v)>0`；
     得到 `|G−O| ≤ |τ| + (|e|+|τ|²)/|d|` 的严格上界；超过 `tol` 的片细分并重新插值，最多 `MAX_ROUNDS`/`MAX_SPANS` 预算；预算尽 → `NotCertified`。
  2. 正则性：用 `Q = X'^4 - d X' H' + d² w² K'` 的 Bernstein 严格正性证明 `I−dW` 正定（`det(I−dW)>0`），必要时用切向界/象限细分；发现负值且基面偏导证明确为折叠 → `Folded { max_safe }`（`max_safe` 由区间/最小曲率半径给出，注明估计/证书）；无法证明 → `NotCertified`。Geop 的 `I−dII` 正定/控制点扩界证明作为交叉校验或备选实现记录在技术选型。
  3. 逼近结果同时保留定义 `Surface::Offset`；后续求交/布尔若只吃网，使用认证网并在结果面保留定义与误差上界，最终测量/导出在定义上求（若必须落到网，登记到数值方法清单）。
  4. **接缝/闭合**: 基底闭合缝处证明切向连续时，对网两端取均值/闭合并按同一界认证；不连续则保留缝（不强行闭合）。极点/锥顶（法向退化）按定义处理：不拟合无定义的极点，或在闭合偏移锥顶/截断处单独解析处理（参考 Geop/SolidCore）。
- **注册（G-12）**: 把“偏移网插值/细分”“Bernstein 误差/正则性认证”“mitre reach/顶点求交/管扫掠拟合”登记进数值方法清单（`docs/tech-selection.md` 的 G-12 清单，由 WP2.16 维护），写明为何无闭式/代数替代。
- **不精确来源全记录**: 逼近网、扫掠/直纹 side wall 的拟合、圆角管拟合、SSI 行走交线（已有登记）都必须带精确性类别；不得以 `Exact` 标为拟合面。

### 5.2 容差策略

- 所有公开 API 接受 `&Tolerances`（未来替换为 TL-02 策略接口时保持语义）；内部不得硬编码 `1e-7` 等阈值，角度阈值由 `angular`/模型尺度推导或由策略给出。
- 输入体/面/边/顶点容差沿结果继承；解析结果新顶点初始容差取来源顶点/边容差与线性容差，只在必要（交点/拟合）时增大并记录来源（TL-01）；不得全局放大。
- 模型尺度只用于相对阈值推导与 `max_safe` 计算，不参与“精确判定”；判定优先用精确谓词/区间（K-08/G-06/G-07）。
- 若操作在给定容差与预算内无法构造/认证，返回失败并给出条件（所需最大安全距离/所需容差/绑定面），不重试放宽（TL-03）。

### 5.3 确定性与性能

- 所有遍历使用 `BTreeMap/BTreeSet` 或按 ID 排序；不依赖 `HashMap` 迭代顺序；排序键包含来源 ID、参数/几何哈希，保证跨平台位一致（5.3 目标：几何属性相对误差 ≤1e-9；细分逐字节由后续 tess 保证）。
- 不使用内核线程/并行（规则 4）；大面数用 AABB 粗筛、空间索引和预算限制；面面求交/偏移拟合约 `O(F log F + pairs)`。
- 拓扑/几何共享：结果尽量复用未改动面的 `Surface` 值（如壳的外壁/开口面保留原 `Surface`），控制每面内存（5.1/5.2）。
- 预算：S1 拟合/认证 `MAX_ROUNDS/MAX_SPANS`；S2 顶点图/交点求解上限；S3 排列对数量上限；超限返回 `NotCertified`/`InvalidResult` 并说明，不在循环里无界膨胀。
- 可取消/进度（若会话层需要）通过上层上下文/参数传递；内核本层保持纯计算，不读环境/时钟。

---

## 6. 推进路线（实施计划与交接规格）

### 6.0 执行原则、依赖与冲突控制

- **入口**: 新会话先读 `docs/offset-shell-survey.md`、本文（§2–§6）、`docs/adr/0006-offset-thicken-shell-slice.md` 与 `temp/offset-shell/handoff.md`，再检查 `git status`。当前工作区有并行装配/STEP 会话的未提交改动（`ocad-assembly`、`ocad-step`、`ocad-brep/src/lib.rs`、`ocad-build/src/lib.rs`、`ocad-geom/src/spline.rs`、`ocad-topoalgo/src/lib.rs`、共享 docs 等）；**不得回退、覆盖、暂存或提交这些改动**。优先新增 `offset` 模块/文件，必须改共享文件时只做最小增量并先看 `git diff`；若发现目标行已被改动，保留其改动并在其之上追加。
- **文档同步**: 实现阶段先更新本设计文档/`temp/offset-shell/` 的记录，不直接改 `docs/competitor-survey.md` 与 `docs/tech-selection.md`（共享台账存在并行改动）；待共享台账干净或明确协调后再合并。代码注释、标识符、诊断与公开文档必须英文（规则 4/7），禁止在代码/注释出现 OCCT 类名/文件名/测试命令名（规则 7 的 API 对应说明例外只允许公开 API 一行引用）；文档引用溯源统一记录到本设计文档/ADR/`docs/tech-selection.md`，不写进代码。
- **每片必做**: 先写/补单元测试与黄金值（闭式体积/面积/距离/半径/容差），再跑 `cargo test -p <crate>` 与 `cargo xtask ci`；失败时不允许放宽判定/容差或跳过断言；不得 panic/`unwrap`/`expect`/`unsafe`（workspace lint 禁止）；超越函数用 `ocad_math::deterministic`；所有输出顺序确定（BTree/Vec、按 ID 排序，不依赖 HashMap 迭代序）。
- **依赖顺序**: `OS-A1 → OS-A2 → OS-B → OS-C → OS-D → OS-E → OS-F`；`OS-G`（Round）可在 `OS-C/OS-D` 后并行，但 `OS-G` 的通用曲边管面依赖 `OS-B` 的拟合/误差；`OS-H` 的 DRAW 状态机依赖 `OS-C/OS-D/OS-E`，可先用解析用例搭骨架。DRAW/接口子门不阻塞前六片交付，但每片收口必须保留类型化错误而非静默降级。

### 6.1 工作分解

| 编号 | 切片 | 依赖 | 主要内容与文件落点 | 完成标准（exit gate） |
|---|---|---|---|---|
| **OS-A1** | 解析偏移几何 | — | 新建 `crates/ocad-geom/src/offset.rs`（并在 `ocad-geom/src/lib.rs` 增加 `pub mod offset;`）：`offset_analytic(&AnalyticSurface, d_eff) -> AnalyticOffset`；`AnalyticOffset::{Regular(新曲面), Inverted(新曲面), Spine}`；`SurfaceMap::{Identity, Affine{du,dv}}`；解析偏移点/一阶二阶导数/主曲率/最小曲率半径与折叠判定；`Plane/Cylinder/Cone/Sphere/Torus` 映射（含圆锥参数平移、半径过零分类、spindle 标记）。 | `cargo test -p ocad-geom`：平面/圆柱/圆锥/球/圆环偏移点满足 `abs(O−S)=abs(d_eff)` 且法向一致；圆锥公式/参数平移；半径过零 Regular/Inverted/Spine 分类；导数与闭式对拍（含锥/球/环）；无 OCCT 名；代码注释英文。 |
| **OS-A2** | 隐式偏移导数与 B-rep 胶水 | OS-A1 | 在 `ocad-brep` 复用 OS-A1 公式替换 `offset_surface_derivatives` 中心差分（`crates/ocad-brep/src/lib.rs:764-818`）；`OffsetSurface` 嵌套偏移合并与符号归一（新模块或小改）；预留 `SurfaceAccuracy`/定义记录最小钩子，与 WP2.16 对齐（若 WP2.16 未落地，先加旁路记录并在本设计记录临时形状）；检查 `ocad-brep/src/lib.rs` 是否仍被并行会话修改，避免覆盖。 | `ocad-brep` 单测：解析偏移基础面导数与 OS-A1 对拍；嵌套折叠 `(S+d1)+d2 = S+(d1+d2)`；中心差分路径删除；`cargo test -p ocad-brep && cargo xtask ci`。 |
| **OS-B** | B 样条偏移工作网与认证骨架 | OS-A1/A2 | 新建 `crates/ocad-geomalgo/src/offset.rs`（`lib.rs` 增加模块）：双三次 Greville 插值、自适应节点细分、实测误差；`OffsetNet { surface, bound, accuracy: Exact/Certified/Uncertified, definition }`；折叠采样检测/`max_safe`；Bernstein 多项式与 Elber–Cohen 界纯函数（可作为认证骨架，M2 默认关闭、M4 接入）；解析识别（已是平面/圆柱/球等的 B 样条走精确同族）；避免改 `ocad-geom/src/spline.rs`（被并行改动），需要二阶导数时在新模块用公开 knots/controls/degree 实现或有理 B 样条求导公式。 | `cargo test -p ocad-geomalgo`：解析 B 样条偏移到舍入；抛物面/自由曲面误差随细分单调下降到容差内且标记正确；折叠面 `max_safe` 拒绝；预算耗尽 `NotCertified`；认证开关两态测试。 |
| **OS-C** | O-501 面/片体偏移（Sharp） | OS-A/B | 新建 `crates/ocad-modeling/src/offset/` 模块与 `ocad-modeling/src/lib.rs` 导出：S1 片偏移（解析/工作网 + pcurve/SurfaceMap 映射）、S2 子集（Sharp mitre、切向/step wall、顶点求交、自由边界保持开放）；公共 `offset_face`/`offset_sheet`、`OffsetError`/`OffsetJoin`/`OffsetOptions` 第一版、`max_safe_offset` 骨架；`ocad_build::BodyBuilder` 装配与结果验证；来源记录结构（S1 角色/source）。 | `cargo test -p ocad-modeling` 新增黄金：平面/圆柱/球/圆环/圆锥面偏移；两面成角片体 Sharp；切向面/自由边；样条面片（Uncertified 标记）；自交/折叠/参数退化报错且不改输入；G-01 类型保持；pcurve 与边一致。 |
| **OS-D** | S2 完整化 + O-502/O-504/O-503（Sharp，含逐面位移） | OS-C | 扩展 `ocad-modeling/src/offset/`：切向分组、Spine 丢弃/跨接、step wall（开口/两侧/逐面不同位移）、apex cap、周期缝线/极点、≥4 面顶点共点检查（M2 拒绝/类型化，后续图求解）、`RawOffsetSurface::verify_closed`；公共 `offset_solid`、`shell`（closing/open faces）、`thicken`；**提前支持逐面位移 `PerFace`/`OffsetSpec`（含相邻共面不同偏移）**，以满足 DRAW `offsetonface` 与后续多厚度；结果提取走简单解析体的直接闭合/局部组合过渡路径；`NothingHollowed::{Refuse,ReturnUnchanged}`、`NoCavity`/`NoMaterial`/`WallsTouch`/`Folded`/`Collapsed`。 | `cargo test -p ocad-modeling` 新增：盒/圆柱筒/球/圆锥/圆环/拉伸/旋转体/带孔板；开盒/闭腔抽壳体积 `V−V_inner`；加厚平板/圆柱/球壳体积；逐面偏移（含相邻共面不同位移 step wall）；Spine 小于壁厚跨接；薄壁/相碰/无空腔拒绝；解析保持；几何 reach 非固定倍数；结果校验/舍入容差。 |
| **OS-E** | S3/S4/S5 排列 + 绕数 + 提取 | OS-D | 优先在 `ocad-topoalgo` 新模块（或扩展 `SplitEngine` 公共能力，先与布尔维护者对齐接口）实现多面/开片/重合重数的曲面排列；新建 `ocad-modeling/src/offset/{arrangement,labels,extract}.rs` 或等价：S3 `Arrangement` + 绕数 BFS 一致性；S4 cell/piece 分类、Opening/内部片/密闭 void/多分量/边界壳、`NoCavity`/`WallsTouch`；S5 提取面/壳/实体、面合并/分割规范化（对齐参考 `unifysamedom` 语义）、来源继承、强制验证；把 O-502/O-503/O-504 主路径切到统一管线并删除过渡特例。 | 覆盖全局自交、薄壁相向抵消、内凹角开口、相切开口、多开口、void 实体、多个材料分量、周期面/极点；黄金体积/面积/拓扑计数/厚度；旧过渡冲突路径删除；`cargo xtask ci` 全绿。 |
| **OS-F** | O-601 切片 | OS-E（平面路径可提前，依赖 OS-A/C 即可起） | 新建 `crates/ocad-modeling/src/slice.rs`（`lib.rs` 导出）：`SliceTool::{Plane,Face,Sheet}`、`Keep::{Front,Behind,Both}`、`SliceResult`、`SliceError`；平面/平面面走 `builder.rs` 现有半空间裁剪精确路径并补双侧/解析保持/验证；一般面/片体做有向片体分割（优先复用 SplitEngine 扩展）；封闭工具按内/外实体交/差；过渡期封闭工具法必须校验；体积守恒/来源/确定性测试；明确 O-601 不被 `tests/offset` 覆盖，需另建 DRAW `splitshape`/切片用例。 | 盒/圆柱/球/圆锥斜切解析保持；多孔/void；工具不贯穿/只接触/内部终止/退化报错；`Both` 体积和等于原体积；两侧点分类/包围盒；结果校验；`cargo test -p ocad-modeling && cargo xtask ci`。 |
| **OS-G1** | Round 连接（解析类） | OS-C/D | `Join::Round`：直棱圆柱、圆棱环面、顶点球帽，解析面精确；解析边/角拓扑装配与来源（`RoundEdge/RoundVertex`）；折叠/相切/多面角处理；接入 `offset_solid`/`shell`/`thicken`/`offset_face` 的 `Join` 选项。 | 盒子/圆柱/圆锥/球/圆环的 Round 体积与 Steiner/闭式对拍；DRAW `type a` 的解析子集；与 Sharp 差异符合定义；类型化拒绝未覆盖曲边。 |
| **OS-G2** | Round 通用曲边 & DRAW 命令状态机 | OS-G1, OS-E | 通用曲线棱的管/球帽扫掠+误差/认证；新建 `crates/ocad-draw/src/offset.rs`（或同层模块）实现参考状态机：`offsetparameter(tol,c/p,a/i/t,r/k)`、`offsetload(shape,d,bouchons...)`、`offsetonface`、`offsetperform`、`offsetshape`/`offsetcompshape`/`thickshell`/`offsetshapesimple`；closing faces 映射到 `shell`；`OffsetMode::{Complete,Partial,Simple?}`/RemoveInternalEdges 映射与 S5 规范化；N-09 provenance → DRAW `Generated/Modified/IsDeleted` 历史适配；compound 输入；**`wire_*` `mkoffset` 621 个属于 O-105，单独排期或跳过**。 | 目标 DRAW 子门：`shape_type_i` 57、`faces_type_i` 119 先绿；随 OS-E 扩展 `with_intersect` 240、`multi` 40、`shape_type_i_c` 803 逐组记录通过率；`type a` 25 与 `compshape` 7 随 Round 通过；`simple` 76 单独模式或明确跳过；`checkmaxtol ≤1e-6` / 历史用例通过；无静默降级。 |
| **OS-H** | 集成、SolidCraft 与收口 | OS-E/F/G | `ocad-draw` 命令面与 SolidCraft 适配器精度/命名门逐操作记录；`max_safe_offset` 公共查询；多厚度 P1 接口开放（`per_face`）与 `PerFace` 局部操作/拔模扩展准备；性能基准（`cargo xtask bench` 后续）、内存/确定性、G-12 数值方法清单；把调研/设计结论与实测数字合并进共享台账 `docs/competitor-survey.md` 与 `docs/tech-selection.md`。 | SolidCraft 抽壳/加厚/偏移精度与命名门逐案记录；DRAW 子门汇总表；跨平台/确定性；`cargo xtask ci` 全绿；共享台账同步。 |

**依赖与并行策略**: OS-A1 可立即独立开工，不碰脏文件；OS-A2 需先看 `ocad-brep/src/lib.rs` 的并行改动；OS-B 可并行新建模块；OS-C/D 以新目录为主，尽量只改 `lib.rs` 导出；OS-E 需与布尔/SplitEngine 维护者对齐接口后再动 `ocad-topoalgo`；OS-F 平面路径可在 OS-C 后先行；OS-G1 可在 OS-D 后并行；OS-G2/OS-H 依赖前面稳定。不要同时改同一个共享函数的两处算法。

### 6.2 每片交接与验收清单

每片结束必须留下：

1. 新增/修改文件清单与测试名称；所有测试通过（`cargo test -p <crate>`）且 `cargo xtask ci` 通过。
2. 本设计文档相应状态更新（实现了什么、偏差、未完成项、风险）；若改变架构/公共 API/错误语义，追加 ADR 修订或在 `temp/offset-shell/` 记录并说明原因。
3. 若新增拟合/迭代/求交求解器，登记到 G-12 数值方法清单草稿（待共享台账可写时合入 `docs/tech-selection.md`）。
4. 在 `temp/offset-shell/handoff.md` 的进度勾选/交接段追加：完成日期、测试命令与结果、遗留问题、下一步入口；**不要**把临时记录写进 `docs/` 或源码注释。
5. 不提交/不推送其他会话的未提交改动；如用户要求提交，提交信息英文且只包含本片文件。

### 6.3 推进优先级与 DRAW 子门口径

- **M2/WP2.7 P0 主线**: OS-A1 → OS-A2 → OS-B → OS-C → OS-D → OS-E 的解析/基本 B 样条路径 → OS-F；优先让 `shape_type_i`（57）与 `faces_type_i`（119）及自建黄金用例稳定，再逐项推进 `type a`、逐面 `offsetonface`、`with_intersect`、`shape_type_i_c`、`multi`。
- **DRAW 分层目标**（详见 §7.4）：`wire_*` 621 归 O-105（另排期/明确跳过）；`simple` 76 是独立语义（单独模式或跳过）；`type a` 25 与 `compshape` 7 依赖 Round/compound；`shape_type_i_c` 803 和 `multi` 40 是 Complete+逐面+历史+拓扑计数的最难组，按 OS-E/G2 完成后逐组公布通过率，不在 M2 承诺全绿。
- **里程碑建议**: 第一个新会话只做 OS-A1（+ 安全时 OS-A2），并在 handoff 留下进度与接口约定；后续会话按 OS-B → OS-C → OS-D → OS-E → OS-F/OS-G 顺序推进。每片保持主分支可编译、可测试，不让未完成特性影响其他会话。

### 6.4 已落地进度（2026-12-21）

- **OS-A1 已完成**：新增 `crates/ocad-geom/src/offset.rs`（`crates/ocad-geom/src/lib.rs` 仅新增模块与导出）。提供 `offset_analytic`/`offset_analytic_with_tolerance`、`AnalyticOffset::{Regular, Inverted, Spine}`、`SurfaceMap::{Identity, Affine}`、`offset_surface_map(_with_tolerance)`、`analytic_jet(_with_tolerance)`、`offset_jet(_with_tolerance)`、`offset_point(_with_tolerance)`、`shape_operator`/`analytic_shape_operator`、`offset_first_derivatives`、`principal_curvatures`/`analytic_principal_curvatures`/`offset_principal_curvatures`、`PrincipalCurvatures`（主曲率、曲率半径、偏移因子、`classify_offset`）、`CurvatureClass::{Regular, Inverted, Spine, Folds}`、`offset_curvature`、`OffsetGeomError`。新增 16 项单元测试（五类解析面偏移点恒等、法向/导数与闭式对拍、圆锥参数映射与负半角符号、半径过零 Spine/Inverted 与容差分类、圆环 spindle 标记与 spindle 输入拒绝、退化法向/非有限输入、折叠与容差边界、刚体变换等变性）。
  - 实现约定：`offset_analytic` 使用精确零判定，需要模型容差时调用 `offset_analytic_with_tolerance`；圆锥映射按 `Cone` 文档的正叶 `v > 0` 约定，使用 `abs(sin α)` 与坐标系定向符号（因此 `semi_angle` 可为负且与 `∂u×∂v` 自然法向一致），输出 `Affine{du:0, dv}` 平移；圆柱/球 Inverted 通过翻转局部标架保持 `SurfaceMap::Identity` 与点映射一致；圆环 Inverted 通过 `Affine{du:0, dv:π}` 保持点映射，spindle 结果以 `AnalyticOffset::is_spindle()` 标记而非当作普通圆环；已是 spindle 的圆环输入返回类型化 `OffsetGeomError::SpindleInput`；圆锥/圆环的折叠与焦点由 `offset_curvature` 按主曲率因子给出。
- **OS-A2 已完成**：新增 `crates/ocad-brep/src/offset_support.rs`（`lib.rs` 最小增量：`mod offset_support;`、导出 `SurfaceAccuracy`、删除 `offset_surface_derivatives` 中心差分并改走精确形状算子、`OffsetSurface::{flattened, accuracy}`）。解析基面复用 OS-A1 的 `analytic_jet` + `offset_first_derivatives`；旋转面/拉伸面用其精确一、二阶偏导构造 `SurfaceJet`；有理 B 样条用公开 knots/controls/degree 实现齐次基函数二阶导数与商法则求导；嵌套 `Offset` 折叠为基面与有符号距离之和。新增 `SurfaceAccuracy::{Exact, Certified, Uncertified}` 最小钩子（WP2.16 落地前的临时形状；`OffsetSurface::accuracy()` 返回 `Exact` 定义）。新增 4 项 `ocad-brep` 单测（解析偏移导数与 OS-A1 对拍、嵌套偏移等价、样条二阶偏导对拍、旋转/拉伸/样条偏移导数对拍）。
  - 残留约定/风险：嵌套折叠按“同向且中间偏移保持正则”的约定相加距离，中间翻面/退化的检测留给后续带面域的 S1/S2 与认证框架；有理 B 样条二阶偏导为精确实现，后续 OS-B 工作网/认证可直接复用该模式或抽入共享模块。
- **OS-B 已完成**：新增 `crates/ocad-geomalgo/src/offset.rs`（`lib.rs` 仅新增模块与导出）。提供 `offset_bspline`/`offset_bspline_with_options`、`OffsetNet { surface, bound, accuracy, definition }`、`OffsetAccuracy::{Exact, Certified, Uncertified}`、`OffsetDefinition`、`OffsetNetOptions { certify, max_rounds, max_spans }`、`OffsetNetError::{InvalidInput, Evaluation, Folded, Collapsed, NotCertified}`、`Bernstein2`、`elber_cohen_bound`。
  - 参考依据（规则 6）：SolidCore `offset/construction/sheets.rs` 与 `bernstein.rs`、`docs/definitions-and-certificates.md`（双三次 Greville 插值、按基底连续性确定偏移网节点重数、Bernstein 多项式代数、Elber–Cohen 偏移界 `|tau|+(|e|+|tau|²)/|d|` 与误差形式）；Geop `nurb_surface/offset_fit.rs`/`offset.rs`（基底坐标系拟合、`I−dII`/主因子正则性判据）；Popkern `max_safe.rs`/`surface_offset.rs`/`nurbs_fit.rs`（折叠距离采样、实测偏差门禁、三次最小二乘兜底）；Cadrs offset 实现（解析特例优先与升阶拟合对照）；仓库内 `ocad-healing/src/recognize.rs`（解析面拟合识别算法改造为严格舍入容差版本）。出处路径详见调研文档与本节。
  - 实现：解析 B 样条（平面/圆柱/圆锥/球/圆环）先经采样拟合识别（严格舍入阈值），再用同一有理 B 样条节点/权重的齐次分母 `D` 在 Greville 网格上插值 `H = D * O` 恢复控制点，得到同族精确偏移（含反面 Inverted 情形）；验证残差后标 `Exact`、`bound = 0`。一般曲面用双三次非有理 Greville 插值；节点由基底断点按法向连续性重数 + 自适应中点细分构成；M2（`certify=false`）以固定网格实测最大误差标 `Uncertified`，`certify=true` 走 Bernstein/Elber–Cohen 界标 `Certified`；超出轮数或跨度预算返回 `NotCertified`。折叠/塌陷在前做 17×17 采样曲率检测，`Folded`/`Collapsed` 携带估计 `max_safe`（采样最小曲率半径）。实现未改被并行修改的 `ocad-geom/src/spline.rs`，局部基函数二阶导数在 `offset.rs` 内实现。
  - 新增 7 项单测：五类解析 B 样条偏移到舍入（含反面）、抛物面/自由面误差随容差收紧单调下降且标 `Uncertified`、认证开关两态（`Uncertified` vs `Certified` 且实测误差落在证书界内）、折叠面 `Folded { max_safe }`、轮数/跨度预算耗尽 `NotCertified`、`Bernstein2` 与 `elber_cohen_bound` 纯函数。
  - 实现偏差/风险：证书当前为骨架——Bernstein 系数以 f64 计算并附加保守舍入 padding（非严格区间/running-error 证明），M4 需替换为严格区间证书；折叠/`max_safe` 为采样估计（非 Bernstein 区间正则性证明）；解析识别采样阈值 `2048 ε scale` 适配精确转换形式，非标准重参数化解析面若识别/验证失败会退回一般拟合（标 `Uncertified`/`Certified`）。
- **OS-C 已完成（第一版 O-501 Sharp 面/片体偏移）**：新增 `crates/ocad-modeling/src/offset/mod.rs`（`ocad-modeling/src/lib.rs` 仅新增模块与导出）。提供 `OffsetJoin`、`OffsetOptions`、`OffsetKind`、`EntityRef`、`SheetClass`、`SheetRole`、`OffsetSheetRecord`、`SafeOffset`、`OffsetError`、`offset_face`/`offset_face_with_records`、`offset_sheet`/`offset_sheet_with_records`、`max_safe_offset`。
  - 参考依据（规则 6）：SolidCore `solidcore-offset/src/offset/construction/mitres.rs`、`mitres/edges.rs`、`mitres/sheets.rs`、`mitres/vertices.rs`（S1 sheet 角色/来源、边切向与锐接分类、平面-平面 mitre 线、由偏移载体线求边界顶点、开放片体边界）；Geop `lib/geop-lib-shell/src/shell.rs`（直接拓扑重建偏移片、边/顶点/自由边界语义）；Cadrs `native/offset/sharp.rs` 与 `surfacing.rs`（解析 Sharp 特例与解析面优先）；并复用仓库 `ocad-topoalgo::projection::project_curve`、`surface_to_uv` 与 `ocad-modeling::boolean::effective_face_sense`。
  - S1：解析面（平面/圆柱/圆锥/球/圆环）经 OS-A1 `offset_analytic_with_tolerance` 保持同族类型（G-01），`SurfaceMap` 平移映射 pcurve（圆锥轴移、翻面圆环），Spine 返回 `Collapsed`，圆环 spindle 结果返回 `SelfIntersects`；自由曲面 B 样条经 OS-B `offset_bspline` 生成工作网/精度记录，输出面保留 `Surface::Offset` 定义，面容差继承输入并计入逼近上界，`OffsetSheetRecord` 记录精确性类别（含 `Uncertified` 标记）与误差界；边 3D 曲线优先识别线/圆，否则在偏移面上拟合三次 B 样条并记录误差；每条输出边投影/映射 pcurve 并强制校验 pcurve 与边一致。
  - S2 子集：平面片体 Sharp 用平面-平面精确 mitre 线，按偏移边界载体线求顶点并重建/延长/修剪边界（不一致顶点返回 `UnresolvedVertex`，不做最小二乘）；切向共面/同位移边共享同一偏移边；自由边保持开放；一般（非平面）片体仅支持边界映射与切向共享边，非平面锐接返回类型化 `UnsupportedGeometry`；`Round` 连接返回类型化 `UnsupportedGeometry`；`offset_sheet` 拒绝含 solid 的输入。结果返回前做开放流形壳/pcurve-edge 校验。
  - 同轴圆柱抽壳的开口解析路径扩展：单开口通过局部轴定向同时支持顶盖开口与底盖开口（镜像轴后同一五面体构造）；双盖开口构造四张解析面（外/内圆柱与两端环形 rim，含内外缝边与 pcurve），闭式体积向内 `π(R²−(R−t)²)H`、向外 `π((R+t)²−R²)H`。
  - 新增 8 项 `ocad-modeling` 单测：五类解析面（含球极点退化边/圆环双缝线/圆锥顶边）偏移类型与 pcurve-edge 一致、折叠与圆柱塌陷报错且输入不变、圆环 spindle `SelfIntersects` 拒绝、样条面 `Uncertified` 记录与 `Surface::Offset` 定义、平面两面 Sharp mitre 共享边与位置、共面切向两面共享边、`max_safe_offset` 解析骨架。
  - 当前偏差/风险：仅 Sharp 且非平面锐接/圆角/step wall/Spine 跨接/apex cap 未实现（后续 OS-D/E/G）；解析面 `max_safe_offset` 按解析曲率半径骨架返回（样条暂为无穷，待 OS-B 折叠界接入）；来源记录通过 `*_with_records` 旁路提供，未修改 Body 数据模型（待 N-09 落地）；曲面片体边曲线拟合误差计入边容差并校验，未做全局自交检测（仅解析 spindle 拒绝）。
- **OS-D 已完成（第一版 Sharp 主路径，O-502/O-503/O-504 与逐面位移）**：在 `crates/ocad-modeling/src/offset/` 新增 `solid.rs`，并在 `mod.rs` 加 step wall/逐面位移装配与路由。公共接口新增 `offset_solid`/`offset_solid_with_records`、`offset_per_face`、`thicken`、`ThickenSide::{Along, Against, Both}`、`shell`、`ShellOptions`、`NothingHollowed::{Refuse, ReturnUnchanged}`、`OffsetSpec` 与 `offset_by_spec`；`ocad-modeling/src/lib.rs` 导出同步。
  - 实现：解析回转体（圆柱/圆锥/圆台/apex 圆锥）实体偏移直接按偏移墙面求交圆与缝边重建（圆柱/圆锥保持解析面类型，圆锥轴向平移通过 OS-A1 `SurfaceMap`；按几何质心/径向确定材料外法向，修正圆锥原语面 sense 与自然法向不一致）；平面实体 Sharp 复用 S2 mitre 装配；新增平面 step wall（相邻共面不同位移/逐面 `PerFace`，rails 与共享侧边/顶点簇聚类、开放片体与实体均校验）；`thicken` 实现平面（含圆孔/圆边解析圆柱侧壁）、圆柱（解析环形筒）、封闭球/圆环（外表面 + void 内壳）；`shell` 实现闭腔与开口盒/圆柱（内/外长壁、逐面厚度、`ReturnUnchanged` 策略、无腔拒绝），闭腔以 voider 组合保持精确外壳/内壳解析，开口盒走布尔裁剪、开口圆柱专用解析五面体构造，结果均做闭合/边使用/正体积校验；`offset_solid` 对圆柱/圆锥/球/圆环/盒及 apex 圆锥验证体积/类型保持。
  - 参考依据（规则 6）：沿用 OS-C 调研的 SolidCore `offset/construction/mitres*.rs`（平面/直纹 step wall 与顶点求解）、Geop `geop-lib-shell`（直接拓扑重建/void 壳）、Cadrs `sharp.rs`/`thicken_sheet` 语义（加厚侧壁/对称侧）；解析面偏移求交复用 OS-A1/`ocad_geomalgo` 闭式偏移与仓库 `project_curve`/`BodyBuilder`/布尔裁剪。
  - 当前偏差/风险：`Join::Round` 仍类型化 `UnsupportedGeometry`（OS-G）；非平面锐接曲边（如圆柱/圆锥侧面与平面底盖以外的任意解析实体）与 ≥4 面顶点图求解未纳入；Spine 面跨接/丢弃与 fillet 小于壁厚的跨接尚未实现（留 OS-E 排列/绕数）；`WallsTouch` 变体已定义但当前主路径对无效/相碰情形多归入 `NoCavity`/`InvalidResult`；开口外壳仅对盒与同轴圆柱直接支持，其他组合走布尔裁剪或报错；壁厚/开腔/薄壁与结果拓扑校验已覆盖盒/圆柱/球/圆环黄金体积。
- **OS-F 已完成（第一版 O-601 平面/封闭工具/非平面开放片体扫掠工具切片）**：新增 `crates/ocad-modeling/src/slice.rs`，并在 `lib.rs` 导出 `SliceTool::{Plane, Face, Sheet}`、`Keep::{Front, Behind, Both}`、`SliceResult`、`SliceError` 与 `slice`。
  - 参考依据（规则 6）：Workpiece `ops/bodies/src/split.rs` 与 `lib/shape/src/split.rs`（`Keep` 语义、外扩长方体布尔交/差、片体自由边界必须在实体外、封闭工具）；SolidCore `crates/solidcore-ops/src/split.rs`（`split_body` 的 behind/front 约定、封闭曲面按内/外交/差、开放工具必须贯穿）；Brepkit `crates/operations/src/split.rs`（平面须严格位于包围盒内、覆盖盒 `Intersect`/`Cut`、空结果归为未切分）；Cadrs `crates/cadrs_core/src/section.rs`（剖切体布尔交/差的旁证）；并复用仓库 `builder::boolean_with_builder`、`ocad_topoalgo::classify_point` 与 `solid_volume`。
  - 实现：平面先对边界与解析面内域采样（球/环面/圆柱/圆锥采样参数网格以覆盖内部极值）建立局部坐标范围，严格两侧有料才继续；在正侧构造覆盖盒，`Common` 得到 Front、`Cut` 得到 Behind，切面由盒面布尔结果保留为工具平面；平面面按带符号面外法向映射到同一平面路径；平面片体额外校验自由边界点不落在实体内（Inside → `ToolDoesNotDivide`，OnBoundary 沿用参考允许）；封闭 Face/Sheet 通过选中面边使用闭合性判断，复用已有实体或复制选中面成工具实体，`Cut` 为 Front（封闭面法向外部）、`Common` 为 Behind（内部），支持腔体/void 结果。所有结果强制闭合流形边使用、正体积与两侧体积和等于输入体积校验，失败返回类型化 `SliceError` 且不修改输入。
  - 非平面开放面/片体：按 Workpiece `halves_by` 思路校验自由边界点在输入实体外（`classify_point` Inside 拒绝），按面参数域采样（Cylinder/Cone 用边界投影 UV 范围、Sphere/Torus/Spline/Revolution/Offset 用参数界）求统一平均法向 `front`（共享边两侧使用方向必须相反，否则拒绝）；沿 `front` 平移选中面副本并按每个自由边生成 `ExtrusionSurface` 直纹侧壁（线边界经 `as_plane` 解析化简、圆边界在平面内扫掠时化简为同平面、圆边界沿法向时化简为圆柱，其余保留 Extrusion），共享顶点/边拓扑并投影 pcurve 组成闭合工具块；校验工具块闭合/正体积后以 `Common` 得 Front、`Cut` 得 Behind，仍走统一闭合流形/体积守恒校验与 `Keep` 选择。
  - 新增 8 项 `ocad-modeling` 单测：盒体平面双侧/`Keep::{Front,Behind,Both}`/切面朝向与未切中/相切/退化法向/开放输入拒绝；圆柱、球、圆锥水平切解析类型与闭式体积；盒/球/圆柱/圆锥斜切（闭合椭圆截面）解析保持与体积和；平面面/平面片体切片与片体边界落入实体的拒绝；封闭球面切去部分、体内封闭球留腔（每侧实体 void）及工具包围整个实体的拒绝；半圆柱非平面片体片切平移盒体（闭式积分体积对拍与体积和）；圆柱底盖开口与双盖开口管筒内外体积闭式。
  - 当前偏差/风险：非平面开放片体扫掠依赖平均法向与自由边界在实体外，强折叠/法向抵消的面组返回 `DegenerateTool`；工具必须在输入实体内有非空两侧且结果闭流形；陡斜且与圆锥端盖相交产生开放圆锥曲线弧的切割依赖布尔当前能力，本版测试覆盖闭合椭圆斜切；`SliceResult` 未新增 N-09 溯源字段；多实体/复杂 void 组合由 `NotSolid` 或布尔类型化错误拒绝；扫掠侧壁中一般曲线保留 `ExtrusionSurface`，布尔引擎不支持时返回类型化错误。
- **OS-G1 第一版已完成（解析凸体 Round 实体偏移）**：扩展 `crates/ocad-modeling/src/offset/{mod.rs,solid.rs}`，`OffsetJoin::Round` 接入 `offset_solid`/`offset_solid_with_records` 与单面 `offset_face`。
  - 参考依据（规则 6）：Cadrs `native/offset/round.rs` 的 `grown_filleted` 快路径（先取 Sharp 偏移体，对所有凸棱边以同一半径 `d` 倒圆，球/圆环仅光顺边直接返回 Sharp 偏移；凸/凹/光顺二面角判据与顶点球帽排除）；Springrep/Workpiece 的 Minkowski slab/tube/ball 语义与 Steiner 体积对照；复用仓库 `crate::blend::fillet`。
  - 实现：正向外偏移先构造 Sharp 实体，再按边两侧面在边中点处的有效外法向与环遍历切向计算凸/凹/光顺二面角（平面/圆柱/圆锥用几何质心/径向确定外法向，避免原语圆锥面 sense 与自然法向相反的陷阱）；仅对凸边调用 `blend::fillet(..., radius = distance)`，凹边跳过（Sharp 偏移已相交）、光顺边跳过；无凸边（球/圆环）直接返回 Sharp 偏移精确结果；结果做闭合流形/正体积校验，并按偏移面表面映射来源记录。apex 圆锥按 Cadrs `sweep_solid::grown_revolved` 的子午多边形外偏移+角点圆弧旋转思路解析构造四张解析面：底盖平面（沿轴外移 d）、底缘圆环面带（tube 半径 d）、偏移圆锥侧面带与顶点球面帽（半径 d，球心为原顶点），环缝/锥缝/圆边拓扑闭合校验，并生成 `OffsetFace`/`RoundEdge`/`ApexCap` 来源记录。负距离 Round 按 Minkowski 侵蚀/内平行体语义处理：无凹棱、无 void 的解析凸体（盒/圆柱/圆锥/球/圆环等）直接走 Sharp 向内偏移（凸体面偏移交即内平行体）；检测到凹棱或 void 时返回类型化 `UnsupportedGeometry`；单面 `offset_face` 接受 `Round` 选项（无共享棱边时与 Sharp 相同）。
  - 新增/扩展 `ocad-modeling` 单测（并入 `solid_tests`）：盒体/圆柱 Round 正负向体积（正向对 Steiner 闭式，负向对 `(a−2d)(b−2d)(c−2d)` 与 `π(R−d)²(H−2d)`） `V + S d + π(a+b+c)d² + 4/3πd³`、圆柱 Round 体积对闭式 `V + S d + π(H+πR)d² + 4/3πd³`；球/圆环 Round 与 Sharp 解析类型/体积一致；圆锥台 Round 体积严格介于原体与 Sharp 偏移之间且保持 Cone 面；apex 圆锥 Round 体积对 Steiner 闭式 `V + S d + [πH + πR(π/2+α)]d² + 4/3πd³`，并验证 Plane/Torus/Cone/Sphere 四类解析面齐全；单面 Round 行为断言。
  - 当前偏差/风险：`Round` 负向仅覆盖无凹棱的解析凸体（凹棱/void 类型化拒绝）；shell/thicken 的 Round 连接、带 void 实体的正向 Round、非解析曲面/一般凹棱组合、圆角面完整 `RoundEdge/RoundVertex` 溯源（当前 apex 圆锥已生成基础记录，blend 路径新圆角面尚未逐面记录）尚未实现；圆角几何依赖 `blend::fillet` 的解析边/顶点能力，超出其支持范围时返回类型化错误。
- **OS-E 局部过渡已完成（圆角网络小于壁厚的 Spine 跨接，第一版）**：在 `crates/ocad-modeling/src/offset/solid.rs` 为抽壳增加圆角网络塌陷回退路径。
  - 参考依据（规则 6）：沿用调研的 Geop `lib/geop-lib-shell/src/shell.rs`（内壳直接重建、塌陷圆角面收缩并跨接为相邻面交线）与 Cadrs `native/offset/round.rs`/`sharp.rs`（抽壳内腔 `cavity_of_supports`/`cavity_by_regions` 与解析偏移优先）思路；结合本仓库 `blend::fillet` 生成的全圆角盒体形状特征。
  - 实现：`inward_rounding_collapses` 在向内位移时通过 `plan_face` 检测非平面圆角面是否出现 `Inverted`/`Collapsed`/`Folded`；`rounding_edges_are_smooth` 校验非平面面之间及与平面面的共享边均二面角光顺（圆角网络）；命中时 `planar_envelope_inner_tool` 仅保留输入平面面，按各面向内位移后的有向半空间交（`clip_halfspace_behind` 用局部覆盖盒布尔 `Cut` 逐面裁剪）构造锐内腔；开口平面按扩展距离向外移动后仍保留 Behind 侧；生成的内腔工具走既有闭合/正体积校验并作为 `shell` 的 void/开口裁剪工具，从而丢弃塌陷圆角面、由相邻平面自然跨接成锐内角。
  - 新增 1 项 `ocad-modeling` 单测：10×10×10 盒体全边圆角半径 2、向内抽壳厚度 3 → 结果体积等于原圆角体体积减去 4³，且唯一内腔壳的面全部为平面（锐内角），闭合流形/体积守恒校验通过。
  - 同一回退已接入 `offset_solid` 向内偏移：当 `distance < -tol`、无 void 且非平面圆角面出现 `Inverted`/`Collapsed`/`Folded` 时，`offset_solid_planar_envelope` 生成平面半空间交的锐内角实体，并按偏移平面与源平面匹配生成 `OffsetFace` 来源记录（10³ 圆角半径 2 盒体向内偏移 3 → 4³ 平面盒体、无 void、6 条记录）。
  - 当前偏差/风险：仅覆盖凸体“平面面 + 光顺圆角网络”解析局部特征，通用非凸 Spine 面、自由曲面塌陷与完整 S3/S4 排列/绕数尚未实现。
- **OS-E void 实体偏移已完成（第一版）**：扩展 `offset_solid`/`offset_solid_with_records` 与实体包裹逻辑支持带 void 壳的闭合实体。
  - 参考依据（规则 6）：SolidCore S1/S3 对闭壳的外壳与 void 壳全部面按材料外法向逐面偏移并保留壳角色；Geop `lib/geop-lib-shell/src/shell.rs` 逐壳/void 重建的思路。
  - 实现：`offset_solid_with_records` 通过 `solid_all_faces` 收集外壳与全部 void 壳面并统一规划；有 void 时跳过直接回转体特化，走现有通用/平面 Sharp builder。`wrap_sheet_as_solid` 支持多壳：由源实体外壳首个面对应的输出面定位外壳，其余壳作为 void 壳写入 `add_solid_with_voids`；无提示时退回按壳有符号体积选择唯一正外壳（多正壳报 `DisconnectedResult`）。void 面按材料外法向偏移：正距离使外壳扩张、void 收缩，负距离使外壳收缩、void 扩张；`Round` 遇带 void 实体返回类型化 `UnsupportedGeometry`。
  - 新增 1 项 `ocad-modeling` 单测：10³ 盒体抽壳成 2 厚壳体（void 6³）后 `offset_solid ±0.5`：正偏体积 `11³−5³=1206`，负偏体积 `9³−7³=386`，结果均保持 1 solid + 1 void 且闭合/正体积校验通过。
  - 当前偏差/风险：`shell`/`thicken` 对带 void 输入仍返回类型化 `UnsupportedGeometry`；复杂多 void、非平面 void 壳与整体 S3/S4 绕数裁剪仍待 OS-E 主切片。
- **OS-G1 shell Round 第一版（闭腔）**：`shell` 接入 `OffsetJoin::Round`：对无开口、无逐面覆盖的闭合腔，向外以 `offset_solid(+t, Round)` 生成圆角外壳并用原实体作 void 壳组合；向内以 `offset_solid(-t, Round)` 生成侵蚀内腔（凸体与 Sharp 内平行体一致）再与原实体组合，结果均校验体积与闭合流形。盒体闭合腔向内/向外与圆柱闭合腔向内/向外体积对 Steiner/内平行体闭式；开口或逐面厚度的 Round 抽壳返回类型化 `UnsupportedGeometry`。同时 `validate_closed_result` 将非退化边使用次数/方向错误与退化边过度复用归为 `OffsetError::WallsTouch { face, edge }`，供 shell/offset 结果统一诊断。
  - 当前偏差/风险：`thicken` 的 Round 连接、开口 shell 的 Round 连接、带 void / 凹棱 Round 仍未实现；Rounded shell 的当前实现依赖 `offset_solid` 对输入体是否凸/解析可处理的判定，非解析曲面输入按类型化错误返回。
- **OS-G1 开口 shell Round 与单面 thicken Round**：`shell` 的开口 Round 支持向内（无凹棱时与 Sharp 内腔一致，直接走 Sharp 开口路径；存在凹棱返回类型化 `UnsupportedGeometry`）与向外（先构造 Sharp 开口壳——同轴圆柱走解析直建，其余走布尔开口；再仅对不落在任何开口平面上的壳外凸棱以壁厚为半径调用 `blend::fillet`，避开在圆角顶盖/切向接缝上的布尔裁剪）。盒体/圆柱单盖开口向内、向外 Round 体积与闭式对拍（向外盒体 `23 + 41π/24`，圆柱按 grown 圆柱减去开口平面以上球帽/圆环扇区再减原体）。单面 `thicken`（无片内折痕）接受 `OffsetJoin::Round`，几何与 Sharp 一致并断言体积相等；多面 `thicken` 仍返回类型化 `UnsupportedGeometry`。
  - 当前偏差/风险：开口 Round 假设开口面为平面（非平面开口面返回类型化 `UnsupportedGeometry`），向外只筛选开口平面上的凸棱避免圆角开口边缘；`thicken` 的 Round 目前仅在无内部折痕的单面片体上与 Sharp 等价，多面折痕的管/斜接尚未实现；带 void / 一般凹棱 Round 仍未覆盖。
- **OS-G1 Round 逐面来源记录补全**：`offset_solid_with_records` 的 blend 路径按几何载体（平面/圆柱/圆锥/球/圆环参数）匹配保留面与源 Sharp 记录，容忍圆角重建改变平面局部标架；圆角边面由两侧保留面的源共享边定位并写入 `RoundEdge { edge }`，顶点球帽/圆角面由相邻边圆角面的源边端点交集定位并写入 `RoundVertex { vertex }`，所有记录输出确定性顺序、有效源面与结果面索引。盒体 Round 结果 26 面记录齐全（6 `OffsetFace` + 12 `RoundEdge` + 8 `RoundVertex`），圆柱/圆锥台各 5 面（3 `OffsetFace` + 2 `RoundEdge`）。
  - 当前偏差/风险：无法由邻接唯一归类的非解析 blend 面目前不产出来源记录（仍保持几何结果）；多面厚化与带 void Round 的圆角来源待后续切片。
- **O-503 平面连通多面片体加厚（Sharp/Round 折痕）**：`thicken`/`OffsetSpec::Thicken` 支持多个选定平面面片（片体输入）加厚。逐面构造两侧片（`thicken_single_face`）并按选中面邻接图连通顺序做布尔并集；共享直棱折痕按参考 `crease_fills` 规则判断每侧板料“背离/朝向”：背离时 Sharp 在横截面构造四点斜接四边形棱柱、Round 构造绕折痕轴的解析圆柱扇区（圆环柱面 + 两径向平面 + 两端扇面，不用布尔裁圆柱），朝向时板料重叠由并集裁剪；同一折痕两侧片共用开口/自由边仍由单面侧壁封闭。校验选中面均为平面、折痕为直线、共享边两侧朝向相反；同一侧厚度区间、多面实体、曲面/非平面折痕与不连通面组返回类型化 `UnsupportedGeometry`。圆角扇区与板料在切向光滑接触处高层布尔会报 `DegenerateContact`，此处回退 SplitEngine 布尔融合（记录为实现偏差）。
  - 新增 2 项单测：L 形两平面片体（正交折痕）Along/Against/Both 的 Sharp 与 Round 闭式体积（`2t−t²`、`2t+t²`、`2t+πt²/4`、`2t`、`2t−(1−π/4)t²/4`）与 `OffsetSpec::Thicken {d1=-0.25,d2=0.25}` 体积 1.0；共面分片两平面片体 Along 体积 `2t=1`、单个实体。
  - 当前偏差/风险：非平面多面片体（如平面+圆柱折痕）、曲棱折痕/圆柱面折痕填充、≥3 面交汇顶点的球面补片、不连通/同侧区间与实体多面加厚尚未支持；当前补片面不写入 N-09 来源记录。
- **O-503 闭合片体加厚为空心实体**：多面片体加厚识别选中面全部边均由两侧选中面反向前向使用时为闭合片体（要求整张单壳片体），先经 `wrap_sheet_as_solid` 将有界面片体包成实体，再按厚度区间构造外侧偏移 `offset_solid(+d2, join)` 与内侧侵蚀 `offset_solid(d1, join)`，用 `combine_solid_with_void` 生成带 void 空腔的壁实体；`Along` 为 grown 外壳减原实体、`Against` 为原实体减内缩空腔、`Both` 为双向外偏移与向内侵蚀之间的壳层；厚度过大/内腔消失映射为 `NoCavity`。盒体闭合 6 面片体 Sharp/Round × Along/Against/Both 体积闭式验证（1 solid + 1 void）。
  - 当前偏差/风险：闭合片体路径假设片体朝向给出正实体体积并仅支持单壳整片体；多壳闭合片体、面朝向自反的闭合片体、Round 闭合片体依赖 `offset_solid` 对凹棱/非解析体的支持，未覆盖部分类型化返回；闭合片体加厚结果来源记录待接入。
- **参考测试迁移（OCCT DRAW / TKOffset GTests）与圆锥开放壳解析路径**：调研完整 OCCT 源码树 `/Users/alex/works/OCCT` 与 `temp/rocct` 的已翻译 gtest，筛出可直接迁移的黄金用例并固化：
  - `tests/offset/shape_type_i`：圆柱/圆锥台/apex 圆锥/球/圆环/盒体 Sharp 正负偏移体积（`1922.65/653.451`、`5204.02/2462.04`、`690.208/107.757`、`17157.3/11494`、`14212.2/6316.55`、`1728/512`）全部匹配（新增 `reference_draw_primitive_offset_volumes`）。
  - `tests/offset/faces_type_i`：圆柱单/双盖开放向内/向外体积（`631.46/474.38/518.363/424.115`）与圆锥台单/双盖开放体积（`1147.83/957.403/1038.24/904.725`）匹配（新增 `reference_thick_solid_baselines`）。
  - `TKOffset/GTests`（rocct `tkoffset_gtests.rs` 转译）：`HollowBox/HollowBoxVolume`（20³ 盒去一面向内 1 → 1844）与 `MakeThickSolidBySimple/ThickSolidLargerVolume`（10³ 盒单面加厚 2 → 200）匹配并纳入同一测试。
  - 实现补强：新增同轴圆锥台解析开放壳 `try_open_cone_shell`（`shell_offset_surface` 用 `revolved_face_plan` 修正圆锥原语自然法向与材料外法向相反的问题；由两截面圆重建解析 `Cone` 外/内壁、解析圆环 rim、封闭端底/floor 或双开端两端 rim，并投影 pcurve）；接入 `shell_operation` 向外/向内与 Round 开口路径，替代失败的通用布尔裁剪。Box/cylinder reference 之外，该实现同时覆盖单盖底/顶与双盖开放。
  - 仍有大量 DRAW 用例依赖 `restore`/外部数据文件、局部角度 primitive（`pcone ... 90/270`、`psphere` 局部纬度、`ptorus` 局部角）或手工 `revol/wire/mkplane` 构造，或属于 `with_intersect`/`shape_type_i_c(_multi)`/`simple`/`comp` 等需完整 S3/S4 与历史/命令层能力，暂未纳入。
- **局部角度楔形 Sharp 偏移（第二批参考测试迁移）**：新增 `reference_partial_angle_sector_offsets`，迁移 DRAW `shape_type_i` F1–F5：部分圆柱 90°/270°（`494.623/45.204/230.266`）与部分圆锥台 90°（`1070.66/191.044`）体积通过。实现将 `PartialCylinderLayout` 扩展为 `PartialRevolvedLayout`/`detect_partial_revolved_layout` 与 `build_partial_revolved_offset`：支持“单一回转壁面（圆柱/圆锥，二者均解析保持）+ 两垂直轴平面帽 + 两径向平面侧壁”的 5 面闭合体；径向/帽平面偏移按 `body.face_outward_normal` 取向（否则 270° 非凸扇形的顶点质心落在实体外，会反转侧壁偏移）；轴心顶点由三个偏移平面求交，壁面顶点由偏移壁面与偏移帽平面的交圆与偏移侧平面的交线求交；圆弧边按源圆弧标架在偏移圆上重建，圆锥扇形的壁面-侧壁母线边用 `ocad_geomalgo::intersect_analytic` 的平面-圆锥精确二次曲线（双曲线）并规范参数方向后写入 Hyperbola 边；全部边保留投影 pcurve 与 `OffsetFace` 记录。局部球/环面楔形（含 `R1=R2` spindle 载体的受限域偏移）和手工 revolve/pipe/wedge 仍未迁移。
- **DRAW offset 命令面与剩余命令迁移（OS-G2 第一版）**：完成 `ocad-draw` 侧参考状态机与 offset 语料剩余真实命令。
  - 修改/新增：`crates/ocad-draw/src/offset.rs` 实现 `offsetparameter`/`offsetload`/`offsetonface`/`offsetperform`/`offsetshape`/`offsetcompshape`/`thickshell`/`mkoffsetshape`/`offsetshapesimple`/`unifysamedom`（状态机、`Arc→Round`/`Intersection→Sharp`、bouchon faces→`shell`、逐面位移走 `offset_per_face_with_records`，并保留最近一次 offset 操作来源记录）；`history.rs` 实现 `setfillhistory`/`savehistory`/`modified`/`generated`/`isdeleted`，把 `OffsetSheetRecord` 的 `OffsetFace`/`StepWall`/`RoundEdge` 映射为参考的 face/edge/vertex 生成关系（无墙的等高相邻面边回退到参与偏移的相邻面，顶点按最近结果边定位），查询用几何采样匹配源子形状；`loft.rs` 实现 `thrusections`（两段及以上同边数线框的 B 样条放样：边采样插值、U/V 控制网插值、闭环朝向对齐、平面端盖与实体/壳包装）；`surfaces.rs` 增加 `beziersurf`/`bsplinesurf`/`upbsplinesurf`/`vpbsplinesurf`/`uvpbsplinesurf`；`shapes.rs` 增加 `settolerance`（顶点/边/面/线类型筛选与 `=`/`<`/`>`/区间限制）并修正 `face_body` 子形状提取只复制该面自身的顶点/边/loop/pcurve，修正 `explode` 对派生面子体的边/顶点只遍历该面可达子形状；`ocad-brep` 增加 `set_edge_tolerance`/`set_face_tolerance`；`ocad-modeling` 导出 `offset_per_face_with_records`，并在平面 Sharp 偏移的角点求解中对连续共线边界边用源顶点投影到公共偏移线（修复含共线轮廓点的平面实体 C5 历史流程的角点不可解）。
  - 历史参考（已弃用，见顶部说明）：DRAW 命令契约与错误语义当时取自 `rcad-pro/rocct/libs/rocct-draw/src/{history,sweep,surface_build,shape_utils,offset}.rs` 及 OCCT `BRepTest_FeatureCommands.cxx`/`BRepTest_HistoryCommands.cxx`/`BRepTest_SweepCommands.cxx`/`SWDRAW_ShapeFix.cxx`；历史关系语义对齐 `BRepTools_History`（输入子形状→结果 Generated/Modified/Removed 映射）。
  - 验证（本片）：`cargo test -p ocad-draw --lib` 258 passed, 0 failed（新增 5 项：beziersurf 极点网、settolerance 多层限制、offset 历史 face/edge/vertex 映射、thrusections 实体/壳）；`cargo test -p ocad-modeling --lib` 128 passed；`cargo test -p ocad-brep --lib` 11 passed；`cargo clippy -p ocad-draw -p ocad-brep -p ocad-modeling --all-targets -- -D warnings -A missing_docs` 与 `cargo fmt --all -- --check` 通过；真实 DRAW 探针 `offset/shape_type_i_c_multi/C4` 全部 `checkprops -equal` 与历史 `checknbshapes` 通过；`thrusections` 在 `bugs/bug26030` 两个 restored 线框上生成 6 面有效实体（`checkshape` 通过、面积 1056.2）；`faces_type_i/N1/N2` 的 `beziersurf→mkface→prism` 段通过，但后续 shell 在 1e-7 容差下触发 B 样条偏移工作网 `refinement budget exhausted`（建模能力缺口而非命令缺口）；`shape_type_i_c_multi/C5` 因相邻共面面不同偏移在轮廓共线点处产生平面 Sharp 偏移拓扑/角点未解仍报 `UnresolvedVertex`（建模缺口待后续切片）；`modified` 目前对 offset 操作为空表（参考在 `BRepTools_History` 构造后也归入 Generated）；`cargo xtask ci` 的 clippy 步被并行会话未提交的 `crates/ocad-topoalgo/src/bounds.rs:164` `needless_borrow` 阻塞（未触碰该文件），本片相关 crate 的 `clippy --all-targets` 已单独通过。
- **样条偏移工作网预算耗尽 → 精确载体降级（OS-B/OS-D 补强）**：修复样条面偏移在紧容差下因工作网无法在预算内认证而整体拒绝的问题。
  - 问题与参考（规则 6）：`plan_face` 本已把样条面偏移表达为精确的合成载体（`Surface::Offset`，P=B+d·N 定义，不引入逼近误差），但 `offset_bspline` 工作网在 `NotCertified`（refinement budget exhausted/stalled）时使整个操作失败。OCCT `Geom_OffsetSurface` 与 SolidCore SMLib 均保留偏移合成为定义载体、把逼近推迟到下游（布尔/求交）需要 B 样条时；本设计 §8 亦约定“认证关闭时记录实测误差并标 Uncertified，不伪装精确”。几何上规则性（fold/collapse）在拟合前已检查通过，预算耗尽不是几何失败而是元数据缺口，因此按参考降级而非拒绝。
  - 实现：`ocad-geomalgo` 的 `OffsetNetError::NotCertified` 增加 `measured: Option<f64>`（最后一次完成拟合+扫描轮次的实测误差；span 预算与证书结构失败为 `None`）；`ocad-modeling` 的 `plan_face` 对非 `certify` 调用在预算耗尽且携带实测界时返回精确合成载体计划（`OffsetAccuracy::Uncertified` + `bound=measured`，面容差取 `max(源容差, bound)`）；`certify=true` 仍返回 `NotCertified`。
  - 新增测试：geomalgo 预算耗尽测试断言携带实测界且大于容差；modeling 新增语料 ruled Bezier 补片夹具（`beziersurf 3 2` 极点网，u 二次/v 一次）：+1@1e-7 偏移成功、记录 `Uncertified`、`bound>1e-7`、载体为 `Surface::Offset`、pcurve 一致、输入不变；`certify=true` 同输入仍拒绝 `NotCertified`。
  - 验证（本片）：`cargo test -p ocad-modeling --lib` 130 passed；`cargo test -p ocad-geomalgo --lib` 110 passed；`cargo clippy -p ocad-geomalgo -p ocad-modeling --all-targets -- -D warnings -A missing_docs` 与 `cargo fmt --all -- --check` 通过。
  - 探针新发现的后续缺口（已记录）：`faces_type_i/N1/N2` 的偏移阶段现已通过，shell 阶段在开口工具构造处报 `NoCavity`——`surface_to_uv` 目前仅支持可解析规范化的偏移载体（样条基底偏移返回 `Unsupported`），布尔/工具构造对偏移载体的投影与求交是下一片；`bugs/bug26030` 放样实体整体偏移在样条侧面与平面帽混合顶点处报 `UnresolvedVertex`（通用顶点网络，属 OS-E S3/S4 前置）；`shape_type_i_c_multi/C5` 相邻共面不同偏移在共线轮廓点处同属该顶点网络缺口。
- **曲面基面放样、偏移载体投影与扫掠载体偏移（O-502/O-503 链路补强）**：打通 `beziersurf→mkface→prism→offset` 链的前置阶段（N1/N2 的剩余阻塞收敛到 OS-E 混合载体顶点网络）。
  - `ocad-draw` `prism`：自然约束面（无 loop 的 `mkface` 自然面）放样不再静默生成"只有两个帽面"的伪实体——用样条极点塌缩 iso 合成参数边界（顶点/边/loop），四壁以 `Extrusion` 载体扫掠；曲线基面没有单一平面法向，帽面/壁面朝向统一走"基面自然法向 + 扫掠方向"的平面分支机制（`base_outward` 由自然法向提供），并以 `faces_type_i/N1` 参考体积 **3340** 钉死（新增单测）；`reverse_shell_orientations` 补齐 solid 包装的搬运（此前会丢失 solid 使体积测成 0）。
  - `ocad-topoalgo` `domain`：`surface_to_uv`/`uv_to_surface_point` 对不可解析规范化的偏移载体（样条基底）不再直接 `Unsupported`——先试 canonical（解析基底路径不变），否则用通用 Gauss-Newton 足点投影（与 measure 的边界积分投影同型，含粗扫描找盆地）；`uv_to_surface_point` 对非 canonical 载体直接按载体自身参数化求值（pcurve 所在参数系）。`measure` 的私有投影器上移为共享 `project_surface_uv`，并补 `From<DomainError>`。
  - `ocad-modeling` `plan_face`：新增扫掠载体（`Extrusion`）偏移计划——偏移保持精确合成载体定义（`OffsetAccuracy::Exact`），折叠门按母线曲率半径的确定性采样估计（`swept_min_curvature_radius`）；面自然法向求值补 `Offset`/`Extrusion` 臂。平面 Sharp 偏移中相邻偏移轨线交叉（边长塌缩）由 `InvalidResult` 改判为 `WallsTouch`（结构化"壁相碰"），shell 工具错误映射把 `WallsTouch` 归入 `NoCavity` 语义，同时不再把通用构造失败 `InvalidResult` 静默伪装成"无空腔"。
  - 参考（规则 6）：OCCT 对 `Geom_OffsetSurface` 组合载体的投影/求值即定义求值；`BRepPrimAPI_MakePrism` 对非平面面基的扫掠会构造 `Geom_SurfaceOfLinearExtrusion` 壁面；SolidCore 同样以载体定义偏移、把逼近留给下游。`WallsTouch` 语义对应参考的 walls-touch/ crossed-rails 诊断。
  - 验证（本片）：`cargo test -p ocad-draw --lib` 259 passed（新增曲线基面放样体积钉）；`cargo test -p ocad-modeling --lib` 130 passed；`cargo test -p ocad-topoalgo --lib` 101 passed（新增偏移载体投影测试：样条基底足点往返 + 解析基底 canonical 路由回归）；`cargo test -p ocad-geomalgo --lib` 110 passed；`cargo clippy -p ocad-draw --lib --tests`、`-p ocad-modeling/-p ocad-topoalgo/-p ocad-brep/-p ocad-geomalgo --all-targets`（`-D warnings -A missing_docs`）与 `cargo fmt --all -- --check` 通过；`cargo xtask ci` 的 clippy 步仍被并行会话 `crates/ocad-step/src/where_eval.rs` 的类型错误阻塞（未触碰该文件）。
  - 补充（同片收尾）：`plan_face` 增加 `Revolution` 扫掠载体臂（精确合成载体，折叠门按母线曲率采样估计，`RevolutionSurface` 母线曲率与拉伸母线曲率共用 `swept_profile_radius`）；面自然法向匹配已覆盖全部载体类别。新增单测：圆弧母线旋转面 +0.2 保持精确载体（`Exact`/bound 0），+1.0（= 母线半径）触发 `Folded{max_safe≈1.0}`；`max_safe_offset` 对扫掠载体（Extrusion/Revolution）改答采样母线曲率半径（同一折叠门估计），不再无界。
  - 探针终态：`faces_type_i/N1` 源实体体积 **3340**（与参考一致）；`offsetperform ±1` 推进到混合载体顶点网络（2 个 `Extrusion` 壁 + 样条帽面交汇顶点）报 `UnresolvedVertex`——这是 OS-E 通用顶点网络切片的精确入口；`with_intersect`/`C5` 同族。
- **OS-E 混合载体顶点/边网络第一版（Newton 斜接机制）**：通用片体建造器的顶点与边解析从"逐面点+法向提案一致性"升级为参考的影像网络。
  - 实现（`crates/ocad-modeling/src/offset/mod.rs`）：`solve_mitre_point` 在打包未知量 `(x, uv_1..uv_k)` 上解方 Newton 系统——每个入射偏移载体一条残差 `x = S_i'(uv_i)`（组合载体自带偏移距离），三面角 9×9 直接方，两面共享源边 7×7 加母线平面约束 `(x-q)·t=0`；数值 Jacobian + 阻尼回退线搜索（全步长可跨夹紧载体域振荡），uv 每步夹紧进各载体自身域；`build_mitre_edge` 沿源边 17 采样连续化求解，同时拟合 3D 影像曲线与每载体 uv pcurve（残差为零 ⇒ pcurve 精确）。`build_generic_sheet` 顶点分歧时走角点 Newton，边影像分歧时（两载体）走斜接边并优先挂 Newton uv pcurve。
  - `crates/ocad-topoalgo/src/domain.rs`：`Offset(Extrusion)` 载体投影降为精确 1D 母线投影（偏移位移⊥走行方向 ⇒ 查询点垂分量对偏移母线曲线求参，走行参数原样 ride along），含 65 采样 + 局部黄金细分与残差门；无调用方 seed 时从拉伸体自身导出确定性中点母线 seed；`Offset(Spline)` 走通用 Gauss-Newton（有限域）。新增 1 项投影单测（样条基底拉伸偏移载体无 seed 往返）。
  - 参考（规则 6）：OCCT `BRepOffset_MakeOffset` 的 `myInitOffsetEdge`/`myInitOffsetVertex` 影像链与斜接（intersection join）顶点=邻接偏移面交线求交；SolidCore 顶点网络同型；extrusion 偏移的维数消减与 `BRepOffset_Tool` 的 profile-plane 处理同思路。
  - 验证（本片）：`cargo test -p ocad-modeling --lib` 136 passed、`-p ocad-topoalgo --lib` 102 passed、`-p ocad-draw --lib` 259 passed；`cargo clippy -p ocad-modeling --lib --tests -- -D warnings -A missing_docs` 与 `cargo fmt --all -- --check` 通过。
  - 精确剩余阻塞（已定位到方程层）：N1 三面角 Newton 起点残差 1.546 不收敛——斜接角点落在源面参数域**之外**（偏移面在原边界外仍需求值），当前 `BSplineSurface` 求值在 knot 域外被夹断。参考对应行为：OCCT/SolidCore 偏移面在裁剪边界外按定义延拓求值（表面延拓）。下一步：偏移组合载体按定义在 knot 域外延拓求值（Bezier/B 样条 de Boor 自然外推），或按参考重建延拓面；这是顶点网络收敛的最后一块。
  - 本片已落地延拓求值第一版：`ocad-geom` 新增 `BSplineCurve::point_and_derivative_extended` 与 `BSplineSurface::point_and_derivatives_extended`（夹紧端 span 的 de Boor 求值即端多项式精确延拓，跳过域检查与周期回绕）；`ocad-brep` 新增 `Surface::point_and_derivatives_extended`（Spline/Offset/Extrusion 走延拓，解析类回退原求值；Offset 的法向 = 延拓基底 du×dv 归一后沿距离平移）；mitre Newton 残差走延拓求值并把 uv 夹紧带放宽为各有限轴 ±25% 跨度。角点 Newton 仍在调试（残差不再卡在域检查，收敛路径尚未贯通），机制/延拓/投影/夹紧/阻尼全部就位，下一片完成收敛调试即可打通 N1/N2。
- **OS-E 顶点解析：OCCT Inter3d/Inter2d 端口规划（2026-12-22）**：前期自设计的 9×9 Newton 斜接系统已删除（规则 6 违规——自设计而非从参考搬来）。正确入口是 OCCT `BRepOffset_Tool::Inter3d`/`Inter2d` 的排列求交路线。
  - 参考算法形状（OCCT `BRepOffset_Tool::Inter3d` L2876+）：对所有偏移面做两两求交（SSI），交线存入 `BRepAlgo_AsDes` 影像表；`Inter2d` 从交线网络中提取顶点（交线-交线求交）。同方向拉伸面对简化为母线曲线在垂直平面上的 2D 交。
  - 本仓已有能力：`intersect_analytic`（解析面间精确求交，`surface_surface.rs`）；`canonical_offset`（载体→解析面归约，domain.rs）；`surface_to_uv`/`point_and_derivatives_extended`（偏移载体投影与延拓求值，本轮新增）；SplitEngine 布尔（面面求交基础设施）。
  - 分步端口计划：
    1. 同方向 Extrusion 载体对：母线曲线垂直平面投影 → 2D 曲线-曲线求交 → 斜接边 = 过交点平行 dir 的直线。N1 的 wall u0-iso（线性基底）归约为解析 Plane，可与 `intersect_analytic` 交叉；wall v0-iso（二次基底）需 2D profile-curve 求交。
    2. Extrusion ∩ Offset(Spline)：Plane（或柱面）∩ 一般偏移载体 → Newton 投影求交（复用 `surface_to_uv` + `point_and_derivatives_extended`）。
    3. 顶点：从交线网络中提取（OCCT `Inter2d` 的交线-交线求交）。
    4. 接入 `build_generic_sheet`：替换 UnresolvedVertex/UnsupportedGeometry 为求交结果。
  - 插入位置（上方新增段后）。
- **OS-E 交集连接第一臂（同向扫掠壁的母线平面斜接，2026-12-22）**：端口计划第 1+4 步落地——同方向 Extrusion 载体对的顶点与斜接边解析接入 `build_generic_sheet`。
  - 参考机制（规则 6/7 溯源记录于本条，代码内仅称"the reference"）：`BRepOffset_Inter3d::ConnexIntByInt`（相邻面经共享凸/凹边配对，先 `BRepOffset_Tool::CheckBounds`+`EnLargeFace` 把偏移面延拓放大再求交）；`BRepOffset_Tool::Inter3D`（平面-平面直接求交，其余走 pave filler 的面面求交）；`BRepOffset_Tool::CheckIntersFF`（多条交线时按连通块取**距源边中点最近**者）。母线平面臂是同一机制的扫掠降维：截面 ⊥ dir、位移 ⊥ dir（采样门控）时，两偏移壁的交 = 母线平面内两偏移截面曲线的交，斜接边 = 过交点平行 dir 的直纹线；"最近交"判据 = CheckIntersFF 最近连通块的 2D 类比。
  - 实现（`crates/ocad-modeling/src/offset/mod.rs`）：`ExtrusionWall`/`WallProfile`（截面曲线走 `Curve3::point_and_derivative_extended` 延拓求值，窗口 ±25% 跨度，数值 d1 供 extrema 精化）+ `solve_parallel_extrusion_mitre`（`ocad-geomalgo::extrema::curve_curve` 的 Generic×Generic 求交，取距源点最近、距离门 256×linear）；顶点位 `resolve_corner_by_extrusion_pair` 替换 UnresolvedVertex 臂（非同向对保持 typed rejection），边位 `resolve_ruling_by_extrusion_pair` 在 mapped_images_agree 之前接管直纹源边（3D 影像 = 斜接截面点沿源边参数化扫掠的 Line，逐壁 pcurve 用 `translate_curve2_any` 平移到交点 iso，附 `mitre_pcurves` 影像表）；`ocad-brep` 新增 `Curve3::point_and_derivative_extended` 与 `ExtrusionSurface` 基底延拓回退（斜接 uv 落在源裁剪域外时面求值仍闭合——与参考"偏移/扫掠面按延拓求值基底"一致）。
  - 验证（本片）：`cargo test -p ocad-modeling --lib offset`（45 passed，含本片 4 项新测）与 `cargo test -p ocad-brep --lib`（12 passed）。新测：函数级 `parallel_extrusion_sections_cross_at_the_corner`（两正交线截面在延拓窗口内交于闭式斜接点 (-0.1,-0.1,0)，参数 (-0.1, 1.1)）与 `line_and_offset_bezier_sections_cross_past_the_domain`（线×偏移 Bezier 截面在双壁自然域外交于 (2.0203, -0.1, 0)，参数 (2.0203, -0.0130)）；端到端 `sharp_offset_of_extrusion_walls_mitres_the_rulings`（单位方管四壁 Sharp 偏移 0.1：8 顶点全落闭式斜接格点、4 面 12 边、总面积 4.8 闭式、pcurve-边-载体一致）；端到端 `sharp_offset_of_bezier_roof_mitres_past_the_natural_domain`（线-Bezier-线混合壁屋面：斜接点落在 Bezier 壁自然域外仍收敛、逐顶点载体归属计数（斜接角点骑 2 壁、自由边角点骑 1 壁）、pcurve 一致）。夹具为壁面附加 pcurve（真实 STEP/DRAW 体都携带；无 pcurve 的裸体对样条基底扫掠面尚无通用投影——已知缺口，属端口计划第 2 步的 Newton 投影）。
- **OS-E 交集连接第二臂（帽面网络：斜接直纹∩帽面顶点 + 壁帽交线，2026-12-22）**：端口计划第 2+3 步的平面帽臂落地——带帽棱柱的顶点与壁帽边解析接入 `build_generic_sheet`。
  - 参考机制（规则 6/7，代码内仅称"the reference"）：顶点提取对应 `BRepOffset_Inter2d::Compute`（在帽面上对新交线的 pcurve 两两求 2D 交生成顶点）；壁帽交线对应 `Inter3D` 的放大面求交。母线平面降维使两臂共用同一方程：角点 = 斜接直纹 ∩ 帽面载体（解析臂 `extrema::curve_surface` 的 Line×Plane 闭式），壁帽边 = 壁截面点沿壁自身直纹逐点提升到帽面（同一 Line×Plane 提升闭口），边端点与顶点一致由构造获得——这是参考 Inter2d 交线网络一致性的降维等价。
  - 实现（`crates/ocad-modeling/src/offset/mod.rs`）：`OffsetCap`（平面帽载体 = plan 的规范 `Surface::Plane`）；`resolve_corner_mitre`（角点：同向壁对截面交 → 有帽面时直纹 Line ∩ 每个帽面载体、取距源点最近且距离≈0 者、多帽一致性门；无帽面保持源高度交点）；`resolve_wall_cap_edge`（壁帽边：`WallProfileSpan` 公共助手取端点参数（斜接参数或源参数），33 采样截面 → `lift` 闭口（直纹×帽面求交 + 直纹回程量 ride）→ 3D 曲线 + 壁 uv + 帽 uv 三样条拟合（帽 uv 由 `SurfaceCarrier::Plane::parameters_of` 闭式），中点偏差双载体门）；顶点环记录 `resolved_points`，三臂（直纹/壁帽/边界延拓）端点样本以角点权威解覆盖（点 + ride + uv），使 add_edge 端点校验精确通过。斜接直纹臂在有帽面时把边的参数区间延伸到解析顶点的高度（直纹高度沿参数线性，pcurve 的 v(t)=t 线性延伸精确）；`ocad-topoalgo` 测量器 `offset_face_integral` 在载体自然域不可用时改由环投影 uv 包盒定界（`loop_uv_bounds`，32 采样 + 1% pad），延拓求值由 ocad-brep 的基底延拓覆盖包盒外的斜接条带——闭合棱柱的 make_solid 体积门因此可测混合 Bezier 壁。
  - 验证（本片）：`cargo test -p ocad-modeling --lib offset`（47 passed，含本片 2 项新测）与 `cargo test -p ocad-topoalgo --lib`（102 passed）、`-p ocad-brep --lib`（12 passed）；相关 crate `cargo clippy --all-targets -- -D warnings -A missing_docs` 与 `rustfmt --check` 通过。新测：端到端 `sharp_offset_of_square_prism_solid_closes_with_caps`（闭合方管棱柱 Solid 偏移 0.1：闭式体积 1.2³、8 顶点全落闭式斜接格点 (±0.1, ±0.1, ∓0.1/1.1)、6 面、pcurve-边-载体一致）；端到端 `sharp_offset_of_bezier_prism_mitres_with_caps`（线-Bezier-线混合壁闭合棱柱：斜接点落在 Bezier 壁自然域外仍收敛、8 顶点精确落帽面平面 z=∓0.1/1.1 且逐顶点骑 ≥2 壁截面、体积有限正值、pcurve 一致）。测量器随片修复：偏移面体积分在自然域不可用时由环投影 uv 包盒定界（`loop_uv_bounds`）、integrand 走延拓求值、边界积分优先用面自带 pcurve 的 uv 影像（Newton 投影降为无 pcurve 时的回退）。
- **OS-E 样条帽投影（Offset(Spline) 的 uv 逆解，2026-12-22）**：`surface_to_uv` 的偏移载体臂解除自然域钳制——`project_surface_uv` 的 Newton/网格扫描全部切换 `point_and_derivatives_extended` 延拓求值（域内恒等），扫描包盒对有限轴按 ±25% 跨度延拓（斜接网络的 uv 触达在源裁剪域外，载体按自身延拓求值合法，参考同 `ShapeAnalysis_Surface::ValueOfUV` 的延拓容差行为）；Extrusion 偏移的 1D 母线降维臂同步延拓。新测 `offset_spline_projection_reaches_past_the_natural_domain`（Offset(Spline) 查询落在 u=−0.05 延拓条带内解析、足点回查 ≤1e-4）；`ocad-topoalgo` 103 passed。
- **验证**：`cargo test -p ocad-geom`（99 passed）、`cargo test -p ocad-brep`（11 passed）、`cargo test -p ocad-geomalgo`（104 passed，含 7 项 OS-B 新测）、`cargo test -p ocad-modeling` 中 `offset::`（38 passed，含 OS-D/OS-G1/OS-E 跨接、向内圆角偏移、void 偏移、圆柱/圆锥开放抽壳、闭合腔与开口 Round 抽壳/单面 thicken Round、Round 来源记录、多面片体折痕/闭合片体空心加厚与 OCCT DRAW/gtest 黄金体积（含局部角度楔形）新测）与 `slice::`（8 passed，含非平面片体扫掠）；相关 crate `cargo clippy --all-targets -- -D warnings -A missing_docs` 与 `rustfmt --check` 通过；`cargo xtask ci` 仍被并行会话 `crates/ocad-step/src/assembly_stream.rs` 等未格式化/`manual_contains` 阻塞，结果与细节见 `temp/offset-shell/handoff.md` 进度记录。
- **OS-E 延拓喷射与真偏移偏导（2026-12-23）**：`Surface::point_and_derivatives_extended` 的 Offset 臂修正——原实现返回基底偏导（缺偏移位移的法向旋转项 `d·∂N̂`），延拓条带附近该项与基底线性项相消导致求解器导数场失真；现按参考的偏移曲面导数闭式构造：基面喷射（含二阶偏导）+ shape operator 旋转项 → `ocad_geom::offset_first_derivatives`，点仍为基面点 + `d·N̂`。新增延拓喷射链：`offset_support::surface_jet_extended`（解析面闭式延拓；样条端多项式延拓 `spline_jet_extended`——去域检查的 `spline_jet`，跨度查找钳制使端多项式自然延拓；挤出臂走母线延拓 + `Curve3::second_derivative_extended`）、`BSplineCurve::point_derivatives_extended`（A3.3 基函数导数表，域外恒等延拓，数值对拍 1e-9）。规则 6 溯源：偏移偏导闭式即 `Geom_OffsetSurface::D1` 的形状算子构造（标准微分几何，Piegl & Tiller 偏移面导数同形）；曲线侧闭式此前已入库（`Curve3::Offset` D1/D2）。
- **OS-E 壁帽截面重构（删自建物，2026-12-23）**：删除两块自设计机制（规则 6 违规）：其一，cap 侧播种的 `solve_on_plane` 标量 Newton（斜率取自载体偏导、步进曾打错参数——v 十二次迭代不动的教训已随机制删除）；其二，"中点重解截面 + 双 pcurve 交叉验证 + 64×linear 误差门"（33/129 采样拟合偏差 1.47e-4 恒定、与采样密度无关——参数流不一致的自造物）。替换为参考结构：其一，**平面帽走平面-平面快路径**——墙偏移平面与帽偏移平面的交集是一条精确直线共享两侧，端点 ride 由帽平面方程一次线性解出，两侧 pcurve 是直线的仿射像（`Curve2::Line`），误差为 0，弧长参数化（`Line3`/`Line2` 均为单位方向、range 0..L，pcurve 方向按 1/L 缩放对齐）；其二，**样条帽截面统一墙侧纪律**——每样本从墙载具自身的 iso（母线位置的竖直 ruling）与帽载具交叉（参考的 line-face 求交，`uv_of(section)` 播种 + Newton 精化），墙侧 pcurve 数据在载具自身参数化下精确；角点解析同步删除网格极值搜索（129 采样×16×16 网格），改为共享顶点播种（`uv_of(source_point)` + ruling-crossing Newton），多帽一致性门保留（参考的截面网络连通性）。截面的声明精度 = 求解门（256×linear），不再有拟合二次否决（参考：求交精度由求解自身声明）。
- **验证（本片）**：`cargo test -p ocad-modeling --lib offset::`（48 passed，含 bezier slab/roof/prism、square prism 带帽全绿）运行 4.99s（此前 14.7s→206s 演进的终点：网格搜索是主要耗时）；`ocad-geom`/`ocad-brep`/`ocad-topoalgo` 回归随片确认；`Curve3::second_derivative_extended` 数值对拍（域内/域外 1e-9）。教训记录：`Line3::try_new` 要求单位方向（弧长参数化），直线载体共享边的 range 是 0..L 而非 0..1，pcurve 方向按 1/L 缩放。

---

## 6.9 偏移功能流水线（参考内核对齐，2026-12-23）

**调查方式与可信度**：本节逐个查看了 §5.7 清单里带内核偏移实现的项目源码（本地检出位置随记）。源码级深读：OCCT（`~/works/OCCT`）、SMLib/usd-brep（`temp/wp0.5-pcurves-refs/usd-brep`）、SolidCore（cargo git checkout，Apache-2.0）、brepkit、cadrs、popkern、truck、fornjot、opennurbs、fidget、rocct（`temp/face-window-survey/repos/` 与 `temp/wp0.5-pcurves-refs/`）。cadrs/springrep 的圆角片记录沿用 tech-selection 既有引用（源码在 `temp/face-window-survey/repos/`）。CadQuery/build123d/FreeCAD 是 OCCT 包装（语义层），Manifold/CGAL/OpenSCAD/SolveSpace 是 2D 偏移（轮廓降维对照），均未在本机检出——标注为语义对照，不进阶段表。

### 6.9.1 每个内核的调查结果

**OCCT 8.x（C++，LGPL，只读）** — `BRepOffset_MakeOffset::Build` 的流程：`BRepOffset_Analyse` 预分析（每边两侧的相切/凸凹/曲率分块，顶点类型）→ 每面 `BRepOffset_Offset`（解析闭式或样条近似）→ `Tool::EnLargeFace`（把每面沿边界的邻边方向真实延拓成放大面，延拓量 = 邻面偏移的斜接距离）→ `Inter3d::CompletInt/ConnexIntByInt`：相邻面对求交（平面∩平面走 `PerformPlanes` 快路径；一般对走 BOP PaveFiller SSI），截面曲线 + 双侧 pcurve 存入 `BRepAlgo_AsDes` 影像表；`CheckIntersFF` 按 RefEdge 连通性过滤 → `Inter2d::Compute`：每面把 AsDes 里新交线的 pcurve 两两 2D 求交（`Geom2dInt_GInter`），交点即顶点，**顶点容差 = 交点两侧 3D 互距的最大值**（`EdgeInter`），已由 3D 求交处理过的对排除 → 交线按 paves 分割、无效侧丢弃 → 壳/实体装配。另有 `BRepOffset_MakeSimple`：不斜接、圆角/延伸合并的简化路径。

**SMLib / NVIDIA usd-brep（C++，Apache-2.0）** — `SmOffsetExecutive::DoSolidOffset` → `DoExtendedOffset`（`ExtendConvexEdges` 语义）的十二步：面偏移（`BuildOffsetOfFaceuse`，平面特例 uv 平移映射）→ 每面自交数据（`SmSSIData`）→ 边偏移（`BuildOffsetOfEdgeuses`：邻偏移面 SSI 求交，交线即偏移边，带双侧 uv 曲线）→ `RemoveExcessFaces` → 缺口侧壁（`BuildSideWallOfEdgeuse`）→ 延拓面（`GetCreateExtendedSurface`：uv 域延伸）→ `SyncronizeOffsetEdgeuses` → 顶点偏移（`BuildOffsetOfVertex`）→ 补缺口（`FillGapEdgeuses`）→ `PiecewiseMerge` → `StitchIntoSolid` → 复检 `RemoveExcessFaces`。`ShellBrep` = 偏移 + 布尔差。**这是 SolidCore 的直接上游，阶段数最全。**

**SolidCore（Rust，Apache-2.0）** — SMLib 直移植 + 设计文档（`docs/offset-and-shell.md`）。一条规则：**偏移是定义曲面 S 的偏移，net 只作精度记录**（§1）。§3 逐类载体：平面平移、柱/锥改半径（过顶点裁剪）、球/环改半径、回转面母线降维、B 样条 = S+dn 的认证网（Greville 插值 + Elber–Cohen 逐参数界 + ≤14 轮细分）。§4 折叠/塌缩先拒绝后建造。设计五阶段（`offset/construction.rs`）：**S1** 每面偏移片（精确/认证 + 规则性证明）；**S2** 斜接（延拓 reach + 邻面互剪）；**S3** 全体片的空间分割；**S4** 绕数规则取胞腔；**S5** 提取。现行 executive 跑的是：偏移 → 延拓 reach（一阶采样 + 1d 裕度，最短跨缩放）+ 延伸面 `Continuity::Ruled` → 邻面 SSI 斜接（取距源边最近的交线段；相切边不斜接、trim 承载、端点按接触规则读 `V+d·n(V)`）→ 合并 → 隐式偏移换网 → shell 布尔差 / thicken 缝合。另有空腔事件：lens 面消亡、chamfer strip 的直线骨架边事件、柱状凸台分支的 Farkas 精确空胞证书。

**brepkit（Rust）** — `crates/offset`（lib.rs 自述 9 阶段）：**analyse**（边分类凸/凹/相切 + 顶点分类）→ **offset**（逐面偏移曲面）→ **inter3d**（邻面 3D 交线）→ **inter2d**（偏移 pcurve 参数空间求交出分裂点）→ **split edges** → **arc joints**（凸边可选滚球圆角）→ **build loops** → **assemble** → **self-int 去除**。模块一一对应：`analyse.rs/inter3d.rs/inter2d.rs/arc_joint.rs/loops.rs/assemble.rs/self_int.rs/image.rs`（image = OCCT AsDes 的对应物）。**与 OCCT 阶段一一同构，是最干净的 Rust 参照。**

**cadrs（Rust，cad-rs）** — `cadrs_kernel/src/native/offset/`：**按规格分派**而非固定流水线——`sharp`（移面保持原拓扑：棱柱走轮廓 2D 偏移、相交面塌缩）、`round`（每面 slab 沿法向扫掠，tube 圆边/ball 顶点并/差——Minkowski 语义）、`slab`（面法向扫掠体）、`wire`（平面线的精确 2D 偏移 + 自交裁剪）、`prism`（曲侧棱柱的内缩）、`moved_by_slabs`（局部移面：面扫掠进出体求交）。fillet.rs 的滚动球条带/斜接行走（mitre_marching、rail_cross、patch_corner）已在本仓 blend 片引用。

**popkern（Rust）** — `popkern-shell/src/offset.rs`：**8 阶段进度化**：classify_faces → offset_surfaces → skin → 面塌缩解析（薄特征先溶解）→ vertex_recompute（塌缩门：收缩越过局部特征尺寸即翻转拒绝；切向零长塌缩当场拒绝，横向碰撞推迟到装配后 trim）→ join 计划 → 装配后 trim。诚实阶段计数（PK-276）。

**truck（Rust）** — `truck-geometry/src/decorators/offset/`：`Offset<C,N>`（实体 + 法向场装饰器，实现 `ParametricSurface`/`SearchNearestParameter`）与 `NormalField`——只有偏移曲线/曲面的**求值装饰器**，无实体流水线。借鉴点：偏移面作为"基面 + 法向场"的懒求值定义。

**opennurbs（C++，Rhino 内核）** — `ON_OffsetSurface`：程序化偏移曲面（`ON_OffsetSurfaceFunction` 由调用方给每参数的距离函数，bump 函数混合），**无 B-rep 级流水线**（Rhino 的壳命令在应用层）。借鉴点：距离函数化。

**fornjot / fidget / Workpiece / rocct(cad-rs STEP 层) / stepcode / pmp / libigl / geometry-central** — 无内核实体偏移流水线（网格/隐式/STEP/2D）。fidget 的隐式偏移 = 距离场平移（S±d），是隐式视角的对照。

**语义层对照（非源码调查）**：CadQuery/build123d/FreeCAD = OCCT 的 join 语义包装（ARC/TANGENT/INTERSECTION）；Manifold/CGAL/OpenSCAD = 2D 偏移（clipper 的 Round/Miter/Square、straight-skeleton 波前——SolidCore 的 chamfer-strip 事件引用的正是 CGAL 风格的波前边事件）。

### 6.9.2 收敛出的流水线（本仓采用，九阶段）

三个完整内核（OCCT/SMLib/SolidCore）+ 两个 Rust 同构（brepkit/cadrs）阶段高度一致；popkern 把塌缩解析提前。**收敛定案（交集合并体系，与现有 builder 对齐）**：

| # | 阶段 | 输入 | 输出 | 工具与算法 | 参考出处 | 本仓现状 |
|---|---|---|---|---|---|---|
| 1 | 预分析 | 原 B-rep、距离、join 种类、容差 | 边两侧相切块分类（切/凸/凹）、顶点类型、最大安全距离 | 过程: 逐边/顶点分类 + 可偏移界；算法: 二面角 `α=atan2(abs(n_a×n_b), n_a·n_b)`、切向带阈值、材料侧见证凸凹判据、主曲率/`det(I−dW)>0` 界；工具: `classify_edges`/`vertex_sector`（行为参照 OCCT `BRepOffset_Analyse`、brepkit `analyse_edges`、SolidCore `certify_regular`） | OCCT `Analyse`；brepkit `analyse`；SolidCore §4 | 部分（`classify_edges` 已落；缺口 `vertex_sector`） |
| 2 | 逐面偏移载体 | 每面定义曲面、带符号距离 | 偏移载体（解析闭式/认证网/组合定义）+ 规则性 | 过程: 面符号位移→同族闭式或 `S+dN` 定义/网→精度记录；算法: 解析同族映射（平面平移、柱/球 `r+d`、环 `minor+d`、锥 apex 与轴向参数平移）、形状算子导数、Greville 双三次插值 + Elber–Cohen 界 + `det(I−dW)>0`；工具: `offset_face`/`offset_sheet`、`OffsetNet`、`Surface::Offset`、`FacePlan`/`OffsetSheetRecord` | SolidCore §3；OCCT `BRepOffset_Offset` | ✓ |
| 3 | 面延拓 | 偏移载体、邻边几何 | 延拓后可求值的面（reach 裕度） | 过程: 每边/角点求 reach→取最大 + 1d→延拓载体；算法: `reach=d·cot(α/2)`/一般 `β=(dG−c dF)/(1−c²)`、边 8 站采样 + 角点线性解、`Continuity::Ruled`/端多项式延拓、`shortest_across` 校验；工具: `edge_reach`（缺，现 ±25% 窗口 + 端多项式） | SolidCore `reach.rs`；OCCT `EnLargeFace`（真实放大面） | 部分（reach 公式未移植） |
| 4 | 配对截面 Inter3d | 相邻面对延拓载体 | 截面曲线 + **双侧 pcurve**，入面级影像表 | 过程: 邻面对求交→3D 交线 + 双侧 pcurve→入影像表→连通性过滤；算法: 平面∩平面闭式、二次曲面闭式、挤出对母线 2D 降维、一般对 SSI 行走（域/网格种子 + Newton 校正）、按源边选分支；工具: `SectionStore`（缺）、`surface_foot_seeded`（缺）、现有平面/挤出/壁帽臂 | OCCT `Tool::Inter3D`+`CheckIntersFF`、`BRepAlgo_AsDes`；SMLib `BuildOffsetOfEdgeuses`/`SmSSIData`；brepkit `inter3d` | 部分（快路径+挤出对+壁帽 ✓；一般对类型化拒斥） |
| 5 | 顶点提取 Inter2d | 每面截面 pcurve 集 | 顶点（同面两截面 pcurve 的 2D 交；容差=3D 互距最大）+ 顶点影像表 | 过程: 每面截面 pcurve 两两 2D 交→映射 3D→容差 `max(abs(P1−P),abs(P2−P),abs(P1−P2))`→写顶点影像；算法: 2D-2D 求交（细分 + 最近点残差归零/Newton）、3D 已交对排除、切向/退化接触规则；工具: `vertices_from_sections`（缺）、2D-2D 求交（部分） | OCCT `Inter2d::Compute`+`EdgeInter`（`Geom2dInt_GInter`）；brepkit `inter2d`；SMLib `BuildOffsetOfVertex` | ✗（现为逐顶点角点解析；网络化提取待建——loft fixture 为入口） |
| 6 | 边分割与环重建 | 限制边 + 截面边 + 顶点 | 每面保留区域闭环（pcurve 一致） | 过程: 按顶点参数分割 paves→丢无效侧/域外段→接闭环(外+内)→定向并重建面；算法: 参数排序分割、2D 邻接环装配、有向面积定向、零长折叠、闭环校验；工具: `split_sections_at_vertices`（缺）+ 现有平面 Sharp 环重建 | OCCT 交线分割/`MakeLoops`；SMLib `SyncronizeOffsetEdgeuses`；brepkit `loops` | 部分 |
| 7 | 拓扑事件 | 中间态 | 塌缩面/面消亡/空腔处理 | 过程: 检测并处理塌缩/消亡/翻面；算法: `SheetClass` 半径分类、lens 双边界环删除/跨接、strip 楔形 `n=a n1+b n2` 与 rails 交叉、分支空胞 Farkas 证书、薄特征/`max_safe`；工具: 塌缩 round 配对（现部分）+ 各事件工具 | SolidCore `empty_lens`/`eliminated_strip`/`extinct_branches` 等 | 部分（塌缩 round ✓） |
| 8 | 装配 | 保留区域 | 壳/实体（含 void） | 过程: 保留面配壳/体→侧壁/step wall/apex cap/Round 管球→缝合/布尔→定向与校验；算法: 解析侧壁/管面/球帽、缝合容差、布尔差/并（`shell=原体−内偏体`）、闭合与体积校验、来源映射；工具: `offset_solid`/`shell`/`thicken` 装配主干、`BodyBuilder`/布尔 | SMLib `StitchIntoSolid`；SolidCore §7 | ✓ 主干 |
| 9 | 全局自交清理 | 结果体 | 合法体 | 过程: 全局面片对扫描→按 `Trim`/`Decline` 处理→校验；算法: BVH/包围盒过滤 + SSI、源距离判据、沿交线切分重闭、绕数排列 S3/S4、`max_safe` 拒绝绑定实体；工具: `self_int_removal`（缺，现类型化拒斥） | brepkit `self_int`；OCCT 的 `bDoSelfInt` 语义 | ✗（拒斥策略替代） |

**逐阶段过程、算法与参考工具类明细**（含 OCCT/SMLib/SolidCore/brepkit/popkern/cadrs 的类名与函数）见 `docs/offset-shell-survey.md` §2.8.1。

**两套体系的取舍**：绕数单元体系（SolidCore S3–S5：片切分空间 → 绕数取胞 → 提取）把局部塌缩与全局自交统一成一个规则，是长期方向；本仓以交集合并体系落地（builder 已是此形状），绕数体系在阶段 9 需要时再上。

### 6.9.3 写入实现纪律的判例

1. **定义优先**：偏移是定义曲面 S 的偏移，net 只作精度记录（SolidCore §1）。
2. **先拒绝后建造**：折叠/塌缩在建造前类型化拒绝并命名最大壁半径。
3. **延拓到交点再多 1d**：reach 是一阶采样裕度，不是距离的固定倍数；延拓用规则延续精确延拓。
4. **相切边不斜接**：trim 承载，端点按接触规则读（含 `dips_past` 的深点检验）。
5. **顶点容差吸收截面互距**：`EdgeInter` 纪律——顶点 = 同面两截面 pcurve 的 2D 交，容差 = 两侧 3D 互距最大，不做全局一致性否决。
6. **塌缩的跨接配对**：面消亡后邻面直接配对（lens/strip 事件）。
7. **shell/布尔恒等式**：内缩 = 原体 − 偏移体，外扩 = 偏移体 − 原体；片体加厚走缝合。
8. **诚实阶段计数**：popkern 的逐阶段进度与取消门——大偏移可中断、可观测。

### 6.9.4 授权分层（2026-12-23 核查，决定移植来源）

| 内核 | 许可 | 档位 |
|---|---|---|
| SolidCore / SMLib(usd-brep) | Apache-2.0 | **可移植**（保留署名/NOTICE；SolidCore 为缺口阶段的主移植参照） |
| cadrs / truck / Workpiece / springrep / geop | MIT / Apache-2.0 双许可或 Apache-2.0 | 可移植（按需参考） |
| fornjot | 0BSD | 可移植（极宽松；无偏移流水线，仅名录） |
| OCCT | LGPL-2.1+例外 | 只读（行为规格后自实现） |
| brepkit / popkern | **AGPL-3.0-only**（brepkit 另有商业授权） | 只读（与 OCCT 同档） |
| opennurbs | McNeel 专有（openNURBS 许可） | 只读 |

结论：缺口阶段的移植来源 = SolidCore/SMLib（Apache）；brepkit 的九阶段结构与 OCCT 的流程仅作行为规格（自己的话写规格，不抄结构与命名）。

### 6.10 实施计划（每阶段工具先行，2026-12-23）

原则：先把每个阶段的**独立工具**建成带单测的叶子能力，再接线流水线；行为规格用参考内核的话改写，实现自研。

| 工具 | 签名（草案） | 阶段 | 状态 | 算法规格（自述） | 参照 |
|---|---|---|---|---|---|
| `classify_edges` | (body, plans, distance, tol) → `BTreeMap<EdgeId, EdgeSector>` | 1 | **规格已写** | **规格**：每条二流形边取边中点；两侧面的外法向（面自然法向 × 面方向）n_a、n_b；夹角 α = atan2(abs(n_a×n_b), n_a·n_b)。相切带 = α 使偏移面在带内法向偏移位移 ≤ 线性容差的角度范围（sin(α/2)·abs(d) ≤ tol 的等价带）。凸凹判据的几何事实：一个扇区是凸的当且仅当**两面的材料都位于对方外法向之下**——检验点必须取每面自身区域内的材料点（外环顶点质心是该面的仿射组合，必落在面的凸包内）；凸 ⟺ 点·对面法向 < 0 对两侧都成立，任一侧不成立即非凸（材料越过对方法向）| 几何事实自述；行为域核对 OCCT Analyse（相切块）与 SolidCore 延拓语义 |
| `vertex_sector` | (edges at vertex) → Tangent/Convex/Concave/Mixed | 1 | **缺** | 顶点类由入射边类聚合 | 同上 |
| `edge_reach` | (carrier_a, carrier_b, shared_edge) → f64 | 3 | **缺** | 斜接点一阶距离沿边采样 8 站取最大 + 1d（延拓再问一次、行宽收窄缩放） | SolidCore `reach.rs` 行为 |
| `SectionStore` | 面级影像表：`(面,面) → Vec<Section{curve3d, pcurve_a, pcurve_b}>` | 4 | **缺** | AsDes 同构（BTreeMap 键序确定） | OCCT AsDes；SMLib SSIData |
| 平面∩平面/挤出对/壁帽截面 | 已有臂收编进 SectionStore | 4 | ✓ | — | — |
| `surface_foot_seeded` | (surface, p, seed) → (uv, foot_distance) | 4 | **缺（重建）** | 载体投影足点：种子 Newton + 全局扫描回退；**无落地门**（距离场读足点自身距离） | SMLib SSI 的距离场调用形状 |
| 一般对截面行走 | (carrier_a, carrier_b, shared_edge) → Section | 4 | **缺** | 隐式截面 g(u,v)=dist(A→B)=0 在 A 的 uv 上行走：预测沿切向、校正沿 ∇g；起止 = 源边影像 | OCCT `IntWalk_PWalking` 行为规格；SMLib 交线选取（距源边最近） |
| `vertices_from_sections` | (store, face) → Vec<(uv, Point3, tol)> | 5 | **缺** | 同面两截面 pcurve 的 2D 交点（最近点残差归零检验 + 细分）；顶点容差 = 两侧 3D 互距最大；已 3D 交过的对排除 | OCCT `Inter2d::Compute`/`EdgeInter` |
| 2D-2D 曲线求交 | (curve2_a, curve2_b, tol) → Vec<(t_a, t_b)> | 5 | 部分（extrema 最近点 + 细分可构造） | 最近点残差归零检验 | OCCT `Geom2dInt_GInter` 行为 |
| `split_sections_at_vertices` | (sections, vertex params) → 分段 | 6 | **缺** | paves 分割 | OCCT 交线分割 |
| 塌缩跨接配对 | lens/strip 事件 | 7 | 部分（塌缩 round ✓） | 面消亡后邻面直接配对；strip 的波前边事件 | SolidCore `empty_lens`/`eliminated_strip` |
| `self_int_removal` | 结果体 → 合法体 | 9 | 拒斥替代 | 后续设计 | brepkit 自交阶段的**行为** |

**执行顺序**（每工具独立单测先行）：① `classify_edges`（阶段1）→ ② `SectionStore` + `surface_foot_seeded`（阶段4 地基）→ ③ 一般对行走（规格化后实现）→ ④ `vertices_from_sections` + 2D 交 → ⑤ paves 分割 → ⑥ 接线：截面网络替换逐顶点角点解析，loft fixture 转绿。

**接线后语义**（阶段 4/5 替换现状）：`build_generic_sheet` 的边解析改为——每对相邻面先入 SectionStore（快路径臂收编），顶点从每面自己的截面集合提取并写 `resolved_points`/顶点影像；逐顶点角点解析（挤出壁对斜接 + 帽交叉）降级为快路径的等价实现，结果通过同一影像表对账。

**方法论（定案）**：先让九阶段**整体跑通**（各阶段允许最简实现），跑通即**冻结各阶段的输入输出契约**（不再变动）；然后逐阶段参考其它内核实现通用工具；实现完成后才用测试用例修正工具与阶段细节。禁止在流程未跑通前精雕单阶段工具。

**契约冻结（v1，跑通后如有契约缺陷走版本化 v2，不做静默变更）**：
- S1 预分析：`(body, plans, distance, tol)` → 边扇区表 + 顶点扇区表。
- S2 载体：`(body, face, distance, options, tol)` → `FacePlan`（含偏移载体与精度记录）。
- S3 延拓：`(plans, 邻边几何)` → 各面延拓窗口/延拓载体（求值期延拓 v1）。
- S4 截面：`(plans, SectionStore)` 输入面级影像表；每相邻对产出 `Section{curve3d, pcurve_a, pcurve_b}`；v1 允许一般对 = 隐式行走最简实现。
- S5 顶点：`(SectionStore, 每面截面集)` → 顶点表（uv + 3D + 容差 + 顶点影像）；v1 = 截面端点即角点，2D 交叉精化留待工具深化。
- S6 环重建：`(截面段 + 限制边 + 顶点)` → 每面闭环。
- S7 事件：中间态 → 塌缩/消亡处理（v1 = 现有塌缩 round 配对）。
- S8 装配：保留区域 → 壳/实体（现有 builder）。
- S9 自交：v1 = 类型化拒斥。

端到端目标：loft fixture（ruled 样条侧 + 平面帽）在九阶段骨架下走完 S1–S8（S4/S5 用 v1 最简实现），由类型化拒斥转为产出实体。

### 6.10.1 ocad-draw 偏移工具 API 与测试套件（2026-12-23 定 API，先占位）

DRAW 命令面是偏移流水线的驱动与验收入口；**先冻结 API，再补测试套件，实现可先占位**。模块 `ocad-draw/src/offset.rs` 公开以下 API（均带英文 doc）：

| API | 签名 | 说明 |
|---|---|---|
| `OffsetMode` | `enum { Partial, Complete }`，`parse(token)`, `label()` | `offsetparameter` 的 `p`/`c`；默认 `Partial`（参考默认）。当前仅保存状态，Complete/Partial 的 S3/S4 差异为**预留占位**（统一偏移路径暂等价） |
| `OffsetJoinMode` | `enum { Arc, Intersection, Tangent }`，`parse(token) -> Option<_>`, `label()`, `kernel_join() -> Result<OffsetJoin, String>` | `Arc→Round`、`Intersection→Sharp`；`Tangent` 可解析并保留在状态中，执行时返回类型化错误（未实现占位） |
| `LoadedOffset` | `source()`, `distance()`, `bouchons() -> &[FaceId]`, `is_thicken()`, `face_offsets()`, `set_face_offset(face, d)` | `offsetload` 时即解析 bouchon 名称到 `FaceId`；空/无效名称忽略（参考行为），`bouchons` 非空即 thick-solid 模式 |
| `OffsetState` | `tolerance()`, `mode()`, `join_mode()`, `remove_internal_edges()`, `loaded()`, `tolerances()`, `kernel_options() -> Result<OffsetOptions, String>`, `configure(...)`, `describe()` | `offsetparameter` 状态机；`configure` 保持参考行为（未知 join 保留原值；`p` 以外 token 为 Complete）；`remove_internal_edges` 先保存，S5 规范化时消费（**占位**） |
| `OffsetExecution` | `{ body: Body, records: Vec<OffsetSheetRecord> }` | 一次执行的输出与来源记录（供 `history.rs` 的 Generated/Modified/IsDeleted 映射） |
| `offset_whole` / `offset_whole_with_records` | `(source, distance, options, tolerances) -> Result<Body / (Body, records), String>` | 按体类别分派：solid → `offset_solid*`，单面 → `offset_face*`，其余 → `offset_sheet*` |
| `execute_loaded` | `(loaded, options, tolerances) -> Result<OffsetExecution, String>` | 统一执行入口：thicken（`shell`，bouchons 为开口面）→ 逐面位移（`offset_per_face_with_records`）→ 整体偏移（`offset_whole_with_records`） |

DRAW 命令映射（`offset.rs`，全部已注册于 `registry.rs`）：

| 命令 | 参数（不含命令名） | 映射 |
|---|---|---|
| `offsetparameter` | `[tol inter join [remove]]` | 无参打印状态；`configure` 更新状态；`empty` 报语法错误 |
| `offsetload` | `shape distance [bouchon...]` | 解析源与 bouchon 面，保存 `LoadedOffset` |
| `offsetonface` | `face1 offset1 ...` | `find_face` 匹配源面后写 `face_offsets`（无效面忽略） |
| `offsetperform` | `result` | `execute_loaded`；`history_needed` 时写 `OperationHistory::from_offset` |
| `offsetshape` | `result shape offset [tol] [face...]` | 单面参数嗅探决定 tol/face 起点；无 face 走 `offset_whole`，有 face 走 `shell`（参考 closing faces 语义） |
| `offsetcompshape` | `result shape offset [face...]` | 同上；Complete 模式标记当前为占位（统一路径） |
| `thickshell` | `result shape offset [jointype [tol]]` | `offset_whole` + join 解析（`t` 执行拒绝） |
| `mkoffsetshape` | `result shape offset [tol] [intersection] [selfint] [jointype] [removeint]` | 3 参数走 simple 路径（`offsetshapesimple`）；其余解析参数后 `offset_whole`，`join` 生效，intersection/selfint/remove 先记录占位 |
| `offsetshapesimple` | `result shape offset [solid] [tol]` | 简单路径（当前映射 `Sharp`）；null shape/近零距离按参考返回文本不写结果 |
| `unifysamedom` | `result shape` | `ocad-healing` 同域面合并（S5 兼容规范化入口） |

测试套件（先完善、可随实现推进扩展）：

- **命令/API 单测**：`cargo test -p ocad-draw --lib offset`（15 项，覆盖状态机解析/查询、API 访问器、`execute_loaded` 记录、bouchon/thicken、逐面、tangent/缺状态错误、参数形式与语法/空形状拒绝）。
- **原生偏移网格**：`cargo run -q -p ocad-draw -- offset [--filter NAME]`（`suite_offset.rs`；14 项闭式体积/解析面保持/逐面/错误路径检查，可作 CI 步骤）。
- **DRAW 语料钉子**：`cargo test -p ocad-draw --test corpus_case offset_slice_cases_run_clean` 固定 `offset/shape_type_i/E1..E4`；其余组用 `OCAD_CORPUS_FILTER=offset/<grid> cargo test -p ocad-draw --test corpus_case` 或 `cargo xtask draw-corpus run --filter offset/<grid>` 扫。
- **已知占位/缺口**：`Complete/Partial` 语义、`RemoveInternalEdges` 未进入内核执行路径；`bsection` 固体-固体的实体交线仍未完整（影响部分 offset 语料 `end` 的零校验，非偏移命令本身）；`wire_*` 621 属 O-105 不并入。

---

## 7. 验证与验收口径

### 7.1 黄金用例（闭式/独立校验）

- **O-501**: 平面偏移距离/法向；圆柱面 `r±d`；球面 `r±d`；圆环面 `R,r±d`；圆锥顶点平移/半角不变/参数映射；解析类型保持；样条偏移网误差 `≤ bound/measured`。
- **O-502**: 长方体向外/内偏移体积闭式；圆柱/球/圆锥/圆环；凸多面体 Sharp 体积（棱柱/棱锥偏移可由闭式或独立积分核对）；Round 体积满足 Steiner 型公式（盒子 `V+Sd+…`，与已知解析对照）；薄壁/凹特征/孔阵列。
- **O-503**: 平板体积 `A·t`；开片体带孔/多面侧壁；圆柱/球/圆环壳加厚体积；闭合片体变空心体（void）；Both 对称体积；侧壁解析面类型。
- **O-504**: 盒开顶/闭腔体积 `V - V_inner`；圆筒、球壳、圆环壳体积；多开口/内凹角/圆角半径小于壁厚/切向开口/void；`NoCavity`/`WallsTouch` 边界案例；多厚度（P1）以逐面厚度闭式或体积和验证。
- **O-601**: 盒/圆柱/球/圆锥平面或曲面切割；两侧体积和=原体积；`Keep` 各侧体分类正确（点分类抽样/包围盒）；解析保持；失败案例错误类型。

### 7.2 交叉与性质测试

- 与独立实现/参考对拍：OCCT DRAW（`offsetshape`/`offsetperform`/`thickshell` 等，后续命令面接入）几何属性/拓扑计数/容差；SolidCore/Geop 公开测试用例的几何量作为独立对照（不复制代码）；SolidCraft 精度门（每个面/整体容差不比参考松）与命名门。
- 属性测试/黄金比较：偏移方向符号、体积单调性（向外增/向内减）、面积、包围盒、拓扑闭合性；结果确定性（重复运行逐字节/属性一致）；不同 `join` 的差异符合定义（如凸体向外偏移时 Round 的 Minkowski 体积小于 Sharp 延长求交体积）。
- 错误路径测试：所有 `OffsetError`/`SliceError` 变体至少一个用例；确保错误不改变输入、不返回部分体；不 panic（fuzz 入口：退化面、零长度边、极点、重合面、工具退化）。
- G-01 类型保持断言；G-13 认证开关两态测试；TL-01 容差继承测试（结果面/边/顶点容差不低于来源）；G-12 数值方法清单覆盖新增求解器/拟合。

### 7.3 非功能验收

- 5.3 确定性：native/wasm 同输入同版本几何属性相对误差 ≤1e-9（后续 CI 跨平台）；结果顺序确定。
- 5.4：回归集偏移/圆角成功率目标 ≥99%；公开实测；无 panic/无静默错误。
- 性能基准（WP2.19）：建立代表模型（盒/带孔板/圆角盒/圆柱筒/自由曲面片/小装配）并测偏移/抽壳/加厚/切片延迟与内存；在满足正确性后再优化（如缝线旋转只在需要时、排列 AABB/BVH 粗筛、共享面不重算）。

### 7.4 OCCT DRAW offset 组兼容性评估

本地 `~/works/OCCT/tests/offset` 共 21 个测试组、2,006 个用例（不含 `begin`/`end`），`begin`/`end` 的检查逻辑决定了兼容性边界：

| 组 | 用例数 | 实际命令/模式 | 关键断言与对本设计的含义 |
|---|---:|---|---|
| `wire_closed_*`, `wire_unclosed_*`（9 组） | 621 | `mkoffset` = `BRepOffsetAPI_MakeOffset`（平面 wire/face 偏移），非 `MakeOffsetShape` | 属于 **O-105 曲线/轮廓偏移（P1）**，不是 O-501..O-504/O-601；本设计不含，若 M2 跑整个 offset 目录需显式跳过或单列 O-105 |
| `shape_type_i` | 57 | `OFFSETSHAPE distance {}`（无 closing faces）→ `MakeOffsetShape` 实体偏移；`calcul c`、`join i` | 对应 O-502 Sharp，检查体积（约 1%）/checkshape/正面面积；本设计主路径覆盖 |
| `faces_type_i` | 119 | `OFFSETSHAPE distance {faces...}` → `offsetload` 的 faces 是 **bouchons/closing faces**，走 `MakeThickSolid`（抽壳）而非“只偏移指定面”；`c/i` | 对应 O-504（`shell`/thick-solid），不是 O-501；本设计 `shell` 语义需按 closing faces 映射 |
| `shape_type_a`, `faces_type_a` | 15 + 10 | 同上，但 `join a`（Arc/Round） | 需要 **Round** 连接（管/球帽、通用曲边亦需支持）；若 M2 只完成 Sharp 或只做解析直棱 Round，这 25 个会失败 |
| `simple` | 76 | `offsetshapesimple`（`PerformBySimple`，无求交、允许容差大幅增长，`ExpectedMaxTol` 可达 26.38/105.52） | 与统一严格偏移是不同语义；映射到本设计可能因拒绝折叠/自交或体积拓扑不同而失败，需要单独模式或从本阶段验收剔除 |
| `with_intersect_20/80` | 120 + 120 | `OFFSETSHAPE 20/80 {} p i`（Partial，`Intersection=false`）；`checknbshapes result -ref [lrange [nbshapes s] 8 19]` | 断言结果拓扑计数与输入完全相同；本设计 S3/S4 是 Complete/绕数式完整裁剪，需提供 Partial 语义/保持拓扑不增面，否则计数失败；另需保证无自交情形下不引入多余分割 |
| `shape_type_i_c` | 803 | `offsetparameter 1e-7 c i r`（Complete + Intersection + RemoveInternalEdges）；其中 219 个文件显式用 `offsetonface` 逐面偏移；786 个检查 `checknbshapes`，多数先 `unifysamedom` 后要求精确面数；385 个调用 `unifysamedom` | 最大风险组：真实模型、B 样条/裁剪面、自交/大偏移；需要 S3/S4 + 逐面位移 + 内部边移除 + 与参考一致的 `unifysamedom`/面分割计数；`offsetonface` 是 P0 外但 DRAW 大量依赖 |
| `shape_type_i_c_multi` | 40 | `perform_offset_multi_with_ref` 统一在 helper 里用 `offsetonface` 设置多面不同偏移（含相邻共面不同偏移），`c/i/r`；部分做 `savehistory` + `generated` 历史检查；`checkmaxtol -ref 1e-6` | 需要逐面偏移（step wall/相邻共面处理）、精确统一面数、历史 `Generated/Modified/IsDeleted` 映射、结果容差 ≤1e-6 |
| `compshape` | 7 | `offsetcompshape`（compound + closing faces；Complete、默认 Arc） | 需要 compound 输入/多面聚合与 Round；体积检查 |
| `shape` | 4 | `offsetshape` 带 closing faces（含各向混合/失败 TODO 案例） | 抽壳/边界案例 |
| `bugs` | 14 | `offsetperform`/`thickshell`/`offsetonface`；含 `bug26233` 球壳精确拓扑（shell 2/face 2/edge 6/vertex 4）与 `bug28903` `thickshell 10 i` | 需要精确拓扑/缝合计数与容差检查 |

**会直接遇到的问题（按严重度）**:

1. **范围缺口**: 621/2006 是 wire `mkoffset`（O-105）；本设计 O-501..O-504/O-601 不覆盖，不能宣称整个 offset 组通过。
2. **逐面偏移必须前移**: 803 组里 219 个文件、`multi` 40 个组全部通过 `offsetonface` 设置逐面/相邻共面不同偏移；本设计当前把多厚度列为 P1、公开 API 只在 `ShellOptions.per_face` 预留。若 M2 要跑 DRAW offset 组，需把 `PerFace` 公开接口、step wall（含相邻共面不同偏移）纳入 P0，而非只留内部结构。
3. **Round/Arc 与通用曲边**: `type a` 的 25 个用例、`compshape` 7 个及 `thickshell` 默认都走 Arc；本设计切片 G 若推迟，且 Round 只覆盖解析直棱/圆棱，通用曲边/复杂拓扑会失败。
4. **模式语义缺口**: `c/p`（Complete/Partial）、`r/k`（RemoveInternalEdges）、`simple`（PerformBySimple）在设计中尚未形成显式开关；`with_intersect` 240 个用例要求 Partial 下拓扑计数与输入一致，`simple` 76 个用例是另一套容差可放大的朴素算法。需要定义 `OffsetMode`/DRAW 映射或明确验收剔除清单。
5. **拓扑计数与参考规范化**: `shape_type_i_c` 786/803、240 with_intersect、40 multi 都以精确面/边/线框计数判定；S5 当前写“同载体相邻片按需要合并或保留分割”，必须落成确定规则并匹配 `unifysamedom` 的参考语义，否则几何正确也可能判失败；`bug26233` 甚至要求球壳 shell/face/edge/vertex 精确计数与 2e-7 容差。
6. **历史接口**: DRAW `savehistory`/`generated` 检查的是 OCCT `Generated/Modified/IsDeleted` 历史影像；本设计 N-09 是更丰富的溯源词表，需在 `ocad-draw` 层做兼容映射（S1/S2/S3 来源记录足够支撑，但要单列适配与测试）。
7. **容差门槛**: `shape_type_i_c_multi` 要求 `checkmaxtol <= 1e-6`；本设计的未认证拟合/边求交默认误差分配必须把工作容差压到该门槛以下（输入 1e-7 时），且不能继承/放大到超限；`simple` 反而允许 26.38 这类大容差，说明不能把两种语义混在一起。
8. **底层几何成熟度**: `shape_type_i_c` 803 个真实 BREP（含 B 样条/复杂裁剪/自交/大偏移）会直接压到尚在成熟的 SSI、面面求交、样条偏移工作网与 S3/S4 排列上；M2 若只交付切片 A–D 的解析优先过渡路径，该组大部分会按设计拒绝（这符合“不静默错误”，但不满足 DRAW 全量通过）。

**建议的设计调整**:

- 在 WP2.7 验收中明确 DRAW offset 组的分层目标：先以 `shape_type_i`/`faces_type_i`（Sharp，无/少逐面）及自建黄金用例为 P0 门；`wire_*` 621（O-105）、`simple` 76（独立语义）、`type a` 25（Round 通用曲边）、`shape_type_i_c` 803（Complete 真实模型+逐面+历史）分别建子门与通过率记录，不以“全 offset 目录通过”作为 M2 承诺。
- 若产品排期要求尽快提升 offset 组通过率，则把**逐面 `offsetonface`**（含 `PerFace` 公开/DRAW 命令）和 **Round 解析+通用管面**从切片 G 前移到切片 C/D，并实现 `Partial/Complete/RemoveInternalEdges` 适配与 S5 规范化合并规则；`simple` 另行实现或显式跳过。
- `ocad-draw` 的 `ocad_draw::offset` 层需实现参考状态机：`offsetparameter(tol, c/p, a/i/t, r/k)`、`offsetload(shape, d, bouchons...)`、`offsetonface(face, d...)`、`offsetperform(result)`、`offsetshape`/`offsetcompshape`/`thickshell`/`offsetshapesimple`，并把 closing faces 映射到 `shell`（不是 O-501 面偏移）；历史用 S1–S5 provenance 转 `Generated/Modified/IsDeleted`。
- S5 的面合并/分割加入“参考兼容规范化”测试：对同载体共面/同域 region 用与 `unifysamedom` 相同的依据（共同曲面、相邻连接、去除内部边）决定输出面数；把该规则写入切片 E 的验收。
- 明确 O-601 不被 `tests/offset` 覆盖（该目录只测 offset wire/shape/thick-solid）；O-601 需另建 DRAW `splitshape`/切片用例与验收。

---

## 8. 与参考的分歧与未决事项

**已决定的分歧**:

1. **目标架构**: 采纳 SolidCore 的 S1–S5 + 绕数统一构造，不采用 OCCT 的老式“3D/2D 修补 + 大量特例 + 静默返回”；但解析映射、Arc/Sharp 语义、isValid 后置验证与参考保持可比。
2. **逼近**: 定义优先、认证可开关、默认不静默放宽；在认证关闭时也记录实测误差并标 `Uncertified`（不伪装精确）；不采用 Brepkit 的固定采样重拟合/无拒绝策略。
3. **失败语义**: 默认拒绝（`NoCavity`、`WallsTouch`、`Folds`、`Folded` 等）并带 `max_safe`/实体，不采用 stock OCCT 的“失败返回原体为 done”；只有显式策略 `ReturnUnchanged` 才可返回原体并告警。
4. **连接默认**: 内核 API 要求显式 `join`；DRAW 命令层按参考默认映射 `Round`，内部不隐式混用。
5. **切片**: O-601 用显式的 `Keep` 语义与统一校验，不以“通用 Splitter 后让调用方猜”替代；自由曲面片体工具要求贯穿/有向一致，否则报错。

**待定/后续决策**:

- **认证方法取舍**: 以 SolidCore 的 Greville 双三次 + Elber–Cohen 界为主，还是采用 Geop 的基底自基拟合 + `I−dII` 正定证法；M2 先搭结构，M4 在 WP2.16 框架中定型并记录对比（两者可作为同一接口的实现切换/交叉验证）。
- **精确性元数据归属**: 由 WP2.16 的全局 `SurfaceAccuracy/定义绑定` 模型统一提供；若 WP2.16 进度晚于 WP2.7，先在 `FaceGeometry` 挂最小字段/旁路表，之后迁移，不改变几何结果。
- **S3/S4 与 M2 的排期**: 目标架构需要排列/多面重合重数能力；若 M2 冻结前该能力未完成，先按 §6 切片 D 的过渡路径交付常用解析体，明确拒绝未覆盖的自交/内凹角/相切开口，不把过渡路径当最终实现。需在项目排期上与布尔维护者确认 SplitEngine 扩展接口（避免两个大算法线重复造排列）。
- **多厚度 P1**: 公开 API 字段命名/默认是否在 WP4.4 接入；当前内部逐面位移已预留 `per_face`。
- **Round 连接通用曲线**: 管面/球帽的认证与自交裁剪；M2 先保证解析直棱/圆棱/顶点精确，通用曲线按误差/拒绝处理，是否在 M2 P0 内完成取决于 DRAW 默认用例覆盖与排期评审。
- **默认 `nothing_hollowed` 策略**: 本设计默认 `Refuse`；是否需要为 CAD 应用习惯提供默认 `ReturnUnchanged` 的会话级策略（仍需告警），在 WP2.17/3.x 会话层评估。

---

## 9. 参考

- 竞品逐项证据与出处: [`docs/offset-shell-survey.md`](offset-shell-survey.md)（SolidCore/SMLib, OCCT, Brepkit, Cadrs, Springrep, Workpiece, Popkern, Geop, Truck, Mitcad 记录）。
- 核心参考文档: `temp/face-window-survey/repos/solidcore/docs/offset-and-shell.md`（偏移/壳设计全集）；`temp/oss-ssi-survey/data/geop/docs/smlib-comparison/offsets.md`（SMLib vs Geop 对比与缺口清单）；`temp/mitcad-survey/data/docs/occt-master-comparison.md`（OCCT offset 已知失败模式）。
- 本仓需求: `docs/requirements.md` 4.2（O-501..O-504, O-601）、4.16（G-01..G-13）、4.14（N-09/N-11）、4.18（TL-01..TL-06）、5.3/5.4、第 6 章规则 12–15。
