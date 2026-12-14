# 开源 CAD 内核竞品与技术路线调研台账

本文档维护本项目的固定竞品 / 参照实现名录，并按功能模块以统一表格记录每次技术路线调研的实证结论。

**使用约定**：
1. 任何非平凡功能模块（曲面求交、极值/投影、布尔运算、倒角/圆角、偏置、网格剖分、STEP 交换等）动手设计前，均在本文件新增一节，按基线名录逐项核查源码（不靠印象或文档宣传，未逐行核实处显式标注）。
2. 每节末设「路线结论」，归纳行业收敛做法、主流坑点与 `ocad` 选型，精炼决策同步落入 `docs/tech-selection.md`。
3. 参照代码只读学习机制与边界，不直接复制（许可与改编纪律见 `docs/requirements.md` §5.7 与 `AGENTS.md` 规则 6/7）。

---

## 0. 竞品与参照基线名录

| # | 名称 | 仓库 / 主页 | 语言 | 许可 | 血统与定位 |
|---|---|---|---|---|---|
| 1 | **OCCT** | https://github.com/Open-Cascade-SAS/OCCT (本地 `~/works/OCCT`) | C++ | LGPL-2.1 | 工业级开源 B-rep 内核，本项目功能与语料对标基线 |
| 2 | **SolidCore** | https://github.com/tangency-labs/solidcore (上游 NVIDIA SMLib / USD BRep: https://github.com/NVIDIA-Omniverse/usd-brep) | Rust | Apache-2.0 | 本项目定位与质量目标对标（精确或可认证几何，见 `requirements.md` §1.4） |
| 3 | **rcad-pro** | 本地 `~/works/rcad-pro` (只读参照) | Rust | — | OCCT 1:1 Rust 移植参照库（仅对照机制与数值边界，不复制） |
| 4 | **SolveSpace** | https://github.com/solvespace/solvespace | C++ | GPL-3.0 | 轻量级参数化 NURBS B-rep 内核 + 约束求解器 |
| 5 | **SISL / GoTools** | https://github.com/SINTEF-Geometry/SISL / https://github.com/SINTEF-Geometry/GoTools | C / C++ | AGPL-3.0 + 商业 | SINTEF 工业级 NURBS 样条与求交库 |
| 6 | **IRIT** | https://www.cs.technion.ac.il/~gershon/irit/ | C | 开源研究许可 | Technion 自由曲面与多变量求解（Mvar）实体造型系统 |
| 7 | **BRL-CAD** | https://github.com/BRL-CAD/brlcad | C / C++ | LGPL-2.1 / BSD | 老牌 CSG + openNURBS B-rep 实体造型系统 |
| 8 | **cadrs** | https://github.com/netrondev/cadrs | Rust | 开源 | 纯 Rust 参数化 NURBS B-rep 内核 + CAD 应用 |
| 9 | **brepkit** | https://github.com/andymai/brepkit | Rust | AGPL-3.0 | 从零编写的 Rust/WASM NURBS B-rep 内核 |
| 10 | **Workpiece** | https://github.com/geop-cad/Workpiece | Rust | 开源 | 面向 AI agent 的早期 Rust B-rep 原型 |
| 11 | **popkern** | https://github.com/popkern-dev/popkern | Rust | 开源 | 实验性 Rust 参数化 B-rep 内核（局部使用区间算术/有理数） |
| 12 | **geop** | https://github.com/geop-cad/geop | Rust | MIT / Apache-2.0 | 区间算术驱动的纯 Rust NURBS 内核 |
| 13 | **barocss/cad** | https://github.com/barocss/cad | TypeScript | MIT | 纯 TS 浏览器端 NURBS B-rep 内核 |
| 14 | **OpenGeometry** | https://github.com/OpenGeometry-io/OpenGeometry | Rust (WASM) | MPL-2.0 | 解析几何为主的 Rust→WASM + Three.js CAD SDK（v3.0 暂不含样条） |
| 15 | **vcad** | https://github.com/muni-works/vcad | Rust (WASM) | Apache-2.0 | Rust/WASM 解析 B-rep + 网格 CSG 兜底内核 |
| 16 | **springrep** | https://github.com/springcraft-ai/springrep | Rust | MIT / Apache-2.0 | 零依赖纯 Rust B-rep 几何内核（crates.io 已发布） |
| 17 | **kernelCAD-web** | https://github.com/w1ne/kernelCAD-web | TypeScript | MIT | Agent 原生 CAD 应用层（底层封装 OCCT WASM / Manifold / 实验性 SMLib） |
| 18 | **Fornjot** | https://github.com/hannobraun/fornjot | Rust | 开源 | 早期 Rust CAD 内核实验项目（已停止开发） |
| 19 | **Geometric Tools** | https://github.com/davideberly/GeometricTools | C++ | BSL-1.0 | 通用计算几何库（图元求交为主，无自由曲面 SSI） |
| 20 | **opencamlib** | https://github.com/aewallin/opencamlib | C++ | LGPL-2.1 | CAM 刀具路径库（仅 STL 三角网格，无 NURBS） |

---

## 新模块调研模板（复制使用）

```markdown
## N. <模块名称>（YYYY-MM-DD）

**调研问题**：<明确要决定的核心架构/算法选择>

| 内核 | 是否有自研实现 | 方法族 | 核心机制（数据结构 / 求解器 / 关键边界） | 已知局限或特色 | 源码出处 |
|---|---|---|---|---|---|
| OCCT | ... | ... | ... | ... | ... |
| SolidCore | ... | ... | ... | ... | ... |
| ... | ... | ... | ... | ... | ... |

### 行业收敛与关键分歧
- ...

### ocad 路线决策
- **选定路线**：...
- **不选的路线与理由**：...
- **对标与验证口径**：...
```

---

## 1. 曲面-曲面求交（SSI / Surface-Surface Intersection，2026-12-14）

**调研问题**：`ocad-geomalgo` 在解析闭式阶梯之外，面对扫掠面（挤出、回转）、自由曲面（NURBS/Bézier）与偏置面求交时，应采用哪种总体算法路线（纯代数 / 纯网格逼近 / 纯子分治 / 子分治或网格求种 + marching 走线 / NURBS 统一转换桥）？

| 内核 | 自研自由曲面 SSI | 方法族 | 种子来源 | 步进与校正机制 | 闭环 / 边界 / 切触处理 | 解析特殊臂 | 源码出处（已核实） |
|---|---|---|---|---|---|---|---|
| **OCCT** | 是 | **三档分派 + Marching**（Imp-Imp / Imp-Prm / Prm-Prm） | Imp-Prm：域边界零点（`TheSOnBounds`）+ 内部网格局部 Newton（`IntStart_SearchInside`）；Prm-Prm：双面多面体三角网格干涉截面线中点（入射角最小优先，采样 6..50） | Imp-Prm（`IWalking`）：2D UV 切向 $(\nabla F\cdot S_v, -\nabla F\cdot S_u)$ 步进 + 1×2 欠定 SVD 最小范数 Newton；Prm-Prm（`PWalking`）：4D 沿最优等参方向预测 + 固定 1 参数解 3×3 方阵 Newton（`IntImp_Int2S` + `ComputeTangence`），挠度自适应步长 | 边界溢出钳位重解；反曲步长减半；切触点法向判定 + 邻域距离复核；闭环靠内部搜索与网格干涉；重复线以起点落已走线判重并保留更长线 | 完整二次曲面闭式（平面/柱/锥/球/环同轴与平行等）+ 平行直纹面直达直线 | `IntPatch_{Intersection,ImpPrmIntersection,PrmPrmIntersection}.cxx`, `IntWalk_{IWalking.gxx,PWalking.cxx}`, `IntImp_{Int2S,ZerImpFunc,ZerParFunc}.gxx`, `IntImp_ComputeTangence.cxx`, `IntStart_SearchInside.gxx`, `Adaptor3d_TopolTool.cxx` |
| **SolidCore** | 是（双引擎：生产 SMLib 移植 + 下一代 `solidcore-ssi`） | **三层分派 + 子分治种子 Marching**（`solidcore-ssi` 在 119 案 `ssi-corpus` 过 118/119，生产 SMLib 过 78/119） | 生产：Bézier 树盒拒斥 + `SsGlobalSolver` 叶对 + 自然边界曲线-曲面穿透 + 内部叶对种子（补试探追踪小闭环）；`solidcore-ssi`：节点插入拆有理 Bézier 片，二分至盒/板分离或 **Sederberg–Meyers 法向锥无环证明**，边界穿透全量作种 | 生产：沿 $n_1\times n_2$ 的 UV 回拉预测 + Newton 校正 + 5 点弦高检（减半/×1.5）→ 共享节点分段三次样条；`solidcore-ssi`：(1) 二次曲面闭式，(2) **Imp-Prm 2D 场追踪**（`trace2d.rs`，含 ≤10 次代数隐式），(3) 通用 Prm-Prm 沿 $n_A\times n_B$ 预测 + **平面约束 Newton** + 共享节点 Hermite 三次曲线，(4) 局部 Taylor 分离场（`taylor.rs`） | Dupin 标形奇点分类、LM 切触曲线追踪、4×4 切触点、$C^0$ 角点、极点极限切向；`solidcore-ssi` 在无法认证或超预算时返回类型化拒绝（`Error::Tangent`/`Unfinished`）；注：两点间曲线偏差认证仍为开放工作 | 平面×双行放样、螺旋扫掠×同轴柱、环面特例、Plane/Cone/Sphere/Torus/Revolution/Extrusion 闭式 | `crates/solidcore-kernel/src/{surface/surface/p2.rs,intersect/surface_intersector/}`, `crates/solidcore-ssi/src/{lib,patch,curves}.rs`, `patches/{piece,intersect,trace2d,taylor,coincide}.rs`, `docs/ssi.md` |
| **rcad-pro** | 是（OCCT 1:1 Rust 移植，只读参照） | 同 OCCT 三档分派 + Marching | 同 OCCT（含 `int_polyh` 约 6.6k 行自适应细化网格干涉、`so_on_bounds`、`search_inside`） | 同 OCCT（`i_walking` / `p_walking` / `function_set_root`），并记录了无限域 resolution 退化等实证坑 | 同 OCCT | 同 OCCT | `rcad-algo/src/geomalgo/{int_patch,int_walk,int_polyh,intf}/` |
| **SolveSpace** | 是 | **精确退化臂 + Marching** | 修剪边与对面曲面递归 de Casteljau 二分求交（AABB 剪枝 + 共面度终止 + Newton 精化） | 沿 $n_b \times n_a$ 预测；校正 = 双切平面交线上的双面 Newton（≤10 步）；按弦误差调步长（×0.9/÷0.9） | 切触种子用第二基本形式差算 0–4 条离去射线；**已知局限：无内部闭环种子**（仅能追修剪边锚定曲线） | 平面×平面、平面×挤出（轮廓投影或平行直线）、平行双挤出、平面内已有修剪边复用 | `src/srf/{surfinter.cpp,raycast.cpp,ratpoly.cpp,surface.cpp}` |
| **SISL / GoTools** | 是 | **递归子分治 + Marching 混合**（GoTools 引入 Dokken 近似隐式化拓扑） | SISL：边界递归（边曲线×曲面）+ 内部 simple-case 帮助点（`sh1780`）；GoTools：旋转包围盒测试 + 分离面/隐式化判拓扑 | SISL：`s9surmarch` / `s1788` / `s1314` 沿参数对 marching + 精确几何 Newton 校正；GoTools：交点图连线追踪 + 奇点盒/假分支/缺链修复 | 边界/端点止步、闭环识别、退化曲线塌缩为点、切触与奇点单独处理 | 平面×曲面有专用 `s1851`/`sh1851` | SISL `src/{s1859,sh1859,sh1761,sh1780,s9surmarch,s1788,s1314}.c`; GoTools `intersections/src/SfSfIntersector.C` |
| **IRIT** | 是（双实现） | 现行：**4D 盒递归子分治 + 数值追踪**（`MvarSrfSrfInter`）；老版：互递归子分治 + 三角片求交 | 现行：每次分裂超平面降维解 0D（3×3）得穿越点作为两侧种子；初始种子来自域边界 0D 求解 | 3 方程 4 未知（$S_1-S_2=0$），4D 参数盒分裂至 `SubdivTol` 后用步长 `Step` 的 Newton 数值追踪，合并奇点 | 布尔另走 `MvarSrfSrfInterDisc` 显式求交 $C^0$ 节点线；按孤立连通分量输出 $\mathbb{R}^4$ 折线 | 无独立解析阶梯（统一走样条多变量求解） | `mvar_lib/{mvar_ssi.c,zrmv1d.c,zrmvaux1.c}`, `user_lib/srf_ssi.c`, `mdl_lib/mdl_bool.c` |
| **BRL-CAD** | 是（openNURBS `libbrep`） | **四叉子分治 + 三角近似 + 伪逆 Newton 精化 + 点链化**（非 marching） | 固定深度 `MAX_SSI_DEPTH=8` 四叉树分裂（仅保留 AABB 重叠对）→ 每叶 2 三角求交质心作初值；重叠区先用 Bézier span 节点等参线求交 | `newton_ssi` 用 Moore-Penrose 伪逆解 3×4 系统（≤100 步，钳位到域，3D 距离 < tol） | 去重后按最近端点链化为折线再拟合 NURBS；法向平行判切触 vs 横截 | 重叠边界等参线预提取；其余统一子分治 | `src/libbrep/{intersect.cpp,Subsurface.cpp,brep_defines.h}` |
| **cadrs** | 是 | **解析闭式阶梯 + 子分治种子 Marching + 切触图求解器** | 按 B-spline 节点 / 四分之一周剖分单元 + 法向锥裁剪 + Sederberg–Meyers 环检 + 单元边符号变号（Illinois 试位法 + Newton） | 沿 $n_a \times n_b$ 预测 + **4×4 增广 Newton**（$S_a=S_b$ 加步长超平面约束 $(q-p)\cdot t = h$）；自适应步长（急转减半、顺滑 ×1.5） | 精确解域边界退出、闭环闭合、并入已追曲线、奇异/卡死终止（50k 步上限）；无法追踪的切触退图求解器 | 平面×二次曲面、等径交柱、同轴回转、螺旋对、双线性 NURBS | `crates/cadrs_kernel/src/native/{ssi.rs,ssi_numeric.rs,ssi_graph.rs,ssi_coincident.rs}` |
| **brepkit** | 是 | **解析精确 + Bézier/BVH 子分治种子 Marching** | Bézier 拆片 + BVH 重叠 → 递归剖分中点经 Levenberg 阻尼 4×4 耦合 Newton 精化 + 32×32 网格兜底 + 边界曲线求交种子；平面×NURBS 用网格变号 + Newton | 4D $(u_1,v_1,u_2,v_2)$ 分支感知工作队列 marching（`surface_marching.rs` 内部细节未逐行核实）→ 线段距离去重 → 链化拟合 NURBS | 队列/分支上限控制；硬案退网格布尔兜底 | 解析对精确二次曲线 | `crates/math/src/nurbs/intersection/{mod.rs,surface_seeding.rs,surface_marching.rs,chaining.rs,plane.rs}`, `crates/math/src/analytic_intersection.rs` |
| **Workpiece** | 是 | **统一 Bézier Clipping 种子 + 4×4 平面约束 Marching** | 统一 NURBS Bézier clipping 找接触 + Newton 精化；面-面曲线顶点到顶点追踪 | 沿 $n_a \times n_b$ 预测 + **4×4 增广 Newton**（双曲面 + 过预测点的正交平面防滑移），奇异/极点退阻尼最小二乘；步长按 3D 与双 UV 的 Hermite 三次中点误差控制（1e-9） | 顶点/容差球止步、极点/接缝收敛、切触爬行处理；自动识别直线/圆输出精确有理二次曲线 | 统一求解后识别直线/圆还原精确表达 | `lib/boolean/src/{lib.rs,trace.rs,solve.rs,bezier.rs,fit.rs}` |
| **popkern** | 是 | **解析闭式 (~40 组) + BVH/穿透种子 Marching** | BVH 面配对 + 边-面穿透点作汇点种子 + Bézier clipping / 曲面子分治（子分治模块仅见 import 未逐行核实） | 沿 $N_1 \times N_2$ 自适应步进 + Newton 投影精化；按迭代数/曲率/弦高控步 | 域退出、闭环、轨道/停滞守卫、近切触底线、记录分支点重追（400k 步上限） | ~40 组解析闭式（含平面×环面四次曲线） | `crates/popkern-bool/src/intersect.rs`, `crates/popkern-core/src/geometry/intersection/{marching.rs,bezier_clipping.rs}` |
| **geop** | 是 | **区间算术子分治种子 + LM 4×4 Marching** | 布尔边-面穿透点起追；**闭环专设 `turning_points`**：区间算术盒剖分 + $(n_a\times n_b)\cdot d \ne 0$ 剪枝求拐点（4 方程方阵 Newton） | 沿切向预测 + Levenberg-Marquardt 阻尼 4×4 Newton（≤20 步）→ 拟合三次分支曲线 | 到达已知顶点止步；切触点走 5 方程超定 Gauss-Newton + 区间满秩认证；搜寻/步数耗尽显式报错 | 解析面统一转 NURBS 处理 | `core/geop-core-geometry/src/intersection/{branch.rs,surface_surface.rs,curve_surface.rs}`, `lib/geop-lib-booleans/src/remesh/remesh_edges_x_faces.rs` |
| **barocss/cad** | 是 | **粗网格三角交叉种子 + 伪弧长 Marching** | 双面粗评估网格（默认 24×24）Möller 三角-三角交叉（可选自适应）+ 最小范数 Newton 精化（≤40 步） | 切向预测 + 伪弧长平面约束 Newton 校正 | 出域或闭环止步；奇点与切触提取；同步拟合 3D NURBS 与双 pcurve 并带偏差认证 | 特殊直纹面精确证明模块 | `src/intersect/surface-intersection.ts`, `src/brep/tolerant-ssi-boolean.ts` |
| **OpenGeometry** | 否（仅解析面） | 解析闭式 + 四叉子分治通用回退 | 源 UV 盒四叉剖分，按包围盒重叠与目标隐式区间剪枝；叶单元出根段 | 伪弧长 4 参数 Newton（12 步）+ 并查集/空间哈希拼接 | 预算耗尽报 `UnresolvedIntersection`；驻点检切触 | Plane/Sphere/Cylinder/Cone/Torus 闭式 | `main/opengeometry/src/intersection/{ssi/,universal_ssi/}` |
| **vcad** | 否（仅解析面 + 网格兜底） | 解析闭式 + 有限 marching + 网格 CSG 兜底 | 通用 `marching_ssi` 仅为 17×17 采样桩（无 Newton）；`vcad-kernel-nurbs` 仅求值不参与布尔 | 仅 cone-plane / torus-plane 有有限 marching | 无法解析表达的真实交线标记为 unrepresentable 转 BSP 网格 CSG | Plane/Cylinder/Cone/Sphere/Torus 闭式 | `crates/vcad-kernel-booleans/src/{ssi.rs,unrepresentable.rs}`, `src/mesh/csg.rs` |
| **springrep** | 是 | **解析/扫掠闭式阶梯 + 网格投影种子 Marching** | 公共顶点 + 双面 9×9 UV 网格互投（样条控制包盒裁剪）+ 边穿透走区间 Krawczyk 算子细分 | 沿 $n_a \times n_b$ 自适应步进（单步转角 ≤0.1 rad）+ 2×2 Newton 校正；近切触重启动；边界退出沿等参线解 Newton | 闭环（含角点）、出域、切触止步并标记切触分支 | 平面×解析、同轴回转、平行/等径交柱、特殊环面、扫掠轨道族 | `src/boolean/{ssi.rs,march.rs,pierce.rs,mod.rs}` |
| **kernelCAD-web** | 否（应用壳） | 封装 OCCT WASM (`BRepAlgoAPI_Section`) / Manifold / 实验性 SMLib | 委托底层内核 | 委托底层内核 | 委托底层内核 | 委托底层内核 | `src/modeling/backends/occt/surfaceIntersection.ts` |
| **Fornjot** | 否（已停止开发） | 仅曾有平面×平面闭式（后移除）；停更前转向三角网格逼近投影 | — | — | — | 曾有 plane-plane | `crates/fj/src/core/algorithms/intersect/` |
| **Geometric Tools** | 否 | 仅图元×图元解析求交 | — | — | — | 基础图元 | `GTE/Mathematics/Intr*.h` |
| **opencamlib** | 否 | 仅 STL 三角网格切片 | — | — | — | 无 | `src/algo/waterline.cpp` |

### 行业收敛与关键观察（20 家全量定稿）
1. **压倒性共识**：调研的 20 家中，**13 家有真实自由曲面 SSI 实现的内核**（OCCT、SolidCore、rcad-pro、SolveSpace、SISL/GoTools、IRIT、BRL-CAD、cadrs、brepkit、Workpiece、popkern、geop、barocss、springrep）——除 BRL-CAD 走固定深度四叉剖分+点链化外，**其余全部收敛于同一三层范式**：
   - **第一层：解析闭式阶梯**（平面×二次曲面、平行/同轴退化对、直纹/挤出特殊对）——快、零逼近误差、避免数值退化；
   - **第二层：参数化 Marching 主干**——利用精确一阶导数沿交线切向预测 + Newton 校正 + 自适应步长，直接操作曲面原生参数化（无需先强行 NURBS 化导致度升高、极点爆炸或无限域截断失真）；
   - **第三层：完备的种子发现（特别是内部闭环）**——单靠边界求交必然漏掉内部闭环（SolveSpace 的已知局限）；成熟实现均结合**边界零点 + 内部结构化搜索**（OCCT `ImpPrm` 的 `SOnBounds + SearchInside`、`PrmPrm` 的双面粗网格三角交叉，barocss 同构；SolidCore/cadrs/geop 的法向锥/区间拐点细分）。
2. **关于「先把扫掠面转 NURBS 再求交」的路线评估**：
   - 挤出面在 $v$ 方向无界、回转面的 $u$ 方向周期且基线可能是高次/多段样条（如 `OCC236b.rle` 134 极点），强行转成张量积有理 NURBS 会引入有理权、强制截断无限域、放大每次求值开销（`BSplineSurface` 每次求值需张量收缩），且仍需要一套通用的参数化求交器。SolidCore 的 `ProceduralSweep` 也是**定义与逼近分离**，且 `solidcore-ssi` 之所以用统一 Bézier 片是为了配合法向锥无环证明（认证阶段能力），并非为了回避原生求值。
   - **因此 `ocad` 采用直接通过 `ParamSurface` 端口 trait 对任意载体做原生参数化求解**（与 OCCT `Adaptor3d_Surface` 和我们已有的 `ParamCurve3` §26 端口架构完全同构），一次落地同时覆盖 `Extrusion`、`Revolution`、`Spline`、`Offset` 与 `TrimmedSurface`，零转换损失；未来 M4 认证期再在端口之上叠加区间/法向锥证书层，架构完全兼容不返工。
3. **关于校正器与种子方案的路线决策**：
   - **Tier 1（精确闭式）**：保留并按需扩充解析闭式阶梯（已有 plane×plane、plane×cyl、parallel cyl×cyl，后续可补 plane×cone 解析二次曲线与平行直纹面）。
   - **Tier 2（Imp-Prm，一侧带隐式 $F(p)=0$，如挤出×柱 `bug237`、平面×挤出 `bug6474`）**：复刻 OCCT `IntPatch_ImpPrmIntersection` + `IntWalk_IWalking` 与 `solidcore-ssi/trace2d` 的 2D UV 空间形态——$g(u,v)=F(S(u,v))=0$，UV 切向 $(\nabla F\cdot S_v, -\nabla F\cdot S_u)$，1×2 最小范数伪逆 Newton（与 `math_FunctionSetRoot` SVD 步逐式等价）；种子 = 域边界符号变号（开放分支）+ 内部 UV 网格变号与局部 Newton（闭环）；无限轴按隐式锚点与工作盒自动定界。
   - **Tier 3（Prm-Prm，双侧参数面，如回转×回转 `bug139`/`bug567`、挤出×挤出 `bug236`、样条×样条 `bug429`/`bug20524`）**：
     - 种子 = **OCCT `PrmPrm` / barocss 同构的双面评估网格三角-三角交叉（Möller）+ AABB 盒剪枝**，重心插值回 $(u_1,v_1,u_2,v_2)$ 并以 Newton 精化（同时覆盖边界起止弧与内部闭环，毫秒级）；
     - 行走 = **OCCT `IntImp_ComputeTangence` 精确 UV 切向回拉 + SolidCore/cadrs/Workpiece/barocss 共识的 4×4 增广正交平面约束伪弧长 Newton**（$S_1-S_2=0$ 联立 $(S_1-P_{\text{pred}})\cdot T=0$），较固定单参数 3×3 切轴更平滑；非周期边界溢出时切入 **OCCT `IntImp_Int2S` 固定溢出参数的 3×3 精确边界着陆**；周期方向跨缝自然回绕；自适应步长控制转角与残差。

> *路线已定稿（2026-12-14），精炼摘要与参考出处同步落入 `docs/tech-selection.md` §31。*
