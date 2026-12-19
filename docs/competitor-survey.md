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
| 21 | **scx** | https://github.com/tangency-labs/scx (只读核对 2026-12-15) | Rust | Apache-2.0 | SolidCore 的结构重写版（同组织；从 solidcore pin `03e16c9` 重排为 37 crate / 11 层，真值优先、跨平台位一致；见 §4） |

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

---

## 2. 极值与投影（Extrema & Closest-Point / Projection，2026-12-14）

**调研问题**：`ocad-geomalgo` 在构建 `ExtCC`（曲线×曲线）、`ExtCS`（曲线×曲面）、`ExtSS`（曲面×曲面）及底层点到曲线/点到曲面投影（`ExtPC`/`ExtPS`）时，应如何划分解析闭式快轨与通用数值求解器（全局寻优 + 局部精化），以及如何统一处理裁剪域、周期缝与平行/同心退化（无穷解 vs 端点回退）？

| 内核 | 自研几何极值 | 方法族 | 解析快轨覆盖 | 通用自由曲线 / 曲面求解机制 | 裁剪域 / 退化与并行处理 | 源码出处（已核实） |
|---|---|---|---|---|---|---|
| **OCCT** | 是（全量 PC/PS/CC/CS/SS） | **解析闭式快轨 + 全局优化/网格寻种 + Newton/BFGS 精化** | CC：线×线、线×圆/椭圆/抛物/双曲（4 次三角多项式根）、共面圆×圆；CS：线×平面/球/柱、圆×平面/球/柱、双曲×平面；SS：平面×平面 | CC（`Extrema_GGenExtCC`）：按 $C^2$/$C^1$ 段分块 + Evtushenko Lipschitz 全局极小（`math_GlobOptMin`）+ `CellFilter` 去重 + 中点并行检；CS（`Extrema_GenExtCS`）：按二次曲面/圆锥曲线降维（1/2/3 维）PSO 粒子群（48 粒子）+ `math_FunctionSetRoot` Newton + $C^1$ 尖点补投；SS（`Extrema_GenExtSS`）：20×20 双网格极值点 → `math_BFGS` + `math_FunctionSetRoot` | 裁剪平行线/同心圆/圆×轴线有显式区间投影交叠裁决（`PrepareParallelResult`）：交叠宽 > Confusion → `IsParallel`（无穷解），单点接触 → 交点解，分离 → 端点最小距离；CS 解析解落出域后补测曲线两端点投影 | `Extrema_{ExtCC,ExtElC,GGenExtCC,ExtCS,ExtElCS,GenExtCS,ExtSS,ExtElSS,GenExtSS,ExtPElC,ExtPElS}.{cxx,hxx}`, `GeomAPI_Extrema{CurveCurve,CurveSurface,SurfaceSurface}.cxx`, `GeometryTest_APICommands.cxx` |
| **SolidCore** | 是（点/面/曲线距离与认证下界） | **精确闭式 + Bernstein 凸包分支定界（认证下界）+ Newton** | 平面/球精确下界、精确椭圆距离（`ellipse_distance.rs`）、圆锥/样条正交投影 | NURBS 拆有理 Bézier 片，利用正权凸包性 + de Casteljau 细分 + Higham $\gamma_k$ 舍入误差上界，小根堆按最低下界优先展开（上限 4096 片）产出认证距离下界 | 显式以浮点舍入界认证，不依赖魔法容差；与上游 USD BRep/SMLib 仅保留兼容层 | `crates/solidcore-kernel/src/{query/distance_bound.rs,surface/distance_bound.rs,curve/conic_projection.rs,curve/spline_projection.rs}`, `crates/cad-geom/src/{ellipse_distance.rs,simplify/nearest.rs}` |
| **rcad-pro** | 是（OCCT 1:1 Rust 移植，只读参照） | 同 OCCT 解析 + 全局/网格 + Newton | 同 OCCT `ExtElC`/`ExtElCS`/`ExtElSS` | 同 OCCT，实证记录了 `Trimmed` 包装必须透传基类型与域、线×通用面必须先按曲面盒裁剪线区间、无限域钳位会毒化网格密度等工程坑 | 同 OCCT（另见 `w181-extrema-lane-notes.md` 实证） | `libs/rcad-kernel/src/base/extrema_*.rs`, `docs/w181-extrema-lane-notes.md` |
| **SolveSpace** | 有限（仅点-曲线/曲面投影） | **细分初值 + Newton** | 直线/圆/平面解析求解 | `SBezier::ClosestPointTo` / `SSurface::ClosestPointTo` 沿控制点/采样求初值 + Newton 精化（内部细节仅核函数签，未逐行审） | 仅服务草图约束与求交，无独立通用 CC/CS/SS 多极值引擎 | `src/srf/surface.cpp` (`ClosestPointTo`), `src/srf/ratpoly.cpp` |
| **SISL / GoTools** | 是（PC/PS/CC/SS 极值与切触） | **细分隔离 + 精确 Newton（Markot–Magedson 隐函数求导）** | 无独立解析阶梯（统一走样条） | SISL `s1953`（点×线）、`s1954`（点×面）、`s1955`（线×线）以细分+迭代求最近点；GoTools `extremalPtSurfSurf`（移植自 SISL `shsing_ext`）按 Markot & Magedson (CAD 1989) 联立 $\langle S_u, N_Q \rangle = 0$ 并对最近点映射 $(r(u,v),t(u,v))$ 泰勒展开牛顿迭代 | 可约束到等参边界线；面向最近点/切触奇点，不区分多局部极值输出协议 | SISL `src/{s1953,s1954,s1955}.c`; GoTools `gotools-core/{include/GoTools/geometry/{ExtremalPoint.h,extremalPtSurfSurf.h},src/geometry/{GSCclosestPoint,GSSclosestPoint}.C}` |
| **IRIT** | 是（未本地逐行核实，基于文献与树结构） | **多变量求解器（Mvar）零点细分** | 统一走样条多项式系统 | 距平方梯度 $\nabla \|C_1-C_2\|^2 = 0$ 写成多变量 B-spline 方程交由 `Mvar` 盒细分+牛顿求解（未逐行核实源码） | 细分隔离全极值点，对无限域需先裁剪 | `mvar_lib/`（未逐行核实） |
| **BRL-CAD** | 有限（openNURBS 点-曲线/曲面投影） | **四叉/二分包围盒树 + Newton** | 基础图元见 `libbg`（线/平面） | `libbrep/opennurbs_ext.cpp` `get_closest_point` 对 NURBS 建曲面/曲线 BVH 盒树剪枝后局部 Newton（未逐行核实 CC/SS 通用实现） | 服务射线追踪与 B-rep 边界查询，无独立多极值 `ExtCC/CS/SS` | `src/libbrep/opennurbs_ext.cpp`, `src/libbg/tests/{line_distance,plane_dist}.c` |
| **cadrs** | 是（点/边/面/体最小与最大距离） | **盒分支定界（Best-First 优先队列）+ 完整 Hessian LM-Newton** | 实体按维拆成面/边/顶点，逐对求解 | 每单元建保证包含盒（曲线按 $h^2/8\cdot\|C''\|$ 扩盒，曲面 `patch_bbox`），小根堆按盒下界（最小）/远角上界（最大）剪枝细分至 1/50，叶中心启 Levenberg-Marquardt 阻尼二阶 Newton（解 $\nabla \frac12\|P-Q\|^2=0$ 含完整二阶导） | 边界极值由降维拆分（边/顶点对）自动覆盖，内部求解保持在参数盒内 | `crates/cadrs_kernel/src/native/distance.rs` |
| **brepkit** | 是（PC/PS/CC + Lipschitz 2D 全局优化） | **解析快轨 + 网格/Lipschitz 2D 分支定界 + Newton** | 点×线/圆/平面/柱/锥/球/环、线×线闭式解析 | `curve_curve`：32 点采样 + Newton（≤50 步）；`lipschitz.rs`：16×16 网格估 Lipschitz 常数 $L$ + 坐标下降 + 深度优先盒细分（剪枝 $f(c)-L\cdot r > f^*$，上限 500k 单元） | 仅求单一全局最小距离，无平行无穷解标记与全局部极值列举 | `crates/geometry/src/extrema/{mod,curve_curve,lipschitz,point_curve,point_surface,segment}.rs`, `crates/check/src/distance/analytic.rs` |
| **Workpiece** | 极简（仅射线×直线/平面） | 解析公式 | 直线×直线共垂线、射线×平面 | 无通用曲线/曲面极值模块 | 仅交互拾取 | `core/src/ray/closest.rs` |
| **popkern** | 是（点-曲线/曲面投影） | **解析逆映射 + 多起点阻尼 Gauss-Newton** | 平面（2×2 Gram）、柱、球、锥、环闭式逆（实证 PK-737：此前解析面走通用多起点 Gauss-Newton 在近轴处误差高达 0.18！） | 自由曲面用种子缓存 + 迭代 Gauss-Newton 投影；`analytic_closest.rs` 显式规定周期主支 $[0,2\pi)$ 与退化轴/极点取 0 | 仅点投影（PC/PS），无通用 CC/CS/SS 极值求解 | `crates/popkern-core/src/geometry/{analytic_closest,uv_projection,curve_nearest_param}.rs` |
| **geop** | 是（点/曲线/曲面通用最近距离与方向极值） | **凸包分离分支定界 + 区间认证 + 阻尼 Newton/Gauss-Newton** | 统一走有理 NURBS | `nearest.rs`（`least_distance`）：正权凸包沿连心方向分离下界（二阶收敛于片段尺寸平方，远优于纯 AABB 盒剪枝）+ 优先队列细分至 handoff，全部残留候选片逐一交给阻尼 Newton（Hessian 严格正定用全 Newton，否则退 Gauss-Newton / 一阶基本形式，不降即折半）；方向极值 `nurb_curve/extrema.rs` 显式求分子多项式 $A'W-AW'$ 的 Bernstein 系数 de Casteljau 隔离零点 | 返回距离包围区间；不区分无穷平行解与多局部极值 | `core/geop-core-geometry/src/{nearest.rs,nurb_curve/{closest,extrema}.rs,nurb_surface/closest.rs}` |
| **barocss/cad** | 有限（曲线投影与应用层草图最近曲线） | 采样 + 投影拟合 | 未见独立通用 CC/CS/SS 极值库 | `projectCurve` 为面向特征的曲线投影至目标面（导出 NURBS），未逐行核实底层核极值代码 | 面向建模特征而非底层多极值接口 | `packages/barocss-cad-model/src/engine/projectCurve.ts` |
| **OpenGeometry** | 否 | 无独立几何极值模块 | — | 仓库树未见 `extrema`/`closest`/`distance` 内核模块 | — | 仓库树已核 |
| **vcad** | 有限（仅倒角用的点-面投影） | 解析逆映射 + 多起点 Newton | 平面、柱、球、锥闭式 UV 逆 | 其余曲面走 `closest_point_uv_multistart` | 仅服务倒角点投影，无 CC/CS/SS | `crates/vcad-kernel-fillet/src/closest_point.rs` |
| **springrep** | 是（实体间最近距离） | **解析闭式特殊体 + 粗网格 BVH 寻种 + 精确几何 Newton** | 点×解析体、球×解析面/线/圆、两凸多面体、同轴回转体、平行双柱 | 双侧先剖分粗网格 + BVH 找接近网格片对（带网格挠度容限），每个近邻对种子交给精确几何 Newton 求驻点，再做精确面域/边域包含检验 | 网格只作种子不作答案，边界极值由降维边/顶点片覆盖；面向最小距离而非全极值列举 | `src/distance.rs` |
| **kernelCAD-web** | 否（应用壳） | 委托 OCCT WASM / 底层核 | — | 仓库当前不可访问（404），沿用 §1 定位记录 | — | — |
| **Fornjot** | 否（已停止开发） | 无独立极值模块 | — | 仓库树未见极值模块 | — | 仓库树已核 |
| **Geometric Tools** | 是（图元解析距离百科） | **纯精确解析 + 1D 根/多项式求根** | 线×线/段、点×圆、**3D 线×圆**（四次方程/二分）、**3D 圆×圆**（规范化坐标 + 8 次多项式实根） | 无自由曲面 NURBS 极值 | 显式输出 `equidistant`（同轴/平行等距标志）与多对最近点 | `GTE/Mathematics/Dist{LineLine,Line3Circle3,Circle3Circle3,Point3Circle3}.h` |
| **opencamlib** | 否（仅网格刀具投影） | Drop-cutter 网格三角形投影 | 无解析/参数曲线曲面 | 仅 STL 三角网格下刀点高度查询 | — | `examples/python/drop-cutter/` |

### 行业收敛与关键分歧
1. **压倒性共识（两阶段分层架构）**：全部具备工业级或现代 Rust 几何极值实现的内核（OCCT、SolidCore、cadrs、brepkit、geop、popkern、springrep）一致收敛于：
   - **第一层（解析闭式快轨，绝不绕走数值）**：popkern PK-737 的实证血泪教训说明，解析图元（线/圆/平面/球/柱/锥）若绕走多起点 Gauss-Newton，在近轴/退化处会出现宏观误差且无法可靠识别「平行/同心无穷解」。解析快轨必须覆盖高频图元对与全部点-解析曲线/曲面投影。
   - **第二层（全局隔离 + 局部二阶精化）**：自由曲线/曲面绝不可仅靠单起点 Newton。成熟实现分两派：
     - **分支定界 / 细分派**（OCCT `GlobOptMin` Lipschitz、SolidCore Bernstein 凸包、cadrs 盒优先队列、brepkit Lipschitz 2D、geop 凸包分离下界）：把全局搜索框住，不漏全局极小，再对候选单元交由局部 Newton/LM 精化；
     - **网格/采样寻种派**（OCCT `GenExtCS` 采样+PSO / `GenExtSS` 20×20 网格+BFGS、springrep BVH 网格种子）：高维（3D/4D 参数空间）时评估廉价，再用局部二阶优化（LM-Newton / BFGS）精化到机器精度。
2. **关键分歧：只求「全局最小距离」vs 列举「多局部极值 + 并行无穷解语义」**：
   - 大多数现代 Rust 内核（brepkit、cadrs、geop、springrep）的 API 只关心「全局最小距离」，因此可以把边界极值直接并入候选、把平行无穷解静默返回任意一对点。
   - **但 OCCT `GeomAPI_Extrema*` / `extrema` 语料语义要求更细**：
     1. 必须精确区分 **平行/同心无穷解（`IsParallel` + 距离）**、**有限个孤立驻点/交点（如圆×球 2 个交点、样条×样条 3 个极小/交点）** 与 **无解（`No solutions!`）**；
     2. 对**裁剪/有界**的平行线、同心圆、圆×轴线，不能直接对无限基曲线判平行，必须按裁剪区间投影交叠区分「一段重叠（无穷解） / 端点切接（1 个解） / 错开分离（端点最小解或无解）」（`extcc/bug26269_*` 与 `bug29712_2..43` 共 44 案全盯此契约）；
     3. 自由曲线 `ExtCC` 在非唯一全局最小（多个近零交点，如 `bug29858_04` / `bug32882`）时，需要找出**全部全局最小驻点**并去重，同时校验相邻解中点防止误把多解当平行或把真平行当离散点。

### ocad 路线决策
- **选定路线**：在 `ocad-geomalgo` 新增独立 `extrema` 模块，建立与 `ParamCurve3` / `ParamSurface` 端口同构的 **四件套分层极值引擎**（`ext_pc` / `ext_ps` / `ext_cc` / `ext_cs` / `ext_ss`）：
  1. **底层点投影基石（`ext_pc`、`ext_ps`）**：解析曲线（线/圆/椭圆/抛物/双曲）与解析曲面（平/球/柱/锥/环）全闭式逆与驻点，自由曲线/曲面用分段采样 + 有界阻尼 Newton 精化（供 `proj` 命令、并行边界投影、CS 端点/尖点补投共用）。
  2. **`ExtCC`（曲线×曲线）**：
     - Tier 1 解析闭式：线×线、线×圆（共面/平行平面 2D 降维 + 空间 4 次三角多项式根）、共面圆×圆（含同心、外/内切、双交点）、线×椭圆/抛物/双曲；
     - **裁剪平行/同心裁决器**（精确对齐参考 `PrepareParallelResult` 契约）：处理线×线、同心圆×圆（含反方向 `lmirror` 与 $\pi$ 对径扫描）、圆×轴线（端点投影容差边界）；
     - Tier 2 通用自由曲线（及非共面双圆、任意 `ParamCurve3` 对）：按曲线 $C^2$/$C^1$ 节点区间（或闭曲线 3 分）划分子域，每个子域对上结合 **Lipschitz/包围盒自适应 2D 分支定界 + 多起点有界 LM-Newton 精化**（直接操作 `ParamCurve3`，无需转 NURBS）+ 空间去重 + 相邻解中点并行检验，确保既不漏多交点（`bug29858_04` / `bug32882`）又不误报平行（`bug29465`）。
  3. **`ExtCS`（曲线×曲面）**：
     - Tier 1 解析闭式：线×平面/球/柱、圆×平面/球/柱（含圆×球：同轴平行判据 + 球面截圆降维至圆×圆，全覆盖 `bug29426_*` 与 `circ_sph_*` 四大压力集）、双曲×平面；解落出域时按参考契约补测曲线有限端点投影；
     - Tier 2 通用 `ParamCurve3 × ParamSurface`：线×有界曲面先按曲面盒裁线区间；一侧为解析二次曲面时降维为 1D（曲线 $t \mapsto d(C(t), S)$，借 `ext_ps` 精确闭式）；一般对采用多分辨率网格粗筛（闭曲线/样条分段）+ 3D 有界阻尼 Newton / BFGS 精化 + $C^1$ 尖点补投。
  4. **`ExtSS`（曲面×曲面）**：
     - Tier 1 解析闭式：平面×平面（平行判 `IsParallel` + 平面距）；
     - Tier 2 通用 `ParamSurface × ParamSurface`：双面评估网格粗找最小/最大种子 + 4D 阻尼 BFGS / 有界 Newton 精化 + 周期回绕与域过滤。
- **不选的路线与理由**：
  - 不选「把解析曲线/曲面统一转 NURBS 走单一细分器」：丢失无限域、退化平行/同心语义无法准确判定，且圆×球千次循环性能与近轴精度受损（popkern PK-737 实证）；
  - 不选「纯随机 PSO」：不可复现（违反确定性纪律），用确定性子区间网格 + Lipschitz/盒分支定界 + LM-Newton 替代。
- **对标与验证口径**：
  - 工具化 `cargo xtask probe-ext` 从本地 DRAWEXE 抓真值（`temp/ext-truth/*.json`）；
  - 随库钉测 `crates/ocad-draw/tests/pin_ext_truth.rs` 钉住距离、解计数、平行标志、曲线/曲面隶属残差；
  - 主轨验收 `lowalgos/extcc`、`lowalgos/extcs`、`lowalgos/extss` 逐格过绿线。

> *路线已定稿（2026-12-14），精炼摘要与参考出处同步落入 `docs/tech-selection.md` §32。*

---

## 3. 面窗口：修剪数据存储、UV 域求取与求交结果的裁剪（2026-12-14，lowalgos 求交线切片 I4）

**调研问题**：`ocad` 的拓扑把 face 边界存成 loop 上的 edge use（无 pcurve），求交引擎输出的是无限载体的全曲线；面窗口（face UV 限制域）应当怎么来——Rust 开源内核各自如何存储面的修剪数据（pcurve）、如何求面 UV 窗口、如何把求交曲线裁剪到面窗口内？

| 内核 | 修剪数据存储 | 面 UV 域求取 | 求交结果的面限制 | 源码出处（已核实） |
|---|---|---|---|---|
| **OCCT** | pcurve 按 edge 存多行 representation（`BRep_CurveOnSurface`，每邻接面一行：2D 曲线 + 支承面 + location + 范围） | `BRepTools::UVBounds` = 对面的全部边 pcurve 求 2D 包围盒（`Bnd_Box2d` + `BndLib_Add2dCurve`，盒跨周期缝时扩到自然域并做闭合性采样验证） | **FF 阶段只用 UV 矩形**：`IntTools_FaceFace` 把 UVBounds（经 `CorrectPlaneBoundaries`/`CorrectSurfaceBoundaries` 缝收紧）`Load` 进曲面适配器，`IntTools_TopolTool` 就是矩形域（wire 不装入）；解析线裁剪 = `PutPointsOnLine` 把面边界穿过求交线的点投成分裂顶点 → `GeomInt_LineConstructor` 在顶点切分、逐段中点对两个矩形域分类（`AdjustPeriodic` 处理周期回绕）→ 每个有效段一条输出曲线（圆/椭圆跨 0 段拆 `[f,2π]+[0,l]`）；面内孔的精确修剪在 PaveFiller blocks 下游 | `IntTools_FaceFace.cxx` L395-546/MakeCurve L695-1846, `GeomInt_LineConstructor.cxx` L114-733, `BRepTools.cxx` L64-360, `IntAna_QuadQuadGeo.cxx` L1324-1344 |
| **rcad-pro**（OCCT 1:1 移植，只读） | 同 OCCT：`Arc<Curve2d>` 按 edge 多行 representation，`BRep_CurveOnClosedSurface` 双 pcurve 行 | 同 OCCT：`brep_tools_uv_bounds` 1:1（`BndBox2d` + 周期展开 + B 样条闭合性采样验证） | 同 OCCT：`face_face.rs` 把校正后 UV 窗 `load_with_window` 进适配器；`face_make_curve.rs` 1:1 移植 LineConstructor（中点矩形分类 + 域参数钳位 + `parameter_out_of_boundary` 顶点微调）；注意 rcad 注明 FF 阶段 DS 分类器尚不可靠，域分类走 UV 矩形 | `rcad-brep/src/brep_adaptor/brep_adaptor_kernel.rs` L72-360, `rcad-algo/src/bop/int_tools/{face_face.rs,face_make_curve.rs}` |
| **SolidCore** | 求交曲线自带双侧 pcurve（与 3D 曲线**同参数同节点向量**逐段三次样条，invariant 5）；精确闭式曲线先无 UV，随后由 3D 曲线向面**投影拟合**补齐（`cylinder_section.rs` 精确臂则直接生成） | UV 曲线被 invariant 6 钉在自己的面域内（跨缝处切开） | `face_intersect` 对每条交线对两个面分类，**保留在两面上都在面内/面上的区间**；区间再 imprint 成边；边界种子 = 一面自然边界曲线与另一面求交 | `docs/ssi.md` §4.2/§4.3/§4.6, invariant 5/6 |
| **geop** | pcurve 挂在 **coedge** 上（radial-pair 拓扑，每面一份 UV 边界段；退化段 pcurve-only，无 3D 边） | `Face = { surface, outer, holes }`；域判定走 loop pcurves（精确有符号面积/采样多边形），不求矩形盒 | 求交 branch 在裸 NURBS 上行走，**面包含性由调用方裁决**（booleans 的 `face_contains`），分支端点 = 面内顶点 | `geop-core-topology/src/{coedge.rs,uv_loop.rs,face.rs}`, `geop-core-geometry/src/intersection/branch.rs` |
| **Workpiece** | pcurve 挂在 **coedge** 上（Body→Lump→Shell→Face→Loop→Coedge→Edge，头部注释明示 "Coedge … carries the pcurve of that use"；锥顶/球极走 pcurve-only coedge） | 统一 NURBS 面，域 = pcurve 环 | 求交/追踪以 coedge 环为面域真值 | `core/src/world/topo/entity.rs`（文件头架构注释） |
| **brepkit** | **(edge, face) 键控 pcurve 中央注册表**（拓扑侧表）——明示动机："avoids modifying the `OrientedEdge` struct (which is `Copy`) and follows a relational design" | Face 持 `FaceSurface`（解析五种/NURBS）+ wire 环 | 布尔的 face splitter 以 pcurve + 采样分类 | `crates/topology/src/pcurve.rs`（文件头）, `crates/topology/src/face.rs` |
| **Fornjot** | 每个半边在其面上有一条 `Path<2>`（UV 内直线/圆，几何层按 (half-edge, surface) 缓存） | `Face = surface + Region(exterior cycle + hole cycles)` | 面域 = 环的包含性（绕向 + 分类） | `crates/fj/src/core/topology/objects/{face.rs,half_edge.rs}`, `crates/fj/src/core/geometry/{geometry.rs,path.rs}` |
| **barocss**（TS 参照） | pcurve 挂 coedge（按 coedge 采样 UV 域，默认 9 点/段） | 采样框 | tolerant SSI 后按 coedge pcurve 分类 | `packages/…/tolerant-ssi-boolean.ts` L294-305 |
| **vcad** | 无 pcurve 修剪模型（解析臂 + 网格 CSG 兜底；真实交线标记 unrepresentable） | — | — | `crates/vcad-kernel-booleans/src/ssi.rs` |

### 行业收敛与关键观察
1. **修剪数据全部是"每面一份的 UV 边界"**：五家真实 B-rep 内核（OCCT/rcad-pro 按 edge 多行 representation、geop/Workpiece/barocss 挂 coedge、brepkit (edge,face) 侧表、Fornjot 半边 Path<2>）没有任何一家在运行时纯凭 3D 几何反推面域——pcurve 是一等数据。其中 brepkit 的 **(edge,face) 键控侧表**形态明确服务于"保持 edge-use 结构 Copy/轻量"的约束，与 ocad-topo 现状同构。
2. **求交阶段消费的是 UV 矩形，不是精确修剪域**：OCCT FF 明确把 UVBounds 矩形 Load 进适配器（TopolTool 不装 wire），面内孔的精确分类留给 PaveFiller blocks；SolidCore 的 face_intersect 也只做"区间是否在两面上"的分类。求交线裁剪的公认形态 = **边界穿越点分裂 + 区间中点（双侧）分类 + 每有效区间一条曲线**。
3. **精确曲线的 UV 表示可以后补**：SolidCore 对精确闭式曲线先不带 UV，随后由 3D 曲线向面投影补 trim——投影是可接受的补数据手段（对解析载体是闭式逆，无拟合误差）。
4. **参考的圆柱×锥解析臂只解同轴特例**（`IntAna_QuadQuadGeo(Cyl,Con)`：同轴 → 两圆；一般位 → `NoGeometricSolution` 回落行走层）。bug29807 参考输出的"过锥顶两支锥母线"来自**行走层按窗口裁剪无限交环**：无限环被圆柱面 v 窗 [5.5,10] 裁出近顶点两弧（实证：参考 `Tolerance Reached=0.000153`、两支各长 4.589、共享锥顶端点）。ocad 当前输出 [0,427] 全环未裁——同族 bug27079 同症。

### ocad 路线决策
- **选定路线（I4）**：
  1. **面 UV 窗口按需推导**（Route C）：`face_uv_window` = 对面的 loop 边 3D 曲线向面载体投影采样求 bbox（解析载体闭式逆，样条载体采样投影），周期轴按参考 `AddUVBounds` 意图跨缝扩到自然域；无修剪数据（构造面）回落自然域。零拓扑改动。
  2. **bopcurves 把两面窗口填进 `CarrierSurface.window`**（该字段与 `SurfacePort::window` 通路已存在，此前被 `window: None` 丢弃）。
  3. **求交输出按双窗口裁剪**（参考 LineConstructor 意图）：对每条 SectionCurve 求其在两面上的 UV 参数路径（解析载体闭式逆；行走样条逐点），求"双侧同时在窗"的参数区间集合，每个区间一条输出曲线（解析曲线切弧、样条切子段）；窗口缺省（None）不裁，`intersect` 命令与既有钉测不受影响。
  4. 后续片（pcurve 成为承重数据的布尔/pave 片）按 brepkit 形态补 **(edge, face) 键控 pcurve 侧表**（ocad-brep Body 层，brep 读取器已解析 Curve2ds 表与 edge 行，按支承面索引匹配即可填充），届时 `face_uv_window` 换数据源不改消费端。
- **不选的路线与理由**：
  - 不选本次即落 per-use pcurve 拓扑改动（geop/Workpiece 形态）：ocad-topo `EdgeUse` 是 `Copy`，改成挂 pcurve 波及 wire/boolean/healing 全线，超出 I4 语料目标；brepkit 侧表形态留作后续片。
  - 不选"求交阶段做精确修剪域分类"：调研一致表明 FF 阶段只消费矩形，精确域属下游 blocks。
- **对标与验证口径**：bug29807_i1001 计数门（NbCurv=2，双侧窗口裁出两弧）；`cargo xtask probe-intss` 扩面对 specimen（restore+explode+bopcurves 捕获 count/容差/端点）；随库单测钉窗口裁剪语义（窗口内两弧、窗口外全曲线不变、周期缝回绕）。

> *路线已定稿（2026-12-14），精炼摘要与参考出处同步落入 `docs/tech-selection.md` §36。*

---

## 4. 内核架构与工程机制：SolidCore 结构重写版 scx 设计对照（2026-12-15）

**调研问题**：scx 从 SolidCore 固定提交出发重做 crate 结构与内核机制，它在分层、体数据模型、容差、错误、确定性、测试与真值上的规则，哪些可作为 ocad 的对照参照，哪些与 ocad 现行需求已一致或存在分歧？

**核对范围与版本**：仓库 `tangency-labs/scx`，main 截至 2026-12-15；只读其 `README.md`、`docs/{01-architecture,02-testing,03-upfront-planning,06-licence-and-source,07-conventions,08-glossary,09-tolerances,14-missing-from-solidcore}.md` 与 `layers.txt`（未逐行审阅 crate 源码，规则以文档自述为准）。scx 的 solidcore pin 为 `03e16c9`（2026-11-26，镜像树 `3775da4b28`），README 成绩截至 `3924c3e4`（2026-11-30）；本仓库 `corpus-work` 核对的 solidcore 提交 `2e85e57`（2026-12-13）更晚，两者数字不可直接拼接。

### 4.1 机制对照

| 机制 | SolidCore（scx 文档所记问题） | scx 的规则 | 与 ocad 的关系 / 参照点 | 出处（scx） |
|---|---|---|---|---|
| crate 分层 | 单一 kernel crate，`&mut Kernel` 贯穿 89% 函数，26 个修正开关，全局可变状态 | 37 库 crate / 11 层，仅依赖下层，`cargo xtask layers` 含 dev-dependencies 强制；几何层不知拓扑；特性族独立 crate 只依赖核心 | 与需求第 6 章分层、单向依赖同向；`layers.txt` 把 testkit/difftest/bench 也纳入分层，可作为 `cargo xtask layers` 检查项的形态参照 | `01-architecture` §1, `layers.txt` |
| 体数据模型 | `Brep` 可变；五种 body 类型跨仓重复；use 记录占体字节 71–80%；几何带 owner 指针回拓扑 | `Brep` 不可变 + 按面 `Arc` 共享；唯一可变 `Draft`（COW）；`finish` 检查结构、打 resolution 戳、重建 body cells 并返回 `Changes`；面记录内含 loop 列表和两个面侧，边存径向邻接，无 `VertexUse`/`LoopUse`；id 稠密 `u32` 永不复用、跨存取保留，压缩只能显式 `Brep::compact` | 与 TS-17（不可变体）一致；scx 把"逐面共享 + 本地编辑的 `Changes`"定为不能后加的设计铰点，ocad 现行 TS-17 为体级粒度，可在 M1 细化粒度时对照；id 不复用/存取保留与需求 4.14 稳定命名同向 | `01-architecture` §2, `07-conventions` §8, `08-glossary` §1–2 |
| Cell / memo | 读操作会改体（树构建 393 次写体、用 2×gap 放大容差）；`&Kernel` 上挂 `Cell`/`RefCell` memo；缓存键含 `k.tolerances` | 区分 **Cell**（随体值存储的一次性派生值，纯函数且读取集写在类型里；任何写路径清空，`finish` 重建 body cells）与 **Memo**（`Scratch` 中可丢弃，按输入内容键控）；读操作绝不写体 | 直接支撑需求 5.3 确定性与 4.18 事实层：缓存不是隐藏状态，也不能改结果 | `01-architecture` §3, `08-glossary` §3–4 |
| 容差 | 体/面/边/顶点各带 tolerance，同一字段兼作 accuracy 与 resolution；20 点采样 gap 放大；体容差取结果两者较大 | **Accuracy**（每实体，已证明偏差上界，来自证书，构造不放大）与 **Resolution**（每文档一个，由 `Document` 持有，改它只能走 `rebase`；`Brep` 只带 resolution 戳，不匹配则 `Refused(ResolutionMismatch)`）二分；无体容差、无角度容差；重合判据 `max(res, acc₁, acc₂)`，求交间隙 `acc₁ + acc₂`；`Cert {claim, bound, method, reads}` + `Basis`；仅导入数据且被包络的 gap 可 raise 并记录 | 与需求 4.18 已确认的混合方案（事实层偏差 + 可替换策略层）同构，并给出更具体的类型边界与判定式；注意 scx 把基准放 `Document`、无角度容差、无体容差，而 ocad 4.18 仍保留角度容差类别与方案层接口，M1 定接口时应对照；`Cert` 可作为 4.16 证书的数据形状参照 | `09-tolerances` §3–6, `01-architecture` §4 |
| 约定 | 角度/弧度混用 692 处；面 `uv_domain` 实为曲面全域；平面 frame 导入时重导；容差常量散落 6 处 | 单位 mm、仅 `f64`；内部全弧度（`Angle`）；每曲线/曲面唯一自然参数，edge 存自然区间，face 存由 trim 求得的 `uv_box`；loop 相对自然法向，face 侧 `outward` 独立；`Frame {origin, x, z}` 右手系原样保存、矩阵列向量；常量集中于 `num::consts`，无哨兵值，NaN 必走拒绝分支，排序 `total_cmp` | 多与需求 4.16/4.18 及 TS-10/TS-11 同向；"face `uv_box` 派生而非存曲面全域"与竞品调研 §3 的面窗口结论一致；无哨兵/NaN 拒绝分支可作编码规范素材 | `07-conventions` §1–6 |
| 错误 | 单一 `SolidError` 混合拒绝、缺陷与状态码 | 每 crate 一错误类型；按原因类型归五类 `Refused / Unsupported / Exhausted / Cancelled / Defect`（`ErrorKind` 由类型算出而非存字段）；类型化 cause 链与 `Remedy` 数据；部分成功显式 `Items`/`Skip`；库代码不 panic，缺陷走 `Defect` | 直接对应需求 5.4（全 `Result`、零 panic）与 4.16 拒绝语义；五分类与结构化 `Remedy` 可作 ocad 诊断接口的参照 | `01-architecture` §5, `08-glossary` §4 |
| 确定性 | 结果依赖历史：体面顺序改变使 380/474 导出变化；`HashMap` 随机序；线程错误取最先失败；平台 libm | 同输入同 `Document`/`Settings` 得同 bits（任意 worker 数、缓存状态、调用顺序、存取）；固定哈希；排序键含 id；归约按 id 序；每操作 `Rng(mix(seed, op_id, entity_id))`；`mul_add` 仅限 `num::eft`；禁 `thread_local!`/可变 static；自有 `fmath` 超越函数；`Executor` 可插拔（默认串行）；CI x86_64 位一致 + aarch64/wasm32 hash 腿 | 比需求 5.3 更强（跨平台位一致 vs 几何属性 1e-9 + 细分逐字节）；是"若要提升 5.3 口径"的现成蓝本；`fmath` 与 TS-11 的纯 Rust `libm` 思路一致但更激进（自有实现） | `01-architecture` §8, `07-conventions` §7, `02-testing` §6 |
| 测试与真值 | 283 个 golden unit、591,833 行、168 MB；97% 只有 256 项块和；golden 由 Rust 输出自 bless，会 bless 无效体；案例可重抽输入直到核接受 | 取消 dump 金样；真值优先：精确/高精度参考、闭式、不变量、代数律、蜕变关系；`scx-difftest` 仅作烟雾报警（1e-12 相对容差，体按结果比较：同构、面积/体积、双向距离、有效性）；每个缺陷回归钉性质；确定性矩阵（跑两次、冷/热、1 vs 3 worker、存取往返）、lint/scan 禁破坏确定性的写法；工作计数门（>10% 需说明） | 与本仓库 `corpus-work` 直接相关：solidcore goldens 的体量与缺陷是"只作输入/不作 oracle"的实证；scx 的"把旧输出当输入生成性质断言"用法可借鉴；与需求 5.6（真值、性质、确定性）同向 | `02-testing` §1–9, `09-tolerances` §8 |
| 正确性/许可 | solidcore 派生自 NVIDIA SMLib（Apache-2.0）；逐文件保留衍生头 | scx Apache-2.0 整库；其余内核只读不抄，copyleft（OCCT/CGAL/SISL）仅读文档与论文；测试数据仅宽松许可 | 按需求 5.7，scx 属"可读可移植"档，但我们的纪律是"参考不复制"；且 scx 自身说明其从 solidcore 搬来的部分不能再以 MIT 发布（NVIDIA 权利），若未来引用须走 Apache-2.0 署名/NOTICE/改动说明 | `06-licence-and-source`, `README` |
| 现状与缺口 | — | 布尔语料 176 建对 / 111 unsupported（其中 98 带 NURBS 面）/ 0 错；CAD acid tests 22/72 阶段（pin 49/72）；blend replay 159/239 built；NURBS 布尔/细分不支持；变半径与 G2 圆角精度缺口；草图不全 | 说明它是重写初期状态，不是成熟替代；对标数字不能直接用于评估 ocad，但可作为"重写初期如何用真值 + 拒绝控制错体"的案例 | `README` Status/Known gaps, `14-missing-from-solidcore` |

### 4.2 关键观察

1. **结构重写而非算法重写**：scx 明确算法知识来自 solidcore（Apache-2.0，允许搬运并保留署名），重做的是 crate 边界、数据模型以及容差/错误/确定性纪律；因此它的覆盖数字下降（acid 49→22）是覆盖面下降，不是能力退化，并以"带名拒绝而非错体"约束质量。
2. **真值与 pin 分账**：`scx-difftest` 只作烟雾探测，发现差异由闭式/高精度/不变量裁定谁错；pin 缺陷用输入谓词豁免且每次对真值复查。这与 `corpus-work` 对 solidcore goldens 的处理方向一致，并给出"把 goldens 当输入生成性质断言"的省力用法。
3. **容差二分是硬约束**：accuracy（事实、证书、永不为了过检而放大）与 resolution（文档级策略、重合阈值）分开，并把 `Cert` 的 claim/bound/method/reads 做成数据，使"为什么这个实体在这个误差内"可审计。
4. **确定性要从第一天做**：固定哈希/排序/归约/随机流、无环境状态、`mul_add` 与超越函数收口、CI 跨平台 hash 腿；这些是事后难以回填的设计约束。
5. **局部性靠不可变 + 逐面共享**：未改动的面用 `Arc` 保留连同 cells 与证明；`Changes` 显式报告替换/新建/合并/删除；与"保留体级不可变、后续细化粒度"的路线可对接。

### 4.3 对 ocad 的参照结论

- **已一致、可直接对照的**：分层与单向依赖、不可变体 + `Changes` 溯源、事实/方案两层容差、证书化误差界、无 panic + 类型化拒绝、真值与确定性测试、宽松许可只读参照。
- **M1 细化接口时应参考的差异**：
  - 容差：scx 无体容差、无角度容差、resolution 单文档值、重合判据 `max(res, acc₁, acc₂)`、求交 gap `acc₁+acc₂`、导入 raise 必须有包络并记录；ocad 4.18 仍保留角度容差与方案层接口，需决定吸收其中哪些具体形状。
  - 确定性：scx 目标为跨平台位一致并自带 `fmath`；ocad 5.3 当前口径是几何属性 1e-9 + 细分逐字节，若未来收紧需评估 `fmath`/排序/归约的全线成本。
  - 粒度：scx 从一开始按面 `Arc` 共享并强制 `assert_kept`；ocad TS-17 目前是体级不可变，局部编辑热路径出现后可参考其结构。
  - 诊断：五类 `ErrorKind` + 结构化 `Remedy` + 部分成功策略可直接作为 `ocad` 错误类型设计的对照稿。
- **不照搬的**：scx 目前覆盖面明显低于 solidcore（NURBS 布尔/细分、blend 角、acid 等），其功能清单不能替代 OCCT 对标矩阵；其 pin 与成绩日期也早于本仓库的 solidcore 核对点。

> *调研记录（2026-12-15），只读 `docs/` 与元数据，未逐行审阅 scx crate 源码；后续若把其具体机制用于实现决策，按规则 6/7 补源码行级出处与 `tech-selection` 条目。*

---

## 5. STEP 读写（STEP Exchange / AP203·AP214·AP242，2026-12-15）

**调研问题**：`ocad-step` 的读写层应按什么架构与行为口径实现，才能在保持自研分层（TS-24）的同时，满足“STEP 能力与 OCCT 兼容”的要求？具体核对：Part 21 解析形态（流式/整文件/惰性参数）、几何与拓扑映射（`same_sense`、边范围投影、周期/闭合调整、`VERTEX_LOOP`、pcurve/seam）、单位与容差/修复、装配与名称颜色、写出协议与去重，以及各参照实现可移植的边界。

**核对范围**（本地源码只读；未逐行处显式标注）：
- OCCT 8.0.2：`src/DataExchange/TKDESTEP`（`STEPControl`、`StepToGeom`、`StepToTopoDS`、`StepData`、`StepBasic/Geom/Shape/Repr/Visual/DimTol`、`RWStepAP203/214/242`、`STEPCAFControl`、`STEPConstruct`、`XSAlgo`）；`TKXSBase` 与 `ShapeProcess` 相关路径只在调用点核对。
- SolidCore（`temp/face-window-survey/repos/solidcore` 快照）：`crates/solidcore-step`（约 2.5 万行，含 `read.rs`/`topology.rs`/`assembly.rs`/`units.rs`/`validation.rs`/`material.rs`/`write*`）、`solidcore-step-export`、`solidcore-cadir` 与 `docs/import-assembly.md`。
- rcad-pro 的 `rcad/libs/rcad-step`（约 3.8 万行含测试与 writer；MIT OR Apache-2.0，作者自有、明确可照搬；本次按用户 2026-12-15 指令改按**可移植底稿**处置，替代 roadmap §10 原“只读参照”结论）。
- Rust 同类：cadrs（`cadrs_kernel/src/native/step.rs`、`exchange.rs`）、popkern（`popkern-io/src/step`，约 2.36 万行）、springrep（`src/step`，约 2.5 万行含测试）、Workpiece（`ops/step`，约 0.83 万行）、brepkit（`crates/io/src/step`，约 0.79 万行；AGPL，仅只读）；scx 文档（`temp/scx/data/docs`）只列规划；truck-stepio 0.3.0 无本地源码，只引 `temp/corpus/step/repo/results/RESULTS.md` 的语料成绩。
- 本项目基线：`crates/ocad-step`（lexer/parser/geom/assembly/brep）、`temp/corpus/step/report/import.tsv`（27 部件：解析映射 27/27，建体 13 成功/17 失败）。

| 实现 | 解析与架构 | 读取覆盖面 | 拓扑翻译 / 修复 / 容差 | 装配与元数据 | 写出 | 关键出处（已核实） |
|---|---|---|---|---|---|---|
| **OCCT 8.0.2**（LGPL，行为真值，只读） | EXPRESS schema 生成的 `StepData` 实体 + `RWStep*` 读写；`STEPControl_Reader::ReadFile`/`ReadStream` 加载到工作会话，`TransferRoots` 按迁移图转换；`STEPCAFControl_Reader` 在 XDE 文档上读装配与呈现 | AP203/214/242；全部 STEP 几何实体（线/圆锥曲线/样条/裁剪/扫掠面/偏移面等）；`MANIFOLD_SOLID_BREP`/`BREP_WITH_VOIDS`/壳/面模型/装配；`VERTEX_LOOP`、`POLY_LOOP`、`EDGE_LOOP`；参数曲线与缝线 | `StepToTopoDS_TranslateEdge`：`EDGE_CURVE.same_sense` 交换起止顶点；顶点投影到 3D 曲线定参数 + `StepToTopoDS_GeometricTool::UpdateParam3d`（周期/闭合/样条调整）；`TranslateFace`：`VERTEX_LOOP` 按面类型分派（球/样条/回转单环取自然域，环面忽略，平面忽略，其余生成退化边闭合环），bound 方向与 `same_sense` 组合；`STEPControl_Reader` 默认 `FixShape` shape processing；单位/不确定度经 `StepData_Factors`（`LengthFactor`/`PlaneAngleFactor`） | `STEPCAFControl_Reader` 开关：颜色(Col)、名称(Name)、层(Layer)、属性(Props)、SHUO、GD&T(PMI)、材质(Mat)、视图；装配经产品链 + NAUO + IDT 得实例放置 | `STEPControl_Writer`/`TopoDSToStep`/`STEPCAFControl_Writer`；AP203/214/242；OCCT 8 导出去重（项目需求 1.3 吸收点）；`ReadStream` 支持文件流输入（未核实是否按记录分块） | `STEPControl/STEPControl_Reader.hxx`（ReadStream/GetDefaultShapeFixParameters）、`STEPControl_Reader.cxx:864-867`、`STEPCAFControl/STEPCAFControl_Reader.hxx:107-221`、`StepToTopoDS/StepToTopoDS_TranslateEdge.cxx:315-445`、`StepToTopoDS_GeometricTool.cxx:227-399`、`StepToTopoDS_TranslateFace.cxx:572-756`、`StepToTopoDS_TranslateVertexLoop.cxx:62-104` |
| **SolidCore**（Apache-2.0，宽松参照） | 共享 `solidcore-record::step::p21` 读交换结构成实体表，`solidcore-step::read` 把几何实体映射为记录曲线/曲面，`topology` 组装 B-rep，`assembly` 做面/边/缝线/容差与证书检查；输入防御性边界明确（嵌套深度 12、控制点 1M、坐标 1e9、次数 32）；`solidcore-cadir` 为另一中立模型读取器 | 几何：解析曲线/曲面、B 样条、裁剪/复合/扫掠/回转/偏移、pcurve、曲面曲线；拓扑：`MANIFOLD_SOLID_BREP`/`BREP_WITH_VOIDS`/`SHELL_BASED_SURFACE_MODEL`/`FACETED_BREP`/闭开壳/`ORIENTED_*`；单位上下文与不确定度；产品/装配；材质（名称+密度）与几何验证属性（体积/面积/中心） | `assembly.rs` 按固定顺序：合并重复边、补球面/缝线面、裂极点边、翻转周期面 frame、生成 pcurves（闭式或拟合）、检薄片/重合边、选定外环、合并单点相接环、提升边/顶点容差、共享边奇偶性修复壳方向、体积包络认证壳朝向、结构+几何一致性检查；失败按面带名拒绝，STEP 读取器最多 8 次去掉拒绝面重读为开放面（拒绝而非错体） | 产品链、NAUO + IDT 实例变换；外壳/面/实体颜色、层；材质名称与密度；读取 geometric validation properties 并与实际体比对给警告；单位换算到 mm/弧度并保留文件不确定度 | `solidcore-step` 写几何与拓扑，`write::product` 写 AP242 产品/装配/名称/颜色/层/材质，相同几何实体去重、id 从 `#1` 稠密分配；`solidcore-step-export` 为另一导出入口（映射到 SolidCore 体） | `solidcore-step/src/lib.rs`、`read.rs`、`topology.rs`、`assembly.rs`、`units.rs`、`validation.rs`、`material.rs`、`write/product.rs`；`docs/import-assembly.md` |
| **rcad-step**（MIT OR Apache-2.0，自写代码，可照搬） | 自写字符串/字符级扫描 `parse_entities` → `ParsedStep` 实例表（含复杂实例分组、单位/颜色/产品/装配/样式/材质相关表），再两阶段构建 B-rep；另提供 `parse_string_reporting_unmapped` 报告未识别实体；`parse_reader` 把整个 reader 读成字符串（非增量流式） | 关键词覆盖（`lib.rs:5480-5850`）：点/方向/矢量、2D/3D/1D 放置、LINE/CIRCLE/ELLIPSE/HYPERBOLA/PARABOLA/OFFSET_CURVE_3D/B_SPLINE_CURVE_WITH_KNOTS/TRIMMED_CURVE/GEOMETRIC_CURVE_SET、SURFACE_CURVE/SEAM_CURVE/PCURVE、五种解析面 + SURFACE_OF_LINEAR_EXTRUSION/SURFACE_OF_REVOLUTION/OFFSET_SURFACE/RECTANGULAR_TRIMMED_SURFACE/B 样条面、VERTEX_POINT/EDGE_CURVE/ORIENTED_EDGE/EDGE_LOOP/VERTEX_LOOP/POLY_LOOP、FACE_BOUND/FACE_OUTER_BOUND/ADVANCED_FACE、CLOSED/OPEN/ORIENTED_CLOSED_SHELL、MANIFOLD_SOLID_BREP/BREP_WITH_VOIDS/SHELL_BASED_SURFACE_MODEL/COMPOUND/COMPSOLID、SI/CONVERSION_BASED 单位、UNCERTAINTY、COLOUR/STYLED_ITEM、PRODUCT/SDR/NAUO 等 | 与 OCCT 对齐的关键语义：`ensure_edge_topods` 用顶点在曲线上的最近点参数（非自然域）并调用 `update_param_3d` 做周期/闭合/B 样条调整，再按 `same_sense` 交换 range；`translate_face` 处理 `VERTEX_LOOP`（球/样条/回转单环自然域、环面与平面空线、其余建退化边）；pcurve 从 `SURFACE_CURVE`/`PCURVE` 解析并处理缝线双 pcurve、同参数与检查；`parse_string` 默认调用 `apply_default_read_healing`（对齐 OCCT 默认 `FixShape`，含容差/不确定度精度） | 单位换算（SI 前缀 + conversion_based，含 inch/degree）、不确定度、颜色样式、产品定义/FORMATION/SDR/NAUO 装配元数据；`StepDocumentMetadata` 输出协议提示与产品信息；装配变换目前只读父子关系/元数据，写出时把变换烘焙进坐标（与 OCCT IDT 语义分歧已记录） | `StepWriter`：`StepProtocol::{Ap214, Ap242}`（默认 AP214，未见 AP203 选项）、header/options、颜色与通用属性、AP242 元数据（GD&T/视图/注释等）、流式 `Write`；有位置敏感的去重与复杂实体写出；writer 测试覆盖 location/元数据 | `lib.rs`（`StepReader`、`parse_entities`、`ensure_edge_topods`、`translate_face`、`update_param_3d`、`apply_default_read_healing`）、`shape_healing.rs`、`step_validate.rs`、`writer/mod.rs`、`writer/{p21_face,p21_geometry,p21_schema,p21_style}.rs`、`attrs/`、`healing.rs` |
| **cadrs**（纯 Rust） | 原生内核自有交换层：`native/step.rs` 读取为 `ReadModel`（parts/occurrences/colors/names），`exchange.rs` 负责部件拆分、并行按体修复、颜色等；另有 `import.rs` 的文档导入流程 | STEP AP214 读入/写出；实体/壳/面；颜色到面颜色与实例颜色；装配产品一个 assembly product 含实例；解析/建模函数覆盖几何子集（未逐项核对） | 读入后逐部件 `check()`，仅当 `same_parameter` 修复后问题减少才替换；坏引用/尺寸问题直接报错；按部件并行修复（可取消、进度回调） | 名称、部件颜色/面颜色、实例放置与名称；无装配时每部件一个 identity occurrence | AP214 写出（`write_colored`/`export_model`）；实例写为装配产品；面颜色 style 回写 | `cadrs/crates/cadrs_kernel/src/native/{step.rs,exchange.rs}`、`cadrs_core/src/import.rs` |
| **popkern**（开源） | `step/parser`（tokenizer/entities/graph/types）+ `step/schema`（实体 schema/registry/topology/product/units/presentation）+ `mapping`（geometry/pcurves/placement/product/shape_reach/topology）+ `import`/`export`/`healing`/`serializer`；带诊断日志与阶段（Parse/Resolve/Map/Heal） | AP203/AP214（导入配置有对应修复预设）；几何解析面/扫掠面/有理 B 样条、pcurve、平面/一次/二次/样条曲线；产品结构、单位、颜色呈现；导入选项支持容差覆盖、首选表示类型、产品过滤、修复级别、非流形壳按片或整体 | 文件不确定度用于加宽裁剪容差但仍以严格默认值为主（注释记录避免接受 OCC 2e-3 pcurve 误判）；trim allowance、顶点/边间隙提升容差；`same_parameter.rs` 检查；healing 分级 Basic 等；非流形壳可拆片或保留 general body；诊断记录不硬失败 | 产品/装配、单位上下文、presentation（颜色）；解析器保留实体图供诊断；文档含 products/shapes/units | 写出选项：schema（AP214 默认）、行宽、保留原实体 id、Gregory 曲面形态；声明保持解析曲面精确、B 样条原样、pcurve 同参数；`export_*` 覆盖缝线周期链、空洞、装配、presentation、公差 | `popkern/crates/popkern-io/src/step/{mod.rs,import.rs,export.rs,parser/,schema/,mapping/,healing/}` |
| **springrep**（MIT OR Apache-2.0） | 自写 `part21.rs`（头与 DATA 实体解析 + 字符串编码）、`geometry.rs`（几何到内核曲线/曲面，mm/弧度）、`read.rs`/`topology.rs`/`heal.rs`；读入按“焊合/检查/修复”流水线，带 `Ctx` 取消与进度 | AP214 读；AP242 三角化实体（`TESSELLATED_SOLID`/`TRIANGULATED_FACE`）读为体；解析曲线/曲面、NURBS、扫掠面；`MANIFOLD_SOLID_BREP`/`BREP_WITH_VOIDS` 与面级拒绝原因；支持单位换算；装配/产品名称与颜色 | 选项 `ReadOptions::strict`：严格模式只保留文件中自洽、无自交的实体（仍修正内向外壳/反向 bound）；默认模式焊合面成体、修复曲线/曲面、提升局部容差并报告 `healed`/`tolerant`/`crossed`/`rejected`/`turned_bounds`；拒绝体带 `#id: error`；放置关系不一致在文件不确定度内调整并报告 | 装配实体与面名称、部件/实例颜色、面颜色、源 STEP 面 id；`read_part` 合并触碰体的片 | AP214 写出（面带名称）、`write_assembly` 多部件与实例；`write_faces` 给回面顺序；`WRITER` 标识用于识别自身面名 | `springrep/src/step/{mod.rs,part21.rs,geometry.rs,read.rs,topology.rs,heal.rs,write.rs}` |
| **Workpiece**（MIT OR Apache-2.0） | `part21.rs` 一遍扫描仅找实例，参数惰性解析（B-rep 不用的记录不解析）；`geometry.rs` 把曲线/曲面转为 NURBS；`brep.rs` 按面在曲面上建区域与边界曲线；`assembly.rs` 产品放置；`export.rs` 写出 | AP203/AP214/AP242 B-rep；`MANIFOLD_SOLID_BREP`/`BREP_WITH_VOIDS`；平面/柱/锥/球/环/回转/线性拉伸/B 样条面；直线/圆/椭圆/B 样条曲线；任意长度单位；面绕满曲面（双向圆环）；AP242 无精确体时读三角化体；模块文档注明暂不读片体/线框及无缝合线的整圈 B 样条环带 | 不支持即带原因拒绝，不做猜测；输入防御与惰性参数解析；`import` 构造各面区域与边曲线，处理周期/缝/整圈面（`revolution.rs`）；`import_sheets` 入口存在但模块文档把片/线框列在后续 | `assembly.rs` 产品放置与结构读入（细节未逐行核实）；`lib.rs` 导出 `ImportStep` 操作接入内核 | `export.rs` 默认 AP214，所有曲线/曲面写为 B 样条（“every curve and surface a B-spline”）；单文件写出 | `Workpiece/ops/step/src/{lib.rs,part21.rs,geometry.rs,brep.rs,export.rs,assembly.rs,revolution.rs}` |
| **brepkit**（AGPL-3.0，只读） | 字符串按分号切记录再解析属性字符串，`StepBuilder` 重建拓扑；assembly 模块独立（单位、放置、实例上限/规模预算防指数膨胀） | 读：AP203/214/242 风格的 `MANIFOLD_SOLID_BREP`/`BREP_WITH_VOIDS`/`SHELL_BASED_SURFACE_MODEL`/`FACE_BASED_SURFACE_MODEL`；几何覆盖解析面/曲线 + NURBS；单位换算到 mm；装配按放置展开（同一形状多实例复制）；写：平面+线、NURBS 复杂实体；AGPL，代码与数据不可取用 | 顶点容差按文件单位构造并随放置缩放；`cover_curve_end_gaps` 与 B 样条边顶点间隙提升容差；`settle_tolerances` 只提升相关顶点；解析错误直接返回 `IoError`（细节未逐行） | 装配放置与实例上限；写 AP203 `ADVANCED_BREP_SHAPE_REPRESENTATION`/产品壳；颜色等元数据未见完整支持（未逐行核实） | `writer.rs` AP203（`FILE_SCHEMA('CONFIG_CONTROL_DESIGN')` 测试可见）；解析几何/线/NURBS 写出，兼容旧导出头的反向 bound/锥角标记 | `brepkit/crates/io/src/step/{mod.rs,reader.rs,writer.rs,assembly.rs,revolution.rs}` |
| **truck-stepio 0.3.0**（Apache-2.0） | 未取源码，仅据 `RESULTS.md` | `step-conformance` 上生成件/自由曲面/shop 分别约 21/28、0/4、60/76 通过（见 `results/RESULTS.md` 与 `docs/corpus-work.md` §12）；`bowl_01` 超时/偏差说明其 `step` 导入对壳模型与自由曲面覆盖有限 | 未核实 | 未核实 | 未核实 | `temp/corpus/step/repo/results/RESULTS.md` |
| **ocad-step（本仓基线）** | 已落层 1-2 增量 lexer + 流式 parser；映射器采用“实例表 + `finalize` 记忆化/环检测”的两段式（对齐 rcad-step 形状）；层 4 几何子集：解析面 + 有理 B 样条 + 结构记录；装配模块已有产品链/NAUO/IDT | 27/27 解析与映射；`ADVANCED_FACE`/`CLOSED_SHELL`/`MANIFOLD_SOLID_BREP`/`EDGE_CURVE`/`ORIENTED_EDGE`/`VERTEX_POINT`/`PCURVE`/`SURFACE_CURVE`/`FACE_BOUND`/`EDGE_LOOP`；缺 `VERTEX_LOOP`、pcurve 2D 几何、单位缩放、颜色/名称、`BREP_WITH_VOIDS`/壳模型建体、部分曲线类型 | `solid_body` 建体 13 成功/17 失败：face-domain 10 部件（只支持 Plane/Cylinder 环定向）、edge-range 4 部件（样条边用整域而非顶点投影）、`VERTEX_LOOP` 1 部件（cone_point_vertex）；另 `bowl_01` 为 `SHELL_BASED_SURFACE_MODEL` 未纳入实体统计 | 装配模型 `ocad-step::assembly`（PRODUCT/PRODUCT_DEFINITION/NAUO/CDSR+IDT，实例包围盒已验证）；名称颜色未映射 | 未实现（WP1.7）；TS-24 已定确定性/去重约束 | `crates/ocad-step/src/{lexer.rs,parser.rs,geom.rs,brep.rs,assembly.rs}`、`temp/corpus/step/report/import.tsv` |

### 行业收敛与关键观察

1. **解析是商品，兼容性语义在翻译层**：OCCT、rcad-step、SolidCore、popkern、springrep 都有独立 Part 21 解析器，但差异集中在边参数由顶点投影而非自然域、`same_sense` 交换拓扑方向、周期/闭合后 `UpdateParam3d` 调整、`VERTEX_LOOP` 按面类型分派（自然域/忽略/退化边）、pcurve/缝线合成、`FixShape` 默认处理、不确定度与容差传播。OCCT 与 rcad-step 在这些点上的行为逐项对齐（rcad-step 注释直接给出 OCCT 行为锚点），可直接作为本仓当前三桶失败（face-domain / edge-range / vertex-loop）的修复底稿。
2. **“拒绝带原因 + 有限降级”已成共识**：SolidCore 的 `assembly` 阶段按面名拒绝并最多 8 次去掉拒绝面重读为开放面；Workpiece 明言“不支持即拒绝、不猜”；springrep 区分严格/修复模式并报告 `rejected`/`tolerant`/`healed`。这与需求 K-08/4.16 的结构化失败一致；本仓 `solid_body` 当前只有“首错失败、无部分成功”的最小形态，后续应按面/体分层报告，而不是继续抛笼统字符串。
3. **单位与不确定度必须进映射层**：SolidCore 与 springrep 在读取时把长度/角度统一换算到 mm/弧度并读取文件不确定度；OCCT 用 `StepData_Factors` 做同一件事；本仓目前按文件原值读取（tech-selection §10 待定 12），`cylinder_inch` 虽能建体但几何数值仍是英寸值，属与 OCCT 兼容的实质缺口。
4. **整文件缓冲 vs 增量流式**：除本仓外，调研到的 Rust 实现（rcad-step `parse_reader` 读成字符串、SolidCore/popkern/springrep/Workpiece 均构建实例表/实体图）都至少缓冲实例表；OCCT 有 `ReadStream` 但同样先建工作会话。我们的层 1-2 增量 lexer/parser 是对 F-03 更强的形态，应保留；映射器可以按需流式装配（TS-24 待定 17）但不得为了照搬 rcad-step 而退回整文件字符串。
5. **pcurve/seam 是导入正确性的主战场**：成熟实现的拓扑阶段大量逻辑用于周期面缝线、极点退化边、pcurve 闭式/拟合与一致性检查（SolidCore `assembly.rs`、rcad-step `lib.rs` pcurve 段、OCCT `StepToTopoDS_TranslateEdgeLoop`）。本仓当前只用 3D 边环做域定向，尚未建 pcurve，`freeform_panel` 这类真实 NURBS 文件会在后续继续暴露缺口；应在 face-domain 修复后按 pcurve 链路推进。
6. **元数据/写出格局**：装配（产品链 + NAUO + IDT）、颜色/层/名称在 OCCT、SolidCore、rcad-step、springrep、popkern、cadrs、brepkit 都有实现；SolidCore 还读取材质与 geometric validation properties 做自检，并写 AP242 产品/装配/材质/层。写出协议上，成熟实现普遍给出 AP214/AP242 选项（rcad-step 无 AP203 选项，Workpiece 默认 AP214 且几何全转 NURBS，SolidCore 写 AP242 产品结构并可写几何 AP），去重与确定性（SolidCore 相同几何去重+稠密 id、稳定序）是共有工程要求。
7. **许可与可移植边界**：宽松许可且可改编者：SolidCore（Apache-2.0，需署名/NOTICE）、springrep/popkern（MIT OR Apache-2.0）、Workpiece（MIT/Apache 需核对仓库声明）、rcad-step（MIT OR Apache-2.0，作者自有，用户 2026-12-15 明确可照搬）；OCCT 只读行为参照，不抄代码；brepkit 为 AGPL 只读不取；truck 未取源码不作设计依据。

### ocad 路线决策

- **兼容性目标**：STEP 能力与行为以 **OCCT 8.x 的 STEP 读写**为对标基线（需求 1.3/F-01..F-05）：AP203/AP214/AP242、实体与壳（含 `BREP_WITH_VOIDS`、壳模型）、单位与不确定度换算、名称/颜色/层与装配结构、流式输入、默认修复/容差语义、写出去重与确定性、PMI 读写。OCCT 仅作行为真值，通过 DRAW 探针/对照测试核对，不复制源码（5.7）。
- **首选移植底稿改为 rcad-step**：按用户 2026-12-15 指示，`rcad/libs/rcad-step` 是作者自写代码（MIT OR Apache-2.0），可整段照搬/移植；其与 OCCT 对齐的语义（边范围投影与周期调整、`same_sense`、`VERTEX_LOOP` 分派、pcurve/seam、默认修复）是 `ocad-step` 翻译层的直接底稿。移植时仍遵守规则 7：代码与注释不写 OCCT 类名/文件名，只在 `docs/tech-selection.md` 记录“rcad-step 文件:行号 → ocad 模块”的出处；与 OCCT 行为有分歧处（如装配写出变换烘焙、无 AP203 writer、整文件 reader）显式记录取舍。
- **SolidCore/springrep/popkern/Workpiece 作次级参照**：取“类型化拒绝 + 按面重试/降级 + 容差提升并报告 + 材质/验证属性 + 惰性参数解析 + 输入防御边界”的工程形态；按需求 5.7 需改编时单独记录署名与改动。brepkit/OCCT 只读，不取代码/数据。
- **架构保持自研四层**：保留增量 lexer/parser 的流式层（F-03）；映射器继续两段式实例表 + `finalize`；新增能力按 `ocad-step` 模块拆分（几何/拓扑建体/pcurve/单位/元数据/写出），几何类型保持 ocad 自有解析/样条表示（G-01），不因参考实现而统一转 NURBS。
- **验收顺序**：先清 `step-corpus import` 三类失败桶（face-domain → edge-range → vertex-loop），再补单位、pcurve/seam/壳模型与元数据；最后以 `step-corpus` 的网格评分（需先落地 `ocad-tess`）与 OCCT 对照探针作为正式 PASS/FAIL 口径；import 诊断只作中间基线。

> *调研记录（2026-12-15）。所有源码核对均为只读；rcad-step 的照搬授权按用户本次会话指令记录，实际搬入代码时在提交信息与 `docs/tech-selection.md` TS-24 中逐项注明来源文件与行号。*


---

## 6. 细分（Tessellation，2026-12-15）

**调研问题**：`ocad-tess` 如何按 OCCT 的行为口径把 B-rep 面/边细分为渲染网格与边折线，同时保持自制 CDT（TS-23）与确定性（5.3）？核对范围：OCCT 8.0.2 `TKMesh/BRepMesh` 与 `GCPnts_TangentialDeflection`（只读行为参照）；本地快照 `temp/face-window-survey/repos` 中的 springrep、SolidCore、brepkit、popkern、Workpiece、cadrs 的细分实现（只读）。

| 实现 | 总体流程 | 边与周期/缝线/极点 | 面三角化与加密 | 可借鉴点与许可 |
|---|---|---|---|---|
| **OCCT 8.0.2**（LGPL，行为真值，只读） | `BRepMesh_Context` 六阶段：ModelBuilder → EdgeDiscret → ModelHealer → PreProcessor → FaceDiscret → PostProcessor；每面独立网格化，最终挂到面 `Poly_Triangulation` | `BRepMesh_CurveTessellator` 用 `GCPnts_TangentialDeflection`（弦高+角度+最小点数，圆/椭圆最少点阈值 4），共享边折线；`BRepMesh_BaseMeshAlgo` 从 pcurve 注册边界节点与固定约束，缝边同位置 pcurve 标 `INTERNAL`；`BRepMesh_DefaultRangeSplitter` 按曲面参数范围/长度算 UV 网格尺度；`BRepMesh_ModelPreProcessor` 对 Cone 缝边补切点 | `BRepMesh_Delaun`（Watson 增量 Delaunay，另有 Delabella 实现）在 UV 平面建约束 Delaunay；`BRepMesh_DelaunayNodeInsertionMeshAlgo` 插入内部节点（含参数域 seed 网格），`BRepMesh_DelaunayDeflectionControlMeshAlgo::optimizeMesh` 按三角形质心法向偏差/边中点偏差/角度偏差迭代插点，最多 11 轮；`BRepMesh_GeomTool::CellsCount` 按曲面类型给单元数 | 行为基线：边先离散、UV 约束三角化、按弦高+法向角度自适应插点、周期面尺度与缝/极点特判。`src/ModelingAlgorithms/TKMesh/BRepMesh/{BRepMesh_GeomTool.cxx,BRepMesh_CurveTessellator.cxx,BRepMesh_DefaultRangeSplitter.cxx,BRepMesh_BaseMeshAlgo.cxx,BRepMesh_DelaunayNodeInsertionMeshAlgo.hxx,BRepMesh_DelaunayDeflectionControlMeshAlgo.hxx,BRepMesh_ModelPreProcessor.cxx}`、`src/ModelingData/TKGeomBase/GCPnts/GCPnts_TangentialDeflection.cxx` |
| **springrep**（MIT OR Apache-2.0） | `src/mesh/mod.rs::tessellate` 全局共享边采样（顶点→边→面），每面在参数平面做约束 Delaunay 并加密 | `edge_params`：Line 两端点、Circle 解析弦高步长、其余按 knot 分段自适应细分 + `coarsen`；`one_sheet` 把周期面边界按整周期平移到同一展开；`snap_repeats` 合并同 3D 点的舍入重复 UV；`uncross` 对 UV 弦交叉处细分曲线段；极点用 `pole` 方向处理 | `mesh/cdt.rs` 自制 CDT：包围盒四角、点插入+Lawson 翻转、约束边用 Sloan 交叉翻转恢复；`face.rs` 按曲面物理度量算 `(scale.x,scale.y)`，插入边界后从左边界段分类内部三角形，再按质心/边中点/法向转角/形状（收缩率）加密，失败回退质心/外心；`predicates.rs` 精确 orient（Shewchuk 过滤 + 精确展开）与 in_circle | 与 TS-23 最贴近的自研实现：无第三方 CDT；`ocad-tess` 的 CDT 骨架、边界跨交拆分、周期 unwrap、极点处理与加密策略参考其结构并改写为 ocad 自有类型/错误/投影（未逐行照搬，按 MIT OR Apache-2.0 记录出处与署名） |
| **SolidCore**（Apache-2.0） | `solidcore-tess` 两面路径：display `plan` 逐面 UV 参数化 + CPU/GPU 求值；mesh 路径 `mesh()` 逐面约束 Delaunay + 晶格 seed + Ruppert shaping | 每条边只采样一次并共享（plan 产出参数与三角形，邻面共享边界顶点）；`pole.rs` 专门合并极点节点；`ring.rs` 处理整圈/闭合面 | 使用第三方 `spade 2.15` 做 CDT（非自制），`mesher/cdt.rs` 缩放 UV 后插入边界/细化；`spec.rs` 有 Ruppert 最小角塑形（≤30°）与 chord/尺寸约束；支持平面紧凑模式 | 工程形态可借鉴：边共享、极点规则、mesh/display 分层、饱和时带统计失败；但 CDT 依赖 spade，而 TS-23 要求自制 CDT，故只作参照未移植 |
| **brepkit**（AGPL-3.0，只读不取） | `crates/operations/src/tessellate/`：边采样 → 平面面 `planar.rs` CDT/shared with holes → 非平面 `nonplanar.rs` 专用条带/球/环面/CDT → `solid.rs` 汇总焊接 | `edge_sampling.rs` 解析圆范围/弦高分段；`solid.rs` 预计算每条边共享折线（引 Stöger & Kurka 2003）；`mesh_ops.rs` 去重、拆夹点弦、焊接边界 | 曲面按类型分派：圆柱条带、纬度带、球三角、环面带、一般非平面 CDT；`polygon_self_crosses`、`cover_by_winding` 处理自交/绕数 | 仅作算法形态参考（自交/绕数/共享边/极点分派）；AGPL 代码不取用 |
| **popkern**（开源） | `crates/popkern-mesh`：boundary-first 方案，边/边界首插入，周期面展开（atlas/unwrap），三角化后 3D 倾斜/曲率加密 | `boundary_first_*`：unwrap、环条件、缝/极点/锥顶开发；`tessellate_edge_tests`、`closed_edge_sampling`、`pinched_wall_watertight` 等测试覆盖窄缝/极点和闭合边采样 | `boundary_first_cdt_insert.rs`、`trim*.rs`、`trim_clip.rs`（裁剪）、`tilt_refine.rs` + `surface_delaunay_flip`（3D Delaunay flips/倾角优化）、`facet_angle_bound.rs` | 外部边界优先、周期面展开和窄缝/夹点测试覆盖值得作为后续鲁棒性用例参考；未取源码 |
| **Workpiece**（MIT/Apache-2.0） | 本快照 `ops/step/src/mesh.rs` 只做 STL/3MF 网格文件导入（三角面成面），不是 B-rep 细分器 | — | — | 细分层面无可借鉴实现 |
| **cadrs**（MIT OR Apache-2.0） | 未逐行核对；本地源码显示 STEP/渲染链路自研，`cadrs_fea/mesh.rs` 面向 FEA，非本次核心 | — | — | 后续需要时再读 |

### 行业收敛与对 ocad-tess 的结论

1. **共同骨架是“边共享→参数域约束三角化→弦高/角度加密”**：OCCT、springrep、SolidCore、brepkit、popkern 都先按弦高+角度离散边并尽量让相邻面共享边折线，再在各面 UV 域构造带边界约束的三角网，最后按曲面偏差/法向转角插内部点。差别在能否处理周期无缝边、极点、窄缝自交。
2. **UV 度量与参数化尺度是性能关键**：springrep 用曲面物理导数/曲率算各轴缩放；OCCT 用 `DefaultRangeSplitter` 的弧长/分辨率算 delta 与 cells；本仓首版按 bbox 归一化导致圆锥沟槽面在 0.05 mm 下被过度细分（~3000 三角/面），改成按平均 |dS/du|、|dS/dv| 做物理尺度后同面降到 67 三角（实测见 TS-23 进展）。
3. **周期面与窄缝需要专门工程处理**：无 seam 的全周面在 UV 域表现为“绕行环”，需拆成矩形/带并补人工 seam；极点按曲面类型（Sphere/Revolution/Spline 退化行）用自然极点或显式 vertex loop；小于弦高步长的凹缝（freeform_panel 凹弯处拟合环实际自交/近接 0.0004 mm）不能靠单纯加密解决，springrep 先 `uncross` 细分、仍不收敛则把边界拆成简单环，本仓采用同一思路（细分若干轮后仍交则按交点拆成两个简单环）。
4. **许可处置**：OCCT 只读行为参照（不复制代码/注释，规则 7）；springrep 为 MIT OR Apache-2.0，ocad-tess 的 CDT/加密结构参考其实现后改写，署名与差异记入 TS-23；SolidCore/brepkit/popkern 仅作设计对照，AGPL（brepkit）只读不取代码；TS-23 继续坚持自制 CDT，不引入第三方三角化库。
5. **后续差距（记录给下一片，2026-12-15 第二次更新）**：T-05 边线分类已输出 `EdgeClass { Boundary, Seam, Smooth, Sharp }`（`EdgePolyline.class`）；共享边细化已按本节七家普查（OCCT/springrep/brepkit/popkern/solidcore/fornjot + OCCT healer）重构为两阶段——面网格化前全局 uncross 预循环细分共享采样表（`sag_bound`+edge tolerance 守卫，≤32 轮），每面只网格化一次；0.24 的 8 轮全局重画回写删除（七家无一面网格化后重画），freeform_panel 0.0125 细分 6.35s→1.49s、语料 108/108 无回归；出处与分歧见 tech-selection §55。pcurve 已按 loop use 方向直接消费 seam 分支并支持 2D trimmed/单位缩放。仍待做：T-02/T-03/T-04 原型缓存/LOD/按需批量、T-07 多线程、T-08 轮廓线、`fit_faces` 面感知边采样（springrep `mod.rs:905`/OCCT `splitByDeflection2d`）、`drop_unresolved`、弦内点检测、`split_shared_chords` 后处理、solidcore 交叉点精确参数插入、`ocad-topoalgo::domain` 切到 pcurve。

---

## 7. 隐藏线消除（HLR / Hidden Line Removal，2026-12-19）

**调研问题**：`ocad-topoalgo` 的 E-08 隐藏线消除（指定视角下可见/隐藏轮廓线，以及基于细分结果的快速版）应选哪种总体架构与精度分档？核对范围：OCCT 8.0.2 `TKHLR`（`HLRBRep` / `HLRAlgo` / `HLRTopoBRep` / `Contap`，只读行为真值与语义参照）；本地 `rcad-pro/rocct/libs/rocct-algo/src/hlr`（OCCT 1:1 Rust 移植，只读对照）；本地快照 `temp/face-window-survey/repos/{solidcore,cadrs,springrep,brepkit,Workpiece}` 的 HLR 源码（只读；popkern/Fornjot 本地快照未检出 HLR 实现）。

| 实现 | 精度档与方法族 | 总体流程 | 轮廓/边与投影切分 | 可见性判定 | 成熟度、限制与可借鉴点 | 源码出处（已核实） |
|---|---|---|---|---|---|---|
| **OCCT 8.0.2**（LGPL，行为真值，只读） | **双档**：精确 B-rep + 三角化快速版 | 精确版 `HLRBRep_Algo`：`Add` 多形状 + `Projector` → `Update` 建 `HLRBRep_Data`/轮廓 → `Hide` 逐面隐藏 → `HLRBRep_HLRToShape` 输出 V/H × `{VCompound,HCompound,Rg1Line,OutLine,IsoLine}`；快速版 `HLRBRep_PolyAlgo`：要求形状已三角化，边是三角化上的折线，三角形遮挡边，`HLRBRep_PolyHLRToShape` 取结果；`HLRAlgo_Projector` 支持平行与透视（`Perspective()`/`Focus()`） | 轮廓由 `Contap`（球/柱/锥解析，一般面行走）；精确版边-面边界 2D 求交得干扰点，无干扰时用投影射线与面求交（`IntCurveSurface`）+ 2D 域分类（`BRepTopAdaptor`）判边在面内/外，再处理 ON/边界转移，重建可见/隐藏/ON 段；支持等参线（`nbIso`）、多形状、选择/显示接口 | 逐面干扰列表（IN/ON）+ 精确区间状态机；非布尔运算，`TKHLR` 只依赖 `TKBRep/TKernel/TKMath/TKGeomBase/TKG2d/TKG3d/TKGeomAlgo/TKTopAlgo`，不依赖 TKBO/TKPrim | 功能最全、工业级行为基线（37,861 行 C++，`TKHLR` 全包）；代价是依赖链重（Contap 行走、2D 分类、Hatch/Approx 等），rcad-pro 的 1:1 Rust 精确移植已达 37,073 行且多轮验收才通过 box/bug25813_1/ptorus，poly 线路仍单列未移植；OCCT DRAW 侧有自身崩溃案例（见 rcad-pro 计划） | `OCCT/src/ModelingAlgorithms/TKHLR/{HLRBRep/HLRBRep_Algo.hxx,HLRBRep/HLRBRep_PolyAlgo.hxx,HLRBRep/HLRBRep_Hider.cxx,HLRBRep/HLRBRep_Data.cxx,HLRAlgo/HLRAlgo_Projector.hxx,HLRBRep/HLRBRep_HLRToShape.hxx,EXTERNLIB.cmake}` |
| **rcad-pro rocct**（OCCT 移植，只读） | 精确 B-rep（OCCT 精确线路 1:1） | OCCT `HLRBRep_InternalAlgo`/`Data`/`Hider`/`EdgeBuilder`/`HLRToShape` 的 Rust 结构；精确线路已按 OCCT 验收 box/bug25813_1/ptorus；poly 线路 Stage 5 未开始 | 与 OCCT 精确版同构；`Contap` 轮廓 + `IntWalk` 行走 + 2D 分类 + 隐藏状态机 | 同 OCCT；验收含可见/隐藏质量与边数 | 证明 OCCT 方案可完整移植到 Rust，但代价与依赖规模也同步继承；只作结构对照（规则 6 提醒 rcad-pro 引擎移植有已知缺口，OCCT 才权威） | `rcad-pro/rocct/libs/rocct-algo/src/hlr/*`、`rcad-pro/rocct/docs/tkhlr-port-plan.md` |
| **SolidCore**（Apache-2.0） | **精确 B-rep，正交视图**（自由曲面可选） | `prepare`/`hidden_lines`：体/放置 → 边分类（Sharp/Tangent/Seam）+ 面裁剪域（loops 采样、周期 unwrap、射线奇偶分类）→ 面轮廓（柱/锥解析母线、球精确圆、其余图格追踪细化；自由曲面默认不画并标 `unsupported`）→ 投影到 2D → 2D 交叉切分 → 每段光线判定 → 覆盖/去重后处理；输出屏幕毫米 `Seg2` 段（解析/有界/采样精度标注） | 曲线中心化视图坐标；2D 网格 + 线段求交 + 精确曲线 Newton 细化；共线重叠按端点切分；闭合段合并；轮廓解析直线/圆或网格+弦偏差 | 每段中点向视点发射线，对全部体的裁剪面做**精确射线-面求交**（平面/解析二次曲面/环面闭式、扫掠/样条数值）；本面/皮肤容差排除自身，自由曲面可选中做种子射线；结果是三态 `Visible/Hidden/Uncertain`（不支持面/预算/病态视线不猜）；覆盖后处理去掉被可见段覆盖的隐藏/不确定段 | 现代 Rust 最成熟的精确正交 HLR：源码约 10.5k 行 + 8,835 行测试，`Options` 有 `max_tracks`/`max_rays`/`trim_samples`/`threads`，取消、工作项注入线程（内核自己不起线程）、同输入任意线程数输出一致、逐相位统计；局限：仅正交（`View{x,y,d}`），无透视/等参线，自由曲面默认关闭或不确定，输出是绘图段而非 B-rep 新拓扑 | `solidcore/crates/solidcore-hlr/src/hlr.rs`（`View`/`Options`/`Visibility`/`Source`/`Stats`/`hidden_lines`/`silhouettes`）、`hlr/{surface,trim,silhouette,curve,spline}.rs`、`hlr/tests.rs`、`solidcore-ops/src/hlr.rs` |
| **cadrs**（MIT OR Apache-2.0） | **精确 B-rep 正交**，非解析面三角化兜底 | `native/hlr.rs`：边（去 seam/退化，法向判 Smooth/Sharp）+ `domain_silhouettes`（仅 `View::Parallel`）→ 投影保持精确 2D 线/弧形状 → 2D 网格交叉切分 + Newton 细化 → 光线到视点 → 后处理（隐藏压在可见上删、同可见取近、圆闭合合并）；`projection.rs` 输出 `ProjVisibility/ProjClass/ProjSource` 与精确曲线/折线 | 轮廓解析（柱/锥母线、球圆、轴向环面）与追踪（环面/回转/拉伸等）；2D 交点精确曲线 Newton；闭合周期曲线跨点合并 | `Occluders`：`Plane/Cylinder/Cone/Sphere` 用解析 `ray_surface` + 裁剪域；其他面（环面/回转/拉伸/样条）一律三角化，用三角形求交并按 deflection 留 skin；自身/相邻面皮肤距离；bodies 互相遮挡；rayon 并行 | 代码量适中（`hlr.rs` 1,526 + `silhouette.rs` 1,062 + `projection.rs` 830 行），结构清晰、身份保留完整；局限：仅正交；环面/回转/样条遮挡退回三角网（精度随 mesh deflection）；无不确定态/预算/工作项分离，测试较少（6 个 HLR 单测）；适合作为中等规模精确 HLR 的务实参照 | `cadrs/crates/cadrs_kernel/src/native/hlr.rs`、`native/silhouette.rs`、`projection.rs` |
| **springrep**（MIT OR Apache-2.0） | 精确 B-rep 正交 | `src/draw.rs`：笔划 = 锐边（可选光滑边）+ 面轮廓 → 2D 交叉与端点切分 → 每段中点做精确光线判定 → 相邻同可见合并；`hidden_lines`/`scene`（多体、`smooth` 选项） | 轮廓解析：柱/锥/拉伸/球/环面（含斜视环面参数化）/回转；其他面无轮廓；2D 切分用圆-线/平行圆解析 + 弦交叉 + Newton `pin_crossing`；轮廓按面参数线裁剪与 `in_face` | `Rays` 精确光线投射器：从边/轮廓沿外向法向偏移，排除自身面，区分 sheet/其他体，掠射则多点采样 `unwrap_or` 保守判隐藏 | 轻量实现（`draw.rs` 1,365 行 + `rays.rs` 1,333 行），解析轮廓覆盖较全、可读性好、有取消上下文；局限：仅正交；样条面无轮廓/靠网格种子；无三态不确定、无预算/相位统计；适合参考轮廓解析与光线分类细节 | `springrep/src/draw.rs`、`src/rays.rs` |
| **brepkit**（AGPL-3.0，只读不取） | 精确光线、**仅边**（无面轮廓） | `operations/src/projection.rs::project_edges`：采样边折线 → 2D 线段网格找交叉并在交点两侧加点 → 每条边分段 → 光线判可见 → 输出可见/隐藏 2D 折线；支持多实体；`hidden_lines=false` 只返回可见 | 仅投影边，不生成面轮廓/等参线；2D 交叉用均匀网格 `SegmentGrid` 找 crossing，再在交叉附近插入采样点 | `SolidClassifier::ray_crossings` 精确射线计数；起点向相机微移并加 4 条横向偏移射线（处理掠射/贴边）；可见性改变处二分 `24` 次 | 代码最短（618 行），思路直白；核心缺口是 E-08 要求的面轮廓/隐藏线完整性，且无透视/不确定态/预算；AGPL 代码不取用，仅作算法形态参考 | `brepkit/crates/operations/src/projection.rs`、`crates/check/src/classify/{mod.rs,ray_surface.rs}` |
| **Workpiece**（MIT/Apache-2.0） | **细分网格快速版**，正交 | `ops/drawing/src/lay/views.rs::see`：`tessellate` 生成边 runs + 三角形 → 边/轮廓线提取（三角面法向与视线符号变化跨边/顶点，屏幕空间 marching）→ 三角形网格/深度缓冲判遮挡 → 输出带 hidden 标志的 2D 线段；支持多体、剖视、图纸布局 | 轮廓完全基于网格法向符号变化（三角边与顶点）；无精确解析轮廓；按弦高过滤 `nearly_edge_on`；圆/边由网格近似 | 遮挡为射线-三角形或大场景光栅 z-buffer（`Nearest::of`）；网格三角形按屏幕网格分桶；半透明/剖面另处理 | 最接近“基于细分结果的快速版”的现成形态（`quick.rs` + `views.rs`，含 9 个绘图测试、多体/剖视/大型装配降细分策略）；局限：纯网格近似（轮廓与可见边界均带弦高误差）、仅正交、无解析精度、无不确定态；适合作快速路径蓝本，不适合作为精确默认路径 | `Workpiece/ops/drawing/src/lay/views.rs`、`ops/drawing/src/quick.rs` |
| **popkern / Fornjot 等** | 无独立 HLR | 本地快照检索无 HLR 实现（仅有零散 “hidden” 字段/文档词） | — | — | 不构成候选；后续按需补查 | 本地快照 grep |

### 行业收敛与关键观察

1. **共同五段流水线**：所有实现都收敛为「视图投影 → 边 + 面轮廓(cut/outline)收集 → 投影曲线 2D 交叉/端点切分 → 每段光线可见性判定 → 隐藏/可见段后处理（去覆盖、去重、合并、闭合圆处理）」。差别只在精确度：OCCT/SolidCore/cadrs/springrep 用 B-rep 精确曲线与裁剪域，Workpiece 用三角网格近似；cadrs 对非解析面、OCCT PolyAlgo 对全部面走三角化。没有任何一家用布尔运算来做 HLR（前一轮结论再次确认）。
2. **双档分工是共识**：需要精确图线时用 B-rep 路径（OCCT `HLRBRep_Algo`/SolidCore/cadrs/springrep），需要吞吐或只有网格时用细分路径（OCCT `HLRBRep_PolyAlgo`/Workpiece）。OCCT 是唯一同时提供精确版和三角化版、且支持平行+透视投影的成熟实现；SolidCore 是精确正交实现里工程契约最完整的现代 Rust 实现（三态不确定、预算、取消、工作项线程注入、确定性、逐相位统计、近 9k 行测试），但不支持透视/等参线。
3. **核心几何能力是曲线-曲面求交、2D 曲线求交/分类与面域裁剪，不是布尔**：精确遮挡采用“从点向视点发射线，对裁剪面做精确交点+域成员判定”的模型（SolidCore/cadrs/springrep/brepkit 同构，OCCT 用曲线-曲面求交+二维分类器等价实现）。本仓已有 `ocad-topoalgo::classify` 的平面/圆柱/圆锥/球/环面/样条/扫掠精确射线穿越、`domain` 的参数域判定、`projection` 的曲线投影，以及 `ocad-tess` 的平行/透视轮廓线（T-08）与三角化/边分类结果，能够直接复用作两层路径的基础。
4. **关键工程坑**：
   - 2D 交叉切分是可见性变化的主要位置，但不完备（可见性改变可能发生在段内）：成熟实现都用“段内采样 + 二分”兜底（SolidCore `unexpected_transitions` 统计、cadrs 三点检验/bisection、springrep 中点 + 0.25/0.75 回退）；不能只切 2D 交点。
   - 自身面/邻面擦边：必须用皮肤容差或外向偏移排除自身遮挡，并处理 ON（落在面边界/共面边）与掠射（grazing）情形；OCCT 用 ON/Boundary 状态机，SolidCore 用三态 Uncertain，cadrs 用偏移射线/三角 skin。
   - 周期面/闭合曲线：投影跨 seam 的轮廓与闭合圆需按周期端点合并（本仓 `ocad-tess` 已处理周期轮廓合并；HLR 输出后处理也应保持圆闭合单段/弧线精确）。
   - 远离原点的场景：SolidCore 建议在场景中心建视图帧（cadrs/springrep 也需注意），避免大坐标相减的精度漂移。
   - 自由曲面/非解析面：精确射线求交代价高或病态（SolidCore `freeform` 默认关闭并报 `unsupported`；cadrs 用三角网兜底并带 skin；OCCT 有精确与 poly 两档），必须明确精度档/不确定标记，不能静默用网格猜。
5. **许可处置**：OCCT 只读行为参照，代码与注释不复制（规则 7，类名/文件名只记入本文件与 tech-selection）；SolidCore/cadrs/springrep 为 Apache-2.0 或 MIT/Apache-2.0，可按规则 6 参考机制后以 ocad 自有类型改写并记录出处/差异；brepkit 为 AGPL-3.0，只读不取代码。

### ocad 路线决策（E-08 隐藏线消除）

- **选定总体路线**：**双层架构，精确 B-rep 为主、细分快速版为辅，采用 SolidCore 形态的精确正交流水线作为主引擎骨架，以 OCCT 的 HLR 语义/输出分类为行为真值，透视投影与面轮廓复用本仓 `ocad-tess::silhouette` 已具备的平行/透视能力。** 不采用 OCCT `TKHLR` 37k 行的 1:1 全量移植，也不采用纯网格实现作为默认路径。
  - **精确路径**（`E-08` 主结果，独立内核 crate `ocad-hlr`，依赖 `ocad-topoalgo` 的精确射线求交与 `ocad-tess` 的边采样/边分类/轮廓提取）：
    1. 输入：单个或多个 `Body` + 刚体放置 + 视图（平行方向/向上向量；透视眼点/向上向量）+ 参数（弦高容差、是否输出隐藏/光滑/等参/轮廓、预算、取消）。
    2. 笔划收集：边界/锐利边、可选切向光滑边、面轮廓（复用 `ocad-tess::silhouette_lines` 的解析/追踪结果及平行/透视 `SilhouetteView`；seam/退化边剔除规则按 SolidCore/cadrs 一致）。
    3. 投影与 2D 切分：视图坐标（场景中心化帧）投影到 2D；直线/圆弧保持精确 2D 形状，其余按容差采样；均匀网格找交叉 + 精确线段求交 + 精确曲线 Newton 细化 + 端点落在另一笔划上的切分 + 共线重叠按端点切分 + 闭合周期曲线合并（SolidCore `crossings`/`seg_meet`/`refine` 形态，cadrs/springrep 同构）。
    4. 可见性分类：每段取中点向视点（平行取 `-dir`，透视取 `eye - p`）发线，对所有体（含多体互遮）的裁剪面做精确射线求交与域成员判定；扩展 `ocad-topoalgo::classify` 现有 `ray_face_crossings`（已有平面/圆锥/球/柱/环面/双线性样条与扫掠域精确臂）为返回命中点/最近深度的 `ray_face_hits`，并加自身面/邻面皮肤容差与 ON/掠射/边界处理；段内采样 + 二分兜底可见性变化；对不支持的载体/无法判定的病态情形返回 `Uncertain`/`Unsupported`（SolidCore 三态契约，禁止猜测；自由曲面可选项才启用数值种子求交）。
    5. 后处理：去掉被可见段覆盖的隐藏/不确定段、同可见重叠取近/去重、合并相邻同可见段与闭合圆、输出带来源（体/边/面）、类别（Sharp/Smooth/Outline，后续可含 Iso）、可见性、精确性/偏差标注的段；确定性遍历与输出顺序。
  - **快速路径**（`E-08` “基于细分结果的快速版”，可按 OCCT `HLRBRep_PolyAlgo` / Workpiece 形态实现）：消费 `ocad-tess` 的三角网格与边折线（`BodyMesh`），边/轮廓线从网格法向符号变化或抽样轮廓获得，遮挡用屏幕网格分桶的射线-三角形 / 大场景 z-buffer；输出 2D 可见/隐藏折线并标注网格弦高误差（不宣称解析精度）。`ocad-hlr` 独立成 crate 后两层都放在其中，依赖向下指向 `ocad-tess` 与 `ocad-topoalgo`，不产生反向依赖。
  - **OCCT 语义对照**：用 OCCT `vcomputehlr`/`hcheck` 或 `rcad-pro` 已有 `occt-hlr-runner` 离线对照形状/可见隐藏类别/轮廓/边数/总长（规则 6 的调查产物，不进入发布物）；OCCT 内部类名/文件名只记入本调研节与 `docs/tech-selection.md`，不进入代码与注释。
- **不选的路线与理由**：
  - **OCCT 1:1 全量移植**：37,861 行 C++ 依赖 Contap 行走、2D 分类、Hatch/Approx 等大量本仓尚未具备的基础设施；rcad-pro 仅精确线路 37,073 行移植就动用多轮专用验收且 poly 线路仍未开始，对 P2 的 E-08 成本过高；只把 OCCT 作为语义真值/边角案例参照。
  - **纯细分为默认路径（Workpiece 形态）**：轮廓和可见边界受弦高误差影响，无法满足精确/可认证几何目标（G-01/G-02）与精确图线要求；仅作快速版。
  - **只做边不做面轮廓（brepkit 形态）**：不满足 E-08 “轮廓线”的完整范围（缺圆柱/球/环面等的轮廓线，曲面外形错误）。
  - **把 HLR 建在布尔之上**：所有参照实现均无此依赖，布尔也不提供遮挡/可见性概念；前一轮已确认无需布尔，HLR 只依赖求交、域分类、投影与轮廓提取。
- **分片建议（避免一次铺满）**：
  1. 精确路径最小闭环：平行视图、锐边/光滑边 + 已实现的解析/追踪轮廓、2D 交叉切分、`ray_face_hits` 精确可见性、输出可见/隐藏段与来源；覆盖盒体/圆柱/球/环面/多体/远原点/掠射基础单测，并用 OCCT 对照盒体/圆柱/棱柱类结果。
  2. 扩展扫掠/样条面与不确定态、自由曲面可选路径、预算/取消/工作项并行与统计（对齐 SolidCore 工程契约）。
  3. 透视视图（复用 `SilhouetteView::Perspective` 与透视轮廓，`ocad-hlr` 射线用眼点；OCCT `HLRAlgo_Projector` 语义对照）与多体 placements。
  4. 细分快速路径（`BodyMesh` + 网格轮廓 + 三角形/z-buffer 遮挡），与精确路径共享输出类型/来源信息/确定性约定。
  5. 可选增强：切向边选项、等参线、输出按实体/视图选择；性能基线与规模预算（`max_tracks`/`max_rays` 等）。
