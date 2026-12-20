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

---

## 8. 圆角与倒角（Fillet / Chamfer，2026-12-20）

**调研问题**：`ocad-modeling` 的圆角与倒角（O-401 等半径圆角；O-402 倒角：对称、距离-角度、顶点倒角）应采用哪种总体架构：OCCT 式“解析特案 + 通用行走 + 旧 DS 重建”的 1:1 移植，还是现代开源内核收敛的“滚动球/截面求解 + 精确类分派 + 局部裁剪或工具布尔”路线？同时核对任意解析/NURBS 面、角点与端点事件、溢出/退化处理、拓扑重建、历史与偏差接入。

**核对范围**：本地 OCCT 8.0.2 源码（`~/works/OCCT`，commit `83f9abe`，`src/ModelingAlgorithms/TKFillet` 约 74.9k cxx 行）；本地 `rcad-pro/rocct` 的 OCCT 1:1 Rust 移植（`libs/rocct-algo/src/fillet` 约 97.7k 行）；本地快照 `temp/face-window-survey/repos/{solidcore,cadrs,springrep,brepkit,Workpiece}` 与 `temp/oss-ssi-survey/data/geop`（2026-12-19 只读核对；truck 仅有 `truck-shapeops/src/fillet` 原型；popkern/Fornjot/vcad 快照未见通用 B-rep 圆角实现；SISL/IRIT/BRL-CAD 等本轮未逐行核对，不构成候选）。另补查 Mitcad 对 OCCT 8.0.1 的补丁集（`github.com/mitcad/Mitcad`，快照 commit `946268f`，0.93.0，2026-12-18；`third_party/vcpkg-ports/opencascade/` 589 个 patch、`docs/` 164 个主题文档、`geometry/tests/` 1109 个文件；本地只读副本在 `temp/mitcad-survey/data/`）。

| 内核 | 是否有自研实现 | 方法族 | 核心机制（数据结构 / 求解器 / 关键边界） | 已知局限或特色 | 源码出处（已核实） |
|---|---|---|---|---|---|
| **OCCT 8.0.2**（LGPL，行为真值，只读） | 是（全量工业级） | **解析特案（KPart）+ 通用滚动球/倒角函数 + 行走 + 顶点角点特案 + 旧 DS 拓扑重建** | `BRepFilletAPI_MakeFillet/MakeChamfer` 薄门面。`ChFi3d_Builder::Compute`：先把所选边按切向传播成 `ChFiDS_Spine` 轮廓，每轮廓一组 `ChFiDS_Stripe`；`PerformSetOfSurf` 按 `PerformSetOfKPart`（`ChFiKPart` 解析面组合：平面/平面、平面/圆柱、平面/圆锥及其倒角等）或 `PerformSetOfKGen`（`BlendFunc_ConstRad` 4 方程：两接触点沿法向偏移 r 后中心重合的 3 个方程 + 截面平面垂直于脊线切向的 1 个方程；`BlendFunc_EvolRad`/`Chamfer`/`ChAsym` 等；`BRepBlend_Walking` 步进 + `BRepBlend_AppSurf` 逼近）；`PerformFilletOnVertex` 按顶点处条纹数分派 One/Two/Three/MoreThreeCorner、IntersectionAtEnd，解析球/环角点与条纹求交；结果写入 `TopOpeBRepDS`，经 `TopOpeBRepBuild_HBuilder` 切割/合并原拓扑后 `SetRegul`。倒角有 Sym/TwoDist/DistAngle 与 ConstThroat 模式；变半径走 `Law_Function`；2D 圆角/倒角在 `ChFi2d`（`ChFi2d_AnaFilletAlgo` 解析直线/圆弧，`ChFi2d_FilletAlgo` 递归数值任意曲线/不相交边）。 | 功能最全、行为基线；但 TKFillet 本体 74.9k 行 + 依赖旧 `TopOpeBRepDS/Build/Tool` 约 58k 行及大量 `AppSurf/Approx/Law` 设施；角点分支散落在 `Builder_C1/C2/CnCrn/Builder_2` 等近万行，历史包袱重；rcad-pro 移植规模证明直接移植代价极高。 | `OCCT/src/ModelingAlgorithms/TKFillet/ChFi3d/{ChFi3d_Builder.cxx:178,759,ChFi3d_Builder_2.cxx:3076,3370,3954,ChFi3d_Builder_C1.cxx:611,ChFi3d_Builder_C2.cxx:108,ChFi3d_Builder_CnCrn.cxx:1237}`, `BlendFunc/BlendFunc_ConstRad.cxx:136`, `BRepBlend/{BRepBlend_Walking.cxx,BRepBlend_AppSurf.cxx}`, `ChFiDS/{ChFiDS_Spine.hxx,ChFiDS_Stripe.hxx}`, `ChFiKPart/ChFiKPart_ComputeData.cxx:51`, `BRepFilletAPI/BRepFilletAPI_Make{Fillet,Chamfer}.hxx`, `ChFi2d/ChFi2d_FilletAPI.hxx` |
| **rcad-pro rocct**（OCCT 1:1 Rust 移植，只读） | 是（1:1 移植） | 同 OCCT | 97 个 Rust 文件约 97.7k 行（`chfi3d/chfi_ds/chfi_kpart/brep_blend/blend_func/brep_fillet_api/chfi2d/fillet_surf`）；移植笔记记录：ChFi3d 的旧 DS 交互需重映射到现代 BOPDS，`BRepBlend` 行走与 `ApproxInt` 拟合约 27k 行，角点/完整体仍需大量补译；上游 `WLApprox` 近似偏差会直接放大成后续 chamfer 失败（w189 记录：93 个野极点 vs OCCT 86 个，曲线容差 25.13 vs 2.84e-7）。 | 证明 OCCT 路线可移植但成本与依赖同步继承；只作结构对照与踩坑记录，引擎机制仍以 OCCT 为准。 | `rcad-pro/rocct/libs/rocct-algo/src/fillet/*`, `docs/{occt-fillet-handover-20260903,w189-chfi3d-lane-notes,tkfeat-fillet-offset-port-plan}.md` |
| **Mitcad（OCCT 8.0.1 + 补丁集）**（主体 MIT；补丁 LGPL-2.1 WITH OCCT-exception，只读行为参照） | 产品层非独立内核；对 OCCT 打补丁 | **OCCT 解析特案 + 通用行走框架的修正/强化（589 个补丁，圆角/倒角为绝对大头）** | 0.93.0 快照：`opencascade/` 589 个 `.patch`（0001–0005 来自 vcpkg MIT；0006+ 为 Mitcad，修改 OCCT 同 LGPL-2.1 WITH OCCT-exception）+ 164 篇主题文档；文件名含 fillet/chamfer/blend/chfi 的补丁 424 个。主题：真滚动球（0075/0170–0172 等；球心沿两面单位法向各偏 r、截面在过球心且含两接触法向的平面，而非“接触点落在导标法平面内再投影法向”）、球在面上/边上滚动（`SurfRst`/`RstRst`：球心到边距离 r 且边切于球）、边溢出/窄面被消耗/球滚到面的远边或面外（0010–0019、0050–0077、1640–1659、1720–1730 族）、角点/端点（0130–0540、1140、1210、2878 等：消失/切向端吸附到顶点、周期缝跨缝、短边、站立端片合并、等径圆柱交线精确椭圆 mitre、静止球角、角点顺序等）、倒角窄面/孔/多倒角共面（0140–0149、0380/0381、0530/0531、1090、1100、1110、1120、2306、2714、3426、3385、3482）、失败阶段诊断（0320/0330/3385）、重复计算与缓存优化（1680/1690/1696 等），并修共享层（BOPAlgo/IntTools/ShapeFix、pcurve 周期、参数范围与曲面空间判定混用、检查器二次方重复等）。双向验证：全部补丁对 OCCT 自身 15,801 DRAW + 7,553 GTests 逐补丁二分（目标 break 0/fix N）；每补丁绑“无补丁即失败”回归（`geometry/tests/port/` 265 个 MIT 文件 + `test_fillet_*.cpp`/`test_chamfer_*.cpp` 等 157 个 fillet/chamfer/blend 测试文件）；有意偏离 3 处成文（0075 真滚动球使 blend/simple C8/D1 面积 +1.4%，0100 消失抽壳报 not done，0153 全圆角）。 | 说明 stock OCCT 8.0.1/8.0.2 在圆角/倒角上本身有大量已知缺陷（滚动球截面最大偏差 0.052/3.4、板与斜杆间 0.014；edge overflow/角点/倒角反复失败或出无效体；`MakeThickSolid` 消失面返回输入体且 done）；补丁集是当前最系统、带测试与双向验证的“正确行为/弱点地图”。补丁 LGPL 不能复制进 code，只读行为参照；测试代码 MIT，可改写/重实现为 ocad 回归用例（注明出处）。 | `mitcad/third_party/vcpkg-ports/{README.md,opencascade/*.patch,docs/*.md}`, `mitcad/geometry/tests/{port/*.cpp,test_fillet_*.cpp,test_chamfer_*.cpp}`, `mitcad/third_party/vcpkg-ports/docs/occt-master-comparison.md`（快照 `946268f`） |
| **SolidCore**（Apache-2.0） | 是（两代：SMLib 生产引擎 + 新一代 generic blend） | **统一滚动球定义（spine/rails/section）+ 精确类 + 认证 B-spline 网 + 单表角点分类** | 设计文档 `docs/generic-blend.md`（1316 行）与源码 `solidcore-blend`（约 24.6 万行含测试）+ `solidcore-kernel/src/blend`（约 7.1 万行）+ 旧 `solidcore-ops/src/blend.rs`（约 7.9k 行）。核心：球心在两面偏移面 `O1 ∩ O2` 上，沿 leader 行走求 stations（`fillet_section/station.rs` 做 Newton + 高阶 Taylor 喷流）；rails = 球足点，面在 rail 处裁剪；截面统一为 order 0 弦（倒角）/order 1 精确有理圆（圆角）/order 2–4 Hartmann Gⁿ；变半径用球族包络的平移接触圆（非大圆）；圆角面存为 **procedural 定义 + 认证 B-spline 网**（Krawczyk 区间证明，误差界 ε 约 1e-10），精确类按 Dahl–Krasauskas 表（plane/plane→圆柱、plane/cylinder→环面、plane/cone→(4,2) 有理面等）存精确有理面；角点统一分类 `BlendCornerEvent`：End/Join/Turn(Mitre/Swept)/Ball/Chamfer/Roll-over/Setback；Lukács 曲率/自交检查；tangent end 用 `a ∝ s^(k/2)`、t=√s 正则图；溢出在 crease 处就地裁剪并移动锐边；拒绝时给出可建的最大尺寸（`FitSize`）。 | 现代最完整、最系统化的设计，覆盖变半径、G2、后退角、溢出、认证精度；但代码体量与认证基础设施极重，且仍在重构（旧角点层级待删、若干角点/曲率/定义参与开放 issue）；直接照搬不现实，但其统一构造、角点分类和精度/拒绝语义是最佳架构底稿。 | `solidcore/docs/generic-blend.md`, `crates/solidcore-blend/src/blend/{fillet_solver.rs,blend_corner.rs,fillet_exact.rs,fillet_executive/...}`, `crates/solidcore-kernel/src/blend/{fillet_section/station.rs,fillet_exact/class.rs,blend_setback.rs}`, `crates/solidcore-kernel/src/surface/procedural_blend.rs`, `crates/solidcore-ops/src/blend.rs` |
| **cadrs**（MIT OR Apache-2.0） | 是（新：局部裁剪无布尔；旧：工具+布尔） | **滚动球局部裁剪（主路径）+ 精确圆柱/环面或有理 B-spline 截面带 + 显式角点；旧布尔工具回退** | 新路径 `native/fillet.rs`（19.0k 行）+ `fillet_geom.rs`/`fillet_prism.rs`/`blend_corner.rs`/`blend_setback*.rs` 等：球心在两偏移面 `S±rN` 上，Newton 解两足点 (u,v)（一/二阶导数用 Weingarten/有限差分），截面为精确有理二次圆弧；沿边自适应加站，插值成有理 B-spline 带直到弦高/中点偏差达标；rails 压印到面并局部切面（`split_face`），不调用布尔；角点按场景显式处理（自由端、切向邻边共享截面、三边等半径球面片、凸凹混合膝、倒角/圆角混合、闭合边/缝）；覆盖不到时返回 `Unsupported` 交回旧 `native/blend.rs`（6.7k 行，截面工具 swept→cut/fuse）；旧路径含 `blend_setback`（三直边正交平面后退角）与 `convex_chamfer`（凸多面体半空间直建）. | 新路径结构与 ocad 目标最接近（局部裁剪 + 精确解析/NURBS 混合），测试覆盖 `fillet_corners/full_round/variable_fillet/blend_refusals/chamfer_*` 等；局限：回退旧路径、角点类型仍以显式场景枚举、部分参数域/法向特例 `Unsupported`。 | `cadrs/crates/cadrs_kernel/src/native/{fillet.rs:12837,fillet_geom.rs,blend.rs:1892,blend_corner.rs,blend_setback.rs,convex_chamfer.rs,face_fillet.rs}`, `tests/{fillet_corners.rs,variable_fillet.rs,chamfer_generated.rs,blend_refusals.rs}` |
| **springrep**（MIT OR Apache-2.0） | 是 | **滚动球截面工具（精确/拟合）+ 布尔 cut/fuse；可直建 strip/sew；大量角点/混合选项** | `src/blend.rs` 8.3k + `src/blend/` 37.9k 行：沿切向链用 Newton 解球心（两法向 + 链切向三条件），截面有理二次圆弧；环面/圆柱等精确类直建，其余抽成工具 solid（截面沿链 sweep/loft）做布尔 cut/fuse；当每段端面为方形或仅单角相接时跳过布尔，直接建 strip 并缝 (`strip.rs/sew.rs`)；`rolling.rs` 处理链上无常量截面的情形（变半径、极限折叠、接触滑移/跳跃、消失端）；选项覆盖变半径、G2/圆锥截面、setback、混合凸凹/roll-over/跨角点、倒角距离/角度；`shaped` 支持 face 圆角。 | 成熟度高、选项与测试多（`blend.rs` + 子模块 135+ 单测）；但模块众多、角点特例多，核心仍依赖工具布尔；其 strip/sew 与 rolling 文档详实，适合作为局部裁剪与事件处理的参考。 | `springrep/src/blend.rs:145,210,412`, `src/blend/{rolling.rs,strip.rs,sew.rs,options.rs,shaped.rs}`, `src/blend/{corner.rs,rolled_mixed.rs,saddle.rs}` |
| **brepkit**（AGPL-3.0，只读不取代码） | 是 | **4×4 Newton 行走 + 解析 fast-path + 面裁剪 + 角点** | `crates/blend` 约 61.7k 行：`walker.rs` 以 (u1,v1,u2,v2) 4×4 约束 Newton 步进 + 自适应步长；`analytic.rs` 为平面×平面（柱/平面）、平面×{柱,锥,球}（环面/锥）、球×{柱,锥}、平行柱×柱、同轴锥×锥等闭式 fast-path，失败回落行走；`fillet_builder.rs` 组合 spine、stripe、trimmer、corner；含变半径、setback、rim_roll_over、spherical_triangle 等；`fillet_plan.rs` 先做不可变 Stage-1 规划。 | 算法分层清晰、测试 241 个；但模块注释自述 walking 逐步接入、结果不自我校验需上层验证，仍在演进；AGPL 只读不取代码。 | `brepkit/crates/blend/src/{lib.rs,fillet_builder.rs,analytic.rs,walker.rs,fillet_plan.rs,corner.rs}` |
| **Workpiece**（MIT/Apache-2.0） | 是 | **截面/站位求解 + 工具实体 + 布尔** | `lib/shape/src/roll.rs` 4.8k + `blend.rs` 4.0k：`roll.rs` 在垂直于边的截面内用 Newton 解两面 (u,v) 上的等半径球触点（不构造偏移面），倒角取面内距离点；截面五边形工具（含面外 margin）经 `sweep::loft` 蒙皮成实体，再布尔 cut/fuse；角点做球面片/倒角平面/后退填面，支持变宽、conic/curvature 截面、face blend；只对 NURBS 化面工作。 | 代码量最小、易读；本质是原型（38 个测试、重度依赖 NURBS 化和工具布尔、边角/溢出处理有限），可作最小 MVP 思路参考。 | `Workpiece/lib/shape/src/{roll.rs,blend.rs:552,1244,1370,1417}`, `lib/shape/src/sweep.rs` |
| **geop**（MIT OR Apache-2.0） | 是 | **滚动球站位 + 蒙皮工具 + 布尔（倒角同构）** | `ops/geop-ops-fillet` 约 12.6k 行：`rolling.rs` 在过边点且垂直边切向的平面内，以牛顿三条件（到两面等距 r + 点在平面）解球心与两触点；截面为过两触点的精确有理二次圆弧（中间控制点取两面切平面交点，权重 = 弧弦切角余弦）；沿切向链自适应布站，同截面沿链精确时直建（圆柱/环面/锥管），否则蒙皮成沿链样条工具 solid，布尔 cut/fuse；`corner.rs` 处理三边等半径球角/后退角；`blend.rs` 检查触点始终在面域内，越界按 cliff/crease 裁剪或拒绝；支持变半径与倒角距离/角度。 | 文档非常清晰、站位与工具构建实现紧凑（约 8k 非测试行）；局限：工具布尔路线、角点覆盖有限、变半径用大圆近似（按文档与真包络差 O(r′)）；是学习站位/节段/工具/端面的好参照。 | `geop/ops/geop-ops-fillet/src/{lib.rs,rolling.rs,blend.rs,corner.rs,tool.rs,operation.rs}` |
| **truck**（MIT/Apache-2.0） | 仅原型 | 局部裁剪原型（直线/圆边、简单曲面） | `truck-shapeops/src/fillet/{mod.rs,experiment.rs}` 约 2.5k 行；`experiment.rs` 自标 prototype；仅演示沿边切面/填 fillet 面，无一般角点/变半径/布尔体系。 | 不构成候选，仅作“局部裁剪”最简形态参考。 | `truck/truck-shapeops/src/fillet/*` |
| **popkern / Fornjot / vcad 等** | 未见通用 B-rep 圆角 | — | 本地快照检索未见 3D fillet/chamfer 引擎实现（仅有配置/测试文本或网格布尔/2D 草图圆角）。 | 不构成候选。 | 本地快照 grep |

### 行业收敛与关键观察

1. **统一几何模型已收敛**：除 OCCT 的解析特案堆叠外，所有现代实现（SolidCore、cadrs 新路径、springrep、geop、Workpiece）都把圆角建模为同一件事——**沿边/切向链求截面（stations），截面由两面支撑**：
   - 圆角：球心在两面偏移面 `O1 = S1 + r·n1`、`O2 = S2 + r·n2` 的交线上；球心到两面的足点即两条 rail；截面是两足点间的精确有理二次圆弧。
   - 倒角：同一站位模型上把球偏移换成面内距离/角度（或等距偏移面），截面退化为两足点间直线（order 0）；SolidCore 将其纳入同一 `order = 0..4` 截面族。
   - 站位求解的共同最小系统是两足点 `(u1,v1,u2,v2)` 的 4 未知 Newton（两法向偏移点重合 3 式 + 截面平面/边切向约束 1 式，见 OCCT `BlendFunc_ConstRad`）；或 3 条件球心系统（法向距离 2 式 + 截面平面 1 式，springrep/geop）后回投足点。
- **平面-圆柱凸/凹与外环圆棱边泛化补充 (2026-12-20)**: springrep `prism.rs:1-65,820-910` 对凸棱柱顶面外环整圈圆角给出平行曲线 (直边内移与圆弧减半径) 及每直边圆柱/每圆弧环面带、壁面截短的闭式构造, `rim.rs` 提供单孔口局部重建; cadrs `rim_blend.rs:1-180` 在子午半平面把平面/同轴圆柱等面化为直线并求偏移交点, `classify.rs` 以 face 多边形和 inner/outer 标志同时覆盖孔环与外环; SolidCore `exact_round.rs:150-180,305-335` 以两面外法向定凸凹符号 (`+1` 凸边去除材料, `-1` 凹边加料) 与球心偏移 `h=-convex*r`. 本仓据此将局部修补从孔口泛化到平面内/外环与圆柱朝内/朝外四类组合 (孔口、凸台底凹边、凸台/圆柱端盖凸边), 由环方向与面外法向而不是可能陈旧的 `face.sense` 推导 `cap_normal/wall_normal`, 以 `wall_dir·cap_normal` 与 `cap_dir·wall_normal` 一致定凸凹侧并让 `RimSection.convex` 驱动距离-角度; 同时修正递减半径倒角圆锥的右手标架与部分环面片体积重复按 `face.sense` 翻号的问题.

- **平面-圆锥回转壁局部修补补充 (2026-12-20)**: OCCT `ChFiKPart_ComputeData_FilPlnCon.cxx:45-175` 把平面与圆锥化为子午面直线, 由两面偏移线求球心并按两面切线夹角 `Ang/2` 取切线长 `Radius/tan(Ang/2)`, 再据球心到轴距离选环面或球面及轴方向 (`ChPlnCon`/`ChAsymPlnCon` 同法处理平面×圆锥倒角); springrep `rolling.rs:850-1042` 的 `Ring` 直接保存子午 `centre/contact`、环面中心/主半径与管弧角, 并按 `tube` 角符号构造任意扫角经向接缝; cadrs `rim_blend.rs:47-180` 的 `Meridian` 将 Plane/Cylinder/Cone 化为子午直线或圆求偏移交点; SolidCore `fillet_exact/class.rs:1586-1660` 按同轴圆锥偏移线分类. 本仓据此把局部平面-圆柱整圆修补泛化到正半角直圆锥壁: 由两面切向夹角求楔角切线长与母线触点, 环面主半径取平面接触圆半径, 经向接缝弧按平面/圆锥触点方向构造任意扫角, 壁接触圆按轴线投影通用化, 并保留平面内/外环与凸/凹两侧及局部拓扑复制; 新增手工轴对称底板+锥台凸台实体上的精确体积、底顶双棱边一次选择与刚体变换测试.

- **平面多环面 (孔/多内环) 补充 (2026-12-20)**: cadrs `classify.rs:371-395` 的 `in_face` 遍历 face 的全部 loop polygon, 先以点到线段距离判边界, 再逐环 `point_in_polygon` 奇偶翻转; `classify.rs:234-300` 的 `face_polygons_kept` 按环缓存多边形并在面新增环时只重采样新环; `fillet/seam.rs:164-306` 寻缝避开 holes, `fillet.rs` 的 `hole_face` 与角点逻辑处理面内孔; springrep `sew.rs:740-790,1440-1480` 对每个 face 按 `face.loops` 顺序重建全部环并处理空环; OCCT/Mitcad 补丁集记录孔打断边环 (3426) 及孔口圆角/倒角场景. 本仓据此将平面直边引擎的 `FaceRec` 改为多环 `loops/polygons/outer`, 面内方向改用环内边有向切向与面法向叉积 (避免孔内环凹角沿邻边错向), 点面包含采用全环奇偶判定, 重建逐环生成并恢复 outer 掩码; 同时保留既有 outer 单环输入与 `vertex_chamfer` 单环约束兼容.

- **同轴回转壁对局部修补补充 (2026-12-20)**: springrep `rolling.rs:850-1042` 的 `Ring` 支持两面任选同轴 `Plane/Cylinder/Cone/Torus/Sphere/Revolution`, 在子午半平面保存球心与两接触点, 环面中心取球心轴向高度、主半径取球心到轴距离, 经向接缝覆盖任意 `tube` 扫角; `rolling.rs:950-1050` 的 `ring_of` 逐链接校验圆心在轴、同轴面与整圈封闭; cadrs `rim_blend.rs:1-180,220-450` 的 `Read::of` 对两同轴回转面作子午 `Meridian` 偏移求交, `cut_whole` 同时裁修两面并重建双面接缝/新接触圆; SolidCore `fillet_exact/class.rs:1500-1690` 按同轴回转面偏移线求交分类. 本仓据此新增 `try_blend_revolved_pair_rim`, 支持相邻面为同轴 `Cylinder`/正半角 `Cone` 的整圆棱边: 从两面环方向与接缝线导出面法向并校验载体自然法向, 共用楔角切线长/球心环与双面接触圆, 分别裁短两面接缝并构造环面或回转线性倒角带, 保持局部拓扑复制与其他未改几何不变; 新增手工圆柱-圆锥轴体凹棱边的精确圆角/倒角体积测试.


- **同轴壁对多棱边一次选择补充 (2026-12-20)**: springrep `rim.rs:59-120,306-409` 的 `rims` 接收 `picked:&[Picked]` 多选圆棱边并按序重建/检查; cadrs `rim_blend.rs`/`fillet.rs` 对多圆棱边链逐条解析; 本仓复用既有 `try_blend_plane_revolved_rims` 多选重定位 (`find_rim_edge` 圆心/法向/半径/端点) 模式到同轴圆柱/圆锥壁对, 顺序修补并支持阶梯轴上下多条凹/凸连接棱边一次选择, 同时保留未改几何与前步新增混合带; 新增手工阶梯轴双连接棱边精确体积测试.

- **平面-球面圆棱边补充 (2026-12-20)**: cadrs `rim_blend.rs:47-180` 的 `Meridian::Circle` 对 Sphere 保存圆心/半径/out 符号, `moved_in(k)` 按法向偏移半径, `meets` 做线-圆和圆-圆交点; `rim_blend.rs:1100-1185` 的 `rim_chamfer`/`rim_chamfer_at` 由偏移子午线交点与足点生成倒角, 并明确曲面上等距倒角接触取以 rim 为心、距离为半径的圆与子午线交点; springrep `rolling.rs:850-1042,950-1050` 的 `Ring` 支持 Plane+Sphere 同轴环面, 环面中心/主半径和任意管弧扫角; SolidCore `fillet_exact/class.rs:1500-1690` 对球面偏移圆与平面线求交分类. 本仓据此新增 `try_blend_plane_sphere_rim`: 子午面上平面偏移线与球面偏移圆求交得球心、两触点与环面参数, 球面倒角采用 rim 半径圆求交语义, 球面接缝圆边按参数角求新区间并保留原大圆载体; 同时新增手工上半球底板凹棱边圆角/倒角 Pappus 精确体积测试.

- **多环平面面顶点倒角补充 (2026-12-20)**: cadrs `classify.rs:371-395,234-300` 以全环 polygon 奇偶包含处理带孔面, `fillet.rs` 顶点/孔面逻辑覆盖多环; springrep `sew.rs:740-790,1440-1480` 逐面逐环重建并保持环序. 本仓复用第十片 `FaceRec{loops,polygons,outer}` 多环结构把 `vertex_chamfer` 从单环扩展到带直边内环的平面多环体: 全环收集/顶点过渡查找/逐环重建并恢复 outer 掩码, 孔环与未改边原样复制; 新增矩形通孔板外角顶点切角精确体积测试.


- **球面-回转壁同轴圆棱边补充 (2026-12-20)**: cadrs `rim_blend.rs:47-180,1100-1185` 的 `Meridian` 对 Sphere 圆与 Cylinder/Cone 直线做偏移/求交, `rim_chamfer_at` 定义曲面等距倒角取 rim 半径圆与面子午线交点; springrep `rolling.rs:850-1042,950-1050` 的 `Ring` 对 Sphere+Cylinder/Cone 等同轴回转面保存子午中心/接触与环面主半径/任意管弧; SolidCore `fillet_exact/class.rs:1540-1625` 用 `Meridian::Line`/`Meridian::Circle` 与 `circle_offset_meridian` 分类同轴偏移交点. 本仓据此新增 `try_blend_sphere_revolved_rim`: 球面偏移圆与圆柱/圆锥偏移线求交过滤多根, 球面接缝大圆与回转壁直线接缝分别裁短, 生成环面/回转线性倒角带; 新增手工圆柱-浅球冠体凸连接棱边圆角/倒角 Pappus 精确体积测试.

2. **精度分两层是共识**：
   - **精确类（G-01 必须有）**：平面/平面直边→圆柱或平面倒角；平面/圆柱（含边界圆/直边条件）→环面/圆柱；平面/圆锥→有理二次/四次曲面；同轴回转、平行圆柱、球/柱/锥等闭式类。OCCT 用 `ChFiKPart_*` 逐组合解析；SolidCore 用 Dahl–Krasauskas 分类表统一生成精确有理面；cadrs/springrep/geop 对圆柱/环面/平面等闭式直建。
   - **通用层**：滚动球/倒角站位 + 沿链自适应布站 + 截面带构造。OCCT 用 `BRepBlend_AppSurf`（AppDef 拟合）；cadrs/springrep/geop 用**跨截面精确有理二次弧 + 沿链插值/蒙皮成有理 B-spline（横向 2 次、纵向 3 次）**，并在站位间中点按偏差加站；SolidCore 更进一步把面存成“定义 + 认证 B-spline 网”，用区间/Krawczyk 证明误差界 ε，只有导出时才展平。
3. **角点处理是复杂度的主要来源，也正在收敛为少量事件**：
   - 开放端：边/面终止，blend 面与端面求交得到 end rib；切向端面处 Jacobian 奇异，SolidCore 给出渐近律 `a ∝ s^(k/2)`（t=√s 正则图），springrep 有 vanish 端，geop/cadrs 用端面裁剪或拒绝。
   - 两条圆角在顶点相遇：等半径平面间两圆柱在角平分面上交于精确二次曲线（SolidCore `exact_mitre_curve`；geop/cadrs/springrep 用曲面求交或截面交线）；凸凹混合可 roll-over（SolidCore 固定先凸后凹，springrep 有对应选项）。
   - 三条等半径同凸性圆角在顶点相遇：球心到三面等距的球角（球面片，精确有理球面）；三条倒角：倒角平面延伸到交点或通过三交点的 facet 平面。
   - 其余（不等径、≥4 条、混合凸性、G2）：退为 `Setback`（切回一段并填认证/平滑补片），cadrs/springrep/geop 均有三直边正交平面后退角的解析实现（球 + 三环面补片或 NURBS 盘）。
   - OCCT 用“顶点条纹数 1/2/3/>3 + 各 Builder_C* 特例”实现，分支极多且代码老旧；现代实现用一个分类器 + 拒绝兜底（SolidCore `BlendCornerEvent`、cadrs 场景枚举、geop corner 规划）。
4. **拓扑重建出现两条路线，趋势是局部裁剪/定义面**：
   - **局部裁剪**：rails 压印到支撑面 → 切开并丢弃边侧材料 → 放入 blend 面 + 端/角补面 → 缝合并校验。cadrs 新路径明确“no boolean”；SolidCore 的 generic blend 自身完成裁剪与缝合；springrep 对规则端面直接 strip/sew。
   - **工具实体 + 布尔**：截面沿边蒙皮成工具实体，凸边 cut / 凹边 fuse（cadrs 旧路径、springrep 非方形端回退、geop、Workpiece）。实现快、复用布尔，但工具面需留 margin、与体面共面/相切时布尔易出细碎面；结果拓扑与历史被布尔污染，性能与鲁棒性风险高；成熟实现只把它当回退/原型。
   - OCCT 既不建工具实体也不直接切面，而是把 blend 曲面/曲线/交线写入 `TopOpeBRepDS`，再借旧 `TopOpeBRepBuild_HBuilder` 统一切割合并原拓扑——本质也是“印刻后重建”，但绑定了大套旧布尔 DS。
5. **工程坑与失败语义（各实现反复踩到）**：
   - **折叠/空间检查**：球半径必须小于支撑面沿接触处的曲率半径（偏移面焦点）；截面弧需单调（不回头）；否则翻折。SolidCore 用 Lukács 基本形式条件 `h_i(r) = (E−rL)(G−rN)−(F−rM)² > 0` 与截面单调条件精确判定并拒绝，绝不静默裁剪或改小半径。
   - **触点必须留在面域内**：rails 跑出支撑面边界（cliff/窄面/孔/缝）要按明确策略处理：SolidCore 在 crease 处裁掉溢出并移动锐边（凹倒角 flush 到延续壁）；springrep/geop 有 Cut/Shrink/Ride；无策略时拒绝。缝隙/周期面跨 seam 要正确展开。
   - **站位间误差控制**：仅过半站采样不是证明；SolidCore 用区间/二阶导数界证明整段；cadrs/springrep/geop 用中点偏差 + 自适应加站并在 rail/边界上加包络（`enclosing_pad`）保证裁剪不切进材料；逼近误差必须记入偏差（TL-01），不得事后放大容差。
   - **切向端/尖灭**：球与两面同时相切处 Jacobian 消失，不能直接行走过去；需解析端律或单独求交/正则图，否则发散/漏端。
   - **混合凸凹顺序**：圆角是先加后减的非交换操作；SolidCore 固定“先凸后凹”并由凸性决定顺序，不能依赖用户选择顺序。
   - **角点相互作用**：相邻 blend 带会相交/贴边；SolidCore 用 band crossing/rail touching 预检并在面造好前插顶点；否则出现环自交或细碎面。
   - **历史/偏差**：所有参考内核的 history 都较粗；本仓 N-02/N-09/N-10 要求输出面/边带角色来源，必须从构造时记录，不能从几何反推（见 requirements 4.14）。
6. **许可处置**：OCCT 只读行为参照，代码/注释不复制（规则 7，类名/文件名只记入本文件与 tech-selection）；Mitcad 对 OCCT 的补丁（LGPL-2.1-only WITH OCCT-exception-1.0）同样只读行为/机制参照，不复制；其测试（MIT）可改写/重实现并注明出处；rcad-pro 只读对照；SolidCore/cadrs/springrep/geop/Workpiece 为 Apache-2.0 或 MIT/Apache-2.0，可按规则 6 参考机制后以 ocad 自有类型改写并记录出处/差异；brepkit 为 AGPL-3.0，只读不取代码；truck 为 MIT/Apache-2.0 仅参考原型。

### Mitcad 对 OCCT 的补丁集（补查，2026-12-20）

- **性质**：Mitcad 不是另一个内核，而是 0.93.0 快照（commit `946268f`，2026-12-18）里对 OCCT 8.0.1 打了 **589 个补丁** 的产品级 CAD。`third_party/vcpkg-ports/opencascade/` 下 589 个 `.patch`（0001–0005 来自 vcpkg MIT；0006+ 为 Mitcad 修改 OCCT，按 OCCT 许可为 LGPL-2.1-only WITH OCCT-exception-1.0）；配套 `docs/` 164 篇主题说明和 1.7 万行 `opencascade-patch-tests.md`（逐补丁列“打前失败/打后通过”的测试）。补丁规模从 0.68.0 的 343 个增至 0.93.0 的 589 个，其中按文件名含 fillet/chamfer/blend/chfi 计 424 个——**圆角/倒角是 OCCT 最大的缺陷富集区**。
- **验证方法**：全量套补丁后跑 OCCT 自身 15,801 个 DRAW 用例 + 7,553 个 GTests，对每个差异按补丁序二分定位到具体补丁并修正到“break 0, fix N”；每补丁另绑一个“无补丁即失败”的 MIT 回归测试（`geometry/tests/port/` 265 个文件；另有 `test_fillet_*.cpp`/`test_chamfer_*.cpp` 等 157 个 fillet/chamfer/blend 测试文件）；3 处有意打破 OCCT 官方参考值的行为都写成专文+专测（0075 真滚动球令 `blend/simple` C8/D1 参考面积 +1.4%；0100 偏移消失面报 not done；0153 全圆角 bug119）。这是目前最系统、可交叉验证的 OCCT 弱点地图与修正行为目录。
- **对“真滚动球”的纠正**：stock `BlendFunc_ConstRad` 把两接触点限制在导标法平面内并投影法向，只在法向垂直于边时才是滚动球；quarter cone 三边圆角实测球心到两面距离差最大 0.052（C8）/3.4（D1），板与斜 40° 杆差 0.014。补丁 0075/0170/0171 改为：球心沿两面单位法向各偏 r，截面是过球心且含两接触法向的平面内的球弧；导标参数只用于挑球（接触点中点落在导标法平面）。`SurfRst`/`RstRst` 滚在边上时球心到边距离 r 且边切于球。对 ocad 的含义：站位方程直接按这一几何不变量建立并写单测（每点距球心线/法向偏移 r），不沿用 stock “法平面内投影”近似。
- **边溢出/骑乘/吞面是最大缺口**：stock 在圆角/倒角宽于相邻面时大面积失败或出无效体；Mitcad 补丁把行为扩展为：球接触离开面后落到面外或对面远边、或沿远边滚动（`StartSolOverflow`、`ObstacleEdge`、`SurfRst`/`RstRst`）；窄面被整片消耗（`ChFi3d_CutConsumedFaces`、接触沿整条面边）；两层圆角带在窄面重叠时后做的骑在前者的接触线上（`RideOnOverlap`），凸-凸/凹-凸/三带/带角点都有专门处理（1640–1659、1720–1730 族）；接触越界处由端面/对面/孔壁裁剪，面可增长或收缩。对 ocad 的含义：`contact ∈ {面内, 面边界, 面外落到支撑面, 面上远边滚动, 两远边之间}` 必须作为站位模型的一等状态，从 S2 起按事件族实现，不是事后补丁。
- **角点/端点远超“三边球角+mitre”**：Mitcad 记录并修正了消失端/切向端在容差内吸到顶点（0130：两接触距顶点 < 0.01r 且法向差 < 0.002 rad）、周期面跨缝取点限制在半周期内（0211；只有整周期面才有缝）、短边/分裂面/端面边界外求交（0281/0282）、站立端片合并（0283）、两等径圆柱交线的精确椭圆 mitre（0210）、圆角更宽于球时沿远边滚动并在端部成环面（1500 等）、两管间静止球的角点（1520–1523）、角点顺序（1781）、多面共点/极点/缝等。对 ocad 的含义：角点事件表要在 `End/Join/Turn/Ball/Chamfer/Setback` 之外预留 `Vanish/SnapToVertex/StandingPiece/RiderCorner/StationaryBall/PeriodicSeam` 等事件类型与失败诊断，不要一开始把角点简化成封闭枚举。
- **倒角专有修正**：倒角宽于邻面（0140–0149）、盲孔口沿深至孔底（1110/1117：接触在边界上的端吸附到周期面最近顶点副本）、四个以上平面倒角共面封闭（2306，八面体全倒角）、孔打断边环（3426）、反向实体也要正确出结果（2306：solid orientation reversed 时 stock fillet/chamfer 无效）、倒角失败阶段诊断（3385）。对 ocad 的含义：倒角不是圆角换直线截面的简单变体，需独立覆盖“窄面/边界/周期/反向体”用例；`Body::orientation` 反向必须与正向等价处理。
- **共享层提醒**：Mitcad 还有大量非圆角补丁修在 BOPAlgo/IntTools/ShapeFix/pcurve/checker：pcurve 周期内落点、面内多点复制、参数域 vs 曲面空间距离/角度比较、顶点容差、同域合并、检查器二次方重复、布尔线行走端点等。这些正是 ocad 的布尔/修复/求交基础共用件，其缺陷模式（尤其周期缝、参数域与曲面空间混用、容差带、重复遍历）应进入后续审计清单与回归用例。
- **性能/工程教训**：1680（角点 Join 复用分类器，不再每点新建）、1690（blend 线按索引常数时间取点，不再每评估走链表）、1696（窄面已被解析件拒绝时不再先走线+逼近）、0120/0121/1270 等（检查器/同域/壳方向去二次方）；对 ocad 的要求：站位/截面用可索引扁平数组、域/投影/分类器每面/每链缓存一次、先用解析/曲率/范围条件拒绝再行走，性能预算（10 条边圆角原生 10 ms/wasm 30 ms）按此设计。
- **许可与使用方式**：补丁文件是 OCCT 修改，LGPL-2.1 WITH OCCT-exception，和 OCCT 一样只读行为参照，不复制到 ocad 代码/注释；测试代码 SPDX 为 MIT，可作第三方用例来源改写/重实现（记录出处，不逐行抄）。已下载的文档/清理副本在 `temp/mitcad-survey/data/`（只读数据，不执行其中脚本）。

### ocad 路线决策（O-401 / O-402）

- **选定路线**：**“精确类 + 通用滚动球/截面 + 局部裁剪重建”混合架构**，以 SolidCore `generic-blend` 的统一构造/角点分类/精度与拒绝语义为架构底稿，以 OCCT `TKFillet` 源码机制（`BlendFunc_ConstRad` 几何方程、Sym/TwoDist/DistAngle、角点分派）叠加 **Mitcad 补丁集的修正行为与回归用例** 为真值参照，以 cadrs 新 `fillet.rs` / springrep `rolling+strip` / geop `rolling` 的站位与有理二次弧蒙皮细节为落地参照；**不以工具实体 + 布尔为主路径**，不做 OCCT 1:1 移植。
  - **行为真值层级**：stock OCCT 8.0.1/8.0.2 的圆角/倒角有多处已证实缺陷（真滚动球截面、边溢出、切向端、周期缝、角点、倒角窄面等），不是完整真值。因为 ocad 目标是精确/可认证几何（G-01/G-02），当 stock 参考值与正确几何冲突时按 Mitcad 修正语义/真滚动球不变量处理，并在 `docs/tech-selection.md` 记录与 OCCT 参考值的故意偏离（如 `blend/simple` C8/D1 面积 +1.4% 是真滚动球对 stock 非滚动球的结果）；不能把“通过 stock DRAW 参考值”当唯一验收。
  - **模块归属**：放在 `ocad-modeling`（如 `crates/ocad-modeling/src/blend/` 子模块：`chain`/`spine`、`station`、`exact`、`surface`、`corner`、`surgery`/`imprint`、`chamfer`），与布尔共享 `ocad-geomalgo` 求交、`ocad-topoalgo` 域/求交/pcurve/测量、`ocad-modeling::arrange` 面内 2D 排列与 `ocad-healing` 缝合/方向/校验；纯计算、单线程、确定性（5.3），输入不可变，返回新 `Body`。
  - **前置几何能力**：为 `ocad-brep::Surface` 补齐一、二阶偏导/曲率（或提供 `ParamSurface` 端口上的 Weingarten 二阶导；BSplineSurface 已有 u/v 一阶导，需补混合二阶导），供 Newton Jacobian、曲率/焦点检查和自适应布站使用；`ocad-geomalgo` 复用曲面-曲线求交/投影/极值做 rail 退出与端事件；`ocad-topoalgo::domain` 做触点面域判定。
  - **统一数据模型**：
    1. `BlendChain`（Spine）：有序边/使用方向/两侧面/顶点/开闭与端状态/半径律（常量先，线性/变半径后），由用户选边按切向链 propagation 生成（对齐 `ChFiDS_Spine/FilSpine` 与 SolidCore `FilletSession`）。
    2. `BlendStation`：参数、两足点 `(u1,v1,u2,v2)`、接触点/法向、球心（圆角）或倒角参考点、截面（精确有理二次圆弧或直线）、截面平面/切向、**接触状态**（面内 / 面边界 / 面外落到相邻面 / 在面远边上滚动 / 两条远边约束 `RstRst`）以及所在面/边引用；圆角站位须满足真滚动球不变量（球心沿两面法向各偏 r，截面在过球心且含两接触法向的平面内；边上滚动时球心距边 r 且边切于球）；同一条链上所有量从同一 station 解派生。
    3. `BlendSurface`：已知解析类直接落 `Surface::{Plane,Cylinder,Torus}` 或精确有理 `BSplineSurface`；通用类为横向精确有理二次弧 × 纵向插值（三次）的有理 B-spline 带，带偏差界与来源记录；中期在 G-02 认证框架落地后可升级为 SolidCore 式“定义面 + 认证网”，不作为 P0 前置。
    4. `BlendCorner`：按事件分类的结果（End/Join/Turn/Ball/Chamfer/Setback/Refuse），先实现 P0 子集，其余返回结构化 `Unsupported` 带原因/可选最大可行尺寸。
  - **流水线（五段）**：
    1. **选择与成链**：选边（id 或面名对）、按切向/平滑容差成链、判凸凹与两侧面、闭合/周期与缝处理、开放端定端面状态；检查半径/距离为正且两条边面可用。
    2. **精确类分派**：面类型 + 边曲线类型查表（OCCT `ChFiKPart_ComputeData` 组合 + SolidCore Dahl–Krasauskas 表）：平面×平面直边→圆柱/倒角平面；平面×圆柱/圆柱×平面（直边或圆边）→圆柱/环面/平面；平面×圆锥、同轴回转、平行圆柱、球×柱/锥等闭式直接生成精确解析/有理面与解析 rails/pcurves；不匹配进通用层。
    3. **通用站位与行走**：初始站位用多起点/括号法解（边点、法向平分面、相邻面投影）；沿链用预测-校正 Newton（4 未知 `(u1,v1,u2,v2)`，按真滚动球几何：球心沿两面单位法向各偏 r + 截面平面过球心且垂直/含接触法向约束；倒角按两距离/角度给触点，直线截面），步长按转角/弦高/二阶导控制；检测并求解事件：边/面域边界、端点/端面、切向尖灭（`a∝s^(k/2)` 或拒绝）、**接触出界（面外落到相邻面、沿远边滚动的 `SurfRst`/两远边 `RstRst`、窄面被整片消耗、两层带重叠 `RideOnOverlap`、接触沿整条面边、端面/孔壁裁剪）**、另一条 blend 的 rail 相交、支撑面焦点/折叠；跨链逐段独立求站并共享截面。触点在面域内/边界/面外由 `ocad-topoalgo::domain` 判定；解析/曲率/范围拒绝检查先于行走和逼近执行。
    4. **曲面成型与角点**：精确类直建（含 Mitcad 0500 的圆柱×圆锥/锥×锥同轴环面类）；通用类按站位生成有理二次截面行，沿链三次插值/蒙皮，按站位中点偏差与曲率自适应加密，直至 ≤ 目标公差（站位/截面以可索引扁平数组保存，近似与求值不重复走链）；边界行/rails 做保守包络并记录偏差。角点事件表按 SolidCore 分类 + Mitcad 案例扩展：P0 实现自由端/端 rib（端面与 blend 求交或截面截断）、切向链共享截面、三边等半径同凸性球角（精确球面片）、倒角顶点平面/mitre、两 blend 相交 mitre（解析等径圆柱/椭圆 `0210` 优先，否则 `ocad-geomalgo` 面面求交）；S2/S3 依次补消失/切向端容差吸附到顶点、周期面跨缝取点半周期、站立端片合并、角点宽于球时滚动/静止球角、`Setback`/混合凸凹 roll-over；未覆盖事件返回类型化 `Unsupported` 并带原因/可选最大可行尺寸。
    5. **局部裁剪与重建**：把 rails、端 rib、角点 crease 压印到支撑面/端面（复用/抽出 `ocad-modeling` 现有 2D 排列走环与面重建逻辑：目前在 `boolean.rs` 内，同源 `arrange.rs` 尚未挂入 lib，需先抽成共享模块；pcurve 生成用 `ocad-topoalgo`）；切除被 blend 取代的边侧条带与小面（含被消耗的整张窄面）；加入 blend 面与端/角补面，赋 pcurve、统一朝向（兼容 `Body::orientation` 反向，Mitcad 2306）；用 `ocad-healing` 风格缝合/校验为 shell/solid；更新顶点/边/面容差与偏差（TL-01）；按 N-02/N-09/N-10 记录输出面/边来源（blend 面 = 替换被选边的“新生成面”，支撑面 = 修改/分割，新边 = rail/相遇/角点，来源带角色），不依赖几何推断。**失败诊断**按阶段记录（选链/精确类/起始站位/行走到边界或边/曲面成型/角点/裁剪/校验，失败轮廓/顶点/边/角点及原因），对齐 Mitcad 0320/0330/3385 与需求 A-02/5.4。
  - **倒角**：与圆角共用链/成链/站位/重建，仅截面场用 order-0 直线与距离/角度约束（对称、双距离、距离-角度）；除圆角同等的边界/窄面/周期/角点约束外，还要覆盖 Mitcad 倒角专有案例：倒角宽于邻面（面增长/收缩/被消耗）、接触沿闭合面边/周期面顶点吸附、孔打断边环、四个以上平面倒角共面封闭（2306）、反向实体（`Body::orientation`）等价正向处理、失败阶段诊断（3385）；顶点倒角按 SolidCore `vertex_chamfer` / cadrs `convex_chamfer` 语义单独做解析平面切削（三直边顶点处过三边距离点的平面），可作为独立小切片先落；2D 平面轮廓圆角/倒角（O-406）另设轻量 2D 算法（OCCT `ChFi2d` 的解析 lines/arcs + 数值任意曲线两档），不混入 3D 内核。
  - **不选的路线与理由**：
    - **OCCT `TKFillet` 1:1 全量移植**：TKFillet 74.9k + 旧 DS/Build/Tool 约 58k 行，依赖 `AppSurf/Approx/Law` 与海量角点特例；rcad-pro 已移植约 97.7k 行仍带失败与未译边界（w189 等），成本远高于收益，且本仓已有现代 2D 排列/求交/重建栈，不应引入旧 DS 架构。
    - **工具实体 + 布尔为主**：虽有 Workpiece/geop/旧 cadrs 可参考，但工具面与体面共面/相切、margin、细碎面、角点互相作用与布尔污染历史/性能的问题已被各实现反复暴露；cadrs 新路径明确转向无布尔局部裁剪，SolidCore generic blend 也不依赖布尔。仅允许在开发早期做个别解析用例的交叉核对，不作生产主路径。
    - **纯解析类**：无法覆盖 NURBS/任意解析面组合与角点/溢出，不满足 O-401/O-402 的通用性。
    - **默认网格/数值近似**：违反 G-01（解析保持）与 G-02（精确性类别/误差界并存），不做。
    - **把 stock OCCT 参考值当全部真值**：Mitcad 0075 证明 stock `blend/simple` C8/D1 的参考面积本身来自非滚动球截面（真滚动球面积 +1.4%）；对应 ocad 的精确性目标，按真滚动球/正确几何实现并记录故意偏离，只把 stock 参考值当对照而非唯一验收。
  - **分片与验收建议**：
    1. **S1（P0 最小闭环）**：常半径圆角 + 对称/两距离/距离-角度倒角，直边/圆边 × 平面/圆柱/圆锥/环面精确类（含 Mitcad 0500 同轴圆柱-圆锥/锥-锥环面）；自由端裁剪 + 切向链共享截面；三边等半径同凸性球角 + 倒角顶点平面；局部裁剪/缝合并接通；**真滚动球几何不变量单测**（每点距球心线/两面法向偏移 r，借鉴 `test_fillet_rolling_ball.cpp`）；闭式体积/面积（G-01 精确保持）、拓扑/模型校验、原生/wasm 逐位一致、无 panic；DRAW `blend/simple` 与 `chamfer/equal_dist` 基础网格作行为对照（对 C8/D1 记录真滚动球偏离）。
    2. **S2（通用层 + Mitcad 弱点主线）**：任意解析/BSpline/NURBS 支撑面的通用站位 + 有理 B-spline 带 + 偏差界；两圆角顶点相交 mitre（解析等径圆柱/椭圆 + 通用曲面求交）；闭合边/缝/周期；**接触出界/边溢出主线**：球/截面滚到面远边或面外（`SurfRst`/`RstRst`、两远边）、窄面被消耗、带重叠 `RideOnOverlap`、接触沿整条面边/孔边、端面/孔壁裁剪、面增长/收缩；消失/切向端容差吸附、站立端片/短边/分裂面角点；结构化错误（失败阶段/轮廓/顶点/边/角点/原因+可选可行尺寸）；DRAW `blend/complex`、`chamfer/*_complex` 对照；替换 `ocad-draw/src/blend.rs` 的窄特例并接回一般命令。
    3. **S3（P1/P2 扩展）**：变半径（球族包络平移接触圆）、圆锥/G2 截面、setback 角、混合凸凹 roll-over、静止球/滚动角点、face 圆角 (O-404)、full round (O-405)、2D 圆角/倒角 (O-406)；G-02 认证框架成熟后评估 SolidCore 式定义面 + 认证网；性能核对 5.2（10 条边圆角原生 10 ms/wasm 30 ms，含 Mitcad 1680/1690/1696 的缓存/扁平索引/先拒绝后行走教训）与 99% 回归成功率目标。
  - **验证语料**：OCCT DRAW `blend`（7 网格）、`chamfer`（9 网格）、`fillet2d`（2 网格）按 `ocad-draw` 语料框架逐步接入（先 `blend/simple`、`tolblend_simple`、`chamfer/equal_dist` 等基础档，再进 complex）；外部检验接 `brep-conformance` fillet/chamfer 族与 `brep-bench` fillet/chamfer 目录；SolidCore `docs/generic-blend.md` 的案例分类（End/Join/Turn/Ball/Chamfer/Roll-over/Setback/overflow）作为边角用例清单，不复制其代码或数据；**Mitcad 测试场景**（MIT 许可：`geometry/tests/test_fillet_*.cpp`/`test_chamfer_*.cpp` 157 个测试文件 + `geometry/tests/port/` 265 个逐补丁回归，重点 0075 真滚动球、0011/0013/0016 溢出/骑乘、0130–0540 角点、0140–0149 倒角溢出、1680/1690/1696 性能）改写为本仓合成体回归（注明出处，不复制代码）；与 OCCT 对照体积/面积/拓扑数与角点类型，不要求序列逐位一致。

### 补充调研：回转壁圆周棱边与精确类构造 (2026-12-20)

- **SolidCore** (`solidcore-kernel/src/blend/fillet_exact/class.rs:803-852,1060-1200,1533-1684,1819-1875`; `solidcore-blend/src/blend/fillet_exact.rs:2370-2388`; `fillet_solver/p2.rs:1985-1993,2207-2214`): 先按面轴线/圆脊分类 exact class (平面与同轴圆柱/圆锥给出圆脊, 平面斜切圆柱/圆锥给椭圆/抛物线/双曲线脊), 再把回转面/平面化成子午半平面 `(rho,z)` 的直线或圆求偏移交点 (平面 `z=const`, 圆柱 `rho=R`, 圆锥 `rho=tan(alpha)*(z-z_a)+offset/cos(alpha)`), 交点即环面主半径/轴向高度; 倒角线性截面回转给出圆锥/圆柱/平面环 (`circle_chord_implicit`: `z差/半径差->圆锥或圆柱`), 退化到轴线时退为球/点. 角点/链分离: 选择链按切向/同凸性传播, 构造时闭合圆棱边作为 360° 整圈无角点.
- **cadrs** (`crates/cadrs_kernel/src/native/fillet_geom.rs:757-803,870-926,1021-1110`; `rim_blend.rs:1-190,220-311`; `fillet_prism.rs:971-1055`; `blend.rs:4255-4308`; `lib.rs:1982-2045`): `exact_strip` 对任意同轴回转面+圆脊直接由中间球心得到环面 `Torus{axis_pt, rmaj, rmin=r}` (主半径为球心到轴距离), `rmaj≈0` 退化球面, 内/主轴分支拒绝; `exact_flat` 对两触点圆按 `h` 与 `rho` 选平面/圆柱/圆锥 (`half_angle=atan2(dr,dh)`). `rim_blend` 用整个圆棱边和半平面子午线解析求偏移交点 (线-线/线-圆/圆-圆), 得出两触点圆后回转成精确倒角面, 不匹配/触点越面 (`LeavesFace`) 返回 `None` 交回通用局部裁剪. 切向链传播按端点切向 0.1° 图搜索, 但要求整链同半径/截面一致后一起送入 planner.
- **springrep** (`src/blend/rim.rs:59-177,229-267,306-409`; `src/blend/rolling.rs:863-1042,2334-2347,2504-2667`; `src/blend.rs:3288-3386`): 专有 `rim` 快速路径仅收单壳平面+同轴圆柱整圆棱边, 经重新校验后整体重建并带完整检查器; `Ring` 通用轴对称为圆脊环面核心 (子午坐标 `(radius,height)`, 球心点在偏移两线交点, 环面 `major=center.x, z=center.y, minor=r`), 只要两面均关于同轴回转不变即出精确环面; 滚球站位于面法向偏移和截面切向; 相位/链按切向延续并允许 <=5° 折角进入命名角点, 接触滑移/跳面显式事件.
- **Workpiece** (`lib/shape/src/roll.rs:2491-2588,3329-3420,3483-3561`; `lib/shape/src/blend.rs:1037-1092`): 通用 NURBS 站位解 4 未知脚点 (`P0+n0*off=P1+n1*off`, 中心过边点法平面), 但用 `Motion::keeps` 检查面在平移/绕轴旋转不变, 不变则直接移动第一个有理二次截面到所有站位, 因而圆柱/圆锥/环面等回转类自然得到精确环面/圆锥扫掠; 强调截面弧应在过球心与两接触点的平面内而不是盲目取边法平面.
- **OCCT / Mitcad** (`ChFiKPart_ComputeData_FilPlnCon.cxx`, `ChPlnCon.cxx`, `ChAsymPlnCon.cxx`; Mitcad `fillet-edge-overflow.md`, `chamfers.md`, `opencascade-patch-tests.md` 4508): `FilPlnCon` 用平面-圆锥求交得圆脊 (仅轴垂直平面圆类), 偏移后由球心到轴距离与半角选环面/球面; `ChPlnCon` 支持平面×圆锥倒角的距离/角度与锥面半角; Mitcad 补丁强调触点须留在面域内、边溢出/窄面消耗、同轴回转与倒角圆锥/环面退化 (如平面与同轴环面倒角退为锥面) 等边界.

**本仓取舍**: 采用 SolidCore/cadrs 的“圆脊分类 + 子午半平面偏移交点”作为回转壁精确类骨架: 平面端盖与同轴圆柱/直圆锥台壁的任一圆周棱边都先在子午面求球心/触点, 圆角回转为环面、倒角回转为圆锥/圆柱 (半径相等) 或平面 (z 相等, 本仓当前不出现); 保留 springrep 的整圈棱边快速重建与严格落域拒绝, 不采用工具布尔; 参考 cadrs/springrep 记号但不用其实现代码, 以 ocad 自有 `BodyBuilder`/`Surface` 重建局部拓扑.

- **顺序叠加与已有混合带识别补充 (2026-12-20)**: cadrs `rim_blend.rs:220-330` 对每条完整圆棱边独立要求两面为同轴平面/回转面、整圈连续且方向一致, 子午线求偏移交点后重建并对退出面域 fail-closed; springrep `rim.rs:59-120` 先统计顶点度数、校验单实体/单壳、端盖圆心/轴/面配对后再重建; 本仓顺序叠加据此在已有带一侧保留解析载体不重建, 由 `Torus` 小半径/中心/主半径或 `Cone/Cylinder` 两触点圆反推并校验已有混合参数, 只对新选未混合端圆求截面后整体重建 canonical 体.

- **顶点圆锥/退化边补充 (2026-12-20)**: cadrs `rim_blend.rs` 的整圆棱边重建仅接受平面/同轴回转面配对, 面循环与拓扑中显式处理退化边; springrep `rolling.rs:51` 将圆锥顶点退化边作为 pole 处理, `ring_of` 接受圆锥等回转面; SolidCore `fillet_exact/class.rs` 子午偏移线/圆脊分类同样覆盖平面与同轴圆锥; 本仓据此为顶点圆锥底圆棱边补充 `try_blend_apex_cone_rim`, 输出保留顶点退化边并让校验规则允许其单次使用.

- **孔口圆棱边局部修补补充 (2026-12-20)**: springrep `rim.rs:1-430` 给出孔口整圆棱边的完整解析重建: 顶面单边内环、孔壁四边环、同轴圆柱向内, 环面 `major=rho+r, minor=r`, 中心在平面下 r, 顶接触 `p+r x`, 壁接触 `p-r n`, 接缝四分之一圆 `origin=on_top-r n, x_dir=n, y_dir=-x`, 复制其余拓扑/容差并替换顶面/孔壁环后过完整检查; cadrs `rim_blend.rs` 子午线求交与 `classify.rs::face_polygons`/`face_polygons_kept` 支持外环+孔环的面域判定; SolidCore 圆脊精确类按平面/同轴柱偏移求交得环面主半径. 本仓据此实现 `try_blend_hole_rim` 的本地修补 (复制未改实体、保留 pcurve/容差/窗口与壳方向, 仅重写顶面内环、孔壁环和新增环面/倒角面).

- **平面-环面整圆棱边补充 (2026-12-20)**: cadrs `rim_blend.rs:47-180,1100-1185` 的 `Meridian::Circle` 将环面子午线表示为圆, `moved_in` 偏移管半径, `meets` 处理圆-线与圆-圆交点并按 `near` 取最近根, `rim_chamfer_at` 以 rim 为心距离圆与面子午圆求交; springrep `rolling.rs:850-1042,950-1050` 的 `Ring`/`ring_of` 接受同轴 `Surface::Torus` 并在 `torus()`/`arc()` 中保存主半径、管半径与任意管弧; SolidCore `fillet_exact/class.rs:141-465,1533-1684` 的 `QuadricKind::Torus` 将环面读成距管心圆的管半径偏移圆, `Meridian::Circle`/`circle_offset_meridian` 做圆-圆/圆-线求交分类; Mitcad `chamfers.md:268-283` (patch 0481) 记录混合面带接缝保持原处的重要性 (接缝错拆会让后续沿该环面棱边的圆角失败). 本仓据此为平面与同轴环面两面整圆棱边新增 `try_blend_plane_torus_rim`: 子午面偏移圆-线求交取近棱边根 (圆角) 与 rim 半径圆-经圆交点取正向支 (倒角), 输出精确环面或回转直线带, 并按参数裁短环面接缝圆; 保留原环面非圆边、窗口/容差/pcurve 与壳方向, 并以同一体上顺序加工两条环面棱边的精确体积测试锁定接缝裁短后的后续混合; 多选顺序修补沿用 springrep `rim.rs` 多条整圆棱边按序重建的思路, 以 `(center, normal, radius, start_point)` 重定位后续棱边.

- **双球面整圆棱边补充 (2026-12-20)**: cadrs `rim_blend.rs:47-180,1100-1185` 的 `Meridian::Circle` 同时覆盖 Sphere 面且 `meets` 对圆-圆交点按 `near` 取近根, `rim_chamfer_at` 以 rim 为心距离圆与球子午圆求交; springrep `rolling.rs:850-1042,950-1050` 的 `Ring`/`ring_of` 接受球心在共同轴线上的两 `Surface::Sphere` 并回转两接触圆与环面; SolidCore `fillet_exact/class.rs:141-465,1533-1684` 的 `Meridian::Circle`/`circle_offset_meridian` 覆盖两球面偏移圆求交. 本仓据此为双球面整圆棱边新增 `try_blend_sphere_sphere_rim`: 两球面接缝大圆按参数裁短、圆角取偏移圆-圆交点近棱边根并生成精确环面、倒角取各球面 rim 半径圆-经圆交点正向支并回转直线带, 保留其余环/窗口/pcurve/容差与壳方向.

- **环面-回转壁整圆棱边补充 (2026-12-20)**: cadrs `rim_blend.rs:47-180,1100-1185` 的 `Meridian::Circle` 处理环面圆与 `Meridian::Line` 的线-圆求交 (倒角点取 `rim_chamfer_at` 的 rim 半径圆交点), springrep `rolling.rs:850-1042,950-1050` 的 `Ring`/`ring_of` 接受同轴 `Surface::Torus` 与 `Cylinder`/`Cone` 并保存两接触圆与环面主半径/管弧, SolidCore `fillet_exact/class.rs:141-465,1533-1684` 的 `QuadricKind::Torus`/`Meridian::Line`/`Meridian::Circle` 与 `circle_offset_meridian` 分类圆-线偏移交点. 本仓据此新增 `try_blend_torus_revolved_rim`: 子午面环面偏移圆与回转面偏移线求交取近根 (圆角), 或环面经圆与 rim 半径圆交点取正向支 (倒角), 输出精确环面或回转直线带; 分别按参数裁短环面接缝圆与回转面接缝直线, 保留其余拓扑/窗口/pcurve/容差与壳方向.

- **环面-球面整圆棱边补充 (2026-12-20)**: cadrs `rim_blend.rs:47-180,1100-1185` 的 `Meridian::Circle` 同时覆盖 Torus/Sphere 子午圆并对两偏移圆求交, `rim_chamfer_at` 以 rim 为心距离圆与面子午圆求交; springrep `rolling.rs:850-1042,950-1050` 的 `Ring`/`ring_of` 接受同轴 `Surface::Torus` 与 `Surface::Sphere` 两面并保存两接触圆与环面主半径/管弧; SolidCore `fillet_exact/class.rs:141-465,1533-1684` 的 `QuadricKind::Torus`/`Meridian::Circle` 与 `circle_offset_meridian` 覆盖两圆偏移分类. 本仓据此新增 `try_blend_torus_sphere_rim`: 以共同子午圆中心/半径统一球面与环面 (球心或管心圆), 圆角取一般圆-圆偏移近根、倒角取 rim 半径圆-子午圆交点正向支, 输出精确环面或回转直线带; 两面接缝大圆参数裁短并保留其余拓扑/窗口/pcurve/容差与壳方向.