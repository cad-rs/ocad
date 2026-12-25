# 开源 CAD 内核竞品与技术路线调研台账

本文档维护本项目的固定竞品 / 参照实现名录，并按功能模块以统一表格记录每次技术路线调研的实证结论。

**使用约定**：
1. 任何非平凡功能模块（曲面求交、极值/投影、布尔运算、倒角/圆角、偏置、网格剖分、STEP 交换等）动手设计前，均在本文件新增一节，按基线名录逐项核查源码（不靠印象或文档宣传，未逐行核实处显式标注）。
2. 每节末设「路线结论」，归纳行业收敛做法、主流坑点与 `ocad` 选型，精炼决策同步落入 `docs/tech-selection.md`。
3. 参照代码只读学习机制与边界，不直接复制（许可与改编纪律见 `docs/requirements.md` §5.7 与 `AGENTS.md` 规则 6/7）。
4. **参考源排除 (2026-12-24 用户指令)**: `rcad-pro/rocct`（含 `rocct-algo`/`rocct-draw`/`rocct-step`/`rocct-kernel`/`rocct-brep`/`rocct-tess` 及历史别名 `rcad-draw`/`rcad-step` 移植线）未完成且存在较多错误，不再作为参考来源；本文件中的 rocct/rcad 记录仅保留为历史调研，不作为实现依据。参考以 OCCT 源码、OCCT DRAW 测试语料及其他已核实开源实现为准。
5. **行为权威变更 (2026-12-25 用户指令)**: 上一条里“以 OCCT 源码与 OCCT DRAW 测试语料为准”的部分不再生效 (rocct 排除仍有效). 期望行为以两道外部门 (brep-conformance; SolidCraft 命名门与精度门) 的契约和独立真值为准; 机制参照优先读宽松协议的已核实开源实现, 非平凡设计至少对照两家; OCCT 与其他 copyleft 项目只读、只作交叉核对. DRAW 冻结为历史回归, 不再新增命令与 OCCT 输出对齐. 见 `docs/requirements.md` 0.41 (4.13、4.15、4.19、5.7) 与 `AGENTS.md` 规则 6、9.

---

## 0. 竞品与参照基线名录

| # | 名称 | 仓库 / 主页 | 语言 | 许可 | 血统与定位 |
|---|---|---|---|---|---|
| 1 | **OCCT** | https://github.com/Open-Cascade-SAS/OCCT (本地 `~/works/OCCT`) | C++ | LGPL-2.1 | 工业级开源 B-rep 内核，本项目功能与语料对标基线 |
| 2 | **SolidCore** | https://github.com/tangency-labs/solidcore (上游 NVIDIA SMLib / USD BRep: https://github.com/NVIDIA-Omniverse/usd-brep) | Rust | Apache-2.0 | 本项目定位与质量目标对标（精确或可认证几何，见 `requirements.md` §1.4） |
| 3 | **rcad-pro** | 本地 `~/works/rcad-pro` (已停止参考) | Rust | — | OCCT 1:1 Rust 移植参照库；**已停止参考（2026-12-24 用户指令：rocct 未完成且错误较多，不再查阅/引用）**，仅保留历史名录 |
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
| 22 | **nacre** | https://github.com/elgar328/nacre (2026-12-24 增补) | Rust (WASM) | Apache-2.0 | 纯 Rust 精确 B-rep CAD 内核：有理数/精确定义驱动拓扑判定，无全局容差，失败具名拒绝 |
| 23 | **3dcraft** | https://github.com/johancoppens/3dcraft (2026-12-24 增补) | Rust (WASM) | MIT | 面向 AI agent 的参数化 3D CAD 建模器 + 自研内核，动作即命令、结果逐项检查 |
| 24 | **Roshera-CAD** | https://github.com/varun29ankuS/Roshera-CAD (2026-12-24 增补) | Rust | AGPL-3.0 | Agent 原生 Rust B-Rep 内核：每次操作返回合法性证书，超出可验证包线具名拒绝 |
| 25 | **cadcore** | https://github.com/YATSKOVSKYI/cadcore (2026-12-24 增补) | Rust | MIT | 纯 Rust 解析 B-rep 几何内核（平面/圆柱/球/圆环），解析扫掠与 STEP AP203 导出 |
| 26 | **cadio** | https://github.com/thinksmart-systems/cadio (2026-12-24 增补) | Rust | Apache-2.0 | 面向人与 agent 的 3D CAD 系统：纯 Rust B-rep + NURBS 内核、CLI 与桌面应用 |
| 27 | **anvilcad** | https://github.com/swperb/anvilcad (2026-12-24 增补) | Rust | Apache-2.0 | SOLIDWORKS 风格参数化 3D CAD，自研精确 B-rep 内核，早期 0.2 |
| 28 | **arris** | https://github.com/arris-labs/arris (2026-12-24 增补) | Rust | MIT / Apache-2.0 | 面向 code-CAD/agent/CAE 的纯 Rust B-Rep 内核，操作返回溯源记录（生成/修改/删除） |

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

**调研问题**：`ocad-topoalgo` 的 E-08 隐藏线消除（指定视角下可见/隐藏轮廓线，以及基于细分结果的快速版）应选哪种总体架构与精度分档？核对范围：OCCT 8.0.2 `TKHLR`（`HLRBRep` / `HLRAlgo` / `HLRTopoBRep` / `Contap`，只读行为真值与语义参照）；本地快照 `temp/face-window-survey/repos/{solidcore,cadrs,springrep,brepkit,Workpiece}` 的 HLR 源码（只读；popkern/Fornjot 本地快照未检出 HLR 实现）。本节的 rcad-pro/rocct 记录为历史调研，已停止参考（2026-12-24 用户指令）。

| 实现 | 精度档与方法族 | 总体流程 | 轮廓/边与投影切分 | 可见性判定 | 成熟度、限制与可借鉴点 | 源码出处（已核实） |
|---|---|---|---|---|---|---|
| **OCCT 8.0.2**（LGPL，行为真值，只读） | **双档**：精确 B-rep + 三角化快速版 | 精确版 `HLRBRep_Algo`：`Add` 多形状 + `Projector` → `Update` 建 `HLRBRep_Data`/轮廓 → `Hide` 逐面隐藏 → `HLRBRep_HLRToShape` 输出 V/H × `{VCompound,HCompound,Rg1Line,OutLine,IsoLine}`；快速版 `HLRBRep_PolyAlgo`：要求形状已三角化，边是三角化上的折线，三角形遮挡边，`HLRBRep_PolyHLRToShape` 取结果；`HLRAlgo_Projector` 支持平行与透视（`Perspective()`/`Focus()`） | 轮廓由 `Contap`（球/柱/锥解析，一般面行走）；精确版边-面边界 2D 求交得干扰点，无干扰时用投影射线与面求交（`IntCurveSurface`）+ 2D 域分类（`BRepTopAdaptor`）判边在面内/外，再处理 ON/边界转移，重建可见/隐藏/ON 段；支持等参线（`nbIso`）、多形状、选择/显示接口 | 逐面干扰列表（IN/ON）+ 精确区间状态机；非布尔运算，`TKHLR` 只依赖 `TKBRep/TKernel/TKMath/TKGeomBase/TKG2d/TKG3d/TKGeomAlgo/TKTopAlgo`，不依赖 TKBO/TKPrim | 功能最全、工业级行为基线（37,861 行 C++，`TKHLR` 全包）；代价是依赖链重（Contap 行走、2D 分类、Hatch/Approx 等），rcad-pro 的 1:1 Rust 精确移植已达 37,073 行且多轮验收才通过 box/bug25813_1/ptorus，poly 线路仍单列未移植；OCCT DRAW 侧有自身崩溃案例（见 rcad-pro 计划） | `OCCT/src/ModelingAlgorithms/TKHLR/{HLRBRep/HLRBRep_Algo.hxx,HLRBRep/HLRBRep_PolyAlgo.hxx,HLRBRep/HLRBRep_Hider.cxx,HLRBRep/HLRBRep_Data.cxx,HLRAlgo/HLRAlgo_Projector.hxx,HLRBRep/HLRBRep_HLRToShape.hxx,EXTERNLIB.cmake}` |
| **rcad-pro rocct**（OCCT 移植，**已停止参考**，仅历史记录） | 精确 B-rep（OCCT 精确线路 1:1） | OCCT `HLRBRep_InternalAlgo`/`Data`/`Hider`/`EdgeBuilder`/`HLRToShape` 的 Rust 结构；精确线路已按 OCCT 验收 box/bug25813_1/ptorus；poly 线路 Stage 5 未开始 | 与 OCCT 精确版同构；`Contap` 轮廓 + `IntWalk` 行走 + 2D 分类 + 隐藏状态机 | 同 OCCT；验收含可见/隐藏质量与边数 | **不再参考（2026-12-24 用户指令：未完成且错误较多）**；该行仅保留为历史调研记录，机制以 OCCT 为准 | `rcad-pro/rocct/libs/rocct-algo/src/hlr/*`、`rcad-pro/rocct/docs/tkhlr-port-plan.md` |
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

**核对范围**：本地 OCCT 8.0.2 源码（`~/works/OCCT`，commit `83f9abe`，`src/ModelingAlgorithms/TKFillet` 约 74.9k cxx 行）；本地快照 `temp/face-window-survey/repos/{solidcore,cadrs,springrep,brepkit,Workpiece}` 与 `temp/oss-ssi-survey/data/geop`（2026-12-19 只读核对；truck 仅有 `truck-shapeops/src/fillet` 原型；popkern/Fornjot/vcad 快照未见通用 B-rep 圆角实现；SISL/IRIT/BRL-CAD 等本轮未逐行核对，不构成候选）。另补查 Mitcad 对 OCCT 8.0.1 的补丁集（`github.com/mitcad/Mitcad`，快照 commit `946268f`，0.93.0，2026-12-18；`third_party/vcpkg-ports/opencascade/` 589 个 patch、`docs/` 164 个主题文档、`geometry/tests/` 1109 个文件；本地只读副本在 `temp/mitcad-survey/data/`）。本节历史调研中的 rcad-pro/rocct 移植条目已停止参考（2026-12-24 用户指令：未完成且错误较多）。

| 内核 | 是否有自研实现 | 方法族 | 核心机制（数据结构 / 求解器 / 关键边界） | 已知局限或特色 | 源码出处（已核实） |
|---|---|---|---|---|---|
| **OCCT 8.0.2**（LGPL，行为真值，只读） | 是（全量工业级） | **解析特案（KPart）+ 通用滚动球/倒角函数 + 行走 + 顶点角点特案 + 旧 DS 拓扑重建** | `BRepFilletAPI_MakeFillet/MakeChamfer` 薄门面。`ChFi3d_Builder::Compute`：先把所选边按切向传播成 `ChFiDS_Spine` 轮廓，每轮廓一组 `ChFiDS_Stripe`；`PerformSetOfSurf` 按 `PerformSetOfKPart`（`ChFiKPart` 解析面组合：平面/平面、平面/圆柱、平面/圆锥及其倒角等）或 `PerformSetOfKGen`（`BlendFunc_ConstRad` 4 方程：两接触点沿法向偏移 r 后中心重合的 3 个方程 + 截面平面垂直于脊线切向的 1 个方程；`BlendFunc_EvolRad`/`Chamfer`/`ChAsym` 等；`BRepBlend_Walking` 步进 + `BRepBlend_AppSurf` 逼近）；`PerformFilletOnVertex` 按顶点处条纹数分派 One/Two/Three/MoreThreeCorner、IntersectionAtEnd，解析球/环角点与条纹求交；结果写入 `TopOpeBRepDS`，经 `TopOpeBRepBuild_HBuilder` 切割/合并原拓扑后 `SetRegul`。倒角有 Sym/TwoDist/DistAngle 与 ConstThroat 模式；变半径走 `Law_Function`；2D 圆角/倒角在 `ChFi2d`（`ChFi2d_AnaFilletAlgo` 解析直线/圆弧，`ChFi2d_FilletAlgo` 递归数值任意曲线/不相交边）。 | 功能最全、行为基线；但 TKFillet 本体 74.9k 行 + 依赖旧 `TopOpeBRepDS/Build/Tool` 约 58k 行及大量 `AppSurf/Approx/Law` 设施；角点分支散落在 `Builder_C1/C2/CnCrn/Builder_2` 等近万行，历史包袱重；rcad-pro 移植规模证明直接移植代价极高。 | `OCCT/src/ModelingAlgorithms/TKFillet/ChFi3d/{ChFi3d_Builder.cxx:178,759,ChFi3d_Builder_2.cxx:3076,3370,3954,ChFi3d_Builder_C1.cxx:611,ChFi3d_Builder_C2.cxx:108,ChFi3d_Builder_CnCrn.cxx:1237}`, `BlendFunc/BlendFunc_ConstRad.cxx:136`, `BRepBlend/{BRepBlend_Walking.cxx,BRepBlend_AppSurf.cxx}`, `ChFiDS/{ChFiDS_Spine.hxx,ChFiDS_Stripe.hxx}`, `ChFiKPart/ChFiKPart_ComputeData.cxx:51`, `BRepFilletAPI/BRepFilletAPI_Make{Fillet,Chamfer}.hxx`, `ChFi2d/ChFi2d_FilletAPI.hxx` |
| **rcad-pro rocct**（OCCT 1:1 Rust 移植，**已停止参考**，仅历史记录） | 是（1:1 移植） | 同 OCCT | 97 个 Rust 文件约 97.7k 行（`chfi3d/chfi_ds/chfi_kpart/brep_blend/blend_func/brep_fillet_api/chfi2d/fillet_surf`）；移植笔记记录：ChFi3d 的旧 DS 交互需重映射到现代 BOPDS，`BRepBlend` 行走与 `ApproxInt` 拟合约 27k 行，角点/完整体仍需大量补译；上游 `WLApprox` 近似偏差会直接放大成后续 chamfer 失败（w189 记录：93 个野极点 vs OCCT 86 个，曲线容差 25.13 vs 2.84e-7）。 | **不再参考（2026-12-24 用户指令：未完成且错误较多）**；该行仅保留为历史调研记录，引擎机制以 OCCT 为准。 | `rcad-pro/rocct/libs/rocct-algo/src/fillet/*`, `docs/{occt-fillet-handover-20260903,w189-chfi3d-lane-notes,tkfeat-fillet-offset-port-plan}.md` |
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

## 9. 装配结构与大型装配体（Assembly / Large Assemblies，2026-12-21）

**调研问题**: `ocad-assembly` 的数据模型如何做到原型/实例分离、嵌套子装配共享、层级变换、按需几何与千万级实例的可扩展性? 对照开源内核的装配 crate 与 STEP 装配展开实现, 选定第一片实现形态.

**核对范围与版本**: 只读本地快照 `temp/face-window-survey/repos/{popkern,brepkit,cadrs,geop,Workpiece}`、`temp/oss-ssi-survey/data/geop`、`temp/wp0.5-pcurves-refs/truck`、`temp/face-window-survey/repos/solidcore`、`temp/scx/data/docs`; OCCT XCAF/STEPCAFControl 与 `BRepGraph` 按 `docs/requirements.md` 1.3 对标表和 `docs/competitor-survey.md` §5 的既有调研核对, 本机未逐行审阅其装配源文件.

| 参照 | 装配数据模型 | 遍历/世界变换 | 几何与共享 | 可借鉴 / 差异 |
|---|---|---|---|---|
| **popkern** | `popkern-assembly/src/assembly.rs:14-100`: `DefinitionId(u32)` + `DefinitionContent::{Part(Model), Assembly(Vec<Instance>)}`, `Instance { name, definition, placement, visible }`, 根 `root: Vec<Instance>` | `tree.rs:54-165` 递归 `expand` 生成 `TreeRow`; `resolve` 按名字路径查找 | `flatten.rs:103-130` 按需构建/变换 `FlatBody`; `parts_cache.rs:68-118` 以定义缓存已构建 Part; `step_import.rs:52-200` 将 STEP 产品树按“有子件的产品=子装配, 自带几何=原点 part”导入 | 定义/实例两分与共享子装配是最直接的形态; 递归展开不满足 L-02, 本仓改显式栈; 每实例内嵌 `name: String` 对千万级偏重 |
| **brepkit** | `crates/operations/src/assembly.rs:25-140`: 扁平 `components: Vec<Component>` + `ComponentId(usize)` + `parent/children` + 共享 `SolidId`; `roots` 保存顶层顺序 | `world_transform` (`:148-160`) 沿父链循环; `placed_components` (`:177-198`) 显式栈先序; `bill_of_materials` (`:224-238`) 按几何去重计数 | 每个 component 只引用 `SolidId`, 不复制几何; 组件可按父子挂接 | 显式栈与“共享几何句柄”直接采用; 其每父子路径独立存 component 行, 子装配多实例复用会重复存出现行, 本仓用定义树存一次 |
| **cadrs** | `crates/cadrs_core/src/assembly/mod.rs:292-354`: `Instance` 独立记录 (UUID、`Pose`、hidden/fixed/suppressed/flexible 等); `structure.rs` 把子装配实例展开为 `Occurrence` | 应用层 `occurrences`/`structure` 计算各层 `pose`/`in_top`/`in_child`; 文档层命令驱动 | `instances.rs:25-180`: `InstanceList` 按 `PIECE=1024` 分块 `Arc<Vec<Instance>>` 写时复制, 首次查找建 `InstanceId -> index`; `bom.rs` 分层/扁平 BOM | 分块共享、ID 索引和“实例与几何来源分离”值得后续撤销/大规模演进借鉴; 其 mate/solver/BOM 设置属于应用层, 本内核不引入 |
| **truck** | `truck-assembly/src/assy.rs:7-49`: 通用 DAG, 节点 `NodeEntity<Shape, NodeAttrs>`, 边 `EdgeEntity<Matrix, EdgeAttrs>`, `Assembly = Dag<...>` | `dag.rs:189-250, 656-712`: `Path` 累乘边矩阵, `maximal_paths_iter` 惰性产出路径 | `Shape` 泛型由上层决定; 共享通过 DAG 节点复用 | DAG/惰性路径值得参考; 但通用图不直接表达“定义/实例”的业务约束, 需要上层另建校验 |
| **geop** | `ops/geop-ops-model/src/placed/mod.rs:114-200`: `Located`/`Placed` 引用程序文件实例, `placed_parts` 汇总; `ops/geop-ops-assembly` 负责 mates/拖动/爆炸 | 应用层按 name/state 计算放置; 编辑时 `Settler` 求解 mates | 多处实例共享同一绘制/构建结果 (`ops/geop-ops-assembly/src/placed.rs`), 移动不重建几何 | 实例只引用原型、共享构建结果的方向一致; 强绑定程序文件与约束求解, 不在内核范围 |
| **SolidCore / scx** | `solidcore-record/src/step/product.rs:75-90, 1149-1190`: `ProductStructure` 多个扁平向量 + 实体 id 序索引; `MAX_ASSEMBLY_DEPTH=32`, `MAX_VISITS=100_000`; `solidcore-ops/src/step_assembly.rs:26-120`: `placed_bodies` 从产品结构产出 `(entity, world matrix)` | `ProductStructure::instances` (`:1150-1190`) 与 `placed_bodies` 递归展开, 超深度/超访问数拒绝; scx `01-architecture.md:102,561` 把 `step_assembly` 放在 `scx-step`, 内核用 `Brep`/`Placed { body, frame }`, 无独立 assembly crate | 结构先解析为扁平数据, 几何由 body/ops 组装; 同一产品结构只存一份 | 扁平向量 + 索引布局采用; 递归展开和固定 100k 访问上限不适合本仓 L-02 与千万级目标, 本仓显式栈并按调用方限制; STEP 适配层仍归 `ocad-step` |
| **OCCT** | XCAF/OCAF 文档层 `XCAFDoc_ShapeTool` 原型/引用 label 树 + `STEPCAFControl` 读写装配; OCCT 8.0 `BRepGraph` 在产品/实例模型层提供关联表表示 | `TopLoc_Location`/实例位置链与 `BRepGraph` 遍历; 文档层管理名称/颜色/层 | 原型几何标记为共享, 出现只存位置; 空间查询有 `BVH`/`BRepBndLib` | 原型/出现分离与元数据挂载方式一致; label/文档层过重, 内核采用稠密索引 + 纯值 `Assembly` |

**行业收敛与关键观察**:

1. **定义树是主流**: popkern、OCCT、STEP 产品结构都把“定义”与“出现”分开; 定义只存一次, 出现只存变换. brepkit 的平铺 component 更易实现但会在子装配复用时重复出现行, 不适合本仓以共享子装配支撑大装配的方向.
2. **紧凑存储/稳定 ID 是共识**: brepkit、SolidCore、cadrs 都用索引/句柄引用实体, 并把热数据放在扁平容器; cadrs 的 1024 分块 Arc 共享是百万实例文档的后续优化, 第一片先保持扁平 `Vec` + 32 位不可复用 ID.
3. **显式栈遍历**: popkern 与 SolidCore 的展开都是递归; 本仓 L-02 明确要求遍历不依赖递归, brepkit 的 `placed_components` 是直接参照.
4. **几何按需**: popkern 的 `flatten`/`parts_cache` 表明几何应在使用时才构建/变换; 内核 `ocad-assembly` 不持有加载器, 只在 part 定义上留可选几何/局部包围盒槽位, 由 `ocad-step`/会话按需填充.
5. **约束在层次边界**: 环、父定义类型、未知 ID 在构造时拒绝 (popkern `check_acyclic`); 深度/访问量上限只在展开时按场景配置 (SolidCore 的固定上限是一个保守默认, 本仓不硬编码到数据结构里).

### 路线结论

采用 **定义树 + 扁平运行表**: `DefinitionId`/`InstanceId` 为稠密 32 位索引; `Definition` 分为 `Part` (可选 `Body` 几何和可选局部包围盒) 与 `Subassembly` (子出现列表 + 元数据); `Instance` 只存 `definition`/`parent`/`Rigid3`/`visible`/可选元数据. 遍历与环检测全部用显式栈; 世界变换按 `Rigid3::compose` 组合; `visit_placed` 以路径切片回调避免为每行分配路径, 另提供 `placed_parts` 便利方法; 几何/包围盒由调用方按需填充. 详见 `docs/adr/0001-assembly-structure.md` 与 `docs/tech-selection.md` §120. 本片覆盖 L-01/L-02 核心数据模型与 L-04/L-06 的槽位/元数据; L-05 空间索引与 STEP 适配留作后续片.

## 10. 装配空间索引（Spatial Index / BVH & Picking，2026-12-21）

**调研问题**: 大型装配体在内存中已有 `Assembly` 定义树与每个零件的局部包围盒后, 如何建立装配级包围盒层次结构 (L-05), 支持盒查询 (视锥裁剪的宽相) 与拾取 (射线宽相), 而不复制每个实例的几何?

**核对范围**: `temp/face-window-survey/repos/brepkit/crates/math/src/{bvh,aabb}.rs`, `temp/face-window-survey/repos/cadrs/crates/cadrs_kernel/src/native/bvh.rs`, `temp/face-window-survey/repos/Workpiece/{lib/render/src/bvh.rs,lib/core/src/ray}` 与 `cad/cad-ui/src/picking.rs`, `temp/face-window-survey/repos/popkern/crates/popkern-assembly/src/mesh_bvh.rs`, 以及 OCCT `src/FoundationClasses/TKMath/BVH` 包名与 `tests/lowalgos/bvh` (OCCT 只读, 未逐行核对全部查询入口).

| 参照 | 树结构与构建 | 查询接口 | 可借鉴 / 差异 |
|---|---|---|---|
| **brepkit** | `crates/math/src/bvh.rs:12-75`: 扁平 `nodes: Vec<BvhNode>`, 递归 SAH/最长轴式分割, 叶节点存 primitive id; `WHOLE`/NaN 箱放在独立子树; `aabb.rs:187-320`: `Aabb3::intersects`/`ray_intersects`(slab) | `query_overlap_into` (`:88-111`), `query_ray_into` (`:123-...`), `query_line_into`, `query_closest` (`:...`) 提供复用缓冲的 `_into` 变体与最近点剪枝 | 扁平节点 + 复用输出缓冲 + 显式栈直接采用; `_into` 接口避免查询热路径反复分配; 其 `query_closest` 说明 AABB 距离只是下界, 精确最近点需回调窄相 |
| **cadrs** | `crates/cadrs_kernel/src/native/bvh.rs:32-130`: 递归中位数分割: 按中心盒最长轴 `select_nth_unstable_by`, 叶最多 `LEAF=4`, 节点拥有 `boxes` + `items`; `ray_box` (`:193-...`) 做区间 `[t0,t1]` slab 测试; `pairs` (`:137-...)` 双树遍历 | `query` (盒重叠) 与 `ray` (射线段), 返回叶子原始索引 | 中位数最长轴分割简单、确定、易验证; 叶大小 4 与盒/射线接口直接采用; 其 `Node` 用 `Box` 树节点, 本仓改扁平 `Vec<Node>` 省分配 |
| **Workpiece** | `lib/render/src/bvh.rs:112-...`: 扁平节点 (`at,count,min,max`), 构建时 16 桶 SAH 分割三角形, 深度超 `DEEP` 后改中位数, 显式栈构建; 叶大小 `LEAF=4` | 射线遍历显式栈, 针对三角形拾取; `cad/cad-ui/src/picking.rs` 定义世界/实例路径、深度与类别 (`顶点/边/面`) 排序 | 扁平节点、`LEAF=4`、显式栈构建与查询采用; 三角形 SAH 和深度/类别拾取策略属于渲染/UI 窄相, 本仓只做 AABB 宽相 |
| **popkern** | `crates/popkern-assembly/src/mesh_bvh.rs:1-160`: 每个 definition 的局部三角网格建一次 BVH, 每个 placement 变换三角形并重拟合节点盒, 不复制定义网格 | 两个网格的 branch-and-bound 距离/相交, 点包含射线奇偶 | “原型索引建一次, 实例变换后重拟合”的思路可作为后续按定义共享 BVH 的原型; 本片先按展开后的 `PlacedPart` 建 AABB 树, 保持查询简单 |
| **OCCT** | `src/FoundationClasses/TKMath/BVH` (OCCT 8.x 通用 BVH 包, 含盒/队列构建与线性化) 与 `tests/lowalgos/bvh` | 盒/射线/最近对象的通用 BVH 查询, 供选择与求交使用 | 通用 BVH 分层 (构建器/树/查询) 与“宽相保守、窄相精确”的分界与主流一致; 本仓用轻量扁平实现, 不引入选择框架 |

**行业收敛与关键观察**:

1. **静态 AABB 树 + 显式栈** 是共同形态: 装配实例的几何在会话内不可变, 先建静态树最直接; 查询返回候选 ID, 由调用方做窄相精确求交/拾取.
2. **分割策略两派**: 中位数最长轴分割 (cadrs) 代码短、最坏情况可预期、确定; SAH 桶分割 (Workpiece/brepkit) 查询更优但构造成本高. 本片先采用中位数最长轴分割, 叶大小 4; 后续以基准决定是否改 SAH.
3. **扁平节点与 `_into` 缓冲**: brepkit/Workpiece 都避免每个节点堆分配, brepkit 提供复用结果缓冲; 对大型装配查询热路径重要.
4. **保守宽相**: 视锥只做 AABB 平面对齐测试 (可能误收不可漏收), 射线只做 AABB slab; 精确点/三角形测试留给后续几何窄相.
5. **空间索引不存几何**: 只存世界 AABB、定义/路径引用, 路径放共享 ID arena; 实例几何仍在 part 定义中共享.

### 路线结论

在 `ocad-assembly` 新增 `SpatialIndex`: 从 `Assembly::visit_placed` 展开有局部包围盒的叶零件, 以 `bounds.transformed(world)` 得世界 AABB, 扁平 `Vec<Node>` 按最长轴中位数分割 (叶最多 4 项), 路径存入共享 `path_ids` arena; 提供 `query_bounds(_into)`、`query_frustum(_into)`、`query_ray` (按 `t_enter` 排序) 与 `instance(index)` 视图. 详见 `docs/adr/0002-assembly-spatial-index.md` 与 `docs/tech-selection.md` §121. 限制: 仅 AABB 宽相; 无增量更新/重拟合, 无按定义共享 BVH, 无精确几何窄相; 后续接入 STEP 流式几何时补.

## 11. STEP 装配结构到 ocad-assembly 的适配（STEP Product Structure → Assembly，2026-12-21）

**调研问题**: STEP 的 `PRODUCT` / `PRODUCT_DEFINITION` / `NEXT_ASSEMBLY_USAGE_OCCURRENCE` / 放置记录如何转换为本仓的 `ocad_assembly::Assembly`? 转换时如何保持原型/实例分离、共享子装配、元数据、局部包围盒, 并支持 L-04 的结构先行/几何按需?

**核对范围**: `temp/face-window-survey/repos/popkern/crates/popkern-assembly/src/step_import.rs` (`:52-360`), `temp/face-window-survey/repos/springrep/src/step/read.rs` (`:108-150, 275-340, 745-850`), `temp/face-window-survey/repos/solidcore/crates/solidcore-record/src/step/product.rs` (`:75-90, 1149-1190`), `temp/face-window-survey/repos/solidcore/crates/solidcore-ops/src/step_assembly.rs` (`:26-120`), 本仓 `crates/ocad-step/src/{assembly.rs,assembly_tree.rs,brep.rs}`.

| 参照 | STEP → 装配的拆解规则 | 几何/元数据 | 失败与边界处理 | 可借鉴 / 差异 |
|---|---|---|---|---|
| **popkern** | `step_import.rs:52-140, 180-260`: 先子后父收集可达 product; 有子件的 product = 子装配; 有自带实体的 product 建立 part 定义; 单根装配的出现提升为顶层, 多根各放到原点; 带自有实体又有子件的产品在子装配原点放一个 part 实例 | `record_part` (`:300-360`) 把每个实体体 raw_body 记入 part 模型、取文件精度、把颜色设为 part appearance; 报告统计 products/parts/subassemblies/instances/solids/refused_solids/refused_instances | 非刚体放置、环、无效几何不猜, 记入 report 并跳过其余可加载部分; 完全无产品实体时报错说明文件携带的形状类型 | 自有几何+子件拆成原点 part、结构按产品/出现分离、报告化失败直接采用; 其 part 可含多实体, 对应本仓 part 多 Body 模型; 它只支持刚体且把几何一次构建进 part, 本仓把几何留槽位按需加载 |
| **SolidCore / scx** | `product.rs:83-90, 1149-1190`: 产品结构为扁平向量 (products/definitions/representations/links/occurrences/roots), `instances()` 带深度/访问上限展开; `step_assembly.rs:26-120`: `placed_bodies` 将产品结构展开为带世界矩阵的 `PlacedBody` | 结构读取与 body 构造分离 (先结构后 ops 构建); 名称/颜色按 stylistic records 保存, 由上层选色 | 深度 >32、访问 >100k、缺引用、环或奇异映射一律带原因拒绝 | 扁平索引布局与结构化拒绝一致; 其结构/几何分离正对应本仓 L-04 的 `load_geometry` 延迟; 本仓不使用固定的 100k 访问上限 |
| **springrep** | `src/step/read.rs:108-150, 275-340, 745-850`: 以 `placement` 为对象保存每次装配 use 的变换与父链; `PRODUCT_DEFINITION` / shape rep / mapped item 沿产品链解析; 无根可达的产品位于环上时拒绝 | 几何与 placement 分离, 出现复用同一 solid | 循环、循环装配、缺失/冲突关系拒绝; `place_uses_without_relationship` 处理无关系放置 | “每个出现只存 placement、共享原型几何”与多关系冲突处理方向一致; 本仓复用 `ocad-step` 已解析的 `OccurrenceRecord` 放置记录 (含 operator/帧解析与拒绝表) |
| **ocad-step 现有** | `assembly.rs:33-120, 217-305`: 已提取 `ProductRecord` (id/definition/identifier/name/description/shape_rep) 与 `OccurrenceRecord` (id/name/parent/child/placement); `occurrence_transform` 返回 `Similarity3`; `assembly_tree.rs:36-115` 重建写侧产品树; `brep.rs:6653-6743` `definition_bodies` 建局部体 | `metadata.rs` 提供 `item_names`、`item_colours`/`colour_of`; `assembly.rs:398-460` 提供递归定义包围盒; 本片新增 `definition_own_bounds` 只算定义自身形状 | `rejected_occurrences` 记录非法 operator; `assembly_tree`/`brep` 对拒绝放置返回 `BrepError::Rejected`; 循环用栈保护截断 | 直接使用现有记录与 `definition_bodies`; 新增转换模块不重复解析 STEP, 保留 `MappedFile` 为唯一真值 |

**行业收敛与关键观察**:

1. **产品定义树是转换的脊**: 所有实现都把 `PRODUCT_DEFINITION` 映射为定义、`NAUO` 映射为出现、放置只挂在出现上; 共享 product 定义天然变成共享原型的多次出现.
2. **自有几何 + 子件拆分**: popkern 把这种产品拆成“子装配 + 原点 part”; 本仓 `Definition` 区分 Part/Subassembly (ADR 0001), 采用同一拆法保持一致.
3. **结构先于几何**: SolidCore 把产品结构读取与 body 构造分给不同层; 本仓 `Assembly` 的 part 几何槽位支持同样分层, 转换默认只建结构/元数据/记录包围盒, `load_geometry` 再按定义构建 `Body`.
4. **拒绝要带原因**: 非法放置 (非刚体/未解析帧)、环、未知定义必须结构化拒绝而不是静默 identity; popkern 的 report 跳过策略和 SolidCore/springrep 的拒绝策略各有适用场景, 本仓当前转换返回 `BrepError::Rejected` 便于上层发现坏文件, 后续可加逐项 report/部分加载选项.
5. **元数据来自表示风格**: 产品/出现名称来自 STEP 名称字段, 颜色通过 `colour_of` 解析目标 item (或产品/表示实体); 未解析颜色留空, 不猜.

### 路线结论

在 `ocad-step` 新增 `assembly_build.rs` (`build_step_assembly` + `StepAssembly`): 以现有 `AssemblyModel` 的产品/出现为输入, 预建定义映射; 有子出现者建 `Subassembly`, 有自有几何者另建 `Part` 并在子装配原点放实例; 顶层产品 (不被任何出现作为 child) 在根放置 identity 实例, 无出现文件按产品平铺为根实例; 元数据映射 name/identifier/description/colour, 局部包围盒用 `definition_own_bounds`; 结构先行模式下几何槽位留空, `load_geometry` / `load_definition_geometry` 用 `definition_bodies` 按需填充 (支持一个 part 多 Body). 非刚体 (scale != 1)、未解析放置、`rejected_occurrences` 与组装错误返回 `BrepError::Rejected`. 详见 `docs/adr/0003-step-assembly-adapter.md` 与 `docs/tech-selection.md` §122.

## 12. 装配实例相似变换（Similarity Placement，2026-12-21）

**调研问题**: STEP 的 `CARTESIAN_TRANSFORMATION_OPERATOR_3D` 带正均匀缩放时, 装配实例和层级变换应如何携带 scale, 而不把缩放复制进几何或丢失世界包围盒? 同时对照只接受刚体的装配内核如何处理缩放.

**核对范围**: `temp/face-window-survey/repos/solidcore/crates/solidcore-kernel/src/geom/step_matrix.rs:114-143`, `temp/face-window-survey/repos/brepkit/crates/io/src/step/assembly.rs:544-620, 650-664`, `temp/face-window-survey/repos/popkern/crates/popkern-assembly/src/placement.rs:1-120`, `temp/face-window-survey/repos/cadrs/crates/cadrs_core/src/assembly/mod.rs:106-140`, 本仓 `crates/ocad-step/src/{assembly.rs,brep.rs}` 与 `crates/ocad-build/src/scale.rs`.

| 参照 | 放置/变换表示 | 缩放处理 | 可借鉴 / 差异 |
|---|---|---|---|
| **SolidCore** | `step_matrix.rs:114-143` `operator_matrix(axis1,axis2,axis3,origin,scale,scale2,scale3)`: 轴列分别乘 `scale/scale2/scale3`, 缺省回退 `scale` 或 1; 非有限/零比例拒绝; `concat` 组合 4×4 矩阵 | 矩阵层支持各轴独立缩放 (非均匀); `step_assembly.rs` 沿产品树组合矩阵并应用到 body/包围盒 | 允许 STEP 出现携带 scale, 用矩阵组合; 本仓现阶段只做正均匀 scale (O-701 等比缩放 P0, 非等比 P2), 用显式 `Similarity3` 保持字段语义与确定性 |
| **brepkit** | `crates/io/src/step/assembly.rs:544-620`: `CARTESIAN_TRANSFORMATION_OPERATOR_3D` 解析 `local_origin/scale/axis`; `frame_matrix` (`:650-664`) 把 `factor` 乘到三轴, 单位换算 `unit` 单独乘到 origin | 比例直接进入线性部分, 与单位换算区分 | 缩放与单位换算解耦、缩放只进线性部分的方向一致; 其矩阵表示未区分刚体/相似变换, 本仓用类型区分 |
| **popkern** | `placement.rs:1-120`: `Placement` 校验正交列与正行列式, 明确拒绝 scale/shear/mirror; 理由: mirror 翻转实体、scale 改变零件本质, 属定义级操作 | 出现只允许刚体; 非刚体导入失败/拒绝 | 与 L-01/L-02 的“实例只存变换”不冲突但更严格; 本仓因 STEP 真实文件携带 scale 且 O-701 支持等比缩放, 选择在 `ocad-assembly` 支持正均匀 scale |
| **cadrs** | `cadrs_core/src/assembly/mod.rs:106-140`: `Pose { rotation: Matrix3, translation: Vec3 }`, 装配实例刚体放置 | 装配 pose 不含缩放; 缩放/变换在特征或内核操作层 | 应用层 mate/求解依赖刚体假设; 本内核不引入 mate, 因此可直接把 `Similarity3` 放进出现 |
| **ocad-step 既有** | `assembly.rs:2378-2425` `parse_similarity_operator`: 允许正均匀 scale, 拒绝非有限/<=0/左手; `occurrence_transform` 返回 `Similarity3`; `assembly_tree.rs:105-110` 写回时 transform 与 scale 分开 | `brep.rs:4627-4650` `replica_body`: `scale==1` 直接刚体变换, 否则 `ocad_build::scaled_body` 先缩放再刚体变换; `assembly.rs:130-180` `transform_scaled_bounds` 缩放包围盒角点 | 相似变换与缩放后几何已有依据; 本片将 `Similarity3` 提升到 `ocad-math` 共享, 避免装配/STEP 两份定义 |

**行业收敛与关键观察**:

1. **STEP 出现允许正缩放**: 产品结构放置的线性部分是相似/仿射矩阵, 主流读取器都不应静默丢弃 scale; 若内核只支持刚体, 要么显式拒绝 (popkern), 要么在导入边界把它当定义级变换处理.
2. **缩放与单位换算分开**: brepkit/ocad-step 都把文件长度单位换算和摆放缩放分开, 避免把单位因子混入出现 scale.
3. **世界包围盒必须按缩放重算**: 变换角点时先 `s*p` 再 `R` 再 `t`; 只对刚体位移/旋转的旧实现会在缩放下低估/错算包围盒与宽相索引.
4. **范围选择**: SolidCore 矩阵支持非均匀缩放, 但本仓 O-701 当前只要求等比缩放 P0、非等比 P2; 先支持正均匀缩放, 非均匀/镜像仍拒绝, 后续需要时再引入仿射变换类型.

### 路线结论

在 `ocad-math` 定义共享的 `Similarity3 { rotation, scale, translation }` (identity/new/apply_point/apply_vector/apply_direction/rigid_part/is_rigid/compose/inverse), `ocad-step` 改为重新导出并删除本地重复结构, 适配层不再拒绝 `scale != 1`; `ocad-assembly` 的 `Instance`、世界变换、`PlacedInstance`/`PlacedPart`、`Bounds::transformed` 与 `SpatialIndex` 全部改用 `Similarity3`. 非正/非有限/非均匀缩放仍由 STEP 解析或上层边界拒绝. 详见 `docs/adr/0004-assembly-similarity-transforms.md` 与 `docs/tech-selection.md` §123.

## 13. 装配空间索引的更新与重拟合（Spatial Index Update / Refit，2026-12-21）

**调研问题**: 会话允许修改实例变换或局部包围盒 (`set_instance_transform`/`set_part_bounds`), 甚至增删实例; 装配空间索引如何在不每次重排整棵树的前提下保持正确, 并在结构变化时安全回退?

**核对范围**: `temp/face-window-survey/repos/popkern/crates/popkern-assembly/src/mesh_bvh.rs:188-255` (放置后重拟合), `temp/face-window-survey/repos/cadrs/crates/cadrs_kernel/src/native/bvh.rs`、`temp/face-window-survey/repos/Workpiece/lib/render/src/bvh.rs`、`temp/face-window-survey/repos/brepkit/crates/math/src/bvh.rs` (静态建树/查询, 未见 refit 入口), `~/works/OCCT/src/FoundationClasses/TKMath/BVH` (通用 BVH 包, 未核对到统一 refit 契约).

| 参照 | 更新能力 | 可借鉴 / 差异 |
|---|---|---|
| **popkern** | `mesh_bvh.rs:210-255`: `WorldMesh::new(local, world)` 复用局部树的 `nodes` 克隆, 按 `local.order` 变换三角形, 然后从 `nodes.len()-1` 逆序重算每个节点盒; 叶节点从该叶三角形重算, 内部节点取两子盒并集; 注释说明一次平移/摆动不必每步重排序重建树 | **逆序 refit 的节点布局前提** (父在子前, 子索引大于父) 与我们的扁平树完全一致; 其叶上直接存变换后的图元, 本仓条目按 `order` 存 `Entry`, refit 只改条目世界 AABB 和节点盒. 它只处理同一局部树重放, 本仓还需区分“仅变换/局部盒变化”与“实例集合变化” |
| **cadrs / Workpiece / brepkit** | `cadrs` `bvh.rs`、`Workpiece` `bvh.rs`、`brepkit` `bvh.rs` 均提供建树 + 查询; 未见增量更新/refit API | 静态树在装配编辑后只能重建; 本仓保留重建作为结构变化的安全路径, 热路径 (只改变换/局部盒) 走 refit |
| **OCCT** | `TKMath/BVH` 提供构建器与树对象 (只读); 未逐项核对 refit | 与行业“静态建树 + 查询”的基准一致; 本仓增加显式 `IndexUpdate` 返回值让调用方可见是 refit 还是 rebuild |

**关键观察**:

1. **几何变化与结构变化要先分开**: 只改实例变换/局部包围盒时条目数、顺序、路径与定义都不变, 可只更新每条的 world AABB 并逆序 refit 节点; 增删实例或有无包围盒的 part 改变时条目集合变化, 必须重建排序与拓扑.
2. **refit 的正确性条件是节点布局**: 建树时父节点先于子节点被编号 (子索引 > 父索引), 因此逆序一遍即可从叶到根重算; 任何父后子的布局会破坏这一 O(n) 路径.
3. **refit 后树质量可能退化**: 大幅移动实例不改变树的分割结构, 查询仍正确但剪枝可能变差; 本仓把 refit 定位为轻量同步路径, 后续必要时可按质量阈值触发 rebuild.
4. **结果确定**: 未变化时返回 `UpToDate`; 比较 bounds 与结构做精确 `==` (f64 位值), 不做容差近似, 保持 5.3 的确定性.

### 路线结论

`SpatialIndex::update(&Assembly) -> Result<IndexUpdate, AssemblyError>` 复用 `collect_entries` 比较条目数、共享路径 arena、定义与路径范围; 结构相同时更新 `entries` 世界 AABB, 原地 `refit_nodes` (逆序重算叶/内节点盒) 返回 `Refitted` (bounds 全等则 `UpToDate`); 结构变化时重建 `order`/`nodes` 返回 `Rebuilt`. 详见 `docs/adr/0005-assembly-spatial-refit.md` 与 `docs/tech-selection.md` §124.

## 14. 装配编辑：实例删除与稳定 ID（Stable IDs / Tombstones，2026-12-21）

**调研问题**: 装配支持后续编辑 (删除出现、删除定义、修改元数据/几何槽位) 时, ID 如何保持稳定且不被复用, 删除子装配出现时共享定义与子出现如何处理?

**核对范围**: `temp/scx/data/docs/{01-architecture.md:470-485, 1450-1465, 1500-1505; 07-conventions.md:500-535}`, `temp/face-window-survey/repos/cadrs/crates/cadrs_core/src/assembly/{instances.rs:25-220, commands.rs:203-280}`, `temp/face-window-survey/repos/popkern/crates/popkern-assembly/src/assembly.rs:56-90, 340-470`, `temp/face-window-survey/repos/brepkit/crates/operations/src/assembly.rs` (无删除 API), 本仓 `crates/ocad-assembly/src/assembly.rs`.

| 参照 | ID/槽位策略 | 删除语义 | 可借鉴 / 差异 |
|---|---|---|---|
| **SolidCore / scx** | scx `01-architecture.md:477-483`: dense u32 IDs "never reused"; 删除槽留 `None`; `Brep::compact()` 显式压缩并返回 `IdMap`; 存档保持 id, 连续删除槽写成计数; `07-conventions.md:503-530`: `Arena<T> = Vec<Option<T>>`, 删除 id 永不复用 | 实体删除只把槽置 `None`; 显式 compact 才回收并改变 id | 直接采用 `Vec<Option<T>>` + 永不复用 + 独立 live 计数; 本仓暂不提供 compact/IdMap, 后续需要时再加 |
| **cadrs** | `instances.rs:25-220`: 实例按 1024 分块 `Arc` 共享; `remove`/`retain` 按位置/谓词保留其他实例 ID; UUID 标识实例; `commands.rs:203-276`: `DeleteInstances` 先查所有 ID 存在, 删除子装配出现时其内部出现/parts 一并移除, 保留其他出现 | 删除不回收/重排其他实例 ID; 子装配实例删除级联其内部出现 | 删除子装配出现应让子树不可达; 本仓共享定义模型下删除出现只移除该出现行, 其定义的子出现仍属于共享定义, 其他出现继续使用 |
| **popkern** | `assembly.rs:56-90, 340-470`: 定义/实例用 `Vec` 追加, `InstanceRef { parent, index }` 因实例从不重排而稳定; 无一般删除接口 | 以追加为主、不移动既有出现 | 本仓删除后保留剩余兄弟顺序并退役删除 id, 不 shift 其他 ID |
| **brepkit** | `assembly.rs`: `components: Vec<Component>`, 只有添加/查询, 无删除 API | 无删除 | 说明仅靠索引位置在删除时会破坏稳定引用; 本仓采用 tombstone 避免 |

**关键观察**:

1. **ID 稳定优先于紧凑**: 删除后如果直接 `Vec::remove` 会把后面所有 ID 前移, 破坏 `SpatialIndex` 路径、调用方引用和 STEP 映射; 采用 `Vec<Option<T>>` 槽位 + 永不复用 ID 是 scx 的明确规则, cadrs 也按 ID retain 而非重排.
2. **定义树与出现树的删除语义不同**: 删除一个出现只解除它所在父定义/根的链接; 若它是共享子装配的出现, 定义与其子出现保留 (其他出现仍共享); cadrs 因没有共享定义概念需要级联删内部出现. 删除定义时则必须先没有存活出现引用它, 并清理它拥有的子出现行; 子出现指向的定义保持存活.
3. **live 计数与迭代**: 槽位墓碑要求所有查询用 `Option::as_ref`/`flatten` 跳过死槽; 维护 `live_definitions`/`live_instances` 避免每次 O(n) 统计; `visit_placed` 深度上限用 live 定义数.
4. **空间索引同步**: 删除后条目集合变化, `SpatialIndex::update` 走 `Rebuilt` 分支; 无需特殊删除逻辑.

### 路线结论

`Assembly` 的定义/出现 arena 改为 `Vec<Option<...>>` + `live_definitions`/`live_instances` 计数, ID 稠密、单调、永不复用; 新增 `remove_instance` (清理父/根链接、保留兄弟顺序、退役 ID)、`remove_definition` (有存活引用返回 `DefinitionInUse`, 否则移除其拥有的子出现行后退役定义)、`set_definition_metadata`、`clear_part_bodies`. `SpatialIndex::update` 在删除后重建. 详见 `docs/adr/0006-assembly-stable-id-editing.md` 与 `docs/tech-selection.md` §125.

## 15. B-rep 自动包围盒（Body / Part Bounds，2026-12-21）

**调研问题**: 非 STEP 来源 (建模/低层构造) 的 `Body` 没有记录级包围盒, `ocad-assembly` 的 `world_bounds`/`SpatialIndex` 会跳过它. 如何在拓扑算法层计算一个保守、不依赖采样的 `Body` 包围盒, 供 part 局部 bounds 自动填充?

**核对范围**: `temp/face-window-survey/repos/brepkit/crates/operations/src/measure/bounding_box.rs:1-260`, `temp/face-window-survey/repos/solidcore/crates/solidcore-kernel/src/query/{brep.rs:199-285, edge.rs:203-360}`, `temp/face-window-survey/repos/cadrs/crates/cadrs_kernel/src/native/kernel.rs:1199-1310, 3831-3870`, 本机 OCCT `src/ModelingAlgorithms/TKTopAlgo/BRepBndLib/BRepBndLib.cxx` (`Add`/`AddOptimal`/`AddClose`).

| 参照 | 盒子组成/策略 | 可借鉴 / 差异 |
|---|---|---|
| **brepkit** | `measure/bounding_box.rs:1-130`: 顶点为基, 面按类型扩展: 平面不扩展, 球/环用解析或保持点, 柱/锥用边采样, NURBS 内部稀疏采样; `hold_nurbs_faces` (`:160-200`) 用正权控制点凸包保护 NURBS; `solid_bounding_box_transformed` 在放置框架下精确求交/控制点盒, 旋转圆柱不用旋转后的角点盒 | **正权 NURBS 控制点凸包**与**按曲面类型分支**直接采用; 其采样在一般曲面上不是严格证明, 本仓原则是不以采样冒充保守界; 其 "transformed box 不取旋转 AABB 角点" 的紧致目标属于 E-05 后续, 本仓 body 局部盒先保守 |
| **SolidCore** | `query/brep.rs:199-285`: 顶点 + 每条有曲线边的 `Curve::calculate_bounding_box` (不紧时查 tight) + 每个面的 surface box; `approx` 大 brep 只保留顶点; locked box 缓存; 可配置按 zone tolerance 扩张; `query/edge.rs` tight box 先顶点再查曲线紧盒 | **顶点/边/面三段式**与 `approx` 降级开关采用; 本仓暂不加缓存/locked box (调用方 part bounds 已缓存); 不默认按 tolerance 扩张 (几何真实位置为准) |
| **cadrs** | `native/kernel.rs:1199-1310`: `extent_along` 对边按线/圆/椭圆精确求导数为零的候选与 NURBS 采样+Newton, 面用内部法向极值求解; `bounding_box` 缓存每体 AABB; `size_hint` 用顶点/控制点盒 | 解析曲线精确候选 (端点+驻点) 与 NURBS 控制点凸包采用; 其 face interior extrema 需 UV trim 分类器, 本仓改用曲面解析界/边界旋转界, 保持不依赖分类器 |
| **OCCT** | `BRepBndLib.cxx`: `Add`/`AddOptimal` 遍历 face/edge/vertex; 非平面面交给 BndLib_AddSurface, 平面面走边; `AddOptimal` 用 `FindExactUVBounds` + `AdjustFaceBox`; 有三角化时可走三角化盒; 容差按 `useShapeTolerance` 扩张; `AddClose` 边+顶点 | 面/边/顶点全覆盖与按面类型分支一致; 本仓不依赖三角化 (纯几何求值器) 也不默认扩 shape tolerance; 解析/控制点公式与 OCCT `BndLib_*` 思路同形 |

**关键观察**:

1. **保守界不能只靠采样**: 对解析曲线/曲面与正权 NURBS, 有严格解析界/控制凸包; 任意采样可能漏掉采样点之间的极值.
2. **曲面只需补齐边界之外的内部凸起**: 线性于 v 的直纹类 (平面/柱/锥/拉伸面) 在有限面域上坐标极值出现在边界边, 边界边盒已覆盖; 球/环/旋转面/样条需要额外的面内解析/控制点/旋转盒界.
3. **分段保守优先**: 有界解析/控制点公式优先; 无法给出保守界的载体返回 `None`, 由调用方决定失败, 不返回错误盒导致 `SpatialIndex` 漏检.
4. **正权合同**: `ocad-geom` 的 `BSplineCurve`/`BSplineSurface` 构造强制正权, 控制点凸包成立; helper 仍检查权重有限且 > 0.

### 路线结论

在 `ocad-topoalgo` 新增 `body_bounds(&Body) -> Option<BodyBounds>`: 顶点全集 ∪ 非退化边曲线保守盒 (线端点; 圆/椭圆解析全盒; 抛物线/双曲线端点+坐标驻点; 样条控制点; 裁剪递归; 偏移基盒+|d|) ∪ 面表面保守盒 (平面/柱/锥/拉伸用边界边盒; 球/环解析全盒; 样条控制点; 旋转面边界盒绕轴旋转保守展开; 偏移基面盒递归扩展). `ocad-assembly::set_part_bounds_from_bodies` 对所有已加载 Body 取并集并写入 part bounds. 详见 `docs/adr/0007-body-bounds.md` 与 `docs/tech-selection.md` §126.

## 16. 装配编辑：Reparent / Reorder 与显式 Compaction（2026-12-21）

**调研问题**: 实例删除之外的编辑动作 (移动出现到另一子装配/根、同父重排) 如何保持实例 ID, 以及墓碑累积后如何显式压缩回收并让调用方更新引用?

**核对范围**: `temp/scx/data/docs/01-architecture.md:477-485, 1450-1465, 1500-1505`, `temp/scx/data/docs/07-conventions.md:500-535`, `temp/face-window-survey/repos/cadrs/crates/cadrs_core/src/assembly/{commands.rs:1-330, structure.rs}`, `temp/face-window-survey/repos/popkern/crates/popkern-assembly/src/assembly.rs:56-90, 340-470`.

| 参照 | 移动/重排 | 压缩/ID 重映射 | 可借鉴 / 差异 |
|---|---|---|---|
| **scx** | 编辑通过 `Draft`/`finish` 修改体, ID 永不复用; 删除槽留 `None` | `Brep::compact(&self) -> (Brep, IdMap)` 显式压缩; 存档保留 id, 连续删除槽写计数 | 本仓 `compact(&mut self) -> IdMap` 直接采用显式压缩 + 映射 translator; 不引入 Draft |
| **cadrs** | `structure.rs` 提供 `MoveToNewSubassembly`/`MoveIntoSubassembly`/`MoveOutOfSubassembly`/`DissolveSubassembly`, 重组后保持世界位置且是一个撤销步骤 | 实例按 `InstanceId`/Id retain, 不重排存活 ID; 未见统一压缩 + IdMap | 本仓提供低层 `move_instance`/`reparent_instance`/`reorder_instance` 保持实例 ID; 世界位置保持由调用方调整 transform (后续会话命令层做) |
| **popkern** | `InstanceRef { parent, index }` 稳定依赖实例从不重排; 没有移动/重排 API | 无 compaction | 本仓移动后兄弟顺序更新但实例 ID 不变 (不返回 index-based ref) |

**关键观察**: 移动必须对目标定义做环检查 (防止出现环); 同父重排可复用同一 detach/attach 路径; 压缩只回收墓碑并重排 ID, 必须返回 `IdMap` 并同步更新所有内部引用 (实例 definition/parent、定义 children、roots), 之后 `SpatialIndex::update` 必然走 `Rebuilt`.

### 路线结论

新增 `move_instance(instance, parent, index)`、`reparent_instance(instance, parent)`、`reorder_instance(instance, index)` (目标 index 按移除后的兄弟列表 clamp); `Parent::Definition` 校验非 part 与迭代环检查; `compact() -> IdMap` 移除死槽、按存活顺序重分配稠密 ID, 更新实例/父/子/根全部引用并返回 `IdMap` (`definition`/`instance`/`is_identity`). 详见 `docs/adr/0008-assembly-compaction-reparent.md` 与 `docs/tech-selection.md` §127.

## 17. 大型装配合成基准（Assembly Benchmark，2026-12-21）

**调研问题**: 需求 5.1/5.2 的大型装配体指标 (10 万实例、后续千万级) 缺合成基准与工具 (WP0.12); 如何用仓库内工具测量结构构建、遍历、空间索引构建/查询/更新的时间与峰值 RSS, 并验证扩展计数与包围盒?

**核对范围**: 需求 4.6/5.1/5.2/5.6/WP0.12, 本仓 `xtask/src/step_bench.rs` 的报告/gate/RSS 模式, `temp/face-window-survey/repos/cadrs/crates/cadrs_core/src/assembly/instances.rs:25-180` 的百万实例分块测试与 `commands.rs` 编辑路径 (开放源码中未见现成大型装配生成器; cadrs 的百万实例测试是少数大实例参照), `temp/scx/data/docs/01-architecture.md` 的千万级 ID/压缩约束.

**决策**: 新增 `cargo xtask assembly-bench` (WP0.12 工具): 生成 `prototypes` 个共享 part 定义、`depth` 层嵌套 subassembly、每层 `fanout` 个子出现, 根放 `ceil(instances / fanout^depth)` 个实例, 使用确定性网格平移 (`SIDE=16`, 步长 2) 排布; 只测结构与包围盒, 不带几何; 验证展开叶数、世界包围盒解析公式, 索引条目数; 测 `structure/traverse/index/query/update` 时间与 peak RSS; 支持 `--max-rss-mb`/`--max-structure-ms`/`--max-index-ms` gate; 输出 TSV 到 `temp/assembly-bench/bench.tsv` (默认).

**实测 (2026-12-21, release, arm64 macOS)**:
- 100k 实例 (`prototypes=1000, depth=2, fanout=10, queries=1000`, 1002 defs/1020 stored rows/100000 leaves): structure `0.0004s`, traverse `0.0098s`, index `0.0223s`, query `0.0558s`, update `0.0094s`, peak RSS `26.9 MB`.
- 1M 实例 (`prototypes=10000, depth=2, fanout=10, queries=200`, 10002 defs/10020 stored rows/1000000 leaves): structure `0.0020s`, traverse `0.0989s`, index `0.2897s`, query `0.0144s`, update `0.1081s`, peak RSS `253.3 MB`.
- 结论: 结构/展开/索引近似线性扩展; 1M 结构+索引 <0.4s, 峰值 ~253MB; 千万级预计数 GB 级 (合成无几何、debug/不同硬件另记), 后续需测真实大装配与内存优化.
## 18. STEP 流式装配结构读取（Streaming Structure Extraction，2026-12-21）

**调研问题**: L-04 要求装配结构先加载、几何按需加载，且解析不要求整个文件同时在内存中；`ocad-step` 已有增量 lexer 与 `EntitySink` 流式 parser，但 `GeometryMapper` 仍把所有 DATA 实体收入实例表后 `finalize`，`build_step_assembly` 也只能从完整 `MappedFile` 转换。如何在保持现有装配/元数据/变换语义的前提下，流式提取装配结构而不保留几何实体？

**核对范围**: `temp/face-window-survey/repos/solidcore/crates/solidcore-record/src/step/p21.rs`（`parse`/`Exchange` 全文解析）与 `step/product.rs:801`（`read(ex: &Exchange)` 从完整解析结果取产品结构）、`temp/face-window-survey/repos/popkern/crates/popkern-io/src/step/{import.rs, document.rs, mapping/product.rs}`（完整 `StepDocument`/产品树）、`temp/face-window-survey/repos/brepkit/crates/io/src/step/{reader.rs, assembly.rs}`（`parse_step_entities(input: &str) -> HashMap<u64, StepEntity>` 后建装配）、`temp/face-window-survey/repos/springrep/src/step/{read.rs, part21.rs}`（`part21::File` 完整文件表后按 placement 建体）、本仓 `crates/ocad-step/src/{lexer.rs, parser.rs, geom.rs, assembly.rs, assembly_build.rs, metadata.rs}` 与 `crates/ocad-step/src/document.rs`（`stream_document` 的分块回调形态）、需求 §1.2 原则 6 / §5.2 / L-04 / F-03 / SF-13.

| 参照 | 读取/缓冲形态 | 产品结构提取时机 | 几何与结构关系 | 可借鉴 / 差异 |
|---|---|---|---|---|
| **SolidCore** | `p21.rs:953-1000` 对整段文本 `parse` 成 `Exchange`；公开带字节上限/内存预算的 `parse_with_budget`，不提供按需流式结构回调 | `step/product.rs:801` `read(ex)` 从已解析 Exchange 的完整实体表建扁平 `ProductStructure`（含 product/definitions/occurrences/links），后续 `step_assembly.rs` 展开 | 解析实例表全部驻留；`ProductStructure` 与 body 构造分层，但结构提取仍依赖完整解析 | 借鉴“产品结构与 body 构造分层”和扁平结构记录；差异：本仓不保存整表，结构 pass 只保留结构字段 |
| **popkern** | `popkern-io/src/step/import.rs` 一次导入生成 `StepDocument`（含 products/geometry/opaque bag）；`document.rs` 的 `StepProductNode` 是扁平节点 | `mapping/product.rs:31-120` 在完整 `StepDocument` 上折叠产品树，`popkern-assembly/step_import.rs` 再消费 | 几何与产品同在 `StepDocument`，装配导入一次性持有 | 其“产品树扁平节点 + 自有几何拆原点 part”已在 §11 采纳；差异：本仓结构读取不拥有完整文档 |
| **brepkit** | `reader.rs:39-100` 把 `input: &str` 切分并建 `HashMap<u64, StepEntity>`；`assembly.rs` 读取该实体表 | 先整文件解析，再按产品/出现记录折叠装配；不支持跨 chunk 重放 | 所有几何与结构实体同一 HashMap | 保留“单遍解析先收集后链接”的思路用于本仓 filtered file 内部；差异：本仓用增量 `Driver` + 两遍过滤，不在内存保存几何 HashMap |
| **springrep** | `part21::File` 已有全文件实体表；`step/read.rs:108-150, 275-340, 745-850` 遍历产品/placement | 全文件读取后构造 placement 与产品 | solid 几何一次构建、placement 复用 | 借鉴共享原型只存 placement；差异：本仓结构先于几何且不要求完整 `File` |
| **本仓既有** | `lexer.rs`/`parser.rs` 已是增量 `Driver::feed(chunk, sink)` + `EntitySink`；`geom.rs` 的 `GeometryMapper` 仍 `instances: BTreeMap<u64, Entity>` 全量缓冲并在 `finalize` 解析；`stream_document` 已用回调分块写出（§5） | `assembly.rs::extract_assembly(&instances, file)` 依赖完整 `MappedFile`；`assembly_build.rs::build_step_assembly(file, ...)` 依赖完整映射结果 | 结构先行只在转换层延迟 body 构建，输入仍完整驻留 | 以现有增量 parser 为层 1-2 基础，新增结构 sink + 可重放 chunk source 的两遍过滤；几何不驻留 |

**行业收敛与关键观察**:

1. **参考实现都未做到结构级常驻内存**: SolidCore 明确用内存预算限制整文解析；popkern/brepkit/springrep 均先建完整实例表/实体表。OCCT 的 STEP 读取同样先建工作会话模型（需求 §1.3 将“大型装配体的流式加载与原型共享”列在超出 OCCT 的范围）。因此本仓的增量 parser 是继续向前的正确入口，不能退回整文件字符串或整实例表。
2. **结构记录与几何记录在 STEP 中混排**: 结构记录（产品链/NAUO/关系/CDSR/IDT/CTO）引用放置帧（`AXIS2_PLACEMENT_3D`），帧再引用 `CARTESIAN_POINT`/`DIRECTION`；这些坐标实体与海量几何点混在同一 DATA 段且允许前向引用。单遍只保留结构记录无法解析放置；全量保留点/方向又退化为几何驻留。
3. **两遍过滤是结构级内存的最小方案**: 第一遍只存结构与样式/单位记录，同时把放置帧压缩存储（每帧 4 个 id，未设置的轴用 0 哨兵）并在结束前按 IDT 引用过滤到所需帧；由所需帧与 3D 变换算子得到 placement 点/方向 id 集合。第二遍按 id 集合只回收这些点/方向，再复用现有 `GeometryMapper` 结构路径（assembly+metadata+mapping+units）和装配转换器，语义与全文件转换一致。
4. **可重放输入源**: 本仓内核 crate 不做文件 I/O（第 6 章规则 4），因此用 `StepChunkSource::feed_chunks` 抽象可重放的字节块源；切片/Vec 可直接实现，调用方以“重新打开文件/重置 reader”实现第二遍。`Driver` 仍由库内部按 pass 新建。
5. **局部包围盒的取舍**: 结构 pass 丢弃几何记录后无法计算记录级局部 bounds；结构先行的 `Assembly` 可立即用于层级/变换/元数据与后续几何槽位加载，调用方需在加载几何后用 `set_part_bounds_from_bodies`/`load_definition_geometry` 补充 bounds。记录级 bounds 仍然由完整 `MappedFile` 路径提供。

### 路线结论

在 `ocad-step` 新增 `assembly_stream` 模块：`StepChunkSource`（可重放分块源）、`StepAssemblyStreamError`、`read_step_assembly_stream(source, t)`；第一遍 `StructurePass` 保留产品/出现/放置关系/形状表示项列表/mapped item/样式/单位记录与紧凑帧索引并记录 body item id 与单位 context 所需关键字，第二遍 `PickPass` 仅回收 placement 引用的点/方向；随后用 `GeometryMapper::finalize_structure`（assembly+metadata+mapping+units）与 `build_step_assembly_filtered`（结构先行、跳过记录级 bounds）生成 `StepAssembly`。结果与 `build_step_assembly(structure_only)` 的定义、实例、层级变换、元数据/颜色一致，局部 bounds 为空，需后续按需加载几何。详见 `docs/adr/0009-assembly-streaming-structure.md` 与 `docs/tech-selection.md` §129.

## 19. STEP 流式按需几何加载（Selective Geometry Loading，2026-12-21）

**调研问题**: L-04 的“几何按需加载”在结构流式读取后如何落地：给定选中的产品定义/原型，能否只从可重放源解析其形状表示可达的几何记录并构建 `Body`，不把整文件几何实例表或无关零件的几何常驻内存？

**核对范围**: 本机 OCCT `src/DataExchange/TKDESTEP/STEPControl/STEPControl_Reader.hxx:44-120`（文档列 `ReadStream`、`TransferRoots`/`TransferList`/`TransferEntity`/`TransferOneRoot`/`TransferOne`）、`STEPCAFControl/STEPCAFControl_Reader.hxx:99-131` 与 `.cxx:362-392`（`ReadStream`、`TransferOneRoot` 走部分 Transfer），`temp/face-window-survey/repos/solidcore/crates/solidcore-record/src/step/{product.rs:83-195, 865-970; read.rs:1-80}`（`ProductStructure` 的 `ItemKind::Body(BodyKind)` 记实体 id、body 由 topology reader 按实体 id 读）、`temp/face-window-survey/repos/popkern/crates/popkern-io/src/step/mapping/{product.rs:31-170, shape_reach.rs:34-143}`（`ShapeReach` 沿表示项/mapped item/plain shape_rep_relationship 收集 solids，排除 foreign 产品表示），`temp/face-window-survey/repos/brepkit/crates/io/src/step/{reader.rs:39-100, assembly.rs}`，`temp/face-window-survey/repos/springrep/src/step/{read.rs:108-150, 275-340, 745-850, part21.rs}`，本仓 `crates/ocad-step/src/{assembly_stream.rs, assembly_build.rs, geom.rs, brep.rs}` 与 L-04/F-03/SF-13.

| 参照 | 选择性转几何机制 | 缓冲/依赖处理 | 可借鉴 / 差异 |
|---|---|---|---|
| **OCCT** | `STEPControl_Reader.hxx:44-68` 明确列举按 entity/root 的部分转换：`TransferEntity(ent)`、`TransferList(list)`、`TransferOneRoot(num)`、`TransferOne(num)`；`STEPCAFControl_Reader` 提供 `TransferOneRoot` 转单个产品根；`ReadStream` 从流读入模型 | 先 `ReadFile`/`ReadStream` 把整个 STEP 模型载入工作会话，部分 Transfer 只是延迟几何构造；实体引用通过完整模型表解析 | 借鉴“结构/文档先读，几何按根或实体按需 Transfer”的分层语义；差异：本仓不保留完整模型表，用可重放源 + 紧凑邻接索引 + 过滤收集实现真正的记录级选择性读取 |
| **SolidCore** | `product.rs:166-195` 的表示项 `ItemKind::Body(BodyKind)` 只存 body 实体 id，注释写明 body 由 topology reader 从实体 id 读取；`step_assembly.rs` 展开产品结构得 `(entity, transform)` | 产品结构读取与 body 构造分层，但 body 读取仍依赖完整 `Exchange` 实体表；`read.rs` 有深度/计数上限 | 借鉴“产品定义 -> 表示 -> body 根实体 id”的布局，本仓 `StepAssemblyLayout` 同形保存 shape rep/rep_items/rep_links/mapped_reps；差异：不把整表留在内存 |
| **popkern** | `mapping/product.rs` 先构造全部 `brep_solids`，再由 `ShapeReach::solids` 从表示项递归表示关系与 mapped item 并把 solid 附到产品；`foreign` 集合阻止进入其他产品自有表示 | 几何先全部构建、再按表示可达性分配；`ShapeReach` 是内存中的实体图 | 借鉴“表示可达性包含 plain shape_rep_relationship 与 mapped item、排除其他产品自有表示”的遍历规则（本仓 `connected_representations` + 闭包遍历）；差异：本仓不在内存建完整实体图，仅建非叶实体的紧凑引用索引 |
| **brepkit / springrep** | brepkit `reader.rs` 先 `parse_step_entities(&str) -> HashMap`，assembly 读取该全表；springrep 先建 `part21::File`，solid 构建一次后由 placement 复用 | 均为整文件实体表/全量 solid 构建，无按原型选择加载 | 佐证共享原型只构建一次/按 placement 放置的收敛语义；其缓冲形态不可用于结构后按需加载 |
| **本仓既有** | `assembly_stream.rs` 结构两遍过滤已得到 `StepAssembly`（`products/occurrences/transforms/metadata`），但 `load_geometry`/`load_definition_geometry` 需要完整 `MappedFile`；`brep.rs` 有公开 `representation_bodies(rep, t)` 可按表示 id 建体；`geom.rs` 的 `GeometryMapper` 需完整实例表 | `StepAssembly` 未保存可重建形状表示引用的轻量布局；过滤后缺少按任意引用顺序收集依赖闭包的索引 | 新增 `StepAssemblyLayout`（shape_reps/rep_items/rep_links/mapped_reps/units/uncertainty）与两遍选择性加载：紧凑邻接扫描 + 闭包收集，复用 `representation_bodies` 与 `GeometryMapper::finalize_geometry`，用 `body_bounds` 补 bounds |

**行业收敛与关键观察**:

1. **结构与几何分层是共同结构**: OCCT 把它表达为“文档/模型”与“启动 Transfer 的根/实体”；SolidCore 把 body 根实体 id 放进产品结构而 body 读取在 topology reader；popkern 先有全部 solids 再按 `ShapeReach` 归属到产品。本仓延续 `StepAssembly` 结构先行 + `representation_bodies` 按表示构图，不把 STEP 逻辑放进 `ocad-assembly`.
2. **按需加载必须处理表示可达关系**: 真实 STEP 会把形状表示拆成仅含 placement 轴的 shape representation 与关联的 `ADVANCED_BREP_SHAPE_REPRESENTATION`（简单 `SHAPE_REPRESENTATION_RELATIONSHIP` 链接），并用 `MAPPED_ITEM`/`REPRESENTATION_MAP` 复用几何。只从 shape rep 向前引用闭包会漏掉被关系链接的表示；需先按 `rep_items` + `rep_links` + mapped-item 目标求出连通表示集合（popkern `ShapeReach` 同理，但排除其他产品自有表示），再取闭包。
3. **任意前向/后向引用下的单遍过滤不可行**: 选中根在文件中通常靠后，其依赖靠前；若单遍遇到根后再收集靠前依赖会漏掉。按依赖层反复重扫文件代价高；改为先在内存建立仅含“有引用记录”的紧凑邻接表（点/方向/数值等叶实体不占条目），BFS 求闭包后丢弃邻接表，再用第二遍按 id 集合保留原始实体；既支持任意引用顺序又避免全实体表驻留。实际工程权衡记录为：邻接表 O(非叶记录+引用数)，不是严格 O(选中几何) 内存，但远小于完整 `Entity` 表.
4. **映射几何依赖必须带入闭包**: `MAPPED_ITEM` 的变换解析需要 `REPRESENTATION_MAP` 的 origin 与 `mapping_target` 帧及其点/方向；闭包从表示项遍历全部引用自然包含它们；几何-only 的 mapper finalize 需跑 resolver + `extract_mappings`，跳过产品/样式/PMI 等域，单位从结构 pass 的 `FileUnits` 继承以保证与完整解析一致.
5. **过滤后 bounds 来源**: 记录级 `definition_own_bounds` 依赖完整拓扑记录与产品链；选择性过滤文件不保留产品/样式链，构造出的 `Body` 用 `ocad_topoalgo::body_bounds` 求保守并集写入 part bounds；无法求界时保留空 bounds，不把部分盒当完整盒.

### 路线结论

在 `ocad-step` 扩展 `assembly_stream`: 结构读取时把 `StepAssemblyLayout`（definition -> shape_rep、rep_items、rep_links、mapped_rep_links、units/uncertainty）存入 `StepAssembly`；`StepAssembly::load_geometry_stream` / `load_definition_geometry_stream` / `load_definitions_geometry_stream` 通过紧凑 `AdjacencyPass` 求选中表示连通集合的引用闭包、`PickPass` 过滤收集实体、`GeometryMapper::finalize_geometry(units, uncertainty)` 映射、设置过滤文件的 `assembly.rep_items/rep_links`，再按 `representation_bodies(shape_rep, t)` 建体并挂到对应 part，bounds 由 `set_part_bounds_from_bodies` 补齐. 详见 `docs/adr/0010-assembly-selective-geometry.md` 与 `docs/tech-selection.md` §130.

## 20. 装配有效可见性、元数据叠加与可见性感知空间索引（Effective Visibility & Metadata，2026-12-21）

**调研问题**: `ocad-assembly` 的 `Instance::visible` 与 occurrence `Metadata` 已存在，但遍历/placed parts/空间索引没有把“祖先隐藏则后代隐藏”的规则贯通，也没有把 occurrence 元数据与定义元数据叠加的接口；渲染裁剪与拾取、L-06 元数据查询如何与参考实现对齐？

**核对范围**: `temp/face-window-survey/repos/popkern/crates/popkern-assembly/src/{tree.rs:52-165, flatten.rs:100-130, document_ops.rs:185-205, assembly.rs:95-105, 470-480}`; `temp/face-window-survey/repos/cadrs/crates/cadrs_core/src/assembly/{structure.rs:57-135, 300-330, 360-380, 615-630, 405-430; commands.rs:372-398; mod.rs:959-1005}`; 本机 OCCT `src/DataExchange/TKXCAF/XCAFPrs/XCAFPrs_Style.hxx:80-83,139`, `XCAFPrs/XCAFPrs_AISObject.cxx:191`, `XCAFDoc/XCAFDoc_ColorTool.cxx:442-455`, `STEPCAFControl/STEPCAFControl_Reader.cxx:1065-1080, 2255-2365`; 本仓 `crates/ocad-assembly/src/{assembly.rs, spatial.rs, metadata.rs}` 与 L-05, L-06, R-04/R-07.

| 参照 | 有效可见性/隐藏语义 | 元数据/外观叠加 | 空间查询/rendering 关系 | 可借鉴 / 差异 |
|---|---|---|---|---|
| **popkern** | `tree.rs:92-103` `TreeRow.visible` 注释 "this instance and every ancestor visible"; `expand` (`:130-163`) `visible = frame.visible && instance.visible`, 子帧继承; `flatten.rs:103-130` `FlatBody.visible: row.visible`; `document_ops.rs`/viewer 过滤 visible | `assembly.rs:64-68` `Instance.visible` 本地开关; product metadata `solid_color` 进入 part appearance (`step_import.rs:345-354`); 没有 occurrence 元数据 overlay | `tree()` 展开所有行并带 effective visibility; `flatten()` 保留所有 body 带 visible flag，由调用方过滤 | 直接采用 `visible = ancestor_visible && local_visible` 与 `PlacedInstance`/`PlacedPart` 的有效可见字段，保留所有遍历行供结构面板使用 |
| **cadrs** | `structure.rs:327, 425, 623, 649`: occurrence `hidden = inst.hidden \|\| o.hidden` (祖先隐藏 OR 传播); `commands.rs:372-398` `SetInstancesHidden` 改实例 hidden; `instance_parts` 把 hidden 传给 view PartProps | `mod.rs:959-990`: 先取源 part 的 `appearance/faces/material/properties`, 再 `if let Some(a) = o.appearance { p.appearance = Some(a); p.faces.clear(); }`; 嵌套 `structure.rs:326, 622` `inst.appearance.or(o.appearance)` (外层实例覆盖子级) | `part_batches.rs` 按 `props.hidden`/`cache.is_hidden` 过滤绘制; 空间拾取/渲染只用可见 parts | 采用隐藏沿祖先 OR 传播与“实例元数据覆盖源定义字段”的语义; 本仓不引入应用层 PartProps/材质，只保留 `Metadata` 字段级 overlay; 祖先 appearance 传播留作后续 |
| **OCCT XCAF** | `XCAFPrs_Style` 每标签保存 `myIsVisible` + surface/curve colour; `XCAFPrs_AISObject` 将 `!IsVisible()` 写入 drawer `SetHidden`; `STEPCAFControl_Reader.cxx` 读入 invisibility/layer 时 `SetVisibility(label,false)`; `XCAFPrs.cxx:188-193` 层隐藏影响显示样式 | 样式以 label 为单位绑定颜色/可见性; 读取器把 STEP 样式写入 label; 显示对象消费合并后的 style | 显示/拾取对象由 style visibility 控制；文档层保留完整标签树 | 借鉴“可见性/颜色是显示层属性并与文档完整结构分开”的分层：本仓保留所有 occurrence 供结构/编辑使用，有效可见性标志与可见性感知空间索引提供给显示/拾取 |
| **brepkit / SolidCore** | brepkit `operations/src/assembly.rs` 只建组件树/包围盒/BOM，无 visible/hidden 字段; SolidCore `product.rs` 有 body/item 颜色但无装配 occurrence 可见性 | SolidCore 颜色按 entity id 归属 body/item，选择一个颜色留给 ops 层 | 只做静态结构和包围盒，不涉及隐藏过滤 | 说明可见性与元数据解析属于内核装配模型应提供的装配呈现事实层，但不应把渲染/选择策略带进内核; 本仓只提供有效标志与查询过滤 |

**行业收敛与关键观察**:

1. **有效可见性是本地开关沿路径的 AND**: popkern `visible = frame.visible && instance.visible`, cadrs `hidden = inst.hidden || o.hidden` 等价; 隐藏子装配使后代全部隐藏，但不应改写子 occurrence 的本地可见性标志，否则“恢复父级显示”会丢失原状态. 本仓遍历时把本地标志 `Instance::visible` 与有效标志 `PlacedInstance::visible` 分离.
2. **结构遍历不因隐藏而丢行**: popkern `tree()` 与 cadrs `occurrences` 保留隐藏项并携带标志/字段，只有显示/拾取过滤；否则层级面板、编辑和恢复显示会丢结构. 本仓 `visit_placed`/`placed_parts` 输出全部出现并带 `visible`, 另提供 `visible_parts` 便利过滤.
3. **空间索引应只含可见几何**: 隐藏项若进入 BVH，视锥裁剪会提交多余绘制、射线拾取会命中不可见零件; cadrs 绘制批次按 hidden 过滤、popkern flatten 后按 visible 过滤. 本仓 `SpatialIndex` 直接跳过有效不可见项；隐藏/显示改变条目集合，`update` 走 `Rebuilt`，无需新更新分支.
4. **元数据叠加按字段而非整体替换**: cadrs 先继承源 part 属性再让实例 appearance 覆盖并清空面级覆盖; 本仓 `Metadata::overlay` 以“non-empty name / Some number / non-empty description / Some colour 覆盖 base，否则回落 base”实现定义->出现的字段级叠加；`PlacedInstance::effective_metadata` 与 `Assembly::effective_metadata(path)` 暴露给查询/渲染. 祖先多层外观覆盖 (cadrs 外层优先) 不在本片范围.
5. **路径查询复用校验**: `Assembly::effective_metadata(path)` 与 `world_transform(path)` 共享 `resolve_path`，保证非法路径/未知实例的错误语义一致.

### 路线结论

`Assembly::visit_placed` 用显式栈携带祖先可见性计算 `PlacedInstance.visible = ancestors_visible && instance.visible()`；`PlacedPart` 增 `visible` 字段，新增 `visible_parts()`；`Metadata::overlay` 实现字段级叠加，`PlacedInstance::effective_metadata` 与 `Assembly::effective_metadata(path)` 解析有效元数据；`SpatialIndex::build/update` 的 `collect_entries` 跳过 `!placed.visible`，隐藏/显示导致条目集合变化时 `update` 返回 `Rebuilt`. 详见 `docs/adr/0011-assembly-effective-visibility.md` 与 `docs/tech-selection.md` §131.

## 21. 装配定义用量统计（Definition Usage / BOM Quantities，2026-12-21）

**调研问题**: 大型装配体需要在不展开数百万/千万次出现的前提下回答“每个定义/原型在完整树中有多少个实例（含有效可见数量）”；参考实现如何组织 BOM/用量统计，哪些属于内核查询、哪些属于应用层?

**核对范围**: `temp/face-window-survey/repos/brepkit/crates/operations/src/assembly.rs:140-267` (`placed_components` 显式栈、`bill_of_materials` 按 distinct solid 树序首次出现分组计数), `temp/face-window-survey/repos/cadrs/crates/cadrs_core/src/assembly/{bom.rs:1-35, 210-290, 340-380, 750-790; structure.rs:57-135}`, `temp/face-window-survey/repos/popkern/crates/popkern-assembly/src/{tree.rs:155-160, flatten.rs:100-130, parts_cache.rs}`, `temp/face-window-survey/repos/solidcore/crates/solidcore-ops/src/step_assembly.rs:26-120` 与 `solidcore-record/src/step/product.rs:83-195`, 本仓 `crates/ocad-assembly/src/assembly.rs` 与需求 4.6 L-01..L-06/5.1.

| 参照 | 用量/BOM 统计形态 | 展开方式与复杂度 | 可见性/字段 | 可借鉴 / 差异 |
|---|---|---|---|---|
| **brepkit** | `assembly.rs:224-267` `bill_of_materials()`: 每个 distinct solid 一条 `BomEntry { name, solid_index, instance_count }`, 按树序首个 component 的顺序; `placed_components` 用显式栈展开 | 先 `placed_components()` 全量展开所有路径再统计 | 无 visible 概念 | 直接采用“按定义原型分组 + 树序首次出现排序”的输出语义; 差异: 本仓不先物化展开列表，用定义图 DP O(defs+rows) 统计 |
| **cadrs** | `bom.rs:1-35, 210-290`: 结构化 BOM (每父级下数量/缩进) 与扁平 BOM (跨全树累加数量); 行按 owner+路径归并; 另有被排除项、质量、模板、CSV 等应用层行为 | 通过 `structure::occurrences` 展开所有拓扑并按 parent 路径合并 | 支持 suppressed 过滤; 隐藏另有 flag | 借鉴扁平数量=跨全树累加、按首次出现顺序; 不引入 BOM 设置/列/模板/质量/排除等应用层策略; 本仓提供内核级 usage 原始计数 |
| **popkern** | `tree.rs:155-160` `leaves()` 返回所有树行; `flatten.rs:100-130` 按叶展开并按定义缓存 parts (`parts_cache.rs`); 无独立计数接口 | 展开产物/叶列表后才可统计 | `TreeRow.visible` 有效可见 | 佐证共享原型按定义复用; 其缺少无需展开的统计，本仓在定义 DAG 上 DP 统计 |
| **SolidCore** | `ProductStructure` 扁平定义/出现表; `step_assembly.rs` 递归展开 `placed_bodies` 并限制深度/访问数; 无用量统计 API | 全量展开 | 无可见性 | 说明展开式统计在深层共享子装配上代价高；本仓用拓扑序 DP 并检查 u64 计数溢出，不展开路径 |

**行业收敛与关键观察**:

1. **分组键是定义/原型，不是路径**: brepkit 按 distinct solid、cadrs 扁平 BOM 按 source owner、popkern flatten 复用定义 parts；引擎/渲染想知道“每个原型多少实例”而不想知道所有路径。路径仅在点击/高亮时需要，属于可选展开查询.
2. **树序首次出现是稳定输出顺序**: brepkit BOM 按树中首个 component 排序; cadrs BOM 按 Instances 列表首次出现。可通过定义图从根按兄弟顺序做一次首次访问 DFS 得到，不必展开重复出现路径.
3. **数量可以在定义 DAG 上 DP，而不展开树**: 每个定义的总出现数 = 根直接放置数 + Σ 父定义总出现数 × 该父定义内此子定义的出现行数; 有效可见数量可用同一半环: 子可见量 += 父可见量 (若该子出现本地可见) 否则 0。定义图由 `place` 保证无环，Kahn 拓扑序一次 O(定义数 + 出现行数) 完成，10 层 fanout 10 只对应 10 行数据却能表示 10^10 展开量。
4. **溢出与确定性**: 计数使用 u64 并 checked_add，溢出返回结构化 `CountOverflow` 而非回绕/饱和; 顺序仅依赖定义/根/兄弟的存储顺序，确定性可复现.
5. **内核与应用层边界**: cadrs BOM 的列模板、缩进编号、排除项、质量和 CSV 导出属于应用层; 内核提供 `DefinitionUsage` 原始计数 (总量与有效可见量)，上层可按视图与元数据组合.

### 路线结论

`Assembly::definition_usage() -> Result<Vec<DefinitionUsage>, AssemblyError>` 在定义 DAG 上使用 Kahn 拓扑序计算每个可达定义 (根/子定义) 的展开总出现数与有效可见出现数 (`u64`, checked_add 溢出返回 `CountOverflow`)，输出按展开先序中定义首次出现的顺序，未从根可达的定义省略。`DefinitionUsage { definition, occurrences, visible_occurrences }` 从 `ocad-assembly` 导出。详见 `docs/adr/0012-assembly-definition-usage.md` 与 `docs/tech-selection.md` §132.

## 22. STEP 装配端到端流式基准（`step-assembly-bench`，2026-12-21）

**调研问题**: 补齐 L-04/L-05 的实测缺口: 在一个真实分块源上的大 STEP 装配，流式结构读取（ADR 0009）、按需选择性几何（ADR 0010）和空间索引（ADR 0002/0011）合起来的耗时与峰值内存是多少? `ocad-assembly` 的结构/遍历/BVH 已有 `assembly-bench`（§17），`ocad-step` 的整文映射吞吐有 `step-bench`（§5/TS-24），但两者都未覆盖“STEP 流式结构 → 部分原型几何 → 装配 BVH”链路.

**核对范围**: 需求 5.1/5.2/WP1.9/WP2.11/L-04/L-05; 本仓 `xtask/src/{step_bench.rs, assembly_bench.rs}` 的报告/gate/RSS/生成器模式, `crates/ocad-step/src/assembly_stream.rs` 的 `StepChunkSource`/`read_step_assembly_stream`/`load_definitions_geometry_stream`, `crates/ocad-assembly/src/spatial.rs`；参考实现侧无现成“STEP 流式结构 + 按需几何 + BVH”基准: OCCT 以完整会话 Transfer 为口径, SolidCore/springrep/popkern/brepkit 先建整表或全量 solids (§18/§19)，因此本工具以本仓管线实测为主，不直接对比外部数字.

**工具决策**: 新增 `cargo xtask step-assembly-bench`:
- 生成确定性 AP214 合成装配: 1 个根产品、`prototypes` 个共享 part 定义（每个含独立几何: `GEOMETRIC_SET` + 裁剪直线 wire body，长度按 `1 + (prototype % 8)` 变化）、`instances` 条 `NEXT_ASSEMBLY_USAGE_OCCURRENCE` 摆放（IDT 帧放在 16×16 网格、步长 2），按 `i % prototypes` 复用原型；文件生成用流式写文件不驻留全文字符串.
- `FileChunkSource` 实现 `StepChunkSource`: 以 `--chunk-kb`（默认 64 KB）分块重开文件并喂 `Driver`；`StepChunkSource::feed_chunks` 返回 `StepAssemblyStreamError`，新增 `Source(String)` 承载 I/O 错误，内核仍无文件 I/O.
- 测量阶段: (1) `read_step_assembly_stream` 结构两遍; 校验定义数 `P+1`、stored instances `N+1`、root/原型 shape rep 映射与 `definition_usage` 展开总数 `N`; (2) `load_definitions_geometry_stream` 对前 `load_prototypes` 个定义两遍读取（邻接扫描 + 收集），校验 body 数、bounds、未选中定义未加载、世界 bounds 与网格解析公式一致（1e-9）; (3) `SpatialIndex::build` + 盒/射线查询（每查询围绕真实网格位置，断言盒查询命中至少自身条目）+ `update` 断言 `UpToDate`; 校验条目数与解析公式一致、index bounds 与期望一致.
- 输出 TSV（默认 `temp/assembly-bench/step-e2e.tsv`）列: file_mb/prototypes/instances/loaded_prototypes/stored_definitions/stored_instances/queries/structure_s/geometry_s/index_s/query_s/update_s/loaded_bodies/index_entries/box_hits/ray_hits/peak_rss_structure_mb/peak_rss_geometry_mb/peak_rss_mb/passes/file; 可选 gates `--max-rss-mb/--max-structure-ms/--max-geometry-ms/--max-index-ms`; `--keep` 保留生成文件.

**实测 (2026-12-21, release, arm64 macOS)**:
- 5k 实例 / 100 原型 / 加载 4 原型 (`file 2.31 MB`, `passes=4`, `entries=200`): structure `0.1569s`, geometry `0.0520s`, index `0.0002s`, query(200) `0.0001s`, update `0.0001s`, peak RSS `46.0 MB`.
- 50k 实例 / 1000 原型 / 加载 8 原型 (`file 24.05 MB`, `passes=4`, `entries=400`): structure `2.5401s`, geometry `0.5953s`, index `0.0033s`, query(200) `0.0005s`, update `0.0028s`, peak RSS `305.6 MB`.
- 分块实验: 同 5k 数据把 `--chunk-kb` 从 1024 降到 64，peak RSS 从 `88.5 MB` 降到 `45.0 MB`（解析器一轮 lexer token 缓冲随 chunk 增大），故默认 64 KB.
- 观察: 结构两遍扫描吞吐约 10–15 MB/s（文件大小/结构时间），远快于整文 `GeometryMapper` 的 ~4.4 MB/s (step-bench, 含映射)；内存与结构记录数线性，与未加载几何体量无关；50k 实例的 305 MB 主要来自结构原始记录/映射峰值，后续可在 parser 层按关键字丢弃或直接产出结构字段以降低常数；当前生成器原型为线 frame 身，不含 1M 面 B-rep，面级几何复杂度基准需后续在真实/更重合成模型上补.

### 路线结论

`cargo xtask step-assembly-bench` 形成“STEP 结构先读 → 按需原型几何 → 装配 BVH/查询/更新”的可复测链路与 TSV/gate 口径; `StepChunkSource` 支持源错误 (`StepAssemblyStreamError::Source`)。详见 `docs/tech-selection.md` §133.

## 23. 可复用流式几何索引（Reusable Geometry Index，2026-12-21）

**调研问题**: 结构先行加载后，调用方常按原型逐个按需取几何（渐进显示 R-07/SF-13）。上一版每次 `load_definition_geometry_stream` 都重做“邻接扫描 + 收集”两遍；如何在结构不变的重复按需加载间复用引用关系，把后续每次降为一遍收集?

**核对范围**: 本机 OCCT `STEPControl/STEPControl_Reader.hxx:44-68` 与 `STEPCAFControl/STEPCAFControl_Reader.hxx:107-131`（已加载模型上按 entity/root 反复 `TransferEntity`/`TransferOneRoot`，不重读文件）; `temp/face-window-survey/repos/solidcore/crates/solidcore-record/src/step/read.rs`（按实体 id 读曲线/曲面，`BTreeMap`/`Arc` 缓存共享实体）与 `solidcore-ops/src/step_assembly.rs`; `temp/face-window-survey/repos/popkern/crates/popkern-assembly/src/parts_cache.rs`（按 definition 缓存已构建 Part，签名校验后跨检查复用）; 本仓 `crates/ocad-step/src/assembly_stream.rs` 的 `StepAssembly::{load_geometry_stream, load_definition_geometry_stream, load_definitions_geometry_stream}`、`AdjacencyPass` 与 `PickPass`.

| 参照 | 重复按需加载的复用点 | 是否重读/重索引 | 可借鉴 / 差异 |
|---|---|---|---|
| **OCCT** | 文件先完整读入 STEP 模型; 之后每次 `TransferEntity`/`TransferOneRoot` 直接访问模型表与 `Transfer_TransientProcess` 缓存 | 模型表常驻，不重解析 | 借鉴“文档先加载，几何按实体/根逐个转”的重复按需语义; 差异: 本仓不驻留完整模型，只保留紧凑邻接索引 |
| **SolidCore** | `step/read.rs` 从 `Exchange` 按 entity id 读取几何并缓存共享实体 (`Arc`/`BTreeMap`) | 完整 `Exchange` 常驻 | 借鉴共享实体只解析一次; 本仓每次收集 pass 仍解析源文本，但只保留所选闭包实体 |
| **popkern** | `parts_cache.rs` 以 definition 为键缓存已构建 Part，签名变化时失效 | 不重扫文件 | 借鉴按原型复用构建结果; 本仓不缓存 Body (由 `Assembly` 持有)，但在流式源上复用引用索引，避免重扫邻接 |
| **本仓旧实现** | 每次 load 调 `AdjacencyPass` + `PickPass`，两遍源扫描 | 每定义重复邻接扫描 | `StepGeometryIndex` 将邻接索引提升为可复用对象 |

**关键观察**: 邻接关系只依赖源文件实体引用图，与选中原型无关；把 `AdjacencyPass` 排序后作为 `StepGeometryIndex` 持有，每次 load 只需在内存做 BFS 闭包 + 一次 `PickPass` 收集 + 建体。索引对象必须对应同一文档/可重放源，调用方可在结构读取后构建一次供多个原型逐步加载；内存与上一版单次 load 的邻接表同阶.

### 路线结论

新增公开 `StepGeometryIndex`: `build(source)` 做一次邻接扫描并固化排序索引; `load_geometry`/`load_definition_geometry`/`load_definitions_geometry(step, source, ..., t)` 复用该索引，每次只做一遍收集扫描；现有 `StepAssembly::load_*_stream` 保留（每次自建索引两遍）。详见 `docs/adr/0013-assembly-geometry-index.md` 与 `docs/tech-selection.md` §134.


## 25. STEP 呈现可见性导入（Presentation Invisibility / Layers → Instance.visible，2026-12-21）

**调研问题**: STEP 装配文件通过 `STYLED_ITEM`/`INVISIBILITY`/`PRESENTATION_LAYER_ASSIGNMENT` 表达隐藏或层可见性；`ocad-assembly` 已有有效可见性与可见性感知空间索引，但 STEP 适配器目前只把呈现链用于颜色/元数据，隐藏状态在导入后丢失。参考实现如何解析并映射这类可见性？哪些粒度属于内核装配事实？

**核对范围**: 本机 OCCT `StepVisual/StepVisual_InvisibleItem.hxx:31-56`（`INVISIBLE_ITEM` 选择 `STYLED_ITEM`、`PRESENTATION_LAYER_ASSIGNMENT`、`PRESENTATION_REPRESENTATION`），`STEPConstruct/STEPConstruct_Styles.cxx:559-593`（`LoadInvisStyles` 收集被 `INVISIBILITY` 列出的 styled item），`STEPCAFControl/STEPCAFControl_Reader.cxx:1036-1083, 1264-1273, 1377-1447, 2013-2100, 2240-2360`（样式不可见性与 `ReadLayers` 层可见性映射到 XCAF label/layer，`propagateColorToParts` 向下传播不可见性），`STEPCAFControl/STEPCAFControl_Writer.cxx:1505-1540, 1655-1695, 2118-2195`（写出 `INVISIBILITY` 引用 styled item；层只能赋给表示项、无法赋给实例）；`temp/face-window-survey/repos/cadrs/crates/cadrs_core/src/assembly/{structure.rs:57, 105, 125, 326, 424, 622; mod.rs:959-1005}`（`hidden = inst.hidden || ancestor.hidden` 与属性继承）与 `native/step.rs:1819-1983`（只读风格颜色/覆盖，不读 `INVISIBILITY`）；`temp/face-window-survey/repos/popkern/crates/popkern-assembly/src/{tree.rs:92-103, 130-163, flatten.rs:103-130}`（有效可见性与过滤）及 `popkern-io/src/step/mapping/presentation.rs:1-40, 144-170`（颜色与层名，不含可见性）；`temp/face-window-survey/repos/solidcore/crates/solidcore-record/src/step/product.rs:323-340, 715-735, 1139-1150`（`StyledItem` 仅颜色/样式，无 invisibility）；`temp/face-window-survey/repos/Workpiece/cad/cad-ui/src/picking.rs:791-875`（应用层按有效可见性过滤显示/拾取）；本仓 `crates/ocad-step/src/{metadata.rs, assembly_build.rs, assembly_stream.rs, style_write.rs}` 与 `crates/ocad-assembly/src/assembly.rs`.

| 参照 | STEP 可见性来源 | 映射粒度/语义 | 其他项目的做法 | 可借鉴 / 差异 |
|---|---|---|---|---|
| **OCCT** | `INVISIBILITY` 列出 `STYLED_ITEM` 或 `PRESENTATION_LAYER_ASSIGNMENT`；`LoadInvisStyles` 收集被隐藏的 styled item；`ReadLayers` 标记隐藏层；样式读取时 `anIsVisible=false`，随后 `SetVisibility(label,false)` | 读取器将隐藏状态放到 XCAF 颜色/层工具 label 或层；`propagateColorToParts` 把父/根不可见性传播给无自有状态的子件 | 完整实现；写回时以 `INVISIBILITY` 引用 styled item 表示 label 不可见，层只赋给表示项而非实例 | 采用其两类来源（styled item 与 layer）与“父不可见向子传播”的语义；差异: 本仓映射到 `Instance.visible`（出现级）+既有祖先 AND 有效可见性，不改写定义；不复制 XCAF 层/视图工具 |
| **cadrs** | STEP 读取只处理 `STYLED_ITEM`/`OVER_RIDING_STYLED_ITEM` 的颜色，不解析 `INVISIBILITY` | 装配层 `hidden = inst.hidden || ancestor.hidden`，`instance_parts` 继承/覆盖可见性与 appearance；按 hidden 过滤批次 | 内核有隐藏标志与传播，但 STEP 导入丢失隐藏样式/层 | 借鉴出现级隐藏与祖先传播语义（本仓已在 `visit_placed`/索引中实现）；本切片补齐 STEP 到出现可见性的映射 |
| **popkern** | STEP presentation 映射只处理颜色链与 `PRESENTATION_LAYER_ASSIGNMENT` 名称，无 `INVISIBILITY` | `TreeRow.visible` 为有效可见；flatten/渲染按 visible 过滤 | 有有效可见性查询，无 STEP 可见性导入 | 佐证“呈现事实放装配/显示过滤层”；本仓把 STEP 隐藏显式落到 `Instance.visible`，后续可直接复用已实现的有效可见性与空间索引过滤 |
| **SolidCore** | `StyledItem` 只记录样式/颜色与覆盖关系；层级/层写出但不解析 `INVISIBILITY` | 装配结构无 occurrence 可见性字段 | 不处理呈现隐藏 | 说明 STEP 可见性不是所有内核的既有能力；本仓在自研 STEP 适配器中补齐，且保持几何/结构转换独立 |
| **Workpiece** | 无 STEP 读取链 | 显示/拾取层按 `Visibility` 过滤显示实体 | 应用层过滤而非内核装配状态 | 参考其隐藏不参与可见几何查询的边界；本仓通过 `Instance.visible` + 可见性感知 `SpatialIndex` 已保证隐藏出现不出现在查询结果 |

**行业收敛与关键观察**:

1. **`INVISIBILITY` 有两种常见目标**: schema 的 `INVISIBLE_ITEM` 同时允许 `STYLED_ITEM` 与 `PRESENTATION_LAYER_ASSIGNMENT`。OCCT 写出器对不可见 label 写“隐藏的 styled item”，而本仓原有写出习惯是“隐藏的 layer”；解析必须同时识别两者，否则会漏掉主流 CAD 导出文件中的隐藏状态。
2. **层通常赋给表示项而非实例**: OCCT 写出器明确注释“there is no way to assign layer to instance in STEP”，层项目标是几何表示项；因此适配器把定义层的产品定义/产品/形状表示及其直接项（以及出现的 NAUO/子形状表示）作为出现可见性候选，任何候选被隐藏即隐藏该出现。该粒度是出现级，不能表达面/边级独立隐藏。
3. **隐藏是本地出现事实，不是定义共享属性**: 同一 part 定义的不同出现可能一个隐藏、一个可见；`Instance.visible` 是出现级标志，已有 `visit_placed` 的祖先 AND 规则负责有效可见性，空间索引因此自动排除隐藏出现及其子树，无需在 STEP 适配器里展开或剪枝.
4. **内核不引入呈现工具**: OCCT 的层/视图/标签工具属于 XCAF 呈现层；本仓仅把 STEP 呈现解析结果压缩成 `StyledItemRecord.visible`、`LayerRecord.visible` 和派生 `hidden_items` 集合，并由 `MappedFile::item_visible` 提供统一谓词，渲染策略仍留在应用层.
5. **写出保持一致**: 写出器把隐藏层与不可见 styled item 合并进 `INVISIBILITY`，可被本仓解析器与 OCCT 读取器重新识别，避免本仓自己写出的隐藏信息在往返中丢失.

### 路线结论

在 `ocad-step` 呈现元数据中记录 `StyledItemRecord.visible` 与 `MetadataModel.hidden_items`，提供 `MappedFile::item_visible(item)`（不可见 styled item 目标或隐藏层成员均返回 false）；写出器在 `INVISIBILITY` 中同时发出隐藏层和不可见 styled item。STEP 装配构建与流式结构读取在放置 occurrence/root 时计算 `definition_visible`/`occurrence_visible`，对隐藏者调用 `Assembly::set_instance_visible(false)`，由既有装配有效可见性、空间索引与射线拾取自动过滤；隐藏状态在完整读取与流式读取之间保持一致。详见 `docs/adr/0015-step-presentation-visibility.md` 与 `docs/tech-selection.md` §136.


## 26. 可见性保持空间索引（Visibility-Preserving Spatial Index，2026-12-21）

**调研问题**: 大型装配中隐藏/显示操作频繁。上一版 `SpatialIndex` 只把有效可见条目放进树，隐去任一实例都改变条目集合与路径 arena，`update` 只能整树重建并重新中位数分割。参考实现如何把可见性过滤与空间结构解耦，使显隐切换不重建 BVH，同时保证查询结果与可见性一致？

**核对范围**: 本仓既有空间索引调研（`docs/competitor-survey.md` §10 / ADR 0002）中的 brepkit `crates/math/src/bvh.rs:12-180`（扁平节点、复用输出缓冲）、cadrs `crates/cadrs_kernel/src/native/bvh.rs:32-210`（中位数最长轴分割、`LEAF=4`、盒/射线查询）、Workpiece `lib/render/src/bvh.rs:1-420` 与 `cad/cad-ui/src/picking.rs:455-490, 791-875`（树查询与可见集合过滤）、popkern `popkern-assembly/src/mesh_bvh.rs:1-120`（按定义共享局部 BVH + 变换重拟合）；可见性侧 `cadrs/crates/cadrs_core/src/assembly/structure.rs:310-335, 615-655`（`hidden = inst.hidden || ancestor.hidden`）、`cadrs_core/src/render.rs:383-393`（渲染场景跳过 hidden part）、`cadrs_app/src/part_batches.rs:1430-1440, 1528-1538`（按 hidden 集合过滤批次而不重建几何）、`popkern-assembly/src/{tree.rs:130-160, flatten.rs:103-130}`（有效可见性随展开行传递、由显示层过滤）、`Workpiece/cad/cad-ui/src/picking.rs:850-875`（拾取前按 shown 实例过滤）；本仓 `crates/ocad-assembly/src/spatial.rs`、ADR 0011.

| 参照 | 空间结构如何保持 | 可见性以何种形式叠加 | 显隐变化的代价 | 可借鉴 / 差异 |
|---|---|---|---|---|
| **cadrs** | BVH 按几何/实例盒构建，`native/bvh.rs` 查询返回条目索引 | `hidden` 是 occurrence/PartProps 属性；`render::scene` 跳过 hidden，`part_batches` 用 `is_hidden` 过滤绘制批次与选择索引 | 只更新可见集合/过滤条件，不重建树/几何 | 借鉴“空间结构保留全部候选、查询/绘制层过滤 hidden”；差异: 本仓把过滤下移到 `SpatialIndex` 查询入口与节点 `visible_count`，并以 `visible_bounds` 提供可见集合包围盒 |
| **popkern** | `mesh_bvh` 为每个定义建局部 BVH，placement 只变换并重拟合节点盒 | `TreeRow.visible`/`FlatBody.visible` 携带有效可见性，viewer/ops 遍历时过滤 | 显隐不改变局部/世界 BVH 拓扑 | 借鉴有效可见性作为数据标志、与结构分离；差异: 本仓装配级 AABB 树以条目可见位 + 节点可见计数做完全隐藏子树剪枝 |
| **Workpiece** | `bvh.rs` 是静态扁平树；面/边采样 bounds 与查询不随显隐重建 | `Visibility`/`shown_instances` 在拾取/绘制候选前过滤 | 只影响候选集合 | 借鉴隐藏实例不参与拾取与遮挡；差异: 本仓在索引查询内部统一过滤，调用方无需重复判断 |
| **brepkit** | 扁平 BVH 复用输出缓冲；查询只读树与条目 | 无装配可见性概念 | 不适用 | 借鉴扁平数组 + 复用查询/确定性结果；差异: 本仓新增节点可见计数以在混合可见/隐藏树中剪枝 |
| **OCCT** | XCAF/呈现树持有可见性样式属性，AIS 显示对象按 label 可见性显示/隐藏 | 可见性是呈现属性，不属于 B-rep/装配拓扑 | 切换显示属性不重建装配拓扑 | 说明可见性应与空间索引条目集合解耦；本仓用惰性过滤而非呈现对象 |

**行业收敛与关键观察**:

1. **可见性是查询过滤谓词，不应决定树成员**: cadrs/popkern/Workpiece 都保留场景/树结构，显隐只影响候选过滤或绘制批次；若把隐藏条目从树中删掉，显隐会触发 O(n log n) 重建并改变条目索引/path arena，频繁显隐不可接受.
2. **节点可见计数让过滤保持剪枝效率**: 仅保留叶子过滤会让完全隐藏的子树仍被遍历；在每个节点维护 `visible_count`，`visit_candidates` 遇到 `visible_count == 0` 直接跳过，叶内只访问 `entry.visible == true` 的条目，盒/视锥/射线查询共用同一入口.
3. **条目索引稳定**: 树成员包含全部有 bounds 的 leaf occurrence 后，条目索引按预序固定；显隐只翻转可见位与计数，查询结果仍按条目索引/`t_enter` 确定性排序，`SpatialInstance` 暴露 `visible` 供直接按索引访问时识别隐藏条目.
4. **可见包围盒与全包围盒分离**: 树根盒覆盖全部条目（含隐藏）；另维护 `visible_bounds` 供相机取景/场景范围使用，并在 build/update 时随可见集合重算；`bounds()` 保持树成员的全包围盒语义.
5. **显隐更新仍保持 O(n) 而非重建**: `update` 需要重新访问放置树收集条目/检测编辑；结构未变时只复制 bounds/visible、重算 `visible_bounds` 与节点底部向上的 bounds/visible_count，返回 `Refitted`；只有增删/重排/重定义形状才 `Rebuilt`.

### 路线结论

`SpatialIndex` 改为保存全部有局部 bounds 的放置叶条目（`Entry.visible`），`Node` 增加 `visible_count`，新增 `visible_len()`/`visible_bounds()`/`SpatialInstance.visible`；`visit_candidates` 统一跳过完全隐藏子树与隐藏条目。显隐/变换编辑在结构不变时原地刷新并返回 `IndexUpdate::Refitted`，不再重建；所有盒/视锥/射线查询自动只返回有效可见条目。详见 `docs/adr/0016-visibility-preserving-spatial-index.md` 与 `docs/tech-selection.md` §137.


## 27. 祖先呈现元数据传播与可见世界包围盒（Ancestor Presentation Overlay & Visible Bounds，2026-12-22）

**调研问题**: `Assembly::effective_metadata` 目前只做“叶 occurrence over 叶 definition”；当子装配 occurrence 带颜色覆盖时，后代零件拿不到该颜色。同时 `world_bounds()` 包含隐藏零件，相机取景/视口 fit 需要只按有效可见零件求包围盒。参考实现如何传播祖先呈现元数据、优先级如何，以及可见场景包围盒从哪里取？

**核对范围**: 本机 OCCT `STEPCAFControl/STEPCAFControl_Reader.cxx:1036-1083`（`propagateColorToParts` 把父/根颜色与不可见性传播给无自有状态的子件）、`1196-1210`（装配组件样式用 `SetInstanceColor` 设置实例颜色）; `temp/face-window-survey/repos/cadrs/crates/cadrs_core/src/assembly/{structure.rs:326-327, 622-623; mod.rs:948-1005}`（`appearance: inst.appearance.or(o.appearance)`、`hidden: inst.hidden || o.hidden`；`instance_parts` 用实例 appearance 覆盖源 part 属性）、`cadrs_core/src/render.rs:383-393`（场景跳过 hidden part）与 `cadrs_render/src/lib.rs:137-139`（场景 bounds 来自可见三角形 BVH）；`temp/face-window-survey/repos/Workpiece/cad/cad-ui/src/preview.rs:71-76`（`view::scene(world, &visibility, library).bounds()`）、`cad-ui/src/model/display.rs:156-175`（按 shown 实例求 extent）、`cad-ui/src/picking.rs:455-490, 791-875`（按可见集合过滤）；`temp/face-window-survey/repos/popkern/crates/popkern-assembly/src/{tree.rs:130-160, flatten.rs:103-130}`（有效可见随行传递，显示层过滤）；本仓 `crates/ocad-assembly/src/{assembly.rs, metadata.rs, spatial.rs}`、ADR 0011.

| 参照 | 祖先呈现继承 | 优先级 | 可见包围盒来源 | 可借鉴 / 差异 |
|---|---|---|---|---|
| **cadrs** | 嵌套展开时 `appearance: inst.appearance.or(o.appearance)`；`instance_parts` 先取源 part props，再被 occurrence appearance 覆盖 | 外层 occurrence appearance 优先于内层 occurrence；任一 occurrence appearance 优先于 part definition | `render::scene` 跳过 hidden part 后构建场景，`Scene::bounds` 取可见三角形 BVH | 借鉴出现级 appearance 沿层级向下传播、外层显式覆盖优先，以及可见包围盒只含可见集合；差异: 本仓只传播颜色字段并保持名字/编号/描述留在叶节点 |
| **OCCT** | `propagateColorToParts` 从父/根 label 向子件传播颜色与不可见性；组件样式通过 `SetInstanceColor` 放到实例 | 传播颜色只在子组件无自有颜色时填入（子自有颜色优先）；不可见性父隐藏覆盖子 | 显示对象/相机基于可见呈现对象；无独立装配级 bounds API | 借鉴祖先颜色与不可见性向下传递的语义；差异: 本仓按 cadrs 外层 occurrence 覆盖优先，且不传播子装配定义颜色（见限制） |
| **Workpiece** | 无 occurrence 颜色继承层级；材质/颜色按零件和面属性 | 面/零件属性优先 | `preview::bounds` 用带 `Visibility` 的场景 bounds；`display.rs` 按 shown 求 extent | 借鉴“可见包围盒只统计 shown/visible 实例”；差异: 本仓在 `Assembly` 查询层提供 `visible_world_bounds`，无需先建渲染场景 |
| **popkern** | 展开行携带有效可见性，不传播外观 | 无外观继承 | 由显示层按 visible 过滤后计算 | 佐证有效可见性过滤应在装配查询/显示过滤层生效；本仓一并提供内核可见包围盒 |

**行业收敛与关键观察**:

1. **祖先 occurrence 显式颜色覆盖应向下生效**: 子装配出现上的颜色是用户/STEP 组件级覆盖；若不传播，叶零件只能看到自己的定义/出现颜色。cadrs 用 `inst.appearance.or(o.appearance)` 让外层 occurrence 覆盖优先于内层 occurrence 与 part 定义；本仓采用同一“外层 occurrence 元数据颜色优先”规则，与祖先隐藏 AND 规则一致——祖先显式状态不被后代静默覆盖.
2. **只传播呈现字段，不传播标识字段**: OCCT 只传播颜色/可见性，cadrs 也只继承 appearance/material/properties；名称、编号、描述属于节点自身语义。若把子装配 occurrence 名称传给叶零件会污染 BOM/选择名称，因此本仓只让 `colour` 沿祖先链生效，其他字段仍按叶 occurrence over 叶 definition 解析.
3. **祖先定义颜色与 occurrence 覆盖分开**: 本切片只传播祖先 occurrence 的 metadata 颜色；子装配定义自身的 metadata 颜色不会自动下推到子件，避免“定义默认色”无意覆盖叶零件自有颜色；这与 ADR 0011 记录的“祖先子装配 occurrence 元数据向下传播”范围一致.
4. **可见包围盒按有效可见性求解**: Workpiece 的 `preview.rs` 直接取带 visibility 的场景 bounds，`display.rs` 只遍历 shown 实例；本仓 `world_bounds()` 保留所有有界放置的并集（结构/编辑需要），新增 `visible_world_bounds()` 在遍历中跳过 `!placed.visible` 的实例，和 `SpatialIndex::visible_bounds()` 提供同一可见集合的装配级/索引级视图.
5. **结果确定且与遍历一致**: `effective_metadata(path)` 与 `visit_placed` 共用同一祖先颜色规则；`visible_world_bounds` 与 `world_bounds` 共用同一次显式栈遍历，不展开路径列表，顺序无关（包围盒并集交换律）.

### 路线结论

`PlacedInstance` 增加 `ancestor_colour: Option<[f64; 3]>`，`visit_placed` 的 Enter 帧携带“最外层祖先 occurrence 颜色”，子节点只在其为 None 时用自己的 occurrence metadata 颜色补位；`effective_metadata()`/`Assembly::effective_metadata(path)` 把祖先颜色作为最高优先级颜色覆盖，名字/编号/描述仍按叶 occurrence over 叶 definition。新增 `Assembly::visible_world_bounds()` 与 `world_bounds()` 共享有界遍历并过滤有效可见性；`world_bounds()` 语义保持不变。详见 `docs/adr/0017-ancestor-metadata-visible-bounds.md` 与 `docs/tech-selection.md` §138.


## 29. STEP 上下文样式解析到装配出现（Contextual STEP Styles -> Occurrence，2026-12-22）

**调研问题**: AP242/AP214 装配文件常用上下文样式表达“某个子件出现”的颜色/隐藏：`PRESENTATION_STYLE_BY_CONTEXT` 把样式绑定到上下文，`CONTEXT_DEPENDENT_OVER_RIDING_STYLED_ITEM` 再附带 `STYLE_CONTEXT` 列表；样式目标往往是表示项而非 NAUO。参考实现怎样把上下文链解析回装配出现？现有 `ocad-step` 仅保留了原始记录，未把这类样式映射到 `occurrence.id`，导致装配适配器取不到出现颜色/可见性.

**核对范围**: 本机 OCCT `STEPCAFControl/STEPCAFControl_Reader.cxx:1010-1035`（`findStyledSR` 从 `PRESENTATION_STYLE_BY_CONTEXT` 取上下文表示）、`1085-1218`（`SetAssemblyComponentStyle` 将组件样式设为实例颜色 `SetInstanceColor`）、`1255, 1309`（组件样式走该路径）; `temp/face-window-survey/repos/cadrs/crates/cadrs_kernel/src/native/step.rs:1827-2035`（`Styles::read` 收集 `STYLED_ITEM`/`OVER_RIDING_STYLED_ITEM`/`CONTEXT_DEPENDENT_OVER_RIDING_STYLED_ITEM`，按普通样式先、覆盖样式后处理；上下文链来自上下文 style assignment 或 `STYLE_CONTEXT` 列表，`occurrence_of` 沿 PDS/CDSR/关系表示/SDR 解析，排除面目标，写入 occurrence 颜色）; `temp/face-window-survey/repos/popkern/crates/popkern-io/src/step/mapping/presentation.rs:31-95`（仅普通 `STYLED_ITEM` 颜色映射到 product，不解析上下文）; 本仓 `crates/ocad-step/src/{metadata.rs, assembly_build.rs, style_write.rs}` 与 `docs/adr/0015-step-presentation-visibility.md`.

| 参照 | 上下文来源 | 目标解析 | 颜色/可见性落点 | 可借鉴 / 差异 |
|---|---|---|---|---|
| **OCCT** | `PRESENTATION_STYLE_BY_CONTEXT` 的 style context（表示）；`CONTEXT_DEPENDENT_OVER_RIDING_STYLED_ITEM` 组件样式 | `findStyledSR` 找上下文形状表示；样式读取时识别组件样式并调用 `SetAssemblyComponentStyle` | `SetInstanceColor` 写到该组件实例；隐藏同样作用到实例 label | 借鉴“组件样式是实例覆盖，应落到出现而非共享定义”；差异: 本仓不建 XCAF 标签，只解析到 `occurrence.id` 并复用现有 `Metadata.colour`/`Instance.visible` |
| **cadrs** | 样式参考链中的 `PRESENTATION_STYLE_BY_CONTEXT` 或上下文覆盖的 `STYLE_CONTEXT` 列表（取最后一个） | `occurrence_of` 递归解析：NAUO 直接命中，PDS 取定义，CDSR 取表示关系，表示关系反查 CDSR，形状表示经 SDR/PDS 到 NAUO；面目标不映射到整出现 | `Styles.occurrences` 以 NAUO id 存颜色；后续覆盖普通样式 | 本仓直接采用其上下文链与“面目标不映射出现”规则，并按实体顺序合并到 `item_colours`/`hidden_items` |
| **popkern** | 不解析上下文样式 | 仅 `STYLED_ITEM` 目标匹配 product solid items | product 级别 `solid_color` | 说明普通 STEP 读取器常忽略上下文样式；本仓补齐装配出现级映射 |
| **本仓旧实现** | 只解析 `PRESENTATION_STYLE_BY_CONTEXT` 为 style assignment 记录；`CONTEXT_DEPENDENT_OVER_RIDING_STYLED_ITEM` 简单实体只取前 4 参数，复杂实体未匹配；样式颜色 keyed by target item | 适配器只查 `colour_of(occurrence.id)` / `item_visible(occurrence.id)` | 上下文样式目标为表示项时，出现取不到颜色/隐藏 | 本切片把上下文解析回 NAUO，结果仍通过既有 `colour_of`/`item_visible` API 暴露，不改装配模型 |

**行业收敛与关键观察**:

1. **组件样式必须映射到出现，而不是污染定义**: 上下文样式的语义是“在该装配上下文中覆盖该组件”，同一零件定义的其他出现不应因此变色；cadrs 与 OCCT 都把它归到 occurrence/instance，本仓写入 `StyledItemRecord.context_occurrence` 并把颜色/隐藏登记到该 occurrence id，定义颜色路径保持不变.
2. **上下文链要穿透 PDS/CDSR/表示关系/SDR**: 上下文选择子通常指向表示或关系，而不是 NAUO 本身；本仓 `StyleContextResolver` 从原始实体建立 `PDS -> 定义`、`CDSR -> PDS`、`表示关系 -> PDS`、`形状表示 -> PDS` 映射，递归解析到 NAUO，深度上限 6 防环.
3. **两种上下文载体都要支持**: `PRESENTATION_STYLE_BY_CONTEXT` 把上下文放在 style assignment 上；`CONTEXT_DEPENDENT_OVER_RIDING_STYLED_ITEM` 的 `STYLE_CONTEXT` 列表放在第 5 个参数，且复杂实例分组需按列表顺序区分 styles 列表与 context 列表；两者同时存在时优先取 style assignment 的上下文（与 cadrs 一致）.
4. **面目标不提升为整出现样式**: 一个面在某个出现上下文中的颜色/隐藏不能代表整个零件出现；本仓沿用 cadrs 规则，目标为 `ADVANCED_FACE`/`FACE_SURFACE`/`ORIENTED_FACE` 时不解析到 occurrence，仍保留其 item 级记录供后续面级呈现层使用.
5. **写出保持上下文**: 本仓写出器对带 `style_context` 的 styled item 输出 `CONTEXT_DEPENDENT_OVER_RIDING_STYLED_ITEM` 及上下文列表，避免上下文覆盖在 style 模型往返中丢失.

### 路线结论

在 `ocad-step` 呈现元数据中为 `StyledItemRecord` 增加 `style_context: Vec<u64>` 与解析结果 `context_occurrence: Option<u64>`；`MetadataModel` 增加 `plain_item_colours`（非上下文目标颜色）供定义颜色解析使用；`extract_metadata` 接收已抽取的 `AssemblyModel`，通过 `StyleContextResolver` 解析简单/复杂上下文链，将上下文样式的颜色写入 `item_colours[occurrence]`、不可见上下文样式写入 `hidden_items[occurrence]`，并按 `(over_riding, id)` 排序合并颜色（普通样式先、覆盖样式后）；使 STEP 装配适配器既有 `colour_of`/`item_visible` 直接得到出现级颜色/隐藏，同时上下文样式不会通过共享定义项污染整个零件定义；`style_write` 写出带上下文的覆盖样式. 详见 `docs/adr/0019-step-contextual-styles.md` 与 `docs/tech-selection.md` §140.


## 31. 空间修订快路径与可复用射线查询缓冲（Spatial Revision Fast Path & Ray Query Buffer，2026-12-22）

**调研问题**: `SpatialIndex::update` 在装配未发生空间修改时仍要遍历整棵树以确认 `UpToDate`；`query_ray` 每次分配新 `Vec`，与盒/视锥的 `_into` 缓冲复用不一致；`assembly-bench` 也缺显隐切换 `Refitted` 的耗时指标。参考实现如何用版本/签名跳过未变计算、如何复用查询缓冲，以及如何量化显隐更新？

**核对范围**: `temp/face-window-survey/repos/popkern/crates/popkern-assembly/src/parts_cache.rs:11-26, 63-115`（按 definition 签名判断缓存是否可用，签名变化才重建）；`temp/face-window-survey/repos/Workpiece/cad/cad-ui/src/picking.rs:449-467, 534-600`（采样缓存按 `World::stamp` 复用，未变世界不重复采样）；`temp/face-window-survey/repos/cadrs/crates/cadrs_app/src/part_batches.rs:1028-1040`（`marks` 仅在 selected/hovered/pointed/apart 变化时重比百万实例批次）；`temp/face-window-survey/repos/brepkit/crates/math/src/bvh.rs:12-180`（`query_overlap_into`/`query_ray_into` 复用输出缓冲）；本仓 `docs/competitor-survey.md` §17/§26、`crates/ocad-assembly/src/{assembly.rs, spatial.rs}`、`xtask/src/assembly_bench.rs`.

| 参照 | 未变跳过机制 | 缓冲复用 | 对显隐/编辑验证的启示 | 可借鉴 / 差异 |
|---|---|---|---|---|
| **popkern** | `CachedParts.signature` 与当前定义签名比较，不变直接返回缓存 | 缓存 `Arc<CachedParts>` | 通过内容签名而非每次重算确认缓存有效 | 本仓 `Assembly.spatial_revision` 类似签名，但只覆盖空间事实，且单调递增不需要哈希整模型 |
| **Workpiece** | `World::stamp` 区分采样缓存对应世界；stamp 变化才重建 | 采样表按 stamp 复用 | 拾取缓存对未变世界可跳过 | 本仓由装配维护空间修订号，索引与调用方缓存可直接比较 |
| **cadrs** | `PartBatches` 的 `marks` 仅在关注集合变化时更新批量数据 | 批次缓存 | 显隐/选中变更≠全量重算 | 本仓显隐更新走 `Refitted` 且修订号避免无变更扫描 |
| **brepkit** | — | 扁平 BVH 查询提供 `_into` 输出缓冲复用 | 高频查询避免重复分配 | 本仓新增 `query_ray_into` 与既有 `query_bounds_into`/`query_frustum_into` 对齐 |

**行业收敛与关键观察**:

1. **区分无变更与有编辑**: 索引更新最便宜的正确路径是先判断“自上次构建/更新以来装配是否发生空间修改”。本仓在 `Assembly` 维护 `spatial_revision: u64`，仅结构/变换/可见性/part bounds 编辑递增；元数据与 body-only 编辑不影响空间索引故不递增。`SpatialIndex` 记录构建/更新时的修订号，相等时 O(1) 返回 `UpToDate`，否则再走已有的 O(n) 收集/比较/刷新路径.
2. **修订号只描述空间事实**: 元数据编辑（名称/颜色）不触发空间索引重算；body 变化未改 bounds 时不影响索引 AABB；`set_part_bounds_from_bodies` 通过 `set_part_bounds` 递增。这样调用方可用同一修订号缓存索引/包围盒/可见集合，而不会因无关编辑失效.
3. **查询缓冲 API 一致性**: 参照 brepkit 的 `_into` 模式，新增 `SpatialIndex::query_ray_into`，先清空调用方缓冲再填充并按 `(t_enter, index)` 排序；`query_ray_into` 清空并填充调用方缓冲后排序，`query_ray` 委托它，减少重复查询分配并让热循环可复用缓冲.
4. **显隐基准验证**: `assembly-bench` 隐藏首个根出现后调用 `index.update`，断言 `IndexUpdate::Refitted` 且 `visible_len < len`，输出 `visibility_update_s` 并支持 `--max-visibility-ms` gate；未变更更新则受益于修订号快路径.

### 路线结论

`Assembly` 新增 `spatial_revision()` 与内部递增点，`SpatialIndex` 保存修订号并在 `update` 相等时直接 `UpToDate`；`SpatialIndex` 新增 `query_ray_into` 复用缓冲；`cargo xtask assembly-bench` 增加显隐切换更新耗时列与 gate。详见 `docs/adr/0021-spatial-revision-and-ray-buffer.md` 与 `docs/tech-selection.md` §142.




## 32. 500 MB 级 STEP 流式结构的紧凑记录与消除二次遍历 (Compact Streaming Structure, 2026-12-22)

**调研问题**: 结构读取原先在 `StructurePass` 中保留产品/出现/关系/CDSR 的完整 `Entity`，再用 `GeometryMapper::finalize_structure` 重建 `MappedFile`；50k 出现 / 24 MB 合成文件已占 305 MB，按记录线性外推到 500 MB 会逼近或超过 2 GB 目标。参考实现如何在流式/结构优先读取下只保留紧凑产品结构记录，而不是把通用实体表留到装配转换阶段？

**核对范围**: 既有 §18 参考实现（SolidCore `crates/solidcore-record/src/step/product.rs:83-101` 的 `ProductStructure` 扁平记录、`step/product.rs:801` 的 `read(ex)`；popkern `popkern-io/src/step/{import.rs, document.rs, mapping/product.rs}`；brepkit `crates/io/src/step/{reader.rs, assembly.rs}`；springrep `src/step/{read.rs, part21.rs}`）；本机 OCCT `STEPCAFControl_Reader.cxx` 的 product/occurrence 转换与 `STEPConstruct_Styles.cxx` 的样式读取；本仓 `crates/ocad-step/src/{assembly.rs, assembly_stream.rs, geom.rs, metadata.rs}`、ADR 0009/0010 与 `docs/tech-selection.md` §129/§133.

| 参照 | 结构记录驻留形态 | 通用实体表是否跨阶段保留 | 放置/样式解析 | 可借鉴 / 差异 |
|---|---|---|---|---|
| **SolidCore** | `ProductStructure { products, definitions, representations, maps, links, occurrences, roots, styles }` 扁平紧凑记录 | 整文解析后由产品读取器消费；不把每条出现保留成通用实体 | 由字段直接折叠产品链与 occurrence | 直接采用“出现/产品/关系各自紧凑字段 + 最终一次建模型”；本仓 `AssemblyFacts::ingest` 按关键字把实体消费成 `ProductRecord`/`OccurrenceRecord`/IDT/CDSR 映射，流式 pass 不再保留这些 `Entity` |
| **popkern** | `StepDocument` + `StepProductNode` 扁平节点 | 导入文档阶段持有全部几何与不透明实体 | 产品树折叠后再建装配 | 借鉴“产品树节点与几何数据分层”；差异：本仓在第一遍即丢弃与结构无关的实体，不在内存保留 opaque bag |
| **brepkit / springrep** | brepkit `HashMap<u64, StepEntity>`；springrep `part21::File` | 是，建体/放置阶段共用完整实体表 | 完整表建立后读取 placement/style | 反例：其成员表随几何线性增长；本仓通过 `AssemblyFacts` compact ingest 与第二遍只回收 placement 叶子（点/方向）避免通用 `Entity` 常驻 |
| **OCCT** | 读取工作会话的 STEP 模型 + XCAF 产品树；转换后再建 AIS/样式 | 会话模型包含整文件；大型装配流式加载不在其公开范围 | 产品/关系/样式经 Transfer 到标签树 | 借鉴“结构事实最终落入专用装配模型而非保留原始记录”；差异：本仓用自有增量 parser 与 `AssemblyFacts` 直接产 `AssemblyModel`/`MappedFile`，不建通用会话实体表 |
| **本仓旧实现** | `StructurePass.entities: BTreeMap<u64, Entity>` 保存全部结构相关实体；帧重建后再用 `GeometryMapper::finalize_structure` | 是；每出现保留 NAUO/PDS/CDSR/relationship/IDT 多个 `Entity` 及参数列表 | 第一遍留实体 + 第二遍 `PickPass` 回收点/方向 | 新实现把 `AssemblyFacts` 放在 `assembly.rs` 复用完整/流式路径；流式 `StructurePass` 只保留样式/单位/映射/算子小实体与 compact frames/face id；第二遍 `GeometryLeafPass` 直接解析点/方向生成 `MappedFile` |

**行业收敛与关键观察**:

1. **紧凑结构事实远小于通用实体表**: 每个 `Entity` 带 `String keyword` 与 `Vec<Param>`（每个参数再含 enum/String），一条出现记录在 STEP 中以 NAUO/PDS/帧/IDT/关系/CDSR 多条实体出现；把这些解析为固定字段（`OccurrenceRecord { id, name, parent_definition, child_definition, placement }`、`ProductRecord`、IDT/CDSR 映射）可消除绝大部分逐记录堆分配。SolidCore 的 `ProductStructure` 与 popkern 的扁平产品节点证明该形态可行.
2. **组合式复用完整与流式语义**: `AssemblyFacts::ingest` 与 `finalize` 被完整路径 `extract_assembly` 和流式路径共用，复杂关系（复合 `REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION`、`ITEM_DEFINED_TRANSFORMATION`、`CARTESIAN_TRANSFORMATION_OPERATOR_3D`、前向引用）规则只有一处；`finalize` 同时返回 `StyleContextData` 供元数据解析，避免流式结果与完整读取漂移.
3. **CDSR 放置定位必须有序或哈希**: 旧适配器对每个 CDSR 线性查找 occurrence（O(n²)）；compact `finalize` 先按 id 排序 `occurrences` 再用 `binary_search_by_key` 定位，O(n log n)，500 MB 合成的结构时间由 340 s 降到 15 s（其中还修复了流式帧过滤的二次去重循环）.
4. **帧索引与叶子回收保持按需比例**: 第一遍仍保留紧凑 `CompactFrame`（4 个 id）及少量被引用点/方向所需 id 集合，避免为放置多扫一遍；第二遍 `GeometryLeafPass` 只保留命中集合中的 3D 点/方向（含派生柱/球/极坐标点与单位换算），直接插入 `MappedFile::model` 并组装 `AxisFrame`，不再经过通用 `GeometryMapper` 全量解析路径.
5. **剩余内存由最终装配模型主导**: 合成 1M 出现（485.5 MB，线框原型）实测 peak RSS 1,317 MB，约 1.3 KB/出现，主要来自最终 `Assembly` 的 1M occurrence、`StepAssembly` 的 STEP id -> kernel id 映射、`OccurrenceRecord` 与 placement frame；500k 出现（241.6 MB）peak 652 MB 线性对应. 流式结构对真实几何规模只随结构/样式/单位与放置叶子增长，不随未加载几何实体增长.

### 路线结论

`crates/ocad-step/src/assembly.rs`: 新增 `AssemblyFacts`（`ingest` 消费产品/PD/PDF/PDS/SDR/关系/CDSR/NAUO/IDT 为紧凑 map/vec，`finalize` 排序 occurrence 后二分定位 placement、构建 `AssemblyModel` 与 `StyleContextData`）；`extract_assembly` 与流式路径共用。`assembly_stream.rs`: `StructurePass` 改为 compact facts + 小实体表 + `CompactFrame`/`face_items`，`prepare` 一次扫描收集所需帧/点/方向，`GeometryLeafPass` 直接解析 MappedPoint/MappedDirection，`assemble_structure_file` 手工组装 `MappedFile`（units → model points/directions/frames → complex groups → facts.finalize → metadata → mappings）。详见 `docs/adr/0022-step-streaming-compact.md` 与 `docs/tech-selection.md` §143.


## 33. 空间索引编辑后的增量刷新 (Incremental Spatial Index Refresh, 2026-12-22)

**调研问题**: `SpatialIndex::update` 已有修订号快路径跳过未变装配，但任意变换/显隐/part bounds 编辑仍重新 `collect_entries` 并 `refresh_nodes` 遍历全树 O(n)。百万级装配频繁拖动/显隐单个组件时如何只刷新受影响条目及其祖先节点，同时保证共享子装配和结构编辑正确？

**核对范围**: 既有 §13/§26/§31 参考：popkern `popkern-assembly/src/mesh_bvh.rs:188-255`（扁平节点后序重拟合，依赖父先于子布局，但重拟合所有节点）、`parts_cache.rs:11-26, 63-115`（签名缓存）；cadrs `cadrs_core/src/assembly/structure.rs:310-335, 615-655`（hidden 与祖先传播/展开）及 `cadrs_app/src/part_batches.rs:1028-1040`（集合未变跳过批次重建）；Workpiece `cad-ui/src/picking.rs:449-467, 534-600`（`World::stamp`）；brepkit `crates/math/src/bvh.rs:12-180`（静态 BVH）；本仓 `crates/ocad-assembly/src/{assembly.rs, spatial.rs}`、ADR 0005/0016/0021.

| 参照 | 更新粒度 | 变更通知/映射 | 节点维护 | 可借鉴 / 差异 |
|---|---|---|---|---|
| **popkern** | 变换后重生世界叶盒并逆序重算所有节点盒 | 无 per-edit journal；调用方触发 | 父节点索引小于子节点，逆序刷新 | 采用“父先编号、逆序刷新”布局前提；本仓进一步只收集受影响叶到根的 dirty 节点，不再全节点刷新 |
| **cadrs** | 渲染/批次按 hidden 集合过滤；结构/命令级变更 | 批次 marks 只在相关集合变化时重算 | 无索引节点增量维护 | 借鉴“局部变化只影响局部可见集合”；本仓以反向 occurrence→entry 映射定位受影响叶子 |
| **Workpiece** | 缓存按 World stamp；拾取按 shown 集合过滤 | 单调 stamp | 静态 BVH | 借鉴 stamp 快路径；本仓修订号进一步带编辑日志 |
| **brepkit** | 静态 BVH | 无 | 无增量 | 说明多数参考内核不提供编辑增量刷新；本仓在装配级组合“修订日志 + 扁平 BVH 父链 + 反向映射” |
| **OCCT** | 通用 BVH 包；未见装配级编辑增量契约 | — | — | 仅作为“静态 BVH/通用包”边界引用；本仓实现集中在装配层 |
| **本仓旧实现** | 未变：修订号 O(1)；有编辑：全量 `collect_entries` + 全节点 `refresh_nodes` O(n) | 仅 `spatial_revision` | 顺序节点数组 | 新实现记录 `SpatialEdit` 日志（结构/实例/定义 bounds），索引保存父指针、叶映射、反向映射，按 dirty ancestors 逆序局部刷新 |

**行业收敛与关键观察**:

1. **日志而非重扫全量**: `Assembly` 在每次空间变更点写入环形 `spatial_log`（容量 4096）：变换/显隐记 `Instance(id)`，part bounds 从无到有记 `Structural`（因为此前未入索引），已有 bounds 修改记 `DefinitionBounds(id)`，结构增删/移动/压缩记 `Structural`。`SpatialIndex` 若修订号落后超出日志窗口或含结构编辑则回退既有全量 collect/refit/rebuild 路径，保证正确性.
2. **共享子装配需要反向路径映射**: 一个子装配定义中的实例 `InstanceId` 可在多个展开路径下出现；仅按实例 id 找单个条目会漏掉重复放置。构建索引时从每条 entry 的 `path_ids` 建 `instance_entries: Vec<(InstanceId, entry)>`（按 id 排序可二分），并按 entry 的 definition 建 `definition_entries`。变换/显隐子装配实例时取所有包含该实例的路径条目，bounds 修改则取所有该定义的放置叶.
3. **叶→根差量刷新**: 树节点在 `build_node` 中保持父节点先占位、子节点索引更大，记录 `Node.parent` 与 `entry_leaves[entry] = node`。更新只对发生变化的 entry 自叶向上收集 dirty node；按节点索引逆序（子先父后）重算叶/内部节点的 `bounds`、`visible_count`、`visible_bounds`，避免全树 O(n) refresh.
4. **可见包围盒也可增量维护**: 每个节点缓存 `visible_bounds: Option<Bounds>`（子树可见条目并集），叶从可见 entries 求并，内部节点取左右子节点并集；根节点值即索引 `visible_bounds()`，因此显隐/变换编辑也能在 O(affected·log n) 内精确更新可见包围盒，而非必须全量扫描.
5. **无变化仍返回 UpToDate 并推进修订号**: 若日志重放后受影响条目的 bounds/visible 与旧值完全相同（例如设置相同变换），仍消费日志并更新 `revision`，返回 `UpToDate`；这样后续调用继续走快路径.

### 路线结论

`crates/ocad-assembly/src/assembly.rs`: 增加 `SpatialEdit` 与 `spatial_log`（环形上限 4096），所有空间编辑点写入对应日志；`spatial_revision` 语义保持。`spatial.rs`: `Node` 增加 `parent` 与 `visible_bounds`，`SpatialIndex` 保存 `entry_leaves` 与反向 `instance_entries`/`definition_entries`；`update` 在日志覆盖且无结构编辑时走 `update_incremental`，只评估受影响条目、遍历 dirty 祖先链并逆序刷新；结构编辑或日志过期回退 `update_full`。`xtask assembly-bench` 的 1M 展开（depth=2/fanout=10）显隐更新实测 0.00007 s（旧路径需 O(n)）。详见 `docs/adr/0023-spatial-incremental-refresh.md` 与 `docs/tech-selection.md` §144.


## 34. 祖先 definition 默认色、面级可见性与 PRESENTATION_REPRESENTATION 间接上下文 (Presentation Refinements, 2026-12-22)

**调研问题**: 1) `effective_metadata` 的祖先颜色链只传播 occurrence 覆盖，STEP 子装配 product 的默认色无法下推给缺色叶件；2) 上下文/普通样式目标为面时，面级可见性与颜色没有独立落点，旧解析甚至因 `face_item` 跳过上下文解析而丢失隐藏；3) `CONTEXT_DEPENDENT_OVER_RIDING_STYLED_ITEM`/`PRESENTATION_STYLE_BY_CONTEXT` 的 style context 可指向 `PRESENTATION_REPRESENTATION` 等间接节点，`INVISIBILITY` 也可列出 presentation representation，旧解析不展开。参考实现分别如何处理？

**核对范围**: 本机 OCCT `STEPCAFControl_Reader.cxx:1036-1083`（`propagateColorToParts`：父/根颜色向无自有颜色子定义传播，子自有颜色优先）、`1232-1310`（styled item 目标映射/组件样式/隐藏检查）、`StepVisual_StyledItem`/`InvisibleItem`；`STEPConstruct_Styles.cxx:480-590`（`LoadStyles` 从 MDGPR/DM items 与独立 styled item 收集，`LoadInvisStyles` 只收集 styled item 目标，未展开 presentation representation）；`temp/face-window-survey/repos/cadrs/crates/cadrs_kernel/src/native/step.rs:1824-2035`（上下文样式链解析到 occurrence，面目标不提升为出现）；`temp/face-window-survey/repos/springrep/src/step/read.rs:86-87, 150, 965-1062, 1188-1210`（面自有颜色与 body 颜色分列）；`temp/face-window-survey/repos/popkern/crates/popkern-io/src/step/mapping/presentation.rs:31-95`；本仓 `crates/ocad-assembly/src/{assembly.rs, metadata.rs?}`、`crates/ocad-step/src/{metadata.rs, assembly_build.rs, assembly_stream.rs}` 与 ADR 0015/0017/0019.

| 参照 | 祖先定义色继承 | 面级呈现落点 | 间接上下文/隐藏展开 | 可借鉴 / 差异 |
|---|---|---|---|---|
| **OCCT** | `propagateColorToParts` 递归：父/根有颜色且子 referred shape 无自有颜色时填到子定义，再向下传播；子自有颜色保留 | 样式目标通过 Transfer 映射到 label；XCAF 可把面样式挂在子形状标签；本仓以 `BodySource` 面映射提供独立面状态 | `LoadStyles` 识别 MDGPR/DM 内 styled item；`LoadInvisStyles` 只收取 styled item，不展开 presentation representation | 采用 OCCT 的“祖先定义色只在后代无自有色时填充”默认色语义；面级状态不污染出现/定义；对间接上下文做本仓扩展补全 |
| **cadrs** | 仅 occurrence appearance 向下传播，无 definition 默认色 | 显式排除面目标映射到 occurrence，面级颜色丢弃 | `occurrence_of` 走 PDS/CDSR/关系/SDR，不处理 presentation set/rep | 沿用“面样式不提升为出现级”；差异：本仓保留面目标上下文解析并把隐藏/颜色落到 occurrence+face 映射 |
| **springrep** | 仅 body/face 颜色，无装配祖先继承 | `face_colours: Vec<(FaceId, [f64;3])>` 与 body `colour` 分列，通过源 STEP 面 id 映射 | 不解析装配上下文样式 | 直接采用“body 面 id -> 独立面颜色/可见性”数据形态；本仓 `MappedFile::face_colour_of`/`face_visibility(source, occurrence)` 用 `BodySource.faces` 返回内核 FaceId 顺序的布尔/颜色 |
| **popkern** | 无祖先定义色 | 无面级样式模型 | 只读普通 styled item product 颜色 | 说明面级与间接上下文需由装配/STEP 适配层补齐 |

**行业收敛与关键观察**:

1. **默认色优先级明确为兜底**: OCCT 的传播是填充缺失而非覆盖自有；结合既有 ADR 0017 的外层 occurrence 覆盖优先，本仓最终颜色优先级为：最外层祖先 occurrence metadata 颜色（显式实例覆盖） > 叶 occurrence metadata 颜色 > 叶 definition 颜色 > 最近祖先 subassembly definition 颜色（默认色兜底）。`visit_placed` 帧向上向下传递“最近祖先定义色”（当前 subassembly 定义有色则覆盖外层默认），`resolve_path` 同步计算，`effective_metadata_for` 仅在基础 metadata `colour == None` 时填入默认色，随后再被祖先 occurrence 色覆盖.
2. **面目标上下文不能丢弃也不能提升**: 旧 `face_item` 分支把面目标 `context_occurrence=None`，导致上下文面隐藏/颜色丢失；新解析对所有目标解析 `context_occurrence`，但按 `item_is_face` 分流：上下文面颜色进 `contextual_face_colours[occurrence][face]`，上下文面隐藏进 `contextual_hidden_faces[occurrence]`，绝不写 `item_colours[occurrence]`/`hidden_items[occurrence]` 去隐藏整个出现；普通面隐藏继续进 `hidden_items[face]`（同时覆盖普通层/样式）.
3. **面级可见性 API 绑定 STEP 源映射**: `MappedFile::face_visibility(&BodySource, occurrence)` 按 `BodySource.faces`（内核 FaceId 顺序的 STEP 源 id）返回每面可见性：普通 `hidden_items` 含该面即隐藏，或该 occurrence 的 `contextual_hidden_faces` 含该面即隐藏；无 STEP 源合成面继承 body item 可见性。`face_colour_of(face, occurrence)` 优先上下文面颜色，否则 fallback item 级颜色，供适配器/渲染直接按面消费，无需解析 `StyledItemRecord` 列表.
4. **间接 style 上下文展开**: `StyleContextData` 新增三类图：presentation representation -> items（保留基础/派生 `*presentation_representation` / `*presentation_area` / `draughting_model` 实体）、representation -> items 的反查 `item_representations`、`representation_map`/`mapped_item` 目标与 styled item target 映射；`occurrence_of` 除既有 NAUO/PDS/CDSR/relationship/rep 映射外，还解析 `mapped_item`/`representation_map`、styled item 目标、含该 item 的表示、`assembly.rep_links` 相连表示、presentation representation 的唯一 item 归属，以及容器实体上溯（深度上限 10）。对 presentation representation 的 items 只有全部可解析项指向同一 occurrence 才落到该 occurrence，避免把多零件演示视图误归属为单出现.
5. **INVISIBILITY 指向 presentation representation 要展开**: 解析 `INVISIBILITY` 后，对被引用 id 若是 presentation representation，则把其 items 加入隐藏集合（BFS 支持嵌套，带 visited 防环）；因此 representation 内列出的 styled item 变为不可见（其目标隐藏），列出的 layer assignment 变隐藏层。`CONTEXT_DEPENDENT_INVISIBILITY` 只取 `invisible_items` 参数，不再把 `presentation_context` 当目标误加入隐藏集合.

### 路线结论

`ocad-assembly`: `PlacedInstance` 增 `ancestor_definition_colour`，`visit_placed`/`resolve_path`/`effective_metadata_for` 实现“最近祖先定义默认色兜底，occurrence 覆盖优先”。`ocad-step`: `MetadataModel` 增 `contextual_hidden_faces`/`contextual_face_colours`，`MappedFile` 增 `face_colour_of`/`face_visibility`；`extract_metadata` 展开 presentation representation 隐藏项、上下文面样式分流；`StyleContextData` 增 representation/presentation/mapped/styled/container 图并在流式/完整路径共用；流式 `StructurePass` 保留 `presentation_representation`/`presentation_set` 样式关键字并收集紧凑 `face_items` 供 `item_is_face` 判定（避免流式丢弃面实体后把面当普通项）。详见 `docs/adr/0024-presentation-refinements.md` 与 `docs/tech-selection.md` §145.


## 35. E-05 紧致包围盒与缓存 (Tight Body Bounds & Cache, 2026-12-22)

**调研问题**: 现有 `ocad_topoalgo::body_bounds` 取保守界：圆弧/椭圆按整圆展开、样条用控制点凸包、面窗口未使用；`set_part_bounds_from_bodies` 每次从头计算。E-05 要求“二次曲线曲面解析解、其余数值优化”的紧致包围盒及缓存，参考实现如何组织最优盒算法与缓存？

**核对范围**: 本机 OCCT `GeomBndLib_Circle.cxx`（弧段端点 + 每坐标 `atan2` 驻点角度在参数范围内取极值）、`GeomBndLib_Ellipse.cxx`（同类参数化极值）、`GeomBndLib_BSplineCurve.cxx`/`GeomBndLib_SplineHelpers.pxx:404-500`（分段填盒 + 坐标数值优化，`CurveBoxOptimal`）、`GeomBndLib_OptimizationHelpers.pxx`、`BndLib_Add3dCurve.cxx`/`BndLib_AddSurface.cxx`（`AddOptimal` 入口）、`BRepBndLib` `AddOptimal`；`temp/face-window-survey/repos/cadrs/crates/cadrs_kernel/src/native/kernel.rs:1199-1310, 3831-3870`（`extent_along` 解析驻点 + NURBS Newton、面内极值、AABB 缓存）；`temp/face-window-survey/repos/solidcore/crates/solidcore-kernel/src/query/{brep.rs:199-285, edge.rs:203-360}`（可选 approx/容差扩张/locked 缓存）；`temp/face-window-survey/repos/brepkit/crates/operations/src/measure/bounding_box.rs:1-260`（按曲面类型分支、NURBS 正权控制点、变换后精确求交/控制盒）；本仓 `crates/ocad-topoalgo/src/bounds.rs`、`crates/ocad-assembly/src/assembly.rs`、ADR 0007.

| 参照 | 二次曲线/弧段 | 样条/自由曲面 | 面域/窗口 | 缓存 | 可借鉴 / 差异 |
|---|---|---|---|---|---|
| **OCCT** | `Circle`/`Ellipse` 解析端点 + 驻点角度；`BndLib_Add3dCurve::AddOptimal` 分派 | `CurveBoxOptimal` 采样 + `AdjustExtrT` 数值坐标优化；`GeomBndLib_BSplineSurface` 同类 | `AddOptimal` 接收面 UV 参数域；解析曲面按类型解析/优化 | 无内置 per-body 缓存，调用方/BRepBndLib 选项控制 | 采用其“解析弧段端点+驻点、样条数值坐标优化、面窗口参与求界”的 E-05 结构；差异：本仓不移植其 PSO/采样框架，使用确定性采样 + 坐标模式搜索，并明确区分保守 `body_bounds` 与紧致 `body_bounds_tight` |
| **cadrs** | 边解析驻点 | NURBS Newton 求极值 | 面内部法向/极值 | AABB 缓存 | 借鉴 per-body/part 缓存槽与样条极值精化；本仓把紧致结果缓存到 `PartData.tight_bounds` 并在 body 替换/清空时失效 |
| **SolidCore** | 顶点 + 边盒 + 面盒 | 可选 approx 降级 | 曲面盒 | locked 缓存可选 | 借鉴独立 tight/approx 计算入口与缓存失效；差异：本仓不默认按 tolerance 扩张，改用单独缓存 API 保持保守默认路径不变 |
| **brepkit** | 平面不扩展、球/环解析、柱/锥边采样、NURBS 控制点凸包 | 正权控制点凸包 | transformed 精确求交/控制盒 | 无 | 借鉴按曲面类型分支；差异：本仓不采样作为保守替代，紧致函数则对 spline/freeform 做数值精化并注释其非严格保守契约 |

**行业收敛与关键观察**:

1. **弧段解析必须检查参数区间与周期**: 整圆盒 `center ± hypot(a*x_k, b*y_k)` 对部分圆弧过松。新 `include_param_circle` 统一处理圆/椭圆/球/锥/柱窗口边界：包含端点；对每轴按 `A cos(t) + B sin(t)` 求相位 `atan2(B,A)` 与反相位，若在 `[t0,t1]` 内（范围 ≥ 2π 视作全覆盖）则纳入该点；驻点角度用 `rem_euclid(TAU)` 归一到区间起点.
2. **样条曲线按坐标一阶导变号求根**: `include_curve_tight` 对 `Curve3::Spline` 按结跨度采样（每跨度 `4*degree` 钳 8..32），端点/采样点纳入累计器，对每个坐标沿相邻采样检测导数变号并二分 64 次精化到极值参数；不变量是输出包含真实曲线的紧致近似极值而非控制点凸包.
3. **自由曲面采样 + 局部模式搜索**: 非解析面/球窗口外推采用 11×11 确定性 UV 采样定位每轴初值，再在候选网格单元内做带收缩步长的坐标模式搜索（24 轮），覆盖 spline/torus/revolution/offset 窗口；球/柱/锥窗口使用解析边界弧与临界方向（球 ±轴在 UV 窗口内的驻点），平面四角、拉伸为 basis 紧致曲线盒加 v 方向分量，避免对二次曲面做采样近似.
4. **保守与紧致契约分开**: 既有 `body_bounds` 继续作为严格保守界（保证不受采样误差影响，供 `set_part_bounds_from_bodies` 使用）；新增 `body_bounds_tight` 供 E-05 紧致查询/可选缓存路径；`Assembly::set_part_tight_bounds_from_bodies` 计算并写入 `PartData.tight_bounds`，`part_tight_bounds` 读取缓存，`set_part_bodies`/`clear_part_bodies` 清空缓存，避免陈旧盒.
5. **内存/性能取舍**: 紧致边/面极值缓存到 part 槽位后重复查询 O(1)；曲面数值细化对自由曲面可能较贵（~O(121+细化) 次求值/面），因此作为显式 API 而非默认保守路径；后续可把面窗口 UV 域从 pcurve/面域分类器传入以进一步收紧无窗口部分面.

### 路线结论

`ocad-topoalgo::bounds` 新增 `body_bounds_tight`: 弧段解析极值、样条曲线结跨度采样+导数二分、球/柱/锥窗口解析边界弧与临界方向、平面/拉伸紧致分量、自由曲面确定性采样+模式搜索；`ocad-topoalgo` 导出 `body_bounds_tight`。`ocad-assembly` 增 `PartData.tight_bounds`、`part_tight_bounds` 与 `set_part_tight_bounds_from_bodies`（body 替换/清空失效）。详见 `docs/adr/0025-tight-body-bounds.md` 与 `docs/tech-selection.md` §146.


## 36. 自由曲面求交与截面线路线增补调研 (2026-12-24)

**调研问题**: 本仓 bsection/R9/K4/G7/E4 的自由曲面求交（torus × NURBS/Bézier、NURBS × NURBS）在初始网格漏种、面域边界曲线、近接触与周期面分类上反复出现缺口。除了继续以 OCCT `IntPatch`/`IntPolyh`/`IntWalk` 为几何引擎权威参考外，新增 8 个 Rust/OCC 参考项目（名录 #22–#28）分别如何处理自由曲面求交、种子搜索、曲面分类与结果共享边？哪些做法已被行业验证、可作为本仓选型或偏离依据？

**核对范围**: `temp/section-survey/data/repos/` 下 8 个新参考项目（`arris`、`3dcraft`、`cadio`、`anvilcad`、`nacre`、`roshara`、`cadcore`、`vcad`）的求交/布尔/曲面源码与设计文档；既有已核查参考（cadrs、brepkit、geop、springrep、SolidCore、Workpiece）；本机 OCCT 只读源码（`IntTools_FaceFace.cxx`、`IntPatch_Intersection.cxx`、`IntPatch_PrmPrmIntersection.cxx`、`IntPolyh_*`、`BRepClass_FClassifier`）。

| 参照 | 种子发现 | 追踪/求交策略 | 边界/面域处理 | 特殊几何 | 可借鉴 / 差异 |
|---|---|---|---|---|---|
| **OCCT** | `IntPolyh` 采样网格 + 偏置三角网格（`PerformAdv` 四组 ±1.5×deflection 位移） | `IntWalk_PWalking` 4D 参数域预测-校正，`IntPatch_PrmPrmIntersection` 对 torus/cone 等走 ParamParam；近切触有专门切点停止 | `IntTools_FaceFace` 仅用面 UV 矩形域，结果边界由 `BOPAlgo_PaveFiller_6` 的 `IsExistingPaveBlock` 复用已有边/公共块 | 解析-解析走 `IntAna_QuadQuadGeo`；`BRepClass_FClassifier` 周期面 2D 用精确射线 + `OtherSegment` 探测改向 | 本仓几何引擎权威基线；本轮已将 torus×spline 路由、`ComputePasInit` 分辨率、偏置网格高级种子与周期性边界分类按此对齐 |
| **arris** | `docs/adr/0061-nurbs-section-is-traced-in-the-nurbs-surfaces-parameters.md`：在 NURBS 参数域直接追踪；`docs/adr/0019-torus-sections-are-traced-in-the-torus-parameter-plane.md`：torus 截面在 torus 参数平面追踪 | Bernstein/Krawczyk 认证的 NURBS 截面种子 + 转折点分割；参数平面 predictor-corrector | 显式处理面图表边界与已有直线截面的复用（`adr/0118`） | 顶点切触通过截面曲线解决（`adr/0016`）；布尔采用 general fuse over coedges | 印证“参数域追踪 + 认证种子 + 切触/复用已有边界”的路线；本仓无 Krawczyk 证书但沿用 OCCT 偏置网格种子与已有 pave block 复用，后续可评估认证种子增强 |
| **3dcraft** | `crates/geom/src/intersect/march.rs`：四叉/Lipschitz 导数界定位候选 + 临界点 Hessian 分类；`docs/design/surfacing.md` | 网格/细分种子 + 预测-校正追踪，转折/临界点显式分类 | 文档 `docs/design/sections-and-levels.md` 描述截面与层级 | — | 与 OCCT `IntPolyh` 网格种子 + 偏置网格思路一致，Hessian 临界点分类可作为切触种子补充参考 |
| **cadio** | `crates/cadio-kernel/src/nurbs_intersect.rs`、`intersect.rs`：网格细分种子 + Newton 追踪 | 纯 Rust NURBS 求交与测试 `tests/nurbs_intersect.rs`；布尔在 `boolean.rs`/`solid_boolean.rs` | 面域裁剪与结果合并走布尔层 | — | 印证 Rust 内核普遍采用“网格/细分种子 + predictor-corrector + 容差裁剪”；其实现深度低于 OCCT，仅作路线旁证 |
| **anvilcad** | `crates/anvil-brep/src/intersect.rs`：基础解析/NURBS 求交 | `boolean.rs` 组合布尔 | `docs/re/measure-and-section.md` 记录截面/测量行为 | — | 早期实现，未提供超出 OCCT 的新机制 |
| **nacre** | `crates/nacre-geom/src/intersect.rs`：以精确定义/有理数驱动的拓扑判定为特色，几何求交非主攻 | `crates/nacre-ops/src/boolean.rs` | 具名失败拒绝、全局容差模型（无统一容差） | 精确算术 | 与本仓混合容差/OCCT 容差传递路线不同；作为“失败具名与容差纪律”参考，不采用其精确代数路线 |
| **cadcore** | `crates/cadcore-geom/src/intersect.rs`：解析几何（平面/柱/球/环）为主 | `crates/cadcore-ops/src/boolean.rs` | 解析曲面专用分支 | — | 仅验证解析分支常规做法，无可用于高阶自由曲面的机制 |
| **vcad** | `crates/vcad-kernel-booleans/src/ssi.rs`：曲面求交；`classify.rs`：面分类；`trim.rs`/`split.rs`：裁剪/切分 | 网格/细分求交 + 分类裁剪 | 分类器独立模块 | — | 与 cadio 同型，说明“SSI + classify + trim”分层划分；本仓对应 `ocad-geomalgo`/`ocad-topoalgo`/`ocad-modeling` |
| **Roshera-CAD** | 快照中主要以 `src/` 文档与操作层为主，未见独立 SSI 内核实现 | 每次操作返回合法性证书 | — | — | 其“操作返回合法性证书/具名拒绝”可作为后续内核错误模型参考，本轮未采入几何路径 |
| **既有参考** (cadrs/geop/springrep/brepkit/SolidCore/Workpiece) | cadrs 法锥 Sederberg–Meyers 环路判定；geop 转折点 `(n_a×n_b)·d=0` 判据；springrep/brepkit/Workpiece 网格细分种子 + predictor-corrector；SolidCore `ssi` patches | 见本文件既有章节 §4/§18 等 | 多数以网格/面域矩形裁剪为主，缺少 OCCT 的完整 pave block/公共块复用 | — | 与新增 8 项结论一致：种子搜索与追踪是共性，边界/退化处理决定工程鲁棒性 |

**行业收敛与关键观察**:

1. **参数域追踪 + 网格种子是主流**: 除 nacre 精确代数路线外，OCCT、arris、3dcraft、cadio、vcad 均把自由曲面求交落在“先在参数域找种子，再 predictor-corrector 追踪”。种子质量（偏置网格、四叉/Lipschitz 界、临界点判定）决定近边界/切触分支是否漏掉；本轮 R9 正是 OCCT `IntPolyh` 的偏置三角网格高级种子补齐了 4 个漏掉的近边界面面对。
2. **边界与共享边不能只靠“跳过”**: OCCT 在面面对阶段不按贴近边界丢曲线，而是在 `BOPAlgo_PaveFiller` 用 `IsExistingPaveBlock` 复用已有边并通过 `UpdateExistingPaveBlocks` 附着到公共块；本仓移除 `curve_on_face_boundary` 跳过逻辑后，R9 自动得到参考的共享边界段长度。arris 也专门记录“已有截面/边界复用”决策（`adr/0118`）。
3. **周期面分类需要精确回退**: OCCT `BRepClass_FClassifier`/`TopClass_FaceClassifier` 在分类不确定时通过 `BRepClass_FaceExplorer::OtherSegment` 从边界探测点另取射线重试；本仓原先用角度卷绕回退，现补为参考式射线探测与精确多边形交点奇偶（`SweptFaceDomain::ray_parity`/`exact_periodic_inside`），并保留角度卷绕作为最后兜底。
4. **低层工具先对齐收益最大**: 本轮先对齐 OCCT 曲面/曲线 resolution（`GeomAdaptor_Surface::U/VResolution`、`BSplSLib::Resolution`）、`IntWalk_PWalking::ComputePasInit` 步长分辨率与有限窗口工作盒大小，直接消除了 K4/G7/E4 以及 M3 长度类失真；这说明自由曲面失败常源于低层尺度/容差工具而非追踪主循环。
5. **参考近似噪声不追**: M3 的 `Tolerance Reached` 是参考 `GeomInt_WLApprox`（degree 8/103 poles 同时近似 3D 与 pcurve）造成的 2.83e-7 近似残差；本仓曲线相对载体曲面的诚实 3D 残差约 3.86e-11（`-2d` pcurve 用 513 采样精确投影另行生成）。按 §44 先例不复制参考近似噪声，记录为参考噪声钉。

### 路线结论

继续以 OCCT 几何引擎（`IntPatch`/`IntTools_FaceFace`/`IntPolyh`/`IntWalk`）为引擎层权威参考，新增 8 个开源项目作为路线旁证而非实现来源；本轮落地低层 resolution/步长对齐、torus×spline 参数化分派、偏置网格近接触种子、边界曲线保留与已有 pave block 复用、周期面边界与射线分类回退，并记录 M3 参考近似噪声差异。后续可评估 arris 的认证种子与 3dcraft 的 Lipschitz/Hessian 临界点种子作为切触鲁棒性增强。
