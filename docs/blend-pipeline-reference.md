# 圆角与倒角:参考内核流程全景与统一流程规格

> 状态:草案 v1(2026-12-23)。目的:在改动 ocad 的 blend 实现之前,先把参考开源内核的
> 圆角/倒角流程读全、归纳成统一流程规格(每阶段的输入/输出/工具/算法/失败语义),
> 作为后续实现的对照基准。规则:每条结论附文件:行号;仓库快照位于
> `temp/face-window-survey/repos/`,OCCT 源码位于 `/Users/alex/works/OCCT`。

## 0. 项目清单与结论一览

| # | 项目 | 语言 | blend 实现 | 一句话结论 |
|---|---|---|---|---|
| 1 | OCCT 8.0.2 | C++ | ChFi3d/ChFiKPart/BlendFunc/BOP(权威) | spine→stripe→曲面构造→逐顶点角点→TopoDS 原地融合;无重建层 |
| 2 | rocct | Rust | OCCT 1:1 移植(chfi3d/chfi_kpart/brep_fillet_api) | 与 OCCT 同构;3D `chamf` DRAW 命令未移植(ocad-draw 领先) |
| 3 | brepkit | Rust | chamfer_builder(2021 行)+ analytic + trimmer + fillet_builder | stripe/trim-reassembly + 快照重试;空腔边直接拒绝 |
| 4 | springrep | Rust | blend.rs + blend/{rim,prism,corner,ridge,flat_corner,mixed,over_rounds,…} | outright 处理器 + 链策略级联 + 顶点角点分派;sewn/tools 双装配;check 不过即 None |
| 5 | popkern | Rust | popkern-blend(~250 文件) | 校验→分析→逐边条带→事务 all-or-nothing→按顶点分组的角点梯子;served-body gate |
| 6 | Workpiece | Rust | lib/shape/{blend,roll,local,thick}(~17k 行) | 逐边工具体→局部手术(trim 到轨道)→凹凸少数派先做的两阶段→validate |
| 7 | solidcore | Rust | solidcore-blend(24.2 万行)+ kernel/ops | 预检拒算阶梯(FitSize)+ 认证截面(Krawczyk)+ 定义曲面 + 中间体布尔合并;材料侧 region 判空腔;事务回滚含 panic |
| 8 | cadrs | Rust | cadrs_kernel/src/native/face_fillet.rs(178 行) | **面对**滚球圆角(两对面无需共棱,虚棱滚动),仅平面对,扫掠成刀具体布尔切除 |
| 9 | fornjot | Rust | 无 | 无 fillet/chamfer 实现(全仓 grep 零命中) |
| 10 | rcad-document / rcad-core | Rust | 特征层(FilletFeature/ChamferFeature)+ fillet_facade | 无自有几何算法;OCCT/solidcore 双后端挂接;多边 payload + 逐边参数契约 |
| 11 | rcad-engine | Rust | 无 | 传输边界,无几何 |

---

## 1. 各参考内核流程

### 1.1 OCCT(权威)

入口 `ChFi3d_Builder::Compute`(`src/ModelingAlgorithms/TKFillet/ChFi3d/ChFi3d_Builder.cxx:178`):

1. **Spine(相切链)构造**:从选中边沿相切连续扩展成 contour;每条 contour 一个 Spine,
   状态机标记断点/自由边界(`ChFiDS_Spine`,First/LastStatus)。
2. **凸凹与截面侧编码**:`ChFi3d::DefineConnectType`/`ConcaveSide`
   (`ChFi3d/ChFi3d.cxx:40-156, 302-533`)——棱切向与两面法向均做 orientation 修正后,
   `tE·(n1×n2)` 符号定凸凹;编码为 Choix 1..8(4 种两侧几何排布 × 2 个行进方向)。
3. **逐 Stripe 曲面构造**:`PerformSetOfSurf`(cxx:96 起):
   - 解析特例先走 KPart:`ChFiKPart_ComputeData` 按 (面1 类型, 面2 类型) 分派
     (PlnPln/PlnCyl/PlnSph/…),孔/凹情形由面 orientation 翻转自动落侧
     (`ChFiKPart_ComputeData_ChPlnCyl.cxx:100-166`:圆棱与**直棱**两个重载);
   - 一般情形走数值滚动球:`BlendFunc_ConstRad`/`Chamfer`/`ChAsym`
     (`BlendFunc/BlendFunc_ConstRad.cxx:86-118`:Choix → 带符号偏移半径 ray1/ray2),
     沿 spine 导引线逐参数解截面(牛顿法),拟合成 BlendMLS 条带曲面;
4. **逐顶点角点**:`PerformFilletOnVertex`(cxx:124 起)——同一顶点上多条 Stripe 的
   端部互相求交,生成球面片/角点面;
5. **原地融合**:`myCoup->MergeSolid(curshape, TopAbs_IN)`(cxx:477)——全部新面/裁剪
   通过 TopOpeBRepDS 记录后一次性布尔融合回原 TopoDS;**无重建层**(体对象不变)。

输入/输出(阶段级):选中边+参数 → Spine 列表;Spine+半径/距离 → Stripe(条带曲面 +
两接触曲线 + SurfData 朝向);Stripes+顶点 → 角点面;全部 → 融合后的同一 TopoDS。
失败语义:IsDone=false → 报错,原形不变(事务性)。

### 1.2 rocct(OCCT 1:1 Rust 移植)

`rocct/libs/rocct-algo/src/fillet/` 全套(brep_fillet_api/chfi3d/chfi_ds/chfi_kpart/
blend_func),`BRepFilletAPIMakeFillet`(brep_fillet_api.rs:27)内部即 ChFi3d_ChBuilder。
结论:流程与 §1.1 同构,可作 OCCT 语义的 Rust 对照读物;rocct-draw 的 3D `chamf`
命令未移植(rocct-draw/src/registry.rs:648-659 只有 blend/fillet2d/chamfer2d)。

### 1.3 brepkit

`crates/blend/src/chamfer_builder.rs`(2021 行)+ `analytic.rs` + `trimmer.rs`:

1. **入口 gate**:空腔边直接拒绝(chamfer_builder.rs:239-256,内壳成员判定);
2. **Stripe 计算**:`plane_plane_chamfer`(analytic.rs:606-700)——接触线 =
   spine 端点 ± into-face·d(into-face = 面法向 × 环内沿边方向,凸凹无关,
   into_face_from_edge builder_utils.rs:1525-1563);倒角面 = 过两接触线的平面;
   平面-圆柱:`plane_cylinder_chamfer`(analytic.rs:1413 起),凹凸由面 `reversed`
   flag 判定,`signed_offset = ±1`;
3. **相邻面裁剪**:`trim_face`/`trim_along`(chamfer_builder.rs:346-356)——
   `TrimKeep::AwayFrom(spine_point)`,局部 2D 平面分割 + 弦选边(chord keep away) +
   共享边传播 `propagate_split`;
4. **倒角面插入 + 端面封角**:`chamfer_face_of` + `close_chamfer_ends`
   (chamfer_builder.rs:760-790, 1210-1215,凹边"加"端角三角形);
5. **快照/重试**:多轮 snapshot-retry 阶梯,任一轮失败回滚重试;
   输出 solid 重建(reversed 语义同我们)。

输入/输出:请求边+参数 → Stripe(接触线对 + 倒角面) → 裁剪后的两面 + 新面 →
重组 solid;失败 → 快照回滚。

### 1.4 springrep

`src/blend.rs` 入口 `fillet_edges`(:216)→ `blend_edges`(:250)→ `blend_with`
(:1069)→ `blend_selected`(:1091)→ `blend_picked`(:1199)→ `blend_settled`(:1277):

1. **拾取与链**:选边按顶点连通并查集分组(:1384-1403);相切链延伸
   `follow`/`run_from`(:3153-3396,转角 ≤5° 且凸凹一致);
2. **outright 处理器**(仅 fillet,:1355-1379):`prism::top_loop`(凸缘整体重建)→
   `rim::rims`(孔缘整体重建,rim.rs:59-413:gate 清单 + 帧从面法向派生
   `frame_at`:x=rim.x, y=n×rim.x, z=n,替换 coedge 方向为常量,rim.rs:218-232/330);
3. **链级策略级联**(:1384-1603):`over_rounds` → `rolled_cross` → `rolling::swept`
   → `rolled_into` → `rolled_mixed`,每级 `Err(Unsupported)` 传给下一级并保留首因
   (:1499-1535);
4. **顶点角点分派**(:1694-2018):按共享顶点分 [1]/[2]/[3+] 组,分派
   corner/ridge/flat_corner/mitre/saddle 等 handler;
5. **装配双路**:sewn(面缝合成体,sew.rs:863-882 壳携带+新面按归属)或
   boolean tools(`by_tools` :2745-2842,凸边 cut/凹边 add);
6. **校验**:`check::check(&out)` 非空即 None(rim.rs:407-409);`remains` 断言
   被选边无残留(:1265-1271);凹先凸后两段式(:1158-1171)+ 结果重拾取(:1596-1601)。

### 1.5 popkern

`crates/popkern-blend/`:

1. **校验**:validate.rs:36-65(参数)、:246-298(角点分辨率)、pinch/seam 门
   (neighbourhood.rs:262, analysis/mod.rs:104-109);
2. **分析**:凸凹 = `d1·n2 + d2·n1` 符号、7 采样(convexity.rs:45-58, 257);
   **壳符号散度定理实测**(`shell_outward_sign`,analysis/mod.rs:283-327);
   into-face 方向由 half-edge pcurve 内侧规则 + UV trim witness(convexity.rs:100-118);
3. **逐边条带**:4×4 牛顿接触求解沿 spine(contact_solver.rs),变半径支持
   (Constant/Variable/ByPoints,types.rs);
4. **事务 all-or-nothing**(fillet_pipeline.rs:196-202)+ 重叠干涉处理
   (interference_seam.rs);
5. **角点按顶点分组**:vertex_classifier 五分类(vertex_classifier.rs:31-66),
   球/Gregory/apex 梯子;chamfer 凹角先 fill(lib_chamfer.rs:86, 113-121);
6. **served-body gate** 事务校验;失败返回原体 + partial_failure;
   PK-250 自相交检测失败后带排除集重试 + keep-better 评分(fillet_serving_retry.rs)。

### 1.6 Workpiece

`lib/shape/src/{blend.rs, roll.rs, local.rs}`:

1. **解析与 gate**:sharp(两面、非平滑)→ 非 seam → 宽度门(blend.rs:505-526,
   1697-1704, 2122-2127);
2. **链扩展**:切向阈值 1e-6 的 chain()(blend.rs:1037-1092);
3. **逐边工具体**:滚动球截面沿边扫掠成 Solid(roll.rs:3654 `tool()`——
   凸边"从体上取走"、凹边"加进体");
4. **局部手术**:local.rs 的 `blended_as`(local.rs:4140+)——两侧面裁到轨道、
   blend 面就地铺入(工具仅作几何供体,布尔不整体执行);失败按阶梯重试
   (local.rs:3912-4134:端部收截面 → 做过头再裁 → 拉直 → 跨弯 seam → 逐角点选法);
5. **两阶段**:先整批,失败按凹凸少数派先做(blend.rs:1094-1138);
   `all_the_edges_of_a_hole_are_rounded_at_once`(:3752:棱先缘后);
6. **validate 后整块替换**(local.rs:8554-8559,blend.rs:574-579)。

### 1.7 solidcore(solidcore-blend 24.2 万行 + solidcore-kernel + solidcore-ops)

三层架构:kernel 层(截面生成器/证书/精确定义)、port 层(SmFilletExecutive/Solver/
Intersector/Corner 移植)、ops 层(用户特性编排)。设计文档 docs/generic-blend.md(1317 行)。

1. **入口与事务**:api.rs:203/231/298/358/463/491(fillet_edges/per_edge/variable/
   circular/chamfer 等);全部包在 `failing_as_a_whole` = `keeping_blend_face_log` +
   `Brep::with_rollback`(kernel topology.rs:1549,**panic 也回滚**)+
   `keeping_a_solid_closed`(closed 输入必须 closed 输出,api.rs:128-149);
2. **主流程**(api.rs:255 → session/finish.rs:972 `do_fillet`):校验 → FilletSession
   → 参数化(每边一个 SolverObject:ConstantRadius/Variable/ConstantDistance/
   SurfaceSurface,session.rs:2853-2865)→ `create_corners`(全部受影响顶点,
   session.rs:2764)→ **拒算阶梯**(p3.rs:5502-5526,迹线前八连拒:滚球正则性/
   offset 塌缩/球过端/切断零件/穿透空腔壁/多边形整吃/rails 低于分辨率…)→
   `calculate_solver_geometry`(迹线+rails)→ 三类 refuse(face 放不下/面被整吃/
   band 重叠)→ `trim/classify_solver_rails` → `build_fillet_faces`(每 geom 一面)
   → `stitch_fillet_faces`(中间 fillet B-rep)→ `shrink_fillet_faces` →
   `merge_fillet_in_place`(insert 交集拓扑 → 布尔 intersector 原地合并 →
   选择/删除/合并原面)→ law 角分裂/扇顶合并 → `stitch_and_orient` → closed 校验;
3. **求解与证书**:迹线 = 两 offset 曲面交线步进(FilletIntersector + LocalSolveNd
   牛顿,30 次上限,geom/local_solve_nd.rs:303);新构造 station 系统
   (fillet_section/station.rs)+ **Krawczyk 算子区间证书**
   (fillet_section/certificate.rs,krawczyk.rs:97)证明 Hermite 跨度离真解的界;
4. **曲面形态**:精确定义曲面 `ProceduralBlend`(存定义:两面/半径律/leader,
   附认证网 B(ε);求交与检查在定义上解,procedural_blend.rs)+ 精确类分类
   (fillet_exact/class.rs:QuadricKind 七类,rational.rs 有理二次 spine)+
   Gⁿ 截面族(n=0 弦=chamfer,n=1 有理圆,G²⁻⁴ Hartmann);
5. **角点事件分类**(blend_corner.rs):Turn(Mitre/Swept)/Join/Ball(四次球面
   立体投影 patch)/Chamfer/Roll-over(凸先凹后)/Setback(最小弯曲能量 +
   **认证凸** n 边内域,qp.rs/certify.rs);
6. **朝向不变式**:solver 存 `edgeuse_orientations ±1`(p1.rs:439-462,面法线按
   faceuse 翻转后与对侧 binormal 点积定号,相切即拒绝);offset 距离乘 orientation
   (#15906);材料侧从 **region 非 void 的第一个 loop use** 读
   (rails_fit.rs:256-275 `material_use`)→ **空腔壁的边可 blend**,凸性按材料侧;
   band 穿透空腔壁在拒算阶梯拒绝(p3.rs:4845-4890,BreaksThrough);
7. **多边组织**:相切链分组(blend_refusal.rs:92/141)+ 全顶点一次 create_corners
   + rails 在相交点先互相分割(touching_rails.rs)+ ops 层 overflow-first 编排
   (先 classify 探溢出者,溢出先行,耦合边不动点传播,末次单 pass 全量,ops:2186)+
   kernel 计划的多 pass(separated/crossing/mixed_saddle,ops:1845/1917/2024);
8. **失败协议**:拒算带 `FitSize`(从几何算出的最大可行尺寸建议,fit_size.rs);
   ops 层"一次拒绝最多再试一档,never a search"(ops:3005-3009);setback 二分
   自动放大至 2×;tight-corner 失败降级回滚球正则拒算(p3.rs:5565-5579);
   记录重建时 `ProceduralBlend::recertify`(网超 ε 即拒并指名面)。

### 1.8 cadrs

`cadrs_kernel/src/native/face_fillet.rs`(178 行):**面对**滚球圆角——两对面
(不要求共棱)都为平面时,虚棱 = 两平面交线,截面 = 距角点 `r·cot(θ/2)` 的两接触点
+ 圆弧(section_loop),沿虚棱扫掠出**刀具体**,布尔切除("Swept along that line
past the body's extent it is the tool the body loses",face_fillet.rs:1-24)。
仅支持平面对;非平面/平行/同面即 invalid/Unsupported。

### 1.9 fornjot

无 fillet/chamfer 实现(全仓 grep 零命中)。

### 1.10 rcad 线

- `rcad-document`:FilletFeature/ChamferFeature(feature.rs:1466-1517)——
  多边 payload(`edges: Vec<FeatureRef>` + 逐边 radius/双侧距离)+ occurrence lowering
  校验(object.rs:4559-4597 共享 located instance 拒绝)+ 执行层
  (object.rs:7568-7900:persist-name 通道、catch_unwind 把内核异常变特征级失败、
  "consumed but empty = DressupEmptyResult, never a silent empty Ok");
- `rcad-core`:OCCT/solidcore 双后端 Body;`solidcore_tangent_edges` 相切链生长
  (lib.rs:4653);
- `rcad-engine`:纯传输边界,无几何。

### 1.11 ocad 现状(对照基准)

dispatch-of-handlers:rim/sector/角点/平面引擎/布尔刀具路径;自研后处理
(reorder/stabilize/normalize)已从 chamfer 路径删除(全组零回归);已知缺陷:
rim 重建有效法向翻转(NORMAL-FLIP 实证)、多边一次性认领缺口(24 例)、
平面-圆柱母线边无解析对。详见 temp/void-rim-probes/HANDOFF-stage2-straight-edges.md。

---

## 2. 统一流程规格(定稿)

五个有完整实现的内核(OCCT/springrep/popkern/Workpiece/brepkit)的阶段结构收敛为
以下八段。每段给出:输入 / 输出 / 工具与算法 / 参考出处 / 失败语义。

### S1 参数校验

- 输入:选中边(或面)+ 每边参数(半径 / 双距离 / 距离+角度)。
- 输出:合法化参数集;非法即整体拒绝。
- 工具:纯谓词检查;popkern 另做角点分辨率门(半径 < 容差的多棱共点拒绝)与
  pinch/seam 门;OCCT 的 `Contour(E)==0` 去重在此层。
- 出处:popkern validate.rs:36-65/246-298;OCCT BRepTest_ChamferCommands.cxx:226/238/251。
- 失败语义:InvalidInput(用户错误,非内核缺陷)。

### S2 选择集解析与相切链扩展

- 输入:原始 picks(边名/面名/编号)+ S1 输出。
- 输出:棱边集,已沿相切连续扩展成链/组;组间按顶点连通归并。
- 工具:相切判据(转角阈值:springrep 5°、Workpiece 1e-6、popkern G1) +
  并查集/分组;OCCT 在 Spine 内做同等工作(FirstStatus/LastStatus 断点状态)。
- 出处:springrep blend.rs:3153-3396;Workpiece blend.rs:1037-1092;
  popkern analysis/chains.rs:20。
- 失败语义:个别边解析失败 → 漏选报错(Workpiece blend.rs:685-687)。

### S3 凸凹分类与逐边分析

- 输入:棱边集 + 体拓扑。
- 输出:每棱 {凸/凹/相切/不定} + 两面定向法向 + into-face 方向 + 截面侧编码。
- 工具:四家同构公式(tE·(n1×n2) / outward×t·outward / d1·n2+d2·n1 / outs·into);
  **壳符号用散度定理实测**(popkern analysis/mod.rs:283-327);into-face 用
  环左手法则(brepkit into_face_from_edge)。
- 出处:§1 各家的分析层。
- 失败语义:不定 → Mixed(球放 void 侧,PK-091/099 警示"焊珠"镜像解);
  分类失败 → 该边交给下一级或拒绝。

### S4 逐棱混合面构造

- 输入:单棱 + 两面 + 参数 + 凸凹/截面侧。
- 输出:混合面(band)+ 两条接触曲线 + (pcurve/轨道参数)。
- 工具:**解析特例先走**(OCCT ChFiKPart PlnPln/PlnCyl[圆棱+直棱]/PlnSph;
  brepkit analytic.rs;springrep outright),一般情形走数值滚动球
  (牛顿接触求解沿 spine:OCCT BlendFunc、popkern contact_solver、
  Workpiece roll.rs)。
- 出处:§1.1 第 3 步、§1.3 第 2 步、§1.4 第 3 步、§1.5 第 3 步、§1.6 第 3 步。
- 失败语义:特例不匹配 → 落数值;数值不收敛 → 该棱 Unsupported(保留首因,
  springrep:1499-1535)。

### S5 相邻面裁剪

- 输入:两面 + 接触曲线 + 体。
- 输出:裁剪后的两面(环替换/分裂)。
- 工具:brepkit 局部 2D 分割 + TrimKeep::AwayFrom(spine)选边;Workpiece 裁到轨道;
  OCCT 在 BOP 融合内隐式完成。
- 出处:§1.3 第 3 步、§1.6 第 4 步。
- 失败语义:接触线跨内环/裁剪分裂失败 → TrimFailure → 下一级。

### S6 角点闭合

- 输入:同一顶点上的多条已完成 Stripe/条带。
- 输出:角点面(球面片/平面切角/mitre)。
- 工具:按共点棱数与几何分派(球面片:三边正交凸角;Gregory:popkern;
  mitre/平面封角:springrep flat_corner/brepkit close_chamfer_ends)。
- 出处:§1.1 第 4 步、§1.4 第 4 步、§1.5 第 5 步、§1.6 第 5 步。
- 失败语义:角点构造失败 → 该顶点单独选法重试(Workpiece local.rs 阶梯)。

### S7 组装

- 输入:全部新面 + 裁剪后的面。
- 输出:结果体。三种参考架构:
  (a) **原地拓扑手术**(OCCT TopOpeBRepDS + MergeSolid;事务性,原形不变);
  (b) **重建/缝合**(springrep:全顶/边/面复制 + 新面追加 + check;
      brepkit:快照重组装);
  (c) **布尔工具**(springrep by_tools;cadrs;Workpiece 的工具只作几何供体,
      实际仍走局部手术);
  (d) **中间体 + 布尔合并**(solidcore:先把全部 blend 面缝合成独立的
      fillet B-rep,再用布尔 intersector 对 target 原地合并并删除原面)——
      与 ocad 的楔形工具体路线同族,是大内核背书的形态。
- 出处:§1 各家装配层。
- 失败语义:组装失败 → 快照回滚(brepkit)/返回原体(popkern)。

### S8 校验与回退

- 输入:结果体 + 原体 + 被选边。
- 输出:接受 / 回退(decline 或报错)。
- 工具:形状有效性(springrep check::check;popkern served-body gate;
  Workpiece scratch.validate);**残留被选边断言**(springrep remains,
  blend.rs:1265-1271);重试阶梯(brepkit 多轮快照;Workpiece local 阶梯;
  popkern PK-250 排除集重试 + keep-better 评分);分阶段重拾取
  (springrep/Workpiece 凹凸少数派先做 + 结果上重拾取)。
- 出处:§1 各家校验层。
- 失败语义:全部阶梯失败 → 整体失败(保留首因);**绝不静默返回损坏体**。
- solidcore 补强(six 家中唯一做到的):**拒算阶梯前置于建造**——迹线前八连拒 +
  三类建造后拒算,每次拒绝携带 `FitSize`(几何算出的最大可行尺寸)供重试;
  "一次拒绝最多再试一档,never a search";事务回滚连 panic 也还原;
  记录重建时 recertify(认证网超 ε 即拒)。

### S0(前置架构不变式,五家一致,我们违反的那条)

**重建产物必须是完备自洽的体,或在校验失败时整体放弃。**
- springrep:重建直接产出最终形态(无重排/稳定化/归一化层),check 不过即 None;
- OCCT:原地改形,不存在"重建后修正"阶段;
- popkern/Workpiece:built body 经 gate/validate 才放行;
- brepkit:快照重试,失败回滚。
- **任何"先产出、后修正存储表示"的阶段(我们的 reorder/stabilize/normalize)
  在五个参考中都不存在**;它们是我们 24 例失败 + 朝向翻转的温床
  (已从 chamfer 路径删除,全组零回归)。

---

## 3. ocad 差距清单(按 S 编号)

| 阶段 | 现状 | 差距动作 |
|---|---|---|
| S1 | chamfer.rs 参数解析 + seen_edges 去重(与 OCCT Contour guard 同构) | 基本对齐 |
| S2 | 无相切链扩展(dispatch 直呼) | 按 springrep CHAIN_ANGLE/Workpiece chain() 补链分组 |
| S3 | 各 handler 内自行推导(公式与四家同构) | 抽成统一分析层;壳符号建议按 popkern 实测 |
| S4 | rim/sector/角点等解析 handler + 平面楔形布尔;**缺** 平面-圆柱母线边解析对 | 补 ChPlnCyl 直棱边重载;数值滚动球长期缺位 |
| S5 | 楔形布尔隐式裁剪;rim 局部重建的环替换 | 对齐 springrep trim 的 keep-away-from-spine 显式语义 |
| S6 | 角点 handler(patch/trihedral) | 对齐 popkern 顶点五分类 |
| S7 | 楔形布尔 + 局部重建;自研后处理(重排/稳定化/归一化)已删 | 维持"重建产物即最终体"的参考形态 |
| S8 | validate_result_like;**缺** 输出朝向校验(sector 已加 springrep 式检查,其余 handler 未加)、残留被选边断言、重试阶梯 | 全 handler 加朝向保持检查(springrep check 模式);补 remains 断言;分阶段认领 |
| S8+ | 无拒算阶梯与 FitSize;void 边不可 blend | solidcore 两项值得整体引入:预检拒算携带几何建议尺寸;材料侧 region 判空腔(空腔壁边可 blend + 穿透拒算)——直接回答 void-rim 问题的参考形态 |
