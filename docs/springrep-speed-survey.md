# springrep 性能测评：相对 OCCT 为什么快

- 日期: 2026-12-26
- 对象: https://github.com/springcraft-ai/springrep（v2.6.1，MIT OR Apache-2.0，零依赖 safe Rust）
- 对照: OCCT 8.0.2（conda-forge `occt=8.0.2=novtk*`，经 `cadrum 0.9.3` 或 conformance C++ 适配器）
- 证据来源:
  1. `brep-conformance` 3.1.1 官方运行 `51198782783-1`（2026-12-23，Linux x86_64，24 核 c7i.metal-24xl，每适配器 `taskset` 单核）的完整 flat report JSON：
     - springrep 2.6.1: `springrep-93dabe8f1e7a779d.json`（报告页 `https://springcraft-ai.github.io/brep-conformance/reports/3.1.1/springrep/`）
     - opencascade 8.0.2: `opencascade-9b1af7bec55b0f7e.json`（报告页 `https://springcraft-ai.github.io/brep-conformance/reports/3.1.1/opencascade/`）
     - 本地副本 `temp/springrep-survey/data/`；复算脚本 `temp/springrep-survey/scripts/analyze_conformance.py`
  2. 本仓 `cadperf` 同机实测（2026-12-24，macOS/aarch64，3 轮中位数，18 个闭式用例）：`docs/perf-results/2026-12-24-macos-aarch64-ten-kernels.md`，其中单操作计时不含 prepare/verify。
  3. 源码快照：`temp/springrep-survey/data/springrep-main`（2.6.1）、`temp/springrep-survey/data/brep-conformance-main`（suite 3.1.1）、`temp/springrep-survey/data/brep-conformance-occt-main`、`temp/springrep-survey/data/brep-conformance-springrep-main`；OCCT 8.0.2 源码在 `~/works/OCCT`（commit `83f9abe`）。

## 0. 结论摘要

1. **springrep 确实快，但“快多少”强烈依赖测量口径。** 在双方都以 1e-7 通过的 3,554 个共同用例上：
   - 按报告原始 `time_ms` 求和：springrep 376.7 s，OCCT 7,186.6 s（**19.1×**）；中位用例 8.19 vs 51.47 ms（**6.3×**）；几何平均 7.76 vs 67.59 ms（**8.7×**）。
   - 但 OCCT 这 7,186.6 s 中 **6,111.0 s（85.0%）** 花在 `classify a ∩ b` 这一个“检查型”操作上（重新求交后对 4,096 个采样点做内外判定）；springrep 该项只占 37.8 s（占其总时间 10.0%，且快了 **162×**）。剔除它后总时间比变为 **3.17×**（338.9 s vs 1,075.6 s），几何平均 6.24 vs 41.66 ms（**6.7×**），中位 5.31 vs 45.63 ms（**8.6×**）。
2. **benchmark 计时把“建模调用”和“检查/测量”混在一起。** conformance 的每个 timed op 经 `got()` 附加了 `check + volume + area + centroid + inertia`（`suite/src/run.rs:505-517`）；协议 `measure()` 默认先调 `check()` 再调 `volume()/area()`（`protocol/cpp/include/brep_protocol/brep_protocol.h:616-636`），随后 `got()` 再调 `centroid()/inertia()`。OCCT 适配器每次都完整跑 `BRepCheck_Analyzer` + 4 次自适应 `BRepGProp`（3 次体、1 次面，容差 1e-9）；springrep 把结果校验记在 arena 的 `sound` 原子位、把面面积/体积/矩积分按面记忆化并在特征间共享。仅一个“测量圆柱操作数”的 `a` 项，OCCT 中位 5.76 ms，springrep 0.20 ms（**29×**）。
3. **纯建模调用的干净对比（cadperf，验证在计时区外）同样显示 springrep 快，但只集中在部分操作：**
   - 布尔：springrep 快 **3.1–42×**（箱切圆柱 0.31 vs 1.67 ms；球-球并/交/差 0.22–0.24 vs 8.6–9.8 ms）。
   - 圆角/倒角：快 **3.6–4.2×**（盒边圆角 0.154 vs 0.547 ms；倒角 0.126 vs 0.524 ms）。
   - STEP 读/写：快 **6.1–10.6×**（读圆柱 0.189 vs 1.144 ms；写盒 0.104 vs 1.107 ms）。
   - 基元构造：**springrep 反而慢 3.4–8.3×**（盒 0.055 vs 0.016 ms；圆环 0.027 vs 0.003 ms）。
4. **快的主因不是“Rust 比 C++ 快”，而是实现策略差异：**
   - **解析闭式优先**：springrep 的 sweep 直接生成 plane/cylinder/cone/sphere/torus（`sweep.rs`），SSI 对 plane×plane/cylinder/sphere/cone/torus、同轴回转面、平行/等径相交圆柱、部分环面有闭式解（`boolean/ssi.rs:1-8,1249-1343`），只有其余组合才 marching；OCCT 每个面都走 `BOPAlgo_PaveFiller`（VV/VE/EE/VF/EF/FF、MakeSplitEdges、MakeBlocks、MakePCurves）→ `IntTools_FaceFace` → `IntPatch_Intersection` 通用管线，再逐级构建所有拓扑层的 images/result、history，并做容差修正（`BOPAlgo_PaveFiller.cxx:234-356`、`BOPAlgo_Builder.cxx:310-475`）。
   - **分类器/测量/校验层的关键路径更短**：springrep `Rays` 预先为实体建 BVH seeds（解析面直接用面盒，否则 seed mesh），逐点用闭式 ray-surface 求根与奇偶判定（`rays.rs:147-168,361-392`、`csi.rs:1966-2070`）；OCCT `BRepClass3d_SClassifier::Perform` 每个采样点都重建 edge→face 祖先表（`BRepClass3d_SClassifier.cxx:234`），`SolidExplorer::OtherSegment` 每次从 `TopExp_Explorer` 扫面找种子（`BRepClass3d_SolidExplorer.cxx:493-565`），近切/复杂实体上退化为秒级/点。
   - **数据布局与缓存**：springrep 用 `Vec` arena + 类型化 id（`topo/mod.rs:129-150`），`FaceMemo` 在布尔穿透未裁剪面时共享（`topo/memo.rs:17-20`），Green 定理边界积分 + Gauss/求积规则（`measure.rs:1-10`）并记忆化（`measure.rs:288-305,673-681`），自定义乘移位 hash；布尔管线用包围盒过滤与 BVH 近邻裁剪（`boolean/mod.rs:1555-1590,1665-1690`）。
   - **圆角/倒角有“直接构造”快路径**：springrep 对棱柱顶环/孔口圆棱边用解析圆柱/环面直接构造（`blend.rs:2050-2055`；`blend/prism.rs:207`、`blend/rim.rs:59`），无需工具体布尔；OCCT `BRepFilletAPI_MakeFillet::Build → ChFi3d_Builder::Compute` 仍要跑 ExtentAnalyse、PerformSetOfSurf、角点/边过渡与 `BRepBlend_AppSurface` 拟合（`BRepFilletAPI_MakeFillet.cxx:371`、`ChFi3d_Builder.cxx:178`、`ChFi3d_Builder_6.cxx:395-560`）。
5. **必须同时看到的反面/边界：**
   - 在 conformance 中把 `classify` 去掉后，**fillets 总耗时几乎打平**（0.94×），**chamfers 总耗时 springrep 反而慢 2.56×**（少数样条/倒角链用例 1–2.6 s，OCCT 只要 20–60 ms）；`step` 总耗时 1.10×（springrep 略慢）。
   - **NIST 真实 STEP 文件**：32 个双方通过的 NIST 用例，springrep 总读取时间 36.2 s，OCCT 31.9 s（springrep **慢 13%**）；最慢单文件 springrep 9.14 s vs OCCT 2.63 s。springrep 的 STEP 速度优势只在生成的简单文件（101 个其他 `read_step` 用例总耗时 0.157×，中位 6.7× 快）。
   - **基元构造 springrep 慢 3.4–8.3×**：springrep 的 `extrude/revolve/primitive` 立即构造完整 pcurve 并跑 `check::check`（`sweep.rs:733-742,781`），OCCT `BRepPrimAPI_Make*` 轻量得多。
   - conformance 的通过集合不同：springrep 5217/5217（4,958 个 1e-7 + 259 个按约定拒绝）；OCCT 3,727/5,217（71.4%），另有 741 fail、18 timeout、8 crash、441 unsupported、170 refused、112 个更松档位。官网 leaderboard 的用时是**各内核自己通过 1e-7 的集合**（`results.ts:633-654`），不是共同集合；上文的共同集合统计才可比。
   - suite 由 springcraft 维护（springrep `maintainers: true`），用例以解析基元/闭式真值为主，天然贴近 springrep 的精确解析/拒绝边界设计；这不影响上述数据真实性，但决定了结论不能外推到 OCCT 的全部通用场景。

## 1. conformance 的计时实际测了什么

### 1.1 口径链路

在 `brep-conformance` 3.1.1 中，布尔/特征类用例的每个 op 通过 `ran(name, || ...)` 计时：

- `suite/src/run.rs:4703-4708`：`op = |k, name, o, x, y| k.boolean(o, x, y).map(|s| got(k, &s))`；
- `suite/src/run.rs:505-517`：`got()` 依次调用 `k.measure(s)`、`k.centroid(s)`、`k.inertia(s)`；
- `protocol/cpp/include/brep_protocol/brep_protocol.h:616-636`：默认 `measure()` 先调用 `check(s)`，再调用 `volume(s)`、`area(s)`；
- `suite/src/run.rs:5770-5778`：`time_ms` 是该用例所有 op 的 `ms` 之和，仅排除名字以 `through STEP` 结尾的往返 op（其时间单列为 `step_ms`，`run.rs:5689-5691`）；
- `suite/src/run.rs:5084-5111`：每个有相交体积估计的用例还会执行一个 timed op：
  ```rust
  let t = Instant::now();
  let classified = attempt(|| {
      let s = k.boolean(Op::Intersection, &a, &b)?;
      Ok(k.holds(&s, &pts))
  });
  ```
  其中 `pts` 来自 `sampled(bx, ...)`，`SAMPLES = 4096`（`run.rs:187,457-472`），即**重新做一次求交 + 对 4,096 个采样点做 `classify`**，并以 `"classify a ∩ b"` 记入 ops。

因此 `time_ms` 不是“一次建模调用耗时”，而是“多次建模/测量/校验/分类调用的总和”。每个 OCCT 适配器的 `measure` 分支实际执行：

- `adapter.cpp:385-393`：`mass(s)` → `BRepGProp::VolumeProperties(s, props, 1e-9, false)`（自适应）；
- `adapter.cpp:926-961`：`volume()`、`area()`（`SurfaceProperties(..., 1e-9)`）、`centroid()`、`inertia()` 各自调用 `mass(s)` 或面属性 —— 一个 `got()` 触发 **3 次自适应体属性 + 1 次自适应面属性 + 1 次 `BRepCheck_Analyzer`**；
- `adapter.cpp:1457-1482`：`classify()` 构造一次 `BRepClass3d_SolidClassifier`，再逐点 `Perform(p, 1e-7)`。

springrep 适配器侧（`brep-conformance-springrep/src/main.rs:405-413,427-436,636-650`）同样按协议调用 `Rays::new + side`、`measure::volume/area`、`measure::mass_properties`、`check::check`，但底层实现有记忆化与闭式路径（见第 3 节）。

### 1.2 共同通过集合上的重算（n = 3,554）

用 `temp/springrep-survey/scripts/analyze_conformance.py` 对两份 flat report 逐用例重算：

| 口径 | springrep | OCCT | 比值 S/O |
|---|---:|---:|---:|
| Σ `time_ms`（原口径） | 376.70 s | 7,186.56 s | **0.0524（19.1×）** |
| 中位 `time_ms` | 8.19 ms | 51.47 ms | 0.159（6.3×） |
| 几何平均 `time_ms` | 7.76 ms | 67.59 ms | 0.115（8.7×） |
| Σ `time_ms` 去掉 `classify a ∩ b` | 338.91 s | 1,075.60 s | **0.315（3.2×）** |
| 中位（去 classify） | 5.31 ms | 45.63 ms | 0.116（8.6×） |
| 几何平均（去 classify） | 6.24 ms | 41.66 ms | 0.150（6.7×） |
| `classify a ∩ b` 总和 / 占比 | 37.78 s (10.0%) | 6,110.94 s (85.0%) | 0.0062（162×） |

官网 leaderboard 当前显示（`leaderboard.json`）：springrep 4,958 个 1e-7 用例，geomean 10.98 ms / median 9.65 ms；OCCT 3,559 个 1e-7 用例，geomean 67.48 ms / median 51.33 ms。注意两者是**各自的通过集合**（`site/src/data/results.ts:633-654` 只筛 `result == "1e-7"`），且 OCCT 的 741 fail / 18 timeout 并不进入它的时间；共同集合重算更严格，仍然是 springrep 更快。

### 1.3 分操作（共同通过集合，已去掉 `classify`；毫秒）

| operation | n | S 中位 | O 中位 | S 总和 | O 总和 | 总和比 S/O |
|---|---:|---:|---:|---:|---:|---:|
| booleans | 1,338 | 8.30 | 96.69 | 116,377 | 476,297 | 0.244（4.1×） |
| parts | 40 | 10.67 | 32.65 | 20,480 | 278,131 | 0.074（13.6×） |
| constructions | 307 | 100.62 | 461.95 | 113,954 | 180,373 | 0.632（1.6×） |
| modify | 437 | 1.37 | 23.92 | 1,066 | 64,810 | 0.016（61×） |
| step | 153 | 0.64 | 5.95 | 36,416 | 33,253 | 1.095（springrep 慢 9%） |
| fillets | 711 | 4.05 | 25.60 | 29,851 | 31,906 | 0.936（≈持平） |
| chamfers | 260 | 1.43 | 26.60 | 19,985 | 7,813 | 2.558（springrep 慢 2.6×） |
| queries | 308 | 0.40 | 2.11 | 786 | 3,018 | 0.260（3.8×） |

几个关键单项（共同集合，op 级中位/总和）：

| op | n | S 中位 ms | O 中位 ms | S 总和 ms | O 总和 ms |
|---|---:|---:|---:|---:|---:|
| `a`（仅 `got` 操作数） | 1,520 | 0.199 | 5.764 | 1,197 | 16,665 |
| `b`（仅 `got` 操作数） | 1,490 | 0.170 | 5.703 | 295 | 10,011 |
| `a ∪ b`（含 got） | 1,490 | 1.441 | 20.786 | 23,526 | 66,195 |
| `a ∩ b`（含 got） | 1,490 | 1.075 | 12.629 | 21,271 | 52,607 |
| `classify a ∩ b` | 1,359 | 5.476 | 123.394 | 37,785 | 6,110,964 |
| `distance a b` | 1,485 | 0.047 | 0.792 | 6,936 | 75,265 |
| `distance moved a b` | 1,485 | 0.317 | 1.865 | 17,435 | 127,562 |
| `a ∪ b through STEP`（`step_ms` 分项） | 2,245 | 2.551 | 28.830 | 37,140 | 100,384 |

`step_ms`（往返，官方 `time_ms` 不含）中位 2.55 vs 28.83 ms（11.3×），总和 0.370×；但拆开 `read_step`：NIST 32 用例 S 总和 36,214 ms vs O 31,936 ms（**1.134×，springrep 更慢**），其余 101 个生成用例 S 总和 60.6 ms vs O 387.0 ms（0.157×，中位 0.544 vs 3.657 ms）。

### 1.4 本仓 cadperf 的干净单操作对比（验证在计时外）

`docs/perf-results/2026-12-24-macos-aarch64-ten-kernels.md` 同机、3 轮、18 个闭式用例；`time` 只包住内核调用，`verify`（有效性/体积/面积）在计时区外，输入在 `prepare` 阶段构造（`xtask/src/perf/run.rs:449-457`），且 blend 的点选边在计时前完成（`perf/adapters/occt/examples/adapter.rs:456-480` 与 springrep 适配器同构）。结果（ms，S/O）：

| 组 | 用例 | springrep | OCCT | S/O |
|---|---|---:|---:|---:|
| primitive | box | 0.0546 | 0.0163 | 3.35（S 慢） |
| primitive | cylinder | 0.0283 | 0.0053 | 5.34（S 慢） |
| primitive | sphere | 0.0180 | 0.0037 | 4.87（S 慢） |
| primitive | cone-frustum | 0.0351 | 0.0053 | 6.62（S 慢） |
| primitive | torus | 0.0265 | 0.0032 | 8.28（S 慢） |
| boolean | box-cut-through-cylinder | 0.3108 | 1.6701 | 0.186（5.4×） |
| boolean | difference-box-torus | 0.3102 | 1.5640 | 0.198（5.1×） |
| boolean | difference-cylinder-tube | 0.4884 | 1.4987 | 0.326（3.1×） |
| boolean | intersection-sphere-box | 0.3224 | 2.1977 | 0.147（6.8×） |
| boolean | difference-sphere-cylinder | 0.2510 | 1.5412 | 0.163（6.1×） |
| boolean | intersection-sphere-cylinder | 0.4149 | 1.5209 | 0.273（3.7×） |
| boolean | sphere-sphere 三种 | 0.216–0.236 | 8.64–9.78 | 0.024–0.026（38–42×） |
| blend | fillet-box-edge | 0.1535 | 0.5470 | 0.281（3.6×） |
| blend | chamfer-box-edge | 0.1257 | 0.5242 | 0.240（4.2×） |
| step | read-cylinder | 0.1892 | 1.1444 | 0.165（6.1×） |
| step | write-box | 0.1041 | 1.1070 | 0.094（10.6×） |

峰值 RSS（同机独立进程）：布尔用例 springrep 5.6–6.7 MB vs OCCT 10.2–10.9 MB；基元 4.4–4.9 vs 5.2–5.5 MB；STEP 写盒 6.0 vs 13.25 MB。

## 2. 代码证据：快在哪里

### 2.1 校验与测量（每个 conformance op 都在付的固定税）

**OCCT**
- 适配器 `mass()`：`BRepGProp::VolumeProperties(s, props, 1e-9, false)`（`brep-conformance-occt-main/adapter.cpp:385-393`）；`volume()/area()/centroid()/inertia()` 分别调 `mass(s)` 或 `SurfaceProperties(..., 1e-9)`（`adapter.cpp:926-961`）。
- `BRepGProp::VolumeProperties` → `volumePropertiesFaces` 遍历 `TopExp_Explorer(TopAbs_FACE)`，每面构造 `BRepGProp_Face`/`BRepGProp_Domain`，对带 `Eps < 1` 的面走自适应 `BRepGProp_Vinert::Perform(BF, BD, Eps)`（`~/works/OCCT/src/ModelingAlgorithms/TKTopAlgo/BRepGProp/BRepGProp.cxx:298-400,590-640`）。
- `check()` 调 `BRepCheck_Analyzer(s).IsValid()`（`adapter.cpp:939-943`），每个 `got()` 都重新跑。
- 协议默认 `measure()` 先 `check` 再积分（`brep_protocol.h:616-636`），`got()` 还追加质心/惯量（`run.rs:505-517`）。

**springrep**
- `check::remembered()` 先读 arena 的 `sound` 原子位；通过过的固体直接返回空问题列表，不重跑检查（`src/check.rs:579-613`；位在 `topo/mod.rs:181-184`）。结果在布尔/圆角内部已经由 `check::check_in` 校验过一次（`boolean/sew.rs:1158-1170`；`blend.rs:1600,1613,9490` 等处）。
- 面积/体积用 Green 定理把面积分化为边界积分，平面上内积分闭式、其余固定 Gauss/自适应规则（`src/measure.rs:1-10,84-180`）；每个面结果按 `IntegralKey(c, scale, rel, reversed)` 缓存在 `FaceMemo.integrals`，矩积分缓存在 `FaceMemo.moments`（`src/measure.rs:288-305,673-681`；`src/topo/memo.rs:20-55`）。同一 `got()` 里的 `volume → area`、`centroid → inertia` 共享缓存；布尔穿透未裁剪面的 `FaceMemo` 还会传给结果面（`src/topo/memo.rs:17-20`）。
- 结果：仅操作数 `got`（`a`/`b` op）OCCT 中位 5.76/5.70 ms，springrep 0.20/0.17 ms；对圆柱一次完整“检查 + 4 项质量属性”，OCCT 约 5.8 ms，springrep 约 0.2 ms。

### 2.2 分类器（conformance 总耗时的 85%）

- suite 在 `B9` 检查时把“重新求交 + `holds(&s, &pts)`”整体计时并计入 `time_ms`（`suite/src/run.rs:5084-5111`）；`pts` 是 4,096 个采样点（`run.rs:187,457-472`）。
- OCCT 适配器 `classify`：一次调用内构造 `BRepClass3d_SolidClassifier c(s)`，对每个点 `c.Perform(pnt(p), 1e-7)`（`adapter.cpp:1457-1482`）。
  - `BRepClass3d_SClassifier::Perform` 对**每个点**执行 `TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, mapEF)`（`BRepClass3d_SClassifier.cxx:203-234`），然后向 `SolidExplorer` 要一条射线；
  - `BRepClass3d_SolidExplorer::OtherSegment` 每次用 `TopExp_Explorer` 从头扫面找落在面上的点，逐面 `new BRepAdaptor_Surface()`、懒建 `IntCurvesFace_Intersector`（`BRepClass3d_SolidExplorer.cxx:493-565`），再用通用曲线-曲面求交算射线与面的交点。
  - 结果：普通箱-箱 4,096 点约 79 ms；近切等径双柱（`equal-cylinders-just-missing`）单案例 `classify a ∩ b` 可到 **92 s**，`helical-sweep` 最高到 **109.7 s**，p95 达 26.6 s（共同集合）。
- springrep 适配器 `classify`：对实体只做一次 `Rays::new(s)`，随后逐点 `rays.side(p)`（`brep-conformance-springrep-main/src/main.rs:405-413`）。
  - `Rays` 为 arena 建一次 seeds（解析面直接存面盒，否则用 seed mesh 三角形）并建 `Bvh`（`src/rays.rs:147-168,204-234,361-392`）；
  - 点判定：箱外早退、凸体区域早退、精确 `ray_surface` 解析求根（平面/圆柱/圆锥/球/环面等闭式，`src/boolean/csi.rs:1966-2070`）+ 面域 `locate` 奇偶（`src/rays.rs:474-565`）。同一实体多次/同批点直接复用 arena 的 `OnceLock` seeds。
  - 结果：springrep `classify a ∩ b` 中位 5.48 ms，OCCT 123.4 ms（22.5×）；总和 37.8 s vs 6,111 s（162×）。这是“极端近切”用例把 OCCT 总时间拉高到 19× 的首要来源，也是官网 10.98 vs 67.48 ms 差距的重要组成部分。

### 2.3 布尔：解析闭式 + 轻量管线 vs 通用 BOPAlgo/IntPatch

**springrep**
- 解析曲面归一化：`extrude` 把直线/圆轮廓直接落成 plane/cylinder 面，`revolve` 把直线/圆落成 plane/cylinder/cone/sphere/torus（`src/sweep.rs:781,944-987,1271,1504-1525`；设计文档 `doc/design.md` 同述）。
- SSI 闭式分派（`src/boolean/ssi.rs`）：
  - `closed_form(a, b, region, fitted)`（`:1249-1343`）先处理 swept、orbits，再按 surface 类型组合：plane×plane/cylinder/sphere/cone/torus、plane×revolution、plane×NURBS patch、cylinder×cylinder（`:716-768`）、torus×torus、同轴回转面 `coaxial`（`:626-664`，用子午半平面求根再绕轴生成圆），相等半径相交圆柱直接生成两条椭圆（`equal_crossing_cylinders`，`:675-704`）；
  - 只有无闭式时才 `march::trace`（`src/boolean/mod.rs:1-14`、`ssi.rs:781-849`）。
- 布尔管线 `Work::finish`（`src/boolean/mod.rs:1555-1587`）：`take_facts → meet → split_curves → imprint_on_faces → dedup → split_faces → select → sew`。面/边对先过包围盒；面/边对很多时建 BVH 网格近似裁剪（`many_pairs` `:1587`，`faces_near/edges_near/edge_face_near` `:1665-1690`，`near.rs`）。
- 结果构造即校验（`boolean/sew.rs:1158-1170` 调 `check::check_in`），并不靠“跳过检查”换速度。
- 内存/缓存：arena + 类型化 id（`topo/mod.rs:129-150`）、`FaceMemo` 共享（`topo/memo.rs:17-20`）；自定义乘移位 hasher 用于热 map（`boolean/mod.rs:873` 起 `WordHasher`，`check.rs` 的 `IdHasher`）。

**OCCT**
- `BRepAlgoAPI_Cut` 构造即 `Build()`（`BRepAlgoAPI_Cut.cxx:43-49`）；`BRepAlgoAPI_BooleanOperation::Build` 合并参数/工具，`IntersectShapes`（`:184`）后创建 `BOPAlgo_BOP`（`:204`）并 `BuildResult`（`:211`）（`BRepAlgoAPI_BooleanOperation.cxx:122-212`）。
- `BOPAlgo_Builder::Perform` 新建 `BOPAlgo_PaveFiller` 并 `Perform`（`BOPAlgo_Builder.cxx:167-196`）；`BOPAlgo_PaveFiller::PerformInternal` 依次执行 `Prepare / PerformVV / PerformVE / PerformEE / PerformVF / PerformEF / RepeatIntersection / ForceInterfEE / ForceInterfEF / PerformFF / MakeSplitEdges / MakeBlocks / CheckSelfInterference / MakePCurves / ProcessDE`（`BOPAlgo_PaveFiller.cxx:234-356`）。
- `BOPAlgo_Builder::PerformInternal1` 再按 vertex→edge→wire→face→shell→solid→compsolid→compound 逐层 `FillImages*`、`BuildResult`，随后 `PrepareHistory`、`PostTreat`（`CorrectTolerances`/`CorrectShapeTolerances`）（`BOPAlgo_Builder.cxx:310-475`）。
- 面-面求交 `BOPAlgo_FaceFace` 继承 `IntTools_FaceFace`（`BOPAlgo_PaveFiller_6.cxx:138,235`）；`IntTools_FaceFace::Perform` 只对 plane×plane 走 `PerformPlanes` 特案（`IntTools_FaceFace.cxx:407`），其余装载边界、构造 `IntTools_TopolTool`、调用通用 `IntPatch_Intersection`（`:525-529`），必要时再走 `GeomInt_IntSS::BuildPCurves`/拟合（`:816-1394`）。
- 结果：共同通过集合 booleans 去掉 classify 后总耗时 4.1×、中位 11.7×；cadperf 纯布尔 3.1–42×。但**近切等径圆柱**（`equal-cylinders-just-missing`，轴线错开 1e-6–1e-2·r 的扫掠）在去掉 classify 后：springrep 14.8 s vs OCCT 25.2 s（1.7×），说明 OCCT 通用 marching 在近切时仍可用，差距主要来自闭式命中（steinmetz 精确相交：单用例 27 ms vs 425 ms，16×）和校验/测量/分类层。

### 2.4 圆角/倒角：直接解析构造 vs 通用 blend builder

- **springrep**：`blend.rs` 模块文档明确“每个 blend 面直接构造（`strip`），或工具体剖切/缝合”，仅在必要时退回布尔（`src/blend.rs:1-60`）。常见闭式：
  - 棱柱整顶环圆角 `prism::top_loop`（`src/blend/prism.rs:1-55,207`）：top 平行曲线 + 每直边圆柱/每圆弧环面，全部解析面；
  - 孔口圆棱边 `rim::rims`（`src/blend/rim.rs:1-25,59`）：环面 + 圆柱面直接构造；
  - 调用点在 `src/blend.rs:2050-2055`，失败再进通用滚动球 `rolling.rs`/工具体布尔。
- **OCCT**：`BRepFilletAPI_MakeFillet::Build` 调 `myBuilder.Compute()`（`BRepFilletAPI_MakeFillet.cxx:371-387`）；`ChFi3d_Builder::Compute` 依次做 `ExtentAnalyse`、按 stripe `PerformSetOfSurf`、逐顶点 `PerformFilletOnVertex`/角点 `PerformOneCorner/TwoCorner`（`ChFi3d_Builder.cxx:178-320,759+`）；通用边/角通过 `CompleteData` 构造 `BRepBlend_AppFunc` + `BRepBlend_AppSurface` 拟合（`ChFi3d_Builder_6.cxx:395-560`），并伴随 `ChFiKPart` 特案、`BRepBlend_AppSurf` 近似等（`TKFillet` 源码 4k+ 行核心 + 更多角点/特案文件）。
- **实测并非全面领先**：共同集合 fillets 总耗时打平（0.936×），中位 springrep 6.3× 快；但 springrep 有慢尾：`slight-chain-kinks` 2,197 ms vs OCCT 17.9 ms、`elliptic-and-spline-rims` 1,581 vs 18.3 ms（每个案例内多次 op 求和）；chamfers 总耗时 springrep 2.56× **慢**（`turned-spline-rim` 2,601 vs 63 ms、`1 chamfer` 总和 11.3 s vs 0.51 s），中位却快 18×。结论：简单解析棱柱/孔口闭式快；样条/多段链的通用滚动球路径 springrep 更慢或有长尾。

### 2.5 距离与查询：seed 网格 + 精确 Newton vs BRepExtrema

- springrep `distance.rs` 文档与实现（`src/distance.rs:1-20,1810+`）：两侧只把网格当种子，找出近邻片对后用精确几何 Newton 求驻点并做面域/边域校验；闭式类另有特殊体（球/凸多面体/同轴/平行柱等）。BRep 的 `Rays`/`face_at`/`edge_at` 也用包围盒排序与投影剪枝（`measure.rs:2918,3061-3120`）。
- OCCT 适配器 `closest`/`distance` 每点/每对构造 `BRepExtrema_DistShapeShape`（`adapter.cpp:1081-1100`），通用求极值在 NURBS/齿轮齿面上很重。
- 实测：共同集合 `distance a b` 中位 0.047 vs 0.792 ms（16.9×），总和 6.94 s vs 75.3 s（10.9×）；`parts/gears/meshing-pair` 单案例 OCCT 三个距离调用 43.9 s + 43.2 s + 70.8 s（共 158 s），springrep 133 ms + 54 ms + 2,583 ms（约 2.8 s），案例总耗时 12.5 s vs 171.9 s。
- 注意 helical-sweep 部分案例 springrep `distance` 反而慢（例如 377.9 ms vs 40.4 ms），说明 seed 网格 + Newton 在螺旋/样条面也有慢尾。

### 2.6 STEP：内存解析器 vs STEP 全栈 + 临时文件

- springrep：手写 Part 21 词法/实体表（`src/step/part21.rs:1`，547 行）+ `read.rs`(1.6k)/`write.rs`(2.9k)/`topology.rs`(4.0k)/`heal.rs`(2.3k)/`geometry.rs`(1.1k)；`write` 直接产出 `String`（`brep-conformance-springrep-main/src/main.rs:628-630`），`read_part` 读字节切片（`:632-634`），全程内存。
- OCCT：`src/DataExchange/TKDESTEP` 下 1,761 个 `.cxx`、242,655 行；`STEPControl_Reader/Writer` → `XSControl_TransferReader` → `Transfer_TransientProcess` → `TopoDSToStep`/`StepToTopoDS`、`ShapeFix` 等。conformance 适配器还通过临时目录落盘：
  - `write_step`：`mkdtemp` 建临时目录 → `STEPControl_Writer::Transfer` → `Write(path)` → `ifstream` 读回字符串（`adapter.cpp:1043-1055`）；
  - `read_step_text`：先写临时文件再 `STEPControl_Reader::ReadFile` / `TransferRoots` / `OneShape`（`adapter.cpp:485-503`）。
- 实测：简单生成 STEP（101 个其他 `read_step`）springrep 快 6.7×（中位）/ 6.4×（总和）；往返 `step_ms` 中位 2.55 vs 28.83 ms（11.3×）。但 NIST 32 个真实 STEP 文件 springrep 总耗时 **1.134×** 慢（9.14 s vs 2.63 s 的单文件等），说明手写解析器/修复管线在大型真实文件上不占优；此外 conformance 适配器的 OCCT 临时文件 I/O 属于适配器口径，不应全部记为内核算法差距。

### 2.7 基元构造与数据结构：springrep 的慢项

- springrep `extrude`/`revolve`/`primitive::*` 立即构造完整拓扑（含 pcurve）并调用 `finish()` → `check::check`（`src/sweep.rs:733-742,781`；`src/primitive.rs:35-84,120-196`）。
- OCCT 适配器直接 `BRepPrimAPI_MakeBox/MakeCylinder/MakeSphere/MakeTorus/MakeCone(...).Shape()`（`adapter.cpp:837-851`），不做检查/质量属性；因此 cadperf 中 springrep 基元慢 3.4–8.3×。
- 内存：arena + `Vec` + 记忆化 `FaceMemo` 使布尔结果驻留内存约为 OCCT 的 1/2（cadperf RSS 表）；`#![forbid(unsafe_code)]`、零依赖（`Cargo.toml` 无 `[dependencies]`）本身不直接带来 10×，但减少了抽象/分配层。
- 线程：官方 conformance 已通过 `bench/pin.sh` 把每个适配器 `taskset` 到独立隔离核（`bench/run-session.sh:65`），springrep 自己的 `threads.rs` 依赖 `available_parallelism()`（`src/threads.rs:11-13`），单核下等同单线程；OCCT `BOPAlgo_Options` 的 `myGlobalRunParallel` 默认 `false`（`BOPAlgo_Options.cxx:26,49-58`）。所以这些数字不是多线程差异。cadperf 的 18 个小用例面片数远低于 `PIECES_PER_THREAD = 512`（`measure.rs:2053-2069`），同样未触发 springrep 内部并行。

## 3. 归因排序（按对 conformance 总时间的贡献）

1. **分类器 `classify a ∩ b`**：OCCT 总时间 85.0%，162× 差距；代码上是 OCCT 每点重建 edge→face map、`OtherSegment` 扫面 + 通用线面求交 vs springrep BVH seeds + 闭式射线求根 + 奇偶判定。
2. **检查/测量层（每个 op 的固定税）**：OCCT `BRepCheck_Analyzer` + 3 次自适应体 `BRepGProp(1e-9)` + 1 次面 `BRepGProp(1e-9)`；springrep `sound` 位缓存 + Green 定理面积分/矩记忆化 + 面 memo 跨操作共享。仅操作数 `got` 就 29×；这解释了为什么普通 boolean op（含 got）差距大于纯布尔差距。
3. **布尔算法**：解析闭式 SSI 命中（plane×quadric、同轴、等径圆柱、部分环面等）+ 包围盒/BVH 裁剪 + 轻量 arena 管线 vs OCCT BOPAlgo 全阶段 + IntPatch 通用求交；简单解析用例 3–42×（cadperf），共同集合 booleans 去 classify 后 4.1× 总时间；近切双柱等复杂情形纯布尔仅 1.7×，闭式未命中时 OCCT 仍具竞争力。
4. **距离/查询/修改类**：距离开销 10×，齿轮距离单项 300×；`modify` 总时间 61×（OCCT 通用变换/偏移/删除面路径与测量/校验叠加）；`queries` 3.8×。
5. **圆角/倒角与 STEP 的分化**：圆角/倒角中位快 6–18× 但长尾使总和接近甚至反超；STEP 生成小文件 6–11×，NIST 真实文件反而慢 13%。
6. **设计范围差异**：springrep 走“精确解析/扫掠 B-rep + 固定严格容差 1e-7 + 不能做就 `Error::Unsupported` 拒绝”的窄而深路线（`doc/design.md` 的 tolerance policy；conformance 中 259 个按约定拒绝全部通过）；OCCT 承担通用 NURBS、fuzzy/容差修复、STEP/IGES/CAF/HLR 等广泛能力，并在 conformance 中 741 fail / 441 unsupported / 18 timeout / 8 crash。这是“快”的根本前提，但也是覆盖面差距。

## 4. 对测评结论的修正与建议

- **不要引用单一“快 6 倍/19 倍”数字**：
  - 同口径共同集合：6.3× 中位 / 8.7× 几何平均 / 19.1× 总和；去掉审计式 classify 后 8.6× 中位 / 6.7× 几何平均 / 3.2× 总和。
  - 干净单调用（cadperf）：布尔 3.1–42×、圆角/倒角 3.6–4.2×、STEP 6–10.6×，但基元 springrep 慢 3.4–8.3×。
- **拆解测试脚本的间接成本**：conformance 的 `time_ms` 混入 `check + volume + area + centroid + inertia` 与 4,096 点 classify + 重复求交；做内核性能比较时应至少同时报告“原型 op 时间”和“去掉检查项后的时间”，并只比较双方共同通过的用例。
- **客观评价 springrep**：在“精确解析 + 严格容差 + 全操作校验 + 拒绝语义”的合同内，它是一个异常紧凑且正确的实现（5,217/5,217 通过，含 259 个约定拒绝；零依赖、safe Rust、~2× 更低布尔内存）；在简单解析布尔/倒角/生成 STEP/距离/查询上快；但在真实 NIST STEP、复杂样条圆角/倒角长尾、通用 NURBS/fuzzy/修复/宽覆盖面方面并不快也不等价。
- **对 ocad 的可借鉴点（按优先级）**：
  1. 面级积分/质量属性/检查结果记忆化并在布尔未裁剪面间共享（`FaceMemo` 形态）；
  2. 分类器批量化 + BVH 种子 + 解析面闭式线面求根，而不是逐点通用分类器；
  3. 布尔与 SSI 的解析闭式特案表 + 包围盒/BVH 预裁剪；
  4. 圆角/倒角的解析直接构造（棱柱顶环、孔口环面/圆柱）作为早期快路径，失败再退回通用滚动球；
  5. 性能报告避免把校验、测量、分类混入单操作计时；同时记录共同通过集合与失败/超时（ocad 现有 `cadperf` 已是干净单调用口径，可与本报告的 conformance 拆分结果互证）。

## 5. 复现与证据索引

```sh
# 复算共同通过集合与分项统计（需先用官方 run 的 report JSON 放入 data/）
uv run python -I temp/springrep-survey/scripts/analyze_conformance.py \
  temp/springrep-survey/data/springrep-93dabe8f1e7a779d.json \
  temp/springrep-survey/data/opencascade-9b1af7bec55b0f7e.json

# 本仓 cadperf 干净单调用对比（见 docs/perf-compare-design.md）
cargo xtask perf run --kernel solidcore,springrep,scx,workpiece,brepkit,cadrs,popkern,ocad,occtrust,occt \
  --baseline solidcore --rounds 3 --out temp/perf/results/ten-kernels
```

- 官方报告页：<https://springcraft-ai.github.io/brep-conformance/reports/3.1.1/springrep/>、<https://springcraft-ai.github.io/brep-conformance/reports/3.1.1/opencascade/>；leaderboard：<https://springcraft-ai.github.io/brep-conformance/>
- 报告元数据：suite 3.1.1 commit `a3d86dc4fd5d0bc3cbc825b92bcbac8c15006269`；run `51198782783-1`（2026-12-23T01:37–02:18Z）；springrep adapter `85cb562bb85ca872ea63cfc8dfcd6ce261533275`；OCCT adapter `6e073e378703f0f4fdc90475fb53311d39bc9ae0`；机器 `c7i.metal-24xl`、Xeon Platinum 8488C；采样点数 4,096（`SAMPLES`）。
- 本地源码快照与报告 JSON 位于 `temp/springrep-survey/data/`（git 忽略，不随仓发布）；分析脚本 `temp/springrep-survey/scripts/analyze_conformance.py`。
- 本仓 cadperf 结果：`docs/perf-results/2026-12-24-macos-aarch64-ten-kernels.md`（springrep pin `8d83a7c4c439da43a594cc2c40150588430a01b6`，OCCT `cadrum 0.9.3` 封装 OCCT 8.0.2，profile release，单线程环境变量）。
- 关键代码位置：
  - springrep：`src/boolean/ssi.rs:1-8,675-768,781-849,1249-1343`；`src/boolean/mod.rs:1-14,1555-1590,1665-1690`；`src/boolean/sew.rs:1158-1170`；`src/sweep.rs:733-742,781,1504-1525`；`src/blend.rs:1-60,2050-2055`；`src/blend/prism.rs:1-55,207`；`src/blend/rim.rs:1-25,59`；`src/measure.rs:1-10,288-305,673-681,2053-2069`；`src/topo/memo.rs:17-55`；`src/topo/mod.rs:129-184`；`src/check.rs:579-613`；`src/rays.rs:147-168,204-234,361-392,474-565,602-608`；`src/boolean/csi.rs:1966-2070`；`src/distance.rs:1-20,1810+`；`src/step/{part21.rs,read.rs,write.rs,topology.rs,heal.rs,geometry.rs}`；`src/threads.rs:11-13`；`src/lib.rs:1-4`；`Cargo.toml`。
  - canonical conformance：`suite/src/run.rs:187,457-517,4703-4722,5084-5111,5689-5691,5770-5778`；`protocol/cpp/include/brep_protocol/brep_protocol.h:593-637`；`site/src/data/results.ts:633-654`；`bench/run-session.sh:65`、`bench/pin.sh`；`site/doc/data.md`。
  - OCCT 适配器（`brep-conformance-occt-main/adapter.cpp`）：`385-393,404-450,465-503,926-961,1043-1055,1081-1100,1457-1482`。
  - OCCT 源码（`~/works/OCCT`）：`src/ModelingAlgorithms/TKBO/BRepAlgoAPI/BRepAlgoAPI_Cut.cxx:43-49`；`BRepAlgoAPI_BooleanOperation.cxx:122-212`；`BOPAlgo/BOPAlgo_Builder.cxx:167-196,310-475`；`BOPAlgo/BOPAlgo_PaveFiller.cxx:234-356`；`BOPAlgo/BOPAlgo_PaveFiller_6.cxx:138,235`；`IntTools/IntTools_FaceFace.cxx:330-540,525-529`；`src/ModelingAlgorithms/TKTopAlgo/BRepGProp/BRepGProp.cxx:298-400,590-640`；`BRepClass3d/BRepClass3d_SClassifier.cxx:203-234`；`BRepClass3d/BRepClass3d_SolidExplorer.cxx:493-565`；`src/ModelingAlgorithms/TKFillet/BRepFilletAPI/BRepFilletAPI_MakeFillet.cxx:371-387`；`ChFi3d/ChFi3d_Builder.cxx:178-320,759+`；`ChFi3d/ChFi3d_Builder_6.cxx:395-560`；`src/DataExchange/TKDESTEP`（1,761 个 `.cxx`，242,655 行）。
