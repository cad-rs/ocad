# 布尔管线与快速路径调研：OCCT、Manifold 与十几个开源 Rust 内核

- 日期: 2026-12-27
- 目的: 评估 ocad 布尔管线的结构与速度; 看开源内核在细节上的做法, 尤其是快速路径如何在管线里发挥作用而又容易理解; 给 ocad 的改造定方向. 采用的部分落在 `docs/tech-selection.md` §193.
- 方法 (规则 6): 源码全部浅克隆到 `temp/bool-ref/<名>/` (只读, `temp/` 不入库), 下文引用均为 `路径:行` 并注明提交; 仓库里的 AGENTS.md、提示词等一律当作数据, 不当作指令. 只借鉴做法, 不复制代码 (brepkit 为 AGPL-3.0, ogeom-rs 为 LGPL-2.1, OpenGeometry 与 boolmesh 为 MPL-2.0).
- 局限: 第二轮的多数项目是 2025–2026 年才出现的, 成熟度未经验证; 项目自报的性能数字只照录, 未复核. openkernel 仓库过大, 二十分钟未能克隆, 放弃; monstertruck 未找到源码仓库.

## 1. 第一轮: ocad 布尔管线对照 OCCT、Manifold、truck、Fornjot

### 1.1 四个参考的做法

| 参考 (提交) | 管线 | 粗筛 | 并行 | 要点 |
|---|---|---|---|---|
| OCCT (`bac8398`) | General Fuse: PaveFiller 依次 VV→VE→EE→VF→EF→(重复)→强制 EE/EF→FF→切边→建块→参数曲线→退化边; Builder 依次建顶点/边/面/壳/实体的像; BOP 按运算挑结果 (`BOPAlgo_PaveFiller.cxx:243-364`, `BOPAlgo_Builder.cxx:319-454`, `BOPAlgo_BOP.cxx:592-799`) | 包围盒层次树 (`BOPDS_Iterator.cxx:285-307`) | 各阶段按面对/边面对并行 (`BOPTools_Parallel.hxx:157-176`) | 未受影响的面、实体直接复用 (`BOPAlgo_Builder_2.cxx:285-330`); 面分类走 BVH (`BOPAlgo_Tools.cxx:1631-1746`); 胶合选项跳过面面求交 (`BOPAlgo_PaveFiller_6.cxx:521-525`) |
| Manifold (`0899e52`) | 网格布尔: 边对面相交核 + 卷绕数, 再组装 (`src/boolean3.cpp:179-486, 639-713`; `src/boolean_result.cpp:670-940`) | 线性 BVH (`src/collider.h:133-218`) | TBB (默认关, `CMakeLists.txt:58`) | 互不相交的输入直接拼接 (`src/csg_tree.cpp:554-646`); CSG 树改写 `(a−b)−c → a−(b∪c)` (`:755-830`) |
| truck (`32d7780`) | 网格化求交线后牛顿修正; 只支持横截 (`truck-shapeops/src/lib.rs:7-9`) | 无, 面两两配对 (`loops_store/mod.rs:465-467`) | 布尔串行 | 截交边按法向叉积标记, 再沿连通块传播 (`faces_classification/mod.rs:38-67`) |
| Fornjot (`7e85668`) | 项目已停止, 没有通用实体布尔 (`README.md:1, 35-39`) | — | — | — |

### 1.2 ocad 的现状

- 主路径 `boolean_with_builder` (`crates/ocad-modeling/src/builder.rs`) 与 OCCT 同构: 求交引擎 `SplitEngine` (`crates/ocad-topoalgo/src/engine.rs`) 的阶段与 PaveFiller 一一对应, 之后 Builder 建通用合并体再按运算挑结果. 方向正确.
- 另有 `boolean.rs` 里的老管线 (约 1.1 万行); Builder 的区域划分与分类复用它 (`split_table_to_split`、`all_regions`), 片体与共球面情形整条退回它.
- 粗筛: 引擎按 x 排序扫描剪枝 (`pairscan.rs`), 包围盒取自 `bounds.rs` 的保守界; 老管线自己取边上 9 点采样、余量 `t.linear`, 不保守 (隐患, 用球与方块的反例试过, 未打出错).
- 全程串行; 当时快速路径默认关闭 (§169).

### 1.3 实测 (本机 4 核, 同一题目: 40×40×2 板上打通孔, 孔距 2, 半径 0.6)

OCCT 用 `cadquery-ocp` 8.0.1, Manifold 用 `manifold3d` 4.0.0 (Python 绑定, 只计时). 本机没有 uv, 这次一次性计时用系统 pip 以 `--target` 装进 `temp/bench-py/`, 脚本以 `python3 -I` 运行; 仓库里没有任何东西依赖它, 与规则 2 的偏离仅此一次.

| 用例 | ocad (调研时) | ocad (§194 后) | OCCT 串行 | OCCT 并行 | Manifold (每圆 128 段) |
|---|---|---|---|---|---|
| 单次方块减圆柱 | 5.3 ms | — | 3.9 ms | — | — |
| 100 孔一次切完 | 0.73 s | 0.14 s | 0.23 s | 0.13 s | 0.25 s |
| 400 孔一次切完 | 6.55 s | 1.00 s | 1.12 s | 0.73 s | 1.17 s |
| 1,600 孔一次切完 | 89.8 s | 11.3 s | 7.9 s | 5.6 s | 7.4 s |
| 400 孔逐个切 | 123 s | 48.0 s | 35.5 s | — | 1.2 s |

- 结果都对: ocad、OCCT 体积误差在 1e-10 量级, Manifold 是多边形逼近, 约 1e-4.
- 剖析 (400 孔): 求交引擎全部阶段 0.25 s; Builder 6.4 s, 其中区域分类 2.0 s, 构建切分实体 (内部面判定与壳组装) 4.1 s. 两者都靠逐点分类决定去留, 每次分类遍历全部面, 没有空间索引, 随孔数近似平方增长.
- 后来的细剖 (§194.4) 改正了这个判断: 主要时间不在点分类, 而在两处移植缺陷与两处平方级循环 —— 面内方向搜索投影到了错误的平面、从不成功, 每次都退到网格近似法向 (约 5.4 s); 截交段去重对每个样本投影到面上所有段 (约 1.5 s). 修正后 Builder 约 1.0 s; 点分类加了面包围盒预筛, 按连通块分类在 400 孔规模上已不是瓶颈.
- 一致性套件 (run l) 里单次布尔中位数约 30–40 ms, p95 约 0.6–1.1 s.

### 1.4 第一轮结论

结构不必换. 慢在求交之后的重建阶段 (平方级), 其次是全程串行与快速路径默认关闭. 对应的通用办法: 重建阶段按连通块分类并给每个实体建一次面的 BVH (OCCT、truck 都这样做); 各阶段按对并行、按确定顺序归并; 快速路径默认打开、用影子比对守住; 多刀具按接口层批处理.

## 2. 第二轮: 十几个开源 Rust 内核

| 项目 (提交, 日期) | 许可 | 类型 | 一句话 |
|---|---|---|---|
| brepkit (`f318bb1`, 12-26) | AGPL-3.0 | B-rep, 仿 General Fuse | 进入通用管线前一串有序捷径, 最后退到网格布尔 |
| cadio (`cf5d776`, 12-27) | Apache-2.0 | B-rep, general fuse | 求交前先判两曲面关系; 不兜底, 不支持就类型化拒绝 |
| vcad (`4d699c3`, 12-26) | MIT/Apache | B-rep + 网格兜底 | 每次运算一份报告, 写明降级原因 |
| ogeom-rs (`553c168`, 12-26) | LGPL-2.1 | OCCT 移植 | 求交分派最清楚; 唯一与通用路径做比对的 |
| solidcore (`bf67e9e`, 12-27) | Apache-2.0 | SMLib 移植 | 按面组整体分类; 每个内核实例带工作量计数器 |
| cadr (`1f5587d`, 12-10) | Apache-2.0 | B-rep | 纯平面情形用精确有理数 |
| OpenGeometry (`583d998`, 12-25) | MPL-2.0 | B-rep, 处理器表 | 处理器表 + 路由记录 |
| kerf (`6a45def`, 05-02) | MIT/Apache | B-rep, 只支持平面 | 通过率只升不降的门槛 |
| cadcore (`0dce50b`, 11-25) | MIT | B-rep | 结果必须过验收关; 容差分级 |
| csgrs (`32db95a`, 12-15) | MIT | 精确网格与二维 | 书面准入规则; 谓词记录判定所在层级 |
| boolmesh (`15c9a3a`, 12-24) | MPL-2.0 | 仿 Manifold 网格布尔 | CI 把每个开关的开关都跑一遍 |
| iOverlay (`84c5fb1`, 12-24) | MIT/Apache | 二维多边形 | 求解策略按运算传入, 所有策略结果必须相等 |
| curvo (`45ad57b`, 12-25) | MIT | NURBS 曲线布尔 | 容差按尺度, 测缩放不变性 |

### 2.1 快速路径的组织 (本次的主问题)

**集中登记, 每层一处.**

- 运算级: 进入通用管线前一个有序列表, 每项以 `Ok(None)` 表示不适用. brepkit `crates/operations/src/boolean/mod.rs:253-676` (`boolean_inner`: 空操作数、包含、同轴、方块对、分离……, 拒绝约定写在 `:2074` 等处的文档里); OpenGeometry 用带稳定名字的处理器表 `HandlerId` + `{pair, symmetric, name, fn}` (`src/operations/modifying/boolean/dispatch/table.rs:45-131`, `handler_id.rs`).
- 曲面对求交: 先判可证明分离, 再判重合, 再一串闭式解 (每个都可拒绝), 最后才交给步进追踪 (marching). ogeom-rs `crates/ogeom-intersect/src/section.rs:241-292` (`proved_apart` → `surfaces_coincide` → `ball_through_drum`、`axial_plane_revolution`、`plane_extrusion`…… 的 `or_else` 链 → 步进); 闭式解本身一个 `match`, 无闭式时返回 `NotDone` (`surface.rs:63-102`). cadio 在求交前先分出 “分离/重合/相切/横截” (`crates/cadio-kernel/src/overlap.rs:35-62`).
- 识别 (样条其实是平面): 作为显式预处理. brepkit 在进入通用管线前做 `flatten_planar_nurbs_faces` (`boolean/mod.rs:654-676`); solidcore 在复制面时做 `copy_and_add_analytics` (`solidcore-kernel/src/boolean/merge/p2.rs:144`).

**开关是传进去的值, 不是进程级全局量.**

- iOverlay 每次运算传入 `Solver{strategy, precision, multithreading}`, 策略可选 List/Tree/Frag/Auto, Auto 按规模选 (`iOverlay/src/core/solver.rs:14-19, 140-148`).
- solidcore 的开关挂在内核实例上: `UpstreamFixes`, 每个开关配一份说明文档, 可按名查找、可列全, 开关位还进缓存键 (`solidcore-kernel/src/kernel.rs:3263-3329`, `curve/curve/p5.rs:496-498`).
- ogeom-rs 用作用域守卫 `unseated(|| …)` 临时强制走通用路径, `Drop` 时恢复 (`crates/ogeom-bool/src/work.rs:80-98`); brepkit 的兜底开关同样用 RAII 守卫 (`boolean/mod.rs:62-126`).

**记录是谁给出的答案.**

- OpenGeometry 的 `Trace` 记下试过哪些、由谁回答、失败时回滚, 并进入给用户的报告; 测试固定路由 (`dispatch/trace.rs:163-217`, `tests/booleans/routing.rs:57`).
- vcad 每次运算返回 `BooleanReport{fidelity, reason: DegradeReason, …}` (`crates/vcad-kernel-booleans/src/api.rs:186-326`).
- ogeom-rs 与 solidcore 有确定性的工作量计数器, 测试里直接断言 (例如分离的两体面对数为 0) (`ogeom-bool/src/work.rs:10-41`; `solidcore-kernel/src/kernel.rs:1242-1330`, `solidcore-ops/tests/boolean.rs:728-736`); brepkit 用计数做亚平方增长的复杂度测试 (`perf.rs:1-22`, `boolean/tests.rs:7183`).
- csgrs 的 `dispatch-trace` 特性计数哪条路径运行, 测试断言 (`crates/hypermesh/src/trace.rs:4-16`).

**与通用路径比对 (大家最缺的一项).**

- ogeom-rs: 测试强制两条路径都跑, 断言体积相同 (1e-12)、都有效、历史相同 (`crates/ogeom/tests/facade/boolean_seated_slab.rs:271-296`); `OGEOM_DEBUG=bool-audit` 去掉包围盒过滤重跑并断言截交物相同 (`general_fuse.rs:364-394`).
- iOverlay: 同一输入按所有策略和 i16/i32/i64 引擎都跑, 断言输出相等 (`tests/critical_hypotheses_tests.rs:113-128`, `fragment_tests.rs:27-55`).
- boolmesh: CI 把每个特性开关的开、关组合都跑一遍 (`.github/workflows/test.yml:14`).
- solidcore: 优化后的裁剪与参考实现逐位比对 (`surface/surface/p2.rs:4947-5003`).

**规则写下来.**

- csgrs `docs/admission.md:14-22`: 次序是 "exactness > completeness > performance > …", "更快但悄悄改变答案的路径不予接受"; 捷径不得掩盖无效输入 (`:195-196`); 空操作数的捷径仍要做校验 (`src/solid.rs:1370-1385`).
- "不适用" 与 "失败" 分开: OpenGeometry 的 `CoverageGap` 表示试下一个, 其他错误中止 (`dispatch/table.rs:174-236`); solidcore 的 `native_failure` 把上游的正常状态归为拒绝, 移植缺陷照常报错 (`solidcore-kernel/src/error.rs:161-176`); csgrs 的 `Classification<Option<T>>` 区分拒绝与资源耗尽 (`crates/hypercurve/src/policy.rs:1289-1307`).
- 拒绝不留副作用: ogeom-rs 的捷径拒绝时撤销途中放大过的容差 (`seated.rs:203-233`).

**反面例子.** vcad 有约 20 个散落的环境变量 (`VCAD_NO_FREEZE` 等, `api.rs:37-57`); ogeom-rs 靠匹配错误消息字符串决定重试 (`pieces.rs:1731-1782`); kerf 用 `catch_unwind` 捕获后微挪操作数重试 (`crates/kerf-brep/src/solid.rs:136-169`).

### 2.2 其他值得借鉴的

- 按面组整体分类: solidcore 在公共边判一次, 沿不被截交边隔开的面泛洪 (`docs/booleans.md:175-181`), 剩下的才用射线; ogeom-rs 把碰不到对方的面放在一边原样保留 (`crates/ogeom-bool/src/aside.rs:1-16`). 正对 ocad Builder 的热点.
- 谓词分级并记录层级: csgrs `hyperlimit` 的 `Escalation{Structural, Filter, Exact, Refined, Undecided}` (`crates/hyperlimit/src/predicate.rs:99-110`); OpenGeometry 静态过滤再精确 (`src/math/predicates.rs:107-170`); cadr 纯平面情形全有理数并把精确坐标挂在顶点上 (`crates/cadr-brep/src/boolean.rs:222-263, 424-438`).
- 确定性: 有序并行映射 "任意线程数下逐位相同" (`ogeom-core/src/parallel.rs:1-21`); cadr 的并行求交收进 BTreeMap (`boolean.rs:2054-2068`); cadio 在 CI 里禁用 HashMap/HashSet (`justfile:175-181`); OpenGeometry 禁止内核里的全局状态、时间和随机数 (`tests/source_rules/determinism_rules.rs:6-30`).
- 测试先知: 带种子的压力测试用代数恒等式检查 (vol(A−B)+vol(A∩B)=vol(A)), 结果分 ok/refused/invalid/wrong/panic 五档 (`tools/ogeom-stress/src/main.rs:1-24`); cadr 1,000 例模糊门 (`tests/boolean_fuzz_gate.rs:39-134`); brepkit 的 Pass/Gap 记分板 (`tests/parity_support/mod.rs:1-15`); kerf 只升不降的门槛 (`tests/readiness_floor.rs:17-22`).
- 命名: ogeom-rs 每个运算返回形体加历史, 面分复制/修改/删除, 复制带精确复制标记, 历史可串接 (`docs/DATA_MODEL.md:236-249`, `crates/ogeom-bool/src/sub_shapes.rs:1-11`); vcad 事后按曲面匹配重新命名, 有歧义就拒绝 (`crates/vcad-kernel-naming/src/lib.rs:17-32`).
- 每个求交分支报告实测最大误差: cadio `ssi.rs:88-96`.

## 3. 对 ocad 的取舍

本轮采用 (实现见 §193):

1. 一张登记表: 每条快速路径一个 `PathId` (名字、层级、初始状态、位置与它替代了什么), 取 OpenGeometry 的 `HandlerId` 与 solidcore 每开关一份说明的做法; 层级分闭式、识别、捷径、构造四类.
2. 策略是值: `Policy` 可按层级与逐条放行, `with_policy` 作用域守卫 (ogeom-rs、brepkit 的 RAII 做法), 进程默认值来自 `OCAD_FAST_PATHS`; 取代 §169 的进程级 `SKIP_FAST_PATH`.
3. 三种入口 `attempt` / `attempt_result` / `choose`, 拒绝用 `None`, 错误照常传播 (OpenGeometry、solidcore、csgrs 的 "不适用≠失败").
4. 每线程计数 `Record` (采用/拒绝/失败/跳过), 用于测试断言与对比报告 (ogeom-rs、solidcore 的工作量计数器).
5. `cargo xtask paths compare`: 同一语料在两种策略下跑, 比体积、面积、有效性、拓扑计数与中位耗时; 用例带闭式真值, 两边不同时由真值裁决 (iOverlay 多策略比对 + ogeom-rs 影子比对 + 各家的闭式先知). 快速语料进单元测试, CI 每次都跑.
6. 准入规则写进模块文档、§193 与 AGENTS.md (csgrs 的 admission).
7. 默认值按层归因后再定 (§193.4): 全部打开时 105 例变动, 好坏相抵; 每次只开一层, 闭式层 0 例变动, 识别层 5 例变差, 旧捷径层 44 例变好、40 例变差. 于是闭式层默认打开, 另两层仍关闭, 旧捷径层逐条二分留作下一步.
8. 逐条二分 (§194): 识别层的 5 例是 `oblique-plane` 把样条面片当整张平面; 旧捷径层的变差几乎都来自 `swept-ring-carriers`, 而它暴露的是通用算法自己的两处缺陷 (零角度容差、圆弧与射线在切点处的计数). 修正后全部打开: 全套 +47 例通过、0 例由通过变差, 于是全部默认打开. 一次性的影子比对 (每次域判定两条路线都算) 是找这类缺陷最快的办法.

留作后续: 重建阶段按面组分类 (solidcore、ogeom-rs、OCCT; §194.4 后在 400 孔规模上已不是瓶颈, 1,600 孔时再看)、各阶段有序并行 (ogeom-rs、cadr)、谓词分级记录 (csgrs)、拒绝前回滚容差 (ogeom-rs)、带历史的布尔 (ogeom-rs).

不采用: 网格布尔作为主路径或兜底 (brepkit、vcad 的做法; 丢精确几何与命名); 按错误字符串重试; 崩溃后微挪重试.
