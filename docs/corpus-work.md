# 外部语料与 SSI/布尔基准：工作规划与记录

> 版本 0.2 草案 · 2026-12-15 · 状态: 讨论中
>
> 依据: `docs/requirements.md` 5.6/5.7, `AGENTS.md` 规则 3/6/7, `docs/tech-selection.md` §33 (2026-12-14 的语料核对).
> 本文档是这条工作线的规划与记录入口: 计划、xtask 口径、验收和每次实跑的结果都记在这里; 算法设计与 provenance 仍归 tech-selection.

## 1. 目的与边界

**目的**: 给内核找到**独立于本实现**的几何真值, 先解决 SSI, 再逐步扩到几何单元和建模操作; 同时把"差分回归"和"独立真值"分开, 避免把某一晚的输出当成正确性.

**不做**:

- 不把 SolidCore 的 goldens 输出当期望值; goldens 是变化检测器, 不是真值 (`docs/tech-selection.md` §33).
- 不复制 SolidCore 的 runner/评分器代码, 不把 reference 的类名/函数名写进代码 (规则 6/7).
- 不把外部语料提交进仓库或发布物; 数据只在测试时从外部只读.
- 不用 GPL/LGPL/非商业语料; 不用 STEP Tools 的 "All Rights Reserved" 样本集.
- 不把这条线做成通用测试框架; 它按语料逐块推进, 够用即可.

**完成标志**: `cargo xtask ssi-corpus` 能在固定 commit 上拉取、运行、评分并产出可复现报告; 119 个案例全部有分类判决; 报告能按曲面对给出 PASS/INACCURATE/WRONG TOPOLOGY/INCOMPLETE/ERROR/DEFERRED/CRASH 的计数; 结果记入本文档 §9.

## 2. 现状核对 (2026-12-14)

核对版本: `tangency-labs/solidcore` main 提交 `2e85e5744421ff8e571642df8bd998befd2aeb2a` (2026-12-13). 详细数字与出处见 `docs/tech-selection.md` §33, 这里只列与本工作线有关的结论.

| 语料 | 规模 | 真值 | 许可 | 本线用法 |
|---|---|---|---|---|
| jyviko 的 SSI corpus | 119 案 (平面、二次曲面、环面、B 样条/NURBS 对; 25 案来自 Yang/Jia/Yan 2023) | 稠密精确交线 + 期望拓扑; 自带评分器 | MIT OR Apache-2.0 (25 案 CC-BY) | **W-1, 当前优先** |
| SolidCore 的 kernel rig | 1,317 个操作级条目, 5.9 MiB; fillets 388、booleans 177、sweeps 105、shell 95、sheet-metal 78 | 1,149 条解析期望 + 168 条不变量; 995 条有体积 | Apache-2.0 | W-3, 建模操作稳定后 |
| SolidCore 的 goldens fixtures | 163,535 个固定案例 (890 个 JSON, 127 MiB) + 默认至少约 36.2 万生成案例 (合计至少约 52.5 万) | **无**; 只与前一晚比, 输出不提交 | Apache-2.0 | W-2, 只选摘作微单元输入 |
| STEP Tools 的 STEP corpus | 样本集 | 无独立真值, 只做导入报告 | "All Rights Reserved", 非商业 | 不用 |

**布尔语料核对 (2026-12-15, W-5.0)**: 固定快照 `solidcore` `5ed0ecae96d6` + `scx` `67d602008feb`. 详见 §8A; 数字以 `temp/corpus/bool/report/summary.json` 为准.

| 布尔语料 | 规模 | 真值 | 许可 | 本线用法 |
|---|---|---|---|---|
| kernel rig 快照 (含全部 area 的布尔步) | 1,319 案中 426 案含 510 个 boolean-like 调用: 394 个 `boolean`/`union_all` (scx 跟踪口径) + 116 个 `boolean_tagged` (scx 未跟踪, 本工具记 untracked) | 323 个调用带闭式 `expected.volume_mm3`; 其中 211 个操作数仅解析面 (200 tracked + 11 untracked) | Apache-2.0 | **W-5, 当前优先的布尔数据源** |
| scx 的 pin_tests 布尔回放 | 1,327 案 / 1,327 调用 (1,304 `boolean` + 23 `union_all`; 1,098 个解析面操作数) | 无期望体积; 有 pin/scx 两侧每条调用的结果类别 | Apache-2.0 | W-5.1, 记录导入后的回归/差分面 |
| brep-bench 布尔组 (仅元数据) | 598 案中 37 个 `boolean/*`, 全部有闭式体积与面积; 唯一 sha256 37 | 闭式 volume/area | MIT OR Apache-2.0 (部分 origin 另注) | W-5.2, 选案复用; 工具只取 tsv 元数据 |

当前内核的 SSI 能力: `ocad-geomalgo::intersect_analytic` 覆盖平面-平面、平面-柱、平行柱-柱, 以及带隐式形式的二次曲面/环面之间的 marching; `param_surface` 覆盖隐式×参数面与参数面×参数面的行走. 119 案里会有大量曲面对暂不支持, 初期按 DEFERRED 记, 不伪装成 PASS.

## 3. 总原则

1. **真值必须独立.** 期望值只能来自闭式解、不变量、独立对照程序或语料的精确真值; 夜间差分基线只用于发现变化, 不用于证明正确.
2. **差分与真值分开记账.** 一个案例可以同时有"与昨晚不同"和"仍然正确"两个结论; 两者不能互相替代.
3. **外部数据只读, 不执行.** 下载语料只读 JSON/文本; 不运行语料里的脚本、runner 或评分器; 数据与我们的脚本分开. 任何 Python 读取用 `uv run --with <pkg> python -I <script>` (规则 2/3).
4. **许可纪律.** 代码与依赖只接受 MIT/BSD/Apache-2.0; 语料数据可接受 MIT/BSD/Apache-2.0 与 CC-BY 等允许测试使用并署名的许可; 不接受 GPL/LGPL/非商业. SSI corpus 是 MIT OR Apache-2.0, 其中 25 案 CC-BY, 需在文档里署名; 数据不入库; STEP Tools 语料直接排除.
5. **代码不出现 reference 名称.** 用中性词汇 (`corpus`, `case`, `expected topology`, `surface pair`); 出处、pin、文件路径记在本文档或 tech-selection, 不写进代码注释 (规则 6/7).
6. **确定性.** 固定输入顺序、固定采样参数、报告排序; 不使用时间戳做键; 浮点比较按语料规定, 不按本机噪声放宽.
7. **判决分类.** `PASS` / `INACCURATE` / `WRONG TOPOLOGY` / `INCOMPLETE` / `ERROR` / `DEFERRED` / `CRASH`; `DEFERRED` 是不支持, 不是通过, 也不是错误; 报告必须分开计数.

## 4. 工作项总表

| ID | 工作项 | 产出 | 依赖 | 状态 |
|---|---|---|---|---|
| W-0 | 本文件与口径统一 | 规划、记录、验收口径 | — | 完成 (2026-12-14) |
| W-1.0 | SSI corpus 拉取 + schema 调查 | 固定 commit 的只读数据; 输入 schema 笔记 | 网络或手工提供的语料 | 完成 (2026-12-14) |
| W-1.1 | SSI corpus runner | `cargo xtask ssi-corpus run`, 每案输出 JSON, 子进程隔离 | W-1.0; 内核适配器 | 初版 (2026-12-14); 全量跑过一次, 生产代码未完成, 暂缓 |
| W-1.2 | SSI corpus 评分器 | Rust 评分器 + 自测 (真值→PASS, 扰动→INACCURATE 等) | W-1.1 | 初版 (2026-12-14); 仅 `c1_*` 抽验, 全量评分暂缓 |
| W-1.3 | 基线报告与记录 | 119 案判决、按曲面对计数、本文档 §9 记录 | W-1.2 | 暂停, 等生产代码完成 |
| W-1.4 | CI/夜间集成 (可选) | 手动或夜间任务; 不默认进 `cargo xtask ci` | W-1.3 | 待定 |
| W-2 | 选摘 goldens fixtures | 2–3 个 unit 的输入适配器与不变量检查 | W-1.3 | 待开始 |
| W-3 | kernel rig 适配 | B-rep 记录读取/转换, 操作级解析期望验收 | 建模操作稳定 | 待开始 |
| W-4 | 自建几何回归集 | 借 goldens 机制的小型回归器, 真值独立 | W-1.3 | 待开始 |
| W-5.0 | 布尔语料快照、目录与差分工具 | `cargo xtask bool-corpus {fetch,report,diff}`; 归一化 TSV + summary | — | 完成 (2026-12-15) |
| W-5.1 | 布尔语料 runner/评分 | 记录导入 + 按调用运行我们的布尔并对照闭式体积; 先解析面 | W-5.0; B-rep 记录读取 (W-3 前置) | 待开始 |
| W-5.2 | brep-bench 布尔选案 | 抓取 37 个 md 案例并映射到合成几何/真值 | W-5.1 | 待开始 |

## 5. W-1: SSI corpus 详细设计

### 5.1 参考实现与采信点

参考: SolidCore `crates/goldens` 的 `--ssi-corpus` 模式 (只读核对, 不复制代码). 它已经跑通并形成固定形状:

- 数据按固定 commit 拉取, 只读 `cases/data/*.json`, 从不执行 corpus 里的代码.
- 每个案例在独立子进程里跑一个引擎, 崩溃/超时记为 `CRASH`, 不拖垮整批.
- 每条 3D 曲线和 UV 曲线在自然区间上取 4001 个均匀参数采样, 并在 UV 采样处求曲面点.
- 运行与评分分成两段: 引擎只写 corpus runner 形状的 JSON, 评分器另跑.
- 判定顺序 (最严重优先): `CRASH`, `ERROR`, `INCOMPLETE`, `WRONG TOPOLOGY`, `INACCURATE`, `PASS`; 精度容差 `10 * tol`.
- 默认 `tol = 1e-6`, 每案子进程 300 s 超时, `--jobs` 控制并发.

**我们照搬的形状**: 两段式 (run → score), 子进程隔离, 固定采样数, 固定 pin, 判决顺序, `10 * tol`.
**刻意分歧**: 只跑我们的引擎; 增加 `DEFERRED` 表示不支持; 评分器用 Rust (不用 corpus 的 Python 代码); 报告增加按曲面对的分类计数; 不记录计时进判定.

### 5.2 数据获取与存放

- 来源: `https://github.com/jyviko/ssi-corpus`, pin `b04c8a6093a8b3505d865d1dd874ec3879ccb1f9` (full SHA, 不用短前缀).
- 许可: MIT OR Apache-2.0; 25 个 `y23_*` 案来自 Yang/Jia/Yan 2023, CC-BY, 署名写进本文档 §11.
- 默认目录: `temp/corpus/ssi/` (git 忽略, 可随时删除); `--corpus-dir` 可覆盖; 命令幂等, 已有 checkout 必须核对 origin 和 HEAD.
- 校验: fetch 后 `rev-parse HEAD` 必须等于 pin; 工作树有本地改动则拒绝运行.
- 只读: 只打开 `cases/data/*.json`; 不执行 `runner/`、`scoring/` 或任何脚本; 不把数据复制进 `crates/` 或发布物.

### 5.3 输入 schema 调查 (W-1.0, 先做)

在写适配器之前, 先把语料读明白, 产出一页笔记 (记入 §9):

1. 每个曲面对抽 1–3 个案例, 列出 JSON 顶层字段、曲面表示 (解析/B 样条/NURBS 的节点、权、控制点)、精确交线表示、期望拓扑字段、容差字段.
2. 统计 119 案的曲面对分布 (plane/cylinder/cone/sphere/torus/B-spline/NURBS 两两组合), 与本内核当前能力对照.
3. 确认哪些字段是评分必需的; 特别是 3D 曲线/UV 曲线/拓扑/端点/闭环的表示.
4. 确认 25 个 CC-BY 案的 `source` 字段与署名格式.
5. 结论写回本文档; 若 schema 与 `docs/tech-selection.md` §33 的描述有出入, 以实测为准并更正.

**实测结果 (2026-12-14, 119 案)**:

- 数据在 `cases/data/<id>.json`, 一案一文件; `cases/index.json` 是摘要. `truth` **不是交线**, 是评分器用的精确曲面描述; 精确交线在 `expected.branches[].points`, 每支 4001 个 3D 点.
- 顶层字段: `id`, `class`, `title`, `surfaces`, `truth`, `surface_labels`, `expected`, `cov_tol`, `notes`, `formula` 每案都有; 另有 `source`(25), `feature_size`(24), `sub_tolerance`(24), `truth_method`(19), `ill_cond`(10), `contact`(3), `fit`(3), `paper_*`(25).
- `surfaces` 类型计数: nurbs 99, plane 67, sphere 31, cylinder 25, torus 10, cone 6. 曲面对前几: nurbs×nurbs 29, nurbs×plane 21, plane×nurbs 10, plane×cylinder 7, sphere×sphere 6, cylinder×cylinder 5, plane×sphere 5, sphere×plane 5, plane×plane 5, torus×nurbs 5, cone×plane 4, sphere×cylinder 4.
- `expected`: 共 145 支 (closed 68, open 77; kind: crossing 95, tangent 18, near_tangent 14, boundary 16, coincident_border 2), 每支 4001 点; 孤立点 19 个 (13 案), 奇异点 39 个 (18 案), 重合区域 7 案 (每个 `{boundary: [4001 点]}`).
- `cov_tol`: 1e-3 (68 案), 1e-2 (30 案), 5e-3 (9 案), 其余逐案更小 (最小约 2e-8); `ill_cond` 10 案会放大 cov.
- `truth` 种类: plane 81, sphere 38, cylinder 35, torus 15, cone 6, heightfield 26, param 29, ellipsoid 8. 解析面对应自身; NURBS 面对应 cylinder/heightfield/sphere/torus/plane/param/ellipsoid.
- NURBS: `degree=[p,q]`, `knots_u` 长 `nu+p+1`, `knots_v` 长 `nv+q+1`, `points`/`weights` 长 `nu*nv` (索引 `i*nv+j`), points 是笛卡尔 `[x,y,z]`; 权重都非空; 所有 surface 都没有 `domain` 字段 (用自然域); 次数 1..8, `nu`/`nv` 2..34.
- Runner 契约 (`runner/ssi_runner.cpp`): 调用 `<case.json> <mode> <tol> <out.json>`, 输出 `{status, time_ms, curves: [{type, deviation, interval, class, degree, ncp, xyz[], uv1[], s1_at_uv[], uv2[], s2_at_uv[]}], points[]}`; `xyz` 每支 4001 点; `status=1000` 为成功; 无 UV 的模式写空 `uv1/uv2/s*_at_uv`, `type` 可为 `n/a`.
- 评分契约 (`scoring/score.py`): `acc_tol = 10*tol`; 用 `truth` 的 `truth_distance` 检查 3D 点和 `s*_at_uv` (后者仅在非空时); `cov_tol`/`join_tol` 决定覆盖与拓扑; 判决顺序 CRASH/ERROR/INCOMPLETE/WRONG TOPOLOGY/INACCURATE/PASS.
- **决定 (v1)**: runner 先按无 UV 的 API 形态输出 (空 `uv1/uv2/s*_at_uv`), 评分器的 `accuv` 自动跳过; 先评 3D 覆盖/拓扑/精度, UV 精度后补. 这对应参考 runner 的 `api` 模式, 不是自创; 也意味着评分器先只跑 3D 分支.
- **决定**: 评分器首版用 Rust (用户确认); `DEFERRED` 由我们的评分器在 ERROR 之前处理, 不改 corpus 的 Python.

**对 W-1.1 的直接影响**:

- **必须按域裁剪**: 我们的解析曲面是无界的, `intersect_analytic` 返回完整曲线; corpus 的曲面都带参数域 (plane `u/v`, cylinder `angle/height`, cone `height`, sphere `lon/lat`, torus `major/minor`; 角度是**度**, 我们的 `point(u,v)` 是**弧度**). runner 要把交线按两个曲面的参数域裁成开放/闭合分支; 否则评分器按 spurious output 判 `WRONG TOPOLOGY`.
- **解析面反求 `(u,v)`**: 需要对每类解析面做点反求 (plane 点积; cylinder/cone 的 `v` 沿轴、`u=atan2`; sphere 的经/纬; torus 的主/次角), 用于按域裁剪和后续 UV. 这是 runner 内部的驱动逻辑, 不进内核 API.
- **NURBS 控制点布局**: corpus 是 `i*nv+j` (u 主导), 我们的 `BSplineSurface` 是 `j*nu+i` (v 主导); 映射时要转置, 用 `Vector4::new(x, y, z, w)` (不预乘 `w`). 句柄/次数/节点直接对应 (knots 长度 `nu+p+1`/`nv+q+1`).
- **NURBS 行走入口**: `AnalyticSurface` 之外, 用 `ocad_geomalgo::ParamSurface` 适配 `BSplineSurface` (`point`/`u_derivative`/`v_derivative`/`window`), 再调 `march_imp_param` / `march_param_pair`. 现有 `ocad-draw::intersect::SurfacePort` 已有同型适配可参照, 但 runner 自己实现, 不依赖 `ocad-draw`.
- **诊断边界**: runner 只把 `Err` 映射成带原因的 `DEFERRED`/`ERROR`, 不把错误吞成空曲线; 每案子进程隔离.

### 5.4 Runner (W-1.1)

CLI 草案:

```sh
cargo xtask ssi-corpus fetch [--corpus-dir DIR]
cargo xtask ssi-corpus run [--corpus-dir DIR] [--filter GLOB] [--tol 1e-6] [--jobs 2] [--out DIR]
cargo xtask ssi-corpus score [--out DIR] [--report FILE]
cargo xtask ssi-corpus all [...]
```

Runner 的职责:

- 把 corpus 的曲面 JSON 映射到 `ocad_geom::AnalyticSurface` / `ocad_geom::BSplineSurface`, 再按对调用 `ocad_geomalgo::intersect_analytic` 或 `param_surface` 的行走入口.
- 暂不支持的曲面对返回 `DEFERRED` (带 `UnsupportedPair` 的原因), 仍然写输出文件; 不能 panic, 不能把 `Err` 变成空结果.
- 父进程按案例 spawn 子进程 (`ssi-corpus case ...` 隐藏子命令), 设置超时 (默认 300 s); 子进程崩溃/超时/无输出记 `CRASH`.
- 输出写到 `--out/<case-id>.json`, 形状对齐 corpus runner; 在 schema 调查前不硬编码未知字段.
- **v1 不做 UV**: `SectionCurve` 目前只有 3D 曲线; 按 corpus runner 的 `api` 模式写空 `uv1`/`uv2`/`s1_at_uv`/`s2_at_uv`, 评分器自动跳过 `accuv`. 先评 3D 覆盖/拓扑/精度; 需要时再对 3D 采样点反求 `(u,v)` 或补原生 UV 曲线.
- 所有 case id 只当文件名使用前做字符白名单, 防路径穿越.

### 5.5 评分器 (W-1.2)

- 目标: 把 corpus 的 `scoring/score.py` 与 `ssi_geom.py` 的距离辅助逻辑**按行为重写**为 Rust; 不复制代码, 不执行 corpus 的 Python.
- 重写范围 (实测 8 种 `truth`): `truth_distance` 的 plane/sphere/cylinder/cone/torus/heightfield/ellipsoid/param; `param` 的最近点 Gauss-Newton; 覆盖/拓扑用的 `PolySet`、`components`、`free_ends`、`signature`; `cov_tol`/`join_tol`/`ill_cond` 口径.
- 判定: 先复现上面 6 个判决的顺序和 `10 * tol` 精度口径; 增加 `DEFERRED` 作为"引擎未覆盖"的独立判决, 在 `ERROR` 之前判断.
- 自测 (不依赖网络): 构造小型合成案例:
  - 把 exact truth 直接当输出 → `PASS`.
  - 在法向/参数上扰动超过 `10 * tol` → `INACCURATE`.
  - 删掉一条分支或一个闭环 → `WRONG TOPOLOGY` 或 `INCOMPLETE`.
  - 空输出/错误状态 → `ERROR`; 模拟 panic/超时 → `CRASH`.
- 评分器只依赖 `serde`/`serde_json` 和标准数学, 不引外部几何库; 报告排序确定.

### 5.6 报告 (W-1.3)

每次 `run`/`score` 产出:

- `report.json`: 每个 case 的 `id`, 曲面对, 判决, 关键度量 (最大偏差、分支数、闭环数、错误文本/拒绝原因), 不含计时.
- 文本摘要: 按判决计数 + 按曲面对计数 (`plane×plane`, `plane×cylinder`, ...), 一行一个曲面对; 不支持的单列.
- 报告路径: `temp/corpus/ssi/reports/<name>.json`; 摘要粘进本文档 §9.

### 5.7 W-1 验收

- [ ] `fetch` 在 pin 上成功 (或手工提供的目录通过 HEAD 校验), 119 案全部可读.
- [ ] schema 笔记完成, 曲面对分布表完成.
- [ ] `run` 对 119 案全部产出输出文件; 无 panic、无未捕获崩溃; 不支持的对记 `DEFERRED`.
- [ ] 评分器自测全绿.
- [ ] 基线报告完成, 按曲面对计数, 结果记入 §9.
- [ ] 没有外部数据进入 git; 代码里没有 reference 名称; 许可与署名记录完成.

### 5.8 风险

| 风险 | 缓解 |
|---|---|
| corpus schema 与描述不符 | W-1.0 先做 schema 调查, 以实测为准 |
| 我们的引擎没有 UV 曲线 | 先读评分器要求, 再选反求 UV 或最近点距离; 不先发明 |
| 大量曲面对不支持 | `DEFERRED` 独立计数; 按曲面对排优先级, 不追求一次全绿 |
| 网络不可达 | fetch 与 run 分离; 允许 `--corpus-dir` 手工提供; 不把数据入库 |
| 评分器重写走样 | 自测覆盖四类错误; 先用合成案例钉住判决边界 |
| 范围膨胀到 goldens/kernel rig | W-2/W-3 有明确启动条件, 不阻塞 W-1 |

## 6. W-2: 选摘 goldens fixtures (W-1 之后)

**定位**: 选摘 **输入数据** 做微单元检查, 不复制 301 个 runner, 也不把 nightly 输出当真值. 只取语义与本内核公开 API 一致的 unit, 期望值用不变量/闭式.

候选 (全部自包含, 不依赖 `$upstream_file`; 实测计数):

| unit | 固定案例 | 外部引用 | 价值 |
|---|---|---|---|
| `nlib.knots` | 1,759 | 0 | 节点向量、B 样条基函数、单位分解/导数和 |
| `nlib.basis_basic` | 1,105 | 0 | 基函数求值、跨节点、导数 |
| `nlib.basis_adv` | 251 | 0 | 高阶/进阶基函数 |
| `curve.conic` | 240 | 0 | 圆锥曲线求值/分类 |
| `curve.line` | 105 | 0 | 直线基础 |
| `surface.plane_p1` | 1,198 | 0 | 平面求值/投影 |
| `surface.sphere` | 16 | 0 | 球面 |
| `surface.torus` | 258 | 0 | 环面 |
| `surface.cone_p2` | 513 | 0 | 锥面 |

做法:

- 从 solidcore 固定 commit `2e85e5744421ff8e571642df8bd998befd2aeb2a` 做 **sparse checkout**, 只取 `fixtures/<unit>/`, 不拉 127 MiB 全量; 数据放 `temp/corpus/goldens/`, 不提交.
- 自己写输入适配器 (xtask 或测试), 按 unit 的 `inputs.op` 映射到我们的 API; 不复制 runner 的分派代码.
- 期望值: 不变量 (单位分解、导数和、节点合法性)、闭式 (解析曲线/曲面)、或把 solidcore 当外部对照程序; 不读它的 nightly 结果.
- 不进入发布物; 不在代码里出现 unit 名以外的 reference 类名; provenance 记在本文档.

**启动条件**: W-1.3 完成. **验收**: 至少 2 个 unit、全部案例有分类结果; 不变量检查有明确通过/失败; 记录在 §9.

## 7. W-3: kernel rig (更后)

- 现状: 1,317 条操作级案例, 1,149 条解析期望 + 168 条不变量, 995 条有体积; operand 是 `solidcore-record` 的 B-rep 记录 (`.bodies.json.gz`).
- 用法: 写记录读取器或转换成我们的 B-rep/STEP 输入; 用解析体积/计数验收; 不搬运 SolidCraft 的操作语义.
- 启动条件: 布尔/圆角/抽壳/扫掠的操作面稳定, 且我们有稳定的操作级测试入口. 现在只登记, 不排期.

## 8. W-4: 自建几何回归集 (机制借鉴)

需求 5.6 已要求"每个用例保存黄金属性, 重算后比对". goldens 的可借点:

- 每个 unit 一个 runner + 数据案例; 新增案例不改共享文件.
- 输出只记 status + 少量度量; 状态分 error/deferred/rejected, 不混成空输出.
- 相对容差 + 每键绝对地板; 不为通过而放宽.
- bless 必须带理由; known_failing 单列; soundness 复测; 反序运行; native/wasm 摘要对比.

我们的约束: **golden 必须是独立真值**; 差分基线只用于发现变化. 先把 W-1 的真值渠道跑通, 再决定是否建这个回归器; 不复制 425k 行, 也不把 SolidCore 的 301 个 runner 搬过来.

## 8A. W-5: 布尔语料跟踪与利用 (2026-12-15)

**定位**: 两套上游布尔语料 + 一个外部基准的元数据要用起来, 并且上游天天在变, 所以先把拉取、归一化目录和版本差分做成 `cargo xtask bool-corpus`; 执行/评分作为 W-5.1 接在后面, 不阻塞跟踪线.

### 8A.1 数据源与快照

| 源 | 仓库 / pin (2026-12-15) | 路径 | 说明 |
|---|---|---|---|
| 用例快照 | `https://github.com/tangency-labs/solidcore.git` @ `5ed0ecae96d65343c277fe0fd3de33af4f5d2150` | `crates/solidcore/tests/kernel_cases/` | 稀疏、blobless 只读 checkout; 含全部 area 的 `.json` 与 `.bodies.json.gz`, 不执行其中任何内容 |
| 跟踪快照 | `https://github.com/tangency-labs/scx.git` @ `67d602008febcdb14f71fe1e6f1295b5f6020685` | `crates/scx-difftest/tests/diff/booleans_{count,pin,pin_tests_count,pin_tests_pin}.txt`, `t_booleans.rs`, `corpus/brep-bench.tsv`, `data/corrected-volumes/`, `data/pin-cases/pin_tests/booleans/` | 只读; `t_booleans.rs` 仅作 provenance/规则核对, 工具不读不执行它 |

- 默认目录 `temp/corpus/bool/` (git 忽略): `cases/`、`tracking/`、`snapshot.json` (解析后的完整 commit)、`report/`.
- `fetch` 复用/核对已有 checkout: origin 必须匹配, 工作树必须干净, HEAD 必须等于请求解析出的 commit; 更新时 `--cases-rev`/`--tracking-rev` 传新 commit 或 `main`, 重新 fetch 并重写 `snapshot.json`. 现有浅克隆上换 revision 已验证可用.
- 数据只在 `temp/`, 不入库、不进发布物; 快照里可能有 `t_booleans.rs`、`corrected-volumes/*.py` 等上游脚本, 一律只读, 绝不执行 (规则 3).

### 8A.2 工具口径 (`cargo xtask bool-corpus`)

```sh
cargo xtask bool-corpus fetch  [--dir DIR] [--cases-rev REV] [--tracking-rev REV]
cargo xtask bool-corpus report [--dir DIR] [--out DIR]
cargo xtask bool-corpus diff   --old DIR --new DIR [--out FILE]
```

- **`fetch`**: 按上述 pin 拉取/更新两个快照; 打印解析后的快照 commit. 网络按环境走代理.
- **`report`**: 扫用例 `.json` (+ `.bodies.json.gz` 取面类型), 写 `<out>` (默认 `<dir>/report/`):
  - `summary.json`: 快照版本、`rig`/`pin_tests` 两套语料的计数 (`calls`, `tracked_calls`, `untracked_calls`, `by_area/op/kind`, `analytic_only`, `nonanalytic`, `unrecorded_inputs`, `calls_with_truth`, `analytic_with_truth`, `surface_kinds`, `outcomes`, `pin_outcomes` ...), `bench`, `drift`.
  - `rig_cases.tsv`: 每个含布尔调用的案例一行.
  - `rig_calls.tsv` / `pin_tests_calls.tsv`: 每个布尔调用一行, 含 key (`{area}/{case}#{step_index}`, 与 scx count 文件同形)、op、**tracked** (是否 `boolean`/`union_all`, 即 scx 结果表有键的口径)、kind、inputs、操作数是否全有记录、**analytic** (输入记录的全部面类型 ⊆ {plane,cylinder,cone,sphere,torus})、surface_kinds、truth_volume/truth_tolerance (无 tolerance 时记 `default:rel=1e-3`, 与上游评分口径一致)、scx/pin 结果与原因、来源路径 / `from_pin_test`.
  - `bench_boolean.tsv`: brep-bench 的 37 个 boolean 元数据 (sha256/volume/area/settled/licence/url).
- **`diff`**: 对两个快照各自扫描后比较: 快照 commit、案例/调用增删、逐调用字段变化 (kind/inputs/analysis/truth/expected outcome)、scx 结果行变化、pin 结果变化、bench 布尔行变化. 控制台摘要 + `--out` 写完整 JSON; 用于跟进上游每次更新.
- **漂移检查**: `report` 对每个结果表比较 key 集合, 输出 `missing_in_outcomes` / `extra_in_outcomes` / `missing_in_pin_table` / `extra_in_pin_table`; 当前快照均为 0. 结果表只覆盖 `boolean`/`union_all`; `boolean_tagged` 记 untracked 且不参与漂移.

### 8A.3 当前快照的实测数字 (2026-12-15)

- **rig (solidcore kernel_cases + scx booleans_count)**:
  - 1,319 个案例中 426 个含布尔调用; 共 **510** 个 boolean-like 调用: **394 tracked** (`boolean` 375 + `union_all` 19) + **116 untracked** (`boolean_tagged`: booleans 48 / fillets 48 / shell 20).
  - `tracked` 里 scx 结果: built 376, unsupported 18; 其中 `built truth+pin` 247、`built truth` 12、`built pin` 52、`built sampled` 43、`built unchecked` 22; pin 侧 built 348 / unsupported 46. 394 个 tracked key 与结果表全对齐.
  - 323 个调用有闭式 `volume_mm3`; **211 个操作数仅解析面且带真值** (200 tracked + 11 untracked). 面类型分布 (按调用计): plane 462, cylinder 346, cone 54, rational_spline 87, spline 32, sphere 32, torus 14, blend 2, ball_patch 1.
  - 53 个调用因输入是派生体 (extrude/revolve/前序 op) 无记录操作数 (untracked 中有 7 个); 这些待 W-3 记录/构造器路径.
- **pin_tests (scx 的 pin 布尔回放快照)**: 1,327 案 = 1,327 调用 (`boolean` 1,304 + `union_all` 23); analytic 1,098; 无期望体积; scx built 1,324 / refused 1 / input 2, pin built 1,323 / refused 4. 适合作为记录导入后的运行/差分回归.
- **brep-bench**: 37/598 行为 boolean; 全部 settled 且有 volume/area; 37 个 sha256 唯一.
- **已知真值瑕疵**: scx 的 `t_booleans.rs` 记录了 6 个案例的 `expected.volume_mm3` 与独立推导不符 (其 `CORRECTED` 表): `3850-hole-through-wall-after-cross-cut`、`018-external-m10-both-hands`、`2243-step-export-flanged-enclosure`、`4877-pocket-on-tab-joined-to-chamfered-disc`、`4280-circular-pattern-of-sweep-cut-groove-on-hub`、`017-external-m10-chamfered-tip`. 工具当前原样输出案例里的 `volume_mm3`; 到 W-5.1 评这 6 条前须先按文档推导核实并改用修正值 (不盲目复制).
- **上游变化**: 同一批计数在 README (2026-11-30, commit `3924c3e4`) 是 363 calls / 111 unsupported; 当前 count 文件已是 394 calls / 18 unsupported; solidcore 的 kernel_cases 也从 `2e85e57` 的 1,317 条增长到 1,319 条. 这就是 `diff` + 固定快照存在的原因.

### 8A.4 后续利用 (W-5.1 / W-5.2)

- **W-5.1 runner**: 需要先把 kernel rig 的 B-rep 记录 (`{bN: record}` gz, 面/边/环/曲面 JSON) 读入我们的 B-rep 或转成公开建模 API 的构造 (归 W-3 的读取器). 接入后按 `rig_calls.tsv` 筛选运行:
  1. 先跑 200 个 tracked analytic + 11 个 untracked analytic 且带真值的调用, 以闭式体积/容差判 PASS/INACCURATE/REFUSED/UNSUPPORTED;
  2. 再看 pin_tests 的 1,098 个解析面调用做差分/回归 (无体积真值, 需补独立体积/拓扑不变量);
  3. NURBS/spline 操作数留到几何/布尔支持后.
- **W-5.2 brep-bench**: `bench_boolean.tsv` 的 url 指向 37 个 markdown 案例 (MIT OR Apache-2.0); 选案抓取后按文档尺寸用我们的构造 API 建体, 以闭式 volume/area 验收.
- 每次上游同步: `fetch --cases-rev <new> --tracking-rev <new>` → `report` → 与上一快照 `diff`, 变动记入 §9; 不把外部数据入库.

## 9. 记录

### 2026-12-14 W-0

- 核对 solidcore main `2e85e574`: `crates/goldens/src` 425,024 行; 301 个 unit; 270 个 fixture 目录、890 个 JSON、163,535 个固定案例、127 MiB; 默认至少约 36.2 万生成案例; `expected/` 只有 9 unit/283 案的 known_failing, `certified/` 只有 16 行; 输出不提交.
- 核对 kernel rig: 1,317 条, 1,149 解析期望 + 168 不变量; SSI corpus: 119 案, pin `b04c8a6`.
- 结论: goldens 是夜间差分器, 不是真值; 本线先做 SSI corpus, kernel rig 后置, goldens fixtures 只选摘.
- 网络: 初次探测时 github 不可达; 随后恢复, W-1.0 已拉取, 见下.
- 文档: `docs/tech-selection.md` §33 记录核对结果; 本文件初稿.
- W-0 阶段未改动代码; 未提交外部数据.

### 2026-12-14 W-1.0

- 命令: `cargo xtask ssi-corpus fetch`; `cargo xtask ssi-corpus list`; `cargo xtask ssi-corpus fetch` 重跑.
- 结果: 拉到 pin `b04c8a6093a8b3505d865d1dd874ec3879ccb1f9` 到 `temp/corpus/ssi` (39 MiB); 119 个 case 文件; fetch 幂等; list 输出 119 个文件名.
- Schema 实测: 见 §5.3; 要点: `truth` 是精确曲面描述不是交线 (与 corpus README 的措辞不同, 以实测为准); 交线在 `expected.branches` (145 支, 每支 4001 点); 孤立点 19 (13 案), 奇异点 39 (18 案), 重合区域 7 案; 99 个 NURBS 面 (无 `domain` 字段); 8 种 `truth` 曲面.
- 产物: `temp/corpus/ssi/` (git 忽略, 只读); `temp/corpus/scripts/{survey,nurbs_survey,check_expected}.py` (临时调查脚本, 不提交); `xtask/src/ssi_corpus.rs` (fetch/list 子命令); `xtask/src/main.rs` 注册 `ssi-corpus`.
- 决定: v1 runner 按无 UV 的 API 形态输出; 评分器用 Rust; 下一步 W-1.1.
- 备注: 运行调研时 `crates/ocad-geomalgo/src/param_surface.rs` 的既有未提交改动正在编辑且暂不能编译; 未触碰该文件. 首次 `fetch` 在该改动前编译通过; 之后的 list/fetch 用已构建的 `target/debug/xtask` 验证. W-1.1 编译需等该文件恢复可编译.

### 2026-12-14 W-1.1 (初版, 暂缓)

- 命令: `cargo xtask ssi-corpus run --jobs 2 --timeout 20` (全量 119 案).
- 结果: 114 OK, 4 DEFERRED (coincident surfaces), 1 CRASH (`c6n_sphere_vs_nurbssphere` 20s 超时); 原始输出在 `temp/corpus/ssi-runs/1e-6/` (约 699 MiB, git 忽略, 临时).
- 观察 (生产代码未完成, 不作验收): NURBS marching 输出碎片化明显 (如 `c1n_*` 33–46 支、`y23` 最多 112 支, 期望多为 1–2 支); 闭合回路端点有间隙 (如 `c1_cone_plane_ellipse` 约 6.7e-3); 若干平面-锥/环面/柱-柱行走案例分支不完整.
- 产物: `xtask/src/ssi_corpus.rs` (fetch/list/run/case/score 入口, 解析面与 NURBS 适配、域裁剪、4001 采样、子进程 runner); `xtask/src/ssi_score.rs` (Rust 评分器初版: 8 种 truth 距离、PolySet、拓扑签名、覆盖/多余/精度判决); `xtask/Cargo.toml` 增 `ocad-geomalgo`/`nalgebra`.
- 决定: 按用户指示暂停实跑; 等生产代码 (尤其 marching/行走与 NURBS) 完成后再做 W-1.2 全量评分与 W-1.3 基线.

### 2026-12-14 W-1.2 (初版, 未全量验证)

- 抽验: `cargo xtask ssi-corpus score --filter 'c1_*'` → PASS=3 (`c1_plane_cyl_ellipse`, `c1_plane_halfcyl_arc`, `c1_plane_sphere_circle`), INCOMPLETE=5; 其余未全量跑.
- 自测 (真值→PASS、扰动→INACCURATE 等) 尚未补; 全量评分会受 NURBS 碎片与大量输出点拖慢, 已加 `--progress`, 但按要求暂停运行.

### 2026-12-15 W-5.0

- 命令: `cargo xtask bool-corpus fetch` (pin: cases `5ed0ecae96d6`, tracking `67d602008feb`); `cargo xtask bool-corpus report`; `cargo xtask bool-corpus diff --old temp/corpus/bool-old --new temp/corpus/bool` (旧快照 `2e85e57` 对照).
- 结果: 拉取快照到 `temp/corpus/bool/` (`cases` 76 MiB + `tracking` 35 MiB, 稀疏 blobless checkout, 只读); report 产出 `summary.json`、`rig_cases.tsv`、`rig_calls.tsv`、`pin_tests_calls.tsv`、`bench_boolean.tsv`; 数字见 §8A.3. 两套结果表 key 漂移均为 0. 新旧快照 diff 为 0 增删/字段变化 (2e85e57 与 5ed0ecae 的布尔调用集合相同; 仅全库案例总数 1,317→1,319). 现有 checkout 上更新 revision 已实测通过.
- 产物: `xtask/src/bool_corpus.rs` (fetch/report/diff + 自测), `xtask/src/main.rs` 注册 `bool-corpus`, `xtask/Cargo.toml` 增 `flate2`.
- 决定: 布尔语料先工具化跟踪 (W-5.0), 执行评分留到有 B-rep 记录读取后 (W-5.1); 数据不入库, 快照只在 `temp/corpus/bool/`.

后续每次实跑按下面格式追加:

```text
### YYYY-MM-DD W-x.y
- 命令:
- 结果:
- 产物:
- 决定/偏差:
```

## 10. 开放问题

1. ✅ 已定 (2026-12-14): 评分器首版用 Rust 重写; Python 只用于 schema 调查.
2. ✅ 已定 (2026-12-14): v1 按无 UV 的 API 形态输出, `accuv` 跳过; 后续需要时再补反求 UV.
3. ✅ 已定 (2026-12-14): 不支持的曲面对记 `DEFERRED`, 在 `ERROR` 之前判断, 报告单列.
4. ❓ 语料目录: 默认 `temp/corpus/ssi/`; 若这条线变成常态, 是否改用根目录 git 忽略的 `corpus/` (需要更新 AGENTS 约定)?
5. ❓ CI: 是否加一个可选夜间任务? 默认不进 `cargo xtask ci`, 因为需要网络和大数据.
6. ❓ 需求 5.6 的 "SolidCore 的内核用例约 740" 是否更新为 kernel rig 1,317 + goldens 301/16.35 万两行?
7. ❓ 25 个 CC-BY 案的署名放在本文档 §11 还是单独 NOTICE? 数据不入库, 但报告/文档要能追溯.
8. ✅ 方向已明确 (2026-12-14): 按 corpus `score.py` 的 `signature` (`join_tol = max(cov_tol, cov_floor)`, 连通分量 + free_ends) 重写; 细节在实现时对齐.
9. ❓ 超时与并发默认值: 300 s/案、`--jobs 2` 是否合适? 首次基线后按实测调.
10. ❓ W-5.1 的启动时点: 取决于 B-rep 记录读取 (W-3 前置); 先只跟踪/选案, 不改现有布尔门禁.
11. ❓ 布尔语料快照 pin 的刷新节奏: 手动 `fetch --cases-rev/--tracking-rev` + `diff`, 不进 `cargo xtask ci` (网络/数据).

## 11. 参考与许可

- jyviko/ssi-corpus: `https://github.com/jyviko/ssi-corpus`, pin `b04c8a6093a8b3505d865d1dd874ec3879ccb1f9`, MIT OR Apache-2.0; 25 个 `y23_*` 案来自 Yang, Jia & Yan, "Topology Guaranteed B-Spline Surface/Surface Intersection", ACM TOG 42(6) 211, 2023, CC-BY.
- tangency-labs/solidcore: `https://github.com/tangency-labs/solidcore`, 核对提交 `2e85e5744421ff8e571642df8bd998befd2aeb2a`; 2026-12-15 布尔工具快照为 `5ed0ecae96d65343c277fe0fd3de33af4f5d2150`; goldens 与 kernel rig 均 Apache-2.0; 本线只读, 不复制代码.
- tangency-labs/scx: `https://github.com/tangency-labs/scx`, 布尔工具跟踪快照 `67d602008febcdb14f71fe1e6f1295b5f6020685`; Apache-2.0 (其 pin_tests 数据从 solidcore pin 复制, 同库衍生头); 本线只读, 不执行其中脚本.
- bmander/brep-bench: `https://github.com/bmander/brep-bench`, pin `fd392175c5e34da4200fb5273d9a462ffc87fe2f`, MIT OR Apache-2.0 (个别文件另有 origin 注释, 见 `bench_boolean.tsv`); 工具只读其 `corpus/brep-bench.tsv` 元数据, 案例正文按 url 另取.
- NVIDIA-Omniverse/usd-brep: 上游 SMLib, v1.0.1, commit `3fd5b95`, Apache-2.0; goldens 的部分 fixture 依赖其 `TestFiles/`.
- 需求: `docs/requirements.md` 5.6 (可测试性/语料候选), 5.7 (许可证/参考纪律).
- 工作约定: `AGENTS.md` 规则 2 (uv), 3 (`temp/`), 6 (先调研再设计), 7 (代码不出现 reference 名称).
- 本次核对详情: `docs/tech-selection.md` §33.

**运行配方 (solidcore 侧的参考命令, 不是本仓库的 xtask; 不进入本仓库构建)**:

```sh
G="nice -n 10 cargo run --profile goldens -p goldens --"
$G --list
$G --unit 'nlib.*' --bless --goldens-dir /tmp/base
$G --unit nlib.knots --goldens --goldens-dir /tmp/base
scripts/fetch-ssi-corpus.sh
cargo test --release -p solidcore-ops --test kernel_cases -- --ignored
```
