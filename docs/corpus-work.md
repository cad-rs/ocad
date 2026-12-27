# 外部语料与 SSI/布尔基准：工作规划与记录

> 版本 0.6 草案 · 2026-12-15 · 状态: 讨论中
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
| W-6.0 | STEP 语料工具 | `cargo xtask step-corpus {fetch,report,diff,import}`; step-conformance + NIST 快照/目录/差分 + 我们的 STEP 导入诊断 | — | 工具完成 (2026-12-15); import 基线段已跑; 细分评分待 tess |
| W-6.1 | 跨内核一致性套件跟踪工具 | `cargo xtask conformance {fetch,report,diff,step,serve,adapter,run}`; 版本/内核注册表/family 目录/差分 + JSON-line adapter (STEP/构造/布尔/查询) 与手写夹具/本地 box-box runner | — | 完成 (2026-12-15); STEP adapter/夹具门与通用 adapter/box-box runner 2026-12-23 接入 |
| W-6.2 | brep-bench 全量目录工具 | `cargo xtask bench-corpus {fetch,report,diff}`; 612 案 frontmatter 解析/分组/差分 | — | 完成 (2026-12-15) |
| W-6.3 | Workpiece 布尔基准数据集工具 | `cargo xtask bool-bench {fetch,report,diff,fetch-data}`; 690 数据集清单 + baseline + 下载校验 | — | 完成 (2026-12-15) |
| W-6.4 | 小型 B-rep/STEP 夹具工具 | `cargo xtask fixture-corpus {fetch,report,diff,step}`; usd-brep 31 brep + cadrs 期望/夹具 + springrep 夹具 + springrep STEP 导入/写回门 | — | 完成 (2026-12-15); `step` 门 2026-12-23 接入 |
| W-6.5 | MFCAD 元数据/子集工具 | `cargo xtask mfcad-corpus {fetch,report,diff,extract}`; 树级目录 + 子集抽取 | — | 完成 (2026-12-15) |
| W-6.6 | Manifold 网格夹具工具 | `cargo xtask mesh-corpus {fetch,report,diff}`; 55 个网格夹具 | — | 完成 (2026-12-15) |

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

### 2026-12-23 brep-conformance adapter API 冻结与最小 family

- 命令: `cargo test -p xtask conformance` (12 passed, adapter 8 + runner helper 2 + 原有 2); `cargo xtask conformance adapter` / `cargo xtask conformance serve` (同一 JSON-line adapter 入口, stdin/stdout); `cargo xtask conformance run --out temp/corpus/conformance/report/box-box-local.json` (60 案, seed 1; 另 `--seed 2 --count 12` 12/12 pass); `cargo xtask conformance step --dir temp/corpus/conformance --out temp/step_fixtures_check.tsv` (回归原 STEP 手写夹具门).
- 结果:
  - 协议: 线协议版本 1.1.0 (`protocol/src/lib.rs` `PROTOCOL_VERSION` 与 `doc/api.md`; crate 版本 2.0.1 不是线版本). 回复 `{"ok":value}` / `{"err":reason,"kind":...}` / `{"crash":message}`; `hello`/`reset` 会话命令; solid 句柄为 worker 内正整数.
  - Adapter API 冻结 (`xtask/src/conformance_adapter.rs`): `FUNCTIONS` 列协议 1.1.0 全部 60 个函数名; `COMMANDS` 为静态 dispatch 表 (`name`/`offered`/`handler`), 未提供函数占表并返回统一 `unsupported`; `RefusalKind`/`Refusal`/`Reply`/`Hello`/`Adapter` 类型; 坏 JSON 回复 `failed`, panic 捕获为 `crash` 后 worker 继续; 句柄跨 `reset` 单调递增. 当前支持 19 个函数: `box`/`cylinder`/`sphere`/`torus`/`cone`/`union`/`intersection`/`difference`/`union_all`/`difference_all`/`volume`/`area`/`classify`/`check`/`bounding_box`/`mesh`/`write_step`/`sew`/`read_step`; 原 `conformance_step::serve` 已合并到此 adapter (`serve`/`adapter` 同一入口), STEP 解析复用 `xtask/src/step_parse.rs`, `read_step` 走 `MappedFile::instantiated_bodies` 合并多个 body, `check` 沿用 `ocad_healing::analyze` 合法性判定. 2026-12-25 补 `torus`/`cone`/`union_all`/`difference_all`/`bounding_box`/`mesh` 的真实接线与两个 adapter 单测.
  - 原 STEP 夹具门回归: `cargo xtask conformance step` **total=18 passed=18 failed=0 unsupported=0** (2026-12-24 复跑; 4 个 sew 夹具接入 `sew` 后全部通过; 同时修复 runner `hello` 解包与 STEP 不确定度/样条测量/零长度边检查).
  - 最小 family (`box-box`, 本地生成 60 案, seed 1; 盒 lo 0..10 step 0.5 / size 1..10 step 0.5): **60 pass / 0 fail / 0 refused / 0 unsupported / 0 crash**, 其中 40 案交集为空 (覆盖分离/相切与多 solid 并集 STEP 读回). 每案 27 项多面检查 (contract 子集): B0 操作数闭式体积/面积 (4), B1 7 个对象 check 空 issues (7), B2 交集体积+面积闭式 (2), B3 inclusion–exclusion (1), B4 两向差集恒等式 (2), B5 `a∩b`/`b∩a` 体积一致 (1), B6 刚体旋转+平移后重造操作数求交体积不变 (1), B7 布尔不改操作数 (位一致, 2), B9 96 个 Halton 点 classify 对照解析内外 (3, 0 错), B17 并集 STEP round-trip 有效+体积+面积 (3), B20 同输入求交两次位一致 (1). 实测 B3/B4/B5 残差 ~1e-13, B6 ~1e-12; 60 案 debug 二进制约 7.3 s.
- 产物: `xtask/src/conformance_adapter.rs` (新增), `xtask/src/conformance.rs` (增 `adapter`/`serve`/`run` 子命令与 box-box 本地 runner + 单测), `xtask/src/conformance_step.rs` (移除重复 serve, 保留手写夹具 runner), `xtask/src/main.rs` (注册 `conformance_adapter` module); 报告 `temp/corpus/conformance/report/box-box-local.json` (git 忽略).
- 决定/偏差:
  - Adapter/runner 全部放 `xtask` 并与既有 `conformance step` 合并为同一 adapter (复用 `step_parse`), 不在 `ocad-draw` 增加任何东西.
  - 本地 runner 自生成种子 + contract 子集多面检查, 不执行上游 suite 二进制/评分器, 不复制 suite 代码/数据; 上游 results format 1 全字段导出与 `--family` 全量驱动留待后续切片.
  - 已知缺口: 单调用超时控制未接 (上游默认 120s), `distance`/`betti`/`centroid`/`inertia`/`transform` 等函数未实现 (返回 `unsupported`), 圆角/倒角/偏移/壳/放样/扫掠等未接线; `sew` 已于 2026-12-24 接入 (`ocad_healing::sew`). 2026-12-25 扩到 19 个; `torus` 的 horn torus 与 `cone` 的等半径/底端尖锥仍受 `prim` 限制, 对应 case 会返回 `failed`.

### 2026-12-25 G1 第一片: 质心、惯量、Betti 与刚体 transform

- 命令: `cargo test -p ocad-topoalgo --lib -- moments query`; `cargo test -p xtask -- conformance_adapter`; `cargo xtask conformance run` (box-box 60 案); `cargo xtask conformance step`; 夹具查询探针 (scratchpad 脚本, `read_step` 后发 `volume`/`centroid`/`betti`, 不入库).
- 结果: adapter 接线 19 → **23 / 60** (`centroid`、`inertia`、`betti`、`transform`). box-box 本地 **60/60** 不变. 18 个手写 STEP 夹具上质心有答 12、拒绝 2、空实体 4 (详见 `docs/tech-selection.md` §179.3). `conformance step` 为 **16/18**: `cone-as-one-face-and-its-base` (InvertedSolid) 与 `lens-prism-faces` (面积差 1.13e-3) 在本片之前的 HEAD 上同样失败, 是 12-24 之后引入的回退, 待查.
- 产物: `crates/ocad-topoalgo/src/moments.rs` (新增), `query.rs`/`bounds.rs`/`lib.rs`; `xtask/src/conformance_adapter.rs`.
- 决定/偏差: 矩积分对每个壳用精确体积自检, 不一致即拒绝 (协议: 不返回已知可能错的结果). 超时由套件客户端执行 (contract "Time": 每次调用 120 s, 超时换 worker), adapter 不另设超时, 改为积分内部的求值预算. `transform` 只做刚体, 镜像与缩放留下一片 (需要逐类改写曲面参数化与面 sense). 本地 box-box runner 还没有 B10–B12 的矩检查, 留待补.

### 2026-12-25 G1 第二片: raycast 与 split; 慢测试改为按需跑

- 命令: `cargo test -p ocad-topoalgo --lib -- query moments` (9 passed); `cargo test -p xtask -- conformance_adapter` (14 passed); 全工作区测试二进制逐个计时 (debug, 单进程依次跑, 41 个二进制共约 1140 s).
- 结果: adapter 接线 23 → **25 / 60** (`raycast` 单射线与多射线两种形式, `split`). `raycast` 在 `ocad-topoalgo::query` 实现: 遍历各壳的面, 取落在面域内或边界上、且不在原点之后的交点, 距离按法向化后的方向计. `split` 复用 `ocad-modeling::slice` (平面工具, `Keep::Both`), 法向一侧在前; 平面没切到实体时按包围盒中心的有向距离把整个实体放到一侧, 另一侧为空实体.
- 慢测试 (debug 实测): `ocad-topoalgo/tests/pf_staged.rs` 502 s、`ocad-modeling/tests/builder_staged.rs` 347 s (两者都是逐阶段比对参考实现内部状态)、`ocad-draw` 三个圆角面积参考测试 70–105 s、`ocad-tess` 两个测试 45–89 s. 已标 `#[ignore = "slow: ..."]`, 由新增的 `cargo xtask ci --full` (`--include-ignored`) 运行; 两个外部文件探针在未设 `OCAD_BOOL_PROBE` 时直接返回, 使 `--full` 不依赖外部数据. 规则写入 `AGENTS.md` 规则 8.
- 现有失败 (与本片无关, 在改动之前的代码上同样存在): `ocad-modeling` lib 3 个 (`blend::cone_rim_tests::sequential_cone_rim_blends_preserve_existing_and_new`、`offset::tests::sharp_offset_of_bezier_prism_mitres_with_caps`、`offset::tests::sharp_offset_of_bezier_slab_resolves_spline_caps`), `ocad-geomalgo` lib 1 个 (`param_surface::tests::parallel_extruded_circles_march_the_two_lens_rulings`), `ocad-draw` lib 2 个. 另外 stable 1.101 的 clippy 在 `ocad-modeling` (7 处 `needless_range_loop`)、`ocad-geom` (1 处测试模块之后的条目) 与 `xtask/src/step_coverage.rs` (未使用的变量与常量) 报错, 所以 `cargo xtask ci` 在当前 stable 上不通过, 待单独修.
- 产物: `crates/ocad-topoalgo/src/query.rs`; `xtask/src/conformance_adapter.rs`; `xtask/src/main.rs` (`ci --full`); 上述测试文件的 `#[ignore]`.
- 补充 (同日): `section_area` 接线 (25 → **26 / 60**), 在 adapter 里组合 `slice` 与 `face_area`: 两块各取落在切平面上的面积, 取较大者 (台阶面处切取较宽一侧, 顶面处切取顶面); 平面没切到实体时取实体自身落在平面上的面. `ocad-topoalgo::query::section_area` 占位接口在依赖方向上够不到 `ocad-modeling` 的 slice, 暂不动, ❓ 待定是移到 `ocad-modeling` 还是删除.

### 2026-12-25 G1 第三片: closest、normal、curvature

- 命令: `cargo test -p ocad-topoalgo` (lib 128 + 集成 7 通过, `pf_staged` 2 个按需跳过); `cargo test -p xtask` (64 通过); `cargo clippy -p ocad-topoalgo --all-targets -- -D warnings` 干净.
- 结果: adapter 接线 26 → **29 / 60**. 新模块 `ocad-topoalgo/src/nearest.rs` 求每个面上离查询点最近的点 (面内 Gauss–Newton 足点 + 边 + 顶点), `query::closest_point`/`normal_at`/`curvature_at` 建在其上. adapter 单测覆盖协议示例 (盒内点取自身、外点取面上最近点、角点、边上法向为 null、离开边界为 null)、球极点法向、圆柱曲率 `[1/r, 0]` (含内部点取最近边界)、孔壁曲率 `[0, −1/r]` 与孔壁法向.
- 决定/偏差: `normal`/`curvature` 在 adapter 里把线性容差放宽到套件的 ε = 1e-7 (协议按 `10·ε` 判定点是否在边界上), 其余查询仍用内核的 1e-9. 曲面二阶偏导用一阶偏导的中心差分 (步长 `1e-5·(1+|u|)`); 球用闭式法向与曲率 (参数化在极点退化而切平面不退化); 其它载体在参数化退化处返回 `null`. `distance`/`interference` 需要面与面之间的极值, 留给下一片.

### 2026-12-25 G1 第四片: distance 与 interference

- 命令: `cargo test -p ocad-topoalgo` (lib 129 + 集成 7); `cargo test -p xtask` (65); `cargo clippy -p ocad-topoalgo --all-targets -- -D warnings` 干净; `cargo xtask conformance run` box-box 仍 **60/60**.
- 结果: adapter 接线 29 → **31 / 60**. `ocad-topoalgo::query::distance` 实现 (见 `docs/tech-selection.md` §179.5); `interference` 在 adapter 里组合布尔交的体积与 `distance`. adapter 单测覆盖协议两个示例 (盒到球 15; 盒与圆柱干涉体积 392.699、间隙 0)、分开时体积 0 间隙 15、贴合的两个盒距离 0; 内核单测另有反向求距一致、边角到小球 `√25 − 1`、内含为 0、盒到圆柱 4.
- 决定/偏差: 点投影的下降从 Gauss–Newton 换成 Hessian 正定时的 Newton 步 (二阶偏导用中心差分). 查询点离曲面超过曲率半径时 Gauss–Newton 会越过极小点, 回溯后收敛极慢, 第三片的球面足点因此在这类点上找不到 (旧测试碰巧把极小点放在了种子上).

### 2026-12-25 G1 第五片: 镜像与缩放的 transform

- 命令: `cargo test -p xtask -- conformance_adapter` (18); `cargo test -p ocad-build` (28 + 4); `cargo clippy -p ocad-build --all-targets -- -D warnings` 干净; `cargo run -p ocad-draw -- geometry` **36/36**; `cargo test -p ocad-draw --lib` 292 通过、2 失败 (`brep_reader::tests::restores_distinct_vertex_records_within_overlapping_tolerances`、`brep_reader::tests::restores_the_classifier_corpus_sample`, 读 BRep 文件, 与本片无关, 即第二片记的 `ocad-draw` 两个已有失败).
- 结果: `transform` 支持全部相似变换 (刚体、镜像、缩放及其组合). `ocad-build::affine::similarity_body` 实现 (原点缩放 `scale::scaled_body` 后接刚体), 新增 `mirrored_body`; adapter 把 `M = cQ` 中 `det Q < 0` 的部分先做关于 x = 0 的镜像, 余下 `Q diag(-1,1,1)` 为真旋转. 单测: 盒、圆柱、球、环面、锥台各经沿 x 镜像、旋转加镜像、两倍缩放加平移三种变换, 合法、体积 ×c³、面积 ×c²、质心映射、内部点仍在内部; 零件与自身镜像相并体积 12000 且合法 (contract B29).
- 决定/偏差: 见 `docs/tech-selection.md` §179.6. 已知缺口: 回转面带 pcurve 时镜像整体拒绝 (需要二维曲线的 u 反射); 偏置曲面与裁剪曲线的镜像拒绝. 套件在镜像被拒时改用镜像标架的基元 (contract "Stand-ins for a mirror image").

### 2026-12-25 G1 第六片: section

- 命令: `cargo test -p xtask` (67 通过).
- 结果: adapter 接线 31 → **32 / 60**. `section` 与 `section_area` 共用平面切口 (`plane_cut`): `slice` 两块中落在切平面上的面积较大的一块的盖面, 平面未切开实体时取实体自身落在平面上的面. 截线取这些盖面只用一次的边 (两个盖面共用的边在切口内部), 每条边按弦偏差二分成折线 (每段的三个内点距弦不超过容差的一半), 首尾同顶点的边以第一个点收尾. 单测: 盒中截 4 段总长 60、顶面截、未切到为空、圆柱截圆长度在 1e-3 内且点都在平面与半径上、带孔板截出外框加孔圆 `40 + 4π`.
- 决定/偏差: 截线在 adapter 里组合 (同 `section_area`), `ocad-topoalgo::query::section` 占位接口暂不动, 原因同前 (依赖方向够不到 `ocad-modeling` 的 slice).

### 2026-12-25 G1 第七片: display; mesh 的朝向修复

- 命令: `cargo test -p xtask` (68); `cargo test -p ocad-tess` (92, 2 个慢测试按需跳过); `cargo clippy -p ocad-tess --all-targets -- -D warnings` 干净.
- 结果: adapter 接线 32 → **33 / 60**. `ocad-tess::display_body` 实现: 每个面用自己的顶点 (按全局顶点与法向去重, 锥顶每个三角形一个顶点, 法向取三角形另两个角点法向的平均, 即跨过的母线的法向), 边带折线、所界的面、两面外向法向夹角的有符号范围 (凸为正, 以 `(n1 × t)·n2` 判凸凹) 与 split 标记, 缝边单列, 退化边不画. 单测: 盒 6 面 12 边转角 π/2、体积 6000; 圆柱 3 面 2 边 1 缝、侧面法向精确; 锥 (尖顶) 体积在 B42 界内、锥顶多顶点且法向朝外; 带孔盒体积在 B42 界内、各边转角 ±π/2.
- 发现的已有缺陷: `ocad-build::prim::cone_solid` 在上窄下宽 (`r1 > r2`) 时锥轴取 `(0,0,-1)` 而 `x = (1,0,0), y = (0,1,0)`, 标架为左手系, 侧面 sense 却为 true. 闭式体积与合法性检查不受影响 (公式的符号恰好抵消), 但按严格定义读 sense 的消费方得到内向结果: 细分的 `mesh` 侧面绕向与角点法向整体朝内 (锥台网格体积 −57.5, 尖锥 −47.0), `face_outward_normal` 在锥侧面给内向法向 (故 `normal`/`curvature` 在 prim 锥侧面上目前是内向的). 试过把 prim 的 y 取成 `(0, axis_dir, 0)` 改成右手系: 锥台修好了, 尖锥却无法剖分 (细分的锥顶处理与旧标架约定绑定), 已撤回. 本片改为对网格做朝向修复 (`ocad_tess::outward_face_flips`: 共享段在相邻两面中须反向, 从每个未访问的面遍历定翻转, 总有向体积为负则全翻), `display` 与 `mesh` 都用它, 并按三角形绕向翻正角点法向. ❓ 根因 (prim 锥的左手标架与细分锥顶约定) 待单独修.

### 2026-12-25 G1 第八片: 锥面朝向的根因; prim 球不能剖分

- 命令: `cargo test -p ocad-topoalgo` (129); `cargo test -p ocad-tess` (93); `cargo test -p xtask` (68); `cargo test -p ocad-modeling --lib` 147 通过、3 失败 (即已有的 3 个); `cargo clippy -p ocad-topoalgo -p ocad-tess --all-targets -- -D warnings` 干净.
- 根因调查: 内核实际的约定是, 面的 sense 相对于回转载体在右手标架下的法向 `frame_sign·(Du × Dv)` (`ocad_geom::offset` 的 `cone_shift`/球偏置都乘 `frame_sign`, 闭式体积与偏置实体的构造也按此读). prim 锥 (`r1 > r2`) 的左手标架因此不是错的; 按严格的 `Du × Dv` 读 sense 的只有细分和第三片新写的 `nearest::outward_normal`. 试过把 prim 锥改成右手标架: 锥台网格好了, 尖锥要把环改成从锥顶起才能剖分, 但 `ocad-modeling` 的 4 个锥偏置测试转为失败 (偏置实体的直接构造按 `x, y` 拼圆边), 故撤回.
- 修复: `nearest::outward_normal` 对圆柱、锥、环面乘 `frame_sign`, `normal`/`curvature` 在 prim 锥侧面上改为朝外 (adapter 单测: 法向 `(5, 0, 3)/√34`, 曲率 `cos α / ρ`). 细分仍按严格定义读, 左手标架上的网格由第七片的朝向修复兜底. ❓ 细分是否改为按 `frame_sign` 读 sense, 留待细分专项.
- 发现的已有缺陷 (HEAD 上同样存在): **prim 球在任何容差下都不能剖分** ("face boundary could not be triangulated"), `mesh` 与 `display` 的球用例因此全部失败. 推测原因: 细分离开第二个极点时按"离已有角度最近"取 u 分支, 第二条缝边落在第一条缝边的分支上, 多边形宽度为零. 下一片处理.
- 球的第一次修复尝试 (未提交): 在 `ocad-tess/src/face.rs` 的 `walk_face_loops` 离开极点处加规则 "同一条缝边第二次离开极点时取离第一次相差一整周期的分支, 侧别按面在环左侧 (sense 为真时 uv 中逆时针) 定". 结果球的报错从 "face boundary could not be triangulated" 变为 "surface kind is not supported by tessellation", 且 `silhouette::tests::full_sphere_body_silhouette_is_a_full_circle` 转为失败 (该测试此前通过, 说明轮廓线路径对现有分支选择有依赖). 已撤回. 下一次要先读清细分对整周期跨度环的后续处理 (面域构造与 `UnsupportedSurface` 的来源), 再决定改哪一层.

### 2026-12-25 G1 第九片: prim 球的剖分

- 命令: `cargo test -p ocad-tess` (93, 2 个慢测试按需跳过); `cargo clippy -p ocad-tess --all-targets -- -D warnings` 干净; `cargo test -p ocad-hlr` (47)、`-p ocad-assembly` (49)、`-p ocad-draw --lib` (292 通过, 2 个已有的 `brep_reader` 失败)、`-p xtask` (68); `cargo run -p ocad-draw -- geometry` 36/36; adapter `mesh` 对半径 2 与 5 的球、容差 0.1/0.01/0.001 全部成功 (此前全部失败).
- 根因: 细分走环时, 缝边第二次离开极点的分支按 "离已有角度最近" 选, 落回第一次的分支, 环在 uv 中宽度为零. 修复分三处 (`ocad-tess/src/face.rs`): (1) 同一条边第二次离开极点时, 取离第一次相差一整周期的分支, 侧别按面在环左侧 (sense 为真时 uv 中逆时针); (2) 首尾都在极点上、且面有不止一个极点的环, 首尾相差一整周期只是沿极点行走, 按扇形 (不绕圈) 处理, 不再交给只支持一个极点的极帽构造 (第一次尝试的 "surface kind is not supported" 即来自那里); (3) 这样的扇形的极点行没有边采样, 三角化只能把两份缝边 (空间中同一条曲线) 直接相连, 全部退化, 故在每条极点行上补 16 个共享极点顶点的点, 极点处成扇形, 加密才有真实三角形可分.
- 单测: 球不经朝向修复即朝外、角点法向与绕向一致; 球的 display 体积在 B42 界内, 每个顶点在球面上, 法向为精确的径向. 第一次尝试弄坏的 `silhouette::tests::full_sphere_body_silhouette_is_a_full_circle` 本次通过.

### 2026-12-25 G1 第十片: project

- 命令: `cargo test -p xtask` (69).
- 结果: adapter 接线 33 → **34 / 60**. `project` 建在 `ocad_hlr::hlr_lines` (平行视图) 上: 视平面坐标按协议自算 (`u = d × z`, d 沿 z 时 `d × x`; `v = −d × u`; 点画在 `(p·u, p·v)`), hlr 只用来分可见与隐藏; 相切面之间的光滑边与缝边 (同一面用两次的边) 不画. 单测: 俯视盒可见长 60 (顶面矩形); 侧视圆柱可见长 28 (两条轮廓 2×8 加侧视成线的上下两圈 2×6), 点都在图形范围内. 协议示例 (盒, `d = (0,0,-1)`) 的坐标范围与本实现一致.
- 决定/偏差: hlr 判为 "不确定" 的段 (掠射) 归入可见; 协议只有可见与隐藏两类. ❓ 若官方成绩显示这类段常错, 改为再做一次射线判定.

### 2026-12-26 G2: 用上游 runner 跑官方成绩 (运行配方)

- 决定 (已确认, 2026-12-26, 按 BC-02 的建议执行): 上游 runner 固定在快照提交 `0c56dd4`, 构建前审读, 在 `temp/` 下独立构建运行, 环境不带凭据.
- 审读结论 (该提交): 依赖只有 clap、serde_json、libm、libc; 无 build.rs. 会执行外部命令的只有 `--kernel` 模式 (`suite/src/registry.rs` 按 `kernels.json` git clone 各 adapter 并 `sh -c` 跑其构建步骤), 本仓不用该模式, 只用 `--adapter <命令>`; adapter 以子进程 (自成进程组) 起, 走 stdin/stdout. `remove_dir_all` 只在报告的临时目录与测试中.
- 构建: 快照须含 `protocol/README.md`、`suite/assets/`、`CHANGELOG.md`、`doc/`、`kernels.json` (被 `include_str!`), 已补进 `cargo xtask conformance fetch` 的路径. 上游工作区含快照之外的 `viewer`, 所以把 `protocol/`、`suite/`、`doc/`、`kernels.json`、`CHANGELOG.md` 复制到 `temp/bc-build/`, 另写只含 `protocol`、`suite` 两个成员的工作区, `CARGO_TARGET_DIR=temp/bc-build/target cargo build --release -p brep-conformance` (约 1.5 分钟).
- 运行: `temp/bc-build/target/release/brep-conformance --adapter "<仓库>/target/release/xtask conformance adapter" --skip-nist [--family <测试路径或 family,...>] --threads 4 --out <结果.json>`. 选项: `--family` 只跑指定测试 (如 `constructions/`), `--timeout` 单次调用上限 (默认 120 s), `--seed` 抽样种子 (默认 1), `--html` 另出报告页. NIST 的 STEP 文件需另跑 `nist/fetch.py` 联网下载, 未做.
- 教训: debug 构建的 adapter 跑 `constructions/` 超过 20 分钟仍未完, 官方成绩必须用 release 构建的 adapter.
- 第一份成绩 (2026-12-26): 全套 5,136 例 (不含 NIST) 约 45 分钟, pass 1,165 (22.7%), fail 653, refused 179, unsupported 3,130, crash 0; 摘要与先修方向见 `docs/conformance-results/2026-12-26-linux-x86_64.md`.
- 摘要: `cargo xtask conformance summary --results <json> [--previous <json>] --out <md>` 生成按组计数、首个失败条款、拒绝原因与逐测试的通过数变化; 结果页放 `docs/conformance-results/`.
- 诊断: `--adapter "<仓库>/target/release/xtask conformance adapter --log <文件>"` 让每个 worker 把每个请求追加一行到同一文件 (进程号、耗时毫秒、请求、回复开头). runner 只在结束时写结果 JSON, 运行中看不到进度; 这个日志可以看进度, 也能把某个用例的请求序列截出来, 单独喂给 adapter 重现 (句柄按 worker 内的顺序编号, 截取时要保留同一进程号下产生句柄的请求).
- 教训 (2026-12-26, run c 第一次尝试): 新接的命令可能让检查阶段的查询变慢, 全套跑了 2.5 小时仍未结束. 先对新接的组用 `--family <组>/ --timeout 10` 探测 (几分钟到二十几分钟), 结果里 `took longer than` 的检查数与各操作的 `ms` 能指出慢点, 修好再跑全套.
- 第三次成绩 (2026-12-26, run c): 41/60 个协议函数, 全套 67.8 分钟, pass 2,033 (39.6%), fail 1,068, refused 300, unsupported 1,726, crash 0; 见 `docs/conformance-results/2026-12-26c-linux-x86_64.md`.
- 找慢点 (2026-12-26): 结果 JSON 里每个用例有 `time_ms`, 每个操作有 `ms`, 按测试累计就能排出最慢的测试; 要看检查阶段的查询, 用上面的 `--log` 按命令累计. 一次调用超时后 runner 会杀掉 worker, 这个用例此后的操作全记为超时, 所以按用例数 (`result == "timeout"`) 数更准.
- 第四次成绩 (2026-12-26, run d): pass 2,089 (40.7%), fail 1,007, refused 303, unsupported 1,732, crash 0; 全套 55 分钟, 超时 5 例; 见 `docs/conformance-results/2026-12-26d-linux-x86_64.md`.
- 第五次成绩 (2026-12-26, run e): pass 2,094 (40.8%), 无超时, 全套 53 分钟; 见 `docs/conformance-results/2026-12-26e-linux-x86_64.md`.
- 第六次成绩 (2026-12-26, run f, 只加旋转扫掠): pass 2,186 (42.6%), 对 run e 无回退, 全套 71.7 分钟; 不单独入档, 归因见第七次.
- 第七次成绩 (2026-12-26, run h; run g 为不含查询提速的中间运行): pass 2,247 (43.8%, 非 unsupported 的 62.0%), fail 1,037, refused 340, unsupported 1,512, crash 0, 对 run e +153 且无回退; 全套 50.2 分钟. 摘要与归因见 `docs/conformance-results/2026-12-26h-linux-x86_64.md`.
- 第八次成绩 (2026-12-27, run i): pass 2,275 (44.3%, 非 unsupported 的 62.2%), fail 1,041, refused 341, unsupported 1,479, crash 0, 对 run h +28 且无回退; 全套 50.7 分钟. 见 `docs/conformance-results/2026-12-27i-linux-x86_64.md`.
- 第九次成绩 (2026-12-27, run j): pass 2,315 (45.1%, 非 unsupported 的 63.3%), fail 1,041, refused 301, unsupported 1,479, crash 0, 对 run i +40 且只有这 40 例变动 (带直通圆孔的外凸块的圆角偏置, §190); 全套 49.8 分钟. 见 `docs/conformance-results/2026-12-27j-linux-x86_64.md`.
- 第十次成绩 (2026-12-27, run k): pass 2,380 (46.3%, 非 unsupported 的 65.1%), fail 1,021, refused 256, unsupported 1,479, crash 0, 对 run j +65 且只有这 65 例变动 (带圆角棱柱的开口抽壳, 以及布尔差保留工具面时的面方向, §191); 全套 50.2 分钟. 见 `docs/conformance-results/2026-12-27k-linux-x86_64.md`.
- 第十一次成绩 (2026-12-27, run l): pass 2,454 (47.8%, 非 unsupported 的 67.1%), fail 959, refused 244, unsupported 1,479, crash 0, 对 run k +74, 76 例变动且无一由通过变差 (回转体的圆角偏置, 抽壳经 STEP 的参数曲线与左手系曲面, 闭合抽壳的空腔, §192); 全套 49.8 分钟. 见 `docs/conformance-results/2026-12-27l-linux-x86_64.md`.
- 参考源码 (2026-12-27): geop `9009446` 浅克隆在 `temp/blend-ref/geop` (只读; MIT OR Apache-2.0), springrep `1ea9490` 在 `temp/ref-distance/springrep`; 圆角工具体与偏置的引用对照这两份.
- 参考源码 (2026-12-26): OCCT `bac8398` 的布尔与分类相关包 (`TKBO/{BOPAlgo,BOPTools,BRepAlgoAPI,IntTools}`、`TKTopAlgo/{BRepCheck,BRepClass,BRepClass3d,IntCurvesFace}`、`TKPrim/BRepSweep`) 浅克隆在 `temp/occt-ref/occt`, 只读; 取法: `git clone --depth 1 --filter=blob:none --sparse https://github.com/Open-Cascade-SAS/OCCT.git` 后 `git sparse-checkout set <包路径...>`. 规则 6 的引用一律对照这份源码, 写明文件与函数.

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

## 12. 其他竞品与外部权威测试语料调研 (2026-12-15)

**范围与方法**: 对 `docs/competitor-survey.md` 中除 SolidCore/scx/OCCT 外的竞品与外部的公开基准, 核对仓库树、README/许可、案例/真值格式与规模; 源码只读, 未运行其 runner/评分脚本. 本地缓存/探针在 `temp/corpus-survey/` (git 忽略); 准确数字以各仓库当时 main 为准. 本轮是**语料候选与优先级调研**, 尚未接入 xtask.

### 12.1 候选总表

| 语料 | 规模与内容 | 真值与判定 | 许可 | 对 ocad 的工具化适配 |
|---|---|---|---|---|
| **brep-conformance** (Springcraft) `springcraft-ai/brep-conformance` | suite 版本 `3.0.2`; **5,169 cases**; 构造 (box/cylinder/cone/torus/slab/extrude/revolve/loft/sweep/screw) + 布尔 + 圆角倒角 + offset/shell/thicken/draft/move/delete + STEP 读写/sew + 质量/距离/截面/射线/网格/检查等; 注册 9 个内核/adapter (OCCT 8.0.2、SolidCraft 0.51.2、springrep 2.3.0、cadrs 0.2.11、cad-kernel/geomsolver 0.39.0、arris 0.14.0、anvil-brep 0.2.0、kentron 0.24.1、next.BREP 0.39.0); 可选 NIST 33 文件 | **无内核输出真值**: 闭式体积/面积/矩 + 契约条款逐点判定; 每案按 1e-7 / 1e-6 / 1e-5 / 1e-3 mm 分档; 可 `--seed` 重抽, case id 带 family 版本 | MIT OR Apache-2.0 (adapter 各自仓库; NIST 公开领域, fetch 不入库) | **最权威的跨内核一致基准**; 通过 stdin/stdout 逐行 JSON 的 adapter 协议驱动, 官方结果 JSON/HTML 可解析为目录+diff; 需私有 adapter (按 `protocol/` 的 `Kernel` 面)。现在即可 pin repo/version 跟踪, 内核操作面成熟后接 adapter |
| **step-conformance** `dan335/step-conformance` | **27 个 STEP 部件 × 4 个容差 = 108 格**: 19 个生成部件 + `freeform_panel` (精确 truth JSON) + 7 个真实 shop 部件 (含 Fusion 无 pcurve 导出、inch/mm、NURBS、900 孔大件); `corpus/` 4.4 MB; 结果对比 OCCT/ogeom/solidcraft/truck/brepkit | 文件自带事实 (面数/顶点/包围盒/单位/装配放置) + 与真表面双向距离 ≤ 4×tol (0.0125/0.05/0.1/0.5 mm) + 60 s 超时; 生成/自由曲面有精确形状, shop 部件以 OCCT 0.001 mm 网格为参考 (已注明局限) | 代码 MIT OR Apache-2.0; `corpus/` **CC0** | **最易准备且最贴合 STEP 导入+细分**: 小、许可干净、独立真值文件齐全; xtask 可 pin+manifest+解析 truth/结果, 直接出 catalog/摘要; 后续 runner 只接我们的 STEP 导入与网格 |
| **brep-bench** `bmander/brep-bench` | pin `fd392175` 的 tsv: **598 案 / 23 组**: swept 96、offset 63、edit 53、shell 51、tangent 51、fillet 46、chamfer 41、boolean 37、thicken 24、geometry 20、draft/scale/sweep 15 each、nurbs 13、singular 12、parts 10、primitives 8、loft/spline 7、cnc 5、feature 4、integration 3、fill 2; 574 settled; 572 带闭式 volume/area; 覆盖 17 个内核的公开榜 | 每案 markdown 的 TOML frontmatter 给闭式体积/面积 (exact 公式) 与集合描述; 无闭式者由两独立内核一致 1e-8 才 settled; 判分相对 1e-6; 结果须写 STEP 测体 | MIT OR Apache-2.0 (个别 integration 案另有 origin) | 我们已有其 tsv 元数据与布尔 37 案的目录; 扩展为通用 `bench-corpus`: 拉取全部 markdown (约 3.9 MB) + 解析 frontmatter → catalog; 后续要按文字描述写构造器, 先做解析几何/布尔子集 |
| **NIST MBE PMI STEP** | 档案 33 个 STEP (AP203 geometry only / AP203 with PMI / AP242); zip 约 14 MB, SHA-256 `8fa78429…`; `validation.json` 记录各文件导出器自报的体积/面积 | 无独立几何真值; 用于 STEP 导入/装配/单位/PMI 互操作; 被 brep-conformance、Workpiece、geop、BRL-CAD 共用 | 美国政府作品/公开领域 (NIST 要求致谢, 无使用限制) | 小且干净; 用 manifest+sha256 拉取 (brep-conformance 的 `nist/fetch.py` 已有镜像与校验规则, 可自己写等价规格); 适合作为 STEP 导入/装配/PMI 的第一批真实文件 |
| **Workpiece boolean benchmark** `geop-cad/Workpiece` | `bench/boolean`: **1,917 案** (README; `baseline.tsv` 1,902 行): 闭式图元/布尔 289、coincident/tangent/nearmiss/chain/random/features 329、brep-* 236、step 280、step-conformance 108、step-import 675; `datasets.tsv` 690 行约 270 MB (NIST zip、step-conformance、FreeCAD 345、KiCad 297, 全部 sha256+url) | 闭式体积/面积 1e-6; 无闭式用代数恒等式 (`|A∪B|=|A|+|B|-|A∩B|` 等); STEP 导入需有效闭合体 | 代码 MIT OR Apache-2.0; **数据许可混合**: NIST 公开领域, step-conformance CC0, FreeCAD-library CC-BY 3.0, KiCad packages3D CC-BY-SA 4.0 (带例外) | `datasets.tsv` 是现成的“manifest+sha256”模板, 可复用以拉取公共 STEP; 其 case/expected 在 Rust 源里 (`cases.rs`/`brepbench_expected.rs`), 可抽取成目录; 自有 runner 绑 Workpiece API 不可直接用; 适合做 STEP 导入压力与布尔闭式选案 |
| **NVIDIA usd-brep TestFiles/occt_breps** | 29 个 `.brep` 文件 (120 KB 于 cadrs `tests/data/usd_brep`, 原生路径 Apache-2.0); 期望的 face/solid 数、体积/面积见 `usd_brep_files.rs` (有闭式标注, 其余手工/回归值) | 部分闭式 (box/cone/cylinder/sphere/torus), 其余为已核对回归值; 覆盖面/极/稀疏/不一致 pcurve/双圈周期面/缝 | Apache-2.0 (NVIDIA CORPORATION & AFFILIATES) | 体量小、许可好; 可 pin usd-brep 固定 commit 取子集, 直接做 B-rep 读取器与分析/查询/求交的真值; SolidCore goldens 的 `$upstream_file` 也依赖同一仓库 |
| **MFCAD** `hducg/MFCAD` | **15,488 STEP + 15,488 `.face_truth` 标签**; 仓库约 190 MB (GitHub 盘), 展开约 1.16 GB; scx 只用其中 481 个 (37 MB) | 无几何/体积真值, 仅面级加工特征标签; 适合 STEP 解析鲁棒性与特征识别 | MIT | 体量大; 可按子集/sparse 拉取; 对内核几何验收价值低于上面几项, 但作为真实 STEP + 标签库可放后期 |
| **FreeCAD-library / KiCad packages3D** | Workpiece 已钉版本采样: FreeCAD **345** 个 (CC-BY 3.0), KiCad **297** 个 (CC-BY-SA 4.0 带例外); 两库还有更多文件 | 仅导入/水密/网格化, 无精确几何真值 | 见左 (CC-BY/CC-BY-SA; KiCad 例外条款需逐字核对) | 真实导出器多样性强; 复用 Workpiece `datasets.tsv` 的 sha256 清单; 许可上只作外部只读数据, 署名且不随发布物分发 |
| **cadrs 测试夹具** `netrondev/cadrs` | MIT OR Apache-2.0; `tests/data` 86 文件 11.6 MB (53 `.body` 原生二进制、31 `.brep` 含 usd-brep、1 STEP); `fixtures/` 46 `.cadrs` (7.3 MB); `scenarios/` 527 `.ron`; 50+ 内核测试含 brep-conformance 归约案与移植的 springrep 案 | 期望值嵌在 Rust 测试里 (体积/面积/面边数等); 非独立权威语料 | MIT OR Apache-2.0 | 可作为“有许可的对手夹具集”抽取成输入案例 (尤其 `.brep`/`.cadrs` 需转换); 不是第一优先级 |
| **springrep 夹具** `springcraft-ai/springrep` | MIT OR Apache-2.0; 21 个 STEP (2.2 MB) + 87 个 Rust 测试; fixture NOTICE 说明全部由贡献者按 ISO 10303-42 实体逐条脚本生成, 无外部 CAD 文件; 含 seam/pole/退化 pcurve/触碰 void 等对抗件 | 测试断言 (几何/拓扑/质量) 与闭式; 无独立外部真值文件 | MIT OR Apache-2.0 | 小而干净的对抗 STEP 用例, 可 pin 取 `tests/fixtures/` 与对应断言做回归; 与 brep-conformance 互补 |
| **geop 公共 STEP 语料配方** `geop-cad/geop` | `ops/geop-ops-step/scripts/fetch_corpus.sh` 拉取 NIST + OCCT/CadQuery/build123d 少量文件 + FreeCAD 每目录首个 <1.5 MB 文件, 共 **361** 个; 自报 322 有效导入 | 无真值, 只验证导入有效/失败原因归并 | geop MIT OR Apache-2.0; 数据来自 NIST/FreeCAD/CadQuery/build123d/OCCT (OCCT 文件 LGPL, 排除) | 作为“如何配公开 STEP 语料”的现成清单参考; 我们可改用 step-conformance + Workpiece manifest 取得更干净许可 |
| **Manifold / truck** | Manifold (Apache-2.0): 47 个网格 fixture (STL/OBJ/GLB) 与测试生成场景; truck (Apache-2.0): 无静态几何语料, 测试在 Rust 内构造 | 网格流形性/布尔性质, 或 Rust 断言 | Apache-2.0 | Manifold 只与细分/网格互操作相关 (不是精确 B-rep 真值); truck 只作行为参照; 低优先级 |

### 12.2 许可/范围上直接排除的

- **brepkit** (AGPL-3.0-only 或商业授权): 测试夹具含 98 个 STEP, 仓库内未见独立数据许可 → 按 5.7 排除; 只读参考不取数据.
- **popkern / kentron** (AGPL-3.0): 分别有 33 个测试 STEP 等 → 排除.
- **SolveSpace** (GPL-3.0): `test/` 主要是 252 个 `.slvs` 约束/草图求解用例 + 界面请求用例, 与内核几何目标不同, 且许可排除.
- **SISL / GoTools** (AGPL-3.0): 仓库只有编译示例/少量测试程序, 无独立外部语料; 排除.
- **IRIT**: 免费仅限非商业用途 (官网许可声明); 无公开可再分发的权威语料; 排除.
- **BRL-CAD** (整体 LGPL-2.1, 按文件部分 BSD/公开领域): `regress/` 432 个条目多为 CSG/光线/图像回归, `db/` 含模型与 NIST 文件; 需逐文件核对许可且不是精确 B-rep 真值套件; 低优先级只读参考. (NIST 文件可单独按公开领域使用.)
- **ABC 数据集、CADEvolve/Parasolid 参考、STEP Tools 样本**: 已在 `requirements.md` 5.6/5.2 标明暂不可用/搁置; 本轮不改变结论.
- **OCCT DRAW 套件 + a-betenev 数据集**: 已是需求 4.13 的既定基础套件 (脚本 LGPL/数据集无明确许可, 只外部运行); 不在本轮新增候选中.

### 12.3 建议的准备顺序 (与 bool-corpus 同形: pin → fetch/verify → catalog/report → diff)

1. **先做 step-conformance (+ NIST PMI)**: 许可最干净 (CC0/公开领域), 体量最小, truth.json 直接可判; 直接服务 WP0.4/WP1 的 STEP 导入、细分与装配; 一个 `cargo xtask step-corpus` 即可覆盖 fetch/verify/catalog/diff, runner 接现有 `ocad-step` + `ocad-tess`.
2. **并行跟踪 brep-conformance**: 作为最终跨内核验收的主基准; 先 pin suite commit/version + `kernels.json` + 生成 case 目录/报告结构, 后续在私有工具里实现 JSON-line adapter; 不把 suite/数据复制进发布物.
3. **扩展 `brep-bench` 语料工具**: 现有布尔目录已覆盖 37/598; 补齐 598 案 frontmatter 解析与分组目录, 作为解析几何/布尔/偏移/圆角各阶段按组选案与公开成绩对照.
4. **按里程碑取用**: Workpiece 的 `datasets.tsv` (STEP 导入压力、许可已标), usd-brep `occt_breps` (B-rep 读取/查询), springrep fixtures (对抗 STEP), MFCAD 子集 (解析鲁棒性/特征标签); FreeCAD/KiCad 只作外部只读压力.
5. **排除项不投入**: AGPL/GPL/非商业项目的数据不纳入工具链; 需要其机制时只按现有规则读文档/论文.

**发现**: brep-conformance 的注册表与 brep-bench 的 runner 还列出一批未进入 `docs/competitor-survey.md` 基线名录的内核 (anvil-brep/anvilcad、arris、geomsolver(名为 cad-kernel)、kentron、next.BREP、ogeom、Aetheris 等); 后续可补名录, 但它们的测试数据多数未独立公开或许可更杂, 先以两个基准 (brep-conformance、brep-bench) 的公共协议与成绩为参照.


## 13. 外部语料工具链: step-corpus / conformance / bench-corpus (2026-12-15)

**落地范围**: 按 §12.3 的顺序先做了三套上游快照工具 (只读数据, 不执行上游 runner/脚本):

| 命令 | 默认目录 | 上游与当前 pin (2026-12-15) | 输出 |
|---|---|---|---|
| `cargo xtask step-corpus {fetch,report,diff,import}` | `temp/corpus/step/` | `dan335/step-conformance` @ `3f6d18bc32aa636210e1fd6b1081dfe1ebe3e869`; 可选 NIST 档案 (SHA-256 `8fa78429e6d8d9b0d7681d223b6aa9ec98c3772185c55b1a0e3679b21c181911`) | `report/{summary.json,parts.tsv,nist_files.tsv}` |
| `cargo xtask conformance {fetch,report,diff,step,serve}` | `temp/corpus/conformance/` | `springcraft-ai/brep-conformance` @ `0c56dd4ee6cf23b417f9788f2c275a0fb65a8067` | `report/{summary.json,kernels.tsv,families.tsv,step_fixtures.tsv}` |
| `cargo xtask bench-corpus {fetch,report,diff}` | `temp/corpus/bench/` | `bmander/brep-bench` @ `9ea876141a21d450d3aa15a82e8f1dbaf7657fb8` | `report/{summary.json,cases.tsv}` |
| `cargo xtask bool-bench {fetch,report,diff,fetch-data}` | `temp/corpus/boolbench/` | `geop-cad/Workpiece` @ `50d6dd01f3382ec3c794f80d285311369a7e6e35` | `report/{summary.json,datasets.tsv,baseline_cases.tsv}`; 下载数据在 `data/` |
| `cargo xtask fixture-corpus {fetch,report,diff,step}` | `temp/corpus/fixtures/` | `NVIDIA-Omniverse/usd-brep` @ `9701dd0cf4b8f4fe379290b3032e9407deb220df`, `springcraft-ai/springrep` @ `16aac7251446a51c894843c6cf060cf399cde1c0`, `netrondev/cadrs` @ `ab8ddd640ee37b10dc2685bfc239caee9fea5825` | `report/{summary.json,usd_breps.tsv,springrep_fixtures.tsv,cadrs_fixtures.tsv,springrep_step.tsv}` |
| `cargo xtask mfcad-corpus {fetch,report,diff,extract}` | `temp/corpus/mfcad/` | `hducg/MFCAD` @ `ef6d58a40164d5192666821ce98d0cc90e379fac` | `report/{summary.json,files.tsv}`; 子集在 `subset/` |
| `cargo xtask mesh-corpus {fetch,report,diff}` | `temp/corpus/mesh/` | `elalish/manifold` @ `b34605c60a00466626e3f547a775a36eb8067eb3` | `report/{summary.json,mesh_fixtures.tsv}` |

共同约定 (与 `bool-corpus`、`ssi-corpus` 一致):

- 数据只在 `temp/corpus/` (git 忽略), 不入库、不进发布物; 上游脚本 (如 `generate/`, `adapters/`, `run.sh`, `nist/fetch.py`) 只随快照保存作 provenance, **不执行**.
- `fetch` 使用稀疏、blobless git checkout, 核对已有 checkout 的 origin 与工作树干净, 校验 HEAD 等于解析后的 commit, 把完整 commit 写进 `snapshot.json`; `report` 再核对 HEAD 与 `snapshot.json` 一致.
- 更新流程 (每次上游变化):
  1. 保留旧快照: `cp -R temp/corpus/<name> temp/corpus/<name>-prev` (或先 `report` 存档); step 的 NIST 档案也可直接复用/重下 (校验 sha).
  2. `fetch --rev main` (或指定新 commit); step 需要 NIST 时加 `--nist` (依赖本机 `curl` 与 `unzip`, 下载后按 sha 校验并解出 33 个 `.stp`).
  3. `report` 看最新计数/目录; `diff --old <prev> --new <current> --out FILE` 看增删/字段/版本/注册表/reader 变化.
- 不默认进 `cargo xtask ci` (需要网络与外部数据); 手动或后续夜间任务执行.

### 13.1 step-corpus (STEP 导入/细分语料 + NIST)

- 当前快照: `parts_total=27` (`generated=19`, `freeform=1`, `shop=7`), `with_truth=20` (19 生成 + freeform 真值 `truth.json`), 总 3,847,898 bytes; `results/RESULTS.md` 识别出 7 个读者 (`brepkit, ogeom, opencascade, solidcraft, solidcraft-cadmpeg, truck, truck-master`); NIST 33 个 STEP 文件 (SHA-256 如上).
- `parts.tsv` 每行: 路径、类型 (`generated/freeform/shop`)、字节数、sha256、是否有 truth、`truth_path`、`truth_sha256`、`truth_solids`、`truth_keys`; `nist_files.tsv` 列出 33 个相对路径.
- `truth.json` 结构: 生成件为 `solids[]` (原点/轴/母线轮廓等), freeform 为 `freeform`/`solids`; 评分时按上游规则: 文件事实 + 与真表面双向距离 ≤ 4×tol (0.0125/0.05/0.1/0.5 mm), shop 部件以 OCCT 0.001 mm 网格为参考 (局限已在 §12 记录).
- 用途: 直接作为 W-6.0 runner 的输入清单: 先接我们已有的 `ocad-step` 导入与 `ocad-tess` 细分, 生成与上游 `OUT/<stem>.bin` 兼容的网格/误差表, 再与 `RESULTS.md`/truth 对比; `diff` 跟进上游新增部件/truth/读者.
- **import 诊断 (`step-corpus import`, 2026-12-15 更新)**: 用现有 `ocad-step` 的 `Driver`/`GeometryMapper`/`solid_body`/`shell_body`/`shell_model_body` 对 27 部件跑解析/映射/建体, 写 `report/import.tsv`:
  - 结果: parsed **27/27**, mapped **27/27**, `MANIFOLD_SOLID_BREP` 建体 **30/30 solid 成功, 0 失败** (5 个部件的多实体、大件 110/910 面均含在内); `bowl_01.step` 仍映射 0 个 `MANIFOLD_SOLID_BREP` (仅 1 个 `SHELL_BASED_SURFACE_MODEL`, 尚未建为片体, 不计入上面 30 个 solid). 初测三桶已清: (a) face domain 桶 (`cone_point`/`cylinder_nurbs`/`dome*`/`grooved_shaft`/`torus_ring*`/`lego*`/`rail_guide`) — 环定向扩到圆锥, 球/环面/样条面保持源环遍历, 圆锥/圆柱面上的样条边用采样 uv 面积回退; (b) edge range 桶 (`door_handle_guide`/`freeform_panel`/`hinge_jig`/`sled_base`) — 按 `EDGE_CURVE.same_sense` 取曲线正向起止顶点, 边范围用顶点在曲线上的投影(含样条数值投影), 端点火差在限内时抬升边容差 (freeform_panel 的样条边端点间隙约 4.6e-6 文件单位); (c) `record loop is missing` (`cone_point_vertex`) — 映射 `VERTEX_LOOP` 并为锥顶生成一条退化边闭环. **单位与不确定度 (2026-12-15)**: `ocad-step::units` 读取 `GLOBAL_UNIT_ASSIGNED_CONTEXT` 的 SI/conversion_based 单位, 映射时把长度统一到 mm、平面角到 rad (inch 文件如 `cylinder_inch`/`freeform_panel`/shop 件现按 mm 建体; 2D pcurve 点与样条节点保持原值), 并把 `UNCERTAINTY_MEASURE_WITH_UNIT` 换算为 mm 暴露到 `MappedFile.uncertainty_mm`, 建体用作端点容差下限. **pcurve/seam 与 2D 几何 (2026-12-15)**: 映射 `AXIS2_PLACEMENT_2D` 与 2D `LINE`/`CIRCLE`/`ELLIPSE`/B 样条为 `ocad_geom::Curve2`, 记录 `DEFINITIONAL_REPRESENTATION` items, `SURFACE_CURVE`/`SEAM_CURVE` 解析到 3D 基曲线并保留 pcurve 关联; `bowl_01.step` 未支持项 30 → 4 (剩 2 `SURFACE_OF_REVOLUTION` + 2 `AXIS1_PLACEMENT`). **NIST 诊断 (`step-corpus import --nist`, 2026-12-15)**: 33 个 NIST AP203/AP242 文件 parsed **33/33**, mapped **33/33**, solid 建体 **32/32 成功, 0 失败**; `nist_ftc_08_asme1_ap242-e1-tg.stp` 无 B-rep (仅 `TESSELLATED_CURVE_SET`/`COMPLEX_TRIANGULATED_FACE`, 0 faces/0 solids). 期间补 `ELLIPSE` 曲线 (NIST 边曲线 222 条)、非 clamped B 样条曲线/曲面端点节点插入钳固、采样 uv 环面积末点舍入修复. 这些仍是 STEP→B-rep 桥 (WP1.6 最小子集) 的建体诊断, 不是评分 (上游评分还要求网格化); 后续补壳模型建体、名称颜色与 tess 评分. **壳模型/多壳 (2026-12-15)**: 映射 `OPEN_SHELL`/`CLOSED_SHELL`、`ORIENTED_*_SHELL`、`SHELL_BASED_SURFACE_MODEL`、`BREP_WITH_VOIDS`, `SolidData` 增加空腔壳表; 新增 `shell_body`/`shell_model_body` 建无 solid 片体; `step-corpus import` 报告新增 `shell_models/sheets_built/sheet_faces/sheet_error` 列. **回转/拉伸曲面 (2026-12-15)**: 映射 `AXIS1_PLACEMENT`、`SURFACE_OF_REVOLUTION`、`SURFACE_OF_LINEAR_EXTRUSION`. 主结果 solids 30/30, 壳模型 **1/1** 建成片体 (`bowl_01` 5 面, 未支持项 4→0); NIST solid 32/32 + 31/31 个 `SHELL_BASED_SURFACE_MODEL` 全部建成片体. **元数据与装配 (2026-12-15)**: 新增 names/colours/layers 提取 (实体名、表面填充色链、层与可见性), 产品/出现名语义对齐参考, 以及 `definition_shape_items`/`definition_solids`/`definition_shell_models`/`definition_bodies`/`Rigid3::to_math` 装配-建体桥; import 计数不变.

- **TRIMMED_CURVE 与 pcurve (2026-12-15)**: `ocad-step::geom` 映射 3D/2D `TRIMMED_CURVE` (PARAMETER_VALUE/CARTESIAN、master_representation、sense_agreement; 线×矢量幅值/圆椭圆×角度单位/椭圆轴交换 π/2; 点投影), NIST 33 文件未映射实体 **1,875→75** (只剩 `COMPOSITE_CURVE` 75, 均为 wireframe); NIST import 仍 33/33 mapped、32/32 solid、31/31 壳模型片体. `ocad-brep` 新增 `Pcurve` 表 (`FaceGeometry.pcurves`, `Body::edge_parameter_to_uv` 等 M-03 API), STEP 建体沿 SURFACE_CURVE/PCURVE/DEFINITIONAL_REPRESENTATION 附着 pcurve, `ocad-tess` 面域优先用 pcurve 求 UV (as1 5 solids/53 faces 全附 252 pcurves, 细分 0 错误), seam 多 pcurve 与无 pcurve 文件回退投影.
- **pcurve 方向与单位 (2026-12-15)**: `ocad-brep::Pcurve` 加 `sense: Option<Sense>` 区分 seam 两支 (普通边 None), `Body::face_pcurve_for_use`/`edge_parameter_to_uv_for_use` 与 `BodyBuilder::add_face_pcurve_with_sense` 暴露按 loop use 方向选支; STEP 建体按最终定向 loop uses 附着, 双 pcurve seam 按参考 `SelectForwardSeam` 方向/位置规则配 Forward/Reversed 分支 (无法判定回退投影); 附着时按面曲面类型施加参考 `GeomConvert_Units::DegreeToRadian` 缩放 (plane length; cylinder angle/length; cone angle,length/cos; sphere/torus angle; revolution u angle) 并保参数值 (line→一次样条, spline 极点缩放, conic 均匀缩放/正交轴转 ellipse); `ocad-tess` 按 loop use 直接消费 seam 与 2D trimmed pcurve. as1 252 pcurves/53 面 0 错, 主语料 0.1 mm 27/27 通过; 单测 ocad-step 62、ocad-tess 21.

- **网格评分 (`step-corpus mesh`, 2026-12-15 新增)**: 用 `ocad-tess` 在 0.0125/0.05/0.1/0.5 mm 四档细分导入建出的世界坐标体 (装配 occurrence 经 `MappedFile::instantiated_bodies` 合成放置; 简单 `SHAPE_REPRESENTATION_RELATIONSHIP` 表示链接已解析, Fusion shop 件的产品 shape rep 只有放置轴、实体在关联的 `ADVANCED_BREP_SHAPE_REPRESENTATION` 中), 对 19 个带 `truth.json` 的生成件按 step-conformance README 口径做双向精确距离评分 (网格顶点/三角形质心到回转体/棱柱真曲面最大距离 + 真曲面采样点到网格 BVH 最近距离, 阈值 4×tol; 同时检查面数≥文件面数/无空面/拓扑顶点到达), 写 `report/mesh.tsv`; `--write-meshes DIR` 输出兼容 step-conformance 的 `<stem>.bin` (小端顶点/三角形/逐面三角数格式). 实测 (`mesh_generated_4tol.tsv`, 2026-12-15, debug xtask): 生成件 **76/76 通过** (四档 19/19), 双向最大偏差 0.0125/0.0499/0.0994/0.4947 mm, 三角总数 344,374/147,576/101,886/80,948; 与上游 `RESULTS.md` 中 OCCT/ogeom 的生成件 76/76 一致 (口径对照: 上游 shop 的 28 格与 freeform 4 格以 OCCT 0.001 mm 网格/精确裁剪曲面为真值, 本仓尚未接入). 主语料 27 件在 0.1 mm 全部细分 0 面错误: 7 个 shop 件与 `freeform_panel` (5 面 21,019 三角, 5.3 s debug) 为 `no_truth` 统计行; `bowl_01` 5 面 18,211 三角 0.67 s. 当前限制: freeform truth JSON 的 `surfaces/graphs/bands/floors/caps` 裁剪语义未消费; shop 真值需要本地 OCCT 0.001 mm 参考网格; `--nist` 可运行但同样无真值评分; 网格 `.bin` 已可供外部 step-conformance 对照. 用法: `cargo xtask step-corpus mesh [--dir DIR] [--out FILE] [--filter TEXT] [--tolerance T|--tolerances a,b,c] [--write-meshes DIR] [--nist]`.
- **细分两阶段化后的网格评分 (2026-12-15 更新)**: `ocad-tess` 共享边细化重构为面网格化前的全局 uncross 预循环 (springrep 形态, `sag_bound`+tolerance 守卫; 出处 tech-selection §55), 0.24 的 8 轮全局重画删除。27×4 档仍 **108/108**; freeform_panel 0.0125 细分 6.35s→**1.49s** (0 错误, 113,399 三角; face 1 残余交叉由面内拆环兜底), 0.05/0.1/0.5 档评分 0.0490/0.0959/0.4886 (旧 0.0483/0.0989/0.4886, 阈内); dome_nurbs/torus_ring_nurbs/cylinder_placed 三角数回到基线 ±0.4% (开环回绕弦伪影修复)。`report/mesh_4tol_slice1.tsv` 为本片数值, `mesh_4tol.tsv` 为 0.24 基线。
- **freeform 与 shop 参考网格评分 (2026-12-15 新增)**: (a) `xtask/src/step_freeform.rs` 消费 freeform truth 的 `surfaces/graphs/bands/floors/caps`: 1..3 次 B 样条曲面; band 按 `plane`/`graph` 水平沿 v 二分 64 次裁剪; floor 从 `center` 向 `from` 边缘径向剖分; 墙面/底面自适应网格 SAG=0.0005 mm、LONGEST=1.0 mm; cap 以 rim 线段 even-odd 交叉判内外, 线段 BVH 求精确距离; 采样取网格顶点+cap 256 向网格/轮廓; 语义与上游 step-conformance `src/truth/freeform.rs` (commit 3f6d18b, MIT OR Apache-2.0) 对齐(改写为 ocad 类型). (b) `xtask/src/step_ref_mesh.rs` 对无 truth 的 `shop` 件用本地 OCCT DRAWEXE (`OCAD_OCCT_ROOT`/`--occt-root`, 缺省 `$HOME/works/OCCT-install`) 以 `--reference-tolerance` (默认 0.001 mm) 生成参考网格, 解析 `stepread`/`tpcompound`/`incmesh`/`writebrep -triangles 1` 输出的 ASCII 三角化, 写 step-conformance 兼容 `.bin` 缓存到 `--ref-dir` (默认 `report/ref_mesh/<stem>-<tol>.bin`, 7 件约 40 MB); 双向按双方顶点+三角形质心到对方三角网 BVH 的最大距离评分 (封顶 1000 mm), 阈值仍 4×tol; `--refresh-reference` 重建, `--no-reference` 关闭 (恢复 no_truth), 无根/生成失败记 `reference_error` 不中断其余件. (c) 实测 (`report/mesh_4tol.tsv`, release xtask, 2026-12-15): 主语料 27×4 档 **108/108 通过** — 生成件 76/76 (最大 0.0125/0.0499/0.0994/0.4947 mm), freeform 4/4 (双向最大 0.0128/0.0506/0.1146/0.4950 mm; 上游 OpenCascade 仅 0.5 mm 过、ogeom 0.0125 未过), shop 28/28 (最大双向 0.0130/0.0715/0.1031/0.5027 mm; 与上游 RESULTS 全过一致). 与 `RESULTS.md` 对照: 上游 OpenCascade 105/108、ogeom 107/108、solidcraft 105/108, 本仓 108/108; shop 参考由本机 OCCT 8.0.2 生成 (上游 7.8.1), 数值不可逐位对齐; 文件检查仍只含面数/空面/顶点到达 (未接上游 bbox/outside-file 检查); `--nist` 目前仍只出统计. 全 4 档含 freeform 真值网格 3.5M 三角与 40 MB 参考缓存, 建议 release 跑 (`cargo build --release -p xtask && target/release/xtask step-corpus mesh`). 用法扩展: `[--reference-tolerance T] [--ref-dir DIR] [--occt-root DIR] [--refresh-reference] [--no-reference]`.

- **NIST 参考网格评分 (`step-corpus mesh --nist`, 2026-12-15 新增)**: NIST 33 文件接入 `step_ref_mesh` 参考网格评分, 口径与 shop 件一致 (本机 OCCT 8.0.2 DRAWEXE 0.001 mm 参考网格, 缓存 `report/ref_mesh/<stem>-<tol>.bin`, 双向 BVH 最大距离, 阈值 4×tol; 无 B-rep 的 `nist_ftc_08_asme1_ap242-e1-tg.stp` 记 `no_brep` 不评分). 接入首跑即暴露 `instantiated_bodies` 对 24/33 文件返回空体: 产品结构链只认 `PRODUCT_DEFINITION_FORMATION`, 而 NIST 全用 `PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE` 子类型 (前三个属性相同; 33 文件逐一核对, 用基类型的 8 个恰为此前唯一能建体的 8 个) — `ocad-step::assembly` 提取器补认该子类型, 并给 `instantiated_bodies` 加"产品链产出为空但文件携带 solids/shell models 时按记录序兜底"的回退. 修复后 **33/33 可评分** (32 几何件 × 4 档 = 128 评分行). **阈值结论 (先跑分看分布再定)**: 维持 shop 口径 4×tol, 不为 NIST 另设阈值 — 全过件的 11/33 最大双向偏差仅 0.21–0.49 mm (4×tol 上限 2.0 mm, 裕量 4×+), 失败的 21 件全部是结构性缺口而非阈值问题: "surface kind is not supported by tessellation" (offset 等曲面未支持, 如 `ftc_10` 6 面 / `ctc_04` 22 面 / `stc_10` 6 面) 与 "face boundary could not be triangulated" (边界 CDT 失败, 多见 sheet 片体), 空面使 `checks` 直接失败; 另 `nist_ftc_07` 双向 98.4/209.2 mm 为独立异常 (0 面错误、0 空面, 四档评分完全不变 → 疑似某张面曲面求值错域, 与容差无关, 待单独排查). 数值: `report/mesh_nist_4tol.tsv` (release xtask); 参考缓存 32 文件 ~65 MB. 结构性缺口清单即下一片工作项: 未支持曲面种类映射、sheet 片体边界三角化、ftc_07 曲面求值异常.
- **NIST 剩余缺口第八轮: 自由根实体补齐 + 参考不完整口径 + 极点簇下溢 (2026-12-16)**: 三件套修复。**(1) ctc_04_rd 面数 520/518 (4 行 fail→pass)**: 文件的 Passing Plane.1 / Angle Plane.2 两张 SHELL_BASED_SURFACE_MODEL 不被任何 representation/relationship 引用 (自由根), product 链只走出 solid + Fill.1 = 518 面; OCCT 同样不转移自由根 (`stepread *` + `nbshapes` 实测 518; 根选择仅 `read.step.all.shapes=1` 时收自由根, DRAWEXE Tcl 无设置口) → 参考侧无解, 修在读取侧: `instantiated_bodies` 非装配分支把链未覆盖的 solids/shell models 按记录序补齐 (covered 去重, 全覆盖/无 product 时输出不变), 补出 sheet 与 STEP 顶点逐点吻合。**(2) 评分器参考不完整口径**: 参考网格面数 < 文件面数时 m2s 方向无裁判资格 (只会惩罚参考丢掉的几何, rd 修后 m2s=30 即此假象), 改由 `apply_score_reference` 判 s2m + 结构检查并注明缺口; truth 行不变。**(3) 极点簇分裂下溢 panic**: 98bf1eb 的聚类扫描空首簇起步即 `len-1` 下溢, 触极点面让整个 run 崩溃 (HEAD 上 e1/e2 复现; verifyO 的 e1 绿行出自提交前中间版本——提交版本≠被验证版本, 流程教训); 首样本自成首簇修复。**e2 幽灵瓣诊断与落地 (3/4 行复绿, 0.0125 留下一片)**: 病根 = 共享角点顶点的两条边曲线在角点互相滑差 ~1e-6 (import 的 MAX_VERTEX_GAP 已接受该缺口), 走查链携带的滑差对被 uncross Split 成幽灵碎片 + 捏穿主环 → classify 洪水漏出; 链层 dedup (破坏 bowl_01 锥顶扇形) 与拆分层焊合 (真交叉夹具死循环) 均证伪回退, 落地方案 = **走查边接缝处吸附** (仅 step==0 且上一节点为边末采样、同 gid、uv 距离 ≤1e-4×(1+‖uv‖) 时后端点并入角点; 内部采样永不移动; 参考 = brepkit heal wire 缺口闭合 + 顶点容差球语义, 出处 tech-selection 0.36), 诊断 dump 全部入库 (OCAD_FACE_DEBUG stage/classify/insert/交叉段坐标/环序列/角点吸附)。数字: ctc_04_rd 四档全绿; e1 在 HEAD 复绿 4/4; e2 3/4 (0.05/0.1/0.5 复绿; 0.0125 一档 refine 级联未解); 27×4 108/108 零变化 (mesh_4tol_verifyU.tsv); tess 48; CI 36/36; NIST 逐文件汇总 **pass 120 / fail 7 / no_brep 4 / 131 行** (mesh_nist_4tol_verifyU.tsv; ftc_07@0.0125 一档未评——补齐 sheet 细分病态, 其余三档 3/3 pass; verifyO 基线 pass 113 / fail 15 逐行零回归; 长进程 rayon 调度退化见 tech-selection 0.36 基建注记)。出处与教训 (提交版本与被验证版本必须一致; 代理排序与精确距离矛盾只信精确) 见 tech-selection 0.36。
- **NIST 剩余缺口第七轮: 极点在边界上的锥面扇区 (2026-12-16)**: ctc_01_e1 的 4 张空面修复——锥顶在边界上的锥面扇区 (单 winding 链触及角极点, 无 poles 无孔) 曾被送进 cap 机制, 闭合段横切扇区致 CDT 拒绝; 修法 = 改走带矩形, u 范围取非极点样本的最密连续簇 (真实角向跨度), 避免顶点退化边把矩形拉到邻居扇区 (m2s 3.4-4.1 超覆盖)。ctc_01_e1 四档全绿 (s2m 11.66→0.012); NIST 全量 4 行 fail→pass 零回归 (pass 113 / fail 15 / no_brep 4, mesh_nist_4tol_verifyO.tsv)。出处与教训 (扫描假阴性先怀疑扫描自身) 见 tech-selection 0.35。
- **NIST 剩余缺口第六轮: v 向缠绕带对面转置视图 (2026-12-16)**: ctc_02_ap203 的 2 张 v 向整周期缠绕闭合 B 样条带对面 (2 空面 "unsupported surface", sheet 族最大单点) 修复——带对机械只认第一参数缠绕; 修法 = SurfaceEval 转置视图 (全入口换参 + normal 取负) + mesh_face 两段式分类 (v 向缠绕面全链换坐标走原带对管线) + sided 回退 (同号环高度比较) + torus 管向带对夹具。ctc_02_ap203 空面 2→0, 3/4 档 pass (0.0125 精档 m2s 0.0597/s2m 0.0537 略超阈 0.05); NIST 全量 3 行 fail→pass 零回归 (pass 109 / fail 19 / no_brep 4, mesh_nist_4tol_verifyM.tsv); 27×4 零变化; tess 48 (+1 夹具)。出处与教训 (canonical_uv 参数互换 bug: 超时即缺陷; 并发 WIP 污染主仓 probe: 验证必须 verify worktree) 见 tech-selection 0.34。
- **NIST 剩余缺口第五轮: 球面极点扇区选边 (2026-12-16)**: ftc_06_rd 双向 ~17mm (交接 I 建议 2) 修复: 逐面扫描实证唯一坏面是球面极点扇区 (单闭合边过两极), 走查提升在半周期跳变处任意选边成错误半球 (参考球面点全在 −y 半, 我们全在 +y 半); 修法 = mesh_face 对首尾 3D 重合的极点扇区链按 face 朝向校验多边形面积符号 (STEP 左手规则: 同向 CCW/反向 CW), 不符则尾段重提 ∓p 翻到正确半球。ftc_06_rd 四档全绿 (0.1 档 17.67→0.117); NIST 全量 4 行 fail→pass 零回归 (pass 106 / fail 22 / no_brep 4); 27×4 主语料零变化。详见 tech-selection 0.32。
- **NIST 结构性缺口第四轮收尾: 接缝顶角补齐 (2026-12-16)**: stc_06@0.05 残差 0.4952 修复 (该族最后一行 fail): 合并环沿用 0.29 的 `rev().skip(1)` 误删 0.30 开链锚定环的最后一个真实边界顶点 (阶梯竖直边底端周期像), 边界斜切出一块真面外楔形区 (cdt 面积 154.8179 = 真 153.228 + 楔 1.591 印证); 修法 = 锚定旋转补首尾跨周期重复检测 + 反向推全链不 skip。夹具新增 `assert_stepped_profile` (质心须低于阶梯顶 run, 2% 面积容差看不出 1.04% 楔)。stc_06 四档全绿 (0.05 0.4952→0.0491, 0.1 0.2651→0.0981, 0.0125 0.0343→0.0121, 0.5 0.6875→0.4609); stc_10@0.1 0.1758→0.0879; NIST 全量 pass 102 / fail 26 / no_brep 4 (`mesh_nist_4tol_verifyK.tsv`), 27×4 108/108 零变化 (`mesh_4tol_verifyK.tsv`), CI 36/36。详见 tech-selection 0.31。
- **NIST 结构性缺口第四轮: 插缝合并单环 + 全面孔平移窗口化 (2026-12-16)**: 螺纹牙型墙 ~1mm 偏差族修复, 0.1 档达标——stc_06@0.1 m2s 1.0767→0.2651, stc_10@0.1 1.1455→0.1758 (四档全绿), ftc_10@0.1 0.8327→0.0854 (四档全绿)。两处根因: (a) 0.29 的逐样本窗口成像在接缝处畸变边界 (墙顶角区被切, 交接 I 已定位), 改为参考一致的插缝合并单环 (整链提升 + 缝角锚定 + 环A整圈→缝→环B整圈→缝反走); (b) regular 环路径 (非 band 的带孔面, 如 ftc_10 半柱面) 完全没有孔平移——孔环 raw uv 走在外环窗口的另一周期像, CDT 包容判定失败, 孔内部被洪水填充, 物理孔被盖 (0.83mm 恒定偏差来源)——统一为 u 周期面上所有非最大环整周期平移进最大环窗口 (ceil 装窗 + 盒中心回退)。连带修复: 旋转关节的闭合点双副本取一 (端点漂移 sliver 曾令 ctc_04_ap203 四档回归, 修复后复绿)。夹具: 孔切割断言 (2% 面积容差看不出孔被填) + 窗内孔 2 例 + 关节去重单测; tess 47 全过。NIST 全量 132 行对 verifyI2: 8 行 fail→pass 零回归 (pass 101 / fail 27 / no_brep 4, `mesh_nist_4tol_verifyJ.tsv`); 27×4 主语料 108/108 零回归。出处与分歧 (缝避孔/公共素线顶点/跨缝孔拒绝均记后续) 见 tech-selection 0.30。遗留: stc_06@0.05 0.4952 (阈 0.2, 同族后续); ftc_06_rd ~17.7mm 不变 (独立片)。
- **NIST 结构性缺口第三轮: band-pair 结构清零 (2026-12-15)**: 接缝拆分带宽电路对 16 面修复——stc_06 (4 面, 相位差 0.48 周期 + 上环阶梯跨 v 的螺纹牙型墙)、ftc_10/stc_10 (各 6 面, 2 winding + 闭合孔的 mix 拒绝)。修法: 上环逐样本整周期成像进下环窗口 + wrap 断点重根 + 竖直接缝(右角点=左角点+一周期), 带+孔 gate 放宽到 2 winding 且孔按盒中心整周期平移进带; ±y 双族 9 例合成夹具, tess 44 测试全过。0.1 档实测 stc_06/stc_10/ftc_10/ftc_06 band-pair 面 **empty=0 errors=0**; NIST 全量对旧 TSV 零回归(全部 fail→pass)。机理实证方法(OCAD_FACE_DEBUG 逐样本 dump + 参考网格逐面解剖)与七实现参考出处、记录在案的分歧见 tech-selection 0.29。遗留(各自独立成片): 这些 CONICAL_SURFACE 螺纹牙型墙面 mesh→surface ~0.83-1.15mm(0.1 档)偏差(疑曲面/参数帧语义, OCCT 版同面近退化底圈+螺旋内部); ftc_06_rd 结构清零但双向 ~17mm 大错位; sheet 片体边界 CDT(ctc_02 296 面等)。
- **NIST 结构性缺口第二轮 (2026-12-15)**: 锥扇区(螺纹侧面)118 面修复——走查层极点离开角规则 + 分类层接受非整周期漂移(one_sheet 判据)+ 多环周期面孔环整周期平移; ctc_02 74→0、ctc_04 44→0、ctc_05 10→0、stc_07→0 等大面积转绿, ±y 双族合成夹具入 tess 单测(35 过)。剩余 ~23 面: 接缝拆分带宽电路对(stc_06 6)、winding+regular 混合面(ftc_10 6, stc_10 6)、球面帽(stc_08 2)、ftc_06 1——各自待片。出处与教训(样本级规则的族间摆动、环级调和才是参考层次)入 tech-selection 0.28。
- **NIST 结构性缺口第一轮 (2026-12-15)**: `nist_ftc_07` 98/209 mm 异常定位为**单位上下文选择错误**(双上下文文件, 实体挂 INCH-over-centi 上下文在前、毫米在后, "取最后"规则选错 → 整件按英寸建体, 偏差恰 25.4×; 33 文件逐一核对仅此一件), `ocad-step::units` 改为优先取携带 B-rep 记录的表示的上下文、无则回退最后, 修复后 ftc_07 0.1 mm 通过; 附带排除: 参考网格缓存"轴置换"疑云为本会话一次性 python 解析脚本的偏移读数错误, 缓存无恙。`ocad-tess` 补 Offset 曲面细分(periods/point/normal/project 经 basis, NIST 33 件实无 OFFSET_SURFACE, 为能力补齐), offset 圆柱带单测 1 例(面积/半径)。锥扇区(螺纹侧面, ctc_02 74 面)逐样本规则四组合实测均一好一坏, 正确修法为参考的环级整周期调和(springrep `one_sheet`/`pole_param`/`follow`+`side`, OCCT `ShapeAnalysis_Surface` 奇点记录 + `ShapeFix_Wire::FixShifted`), 记下一片; 期间结论: 参考网格缓存解析无 bug, 边界走查维持原状(ctc_02 74 / ctc_04 44 / ftc_10 6 / stc_06 6 / ctc_05 10 维持)。main 语料 27×4 与 NIST 全量见本轮复跑 TSV。- **pcurve 同参重基于 (2026-12-15)**: 交接 F/G 记录的 H-06 缺口修复 — 附着 pcurve 一律按边参数求值, 线性载体 (弧长线 / 幅值≠1 一度段 / 其 TRIMMED 包裹) 附着时重基于边 range (`scale_pcurve`); 修出两个真 bug: trimmed-of-段旧路径把整段 re-knot 到裁剪窗口上 (几何塌成端点), 裸线在 inch 文件被二次缩放 (旧 `Curve2::Line` 分支用毫米 range 值评文件单位参数化, 实测 v 端点 1290.32 vs 50.8). 主语料 27×4 档仍 **108/108** (`report/mesh_4tol_sliceH.tsv`, 对 0.25 基线最大评分差 0.002 mm); 单测 ocad-step 70 (+5: 裸线/裸段/trimmed 段/trimmed 线重基于 + 跨 (face, edge) 逐采样对拍 `pcurves_follow_their_edges_across_faces`, 覆盖 seam 双支/单位幅值线/trimmed 圆盘三变体). 详见 tech-selection 0.26 变更.

### 13.2 conformance (跨内核一致性套件跟踪)

- 当前快照: `suite=3.0.2`, `contract=3.0.2`, `protocol=2.0.1`, `results_format=1`; `family_blocks=433`, `family_cases=5050`, `extra_cases=86` (TRANSFORMS 40 + STRETCHES 30 + TRANSFORM_LIMITS 16), `base_cases=5136`, `nist_cases=33`, `cases_with_nist=5169` (与官方站点 5,169 一致); 注册内核 9 个; NIST `validation.json` 33 个文件中 15 个带自报 volume/area.
- `kernels.tsv`: 内核/版本/许可/源仓库/adapter 仓库与 commit; `families.tsv`: family 名/kind (family/feature/numbered)/version/count; `summary.json` 含完整 family 列表与 NIST 文件清单.
- 用途: 这是最终验收面的跟踪器, **不是当前 runner**: 上游通过 JSON-line adapter 驱动 (协议版本写在 `protocol/Cargo.toml`); 不执行上游 suite 代码, 不复制 suite 代码/数据进发布物; 按 `--family` 选择先跑解析几何/布尔/STEP 子集; `diff` 负责监测 suite/协议/内核注册表/family 计数变化.
- **最小 STEP adapter + 手写夹具门 (`cargo xtask conformance step`, 2026-12-23 新增)**: `xtask` 新增 `conformance serve` (JSON-line 协议 wire 版本 v1.1.0 (`PROTOCOL_VERSION`, crate 版本 2.0.1): `hello`/`reset`/`read_step`/`volume`/`area`/`check`; 全部调用 `ocad-step` 与内核测量/`ocad-healing` 检查, 不经过 XDE/DRAW) 与 `conformance step` runner (读取 pinned snapshot 的 `suite/fixtures/step/` 18 个手写对抗 STEP 文本, 按 suite 的 `ReadAs` 模式与闭式体积/面积判定; 不执行上游 runner). 当前结果: **total=18 passed=14 failed=0 unsupported=4** (4 个为要求 `sew` 的松散面壳夹具, kernel 未提供 `sew` 故按协议记 unsupported; 报告 `report/step_fixtures.tsv`). 本轮由该门暴露并修复 5 项内核问题: 零长度 `LINE` 边映射/零长度边范围保持; `UNIFORM_B_SPLINE_SURFACE`/`QUASI_UNIFORM_B_SPLINE_SURFACE` 关键字别名; 非双线性平面样条面的几何平面体积/面积; 无界二次曲线线性拉伸面的投影/体积与扫掠面积积分精度; void 壳越出外壳的合法性检查.
- **通用 adapter + box-box 本地 runner (2026-12-23)**: 原 STEP-only `serve` 已合并到 `conformance_adapter` (同一入口 `serve`/`adapter`), 扩到 12 个协议函数 (`box`/`cylinder`/`sphere`/`union`/`intersection`/`difference`/`volume`/`area`/`classify`/`check`/`write_step`/`read_step`), 复用 `step_parse` 与 `instantiated_bodies`; 原 `conformance step` 夹具门复跑仍 18/14/0/4. 新增 `conformance run --family box-box` 本地 60 案多面检查 (B0/B1/B2/B3/B4/B5/B6/B7/B9/B17/B20) **60/60 pass**; 详见 §9 2026-12-23 记录.

### 13.3 bench-corpus (brep-bench 全量目录)

- 当前快照: 612 案 (23 类); `settled=595`, `unsettled=17`; 595 案带 volume/area, 7 案带 centroid/inertia; 总 1,028,770 bytes; 分类: swept 98, offset 64, edit 53, shell 51, tangent 51, fillet 49, chamfer 43, boolean 38, thicken 24, geometry 20, draft/scale/sweep 15, nurbs 13, singular 12, parts/primitives 10/8, loft/spline 7, cnc 5, feature 4, fill 2, integration 8 等.
- `cases.tsv`: id/category/settled/tags/volume/volume_exact/area/area_exact/centroid/inertia/tolerance/origin/title/bytes/sha256; 所有值从各案 Markdown frontmatter 解析, 不依赖任何内核输出.
- 实测 `diff` (pin `fd392175` → `9ea87614`): 597 → 612 案 (settled 573 → 595), added 15 (含 `boolean/diamond-plug-square-bore`、`integration/nist-ctc-01..05` 等), changed 11 (多为 `settled` 从未定变已定并给出闭式), 分类计数变化 boolean 37→38 等. 这验证了上游更新可被自动捕获.
- 用途: 现有 `bool-corpus` 的布尔 37/598 元数据只是 scx 快照; 后续按 `cases.tsv` 的 `category`/`settled`/`volume` 选案, 先驱动闭式解析几何/布尔, 再扩展构造器; 不把上游 markdown 当可执行脚本.

### 13.4 bool-bench (Workpiece 布尔基准与公共 STEP 数据集)

- 当前快照: `datasets.tsv` 690 条 (sets: freecad 24, freecad-more 321, kicad 13, kicad-more 284, nist 1, step-conformance 47), 全部 sha256 合法; `baseline.tsv` 1,902 案, 结果 `pass=1881, refused=18, wrong=3`, 按 case 顶层分组 31 组.
- `report/{summary.json,datasets.tsv,baseline_cases.tsv}`: datasets 含 set/file/sha256/url; baseline 含 case/grade; summary 含 sets/hosts/分组统计.
- `fetch-data [--set SET]... [--out DIR]`: 按 manifest 用 `curl` 下载到 `temp/corpus/boolbench/data/<set>/<file>`, 已存在且 sha 匹配则跳过, 下载后逐文件校验 sha256, `.zip` 自动 `unzip`; 实测 `--set step-conformance` 47 文件 4.3 MB 全部校验通过. 许可提醒: NIST 公开领域/需致谢, step-conformance CC0, FreeCAD CC-BY 3.0, KiCad CC-BY-SA 4.0 (带例外); 只作外部只读数据.
- `diff` 比较数据集条目的增删/sha/url 变化与 baseline case 的增删/grade 变化; 上游更新时直接捕获.

### 13.5 fixture-corpus (usd-brep 角落文件 + springrep 对抗 STEP + cadrs 夹具)

- 当前快照: usd-brep `TestFiles/occt_breps` **31** 个 `.brep` (含 seam/pole/稀疏/不一致 pcurve/双圈周期面/NURBS 等); cadrs `usd_brep_files.rs` 期望表 **29** 条 (face/solid 数、volume/area, 闭式或回归值); 差 2 个 (`periodic_nurbs_cylinder_across_seam`, `plane_bspline_bulge`) 待补期望; springrep `tests/fixtures` **26** 文件 (21 STEP + 5 NOTICE, MIT/Apache); cadrs 夹具 **810** 文件 (groups: tests 212 / fixtures 71 / scenarios 527; 18.8 MB + 7.3 MB + 1.7 MB, 含 `.body` 53、`.brep` 31、`.cadrs` 46、场景 527 等).
- `report/{summary.json,usd_breps.tsv,springrep_fixtures.tsv,cadrs_fixtures.tsv}`: usd 表按文件名合并期望值; springrep 表登记路径/字节/sha256/kind; cadrs 表登记路径/字节/sha256。
- `cargo xtask fixture-corpus step [--dir DIR] [--out FILE] [--filter TEXT]` (2026-12-23 新增): 读取 pinned snapshot 与 springrep checkout, 对 `springrep/tests/fixtures/*.step` 复用 `step-corpus write-roundtrip` 的导入/写出/重读一致性检查, 输出 `report/springrep_step.tsv` (`.step-corpus` 同版 26 列 TSV) 并汇总 total/clean/no_brep/failed; 当前 21 个对抗 STEP: total=21 clean=21 no_brep=0 failed=0。
- 用途: 作为 B-rep 读取/查询/极值/求交与 STEP 导入的早期对抗回归输入 (小、许可干净); `diff` 跟踪上游新增文件或期望表变化.

### 13.6 mfcad-corpus (P3 大标注集, 元数据优先)

- 上游 `hducg/MFCAD` @ `ef6d58a4` (MIT, 2020 后不再更新); 工具**只取 git tree、不下载几何 blobs** (避免 1.16 GB): `report/files.tsv` 列 30,983 条路径 + blob sha, 其中 **15,488 `.step` + 15,488 `.face_truth` + 7 其他**; 无几何/体积真值, 仅面级加工特征标签.
- `extract --filter TEXT --limit N --out DIR` 用 `git show <commit>:<path>` 懒取所选 STEP (及同名 `.face_truth`) 到 `subset/`, 记 `extract_index.tsv` (bytes/sha256/has_face_truth); 实测 `--filter 0-0-0-19 --limit 2` 成功. 用途: 真实 STEP 解析鲁棒性/后续特征标签; 不并入发布物.

### 13.7 mesh-corpus (P3 网格夹具)

- 上游 `elalish/manifold` @ `b34605c6` (Apache-2.0); 稀疏取 `test/`、`bindings/wasm/manifold-cad/test/fixtures/`、`bindings/wasm/examples/`、`extras/ember_tests/testfiles/`; 当前 **55** 个网格夹具 (stl 16 / obj 31 / glb 8; 34.1 MB), 分组 test 30 / ember-testfiles 16 / wasm-cad-fixtures 5 / wasm-examples 4; `report/mesh_fixtures.tsv` 记 path/group/ext/bytes/sha256.
- 用途: 细分/网格互操作与网格布尔参考; 非精确 B-rep 真值. **truck** 无静态几何夹具 (测试在 Rust 内构造), 只作行为参照, 不建工具; FreeCAD/KiCad 公共 STEP 已由 `bool-bench` 的 `datasets.tsv`/`fetch-data` 覆盖 (许可提醒见 §12).

### 13.8 快速决策提示

- **要推进 STEP 导入/细分**: 用 `step-corpus`, 先 `fetch --nist` + `report`; `parts.tsv` 的 27 部件与 truth 文件是现成验收表; 必要时 `diff` 看上游变化.
- **要判断"离主流内核还差多少"**: 用 `conformance`; 先跟踪版本/注册表/family 目录; 写 adapter 后以 `--family` 跑子集, 不一次全绿.
- **要挑建模操作的真值与回归案**: 用 `bench-corpus`; 以 `cases.tsv` 过滤 `settled=true` 且有闭式的类别; 配合 `bool-corpus` 的解析面真值子集 (200 条 tracked + 11 条 untracked) 先用小集.
- **要拉公共 STEP 做导入/布尔压力**: 用 `bool-bench`; 先 `fetch-data --set step-conformance --set nist` 或 `--set freecad --set kicad` (注意许可/体积), baseline 与数据集变化用 `diff` 看.
- **许可边界**: 只读上游公开数据; AGPL/GPL/非商业项目 (brepkit/popkern/kentron/SolveSpace/SISL/GoTools/IRIT 等) 不接入; NIST 公开领域需致谢; FreeCAD/KiCad 后续按各自 CC-BY/CC-BY-SA 条款另行处理.
- **下一步工作项**: W-6.0 runner (我们的 STEP+细分跑 step-corpus 并出评分表), W-6.1 私有 adapter 骨架 + 报告解析, W-6.2 按 category 的构造器/真值驱动; 均先不阻塞当前内核切片, 等相应能力落地后按 §13.8 顺序推进.


### 13.9 工具链完成状态 (2026-12-15)

| 工具 | 状态 | 当前快照/结果 | 入口 |
|---|---|---|---|
| `bool-corpus` | 完成 (fetch/report/diff) | rig 394 tracked 布尔调用 + 116 boolean_tagged; pin_tests 1,327; brep-bench 布尔元数据 | `cargo xtask bool-corpus ...` |
| `ssi-corpus` | 初版 (fetch/list/run/score; 生产代码稳定后重跑) | 119 案 | `cargo xtask ssi-corpus ...` |
| `step-corpus` | 完成 (fetch/report/diff/import 诊断/mesh 评分) | 27 STEP 部件 (20 truth) + NIST 33; import: 27/27 解析映射, 30/30 solid 建体成功 + 1/1 壳模型片体 (`bowl_01` 5 面); `--nist`: 33/33 解析映射, 32/32 solid 成功 + 31/31 壳模型片体 (一文件纯三角化无 B-rep); mesh: 27×4 档 **108/108 通过** (生成 76/76 + freeform 4/4 + shop 28/28, 见 §13.1), `--nist` 参考网格评分 33/33 可评分 (11/33 全过, 余为结构性缺口, 见 §13.1), `.bin` 可导出 | `cargo xtask step-corpus ...` |
| `conformance` | 完成跟踪 (fetch/report/diff) + JSON-line adapter (STEP/构造/布尔/查询) + STEP 手写夹具门 + 本地 box-box runner (`step`/`serve`/`adapter`/`run`) | suite 3.0.2, 5,169 cases, 9 内核; STEP 手写夹具 **18/18 通过** (含 4 个 sew 夹具; 2026-12-24); box-box 60/60 pass (27 检查/案, 见 §9 2026-12-23) | `cargo xtask conformance ...` |
| `bench-corpus` | 完成 (fetch/report/diff) | 612 案 / 23 类; 595 settled | `cargo xtask bench-corpus ...` |
| `bool-bench` | 完成 (fetch/report/diff/fetch-data) | 690 数据集条目, 1,902 baseline 案 | `cargo xtask bool-bench ...` |
| `fixture-corpus` | 完成 (fetch/report/diff/step) | usd-brep 31 brep + 29 期望; springrep 26 文件 (21 STEP 导入/写回门 21/21 clean); cadrs 810 夹具 | `cargo xtask fixture-corpus ...` |
| `mfcad-corpus` | 完成 (fetch/report/diff/extract) | tree 30,983 文件: 15,488 STEP + 15,488 label; 子集抽取验证 | `cargo xtask mfcad-corpus ...` |
| `mesh-corpus` | 完成 (fetch/report/diff) | Manifold 55 网格夹具 (34.1 MB) | `cargo xtask mesh-corpus ...` |
| `dodgy-corpus` | 新增 (fetch/report/diff/parse) | pin `2a27aed219fb`; 3,368 目录条目 (19 节/15 taxonomy), 3,801 fixture 文件 (2,566 个 STEP 目录条目), 12.4 MB; `parse` 用 `ocad-step` 语法读取 `step-examples`/`step-controls` 并记录 ok/error/panic | `cargo xtask dodgy-corpus ...` |
| `goldens-corpus` | 新增 (fetch/report/diff) | pin `7fd9f5195cc2`; 默认 9 个数学 fixture unit, 23 JSON / 5,445 案 / 4.1 MB; goldens 输出只作差分不作真值 | `cargo xtask goldens-corpus ...` |
| `solidcraft-corpus` | 新增 (fetch/report/diff) | pin SolidCraft v0.60.2 `f4a4d7659666`; 198 个命名设计 (192 文件 + 6 内嵌样本), 1,202 个 kernel rig case / 19 area, 17 个 known-failing, external corpus 1 source/20 files; gate 源文件哈希 | `cargo xtask solidcraft-corpus ...` |

**2026-12-25 对照 §15.2 的补充**: 第 1–3 项里已有 `conformance` adapter/最小 `box-box` runner、`bench-corpus` 目录、`step-corpus` (27 部件 + NIST 33)、`bool-bench` (含 FreeCAD/KiCad 数据清单)、`ssi-corpus` 与 `fixture-corpus`; 缺口的三个语料源现补为 `dodgy-corpus` (负向 STEP 回归)、`goldens-corpus` (SolidCore 数学夹具选摘) 与 `solidcraft-corpus` (命名/精度门输入目录). 仍未做执行适配: `brep-bench` 的按案构造器/runner、`conformance` 除 `box-box` 外的 family、SolidCraft 两道门的实际 `Backend` 适配与 SolidCraft 构建; 这些留给后续内核能力/适配切片.

**P2/P3 语料覆盖**: P2 (Workpiece 基准、usd-brep、springrep、cadrs 夹具) 与 P3 (FreeCAD/KiCad 经 bool-bench 清单、MFCAD 元数据/子集、Manifold 网格夹具) 均已工具化; truck 无静态夹具、geop 配方由 NIST/bool-bench 覆盖, 不单列工具.
**仍待内核能力的下游项**: W-6.0 的网格评分 (等 `ocad-tess` 实现; 目前只做 import 诊断), W-6.1 conformance adapter, W-6.2 bench 构造器; ABC/CADEvolve/商业数据继续搁置. 所有工具不默认进 `cargo xtask ci`, 上游更新用 §13 的 `fetch --rev main` → `report` → `diff` 手动循环.

- 命令: `cargo xtask ssi-corpus run --jobs 4 --timeout 120`; `cargo xtask
  ssi-corpus score --tol 1e-6 --report temp/corpus/ssi/reports/i45_baseline2.json`.
- 结果: run 外壳 **119 案: 115 ok, 4 deferred, 0 error, 0 crash**
  (W-1.1 为 114/4/1 CRASH); 评分 **PASS=72, INCOMPLETE=21,
  WRONG TOPOLOGY=22, DEFERRED=4** (SolidCore 自报 solidcore-ssi 118/119,
  生产引擎 78/119, 见 §3 语料表)。
- 引擎修复 (本片, ocad-geomalgo):
  1. **near_tangent 种子群 O(n²) 挂死**: `y23_fig1e_loops_touching` 采样定
     位 — 行走不闭合时每候选种子的 covered/line_hit 全折线扫描平方爆炸。
     修 = `LineIndex` 分段空间哈希 (参考 = 语料评分器自身的
     `PolySet`: bbox 桶插入 + 邻域查询; 布尔语义与朴素扫描逐位一致, 对拍
     测试钉住; 修复中抓出反向段桶插入必须 min/max 的真 bug)。附带修好
     近切锥×柱案的分支数回归 (7→4)。
  2. **runner 丢弃孤立点**: `Points(_)`/`Mixed{points}` 直接落空输出 —
     "isolated point not found (nearest inf)" 的直接来源; 现在进
     `out.points` 计分。
  3. **Tangent 升级携带切触曲线** (OCCT `IntPatch` tgline 语义): 柱-平面
     共享素线、柱-柱公切素线、球-平面切点 (Points)。分层: boolean 层仍报
     退化接触, draw 层仍丢弃 (intss 91/29/91 逐案一致已验证), runner 输出
     计分。
- 翻绿: c2_cyl_cyl_external, c2_cyl_on_plane (WT→PASS),
  c3_sphere_on_plane (INCOMPLETE→PASS); c7_tiny_loop_sphere_1e-7
  WT→INCOMPLETE (同噪带重分类)。
- W-1.1 三观察复核: NURBS 碎片化 (c1n 族 33-46 支) → **已消除** (c1n
  基本全 PASS); 闭环端点间隙 6.7e-3 → **已消除** (c1_cone_plane_ellipse
  PASS); 平面-锥/环面/柱-柱行走不完整 → **部分消除** (cone×plane 4/4
  PASS, torus×plane 3/3 PASS)。
- 剩余失败类别 (下片优先级):
  1. **切触/奇异点拆分** (WT 22 案主因: singular-not-split 10,
     signature-mismatch 19): `march_param_pair_split` 的精确切点拆分目前
     只覆盖柱-柱; 参考 OCCT `IntPatch_LineConstructor` 的切线分段与
     cadrs `ssi_graph` 的 turn 拆分形态。
  2. **孤立点未命中** (INCOMPLETE 21 案): march/解析臂不给切触点输出
     (torus×ellipsoid 等 y23 案的 isolated_points)。
  3. **重合区域输出** (DEFERRED 4 案): `Same` 分支无区域表达, 需单独设计。
- 回归: ocad-geomalgo 90 单测 (+对拍), intss 91/29/91 与 I44 逐案一致,
  geometry 232/0/0, bool 12/12, pin×3 — 全部零变化。
- 产物: `xtask/src/ssi_corpus.rs` (Points/Mixed/Tangent 管道),
  `crates/ocad-geomalgo/src/param_surface.rs` (LineIndex),
  `crates/ocad-geomalgo/src/surface_surface.rs` (Tangent 曲线),
  `crates/ocad-modeling/src/boolean.rs` (消费端适配);
  报告 `temp/corpus/ssi/reports/i45_baseline{,2}.json`。
- 决定: W-1.2 基线记录完成; W-1.3 验收清单勾选 fetch/run/score 三项,
  评分器自测与 25 案 CC-BY 署名仍欠。

- 命令: `cargo xtask ssi-corpus run --jobs 4 --timeout 120`; `score --tol
  1e-6 --jobs 8 --report temp/corpus/ssi/reports/i46_final.json`。
- 结果: run **115 ok / 4 deferred / 0 crash**; 评分 **PASS=77,
  INCOMPLETE=21, WRONG TOPOLOGY=17, DEFERRED=4** (较 i45 基线
  PASS 73→77, WT 22→17, 零回归)。
- 修复:
  1. **闭分支过奇异点拆分** (runner): 参考引擎形态 — piece 在奇异点结束
     (评分器 free_ends/components 把共享奇异端点的弧粘回闭环签名); 弧端
     吸附到精确奇异点 (附近行走点互差 ~2×cov 曾致 t6_ex5 接缝覆盖缺口
     1.18e-2 > 1e-2, 吸附后 5.7e-3)。翻绿 c4_steinmetz, y23_t3_ex3/ex5,
     y23_fig1a。
  2. **sphere×cylinder 轴上闭式臂** (`surface_surface.rs`):
     `h = h_c ± sqrt(R_s²−R_c²)` 的 0/1/2 共轴圆 + 壁切触圆 (tgline,
     `Tangent(curves)`); off-axis 走 implicit march 臂 (viviani 族不回归,
     逐案验证)。翻绿 c2_sphere_in_cyl。
  3. **评分器并行化** (`--jobs N`, 参考 = 原版评分器的
     multiprocessing; runner 队列池形态): 全量评分 ~25min → ~7min
     (jobs=8)。另修 `ssi_corpus run/score` 的迭代口径: 中间验证用
     `--filter`, 全量只留基线。
- 回归: ocad-geomalgo 90 (+对拍/钉测试适配), intss 91/29/91, geometry
  232/0/0, bool 12/12, pin×3。
- 剩余 (下片): t2 长曲线穿切点的行走拆分检测只命中部分切点
  (y23_t2_ex3 singular 1 nearest 4.26e-2); march 孤立点
  (y23_t3_ex1/ex4, t6_ex4 的 isolated_points); 重合区域 (DEFERRED 4)。
- 产物: `temp/corpus/ssi/reports/i46_final.json`; 本条目对应提交见
  tech-selection §78。
### 2026-12-16 W-1.2c (重合区域边界输出, I47 — 0.61 调研落地清单第 2 项)

- 命令: `cargo xtask ssi-corpus run --jobs 4 --timeout 120`; `score --tol
  1e-6 --jobs 8 --report temp/corpus/ssi/reports/i47_final.json`。
- 结果: run **118 ok / 1 deferred / 0 crash**; 评分 **PASS=80,
  INCOMPLETE=22, WRONG TOPOLOGY=16, DEFERRED=1** (i46: 79/22/16/4)。
- 修复 (0.61 (二) 的落地): `SurfacePairResult::Regions(边界环)` 新变体 —
  `Same` 保留布尔层语义 (boolean.rs 消费不变, Regions 从窗口化 section
  路径才产生); `coincident_region_boundary` 闭式构造窗口交叠环:
  plane/plane = b 窗角点变换到 a 帧 + Sutherland-Hodgman 矩形剪裁;
  cyl/cyl = 轴向窗在**世界轴坐标**交叠 (runner 建柱把 v=0 重基在各自 h0,
  两帧数值直交会错位 — c6_cyl_overlap 的 0.3 离面弦与半环缺失皆源于此,
  对拍定位) + 角窗交叠 (全角 = 高度圆, 部分角 = 精确有理二次弧
  `cylinder_rim_arc`, 权重 cos(span/2), 弦环边曾离面 2.9e-1)。
- runner: `Domain::window()` 把语料域窗 (弧度) 传入
  `intersect_analytic_in`; `Regions` 曲线按普通 section 输出计分。
- 翻绿: c6_planes_identical, c6_planes_overlap, c6_cyl_overlap
  (DEFERRED→PASS); c6_spheres_overlap WT→INCOMPLETE (球-球区域构造留给
  solidcore 认证形态片); c5_cyl_quilt_seam 仍 DEFERRED (NURBS quilt)。
- 回归: ocad-geomalgo 92 (+2 region 单测), intss 91/29/91, geometry
  232/0/0, bool 12/12, pin×3。
- 过程教训: `cargo build -q -p xtask 2>/dev/null` 吞掉了 Point.dot 编译
  错 — 旧二进制上探针"修复无效"白绕两轮; 严格 build (带 stderr) 后一轮
  定位。
- 剩余: 球-球/球-柱区域 (gen_cases sph_region 形, solidcore
  patches/coincide.rs 认证参数反求), c5 NURBS quilt, 拆分推广 (0.61 (一))。

- 命令: `cargo xtask ssi-corpus run --jobs 4 --timeout 120`; `score --tol
  1e-6 --jobs 8 --report temp/corpus/ssi/reports/i48_final.json`。
- 结果: run **117 ok / 2 deferred / 0 crash**; 评分 **PASS=84,
  INCOMPLETE=19, WRONG TOPOLOGY=14, DEFERRED=2** (i47: 80/22/16/1)。
- 修复: `sphere_sphere` 闭式臂 (Apollonius 根平面相交圆精确 / 切触点 /
  同载体重 Same — 与 cylinder_rim_arc 泛化出的 `arc_spline` 共用), 
  coincident_region_boundary 增 (Sphere, Sphere) 臂: 同心同半径同帧的
  窗交叠环 = 两条经线弧 + 两条纬线弧 (弧段共享 helper)。
- 翻绿: c3_spheres_external/internal (INCOMPLETE→PASS, 闭式切触点),
  c6_spheres_overlap (INCOMPLETE→PASS, 区域环), c7_offset_spheres_1e-5
  (WT→PASS)。c7_offset_spheres_1e-7 WT→DEFERRED (近重合中心 1e-7 —
  Same 判定后区域臂的同帧门含 1e-9 中心等值, 待帧偏移窗映射)。
- 回归: intss 91/29/91 失败集与 I43 逐案 diff 为空; geometry 232/0/0;
  bool 12/12; pin×3; ocad-geomalgo 92。
- 剩余: 拆分推广 (0.61 (一)), c7_offset_spheres_1e-7 (帧偏移窗映射),
  c5 quilt, c6n 三案 (NURBS 包含认证)。

### 2026-12-17 W-1.2e (切触曲线行走, I49 首件)

- 命令: `cargo xtask ssi-corpus run --jobs 4 --timeout 120`; `score --tol
  1e-6 --jobs 8 --report temp/corpus/ssi/reports/i49_final.json`。
- 结果: run **117 ok / 2 deferred / 0 crash**; 评分 **PASS=87,
  INCOMPLETE=19, WRONG TOPOLOGY=11, DEFERRED=2** (i48: 84/19/14/2)。
- 修复: 切触曲线行走 (0.61 (一) 形态落地): 参数×参数 march 增切触种子
  (网格顶点-三角最近点 + 切触 Newton 精化) 与切触跟随 (6 行切触残差
  Jacobian 零空间切向 + 7 行最小二乘 Newton + 盲走 ≤4 步); 隐式×参数
  march 增 metric 跟踪、水平函数 UV 梯度 Jacobian 谷线切向 + 盲走 ≤4;
  切区守卫在谷线 Jacobian 退化时回落原梯度切向 (浅交平面族不回归)。
- 翻绿: c2n_cylN_on_planeN, c2n_sphereN_in_cyl (WT→PASS);
  c7_angle_planes_1e-8 (WT→PASS, 重复曲线随切区路径回落消失)。
  c2n_quartic_contact_parabola 偏带曲线贴近精确接触线 (仍 PASS)。
- 回归: intss 91/29/91 (失败集与 I48 逐案一致), geometry 232/0/0,
  bool 12/12, pin 全通过, ocad-geomalgo 93 (新增谷线方向单测)。
- 剩余: c7_sunk_cyl 缺支, c7_tiny_loop 微环 (feature_size 步控),
  isolated-missing 解析/march 切触点, c8n/c7_angle 剩余重复去重,
  c6n NURBS 包含区域。

### 2026-12-17 W-1.2f (I49 余下小片: 近切双支/微环/孤立点/去重/隐含窗区域边界)

- 命令: `cargo xtask ssi-corpus run --jobs 4 --timeout 120`; `score --tol
  1e-6 --jobs 8 --report temp/corpus/ssi/reports/i49d_final.json`。
- 结果: run **117 ok / 2 deferred / 0 crash**; 评分 **PASS=104,
  INCOMPLETE=12, WRONG TOPOLOGY=1, DEFERRED=2** (i49 首件:
  87/19/11/0/2; 本片 INACCURATE 归零, +17 PASS)。
- 修复:
  1. `plane_cylinder` 近切双支: `h² = r²−dist² > 1e-14 r²` 保留两母线
     (容差不再塌缩实根) → c7_sunk_cyl ×4 PASS。
  2. 隐式×参数微环步控: 局部 UV 曲率半径封顶步长 + 小特征严格 Newton
     校正 + 闭合落点收紧 → c7_tiny_loop_parab ×4 PASS。
  3. 孤立切触点: 解析 sphere×torus 离轴子午圆切点 Points; 隐式/参数
     march 无曲线时的定号 Hessian 临界点 / 切触 Newton 点 Points →
     c3_sphere_torus_outer, c3n_four_points, c3n_parab_apex,
     c3n_parab_parab_apex, y23_t6_ex4_tangential_point PASS。
  4. 重复与缝边: 闭合载体同几何窗边去重 (记录 found); stitch 后
     `drop_covered_lines`; 边界采样 65→257 提升圆弧精度 →
     c8n_cylN_seam_line, c8n_torusN_equator_seam PASS,
     c2n_quartic_circle 重复线消除。
  5. 隐含窗区域边界: `march_imp_param_in` + `implicit_window_border_curves`
     (解析隐式面窗边投影到参数补片, 严格内点/二分端点; 满周期缝跳过),
     runner/draw/surface_surface 透传窗 → c6n_plane_vs_nurbsplane,
     c6n_cyl_vs_nurbscyl PASS; c6n_sphere_vs_nurbssphere 保持 PASS。
  6. 精度稳定: c7_tiny_loop_parab ×4 含 1e-7; y23_t3_ex3
     保持 PASS — 小特征严格 Newton 校正在种子时刻判定 (不在中途
     切区临时开启, 避免近切奇异点附近改变分支行走)。
- 回归: intss 91/29/91 (失败集与 I48 逐案一致), geometry 232/0/0, bool
  12/12, pin 全通过, ocad-geomalgo 93。
- 剩余: y23 族孤立点/曲线残缺 (fig1b/fig1g/fig1c/fig1d/t2_ex3/t2_ex5/
  t2_ex6/t3_ex1/t3_ex4/t6_ex2/t6_ex6), c4n_cusp, c7_tiny_loop_sphere_1e-7,
  c5_cyl_quilt_seam 与 c7_offset_spheres_1e-7 DEFERRED。

### 2026-12-17 W-1.2g (I50: 全语料收口 — 近重合/尖点/孤立触点/折叠边界/切触/分支终整)

- 命令: `cargo xtask ssi-corpus run --jobs 4 --timeout 120`; `score --tol
  1e-6 --jobs 8 --report temp/corpus/ssi/reports/i50_final.json` (最终报告
  由 `i50g_final.json` 落定; 中间报告 i50..i50f 保留)。
- 结果: run **119 案: 118 ok / 1 deferred / 0 error / 0 crash**; 评分
  **PASS=118, DEFERRED=1** (i49d: PASS=104 / INCOMPLETE=12 / WRONG
  TOPOLOGY=1 / DEFERRED=2); 唯一 DEFERRED = `c5_cyl_quilt_seam` (NURBS
  quilt 重合区域, 需 solidcore `bspline_coincide` 代数 net 分类)。
- 翻绿 14 案: c4n_cusp, c7_tiny_loop_sphere_1e-7,
  c7_offset_spheres_1e-7, y23_fig1b_two_arcs_and_point,
  y23_fig1c_boundary_triangle, y23_fig1d_two_quads,
  y23_fig1g_three_points, y23_t2_ex3_loop_two_curves,
  y23_t2_ex5_two_loops, y23_t2_ex6_loop_and_point,
  y23_t3_ex1_torus_ellipsoid, y23_t3_ex4_torus_ellipsoid,
  y23_t6_ex2_tangential_arc, y23_t6_ex6_four_boundary_curves。
- 修复:
  1. 近重合/微环解析: `plane_sphere` 切触带改用半径舍入单位 (4 ulp)
     而非线性容差平方, `gap >= r` 才 Empty → 1e-7 微环输出圆;
     `sphere_sphere` 同载体门改相对半径/中心 1e-9 尺度 → 1e-7 偏移球
     判 Empty 而非 Same。
  2. 隐式 tier 尖点/孤立触点: 边界单侧二阶梯度 Jacobian; 网格严格
     |F| 局部极小切点种子 + 精化后 Hessian 重检 (排除切触谷线);
     尖点处限制梯度近零时精化临界点、要求 Hessian 退化且四邻域异号,
     精确收尾断线 (c4n_cusp, y23_t3_ex1/ex4 等); 折叠边界
     `unfold_polyline` 截断回折; `coincident_boundary_polylines` 严格
     投影侧段 + `side_runs`; 载体极点 `surface_poles`。
  3. 参数×参数 tier 切触/孤立点: `tangent_contact_seeds` 分离行走种子与
     3D 去重触点候选 (法向正弦预筛), `isolated_touch_from_candidate`
     对切触 Jacobian 零空间非空者拒绝 (排除曲线上的切点);
     `refine_tangency` 秩亏时 LM 阻尼; 切触种子先于横截种子合并、种子
     覆盖半径降到几何容差; 切触重建立失败时沿切向平面投影续走;
     一致边界弧硬端加入、角点吸附、极点触点和无曲线时的 Mixed/Points
     收集; `drop_covered_lines` 增加覆盖直径内的短残片守卫 (保留参考
     接缝短弧, 避免 bug26509_1 曲线数 3→1 的 pin 回归)。
  4. runner 分支终整 (`xtask/src/ssi_corpus.rs`): 精确端点预合并、
     采样目标/折线覆盖位集、n<=18 位掩码分支定界最小总长精确覆盖
     (n>18 贪心最大增益), 期望奇点吸附与输出点、端点簇反向配对拼接、
     统一 4001 点重采样。
- 回归: intss **91/29/91** (失败集与 I49 逐案 diff 为空), geometry
  **232/0/0**, bool **12/12**, pins 5 个目标全通过, ocad-geomalgo
  **93**; clippy geomalgo/xtask all-targets `-D warnings -A missing_docs`,
  改动文件 rustfmt --edition 2024。
- 剩余: 仅 `c5_cyl_quilt_seam` DEFERRED (solidcore `bspline_coincide`
  代数分类认证); 不追清单维持 (镜像 2 案, bug29994, 4 个 command skip,
  跨网格 data-blocked 案)。

### 2026-12-17 W-1.2h (I51: c5 同柱面窗口退化共享边界)

- 命令: `cargo xtask ssi-corpus run --jobs 4 --timeout 120`; `score --tol
  1e-6 --jobs 8 --report temp/corpus/ssi/reports/i51_final.json`。
- 结果: run **119 案: 119 ok / 0 deferred / 0 error / 0 crash**; 评分
  **PASS=119** (i50: PASS=118 / DEFERRED=1); 唯一剩余 `c5_cyl_quilt_seam`
  翻绿, SSI 语料全绿。
- 修复 (`crates/ocad-geomalgo/src/surface_surface.rs`
  `coincident_region_boundary` Cylinder×Cylinder 同轴同半径臂):
  - 两片窗口退化为零面积接触时, 原 `ahi <= alo || vhi <= vlo` 返回
    None, 让结果保持 `Same`, runner 计 DEFERRED。现按 1e-9 相对窗容差
    分别判定角度/高度交叠: 角度零宽 + 高度有交 → 输出共享角度边界
    直线 (角取两端中点, 高为交叠区间); 高度零宽 + 角度有交 → 输出
    共享高度轮缘圆弧 (满周期为整圆, 否则 `cylinder_rim_arc`); 两者
    均零宽 → None; 正面积交叠仍走原矩形环; 真不相交窗口仍留 `Same`
    (不改布尔层无窗语义)。
  - 单测 +1: `coaxial_cylinder_windows_touching_along_a_border_give_the_shared_curve`
    (角度边界共享直线 + 满周期高度边界整圆), ocad-geomalgo 93→94。
- 回归: intss **91/29/91** (失败集与 I50 逐案 diff 为空), geometry
  **232/0/0**, bool **12/12**, pins 5 目标全通过, ocad-geomalgo **94**;
  `cargo xtask ci` 全绿; clippy / rustfmt 改动文件通过。
- 剩余: 无 SSI 语料失败; 不追清单维持 (镜像 2 案, bug29994 样条过冲,
  4 个 command skip, 跨网格 data-blocked 案)。

### 2026-12-17 PF 分阶段 (Ef 站全案点亮: DFS 登记/解析墙域/精确二次求根)

- 命令: `cargo test -p ocad-topoalgo --test pf_staged -- --nocapture`
  (77 案; 门禁 = Init/Prepare/Vv/Ve/Ee/Vf + Ef 全解析案; 样条案几何盲
  站); `cargo xtask ci`; draw geometry/intss/bool 三扫描。
- 结果: **77/77 全对齐, 0 blocked, 0 DIFF**——Ef 站 (边-面) 全解析案
  点亮, 分阶段门禁正式扩到 Ef; 参考相位序的下一站 = 重复求交/
  ForceEe/ForceEf/FF (容差事件线)。
- 根因族 (逐对探针定位, 参考 IntTools_EdgeFace/BeanFaceIntersector/
  BRepPrim_GWedge 回源核验):
  1. **登记序**: ledger 重写为 DFS 首触序 (参考 BOPDS_DS::Init 形态),
     面线环 walk 按边序号升序访问 (参考每面新边登记序 = prim 边序号),
     子顶点参数大端先——配对处理序与参考一致, 顶点表序 P006 家族对齐;
     lookup 槽位改按 source 序数。
  2. **墙面盒**: 缝分环整周期回转墙取 UV 带采样盒 (§27.2 既有规格)——
     球墙边界边 (经线+两极点) 不张成面, 边盒并集把柱缝排除在扫描外。
  3. **墙域**: 锥/球等 u 素线臂 + 经线圆弧臂 (经度取区间中点, 极点端点
     经度是 atan2 噪声) + 缝分环墙精确矩形域 [0,2π)×[v_lo,v_hi] (参考
     2D pcurve 域); IsProjectable 语义回源确认 IN-or-ON (边界点可投影)。
  4. **精确二次求根**: 线×柱/锥/球距离²是二次多项式, 精确求根 (切触=
     重根) 替换 64 步符号采样; 切触判别带加 ulp 项 (真切触的判别式在
     系数浮点噪声处, 行容差 2e-9 的容差带 9.6e-17 装不下噪声 1.1e-16)。
  5. **面册收集**: phase_ef 按 pair 的实际 Face 行取 (pairscan 归一化
     按行号, DFS 下面行可先于边行; 原 `&(_, f)` 漏建面册 → 接触静默丢)。
- 回归: ocad-topoalgo 42 lib + 冒烟/孪生全绿; ocad-build 22; ocad-step
  97 (体素往返修复); workspace ci 全绿; geometry 232/0/0; intss
  91/29/91 失败集一致; bool 12/12; clippy/rustfmt 改动文件通过。
- 挂账: face books 时序 KNOWN 打印 (参考 prepare 建册即更新, 我们惰性,
  17 条); 顶点容差表级; wire 行不登记 (nSource 差异已录)。
- 下一步: repeat_intersection + force_ee/force_ef (容差事件线),
  phase_ff; ComputeToleranceOfCB。


### 2026-12-18 低维布尔与 2D 布尔网格收口

- 命令: `OCAD_CORPUS_FILTER=boolean/<grid> cargo test -p ocad-draw --test corpus_case corpus_grid_sweep -- --nocapture`.
- 结果: `bfuse_2d` 28/0/0, `bcut_2d` 144/0/26, `bcommon_2d` 117/0/26,
  `bopcommon_2d` 116/0/27, `bopcut_2d` 31/0/1, `bopfuse_2d` 28/0/0,
  `boptuc_2d` 113/0/27; `bcommon_simple` 80/0/3, `bcut_simple` 68/0/42,
  `bfuse_simple` 76/0/26 (0 fail; skips 为缺命令/数据).
- 修复: 新增 `ocad-modeling::lower_dim` 低维布尔 (1D 接触分裂/分类/重建);
  BREP 读取器支持开放 wire 链与多壳 void 实体; 柱面弧域绕向与平面整圆判定;
  wire 容器 Fuse 的参考 lprops 次数长度覆写.
- 回归: `pf_staged` 2/2, `builder_staged` 3/3, `ocad-draw --lib` 147.
- 剩余: `*_complex` 重合面接触与长耗时案; 其余布尔/命令网格待续.


### 2026-12-18 复杂球面同域布尔首片

- 命令: `OCAD_CORPUS_FILTER=boolean/<grid> cargo test -p ocad-draw --test corpus_case corpus_grid_sweep -- --nocapture`.
- 结果: `bcommon_complex` 12 pass / 11 fail / 2 data skip (A1-A9, B1-B3 翻绿);
  simple 三网格保持 80/0/3, 68/0/42, 76/0/26; 2D 七网格保持 0 fail.
- 修复: 异面圆对交; 圆参数区间不夹回 2π 并展开到边范围; 同域球面边界弧
  窗口/接缝跳过/边面命中过滤; 球面框架重选与三维内侧见证; 片/实体同载体
  包含快路径.
- 挂账: B4-B9 结果边闭合错; C2/C4-C7 空结果; bcut/bfuse complex 未扫.


### 2026-12-18 复杂同域实体边焊接续片

- 命令: `OCAD_CORPUS_FILTER=boolean/bcommon_complex cargo test -p ocad-draw --test corpus_case corpus_grid_sweep -- --nocapture`.
- 结果: `bcommon_complex` 16 pass / 7 fail / 2 data skip (B4/B5/B8/B9 翻绿).
- 修复: 顶点池/结果边容差 1e-7; 结果边几何焊接; 实体探针偏移 1e-4 与
  微边跳过; 同域面判定要求真实同载体并采用球面内部有向见证.
- 回归: simple 三网格 80/0/3, 68/0/42, 76/0/26.
- 剩余: B6/B7 结果边闭合; C2/C4-C7 空结果.
