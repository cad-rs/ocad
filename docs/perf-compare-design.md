# 跨内核 CAD 操作与 STEP I/O 性能比较工具设计（暂名 cadperf）

- 日期: 2026-12-24
- 状态: P0 已完成；P1 进行中（2026-12-24：8 个 Rust 内核适配器均已接入：`solidcore`、`springrep`、`scx`（工具链 1.100.0）与 `workpiece` 支持基元/布尔/圆角/倒角/STEP 读写，新增 8 个曲面布尔用例后共 18 个闭式用例全部通过；`brepkit` 与 `cadrs` 缺圆角/倒角（16/18），`popkern` 缺 cone/圆角/倒角（15/18），`ocad` 缺圆角/倒角（16/18）；支持 `--memory` 独立进程峰值 RSS 轮；本机 macOS 全量 8 内核计时与 RSS 摘要已写入 `docs/perf-results/2026-12-24-macos-aarch64.md`；同日新增 OCCT 8.0.2 参考列 `occt`（cadrum 0.9.3 封装，18 个闭式用例全部通过），9 内核全量计时与 RSS 摘要已写入 `docs/perf-results/2026-12-24-macos-aarch64-nine-kernels.md`；同日新增 OCCT-Rust 列 `occtrust`（`Thrivima-Labs/OCCT-Rust`，纯 Rust 移植 OCCT 8.0.2，18 个闭式用例全部通过），10 内核（9 个 Rust 内核 + OCCT 8.0.2 参考列）全量计时与 RSS 摘要已写入 `docs/perf-results/2026-12-24-macos-aarch64-ten-kernels.md`。Linux 实测与 STEP 写出的独立/交叉读取器验证待续）。当前比较已调研的 Rust 内核（含受限 ocad 适配器）与 OCCT 8.0.2 参考列，以及 OCCT-Rust 纯 Rust 列
- 对应需求: `docs/requirements.md` §5.2（性能对标方法、计分规则、单线程基线）、§5.6（语料与基准）、§5.7（许可）；竞品调研见 `docs/competitor-survey.md`
- 相关工具: `cargo xtask step-bench` / `assembly-bench` / `step-assembly-bench`（ocad 自身回归门，保留）；`xtask/src/conformance_adapter.rs` 与 `brep-conformance`（正确性口径）

## 0. 目标、非目标与关键决定

**目标**

1. 独立于 `ocad` 内核依赖图的性能比较工具：在**同一台机器、同一组输入、同一操作层次**下，对多个 CAD 内核的建模操作与 STEP 读写计时、验证结果、比较并产出可复现报告。
2. 首批覆盖已经调研过的 Rust 内核：`ocad`（受限：基元/布尔/STEP 读写，当前基元含 box/cylinder/sphere/cone/torus）、`solidcore`、`scx`、`cadrs`、`brepkit`、`popkern`、`springrep`、`Workpiece`；`geop` 作为第二梯队按需接入（`truck` 不比较）。ocad 的其余操作待其公开 API 稳定后再补充。
3. **`solidcore` 与 `scx` 是两个完全独立的内核条目**：不同源码 pin、不同适配器、不同构建、不同结果列；报告里不合并、不互相继承成绩，只允许在元数据里标注血缘关系。
4. 内核可以随时增加或删除：新增一个内核只增加一个适配器目录和一个注册清单，不改核心代码、不改用例定义；删除/禁用同理。
5. 结果可用于工程决策：给出绝对值与相对比值，同时给出完成率、正确性判定、失败/拒绝/不支持分类、中位数与 99 分位、机器与负载、可复现命令。

**非目标**

- 不是一致性测试套件：不替代 `brep-conformance`、DRAW 测试或 `ocad` 内部回归门。正确性验证只用于判断某次计时是否有效（做对了才计时）。
- 不是 profiler：不做函数级分析；需要时用各内核自己的 profiler（如 solidcore 的 samply 脚本）。
- 不是 CI 门禁：大型 STEP 文件与全套内核耗时长，按周期/手工运行；小规模子集后续可挂趋势任务。
- 第一阶段不比较 OCCT/C++ 内核，也不比较 wasm 形态；后续可能加入 OCCT 参照列（目前不确定）。协议是独立进程的 JSON-line，对语言中立，后续加一个 C++/OCCT 适配器即可作为独立列接入，不需要改驱动与用例格式。

**关键决定**

- **不新开仓库**：工具直接放在本仓库的 `perf/` 下，作为一个**独立的嵌套 Cargo workspace**（根 `Cargo.toml` 添加 `exclude = ["perf"]`），有自己的锁文件与构建目录，不进入 ocad 正常工作区，也不参与 `cargo test --workspace` / `clippy --workspace` / wasm / MSRV / `deny.toml` 检查。
  - 原因：各内核工具链不同（例如 cadrs 要 nightly，其他要 1.99/1.96）、依赖重（部分带 GUI/大依赖）、许可不同（`brepkit`、`popkern` 是 AGPL-3.0-only），不能进入 ocad 的依赖图或发布物；同时内核增删不能影响 `ocad` 的构建与 `cargo xtask ci`。
- **驱动放在 `xtask`**：按 `AGENTS.md` 规则 1，跨内核比较的入口是 `cargo xtask perf ...`；驱动、协议客户端、统计与报告代码在 `xtask/src/perf/`，只依赖仓库已有依赖与 `perf/crates/cadperf-protocol`（纯 serde 类型的小包），不链接任何内核或外部 crate。
- **外部内核用 dev-dependencies 接入**：每个内核适配器是 `perf/adapters/<id>/` 下的独立 Cargo 包（各自带 `[workspace]` 与锁文件），内核 crate 写在适配器包的 `[dev-dependencies]` 中，适配器实现为 `[[example]] adapter` 目标——Cargo 的 dev-dependencies 对 examples/tests/benches 可用，对普通构建不可用，因此正常构建不会拉入内核，也不会误发布。
  - 适配器由驱动按 `--manifest-path perf/adapters/<id>/Cargo.toml --example adapter --release` 单独构建；不同内核工具链、依赖版本、git 源互不冲突，一个适配器失败不影响其他内核。
  - 拉取的固定内核源码放在仓库根 `temp/perf/vendor/<id>/`（由 `temp/` 规则 git 忽略），适配器清单用相对路径依赖它；所有下载的内核源码、构建产物、语料缓存与运行结果都在 `temp/perf/{vendor,target,corpus,results}/`，不进入仓库交付物。
- **`ocad` 先以受限适配器接入**（2026-12-23 决定）：ocad 公开 API 还在演进，当前映射已稳定的基元（box/cylinder/sphere/cone/torus）、布尔运算与 STEP 读写（`perf/adapters/ocad/`，dev-dependencies 指向本仓库 `crates/ocad-*`，`local = true`）；其余操作在内核接口稳定后再补，未支持操作按 `unsupported` 统计。
- 每个内核一个独立适配器包（自己的依赖解析与锁文件），由驱动分别构建；一个适配器构建失败不影响其他内核。
- **本轮比较范围不含 `truck`**：其上游已不再更新，不纳入性能比较（2026-12-23 决定）。
- **构建配置口径**：默认按每个内核**官方推荐/文档中的最佳配置**构建并完整记录（profile、LTO、features、RUSTFLAGS、工具链、配置开关等）；可另跑一组统一 stock release 配置单独列出，不与最佳配置列混算。
- **目标平台**：native 的 macOS 与 Linux 都支持；同一次对比的两边必须同 OS、同架构。Windows 暂不纳入。
- **外部语料范围**：NIST、OCCT 测试数据、KiCad 等许可/再分发不明确的语料只作本机输入，放 `temp/perf/corpus/`，不进入仓库、不随报告发布；报告中只记文件标识/哈希与参考值。
- **结果保存**：原始数据与逐次记录默认留在本机 `temp/perf/results/`；把摘要报告（含可复现命令、manifest 哈希、机器与内核 pin，不含外部语料内容）提交到 `docs/perf-results/` 作为长期台账。
- 计时主口径是**工作进程内部围绕内核调用测得的单调时钟时间**（同时记录 CPU 时间作辅助参考）；驱动侧同时记录往返墙钟和协议开销基线用于校准。STEP I/O 拆开「文件 I/O」与「内存中的解析/写出」两个阶段。
- 计时、内存、正确性验证分阶段；默认单线程（需求 5.2 第 5 条），多线程另记一组，不混列。
- **验证口径**（2026-12-23 决定）：P1 用闭式真值、几何不变量与有效性/闭合性检查；P2 对 STEP 写出与复杂操作引入独立第三方/交叉读取器互验；拓扑计数只作参考记录，不作为精确相等门槛（不同内核的缝边与面拆分合法不同）。

## 1. 参考实现与采用/分歧

按规则 6 先核对已有成熟做法，不自行发明数据流：

| 参考 | 已核实的做法 | 本工具采用 | 有意分歧 |
|---|---|---|---|
| `brep-conformance`（`temp/corpus/conformance/repo`） | 每内核一个独立进程适配器；JSON-line 协议，句柄表持有实体；适配器只做薄映射并把内核拒绝转成类型化结果；内核注册清单 pin 提交与版本，适配器在各自仓库独立构建 | 采用「独立进程 + JSON-line + 句柄表 + 薄适配器 + 类型化拒绝 + 注册 pin」这一经过验证的形态；操作名尽量沿用其公开词汇（box/cylinder/extrude/union/difference/fillet/offset/mesh/read_step/write_step/volume/area/classify 等） | 本工具关注计时而非打分：协议增加 `prepare`/`time`/`verify` 阶段、重复次数、每迭代耗时、内存计数、能力声明；不依赖其适配器仓库，也不复用其用例评分代码 |
| solidcore STEP reader bake-off（`temp/face-window-survey/repos/solidcore/crates/solidcore-step/bench/run.py`） | 同一语料、同一 manifest 跑多个 reader；`opened/refused/timeout/crashed` 分类；按参考体积 0.1% 校验；比较同一轮运行内的中位数/90 分位/最慢；明确提示进程启动时间会进入墙钟 | 采用状态分类、参考体积校验、同一轮交错比较、语料 manifest 与 SHA-256 pin | 不用「每次一进程」的墙钟作为主指标（含启动开销）；用常驻工作进程 + 内部阶段计时，另记启动时间与端到端墙钟 |
| solidcore `scripts/perf/replay_recipes.py` | 清单对输入与二进制做内容哈希且不暴露本机路径；重复轮次、超时、CPU 时间、max RSS；失败样本有独立状态，不能伪装成成功 | 采用清单哈希、路径无关的公开结果、失败分类与资源上限 | 计时对象换成多内核中性用例与内核调用；内存主指标增加可重置的堆峰值统计 |
| `scx` 的 `bbench`（`temp/scx/data/src/bbench.rs`）与 brep-bench | 用例声明闭式体积/面积真值，结果按 built/refused/wrong 分类；正确性用独立真值而非某一内核输出 | 采用闭式真值与分类思想；用例真值来自解析公式或独立参考，不取任一被测内核输出 | 不执行上游 runner/脚本；用例格式自建，只借鉴字段形状 |
| cadrs `tools/kernel_perf.py` | 每用例独立进程（超时只影响单例）、按单线程（`RAYON_NUM_THREADS=1`）与默认线程分别跑、比较 CPU 时间而非共享机器上的墙钟、报告中位数与双方都完成用例的几何平均、记录负载与提交 | 采用单线程基线、失败/未完成用例单独统计、记录负载与提交、共享用例比较口径 | 本工具用常驻进程内计时避免每用例进程启动；比较同一内核自身 API 层操作而不绑定 cadrs 的 DRAW 脚本格式 |
| `ocad` 的 `xtask/src/step_bench.rs`、`assembly_bench.rs`、`conformance_adapter.rs` | 流式/峰值 RSS/报告 TSV；进程内 JSON-line 适配器；语料工具链 | 保留为 ocad 自身回归与语料工具，不替代；ocad 侧适配器复用同类进程内映射经验 | 跨内核比较统一走 `cargo xtask perf`，但不让外部内核进入根 workspace 依赖图 |

## 2. 总体架构

```
ocad/
  Cargo.toml                    # 仅加 exclude = ["perf"]；ocad 自身依赖图不变
  xtask/src/perf/               # 驱动：cargo xtask perf ...（调度、协议客户端、统计、校验、报告）
  perf/
    Cargo.toml                  # 嵌套 workspace：protocol、adapter-sdk
    crates/
      cadperf-protocol/         # 协议 v1 的类型与序列化（JSON-line），版本协商（无内核依赖）
      cadperf-adapter-sdk/      # Rust 适配器 SDK：服务循环、句柄、计时、panic 隔离、可选分配计数
    adapters/
      solidcore/                # 独立包/独立 [workspace]/锁文件；solidcore 在 [dev-dependencies]
        Cargo.toml
        examples/adapter.rs
      scx/                      # 与 solidcore 分开的目录、pin、适配器
      ocad/                     # 本地源码 local=true；dev-dependencies 指向 crates/ocad-*
      cadrs/
      brepkit/
      popkern/
      springrep/
      workpiece/
      occt/                     # OCCT 8.0.2 参考列：通过 cadrum 0.9.3 封装
      occtrust/                 # OCCT-Rust（occt-rs）纯 Rust 内核列：独立 pin 与适配器
      (geop/ ... 按需)
    cases/                      # 内核无关用例（JSON/TOML）+ 生成器
    corpus/manifest.toml        # 外部 STEP 语料 pin（URL/提交/SHA-256/许可/参考值）
  temp/perf/                    # git 忽略：vendor/<id>/、target/、corpus/、results/
```

运行关系：

```
cargo xtask perf ... (驱动，位于根 workspace)
  ├─ 读取 perf/cases/ 与 perf/adapters/*/kernel.toml（或 kernels.toml）
  ├─ 按需 cargo build --example adapter --manifest-path perf/adapters/<id>/Cargo.toml
  │    （profile/features/工具链按该内核 kernel.toml；内核位于 dev-dependencies；
  │      固定源码在 temp/perf/vendor/<id>）
  └─ 对每个内核启动一个常驻工作进程
         stdin/stdout: JSON-line 协议
         工作进程内部：adapter → 该内核公开 API
```

驱动不链接任何内核；工作进程崩溃/超时/拒绝只影响该 (内核, 用例)，驱动记录状态后继续或重启进程。报告只依赖 `temp/perf/results/<run>/manifest.json` 与原始记录，即使适配器已删除也能重放与对比旧数据。`perf/` 有独立的 workspace 检查命令（如 `cargo test --manifest-path perf/Cargo.toml`），不纳入 `cargo xtask ci` 的默认工作区构建。

## 3. 协议设计（v1）

传输：UTF-8 JSON，每行一个请求/响应；stdout 只允许协议行，日志/debug 走 stderr。请求带递增 `id`；响应为 `{"id":N,"ok":...}`、`{"id":N,"err":{"kind":...,"reason":...}}` 或 `{"id":N,"crash":"..."}`（适配器捕获到 panic 时）。拒绝类型沿用三分类：`unsupported`（内核没有该能力或几何类别）、`invalid`（用例参数/几何非法）、`failed`（内核接受请求但计算失败）；另由驱动记录 `timeout`、`crash`、`wrong`、`setup-error`。

**方法集**

| 方法 | 计时 | 作用 |
|---|---|---|
| `hello` | 否 | 返回内核名、版本、协议版本、声明的操作/特性集合、生效配置（线程数、容差、环境变量覆盖） |
| `prepare` | 否 | 建立输入句柄：构造基元、布尔生成中间实体、从 STEP 文件加载输入体；结果存入句柄表。可以批量描述多步准备脚本 |
| `load_file` | 否 | 把 STEP 文件读入工作进程内存并保存为字节句柄（为纯解析计时准备输入，不计入解析时间） |
| `time` | **是** | 执行一个操作（或一个操作序列），按 `warmup`/`min_time_ms`/`max_iters` 在进程内重复；每次迭代只对内核调用（或序列）计时，返回每迭代 `ns`、最后结果句柄、按迭代统计的预复制开销（若有）与序列的分步耗时 |
| `verify` | 否 | 对结果句柄调用内核的度量/有效性查询，返回 `valid/closed/volume/area/bbox/faces/edges/vertices/shells/solids` 等；驱动用独立真值判定 `ok/wrong` |
| `release` / `reset` / `shutdown` | 否 | 释放句柄 / 清空句柄表与临时状态 / 退出工作进程 |

协议交互示例（第 1 次构建输入并计时布尔减）：

```json
→ {"id":1,"method":"hello"}
← {"id":1,"ok":{"name":"solidcore","version":"...","protocol":1,"ops":["box","cylinder","difference","volume","area","read_step","write_step"]}}
→ {"id":2,"method":"prepare","script":[{"let":"a","op":"box","args":{"size":[40,30,20]}},{"let":"b","op":"cylinder","args":{"radius":5,"height":20}}]}
← {"id":2,"ok":{"handles":{"a":1,"b":2}}}
→ {"id":3,"method":"time","op":"difference","args":{"a":1,"b":2},"min_time_ms":100,"max_iters":10000}
← {"id":3,"ok":{"result":3,"iters":4210,"durations_ns":[21000,19800,20500],"precopy_ns":[]}}
→ {"id":4,"method":"verify","handle":3}
← {"id":4,"ok":{"valid":true,"closed":true,"volume_mm3":22429.2,"area_mm2":...,"faces":7,"edges":...,"vertices":...}}
```

**计时语义（关键约定）**

- 工作进程在调用内核公开 API 前启动 `Instant`，内核调用返回后停止；句柄表插入、JSON 编解码、日志、验证与结果释放都在计时区外。
- 每次迭代的输入必须是可复用的已准备状态。对消费/可变输入的内核（例如接收 `&mut Topology` 的接口），适配器在**计时区外**为本次迭代复制输入，并单独记录 `precopy_ns`；内核操作耗时只统计内核调用本身。复制开销随原始数据一起报告，不做隐藏。
- 迭代次数由用例给出下限/上限，驱动按 `min_time_ms`（默认 100 ms）自适应加到足够样本；每个 (内核, 用例) 先做固定预热（默认 1 次完整准备+运行，单独记录，不计入统计），再测正式样本。大操作可只测 1–3 次，此时 `p99` 记为 `null` 并给出 `n`，不伪造分位。
- 单次迭代结果保留到 `verify`，中间迭代结果在计时区外释放，避免内存随迭代增长。超时按驱动侧墙钟强制终止进程并记录 `timeout`，不把半途数据计入。
- 同样记录驱动侧「请求→响应」墙钟往返，以及空操作的往返基线（`noop`），用于暴露协议/IPC 开销；主报告以工作进程内计时为准，若往返与内部计时差异异常则标记告警。

**STEP I/O 的分层计时**

- `step_read`：
  - 主指标 `parse`：输入字节已由 `load_file` 准备在内存中，计时区只包含「字节 → 内核 B-rep/装配」的调用时间；
  - 辅助指标 `io_read`：适配器用同一标准库读文件到内存的时间（或驱动侧端到端墙钟），与 `parse` 分列；`io_read + parse` 给出端到端文件加载时间。
- `step_write`：
  - 主指标 `serialize`：内核把内存实体写成字节/字符串到内存的时间；
  - 辅助指标 `io_write`：把结果字节写到磁盘文件的时间（单独记录，不计入 `serialize`）。
- 文件缓存状态、文件大小、实体数、输入是否在页缓存中如实记录；同一轮内所有内核读取同一路径/同一字节内容，按相同顺序预热。
- 一次性整文件 API 与流式 API 都映射到同一语义：适配器使用内核公开的推荐入口并声明 `config.api_mode = "whole_file" | "streaming"`；流式分块大小如可配置则固定并记录，不把适配器自行实现的分块算法算作内核成绩。

## 4. 用例模型与操作矩阵

用例是内核无关的声明式数据；操作词汇与 `brep-conformance` 对齐，适配器用 `hello.ops` 声明自己支持的基础操作，用例声明 `requires`，缺能力时该内核该用例直接记为 `unsupported`（单独统计，不进入失败率的分母混算，报告同时给出「全部用例完成率」与「声明支持用例完成率」）。

**阶段划分**

1. `prepare`（不计时）：构造输入实体、建立中间结果或加载 STEP 字节；失败记为 `setup-error`。
2. `timed`（计时）：一个操作或一个有依赖顺序的操作序列（用例字段定义顺序与参数引用）；序列同时返回总耗时与每步耗时；每步都要求内核成功。
3. `verify`（不计时）：P1 执行内核自身查询并由驱动与用例声明的真值比较；真值来自闭式公式（解析几何体积/面积/包围盒）、已知不变量（`vol(A∪B)+vol(A∩B)=vol(A)+vol(B)` 等）或带语料许可与来源的参考值，不得用任一被测内核的输出作为真值。P2 对 STEP 写出与复杂操作增加独立第三方/交叉读取器验证。有效性、闭合性、体积、面积、包围盒是判定项；面/边/顶点等拓扑计数只记录作参考，不做精确相等门槛，因为不同内核对缝边、共面合并、面拆分可以合法地产生不同计数。
4. 结果判定：`ok`（完成且通过验证）才参与计时统计；`wrong`（完成但验证失败）、`refused`、`unsupported`、`failed`、`timeout`、`crash`、`oom` 分别计数和展示，原始耗时仍保留备查。

用例片段示例（数值仅作形状说明，正式真值由用例生成器/参考值提供）：

```json
{
  "id": "boolean/box-cut-through-cylinder",
  "group": "boolean",
  "requires": ["box", "cylinder", "difference", "verify"],
  "prepare": [
    {"let": "a", "op": "box", "args": {"size": [40, 30, 20]}},
    {"let": "b", "op": "cylinder", "args": {"radius": 5, "height": 20}}
  ],
  "timed": [{"op": "difference", "args": {"a": "$a", "b": "$b"}, "result": "$r"}],
  "verify": {
    "handle": "$r",
    "expect": {"valid": true, "closed": true, "volume_rel": 1e-6}
  },
  "timeout_s": 30,
  "mem_limit_mb": 512
}
```

**首批用例矩阵**

| 组 | 用例（起点） | 计时内容 | 验证 |
|---|---|---|---|
| 基元 | box、cylinder、sphere、cone、torus | 构造调用 | 闭式体积/面积/包围盒/拓扑计数 |
| 构造特征 | extrude（多边形/圆轮廓）、revolve（矩形/圆轮廓） | 轮廓+拉伸/旋转调用（轮廓准备不计时） | 闭式体积/面积 |
| 布尔 | box−cylinder、cylinder−cylinder（同轴管）、sphere−sphere（union/intersection/difference）、sphere−box（intersection）、sphere−cylinder（intersection/difference）、box−torus（difference） | 单个布尔调用；多步序列另记总耗时 | 闭式体积/面积、有效闭合 |
| 圆角/倒角 | box 单边/全部边等半径圆角、chamfer | 单个操作 | 有效闭合、体积/面积合理闭式或参考范围、面数区间 |
| 偏移/抽壳 | 简单 offset/thicken/shell（按内核能力） | 单个操作 | 有效闭合、厚度/体积闭式或参考 |
| 细分 | box/cylinder/sphere/NURBS 面在固定弦高下的 mesh | 三角化调用 | 三角数非零、水密、体积/面积逼近源几何 |
| 测量/查询 | volume/area/bbox、点分类、最近点/投影（按支持情况） | 查询调用 | 闭式值/同点集判定 |
| STEP 读 | 小/中/大文件（解析曲面、NURBS、装配、合成 50 MB/500 MB） | `parse` 与 `io_read` 分列 | 成功打开、实体数、闭合性、体积/面积对照参考值 |
| STEP 写 | 由构造或导入得到的体写出 | `serialize` 与 `io_write` 分列 | 能被独立读者读回且几何属性一致；同一内核回读只作自洽检查 |
| STEP 往返 | read → write → read | 分阶段记录 | 往返后体积/面积/拓扑计数在容差内 |
| 真实零件序列 | bracket/housing/带孔板等「基元+布尔+圆角+网格」序列（可参数化规模） | 序列总耗时与每步耗时 | 每步有效 + 最终闭式或参考属性；用于贴近 5.2「真实零件和操作序列」，不替代微用例回归监控 |

用例参数要固定容差/弦高/配置，并与内核实际接受值一起写入报告；内核默认容差不可改时记录默认值，不强行对齐数值。后续可扩展装配、大文件流式结构、更多建模操作；是否加入某个用例只看是否有跨内核可比的公开 API。

**语料**

- 自有合成 STEP 生成器（固定种子、可重复生成；内部几何为解析闭式，真值独立计算）覆盖不同大小与拓扑复杂度，并生成 50 MB/500 MB 大文件，避免把大文件入库。
- 外部只读语料通过 `perf/corpus/manifest.toml` 固定来源、提交/URL、SHA-256、许可与参考体积：现有 `temp/corpus/step`（主库 27、NIST 33）、`temp/corpus/fixtures`、`temp/corpus/conformance` 的 STEP 夹具、solidcore bench 的 `references.tsv` 参考值、`~/works/opencascade-dataset-7.9.0`（OCCT 测试数据，仅本机只读按许可处理）；下载缓存到 `temp/perf/corpus`（git 忽略），运行前校验哈希。没有明确许可或不能再分发的语料只作为本机外部输入，不进入仓库、不随报告发布。
- 第一步先跑主库/NIST/合成小中型与 50 MB 合成大文件；500 MB 作为手工/夜间大跑，避免日常抖动与磁盘压力。

## 5. 初始内核清单与增删机制

**首批启用（`perf/adapters/<id>/kernel.toml`，由 `cargo xtask perf` 读取）**

| id | 上游 / 本地来源 | 许可（按快照 Cargo.toml） | 适配器形态 | 备注 |
|---|---|---|---|---|
| `ocad` | 本仓库 working tree（记录运行时 git HEAD） | MIT | `perf/adapters/ocad/`，`local = true`，dev-dependencies 指向 `crates/ocad-*` | 已接入：基元（box/cylinder/sphere/cone/torus）/布尔/STEP 读写；圆角/倒角 unsupported |
| `solidcore` | `tangency-labs/solidcore`，独立 pin | Apache-2.0 | `perf/adapters/solidcore/`（独立包、`[workspace]`、锁文件） | **独立列**；不与其他内核共享适配器 |
| `scx` | `tangency-labs/scx`，独立 pin（其内部 pin 的 solidcore 版本不用于替换本行 solidcore） | Apache-2.0 | `perf/adapters/scx/`（与 solidcore 完全分开的包与锁文件） | 已接入：基元/布尔/圆角/倒角/STEP 读写（Rust 1.100.0）；**独立列**，能力缺口/拒绝按实际统计，不与 solidcore 合并 |
| `cadrs` | `netrondev/cadrs`，独立 pin | MIT OR Apache-2.0 | `perf/adapters/cadrs/` | 已接入：只需 `cadrs_kernel`，避开 Bevy 应用依赖；记录其 nightly 工具链（当前稳定工具链可构建内核） |
| `brepkit` | `andymai/brepkit`，独立 pin | AGPL-3.0-only | `perf/adapters/brepkit/` | 已接入：基元/布尔/STEP 读写（独立拓扑）；独立构建、独立进程，绝不链接进 ocad；发布前核对 AGPL 义务 |
| `popkern` | `popkern-dev/popkern`，独立 pin | AGPL-3.0-only（以快照 Cargo.toml 为准，修正调研名录里的笼统“开源”） | `perf/adapters/popkern/` | 已接入：基元（box/cylinder/sphere/torus）/布尔/STEP 读写，cone/圆角/倒角暂 unsupported；独立构建、独立进程 |
| `springrep` | `springcraft-ai/springrep`，独立 pin | MIT OR Apache-2.0 | `perf/adapters/springrep/` | 零外部依赖，适合作为协议验证的首个外部适配器 |
| `workpiece` | `geop-cad/Workpiece`，独立 pin | MIT OR Apache-2.0 | `perf/adapters/workpiece/` | 已接入：基元/布尔/圆角/倒角/STEP 读写；只依赖 core/lib/ops 内核库，避开桌面与渲染宿主 |
| `occt` | `lzpel/cadrum` 0.9.3（封装 OCCT 8.0.2），独立 pin | MIT（cadrum）+ LGPL-2.1-with-OCCT-exception（OCCT） | `perf/adapters/occt/` | 参考列（C++ OCCT 经 Rust 绑定驱动）：基元/布尔/圆角/倒角/STEP 读写；预编译 OCCT 8.0.2 静态链接、独立进程、不链接进 ocad |
| `occtrust` | `Thrivima-Labs/OCCT-Rust`（`occt-rs`，纯 Rust 移植 OCCT 8.0.2），独立 pin | LGPL-2.1-only WITH OCCT-exception-1.0 | `perf/adapters/occtrust/` | 已接入：基元/布尔/圆角/倒角/STEP 读写；直接依赖上游 9 个内核 crates（prim/bop/fillet/io/topo/gprop/check/gp/brepadaptor），独立构建、独立进程，不链接进 ocad |

**OCCT 参考列构建说明（2026-12-24）**

- `occt` 通过 `lzpel/cadrum` 0.9.3（pin `eec78062bae6`）封装 OCCT 8.0.2；cadrum 的 build script 在首次构建时从 GitHub Release `occt-8_0_2_rev0` 下载目标平台的预编译 OCCT 8.0.2 静态库 tar.xz（macOS aarch64 约 18 MB，已验证）。
- 网络受限时可先把 `occt-8_0_2_rev0-<target>.tar.xz` 下载到本机，再用 `CADRUM_PREBUILT_URL=file:///abs/path/...tar.xz` 构建；`kernel.toml` 的 `unset_env = ["OCCT_ROOT"]` 会移除宿主机 OCCT 环境变量，避免 cadrum 误用其他版本（例如宿主机上的 OCCT 7.9）。
- cadrum 0.9.3 未暴露 BRepCheck；适配器的 `verify` 通过体积/面积/包围盒有限且非零、拓扑计数非空以及用例声明的闭式真值判断有效性，`vertices` 记为缺省（报告留空）。这一点已写入 `hello.config` 与测量备注。

**OCCT-Rust 列构建说明（2026-12-24）**

- `occtrust` 通过 `Thrivima-Labs/OCCT-Rust` 工作区（pin `0225436fec7d`，纯 Rust，上游 crates 仅使用路径依赖与标准库）接入；适配器 `perf/adapters/occtrust/` 在独立包与锁文件中以 `[dev-dependencies]` 路径引用上游 prim/bop/fillet/io/topo/gprop/check crates，不依赖宿主机 OCCT 或预编译库。
- 上游源码由 `cargo xtask perf fetch --id occtrust` 以 sparse checkout 拉取到 `temp/perf/vendor/occtrust/`；`kernel.toml` 固定 commit、许可证与 sparse 模式（根 `Cargo.toml`/`Cargo.lock`、许可证文件与 `crates/**`）。
- 构建差异（macOS 链接 shim）：上游几何 crate 在 `extern "C"` 中声明 glibc `sincos` 以保持与 OCCT 逐位一致，macOS libSystem 无该符号，直接链接失败；适配器仅在 `cfg(target_os = "macos")` 下提供同名本地符号转发到 `sin`/`cos`（Linux 不启用，上游源码不改），`hello.config` 与结果备注记录该平台差异。
- 适配器 `verify` 使用上游 shape validity analyzer（开启几何控制）与 gprop 体积/面积计算判定 `valid`/`closed`，拓扑计数通过 shape map 去重统计；遇到上游尚未移植的精确 pcurve 自交检查返回 `NotImplemented` 时，按上游 fillet 测试同样做法退回仅拓扑控制，并在 `check_notes` 记录跳过项。

**第二梯队与后续候选（同样只需加目录与注册，不改核心）**

- `ocad` 的其余操作：待公开 API 稳定后按同样形态补充到现有 `perf/adapters/ocad/`。
- `geop`：`MIT OR Apache-2.0`，已有 `ops/geop-ops-step` 与基础操作，可补 STEP/建模组。
- `rcad-pro`：本地只读参照库，非竞品，能否作为可选参照由用户另行确认；不进入默认列表，也不复制其代码。
- `Fornjot`：已停止开发、无 STEP，默认不纳入比较。
- `truck`：上游已不再更新，**不比较性能**（2026-12-23 决定），不建立适配器。

**增加/删除内核的流程**

- 增加：新建 `perf/adapters/<id>/` 包（kernel.toml 记录 id、名称、上游、pin commit/tag、许可、工具链、构建/运行参数、配置、启用与否；`Cargo.toml` 的 `[dev-dependencies]` 指向 `temp/perf/vendor/<id>` 或本仓库 crates；`examples/adapter.rs` 实现协议与 `hello.ops`）；`cargo xtask perf doctor --id <id>` 拉取/校验 pin，`cargo xtask perf build --id <id>` 构建，`cargo xtask perf list` 自动出现。驱动、用例与报告代码无需修改。
- 升级：只改该内核 `kernel.toml` 的 pin 与该适配器目录的锁文件/依赖；旧结果仍可按旧 manifest 读取对比。
- 删除/停用：`enabled = false` 或删除该目录；核心与用例不引用具体内核 id，报告按 manifest 中实际存在的结果生成列。
- solidcore/scx 规则：即使二者同组织、scx 从 solidcore 派生，也禁止共享 `kernel.toml`、适配器包、构建缓存目录或结果列；血缘只在文档和报告的 `lineage` 元数据中注明。

## 6. 计时公平性与测量规约

1. **源码不改**：只构建上游 pin 的原样源码；适配器只做公开 API 映射，不实现算法、不绕过内核校验、不在适配器里加缓存或重试。适配器源码与二进制 SHA-256 写入 manifest，按与 `brep-conformance` 类似的「适配器只传递请求」规则评审。
2. **构建**：默认按每个内核官方推荐/文档中的最佳配置构建（profile、LTO、features、RUSTFLAGS、工具链、内核配置开关均按其说明设置并完整记录），不私自注入未记录的特殊标志；需要对照时另跑统一 stock release 配置并单独成列。记录 `rustc -vV`、`cargo` 版本、完整构建命令、profile/LTO/features、内核 commit、适配器哈希、二进制大小。
3. **单线程基线**：按需求 5.2 第 5 条，默认设置并记录线程限制（如 `RAYON_NUM_THREADS=1`、内核自身配置开关）；`--threads N` 另跑一组单独列出，不与单线程混算。若某内核无法完全单线程运行，在配置/报告中标明；同时记录 CPU 时间与墙钟时间，主口径为内部墙钟、CPU 时间作辅助。
4. **同层次**：同一用例参数、同一输入字节、同一容差/弦高输入；内核默认差异写入结果元数据。不在用例层为某内核特调参数。
5. **调度**：一个用例内各内核交错执行（每轮轮换顺序），避免一个内核总是先跑/后跑；整轮开始前预热；长跑记录负载与温度/电源状态（能取到则记录）。默认在同一调用内完成对照组，禁止跨天数字直接相除。
6. **统计**：对每个 (内核, 用例) 给出 `n`、中位数、99 分位（`n < 100` 时记空）、最小/最大值、变异系数；异常大值不静默剔除，超过阈值（如 CV > 50%）标告警并可复跑。报告用户要求的比值：`t_kernel / t_baseline`（显式给出定义，>1 表示更慢），只用双方 `ok` 的用例；同时展示每组的完成率与各状态计数，拒绝/失败/超时不悄悄从均值里删掉。默认不产出单一总分，分组汇总与逐用例表并列，避免慢用例/易用例互相掩盖。
7. **资源上限**：每个用例有超时与内存上限；超时杀进程、OOM 分类记录。内存测量与计时分开：
   - 计时轮使用系统分配器，避免计数开销污染耗时；
   - 内存轮可启用适配器 SDK 的统计分配器（`live` 与每阶段 `peak` 堆字节），并在需要时对每个 (内核, 用例) 起新进程用 OS 峰值 RSS（macOS 与 Linux 各用自身平台接口）复核；两项都写入结果。STEP 大文件解析同时记录 `heap_peak_delta` 与 `peak_rss`，因为「只做对了但内存爆掉」不能计入完整成功。
   - 计时主用 `Instant` 墙钟 + 工作进程内测量；同时记录进程 CPU 时间作为辅助，平台差异只用于各自平台内比较。
8. **正确性门槛**：用例必须声明可检查的期望（闭式值、恒等式、参考值、有效性/拓扑计数），验证失败记 `wrong`，该次不计入性能统计；无真值可判的用例不得进入性能榜单。

## 7. 命令行、结果与报告

**建议命令**（统一走 xtask，符合仓库工具约定）

```text
cargo xtask perf fetch [--id id]
cargo xtask perf list
cargo xtask perf doctor [--id solidcore] [--id scx ...]
cargo xtask perf build [--id ...] [--jobs N]
cargo xtask perf cases [list|validate] [--group boolean]
cargo xtask perf run [--kernel solidcore,scx,...] [--case ID|--group G]
                     [--rounds R] [--threads 1] [--timeout S] [--mem-limit MB]
                     [--baseline solidcore] [--order interleave] [--out DIR] [--memory]
cargo xtask perf report --run DIR [--format md|tsv|json]
cargo xtask perf compare --old DIR --new DIR --kernel solidcore
```

**结果目录默认在 `temp/perf/results/<UTC 时间戳>-<短哈希>/`（git 忽略；`--out` 可覆盖）**

```text
temp/perf/results/<run>/
  manifest.json          # 工具版本、机器/OS/CPU/内存、负载、电源/热状态、内核 pin 与版本、适配器哈希、
                         # 构建命令/编译器、配置（线程/容差）、用例集哈希、协议版本、运行顺序与参数
  raw/<kernel>/<case>.jsonl   # 每个用例的逐次记录：状态、各阶段耗时数组、precopy、内存、
                              # verify 指标、错误文本、stderr 尾部
  summary.json           # 结构化汇总（可直接重算）
  summary.md             # 人读报告
  summary.tsv            # 表格，便于对比与入库
```

**报告规则**

- 每个用例一行，每个内核一组列；`solidcore` 和 `scx` 始终是独立列，不展示“合并的 solidcore/scx”。
- 列包含：状态（`ok`/`wrong`/`refused`/`unsupported`/`failed`/`timeout`/`oom`/`crash`）、中位数、99 分位、n、相对基线的比值、关键结果指标与验证结论（如体积、面数、闭合性、STEP 读取体积偏差）。
- 分组汇总给出完成率与各失败类别数量；不给出掩盖失败的平均值。可比性检查：比较两次运行时若 OS/架构、机器、内核 pin、适配器哈希、用例集、配置或协议版本不一致则拒绝直接比较（显式 `--force` 除外）并列出差异。
- 原始 JSON 保留全部逐次耗时与哈希，任何人可离线重算中位数/分位/比值；原始数据与外部语料内容留在 `temp/perf/`，摘要报告提交到 `docs/perf-results/`（记录可复现命令与 manifest 哈希）。

## 8. 分阶段落地与验收

| 阶段 | 内容 | 验收 |
|---|---|---|
| P0 契约 | 仓库内骨架：根 workspace `exclude = ["perf"]`；`xtask/src/perf/` 驱动骨架；`perf/crates/{cadperf-protocol,cadperf-adapter-sdk}`；`perf/adapters/` 独立包 + dev-dependencies + `[[example]] adapter` 构建流程；`temp/perf/` 目录约定与语料 manifest 格式 | 两个最小适配器（先 `springrep` 与 `solidcore`）能握手、准备、计时、验证、退出；`cargo xtask ci`、`cargo test --workspace`、`cargo deny` 不受影响 |
| P1 核心矩阵 | 基元/构造/布尔/圆角/细分/测量 + STEP read/write/roundtrip 的声明式用例与真值（闭式/不变量/有效性）；macOS 与 Linux 运行；单线程、重复统计、超时、内存、报告；摘要写入 `docs/perf-results/` | 同一用例在至少 2 个内核上 `ok` 并产出可复现 TSV/MD/JSON；改 pin/用例后 manifest 可审计；失败类别完整；macOS/Linux 都能跑通 |
| P2 首批内核 | 独立接入 `solidcore`、`scx`、`cadrs`、`brepkit`、`popkern`、`springrep`、`Workpiece`；每个内核声明支持能力并处理自身 API 特殊点；为 STEP 写出与复杂操作增加独立/交叉读取器验证 | 7 个外部内核同轮运行；solidcore/scx 独立列与独立 pin；任一内核构建失败不阻塞其他内核；交叉验证有明确结论 |
| P3 扩展与趋势 | `geop` 第二梯队（`truck` 不纳入）；扩展 `ocad` 适配器到其余已稳定操作；SEQ 真实零件序列、大文件 50/500 MB、装配；`compare` 趋势比较；运行手册与周期跑法；OCCT 参照列已通过 cadrum 接入（`occt`） | 新增/删除内核只改动 `perf/adapters/<id>/`；报告可对比两次运行的差异并明确环境差异；500 MB 与内存数据可复现 |

**已确认项（2026-12-23，2026-12-24 更新）**

- 不新开仓库：工具放本仓库 `perf/`；外部内核通过适配器包的 dev-dependencies 引入，驱动为 `cargo xtask perf`。
- `truck` 上游已停止更新，不比较性能、不建立适配器。
- OCCT 参照列（2026-12-24 按用户确认加入）：`occt` 通过 cadrum 0.9.3 封装 OCCT 8.0.2 作为独立参考列接入，不链接进 ocad；构建与隔离说明见 §5。
- OCCT-Rust 列（2026-12-24 按用户确认加入）：`occtrust` 接入 `Thrivima-Labs/OCCT-Rust`（纯 Rust 移植 OCCT 8.0.2，独立 pin 与独立适配器），与 `occt` 参考列及 `ocad` 各自独立，不链接进 ocad；构建差异见 §5。
- 结果保存：原始数据留本机 `temp/perf/results/`，摘要报告提交到 `docs/perf-results/`（含可复现命令与 manifest 哈希）。
- 构建配置：默认各自最佳配置并完整记录；统一 stock release 仅作单独对照列。
- 验证口径：P1 闭式真值 + 几何不变量 + 有效性/闭合性；P2 独立/交叉读取器验证 STEP 写出与复杂操作；拓扑计数只作参考。
- 平台：macOS 与 Linux 都支持；同一次比较必须同 OS、同架构。
- 外部语料：只作本机输入，放 `temp/perf/corpus/`，不进入仓库、不随报告发布。
- 适配器目录：`perf/adapters/<id>` 各自独立 `[workspace]` 与锁文件（避免不同内核依赖/工具链冲突），目前已按此默认写入设计。
- `ocad` 以受限适配器接入：先映射已稳定的基元（box/cylinder/sphere/cone/torus）/布尔/STEP 读写 API；圆角/倒角暂不比较。
