# 交接说明

更新于 2026-12-31. 每批提交时更新. 目标: 先补齐功能, 通过 brep-conformance; 容差类失败集中用一套策略处理, 不逐个打补丁 (见 `tolerance-cases.md`).

## 已推送

- `d8080a8` 及以前: 带空腔的圆角, 分步倒圆的 L 形棱柱, 接到前一条圆角的收尾等 (`tech-selection.md` §231 至 §233).

## 已推送 (§234), `aea9f30`

- 凸凹翻转的棱 (`blend/pipeline/flips.rs`), 收口条带的面积 (`measure.rs` 的 `collapsed_side`), 曲面旁的 G2 圆角 (`sections.rs` 的 `bend`).
- 套件对照: 圆角, 倒角, 修改三类 11 例变好, 无退步; 这三类共 2520 例, 还有 142 例未过.
- 门禁 (`cargo xtask ci`) 已通过.

## 本批 (§235)

- 越过窄倒角的填角 (`blend/run_on.rs`), 删面时椭圆柱与椭球的续接 (`delete_conics.rs`), 保留面自成实体的捷径 (`delete.rs`). 套件 10 例变好.

## 进行中: 会话容差的对照实验

- 事实: 适配器用 `Tolerances::spike()`, 线性容差 1e-9, `hello` 也这样声明. 套件契约 (`doc/contract.md` 的 Tolerance 一节) 要求适配器把内核的容差设为 1e-7, 并在 `configuration` 里列出改动.
- 有 122 例只因自家检查器报缝隙而失败, 其中 42 例的缝隙小于 1e-7.
- 正在用同一个可执行文件, 以 1e-9 和 1e-7 各跑一遍全部布尔, 构造, 圆角, 倒角, 修改, 再逐例比较. 尚无结论.
- 采用的条件: 没有退步, 或退步的例子逐一查清. 采用时同时改 `KERNEL_TOLERANCE` 与 `configuration`. 大于 1e-7 的缝隙是真实的精度问题, 不能靠放宽掩盖 (需求 TL-03).

## 剩下的功能缺口 (圆角与倒角)

| 测试 | 例数 | 现象 |
|---|---|---|
| `down-the-crease-of-two-earlier-rounds` | 7 | 折痕圆角半径等于或大于旧圆角 |
| `three-radii-at-a-corner` | 5 | 转角面内有折痕 |
| `crowned-bar-on-a-hub` | 4 | 内外判定不符 |
| `posts-on-a-ball` | 3 + 2 | 不等半径在立柱转角相遇; 冠面上的叶片倒角 |
| `foot-through-a-valley-round` | 3 | 少数采样点位置不符 |
| `rides-a-rim-along-its-edge` | 3 | 另一条棱穿过圆角 |
| `post-sunk-into-a-leaning-wall`, `post-hole-in-a-leaning-wall` | 2 + 2 | 只支持直棱 |

其余多为缝隙类: `slight-chain-kinks` 28, `every-edge-of-a-curved-solid`, `spline-walls-at-a-sharp-corner`, `rim-round-ending-at-a-cusp`, 以及 `helical-sweep`, `revolve`, `long-chains`.

## 怎样重跑

- 门禁: `cargo xtask ci`. `ci --full` 从未完整通过过.
- 快速路径对照: `cargo xtask paths compare`.
- 套件 (快照 `0c56dd4`, 种子 1; 放在 `temp/` 下自行构建, 不入库):

```sh
cargo build --release -p xtask
brep-conformance --skip-nist --adapter "<xtask> conformance adapter" \
  --family fillets,chamfers,modify --threads 10 --timeout 60 --out out.json
```

- 跑套件时不要同时跑门禁或构建: `onto-an-earlier-round/prism` 与 `across-a-repeated-knot` 有几例要 11 至 21 秒, 负载高时会误报超时.
- 推送要走本地代理, 见 `AGENTS.md` 第 8 条. 凭据向仓库所有者索取.
