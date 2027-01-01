# 交接说明

更新于 2027-01-01. 每批提交时更新. 目标: 先补齐功能, 通过 brep-conformance; 容差类失败集中用一套策略处理, 不逐个打补丁 (见 `tolerance-cases.md`).

## 已推送

- `d8080a8` 及以前: 带空腔的圆角, 分步倒圆的 L 形棱柱, 接到前一条圆角的收尾等 (`tech-selection.md` §231 至 §233).

## 已推送 (§234), `aea9f30`

- 凸凹翻转的棱 (`blend/pipeline/flips.rs`), 收口条带的面积 (`measure.rs` 的 `collapsed_side`), 曲面旁的 G2 圆角 (`sections.rs` 的 `bend`).
- 套件对照: 圆角, 倒角, 修改三类 11 例变好, 无退步; 这三类共 2520 例, 还有 142 例未过.
- 门禁 (`cargo xtask ci`) 已通过.

## 已推送 (§235), `8bd2b46`

- 越过窄倒角的填角 (`blend/run_on.rs`), 删面时椭圆柱与椭球的续接 (`delete_conics.rs`), 保留面自成实体的捷径 (`delete.rs`). 套件 10 例变好, 无退步. 门禁已通过.

## 已推送 (§236), `5a57f17`

- 适配器的会话容差由 1e-9 改为套件契约规定的 1e-7, 在 `configuration` 里列出. 大于 1e-7 的缝隙是真实的精度问题, 不能靠放宽掩盖 (需求 TL-03).
- 圆柱面的接缝合并, 贴着外皮的空腔计数, 网格的几种拒绝.
- 全部 4575 例 (布尔, 构造, 圆角, 倒角, 修改) 未通过的由 279 例降到 229 例.
- 之后又修正了交线端点的参数 (`make_blocks.rs` 的 `foot_near`), 未通过的降到 200 例.
- 改用 1e-7 后仍变差的: `box-faces-a-hair-apart` 3 例 (两盒的面相距 1e-9 至 1e-6 不等时布尔默默给出错误结果; 该组在 1e-9 下也有 5 例错), `spline-prism` 与 `shaft-a-hair-off-its-bore-axis` 各 1 例.

## 已推送 (§237), `3468a88`

- 一步之内的两个交点, 远离原点的切点 (`ef.rs`). 门禁已通过.

## 已推送 (§238), `7549ca4`

- 清掉了 `5a57f17` 误带入库的调试打印 (`blend.rs`, `offset/mod.rs`). 门禁已通过.
- 漏掉的交线: 闭合面接缝另一侧的半圈, 边界上一步之内的两次穿越, 大圆柱交线的拟合精度, 两球相切的舍入, 棱旁各面的次序. 全部 4575 例未通过的由 194 降到 187, 无退步.

## 已推送 (§239), `9eacc11`

- 收口弧不在第三个面上的圆角先交流水线, 都答不了才退回旧结果 (仍不报错, 见 §239 的未做); 曲面墙的棱柱可以全部倒圆 (`every-edge-of-a-curved-solid` 全族通过).
- 门禁已通过. 圆角与倒角 1768 例, 未通过的由 110 降到 96, 无退步; 连同其余三类 (未重跑, 上次 77 例) 约 173 例.
- 下一步: 下表的功能缺口, 以及 §238 末尾列出的三处漏交. 缝隙类 (`slight-chain-kinks` 14, `spline-walls-at-a-sharp-corner` 4 等) 留给统一的容差策略.
- 内存 32 GB 的机器上不要同时跑门禁和套件: 曾因内存不足双双被停.

## 已推送 (§240)

- 宽圆角越过窄圆角: 半径相等时滚球原地转向, 更大时窄圆角删去后最后重做 (`narrow_last.rs`). 等高不等的转角处, 求交迭代不再停在 1e-4. 分步倒圆逐对尝试上下底.
- 门禁已通过. 圆角与倒角 1768 例, 未通过的由 96 降到 84, 无退步; 连同其余三类 (未重跑, 上次 77 例) 约 161 例.
- 下一步: `posts-on-a-ball`. 两面墙脚同半径倒圆, 滚球贴着立柱的尖棱转过去, 接触点沿棱先降后升; 现在用近似曲面片, 体积偏 4e-4. 应照 `rolled.rs` 的做法加一段 "贴棱" 的条带 (`arcs_strip`), 尖棱按接触高度分段. 不等半径可让半径沿这一段渐变.

## 剩下的功能缺口 (圆角与倒角)

| 测试 | 例数 | 现象 |
|---|---|---|
| `down-the-crease-of-two-earlier-rounds` | 7 | 折痕圆角半径等于或大于旧圆角 |
| `three-radii-at-a-corner` | 5 | 转角面内有折痕 |
| `crowned-bar-on-a-hub` | 2 | 只宽一丝 (1e-5), 见 `tolerance-cases.md` |
| `posts-on-a-ball` | 9 + 2 | 同半径 6 例与不等半径 3 例在立柱转角相遇, 见上; 冠面上的叶片倒角 2 例 |
| `foot-through-a-valley-round` | 3 | 少数采样点位置不符 |
| `post-sunk-into-a-leaning-wall`, `post-hole-in-a-leaning-wall` | 2 + 2 | 斜墙: 两条带在折痕上高度不同, 斜接只会收于同一点 (`vertices.rs` 的 `mitre`) |
| `rides-a-rim-along-its-edge` | 3 | 另一条棱穿过圆角 |

其余多为缝隙类: `slight-chain-kinks` 18, `spline-walls-at-a-sharp-corner`, `rim-round-ending-at-a-cusp`, 以及 `helical-sweep`, `revolve`, `long-chains`.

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
