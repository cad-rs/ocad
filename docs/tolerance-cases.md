# 容差与精度失败用例登记册

> 已确认 (2026-12-30): 容差与精度问题不逐个打补丁. 先在这里登记失败用例, 攒够后作为整体设计一套完整的容差策略 (路线图 G5, 需求 TL-01..TL-06), 再用全部用例一起验收. 例外: 不报错却给出错误结果的 (丢交线, 内外判反, 体积明显错), 是正确性问题, 照常及时修.

登记时写: 从哪里看到, 偏差多大, 怎样重现. 用例编号是 brep-conformance (快照 `0c56dd4`, 种子 1) 的编号, 用 `--family <测试>` 重跑.

## 内核自己的探针

| 现象 | 偏差 | 重现 |
|---|---|---|
| 圆锥与圆锥的拟合截线偏离圆锥面, 超过该边自己的容差 (9.2e-7) | 1.4e-6 | `tech-selection.md` §211.7 |
| 宽圆角只比它越过的旧圆角大 1e-5: 收尖处曲率半径 8e-6, 条带拟合失败, 退回漏掉后半条链的旧结果 | 体积差 1.3 | `fillets/crowned-bar-on-a-hub` 的 2 例, 如 `356b41449a80faf0`; 见 §240 |
| 不等半径倒圆的立柱脚, 切去竖棱与立柱尖棱完全重合的箱子: 箱面几乎贴着条带的端截面, 漏交. 错开 1e-3 即正常. §250 后第一次切割已对, 第三次仍漏交: 先前的交线边与箱子竖棱端点相同, 只在容差附近重合, 没有合并 | 如实报错 | `fillets/posts-on-a-ball` 的 `0e323662d73d479e` (`1d9bf37776dac4f7` 在 §253 后通过); 见 §241, §250 |
| 三个不等半径的转角, 较粗的两个相差很小: 角上的条带折叠自交 (不报错) | 深 0.04 (半径 1.47 与 1.5), 0.11 (1.495 与 1.5) | 7×8×9 的箱子一角, 半径 1.2, 1.47, 1.5; 见 §243 |
| 盒子与自己转过约 4e-7 至 3e-5 弧度的副本: 并集或交集得 0 (不报错). 几个 1e-6 的固定下限互相冲突, 其一是 `phases.rs` 里棱与面的交点离面的边界不足 2e-6 时被拒 | 整个体积 | `booleans/tolerance/box-faces-a-hair-apart` 余下的 4 例, 如 `5151dfb5f8554325`; 见 §244 |
| 高度场板的并集, 样条面的边界偏离曲面 | 1e-9..1.3e-6 | `constructions/height-field-slab` 的 6 例, 如 `slabs-4d2fbdf067f6d133` |

## §257 之后仍未过的 (2027-01-02)

| 用例 | 偏差 | 原因 |
|---|---|---|
| `box-past-cylinder-top-521c1b623f76aa8a`, `box-past-cylinder-top-15684594eb6b5938` | 2e-7 | 盒面高出圆柱顶 2e-7, 被当作接触; 挪到相切则边界点偏 2e-7 |
| `spheres-touching-2c3479c6d6e4b73e` | 1.9e-7 | 内切点正好在接缝上. 误差不来自圆与二次曲面求切点的那一步 (改用斜率定位后一位未变) |
| `lemons-and-apples-14d3f9eb32553577` | 体积为负 | 柠檬的尖端伸进盒子 1e-4, 交是体积 1.86e-12 的小锥; 体积积分在这里的误差约 1e-11, 于是报方向颠倒. 积分在 `measure.rs` 的闭合轮廓旋转面一支, 误差来源未查清 |
| `shaft-off-bore-559caea5666131f3` | 平面切片失败 | 轴与孔差约 1e-5, 布尔已对 (§257); 平面再切那片 1e-5 厚的月牙时重建失败 |
| `spline-prisms-728540b3a715d6f2` | 体积 1.5e-3 | 转过 1e-4 弧度. 常规布尔的体积是对的 (90.715189), 但两交点之间两墙相距最多 6.4e-7, 被并成一条边, 检查报缝隙 6.4e-7, 于是改用第二级贴合, 体积偏 1.5e-3. 并边的判据在 `phases.rs` 的 `pieces_coincide` 一类, 顶点容差被相切处放大 |

## 套件基线 (2026-12-30, run m)

由失败说明自动归类, 未逐例追查; 其中可能混有正确性问题, 定策略时要逐例核对.

### 几何间隙 (1e-3 以下): 139 例

| 测试 | 例数 | 例子 |
|---|---|---|
| `fillets/slight-chain-kinks` | 26 | `fillet-slight-kinks-between-arcs-3318106cb1cc9eb3` |
| `booleans/touching/boxes-face-to-face` | 19 | `boxes-touching-61cd48a80cf4bb8d` |
| `booleans/tolerance/box-faces-a-hair-apart` | 11 | `near-coincident-boxes-c9bc03df1c67d591` |
| `constructions/revolve` | 9 | `revolutions-23efd5ac5d5be804` |
| `booleans/sequences/long-chains` | 7 | `long-chains-295b28f3805e2148` |
| `constructions/spline-prism` | 5 | `spline-prisms-5047af56fefb81d4` |
| `booleans/sequences/stacked-boxes` | 5 | `stacked-boxes-bb91c2ec45b5746c` |
| `constructions/extrude` | 5 | `extrusions-269ce632e00e1093` |
| `fillets/rim-round-ending-at-a-cusp` | 4 | `fillet-rim-round-ending-at-a-cusp-39dffe61f58e6e24` |
| `booleans/tolerance/key-in-its-own-pocket` | 4 | `key-in-pocket-c07da60a10d4f2fd` |
| `fillets/crowned-bar-on-a-hub` | 4 | `fillet-crowned-bar-on-a-hub-in-one-call-60b4ea9105e03a42` |
| `booleans/scale/far-from-origin-equal-cylinders` | 3 | `far-from-origin-048d41af103041a7` |
| `modify/sew-faces-into-a-solid` | 3 | `sewing-2cdefd653e3fd581` |
| `constructions/profile-drawn-from-another-start` | 3 | `restarted-extrusions-4ea5bb9d60ffd7f0` |
| `constructions/curved-profile-touching-itself` | 3 | `touching-curved-profiles-98780536be1b246c` |
| `booleans/degenerate/torus-cut-parallel-to-its-axis` | 3 | `torus-parallel-cuts-bfff70ec9c2ea71e` |
| `booleans/degenerate/equal-cylinders-just-missing` | 2 | `near-steinmetz-4a7ea13e804291b0` |
| `booleans/sequences/random-chains` | 2 | `random-chains-dc399fa347e09e0b` |
| `fillets/onto-an-earlier-round/turned` | 2 | `fillet-onto-an-earlier-round-turned-744d1975cdb8d1a0` |
| `fillets/posts-on-a-ball` | 2 | `fillet-post-feet-on-a-ball-da011545dbcf22a0` |
| `booleans/tolerance/hole-a-hair-from-breaking-through` | 2 | `hole-near-breaking-3c63eeb5f2709316` |
| `booleans/tolerance/box-a-hair-past-a-cylinder-top` | 2 | `box-past-cylinder-top-521c1b623f76aa8a` |
| `booleans/touching/spheres-at-a-point` | 1 | `spheres-touching-2c3479c6d6e4b73e` |
| `booleans/scale/microns-to-metres-boxes` | 1 | `scaled-52aed5ca72d16baa` |
| `booleans/scale/microns-to-metres-crossing-cylinders` | 1 | `scaled-9df256fb9e462450` |
| `booleans/touching/along-a-line` | 1 | `line-contact-73d19256ec9497dd` |
| `booleans/tolerance/shaft-a-hair-off-its-bore-axis` | 1 | `shaft-off-bore-f6d2a4afa8d713bb` |
| `fillets/two-calls-at-a-sharp-corner` | 1 | `fillet-two-calls-at-a-sharp-corner-f34fe0051e24c276` |
| `chamfers/beside-a-fillet-at-a-sharp-corner` | 1 | `chamfer-beside-a-fillet-at-a-sharp-corner-506520c8ac0dee54` |

### 差一丝的姿态: 63 例

| 测试 | 例数 | 例子 |
|---|---|---|
| `booleans/tolerance/box-faces-a-hair-apart` | 26 | `near-coincident-boxes-4a58fb171a3314f4` |
| `booleans/tolerance/crossing-cylinders-overlapping-by-a-hair` | 18 | `crossing-near-tangent-78d4b017c24779ba` |
| `booleans/tolerance/parallel-cylinders-overlapping-by-a-hair` | 12 | `parallel-cylinders-2716a81f38a4cc1c` |
| `booleans/tolerance/hole-a-hair-from-breaking-through` | 3 | `hole-near-breaking-85236478c7468f59` |
| `booleans/tolerance/crossing-rods-whose-radii-differ-by-a-hair` | 2 | `rods-a-hair-apart-57237c9b0d11bb42` |
| `booleans/tolerance/sphere-shaved-by-a-hair` | 1 | `sphere-shaved-ff1a1e07e664a2a6` |
| `booleans/tolerance/shaft-a-hair-off-its-bore-axis` | 1 | `shaft-off-bore-559caea5666131f3` |
