# DRAW 测试套件工具与修正覆盖层

> 2026-12-20: 初版工具链 (`ocad_draw::suite` + `cargo xtask draw-corpus`)。原版
> 测试脚本只读、原样执行；Mitcad 修正和本仓已知的 stock 期望差异通过独立的
> 覆盖清单与 epilogue 检查进入，不修改脚本本身。
>
> **参考源变更 (2026-12-24 用户指令)**: 本文历史条目中的 rcad-draw/rocct-draw 引用仅为当时的工作记录；rocct 未完成且错误较多，不再作为参考来源（见 `AGENTS.md` 规则 6 与 `docs/tech-selection.md` 顶部说明）。后续 DRAW 命令语义以 OCCT DRAW 测试语料与 OCCT 源码为准。
>
> **冻结 (2026-12-25 用户指令)**: DRAW 降级为冻结的历史回归 (`docs/requirements.md` 4.13): 本文的工具与修正覆盖层保留, 但不再新增 DRAW 命令、Tcl 兼容和按 DRAW 用例对齐 OCCT 输出的轮次 (下文第 5 节起的各轮即这类工作, 只作历史记录). DRAW 期望与两道外部门或独立真值冲突时, 以后者为准, 在覆盖清单里记为 `stock-divergence`. 当前主线见 `docs/roadmap.md` 第 0 节.

## 1. 三个层次

- **official profile**: 原版脚本 + 原版 `parse.rules`，按参考日志判定规则统计
  `ok` / `failed` / `skipped`（再分 `command` / `data` / `viewer`）。兼容层未实现
  的命令和缺失数据不计入可运行通过率分母。
- **corrected profile**: 同一个原版脚本仍原样运行；命中覆盖清单的用例额外执行
  manifest 指定的 epilogue，读取 `OCAD_CHECK <name> <value>` 结构化输出并校验
  独立 oracle。stock 期望本身有误的条目可标为 `stock-divergence`，不算失败，
  单独计入 `stock_divergence`。
- **Mitcad 自建回归**: MIT 许可的 `fillet` / `chamfer` / `port` 场景改写为
  `ocad-modeling` 或私有 DRAW 回归，单独进入快速 CI；不由本工具执行上游 C++
  测试，也不复制 LGPL 补丁。

## 2. 命令

```text
cargo xtask draw-corpus list [--filter <group[/grid[/case-prefix]]>] [--json] [--stats] [--tests-root <dir>]
cargo xtask draw-corpus run --filter <group[/grid[/case-prefix]]> [--profile official|corrected] [--manifest <path>] [--out <report.json>] [--jobs N] [--verbose]
cargo xtask draw-corpus report --input <report.json> [--cases]
cargo xtask draw-corpus diff --before <before.json> --after <after.json>
```

- 语料根默认由 `OCCT_SRC_ROOT` / `CASROOT` 发现，亦可用 `--tests-root` 指向
  `<root>/tests`；执行脚本时仍需要 `OCCT_SRC_ROOT` 或 `CASROOT` 找到 DrawResources。
- `list` 按 `grids.list` 风格的目录结构枚举 `group/grid/case`；`--stats` 输出网格
  计数，`--json` 输出机器可读列表。
- `run` 默认 official；`--profile corrected` 加载 `crates/ocad-draw/mitcad_overrides.json`
  或 `--manifest`。同网格所选用例在单个 `tclsh` 中顺序执行，
  `--jobs` 并行的是网格段而非单案，结果顺序固定（段内逐案复用解释器并重置会话，
  输出/退出码按案隔离；脚本异常时缺失结果回退到原有单案路径）。
- 报告是 JSON：每个用例含 `raw`（原始日志判定）、`outcome`（套件结果）、
  `skip_kind`、`blocking_command`、`override_mode`、`reference`、`checks`；
  `diff` 按 case id 比较 outcome 与 raw。

## 3. 覆盖清单格式

仓库默认清单: `crates/ocad-draw/mitcad_overrides.json`。schema=1:

```json
{
  "schema": 1,
  "overrides": [
    {
      "case": "blend/simple/C8",
      "mode": "stock-divergence",
      "reference": "mitcad:0075",
      "note": "why the stock expectation differs",
      "epilogue": "relative/path/probe.tcl",
      "checks": [{"name": "area", "expected": 12.0, "tolerance": 0.01}]
    }
  ]
}
```

- `mode=stock-divergence`: 原版脚本期望是 stock 行为；有 `checks` 时以检查结果
  作为 corrected 判定，没有 `checks` 时原始失败记为 `stock-divergence`。
- `mode=corrected-expectation`: 必须至少有一个 `checks`；全部通过记
  `corrected-pass`，否则 `failed`。任何 `skipped` 优先级高于覆盖层，仍记 `skipped`。
- `epilogue` 相对 manifest 所在目录解析；只允许本仓受审查的 Tcl 片段，负责调用
  已有命令/探针并 `puts "OCAD_CHECK <name> <value>"`。runner 在 Rust 侧按
  `expected` 与绝对 `tolerance` 比较，不在 Tcl 里做浮点判定。
- 当前条目: `blend/simple/C8` 与 `D1`，登记 `mitcad:0075`（真滚动球截面使
  stock 参考面积期望约小 1.4%）。后续按 Mitcad 交叉表逐案补充，每个修正条目
  需要独立 oracle（闭式、几何不变量或形状有效性），不把上游数值当唯一真值。

## 4. 测试入口

- `crates/ocad-draw/src/suite.rs`: 共享的规则分类、case 枚举、manifest 解析、
  epilogue 检查解析/比较和报告汇总；`cargo test -p ocad-draw --lib suite`。
- `crates/ocad-draw/tests/corpus_case.rs`: pinned slice 保持默认；sweep 支持
  `OCAD_CORPUS_FILTER`、`OCAD_CORPUS_PROFILE=official|corrected`、
  `OCAD_CORPUS_MANIFEST` 和 `OCAD_CORPUS_CENSUS`。
- 后续接入顺序: Mitcad 补丁 → 原版用例/自建回归交叉表；先补带闭式 oracle 的
  C8/D1 epilogue，再按机制批次移植 MIT 的 overflow / corner / chamfer 场景。

## 5. 2026-12-20 第一轮 DRAW 兼容层修复记录

首轮用 `cargo xtask draw-corpus run --filter blend/simple --jobs 4` 跑完 226 例：

- 修复前: **12 ok / 81 failed / 133 skipped**（command=132, data=1）。
- 修复后: **16 ok / 64 failed / 146 skipped**（command=145, data=1；跳过增加是因为
  部分原先前置原语失败的用例推进到了尚未实现的 `tscale` 等命令）。
- 新增通过: `B4`、`C3`（凹直角平面棱边），以及前置原语打通后的其余用例；
  崩溃/错误类失败从 10 个 unknown panic 降为 0。

本轮修复与参考出处:

- **部分圆柱/圆锥楔体** (`pcone`/`pcylinder` 带 angle 参数):
  - 历史参考 rcad-draw（已弃用，见顶部说明）参数分派 (`temp/rocct/libs/rocct-draw/src/primitives.rs:326-465`:
    带 plane/angle 的 arity 与角度换算), cadrs 部分回转原语
    (`temp/face-window-survey/repos/cadrs/crates/cadrs_kernel/src/native/draw.rs:1207-1245,1473-1505,1622-1645`:
    `pcone_a`/`pcylinder_a` 轮廓点与 `revolve_section`), springrep 部分回转
    (`temp/face-window-survey/repos/springrep/src/sweep.rs:1240-1375`: 起止端盖与
    回转面边界, 包含轴线上被轮廓接触的点).
  - 参考拓扑与边顺序用本机 DRAWEXE 只读探针核对: 顶点/边/面计数与边序列
    (顶点圆锥 4V/7E/4F, 圆台/圆柱 6V/9E/5F; 顺序为顶弧/顶点退化边、θ 侧斜边、
    底弧、0 侧斜边、顶径向(2)、底径向(2)、轴边).
  - 本仓在 `crates/ocad-draw/src/bodies.rs` 新增 `cylinder_wedge_body` 与
    `cone_wedge_body`，`crates/ocad-draw/src/primitives.rs` 接入
    `pcone`/`pcylinder`；精确体积/边顺序由
    `partial_primitives_build_exact_wedges_with_reference_edges` 锁定.
- **3D 椭圆/双曲线半径参数错位**:
  - 历史参考 rcad-draw（已弃用，见顶部说明）`temp/rocct/libs/rocct-draw/src/curves.rs:1166-1300` 的
    conic arity 表与参数位置 (n=7 半径在 `args[4..6]`).
  - 修正 `crates/ocad-draw/src/curves.rs` 的 `radii_at` 下标越界 panic,
    新增 `ellipse_3d_uses_the_two_trailing_radii`.
- **`revol` 部分回转轮廓落在轴线上的边**:
  - 参考 springrep `sweep.rs:1240-1375` 对轴线接触处的起止端盖与边共享处理.
  - 修正 `crates/ocad-draw/src/revol.rs`：轴线上被跳过的轮廓边仍建立基准边并在
    端盖之间共享，避免 cap 构建索引缺键 panic（H2–H5/H8 等不再崩溃）.
- **`ttranslate`/`trotate`/`tmirror` 多目标与尾部 copy 标志**:
  - 历史参考 rcad-draw（已弃用，见顶部说明）`temp/rocct/libs/rocct-draw/src/transform.rs:63-205` 的
    `last` 参数剥离与多个目标名遍历.
  - 修正 `crates/ocad-draw/src/transform.rs`，新增多目标测试.
- **凹直角平面棱边圆角**:
  - 凸凹符号沿用本仓 `ocad-modeling` planar blend 的
    `dir0·normal1`/`dir1·normal0` 判据 (参考 cadrs/springrep 的
    ridge/groove 侧符号分类).
  - 在 `crates/ocad-draw/src/blend.rs` 的工具构造中对凹棱边使用
    “角块减切圆柱”的填充体再 Fuse（凸棱边保持原“切角块再 Fuse 圆柱”），
    B4/C3 恢复通过.

剩余失败的主要类别是曲线棱边/部分圆弧圆角（18）、多选顺序重定位（9）、
部分环面原语（10）、`pipe` 轮廓环（11）、`C7/C8` 圆锥面参与顶点角（3）、
`tscale` 未实现（146 跳过）以及少数 1% 面积/检查差异（6）.



## 6. 2026-12-20 第二轮: `tscale` 与参数化球/环面原语

修复 `tscale`、球/环面完整参数形式以及关联原语/检查缺陷后，以同一命令重跑
`blend/simple`（226 例）：

- 第一轮后: 16 ok / 64 failed / 146 skipped（command=145, data=1）。
- 第二轮后: **44 ok / 173 failed / 9 skipped**（command=8, data=1；剩余跳过为
  `wedge` 5、`pipe` 2、`encoderegularity` 1、数据缺失 1）。
- 解除 137 个 `tscale` 跳过；新增通过 `J1`、`J2`、`S5`、`S6`、`S7`、`J4`、`J5`、
  `D2`、`E1` 等（含前置恢复/缩放链路打通后的用例）。

本片改动:

- **`tscale` 与内核相似缩放**: `ocad-brep` 的 `Curve3`/`Surface::scaled` 与
  `parameter_scaling`；`ocad-build::scaled_body`（容差/范围/窗口/pcurve 精确
  映射，不能精确表示时 `UnsupportedCarrier`）；DRAW `tscale` 多目标解析与注册。
  历史参考 rcad-draw（已弃用，见顶部说明）`transform.rs`、OCCT `BRepTools_TrsfModification` 与各
  `Geom_*::TransformParameters`、cadrs `kernel.rs::scale`/`affine.rs`；出处与
  偏离记录在 `docs/tech-selection.md` 0.228。
- **球/环面参数形式**: 新增 `ocad-draw::revolved_body` 通用一轴回转构造，
  `psphere`/`ptorus` 支持 `[plane] R [angle1 angle2] [angle]` 与
  `[plane] R1 R2 [angle1 angle2] [angle]`；边注册顺序与计数按参考 DRAWEXE
  探测核对，体积单测对照 DRAW 真值。
- **兼容修复**: `explode E` 边子体按外部数据读入（保留原 range/容差，
  `Q9/R3/V7` 不再停在 `edge range outside domain`）；`checkshape` 闭合检查忽略
  退化极边单次使用（`J2/S5/S6/S7`）；圆台 `cone_body` 改正半角/背向轴并按参考
  边序注册（`J1`）。
- **剩余失败分类**: 曲线棱边/非平面相邻 `blend` 109（部分圆弧、椭圆/样条轮廓、
  平面-柱/锥直边、环面/球面楔棱边等）；多选或二次选择重定位 20；属性/有效性
  16（含 blend 后 `explode` 边序与参考差异导致的二次选择）；`pipe`/`revol`
  轮廓环 11；布尔几何无束缚 9；非直角平面棱边 5；其它 3。


## 7. 2026-12-20 第三轮: 多边形闭合、`wedge` 与任意二面角平面棱边

改动与重跑 `blend/simple`（226 例）结果:

- **多边形闭合** (`topology.rs::polyline`): 末点落到首点容差内时复用首顶点并建闭合边，
  零长段跳过；参考 `MakePolygon` 的首点复用语义。`mkplane`/`revol` 的 H6–H9 与
  I1–I8 不再报 `loop 0 is not connected`；I1–I8 进入命令跳过（`pipe` 尚未注册）。
- **`wedge` 原语** (`bodies.rs::wedge_body`, `primitives.rs::wedge`): 支持 6/9 数值
  参数与 15/18 带平面轴参数；六面体/退化三棱柱/金字塔的顶点、边序、面积、体积与
  DRAWEXE 探针一致；单测锁定 all/ltx=0/金字塔三种拓扑。
- **任意二面角平面棱边圆角** (`blend.rs`): 以滚动球截面 (`r/sin(θ/2)` 球心、
  `r/tan(θ/2)` 切点、`bisector`) 构造风筝棱柱与切圆柱工具，凸/凹沿用既有切/填符号；
  参考 cadrs `fillet.rs:900-940`。F6 与 V1 通过，非直角失败清零；端部仍走布尔
  相交，金字塔端部面积在参考 1% 容差内。
- **顺序选边残段重匹配** (`blend.rs::find_target_edge`): 精确端点匹配失败后，沿
  同一支撑直线匹配被前序混合裁短的残段（端点落在原线段容差内、平行、取最大
  重叠）。P9/K6/V9 通过。
- **结果**: 第二轮 44 ok / 173 failed / 9 skipped -> 本轮 **53 ok / 161 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1)。新增通过
  `A5`–`A8`、`F6`、`V1`、`K6`、`P9`、`V9`；`wedge` 命令阻塞清零。

## 8. 2026-12-20 第四轮: 部分回转楔体 rim 圆角

改动与重跑 `blend/simple`（226 例）结果:

- **部分回转楔体 rim 引擎** (`ocad-modeling/src/blend.rs`): 新增
  `try_blend_revolved_sector_rims` / `build_revolved_sector_rim_blend` 与顶点锥变体
  `try_blend_revolved_sector_apex_rim` / `build_revolved_sector_apex_rim_blend`。
  从 5 面柱/锥楔体或 4 面顶点锥楔体识别上下圆形 rim、支撑轴、角度跨度与子午端面；
  滚动球接触半径/高度沿用完整回转 rim 构造的解析公式，fillet 使用同心 torus 带，
  chamfer 使用线性锥/柱带，两侧子午平面精确截断，再以刚体变换映回原体。
  参考本仓既有完整 rim 构造、cadrs `fillet.rs:1-30` 的闭合圆棱带描述、
  springrep `sweep.rs:1240-1375` 的部分回转端盖与 OCCT
  `ChFi3d_FilBuilder.cxx:197-232`；孤立 rim 直接用子午平面截断是相对通用
  布尔/角点方案的有意简化，多选相邻棱的角点倒圆留给后续切片。
- **锥台载体修复** (`ocad-draw/src/bodies.rs`): `cone_wedge_body` 在 `r2<r1`
  时改为正半角、背离 apex 的轴与右手 `(x,-y,-z)` frame，与 `cone_body` /
  `revolved_linear_surface` 一致；C3 保持通过。
- **测试**: 新增 `partial_revolution_rim_blends_match_the_sector_fraction`
  校验 90° sector 与完整 rim 体积比例（双 rim 与单 rim）及 V10/E15/F7 拓扑。
- **结果**: 第三轮 53 ok / 161 failed / 12 skipped -> 本轮 **57 ok / 157 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1)。新增通过
  `B2`、`C1`、`C5`、`C9`。

## 9. 2026-12-20 第五轮: 球/环面部分楔体 rim 圆角

改动与重跑 `blend/simple`（226 例）结果:

- **球/环面部分楔体 rim 引擎** (`ocad-modeling/src/blend.rs`): 新增
  `try_blend_revolved_sector_profile_rims` 与 `build_revolved_sector_profile_blend`。
  从 5 面球/环面楔体的侧曲面、上下水平平面 cap 与两条子午平面识别参数区间、
  角跨度和选中的 rim 弧；由水平 cap 的滚动球中心高度与侧曲面内偏移子午线相交
  (`z_c=(R-r) sin v_c` 球、`z_c=(r_0-r) sin v_c` 环面) 求接触纬度 `v_c`，
  以 `r_cap=offset_x(v_c,r)` 与侧壁接触环构造解析 torus rim 带，规范坐标系重建
  后按曲面 frame 与中心刚体变换映回。
  参考本仓既有 `try_blend_plane_sphere_rim`/`try_blend_plane_torus_rims` 接触公式、
  `revolved_body` 棱序、cadrs `fillet.rs:1-30` 与 OCCT
  `ChFi3d_FilBuilder.cxx:197-232`；当前只做 fillet 与水平 cap 的 rim，子午侧棱
  尚未覆盖。
- **测试**: 新增 `profile_sector_rim_blends_scale_with_the_revolution_angle`
  校验球/环面 90° 与 180° sector 体积比 2 与 F6 拓扑。
- **结果**: 第四轮 57 ok / 157 failed / 12 skipped -> 本轮 **59 ok / 155 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1)。新增通过
  `D8`、`E7`。

## 10. 2026-12-20 第六轮: 平面-柱与平行柱-柱直棱边圆角

改动与重跑 `blend/simple`（226 例）结果:

- **可展直棱局部补丁** (`ocad-modeling/src/blend.rs::try_blend_developable_line`):
  单个直棱相邻面为 plane+cylinder 或两平行 cylinder 时，在垂直棱截面解滚动球
  偏置交点得到接触线与解析圆柱圆角面；端点为垂直棱的平面端面时，局部重建相邻
  面、端面环（插入圆角端弧）与裁剪邻边，保留其它面与 pcurve；外法向结合 shell
  `FaceUse` 朝向处理还原夹具的反向使用面。
  参考 cadrs `fillet_geom.rs:1-15`、`fillet_prism.rs:100-190`、OCCT
  `ChFi3d_FilBuilder.cxx:197-232` 及本仓既有解析接触公式；当前只支持单棱、垂直
  平面端部且接触线不越过相邻边，其余 run-out/角点与部分圆弧后续补齐。
- **顺序选边残弧匹配** (`ocad-draw/src/blend.rs::find_target_edge`): 同圆载体上
  被前序补丁裁短的圆弧按端点角度区间与重叠长度重定位。
- **测试**: 新增 `partial_cylinder_wedge_seam_fillet_matches_reference_area`
  (B6 角面积 44713.9)。
- **结果**: 第五轮 59 ok / 155 failed / 12 skipped -> 本轮 **64 ok / 150 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1)。新增通过
  `B6`、`M4`、`M7`、`O8`、`P1`。

## 11. 2026-12-20 第七轮: Trimmed 边载体展开与 shell 朝向合成

改动与重跑 `blend/simple`（226 例）结果:

- **Trimmed 边展开** (`ocad-modeling/src/blend.rs::normalized_trimmed_body`): 在
  `fillet`/`chamfer` 入口把 `sense=true` 的 `Curve3::Trimmed` 边展开为其基载体曲线
  （保留原参数范围、容差、窗口、outer mask 与 pcurve），使夹具中以 trimmed circle
  表示的完整 rim 进入既有解析 rim 引擎；`W6`、`W8`、`W9` 通过。
- **shell 朝向合成** (`ocad-brep/src/lib.rs::face_outward_normal`): 组合面 `sense`
  与所在 shell `FaceUse` 朝向，修复还原夹具 face.sense 恒 true、反向在 shell use
  上导致的法向外翻问题；`X2` 通过，并移除直棱补丁里的重复翻转。
- **测试**: 新增 `trimmed_curve_unwrapping_keeps_forward_geometry_only`。
- **结果**: 第六轮 64 ok / 150 failed / 12 skipped -> 本轮 **68 ok / 146 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1)。新增通过
  `W6`、`W8`、`W9`、`X2`。

## 12. 2026-12-20 第八轮: 曲面体上的平面-平面直棱边圆角

改动与重跑 `blend/simple`（226 例）结果:

- **平面-平面直棱局部补丁** (`ocad-modeling/src/blend.rs::try_blend_developable_line`):
  新增 `Plane`+`Plane` 偏置截面解 `v = k/(1+n0·n1)·(n0+n1)`，复用既有局部裁剪与
  解析圆柱圆角面重建；对含曲面面的实体不再因 `blend_planar` 只接受全平面体而退回
  不精确布尔回退；全平面实体仍优先平面引擎，含曲面面的实体使用该局部补丁。
  参考现有 planar blend 截面公式与 cadrs `fillet_prism.rs`。
- **测试**: 新增 `cylinder_wedge_axis_plane_fillet_matches_reference_area`
  (B4 面积 44956.6)。
- **结果**: 第七轮 68 ok / 146 failed / 12 skipped -> 本轮 **75 ok / 139 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1)。新增通过
  `S1`、`S3`、`S4`、`S9`、`T3`、`T9`、`X3`。

## 13. 2026-12-20 第九轮: 环方向校正平面外法与全平面局部优先

改动与重跑 `blend/simple`（226 例）结果:

- **环方向平面外法** (`ocad-modeling/src/blend.rs::planar_face_outward_normal`):
  按 outer mask、边 use 朝向与曲线参数范围/端点对应关系采样外环，用叉积面积求
  平面法向，并在与载体平面法向平行时采用；修正布尔结果面几何 `sense`、shell
  use 与环方向不一致时的外法向，使直线局部补丁的凸凹与偏置符号正确 (`L4`)。
- **全平面局部优先** (`blend_dispatch`): 全平面实体先尝试
  `try_blend_developable_line`，无法局部修复时回退 `blend_planar`，避免平面
  引擎拒绝后走不精确布尔回退；曲面体路径不变。
- **测试**: `ocad-modeling --lib blend` 53 passed，`ocad-draw --lib blend` 5 passed。
- **结果**: 第八轮 75 ok / 139 failed / 12 skipped -> 本轮 **76 ok / 138 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1)。新增通过 `L4`。

## 14. 2026-12-20 第十轮: 椭圆拉伸侧壁面积与工具回退内侧方向

改动与重跑 `blend/simple`（226 例）结果:

- **椭圆/Trimmed 闭合基拉伸面周期展开** (`ocad-topoalgo/src/domain.rs`):
  `closed_carrier_period` 将 Circle/Ellipse/Trimmed 闭合平面基统一为 `2π`
  周期并用于 `SweptFaceDomain` 与 `swept_loop_density_integral`；接缝拆分环
  （seam 边往返、顶底椭圆整圈边）的 u 分支按整周期推进，修复斜向椭圆
  拉伸侧壁面积被抵消为 0；新增 `ellipse_extrusion_wall_area_unwraps_closed_seam`。
- **拉伸面解析等价归入直棱补丁** (`ocad-modeling/src/blend.rs`): `surface_plane`/
  `surface_cylinder` 识别 `Surface::Extrusion` 的平面/圆柱等价形式，用于相邻面与
  第三面判断。
- **工具回退平面内侧方向** (`ocad-draw/src/blend.rs`): 外法向由外环 Newell
  方向定向，内侧方向结合环边遍历方向与边界平均方向（数值一致取平均、分歧取
  环方向），修复 `N5` 的 `cannot determine face interior` 并纠正多个夹具的
  凹凸判定。
- **测试**: `ocad-topoalgo --lib` 89 passed，`ocad-modeling --lib blend` 53 passed，
  `ocad-draw --lib blend` 5 passed。
- **结果**: 第九轮 76 ok / 138 failed / 12 skipped -> 本轮 **85 ok / 129 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1)。新增通过
  `D7`、`K9`、`L3`、`M2`、`N5`、`T6`、`T7`、`U3`、`U4`。

## 15. 2026-12-20 第十一轮: prism/revol 生成体边顺序对齐参考

改动与重跑 `blend/simple`（226 例）结果:

- **prism 惰性边序** (`ocad-draw/src/topology.rs::prism`): face 基体按参考
  `explode E` 的 wall 遍历顺序惰性创建边，每个底边组依次
  `[start 侧边, end 侧边, base copy, top copy]`（闭合底边 `[seam, base, top]`），
  底部 cap 环重映射实际 base 边；矩形/半椭圆 prism 的参考边序探针固定为
  单测 `prism_edges_follow_reference_explode_order`。
- **revol 边序** (`ocad-draw/src/revol.rs`): 部分回转每个 profile 边按
  `[side_start 弧, side_end 弧, base copy, top copy]` 创建边，对齐 H6 类
  回转体参考爆炸边序。
- **测试**: `ocad-draw --lib` 173 passed。
- **结果**: 第十轮 85 ok / 129 failed / 12 skipped -> 本轮 **85 ok / 129 failed /
  12 skipped** (无回归; `F6` 保持通过，`J6/J7` 现选到参考曲线 rim 边，`F7`
  推进到面积差，剩余阻塞为曲线边/相邻曲面几何本身)。

## 16. 2026-12-20 第十二轮: 目标边匹配优先同曲线类型

改动与重跑 `blend/simple`（226 例）结果:

- **同类型优先端点匹配** (`ocad-draw/src/blend.rs::find_target_edge`): 精确端点
  匹配优先返回与源边曲线类型相同的目标边 (Trimmed/Offset 通配)，其他曲线类型
  的端点命中仅作最后回退，修复闭合轮廓中直线边与样条/椭圆边共享两端点时的
  误选；保留直线残段与圆弧残弧匹配顺序。
- **测试**: `ocad-draw --lib` 173 passed。
- **结果**: 第十一轮 85 ok / 129 failed / 12 skipped -> 本轮 **85 ok / 129 failed /
  12 skipped** (无回归；`G3` 从选错曲线边推进到正确 top line 边及面积差)。

## 17. 2026-12-20 第十三轮: revolver 边序对齐参考

改动与重跑 `blend/simple`（226 例）结果:

- **轴边延迟** (`ocad-draw/src/revol.rs`): 位于轴线的 profile 边不在 sweep
  阶段提前创建 base 边，改在 walls 之后、caps 之前按 profile 环序补建并共享
  top/base 边，对齐参考 `explode E` 中轴边在侧壁边之后的位置。
- **平面径向侧壁无退化边**: 回转面为 `Surface::Plane` 的径向边在轴线端点省略
  退化弧边，直接闭合 base/top/outer arc；非平面回转面轴线端点保留退化弧边。
- **测试**: `ocad-draw --lib` 173 passed。
- **结果**: 第十二轮 85 ok / 129 failed / 12 skipped -> 本轮 **85 ok / 129 failed /
  12 skipped** (无回归；`H4/H5` 选到参考 axis 边并推进到布尔回退缺口)。


## 18. 2026-12-20 第十四轮: 拉伸曲面壁与斜平面端面的直棱局部圆角

改动与重跑 `blend/simple`（226 例）结果:

- **拉伸面相邻的直棱偏置解** (`ocad-modeling/src/blend.rs::try_blend_developable_line`):
  `DevelopableLineFace` 新增 `Extrusion` 类，识别拉伸方向平行选中棱的
  `Surface::Extrusion` 侧壁（任意平面轮廓的 prism 壁）；从面环取轮廓边界边作为
  截面曲线，以面朝向定向 `profile' × dir` 外法向，在截面内对滚动球偏置条件
  `(q_perp + k n)·n_plane = k` 沿轮廓边参数做粗采样 + 二分求首个入面内根，得到
  圆心偏置与接触生成线后复用既有圆柱面局部拓扑重建。参考 cadrs
  `fillet_geom.rs:1-15` 的偏置面接触模型、`fillet.rs:12958-12980` 的
  plane/extrusion 沿直棱不变截面分类与 OCCT `ChFi3d_FilBuilder.cxx:197-232`
  的 Rail 流程；`prism_uprights` 仅平面棱柱，本片推广到曲面拉伸壁。
- **斜平面端面裁剪** (`try_blend_developable_line`): 端点接触点改为接触线与
  第三平面求交 `λ = -(rails·n3)/(edge_t·n3)`，邻边裁剪对非 Line/Circle 曲线
  增加 `curve_closest_point` 有界投影，端弧改用既有 `cylinder_plane_arc` 生成
  圆柱∩端平面的精确圆/椭圆弧，并重建实际接触线长度；修复 `F4`。
- **无界拉伸基曲线有界化** (`ocad-draw/src/topology.rs::bounded_extrusion_basis`):
  prism 侧壁的 Parabola/Hyperbola 基曲线按棱参数范围包裹为 `Curve3::Trimmed`，
  使 `extrusion_face_volume`/`surface_to_uv` 支持该面并可通过结果体积校验；
  修复 `F8`。
- **测试**: 新增 `ellipse_prism_corner_fillet_matches_reference_area` (F4 面积
  133501)；`ocad-modeling --lib blend` 53 passed，`ocad-draw --lib blend` 6 passed。
- **结果**: 第十三轮 85 ok / 129 failed / 12 skipped -> 本轮 **88 ok / 126 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1)。新增通过
  `F4`、`F8`、`G7`。

## 19. 2026-12-20 第十五轮: 曲面第三面的端部裁剪与通用圆柱面交线端弧

改动与重跑 `blend/simple`（226 例）结果:

- **非平面第三面轨道求交** (`ocad-modeling/src/blend.rs::try_blend_developable_line`):
  第三端面不再限于平面。非平面第三面下，两条接触轨道分别与相邻面的未选邻边
  求交 (`rail_edge_contact` 沿邻边搜索轨道直线距离平方的首个局部极小并黄金
  分割精化)，邻边按交点参数裁剪；`TrimmedLineEdge` 按选中棱两端分别保存裁剪
  参数，支持同一邻边在两端同时裁剪 (如连接选中棱两端的轮廓边)。
- **曲面端弧** (`extrusion_cylinder_arc`/`cylinder_surface_arc`): 平面端面继续
  用既有 `cylinder_plane_arc`；拉伸端面在垂直拉伸方向的投影面按圆柱母线角
  采样，求轮廓偏置交点并插值样条端弧；其它可参数化端面以 `(u,v,s)` Newton
  连续跟踪圆柱母线与第三面的交点，正向失败时从终点反向跟踪。参考 cadrs
  `fillet.rs:2969,3259-3340` 的 `rail_exit`/`free_end` 与
  `fillet_geom.rs:1-15` 的偏置面滚动球模型；偏离是保持解析圆柱面，仅将端部
  交线作为样条边写回局部拓扑。
- **测试**: 新增 `bezier_prism_cap_edge_fillet_matches_reference_area` (G3 面积
  107294) 与 `torus_wedge_straight_edge_fillet_matches_reference_area` (F2 面积
  124586)；`ocad-draw --lib blend` 8 passed。
- **结果**: 第十四轮 88 ok / 126 failed / 12 skipped -> 本轮 **93 ok / 121 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1)。新增通过
  `A4`、`F2`、`G3`、`G8`、`Y5`。

## 20. 2026-12-20 第十六轮: 端部接触落在邻边远端的邻边折叠与顶点复用

改动与重跑 `blend/simple`（226 例）结果:

- **邻边完全吃掉** (`ocad-modeling/src/blend.rs::try_blend_developable_line`):
  接触点与相邻未选边远端顶点重合时，将该边标记为折叠边并跳过重建，从面环中
  移除其 use；接触顶点若与已有未选顶点重合则复用已有映射顶点，保证轨边/端弧
  与被裁剪边同一顶点闭合；面环重建按原索引插入端弧并跳过折叠 use。参考 cadrs
  `fillet.rs:3295-3340` 的 `free_end` 邻边远端处理原则。
- **测试**: `ocad-draw --lib blend` 8 passed（继承上一片回归用例）。
- **结果**: 第十五轮 93 ok / 121 failed / 12 skipped -> 本轮 **94 ok / 120 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1)。新增通过 `Y1`。

## 21. 2026-12-20 第十七轮: 顶点锥楔轴线棱圆角与锥面一般边界环体积积分

改动与重跑 `blend/simple`（226 例）结果:

- **退化/闭合邻边过滤** (`ocad-modeling/src/blend.rs::try_blend_developable_line`):
  端点邻边集合过滤退化和闭合边，避免锥顶塌缩边占用第三条邻面；该边在选中棱
  端点处标入 `collapsed_edges` 并跳过重建，面环重建跳过其 use。
- **锥面一般环体积积分** (`ocad-topoalgo/src/measure.rs::cone_loop_volume`):
  `cone_v_bounds`/`cone_u_bounds` 不支持（例如被端弧裁剪的锥面）时，对散度积分
  的 v 原函数 `P(u,v) = t v^2/2 (A.rho(u) - t A.a)` 沿面环做 Green 边界积分并
  按最近周期分支解绕 u；普通矩形锥面仍走闭式公式。参考 OCCT
  `BRepGProp_Face.cxx:36-112` / `BRepGProp_Gauss.cxx` 与 springrep
  `src/measure.rs:282-360,1238-1335` 的边界积分，偏离是回退分支采用 64 段数值
  梯形积分。
- **测试**: 新增 `apex_cone_wedge_axis_edge_fillet_matches_reference_area` (C7
  面积 12471.9)；`ocad-draw --lib blend` 9 passed，`ocad-modeling --lib blend`
  53 passed，`ocad-topoalgo --lib` 89 passed。
- **结果**: 第十六轮 94 ok / 120 failed / 12 skipped -> 本轮 **95 ok / 119 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1)。新增通过 `C7`。

## 22. 2026-12-20 第十八轮: 部分旋转端盖朝向与旋转面极点/接缝边界积分

改动与重跑 `blend/simple`（226 例）结果:

- **部分旋转端盖与基曲线范围** (`ocad-draw/src/revol.rs`): 端盖环反向前先把
  原始外法向随 `shift` 旋转再判断，修正 270° 旋转端盖剖面环反向；剖面曲线按边
  实际参数范围包装 `Curve3::Trimmed`，使 Revolution 面的 v 域与弧段一致。
- **旋转面极点/接缝积分** (`ocad-topoalgo/src/domain.rs`): 轴上点继承前一采样
  的解绕 u，退化极点边更新 u 游标；`face_u_span` 改用方位角圆周最大间隙，完整
  纬度圆返回 2π；有绕轴圈数的闭合环对单轴端极点补上极点奇异项
  `-winding * 2π * table.at(v_pole)`。参考 OCCT `BRepGProp_Face.cxx:36-112` /
  `BRepGProp_Gauss.cxx` 与 springrep `src/measure.rs:282-360,1238-1335` 的边界
  积分，并用 DRAWEXE 参考结果核对原体及各面面积。
- **测试**: 新增 `partial_revolution_axis_edge_fillet_matches_reference_area`
  (H4 面积 426548，容差 0.1%)；`ocad-draw --lib blend` 10 passed，
  `ocad-topoalgo --lib` 89 passed。
- **结果**: 第十七轮 95 ok / 119 failed / 12 skipped -> 本轮 **96 ok / 118 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1)。新增通过 `H4`。

## 23. 2026-12-20 第十九轮: 旋转面开放剖面体积的周期边界积分

改动与重跑 `blend/simple`（226 例）结果:

- **旋转面开放剖面体积** (`ocad-topoalgo/src/measure.rs::revolution_face_volume`):
  开放剖面改用周期 1-形式 `G(v) du` 沿面环做 Green 积分，处理轴上点、
  退化极点边和绕轴一圈环的极点项；轴偏移项用 `loops_vector_area`。闭合剖面
  （基曲线首尾重合，如圆环面）保留原有 `F(u,v) dv` 路径。H4 原体体积由
  8.44303e6 修正到 1.31554e7（参考 1.31554e7），圆角后为 1.31597e7（参考约
  1.31513e7）；参考 OCCT `BRepGProp_Face.cxx:36-112` /
  `BRepGProp_Gauss.cxx` 与 springrep `src/measure.rs:282-360,1238-1335`。
- **测试**: H4 回归测试新增体积断言（约 13151300，容差 0.2%）；
  `ocad-draw --lib blend` 10 passed，`ocad-topoalgo --lib` 89 passed，
  `ocad-step --lib` 342 passed。
- **结果**: 上一轮 96 ok / 118 failed / 12 skipped -> 本轮 **96 ok / 118 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1)，语料结果无变化。

## 24. 2026-12-20 第二十轮: 同轴回转面开放圆边精确环面圆角与端部扩展拓扑

改动与重跑 `blend/simple`（226 例）结果:

- **开放圆边精确环面圆角** (`ocad-modeling/src/blend.rs::try_blend_open_circle_torus`):
  单条开放圆弧、两侧相邻面同轴回转（平面/圆柱/圆锥/球/环面/旋转面）时，
  过圆弧中点与切向的截面内对两偏置面 `q_i + k n_i` 做 4x4 Newton 滚动球求解，
  尝试 `k = ±r` 两个符号；构造环面与两轨圆，端弧由环面隐式方程在第三平面
  预测-校正跟踪后插值样条，并局部重建相邻面/第三面/环面拓扑。参考 cadrs
  `fillet_geom.rs:234-303,757-920` 的偏置球与 `Exact::Torus` 环面条带、
  OCCT `ChFi3d_FilBuilder.cxx:197-232` 的边/Rail 流程；偏离是端弧写为样条边。
- **端部轨圆接触落在邻边延长线** (`rail_circle_extension_contact`): 接触不落在
  原邻边内而位于其直线延长线时，保留旧端点顶点，新建旧顶点到新接触点的连接
  线边，并在邻面环/第三面环中插入扩展边与端弧。N6 槽口圆柱底边圆角的第三面
  由矩形扩展为含端部补片的环，旧顶点与新接触顶点、(50,0,5)/(80,10,5) 连接边
  及环面参数与 DRAWEXE 参考结果 BREP 一致（结果面积 61448.5）。
- **部分旋转体环朝向** (`ocad-draw/src/revol.rs::orient_wall_loop`/
  `orient_loop_outward`): 侧壁环按 `outward × tangent · (axis × (point-origin))`
  定向，端盖环按离散向量面积与外法向定向，修复顺时针折线剖面旋转的旧环
  反向（H6）。
- **测试**: 新增 D4/E3/H2/H6 回归测试（面积 135107/137105/427289/555915）；
  `ocad-draw --lib blend` 10→14 passed。
- **结果**: 上一轮 96 ok / 118 failed / 12 skipped -> 本轮 **106 ok / 106 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1)。新增通过
  `D4`、`E3`、`H2`、`H6`、`N1`、`N2`、`N6`、`Q1`、`Q2`、`W2`；与 HEAD 基线
  报告 diff 无回归。

## 25. 2026-12-20 第二十一轮: 三棱共顶点凸角圆角与球形角补片

改动与重跑 `blend/simple`（226 例）结果:

- **三棱共顶点角圆角** (`ocad-modeling/src/blend.rs::try_blend_trihedral_corner`):
  三条选中直棱共用顶点、该顶点恰有三条邻边、三相邻面均为平面且全为凸棱时，
  解三偏移平面线性方程得角球心 `(C - V)·n_i = -r`，校验球心在三个棱圆角圆柱
  轴线上；复用单直棱滚动球偏置解生成各圆柱条带与自由端裁剪/端弧，角端轨线
  汇聚到面接触点 `q_i = C + r n_i`，生成三条圆柱条带面与球面补片（边界为
  各棱截面圆上的圆弧）。参考 cadrs `fillet_geom.rs:368-429` `ball3`、
  `fillet.rs:11-13` 三棱角球面补片与 OCCT 角部流程；偏离是平面等半径角用
  线性方程直接求球心，且仅覆盖全凸直棱/平面相邻面组合。
- **测试**: 新增 F7/B1/D3 回归测试（面积 132307/20843.5/134808）；
  `ocad-draw --lib blend` 14→17 passed。
- **结果**: 上一轮 106 ok / 106 failed / 12 skipped -> 本轮 **109 ok / 103 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1)。新增通过
  `B1`、`D3`、`F7`；与前一轮报告 diff 无回归。

## 26. 2026-12-20 第二十二轮: 三棱角补片的退化极点边与折叠邻边插入修正

改动与重跑 `blend/simple`（226 例）结果:

- **极点退化边折叠** (`ocad-modeling/src/blend.rs::try_blend_trihedral_corner`):
  未选边复制时，若退化/闭合边端点位于被替换的角部或自由端点，将其记入
  `collapsed_edges` 并跳过重建；第三面环插入端弧时跳过折叠边查找下一条
  从自由端点出发的非折叠边，保证球面楔体极点处的面环连通（E2）。
- **测试**: 新增 E2 回归测试（面积 137076）；`ocad-draw --lib blend` 17→18 passed。
- **结果**: 上一轮 109 ok / 103 failed / 12 skipped -> 本轮 **110 ok / 102 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1)。新增通过 `E2`；
  与前一轮报告 diff 无回归。

## 27. 2026-12-21 第二十三轮: 三棱角圆角扩展到曲面邻面与圆周棱

改动与重跑 `blend/simple`（226 例）结果:

- **角部曲面载体与中心求解** (`ocad-modeling/src/blend.rs::try_blend_trihedral_corner`):
  新增 `CornerFaceSurface` 分类 `Plane`/`Sphere`/`Cylinder`/`Cone`；全平面仍解
  线性偏移平面方程，新增“两平面 + 一曲面”分支用两偏移平面交线与球/圆柱/圆锥
  偏置面求二次方程，取靠近角顶点 V 的根，并以 `q_i = C + r n_i` 校验接触点。
- **圆周棱环面条带**: 圆弧中点的滚动球求解生成 `CornerStrip::Torus`，校验
  角球心位于环面主圆上，轨线为圆周轨（按 `expected_span` 展开角度），角端弧
  法向由两角接触点叉积确定，自由端使用 `rail_circle_contact` 裁剪邻边并以
  `torus_plane_end_arc` 生成第三平面上的端弧；环面补片按共享边 use 方向闭合。
- **直棱圆柱条带**: 保留 `developable_face_info`/`solve_developable_center`
  路径并允许圆柱相邻面。
- **测试**: `ocad-draw --lib blend` 18→21 passed（新增 B3/D5/E4 回归）；
  `ocad-modeling --lib blend` 53 passed、`ocad-topoalgo --lib` 89 passed、
  `ocad-step --lib` 343 passed。
- **结果**: 上一轮 110 ok / 102 failed / 12 skipped -> 本轮 **114 ok / 98 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1; corrected profile
  下 `stock_divergence=2` 不变)。新增通过 `B3`、`D5`、`E4`、`W5`；与前一轮报告
  diff 4 个 fail→ok，无回归。

## 28. 2026-12-21 第二十四轮: 三棱角圆角自由端轨线的邻边延长线扩展拓扑

改动与重跑 `blend/simple`（226 例）结果:

- **自由端接触分类**: `trihedral_corner` 邻边接触先尝试 `trimmed_edge_parameter`;
  若失败，用 `edge_contact_extends_curve` 判断接触点是否落在邻边直线/圆弧载体
  反向延长线上，记为 `Extended`。
- **扩展拓扑**: 含扩展接触的自由端点保留旧顶点；生成旧顶点到接触点的直线扩展
  边，按需插入相邻面环和第三面环（第三面依次插入前扩展边、自由端弧、后扩展
  边），保留宽楔体顶面/第三面中旧顶点的共线分段。
- **测试**: `ocad-draw --lib blend` 21→23 passed（新增 B7/D9 回归）；
  `ocad-modeling --lib blend` 53 passed、`ocad-topoalgo --lib` 89 passed、
  `ocad-step --lib` 344 passed。
- **结果**: 上一轮 114 ok / 98 failed / 12 skipped -> 本轮 **116 ok / 96 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1; corrected profile
  下 `stock_divergence=2` 不变)。新增通过 `B7`、`D9`；与前一轮报告 diff 2 个
  fail→ok，无回归。

## 29. 2026-12-21 第二十五轮: 单直棱可展圆角自由端邻边延长线扩展

改动与重跑 `blend/simple`（226 例）结果:

- **端点接触分类与扩展边** (`try_blend_developable_line`): 复用
  `edge_contact_extends_curve` 与 `TrihedralCornerContactKind`；含扩展接触的
  端点保留旧顶点并生成旧顶点到接触点的直线扩展边。
- **面环重建**: 相邻面环按选中棱 use 方向插入扩展边，第三面环按前/后侧边
  扩展状态插入扩展边与端弧；侧边归属在邻面信息缺失时回退 `trim_map.face_index`，
  并兼容折叠邻边与另一端扩展端点的顶点回退。
- **测试**: `ocad-draw --lib blend` 23→24 passed（新增 N3 数据集回归，无数据集
  时跳过）；`ocad-topoalgo --lib` 90 passed、`ocad-step --lib` 344 passed。
- **结果**: 上一轮 116 ok / 96 failed / 12 skipped -> 本轮 **119 ok / 93 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1; corrected profile
  下 `stock_divergence=2` 不变)。新增通过 `N3`、`N9`、`P6`；与前一轮报告 diff 3 个
  fail→ok，C7/H4/Y1 无回归。

## 30. 2026-12-21 第二十六轮: 自由端延伸边沿圆弧载体延伸与双圆柱棱圆角

改动与重跑 `blend/simple`（226 例）结果:

- **延伸边曲线载体** (`extension_edge_curve`): 自由端扩展接触根据邻边载体生成
  直线或同圆圆弧延伸边；负扫角时翻转圆框架 y 轴并取反参数以保持正参数区间。
  三棱角与单直棱可展圆角统一使用该辅助函数，单直棱处理器记录 `side_edges`。
- **修复**: `P4` 双圆柱交线直棱圆角的扩展边此前用弦线切过圆柱面，改为沿圆弧
  载体延伸后面积 61058.6 与参考一致。
- **测试**: `ocad-draw --lib blend` 24→25 passed（新增 P4 数据集回归，无数据集
  时跳过）；`ocad-topoalgo --lib` 90 passed、`ocad-step --lib` 344 passed。
- **结果**: 上一轮 119 ok / 93 failed / 12 skipped -> 本轮 **120 ok / 92 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1; corrected profile
  下 `stock_divergence=2` 不变)。新增通过 `P4`；与前一轮报告 diff 1 个 fail→ok，
  无回归。

## 31. 2026-12-21 第二十七轮: 环面端弧的通用第三曲面跟踪与反向回溯

改动与重跑 `blend/simple`（226 例）结果:

- **通用环面端弧跟踪** (`torus_surface_end_arc`/`trace_torus_surface_arc`):
  当第三面不是平面时，在第三曲面 uv 参数上以环面隐式函数水平集做预测-校正
  跟踪，按三维步长换算 uv 步长；正向跟踪失败时从终点反向回溯并反转采样点。
  开放圆边与三棱角 Torus 端弧在非平面第三面时均改用该路径。
- **修复**: `P5` 顺序圆角时第二圆棱环面在第一圆角圆柱上的端弧起点切触导致
  梯度退化，反向回溯成功生成端弧，面积 60665.6 与参考一致；同时解锁 `M5`。
- **测试**: `ocad-draw --lib blend` 25→26 passed（新增 P5 数据集回归，无数据集
  时跳过）；`ocad-topoalgo --lib` 90 passed、`ocad-step --lib` 344 passed。
- **结果**: 上一轮 120 ok / 92 failed / 12 skipped -> 本轮 **122 ok / 90 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1; corrected profile
  下 `stock_divergence=2` 不变)。新增通过 `M5`、`P5`；与前一轮报告 diff 2 个
  fail→ok，无回归。

## 32. 2026-12-21 第二十八轮: 平面回转环缘圆角的多环壁面与反向锥半角归一化

改动与重跑 `blend/simple`（226 例）结果:

- **多环壁面** (`try_blend_plane_revolved_rim`): 从要求壁面整面仅有一个环，
  改为在壁面各环中唯一定位包含所选环缘边的环并校验该边在环内恰好出现一次；
  仅替换该环并保留壁面上的其余特征孔环。
- **负半角锥支撑**: 存储半角为负的锥面按几何等价翻转轴并取 `abs(semi)`
  重新构造规范支撑面再求截面，零半角与近直角半角仍拒绝。
- **修复**: `U6` 带侧向结构孔的圆柱壁环缘、`S2` 负半角锥帽环缘、`U1`
  面积均在参考容差内；`U6` 599.218/参考 599.597，`S2` 4236.2/参考 4237.39。
- **测试**: `ocad-draw --lib blend` 26→28 passed（新增 U6 与 S2 数据集回归，
  无数据集时跳过）；`ocad-topoalgo --lib` 90 passed、`ocad-step --lib` 344 passed。
- **结果**: 上一轮 122 ok / 90 failed / 12 skipped -> 本轮 **125 ok / 87 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1; corrected profile
  下 `stock_divergence=2` 不变)。新增通过 `S2`、`U1`、`U6`；与前一轮报告 diff
  3 个 fail→ok，无回归。

## 33. 2026-12-21 第二十九轮: 混合凹凸平面三棱角环面角片

改动与重跑 `blend/simple`（226 例）结果:

- **混合凹凸三棱角** (`try_blend_trihedral_corner`): 直线棱允许凹棱并记录
  `convex`；当三条共顶点直棱连接三个平面且为两凸一凹时，以凹棱为枢轴、
  不邻接凹棱的平面为对面，在对面法向平行凹棱轴向的条件下构造主半径
  `2*radius`、管半径 `radius` 的环面角片；凸棱与凹棱接触点分别取
  `foot + radius*n` 与 `center - radius*n`，并在对面环中插入环面外赤道圆弧，
  形成四边角片。
- **修复**: `B5` 44513.5、`B9` 42198.1、`C4` 89830.3 与参考一致；`C4`
  的锥面修边环体积校验使用主线 0.277 的锥面环积分手性修正。
- **测试**: `ocad-draw --lib blend` 28→30 passed（新增 B5 与 B9/C4 回归）；
  `ocad-topoalgo --lib` 92 passed、`ocad-step --lib` 344 passed。
- **结果**: 上一片 DRAW 轮次 125 ok / 87 failed / 12 skipped -> 本轮
  **128 ok / 84 failed / 12 skipped** (command=11: pipe 10 + encoderegularity 1;
  data=1; corrected profile 下 `stock_divergence=2` 不变)。新增通过 `B5`、`B9`、
  `C4`；与前一片报告 diff 3 个 fail→ok，无回归。

## 34. 2026-12-21 第三十轮: 通用曲边滚动球截面条带与开放/闭合曲边局部补片

改动与重跑 `blend/simple`（226 例）结果:

- **通用截面求解与有理条带** (`solve_section_ball`/`curved_strip_surface`):
  在两个相邻曲面上以 Newton 求解过棱点截面内滚动球中心与接触点，按各截面
  精确有理二次圆弧插值生成三次×二次有理 `BSplineSurface` 条带与样条轨线；
  `ocad-geom` 新增 `interpolate_curve_with_params` 供三行齐次控制点共享节点。
- **开放曲棱** (`try_blend_open_curved_edge`): 单条开放非直线曲棱、两端三棱
  三面且第三面为平面时，在轨线上求第三面交点并裁剪邻接边，在条带曲面上求
  与第三平面的交线作为端弧，重建面环并生成样条带面；`G1` 5.39801e6 通过。
- **闭合曲边环缘** (`try_blend_closed_curved_rim`): 闭合曲棱一侧平面一侧非平面
  时沿整圈采样，识别壁面接缝边并在轨线上求接缝交点，重建闭合环缘样条带面
  并保留纯壳输入属性；`J7` 447106 面积与 checkshape 通过。
- **测量与壳校验**: 挤出面积/体积边界积分对闭合样条边保留连续展开的周期
  参数终点；`checkshape` 对纯壳形状按 `shell_faces` 做闭合与正体积校验。
- **测试**: `ocad-draw --lib blend` 30→32 passed，`ocad-draw --lib` 200 passed，
  `ocad-modeling --lib` 81 passed，`ocad-topoalgo --lib` 92 passed，
  `ocad-geom --lib` 84 passed，`cargo xtask layers` 通过。
- **结果**: 上一片 128 ok / 84 failed / 12 skipped -> 本轮 **130 ok / 82 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1; corrected profile
  下 `stock_divergence=2` 不变)。新增通过 `G1`、`J7`；与前一片报告 diff 2 个
  fail→ok，无回归。`J6` 几何面积精确但 stock `sprops eps` 数值积分期望偏大，
  仍记失败。

## 35. 2026-12-21 第三十一轮: 曲棱端点轨线延伸、邻边延长与局部共边定向

改动与重跑 `blend/simple`（226 例）结果:

- **曲面/曲线越界延伸**: `surface_partials_extended` 对拒绝越界参数的曲面在边界
  按一阶偏导线性延伸（限参数四分之一跨度），解析曲面自然延伸；新增
  `curve_eval_extended` 让直线/圆自然延伸、其他曲线沿端点切线直延伸。
- **开放曲棱端点**: 站点采样先跑 40 个核心站点，轨线端部找不到第三面交点时
  按 `margin` 递增向两端沿棱延长采样（上限 `4*radius/edge_length`），根搜索取
  最接近端点的第三面交点；邻边投影支持越过端点在曲线延长线上取最近点，
  并由面环重建把邻边延长到该接触参数。`curved_plane_end_arc` 使用曲面实际
  `uv_bounds()`。
- **凸凹判定**: 开放/闭合曲棱改用局部共边定向 `outward × directed_tangent`
  求面内方向；遇到壳面环定向不一致导致符号混合时回退到外环质心投影，
  修复 `J3` 环面楔形闭合环缘并保持 `J7` 通过。
- **测试**: `ocad-draw --lib blend` 32→35 passed（新增 `E9` 125078、`J3` 310413、
  `G5` 106867 回归）；`ocad-draw --lib` 203 passed，`ocad-modeling --lib` 81 passed，
  `cargo xtask layers` 通过。
- **结果**: 上一片 130 ok / 82 failed / 12 skipped -> 本轮 **137 ok / 75 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1; corrected profile
  下 `stock_divergence=2` 不变)。新增通过 `E5`、`E9`、`G5`、`G9`、`J3`、`O3`、
  `T5`；与前一片报告 diff 7 个 fail→ok，无回归。

## 36. 2026-12-21 第三十二轮: 闭合曲棱环缘双非平面相邻面

改动与重跑 `blend/simple`（226 例）结果:

- **闭合曲棱环缘角色选择**: `try_blend_closed_curved_rim` 不再要求一侧平面一侧
  非平面，改从两面各自环中寻找与所选闭合棱相邻的非退化边作为接缝候选；
  只有一侧有候选时取该侧为 wall 面，两侧都有且一平面一非平面时仍取非平面，
  之后沿用标签接缝边、轨线最小化接缝交点、裁短接缝边与截面圆弧闭合条带面。
- **修复**: `K2` 72564.2、`K3` 72440.6（两正交圆柱相贯的闭合样条交线，
  相邻面均为 Cylinder）。
- **测试**: `ocad-draw --lib blend` 35→36 passed（新增两交线面积回归，采用
  `checkprops` 的 1% 容差）；`ocad-draw --lib` 204 passed。
- **结果**: 上一片 137 ok / 75 failed / 12 skipped -> 本轮 **139 ok / 73 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1; corrected profile
  下 `stock_divergence=2` 不变)。新增通过 `K2`、`K3`；与前一片报告 diff 2 个
  fail→ok，无回归。

## 37. 2026-12-21 第三十三轮: 反向壳输入圆角校验与 checkshape 体积符号

改动与重跑 `blend/simple`（226 例）结果:

- **结果校验匹配输入方向**: `validate_result_like` 比较结果与输入实体的
  `solid_volume` 符号，输入反向壳（负体积）时接受负体积结果；所有混合处理
  器改用该入口。
- **checkshape 体积语义**: 实体/纯壳的有效性只要求体积有限且非零，匹配参考
  检查器对反向闭合实体仍判 valid 的行为（DRAWEXE 对 `8_I1.draw` 原体
  checkshape valid、vprops 为负）。
- **修复**: `V6` 263402（反向扫掠管样条棱圆角，保持负体积且 checkshape valid）。
- **测试**: `ocad-draw --lib blend` 36→37 passed（新增 V6 数据集回归，无数据集
  时跳过）；`ocad-draw --lib` 205 passed。
- **结果**: 上一片 139 ok / 73 failed / 12 skipped -> 本轮 **140 ok / 72 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1; corrected profile
  下 `stock_divergence=2` 不变)。新增通过 `V6`；与前一片报告 diff 1 个 fail→ok，
  无回归。

## 38. 2026-12-21 第三十四轮: 通用曲面三棱角条带与数值三面角球

改动与重跑 `blend/simple`（226 例）结果:

- **通用三棱角条带**: `try_blend_trihedral_corner` 新增 `PrelimKind::Generic`
  与 `CornerStrip::Generic`，对圆锥直母线、样条边等非解析路径用通用滚动球
  截面采样构造有理样条条带，并在角端按球心在法截面上的投影求截断站点。
- **数值三面角球**: `solve_generic_corner_ball` 对任意三个光滑角面以三个偏置
  接触块的 9×9 Newton 求解角球中心与接触点；球面角片与原有三棱角面环裁剪
  逻辑复用。直线预备允许挤出面分类。
- **修复**: `C2` 40663.6、`C6` 89366.1、`E6` 101890、`E8` 103468、`F3`
  121712、`F5` 130891。
- **测试**: `ocad-draw --lib blend` 37→39 passed（新增 E6 与 C2 回归）；
  `ocad-draw --lib` 207 passed，`ocad-modeling --lib` 81 passed，
  `cargo xtask layers` 通过。
- **结果**: 上一片 140 ok / 72 failed / 12 skipped -> 本轮 **146 ok / 66 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1; corrected profile
  下 `stock_divergence=2` 不变)。新增通过 `C2`、`C6`、`E6`、`E8`、`F3`、`F5`；
  与前一片报告 diff 6 个 fail→ok，无回归。

## 39. 2026-12-21 第三十五轮: 平面高价位顶点扇面端链

改动与重跑 `blend/simple`（226 例）结果:

- **高价位顶点扇面遍历**: `blend_planar` 顶点校验放宽为单选棱时允许顶点
  关联边/面数大于 3（仍至少 3）；新增 `fan_cycle` 从 `blend.faces[0]` 起
  绕顶点、跳过选中棱沿两面环逐边走到 `blend.faces[1]`，返回中间面序列与
  穿越边序列。
- **扇面裁剪与端链**: 凸棱圆柱圆角取首尾扇边既有轨线裁剪点相对圆角柱轴
  的径向，按绕轴有向小弧角确定截面弧区间，对每条中间扇边直线与圆角柱求交
  （二次方程，筛选位于边范围且落在截面弧内的根，取距顶点最近根）并插入
  裁剪候选。单棱端路径对高价位顶点逐中间面用 `cylinder_plane_arc` 构造
  相邻裁剪点间柱-平面交弧并串成端链；`path_between` 泛化为可从整条端路径
  提取正向或反向连续子段。
- **修复**: `V3`、`V5`、`X8`。
- **测试**: `ocad-draw --lib blend` 39→40 passed（新增高价位扇面端链数据集
  回归，采用 1% 面积容差）；`ocad-draw --lib` 208 passed，
  `ocad-modeling --lib` 81 passed，`cargo xtask layers` 通过。
- **结果**: 上一片 146 ok / 66 failed / 12 skipped -> 本轮 **149 ok / 63 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1; corrected profile
  下 `stock_divergence=2` 不变)。新增通过 `V3`、`V5`、`X8`；与前一片报告 diff
  3 个 fail→ok，无回归。

## 40. 2026-12-21 第三十六轮: 混合凹凸三棱角滚动球条带与四边角片

改动与重跑 `blend/simple`（226 例）结果:

- **混合凸凹三棱角**: 新增 `try_blend_patch_corner`（在既有凸三棱角之前调度）：
  解析三条选中棱共顶点三棱角的相邻面、法向与凸凹性；对每条棱用有符号
  滚动球截面（32 站）生成延伸参数域的有理样条条带，在共享面上以
  Gauss-Newton 求两轨线交点（允许交点在边端点外延但仍在条带域内），
  按交点参数拟合三次 Bezier 横跨截线。
- **非平面第三面端修**: 自由端优先用第三平面追踪轨线交点；第三面非平面
  时用轨线与侧边曲线最近点迭代求交，并以条带面到第三面最近点极小化
  追踪端弧，支持锥/回转/柱等第三面。
- **非退化角片**: 将三条角端截线中点二分，用三边中点与中心点把角片
  剖成三个四边 Coons 面，避免退化三角参数面在体积边界积分中的奇异
  投影；原面环与条带面沿新轨线/半截线/端弧闭合。
- **修复**: `F1` (124044)、`H5` (424980)、`H7` (554732)、`O1` (65104.9)、
  `L6`、`L8`、`M8`、`N7`、`O4`。
- **测试**: `ocad-draw --lib blend` 40→41 passed（新增 F1 与 H7 混合凸凹
  三棱角面积回归，1% 容差）；`ocad-draw --lib` 209 passed，
  `ocad-modeling --lib` 81 passed，clippy 与 `cargo xtask layers` 通过。
- **结果**: 上一片 149 ok / 63 failed / 12 skipped -> 本轮 **158 ok / 54 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1; corrected profile
  下 `stock_divergence=2` 不变)。新增通过 `F1`、`H5`、`H7`、`L6`、`L8`、`M8`、
  `N7`、`O1`、`O4`；与前一片报告 diff 9 个 fail→ok，无回归。剩余
  `H3` 类轴极点自由端、多顶点/四棱以上选择 (`O2`/`N8`/`P3`)、共享自由
  端点双棱角 (`G2`/`G4`/`G6`/`H1`/`F9`) 及自由曲面/布尔角组合留待后续。

## 41. 2026-12-21 第三十七轮: 全凸曲三棱角通用拼接回落

改动与重跑 `blend/simple`（226 例）结果:

- **通用角片回落**: `try_blend_patch_corner` 移除全凸提前返回；调度仍保持
  `try_blend_trihedral_corner` 优先（保留既有解析/数值凸三棱角路径），在其
  返回 `None` 时回落通用滚动球条带 + 轨线交叉 + 四边 Coons 角片。
- **修复**: `L9` (61832.4)。
- **测试**: `ocad-draw --lib blend` 41→42 passed（新增 L9 数据集回归，1%
  面积容差）；`ocad-modeling --lib` 81 passed。
- **结果**: 上一片 158 ok / 54 failed / 12 skipped -> 本轮 **159 ok / 53 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1; corrected profile
  下 `stock_divergence=2` 不变)。新增通过 `L9`；与前一片报告 diff 1 个
  fail→ok，无回归。

## 42. 2026-12-21 第三十八轮: 任意价顶点扇面拼接角片

改动与重跑 `blend/simple`（226 例）结果:

- **任意价扇面角片**: `try_blend_patch_corner` 从仅 3 条选中棱推广到
  任意价 n≥3 同顶点选择：公共顶点判据按 `selected.len()`，角周面数等于
  棱数且每面恰被两条选中棱共享；轨线交叉/横跨截线循环通用化；n 条截线
  各自中点与共用中心 O 生成 n 条径向边和 n 个四边 Coons 面
  `[V_i, M_i, O, M_{i-1}]`。
- **修复**: `X5` (恢复实体 6 棱顶点，177551)。
- **测试**: `ocad-draw --lib blend` 42→43 passed（新增 X5 数据集回归，
  1% 面积容差）；`ocad-modeling --lib` 81 passed，clippy 与
  `cargo xtask layers` 通过。
- **结果**: 上一片 159 ok / 53 failed / 12 skipped -> 本轮 **160 ok / 52 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1; corrected profile
  下 `stock_divergence=2` 不变)。新增通过 `X5`；与前一片报告 diff 1 个
  fail→ok，无回归。

## 43. 2026-12-21 第三十九轮: 开放曲棱端弧的外延条带候选顺序

改动与重跑 `blend/simple`（226 例）结果:

- **外延条带优先**: `try_blend_open_curved_edge` 的 margin 尝试改为从最大外延
  到零外延；全失败时才返回首个错误，不再因零 margin 在端弧阶段报错而跳过
  后续外延候选。开放曲棱端弧交点略超出零 margin 样条面基础参数域时，
  最大外延条带可覆盖该参数段。
- **修复**: `O6` (67334.8)。
- **测试**: `ocad-draw --lib blend` 43→44 passed（新增 O6 数据集回归，1%
  面积容差）；`ocad-modeling --lib` 81 passed，clippy 与
  `cargo xtask layers` 通过。
- **结果**: 上一片 160 ok / 52 failed / 12 skipped -> 本轮 **161 ok / 51 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1; corrected profile
  下 `stock_divergence=2` 不变)。新增通过 `O6`；与前一片报告 diff 1 个
  fail→ok，无回归。

## 44. 2026-12-21 第四十轮: 双棱共享角 mitre 与超越第三棱的切割曲线

改动与重跑 `blend/simple`（226 例）结果:

- **双棱 mitre**: `try_blend_patch_corner` 支持两条同凸性相邻棱交于价 3
  顶点：公共面轨线相交求起点 C，第三未选棱参与终止；条带外延按中截面
  接触距离自适应，放宽窄楔角截面阈值；沿条带横截面追踪两样条面交线
  (`trace_two_edge_seam`) 至条带2外轨，并二分精化端点 Q。
- **Exit 切割曲线**: 两外轨与第三棱交点不重合时，在另一条带面上追踪与
  命中外侧面的交线 (`trace_surface_face_arc`) 得 Q->P 额外切割边，裁剪
  第三棱并把切割边插入命中外侧面环；条带面用 `oriented_face_loop` 按
  法向定向闭合。
- **修复**: `G4` (105974)、`F9` (4.89518e6)、`W4` (11.5416)。
- **测试**: `ocad-draw --lib blend` 44→46 passed（新增 G4/F9 双棱角与
  W4 数据集回归，1% 面积容差）；`ocad-modeling --lib` 81 passed，clippy
  与 `cargo xtask layers` 通过。
- **结果**: 上一片 161 ok / 51 failed / 12 skipped -> 本轮 **164 ok / 48 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1; corrected profile
  下 `stock_divergence=2` 不变)。新增通过 `F9`、`G4`、`W4`；与前一片报告
  diff 3 个 fail→ok，无回归。

## 45. 2026-12-21 第四十一轮: 混合凸凹双棱角的截面膝部拼接

改动与重跑 `blend/simple`（226 例）结果:

- **混合膝部角**: 双棱公共面轨线相交后，与第三棱同凸性的条带停在
  截面处 (截面边 C->Bs、外轨止于 Bs)；另一条带沿条带横幅推进至第三棱
  Y，生成跨条带曲线 C->Y 与停止条带外侧面上的切割曲线 Bs->Y，裁剪
  第三棱并把切割边插入该外侧面环 (`Knee` 拓扑)。
- **非退化角片**: 新增一般采样 Coons 曲面构造，将三角角片按三边中点
  与中心点拆为 3 个非退化四边 Coons 面，条带面与角片共享 6 条半边和
  3 条中心辐条，避免退化参数面在本仓面积/体积边界积分中的投影奇点。
- **修复**: `P2` (98102.8)。
- **测试**: `ocad-draw --lib blend` 46→47 passed（新增混合凸凹双棱角
  P2 数据集回归，1% 面积容差）；`ocad-modeling --lib` 81 passed，clippy
  与 `cargo xtask layers` 通过。
- **结果**: 上一片 164 ok / 48 failed / 12 skipped -> 本轮 **165 ok / 47 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1; corrected profile
  下 `stock_divergence=2` 不变)。新增通过 `P2`；与前一片报告 diff 1 个
  fail→ok，无回归。

## 46. 2026-12-21 第四十二轮: 共享条带的多顶点圆角角链

改动与重跑 `blend/simple`（226 例）结果:

- **多顶点角链**: `try_blend_patch_corner` 按端点度数分派，新增
  `try_blend_patch_network` 将选中棱的滚动球条带按端点统一求解：度 1
  自由端弧/延伸、度 2 同凸性 mitre 与切割边、度≥3 全面轨线交叉加
  共享中心 Coons 角片；条带面按两端边界路径统一闭合，支持闭合环选择
  和共享自由端双棱 mitre。
- **轨线精度**: 抽出共享条带面构造辅助，条站 32→64，解决长曲棱轨线
  交叉残差导致的 G6/H1 失败；全直线平面选择回退既有解析平面路径，
  保持 box/hole 精确体积测试。
- **修复**: `G2` (4.89506e6)、`G6` (104367)、`H1` (32438.8)、`N8`
  (60404.6)、`M3`、`M6`、`M9`、`O5`、`O7`、`O9`、`R7`、`W3`。
- **测试**: `ocad-draw --lib blend` 47→49 passed（新增 G2/G6/H1 多棱
  曲棱柱角与 N8 圆柱闭环回归，1% 面积容差）；`ocad-modeling --lib`
  81 passed，clippy 与 `cargo xtask layers` 通过。
- **结果**: 上一片 165 ok / 47 failed / 12 skipped -> 本轮 **177 ok /
  35 failed / 12 skipped** (command=11: pipe 10 + encoderegularity 1;
  data=1; corrected profile 下 `stock_divergence=2` 不变)。新增通过
  12 例；与前一片报告 diff 12 个 fail→ok，无回归。

## 47. 2026-12-21 第四十三轮: 混合三边角与精确 Coons 角片

改动与重跑 `blend/simple`（226 例）结果:

- **混合三边角**: 度 2 角先求解 mitre，成功即沿用既有拓扑；无解且所选
  双棱同凸性、第三棱凸性相反时走三边角: 两外轨与第三棱求交得截面根，
  生成截面、公共面桥、第三棱分段四条边界与精确 Coons 角片，裁剪第三棱
  并插入桥/第三棱段。
- **精确角片与投影**: 四条边界统一重采样为同节点三次样条，用 Greville
  线性精度直接组装精确双三次 Coons 控制网；样条曲面投影增加病态近切
  角点的交替黄金分割坐标下降回退，修复边界积分投影漂移。
- **修复**: `O2` (65009.8)。
- **测试**: `ocad-draw --lib blend` 49→50 passed（新增 O2 圆柱四边环三边
  角回归，1% 面积容差）；`ocad-topoalgo --lib` 92 passed，`ocad-modeling
  --lib` 81 passed，clippy 与 `cargo xtask layers` 通过。
- **结果**: 上一片 177 ok / 35 failed / 12 skipped -> 本轮 **178 ok / 34 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1; corrected profile
  下 `stock_divergence=2` 不变)。新增通过 `O2`；与前一片报告 diff 1 个
  fail→ok，无回归。

## 48. 2026-12-21 第四十四轮: 光滑切线链传播与开放/闭合链圆角

改动与重跑 `blend/simple`（226 例）结果:

- **光滑链传播** (`blend_smooth_chain`): 按参考的顶点面切向条件从所选曲棱
  沿 3D 切向连续且其余邻棱切向连续的邻棱双向扩展，记录每段棱的定向支撑
  面对并在闭合链上循环归组；支撑面对相同的连续段合并为同一滚动球条带，
  支撑面对切换的段各自生成条带面。
- **开放/闭合链重建** (`try_blend_smooth_chain`): 多段链按累计弧长统一求解
  球截面并插值样条条带，生成段间共享端弧与每段轨线/面环替换；支持开口链
  自由边界端（投影裁剪自由边，按容差吸收自由边与轨线出口的微小偏差）与
  闭合链（含单一支撑面对整圈接缝弧及跨支撑面对闭合环），并保留壳/实体
  属性；纯壳 `checkshape` 改为允许自由边界边单次使用，与参考一致。
- **修复**: `Q9` (1497.77)、`R2` (15530)、`R3` (2923.51)、`R4` (2929.37)、
  `R5` (2929.37)、`R6` (2941.01)、`U5` (638.478)。
- **测试**: `ocad-draw --lib blend` 50→54 passed（新增 Q9/R2/R4 开放/闭合链与
  U5 实体分半圆环链回归，1% 面积容差与 `checkshape` 有效）；`ocad-modeling
  --lib` 81 passed，`ocad-topoalgo --lib` 92 passed，clippy 与 `cargo xtask
  layers` 通过。
- **结果**: 上一片 178 ok / 34 failed / 12 skipped -> 本轮 **185 ok / 27 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1; corrected profile
  下 `stock_divergence=2` 不变)。新增通过 Q9、R2、R3、R4、R5、R6、U5；与前一片
  报告 diff 7 个 fail→ok，无回归。

## 49. 2026-12-21 第四十五轮: 单曲棱链非平面第三面端部与端点弧插入

改动与重跑 `blend/simple`（226 例）结果:

- **单曲棱链接入** (`try_blend_smooth_chain`): 开放光滑链路径不再要求至少两段，
  单条非直线开放曲棱在既有三平面端处理未覆盖时进入通用链重建；单直线棱仍
  留给既有平面路径，避免改变已通过的回退行为。
- **第三面端弧插入**: 开放链端点存在唯一第三面（含非平面样条面）时，记录
  两侧边棱，并在第三面环中把链端弧边插到两条侧棱之间，按侧别决定弧边方向；
  球截面端弧在圆端与顶点不严格重合时回退过固定端点的插值样条，保证边端点
  与共享顶点精确一致。
- **修复**: `U9` (1.77169e6)、`N4` (64287.2，多棱逐棱回退中的单曲棱路径解锁)。
- **测试**: `ocad-draw --lib blend` 54→55 passed（新增 U9 非平面第三面端链回
  归，1% 面积容差与 `checkshape` 有效）；clippy 与 `cargo xtask layers` 通过。
- **结果**: 上一片 185 ok / 27 failed / 12 skipped -> 本轮 **187 ok / 25 failed /
  12 skipped** (command=11: pipe 10 + encoderegularity 1; data=1; corrected profile
  下 `stock_divergence=2` 不变)。新增通过 `U9`、`N4`；与前一片报告 diff 2 个
  fail→ok，无回归。

## 50. 2026-12-21 第四十六轮: DRAW pipe 扫掠命令、encoderegularity 与链回退补全

改动与重跑 `blend/simple`（226 例）结果:

- **DRAW pipe 命令** (`crates/ocad-draw/src/pipe.rs`): 支持单边平面脊线（直线/
  圆弧/Bezier）与平面截面面片（线段/圆边界）的扫掠：按参考修正 Frenet 框架
  保持平面脊线常副法向（直线用默认正交补轴），截面随框架 `Q(t)p + C(t)` 运动，
  生成起止端盖、每截面边一侧的样条条带面与接缝边；边创建顺序按参考 walk
  规则（起端截面边、逐截面边推入轨线/接缝/末端边），使后续 `explode E` 选边
  索引一致；结果经 `repair_orientation` 统一实体朝向。
- **encoderegularity 命令**: DRAW 命令表接入 `encoderegularity shape [tol]`
  参数校验（ocad 在几何使用处派生正则性，无需元数据），解除 Y9 的 command skip。
- **blend 链回退补全**: `try_blend_smooth_chain` 支持单条闭合曲棱与多条被同一
  光滑链覆盖的选棱（Y9 三条圆弧段合并整圈圆角）；`edge_convexity` 支持闭合
  棱；闭合链面环方向、接缝裁剪侧归属与曲线细节修正；`find_target_edge` 对
  Trimmed 载体的圆弧/直线残段做解包残差匹配；闭合曲棱链求解失败时回退到光滑
  链处理器。`J8` 记入 `mitcad_overrides.json` 为参考粗 eps `sprops` 数值积分
  偏差（参考默认 51078.3，本实现精确滚球 51076.7）。
- **修复**: `I1`、`I2`、`I3`、`I5`、`I6`、`I7`、`I8`、`J9`、`Y9`；`J8` 标为
  `stock-divergence`。
- **测试**: `ocad-draw --lib pipe::tests` 新增 3 个 pipe 几何回归（圆弧脊线
  998.059、Bezier 脊线 883.111、直线脊线 539.1，均校验 `checkshape`）；
  既有所述链回归保持通过。
- **结果**: 上一片 187 ok / 25 failed / 12 skipped -> 本轮 **196 ok / 26 failed /
  1 skipped** (command=0 data=1 viewer=0; corrected profile 下
  `stock_divergence=3` 由 2 增至 3: `J8`)。新增通过 I1、I2、I3、I5、I6、I7、I8、
  J9、Y9；I4 仍失败（多曲棱同步角），Y8 缺数据集文件。OCCT TKFillet/MakePipe
  GTest 已按协议只作场景调研，不复写/不翻译其 LGPL 测试代码。

## 51. 2026-12-21 第四十七轮: 曲棱残段匹配、切线链消费跳过与退化端边映射

改动与重跑 `blend/simple`（226 例）结果:

- **曲棱残段匹配** (`crates/ocad-draw/src/blend.rs::find_target_edge`):
  顺序多选回退中前一次 blend 会裁剪后续选棱端点；原直线/圆残段匹配之外，
  新增通用载体残段匹配：对目标边采样投影到源曲线窗口，要求全部样本落在源曲线
  容差内并按目标边长取最大重叠候选。这样椭圆等任意载体在端点被裁剪后仍可被
  定位，且不依赖目标圆弧/椭圆载体的参数基方向。
- **切线链消费跳过** (`crates/ocad-draw/src/blend.rs::blend`): 上一次选择的
  切线链传播可能已把后续选中的棱并入条带；若该棱在初始目标中有效存在、而在
  当前结果中已被消费（`find_target_edge` 无匹配），顺序回退跳过它，匹配参考
  同时选棱的语义。
- **退化端边映射** (`crates/ocad-modeling/src/blend.rs::try_blend_smooth_chain`):
  光滑链边界顶点上属于某支撑面的退化零长边此前被跳过，重建拓扑时缺少顶点映射
  报 `entity has no bound geometry`；现按边所属支撑面侧映射到对应轨线边界顶点，
  使 H3 的第二条椭圆棱链重建成功。
- **参考积分偏差** (`mitcad_overrides.json`): `blend/simple/J6` 记入
  `stock-divergence`：参考粗 eps `sprops` 期望 79953.8，参考默认 `sprops`
  为 77932.8，本实现精确面积 77931.1。
- **修复**: `H3` fail→ok；`J6` fail→stock-divergence。
- **测试**: `ocad-draw --lib blend` 新增
  `revolved_ellipse_three_edge_chain_matches_reference_area`（H3 425726 相对
  1% 容差与 `checkshape`）；draw blend 55→56 passed，`ocad-modeling --lib`
  81 passed。
- **结果**: 上一片 196 ok / 26 failed / 1 skipped / stock_divergence=3 ->
  本轮 **197 ok / 24 failed / 1 skipped** (command=0 data=1 viewer=0;
  corrected profile 下 `stock_divergence=4`: C8、D1、J6、J8)。其余 24 失败
  分类: 布尔/混合结果 `explode` 边序与参考差异导致二次选错边（K4、Q4、Q7、
  X1、Y6）；开放壳/多曲棱网络（P3、P7、I4、R1、V2、V4、V7）；非局部闭曲棱
  圆角拓扑（T8、U2）；旋转曲面奇异极点/复杂轮廓（H8、H9、Q6、X4、Y4）；
  TODO 期望面积为 0 的不完整参考测试（Q3、Q8、U7、W7、Y7）。

## 52. 2026-12-21 第四十八轮: 参考投影法向截面求解与恢复实体端点容差

改动与重跑 `blend/simple`（226 例）结果:

- **参考投影法向截面约束** (`crates/ocad-modeling/src/blend.rs::solve_section_ball`):
  通用滚动球截面求解改为参考 `BlendFunc_ConstRad::ComputeValues` 的形式：两接触点
  都位于过脊线点、以脊线切向为法向的截面平面内，球心由截面内**投影并归一化的
  曲面法向**偏移半径得到，球心差在截面基底两分量上为零；法向关于 UV 的导数按
  投影归一化链式求导，残差的解析雅可比保持 4x4。此前只在球心处施加截面平面
  约束、沿完整三维法向偏移，导致非垂直脊线切向的曲面法向在切向有分量时接触点
  偏离截面平面。
- **恢复实体端点容差** (`try_blend_open_curved_edge` / `edge_convexity`):
  曲线端点与拓扑顶点匹配容差纳入存储的顶点/边容差（`vertex_tolerance`、
  `geometry.tolerance`），不再只看 `10 * match_tol`；`8_J1.draw` 中容差 0.1 的
  恢复边端点因而可通过（V7 由命令报错变为面积差 -1.23%，仍受第三面自由端裁剪
  范围限制）。
- **修复**: `T8` fail→ok：平面-闭合有理 B-spline 管壁闭曲棱圆角按参考截面语义
  构造后面积与参考一致。
- **测试**: `ocad-draw --lib blend` 新增
  `restored_closed_rim_on_pipe_wall_matches_reference_area`（T8 4838.12，1% 容差
  与 `checkshape`）；draw blend 56→57 passed，`ocad-modeling --lib` 81 passed。
- **结果**: 上一片 197 ok / 24 failed / 1 skipped / stock_divergence=4 ->
  本轮 **198 ok / 23 failed / 1 skipped** (command=0 data=1 viewer=0;
  corrected profile 下 `stock_divergence=4`: C8、D1、J6、J8)。其余 23 失败
  分类: 布尔/混合结果 `explode` 边序与参考差异导致二次选错边（K4、Q4、Q7、
  X1、Y6）；开放壳/多曲棱网络（P3、P7、I4、R1、V2、V4、V7）；闭曲棱非局部
  拓扑与交互（U2）；旋转曲面奇异极点/复杂轮廓（H8、H9、Q6、X4、Y4）；
  TODO 期望面积为 0 的不完整参考测试（Q3、Q8、U7、W7、Y7）。

## 53. 2026-12-21 第四十九轮: 开放壳光滑链端点缺口连接边

改动与重跑 `blend/simple`（226 例）结果:

- **端点缺口连接边** (`crates/ocad-modeling/src/blend.rs::try_blend_smooth_chain`):
  开放光滑链边界处，若接触点投影到相邻非链棱被钳制在该棱参数端点且距离超过
  `local_match`（接触落在棱端点之外），此前仍把该棱重建顶点移到接触点，导致
  旧棱曲线终点与拓扑顶点之间留下几何缺口（面积积分丢失缺口区域）。现检测该
  夹持情况并保留原顶点与原棱几何，在该顶点与轨线/端弧接触顶点之间生成共享
  `BoundaryConnector` 连接边：在支撑面环中插到相邻棱与链替换轨线之间，在第三
  面环中按 `connector_prev -> arc -> connector_next` 顺序插入；连接边由两端点
  直线近似。含退化关联棱的顶点跳过此路径，保留既有的退化端边映射（H3 不回退）。
- **修复**: `V7` fail→ok：`8_J1.draw` 开放壳曲棱圆角不再受短/缺侧棱投影夹持影响，
  实体壳面积与参考 1.65112e6 在 1% 容差内一致，`H3` 保持通过。
- **测试**: `ocad-draw --lib blend` 新增
  `restored_open_shell_boundary_connector_matches_reference_area`（V7）；
  draw blend 57→58 passed，`ocad-modeling --lib` 81 passed。
- **结果**: 上一片 198 ok / 23 failed / 1 skipped / stock_divergence=4 ->
  本轮 **199 ok / 22 failed / 1 skipped** (command=0 data=1 viewer=0;
  corrected profile 下 `stock_divergence=4`: C8、D1、J6、J8)。其余 22 失败
  分类: 布尔/混合结果 `explode` 边序与参考差异导致二次选错边（K4、Q4、Q7、
  X1、Y6）；开放壳/多曲棱网络（P3、P7、I4、R1、V2、V4）；闭曲棱非局部拓扑与
  交互（U2）；旋转曲面奇异极点/复杂轮廓（H8、H9、Q6、X4、Y4）；TODO 期望面积
  为 0 的不完整参考测试（Q3、Q8、U7、W7、Y7）。

## 54. 2026-12-21 第五十轮: 奇异极点法向兜底与光滑链中点向外行走

改动与重跑 `blend/simple`（226 例）结果:

- **奇异法向兜底** (`crates/ocad-modeling/src/blend.rs::circle_face_normal`):
  对锥面顶点/球面极点处退化的 du×dv，按解析几何给出极限法向（锥面按
  母线方向与周向切向叉积并按参数域符号定向；球面按径向）；投影法向求解器在
  锥面 v 接近 0 时改用单侧 v 差分法向导数，对应参考 `BlendFunc::ComputeNormal`
  退化法向兜底思路。
- **中点向外行走** (`try_blend_smooth_chain`): 链截面求解改为先从中间样本
  求种子，再向前后两个方向携带 uvs 续解（与 `try_blend_open_curved_edge`
  已有行走方式一致），避免从链端点奇异/退化处直接冷启动；闭合单群末样本
  仍复制首截面参数 1.0。
- **测试**: 新增 `cone_apex_normal_uses_generator_limit` 锁定锥顶极限法向；
  `ocad-modeling --lib` 81→82 passed，`ocad-draw --lib blend` 58 passed。
- **结果**: 上一片 199 ok / 22 failed / 1 skipped / stock_divergence=4 ->
  本轮 **199 ok / 22 failed / 1 skipped** (command=0 data=1 viewer=0;
  corrected profile 下 `stock_divergence=4`: C8、D1、J6、J8)，语料计数无变化、
  无回归；`H8`/`H9` 的建模失败从“退化接触法向”推进到端点截面不收敛（顶点端
  面法向截面在锥顶退化，仍需参考端部/顶点补片处理），其余 22 失败分类同上一片。
## 55. 2026-12-21 第五十一/五十二轮: 参考拓扑块遍历排序

改动与重跑 `blend/simple`（226 例）结果:

- **参考面/边存储序重排** (`crates/ocad-modeling/src/blend.rs::reorder_reference_body`):
  blend 与通用布尔结果按参考连通块构造顺序重排面与全局边存储序。结果面按同曲面
  与边界支持曲线匹配到源面；源面旧棱顺序按 `FaceGeometry::sense` 换成参考
  `explode` 遍历序（`sense=true` 首边保留、其余反向；`sense=false` 保持）；修改面
  以参考输入序中第一条被裁剪旧棱作为起始边，对结果面环做连通块 BFS（新交线邻边
  优先入队，复现参考 wire 存储的非环序列枚举），再以第一被修改面为起点对结果面
  做连通块 BFS；最终按面顺序及各面参考边顺序收集全局边序，同时保留原有环 uses 与
  几何/容差/pcurve。对应参考 `TopOpeBRepBuild_BlockBuilder::MakeBlock` 的连通块
  BFS、`FaceBuilder` 的 WireEdgeSet 块边序、`FillShape`/`SplitShapes` 起始元素
  顺序与 `MakeShells` 面块输出序。
- **原语盒面系与环起点** (`crates/ocad-draw/src/bodies.rs::box_body`): box 六面改为
  参考 `BRepPrimAPI_MakeBox` 探针的 `+axis` 法向与面内坐标轴（min 侧面
  `sense=false`），并按参考边起点旋转面环，使参考遍历序换算一致。
- **布尔结果排序** (`crates/ocad-modeling/src/builder.rs::boolean_with_builder`):
  通用 SplitEngine/Builder 布尔结果套用同一块遍历排序，使 `bfuse`/`bcut` 后
  `explode E` 的索引与参考对齐。
- **修复**: `Q4`、`K4`、`Q7`、`Y6` fail→ok（二次 blend 选到相同圆弧/边；Q4 面积
  192.343、K4 19893.8、Q7 133.982、Y6 6483.21 均在容差内）；`X1` 也选中参考圆弧
  边，但该例参考会沿切向连续直边传播同一半径圆角（生成两个半径 15 圆柱面与曲边
  补片），当前 `try_blend_open_curved_edge` 只处理选中单曲棱，面积仍为 64892.8
  而非 60963.9。
- **测试**: `ocad-draw --lib blend` 新增 `box_sequential_blend_edge_order_matches_reference_area`、
  `restored_sequential_blend_edge_order_matches_reference_area`、
  `fused_cylinder_edge_order_matches_reference_area`（58→61 passed）；
  `ocad-modeling --lib` 82 passed（顺序圆角单测改按几何定位底面圆边以适应参考边序），
  fmt/clippy/layers 通过。
- **结果**: 上一片 199 ok / 22 failed / 1 skipped / stock_divergence=4 ->
  本轮 **203 ok / 18 failed / 1 skipped** (command=0 data=1 viewer=0;
  corrected profile 下 `stock_divergence=4`: C8、D1、J6、J8)，diff 4 个
  fail→ok、无回归。剩余 18 失败分类: 大半径/非局部或切向链传播（X1、U2、Q6、X4、
  Y4）；开放壳/多曲棱网络（P3、P7、I4、R1、V2、V4）；旋转曲面奇异极点与锥顶
  （H8、H9）；TODO 期望面积为 0 的不完整参考测试（Q3、Q8、U7、W7、Y7）。
## 56. 2026-12-21 第五十三轮: 曲棱切向链优先进入光滑链

改动与重跑 `blend/simple`（226 例）结果:

- **切向链前置路由** (`crates/ocad-modeling/src/blend.rs::blend_dispatch`):
  单选中曲棱若 `blend_smooth_chain` 沿端点切向连续条件传播出多段链
  （`chain.len() > 1`），先交给 `try_blend_smooth_chain`，不先落入单棱圆环/
  开弧处理器。参考 `ChFi3d_Builder_1.cxx:940-1150` 的 `FaceTangency` /
  `PerformElement` 切向链扩展会在选中开启圆弧后继续沿两端切向连续直边倒圆；
  X1 因此生成参考的两个半径 15 圆柱面与曲边补片，而非只倒圆选中圆弧一段。
- **修复**: `X1` fail→ok（盒+圆柱 fuse 后半径 10 竖棱圆角，再对顶部圆弧半径 15
  圆角，面积 60963.9 在 1% 容差内且 checkshape 有效）。
- **测试**: `ocad-draw --lib blend` 新增
  `fused_box_cylinder_tangent_chain_blend_matches_reference_area`
  （61→62 passed）；`ocad-modeling --lib` 82 passed；fmt/clippy/layers 通过。
- **结果**: 上一片 203 ok / 18 failed / 1 skipped / stock_divergence=4 ->
  本轮 **204 ok / 17 failed / 1 skipped** (command=0 data=1 viewer=0;
  corrected profile 下 `stock_divergence=4`: C8、D1、J6、J8)，diff 1 个
  fail→ok、无回归。剩余 17 失败: 开放壳多第三面端点/多曲棱网络（V2、V4、R1、
  P3、P7、I4、U2、Q6、X4、Y4、H8、H9）以及 TODO 期望面积为 0 的不完整参考
  测试（Q3、Q8、U7、W7、Y7）。
## 57. 2026-12-21 第五十四轮: 平面样条载体规范、开壳平面圆角与混合凸凹三边角

改动与重跑 `blend/simple`（226 例）结果:

- **平面样条载体规范化** (`crates/ocad-modeling/src/blend.rs`):
  blend/chamfer 预处理新增 `normalized_planar_body`：在 `normalized_trimmed_body` 后，
  对全部棱为 Line/Spline(含 Trimmed)、全部面为 Plane/Spline/Extrusion 的平面
  多面体，用 5 点线性和 5×5 共面采样（容差 `1e-6*scale`）将 Bezier 平面/直线
  载体规范为解析 `Plane`/`Line3`，保留 sense、环、外环标志、shell/solid 与容差，
  丢弃旧参数化 pcurve/window。恢复的 R1 平面开壳因此进入平面圆角引擎。
- **开放壳平面圆角** (`blend_planar`):
  允许 `len_solids()==0 && len_shells()==1`，非选中边界棱允许单面归属，结果只
  构建 shell；单选中棱的自由边界端（两面交汇）按参考
  `ChFi3d_MakeExtremities` 的 free-boundary 分支：在支撑面边界棱上取切向，
  经 Gram 投影到圆柱面 UV，按参考 `ChFi3d_Coefficient`/`ChFi3d_BuildPCurve`
  构造端点切向三次 Bezier pcurve 并采样成样条端边。
- **混合凸凹三边角** (`blend_planar`):
  允许两凹一凸等混合凸凹三条选中棱在顶点交汇：各条带在自身圆角圆柱面上生成
  端点间 UV 曲线端边，角片用 `sampled_coons_patch` 退化四边形 Coons（第四边退化
  为角点）封闭，环方向由曲面法向有向面积对齐。
- **修复**: `R1` fail→ok（`4_L1(hlacg03).draw` 平面开壳三选中棱圆角，面积
  15418.1 在 1% 容差内，checkshape 有效）。
- **测试**: `ocad-draw --lib blend` 新增
  `restored_open_planar_mixed_corner_matches_reference_area`（62→63 passed）；
  `ocad-modeling --lib` 82 passed；clippy/fmt 通过。
- **结果**: 上一片 204 ok / 17 failed / 1 skipped / stock_divergence=4 ->
  本轮 **205 ok / 16 failed / 1 skipped** (command=0 data=1 viewer=0;
  corrected profile 下 `stock_divergence=4`: C8、D1、J6、J8)，diff 1 个
  fail→ok、无回归。剩余 16 失败: 开放壳多第三面端点（V2、V4）；多曲棱/多选
  网络（P3、P7、I4）；非局部/复杂交互（U2、Q6、X4、Y4）；奇异锥顶（H8、H9）；
  TODO 期望面积 0 不完整参考测试（Q3、Q8、U7、W7、Y7）。

## 58. 2026-12-21 第五十五轮: 圆管解析扫掠面与侧向面朝向

改动与重跑 `blend/simple`（226 例）结果:

- **解析圆管子午扫掠** (`crates/ocad-draw/src/pipe.rs::analytic_circular_pipe`,
  `classify_sweep_surface`):
  当脊线为 `Curve3::Circle`、截面为平面、全部截面边为 `Curve3::Line` 且截面顶点
  落在过脊线轴的同一径向半平面时，将每条截面边扫掠的侧面分类为精确解析载体：
  轴向高度恒定生成 `Plane`，径向半径恒定生成 `Cylinder`，轴向与径向均变化生成
  以母线斜率确定轴方向与半角的 `Cone`；接缝边用站点扫角跨 ±π 展开求总扫角，
  按符号取接缝基向量并构造精确 `Circle3` 圆弧，校验首末站端点。
  参考 `BRepFill_Pipe`/`BRepFill_Sweep` 的圆脊直边扫掠结果即解析平面/圆柱/圆锥
  与圆接缝；旧路径对这些输入生成张量积三次样条，导致后续圆角凸凹/面类型判定
  与参考偏差。
- **解析侧面朝向** (`crates/ocad-draw/src/pipe.rs::lateral_face_sense`):
  解析 `Plane`/`Cylinder`/`Cone` 的自然参数法向方向不一致，而侧面的面环固定；
  取侧面中点投影到载体求自然法向，与截面环切向×脊线扫掠切向（按截面外法向与
  扫掠方向点积定向）比较后设置 `add_face` sense。只有解析路径使用新判定，旧
  样条扫掠保持 sense=true，避免 J9 等既有圆管结果回退。
- **修复**: `I4` fail→ok（同一圆脊直截面三棱同时圆角，面积 90939.5 在 1% 容差
  内且 checkshape 有效）；中间实验解析面未定向前 `I2` 曾回退为 93975.5，
  加上朝向判定后 `I2` 保持通过（90904.5）。`I1`-`I9` 全部通过。
- **测试**: `ocad-draw --lib blend` 新增
  `analytic_pipe_multi_edge_blends_match_reference_areas`（I2/I4 面积与
  checkshape），63→64 passed；`pipe::tests` 3 passed；clippy/fmt 通过。
- **结果**: 上一片 205 ok / 16 failed / 1 skipped / stock_divergence=4 ->
  本轮 **206 ok / 15 failed / 1 skipped** (command=0 data=1 viewer=0;
  corrected profile 下 `stock_divergence=4`: C8、D1、J6、J8)，diff 1 个
  fail→ok、无回归。剩余 15 失败: 开放壳多第三面/多曲棱网络（V2、V4、P3、P7）；
  非局部/复杂交互（U2、Q6、X4、Y4）；奇异锥顶（H8、H9）；TODO 期望面积 0
  不完整参考测试（Q3、Q8、U7、W7、Y7）。

## 59. 2026-12-21 第五十六轮: 平面非凸边界直棱圆角布尔刀具体与 X4 参考缺陷归类

改动与重跑 `blend/simple`（226 例）结果:

- **轮廓外溢出直棱圆角布尔刀具体** (`crates/ocad-modeling/src/blend.rs::blend_planar_or_edge_cut`,
  `try_blend_planar_edge_cut`):
  当 `blend_planar` 对单个凸直线棱（两邻接面为平面）失败时，构造由两切点平面侧面、
  两垂直棱端面与半径 r 滚球中心线圆柱面组成的 5 面闭合楔形刀具体（严格沿原棱
  端点长度），调用现有 `boolean_with_builder(BoolOp::Cut)` 从输入实体切除角部材料。
  布尔差集天然按完整周围几何（包括非凸缺口、台阶等）裁剪支撑面并生成精确圆角
  圆柱面；对应参考对溢出轨线按相邻面边界裁剪的思路（对照 SolidCore
  `fillet_overflow` 折痕裁剪语义）。
- **X4 参考缺陷归类** (`crates/ocad-draw/mitcad_overrides.json`):
  探针确认参考对 `CCV_1_h1_gsk.rle` 仅选中右侧顶棱的半径 30 圆角同时把左侧未选
  前脸顶部对称裁到 z20（面积 43339.8，对应 `occ:26740`）；本实现局部有效圆角
  保留左侧凸台（面积 44112.9）。按已有 `stock-divergence` 约定归类，不复制该
  参考缺陷。
- **修复/归类**: `Y4` fail→ok（非凸缺口棱柱顶部前棱半径 25，面积 60393.2 与参考
  一致，checkshape 有效）；`X4` fail→stock-divergence。
- **测试**: `ocad-draw --lib blend` 新增
  `restored_notched_prism_fillet_matches_reference_area`（Y4 面积与 checkshape），
  64→65 passed；`ocad-modeling --lib` 90 passed；clippy/fmt/layers 通过。
- **结果**: 上一片 206 ok / 15 failed / 1 skipped / stock_divergence=4 ->
  本轮 **207 ok / 13 failed / 1 skipped / stock_divergence=5**
  (command=0 data=1 viewer=0; stock_divergence: C8、D1、J6、J8、X4)，diff 1 个
  fail→ok、1 个 fail→stock-divergence、无回归。剩余 13 失败: 开放壳多第三面端点
  （V2、V4）；多曲棱/多选网络（P3、P7）；非局部/复杂交互（U2、Q6）；奇异锥顶
  （H8、H9）；TODO 期望面积 0 不完整参考测试（Q3、Q8、U7、W7、Y7）。

## 60. 2026-12-21 第五十七轮: 多棱网络切向链扩展

改动与重跑 `blend/simple`（226 例）结果:

- **多棱网络切向链传播** (`crates/ocad-modeling/src/blend.rs::try_blend_patch_corner`):
  在构造 edge-face 映射后，对初始选中的每条棱用既有 `blend_smooth_chain`
  沿顶点切向连续条件扩展开放链（闭合链跳过），把链上棱并入 `selected`，再以
  `expanded_edges` 交给 `try_blend_patch_network`。参考 `ChFi3d_Builder_1`
  的 `FaceTangency`/`PerformElement` 在角点网络里沿切向连续棱扩展选中集：
  `P3` 选中的右圆柱顶弧在圆柱缝顶点处与未选中顶弧切向连续（同一圆柱面被缝线
  分为两个面），扩展后端点变成双选中棱的内部顶点，不再触发“轨线与侧棱相交”
  的自由端分支。
- **修复**: `P3` fail→ok（`CFI_h5678fir.rle` 两相交圆柱半径50，选中4棱半径5
  同时圆角，面积 97351.9 在 1% 容差内且 checkshape 有效）。
- **测试**: `ocad-draw --lib blend` 新增
  `restored_multi_edge_curved_network_matches_reference_area`（P3 面积与
  checkshape），65→66 passed；`ocad-modeling --lib` 105 passed；clippy/fmt/layers
  通过。
- **结果**: 上一片 207 ok / 13 failed / 1 skipped / stock_divergence=5 ->
  本轮 **208 ok / 12 failed / 1 skipped** (command=0 data=1 viewer=0;
  stock_divergence=5: C8、D1、J6、J8、X4)，diff 1 个 fail→ok、无回归。
  剩余 12 失败: 开放壳多第三面端点（V2、V4）；多曲棱网络缝边自由端（P7）；
  非局部/复杂交互（U2、Q6）；奇异锥顶（H8、H9）；TODO 期望面积 0 不完整参考
  测试（Q3、Q8、U7、W7、Y7）。

## 61. 2026-12-22 第五十八轮: 周期面缝切向链、光滑接缝拼接与异凸凹曲棱角片

改动与重跑 `blend/simple`（226 例）结果:

- **周期面缝切向链传播** (`crates/ocad-modeling/src/blend.rs::blend_vertex_face_tangency`):
  当顶点处除当前/候选棱外的邻边只属于一个面、且在该周期面环中使用两次时，
  它是光滑构造缝而非折痕，跳过该邻边，不再阻止切向链扩展。P7 中左圆柱与右
  圆柱顶弧分别跨缝顶点扩展到完整切向链（s_5→s_10、s_13→s_15），与参考
  `ChFi3d_Builder_CnCrn` 在切向棱顶点跳过求交直接拼接的语义一致。
- **度2切向顶点光滑拼接** (`try_blend_patch_network`):
  两条选中棱在顶点切向相反、两侧接触轨线端点重合（支持同序或交换面序配对）
  时，用 `patch_across_bezier` 生成跨条带端截线并共享两侧接触顶点，使相邻
  条带直接共边；同时把该顶点处的未选缝边/第三边用 `trimmed_edge_parameter`
  裁到偏移接触点并写入 `trim_entries`，保持原支撑面环闭合。
- **异凸凹曲棱两棱角片** (`try_blend_patch_network`):
  对公共面唯一、两条选中棱一凹一凸的度2顶点：用 `patch_rail_intersection`
  求公共面上两接触轨线交点 V2 及两棱裁剪参数；凹条带在 V1(外侧轨线同参数点)
  ~V2 处按截面裁剪并生成截线边；凸条带公共侧裁到 V2、外侧止于 V3(原顶点外
  轨线接触点)，沿凸条带曲面参数对角线 V2~V3 生成边；在凹条带外侧支撑面上用
  `face_projected_curve` 生成 V1~V3 投影边并插入原面环，同时把第三边裁到 V3；
  三条边界曲线经退化四边形 Coons（第四边退化为 V1 常量样条）构造角片曲面。
  对应参考 `ChFi3d_Builder_C2` 异凹凸退回 `PerformMoreThreeCorner`、
  `ChFi3d_Builder_CnCrn` 的 Hermite/投影边界曲线与 Plate 角片流程；本实现
  以退化 Coons 替代约束板核。
- **修复/验证**: `P7` fail→ok（`I5678.draw` 两相交圆柱半径50，选中
  s_4/s_5/s_13 半径5 同时圆角，结果面积 99978.5 对比参考 99977，checkshape
  有效）。
- **测试**: `ocad-draw --lib blend` 新增
  `restored_mixed_convexity_curved_network_matches_reference_area`（P7 面积与
  checkshape），66→67 passed；`ocad-modeling --lib` 114 passed；
  `cargo test --workspace`、clippy、fmt、layers 通过。
- **结果**: 上一片 208 ok / 12 failed / 1 skipped / stock_divergence=5 ->
  本轮 **209 ok / 11 failed / 1 skipped** (command=0 data=1 viewer=0;
  stock_divergence=5: C8、D1、J6、J8、X4)，diff 1 个 fail→ok、无回归。
  剩余 11 失败: 开放壳多第三面端点（V2、V4）；非局部/复杂交互（U2、Q6）；
  奇异锥顶（H8、H9）；TODO 期望面积 0 不完整参考测试（Q3、Q8、U7、W7、Y7）。

## 62. 2026-12-22 第五十九轮: 开放壳自由端与高价扇面曲棱圆角

改动与重跑 `blend/simple`（226 例）结果:

- **通用开放曲棱端点处理** (`crates/ocad-modeling/src/blend.rs::try_blend_open_curved_general`):
  在既有 `try_blend_open_curved_edge` 后新增通用入口，端点分为 `Plane`（三边
  三面且第三面为平面）、`Free`（开放壳两邻面 + 两条单面自由边界边）与 `Fan`
  （高价顶点沿顶点扇面环从相邻面0绕到相邻面1）。`Free` 端点以轨线与自由边界
  边直接求交裁剪；`Fan` 端点首/末扇边由两侧轨线求交裁剪，中间扇边与条带曲面
  求交得到裁剪点，各中间扇面新建条带面-扇面交线边并插入原面环。条带仍为
  `curved_strip_surface` 有理二次滚动球条带（160 站点），并用 2 参数 Newton
  细化轨线-边交点、3×3 Newton 求曲线-曲面交点、带弦向截面约束的 4×4 Newton
  追踪条带面与扇面的交线；条带面环由 `oriented_face_loop` 统一组装。
- **修复/验证**: `V2` fail→ok（`CFI_5_c12fgh.rle` 选中圆整弧 s_2 半径20，结果
  面积 87729.4 对比参考 87763.8，差值0.039%，checkshape 有效）；`V4` fail→ok
  （`CFI_5_g12fgl.rle` 选中 s_4 半径80，结果面积 5.02505e6 对比参考
  5.05104e6，差值0.515%，checkshape 有效）。参考 DRAW 探针确认 V2 新圆角面为
  5 边环且顶点落在输入棱 s_1/s_3/s_5/s_8/s_11 上，边界与四相邻原面共边。
- **测试**: `ocad-draw --lib blend` 新增
  `restored_open_shell_curved_edges_match_reference_areas`（V2/V4 面积与
  checkshape），67→68 passed；`ocad-modeling --lib` 116 passed；clippy、fmt、
  layers、`cargo test --workspace` 通过。
- **结果**: 上一片 209 ok / 11 failed / 1 skipped / stock_divergence=5 ->
  本轮 **211 ok / 9 failed / 1 skipped** (command=0 data=1 viewer=0;
  stock_divergence=5: C8、D1、J6、J8、X4)，diff 2 个 fail→ok、无回归。
  剩余 9 失败: 非局部/复杂交互（U2、Q6）；奇异锥顶（H8、H9）；TODO 期望面积 0
  不完整参考测试（Q3、Q8、U7、W7、Y7）。

## 63. 2026-12-22 第六十轮: 圆锥母线直线棱奇异锥顶端点圆角

改动与重跑 `blend/simple`（226 例）结果:

- **圆锥母线进入通用滚动球条带** (`crates/ocad-modeling/src/blend.rs::try_blend_open_curved_general`):
  相邻面含 `Surface::Cone` 的直线棱允许进入通用条带路径（其余直线棱仍由既有
  developable 路径处理）；Line+Cone 时条带站点从锥顶后 `0.02` 开始，避开锥顶
  截面方程退化。
- **奇异锥顶平面端点** (`rail_plane_root_unchecked`):
  当平面第三面端点处的轨线-侧棱根求解失败、该侧为圆锥面且端点位于锥顶时，
  直接求轨线与第三面平面的交点（落在圆锥另一条母线上）并标记 singular；保留
  锥顶旧顶点，生成锥顶→轨道根的闭合母线边，插入邻接圆锥面环与第三面环路径
  （闭合边+端弧），同时不裁剪 singular 侧边；`edge_map` 对锥顶退化棱按保留
  顶点重建退化边。
- **修复/验证**: `H8` fail→ok（`revol` 270° 锥台轮廓，选中母线 s_4 半径10，
  轨道点 V1/V2/V3/V4 与参考探针一致，结果面积 555367 对比参考 555352，差值
  0.0027%，checkshape 有效）。参考脚本自身带 `TODO OCC22817 ... faulty_1 to
  faulty_2` 标记；本实现未复刻其非常规面扩展，而是保持有效闭合流形。
- **测试**: `ocad-draw --lib blend` 新增
  `singular_cone_apex_generator_fillet_matches_reference_area`，68→69 passed；
  `ocad-modeling --lib` 117 passed；clippy、fmt、layers、`cargo test --workspace`
  通过。
- **结果**: 上一片 211 ok / 9 failed / 1 skipped / stock_divergence=5 ->
  本轮 **212 ok / 8 failed / 1 skipped** (command=0 data=1 viewer=0;
  stock_divergence=5: C8、D1、J6、J8、X4)，diff 1 个 fail→ok、无回归。
  剩余 8 失败: 非局部/复杂交互（U2、Q6）；奇异锥顶三棱网络（H9）；TODO 期望
  面积 0 不完整参考测试（Q3、Q8、U7、W7、Y7）。

## 64. 2026-12-22 第六十一轮: 奇异锥顶三棱角网络

改动与重跑 `blend/simple`（226 例）结果:

- **通用角点条带的锥顶奇异端点** (`crates/ocad-modeling/src/blend.rs::build_generic_corner_strip`):
  相邻面含 `Surface::Cone` 的直线棱若自由端点在锥顶，条带站点过滤距自由端点
  `0.02` 内的站点并按过滤后的参数重新定位角点起始站点，避免截面方程在锥顶
  退化；直接轨线-侧棱根求解失败且该侧为圆锥面时，调用 `rail_plane_root_unchecked`
  求轨线与第三面平面交点（落在另一条母线方向），由 `GenericCornerStripData`
  以 `free_singular` 标记。
- **三棱角奇异侧的处理** (`try_blend_trihedral_corner`):
  `free_singular` 侧跳过侧棱裁剪并保留锥顶旧顶点，以
  `uniform_interpolating_curve` 生成锥顶→轨道根的闭合边，插入邻接面环；第三
  面环路径插入闭合边与端弧（按相邻侧方向），其余侧棱仍按原三棱角流程裁剪。
  新增 `rail_line_curve_extension_contact`：非平面第三面的直线条带分支中，当
  轨线与侧棱有限段无交时会沿侧棱延长线搜索最近接触点（H9 的内圆柱侧棱需从
  顶点向外延长到圆角接触点）。
- **修复/验证**: `H9` fail→ok（`revol` 270° 锥台轮廓，选中 s_4 母线、s_2 顶圆
  弧与 s_7 径向棱半径10；参考 DRAW 探针确认 11 面/17V/29E，包含锥顶闭合边、
  第三面端弧、圆角条带与角点面；结果面积 531795.5 对比参考 531771，差值
  0.0046%，checkshape 有效）。
- **测试**: `ocad-draw --lib blend` 新增
  `singular_cone_apex_trihedral_corner_matches_reference_area`（H9 面积与
  checkshape），69→70 passed；`ocad-modeling --lib` 118 passed；clippy、fmt、
  layers、`cargo test --workspace` 通过。
- **结果**: 上一片 212 ok / 8 failed / 1 skipped / stock_divergence=5 ->
  本轮 **213 ok / 7 failed / 1 skipped** (command=0 data=1 viewer=0;
  stock_divergence=5: C8、D1、J6、J8、X4)，diff 1 个 fail→ok、无回归。
  剩余 7 失败: 非局部/复杂交互（U2、Q6）；TODO 期望面积 0 不完整参考测试
  （Q3、Q8、U7、W7、Y7）。

## 65. 2026-12-22 第六十二轮: 闭合曲棱越出平面边界的限制段圆角

改动与重跑 `blend/simple`（226 例）结果:

- **限制段截面求解** (`crates/ocad-modeling/src/blend.rs::try_blend_closed_curved_rim_overflow`):
  对闭合曲棱在平面侧接触轨线越出平面面域的情形，按参考的 surface-restriction
  混合语义将截面从曲面-曲面切换为曲面-限制边：在截面平面内求平面边界边交点，
  解与另一支撑面相切且过限制点的半径 `R` 圆弧；扫描限制段/平滑段并按断点
  分割条带，保留 `curved_strip_surface` 有理二次条带面。
- **直接拓扑重建**: 不构造布尔刀具体，直接重建最终实体：以半边平面图遍历
  求原平面面域减去圆角足迹后的补集并与原外边界断点拼接，拆分为多个平面面
  片；壁面以轨线闭环+新接缝曲线重建；其余原面保留并在平面边界断点处分割
  旧边；新增 `RimVertexPool` 统一顶点去重，新增 `overflow_only` 早检入口使
  `try_blend_plane_revolved_rims` 路径上的 Q6 先走越界重建。
- **修复/验证**: `U2` fail→ok（平面+斜挤出壁，结果面积在参考 4328.2 的 1%
  内，checkshape 有效）；`Q6` fail→ok（平面+圆柱壁，结果面积在参考
  1.65391e8 的 1% 内，checkshape 有效）。
- **测试**: `ocad-draw --lib blend` 新增
  `overflowing_closed_rim_fillets_match_reference_areas`（U2/Q6 面积与
  checkshape），70→71 passed；`ocad-modeling --lib` 118 passed；
  `ocad-modeling` 既有孔口过大圆角测试更新为接受越界重建；clippy、fmt、
  layers、`cargo test --workspace` 通过。
- **结果**: 上一片 213 ok / 7 failed / 1 skipped / stock_divergence=5 ->
  本轮 **215 ok / 5 failed / 1 skipped** (command=0 data=1 viewer=0;
  stock_divergence=5: C8、D1、J6、J8、X4)，diff 2 个 fail→ok、无回归。
  剩余 5 失败: TODO 期望面积 0 不完整参考测试（Q3、Q8、U7、W7、Y7）。

## 66. 2026-12-22 第六十三轮: 平面轮廓 `fillet2d`/`chamfer2d` (O-406)

改动与重跑 `fillet2d`（10 例）结果:

- **2D 解析引擎** (`crates/ocad-geomalgo/src/profile_blend.rs`):
  `ProfileEdge2`/`ProfileKind2` 描述平面内定向线段/圆弧；`fillet_profile_2d`
  按公共端点、两切向量与角平分线求圆心，偏移线/偏移圆求交覆盖线段-线段、
  线段-圆弧、圆弧-线段（交换反向复用）与圆弧-圆弧，选支按参考的 `radius ± r`
  条件并对近消尽情形尝试 `radius - 100*Confusion`；`chamfer_profile_2d` 处理
  两线性棱的 `distance1`/`distance2` 接触点。
- **DRAW 命令** (`crates/ocad-draw/src/fillet2d.rs`, `lib.rs`, `registry.rs`):
  注册 `fillet2d result wire (or edge1 edge2) radius` 与
  `chamfer2d result wire (or edge1 edge2) length1 length2`。边对形态更新两条
  邻边并写入结果边；wire 形态按 `trimmed1 + middle + trimmed2` 重组共享顶点
  三边线框。自动求共面平面并建立任意 3D 平面的 2D 正交框架，支持平移/倾斜
  平面内的直线与圆弧；非共面、非解析载体、缺参/缺公共点返回错误。
- **结果**: `cargo xtask draw-corpus run --filter fillet2d --profile corrected`
  **10 ok / 0 failed / 0 skipped**（fillet2d A1–A9 + chamfer2d A1；此前命令
  未注册）。`ocad-geomalgo --lib` 110 passed；`ocad-draw --lib fillet2d`
  6 passed；clippy、fmt、layers、`cargo test --workspace` 通过。
- **限制**: 仅解析直线/圆弧，未接入非解析曲线的数值迭代与自交弧预切分；
  `chamfer2d` 仅支持两直线；未支持闭合整圆或非平面对象。

## 67. 2026-12-22 第六十四轮: 倒角命令 `chamf` 与 `dval` 兼容

改动与重跑 `chamfer`（279 例）结果:

- **`dval` 语义修复** (`crates/ocad-draw/src/commands.rs`): 未定义/未解析变量
  按参考 `Draw::Atof` 返回 0，不再以 `syntax error` 中止脚本；`chamfer/end`
  的 `dval SCALE` 门控恢复正常（此前所有可运行倒角用例在该行失败）。
- **`chamf` 命令** (`crates/ocad-draw/src/chamfer.rs`, `lib.rs`, `registry.rs`):
  支持 `chamf result shape edge dist`（对称）、`edge face dist1 dist2`
  （参考面 `face` 定第一距离）与 `edge face A dist angle`（参考面 + 角度），
  多条边携带独立参数，支持 `explode` 后的边/面子体名称匹配和公共边去重，
  按参考输出帮助/无合适边/计算失败文本。
- **模型层扩展** (`crates/ocad-modeling/src/blend.rs`):
  `ChamferRequest`/`chamfer_edges` 为平面混合传递逐边 `ChamferSpec` 与参考面；
  新增三角棱柱刀具体 `Cut`/`Fuse` 回退，允许在混有非平面面的实体上对平面
  直棱做凸/凹倒角；修正负半角圆锥顶点扇区（A8/A9、D5–E3 等）的半径与正向
  校验。
- **结果**: `cargo xtask draw-corpus run --filter chamfer --profile corrected`
  由 0 ok / 241 failed / 38 skipped 到 **128 ok / 93 failed / 58 skipped**
  （command=40 `countshapes` 序列网格命令缺口，data=18）。
  `ocad-modeling` 新增 `chamfer_edges_tests` 4 passed；`ocad-draw` 新增
  `chamf` 与 `dval` 单测各 1 passed。
- **限制**: 剩余失败集中在开放壳/样条曲线边、复杂柱-面圆弧边和混面实体的
  非平面棱边；序列网格因 `countshapes` 等辅助命令尚缺仍跳过。

## 67. 2026-12-22 第六十五轮: chamfer 序列网格辅助命令补全

改动与重跑 `chamfer`（279 例）结果:

- **`countshapes`** (`crates/ocad-draw/src/commands.rs`): 按参考行格式输出
  各类型计数加 `SHAPE` 总数；`chamf_sequence` 用它 regexp 出 result/Ed 的
  EDGE/FACE 数量再 `explode`。
- **`distmini`** (`crates/ocad-draw/src/extrema.rs`): 两形状最小距离写入
  `<name>_val` 数值变量与解点体 `<name>`；`get_element` 用
  `lindex [dump dd_val] 5` 取距离。空/非法操作数打印
  `problem: no distance is found` 并成功返回——修复了目录遍历碰到数值
  变量时 `get_element` 直接报错返回空串的根因。面内部投影用 UV 奇偶测试。
- **`bounding`** (`crates/ocad-draw/src/bounds.rs`): AABB 与 `-save` 六数值
  变量；`get_element` 的 bbox 包含判定依赖它。
- **props Center of gravity** (`crates/ocad-draw/src/props.rs`):
  `lprops`/`sprops` 补参考的重心块（单棱/单面/顶点三级加权均值），脚本以
  regexp 提取 XYZ 定位元素。
- **whatis 类型行**: 按存储层级输出 `shape SOLID/SHELL/FACE/WIRE/EDGE/VERTEX
  <ORIENTATION>`，`get_element` 的 `string match *EDGE*/*FACE*` 依赖。
- **结果**: `cargo xtask draw-corpus run --filter chamfer --profile corrected`
  由 128 ok / 93 failed / 58 skipped 到 **151 ok / 110 failed / 18 skipped**
  （command=0：40 个序列网格用例全部进入执行，9 个序列用例 fail→ok，无
  ok→fail 回归）。`ocad-draw --lib` 254→255 passed（新增 6 项单测）。
- **限制**: 序列网格剩余失败是顺序倒角在中间几何上的后续边（A6 段 2–5 等）
  与曲面棱边倒角的建模缺口；非命令缺口。

## 68. 2026-12-22 第六十六轮: 顺序/混合倒角建模修复

改动与重跑 `chamfer`（279 例）结果:

- **轮圆棱类拒绝而非报错** (`crates/ocad-modeling/src/blend.rs`):
  `try_blend_revolved_rims` 对含非本类棱的选择改 Ok(None)，交回 dispatch
  链（此前 Err 使混合选择必败）。参考 brepkit `chamfer()` 分层路径纪律。
- **双刀具回退**: 平面倒角先试紧贴棱柱（保住既有通过面），失败回退 apex
  外推棱柱（侧面/端面与体面横截相交，清除顺序通道残余棱的零宽重叠；
  同 brepkit `chamfer_prism` 的 apex 外推），逐切割独立判读。
- **混合弧/直分区**: `chamfer_edges` 弧类先走（specs 一致单次、不一致逐边
  + `find_target_edge` 重匹配），直线类重匹配后一次平面通道；残段匹配器
  从 DRAW 层移植进 ocad-modeling 共用。
- **结果**: `chamfer` 全网格维持 **151 ok / 110 failed / 18 skipped**，与
  基线逐案 0 flipped；`ocad-modeling --lib` 131→132 passed（新增双棱柱与
  混合选择端到端测试）；`blend/simple` 215 ok 无回归。
- **限制**: 墙面-平面直线棱（developable 倒角类）、带相邻残余棱、开放壳/
  样条棱倒角仍是后续片；顺序倒角中间几何上的带相邻棱按参考语义留错。

## 69. 2026-12-22 第六十七轮: 参考面匹配对子形状 id 重映射的免疫

rebase 到 origin/main (`face_body` 重写为顶点/边压缩 + pcurve 重映射的提取)
后 `chamfer` 语料 151 ok 跌至 102 ok (51 例 ok→fail):

- **根因**: `chamfer.rs::find_target_face` 以 `loops == child_loops` 逐 id
  比较环结构定位 `sh_*` 参考面；重写后的子形状环引用压缩边 id，与主形状
  原始 id 永不相等 (恰好紧凑的 box 底面例外)，dist_angle/dist_dist 两族
  参考面形态全部失效 (`No suitable edges to chamfer`)；equal_dist 无参考
  面不受影响，与翻转分布吻合。
- **修复**: 环比较改为几何签名 (每 use: sense + 端点对 + 载体匹配——
  Line 按方向、Circle 按中心/半径/法向、其余按类别)，id 无关。
- **结果**: `chamfer` 全网格 **155 ok / 106 failed / 18 skipped**，与变基
  前基线逐案 diff 仅 4 处且全部 fail→ok (`dist_angle_sequence`/
  `dist_dist_sequence` 的 A4、C2: id 巧合错配的顺序用例现按几何正确解
  析)；新增 `reference_face_resolves_when_extraction_renumbers_edges`
  回归测试 (box 全 6 面逐一解析)。
- **另**: main 的 `offset_history_maps_faces_edges_and_vertices` 断言
  sprops 全串相等；0.350 起 sprops 携带重心，而 history 映射面被 offset
  平移过，重心不同是设计使然。放宽为 Mass 行相等（面积一致性已有独立断
  言）。教训: rebase 后必须全量 ci——第一轮完整 CI 跑在 rebase 前的树
  上，main 新增测试从未在本树执行。

## 70. 2026-12-22 第六十八轮: 开放壳平面-平面倒角 stripe 路径

chamfer 剩余 106 失败分类: 56 开放壳 + 50 实心体 (CCH 圆柱孔件)。调研
brepkit chamfer_builder/trimmer/analytic (stripe/trim-reassembly 架构) 与
OCCT ChFi3d 同族, 新增 `chamfer_stripe.rs`:

- **增量 1**: 壳体直棱/双平面/全直线环 stripe 倒角——接触方向复用
  into-face 语义, 2D 平面分割 (弦切环 + away-from-spine), 重建式重组装
  (chord 边两面共享 + 倒角面 frame = (spine 切向, span)), 校验门与参考
  checkshape 对齐 (使用计数/逐面 face_volume/总体积非零), 超范围 decline
  落回原链。
- **增量 2 已实现后回退**: 共享边传播可产有效壳, 但 B9×2 (参考 TODO 期
  望倒角失败) 因我方成功与 corrected 期望分歧翻转, 待语料期望协调后随下
  一增量回归。
- **结果**: `chamfer` 全网格 **155 ok / 106 failed / 18 skipped**, 与
  0.352 基线逐案 0 flipped; ocad-modeling 137 / ocad-draw 267 passed;
  新增折叠板壳回归测试。

---

## 71. 2026-12-23 圆角/倒角 DRAW 命令 API 与测试套件（O-401/O-402/O-406）

状态: 2026-12-23 第一版 API 冻结，实现可就地空占位；先完成 DRAW 语料准备与测试套件，再逐项补实现。

### 71.1 目标与顺序

- `ocad-draw` 命令面（`blend`、`chamf`、`fillet2d`、`chamfer2d` 及其状态/辅助命令）先定型：类型、参数解析、错误文本与结果写入语义固定，未实现部分返回类型化占位错误，不静默返回原体。
- 内核入口继续使用 `ocad-modeling` 的 `fillet`、`chamfer`、`chamfer_edges`、`ChamferSpec`、`ChamferRequest`；`ocad-draw` 只做参数/状态解析与子形状匹配。
- 测试先行：先有 DRAW 语料钉子与原生网格（闭式体积/面积/长度、解析面保持、错误路径），后续实现替换占位时不得改变既有断言。

### 71.2 `ocad-draw::blend` API（圆角）

| API | 签名/字段 | 说明 |
|---|---|---|
| `FilletShape` | `enum { Rational, QuasiAngular, Polynomial }`，`parse(token)`, `label()` | `blend` 末尾 `R/Q/P` 表示；解析器对未知 token 取 `Rational`（参考行为） |
| `BlendContinuity` | `enum { C0, C1, C2 }`，`parse(token)`, `label()` | `continuityblend` 的第二字符判定；默认 `C1` |
| `BlendState` | `tolerance_angular/3d/2d()`, `fleche()`, `shape()`, `continuity()`, `application_angle()`, `set_shape`, `with_shape`, `configure_tolblend(ta,t3d,t2d,fl)`, `configure_continuity(token, angle)`, `describe_tolblend()`, `describe_continuity()` | `tolblend`/`continuityblend` 文件静态参数；默认 `1e-2, 1e-4, 1e-5, 1e-3`、`C1`、`1e-2`；挂在 `Session::blend` |
| `FilletSelection` | `{ radius: f64, edge: Option<Body> }` | 一条 `blend` 选择：半径 + 解析到的边子体（名称无效为 `None`） |
| `execute_blend` | `(target, &[FilletSelection], &BlendState) -> Result<Body, String>` | 统一执行入口：等半径且全部解析成功走 `ocad_modeling::fillet`；否则逐条走 `make_fillet` 局部回退；`state` 的 shape/continuity/tolerance 暂为占位（内核当前消费常半径 C1 rational） |
| `blend` 命令 | `blend result shape rad1 edge1 ... [R/Q/P]` | 解析末尾形状选项、构造 `FilletSelection` 列表并调用 `execute_blend` |
| `tolblend` | `tolblend [ta t3d t2d fl]` | 无参打印状态；4 参设置；其他 arity 返回空错误（参考 `return 1`） |
| `continuityblend` | `continuityblend C0/C1/C2 [tangle]` | 无参打印；1/2 参设置（角度取绝对值）；多于 2 参报错 |
| `bfuseblend` / `bcutblend` | `result shape1 shape2 radius [-d]` | 已注册命令面；当前 `boolean_blend` API 占位返回 `"boolean blend is not implemented"` |
| `mkevol` / `updatevol` / `buildevol` | 参考 evolutive fillet 命令参数 | 已注册；O-403 变半径占位返回 `"<cmd> is not implemented"` |

### 71.3 `ocad-draw::chamfer` API（倒角）

| API | 签名/字段 | 说明 |
|---|---|---|
| `ChamferSpec` / `ChamferRequest` | 重导出 `ocad_modeling` 的类型 | `Symmetric` / `TwoDistances` / `DistanceAngle` 与参考面字段 |
| `find_target_face` | `(body, face_shape) -> Option<FaceId>` | 按环几何签名匹配子形状参考面（与边 id 重映射无关） |
| `parse_chamfer_requests` | `(session: &mut Session, target: &Body, tail: &[String]) -> Result<Vec<ChamferRequest>, String>` | 解析 `chamf` 选择尾（边/参考面/双距离/距离-角度），保留参考错误文本与重复边去重 |
| `execute_chamfer` | `(target, &[ChamferRequest], &Tolerances) -> Result<Body, String>` | 调用 `ocad_modeling::chamfer_edges`，失败统一为 `"compute of chamfer failed"` |
| `chamf` 命令 | `chamf result shape edge dist ...` | 空参返回帮助文本；`parse_chamfer_requests` + `execute_chamfer` 后写结果 |

`fillet2d` / `chamfer2d`（O-406）继续作为公开命令入口，内部调用 `ocad_geomalgo::fillet_profile_2d`/`chamfer_profile_2d` 的现有实现，并纳入测试网格。

### 71.4 测试套件与 DRAW 语料准备

- **命令/API 单测**：
  - `cargo test -p ocad-draw --lib blend`（含新增 `blend_state_api_and_parameter_commands`、`blend_command_api_fillets_a_box_and_keeps_stubs_typed`）
  - `cargo test -p ocad-draw --lib chamfer`（含新增 `chamfer_parse_and_execute_api_contract`）
  - `cargo test -p ocad-draw --lib fillet2d`
- **原生网格**：
  - `cargo run -q -p ocad-draw -- fillet [--filter NAME]`（`suite_blend.rs`：盒子单边圆角闭式体积、顺序圆角参考面积、2D 圆角线长、状态/占位错误）
  - `cargo run -q -p ocad-draw -- chamfer [--filter NAME]`（对称/双距离/距离-角度倒角闭式体积、2D 倒角线长、帮助与错误路径）
  - 两者也由 `cargo test -p ocad-draw --lib fillet_and_chamfer_suites_are_green` 运行。
- **DRAW 语料钉子**：`cargo test -p ocad-draw --test corpus_case fillet_and_chamfer_slice_cases_run_clean` 固定 `blend/simple/{A1,A3}`、`chamfer/equal_dist/../data/simple/{A3,F3}`、`fillet2d/{fillet2d,chamfer2d}/A1`；其余组用 `cargo xtask draw-corpus run --filter <group>/<grid>` 扫。
- **语料准备状态**：`tolblend`/`continuityblend`/`bfuseblend`/`bcutblend`/`mkevol`/`updatevol`/`buildevol` 已注册命令面（前两者可用，后五者为类型化占位）；`blend/simple` 与 `chamf` 的已有通过集不回归；`blend/tolblend_simple` 等网格可在 `tolblend` 状态落地后继续扫。

### 71.5 已知缺口（后续实现，不改 API）

1. `bfuseblend`/`bcutblend` 的布尔+截面边圆角算法（需布尔结果、截面边提取与逐实体圆角回退）。
2. `mkevol`/`updatevol`/`buildevol` 变半径圆角（O-403）。
3. `BlendState` 的 shape/continuity/tolerance 尚未传入 `ocad-modeling`（当前内核只有常半径 C1 rational 路径）；状态 API 与单测已冻结。
4. `blend/tolblend_simple`、`blend/complex` 等剩余网格的驱动差异与建模缺口。
