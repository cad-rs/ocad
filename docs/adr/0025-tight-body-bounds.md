# ADR 0025: E-05 紧致包围盒与 part 紧致 bounds 缓存

- 日期: 2026-12-22
- 状态: 已采纳并实现
- 相关需求: E-05, L-04, L-05
- 相关代码: `crates/ocad-topoalgo/src/{bounds.rs, lib.rs}`, `crates/ocad-assembly/src/assembly.rs`

## 问题

ADR 0007 的 `body_bounds` 为保守界：圆弧/椭圆按整圆展开、样条用控制点凸包、面窗口不参与求界；
E-05 要求二次曲线曲面解析解、其余数值优化的紧致盒，并需要缓存避免重复计算。

## 调研 (规则 6, 只读)

完整表格见 `docs/competitor-survey.md` §35；ADR 0007/§126：

- OCCT `GeomBndLib_Circle.cxx`/`GeomBndLib_Ellipse.cxx`：弧段端点 + 每坐标驻点角度；
  `GeomBndLib_BSplineCurve.cxx`/`GeomBndLib_SplineHelpers.pxx:404-500`：
  `CurveBoxOptimal` 采样+数值坐标优化；`BndLib_Add3dCurve/UAddSurface`/`BRepBndLib`
  `AddOptimal` 按面 UV 域求最优盒；
- cadrs `native/kernel.rs:1199-1310, 3831-3870`：解析驻点 + NURBS Newton + AABB 缓存；
- SolidCore `query/{brep.rs:199-285, edge.rs:203-360}`：可选 approx/locked cache；
- brepkit `measure/bounding_box.rs:1-260`：按曲面类型分支/正权控制点/变换盒。

## 决定

1. **API 分离**：既有 `body_bounds` 保守契约/算法不变；新增
   `ocad_topoalgo::body_bounds_tight(body) -> Option<BodyBounds>` 并导出。
2. **紧致曲线**：`include_curve_tight`：
   - Line 端点；Circle/Ellipse 用 `include_param_circle`：端点 + 每轴 `A cos t + B sin t`
     的振幅/相位极值在参数区间（或长度 >= 2π 周期覆盖）内纳入；
   - Parabola/Hyperbola 保留解析驻点；Trimmed 递归 basis；Offset 基盒扩 `|d|`；
   - Spline 用 `include_spline_tight`：按唯一内部结切分，每跨度 `clamp(4*degree,8,32)`
     采样，端点/采样点纳入，每轴相邻一阶导变号二分 64 轮求根取极值。
3. **紧致曲面**：
   - 无窗口：Plane/Cylinder/Cone/Extrusion 用紧致边界边盒；Sphere/Torus 解析全盒；
     Spline 走数值；Revolution 旋转紧致 basis/边界盒；Offset 扩后递归；
   - `FaceGeometry.window` 有限时：Plane 四角；Cylinder 圆环弧 + v 分量区间；Cone 边界弧 +
     四角；Sphere 两族边界圆 + ±轴临界驻点在 UV 窗口内检查；Extrusion 紧致 basis (u 窗) +
     v 分量；Torus/Spline/Revolution/Offset 用 `include_surface_numerical`；
   - `include_surface_numerical`: 11×11 确定性 UV 网格，按轴取极值单元后在该单元邻域做
     24 轮收缩步长坐标模式搜索，累加采样点与精化点（注明为紧致近似而非严格保守界）。
4. **缓存**：`PartData.tight_bounds: Option<Bounds>`；新增
   `Assembly::set_part_tight_bounds_from_bodies(def) -> Result<Bounds, AssemblyError>` 与
   `part_tight_bounds(def)`；`set_part_bodies`/`clear_part_bodies` 清缓存；无 body/无界
   返回 `BoundsUnavailable`，子装配 `NotPart`；既有 `set_part_bounds_from_bodies` 仍用
   保守 `body_bounds`。

## 与参考的分歧

- 不使用采样作为保守界；保守与紧致 API 明确分开（参考实现也区分 `Add`/`AddOptimal`）。
- 不移植 OCCT 的 PSO/Brent 优化框架，使用确定性采样 + 坐标模式搜索；
- 缓存挂在装配 part 槽位，不改 `Body` 值类型（保持 `Clone`/Send/Sync 与构建器可变性）。

## 验证

- `ocad-topoalgo::bounds::tests` 8 通过：原 4 + 新增紧致 primitive/圆弧参数区间/球柱窗口解析/
  spline 坐标极值（Bezier 控制点凸包 y=2 -> 实际 y_max≈1）；
- `ocad-assembly::tests::spatial::part_tight_bounds_are_cached_and_cleared_with_bodies`
  验证无体错误、缓存与 body 清空失效；assembly 全量测试通过；clippy 三 crate 通过。

## 后续

- 接入面域分类器/pcurve UV 范围，让无 `window` 的部分面也可用紧致求界；
- 数值网格/迭代次数可自适应或改用区间算术保证保守紧致盒；缓存可扩展到独立 `Body` 查询。
