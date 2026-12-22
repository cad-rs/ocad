# ADR 0007: B-rep 自动包围盒 (BodyBounds) 与 part 自动 bounds

- 日期: 2026-12-21
- 状态: 已采纳并实现
- 相关需求: E-05 (基础保守版本), L-04 L-05, 4.6
- 相关代码: `crates/ocad-topoalgo/src/bounds.rs`, `crates/ocad-assembly/src/assembly.rs`

## 问题

此前 `ocad-assembly` 的 part 局部 bounds 只能由调用方手工设置 (STEP 适配器用记录级
bounds), 建模/低层构造得到的 `Body` 放进 part 后 `world_bounds` 与 `SpatialIndex`
会跳过它, 无法自动获得包围盒.

## 调研 (规则 6, 只读)

完整表格见 `docs/competitor-survey.md` §15:

- brepkit `measure/bounding_box.rs:1-260`: 顶点为基, 面按类型扩展, `hold_nurbs_faces`
  正权控制点凸包, transformed 精确求交/控制盒;
- SolidCore `query/brep.rs:199-285` + `query/edge.rs:203-360`: 顶点 + 边曲线盒 + 面
  surface 盒, 可选 approx/容差扩张/locked 缓存;
- cadrs `native/kernel.rs:1199-1310, 3831-3870`: `extent_along` 解析曲线驻点 +
  NURBS Newton, 面内部极值, AABB 缓存;
- OCCT `BRepBndLib.cxx`: `Add`/`AddOptimal`/`AddClose`, 面/边/顶点全覆盖, 平面走边,
  其他面交给 BndLib_AddSurface/Add3dCurve, 可选三角化/容差.

## 决定

1. 在拓扑算法层新增 `ocad_topoalgo::bounds::{BodyBounds, body_bounds}` (不修改
   `ocad-brep`, 无新几何).
2. 保守盒来源:
   - 顶点全集;
   - 边 (非退化): 线端点; 圆/椭圆解析全盒; 抛物线/双曲线端点 + 各坐标驻点; 样条正权
     控制点 hull; Trimmed 递归 basis; Offset 基盒扩 `|d|`; 范围非有限/负权/超深返回
     `None`;
   - 面: 平面/柱/锥/拉伸共用边界边盒 (对 v 线性, 极值在边界); 球/环解析全盒; 样条正权
     控制点 hull; 旋转面用边界盒绕轴旋转的保守展开并合并有界 basis 域旋转盒; 偏移面
     用边盒扩 `|d|` 作为 basis 代理递归求界再扩 `|d|`; 无边界边且需要边界的面返回
     `None`.
3. 不使用采样近似冒充保守界; 不默认按 tolerance 扩张; 允许返回 `None` 而不是错误盒.
4. `Assembly::set_part_bounds_from_bodies(definition)` 对所有已加载 bodies 求并集后
   写入 part bounds; 无体/无界返回 `BoundsUnavailable(definition)`, 子装配返回 `NotPart`.

## 与参考的分歧

- 不采用 brepkit/OCCT 的曲面采样扩展, 也不做 cadrs 的 UV 分类器内点极值求解;
  以解析/控制点/边界旋转的保守界换取不依赖 trim 分类器与不含采样风险.
- 不做 E-05 紧致盒/cache, 也不做 SolidCore 的 approx 降级 (该层后续再补).

## 后续

- 紧致包围盒/E-05 与缓存; 按 tolerance 扩张选项; 若遇到无边界边且非有界载体的
  面, 可接入面域分类后取 surface UV 盒.

## 后续更新

- E-05 紧致盒与 part tight bounds 缓存已于 ADR 0025 实现; 保守 `body_bounds` 仍为默认空间索引路径.
