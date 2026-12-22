# ADR 0004: 装配实例支持正均匀相似变换 (Similarity3)

- 日期: 2026-12-21
- 状态: 已采纳并实现
- 相关需求: F-01 (STEP 装配读入), L-01 L-02 (实例只存变换/层级变换), O-701 等比缩放 P0; 替代 ADR 0001 中 `Rigid3` only 的限制与 ADR 0003 的 scale 拒绝
- 相关代码: `crates/ocad-math/src/transform.rs`, `crates/ocad-assembly/src/{assembly,bounds,spatial}.rs`, `crates/ocad-step/src/{assembly,geom,brep,assembly_build}.rs`

## 问题

STEP 产品结构的 `CARTESIAN_TRANSFORMATION_OPERATOR_3D` 可带正均匀 scale, `ocad-step`
的 `parse_similarity_operator` 也已解析出 `Similarity3`; 但此前 `ocad-assembly` 只保存
`Rigid3`, 适配层遇到 `scale != 1` 只能拒绝, 造成合法 STEP 缩放装配无法进入装配模型,
也让包围盒/空间索引的缩放语义缺失.

## 调研 (规则 6, 只读)

完整表格见 `docs/competitor-survey.md` §12. 关键参考:

- **SolidCore** (`temp/face-window-survey/repos/solidcore/crates/solidcore-kernel/src/geom/step_matrix.rs:114-143`):
  `operator_matrix` 将 `scale/scale2/scale3` 乘入三轴列, 拒绝非有限/零比例; 用矩阵组合
  并作用到 body 与世界包围盒;
- **brepkit** (`temp/face-window-survey/repos/brepkit/crates/io/src/step/assembly.rs:544-620, 650-664`):
  STEP 变换算子的 `factor` 进入 frame 线性部分, 单位换算只作用于 origin;
- **popkern** (`temp/face-window-survey/repos/popkern/crates/popkern-assembly/src/placement.rs:1-120`):
  装配放置拒绝 scale/shear/mirror, 将缩放视为定义级操作;
- **本仓既有**: `ocad-step/src/assembly.rs:2378-2425` 的 `parse_similarity_operator` 已允许
  正均匀 scale; `ocad-step/src/brep.rs:4627-4650` 的 `replica_body` 用
  `ocad_build::scaled_body` 对体应用缩放; `ocad-build/src/scale.rs` 支持正均匀缩放.

## 决定

1. **共享类型**: 在 `ocad-math` 定义 `Similarity3 { rotation, scale, translation }`,
   提供 `identity`, `new(rotation, translation, scale)`, `apply_point`, `apply_vector`
   (含缩放), `apply_direction` (只旋转), `rigid_part`, `is_rigid`, `compose`,
   `inverse`; 删除 `ocad-step` 中的本地重复定义并 `pub use ocad_math::Similarity3`.
2. **装配模型**: `Instance` 的局部变换、世界变换查询、`PlacedInstance`/`PlacedPart`、
   `set_instance_transform`、`Bounds::transformed` 与 `SpatialIndex` 世界范围全部改用
   `Similarity3`. 组合顺序保持 `world = world.compose(local)` (`self ∘ inner`).
   `Bounds::transformed` 对 8 个角点调用 `apply_point`, 先缩放再旋转平移.
3. **STEP 适配**: 移除 `scale != 1` 拒绝; `build_step_assembly` 直接把
   `occurrence_transform` 的 `Similarity3` 存入 `Assembly`. 正均匀缩放出现现在保留
   世界变换与包围盒.
4. **校验边界**: 非正/非有限/非均匀缩放仍由上游 STEP 算子解析拒绝; `Similarity3`
   与 `Rigid3` 一样依赖调用方遵守正均匀 scale/正交旋转合同 (后续可在导入边界加类型化
   校验). 非均匀缩放 (O-701 P2) 暂不引入仿射类型.
5. **几何应用**: `ocad-assembly` 不直接变换 body; 需要实例几何时调用方用
   `ocad_build::scaled_body` + 刚体变换 (与 `ocad-step::replica_body` 同形).

## 与参考的分歧

- SolidCore 使用 4×4 矩阵并允许各轴独立缩放; 本仓当前只要求等比缩放 P0, 采用显式
  `Similarity3` 保持字段语义、确定性和与 `Rigid3` 的清晰区分; 后续非均匀缩放再引入
  仿射类型.
- popkern/cadrs 把装配放置限制为刚体; 本仓因 STEP 读写与 O-701 需要等比缩放,
  在装配内核层直接支持正均匀相似变换.

## 后续

- 非均匀缩放/镜像的类型与 STEP 适配 (参考 SolidCore `operator_matrix` 的 scale2/scale3).
- 直接 API 的 scale 合法性校验与结构化错误.
- 细分/原型缓存接入时把实例 scale 纳入原型缓存键或在应用边界处理.
