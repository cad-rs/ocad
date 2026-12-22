# ADR 0021: 空间修订快路径、射线查询缓冲复用与显隐更新基准

- 日期: 2026-12-22
- 状态: 已采纳并实现
- 相关需求: L-05, WP0.12, 大型装配交互
- 相关代码: `crates/ocad-assembly/src/{assembly.rs, spatial.rs}`, `crates/ocad-assembly/tests/spatial.rs`, `xtask/src/assembly_bench.rs`

## 问题

1. `SpatialIndex::update` 对未修改的装配仍需遍历/收集整棵树确认 `UpToDate`，百万级实例时
   每次无意义调用都要付出 O(n) 成本.
2. `SpatialIndex` 已有 `query_bounds_into`/`query_frustum_into`，但 `query_ray` 每次分配新
   `Vec`，高频拾取/查询无法复用缓冲.
3. `assembly-bench` 没有显隐切换更新的耗时列/gate，无法验证 ADR 0016 的 `Refitted` 快路径.

## 调研 (规则 6, 只读)

完整表格见 `docs/competitor-survey.md` §31:

- popkern `popkern-assembly/src/parts_cache.rs:11-26, 63-115`: 按定义签名比较决定缓存是否
  可用;
- Workpiece `cad-ui/src/picking.rs:449-467, 534-600`: 采样缓存按 `World::stamp` 复用;
- cadrs `cadrs_app/src/part_batches.rs:1028-1040`: `marks` 只在相关集合改变时重比批次;
- brepkit `crates/math/src/bvh.rs:12-180`: `query_ray_into` 复用调用方缓冲;
- 本仓既有 `query_bounds_into`/`query_frustum_into` 与 ADR 0016 的 `Refitted` 更新路径.

## 决定

1. `Assembly` 增加 `spatial_revision: u64`/`spatial_revision()`，在结构、变换、可见性、
   part bounds 编辑成功后递增（`place_inner`, `set_part_bounds`, `set_instance_transform`,
   `set_instance_visible`, `remove_instance`, `move_instance`, `compact`, `remove_definition`）；
   元数据与 body-only 编辑不递增.
2. `SpatialIndex` 保存 `revision`；`build` 记录装配修订号，`update` 修订号相同直接返回
   `UpToDate`；否则执行既有收集/比较/刷新并在成功返回前更新修订号.
3. `SpatialIndex` 新增 `query_ray_into(origin, direction, out)`；清空缓冲后遍历可见候选
   填充并按 `(t_enter, index)` 排序，`query_ray` 委托它.
4. `xtask assembly-bench` 隐藏首个根 occurrence 后测 `Refitted` 更新，断言 `visible_len < len`，
   输出 `visibility_update_s` 列，新增 `--max-visibility-ms` gate.

## 与参考的分歧

- popkern 用内容签名哈希、Workpiece 用 world stamp；本仓用显式单调修订号，由所有空间编辑点
  维护，不哈希几何/参数。
- 不实现跨装配全局唯一修订 id；索引仍要求对应同一编辑后的装配（既有契约）.
- 只优化未变 update；有空间编辑时仍走 O(n) collect/refresh，不实现增量节点更新.

## 后续

- 为高频局部编辑（变换/显隐）提供增量路径或变更日志，减少 O(n) 刷新.
- 将 `_into` 缓冲模式扩展到需要内部候选缓冲的拾取/聚合查询.
- 运行 release 的 `assembly-bench` 记录显隐更新与未变更新实际耗时，更新 §128/§142 实测表.

## 后续更新

- 有编辑的增量刷新（编辑日志 + 反向映射 + dirty ancestors）已于 ADR 0023 实现.
