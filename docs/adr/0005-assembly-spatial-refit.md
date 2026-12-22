# ADR 0005: 装配空间索引更新与重拟合 (SpatialIndex::update)

- 日期: 2026-12-21
- 状态: 已采纳并实现 (ocad-assembly 空间索引续片)
- 相关需求: L-05, L-02, 5.3 确定性
- 相关代码: `crates/ocad-assembly/src/spatial.rs`, `crates/ocad-assembly/tests/spatial.rs`

## 问题

`ocad-assembly` 允许 `set_instance_transform` 修改出现变换、`set_part_bounds` 修改
part 局部包围盒; 之后 `SpatialIndex` 必须能同步. 对整个 BVH 每次 re-sort 重建代价高,
而只改变换/局部盒时条目数、顺序、路径与定义不变, 可以只更新 world AABB 并重拟合节点盒.
另一方面, 会话将来可能增删实例或改变有包围盒 part 的集合, 此时必须重建以保证查询正确.

## 调研 (规则 6, 只读)

完整表格见 `docs/competitor-survey.md` §13:

- **popkern** (`temp/face-window-survey/repos/popkern/crates/popkern-assembly/src/mesh_bvh.rs:188-255`):
  `WorldMesh::new(local, world)` 克隆局部树节点, 变换图元后逆序遍历节点, 叶节点重算
  图元盒、内部节点取子盒并集; 依赖“父在前、子索引大于父索引”的扁平节点布局, 避免
  每次移动都重建树.
- **cadrs / Workpiece / brepkit** (`native/bvh.rs`, `lib/render/src/bvh.rs`,
  `crates/math/src/bvh.rs`): 静态建树与查询, 没有增量更新入口.
- **OCCT** (`~/works/OCCT/src/FoundationClasses/TKMath/BVH`, 只读): 通用 BVH 包;
  未逐项核对 refit 契约.

## 决定

1. 增加 `SpatialIndex::update(&mut self, assembly: &Assembly) -> Result<IndexUpdate, AssemblyError>`,
   `IndexUpdate::{UpToDate, Refitted, Rebuilt}` 并导出.
2. 抽出 `collect_entries(assembly)` 与 `build_tree(entries)`; `update` 重新收集当前索引
   条目, 比较条目数、`path_ids` 全等以及每条 `definition`/`path_start`/`path_len`:
   - 相同且所有 world bounds 相等 -> `UpToDate`;
   - 相同但有 bounds 变化 -> 只替换 `entries` 的 bounds, 调用 `refit_nodes` 逆序重算
     节点盒, 返回 `Refitted` (不重新排序/建树);
   - 不同 -> 用新条目重建 `order`/`nodes`, 替换 arena, 返回 `Rebuilt`.
3. `refit_nodes` 依赖建树时父节点先占位编号、子索引始终大于父索引的布局: 逆序扫描,
   叶节点从其 `order` 区间条目求并, 内部节点取左右子盒并集; 缺失索引安全跳过, 无 panic.
4. 相等比较使用 `Bounds` 位值 `==` (不做容差近似), 保持确定性.

## 与参考的分歧

- popkern 重拟合单个局部网格的世界副本; 本仓在装配级 AABB 树上区分结构未变/变化,
  结构变化回退完整重建.
- 未实现删除/重排编辑 API; 后续若加入稳定 ID/删除语义, `update` 的结构变化分支已覆盖.

## 后续

- 位移过大导致 BVH 质量下降时, 可按查询访问统计/包围盒膨胀率触发 rebuild.
- 复用临时 entries 缓冲以减少大装配 refit 的分配开销.
