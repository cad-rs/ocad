# ADR 0023: 空间索引编辑后的增量刷新

- 日期: 2026-12-22
- 状态: 已采纳并实现
- 相关需求: L-05, 大型装配交互
- 相关代码: `crates/ocad-assembly/src/{assembly.rs, spatial.rs}`, `xtask/src/assembly_bench.rs`

## 问题

ADR 0021 的 `spatial_revision` 只优化未修改装配的 `update` 快路径；发生变换、显隐或
part bounds 编辑时仍全量 `collect_entries` 并刷新整棵树 O(n)。百万级装配频繁局部编辑
需要只更新受影响条目和其祖先节点，同时正确处理共享子装配与结构变化。

## 调研 (规则 6, 只读)

完整表格见 `docs/competitor-survey.md` §33；既有 §13/§26/§31/ADR 0005/0016/0021：

- popkern `popkern-assembly/src/mesh_bvh.rs:188-255`：扁平节点父先子后布局、逆序重算
  节点盒，但每次变换重拟合所有节点；
- cadrs `assembly/structure.rs:310-335, 615-655` + `part_batches.rs:1028-1040`：
  显隐过滤与批次 marks 局部重算；
- Workpiece `cad-ui/src/picking.rs:449-467, 534-600`：`World::stamp` 缓存；
- brepkit `math/src/bvh.rs:12-180`：静态 BVH；
- 参考项目均无“装配级编辑日志 + 反向路径映射”的增量实现；本仓组合扁平 BVH 布局、
  单调修订号与反向映射设计。

## 决定

1. **Assembly 编辑日志**：
   - `SpatialEdit { Instance(InstanceId), DefinitionBounds(DefinitionId), Structural }`；
     `spatial_log: VecDeque<SpatialEdit>` 上限 4096，`touch_spatial(edit)` 递增修订并
     环形保留；所有空间编辑点写对应日志（变换/显隐 `Instance`；part bounds 旧 Some ->
     `DefinitionBounds`，旧 None -> `Structural`；结构增删/移动/compact/删定义 ->
     `Structural`）；元数据/body-only 编辑不写日志。
2. **索引额外结构**：
   - `Node.parent`（根 `u32::MAX`）与 `Node.visible_bounds: Option<Bounds>`；
   - `entry_leaves: Vec<u32>` 记录 entry 所在叶节点；
   - `ReverseIndexes`：`instance_entries: Vec<(InstanceId,u32)>`（entry path 中每个
     occurrence -> entry，按 id 排序二分）与 `definition_entries: Vec<(DefinitionId,u32)>`。
3. **update 路径**：
   - 修订相同 -> `UpToDate`；
   - 否则计算日志区间 `base = revision - log.len()`、`skip = self.revision - base`；
     若 `self.revision` 在窗口内且无 `Structural` 则走 `update_incremental`，否则回退
     `update_full`（原 collect 比较/refit/rebuild）；
   - `update_incremental`：对每条日志用二分取受影响 entries 去重；`evaluate_entry(path)`
     重新计算世界变换/可见性/世界 bounds；无变化则推进 revision 返回 `UpToDate`；有变化
     自 `entry_leaves` 沿 parent 收集 dirty nodes（BTreeSet），按节点索引逆序调用
     `refresh_node` 刷新 bounds/visible_count/visible_bounds；更新根 visible_bounds 返回
     `Refitted`；路径解析失败则回退全量。
   - `refresh_node`/`refresh_nodes` 统一维护三字段；叶按可见 entries 求 visible_bounds，
     内部取左右并集。

## 与参考的分歧

- 参考实现要么全节点 refit（popkern），要么静态（brepkit/cadrs）；本仓以编辑日志 +
  反向映射实现 affected-only 更新，无结构编辑时共享子装配多路径也能全部命中。
- 结构编辑仍全量 rebuild（动态 BVH 复杂度未引入）；日志过期回退全量保证多索引/延迟
  更新正确性。

## 验证

- `ocad-assembly` 全部测试（assembly 14 / editing 8 / spatial 15 / visibility 7 /
  usage 4）通过；新增 `incremental_refit_tracks_subassembly_visibility_and_visible_bounds`
  覆盖共享子装配显隐/定义 bounds 编辑与 `visible_bounds` 一致；clippy 三 crate 通过。
- `cargo xtask assembly-bench --instances 1000000 --prototypes 100 --fanout 10 --depth 2
  --queries 1000`: expanded 1M, visibility_update 0.00007 s, index build 0.382 s,
  peak RSS 257 MB。

## 后续

- 结构增删可引入局部动态 BVH（当前 O(n) rebuild 仍正确）；
- 深层级超大装配可按需把反向映射换成压缩 CSR；日志窗口大小可配置。
