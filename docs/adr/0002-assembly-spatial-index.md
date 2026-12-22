# ADR 0002: 装配空间索引 (扁平 BVH, 盒/视锥/射线宽相查询)

- 日期: 2026-12-21
- 状态: 已采纳并实现 (ocad-assembly 第二片)
- 相关需求: L-05, L-03, 5.1/5.2 大型装配体
- 相关代码: `crates/ocad-assembly/src/spatial.rs`, `crates/ocad-assembly/src/bounds.rs`

## 问题

`Assembly` 已有定义树和每个 part 的局部包围盒 (L-04 的槽位). 需要在其上提供装配级包围盒层次结构 (L-05), 支持:

1. 盒查询作为视锥裁剪的宽相;
2. 射线查询作为拾取的宽相;
3. 查询只做保守 AABB 筛选, 不复制几何;
4. 结果确定、无 panic, 并在 10 万以上实例时有合理的构建/查询内存和耗时.

## 调研 (规则 6, 只读)

逐项出处见 `docs/competitor-survey.md` §10; 摘要:

- **brepkit** (`temp/face-window-survey/repos/brepkit/crates/math/src/bvh.rs:12-180`): 扁平节点 `Vec<BvhNode>`, 复用输出缓冲的 `query_overlap_into`/`query_ray_into`, AABB slab `ray_intersects`;
- **cadrs** (`temp/face-window-survey/repos/cadrs/crates/cadrs_kernel/src/native/bvh.rs:32-210`): 按中心盒最长轴做中位数分割 (`select_nth_unstable_by`), 叶 `LEAF=4`, 盒/射线线段查询;
- **Workpiece** (`temp/face-window-survey/repos/Workpiece/lib/render/src/bvh.rs:112-420`, `cad/cad-ui/src/picking.rs`): 扁平树、16 桶 SAH、显式栈构建与射线遍历; 类别/深度拾取在应用层;
- **popkern** (`temp/face-window-survey/repos/popkern/crates/popkern-assembly/src/mesh_bvh.rs:1-160`): 按定义局部网格建一次 BVH, 实例变换后重拟合节点盒;
- **OCCT** (`~/works/OCCT/src/FoundationClasses/TKMath/BVH`, `tests/lowalgos/bvh`, 只读): 通用 BVH 包, 宽相/窄相分离.

## 决定

1. **静态扁平 AABB 树**: `SpatialIndex` 保存 `entries`、`path_ids` 路径 arena、`order` 树叶排列与 `nodes: Vec<Node>`; 节点叶存 `(start,count)` 到 `order`, 内部节点存左右 `u32` 子索引. 树构建一次, 查询只读.
2. **叶粒度**: 每个有局部包围盒的叶零件出现 (由 `Assembly::visit_placed` 展开) 是一个条目; 每条记录保守世界 AABB (`local.transformed(world)`)、`DefinitionId` 和路径范围. 无包围盒的 part 跳过.
3. **分割**: 递归按条目中心盒最长轴用 `select_nth_unstable_by` 中位数分割, 叶最多 4 条, 并列时用 entry id 排序保证确定性; 递归深度 O(log n), 节点存扁平 `Vec` 避免逐节点堆分配.
4. **查询**: 显式栈遍历. `query_bounds(_into)` 做盒-AABB 重叠 (边界包含); `query_frustum(_into)` 接收 6 个内向平面 `n·p+offset>=0`, 用 AABB 支撑点做保守拒绝; `query_ray` 用 slab 求 `t_enter`, 只返回正半轴命中, 按 `(t_enter, index)` 排序, 零/非有限方向返回空. 盒/视锥结果按 entry index 排序.
5. **暴露的数据**: `SpatialInstance { bounds, definition, path }`; 不把变换或几何复制进索引, 调用方按路径查询 `Assembly::world_transform` 或按定义取几何.
6. **错误**: 构建复用 `AssemblyError::IdSpaceExhausted` 对 32 位索引/路径偏移做检查; 查询无 panic 路径.

## 与参考的分歧

- 先用中位数最长轴分割 (cadrs), 不立即上 SAH 桶分割 (Workpiece/brepkit): 代码小、确定性易验证, 后续按真实装配基准决定是否换 SAH.
- 未实现 popkern 的按定义共享网格 BVH + 实例重拟合; 第一片每个展开叶条目一个 AABB, 保持接口简单; 后续若原型共享成为热点再下沉.
- 只做宽相: 不实现射线-面/边/三角形精确拾取或类别排序 (Workpiece 的 UI 层语义), 留给后续几何窄相/拾取层.

## 后续

- 增量更新/重拟合: 实例变换或增删后更新树; 或按定义共享索引并对实例重拟合.
- STEP/会话流式接入: 自动计算 part 局部包围盒, 边加载几何边填充条目.
- 真实大装配基准: 构建/查询时间与内存, 视锥和射线查询结果与暴力扫描比对.
