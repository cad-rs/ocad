# ADR 0016: 可见性保持空间索引 (隐藏条目惰性过滤)

- 日期: 2026-12-21
- 状态: 已采纳并实现
- 相关需求: L-05, L-03, 大型装配交互显隐
- 相关代码: `crates/ocad-assembly/src/spatial.rs`, `crates/ocad-assembly/tests/visibility.rs`

## 问题

ADR 0011 的可见性感知 `SpatialIndex` 只收集有效可见的放置 part 条目。大型装配中显隐切换
频繁，每隐藏/显示一个实例都会改变条目集合与路径 arena，使 `update` 落入 `Rebuilt` 分支，
重新排序分割整棵 BVH 并重排条目索引。需要让显隐编辑保持空间树与条目索引稳定，同时所有
盒/视锥/射线查询和精确拾取继续只返回有效可见条目。

## 调研 (规则 6, 只读)

完整表格见 `docs/competitor-survey.md` §26:

- cadrs `assembly/structure.rs:310-335, 615-655`, `cadrs_core/src/render.rs:383-393`,
  `cadrs_app/src/part_batches.rs:1430-1440, 1528-1538`: `hidden` 为出现属性，渲染/批次/选择
  按 hidden 过滤而不重建几何或空间结构;
- popkern `popkern-assembly/src/{tree.rs:130-160, flatten.rs:103-130, mesh_bvh.rs:1-120}`:
  有效可见性随树行/展开行传递，由显示层过滤；局部 BVH 与实例放置分离;
- Workpiece `cad/cad-ui/src/picking.rs:455-490, 791-875`, `lib/render/src/bvh.rs:1-420`:
  静态 BVH 查询与 `Visibility`/shown 实例过滤分离;
- brepkit `crates/math/src/bvh.rs:12-180`: 扁平 BVH 节点与复用查询缓冲;
- 本仓旧实现 `spatial.rs` + ADR 0011: 隐藏实例从条目集合移除，显隐切换触发 `Rebuilt`.

## 决定

1. **索引保留全部有界条目**: `collect_entries` 不再跳过 `!placed.visible`，`Entry` 增加
   `visible: bool`；`len()`/`is_empty()`/`instance(index)` 描述全部索引条目，`SpatialInstance`
   增加 `visible` 字段.
2. **节点可见计数剪枝**: `Node` 增加 `visible_count`; 叶节点统计可见条目数，内部节点为
   子节点和；`build_tree` 与 `refresh_nodes` 维护.
3. **统一查询过滤**: `visit_candidates` 遇到 `visible_count == 0` 的节点直接跳过，叶内只
   访问 `entry.visible` 为真的条目；盒/视锥/射线查询共用该入口，自动不返回
   隐藏条目.
4. **包围盒分离**: `bounds()` 保持树根盒（全部条目，含隐藏）；新增 `visible_len()` 与
   `visible_bounds()` 提供可见集合信息，`visible_bounds` 在 build/update 时扫描条目重算.
5. **原地显隐更新**: `update` 同结构比较 bounds 与 visible；仅二者变化时原地写入条目字段、
   重算 `visible_bounds`、`refresh_nodes` 自底向上刷新节点 bounds 与 visible_count 并返回
   `IndexUpdate::Refitted`；结构/路径/定义变化仍 `Rebuilt`，无变化 `UpToDate`.

## 与参考的分歧

- cadrs/popkern/Workpiece 把可见性过滤放在渲染/拾取调用侧；本仓下移到 `SpatialIndex`
  查询内部并加节点可见计数，使内核查询 API 直接保证只返回有效可见条目，调用方无需
  重复过滤.
- 不实现 popkern 的按定义共享局部 BVH + 实例重拟合；仍以每个有界叶出现为一个 AABB 条目.
- `visible_bounds` 采用 update 时 O(n) 重算而非查询时扫描或每节点维护可见盒；当前显隐更新
  已需 O(n) 收集条目，保持实现简单.

## 后续

- 若显隐切换频率远高于其他编辑，可维护条目→叶节点祖先链做 O(depth) 可见位更新，避免整树
  refresh.
- 混合可见/隐藏叶的隐藏条目仍留在节点盒内，未来若隐藏比例很高可考虑节点双包围盒或压缩.
- 增加显隐切换基准指标，验证大装配下 `Refitted` 相比 `Rebuilt` 的构建耗时优势.
