# ADR 0017: 祖先呈现元数据传播与可见世界包围盒

- 日期: 2026-12-22
- 状态: 已采纳并实现
- 相关需求: L-06, L-05, 4.6
- 相关代码: `crates/ocad-assembly/src/assembly.rs`, `crates/ocad-assembly/tests/visibility.rs`

## 问题

1. `Assembly::effective_metadata` 与 `PlacedInstance::effective_metadata` 只组合叶 occurrence
   与叶 definition 元数据；子装配 occurrence 上的颜色覆盖无法作用到后代零件，叶零件看不到
   祖先的呈现覆盖.
2. `Assembly::world_bounds()` 汇总所有有界放置（包括隐藏），但相机取景/视口 fit 需要只按
   有效可见零件计算的包围盒.

## 调研 (规则 6, 只读)

完整表格见 `docs/competitor-survey.md` §27:

- OCCT `STEPCAFControl_Reader.cxx:1036-1083` `propagateColorToParts`: 父/根颜色与不可见性
  向无自有状态的子件传播; `1196-1210` 组件实例通过 `SetInstanceColor` 覆盖颜色.
- cadrs `assembly/structure.rs:326-327, 622-623`: 嵌套展开 `appearance: inst.appearance.or(o.appearance)`
  与 `hidden: inst.hidden || o.hidden`；`assembly/mod.rs:948-1005` 实例 appearance 覆盖源 part
  属性；`render.rs:383-393` 场景跳过 hidden part；`cadrs_render/src/lib.rs:137-139` 场景
  bounds 来自可见三角形 BVH.
- Workpiece `cad-ui/src/preview.rs:71-76`: 可见场景 bounds；`cad-ui/src/model/display.rs:156-175`:
  按 shown 实例求 extent；`picking.rs` 按可见集合过滤.
- popkern `assembly/{tree.rs:130-160, flatten.rs:103-130}`: 有效可见随行传递，显示层过滤.

## 决定

1. **祖先颜色覆盖链**:
   - `PlacedInstance` 新增公开字段 `ancestor_colour: Option<[f64; 3]>`;
   - `visit_placed` 的 Enter 帧携带祖先颜色，向下传
     `ancestor_colour.or_else(|| instance.metadata().and_then(|m| m.colour))`，保证最外层
     occurrence metadata 颜色先占位；
   - `resolve_path` 返回 `(leaf, world, ancestor_colour)`，沿父路径排除叶节点取最外层
     occurrence metadata 颜色；
   - `effective_metadata_for` 先用既有 occurrence overlay definition，再用祖先颜色覆盖
     `colour`；名称/编号/描述不继承.
2. **可见世界包围盒**:
   - 保留 `world_bounds()` 为全部有界放置并集；
   - 新增 `visible_world_bounds()`，与 `world_bounds()` 共用 `merged_world_bounds(visible_only)`
     显式栈遍历，仅统计 `placed.visible` 的放置.
3. **一致性**: `effective_metadata(path)` 与 `visit_placed` 使用同一祖先颜色规则；
   `visible_world_bounds()` 与 `SpatialIndex::visible_bounds()` 提供装配级/索引级可见盒.

## 与参考的分歧

- OCCT `propagateColorToParts` 是“子件自有颜色优先、父色填充缺失”；本仓采用 cadrs 的
  “外层 occurrence appearance 优先”，因为 occurrence metadata 代表显式组件级覆盖，且与祖先
  隐藏 AND 规则一致.
- 不传播祖先名称/编号/描述，也不传播子装配 definition metadata 颜色；只传播出现级颜色.
- 不引入 appearance/material/面级样式结构；范围限定在现有 `Metadata.colour`.

## 后续

- 若需要子装配定义默认色向下继承，可在祖先色链后增加更低优先级的 definition 颜色层.
- 可按需缓存 `visible_world_bounds` 或与空间索引共享可见盒；当前按遍历 O(n) 求解.

## 后续更新

- 子装配 definition 默认色兜底已于 ADR 0024 实现（优先级仍为 occurrence 覆盖最高）; 可见包围盒缓存可由 `SpatialIndex::visible_bounds` 提供.
