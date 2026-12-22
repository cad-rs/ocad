# ADR 0011: 装配有效可见性、元数据叠加与可见性感知空间索引

- 日期: 2026-12-21
- 状态: 已采纳并实现
- 相关需求: L-05 L-06, R-04 / R-07 内核侧装配呈现事实
- 相关代码: `crates/ocad-assembly/src/{assembly.rs, metadata.rs, spatial.rs}`, `crates/ocad-assembly/tests/visibility.rs`

## 问题

`ocad-assembly` 已有 `Instance.visible` 和 occurrence `Metadata`，但:
1. `visit_placed`/`placed_parts` 直接透传本地可见性，没有“祖先隐藏则后代隐藏”的有效可见性；
2. occurrence 元数据与定义元数据之间没有字段级叠加接口，调用方需自行拼装；
3. `SpatialIndex` 不检查可见性，视锥裁剪和射线拾取会命中隐藏零件或其子孙。

## 调研 (规则 6, 只读)

完整表格见 `docs/competitor-survey.md` §20:

- popkern `popkern-assembly/src/tree.rs:92-103, 130-163`: `TreeRow.visible` 为
  "this instance and every ancestor visible"，`expand` 用
  `frame.visible && instance.visible` 并传入子帧；`flatten.rs:103-130` 的 `FlatBody`
  携带有效 visible；viewer/ops 按 visible 过滤；`tree()` 保留所有行.
- cadrs `cadrs_core/src/assembly/structure.rs:327, 425, 623, 649`: 嵌套 occurrence
  `hidden = inst.hidden || o.hidden`；`commands.rs:372-398` `SetInstancesHidden`；
  `mod.rs:959-1005` `instance_parts` 继承源 part props 后让实例 `appearance` 覆盖并清空
  面级覆盖，外层 `inst.appearance.or(o.appearance)`；`part_batches.rs` 按 hidden 过滤.
- OCCT XCAF `XCAFPrs_Style.hxx:80-83, 139` 每 label 保存 `myIsVisible` 与颜色，
  `XCAFPrs_AISObject.cxx:191` 把 `!IsVisible()` 写入 drawer `SetHidden`；
  `STEPCAFControl_Reader.cxx` 读入 invisibility/层可见性到 label；显示对象消费 style.
- brepkit/SolidCore 装配模块无 occurrence 可见性；SolidCore 颜色按 entity id 归属
  body/item，选择留给 ops 层；说明本仓应提供呈现事实与过滤查询，不带入渲染策略.

## 决定

1. **有效可见性**:
   - `visit_placed` 显式栈的 Enter 帧携带祖先可见性；`PlacedInstance` 新增
     `visible: bool` 字段 (`ancestors_visible && instance.visible()`)，同时保留
     `instance.visible()` 为本地标志，不改写子出现状态.
   - `PlacedPart` 新增 `visible: bool`；`placed_parts()` 返回全部叶 part 并带有效标志；
     新增 `Assembly::visible_parts()` 只返回有效可见叶 part.
   - `visit_placed`/`placed_parts` 仍遍历隐藏项 (结构树/编辑/恢复显示需要).
2. **元数据字段级叠加**:
   - `Metadata::overlay(&self, base) -> Metadata`: name 非空则覆盖否则回落；number
     `Some` 覆盖否则回落；description 非空覆盖否则回落；colour `Some` 覆盖否则回落.
   - `PlacedInstance::effective_metadata()` 返回 occurrence metadata overlay definition
     metadata；`Assembly::effective_metadata(path)` 按路径解析并返回同样结果.
   - 抽取私有 `resolve_path(path) -> (InstanceId, Similarity3)` 与 `world_transform`
     共用，保持路径校验错误语义.
3. **可见性感知空间索引**:
   - `SpatialIndex::collect_entries` 跳过 `!placed.visible`；索引只包含有效可见且有
     局部 bounds 的叶 part，查询不会返回隐藏几何.
   - 隐藏/显示改变条目集合与路径顺序，`SpatialIndex::update` 继续走既有 `Rebuilt`
     分支；不变更 `IndexUpdate` 枚举.

## 与参考的分歧

- 不引入 cadrs 的 PartProps/material/面级 appearance 结构；本仓仅对既有 `Metadata` 做
  字段级 overlay.
- 未实现祖先子装配 occurrence 元数据向下传播 (cadrs 外层 appearance 优先)；当前有效
  元数据 = leaf occurrence over definition，记录为后续扩展.
- 索引不保留隐藏条目；隐藏切换触发 `Rebuilt` (简单正确，后续可优化为可见集合过滤)；
  popkern/cadrs 在绘制/查询层过滤，本仓把过滤前移到索引条目集合.

## 后续

- 若需祖先颜色覆盖/层级元数据，在遍历与 `resolve_path` 中携带祖先 overlay 链并明确
  优先级.
- 频繁显隐切换可考虑索引保留全部条目 + 可见性位图/惰性过滤，避免整树重建.
- 增加 `visible_world_bounds` 与 STEP invisibility/layer -> `Instance::visible` 适配.
