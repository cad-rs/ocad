# ADR 0019: STEP 上下文样式解析到装配出现

- 日期: 2026-12-22
- 状态: 已采纳并实现
- 相关需求: L-06, L-05, F-01
- 相关代码: `crates/ocad-step/src/{metadata.rs, geom.rs, style_write.rs}`, `crates/ocad-step/src/assembly_build.rs`

## 问题

AP242/AP214 的组件颜色/可见性常通过上下文样式表达：`PRESENTATION_STYLE_BY_CONTEXT`
把样式绑定到上下文，`CONTEXT_DEPENDENT_OVER_RIDING_STYLED_ITEM` 在 `STYLE_CONTEXT` 列表中
给出上下文，样式目标通常是表示项而非 `NAUO`。旧解析器只把这些记录按目标 item 存颜色/
隐藏，装配适配器查 `colour_of(occurrence.id)`/`item_visible(occurrence.id)` 时拿不到，且复杂
context-dependent styled item 的分组未被识别；写出器也无法重建上下文覆盖样式.

## 调研 (规则 6, 只读)

完整表格见 `docs/competitor-survey.md` §29:

- OCCT `STEPCAFControl_Reader.cxx:1010-1035` `findStyledSR` 从 `PRESENTATION_STYLE_BY_CONTEXT`
  取上下文表示；`1085-1218` `SetAssemblyComponentStyle` 通过 `SetInstanceColor` 设置组件
  实例颜色；`1255, 1309` 组件样式走该路径.
- cadrs `crates/cadrs_kernel/src/native/step.rs:1827-2035`: `Styles::read` 处理
  `STYLED_ITEM`/`OVER_RIDING_STYLED_ITEM`/`CONTEXT_DEPENDENT_OVER_RIDING_STYLED_ITEM`；
  上下文来自 by-context 记录或 `STYLE_CONTEXT` 列表；`occurrence_of` 沿
  `NAUO`/`PRODUCT_DEFINITION_SHAPE`/`CONTEXT_DEPENDENT_SHAPE_REPRESENTATION`/
  `REPRESENTATION_RELATIONSHIP`/`SHAPE_DEFINITION_REPRESENTATION` 解析；面目标不映射到
  整出现.
- popkern `crates/popkern-io/src/step/mapping/presentation.rs:31-95`: 仅普通 `STYLED_ITEM`
  颜色映射到 product.

## 决定

1. **记录字段**: `StyledItemRecord` 增加 `style_context: Vec<u64>`（上下文引用，按写出顺序）
   与 `context_occurrence: Option<u64>`（解析到的装配出现）；`MetadataModel` 增加
   `plain_item_colours` 与 `MappedFile::plain_colour_of`（非上下文目标颜色，供定义颜色解析）；
   `RawStyledItem` 改为具名结构体.
2. **解析**:
   - 简单 `context_dependent_over_riding_styled_item` 读取第 5 参数作为 `STYLE_CONTEXT`；
     复杂实体匹配 `styled_item`/`over_riding_styled_item`/`context_dependent_over_riding_styled_item`
     分组，列表参数第一个为 styles、上下文覆盖的第二个为 style_context，引用参数依次为
     item 与 overridden style.
   - `StyleContextResolver` 使用原始实体、复杂分组与 `AssemblyModel` 建立 occurrence 集合、
     `PDS -> definition`、`CDSR -> PDS`、`relationship -> PDS`、`representation -> PDS`
     映射（含复杂分组 CDSR/SDR）；`occurrence_of` 递归解析到 NAUO（深度上限 6）；面目标
     (`ADVANCED_FACE`/`FACE_SURFACE`/`ORIENTED_FACE`) 不映射为出现级.
   - 上下文选择优先使用 `PRESENTATION_STYLE_BY_CONTEXT` 的 context（取最后一项），否则逆序
     查找 `style_context` 列表中可解析的出现.
   - 颜色: 所有样式保留 `item_colours[item]`；非上下文样式另写 `plain_item_colours[item]`，
     定义颜色路径只用 `plain_colour_of`；上下文样式解析出 occurrence 时写
     `item_colours[occurrence]`；颜色赋值按 `(over_riding, id)` 排序（普通样式先、覆盖样式后）.
   - 可见性: 非上下文不可见样式加入 `hidden_items[item]`；上下文不可见样式只把
     `context_occurrence` 加入 `hidden_items`，不把共享定义目标隐藏；适配器
     `colour_of(occurrence.id)`/`item_visible(occurrence.id)` 自动生效.
3. **写出**: `style_write::emit_styled_items` 对 `style_context` 非空的记录写
   `CONTEXT_DEPENDENT_OVER_RIDING_STYLED_ITEM('name',(styles),item,over,(contexts))`.
4. **签名**: `metadata::extract_metadata` 增加 `&AssemblyModel` 参数；`geom.rs` finalize 传入
   已抽取的 `self.file.assembly`.

## 与参考的分歧

- OCCT 将组件样式映射到 XCAF 实例颜色/label；本仓只解析为 `occurrence` id 并复用既有
  `Metadata.colour`/`Instance.visible`，不建呈现工具.
- cadrs 排除了面目标并区分普通/覆盖样式处理顺序；本仓保留面目标的 item 级颜色兼容元数据，
  不把面级上下文样式提升到 occurrence；颜色映射按 `(over_riding, id)` 排序合并（普通样式先、
  覆盖样式后），但 `StyledItemRecord` 输出仍保持实体 id 顺序.
- 已扫描复杂分组 `CONTEXT_DEPENDENT_SHAPE_REPRESENTATION`/`SHAPE_DEFINITION_REPRESENTATION`；
  `PRESENTATION_REPRESENTATION`/`PresentationSet` 间接上下文未展开.

## 后续

- 支持 `PRESENTATION_REPRESENTATION`/`PresentationSet` 间接上下文.
- 面级上下文样式接入未来的面级呈现属性模型.

## 后续更新

- 面级上下文样式已落为 occurrence+face 映射并展开 `PRESENTATION_REPRESENTATION` 间接上下文，见 ADR 0024.
