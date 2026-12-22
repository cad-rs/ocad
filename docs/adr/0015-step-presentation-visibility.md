# ADR 0015: STEP 呈现可见性映射到装配出现可见性

- 日期: 2026-12-21
- 状态: 已采纳并实现
- 相关需求: L-06, L-05, F-01
- 相关代码: `crates/ocad-step/src/{metadata.rs, assembly_build.rs, assembly_stream.rs, style_write.rs}`

## 问题

`ocad-step` 已解析 STEP 呈现元数据（颜色、样式、层与 `INVISIBILITY` 引用），
`ocad-assembly` 也已支持出现级 `Instance.visible`、祖先 AND 有效可见性、可见性感知空间索引与
射线拾取；但 STEP 适配器没有把呈现隐藏状态映射到装配出现，导入后隐藏零件/隐藏层仍显示且可被
查询命中。需要在不引入呈现层工具的前提下补齐这条映射，并保证完整读取与流式结构读取一致。

## 调研 (规则 6, 只读)

完整表格见 `docs/competitor-survey.md` §25:

- OCCT `StepVisual_InvisibleItem.hxx:31-56`: `INVISIBILITY` 的 `INVISIBLE_ITEM` 可选择
  `STYLED_ITEM`、`PRESENTATION_LAYER_ASSIGNMENT` 或 `PRESENTATION_REPRESENTATION`;
  `STEPConstruct_Styles.cxx:559-593` 的 `LoadInvisStyles` 收集被隐藏的 styled item；
  `STEPCAFControl_Reader.cxx:1264-1273, 1377-1447, 2013-2100, 2240-2360` 把样式/层隐藏映射
  到 XCAF label/layer 并传播不可见性；`STEPCAFControl_Writer.cxx:1655-1695, 2118-2195`
  对不可见 label 写引用 styled item 的 `INVISIBILITY`，层只赋给表示项而非实例.
- cadrs `assembly/{structure.rs, mod.rs}`: 出现级 `hidden` 与祖先传播、属性继承，但 STEP
  读取仅处理样式颜色;
- popkern `assembly/{tree.rs, flatten.rs}`: 有效可见性过滤；STEP 呈现只映射颜色与层名;
- SolidCore `solidcore-record/src/step/product.rs`: `StyledItem` 仅颜色/样式;
- Workpiece `cad/cad-ui/src/picking.rs`: 显示/拾取层按可见性过滤.

## 决定

1. **呈现元数据可见性**:
   - `StyledItemRecord` 增加 `visible: bool`，由 `INVISIBILITY`/
     `CONTEXT_DEPENDENT_INVISIBILITY` 列出的 styled item id 判定.
   - `MetadataModel` 增加派生 `hidden_items: BTreeSet<u64>`: 不可见 styled item 的目标
     加所有隐藏层的 `items`.
   - `MappedFile::item_visible(item)` 为 `!hidden_items.contains(&item)`.
2. **写出**:
   - `style_write` 的 `INVISIBILITY` 列表同时包含隐藏层与不可见 styled item（去重排序）.
3. **STEP 装配映射**:
   - `definition_visible`: 检查产品定义、产品 id、形状表示及定义形状表示直接 items 的
     `item_visible`.
   - `occurrence_visible`: 检查 occurrence id、placement 的 `child_rep`（若有）与
     子定义 `definition_visible`.
   - 放置 occurrence 与根 occurrence 后，不可见时调用 `Assembly::set_instance_visible(false)`;
     有效可见性由既有 `visit_placed` 祖先 AND 传播，可见性感知空间索引自动过滤.
4. **流式一致性**: 既有流式结构保留 `styled_item`/`invisibility`/
   `presentation_layer_assignment` 实体并共用 `build_step_assembly_filtered`，无需额外路径.

## 与参考的分歧

- OCCT 把隐藏放到 XCAF 颜色/层工具并另做显示传播；本仓只压缩为出现级 `Instance.visible`，
  不引入层/视图/标签呈现对象.
- 不实现面/边/单个几何项级可见性；定义级候选使用直接产品/形状表示项，避免把子表示隐藏误当
  父装配整体隐藏.
- `INVISIBILITY` 指向 `PRESENTATION_REPRESENTATION` 不展开；本仓写出合并为一条
  `INVISIBILITY`，不保留原始多条记录形状.

## 后续

- 若需要面/边级隐藏或按层显示切换，在渲染/应用层增加层/视图状态，内核装配只保留出现级事实.
- 可选在 `AssemblyBuildOptions` 中增加关闭自动可见性映射的选项，供只想要几何结构的调用方使用.
- 真实 STEP 隐藏层/隐藏组件语料回归，并补一条流式隐藏层测试.

## 后续更新

- 面级可见性与 `INVISIBILITY` 经 `PRESENTATION_REPRESENTATION` 展开已于 ADR 0024 实现；层/视图状态仍只在 metadata.
