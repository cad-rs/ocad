# ADR 0024: 祖先定义默认色、面级可见性与 PRESENTATION_REPRESENTATION 间接上下文

- 日期: 2026-12-22
- 状态: 已采纳并实现
- 相关需求: L-06, L-05, F-01
- 相关代码: `crates/ocad-assembly/src/assembly.rs`, `crates/ocad-step/src/{metadata.rs, assembly.rs, assembly_stream.rs, assembly_build.rs}`

## 问题

1. 祖先颜色链只传播 occurrence metadata 颜色，STEP 子装配 product 的默认色未下推给缺色叶件；
2. 目标为面的上下文/普通样式缺少独立面级可见性/颜色落点；旧解析 `face_item` 跳过上下文解析导致面隐藏/颜色丢失；
3. style context 或 `INVISIBILITY` 可指向 `PRESENTATION_REPRESENTATION` 等间接节点，旧解析不展开。

## 调研 (规则 6, 只读)

完整表格见 `docs/competitor-survey.md` §34；既有 §25/§27/§29/ADR 0015/0017/0019：

- OCCT `STEPCAFControl_Reader.cxx:1036-1083` `propagateColorToParts`：父/根颜色向无自有色子定义填充；子自有色保留；`1232-1310` styled item 目标/组件样式/隐藏；
  `STEPConstruct_Styles.cxx:480-590` 收集 MDGPR/DM 与 styled item，`LoadInvisStyles` 只收集 styled item、未展开 presentation representation；
- cadrs `native/step.rs:1824-2035`：上下文 occurrence_of 链，面目标排除出现级；
- springrep `step/read.rs:86-87, 150, 965-1062, 1188-1210`：面自有颜色与 body 颜色分列；
- popkern `step/mapping/presentation.rs:31-95`：仅普通 styled item product 颜色。

## 决定

1. **祖先 definition 默认色**：
   - `PlacedInstance.ancestor_definition_colour`；`visit_placed` 传
     `definition.metadata().colour.or(ancestor_definition_colour)`（最近祖先定义色覆盖更外层）；
   - `resolve_path` 返回 `ResolvedPath` 携带同名值；`effective_metadata_for` 先 occurrence
     overlay definition，`colour.is_none()` 时填祖先定义色，最后被 `ancestor_colour`
     （最外层 occurrence metadata）覆盖；名称/编号/描述不继承。
   - 优先级：外层 occurrence 显式色 > 叶 occurrence 色 > 叶 definition 色 > 最近祖先
     definition 默认色兜底。
2. **面级呈现**：
   - `MetadataModel.contextual_hidden_faces: BTreeMap<u64, BTreeSet<u64>>` 与
     `contextual_face_colours: BTreeMap<u64, BTreeMap<u64, u64>>`；
   - `MappedFile::face_colour_of(face, occurrence)`（上下文面色优先，否则 item 色）；
     `face_visibility(&BodySource, occurrence) -> Vec<bool>`（普通 hidden_items 或该
     occurrence 上下文隐藏面为 false；无 STEP 源面继承 body item 可见性）；
   - 所有 styled item（含面目标）解析 `context_occurrence`；上下文面样式只写面映射，不写
     occurrence 级 `item_colours`/`hidden_items`；普通面隐藏继续 `hidden_items[face]`；
   - `StyleContextData` 增 `presentation_items`, `item_representations`, `rep_maps`,
     `mapped_items`, `styled_targets`, `containers`, `face_items`；`occurrence_of`
     （深 10）解析 PDS/CDSR/关系/表示/rep_map/mapped_item/styled_target/包含表示/
     presentation representation 的 rep_links 与唯一 item 归属/容器上溯；
   - `INVISIBILITY` 后 BFS 展开 presentation representation items（嵌套+防环）；
     `CONTEXT_DEPENDENT_INVISIBILITY` 只取 invisible_items 列表；
   - 流式 `StructurePass` 保留 `presentation_representation`/`presentation_set` 等样式
     关键字并收集排序去重 `face_items` 集合，经 `StyleContextData::set_face_items`
     注入 metadata，保证丢几何后仍识别面目标。

## 与参考的分歧

- 默认色兜底采用 OCCT 思路；祖先 occurrence 仍按既有 ADR 0017 外层优先（与 OCCT
  “子自有优先”不同，保留本仓既有契约）。
- cadrs 丢弃面目标上下文；本仓保留并落为 occurrence+face 映射（与 springrep 的
  face_colours 思路对应），不污染整零件出现。
- OCCT `LoadInvisStyles` 未展开 presentation representation；本仓按 schema 允许的
  `INVISIBLE_ITEM` select 递归展开，并对 style context 间接节点做唯一归属解析。

## 验证

- `ocad-assembly::tests::visibility::ancestor_definition_default_colour_fills_only_missing_leaf_colour` 通过；
- `assembly_build::tests::contextual_face_styles_and_presentation_representation_contexts`
  覆盖上下文面隐藏/颜色、presentation representation 间接 context 解析、
  `INVISIBILITY` 展开隐藏 styled item、完整/流式一致，通过；
- `metadata::tests` 7 / `assembly_build::tests` 8 / `assembly_stream::tests` 13 /
  `style_write::tests` 3 通过；clippy 三 crate 通过。

## 后续

- `PRESENTATION_SET` 仅保留流式关键字；`CONTEXT_DEPENDENT_INVISIBILITY` 尚不按 context
  条件化；面级属性可后续下沉到 `ocad-assembly::Metadata` 的 per-face 结构。
