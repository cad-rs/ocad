# ADR 0003: STEP 产品结构到 ocad-assembly 的适配

- 日期: 2026-12-21
- 状态: 已采纳并实现 (ocad-step 适配片)
- 相关需求: F-01 F-03, L-01 L-02 L-04 L-06, WP1.6/WP1.9
- 相关代码: `crates/ocad-step/src/assembly_build.rs`, `crates/ocad-step/src/assembly.rs`,
  `crates/ocad-assembly/src/assembly.rs`

## 问题

`ocad-step` 已把 STEP 的 `PRODUCT` / `PRODUCT_DEFINITION` / `NEXT_ASSEMBLY_USAGE_OCCURRENCE`
/ 放置与元数据解析成扁平记录 (`ProductRecord`、`OccurrenceRecord`、`InstancePlacement`、
`rejected_occurrences`、`metadata`), 而 `ocad-assembly` 需要自己的原型/实例定义树.
需要在不重复解析 STEP、不把 STEP 逻辑渗入 `ocad-assembly` 的前提下完成转换, 并满足 L-04
的结构先行、几何按需加载.

## 调研 (规则 6, 只读)

完整表格见 `docs/competitor-survey.md` §11. 关键参考:

- **popkern** (`temp/face-window-survey/repos/popkern/crates/popkern-assembly/src/step_import.rs:52-360`):
  子先父后收集产品; 有子件=子装配, 有自有实体=part; 单根装配的出现提升为顶层, 多根放原点;
  自有实体+子件的产品拆成子装配与原点 part; `record_part` 允许一个 part 含多个实体, 取
  文件精度与颜色; 非刚体/环/无效体记入 `StepImportReport` 并跳过其余可加载部分.
- **SolidCore / scx** (`solidcore-record/src/step/product.rs:75-90, 1149-1190`;
  `solidcore-ops/src/step_assembly.rs:26-120`): 产品结构用扁平向量与实体 id 索引保存,
  展开时限制深度/访问数; 结构读取与 body 构造分层, `placed_bodies` 只产出
  `(entity, world matrix)`.
- **springrep** (`src/step/read.rs:108-150, 275-340, 745-850`): 装配 use 只存 placement,
  共享 solid 原型; 环与冲突关系拒绝.
- **本仓既有** `ocad-step/src/{assembly.rs, assembly_tree.rs, brep.rs, metadata.rs}`:
  已有平坦产品/出现记录、`occurrence_transform`、`rejected_occurrences`、
  `definition_bodies(_with_sources)`、`definition_bounds` 和 `colour_of`;

## 决定

1. **适配位置**: 在 `ocad-step` 新增 `assembly_build` 模块并让 `ocad-step` 依赖
   `ocad-assembly`; `ocad-assembly` 不依赖 `ocad-step`, 保持内核分层与无 I/O 规则.
2. **转换 API**: `build_step_assembly(file, t, &AssemblyBuildOptions) -> StepAssembly`;
   默认 `AssemblyBuildOptions::structure_only()` (结构/元数据/记录包围盒), 可选
   `with_geometry()` 急加载; `StepAssembly` 保存 STEP 定义/出现到内核 `DefinitionId`/
   `InstanceId` 的映射, 并提供 `load_geometry` / `load_definition_geometry` 按需加载.
3. **定义拆分**: 有子出现的产品定义 -> `Subassembly`; 无子出现 -> `Part`;
   有自有几何且有子出现 -> 额外建一个 `Part` 并在子装配原点放置 identity 实例
   (与 popkern 同形). 自有几何的轻量判定在延迟模式下按 `definition_bodies` 支持的
   item 家族递归检查 (含 mapped item), 不构建 B-rep.
4. **多 Body 原型**: `ocad-assembly` 的 part 定义由单个 `Option<Body>` 扩展为
   `Option<Vec<Body>>`; 一个 STEP 产品定义含多个实体时全部挂在同一 part 定义上,
   实例仍只存变换; 保留单 Body 便利 API (`set_part_geometry`/`part_geometry`).
5. **根与平铺文件**: 顶层定义 = 未被任何出现作为 child 的产品定义/出现父定义;
   每个根定义以 identity 放置一个 Root 实例; 无出现文件把产品按根实例平铺; 空文件得空装配.
6. **变换与错误**: `rejected_occurrences` 直接拒绝; 有 placement 但无法解析帧、
   非刚体 scale != 1 拒绝 (当前 `ocad-assembly` 只支持 `Rigid3`); `AssemblyError`
   统一映射为 `BrepError::Rejected { entity: "assembly structure", ... }`, 不做静默
   identity. 后续可扩展部分加载/report 选项.
7. **元数据与包围盒**: 定义 name/identifier/description/colour 来自产品记录与
   `colour_of` 候选链 (产品定义/产品/shape_rep/连通 item); 出现 name/colour 来自
   `OccurrenceRecord` 与 `occurrence.id`; 局部包围盒使用新增 `definition_own_bounds`
   (只算定义自身形状, 不折叠子件), 结构先行即可供 `SpatialIndex` 使用.

## 与参考的分歧

- popkern 在导入时一次构建几何并跳过坏项; 本片把几何留在槽位按需加载 (L-04), 坏项
  返回结构化错误而非部分加载; report 化跳过留作后续可选项.
- 不支持 STEP 正均匀缩放出现 (popkern 同样只接受刚体; SolidCore 支持 similarity);
  `ocad-assembly` 后续扩展相似变换时再放开.
- 元数据只解析产品/出现级名称、编号、描述与首选颜色, 不做面级样式拆分.

## 后续

- 在 `ocad-assembly` 扩展相似变换与世界包围盒缩放, 放开 scale != 1 的放置.
- 转换报告/容错跳过模式, 与 `StepImportReport` 对齐; 统一 `instantiated_bodies`/
  `assembly_product_tree` 与新适配层的调用路径.
- 真实大装配文件的结构转换/按需几何加载性能基准与内存验证.
