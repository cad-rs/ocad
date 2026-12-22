# ADR 0010: STEP 流式按需几何加载 (Selective Stream Geometry)

- 日期: 2026-12-21
- 状态: 已采纳并实现
- 相关需求: L-04 L-01 L-06, F-03, SF-13, 5.2
- 相关代码: `crates/ocad-step/src/{assembly_stream.rs, assembly_build.rs, geom.rs}`, `crates/ocad-step/src/brep.rs` (`representation_bodies`)

## 问题

ADR 0009 实现了装配结构的流式读取 (结构/元数据/变换) 而不驻留几何；但 `StepAssembly`
的按需几何接口 `load_geometry`/`load_definition_geometry` 仍要求完整 `MappedFile`
(整文件 `GeometryMapper` 实例表)。L-04 要求“几何按需加载”，需要能从可重放源只解析
选中产品定义/原型形状表示可达的几何记录并生成 `Body`，不把无关零件几何与完整实体表
常驻内存。

## 调研 (规则 6, 只读)

完整表格见 `docs/competitor-survey.md` §19:

- OCCT `STEPControl_Reader.hxx:44-120`: `ReadFile`/`ReadStream` 先把整个 STEP 模型读入
  工作会话，再提供 `TransferRoots`/`TransferList`/`TransferEntity`/`TransferOneRoot`
  等按根或实体的部分几何 Transfer；`STEPCAFControl_Reader::TransferOneRoot` 按产品根转。
  借鉴“结构/文档先读，几何按根或实体按需 Transfer”的分层语义，但其模型表仍全量驻留。
- SolidCore `solidcore-record/src/step/product.rs:83-195, 865-970`: 产品结构表示项
  `ItemKind::Body(BodyKind)` 只记录 body 实体 id，body 由 topology reader 按实体 id
  构造；结构与 body 分层但依赖完整 `Exchange` 表。借鉴“定义 -> 表示 -> body 根实体 id”
  的轻量布局。
- popkern `popkern-io/src/step/mapping/{product.rs, shape_reach.rs:34-143}`: 先构全部
  solids，再由 `ShapeReach` 沿表示项、plain `SHAPE_REPRESENTATION_RELATIONSHIP` 与
  mapped item 收集产品可达 solids 并排除 foreign 产品表示。借鉴表示可达性规则 (含
  rep_links 与 mapped item，不跨入其他产品自有表示)，但本仓不在内存建完整实体图。
- brepkit `io/src/step/{reader.rs, assembly.rs}` 与 springrep `step/{part21.rs, read.rs}`:
  均先建整文件实体表/全量 solid，仅佐证共享原型按 placement 复用的语义。

## 决定

1. **保存结构布局**: 在 `StepAssembly` 内嵌 `StepAssemblyLayout` (`shape_reps`、
   `rep_items`、`rep_links`、`mapped_reps`、`units: FileUnits`、`uncertainty_mm`)，由
   `build_step_assembly_filtered` 从映射结果填充 (完整与流式路径一致)。新增
   `StepAssembly::shape_representation(step_def)` 公开读访问。
2. **连通表示集合**: `StepAssemblyLayout::connected_representations(root)` 沿
   `rep_items`、`rep_links` (无向) 与 mapped item 的 `mapped_reps` 目标做 BFS，得到与
   完整 `connected_representation_items` + mapped item 递归一致的表示集合；作为闭包种子.
3. **API**:
   - `load_geometry_stream(&mut self, source, t)` 加载全部 part definitions；
   - `load_definition_geometry_stream(&mut self, source, step_def, t)` 单定义按需；
   - `load_definitions_geometry_stream(&mut self, source, steps, t)` 批量共享扫描；
   均返回附加 body 总数；未知/无几何定义返回 0.
4. **两遍选择性读取**:
   - `AdjacencyPass` (首遍): 只对含引用的实体存 flat `refs` + `AdjacencyRecord`；叶实体
     (点/方向/数值) 无条目；`close_over(seeds)` 按 id 排序后 BFS 求引用闭包，支持任意
     前向/后向引用与环，重复 id 按最后记录；计算后释放邻接表.
   - `PickPass` (第二遍): 保留闭包 id 集合内的原始实体与 complex groups.
   - `GeometryMapper::finalize_geometry(units, uncertainty_mm)`: 复用
     `resolve_and_flush`，只做 units 覆盖、解析/flush 与 `extract_mappings`，跳过
     assembly/metadata/PMI 等语义域；单位采用结构 pass 的 `FileUnits`，保证与完整解析
     一致.
   - 将 layout 的 `rep_items`/`rep_links` 写回过滤文件的 `file.assembly`，对每个
     `(step_def, shape_rep)` 调用 `file.representation_bodies(shape_rep, t)` 建体.
5. **Bounds 与挂载**: 过滤文件没有产品/样式链，不使用记录级 `definition_own_bounds`；
   `attach_stream_bodies` 设置 bodies 后调用 `set_part_bounds_from_bodies` (ocad-topoalgo
   保守体包围盒)，`BoundsUnavailable` 忽略保留空 bounds；其他 `AssemblyError` 映射为
   `BrepError::Rejected { entity: "assembly structure" }`.

## 与参考的分歧

- OCCT 的部分 Transfer 仍以完整 STEP 模型表为前提；本仓以“紧凑邻接索引 + 过滤收集”
  避免整表驻留，并支持任意引用顺序 (不依赖依赖项先定义的文件顺序).
- SolidCore/popkern 的结构/body 分离基于完整解析表；本仓将结构布局事实随 `StepAssembly`
  轻量保留，再按需从可重放源收集闭包.
- 邻接表按“有引用记录”而非完整实体表计量，属于工程折中：比完整 `Entity` 表小很多，
  但仍随文件非叶实体数增长；不是严格只与选中几何规模成正比.

## 后续

- 暴露可复用邻接索引 (`GeometryIndex`) 以避免多次单定义调用重复扫描；或保持批量 API.
- Parser 层按目标关键字跳过/按偏移回溯，进一步降低选择性读取时间与邻接表内存.
- 后续若需要面级/实例级部分加载，可在闭包种子中加入子实体 id；目前最小粒度为形状表示
  (定义原型).
