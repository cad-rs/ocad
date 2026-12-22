# ADR 0022: STEP 流式结构的紧凑记录与直接映射文件构建

- 日期: 2026-12-22
- 状态: 已采纳并实现
- 相关需求: L-04, F-03, L-01, L-02, L-06
- 相关代码: `crates/ocad-step/src/{assembly.rs, assembly_stream.rs, geom.rs, metadata.rs}`

## 问题

ADR 0009 的两遍流式结构读取虽丢弃了几何实体，但第一遍仍把每条产品/出现/关系/CDSR
保存为通用 `Entity`，最后经 `GeometryMapper::finalize_structure` 重建；50k 出现 (24 MB
合成 STEP) 峰值 305 MB，按出现线性外推到 500 MB 语料会逼近/超过 2 GB 目标。另有
`extract_assembly` 对每个 CDSR 线性查找 occurrence 及流式 frame 过滤二次去重两个 O(n²)
热点。

## 调研 (规则 6, 只读)

完整表格见 `docs/competitor-survey.md` §32；既有 §18/§19 与 ADR 0009/0010：

- SolidCore `solidcore-record/src/step/product.rs:83-101`：`ProductStructure` 用
  products/definitions/representations/maps/links/occurrences/roots/styles 扁平记录
  表达产品结构，不在转换期保留每条通用实体；
- popkern `popkern-io/src/step/mapping/product.rs`：扁平产品树节点与几何数据分层；
- brepkit/springrep 先建整文件实体表（HashMap/`part21::File`）作为反例；
- OCCT `STEPCAFControl_Reader.cxx` 把产品/样式转入 XCAF 标签树，不把原始实体作为
  装配模型；其模型读取不覆盖大型装配流式加载。

## 决定

1. **共享 compact facts**（`ocad-step::assembly::AssemblyFacts`）：
   - `ingest(&Entity)` 按关键字消费产品/PDF/PD/PDS/SDR/关系/算子/NAUO/IDT/CDSR 为
     紧凑 map/vec，返回是否已消费；复杂 `REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION`
     与普通关系同样折叠到 `rep_links`/`relationship_operators`；
   - `finalize(instances, file)` 排序 occurrences 后二分定位 CDSR placement（O(n log n)，
     替换旧逐 CDSR 线性查找），构造 `AssemblyModel`（products/rep_items/rep_links/PDS/
     PD/PDF/rejected）并返回 `StyleContextData`（供 metadata 解析上下文）；
   - 完整 `extract_assembly` 与流式路径共用 ingest/finalize。
2. **流式 StructurePass 紧凑化**：
   - `entities` 只保留单位/样式/形状表示/映射/算子小实体；generic 结构与 placement
     叶子实体不再保留；
   - `frames: Vec<CompactFrame { id, location, axis, ref_dir }>` 紧凑保存 3D 帧；
     `face_items: Vec<u64>` 收集面实体 id（排序去重）供流式面目标判定；
   - `prepare` 一次遍历收集 IDT 帧对及 `cartesian_transformation_operator_3d`/
     `representation_map`/`mapped_item`/`camera_usage` 引用、所需点/方向 id，再用
     `BTreeSet` 去重输出 wanted frames（修复旧二次 `frames.iter().any` 扫描）。
3. **第二遍叶子直接解析**：
   - `GeometryLeafPass` 实现 `EntitySink`，按 wanted id 直接解析 2D/3D `CARTESIAN_POINT`
     （按 `length_to_mm` 缩放）、`DIRECTION`（归一化）与派生
     `cylindrical_point`/`spherical_point`/`polar_point`（角度/长度换算，与
     `GeometryMapper` 公式一致），保存为 `MappedPoint`/`MappedDirection`；
   - `assemble_structure_file` 手工构造 `MappedFile`：units/uncertainty、点/方向插入
     `model`、按参考方向构造 `AxisFrame` 插入 wanted frames、设置 `complex_groups`，
     再调用 `facts.finalize`、`metadata::extract_metadata_with_context`（注入 face id 集合）
     和 `mapping::extract_mappings`，最后复用
     `build_step_assembly_filtered(..., record_bounds=false)`。
4. **清理**：删除流式专用 `GeometryMapper::finalize_structure`/`finalize_with_domains`
   二分支，`GeometryMapper::finalize` 保持唯一完整路径。

## 与参考的分歧

- 参考实现没有“可重放分块源 + 结构 compact facts + 按需叶子回收”的完整组合；本仓利用
  自有增量 parser，兼顾前向引用正确性与结构级内存。
- 仍保持两遍读取（结构 + placement 叶子），不做单遍缓存所有候选点的方案以避免重几何
  语料内存增长；记录级局部 bounds 仍由后续几何加载路径补齐。
- 流式 `MappedFile` 不再经过通用 `GeometryMapper` 解析，但点/方向换算公式与其共享
  语义（通过测试对齐）。

## 验证

- `assembly_stream::tests` 13、`assembly_build::tests` 8、`metadata::tests` 7、
  `style_write::tests` 3 通过；clippy（`-D warnings -A missing_docs`）通过。
- `cargo xtask step-assembly-bench` (release, chunk 64 KB):
  - 100k 出现 / 47.07 MB：structure 3.02 s，peak 143.4 MB；
  - 500k 出现 / 241.63 MB：structure 7.38 s，peak 652.3 MB（修复 O(n²) 前 61.5 s）；
  - 1,000,000 出现 / 485.52 MB：structure 14.94 s，geometry 10.89 s，index 0.045 s，
    peak 1,317.5 MB（2 GB gate 内；旧 50k/24MB 已 305 MB）。

## 后续

- 真实 500 MB 重 B-rep 语料补测结构与几何内存曲线；
- 可进一步压缩 `StepAssembly` 的 STEP id -> kernel id 映射与 occurrence 记录存储常数。
