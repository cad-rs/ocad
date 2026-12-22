# ADR 0009: STEP 流式装配结构读取 (Streaming Assembly Structure)

- 日期: 2026-12-21
- 状态: 已采纳并实现
- 相关需求: L-04 L-01 L-02 L-06, F-03, SF-13, 5.2
- 相关代码: `crates/ocad-step/src/{assembly_stream.rs, geom.rs, assembly_build.rs, units.rs, lib.rs}`

## 问题

`ocad-step` 已有增量 lexer/parser (`Driver::feed` + `EntitySink`)，但 `GeometryMapper`
仍在第一遍把所有 DATA 实体收入 `BTreeMap<u64, Entity>` 后 `finalize`，`build_step_assembly`
又依赖完整 `MappedFile`。L-04 要求装配结构先加载、几何按需加载，解析不要求整个文件同时
在内存中；500 MB 级 STEP 使用现有路径会把几何实例表全部驻留，结构可用时间与内存都随
几何规模增长。

## 调研 (规则 6, 只读)

完整表格见 `docs/competitor-survey.md` §18:

- SolidCore `solidcore-record/src/step/p21.rs` 整文 `parse` 为 `Exchange` 后由
  `step/product.rs::read(ex)` 取 `ProductStructure`，有内存预算但不流式; `step_assembly.rs`
  再分层展开产品结构;
- popkern `popkern-io/src/step/{import.rs, document.rs, mapping/product.rs}` 在完整
  `StepDocument` 上折叠产品树;
- brepkit `io/src/step/reader.rs` 将整段文本解析为 `HashMap<u64, StepEntity>` 后
  `assembly.rs` 折叠;
- springrep `step/{part21.rs, read.rs}` 先构造全文件 `part21::File` 再解析 placement;
- 本仓既有 `parser.rs` 的增量 `EntitySink`、`geom.rs` 的两段式映射、`document.rs` 的
  `stream_document` 回调分块形态; 参考实现均至少缓冲完整实例表，OCCT 也在完整工作会话
  上读取 (需求 §1.3 将大型装配流式加载列在超出 OCCT 的范围).

## 决定

1. **可重放分块源**: 新增 `StepChunkSource::feed_chunks(&mut self, feed)`，约定一次
   pass 完整喂完且可重复调用；实现 `&[u8]`/`Vec<u8>`。内核仍不做文件 I/O，调用方以
   “重新打开文件/重置 reader”提供第二遍。
2. **两遍过滤**:
   - 第一遍 `StructurePass` 仅保留产品/出现/放置关系/形状表示项列表/representation_map/
     mapped item/样式/单位记录与 complex groups；对 `AXIS2_PLACEMENT_3D` 只存紧凑
     `CompactFrame { id, location, axis, ref_dir }` (未设置用 0 哨兵)；用
     `keyword_builds_body` 记录 body item id 集合，用 `units::is_brep_item` 记录单位
     context 需要的关键字 id；几何实体流式丢弃；
   - `prepare` 按 `ITEM_DEFINED_TRANSFORMATION` 的 item1/item2 过滤帧，重建所需帧实体，
     收集帧与 3D `CARTESIAN_TRANSFORMATION_OPERATOR` 引用的点/方向 id；
   - 第二遍 `PickPass` 按该 id 集合只保留点/方向 (含 complex groups)；
   - 合并第一遍保留实体、重建帧、第二遍点/方向，并为单位 context 选择补空参数关键字
     stub，再交给 `GeometryMapper::finalize_structure`。
3. **Mapper 结构路径**: `GeometryMapper::finalize_structure` 复用原解析/flush 流程，
   只跑 `extract_assembly`/`extract_metadata`/`extract_mappings` 与 units，跳过 PMI/
   annotation/feature/fea/kinematics/validation；完整 `finalize()` 保持原有顺序与行为。
4. **转换复用**: `assembly_build.rs` 抽出 `build_step_assembly_filtered(file, t, options,
   body_items, record_bounds)`；完整入口传 `None, true`，streaming 传 `Some(ids), false`.
   `definition_has_body_items` 在 body_items 提供时直接查 id 集合并保留 mapped item 递归；
   新增 `keyword_builds_body` 覆盖 `definition_bodies` 全部 body item 家族。
5. **公开 API**: `read_step_assembly_stream(source, t) -> Result<StepAssembly,
   StepAssemblyStreamError>`；`StepAssemblyStreamError` 区分 `StepError` 与
   `BrepError`。

## 与参考的分歧

- 参考实现没有结构级常驻内存的 STEP 产品结构提取 (SolidCore 以预算限制整文解析；
  popkern/brepkit/springrep 全表)，本仓利用自有增量 parser 做两遍过滤，不复用其
  “完整实例表 + extract”形态。
- 第一遍保留紧凑的**全部** `AXIS2_PLACEMENT_3D` 帧索引 (32 B/帧) 以正确处理前向引用；
  不为此再多做一遍解析。后续可在 parser 层预扫或仅在检测到装配结构时保留帧索引。
- streaming 不抽记录级局部包围盒 (几何已丢弃)，与完整 `build_step_assembly` 的 bounds
  不同；调用方加载几何后再填 bounds.

## 后续

- 选择性几何第二遍: 按定义/形状表示的可达闭包过滤几何记录，直接构建指定 part bodies.
- 在真实/合成大 STEP 装配上测结构可用时间与峰值 RSS (L-04/5.2)，并与完整映射对比.
- 处理 `POINT_REPLICA`/`POINT_ON_CURVE` 等间接 placement 点的依赖闭包.

## 后续更新

- 紧凑结构记录与 500 MB 基准已于 ADR 0022 实现；两遍读取保留.
