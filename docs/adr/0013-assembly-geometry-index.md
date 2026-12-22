# ADR 0013: 可复用流式几何索引 (StepGeometryIndex)

- 日期: 2026-12-21
- 状态: 已采纳并实现
- 相关需求: L-04, SF-13, R-07
- 相关代码: `crates/ocad-step/src/{assembly_stream.rs, lib.rs}`

## 问题

结构先行加载后，渐进显示/按需加载会按原型逐个调用 `StepAssembly::load_definition_geometry_stream`。
上一版每次都做“邻接扫描 + 收集”两遍源扫描；加载 K 个原型需要 2K 遍解析。
邻接关系只依赖源文件引用图，与选中的原型无关，重复扫描是浪费。

## 调研 (规则 6, 只读)

完整表格见 `docs/competitor-survey.md` §23:

- OCCT `STEPControl_Reader.hxx:44-68`, `STEPCAFControl_Reader.hxx:107-131`: 模型先加载，之后按
  entity/root 反复 `TransferEntity`/`TransferOneRoot`，不重读文件；`Transfer_TransientProcess`
  缓存已转换实体.
- SolidCore `solidcore-record/src/step/read.rs`: 从完整 `Exchange` 按 entity id 读几何并缓存
  共享实体 (`Arc`/`BTreeMap`).
- popkern `popkern-assembly/src/parts_cache.rs`: 按 definition 缓存已构建 Part，签名校验.
- 本仓旧实现每次 `load_definition_geometry_stream` 重建邻接索引并重扫文件.

## 决定

1. **公开 `StepGeometryIndex`**:
   - `build(source)`: 一遍邻接扫描 (`AdjacencyPass`) 并 `finish()` 排序固化.
   - `load_geometry(step, source, t)` / `load_definition_geometry(step, source, def, t)` /
     `load_definitions_geometry(step, source, defs, t)`: 复用索引，每次只做一次 `PickPass`
     收集 + 映射 + 建体挂载.
   - `StepAssembly::load_*_stream` 保留原接口，内部 `index=None` 每次自建索引 (两遍).
2. **内部拆分**: `AdjacencyPass::close_over` 改为 `finish()` + `closure(&self, seeds)`;
   抽出 `load_definitions_geometry(..., index: Option<&StepGeometryIndex>)` 共享实现.
3. **导出**: `ocad_step::StepGeometryIndex`.

## 与参考的分歧

- 不缓存完整实体表或已解析几何；索引仅保存邻接边，保持低内存。每次 load 仍需一遍源收集.
- 不缓存已构建 Body，由调用方的 `Assembly` 定义槽位持有；不重复实现 parts cache.

## 后续

- 可选缓存筛选后的实体/批次预取，权衡内存与重复解析.
- 基准中可增加“1 索引 + K 次单定义加载”与“K 次旧两遍加载”的对比指标.
