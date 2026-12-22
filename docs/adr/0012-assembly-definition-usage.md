# ADR 0012: 装配定义用量统计 (Definition Usage)

- 日期: 2026-12-21
- 状态: 已采纳并实现
- 相关需求: L-01 L-03 L-06, 5.1/5.2 大型装配体, agent 可查询事实
- 相关代码: `crates/ocad-assembly/src/{assembly.rs, error.rs, lib.rs}`, `crates/ocad-assembly/tests/usage.rs`

## 问题

大型共享装配体 (原型/子装配复用) 中，调用方需要快速回答“每个定义在完整展开树里
有多少个实例、其中多少有效可见”，用于 BOM 基础数据、渲染原型分桶、统计面板和 agent
查询. 现有 `visit_placed`/`placed_parts` 按出现逐条展开，共享子装配层级高/扇出大时展开
量巨大 (例如 12 层 fanout 10 对应 10^12 次出现) 但存储行数只有几十条；需要一个不展开
路径的聚合查询。

## 调研 (规则 6, 只读)

完整表格见 `docs/competitor-survey.md` §21:

- brepkit `operations/src/assembly.rs:140-267`: `placed_components` 显式栈展开；
  `bill_of_materials()` 按 distinct solid 分组、`instance_count` 计数、按树序首个
  component 排序；先展开再统计.
- cadrs `cadrs_core/src/assembly/bom.rs:1-35, 210-290, 340-380, 750-790`: 结构化 BOM
  (每父级数量) 与扁平 BOM (跨全树累加数量)，按 owner/path 归并；列模板、排除项、质量、
  CSV 导出等属应用层.
- popkern `popkern-assembly/src/{tree.rs:155-160, flatten.rs:100-130, parts_cache.rs}`:
  `leaves()`/`flatten` 展开叶并复用定义 parts 缓存；无独立用量查询.
- SolidCore `solidcore-ops/src/step_assembly.rs:26-120`: 递归展开 all placed bodies
  并限制深度/访问数；无 usage API.

## 决定

1. **公开类型**: `DefinitionUsage { definition: DefinitionId, occurrences: u64,
   visible_occurrences: u64 }`；`occurrences` 为展开树中该定义总出现数 (含隐藏),
   `visible_occurrences` 为祖先 AND 规则下有效可见的出现数.
2. **API**: `Assembly::definition_usage() -> Result<Vec<DefinitionUsage>, AssemblyError>`;
   仅返回从根可达且计数 > 0 的定义，按展开先序中定义首次出现顺序.
3. **定义 DAG 上的 DP**:
   - `incoming[child]` 统计唯一父定义边数 (每个 parent 的 children 定义去重后各 +1);
   - 根 occurrence 初始化 `totals[def] += 1`，本地可见则 `visible[def] += 1`;
   - Kahn 队列按 DefinitionId 初始确定性顺序处理 `incoming == 0` 的定义：对每个 child
     occurrence 行 `totals[child] += totals[parent]`，若 child 本地可见
     `visible[child] += visible[parent]`；处理父唯一子边后递减 `incoming` 并入队;
   - 处理数 != `live_definitions` 时防御性返回 `DepthExceeded`.
4. **溢出安全**: 所有计数用 `u64::checked_add`，溢出返回新增
   `AssemblyError::CountOverflow` 而非回绕/饱和；`incoming` 溢出同样映射该错误.
5. **首现顺序**: 显式栈 DFS 从根 occurrence 逆序入栈、沿 children 插入顺序访问、visited
   去重记录定义首次访问顺序；与展开树中定义首次出现顺序一致，不展开重复路径.

## 与参考的分歧

- brepkit/cadrs 均基于完整 occurrence 展开后统计；本仓用定义图 DP 达到
  O(定义数 + 出现行数)，支持巨大共享结构而不物化路径.
- 不引入 cadrs BOM 的列模板/排除/质量/CSV 等应用层功能，仅提供内核级原始用量事实.
- 不提供 structured BOM 的 per-parent quantity/行 key；留待上层按定义 children 与
  usage 组合或后续扩展.

## 后续

- 如需应用层 BOM：基于 `definition_usage` + `Metadata` 生成行/编号/导出.
- 可按需增 `parent_usage`/`definition_usage_of` 单定义查询 (当前全量 O(defs+rows)).
- 待与可见性统一：`world_bounds` 是否增加 visible 版本；空间索引隐藏切换避免重建.
