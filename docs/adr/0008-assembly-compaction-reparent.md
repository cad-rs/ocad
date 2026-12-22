# ADR 0008: 装配 Reparent/Reorder 与显式 Compaction

- 日期: 2026-12-21
- 状态: 已采纳并实现
- 相关需求: L-01 L-02 L-03, C-09
- 相关代码: `crates/ocad-assembly/src/{assembly.rs, ids.rs}`, `crates/ocad-assembly/tests/editing.rs`

## 问题

ADR 0006 引入墓碑槽位与删除后, 还缺:
1. 把实例移动到另一父定义/根或在同父重排, 且保持实例 ID;
2. 墓碑累积后显式压缩回收槽位, 并给出旧→新 ID 的映射供调用方更新引用.

## 调研 (规则 6, 只读)

完整表格见 `docs/competitor-survey.md` §16:

- scx `01-architecture.md:477-485, 1450-1465, 1500-1505` / `07-conventions.md:500-535`:
  `Vec<Option<T>>` 墓碑, ID 永不复用, `Brep::compact(&self) -> (Brep, IdMap)` 显式压缩;
- cadrs `assembly/{structure.rs, commands.rs}`: 子装配重组命令保持 ID 与世界位置, 是一个
  撤销步骤; 未见统一 compaction + IdMap;
- popkern `assembly.rs`: `InstanceRef` 依赖实例从不重排, 无移动/压缩 API.

## 决定

1. `move_instance(instance, parent, index)`:
   - 目标 `Parent::Definition(container)` 必须是 subassembly, 且不得构成环
     (`container == definition || reaches(definition, container) -> Cycle`);
   - 从旧父/根 detach, attach 到目标列表 `index.min(len)` 插入, 更新 `Instance.parent`;
   - 实例 ID 不变, 不创建/删除行; 兄弟顺序按列表插入结果确定.
2. `reparent_instance(instance, parent)` append 到末尾; `reorder_instance(instance, index)`
   保持父不变重排; 三者共用 detach/attach helper.
3. `compact(&mut self) -> IdMap`:
   - 只保留存活槽, 按原相对顺序重分配稠密 ID;
   - 重写 `Instance.definition`、`Instance.parent`、所有 `Subassembly` children 列表与
     `roots` 中的旧 ID;
   - 返回 `IdMap` (`definition`/`instance`/`is_identity`); 之后新分配 ID 从压紧后的长度
     开始; 旧 ID 在压缩后的语义由 `IdMap` 翻译, 不做隐式迁移.
4. 压缩/移动/重排改变路径或定义顺序时, `SpatialIndex::update` 走 `Rebuilt`.

## 与参考的分歧

- 不实现 cadrs 的“移动后保持世界位置”应用层语义; 本层只改结构, 世界位置保持由会话命令
  调整 transform.
- `compact` 原地修改并返回 `IdMap`, 不保留墓碑计数存储 (scx 存档会写计数); 后续会话
  保存格式再决定是否记录.

## 后续

- 会话层的 move/reparent 命令 (保持世界位置/撤销/命名迁移).
- 压缩后的外部引用迁移工具与会话快照交互.
