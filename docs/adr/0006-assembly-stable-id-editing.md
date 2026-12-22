# ADR 0006: 装配编辑的稳定 ID 与删除语义 (Tombstone Arena)

- 日期: 2026-12-21
- 状态: 已采纳并实现
- 相关需求: L-01 L-03 L-04 L-05, C-09 (会话局部性), 5.3 确定性
- 相关代码: `crates/ocad-assembly/src/{assembly.rs, error.rs}`, `crates/ocad-assembly/tests/editing.rs`

## 问题

此前 `Assembly` 用 `Vec<Definition>`/`Vec<Instance>` 以索引为 ID，没有删除 API；
若直接 `Vec::remove` 会导致后续 ID 前移，破坏 `SpatialIndex` 路径、调用方引用与
STEP 映射字节。需要现在确定稳定 ID 与删除语义，避免后续编辑/会话片返工。

## 调研 (规则 6, 只读)

完整表格见 `docs/competitor-survey.md` §14：

- **scx** (`temp/scx/data/docs/01-architecture.md:477-483, 1450-1465, 1500-1505`;
  `07-conventions.md:500-535`): dense `u32` IDs never reused; `Arena<T> = Vec<Option<T>>`;
  删除槽留 `None`; 压缩是显式 `Brep::compact() -> (Brep, IdMap)`; stored form keeps ids.
- **cadrs** (`cadrs_core/src/assembly/instances.rs:25-220`; `commands.rs:203-280`):
  `remove`/`retain` 按 ID 保留其他实例; `DeleteInstances` 校验 ID 后删除，其他实例 ID 不变;
  其无共享定义，删子装配出现会删内部出现。
- **popkern** (`popkern-assembly/src/assembly.rs:56-90, 340-470`): 追加式 Vec，
  `InstanceRef` 因实例从不重排而稳定，无一般删除.
- **brepkit** (`crates/operations/src/assembly.rs`): 仅添加与查询，无删除接口.

## 决定

1. Arena 改为 `Vec<Option<Definition>>` / `Vec<Option<Instance>>` 并维护
   `live_definitions` / `live_instances`; `definition_count`/`instance_count` 返回存活数量;
   读取 `definition`/`instance` 通过 `Option::as_ref` 返回 `Unknown*`; ID 单调分配且永不复用.
2. `remove_instance(id)`: 从根列表或父定义子列表移除（保持其余兄弟顺序），槽置 `None`;
   重复删除/已删 ID 的访问（含 `world_transform` 路径）返回 `UnknownInstance`.
3. 删除共享子装配出现只解除该出现 link，共享定义及其内部子出现保留，其他出现继续工作.
4. `remove_definition(id)`: 任一 live 出现引用时返回新错误 `DefinitionInUse(id)`;
   否则克隆并移除其拥有的子出现行（指向的子定义保留），再置 `None` 并递减计数.
5. 新增 `set_definition_metadata` 与 `clear_part_bodies`（保留 bounds/metadata，仅清几何体槽）;
   其余 setter 访问 `Some` 槽并返回 typed 错误.
6. `visit_placed` 只遍历 live 槽；深度守卫用 live 定义数；删除引起条目集合变化时
   `SpatialIndex::update` 走 `Rebuilt`.

## 与参考的分歧

- 不提供 `compact`/IdMap：本仓编辑片暂未需要内存回收，保留槽位保证 ID 稳定；后续如需
  可参考 scx 显式压缩.
- cadrs 删除子装配出现会级联删内部出现；本仓定义树共享，删除出现只删除该出现行，
  定义内容保留给其他出现.

## 后续

- 显式 compaction 与已删槽计数存储（若会话长生命周期导致墓碑过多）.
- reparent/重排与自动空间索引失效通知.
