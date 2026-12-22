# ADR 0001: 装配结构与层级变换的数据模型

- 日期: 2026-12-21
- 状态: 已采纳, 第一片实现 (ocad-assembly)
- 相关需求: 4.6 L-01..L-06, 5.1 大型装配体, 5.2 装配结构可用/内存, 第 6 章规则 1/4/13
- 相关代码: `crates/ocad-assembly`, `crates/ocad-math/src/transform.rs`

## 问题

`ocad-assembly` 是内核 crate, 承担大型装配体的数据模型与空间查询. 第一片要回答:

1. 原型/实例如何分居, 才能让 10 万级实例 (后续千万级) 不复制几何, 且实例只存变换?
2. 嵌套子装配怎么表示, 才能共享子装配结构而不是把展开后的每一条出现都存成独立记录?
3. 遍历、世界变换查询和包围盒聚合如何做到不依赖递归 (L-02)?
4. 结构先加载、几何按需加载 (L-04) 在纯计算内核里怎么留接口?
5. 名称、颜色、编号等元数据 (L-06) 放在哪一层, 不把热路径实例记录撑大?
6. 哪些数据模型约束在构造时就要拒绝 (环、非子装配父节点、未知 ID)?

## 调研 (规则 6, 只读)

只读快照: `temp/face-window-survey/repos/{popkern,brepkit,cadrs,geop,Workpiece}`,
`temp/oss-ssi-survey/data/geop`, `temp/wp0.5-pcurves-refs/truck`,
`temp/face-window-survey/repos/solidcore`, `temp/scx/data/docs`.

| 项目 | 数据模型 | 可借鉴 | 不照搬 |
|---|---|---|---|
| **popkern** | `popkern-assembly/src/assembly.rs:14-100`: `DefinitionId(u32)` + `DefinitionContent::{Part(Model), Assembly(Vec<Instance>)}`, `Instance { name, definition, placement, visible }`; 根 `root: Vec<Instance>` | 原型/实例严格分离; 定义共享, 几何只在 `Part` 里; 构造时 `check_acyclic` (`assembly.rs:395-407`); STEP 导入把单根装配的出现提升为顶层 (`step_import.rs:99-200`), 自带几何+子件的产品拆成原点处的 part | `tree.rs:114-165` 的 `expand` 是递归的 (L-02 要求遍历不依赖递归); 每个实例 `name: String` 直接内嵌; 仅接受刚体 (`placement.rs:23-120`) |
| **brepkit** | `crates/operations/src/assembly.rs:25-140`: 扁平 `components: Vec<Component>` + `ComponentId(usize)` + `parent/children` + 共享 `SolidId`; `roots: Vec<ComponentId>` | 32 位/索引式 ID; 实例共享同一几何句柄; `placed_components` (`:177-198`) 用显式栈迭代, 根到叶先序; `world_transform` (`:148-160`) 沿父链循环; BOM (`:224-238`) 按几何去重计数 | 每个父子路径都展开成独立 component 行, 子装配复用时会重复存行; `Component.name: String` + `Vec` per node 不如定义树紧凑; 包围盒测试依赖紧致形体包围盒, 本片先接受调用方提供的局部包围盒 |
| **cadrs** | `crates/cadrs_core/src/assembly/mod.rs:292-354`: `Instance` 独立实体, 含 `Pose`/隐藏/固定/抑制等; `instances.rs:25-180`: 实例列表按 `PIECE = 1024` 分块 `Arc<Vec<Instance>>`, 写时复制 + 首次查找建 ID 索引; `structure.rs:60-180` 展开子装配 occurrence | 面向百万实例的分块共享与 ID 索引思想; 实例与定义/来源分离; 抑制/可见标志与几何分开 | cadrs 是应用文档层, 带 mate/求解/BOM 设置, 本内核不引入约束求解; `Pose` 为 3x3+平移; 每实例带 UUID, 内核用稠密 u32 ID 更省 |
| **truck** | `truck-assembly/src/assy.rs:7-49`: 通用 DAG, 节点 `NodeEntity<Shape, NodeAttrs>`, 边 `EdgeEntity<Matrix, EdgeAttrs>`, `Assembly = Dag<...>`; `dag.rs:189-250, 656-712` 路径与 `maximal_paths_iter` | 边携带父子变换; DAG 能自然表达共享子图 | 通用图 API 不直接表达“定义/实例”两分, 遍历/迭代器和属性模型偏通用; 装配的业务约束需上层自行补 |
| **geop** | `ops/geop-ops-model/src/placed/mod.rs:114-200`: `Located`/`Placed` 引用程序文件的实例, `placed_parts` 汇总; `core/geop-core-program/src/placed.rs` 保存实例 placement/file/inputs; `ops/geop-ops-assembly` 负责 mates/拖动/爆炸 | 实例只读引用原型, 多处共享同一绘制结果 (几何不随实例重复); 装配约束留在 ops 层 | 应用/程序层设计, 强绑定参数化程序文件; 装配配合约束归应用层 (需求已确认), 内核只要结构与查询 |
| **SolidCore / scx** | `solidcore-record/src/step/product.rs:75-90, 1149-1190`: `ProductStructure` 扁平向量 + 实体 id 序索引, `MAX_ASSEMBLY_DEPTH=32` / `MAX_VISITS=100_000`; `solidcore-ops/src/step_assembly.rs:26-120`: `placed_bodies` 从产品结构展开带世界矩阵的 `PlacedBody`; scx 文档 `01-architecture.md:102, 561` 把 `step_assembly` 放在 `scx-step`, 内核用 `Brep`/`Placed { body, frame }`, 未设独立 assembly crate | 扁平向量 + 索引的数据布局; 展开有显式深度/访问数上限, 防恶意/指数展开; 装配结构属于读取/转换层, 内核只提供 body/frame 与展开 | SolidCore 的 `MAX_VISITS=100_000` 低于本仓 5.1 的 10 万实例目标余量, 后续需要按配置上限而不是硬编码; `expand` (`product.rs:1165-1190`) 递归, 本仓改用显式栈 |
| **OCCT** | XCAF/OCAF 文档层用 `XCAFDoc_ShapeTool` 的 label 树 + 原型/引用, `STEPCAFControl` 读写装配; OCCT 8.0 `BRepGraph` 把产品/实例模型带入内核表示; 空间查询有 `BVH`/`BRepBndLib` | 原型只定义一次、出现用位置引用; 元数据 (名称/颜色/层) 挂在产品/出现上; 子装配共享 | OCCT 的 label/文档模型重量级, 与内核纯计算和无 I/O 规则不符; 本仓用稠密索引和显式 `Assembly` |

### 调研结论

1. **定义树 + 共享原型是共识**: popkern、OCCT、STEP 产品结构都把“定义”与“出现”分开,
   子装配定义只存一份, 展开时才按出现路径产生世界变换. brepkit 的扁平组件更简单但每路径
   重复存行, 不利于子装配大量复用的场景.
2. **紧凑存储靠平铺数组与 32 位 ID**: brepkit、SolidCore、cadrs 都以索引/句柄引用实体;
   cadrs 的 1024 分块共享是以后支持会话撤销时的优化方向, 第一片先保持平铺 `Vec` +
   不可变 ID.
3. **遍历必须显式栈**: popkern 和 SolidCore 的展开都是递归; 本仓 L-02 明确要求遍历不依赖
   递归, brepkit 的显式栈遍历是直接参照.
4. **几何按需加载**: popkern 的 `flatten`/`parts_cache` 只在需要时读取/构建定义几何;
   内核里对应“定义持有可选几何槽位, 由调用方 (STEP/会话) 填充”, 不在 `ocad-assembly` 做 I/O.
5. **约束与校验在构造时做**: popkern 的 `place` 会拒绝环和重复兄弟名; SolidCore 在读入时
   限制深度/访问数. 本片在 `place` 时迭代检查环与父定义类型, 不引入应用层的 mate 求解.

## 决定

### 1. 定义树: `Definition` 与 `Instance` 分表

- `DefinitionId(u32)` 索引 `Assembly::definitions: Vec<Definition>`, ID 稠密、单调、不复用.
- `InstanceId(u32)` 索引 `Assembly::instances: Vec<Instance>`, 每个出现行只存一次.
- `Definition` 两种内容:
  - `Part`: 持有可选 `Body` 几何和可选局部包围盒 (由调用方提供), 同一零件的多个实例复用这一份;
  - `Subassembly`: 只持有子出现 `Vec<InstanceId>` 与元数据, 不直接持有几何.
- `Instance` 字段: `definition: DefinitionId`, `parent: Parent`, `transform: Rigid3`,
  `visible: bool`, 可选 `Box<Metadata>`. `parent` 为 `Root` 或 `Definition(DefinitionId)`;
  `Assembly::roots: Vec<InstanceId>` 保存顶层出现顺序, 定义内 `children` 保存兄弟顺序.
- 递归放置检查: `place` 沿目标定义的子出现迭代 DFS, 若到达父定义自身或目标包含父定义
  则返回 `AssemblyError::Cycle`, 在写入前拒绝, 不留半成品.

### 2. 变换: 复用 `ocad_math::Rigid3`

- 实例局部变换用 `ocad_math::Rigid3` (`p' = t + R p`), 与建模 `ocad_build::transformed_body`
  和 STEP 侧的刚体路径一致.
- `ocad_math::Rigid3` 补 `compose` (`self ∘ inner`) 与 `inverse` (正交旋转转置 + `-Rᵀt`),
  避免各层重复写矩阵.
- 世界变换按 `world = world.compose(&instance.transform)` 从根向下组合; 第一片只支持刚体,
  与 ocad-step 当前对缩放/非正交出现的拒收策略一致. 后续若要接入 STEP 的
  `Similarity3` 缩放, 在同一位置扩展为相似变换类型, 不影响定义树/索引结构.

### 3. 遍历: 显式栈, 先序, 路径用 ID 切片

- `Assembly::visit_placed` 使用 `Vec<Step>` 显式栈, 不递归; 先序输出根及子出现,
  兄弟按插入顺序.
- 回调参数 `PlacedInstance` 暴露 `path: &[InstanceId]` (路径切片复用同一个 `Vec`),
  `world: Rigid3`, 实例与定义的引用, 不要求为每一行分配路径对象.
- `Assembly::world_transform(&[InstanceId])` 按路径迭代组合, 校验首项在根、后续父节点
  与前一实例定义一致.
- 便利方法 `placed_parts()` 把叶零件展开成 `Vec<PlacedPart>` 供小规模查询/测试;
  大规模路径走回调或后续空间索引, 不强制物化展开结果.

### 4. 按需几何与元数据

- `Part` 定义上的 `geometry: Option<Body>` 与 `bounds: Option<Bounds>` 由调用方通过
  `set_part_geometry` / `set_part_bounds` 填充; 结构可以先建好 (L-04).
- `Metadata { name, number, description, colour }` 用于定义和可选实例; 因为由 STEP 导入的
  名字/颜色/编号是数据而非几何, 放在 `ocad-assembly` 的元数据结构中; 未来的渲染/会话
  直接读取, 不反向依赖 `ocad-step`.
- 局部包围盒由调用方提供 (避免在本片引入通用 Body 紧致包围盒算法); `world_bounds` 只做
  已提供包围盒的旋转后 AABB 并集, 作为后续空间索引 (L-05) 的输入.

## 与参考的分歧

- **递归**: popkern `tree.rs:126-165`、SolidCore `product.rs:1165-1190` 用递归展开;
  本仓用显式栈 (brepkit `assembly.rs:177-198` 的形态), 满足 L-02 且不受栈深度限制.
- **ID 与存储**: OCCT/cadrs 的出现有 UUID/label; 本仓用稠密 `u32` 索引, 与需求 K-01/
  L-03 的 32 位标识一致.
- **变换校验**: popkern 在 `from_matrix` 做正交性/镜像拒绝; 本仓的 `Rigid3` 由上层
  (STEP 帧解析) 保证刚体, 第一片不重复做容差校验; 若后续从外部矩阵导入, 在导入边界
  增加类型化校验.
- **既有几何数据模型**: 本片没有把 `ocad-step` 的产品结构直接搬进内核库; 后续由
  `ocad-step` 的装配适配层转换为本 `Assembly` (保持 `ocad-assembly` 不依赖 STEP).

## 后续

- L-05 空间索引: 基于 `PlacedPart` + 局部包围盒构建装配级 BVH, 支持视锥/盒查询与射线拾取.
- L-04 流式接入: `ocad-step`/会话按需把 `Body` 和局部包围盒填入 part 定义, 并保留
  “结构先可用”的增量接口.
- 元数据与 STEP 对接: 把 `ocad-step::metadata` 的产品/出现名称、颜色、编号映射到
  `Metadata`.
- 编辑与撤销: 定义/实例的增删改、分块共享 (cadrs `InstanceList` 方向) 和 ID 不复用规则.
