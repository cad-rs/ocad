# Builder 分阶段测试参考 (OCCT BOPAlgo_BOP 10 阶段快照真值, 77 模式)

**出处 (只读事实采集, 规则 6)**:
- 采集环境: OCCT 8.0.2 源码树 (`83f9abe947`, 本机 `~/works/OCCT`), 临时向
  `BOPAlgo_BOP.cxx::PerformInternal1` 插入十个 `DUMP_STAGE` 调用并引入
  `pipeline_dump.h` (同时落 `dump_ds_snapshot` 的 DS 摘要与
  `dump_builder_result` 的唯一 TShape 结果计数), 只重编 TKBO Release;
  采集完成后源码已还原并重编干净的 TKBO.
- 采集驱动: 本仓外部临时脚本 `builder_dump_full.cpp` (不入仓, 基于
  rcad-pro/rocct `tools/occt-bool-runner/builder_stage_dump.cpp` 与
  `stage_dump_common.h` 的全 81 模式构造/变换/逐操作数 nurbsconvert 语义),
  对 `pavefiller_patterns.json` 的 81 个模式跑 BOPAlgo_BOP 的
  FUSE/CUT/COMMON, 自动跳过 4 个 `has_brep` 模式, 得到 **77 模式 × 3 操作
  × 10 阶段 = 2310 条**完整快照 (无 `_error`).
- 与旧参考对照: 旧 rcad-pro `db5f058d7:tests/builder_stage_ref.json` 的
  25 个模式 (P002..P029 子集) 750 条快照与本文件对应 750 条逐字段完全一致
  (DS 计数 + 结果 BRep 计数), 证明全 77 模式采集沿用同一协议。
- DS 冻结校验: 77 案 × 3 操作的冻结 DS 计数 (nV/nE/nF/nPB/nIC/interf.FF)
  与本仓 `pavefiller_ref/pf_ref.json` 的 `after_MakePCurves` 和
  `after_ProcessDE` 逐案全等.
- 模式集: 本文件 `patterns` 为 77 个非 BREP 模式 (与 `pf_staged.rs` 的
  `PATS` 一一对应); fixture 构造采用与 `pf_staged` 相同的原语、变换序列
  和逐操作数 nurbsconvert (几何级/标志级语义).
- schema (紧凑投影): `patterns[].ops[FUSE|CUT|COMMON].stages[].data` 含
  `stage` (十阶段名) 与 `ds.{counts, interf, curves, split}`; 同级 `result.brep`
  为 `{V,E,F,Shell,Solid,Comp,CompSolid,total}`. 原始逐阶段 dump 中的
  顶点表/面册/边册与交互对已裁剪 (Builder 分阶段断言不需要).
- 阶段序: `after_FillImagesVertices`, `after_FillImagesEdges`,
  `after_BuildResultWire`, `after_FillImagesFaces`,
  `after_BuildResultShell`, `after_FillImagesSolids`,
  `after_BuildResultCompSolid`, `after_FillImagesCompounds`,
  `after_PrepareHistory`, `after_PostTreat`.

**用途**: `ocad-modeling/tests/builder_staged.rs` 逐案逐操作逐阶段对账;
`cargo xtask gen-builder-tests` 从本文件生成静态期望表
(`builder_stage_expect.rs`).
