# 求交机相位参考 (OCCT 逐相位 DS 摘要真值)

**出处 (采集协议见 tech-selection §27.9)**:
- 对齐对象: OCCT 83f9abe947 (V8_0_2 源码树, Release ninja 构建, 安装前缀
  ~/works/OCCT-install), 相位插桩 (DUMP_PF_STAGE, 15 相位边界,
  env 门控 RCAD_DUMP_PIPELINE, 嵌套求交机抑制) 由采集会话临时部署,
  采集后已还原;
- 采集工具: rcad-pro e9372831 tools/occt-bool-runner
  pavefiller_stage_dump (只读运行, 工具代码不入本仓);
- pattern 源: rcad-pro tests/pavefiller_patterns.json (81 案矩阵);
  实采 77 案 = 全量 81 − 3 BREP_FILE (采集器将其静默退化为单位盒,
  真值失真, 剔除) − 1 采集器自身 analytic 过滤;
- schema: patterns[].stages._files[] = {file, data}, data.ds 含
  counts (nV/nE/nF/nSource/nNewV/nNewE) / 顶点表 (坐标+容差, 前 20) /
  interf 六类计数与逐对索引 / curves.nIC / split.nPB /
  face_info 逐面 (pbIn/pbOn/pbSc/nAV/nVIn/nVOn) / edge_pb 逐边
  (nPB + 退化标记);
- 已知限制: 顶点表截断 20; 采集器 phase 序计数跨案累加 (按 stage
  名对账, 不按 seq); meta 内含本机绝对路径 (仅历史记录用)。

**用途**: 切片 1 起, ocad 分割总表的 stop-after 相位摘要与本文件
逐相位逐字段对账 (计数全等; 顶点坐标/容差按 §20 分层)。

**当前对账白名单** (随切片增长, 见 §27.7):
- 切片 2 已点亮: 解析案 (`spline: false`, 44 案) 全部五站
  (Init/Prepare/Vv/Ve/Ee); spline 案 (33 案, 参考经 nurbsconvert
  采集) 只对账几何盲站 (Init/Prepare), 容差敏感站 PENDING 至样条
  支持落地 (pf_staged.rs 的 GEOMETRY_BLIND 门控)。对账字段 = counts
  五项 + 六类干涉计数 + nIC + nPB (nSource 除外 = wire 行分歧);
  更细粒度: 本文件各站 `interf_pairs` (逐对索引) 与 `edge_pb`
  (逐边段数) 可支撑超越计数的对账, 随后续切片启用。
