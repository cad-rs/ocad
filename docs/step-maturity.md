# STEP 能力成熟度台账 (对标目标: OCCT 同等成熟度)

> 依据: requirements §7 (STEP 读写全自研, 功能对标 OCCT 8.x, 测试对标 OCCT DRAW 测试网格) + 2026-12-17 决定 (STEP 目标定为 OCCT 同等成熟度: 含 tessellated / PMI / annotation / kinematics / FEA 全 schema 域, 不再以"超范围"排除).
> 更新: 每片落库时改下表数字并在底部"更新记录"加一行; 覆盖报告由 `cargo xtask step-corpus coverage` 随时重生成, 台账中的实体清单以工具报告为准、本文只摘要.

## 1. 复现与跟踪

```sh
# 实体覆盖 (逐关键字计数 × 读写支持分类; 报告写主语料 report/)
cargo run -q -p xtask -- step-corpus coverage --occt          # → report/step_coverage_occt.tsv
cargo run -q -p xtask -- step-corpus coverage --nist --dir <语料目录>  # → report/step_coverage_nist.tsv
cargo run -q -p xtask -- step-corpus coverage --dir <语料目录>          # 主库 → report/step_coverage_repo.tsv
# 读写质量 (逐件)
cargo run -q -p xtask -- step-corpus import --occt
cargo run -q -p xtask -- step-corpus pmi --occt        # → report/pmi_occt.tsv
cargo run -q -p xtask -- step-corpus pmi --nist --dir <语料目录>  # → report/pmi_nist.tsv
cargo run -q -p xtask -- step-corpus annotation --occt   # → report/annotation_occt.tsv
cargo run -q -p xtask -- step-corpus annotation --nist --dir <语料目录> # → report/annotation_nist.tsv
cargo run -q -p xtask -- step-corpus geometry --occt     # → report/geometry_occt.tsv
cargo run -q -p xtask -- step-corpus geometry --nist --dir <语料目录>  # → report/geometry_nist.tsv
cargo run -q -p xtask -- step-corpus feature --occt      # → report/feature_occt.tsv
cargo run -q -p xtask -- step-corpus feature --nist --dir <语料目录>   # → report/feature_nist.tsv
cargo run -q -p xtask -- step-corpus fea --occt          # → report/fea_occt.tsv
cargo run -q -p xtask -- step-corpus fea --nist --dir <语料目录>       # → report/fea_nist.tsv
cargo run -q -p xtask -- step-corpus kinematics --occt   # → report/kinematics_occt.tsv
cargo run -q -p xtask -- step-corpus kinematics --nist --dir <语料目录> # → report/kinematics_nist.tsv
cargo run -q -p xtask -- step-corpus mapping --occt     # → report/mapping_occt.tsv
cargo run -q -p xtask -- step-corpus mapping --nist --dir <语料目录>  # → report/mapping_nist.tsv
cargo run -q -p xtask -- step-corpus write-roundtrip --occt
cargo run -q -p xtask -- step-corpus write-roundtrip --occt --assembly
cargo run -q -r -p xtask -- step-heal --corpus --occt --dir <语料目录>   # release 构建 ~5 分钟
```

分类台账在 `xtask/src/step_coverage.rs` 的四张表 (READ / GAP / IGNORE / WRITE) + 前缀规则
(OCCT 语料 336 件全解析后仅 `bug32314_corrupted.stp` 的 3 个损坏关键字单列 `UNCLASSIFIED` (carrttesian_point / oriztztjented_e56ue56dge / rth, 属损坏噪声不进台账), NIST 与主库语料全部实体已归类; 出现新的未分类关键字时工具会单列 "UNCLASSIFIED (extend the ledger)")。
状态含义: **Read** = 读侧已支持 (几何/拓扑/装配/单位/样式/结构); **Gap** = 存在即丢失 (几何/结构损失);
**Ignore** = 设计上跳过的非几何管理/呈现元数据; **Unknown** = 待分诊。

## 2. 当前基线 (2026-12-18, `0.102` 收尾片后)

### 2.1 语料规模与实体分类

| 语料 | 文件 | 解析 | 实体实例 | 不同关键字 | Read | Gap | Ignore | Unknown |
|---|---|---|---|---|---|---|---|---|
| OCCT 336 件 | 336 | 336 | 19502 | 407 | 14852 / 296 | 0 / 0 | 4647 / 108 | 3 / 3 |
| 主库 27 件 | 27 | 27 | 996 | 78 | 844 / 67 | 0 | 152 / 11 | 0 |
| NIST 33 件 | 33 | 33 | 3291 | 244 | 2549 / 177 | 0 / 0 | 742 / 67 | 0 |

### 2.2 质量门 (逐件)

| 门 | 结果 |
|---|---|
| OCCT import | bodies **710** built / 2 failed (bug31292 缺 vertex / bug32314 损坏缺 face 记录); sheets 597 / 0 failed |
| 映射读取 (`step-corpus mapping`) | NIST: representation_maps 159 / mapped_items 159 / camera_images 0 / resolved_transforms 147 (0 errors); OCCT: 399 / 375 / 69 / 304 (errors=0, bug32314 损坏语句恢复解析) |
| Annotation 展示读取 (`step-corpus annotation`) | NIST: models 162 / views 56 / cameras 139 / callouts 840 / occurrences 1296 / symbols 16 / leaders 150 / tessellated_curve_sets 4975 / tessellated_geometric_sets 778 / complex_triangulated_surface_sets 1248 / geometry_occurrences 778 / geometry_curves 17793 / geometry_triangles 394596 (0 errors); OCCT: models 154 / cameras 65 / callouts 186 / occurrences 930 / texts 219 / composite_texts 23 / symbols 294 / associations 38 / drawings 86 / tessellated_curve_sets 6084 / tessellated_geometric_sets 150 / complex_triangulated_surface_sets 69 / geometry_occurrences 150 / geometry_curves 6084 / geometry_triangles 3510 (errors=0) |
| CSG/线框/表示读取 (`step-corpus geometry`) | NIST 全 0 (0 errors); OCCT: csg_primitives **4** / boolean_results **4** / circular_closed_profiles **3** / connected_edge_sets **34** / edge_based_wireframe_models **4** / wireframe_representations **24** (errors=0) |
| Feature/history 读取 (`step-corpus feature`) | NIST: constructive_geometry_representations 22 / constructive_geometry_relationships 22 / feature_shape_aspects 23 / apll_points 473 其余 0 (0 errors); OCCT: constructive_geometry_representations 10 / constructive_geometry_relationships 9 / feature_component_definitions 9 / feature_relations 17 / feature_shape_aspects 8 / operation_sequences 2 / imported_reference_elements 2 / functional_history_models 2 / parametric_extrusions 2 / edge_blends 4 / make_from_usage_options 1 / product_formation_relationships 4 / apll_points 0 (errors=0) |
| FEA 读取 (`step-corpus fea`) | NIST: mass_measures 2 其余 0 (0 errors); OCCT: models 3 / model_definitions 3 / data_environments 3 / controls 3 / control_steps 5 / load_processes 5 / control_result_relationships 3 / states 17 / output_request_states 3 / state_relationships 11 / results 3 / result_sub_steps 3 / structural_response_properties 3 / structural_response_representations 3 / nodes 1288 / node_sets 3 / node_groups 6 / coordinate_systems 12 / arbitrary_coordinate_systems 1 / parametric_points 22 / elements 2620 / element_descriptors 5 / element_groups 8 / element_materials 3 / material_properties 7 / material_property_representations 7 / element_geometric_relationships 3 / analysis_items 3 / volume_element_locations 21 / volume_values_and_locations 11565 / volume_variable_values 2310 / boundary_variable_values 16 / freedoms_lists 14 / freedom_coefficients 42 / nodal_freedom_values 1578 / nodal_freedom_actions 2 / constraints 8 / constraint_values 8 / mass_measures 2 (errors=0) |
| Kinematics 读写/语义 (`step-corpus kinematics`) | 两语料 0 记录 (OCCT parts=336 records=0 errors=0; NIST 33/0/0); 合成 fixture 覆盖核心记录/oriented_joint/actuated/range/gear/curve-surface pair/单位换算/复杂实例解码; 新增 `validate`/`analyze`/select 几何与 pair pose 解析/`write_kinematics_step` 读写 round-trip (含 inch 与 external entity) 单测 |
| PMI 语义读取 (`step-corpus pmi`) | NIST 16 件 AP242 PMI: **dimensions 263 (+2 angular) / tolerances 362 / datums 114 / datum targets 21 / annotation planes 842 / shape_aspects 3513 / shape_aspect_relationships 2344 / limits_and_fits 6 / measure_qualifications 212 / value_ranges 0 / tolerance_relationships 42 / item_usages 54 / characterized_items 561** (0 errors); OCCT 336 件: dimensions 40 (+1 value_range) / tolerances 19 / datums 6 / target datums 0 / annotation planes 10 / shape_aspects 856 / shape_aspect_relationships 17 / limits_and_fits 0 / measure_qualifications 14 / value_ranges 1 / tolerance_relationships 0 / item_usages 16 / characterized_items 150 (errors=0) |
| OCCT write-roundtrip (flat) | 0.93 基线 6b68551: **324 clean + 11 no_brep + 1 failed** (计 336 件; 0.86 tessellated 读侧清零 5 件 no_brep; 0.87 修正 trj4 共享 formation 双定义实例化 9→11 体; 唯一失败 bug32314 损坏解析拒收)。**0.94 验证在并行上游 90d5729 (modeling/topoalgo/domain/measure/surface 重构) 上实测 323 clean + 11 no_brep + 2 failed** (新增 `trj3_s1-md-214` volume 1.172e-1 失配; 属上游回归待并行片修复)。**0.95 实测 323 clean + 11 no_brep + 2 failed (仍为 bug32314 + trj3_s1-md-214 volume 上游回归)**;**0.101 清理片复跑 323 clean + 11 no_brep + 2 failed (同 bug32314 + trj3_s1-md-214 volume 5.076e-1)**; **0.102 收尾片实测 325 clean + 11 no_brep + 0 failed (bug32314 语句恢复解析 11/12 solid + trj3_s1-md 投影 Newton 修复)** |
| OCCT write-roundtrip (`--assembly` 树写模式) | 0.93 基线 6b68551: **324 clean + 11 no_brep + 1 failed** (0.87 清零 trj4_s1-ai-214 共享 formation 产品链与 bug31292 丢弃体包围盒; 仅剩 bug32314 损坏解析拒收, 与 flat 完全同水位)。**0.94 在 90d5729 上游回归下实测 324 clean + 11 no_brep + 1 failed (仍仅 bug32314 解析拒收)**; **0.102 实测 325 clean + 11 no_brep + 0 failed** |
| OCCT step-heal (release) | 0.93 基线 6b68551: 660 例 **630 clean / 30 failed** (volume 幅值失配 ×29 + parse ×1; 0.87–0.93 结果不变; 批跑已改 rayon 文件/双注入并行, 0.87 batch 71.5s → 0.88 79.6s → 0.89 86.8s → 0.90 88.6s → 0.91 105.6s → 0.92 69.7s → 0.93 69.1s)。**0.94 在并行上游 90d5729 上实测 660 例 555 clean / 105 failed (batch 69.9s, volume/domain 回归待并行片修复)**; **0.95 实测 660 例 555 clean / 105 failed (batch 94.2s, 同一上游 volume/domain 回归)**; **0.101 清理片实测 660 例 652 clean / 8 failed (batch 89.5s; 修复 outer 推断/样条平面环面积/void 体积幅值/柱锥反向壳奇偶; 剩余 bug32314 parse、bug25415 残差 2.4e-6、trj3_s1-md-214/trj4_s1-ai-214/trj5_s1-in-214 inverted 球面、trj4_s1-tu-214 ×2、trj5_d3-pe-214 inverted)**; **0.102 收尾片实测 661 例 661 clean / 0 failed (batch 47.1s; 球柱面 Green/散度补丁测量、样条投影 Newton、DATA 语句恢复、close_gaps 容差门、曲线识别工作容差、反向注入空格/面界同步翻转全部修复)**; 含 PMI+annotation+mapping+tessellated/CSG/线框/feature/FEA 提取 |
| 主库 flat / NIST flat / assembly / import / heal 56 例 | 27/27 · 33 clean · 27 clean · 0 failed · 56/56 |
| 网格一致性 (`step-corpus mesh`, step-conformance 评分) | 0.103 起文件检查为移植自上游 `step-check` 的规范检查 (`xtask/src/step_check.rs`: 单位/顶点包围盒可达/文件 extent 外扩/解析面 OffSurface/Uncovered); 主库 27×4 = **108/108 pass** (`report/mesh_4tol_20261218.tsv`, file_check 全 pass); NIST 33×4 = 132 行 = **132/132 pass** (`report/mesh_nist_4tol_20261218.tsv`; 44 file_check pass + 88 skip (不跟随放置); 0.104 起单位上下文按承载 B-rep 的 shape representation 选取, `nist_ftc_07_asme1_rd` 孤儿 mm 上下文不再与几何 inch 上下文冲突); 旧 4 no_brep `nist_ftc_08...ap242-e1-tg` 已由 0.86 tessellated 读侧解决 |

OCCT flat/assembly 0 条失败; `bug32314_corrupted.stp` 按语句恢复解析 (3599 记录, 11/12 solids 建出, 缺 face 的坏 solid 丢弃, coverage 3 个损坏未知关键字) + 11 no_brep: 10 仅轴系空 shape rep (`trj4_xr1-*` ×6 /
`xr1-db-214_*` ×4) + 1 仅含无界 LINE 的 GEOMETRIC_CURVE_SET (`bug27333_simple`)。0.86 清零 5 件 tessellated
(`bug33100_window` / `bug33410` / `bug33638` / `bug33661_nist_ftc_08` / `nist_ftc_08`)。
assembly 0.87 起无额外失败 (原 `trj4_s1-ai-214` 共享 formation 双定义与 `bug31292` 丢弃体 bounds 均已清零, 与 flat 完全同水位)。

## 3. 域成熟度矩阵 (对标 OCCT)

| 域 | 状态 | 说明 / 缺口 |
|---|---|---|
| Part 21 语法层 | 成熟 | 流式 lexer/parser、复杂实例、name 槽归一化、DATA 语句级损坏恢复 (`skipped_statements`, 参考 `step.yacc` error 规则; `bug32314` 3599 记录恢复) |
| 解析几何 (线/圆/椭圆/抛物线/双曲线) 读+写 | 成熟 | pcurve 双向, 精确弧长/面积 |
| B 样条曲线/曲面 (with-knots/rational/uniform/quasi/bezier) 读+写 | 成熟 | 写侧只 with-knots 形态 (语义等价) |
| 解析面 (平面/柱/锥/球/环面含自交/退化环面) 读+写 | 成熟 | 0.77 放行自相交环面与 DEGENERATE_TOROIDAL_SURFACE; 0.102 球/柱裁剪补丁体积面积用散度+Green 边界积分 (径向投影/节点分区间 Gauss) 与柱多环 |
| 构造曲面 (回转/拉伸/偏移/窗口) 读+写 | 成熟 | |
| B-rep 拓扑 (MSB/BWV/SBSM、壳/面/环/极点边/缝边/容差抬升) 读+写 | 成熟 | 0.80 端点间隙策略对齐参考; 0.102 样条端点投影按节点采样+Newton 抛光 (闭合高段样条修剪稳定) |
| 单位/精度 | 成熟 | 五制线性单位、角度、不确定度→precision |
| 装配 (NAUO/CDSR/IDT/SRR, CCD 子类型) 读 | 成熟 | 0.79 |
| 装配树写回 (共享定义/occurrence) | 成熟 | 0.82 修嵌套子树/occurrence 标签/几何包围盒/PDS 引用; 0.87 修共享 formation 定义链与丢弃体 bounds; flat/`--assembly` 均 324 clean / 11 no_brep / 1 failed (仅损坏解析) |
| 样式 (颜色/层/名称) | 部分 | fill colour + layer; 其余呈现元数据 Ignore |
| 读侧鲁棒性 (断开环/缺失记录) | 成熟 | 0.83: 断开环回退接受 / 缺 bound 跳过 / 缺记录 solid 丢弃 (参考行为) |
| 修复链 (H-01..H-12) | 成熟 | 语料 661 例 **661 clean / 0 failed** (100%); 0.102 修 `close_gaps` 容差门/曲线识别工作容差/损坏解析/球柱测量等 |
| **松散/线框几何** `geometric_set` `geometric_curve_set` `curve_bounded_surface` `polyline` `composite_curve` `composite_curve_segment` `outer_boundary_curve` `boundary_curve` | 成熟 (0.85) | 读+写: 松散边/点/曲线边界曲面面; 无界 LINE 跳过 (bug27333 仍 no_brep); 无 MAPPED_ITEM 实例变换 |
| **CSG/线框/2D 线框剩余** `connected_edge_set` `edge_based_wireframe_model` `boolean_result` `right_circular_cone/cylinder` `circular_closed_profile` `geometrically_bounded_2d_wireframe_representation` | **读侧完成 (0.93)** | 0.93 结构化记录: CSG 圆柱/圆锥 (position + mm/rad)、布尔结果 (operator + operands)、connected edge set + edge based wireframe model、2D/edge based wireframe representation、circular closed profile; geometry family Read 3444/50 Gap 0, topology Read 2599/16 Gap 0 (OCCT), NIST geometry/topology 原本 Gap 0; 余 wire 合成/CSG 求值/写回与 feature history 片 |
| **装配映射** `MAPPED_ITEM` / `REPRESENTATION_MAP` | **读侧 + 递归实例化 + 写回 (0.90/0.109/0.110)** | 读侧: `REPRESENTATION_MAP`/`CAMERA_USAGE` + `MAPPED_ITEM`/复杂 camera image 结构化记录与 2D/3D `target*origin⁻¹` 变换解析 (assembly family 两语料 Gap 清零: OCCT Read 28, NIST Read 16); 0.109 递归实例化 mapped representation 几何: `definition_bodies` 递归构建 mapped rep 的 solids/shell_models/geometric_sets/tessellated 项并按 `MappingTransform::ThreeD` 放置 (支持嵌套), `definition_bounds` 递归累计并变换包围盒, `instantiated_bodies` fallback 覆盖扩展避免重复未放置副本; 环映射链/带 body 的未解析或 2D 变换返回 `BrepError::Rejected`; 4 单测 (mapped 放置+bounds+fallback/嵌套平移旋转组合/环拒绝/未解析变换拒绝); 语料门不变 (OCCT flat/assembly 325/11/0, OCCT heal 661/661, NIST 33, 主库 27/27, 主库 heal 56/56); 0.110 写回: `write_mapping_step(_with_external)` 保持 `REPRESENTATION_MAP`/`CAMERA_USAGE`/`MAPPED_ITEM` (含复合 camera_image) id 与字段, 由 resolved transform 约束求解重建 2D/3D 放置帧 (最小 id 单位根, 冲突/混合拒收, 3D 按 length_unit 缩放, 2D 参数坐标原始), 无 transform 惰性占位保持 None, 单位上下文必写, external 注入, 字段一致性/位置移位校验; 6 单测 (fixture 全等/inch/external/冲突/字段不一致/空模型); 余 CartesianTransformationOperator3D mapping_target 解析 |
| **Tessellated 几何** `TESSELLATED_SOLID`/`TESSELLATED_SHELL`/`TRIANGULATED_FACE`/`COMPLEX_TRIANGULATED_FACE`/`COORDINATES_LIST` 与标注集合 | **读侧完成 + native 写回 (0.86/0.89/0.91/0.100)** | 读侧: 三角网格转 faceted 平面 B-rep (共享顶点/边; solid/shell/sheet); 0.89/0.91/0.96 补齐 tessellated annotation 集合与 `AnnotationGeometry` 解析 (两语料 Gap 清零); 0.100 增加 native tessellated 写回: `StepWriteOptions.tessellated` 时将 Body 经 `ocad-tess` 网格化为 `TESSELLATED_SOLID`/`TESSELLATED_SHELL` + 共享 `COORDINATES_LIST` + `TRIANGULATED_FACE` (1-based 索引, mm/inch 单位, assembly child/colour 复用现有链路, AP203/非法参数拒绝), 单测 solid/sheet/assembly/inch; 0.106 写出单位角点法向与 `pnindex` 点-法向槽表 (`pnmax`=槽数, `normals` 逐槽单位向量, `pnindex` 映射共享 coordinates_list, triangles 索引槽); 余写回不输出 cubic-bezier 扩展/geometric_link、annotation 展示几何实例化/渲染 |
| **PMI/GD&T** `geometric_tolerance*` `dimensional_*` `datum*` `*_tolerance` `annotation_plane` 等 | **读侧成熟 (0.88/0.92)** | 读侧 0.88: 尺寸 (plus/minus)、几何公差 (复杂实例/修饰符/公差带/基准系统)、datum/target、annotation plane + DMIA 关联; 0.92: 角度尺寸/位置 (`ANGULAR_SIZE`/`ANGULAR_LOCATION` + `AngleSelection` + degree 单位折度)、`LIMITS_AND_FITS` (PLUS_MINUS range 分支并挂 dimension)、`VALUE_RANGE` (item_element 展开, 仅 limits 尺寸保留)、`MEASURE_QUALIFICATION` + qualifier 文本、`GEOMETRIC_TOLERANCE_RELATIONSHIP`、`SHAPE_ASPECT` 及复合/组/全员/datum feature 子类 (simple+complex)、`SHAPE_ASPECT_(DERIVING_)RELATIONSHIP`、`ITEM_IDENTIFIED_REPRESENTATION_USAGE`、`CHARACTERIZED_ITEM_WITHIN_REPRESENTATION`; 修正 plus-minus 偏差上下映射并按 magnitude 取绝对值; **pmi 族两语料 Gap 清零** (OCCT Read 166/31, NIST Read 433/59); 余 PMI 写回与 MeasureQualification 与 complex QRI 互链/qualifier 数值化 |
| **Annotation/Drawing** `draughting_*` `text_*` `symbol_*` `*_callout` `camera_*` 等 | **读侧完成 + 写回 (0.89/0.91/0.96/0.108)** | 读侧 0.89: draughting model/视图相机/视图体/callout 与关系/annotation occurrence/文本与复合文本/符号与目标/leader/字体/drawing 管理记录; annotation family 两语料 **Gap 清零** (OCCT Read 783/56, NIST Read 242/23); 0.91 补齐 tessellated annotation 几何集合记录 (tessellated 族 Gap 清零); 0.96 新增 `AnnotationGeometry` 解析 API (curve set 折线 + complex surface 三角形展开 + repositioned placement 变换; NIST 778 occurrences / 17793 curves / 394596 triangles, OCCT 150 / 6084 / 3510); 0.108 写回: `write_annotation_step(_with_external)` 保持 26 类记录 id 写出 Part 21 (复杂源记录规约规范简单实体形态, extent 合成 `PLANAR_EXTENT`, 数值按模型单位原值, 角色占位/external 注入), 5 单测 (26 类往返全等/复合实例规约/inch 原值/external/空模型拒收); 余 annotation 渲染 |
| **设计特征/参数化历史 (AP242)** `feature_*` `parametric_*` `construction_history_*` `constructive_geometry_*` | **读侧完成 + 写回首片 (0.94/0.105)** | 0.94 新增 `FeatureModel`: constructive geometry representation/relationship、feature component definition、feature component/shape defining/shape aspect associativity relationships、path/hole bottom/centre of symmetry shape aspects、operation sequence、imported reference element、functional parametric history model、parametric extruded face solid、fixed-radius edge blend fillet、make-from usage option、product definition formation relationship、APLL point/with surface; **feature 族两语料 Gap 清零** (OCCT Read 47/18, NIST Read 58/8); 0.105 写回首片: `write_feature_step(_with_external)` 保持 13 类记录 id 写出 Part 21 (单位换算/角色占位/external 注入), 4 单测 (读写往返全等/inch/外部实体/空模型拒收); 余 history 求值与 AP242 专有 7 实体的 schema 级校验 |
| **Kinematics** | **读侧/语义/写回完成 (0.97–0.99)** | 0.97–0.98 完成 15 类记录、oriented_joint、actuated 6 向、pair value orientation select、全部具体 pair/pair-value 的 mm/rad 字段布局与 `step-corpus kinematics` 19 列报告; 0.99 完成 `surface_pair`、复杂实例逐组解码 (pair/pair-value/oriented_joint/rotation_about_direction)、`degrees_of_freedom`/`range_limits`、`validate()` 引用/范围/一致性校验、`analyze()` 图分量/环/空间 Kutzbach signed DOF 与 mobility、select 几何解析 (`resolve_rotation_about_direction`/`resolve_kinematic_orientation`/`resolve_rigid_placement`)、pair value 位姿评估、`write_kinematics_step(_with_external)` ID 保持读写往返; 合成 fixture 8 个 kinematics 单测; coverage 79 关键字, 两语料 0 命中覆盖率不变; 余整场景 link 实例化/渲染 (crate 无渲染器)、复杂实例其他记录类型、writer 外部几何占位替换真实实体文本与高阶 pair 局部位姿 |
| **FEA** `node*` `element_*` `nodal_freedom*` `structural_response_*` 等 | **读侧完成 + 写回 (0.95/0.107)** | 0.95 新增 `FeaModel`: 模型/控制/状态/结果/结构响应、节点/节点集与组/坐标系统/参数点、体单元/描述符/组/材料与材料属性/表示、单元几何关系/分析项、体单元位置与结果值/变量值/边界值、自由度列表与系数、nodal freedom values/action、单点约束及值、mass measure; **FEA 族两语料 Gap 清零** (OCCT Read 90/45, NIST Read 2/1); 0.107 写回: `write_fea_step(_with_external)` 保持 39 类记录 id 写出 Part 21 (typed tensor/select 形式重建, 占位/external 注入, 原值数值), 3 单测 (往返全等/external/空模型拒收); 余 FEA 求解/网格构建 |

## 4. 缺口台账 (按文件命中排序, 来自 `step_coverage_occt.tsv` / `_nist.tsv`)

### 4.1 几何/拓扑 (读侧)

0.85 已把 `geometric_set` / `geometric_curve_set` / `curve_bounded_surface` / `polyline` /
`outer_boundary_curve` / `boundary_curve` / `composite_curve` / `composite_curve_segment` 移入 READ+WRITE;
0.93 补齐 `connected_edge_set` / `edge_based_wireframe_model` / `boolean_result` /
`right_circular_cone` / `right_circular_cylinder` / `circular_closed_profile` /
`geometrically_bounded_2d_wireframe_representation`。**geometry 与 topology 族两语料 Gap 已清零**
(OCCT geometry Read 3444/50, topology Read 2599/16; NIST geometry Read 452/22, topology Read 316/12);
逐关键字明细以 `step_coverage_*.tsv` 为准。

### 4.2 装配机制

| 实体 | OCCT 文件 | NIST 文件 | 族 |
|---|---|---|---|
| `mapped_item` + `representation_map` | 95 | 22 | assembly |
| `camera_image&...&mapped_item&...` (complex) | 23 | — | assembly |

> 语料调研 (0.82): 95 文件出现 MAPPED_ITEM, 但 mapped rep 多为布局/标注/呈现 (parent 多为 DRAUGHTING_MODEL / PRESENTATION_VIEW / 空架 SHAPE_REPRESENTATION), 仅 4 文件在 shape rep 中引用且这些文件已 clean, 14 个 no_brep 的 MAPPED_ITEM 文件本身零 B-rep — 当前无几何丢失。0.90 已落地结构化映射记录与 2D/3D target*origin⁻¹ 变换 (见 tech-selection 0.90), assembly family Gap 清零。

### 4.3 Tessellated / PMI / Annotation / Feature / FEA (顶层实体摘要)

| 族 | OCCT 实例 / 关键字 / 最高文件命中 | NIST 实例 / 关键字 / 最高文件命中 |
|---|---|---|
| geometry | **Read 3444 / 50, Gap 0** | Read 452 / 22, Gap 0 |
| topology | **Read 2599 / 16, Gap 0** | Read 316 / 12, Gap 0 |
| tessellated | 37 / 11 / **Read 37/11, Gap 0** | 83 / 10 / **Read 83/10, Gap 0** |
| pmi | **Read 166 / 31, Gap 0** | **Read 433 / 59, Gap 0** |
| annotation | **Read 783 / 56, Gap 0** | **Read 242 / 23, Gap 0** |
| fea | **Read 90 / 45, Gap 0** | **Read 2 / 1, Gap 0** |
| feature | **Read 47 / 18, Gap 0** | **Read 58 / 8, Gap 0** |
| fea | 90 / 45 / `control_linear_static_analysis_step` 3 | 2 / 1 |
| kinematics | 0 | 0 |

(全量逐关键字明细在 `temp/corpus/step/report/step_coverage_*.tsv`; 表在 `xtask/src/step_coverage.rs`。)

## 5. 后续切片 (优先级)

1. ~~装配树写回质量~~ (0.82 + 0.87 完成; `--assembly` 324 clean / 11 no_brep / 1 failed, 与 flat 一致, 仅剩损坏解析拒收)
2. ~~**composite_curve**~~ — 0.85 已随线框/松散几何片完成 (`GEOMETRIC_SET` / `CURVE_BOUNDED_SURFACE` 边界拆段 + 写回)
3. ~~**MAPPED_ITEM 读侧**~~ (0.90 完成结构化映射记录 + 2D/3D transform, assembly family Gap 清零; 0.109 完成 mapped representation 递归几何实例化 (`definition_bodies`/`definition_bounds` + 嵌套变换 + 环/未解析拒绝 + fallback 覆盖扩展, 4 单测); 0.110 完成映射记录写回 (`write_mapping_step` 约束求解重建放置帧/单位感知/复合 camera_image/external 注入, 6 单测); 余 CartesianTransformationOperator3D mapping_target 解析)
4. ~~**松散几何读+写**~~ (0.85 完成: `GEOMETRIC_SET`/`GEOMETRIC_CURVE_SET`/`CURVE_BOUNDED_SURFACE`/`POLYLINE`/composite/boundary; 0.93 完成剩余 `connected_edge_set`/`edge_based_wireframe_model`/`boolean_result`/`right_circular_cone/cylinder`/`circular_closed_profile`/`geometrically_bounded_2d_wireframe_representation` 结构化读取, geometry/topology 族 Gap 清零; 余 wire 合成/CSG 求值与写回)
5. ~~**Tessellated 几何读**~~ (0.86 完成: `TESSELLATED_SOLID/SHELL` + `TRIANGULATED/COMPLEX_TRIANGULATED_FACE` -> faceted B-rep, 清零 5 件 no_brep; 0.91 完成余下 `complex_triangulated_surface_set`/`tessellated_geometric_set`/`tessellated_curve_set`/`repositioned_tessellated_item` 结构化读取, tessellated 族两语料 Gap 清零; 0.100 完成 native tessellated 写回 `StepWriteOptions.tessellated` -> `TESSELLATED_SOLID/SHELL` + `TRIANGULATED_FACE` + `COORDINATES_LIST`; 0.106 法向/pnindex 写回完成 (单位角点法向去重为点-法向槽表); 余 cubic-bezier/geometric_link 扩展与展示几何实例化)
6. ~~**PMI/GD&T 域读侧**~~ — 0.88 首片 (尺寸/几何公差/基准与基准目标/annotation plane) + 0.92 补齐 (角度尺寸/位置、limits_and_fits、value_range、measure_qualification、tolerance relationship、shape aspect 子类与关系、item usage、characterized item), **pmi 族两语料 Gap 清零** (OCCT Read 166/31, NIST Read 433/59); 余 PMI 写回、MeasureQualification 与 complex QRI 互链/qualifier 数值化
7. ~~**Annotation/Drawing 域**~~ — 0.89 读侧首片完成 (draughting model/视图相机/callout/occurrence/文本/符号/leader/字体/drawing 管理; annotation family 两语料 Gap 清零, OCCT Read 783/56, NIST Read 242/23); 0.91 补齐 tessellated annotation 几何集合记录; 0.96 补齐展示几何解析 (`annotation_geometry`: 曲线集→折线、复杂面集 strip/fan→三角形、repositioned placement 变换; NIST 778/17793/394596, OCCT 150/6084/3510); 0.108 写回完成 (`write_annotation_step` 26 类记录 id 保持/规范简单实体重建/`PLANAR_EXTENT` 合成/角色占位/external 注入, 5 单测); 余 annotation 渲染
8. ~~**Feature/History (AP242)**~~ — 0.94 读侧完成 (constructive geometry、feature components/relations、shape aspects、operation sequence、imported reference、parametric extrusion、edge blend、make-from option、product formation relationship、APLL point), feature 族两语料 Gap 清零; 0.105 写回首片完成 (`write_feature_step` 13 类记录 id 保持/单位感知/external 注入, 4 单测); 余 history 求值与 schema 级约束
9. ~~**FEA 读侧**~~ — 0.95 完成 (全部 45 关键字结构化读取, FEA 族两语料 Gap 清零; 两语料实体 Gap 全清零); ~~**Kinematics schema 读/写/语义**~~ — 0.97–0.99 完成 (15 类记录、oriented_joint、actuated/orientation select、全部具体 pair/pair-value 字段与 mm/rad、复杂实例、surface_pair、validation、mechanism DOF/cycles 分析、select 几何/pair pose 解析、`write_kinematics_step(_with_external)` 读写往返; 合成 fixture+单位+writer 测试, 语料 0 出现); 0.107 FEA 写回完成 (`write_fea_step` 39 类记录 id 保持/类型化 tensor 与 select/external 注入); 余 FEA 求解/网格构建、kinematics 整场景实例化渲染/剩余高阶 pair 位姿/复杂实例其他记录类型
10. **heal 幅值保真 ×29** — 反向源件修复后 |out|≠|ref|
11. **噪声尾** — 0.83 修 3 条 (loop 不连接 trj3_s1-al-214 / record missing bug31292 bug33665) + 0.84 修体积漂移 (`trj5_s1-in-214`, 圆柱面环首母线 u 展开); 剩余 flat 1 条: parse 拒绝 (`bug32314_corrupted` — 多处字节损坏, 拒收保留); assembly 附加 2 条 (trj4_s1-ai-214 / bug31292) 已在 0.87 清零

## 6. 与开源参考的成熟度对照

- cadrs: 唯一同跑 OCCT 数据集; known-bad 38 条 STEP (其中 18 条我们的 flat 往返已 clean, 3 条共同失败, 17 条双方都不行); 无写回验证; PMI/tessellated/kinematics 缺
- springrep/solidcore/brepkit/popkern: 覆盖几何+装配读, 写侧多数无装配树; 仅 springrep/solidcore 有部分复合曲线能力; 无 PMI/tessellated
- OCCT: 全 schema 域 (TKDESTEP 49 包, StepShape 209 / StepGeom 189 / StepBasic 293 / StepRepr 171 / StepDimTol 119 / StepVisual 281 / StepKinematics 172 / StepFEA 130 类), 唯一全面领先

## 7. 更新流程 (每片落库时)

1. 运行 `cargo xtask step-corpus coverage --occt` (及 `--nist`/主库), 更新第 1–4 节数字与缺口清单;
2. 改 `xtask/src/step_coverage.rs` 的 READ/GAP/IGNORE/WRITE 表 (新支持的实体移入 READ; 新增未分类实体归族; 保持 `write_list_stays_inside_the_read_ledger` 测试绿);
3. 跑 `step-corpus write-roundtrip --occt` 与 `step-heal --corpus --occt` (release), 更新第 2.2 节门数字; 读取/细分相关变更另跑 `step-corpus mesh` (主库 27×4 与 `--nist`, release) 更新网格一致性行;
4. 在本节下方"更新记录"追加一行 (日期 / commit / 变更摘要);
5. `cargo xtask ci` 全绿后提交 (tech-selection 新条目记 provenance)。

## 更新记录

| 日期 | commit | 变更 |
|---|---|---|
| 2026-12-17 | `d9ac7e4` | 初版: coverage 工具 + 分类台账 + 三语料零 unknown; OCCT wrt 296/5, heal 634/30; 目标定为 OCCT 同等成熟度 |
| 2026-12-17 | `33c75c1` | 0.82: 装配树写回修复 (嵌套子树/occurrence 标签/几何包围盒/PDS 引用); `--assembly` 215→296 clean, import 691→698/2; MAPPED_ITEM 语料调研注记 |
| 2026-12-17 | `0b9e1be` | 0.83: 读侧鲁棒性 (断开环面接受/缺 bound 跳过/缺记录 solid 跳过); flat 296→299/2, assembly 296→298/3, import 698→699/1, heal 633→636 例 603→606 clean; composite_curve 语料调研并线框片 |
| 2026-12-17 | `52badb3` | 0.84: 面积测量母线起环 u 展开修正; trj5_s1-in-214 flat clean → flat 299→300/1 (唯一剩余 bug32314 损坏拒收), assembly 298/3 不变, heal 636/606/30 不变 |
| 2026-12-17 | `684bf53` | 0.85: 线框/松散几何片 (GEOMETRIC_SET/GEOMETRIC_CURVE_SET/CURVE_BOUNDED_SURFACE/POLYLINE/composite 边界读写 + same_domain 保留松散边/孤立点); flat 300→319 clean / 35→16 no_brep / 1 failed, assembly 298→317/16/3, coverage OCCT read 130→138/gap 158→150, NIST read 72→77/gap 100→95, heal 636→655 例 606→625 clean / 30 failed |
| 2026-12-17 | `b7c7f06` | 0.86: Tessellated 读侧 (TESSELLATED_SOLID/SHELL + TRIANGULATED/COMPLEX_TRIANGULATED_FACE + COORDINATES_LIST -> faceted B-rep, assembly bounds, coverage READ+family); flat 319→324 clean / 16→11 no_brep / 1 failed, assembly 317→322/11/3, NIST flat 32+1 no_brep→33 clean, coverage OCCT read 138→144 / gap 150→144, NIST read 77→82 / gap 95→90, heal 655→660 例 625→630 clean / 30 failed |
| 2026-12-17 | `5291a42` | 0.87: 装配/包围盒尾片 (共享 formation 逐 PRODUCT_DEFINITION 产品记录 + 缺记录体不参与 definition_bounds; trj4 双定义 9→11 体; assembly 322→324 clean / 11 no_brep / 3→1 failed 与 flat 齐平); heal 660/630/30 不变, step-heal 批跑 rayon 并行 batch 71.5s (aecf47b) |
| 2026-12-17 | `592eea0` | 0.88: PMI/GD&T 读侧首片 (PmiModel + 提取器: 尺寸/plus-minus、几何公差/修饰符/公差带/基准系统、datum/target、annotation plane/DMIA; `step-corpus pmi` 命令; coverage 54 关键字入 READ); NIST read 1726→2151 / 82→135, gap 716→332 / 90→39; OCCT read 13575→13742 / 144→173, gap 1036→959 / 144→117; PMI 提取 NIST 261 尺寸/362 公差/114 基准/21 目标/842 平面关联, OCCT 39/19/6/0/10; 几何门不变, heal 660/630/30 不变 |
| 2026-12-17 | `fa78091` | 0.89: Annotation/Drawing 读侧首片 (AnnotationModel + 提取器: draughting model/视图相机/视锥/callout 与关系/annotation occurrence/文本与复合文本/符号与目标/leader/字体/drawing 管理; `step-corpus annotation`; coverage annotation 关键字入 READ + tessellated_annotation_occurrence); OCCT read 13742→14402 / 173→210, gap 959→394 / 117→84; NIST read 2151→2342 / 135→153, gap 332→207 / 39→24; annotation family 两语料 Gap 0 (OCCT Read 783/56, NIST Read 242/23); annotation corpus NIST 162 models/56 views/840 callouts/1296 occurrences/150 leaders, OCCT 154 models/65 cameras/186 callouts/930 occurrences/219 texts/294 symbols/86 drawings; 几何门不变, heal 660/630/30 不变 |
| 2026-12-17 | `e5f0eb8` | 0.90: REPRESENTATION_MAP/MAPPED_ITEM/camera image 映射结构化读取 + 2D/3D target*origin^-1 变换 (MappingModel + step-corpus mapping; assembly family 两语料 Gap 清零, OCCT Read 28, NIST Read 16; shape_representation_with_parameters 入 READ); OCCT read 14402→14638 / 210→218, gap 394→179 / 84→78, ignore 4664→4643 / 110→108; NIST read 2342→2389 / 153→156, gap 207→160 / 24→21; mapping NIST 159/159/0/147, OCCT 399/375/69/304; 几何门不变, heal 660/630/30 不变 |
| 2026-12-17 | `acdd6ac` | 0.91: Tessellated 标注几何集合结构化读取 (AnnotationModel + 提取器: COMPLEX_TRIANGULATED_SURFACE_SET 7 字段 / TESSELLATED_CURVE_SET 3 字段 / TESSELLATED_GEOMETRIC_SET simple+complex / REPOSITIONED_TESSELLATED_ITEM location+repositioned; `step-corpus annotation` 增 3 列; coverage 4 关键字入 READ, tessellated 族两语料 Gap 清零); OCCT read 14638→14648 / 218→222, gap 179→169 / 78→74; NIST read 2389→2432 / 156→160, gap 160→117 / 21→17; annotation corpus 新增 NIST 4975/778/1248, OCCT 6084/150/69; 几何门不变, heal 660/630/30 不变; `cargo xtask ci` 全绿 |
| 2026-12-17 | `fd584d0` | 0.92: PMI/GD&T 读侧补齐 (PmiDimension 角度字段/AngularSelection + ANGULAR_SIZE/ANGULAR_LOCATION + degree 折度; VALUE_RANGE 展开与 only-limits 尺寸保留; LIMITS_AND_FITS + PLUS_MINUS range; MEASURE_QUALIFICATION + qualifiers; GEOMETRIC_TOLERANCE_RELATIONSHIP; PmiShapeAspect simple+complex 子类与 SHAPE_ASPECT_(DERIVING_)RELATIONSHIP; ITEM_IDENTIFIED_REPRESENTATION_USAGE; CHARACTERIZED_ITEM_WITHIN_REPRESENTATION; 修正 plus-minus 上下偏差映射+abs; `step-corpus pmi` 增 8 列); OCCT read 14648→14658 / 222→228, gap 169→159 / 74→68; NIST read 2432→2502 / 160→171, gap 117→47 / 17→6; pmi 族两语料 Gap 0 (OCCT 166/31, NIST 433/59); pmi corpus NIST 263/362/114/21/842 + residual 3513/2344/6/212/0/42/54/561, OCCT 40/19/6/0/10 + 856/17/0/14/1/0/16/150; 几何门不变, heal 660/630/30 batch 69.7s; `cargo xtask ci` 全绿 |
| 2026-12-17 | `adf35f1` | 0.93: 剩余 geometry/topology 结构化读取 (CsgPrimitiveRecord 圆柱/圆锥 position+mm/rad、BooleanResultRecord operator+operands、CircularClosedProfileRecord、ConnectedEdgeSetRecord、EdgeBasedWireframeModelRecord、WireframeRepresentationRecord 2D/edge-based; `step-corpus geometry` 报告; coverage 7 关键字入 READ, geometry/topology 族两语料 Gap 清零); OCCT read 14658→14682 / 228→235, gap 159→135 / 68→61; NIST unchanged 2502/171, gap 47/6; geometry corpus OCCT 4/4/3/34/4/24; 几何门不变, heal 660/630/30 batch 69.1s; `cargo xtask ci` 全绿 |
| 2026-12-17 | `8001342` | 0.94: AP242 feature/history 结构化读取 (FeatureModel + 提取器: constructive geometry representation/relationship、feature component definition/relations、shape aspects、operation sequence、imported reference、functional parametric history model、parametric extruded face solid、edge blend fillet、make-from option、product formation relationship、APLL point/with surface; `step-corpus feature` 报告; coverage 18 关键字入 READ, feature 族两语料 Gap 清零); OCCT read 14682→14727 / 235→251, gap 135→90 / 61→45; NIST read 2502→2547 / 171→176, gap 47→2 / 6→1; feature corpus NIST 22/22/23/473, OCCT 10/9/9/17/8/2/2/2/2/4/1/4/0; `cargo xtask ci` 全绿; 注: 验证基于并行上游 90d5729, OCCT flat write-roundtrip 323/11/2 (trj3_s1-md-214 volume 回归), assembly 324/11/1, heal 555/630/105, 属上游 volume/domain 改动待并行片修复; NIST flat 33 clean, 主库 flat/assembly 27/27 |
| 2026-12-17 | `f3b135e` | 0.95: AP242/AP209 FEA 结构化读取 (FeaModel + fea.rs 39 组记录: 模型/控制/状态/结果/结构响应、节点/组/坐标/参数点、体单元/描述符/组/材料/材料属性、单元几何关系/分析项、体单元位置/结果值/变量值/边界值、自由度/系数/nodal freedom values/action、单点约束/值、mass measure; `step-corpus fea` 报告; coverage 45 关键字入 READ, 两语料实体 Gap 全清零); OCCT read 14727→14817 / 251→296, gap 90→0 / 45→0; NIST read 2547→2549 / 176→177, gap 2→0 / 1→0; fea corpus NIST 2 mass_measures, OCCT 19622 records (nodes 1288 / elements 2620 / volume values 11565 等); `cargo xtask ci` 全绿; 注: 验证基于并行上游 90d5729/e2a64ad, flat write-roundtrip 323/11/2, heal 555/630/105 batch 94.2s 属上游 volume/domain 回归待并行片修复; assembly 324/11/1、NIST 33 clean、主库 27/27 不变 |
| 2026-12-17 | `092377d` | 0.96: Tessellated annotation 展示几何解析 (AnnotationGeometry + MappedFile::annotation_geometry / tessellated_annotation_geometries: curve set 折线、complex surface strip/fan→三角形、repositioned placement frame 变换; `step-corpus annotation` 增 3 列); NIST geometry_occurrences 778 / curves 17793 / triangles 394596; OCCT 150 / 6084 / 3510; coverage 不变 (OCCT 14817/296, NIST 2549/177, Gap 0); ocad-step 130 passed / 3 ignored, xtask 26; `cargo xtask ci` 全绿; 注: 验证仍基于并行上游 90d5729, flat 323/11/2 + heal 555/630/105 batch 86.0s 属上游 volume/domain 回归, assembly 324/11/1、NIST 33 clean、主库 27/27 不变 |
| 2026-12-18 | `809eb74` | 0.97: Kinematics schema 基础读侧 (KinematicsModel + kinematics.rs: link/joint、link/mechanism/state representation、link association/context-dependent link、topology structure plain/directed/network、kinematic property definition/mechanism representation、pair 共性变换+低序 6 DOF 布尔位+子类尾随 values/items/tokens、pair value、pair representation relationship、rotation about direction; 合成 STEP fixture 单测; coverage 新增 kinematics 族 77 关键字入 READ, `kinematic_pair`/`kinematic_pair_value` 等未实现仍为 Gap; 两语料 0 命中, 覆盖率不变 OCCT 14817/296, NIST 2549/177, Gap 0); ocad-step 131 passed / 3 ignored, xtask 26; `cargo xtask ci` 全绿; 注: 验证基于并行上游 90d5729, flat 323/11/2 + heal 555/630/105 属上游 volume/domain 回归待并行片修复, assembly 324/11/1、NIST 33 clean、主库 27/27 不变 |
| 2026-12-18 | `92bfd7d` | 0.98: Kinematics 语义字段/单位补全 (`OrientedJointRecord` + 拓扑 oriented edge; `KinematicActuation` 6 向; curve/surface pair orientation; `KinematicOrientation` RotationAboutDirection/YawPitchRoll select; 按 schema 布局解析全部具体 pair/pair-value 的 length(mm)/angle(rad) 字段: range/gear bevel+helical/screw pitch/curve-surface refs/universal skew/low-order 等; `rotation_about_direction` 转 rad; `step-corpus kinematics` 19 列报告; coverage 78 关键字, 覆盖 OCCT 74 个具体 RWStepKinematics reader 类); 两语料 kinematics 0 记录 (OCCT 336/0/1 bug32314, NIST 33/0/0), coverage 不变 (OCCT 14817/296, NIST 2549/177, Gap 0); ocad-step 132 passed / 3 ignored, xtask 26; `cargo xtask ci` 全绿; 注: 0.98 仅读侧新增, 写回门同 0.96/0.97 实测 (上游 90d5729 volume/domain 回归未变) |
| 2026-12-18 | `1a8920c` | 0.99: Kinematics 域收尾 (surface_pair; parser/GeometryMapper 保留复杂实例 groups 并解码 pair/pair-value/oriented_joint/rotation_about_direction; pair degrees_of_freedom/range_limits; KinematicsModel::validate (引用/必需字段/范围/拓扑 parent 校验) 与 analyze (分量/环/空间 Kutzbach signed DOF/mobility); select 几何解析 resolve_rotation_about_direction/resolve_kinematic_orientation/resolve_rigid_placement 与 evaluate_kinematic_pair_value; 新增 kinematics_write.rs write_kinematics_step(_with_external) ID 保持/单位感知/外部角色占位读写往返; coverage 79 关键字, 两语料 0 命中覆盖率不变); 8 kinematics 单测 + ocad-step 138 passed / 3 ignored, xtask 26; `cargo xtask ci` 全绿; 注: 0.99 仅读/写/语义新增, 语料写回门未复跑, 同 0.96–0.98 实测 (上游 90d5729 volume/domain 回归未变) |
| 2026-12-18 | `7d60ab6` | 0.100: Native tessellated 写回 (`StepWriteOptions.tessellated` + linear/angular deflection: `write_step`/`write_parts`/`write_assembly` 通过 `ocad-tess::tessellate_body` 输出 `TESSELLATED_SOLID`/`TESSELLATED_SHELL` + 共享 `COORDINATES_LIST` + `TRIANGULATED_FACE` (1-based corners, pnmax=点数, normals/pnindex 空, length unit 缩放), `TESSELLATED_SHAPE_REPRESENTATION` 形状表示, assembly/colour 复用现有链路; `WriteError::Tessellation`, AP203/非法 deflection 拒绝; 新增 solid/sheet/assembly/inch/reject 单测); ocad-step 140 passed / 3 ignored, xtask 26; `cargo xtask ci` 全绿; coverage 不变 (OCCT 14817/296, NIST 2549/177, Gap 0); 注: 语料 write-roundtrip/heal 门未复跑, 仍同 0.94–0.99 上游 90d5729 volume/domain 回归水位 |
| 2026-12-18 | `30e48cc` | 0.101: 语料清理片 — `infer_outer_flags` (缺 FACE_OUTER_BOUND 时按投影面积选 outer), 平面 spline/trimmed/offset 环面积 8 点 Gauss 线积分, `solid_volume` outer 符号减 void 幅值, 柱/锥 bound/same_sense 奇偶仅整体反向壳启用; OCCT step-heal 660 例 555/105 → **652/8** (batch 89.5s), write-roundtrip 仍 323/11/2 (bug32314 + trj3_s1-md-214); ocad-step 140/3 ignored, topoalgo 82, healing 56, modeling 29; `cargo xtask ci` 全绿 |
| 2026-12-18 | `5ae59a3` | 0.102: STEP 收尾片 — 球柱补丁体积/面积 (散度+Green 边界积分, 径向单位方向, 柱多环, 节点分区间 Gauss), 样条端点投影节点采样+Newton, DATA 语句级错误恢复 (`skipped_statements`, bug32314 3599 记录/11 体), `close_gaps` 仅显著超容差顶点, 曲线识别改用工作容差 `t.linear`, 反向注入同步面界并容忍空格; OCCT write-roundtrip flat/assembly **325 clean + 11 no_brep + 0 failed**, step-heal **661/661 clean / 0 failed** (batch 47.1s), import 710/2, coverage 19502/407 (Read 14852/296, Ignore 4647/108, Unknown 3/3), mapping/annotation/geometry/feature/fea/kinematics/pmi errors=0; ocad-step 143/3 ignored, topoalgo 84, healing 57, xtask 27; `cargo xtask ci` 全绿 |
| 2026-12-18 | `e81858c` | 0.103: 网格评分文件检查对齐 step-conformance 规范 (移植 `step-check` facts/check 到 `xtask/src/step_check.rs`: 7 问题类 + 7 单测; `step_mesh` 报告列 `vertices_reached`→`file_check`; 根因: 旧 per-vertex 检查严于规范包围盒检查, bowl_01 微小内环顶点误报); 主库 27×4 108/108 pass; NIST 132 行 128 pass + 4 fail (ftc_07 长度单位冲突 n/a; ftc_08 已通过); xtask 27→34 tests; 既有五项语料不变 |
| 2026-12-18 | `feba586` | 0.104: 网格评分单位上下文选取 (镜像参考读者/本仓读侧 per-representation 规则: 新 `select_context` 取承载 B-rep 的 shape representation 的 context, 回退最后 context; `length_unit`/`angle_unit` 从其解析; 移除全上下文一致拒收; 新单测孤儿上下文); NIST 132 行 128+4 fail → **132/132 pass** (44 file_check pass + 88 skip; ftc_07 4 档转 pass); 主语料 27×4 108/108 pass 不变; xtask 34→35 tests; 既有五项语料不变 |
| 2026-12-18 | `1ac2cf0` | 0.105: AP242 feature/history 写回首片 (`feature_write.rs`: `write_feature_step` / `_with_external`, 13 类记录 id 保持写出, 长度按 length_unit 换算, 角色占位 Context/Direction/Representation/Surface/Other, external 注入, 单位上下文必写; 4 单测: 往返全等/inch/外部/空模型); 字段布局对照 OCCT StepRepr/StepBasic 类 + 0.94 读侧契约; ocad-step 143→147 passed / 3 ignored; 既有五项语料不变 |
| 2026-12-18 | `20b3f31` | 0.106: tessellated 写回单位角点法向 + `pnindex` 槽表 (`write_tessellated_body`: 每面按 (顶点, 量化 1e-9 单位法向) 去重分配 1-based 槽, `pnmax`=槽数, `normals` 单位向量不缩放, `pnindex` 槽→共享 COORDINATES_LIST, triangles 索引槽; `unit_corner_normal` 零法向回退 +Z); 规范对照 SMRL tessellated_face/triangulated_face WR1/WR2 + MBx-IF Recommended Practices + OCCT RWStepVisual_RWTriangulatedFace; 新测 `tessellated_export_writes_unit_normals_and_pnindex_slots`; ocad-step 147→148 passed / 3 ignored; 既有五项语料不变 |
| 2026-12-18 | `3a0da56` | 0.107: AP242 FEA 写回 (`fea_write.rs`: `write_fea_step` / `_with_external`, 39 类记录 id 保持写出, typed tensor/量值 `KIND((c1,c2))` 重建, select 文本枚举/字符串启发式, measured_values `CONTEXT_DEPENDENT_MEASURE`/`UNSPECIFIED_VALUE`, 角色占位 Context/Other, external 注入; 3 单测: 39 类往返全等/external/空模型); 字段布局核对 OCCT StepFEA 类 Init 顺序 + 0.95 读侧契约; ocad-step 148→151 passed / 3 ignored; 既有五项语料不变 |
| 2026-12-18 | `f0ec00f` | 0.108: AP242 annotation/drawing 写回 (`annotation_write.rs`: `write_annotation_step` / `_with_external`, 26 类记录 id 保持写出, 复杂源记录规约为规范简单实体形态, 文本 extent 去重合成 `PLANAR_EXTENT`, 数值按模型单位原值不缩放, 7 角色占位 Context/Placement/Point/Style/Colour/Coordinates/Other, `DIMENSION_TEXT_ASSOCIATIVITY` references 按读侧 `top_level_references.skip(1)` 语义重建, external 注入, 两遍 id 扫描; 5 单测: 26 类往返全等/复合实例规约/inch 原值/external/空模型); 字段布局核对 OCCT RWStepVisual 写出器 (TextLiteral/DraughtingCallout/AnnotationOccurrence/CompositeText(WithExtent)/TessellatedCurveSet/ComplexTriangulatedSurfaceSet/TessellatedGeometricSet/RepositionedTessellatedItem/ViewVolume/PlanarBox/CameraModelD3/PreDefinedCurveFont) + 0.89/0.91/0.96 读侧契约; ocad-step 151→156 passed / 3 ignored; 既有五项语料不变 |
| 2026-12-18 | `7edc392` | 0.109: 映射表示递归实例化 (`MAPPED_ITEM`/`REPRESENTATION_MAP`): `assembly.rs` 抽出 `connected_representation_items` 带 rep_links BFS; `definition_bounds` 递归累计 mapped rep 包围盒并按 `MappingTransform::ThreeD` 8 角点变换 (无变换/2D/环静默跳过); `brep.rs` `definition_bodies` 抽出 `append_item_bodies` + `append_mapped_bodies` 递归构建 mapped rep 的 solids/shell_models/geometric_sets/tessellated 项并变换放置 (嵌套支持; 环/带 body 的未解析或 2D 变换 `BrepError::Rejected`); `instantiated_bodies` fallback 覆盖扩展 `cover_items_with_mappings` 防止重复未放置副本; 4 单测 (mapped 放置+bounds+fallback/嵌套平移旋转组合/环拒绝+None bounds/未解析变换拒绝); 参考 OCCT STEPControl_ActorRead/StepToTopoDS_MakeTransformed + springrep/solidcore/brepkit 映射处理; ocad-step 156→160 passed / 3 ignored; `cargo xtask ci` 全绿; 语料门复跑不变 (OCCT write-roundtrip flat/assembly 325/11/0, NIST 33 clean, 主库 flat/assembly 27/27, 主库 heal 56/56, OCCT heal 661/661 batch 45.2s) |
| 2026-12-18 | `f2a71a0` | 0.110: 映射域写回 (`mapping_write.rs`: `write_mapping_step` / `_with_external`, 保持 `REPRESENTATION_MAP`/`CAMERA_USAGE`/`MAPPED_ITEM` id (含复合 camera_image 形态), 由 resolved transform 约束求解重建 2D/3D 放置帧 (`F_target = T ∘ F_origin`, 最小 id 单位根, 冲突/2D-3D 混用拒收, 3D 平移按 length_unit 缩放/2D 原始), 惰性 `REPRESENTATION_ITEM` 占位保持 transform None, 单位上下文必写, external 注入, mapping item 与 source map 字段一致性/位置移位校验; 6 单测: fixture 5 map 全等/inch/external/冲突/字段不一致/空模型); 字段布局核对 OCCT RWStepRepr_RWRepresentationMap/RWMappedItem + RWStepVisual_RWCameraUsage/RWCameraImage + 0.90/0.109 读侧契约; ocad-step 160→166 passed / 3 ignored; `cargo xtask ci` 全绿; 既有五项语料不变 |
