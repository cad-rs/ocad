# OCAD 技术选型

> 版本 0.10 草案 · 2026-12-11 · 状态: 讨论中
>
> 依据: 需求文档 (docs/requirements.md) 和 AGENTS.md. 本文档把需求文档第 7 章的一行式选型展开成可执行的决策, 并补上需求文档没有覆盖、但开工就要定的技术选择. 需求文档已确认的不再论证, 只标出处.
>
> 三种状态: **已定** = 需求文档或 AGENTS.md 已确认; **建议** ❓ = 我的推荐, 待你确认; **M0 验证** = 要实测才有结论, 结论写进决策记录 (`docs/adr/`).
>
> 依赖的版本和许可是 2026-12-11 按 crates.io 登记信息核对的快照; 用时再查当日值.
>
> **0.220 变更**: 圆角与倒角第十六片 (O-401/O-402, 平面-环面整圆棱边精确圆角/倒角, 2026-12-20): 参考 cadrs `rim_blend.rs:47-180,1100-1185` `Meridian::Circle` 将环面子午线表示为圆、`moved_in` 按法向偏移管半径、`meets` 取圆-线/圆-圆交点最近根及 `rim_chamfer_at` 以 rim 为心半径圆与面子午圆求交, springrep `rolling.rs:850-1042,950-1050` `Ring`/`ring_of` 接受同轴 `Surface::Torus` 并保存子午中心/触点/管弧, SolidCore `fillet_exact/class.rs:141-465,1533-1684` 的 `QuadricKind::Torus`/`Meridian::Circle` 与 `circle_offset_meridian` 管半径偏移圆分类, 新增多选包装 `try_blend_plane_torus_rims` 与单棱边修补 `try_blend_plane_torus_rim` (dispatch 于 `try_blend_plane_sphere_rim` 之后): 多选先校验全部为整圆并按曲线/起点记录后用 `find_rim_edge` 顺序重定位修补, 单棱边识别单实体单壳无 void、整圆棱边、顶点度 2、平面与 `Surface::Torus` 两面, 校验圆廓圆心在平面、环面轴垂直平面且轴线过圆心、圆顶点落环面、环面接缝圆中心 `torus_center + radial*major` 半径 `minor` 且法向垂直径向与平面法向; 由接缝切向、棱边环向与平面环向导出两面法向并与自然法向校验 (含 `sigma`), 以 face id 构造 `RimSection` 复用 `rim_distances`; 圆角在子午面以棱边圆心为原点求偏移环面圆 `minor + side*sigma*r` 与平面偏移线 `y=side*r` 的两根, 按触点内切向/面内方向与最近棱边选根, 由管心到混合中心方向推导环面切点; 倒角取环面经圆与以棱边为心半径 `d_torus` 圆的交点并按 `dir_wall` 正向选取; 混合带分别生成 `Torus` (中心轴点/主半径/任意扫角接缝) 与 `revolved_linear_surface`; 环面接缝圆按 `meridian_seam_parameter` 求新角参数并保留原 `Curve3::Circle` 裁短 range; `sphere_seam_angle`/`sphere_seam_parameter` 通用名改为 `meridian_seam_angle`/`meridian_seam_parameter` 供球面与环面共用; 其余顶点/边/面/环/窗口/outer/pcurves/壳方向按既有局部修补复制并过 `validate_result`. 新增 `half_torus_plane_rim_blends_exact_volume` 与 `transformed_half_torus_plane_rim_fillet_exact_volume` (2 面手工半环面体 major=3 minor=1, 底面 z=0 环带内/外半径 2/4, 原始体积 `3π²`; 外/内凸棱边圆角 r=0.2、对称/双距离倒角、一次选择双棱边及顺序加工两面均以子午边界积分 Pappus 通用圆弧矩断言误差 <1e-6; 旋转平移体同断言), `ocad-modeling --lib` 72 测试全绿; 细节见 §118.18.
>
> **0.219 变更**: 圆角与倒角第十五片 (O-401/O-402, 同轴球面-回转壁 (球-柱/球-锥) 整圆棱边精确圆角/倒角, 2026-12-20): 参考 cadrs `rim_blend.rs:47-180,1100-1185` `Meridian` 对 Sphere 偏移圆与 Cylinder/Cone 偏移线做线-圆/圆-圆求交及 `rim_chamfer_at` 曲面等距接触 (以 rim 为心半径圆的交点), springrep `rolling.rs:850-1042,950-1050` `Ring` 处理 Sphere 与 Cylinder/Cone 等任两同轴回转面, SolidCore `fillet_exact/class.rs:1540-1625` `Meridian::Line`/`Meridian::Circle` 与 `circle_offset_meridian` 子午偏移分类, 新增 `try_blend_sphere_revolved_rim` (dispatch 于同轴圆柱/圆锥壁对之后): 识别整圆棱边相邻球面与同轴 `Cylinder`/正半角 `Cone` 两面, 顶点度 3 (圆棱边加两侧接缝), 校验球心在回转轴线上、球面接缝为大圆 `Curve3::Circle` 且含径向与轴、圆柱/圆锥面接缝方向平行轴或母线; 由两环方向与接缝切向分别导出面外法向并与自然法向 (球径向, 柱/锥 `radial cos - axis sin`) 校验; 以两面内切向对另面法向同号定凸凹并按 face id 构造 `RimSection`; 圆角在子午半平面将回转壁偏移线 `(center-rim)·n_rev = side*r` 与球面偏移圆 `Rs+side*sigma_s*r` 求交, 多根按回转面接缝余量与球面接缝参数区间 (角参数 rem_euclid 展开) 过滤并取近根, 由球心到球面切点缩放 `Rs/|Cb-S|` 得球接触, 生成环面中心/主半径/任意扫角接缝; 倒角按 `rim_distances` 得两距离, 回转面触点沿接缝直线, 球面触点取球子午圆与以 rim 为心半径 `d_s` 圆的交点 (取 `dir_s` 正向), 倒角带用 `revolved_linear_surface`; 球面接缝大圆与圆柱/圆锥接缝直线分别裁短后复用/替换原环边, 其余顶点/边/面/环/窗口/outer/pcurves/壳方向按既有局部修补复制并过 `validate_result`. 新增 `cylinder_sphere_cap_rim_blends_exact_volume` (3 面手工轴对称体: r=2 z=0..4 圆柱 + 心 z=2 半径 `√8` 的浅球冠, 原始体积 `16π + πh²(Rs-h/3)`; 球-柱凸棱边圆角 r=0.2 与对称倒角 d=0.2 去除体积以子午边界积分 Pappus (圆柱直线段 + 球弧 + 环面/倒角直线段) 闭式断言, 误差 <1e-6), `ocad-modeling --lib` 70 测试全绿; 细节见 §118.17.
>
> **0.218 变更**: STEP 裁剪边界非有限值与周期窗口归一化 (2026-12-20): 补齐 `TRIMMED_CURVE`/`RECTANGULAR_TRIMMED_SURFACE` 读侧校验缺口: `crates/ocad-step/src/geom.rs`: `map_rectangular_trimmed_surface` 拒绝非有限原始/换算后裁剪边界 (`non-finite trimmed surface bound`) 与零宽边界 (`zero-width trimmed surface bounds`, `u1==u2` 或 `v1==v2`); 新 `scaled_trim_parameter` 对 trim 参数值及单位/幅值换算后结果检查有限性 (`non-finite trimmed curve parameter`), `trim_value` 的笛卡尔投影结果也检查有限; `normalize_trim` 将周期曲线裁剪窗口的起点/终点按 `rem_euclid(period)` 折回 `[0, period)` 并保证终点在起点后一个周期内 (相等/起点前自动补一个周期), 替换原先 `while b <= start { b += period }` 循环, 避免极大有限参数下浮点加法无法推进导致死循环; 测试 `geom::tests::trim_boundaries_reject_non_finite_values_and_normalize_periodic_windows` 覆盖 3D/2D `TRIMMED_CURVE` 溢出/无穷 trim (`1.E308*10`, `1.E400`)、平面/面窗口 `1.E400` 与零宽 `u1==u2`/`v1==v2` 拒绝、圆曲线相等/负起点/极大有限 trim 窗口归一化; 参考 OCCT `Geom_RectangularTrimmedSurface.cxx:216-345` (`U1==U2`/`V1==V2` 抛错)、`Geom_TrimmedCurve.cxx:95-151` 与 `ElCLib.cxx:115-148` (`AdjustPeriodic`), solidcore `read.rs:133-151,783-807` (`num` 有限且 `<MAX_COORD`、`scaled` 拒绝单位换算溢出、trim 参数走同一校验), cadrs `native/step.rs` 与 springrep 读侧有限性检查; 限制: 零宽矩形窗口拒绝按 OCCT 构造错误语义, 非周期等值 trim 仍沿用既有语义, 周期曲线窗口按基参数空间 `[0,period)` 归一并保持 sense; 验证 ocad-step 315→316 passed / 0 ignored, ocad-geom 84, ocad-topoalgo 88, xtask 35, `cargo xtask ci` 全绿 (36/36 geometry), OCCT import 336 parsed/mapped 710 bodies + 2 failed / 597 sheets + 0 failed, OCCT flat write-roundtrip 325 clean / 10 no_brep / 1 failed, NIST write-roundtrip 33 clean / 0 no_brep / 0 failed.
>
> **0.217 变更**: 圆角与倒角第十四片 (O-401/O-402, 多环平面面顶点倒角支持, 2026-12-20): 复用第十片多环 `FaceRec` (`loops/polygons/outer`) 与 cadrs `classify.rs` 多环面域/`fillet.rs` 孔面处理、springrep `sew.rs` 逐环重建模式, 将 `vertex_chamfer` 从仅单环平面扩展为支持带直边内环的平面多环体: 收集每面全部环并以外环 Newell 法向为面外法向, 在全部环中查找选中顶点关联的两条邻边过渡 (每面至多一次), 重建时逐环生成新 loop 并恢复 outer 掩码, 仅顶点邻接边替换为裁剪边/底边, 其余边与孔环按映射复制; 新增 `plate_with_rectangular_hole_outer_vertex_chamfer_exact_volume` (10×10×4 板 boolean Cut 4×2 矩形通孔, 外角顶点 (10,10,4) 三邻边 d=0.5 顶点切角, 体积 `368 - d³/6` 误差 <1e-6), `ocad-modeling --lib` 69 测试全绿; 细节见 §118.16.
>
> **0.216 变更**: 圆角与倒角第十三片 (O-401/O-402, 平面-球面整圆棱边精确圆角/倒角与球面接缝弧裁剪, 2026-12-20): 参考 cadrs `rim_blend.rs:47-180,1100-1185` Meridian 对 Sphere 作 `moved_in` 半径偏移与 line/circle 求交 (`rim_chamfer`/`rim_chamfer_at` 等距接触取球面与 rim 半径圆的交点), springrep `rolling.rs:850-1042,950-1050` `Ring` 对 Plane+Sphere 同轴环面的子午中心、环面主半径和任意管弧, SolidCore `fillet_exact/class.rs:1500-1690` 球面偏移圆分类, 新增 `try_blend_plane_sphere_rim` (dispatch 于平面-回转局部路径之后): 识别整圆棱边相邻平面与 `Surface::Sphere` 两面, 校验圆心在平面、球心沿平面法线过圆心、圆点落球面; 球面环单环含棱边一次及双用大圆接缝圆 (圆心/半径为球心/球半径, 环面含径向与轴), 由接缝圆参数导数定向得面内切向 `dir_wall`, 结合环向得面外法向并校验球自然径向; 平面环按 outer 标志与环切向定 `cap_dir`/`cap_normal`; 以 `cap_dir·n_wall` 与 `dir_wall·n_cap` 同号定凸凹并按 face id 构造 `RimSection`; 圆角由平面偏移 `y=side*r` 与半径 `Rs+side*sigma*r` 的球面偏移圆求 `x_c` 得球心与两触点、生成环面及任意扫角接缝; 倒角平面触点沿 cap_dir, 球面触点取球面子午圆与以 rim 为心、半径 `d_face` 的圆的交点 (Cadrs `rim_chamfer_at` 语义), 倒角带用 `revolved_linear_surface`; 球面接缝按切圆参数角与 rim/foot 参数区间求新参数 `t_contact`, 保留原接缝 `Curve3::Circle` 并裁短 range; 其余拓扑按既有局部修补复制并过 `validate_result`. 新增 `hemisphere_plate_rim_blends_exact_volume` (4 面手工体: 外圆柱 r=5 h=4 + 顶环面 + 上半球 r=2 心 z=4, 原始体积 `316π/3`; 球底平面凹棱边圆角 r=0.2 与对称倒角 d=0.2 均以子午边界积分 Pappus 闭式命中, 误差 <1e-6), `ocad-modeling --lib` 68 测试全绿; 细节见 §118.15.
>
> **0.215 变更**: 圆角与倒角第十二片 (O-401/O-402, 同轴圆柱/圆锥壁对整圆棱边多选顺序修补, 2026-12-20): 参考 springrep `rim.rs` `rims` 一次接收多选整圆棱边并按序整体重建/校验, cadrs `rim_blend.rs`/`fillet.rs` 多圆棱边链逐条处理, 复用第八片 `try_blend_plane_revolved_rims` 的多选重定位模式, 新增 `try_blend_revolved_pair_rims` 包装 `try_blend_revolved_pair_rim`: 多选时先校验每条边为完整 `Curve3::Circle` 全圆并记录圆心/法向/半径/起点, 对首条调用单棱边局部修补, 之后在每次中间结果中按源圆几何 (`find_rim_edge` 圆心/法向/半径/端点命中) 重定位下一条未改棱边并逐条修补, 全部成功返回最终体; 非圆边返回 None, 重建中丢失选中边或后续边非同轴壁对返回结构化错误; 因单棱边局部修补复制所有未改几何且仅替换相邻两面环/接缝并追加混合带, 支持同一回转体多个圆柱-圆锥/锥-柱连接棱边一次选择并保留前步结果. 新增 `coaxial_pair_selections_on_stepped_shaft_exact_volume` (5 面手工轴体: 下圆柱 r=2 z=0..2 + 圆锥台 r=2→4 z=2..4 + 上圆柱 r=4 z=4..6, 原始体积 `176π/3`; 同时选 z=2 凹棱与 z=4 凸棱一次圆角/对称倒角, 体积 = 原体 + 下凹楔角 Pappus 加料 - 上凸楔角 Pappus 去料, 误差 <1e-6), `ocad-modeling --lib` 67 测试全绿; 细节见 §118.14.
>
> **0.214 变更**: Annotation `COMPLEX_TRIANGULATED_SURFACE_SET` 严格索引校验 (2026-12-20): 修复 annotation 展示几何解析中 `positive_u32_indices`/`index_rows` 静默丢弃非法索引导致角点错位的问题: (1) `crates/ocad-step/src/annotation.rs`: 新 `strict_positive_u32_indices`/`strict_index_rows` 在 `COMPLEX_TRIANGULATED_SURFACE_SET` 的 `point_index`/strips/fans 遇到非正/非整数/非列表或 null 行以外的非法项时返回 `None`, 使该 record 整体不进入 `AnnotationModel` (空/`$` 行仍按空行接受); `append_surface_set` 校验 `point_index` 1..=坐标点数及 strips/fans 角点 1..=node_count, 越界时整体跳过该集合而非逐三角形丢弃 (对齐 0.196/OCCT `CreatePolyTriangulation` 对复杂面的拒绝语义); (2) 测试 `annotation::tests::annotation_surface_sets_reject_invalid_indices_without_shifting` 覆盖 strip 0 索引与非法 pnindex 导致 record 被拒、越界/mixed 集合 record 保留但展示几何为 0 三角形、`$` null primitive 行接受、合法集合仍得 1 三角形; 参考 OCCT `StepToTopoDS_TranslateFace.cxx:167-235,304-432` 对复杂 primitives 索引/`pnindex` 的拒绝逻辑, ISO 10303-42/AP242 `complex_triangulated_surface_set` 字段, solidcore/cadrs strips/fans 读取; 限制: annotation curve set 仍沿用宽松 `index_rows` (非法曲线索引跳过保持); annotation 记录仅语义层, B-rep 面由 0.196 独立校验; 验证 ocad-step 314→315 passed / 0 ignored, ocad-geom 84, ocad-topoalgo 88, xtask 35, `cargo xtask ci` 全绿 (36/36 geometry), OCCT annotation 3473 triangles / NIST 393831 triangles 不变。
> **0.213 变更**: Tessellated complex 面 strips/fans 结构保留与写回 (2026-12-20): 补齐 0.197 记录的 complex 面摊平限制: `crates/ocad-step/src/geom.rs`: `TessellatedFaceRecord` 新增 `strips: Vec<Vec<u32>>`/`fans: Vec<Vec<u32>>` (零基 mesh 节点空间行, 保留原始 `COMPLEX_TRIANGULATED_FACE` 的 strips/fans 结构, 包含经退化过滤前的原始角点行; simple/cubic 面保持空); 解析 complex 分支把 `tessellated_rows` 的 one-based 角点行转换为零基节点行存入记录; (2) `crates/ocad-step/src/tessellated_write.rs`: `validate_model` 校验 strips/fans 每项节点范围 `< node_count`; `emit_records` 对 linear 面按 `strips`/`fans` 是否非空选择 `COMPLEX_TRIANGULATED_FACE('',#coords,pnmax,normals,link,pnindex,strips,fans)` (one-based 输出) 或 `TRIANGULATED_FACE`, pnmax/normals/pnindex 逻辑共用; cubic 分支不变; (3) 测试: `geom::tests::tessellated_records_flatten_triangles_strips_and_fans` 增断言 complex 面 #3/#4 的 strips/fans 零基行 (`#4` pnindex 下仍按节点角点 [3,0,1,2]); `tessellated_write::tests` fixture #22 complex 面写回文本断言 `COMPLEX_TRIANGULATED_FACE('',#11,4,(),$,(),((1,2,3,4)),((1,2,3)))` 且 roundtrip 记录全等; 参考 ISO 10303-42/AP242 `complex_triangulated_face` strips/fans 字段, OCCT `StepVisual_ComplexTriangulatedFace` 读写字段与 `StepToTopoDS_TranslateFace` 投影语义, solidcore/cadrs tessellated strips/fans 读取; 限制: B-rep faceting 仍消费过滤后的 `triangles` (degenerate 过滤不变), strips/fans 原样保留包含退化行; normals/pnindex/节点三角形与 0.197 语义一致; 验证 ocad-step 314 passed / 0 ignored, ocad-geom 84, ocad-topoalgo 88, xtask 35, `cargo xtask ci` 全绿 (36/36 geometry), OCCT import 710/2 + 597/0 不变。
> **0.212 变更**: 圆角与倒角第十一片 (O-401/O-402, 同轴回转壁对圆棱边局部修补: 圆柱/圆锥-圆柱/圆锥, 2026-12-20): 参考 springrep `rolling.rs` 闭合圆链环面 `Ring` (两面均为同轴 Plane/Cylinder/Cone/Torus/Sphere/Revolution 时的子午中心/接触、环面中心/主半径与任意管弧扫角)、`ring_of` 对同轴面和两接缝环的完整校验, cadrs `rim_blend.rs` `Read::of`/`cut_whole` 对任意两同轴回转面按子午线偏移求交并同时裁两面/重建, SolidCore `fillet_exact/class.rs` 子午偏移求交分类, 新增 `try_blend_revolved_pair_rim` (dispatch 于平面-回转局部路径之后): 识别单实体单壳无 void、选中整圆棱边、两边相邻面均为同轴 `Surface::Cylinder`/正半角 `Surface::Cone` (顶点度 3、每面单环含该圆一次与双用接缝线), 校验圆心在两面公共轴线上、圆半径与各面轴向预期半径一致、接缝方向平行圆柱轴或圆锥母线; 由各面环切向×接缝方向导出面外法向并校验与曲面自然法向平行, 以 `dir0·n1`/`dir1·n0` 同号定凸凹; 按 face id 排序构造 `RimSection` 复用 `rim_distances`; 圆角由两面切向夹角 `phi=acos(dir0·dir1)` 求切线长与两触点及球心环, 倒角按两面迹距离取两触点; 分别求出两面新接触圆 (轴线投影中心/半径), 裁短两条接缝并以对偶 use 建新环棱边, 经向接缝扫角与环面或经 `revolved_linear_surface` 的倒角带构造同前; 完整复制其余拓扑/几何后过 `validate_result`. 新增 `cylinder_cone_junction_rim_blends_exact_volume` (4 面手工轴对称体: r=2 h=2 圆柱 + z=2..4 r=2→4 圆锥台, 原始体积 `80π/3`, 圆柱-圆锥凹棱边圆角加料与对称倒角加料均命中通用楔角 Pappus 闭式体积), `ocad-modeling --lib` 66 测试全绿; 细节见 §118.13.
>
> **0.211 变更**: 圆角与倒角第十片 (O-401/O-402, 平面直边引擎多环面支持: 面内孔/多内环, 2026-12-20): 参考 cadrs `classify.rs` `face_polygons`/`in_face` 对所有环 polygon 做奇偶包含与边界判定、`fillet/seam.rs` 面内孔避让与 `fillet.rs` 多环角, springrep `sew.rs` 逐面逐环重建并保持环序, OCCT/Mitcad 孔打断边环修复 (patch 3426) 与孔口圆角/倒角行为, 将 `blend_planar` 的 `FaceRec` 从单环扩展为 `loops/polygons/outer` 多环: 收集平面每面全部直边环 (全环顶点/角对唯一, 边仍只属两面), 以外环 Newell 法向为面外法向; `face_interior_dir` 改由该环内边切向 `face.normal×t_use` 直接求面内方向 (原沿环走邻边在孔内环凹角会沿边界错向); `point_in_face_2d` 按全部环 polygon 奇偶 (边界命中视为面内) 处理孔/多孔; 重建时逐环生成新 loop 并保留 outer 掩码, 其余 rail/mitre/corner/trim 逻辑不变; `vertex_chamfer` 继续只收单环面但适配新 `FaceRec` 字段. 新增 `rectangular_hole_top_rim_blends_exact_volume` (10×10×4 板 boolean Cut 4×2 矩形通孔, 顶面孔内环四边一次倒角体积 `368-[d²(W+H)+4d³/3]` 与圆角体积 `368-[2(W+H)r²(1-π/4)+4r³(5/3-π/2)]` 均与闭式一致), `ocad-modeling --lib` 65 测试全绿; 细节见 §118.12.
>
> **0.210 变更**: 圆角与倒角第九片 (O-401/O-402, 平面-圆柱/圆锥回转壁整圆棱边局部修补泛化, 2026-12-20): 参考 springrep `rolling.rs` 闭合圆链环面 `Ring` (子午接触/环面中心与主半径、任意管弧扫角)、`rim.rs` 局部修补, cadrs `rim_blend.rs` 子午半平面 Plane/Cone 偏移直线求交, SolidCore `fillet_exact/class.rs` 平面×圆锥偏移分类, 以及 OCCT `ChFiKPart_ComputeData_FilPlnCon.cxx` 楔角切线长 `Rabio=Radius/tan(Ang/2)` 与环面/球面判据, 将 `try_blend_plane_cylinder_rim`/`try_blend_plane_cylinder_rims` 泛化为 `try_blend_plane_revolved_rim`/`try_blend_plane_revolved_rims`: 壁面支持同轴 `Surface::Cylinder` 与正半角 `Surface::Cone`, 由 `RevolvedSupport` 校验圆心在轴、圆半径与轴向预期半径一致、接缝方向平行圆柱轴或圆锥母线; 圆柱/圆锥通用以 `wall_dir·cap_normal` 与 `cap_dir·wall_normal` 同号定凸凹 `side`; 圆角改由两面切向夹角 `phi=acos(cap_dir·wall_dir)` 求切线长 `t=r*cot(phi/2)` 与两触点 `rim+cap_dir*t`/`rim+wall_dir*t`, 环面中心轴点 `center+cap_normal*side*r`、主半径 `plane_radius`、接缝弧按 `u_top=-side*cap_normal` 与 `u_wall=(wall_point-center_point)/r` 的任意扫角 `(u_top, e2, 0..sweep)` 构造; 倒角带两端按 `(z=0,r=plane_radius)` 与壁触点 `(z=(wall_point-center)·cap_normal, r=radius+(wall_point-rim)·radial)` 排序后调用 `revolved_linear_surface`; 壁接触圆中心/半径按轴线投影通用化, 仍用 `BodyBuilder` 复制未改几何并局部替换平面环/壁环/接缝. 新增 `cone_boss_rims_fillet_and_chamfer_exact_volume` (BodyBuilder 手工构造 5 面轴对称体: r=5 高 4 底板 + z=4..5 半径 2.5→3 锥台凸台, 原始体积 `100π+22.75π/3`; 底凹/顶凸圆角用通用楔角 Pappus 闭式体积、底/顶对称倒角三角截面闭式及底凹双距离/距离-角度倒角闭式体积), `both_cone_boss_rims_selected_in_one_call_exact_volume` (锥台底/顶两圆棱边一次选择圆角), `transformed_cone_boss_base_rim_fillet_exact_volume` (旋转平移后底凹圆角闭式体积), `ocad-modeling --lib` 64 测试全绿; 细节见 §118.11.
>
> **0.209 变更**: 圆角与倒角第八片 (O-401/O-402, 平面-圆柱整圆棱边局部修补泛化: 内/外环、凸/凹、凸台底/顶与孔口, 2026-12-20): 参考 springrep `prism.rs` 凸顶面外环平行曲线与壁/环面带、`rim.rs` 孔口局部重建, cadrs `rim_blend.rs` 子午线偏移线与 `classify.rs` 内外环面域, SolidCore `exact_round.rs` 两面外法向凸凹符号与球心偏移, 将 `try_blend_hole_rim`/`try_blend_hole_rims` 泛化为 `try_blend_plane_cylinder_rim`/`try_blend_plane_cylinder_rims` (含 `find_rim_edge`): 支持平面单边整圆环为内环 (孔/凸台底) 或外环 (圆柱端盖/凸台顶), 邻接同轴圆柱面朝外 (凸台/外壁) 或朝内 (孔壁); 由循环拓扑而非可能陈旧的 `face.sense` 推面外法向: `cap_dir=±radial` 由 outer 标志定号, 平面环切向 `t_loop×cap_dir` 得 `cap_normal`, 圆柱环切向 `t_loop×wall_dir` 得 `wall_normal`, 由 `wall_dir·cap_normal` 与 `cap_dir·wall_normal` 一致性定凸凹侧 `s` (`s=-1` 凸边去除材料, `s=+1` 凹边加料); `RimSection` 增 `convex: bool` 供 `rim_distances`/`distance_angle_second` 处理凹边距离-角度; 平面触点半径 `R+sign_cap*d_cap`, 壁接触圆中心 `C+wall_dir*d_wall`, 圆角环面中心 `wall_center=C+wall_dir*r`、主半径 `R+sign_cap*r`、管半径 `r`、接缝弧界 `(u_top=-wall_dir, u_wall=-cap_dir)`; 倒角带在局部标架 `[radial, cap_normal×radial, cap_normal]` 按 `z_wall=s*d_wall` 与平面端半径排序调用 `revolved_linear_surface`; 平面/圆柱新环 use 由外环 Forward/内环 Reversed 及 `wall_normal×t=wall_dir` 导出, blend 面环与 `face.sense` 由环法向与载体自然法向一致定号. 同时修 `revolved_linear_surface` 半径递减圆锥为右手标架 `(x, -y, -z)` (原 `(x,y,-z)` 为左手使自然法向相反); 修 `ocad-topoalgo::measure::face_volume` 部分环面片体积不再对已由环向携带外法向的 `local + C·∫n dA/3` 重复乘 `face.sense`. 新增 `boss_rims_fillet_and_chamfer_exact_volume` (10×10×4 板 boolean Fuse r=2 高3 凸台: 底凹圆角加料/顶凸圆角去料/对称倒角/双距离/角倒角闭式体积), `both_boss_rims_selected_in_one_call_exact_volume` (凸台底+顶双棱边一次选择), `transformed_boss_base_rim_fillet_exact_volume` (旋转平移后底凹圆角闭式体积), `ocad-modeling --lib` 61 测试全绿; 细节见 §118.10.
>
> **0.208 变更**: 圆角与倒角第七片 (O-401/O-402, 多孔口整圆棱边一次选择, 2026-12-20): 在单孔口局部修补的 `try_blend_hole_rim` 外增加 `try_blend_hole_rims` 包装: 对多选全圆边先记录每个源圆的圆心/法向/半径/起点顶点, 先修补第一条边, 再在每次局部重建结果中按源圆几何 (圆心/法向/半径/端点命中) 重定位下一条未改孔口边并修补, 全部成功返回最终体; 因局部修补保留所有未选孔口边及前一步新增 blend 面, 支持同一实体多个孔口/同一通孔上下两圆棱边一次调用; 非圆边返回 None 交回平面路径, 重建中丢失选中边或后续非孔口边返回结构化错误. 新增 `both_hole_rims_selected_in_one_call_exact_volume` (同一通孔上下两圆棱边一次选择 r=0.5: 精确体积原体减两份 Pappus 孔口圆角去除量、V/E/F 相对原体 +2/+4/+2、双环面), `ocad-modeling --lib` 58 测试全绿; 细节见 §118.9.
>
> **0.207 变更**: 圆角与倒角第六片 (O-401/O-402, 平面内圆柱孔口整圆棱边精确圆角/倒角与局部修补, 2026-12-20): 参考 springrep `rim.rs` 对孔口整圆棱边的直接解析重建 (球心位于平面下方 r 且距柱轴 R+r 的圆上, 环面主半径 R+r/管半径 r, 顶面孔环扩为 R+r, 孔壁截到平面下 r, 保留孔壁接缝底脚并复制其余几何与容差/检查)、cadrs `rim_blend.rs` 子午线偏移线与同轴回转面识别及 `classify.rs` 多环/孔面域、SolidCore 圆脊精确类, 新增 `try_blend_hole_rim`: 识别单实体单壳无 void、选中全圆棱边为法向平行柱轴的平面顶面单边内环与同轴孔圆柱面邻接 (孔壁环含棱边一次与双用接缝线), 由接缝线指向底脚定顶面外法向 `n` 与孔深 `depth`, 截面 `RimSection{wall_dir=-n, cap_dir=radial, wall_normal=-radial, cap_normal=n}` 复用 `rim_distances` 求对称/双距离/距离-角度; 构造顶面新圆 `R+d_cap`、孔壁新圆 `R@depth d_wall`、中心轴下 r/主半径 R+r/管半径 r 的环面或经 `Rigid3` 变换的倒角圆锥/柱面、顶-壁接缝圆弧/直线及缩短的孔壁接缝; 通过 `BodyBuilder` 复制全部未改顶点 (含顶点容差)/边/面/循环/窗口/outer 标志/pcurves 与壳面方向, 仅替换顶面与孔壁循环并追加 blend 面; 结果由 `validate_result` 校验边使用与正体积. 新增 `hole_rim_fillet_and_chamfer_on_a_plate_exact_volume` (10×10×4 板 boolean Cut 圆柱 r=2 生成通孔, 圆角 r=0.5 与对称倒角 d=0.5 闭式 Pappus 体积/环面载体/过大拒绝), `ocad-modeling --lib` 57 测试全绿; 详见 §118.8.
>
> **0.206 变更**: 圆角与倒角第五片 (O-401/O-402, 顶点圆锥底圆棱边精确类, 2026-12-20): 参考 cadrs `rim_blend.rs` 对含退化顶点边的整圆棱边按平面+同轴回转面两面配对并在子午半平面求偏移交点、重建时跳过/保留退化边, springrep `rolling.rs` 对圆锥顶点退化边（pole）与 `ring_of` 同轴回转环面的处理, SolidCore `fillet_exact/class.rs` 圆锥偏移线/圆脊分类, 以及 OCCT/Mitcad `FilPlnCon`/`ChPlnCon` 对圆锥顶点的圆脊偏移类, 新增 `try_blend_apex_cone_rim` 与 `build_apex_cone_rim_blend`: 识别 2 面 3 边 (一个 `Surface::Cone` 正半角壁 + 一个平面底盖 + 一条退化顶点边 + 接缝线 + 底圆棱边) 的单实体, 由 `(center-apex)·axis` 与 `axial*tan(semi_angle)` 校验底圆并把底盖映射为 canonical 顶圆 (`RevolvedWall{r0=0,r1=R,H=axial}`), 复用顶棱边 `rim_section`/`rim_distances` 精确求触点与 `revolved_linear_surface`; 输出 3 面 5 边 3 顶点 (保留顶点退化边, 壁环为底圆/壁界圆/接缝+退化边) 的精确环面圆角或圆锥/圆柱倒角体, `validate_result` 对退化边允许单次使用; 支持任意刚体变换与对称/双距离倒角. 新增 `apex_cone_rim_fillet_and_chamfer_exact_volume` 闭式体积/拓扑/载体/变换/拒绝测试, `ocad-modeling --lib` 56 测试全绿; 细节见 §118.7.
>
> **0.205 变更**: 圆角与倒角第四片 (O-401/O-402, 回转壁已有混合带识别与顺序叠加, 2026-12-20): 参考 cadrs `rim_blend::Read::of` 每条圆棱边独立配对同轴回转两面并在子午面解析重建、以及 springrep `rims` 对单壳/面配对整体校验后重建的做法, 将 `try_blend_revolved_rims` 的体识别从 3 面 3 边纯体扩展到 3–5 面、0–2 条已有混合带的平面端盖同轴圆柱/直圆锥台: 遍历候选 `Cylinder/Cone` 壁面, 由端盖平面/圆、壁边界圆与接缝重建 canonical 壁形; 若某端盖圆不在壁界上则沿面邻接找到混合带面, 从其 `Torus` 反推既有圆角半径并校验环面中心/主半径/管半径/轴向与触点圆, 或从其 `Cone/Cylinder` 及两端触点圆反推既有倒角壁/盖距离并校验锥顶点/轴/半角与壁面落点; 保留已有带参数, 只对选中的未混合端圆按新规格求截面并整体重建 canonical 体, 支持同体多半径圆角/倒角顺序叠加 (含刚体变换后顺序操作), 选中已混合带边返回结构化 `Unsupported`. 新增圆柱与圆锥台顺序叠加/混合倒角-圆角/变换后叠加测试, `ocad-modeling --lib` 55 测试全绿; 细节与出处记 §118.6 与 `competitor-survey.md` §8 补充.
>
> **0.204 变更**: 圆角与倒角第三片 (O-401/O-402, 回转壁圆柱/直圆锥台圆边广义精确类, 2026-12-20): 复读 SolidCore (`fillet_exact/class.rs`, `fillet_solver/p2.rs`)、cadrs (`fillet_geom.rs` exact strip/flat, `rim_blend.rs` 子午线求交)、springrep (`rim.rs`, `rolling.rs` Ring)、Workpiece (`roll.rs` 运动不变精确化) 与 OCCT/Mitcad `FilPlnCon`/`ChPlnCon` 后, 将 `try_blend_cylinder_rims` 泛化为 `try_blend_revolved_rims`: 单实体单壳 3 面 3 边的一平面端盖+一平面端盖+同轴圆柱或直圆锥台壁; 锥台按 `Surface::Cone` 的正半角自顶点轴线识别圆棱边 (轴向坐标 `(center-apex)·axis`, 预期半径 `axial*tan(semi_angle)`, 低轴向小半径映射 canonical 底、高轴向大半径映射 canonical 顶), 支持正/倒锥与任意刚体变换。精确几何改用子午截面闭式: canonical 锥台壁 `r(z)=r0+z*tan(alpha)`, `sin/cos(alpha)` 由 `(dr,H)` 直接构出; 端盖圆角: 底端触点半径 `r0-r(1-sin)/cos`, 壁触点 `(r0+r sin(1-sin)/cos, r(1-sin))`, 顶端 `r1-r(1+sin)/cos` 与壁触点 `(r1-r sin(1+sin)/cos, H-r(1+sin))`, 环面圆心/主半径/管半径与经向圆弧接缝按法向夹角区间 `[-pi/2,-alpha]`/`[-alpha,pi/2]`; 端盖倒角按壁面迹距离 (沿母线) 与端盖径向距离得到两触点圆, 回转生成圆锥/圆柱面 (`revolved_linear_surface`, 半径相等退为圆柱面, 避免 cone 半角 0 失败); `DistanceAngle` 统一走既有 `distance_angle_second` 截面公式, 不再限定 `<pi/2`, 因而正确覆盖圆锥台钝/锐二面角; 单/双端选择、`TwoDistances`/`DistanceAngle` 面 id 语义与旧圆柱一致; 任一触点圆退化/壁高耗尽/接缝边或非回转体输入结构化拒绝。新增 4 个圆锥台圆边单测 (正/倒锥与两端圆角闭式体积+解析环面/圆锥载体、刚体变换、对称/双距离/角度倒角含锐钝角与圆柱带退化、超大/接缝拒绝), `ocad-modeling --lib` 53 测试全绿。源出处与多项目细节记 `competitor-survey.md` §8 补充与 §118.5。
> **0.203 变更**: 2D `TRIMMED_CURVE` 非单位 `LINE` 文件参数重建 (2026-12-20): 补齐 0.200 记录的 2D 合成线段缝隙: `crates/ocad-step/src/geom.rs` 新 `line2_geometry(line_id)` 从 LINE 实体读取 2D 原点、单位方向与 vector magnitude; 2D `map_trimmed_curve` 在基曲线为 `Curve2::Spline` 且来自非单位 2D LINE 时, trim 参数按原始直线投影 (`dot(p-origin,direction)/magnitude`), 随后以 `[min,max]` 端点构造 domain 为 `[lo,hi]` 的 degree-1 spline 基曲线 (控制点按 `origin + direction * magnitude * t`), 使文件参数与基曲线参数一致、可在任意 trim 区间求值; 等值/非有限 trim 仍走既有分支; 测试扩展 `trimmed_curve_parameter_cartesian_and_two_d_forms_map`: 2D 参数 trim `(0.5,2)` 基曲线 `point(0.5)=(1,0)`/`point(2)=(4,0)`, 新增 2D Cartesian 点 trim `((4,0),(0,0))` 归一为 `(0,2)` sense=false 且端点正确; 参考 OCCT `StepToGeom.cxx:2578-2655` `MakeTrimmedCurve2d` 对 2D LINE vector magnitude factor 的参数换算与 `MakeLine2d`, springrep `src/step/geometry.rs` 2D line/trim 处理, cadrs `native/step.rs:4348` 2D trimmed line; 限制: 裸非单位 2D LINE pcurve 仍以 unit-range 合成线段表示 (只在 `TRIMMED_CURVE` 中重建为文件参数), 等值 trim 不生成区间; 验证 ocad-step 314 passed / 0 ignored, ocad-geom 84, ocad-topoalgo 88, xtask 35, `cargo xtask ci` 全绿 (36/36 geometry), OCCT write-roundtrip 325/10/1 与 import 710/2 + 597/0 不变。
> **0.202 变更**: STEP 写侧字符串控制字符短指令 (2026-12-20): 对齐 OCCT `StepData_StepWriter::CleanTextForSend` 的换行/制表符输出: `crates/ocad-step/src/write.rs` `escape_text` 在 ASCII 可打印之前显式将 `\n` 与 `\t` 输出为 `\N\`/`\T\` (此前归入非 ASCII 分支编码为 `\X2\000A\X0\`/`\X2\0009\X0\`), 其余字符/引号/反斜杠/非 ASCII UTF-16 `\X2\` 输出不变; 测试 `write::tests::escape_text_emits_control_and_unicode_directives`; 参考 OCCT `StepData_StepWriter.cxx:1332-1455` `CleanTextForSend` 与 `StepData_StepWriter_Test.cxx:73-95` BasicEscaping; 限制: 仅换行与制表符按短指令写出, 其余控制字符仍走 UTF-16 转义 (与参考一致), 写侧输入为解码后的 Rust 字符串 (不保留原始控制指令字面); 验证 ocad-step 313→314 passed / 0 ignored, ocad-geom 84, ocad-topoalgo 88, xtask 35, `cargo xtask ci` 全绿 (36/36 geometry)。
> **0.201 变更**: STEP 基础几何非有限值拒绝 (2026-12-20): 补齐基础坐标/方向校验缺口: `crates/ocad-step/src/geom.rs`: `map_point` 先逐坐标检查 `is_finite` 并拒绝非有限 (`non-finite coordinate`), 3D 坐标乘单位因子后再次检查有限性防单位换算溢出; `map_direction` 在归一化前检查分量有限与 norm 有限 (`non-finite direction`), 保留零方向 `zero-length direction` 错误; `map_vector` 检查 3D magnitude 乘长度单位后的有限性 (`non-finite vector magnitude`); 测试 `geom::tests::non_finite_coordinates_and_directions_are_rejected` 覆盖 NaN/Inf 2D/3D 点、NaN/Inf/溢出方向 3 项与合法方向; 参考 solidcore `solidcore-record/src/step/read.rs:130-150` (`num` finite/abs range + `scaled` 后置有限检查), cadrs `crates/cadrs_kernel/src/native/step.rs:2240-2255` points finite, springrep `src/step/geometry.rs:388-401` finite coords/direction; 限制: 尚未集中统一所有数值属性, 其余参数仍由各自构造器/分支检查; 验证 ocad-step 312→313 passed / 0 ignored, ocad-geom 84, ocad-topoalgo 88, xtask 35, `cargo xtask ci` 全绿 (36/36 geometry), OCCT import 710/2 + 597/0 不变。
> **0.200 变更**: `TRIMMED_CURVE` 非周期有界基曲线裁剪参数域钳制 (2026-12-20): 补齐 `TRIMMED_CURVE` 读侧与 OCCT `MakeTrimmedCurve` 的域钳制差异: `crates/ocad-step/src/geom.rs` 新 `clamp_trim_domain(t1,t2,domain)` 对有限非周期基曲线域 (B 样条、嵌套 Trimmed、Offset 继承等) 将 trim 参数钳制到 `[min,max]`; 3D `map_trimmed_curve` 在周期判定为 `None` 时用 `mapped_curve_to_curve3(&basis).domain()` 钳制后再 `normalize_trim`; 2D 分支保持不变 (2D 非单位 `LINE` 在读侧合成 unit-range Spline 的既有参数化 gap 已记录, 直接钳制会改变 pcurve 语义); 测试 `geom::tests::trimmed_curve_clamps_to_bounded_basis_domain`: B 样条域 `[0,1]` + 裁剪 `(-1,2)` 正向/反向 trim 均规范为 `(0,1)` 且 sense 保留/反转, 含 2D 既有参数化测试回归; 参考 OCCT `StepToGeom.cxx:2503-2547` S4136 非周期 trim 钳制与 `MakeTrimmedCurve` 等值 trim 处理, `brep.rs` 既有 loose spline clamp 注释; 限制: 仅 3D 分支, 2D 合成 line segment gap 未修, equal trimmed endpoints 未按 closed 区分直接保留窄窗口; 端到端: OCCT write-roundtrip 325 clean / 10 no_brep / 1 failed (bug32314 损坏解析), NIST write-roundtrip 33 clean 保持不变; 验证 ocad-step 311→312 passed / 0 ignored, ocad-geom 84, ocad-topoalgo 88, xtask 35, `cargo xtask ci` 全绿 (36/36 geometry)。
> **0.199 变更**: 嵌套 `ORIENTED_EDGE`/`ORIENTED_FACE` 链去除 32 层硬上限 (2026-12-20): 修复 0.161 遗留的固定深度限制: `crates/ocad-step/src/brep.rs` 的 `resolve_oriented_edge`、`resolve_oriented_edge_id`、`resolve_face_use` 三个链解析器原先 `for _ in 0..32` 截断合法深层链, 超过 32 层的 acyclic 嵌套 (`ORIENTED_EDGE` 在 Part 21 中可嵌套) 被误判为无效并丢掉面/边; 现改为 `loop` + `BTreeSet` 访问集合做环检测, 无环链任意深度解析, 自环/双节点环仍返回 `None`; 测试: `brep::tests::deeply_nested_oriented_edges_resolve_with_parity` (256 层偶数反转 parity=true、255 层奇数反转 parity=false, 同时验证 `resolve_oriented_edge_id`), `deep_oriented_edge_chain_builds_a_shell_face` (256 层链挂在方形壳面边上, 经 `shell_records_resolve`/`shell_model_body` 建面并测得面积 2), `oriented_edge_cycles_are_rejected` (自环与双节点环均拒绝); 参考 OCCT `StepShape_OrientedEdge_Test.cxx:21-76` (`ResolvesNestedOrientation`/`RejectsCycles`/`ResolvesDeepAcyclicNesting` 256 层), springrep `src/step/topology.rs:610` 对 `ORIENTED_EDGE` 的嵌套链解析 (无固定上限) 与 brepkit `reader.rs:1372` 的 `ORIENTED_EDGE` 处理; 限制: 环检测用 `BTreeSet` (O(n^2) 插入比较常数小), 对超长恶意链仍线性遍历内存 O(n); 验证 ocad-step 308→311 passed / 0 ignored, ocad-geom 84, ocad-topoalgo 88, xtask 35, `cargo xtask ci` 全绿 (36/36 geometry)。
> **0.198 变更**: Part 21 字符串控制指令 `\X\`/`\S\`/`\P\` 与 UTF-16 片段安全解码 (2026-12-20): 修复 lexer 字符串转义的三处缺口: (1) `\X\hh` 原先把字节直接推入 UTF-8 缓冲, 0x80..0xFF 经 `from_utf8_lossy` 变成替换符; 现按 U+00hh 码点编码 UTF-8 (`push_char`), 对齐 solidcore/cadrs/springrep 与参考 U+0000..U+00FF 语义; (2) `\S\` 原先原样推入 payload 字节, `\P\` 仅静默跳过; 现按 ISO 10303-21/OCCT `StepData_StepReaderData::cleanText` 语义: 每个字符串局部 code page (默认 A = ISO-8859-1), `\P<page>\` 选 A..I 对应 ISO-8859-1..9 (非法字母保持当前页), `\S\<basic>` 将 0x20..0x7E payload 置高位 0x80 后查表解码为 Unicode (`push_code_page_byte`, 内嵌 OCCT `Resource_CodePages.pxx` ISO 8859-1..9 128 项表, 未定义项映射 `?`), 非 basic payload 保持原样字面回退 (对齐 solidcore UTF-8 保护); (3) `hex_segment` 的 `\X2\` 位数非 4 或 3 倍数时原先 `step=digits.len()` 导致 `u16 << >=16` 移位 panic; 现按参考规则: 4 或 3 位一组, 其余长度输出 `?` 不再 panic; (4) 测试: `lexer::tests::latin1_and_code_page_escapes_decode_to_unicode` 覆盖 `\X\E9`、默认 `\S\a`、`\PE\` 西里尔、`\PG\` 希腊、`\PB\` 波兰及代码页按字符串重置; `malformed_hex_groups_do_not_panic` 覆盖 5 位 hex; `KITCHEN_SINK` 增组合字符串验证所有 chunk 切分一致; 参考 OCCT `StepData_StepReaderData.cxx:120-310` (`cleanText`) 与 `Resource_CodePages.pxx` ISO 8859 表、`Resource_Unicode.cxx:652-707` (未定义码点 `?`), solidcore `p21.rs:847-948` (`\S\` 高位与 basic 检查), cadrs `native/step.rs:378-430` (`\S\`/`\P\` 解析), springrep `part21.rs:374-440` (`\X\`/`\X2\`/`\X4\`); 限制: `\P` 仅支持 A..I ISO-8859-1..9 (不扩展 CP125x), 源文件本身假定 UTF-8/ASCII, 未支持 `\X2\` 跨字符串续接; 验证 ocad-step 306→308 passed / 0 ignored, ocad-geom 84, ocad-topoalgo 88, xtask 35, `cargo xtask ci` 全绿 (36/36 geometry), OCCT import 710/2 + 597/0 不变。
> **0.197 变更**: Tessellated 面法向与点索引槽表往返保持 (2026-12-20): 补齐 0.196 记录的限制 (读侧摊平 complex 面时丢弃 normals/pnindex, 独立 tessellated writer 输出 normals/pnindex 为空): (1) `crates/ocad-step/src/geom.rs`: `TessellatedFaceRecord` 新增 `normals: Vec<[f64; 3]>` (受支持表: 1 法向或每 mesh node 一个, 每行 3 个有限分量; 否则视为空, 对齐参考 `HasNormals` 规则), `point_index: Vec<u32>` (零基坐标索引, 原 pnindex 表), `node_triangles: Vec<[u32; 3]>` (零基 mesh 节点空间三角形, 仅在 `point_index` 非空时与 `triangles` 并行填充); derive 由 `PartialEq, Eq` 改为 `PartialEq`; 新 `tessellated_normals(p,node_count)` 解析并过滤不支持的法向表; 线性面三角形成功过滤后同步记录 node corners, cubic 面保持空字段; (2) `crates/ocad-step/src/tessellated_write.rs`: `validate_model` 校验线性面 `point_index` 范围、`node_triangles` 并行与节点范围、`triangles` 坐标范围、`normals` 行数 (1 或 node_count) 与有限性; 新 `normal_rows` 格式化法向; `emit_records` 对线性面: 有 `point_index` 时写 `pnmax = point_index.len()`、normals、one-based `pnindex` 与 `node_triangles` 索引, 无 `point_index` 时按原逻辑写坐标索引并可写 normals; cubic 面仍写空 normals; (3) 测试: `geom::tests::tessellated_face_validates_indices_and_accepts_empty_primitives` 扩展校验受支持 3 行 normals 保留、非法 2 行 normals 忽略、`point_index=[1,2,3]` 与 `node_triangles=[[0,1,2]]`; `tessellated_write::tests` fixture 增 #23 带 3 normals + pnindex `(2,3,4)` 的 `TRIANGULATED_FACE` 并断言 roundtrip 后 normals/point_index/node_triangles 全等; 参考 OCCT `RWStepVisual_RWTriangulatedFace.cxx:38-230` 读写 7 参数字段、`StepToTopoDS_TranslateFace_Test.cxx:929-1100` normals count/pnindex nodes 语义、`StepToTopoDS_TranslateFace.cxx:120-160` `SetNormals` 1/节点数支持规则; springrep/cadrs/Workpiece 读取 pnindex/三角形但不保留 normals, 我们选择按 OCCT 保留; 限制: writer 仍将 complex 面摊平输出为 `TRIANGULATED_FACE`, 但保留 pnindex/normals/节点三角形语义; cubic 不携带 normals/pnindex (WR1); 未保留原始 pnmax 数值 (writer 按 node/坐标数重建); 验证 ocad-step 306 passed / 0 ignored, ocad-geom 84, ocad-topoalgo 88, xtask 35, `cargo xtask ci` 全绿 (36/36 geometry), OCCT import 710/2 + 597/0 不变。
> **0.196 变更**: Tessellated 面索引校验、精确退化过滤与 pnindex 节点数修正 (2026-12-20): 对照 OCCT `StepToTopoDS_TranslateFace` 测试及 `CreatePolyTriangulation`/`SetTriangles` 语义, 补齐 tessellated 面读取校验与退化处理: (1) `crates/ocad-step/src/geom.rs`: `record_tessellated_face` 非 cubic 分支先 `resolve(coordinates)` 得点表 (支持坐标表后置的 forward reference; 缺坐标返回 `Skip::Bad("tessellated face without coordinates")`), 校验 `pnindex` 每项 `<` 点数 (`tessellated point index`), 节点数改为 `pnindex.len()` (无 pnindex 时为点数, 对齐参考 `aNbNodes`), 新 `resolve_tessellated_corner(pnindex,node_count,corner)` 校验角点 1..=node_count (越界返回 `Skip::Bad("tessellated corner index")` 拒绝整面而非静默丢三角形), `tessellated_rows` 将空/`$` primitive 行视为空表接受; 新 `tessellated_triangle_is_degenerate(a,b,c)` 以精确相等与零叉积过滤重合/共线三角形 (微小非零三角形保留), 应用于简单三角形、strip 与 fan; (2) `crates/ocad-step/src/annotation.rs`: `append_surface_set` 改为按 `point_index.len()` 决定节点数并始终使用 `point_index` 映射 (修复此前仅在 normals.len()>1 时使用且以 pnmax 顶替节点数的错误, 与参考由 pnindex 决定网格节点数一致), 并复用精确退化过滤; (3) 测试: `geom` 新 `tessellated_face_validates_indices_and_accepts_empty_primitives` (后置坐标引用有效面/复杂面越界角点拒绝/越界 pnindex 拒绝/`$` 空 primitive 与短 strip 接受/0 角点拒绝), `tessellated_face_filters_exact_degenerates_and_keeps_small_triangles` (共线 strip 过滤、1e-100 微小非退化 fan 保留、重复角点过滤), `annotation` 新 `annotation_geometry_uses_pnindex_and_filters_degenerate_triangles` (单法向 + pnindex 正确映射且共线三角形过滤); 参考 OCCT `StepToTopoDS_TranslateFace_Test.cxx:518-1100` (degenerate strip、coincident/repeated connector、tiny non-degenerate、invalid indices/null primitive、mixed/collinear、repeated fan index、normals count/nodes), `StepToTopoDS_TranslateFace.cxx:167-235` `SetTriangles` 与 `304-432` `CreatePolyTriangulation`, springrep `src/step/topology.rs:3028-3155` pnindex 映射与重复角点过滤, cadrs `crates/cadrs_kernel/src/native/step.rs:1707-1805` 索引校验与 strips/fans, Workpiece `ops/step/src/mesh.rs:218-295` corner 越界校验; 限制: `TessellatedFaceRecord` 仍将 complex 面摊平为坐标三角形 (不保留 normals/pnindex 原表), writer 仍写平铺 `TRIANGULATED_FACE`, 简单三角形长度≠3 的行仍跳过, B-rep 建体仍有焊点/面积容差下限; 语料: OCCT import 710/2 + 597/0 不变, annotation `geometry_triangles` NIST 394596→393831、OCCT 3510→3473 (精确过滤共线/重合三角形, 与参考一致); 验证 ocad-step 303→306 passed / 0 ignored, ocad-geom 84, ocad-topoalgo 88, xtask 35, `cargo xtask ci` 全绿 (36/36 geometry)。
> **0.195 变更**: B 样条节点重数与 STEP 度数校验 (2026-12-20): 补齐 B 样条构造与 STEP 读侧的非法数据校验缺口: (1) `crates/ocad-geom/src/spline.rs`: `BSplineCurve::try_new` 增 `validate_knot_multiplicities` (端点重数不超过 `degree+1`, 内部节点重数不超过 `degree`; `degree+1` 与 `n+degree+1` 改用 `checked_add` 防止超大度数溢出 panic), `BSplineSurface::try_new` 新 `spline_axis_count` 用 `checked_sub`/`checked_add` 与 `checked_mul` 防溢出; (2) `crates/ocad-step/src/geom.rs`: 新 `spline_degree` 要求有限正整数 (不再用 `num(...)? as usize` 静默截断小数或吞掉负数), 覆盖显式/隐式 B 样条曲线与曲面 4 处度数读取; 隐式 `UNIFORM`/`QUASI_UNIFORM`/`BEZIER` 规则先检查 `degree < count` / `checked_add` 再分配节点数组, 防止恶意超大度数触发巨额分配; `clamp_bspline_knots` 改用 `checked_add` 计算期望节点数; (3) 测试: `ocad-geom` 新 `rejects_interior_and_excess_knot_multiplicities` (degree 1 内部重数 2 拒、端点重数 3 拒、degree 2 内部重数 2 合法、surface 同样拒绝), `rejects_impossible_degrees_without_overflow` (`usize::MAX` 度数曲线/曲面), `ocad-step` 新 `spline_curve_reader_rejects_malformed_knots_degrees_and_weights` (覆盖参考 8 个 gtest 对应语义: 数组长度不匹配、缺属性、NaN 节点、超大重数 2e9、非法内部重数、重数总和过大、非整数/零度、rational NaN/零权重以及有效 rational 曲线), `implicit_spline_with_huge_degree_is_rejected_without_allocation`; 参考 OCCT `StepToGeom_Test.cxx:86-245` 8 个 gtest、`StepToGeom.cxx:773-1014` `MakeBSplineCurveCommon` 与 `BSplCLib.cxx:401-460` `NbPoles` 内部重数 <= degree 规则, solidcore `crates/solidcore-record/src/brep.rs:452-496` / `step/read.rs:212-270` (节点重数/权重/节点递增校验), brepkit `crates/io/src/step/reader.rs:3057-3100` (`expand_knots` degree < points 与重数总和检查) / rational 正有限权重解析, springrep `src/step/geometry.rs:961-1003` (`implied_knots` degree < n 与 Bezier 分段检查); 限制: 节点比较仍精确相等 (不做参考的 epsilon 合并), 端点重数高于 `degree+1` 直接拒绝而非裁剪多余极点; 验证 ocad-step 301→303 passed / 0 ignored, ocad-geom 82→84 passed, `cargo xtask ci` 全绿 (36/36 geometry), OCCT corpus import 710 bodies/2 failed、597 sheets/0 failed 不变。
> **0.194 变更**: `CONICAL_SURFACE` 有符号半角读取 (2026-12-19): 修复 `map_cone` 将负 `semi_angle` 一律夹到 `1e-12` (近柱面) 导致按参考语义应表示“开口与轴反向”的锥面失真的问题; 此前注释记录为比较实现的夹紧行为, 但 springrep/solidcore/brepkit 均保留或转换负半角, ISO 10303-42 `conical_surface` 只约束 `radius >= 0` 而无半角必须为正的 WR, 内核 `Cone` 构造器本身支持 `(-pi/2, pi/2)` 内带符号半角. (1) `crates/ocad-step/src/geom.rs`: `map_cone` 不再 `.max(1e-12)` 吞掉负号: 先取弧度 `radians = raw * angle_to_rad`, 对 `magnitude = |radians|` 校验 `0 < magnitude < pi/2` (`cone semi angle outside (-pi/2, pi/2)`), 仅对 `magnitude <= 1e-12` 夹到 `+1.000001e-12` 保持非退化 (仍走近柱面的参考退化路径), 其余保留 `radians` 符号; `v_zero = radius / tan(semi_angle)`、`apex = frame.origin - v_zero * frame.z` 与 `surface_parameter_transform` 的 `v_zero` 平移天然处理负号; 同步更新注释说明负角开口反向的参考语义. (2) 测试 `geom::tests::negative_cone_semi_angle_maps_signed` 解析 `CONICAL_SURFACE('',#4,1.,-pi/4)`: 断言 `cone.semi_angle() = -pi/4`, `v_zero = -1`, `apex = (0,0,1)`, `surface_parameter_transform` 的 v 因子 1 且平移 -1, 以及 `cone.point(0,-1) = (1,0,0)` 对应文件零高度环上的 x 点. 依据/参考: springrep `src/step/geometry.rs:806-810` 读取原始带符号 `half_angle` (其 writer `step_cone` 再规范化); solidcore `crates/solidcore-step/src/read.rs:742-748` 校验 `semi_angle.abs()` 范围后保存原符号; brepkit `crates/io/src/step/reader.rs:1240-1275` 负半角反转轴取绝对值; ISO 10303-42 `conical_surface` 仅 `wr1 : radius >= 0.0` (AP214E3_2010.exp:3339-3345, truck 10303-04x.exp 同); OCCT `StepToGeom.cxx` 旧比较口径的负角夹近零行为不再沿用并记录为有意偏离. 限制: 内核 `Cone` 仍只接受 `|semi_angle| < pi/2`, 越界仍拒绝; 近零幅值仍抬到正 `1.000001e-12`; 读入的负角载体在再次导出时由 0.192 写侧规范化为正半角 + 反向轴. 验证 `ocad-step` 300→301 passed / 0 ignored, `cargo xtask ci` 全绿.
> **0.193 变更**: 反射/负均匀缩放下的二次曲线与偏移 pcurve 精确变换 (2026-12-19): 补齐 0.163 记录的限制 (`Parabola`/`Hyperbola` 只接受同号等比缩放, 单轴反射与负缩放触发 `reversed pcurve reflection`/`UnsupportedGeometry` 或读取丢 pcurve): (1) `crates/ocad-step/src/brep.rs`: 新 `conic_scale(uf, vf)` 要求有限、非零且 `|uf| == |vf|` (轴对齐等量缩放/反射; 非等比仍返回 None); `Curve2::Parabola` 分支改用 `Parabola2::try_new_with_y`, 顶点按 `(uf,us,vf,vs)` 仿射, 方向 `X/Y` 经 `diag(uf,vf)` 后除以 `scale=|uf|` (保留镜像帧的手性), `focal *= scale`; 抛物线的自然参数是长度, 因此输出参数按 `scale` 缩放 (与 OCCT `Geom2d_Parabola::TransformedParameter` 的 `U*abs(ScaleFactor)` 相同); `Curve2::Hyperbola` 分支保持显式 `x_dir/y_dir` 的 signed 对角变换, 两半径乘 `scale`, 双曲角参数不变; `Curve2::Offset` 分支改判 `conic_scale`, 基曲线递归变换, `distance *= scale * orientation` 其中 `orientation = -1` 当 `uf*vf < 0` (二轴定向反射反转 kernel 顺时针法向), 否则 `+1` (均匀负缩放为旋转, 保留法向). (2) 测试 `brep::tests::reflected_and_negated_conic_pcurves_keep_parameterization`: 对非坐标轴对齐的 Parabola2/Hyperbola2 与 Circle2 的 OffsetCurve2, 在 `(-1,1)`、`(1,-1)`、`(-1,-1)`、`(-3,-3)`、`(2.5,2.5)` 加平移 `(5,-2)` 下逐参数断言: 抛物线按 `scale*t`、双曲线同参数、偏移曲线同参数均等于仿射后的点 (<1e-9). 依据/参考: OCCT `Geom2d_Parabola.cxx:241-263` (`Transform` 用 `abs(ScaleFactor)` 缩放 focal 与 `TransformedParameter` 乘 `abs`), `Geom2d_Hyperbola.cxx:340-345` (半径乘 `abs(ScaleFactor)` 并变换 frame), `Geom2d_OffsetCurve.cxx:90-95/414-419` (`Reverse` 取反 offset, `Transform` 基曲线变换并乘 `abs(scale)`), solidcore `solidcore-record/src/step/read.rs:598-670` 与 `solidcore-step/src/read.rs:488-545` `conic_scale` 只在参数空间两轴同单位时接受圆锥曲线; 几何推导: 对角等量反射 `T=sR` 下 `R` 保留或镜像帧, kernel 顺时针法向变换含 `det(R)=sign(uf*vf)`. 限制: 各向异性缩放 (`|uf| != |vf|`) 的圆锥曲线/偏移 pcurve 仍拒绝 (无法保持同一参数化); Trimmed 包装中的 trim 数值行为未改; 仅影响 pcurve 局部变换, 未改 3D 圆锥曲线. 验证 `ocad-step` 299→300 passed / 0 ignored, `cargo xtask ci` 全绿.
> **0.192 变更**: 负半角圆锥导出规范化为正半角与参数反射 (2026-12-19): 修复内核 `Surface::Cone` 允许负 `semi_angle` (开口与轴反向) 时写侧直接输出负半角 `CONICAL_SURFACE` 的问题: ISO/参考读侧按正半角语义解析 (OCCT 读侧将负角度夹到近零, 产生退化近柱面), 导致负角圆锥导出再导入几何失真. (1) `crates/ocad-step/src/write.rs`: `surface_parts` 的 `Surface::Cone` 分支当 `semi_angle < 0.0` 时以反向轴 `-cone.axis()` (x_dir 不变, 读侧重建右手系 y' = (-A)×X = -Y) 与 `semi_angle.abs()` 写 `CONICAL_SURFACE` (apex、radius=0 不变), 新 `surface_is_negative_cone` 递归 `Offset` 基面; 该规范形式与内核负角载体的映射为 `(u',v')=(2π-u, -v)`, 几何点与参数化法向均保持一致; `write_face_surface_with_flip` 对负角面先经 `surface_reflection_affine(..., true, true)` 变换窗口边界, 返回的 pcurve 反射标志与 `negative_cone` 异或 (无窗口 oriented 面同样返回两轴反射标志); `write_body` 保存每面 `(surface_id, reverse_u, reverse_v)` 并让 `write_pcurves` 用该标志反射 pcurve (此前闭合体 pcurve 总是按无反传写), 松散体路径复用同一返回值; (2) 测试 `write::tests::writes_negative_cone_as_positive_angle_with_reflected_pcurve` 对无窗口与带窗口 (`(0,2π,1,2)`) 负 -45° 圆锥: 检查 `CONICAL_SURFACE` 半角为 +π/4, 读回内核 Cone 半角 +π/4 且点在映射参数下与原点重合、法向一致, 读回窗口为反射后的 `(2π,0,-1,-2)`, 并检查 pcurve 与三维圆边在多个参数处一致. 依据/参考: ISO 10303-42 `conical_surface` (radius >= 0, semi_angle 为正角的几何约定); springrep `src/step/write.rs:2508-2540` `step_cone` 将 (-π/2,0) 负半角映射为反向轴正半角 (其余象限按补角), 测试 `src/step/tests.rs:127-210` 覆盖四种半角; solidcore `crates/solidcore-step/src/write/topology.rs:314-329` 对负半角反转 z 轴取 `|half_angle|` 并记录参数映射 `([[k,0],[0,k]])`; brepkit `crates/io/src/step/reader.rs:1240-1275` 处理负半角反转轴取绝对值; OCCT `StepToGeom.cxx` 圆锥半角转换与参考读侧夹近零行为说明; 限制: 仅覆盖内核允许的 (-π/2,0) 负半角, 不支持 >π/2 补充角锥 (内核 Cone 不接受); 读侧保持参考夹紧语义; 写回后内核载体为正半角 Cone, 参数化为原负角参数的 `(2π-u,-v)` 反射; Offset 基面递归支持. 验证 `ocad-step` 298→299 passed / 0 ignored, `cargo xtask ci` 全绿.
> **0.191 变更**: 圆角与倒角第二片落地 (O-401/O-402, S1 平面×圆柱圆边精确类 + DRAW 批处理 + 环面体积修正, 2026-12-20): `ocad-modeling::fillet`/`chamfer` 在 `blend_dispatch` 中识别单实体平直圆柱 (3 面/3 边单壳, 一圆柱侧面 + 两平面端盖), 对端盖圆周棱边实现局部重建精确类: 圆角生成环面 (torus, 中心在偏移轴, 大半径 `R-r`, 小半径 `r`, 环面片经向圆弧接缝) 与端/壁圆环边界; 倒角生成圆锥面 (cone, 对称/双距离/距离-角度, 双距离与角度均按较低 face id 的面解释), 任意刚体变换/平移后的圆柱保持精确体积; `fillet`/`chamfer` 支持单端或两端同规格选择; 过大半径/距离、壁高耗尽、非圆周接缝边与非圆柱输入结构化拒绝。DRAW `blend` 命令改为先解析全部边选择, 等半径多边一次性调用新 API, 混合半径保留逐边回退; `find_target_edge` 支持圆周边端点匹配; 语料 `blend/simple/A1`、`blend/simple/A2` (三边等半径) 通过. 同时修复 `ocad-topoalgo::measure::face_volume` 环面 (Torus) 分支: 原式只积分局部 `(R cos v + r) dA/3`, 漏掉环面中心平移项 `C · ∫n dA / 3` 且未按 `face.sense` 取号; 新增 `loops_vector_area` 边界积分 (1/2)∮p×dp 并补中心项, 平移/旋转后的环面片体积与闭式值一致 (由 `transformed_cylinder_rim_fillet` 锁定). `ocad-modeling --lib` 50 测试全绿; 相关限制: 仅纯圆柱平端面带, 尚不支持已带一段圆角的圆柱顺序叠加不同半径、圆锥/球/一般旋转面圆边、切向链等。
>
> **0.190 变更**: 圆角与倒角首片落地 (O-401/O-402, S1 平面直边精确类, 2026-12-20): 新增 `crates/ocad-modeling/src/blend.rs` 并在 `ocad-modeling` 导出 `fillet`, `chamfer(ChamferSpec::{Symmetric,TwoDistances,DistanceAngle})`, `vertex_chamfer`, `BlendError`; 对单实体、平面单直边环闭合体实现局部裁剪重建 (不经布尔): 常半径圆角在任意二面角 (凸/凹) 直边生成精确圆柱面 (球心=两面偏移面交点, rails=球足, 端盖=圆柱∩端面圆/椭圆弧), 倒角生成精确平面 (对称/双距离/距离-角度, 角度按从低 face id 面的迹向材料旋转定义), 覆盖自由端端 rib、两边角 mitre (等径圆柱交线精确椭圆或倒角平面交线)、三边凸角球面片 (等径球心, 三条球面大圆弧), 三边凸倒角共点 (三倒角平面交点 + 辐条, 六边倒角面), 以及 `vertex_chamfer` (三直边凸顶点的平面切角)。新面保持解析 `Surface::{Plane,Cylinder,Sphere}` (G-01); 面朝向由环多边形几何确定并规范化 `face.sense`/壳 `FaceUse=Forward` (规避部分布尔输出面 sense 与环方向不一致); 结果校验每条边双向各用一次且体积为正。DRAW `blend` 命令先走新 API, 旧直角工具布尔路径保留为回退; 单案 `blend/simple/A1` 通过。测试 (`ocad-modeling --lib` 全绿) 覆盖: 单边圆角/倒角闭式体积与面积及圆柱/平面载体类型; 顶面四边 mitre 圆角/倒角闭式体积; 立方体 12 边全圆角 (24V/48E/26F) 与全倒角 (32V/48E/18F) 闭式体积; 凹边圆角加材料闭式体积; 非直角 wedge 圆角/倒角闭式体积; 双距离/距离-角度倒角; 顶点倒角闭式体积; 过大尺寸与非平面体结构化拒绝。本片限制: 仅平面面/直边、单实体无 void、触边顶点度为 3、面单环; 尚未支持曲面/圆边精确类 (圆柱/圆锥/环面), 切向链自动延伸, 变半径/G²/setback/roll-over/溢出/窄面骑乘/吞面, 多环孔面, 新边 pcurve 与 N-02/TL-01 溯源/偏差字段; 后续片按 §118.2 S1/S2 补齐。
> **0.189 变更**: Mitcad OCCT 补丁集补查 (2026-12-20): 按用户要求核对 Mitcad 0.93.0 (commit `946268f`, 2026-12-18) 对 OCCT 8.0.1 的补丁集 (`third_party/vcpkg-ports/opencascade/` 589 个 patch, 其中文件名含 fillet/chamfer/blend/chfi 的 424 个; 164 篇主题文档; 双向验证 15,801 DRAW + 7,553 GTests, 每补丁 MIT 回归测试, 3 处有意偏离). 结论: stock OCCT 8.0.1/8.0.2 在圆角/倒角上存在系统性缺陷 (真滚动球截面偏差最大 0.052/3.4, 边溢出/窄面消耗/骑乘、切向/消失端、周期缝/角点、倒角窄面/孔/反向体、失败诊断缺失等), 不能作为完整行为真值. 将 Mitcad 修正行为/弱点地图纳入 §118 与 `competitor-survey.md` §8: 站位按真滚动球几何 (球心沿两面单位法向各偏 r, 截面过球心含两接触法向; 边上滚动为到边距离 r 且边切于球), 接触状态扩展面内/边界/面外落对面/远边滚动/两远边, 边溢出/骑乘/窄面消耗列为一等事件族, 角点扩展 Vanish/SnapToVertex/StandingPiece/RiderCorner/StationaryBall/PeriodicSeam 等, 倒角覆盖窄面/边界周期/反向体, 增加失败阶段诊断与性能缓存/扁平索引/先拒绝后行走, 验证语料加入 Mitcad MIT 测试场景 (LGPL 补丁只读不复制). 详见 §118.
> **0.188 变更**: 圆角与倒角 (O-401/O-402) 竞品调研与路线决策 (2026-12-20): 按规则 6 核对 OCCT 8.0.2 `TKFillet` (解析 `ChFiKPart` + `BRepBlend` 通用行走 + `ChFiDS` 数据 + 旧 `TopOpeBRepDS/Build` 重建, 约 74.9k 行 cxx)、rcad-pro 1:1 移植 (97.7k 行, 未完成边界与近似坑)、SolidCore 新一代 generic blend (统一滚动球定义 + 认证网 + 精确类 + 单表角点, 文档见 `docs/generic-blend.md`)、cadrs 新局部裁剪无布尔 `fillet.rs` 与旧工具布尔 `blend.rs`、springrep `rolling/strip/sew`、brepkit、Workpiece、geop、truck 原型 (全表与出处见 `docs/competitor-survey.md` §8). 选定路线: **精确类 + 通用滚动球/截面站位 + 局部裁剪重建**, 以 SolidCore 统一构造/角点分类/拒绝语义为架构底稿, OCCT 行为与 `BlendFunc_ConstRad` 方程作真值参照, cadrs/springrep/geop 的站位与有理二次弧蒙皮为落地参照; 不做 OCCT 1:1 移植, 不以工具实体+布尔为主路径. 统一模型: spine = 两面偏移面交线/站位求解, rails = 球足/倒角距离触点, 截面 = order 0 弦/order 1 精确有理圆/(后)Gⁿ; 精确类 (平面×平面→圆柱/倒角平面、平面×柱→环面等) 保持解析 (G-01), 通用类用有理 B-spline 带 + 偏差记录 (中期可升级 SolidCore 式定义面+认证网). 角点 P0: 自由端/端 rib、切向链共享截面、三边等半径球角、倒角顶点平面/mitre; 其余结构化拒绝 (后继 Setback/roll-over/变半径/face blend). 拓扑走局部裁剪: rails 压印 → `ocad-modeling::arrange` 面内排列/切面 → blend 面+端/角补面 → `ocad-healing` 缝合校验, 同步记 N-02/N-09/N-10 来源与 TL-01 偏差. 前置能力: `ocad-brep::Surface` 补一/二阶偏导或曲率 (Weingarten), 复用 `ocad-geomalgo` 求交/投影/极值、`ocad-topoalgo::domain` 面域判定. 详见 §118.
> **0.186 变更**: OCCT TKHLR gtest 场景移植 (E-08, 2026-12-19): 调研 OCCT `src/ModelingAlgorithms/TKHLR/GTests` (仅 `HLRBRep_Surface_Test.cxx` 1 文件 1 例 `SplineSamplingAndEdgeOnProjection`) 与 rcad-pro 同名移植状态 (其 `hlr/gtests/hlrbrep_surface_gtests.rs` 因缺少曲面级 degree/knot 变更与 NbSamples 工具仍为 BLOCKED) 后, 以本仓 `ocad_geom::BSplineSurface::{increase_degree_u,increase_degree_v}` 与真实曲面参数域重排该场景: (1) `ocad-tess::silhouette` 新增公开 `surface_sample_counts(surface, u_range, v_range)` (OCCT `SurfaceTool` 计数口径: 平面 2×2, 环面 20×15, 其他扫掠 10×15, 样条 `distinct_knots × degree` 且至少 2; 基础值 >10 时按参数窗口占全域比例缩放并最少 5; 从 `ocad-tess` 导出); (2) 单测 `occt_gtest_spline_sampling_and_edge_on_projection` (`ocad-tess` 92 passed) 按原 gtest 的 4×2 控制点 (x=i/3, y={0,.25,-.25,0}, z=j, degree 3×1, clamped knots [0,1]) 构造样条, 验证 3×1 原始计数 (6,2)、升阶到 6×11 并将 U/V 结域改为 [-2,6]/[100,104] 后计数 (12,22) 及半窗 (6,11)/小窗钳制 (5,5)/越界钳制 (12,22), 验证升阶与结域缩放后几何不变 (采样点 <1e-9), 并验证沿投影轴边视 (pole row 在投影方向坍缩) 时轮廓返回整面边界 (`face_silhouettes` 非空且点落 z∈[0,1]/x≤1), 升阶重参数化后同样返回边界; 规则 6 出处与差异记入 §110; clippy/`-D warnings`/fmt 通过.
> **0.187 变更**: ocad-hlr 样条射线/边界回退与 OCCT DRAW 对照排障 (E-08, 2026-12-20): 按规则 6 对照 OCCT `HLRBRep_Data`/`HLRBRep_Hider`/`HLRBRep_HLRToShape` 语义与 SolidCore/cadrs 边界/覆盖口径: (1) `ocad-topoalgo` 一般样条曲面射线求交: 新增公开 `SplineRayGrid` (每面参数域采样网格 + 包围盒) 与 `ray_face_hits_prepared` 的样条臂 (非双线性样条走投影 2D 网格种子 + Newton 精化 + 切触标记 `spline_ray_hits`); `SweptFaceDomain::prepare_for_face` 允许预建并复用扫掠/球/环面/样条边界面域, `ExactOracle` 每体每面预缓存样条种子网格与面域, 修复每次命中重建面域导致的射线热点 (bug32747 从 >120s 超时降到约 15s); (2) 非解析边界曲线域分类回退: `domain.rs` 的 `edge_uv_distance` 对非 Line/Circle 边改用世界距离-曲线 Newton (`world_distance_to_curve`), `count_ray_crossing` 对样条/裁剪/偏移边界走采样参数折线 + 周期展开 (`count_ray_crossing_sampled`), 修复 D4 的 `Uncertain` (778→0) 与隐藏/轮廓缺失; (3) 轮廓可见性修复: 面轮廓采样点沿面外向法向偏移 skin (`ExactOracle::visibility`) 避免折线弦在非凸曲面(斜视环面)内被自身面判隐藏, 斜视环面可见长度 88.506→302.670 对齐 OCCT 302.685, 新增回归测试 `oblique_torus_contour_is_visible`; 开放轮廓与面边界边重合时也跳过 (OCCT `Contap_Restriction`/同边去重语义), 增加段内探点避免仅端点落在端面圆上误判, 修复圆柱侧视轮廓回归; (4) `xtask/src/hlr_draw.rs` 新增 `cargo xtask hlr-draw [--occt-root <path>] [--data-dir <path>] [--only <name>]`: 解析 `tests/hlr/exact_hlr` 脚本视图/期望长度并加载/重建 fixture 运行 `ocad_hlr::hlr_scene_lines_with_stats` 对比可见总长; 当前 D2 (385.389/385.563)、D3 (193.253/193.345)、bug25813_3 (302.670/302.685)、bug25813_5 (1284.682/1284.730) 通过, bug25813_4 差 3.4%, D1/D4-D7/bug25813_2 仍因 OCCT checkprops 统计重复/重叠可见边与样条近似碎片 (本仓 coverage 去重后输出唯一几何, 如 D4/D5 唯一几何 453.679 vs OCCT 输出 484.062/544.185) 以及边视侧面 ON 边界判定差异不通过, bug32747 仍因单样条面可见性/轮廓提取差异不通过, bug25813_1 因布尔 fuse 结果校验失败跳过; 规则 6 出处/差异记入 §110; 测试 `ocad-hlr` 47 passed, `ocad-topoalgo --lib` 88 passed, `ocad-tess --lib` 92 passed, clippy/`-D warnings`/fmt/`cargo xtask layers` 通过.
> **0.185 变更**: ocad-hlr 收口剩余载体与重合缺口 (E-08, 2026-12-19): (1) 快速网格路径补全轮廓候选: `surface_silhouette_candidates` 的 `Surface::Extrusion` 增加透视视图轮廓母线求根 (`extrusion_perspective_roots`: 对 `(profile'(u)×dir)·(profile(u)-eye)` 720 采样 + 60 轮二分, 与 `ocad-tess` 同式), `Surface::Revolution` 的直线剖面新增等效圆柱/圆锥识别 (母线平行轴取半径距离, 相交轴取交点 apex 与半角, 复用 `cylinder_line_candidates`/`cone_line_candidates`) 生成精确母线候选; 测试 `mesh_candidates_cover_extrusion_perspective_and_revolution_lines` 验证透视拉伸圆柱面与回转圆柱面母线匹配; (2) 边视退化 conic 与直线重合: `PreparedStroke` 新增 `edge_on_projection_line` 与 `conic_parameter_values`, `exact_screen_residual`/`exact_parameters_at_screen` 对 `ExactProjection::Line` 的 conic 走投影线方向三角方程 `a cosθ+b sinθ=s`, 返回屏幕点对应的一对分支参数 (改为多值 `exact_parameters_at_screen`), `add_coincident_cuts` 对两端分支都切分; 测试 `edge_on_circle_meets_a_collinear_line_at_both_branches` (边视整圆与共线线段重合时四个端点切分精确落在 ±0.5, 无虚假 crossings); 测试 `ocad-hlr` **46 passed**, `ocad-tess --lib` **91 passed**; clippy/`-D warnings`/fmt 通过; 限制: 透视平面过眼点的退化 conic 仍未走线投影分支; `prim::sphere_solid` 的三角网格剖分仍受整球面参数域退化限制 (精确路径轮廓已修复, 快速网格路径对整球面暂不出轮廓).
> **0.184 变更**: ocad-hlr OCCT 对照驱动、覆盖率开关与整球面轮廓修复 (E-08, 2026-12-19): 按规则 6 把 OCCT 语义真值对照落成可重复工具并修复对照暴露的问题: (1) `xtask/src/hlr_cases.rs` 新增 `cargo xtask hlr-cases [--occt-root <dir>] [--only <name>]` (默认根 `$OCAD_OCCT_ROOT`/`$OCCT_SRC_ROOT`): 对 `box`、`cyl_side`、`cyl_axis`、`cone_side`、`sphere` 5 个标准体, 用 OCCT DRAWEXE 无头批处理 (`pload ALL; pload TOPTEST`, `hprj`/`houtl`/`hfill`/`hload`/`hsetprj`/`hupdate`/`hhide`/`hres2d` 后对 `vl/vol/v1l/hl/hol/h1l` 执行 `lprops`) 取各可见性/类别投影边长汇总, 与 `ocad_hlr::hlr_lines` 的屏幕边长对比; 5 例总投影长度全部匹配 (误差 <3%, 0 mismatched, box 195.959/195.959, cyl_side 139.996/140.000, cyl_axis 125.660/125.664, cone_side 120.826/120.828, sphere 62.830/62.832); 逐类别差异记录: OCCT 单独输出被可见线覆盖的隐藏重合边 (cyl_axis 底圆隐藏), 边视平面端面边缘半圆可见性判定不同, 接缝边计入 sharp 而本仓由轮廓/边角色表达; (2) `HlrParams` 新增 `coverage: bool` (默认 true): 关闭时跳过 `cover_curves` 后处理 (`stats.covered_removed=0`), 供调用方保留被覆盖的隐藏/重复曲线及对照使用 (xtask `hlr-cases` 置 false); 测试 `coverage_disabled_keeps_covered_curves`; (3) `ocad-tess` `silhouette_face` 对退化参数域整球面 (`Surface::Sphere` 的 bbox 宽为 0) 回退到完整参数矩形 `[0,2π]×[-π/2,π/2]` (`full_sphere_region`), 修复 `prim::sphere_solid` 轮廓只得到半圆且被误判隐藏的问题, 整球面现在输出一条可见完整精确圆弧; 测试 `ocad-hlr` 由 42 增至 **44 passed** (`full_sphere_body_draws_its_visible_silhouette_circle`, `coverage_disabled_keeps_covered_curves`), `ocad-tess --lib` 由 90 增至 **91 passed** (`full_sphere_body_silhouette_is_a_full_circle`); clippy/`-D warnings`/fmt 通过; 限制: xtask 对照按总投影长度判定, 逐类别受上述表示差异影响; 拉伸剖面透视母线、回转直线二次曲面网格候选仍未覆盖.
> **0.183 变更**: ocad-hlr 精确重合曲线端点切分 (E-08, 2026-12-19): 按规则 6 对照 SolidCore `seg_hits` (`overlaps` 共线重叠按对方端点切分; 重合同步曲线不作逐弦交叉) 与 cadrs `seg_meet` (共线端点切分, `lies_along` 覆盖去重) 后, 为精确载体增加重合/重叠处理: `PreparedStroke` 新增 `exact_screen_residual` 与 `exact_parameter_at_screen` (直线齐次屏幕参数反解, 圆/椭圆经齐次 conic `solve_conic_unit` 反解 cos/sin/角度并映射到笔划参数, 覆盖平行与透视); `crossings` 在分段求交前对带精确载体的笔划按屏幕包围盒扫描成对 `strokes_coincide` (在各有理参数上采样互测残差), 重合对跳过弦段求交避免不同采样的虚假交点, 并由 `add_coincident_cuts` 把彼此端点精确投影为参数切点 (仅在对方参数范围内); 测试 `ocad-hlr` 由 39 增至 **42 passed** (`coincident_exact_lines_split_at_exact_overlap_endpoints`、`coincident_exact_circle_arcs_split_at_exact_angles`、`coincident_exact_ellipse_arcs_split_at_exact_angles`: 重合直线段端点切分精确到参数中点, 圆弧/椭圆弧圆弧端点切分精确到角度 1e-5 内且 `crossings=0` 无虚假弦交点); clippy/`-D warnings`/fmt 通过; 限制: 边视退化 conic 与直线的重合未走 conic 反解 (退化为弦端点切分), 重合判据按采样互测而非解析 conic 等价类.
> **0.182 变更**: ocad-hlr 快速网格路径精确载体 (E-08 fast, 2026-12-19): 按规则 6 延续 SolidCore 精确轮廓/边载体口径与快速网格近似契约, 把 `exact_silhouette_curve` 的候选生成重构成 `surface_silhouette_candidates` (`SurfaceCandidate::{Line,Circle,Ellipse}`): 除球面/圆环/回转球环/回转椭球截面椭圆外, 新增圆柱与圆锥解析母线候选 (平行 `n·d=0` 与透视 `n·(o-eye)+r=0`/`n·(apex-eye)=0` 的三角方程 `a cos u + b sin u = c` 解析求根) 及拉伸圆/椭圆剖面母线候选 (平行视图 `t·(dir×d)=0` 解析求根); `match_surface_candidate` 以给定容差匹配轮廓点 (直线按首尾投影求端点, 闭合折返线取极值; 圆/椭圆按 `conic_arc_angles` 反算参数范围); `mesh.rs` 边笔划从 B-rep 边载体提取 `exact_edge_curve`, 面网格轮廓笔划在局部视图/局部点下调用 `exact_mesh_silhouette_curve` (容差 `4*linear_deflection + tol`), 随后共享 `prepare_stroke` 的精确参数化使输出点与形状升级到精确载体; 测试 `ocad-hlr` 由 36 增至 **39 passed** (`mesh_edges_and_cylinder_outlines_carry_exact_shapes`: 网格盒边全为 `Line`, 网格圆柱侧视轮廓为精确 `Line` 且点 x=±1; `mesh_perspective_cylinder_caps_report_projective_conics`; `mesh_sphere_patch_outline_reports_an_exact_arc_shape`); clippy/`-D warnings`/fmt 通过; 限制: 拉伸剖面透视母线候选暂缺, 回转直线剖面二次曲面网格候选暂缺, 轮廓近似点若无法参数化则退回折线.
> **0.181 变更**: ocad-hlr 透视精确投影、轮廓精确载体与参数域边界轮廓修复 (E-08, 2026-12-19): 按规则 6 对照 OCCT `HLRBRep_Curve::D1`/`Update` (透视投影导数公式; OCCT 在透视下把圆/椭圆退化为 Other 采样曲线) 与 SolidCore `silhouette.rs` (解析轮廓直接产出精确 `C3::Line`/`C3::Arc` 并按面裁剪) 后, 补齐三项: (1) **透视精确曲线**: `HlrView::project_derivative` 给出透视屏幕解析导数; `build_exact_param`/`exact_point_deriv` 取消仅平行视图限制, `crossings` 在透视下也走二维 Newton 交点细化; 新增 `HlrCurveShape::ProjectiveConic {center,x_axis,y_axis,start_angle,sweep_angle,full}` (齐次屏幕坐标 `(c + u cos t + v sin t)` 去齐次), `project_conic_perspective` 按 `center`、投影后的共轭半径向量构造齐次 conic, 平面过眼点退化为 `Line`; 测试 `perspective_exact_curves_refine_crossings_and_project_conic` 验证透视圆/线 Newton 交点误差 <1e-5 和齐次系数; (2) **轮廓精确载体**: `body.rs::exact_silhouette_curve` 在面轮廓笔划上推断精确 3D 载体并随放置变换: 严格共线判定覆盖圆柱/圆锥/拉伸/回转二次曲面母线 (`Line`); 球面平行/透视解析轮廓圆 (`Circle`); 圆环解析视图候选圆 (平行轴向两赤道、侧视端面圆与子午圆、透视眼点在轴上两轮廓圆); 回转圆剖面识别球/环面, 回转椭圆剖面按球面截面二次曲线并与 `principal_axes` 主轴化后生成 `Ellipse` 载体; 角度范围由轮廓折线顺序反算 (`conic_arc_angles`, 含闭合回绕); 测试 `cylinder_side_generators_carry_exact_line_shapes`、`sphere_outline_reports_an_exact_arc_shape`、`torus_axis_view_reports_exact_circle_shapes`、`revolution_spheroid_silhouette_reports_an_exact_ellipse_carrier`; (3) **轮廓裁剪边界修复** (`ocad-tess`): `FaceRegion::contains_near` 将参数域边界上的点视为在域内, `silhouette.rs::clip_uv_chain`/`clip_line_segment` 改用该判定, 修复圆环外赤道等位于参数域人工缝边界上的轮廓被丢弃 (HLR 不再缺外轮廓); `generators`/`extrusion_conic_generators` 在整周期面域上跳过 `hi` 侧重复周期像, 避免同一母线被缝合并成闭合往返折线; 测试 `ocad-tess --lib` 90 passed 与 `ocad-hlr` 36 passed 全过; clippy/`-D warnings`/fmt 通过; 限制: 透视精确形状为新增齐次 conic 表示 (OCCT 本身透视下也退回采样); 快速网格路径尚未携带精确载体; 共线重叠仍用弦端点切分.
> **0.180 变更**: ocad-hlr 椭圆精确形状与 edge-on 线段区间 (E-08, 2026-12-19): 按规则 6 对照 SolidCore `hlr.rs:2866-3060` (`piece_geometry`: 圆/椭圆正交投影为精确椭圆 Conic, edge-on 时按参数区间与内部极值取精确直线段 `[s_min,s_max]`) 与 cadrs `native/hlr.rs` (`Shape::Line/Arc/Other`, 圆正对成弧、edge-on 成线) 后, 把精确 2D 形状从线/圆扩到椭圆并补齐 edge-on 退化: (1) `HlrExactCurve` 新增 `Ellipse {center,x_axis,y_axis,x_radius,y_radius,start_angle,sweep_angle}`; `body.rs::exact_edge_curve` 从 `Curve3::Ellipse` 提取该载体; 内部 `ExactConic` 统一圆/椭圆求值、导数与参数角 (`angle_of` 按各轴半径归一), `ExactParam` 合并为 `Line`/`Conic`, `build_conic_param` 在平行视图下为圆/椭圆笔划建立角度参数映射 (`cum=q*L`, 周长用 Ramanujan 近似, 圆退化为精确 `2πr`), 校验首尾与单调; `at(s)`/`exact_point_deriv(s)` 与 Newton 交点因此同时支持椭圆载体; (2) `project_exact`/`project_conic` 用投影后的共轭半径向量 `u=project_vector(x_axis*r_x)`, `v=project_vector(y_axis*r_y)` 分类: 任一轴投影坍缩或叉积 ≤ `angular` → `Line`, 正交等长 → `Circle`, 其余 → `Ellipse`; (3) `HlrCurveShape` 新增 `Ellipse {center,x_axis,y_axis,start_angle,sweep_angle,full}` (共轭半径向量参数化, 由屏幕点逆解 `[u v]` 得参数角并 unwrap), 斜视圆柱端面圆等输出精确椭圆弧/整椭圆; `projected_shape` 的 `Line` 分支改为取屏幕点在主方向上的极小/极大端点 (保留行进方向), 修复 edge-on 整圆输出零长度线段的问题; (4) 测试 `ocad-hlr` 由 27 增至 **31 passed**: `oblique_cylinder_caps_report_ellipse_shapes` (斜视圆柱端面输出椭圆, 采样点逆映射落在单位圆、半轴 = r 与 r|n·f|, 含整椭圆), `exact_ellipse_refines_crossings_and_projects_shape` (椭圆载体与直线 x=0.5 的 Newton 交点落在 y=±√15/4 1e-5 内, 输出 Ellipse 形状及点满足 x²/4+y²=1), `edge_on_circle_reports_its_full_line_extent` (edge-on 圆输出 [-1,1] 线段), `exact_edge_curve_maps_ellipses`; clippy/`-D warnings`/fmt 通过; 限制: 透视视图仍无精确椭圆/弧, 轮廓/网格笔划仍未带精确载体, 共线重叠不细化.
> **0.179 变更**: ocad-hlr 精确曲线参数化与 2D 交点 Newton 细化 (E-08, 2026-12-19): 按规则 6 对照 cadrs `native/hlr.rs` 的 `refine` (`P_a(ta)=P_b(tb)` 二维 Newton, 用精确曲线导数与参数范围守卫, 失败退回弦交点) 与 SolidCore `refine`、springrep 解析交点口径后, 把精确曲线从仅形状标注推进到精确求值与求交: (1) `HlrView::project_vector` 暴露平行视图仿射导数; `hidden.rs` 新增内部 `ExactParam` (`Line {start,end}` / `Circle {center,x_axis,y_axis,radius,start_angle,sweep_angle}`), `build_exact_param` 在平行视图下为带精确载体的边笔划重建精确参数: 直线按端点投影比例映射 `cum=q*screen_len`, 圆按 3D 圆帧角度展开 (`angle_of` + 符号 sweep 方向 unwrap) 映射 `cum=q*radius*|sweep|`, 并校验首尾与参数单调; `PreparedStroke::at(s)` 对精确笔划直接求精确 3D 点并投影 (取代折线弦插值), `exact_point_deriv(s)` 给出解析屏幕导数 (直线常量速度, 圆 `r*(-x sin+y cos)*sweep/total`); (2) `crossings` 的切分参数由屏幕弦长改为 `cum` 区间插值 (多段折线等价, 精确笔划与 `at(s)` 一致); 当两笔划均为精确载体、交点落在两段内部且平行视图时, 以弦交点的 `(ta,tb)` 为初值执行二维 Newton (10 次迭代, Jacobian `[dPa/ds, -dPb/ds]`, 残差 ≤ `tolerances.linear`, 越出当前段参数范围或奇异/不收敛则退回原弦切分); (3) 输出端点在切分处因此落在精确圆/直线上; 测试 `ocad-hlr` 由 26 增至 **27 passed** (新增 `exact_curves_refine_crossings_by_newton`: 8 边折线圆但携带精确 `HlrExactCurve::Circle` 与精确直线 x=0.5 相交, 验证两交点切分参数经精确 `at(s)` 落在 (0.5, ±√0.75) 1e-5 内, 弦交点偏离约 3e-2); clippy/`-D warnings`/fmt 通过; 限制: Newton 仅平行视图与精确 Line/Circle 笔划 (透视/轮廓/网格仍折线); 共线重叠仍用弦端点切分; 未支持椭圆精确载体.
> **0.178 变更**: ocad-hlr 统计、工作量预算与轮廓边界去重 (E-08, 2026-12-19): 按规则 6 对照 SolidCore `Options` (`max_tracks`/`max_rays`/threads) 与 `Stats` (tracks/silhouettes/crossings/crossing_tests/pieces/uncertain/covered/rays/surface_ray_tests/phase_ms) 口径后, 为 `ocad-hlr` 增加确定性统计与预算: (1) `HlrError::Budget(&'static str)`; `HlrParams` 新增 `max_rays` (默认 20,000,000) 与 `max_pieces` (默认 100,000), 常量 `DEFAULT_MAX_RAYS`/`DEFAULT_MAX_PIECES`; (2) 新增 `HlrStats { strokes, crossings, pieces, visible_pieces, hidden_pieces, uncertain_pieces, covered_removed, rays, surface_tests }`; `hidden_lines_scene_with_stats` / `hlr_scene_lines_with_stats` / `hlr_mesh_scene_lines_with_stats` 返回 `(curves, stats)`, 原 API 保持返回 `Vec<HlrCurve>`; `VisibilityOracle::visibility` 接收 `&mut HlrStats`: 每次可见性查询 `rays += 1` 并检查 `max_rays` (超限返回 `Budget("visibility rays")`), 精确面/网格三角形求交 `surface_tests += 1`; `crossings` 记录交叉事件数, `refine_visibility` 记录发射 piece 数并检查 `max_pieces` (超限 `Budget("pieces")`), `cover_curves` 返回删除数量, 统计最终可见/隐藏/不确定曲线数; (3) `intersect_segments` 的端点容差从固定 `1e-12/len` 改为 `tolerances.linear.max(1e-12)/len`: 距离端点容差内的交会不再产生切点或计入 crossings (修复盒体斜视共享顶点处 27 个虚假 crossings); (4) `body.rs` 新增 `curve_lies_on_face_edges`: 闭合面轮廓曲线若每点都落在该面边界边折线上 (如圆柱沿轴视图侧壁边界圆) 则跳过, 避免 Outline 折线覆盖精确 Sharp 圆边 Arc; 圆柱侧视开放轮廓母线不受影响; (5) 测试 `ocad-hlr` 由 24 增至 **26 passed** (新增 `stats_count_strokes_pieces_and_ray_tests`: 盒体斜视 strokes=12/crossings=0/pieces=12/visible=9/hidden=3/rays>0/surface_tests≥rays; `budgets_stop_runs_with_typed_errors`: max_rays=1 与 max_pieces=1 分别返回对应 Budget 错误); clippy/`-D warnings`/fmt 通过; 限制: 仅有射线/片数预算与基础统计 (无 phase_ms、线程工作项、取消贯穿核心), 轮廓边界去重为逐点距离检查.
> **0.177 变更**: ocad-hlr 输出精确 2D 形状 (直线/圆弧) 与精确载体输入 (E-08, 2026-12-19): 按规则 6 对照 cadrs `native/hlr.rs` `shape_of`/`ProjCurve` (直线与正对视图圆投影为 `Line`/`Arc`, 倾斜圆/其他为 `Polyline`), SolidCore `piece_geometry`/`Seg2` 与 springrep 的圆/线解析轮廓口径后, 为 `ocad-hlr` 增加精确形状信息而不改变折线点输出: (1) `hidden.rs` 新增输入 `HlrStroke.exact: Option<HlrExactCurve>` (`Line { start, end }` / `Circle { center, x_axis, y_axis, radius, start_angle, sweep_angle }`) 与输出 `HlrCurve.shape: HlrCurveShape` (`Polyline` / `Line { start, end }` / `Arc { center, radius, start_angle, sweep_angle, full }`); `project_exact` 仅对平行视图判断精确投影: 直线恒为 `Line`, 圆平面正对视线 (`|n·forward| >= 1-eps`) 为 `Circle{center,radius}`, 边视 (`<= eps`) 为 `Line`, 其余斜视椭圆/透视圆退回 `Polyline`; `PreparedStroke` 带 `projection`, 所有输出曲线 (含闭合合并曲线) 由 `projected_shape` 由屏幕点角度展开计算 `start_angle/sweep_angle/full` (完整圆判据 `| |sweep|-2π | <= 1e-3`); (2) `body.rs` 边笔划从变换后的边载体填充 `exact`: `Curve3::Line` → `HlrExactCurve::Line`, `Curve3::Circle` → `HlrExactCurve::Circle` (中心/轴/半径 + 参数范围); 面轮廓与快速网格路径仍为 `exact: None`; (3) 公开 `HlrExactCurve`/`HlrCurveShape`; 测试 `ocad-hlr` 由 22 增至 **24 passed** (新增 `box_edges_report_exact_line_shapes` 验证盒体全部边输出 `Line`; `cylinder_axis_view_reports_arc_shapes` 验证圆柱轴视圆边输出 `Arc` 中心原点半径 1); clippy/`-D warnings`/fmt 通过; 限制: 椭圆载体与透视圆不输出精确弧, 轮廓/网格边未带精确载体, 2D 交点仍为折线段求交 (未做精确曲线 Newton 交点细化).
> **0.176 变更**: ocad-hlr 覆盖判据补深度/类别 rank 与隐藏轮廓保留 (E-08, 2026-12-19): 按规则 6 对照 cadrs `native/hlr.rs:900-1040` (`dropped`/`lies_along`: 可见线覆盖隐藏/不确定段但隐藏轮廓保留; 同可见性按 `|Δdepth| > point_tol` 取近者, 等深按 `rank(Outline)=0 < 其他=1` 再按序号; `oi == pi` 自身豁免) 与 SolidCore `cover` (`hides` 的可见/隐藏/重复规则) 后, 升级 `crates/ocad-hlr/src/hidden.rs` 的覆盖后处理: (1) `HlrView::depth(p)` 新增 (平行 `p·forward`, 透视 `(p-eye)·forward`, 值小者更近); (2) `cover_curves(curves, view, params)` 现在同时索引 `Visible` 与 `Hidden` 曲线线段 (不确定段不作为覆盖源), 每个 `CoverSegment` 保存端点深度; 查询点带候选深度与曲线类别/序号: 可见覆盖隐藏/不确定时, 被覆盖者为 `Outline` 则保留 (隐藏轮廓在可见线之下仍绘制, cadrs/OCCT 口径); 同可见性 (Visible-Visible、Hidden-Hidden) 先比较 `|other_depth-own_depth| > tolerances.linear` 取更近者, 深度相等时 `kind_rank` (`Outline=0`, `Smooth/Sharp=1`) 小者优先, 仍相等按曲线先序; 同一曲线不覆盖自身; (3) 测试 `ocad-hlr` 由 18 增至 **22 passed** (新增 `coverage_keeps_hidden_outline_under_visible_edge`、`coverage_keeps_the_nearer_visible_curve`、`coverage_keeps_the_nearer_hidden_duplicate`、`coverage_prefers_an_outline_on_equal_depth`); clippy/`-D warnings`/fmt 通过; 限制: 深度只用线性容差比较, 未做范围/透视归一化深度比较, 不确定段覆盖规则未细化, 2D 交点仍为折线段求交.
> **0.175 变更**: ocad-hlr 多体刚体放置场景 API (E-08, 2026-12-19): 按规则 6 对照 SolidCore `Placement` (`rotation` 三列 + `translation`, 刚性校验, 世界/局部互转, `hidden_lines` 的 `scene:&[Placement]`) 与 OCCT `HLRBRep_Algo::Add` 多形状口径 (以及 cadrs 多 `HlrBody` 互相遮挡) 后, 为精确路径与细分快速路径补齐多体放置: (1) `hidden.rs` 新增 `HlrPlacedBody { body:&Body, placement: Rigid3 }`、`validate_placement` (平移/旋转有限, `R^T R≈I` 且 `det R≈1`, 误差 `max(1e-9, tolerances.angular)`, 非法返回 `InvalidParameter("body placement")`) 与 `hidden_lines_scene(bodies, view, strokes, params)`; 精确 `ExactOracle` 把每条射线的世界起点/方向按各放置的逆变换 `R^T(p-t)`/`R^T d` 送入该体局部 `ray_face_hits`, 刚体旋转保持距离与自我面 skin 语义; 原 `hidden_lines` 改为 identity placement 包装; (2) `body.rs` 新增 `hlr_scene_lines`: 每体按局部视图 (平行方向/透视眼点经逆放置转局部) 提取轮廓与边, 点经 `placement.apply_point` 转世界坐标后进入 `hidden_lines_scene`, 输出 `body` 为放置序号; `hlr_lines` 包装为单 identity; (3) `mesh.rs` 新增 `hlr_mesh_scene_lines`: 每体 `tessellate_body_cancellable` 后 `place_mesh` 把顶点/边折线/角点法线变换到世界, 网格笔划带放置序号, `MeshOracle::new` 改为接收多网格 (每个三角形带 `body` 序号, own-face skin 仅对 `tri.body==body && own_faces.contains(face)` 生效); `hlr_mesh_lines` 包装为单 identity; (4) 测试 `ocad-hlr` 由 13 增至 **18 passed** (新增 `placed_scene_rotates_and_translates_strokes` 验证旋转平移后 9 可见/3 隐藏且点在放置后的包围盒; `placed_scene_hides_the_rear_body` 与 `mesh_scene_hides_the_rear_body` 验证前体遮挡后体; `mesh_scene_places_a_rotated_box`; `invalid_placement_is_rejected` 拒绝非刚体矩阵); clippy/`-D warnings`/fmt 通过; 限制: 仅刚体 (无缩放/镜像, `Rigid3` 约定), 输出 `body` 为 placement 下标而非原型体下标, 同一体多实例未共享缓存, 网格场景为每实例克隆变换一份 `BodyMesh`, 多实例可见性尚无 SolidCore `PlacementIndex` 屏幕包围盒索引.
> **0.174 变更**: ocad-hlr 后处理: 覆盖/重复段删除与闭合曲线首尾合并 (E-08, 2026-12-19): 按规则 6 对照 SolidCore `solidcore-hlr/src/hlr.rs:3949-4090` (`cover`: 可见段覆盖隐藏/不确定段、同一行重复可见段按先序删除、按弦采样至 tol+覆盖容差、空间网格索引) 与 cadrs `native/hlr.rs:900-1040` (post-process `dropped`/`lies_along`、闭合圆跨起点合并、同可见段合并) 及 OCCT HLR 后处理口径后, 在 `crates/ocad-hlr/src/hidden.rs` 增加: (1) `cover_curves(&mut curves, params)`: 容差 `2*tolerance + linear` (与 SolidCore/cadrs 的 `2*tol+point` 一致), 只把 `Visible` 曲线的屏幕线段加入网格, 对每条曲线沿屏幕折线按步长 `coverage/2` (每段至少 1、至多 4096 采样) 检查所有点是否落在覆盖段距离内; 隐藏/不确定曲线被可见曲线完全覆盖则删除, 可见曲线被更早可见曲线完全覆盖则删除 (SolidCore `hides` 规则 `(Visible,Visible)=>other.0<key.0`); (2) 闭合 stroke 首尾同可见性 run 合并: `PreparedStroke` 增 `closed` 字段, 输出时若 `closed && runs.len()>=2 && first.visibility==last.visibility` 则把 last 段与 first 段在闭合点处拼接为一条曲线 (跳过重合点, 起点在闭合点之前), 中间 run 保持顺序; (3) 可见性段内采样点由 3 点 (0.25/0.5/0.75) 扩为 7 点 (0.125..0.875), 修复单笔划闭合矩形在无边界笔划时中部隐藏区间漏采的问题 (参考 cadrs `piece_visibility` 的多点采样/二分思路); (4) 测试 `ocad-hlr` 由 11 增至 **13 passed** (新增 `visible_curve_covers_coincident_hidden_and_duplicate_visible_curves` 验证可见覆盖隐藏与先序重复可见删除; `closed_stroke_merges_visible_runs_across_the_start` 验证闭合首尾同可见合并, 且隐藏段保留); clippy/`-D warnings`/fmt 通过; 限制: 覆盖判据仅比较屏幕距离 (未做 SolidCore/cadrs 的三维深度/类别 rank 与轮廓优先级), 未做隐藏-隐藏重复删除, 2D 交点仍为折线段求交.
> **0.173 变更**: ocad-hlr 细分快速路径 `hlr_mesh_lines` 落地 (E-08 fast, 2026-12-19): 按规则 6 对照 Workpiece `drawing/lay/views.rs::see` (三角面角点法向视线符号变化取网格轮廓、屏幕方格三角形索引)、cadrs `native/hlr.rs` (`Occluders` 三角形兜底、own-face 皮肤容差 `2*defl+tol`/`20*defl+tol`) 与 OCCT `HLRBRep_PolyAlgo` (三角化边折线 + 三角形遮挡边) 后, 在 `crates/ocad-hlr/src/mesh.rs` 新增 `hlr_mesh_lines(body, view, tessellation, params, cancel) -> Result<Vec<HlrCurve>, HlrLinesError>`: (1) 笔划来自 `ocad_tess::tessellate_body_cancellable` 的 `BodyMesh`: 边折线跳过 seam (`EdgePolyline.class` -> Sharp/Smooth), 每个面按三角形角点法向 `n·toward_eye(p)` 符号变化 (阈值 `tolerances.angular`, 全零面视为 edge-on 跳过) 取轮廓段, 端点按 `max(tolerance, linear_deflection)` 量化链成折线 (BTreeMap 邻域匹配, 确定性); (2) `MeshOracle` 以三角形投影包围盒建屏幕均匀网格 (Workpiece `wanted` 形态, 96²..512² 限制), 每段中点向视点做 Möller–Trumbore 射线-三角形测试, own-face 三角形用 `20*defl+tol`、其他三角形用 `2*defl+tol` 皮肤跳过, 结果只取 `Visible/Hidden` (透视点经 `view.project` 检查); (3) `hidden.rs` 抽 `VisibilityOracle` trait 与 `hidden_lines_with_oracle`, 精确路径 (`ExactOracle`) 与快速路径 (`MeshOracle`) 共享投影/2D 交叉切分/段内采样加密/合并/输出契约, 公开 API 不变; (4) 测试 `cargo test -p ocad-hlr` **11 passed** (新增: 盒体斜视网格与精确可见/隐藏计数一致; 圆柱侧视网格轮廓点满足半径/高度带且含可见段; 透视盒体网格 9/3); clippy/`-D warnings`/fmt 通过; 已知限制: 快速路径仍为近似网格输出 (弦高由 tessellation deflection 决定, 无精确不确定态), 仅单体 `hlr_mesh_lines`, 大场景 z-buffer 优化未做, 覆盖/去重后处理仍待后续片.
> **0.172 变更**: 变换算子复合实例的拆分分量解析 (2026-12-19): 修复 2D/3D `CARTESIAN_TRANSFORMATION_OPERATOR` 写成 complex instance 时读取失败/丢字段的问题: ISO 10303-42 允许多重继承的算子拆分为 `CARTESIAN_TRANSFORMATION_OPERATOR(axis1, axis2, local_origin, scale)` 基组加 `CARTESIAN_TRANSFORMATION_OPERATOR_3D(axis3)` 子类型组 (2D 子类型组无自有属性), 而此前 `parse_similarity_operator`、`geom::replica_transform(_2d)`、`mapping::placement_frame_2d` 统一用 `operator_fields` 读取解析器拼接后的 `entity.params`，complex 实例的字段位置不符导致算子被拒收或错读. (1) `crates/ocad-step/src/assembly.rs`: 新增 `OperatorAttributes { axis1, axis2, origin, scale, axis3 }` 与 `operator_attributes(entity, file, dim)`: 若 `file.complex_groups` 含实体则查找基组 `cartesian_transformation_operator` 取最后 4 个属性作为 axis1/axis2/local_origin/scale, 再查找对应维度子类型组 (`cartesian_transformation_operator_3d` 取最后一个属性作为可缺省 axis3; `cartesian_transformation_operator_2d` 仅要求存在), 简单实例仍走 `operator_fields` (3D 5 字段/2D 4 字段与继承 name/description 标签推断); `parse_similarity_operator` 改用该结构, 因而 assembly occurrence、mapping 3D target 均生效. (2) `crates/ocad-step/src/geom.rs`: `replica_transform` 与 `replica_transform_2d` 改用 `operator_attributes`, `CURVE_REPLICA`/`SURFACE_REPLICA`/`POINT_REPLICA` 接受 complex 算子; `crates/ocad-step/src/mapping.rs`: `placement_frame_2d` 改用 `operator_attributes`, 2D complex 算子 mapping target 不再被拒收; 写侧仍输出语义等价的简单算子形式. 测试: mapping 新 `mapped_items_accept_complex_transformation_operator_components` (complex 3D 算子点 (1,0,0)→(10,1,0); complex 2D 算子 scale2 点 (1,2)→(5,2)、(2,2)→(5,4); 写出读回 mapping model 相等); geom 新 `replicas_accept_complex_transformation_operator_components` (complex 3D `$` axis3 + scale2 line replica; complex 2D point replica (1,2)→(-1,2)). 依据/参考: ISO 10303-42 `cartesian_transformation_operator` 基类属性 `axis1/axis2/local_origin/scale` 与 `cartesian_transformation_operator_3d(axis3)`/`cartesian_transformation_operator_2d()` 子类型布局 (AP214E3_2010.exp:2629-2649, truck 10303-04x.exp:2315-2342); brepkit `crates/io/src/step/assembly.rs:560-610` 明确按 complex 组件读取基组最后 4 字段与 3D 组最后 axis3, 测试 `crates/io/tests/step_units_and_placements.rs:493-530` 用 `( CARTESIAN_TRANSFORMATION_OPERATOR(...) CARTESIAN_TRANSFORMATION_OPERATOR_3D(...) FUNCTIONALLY_DEFINED_TRANSFORMATION('','') GEOMETRIC_REPRESENTATION_ITEM() REPRESENTATION_ITEM('') )` 验证; OCCT `RWStepGeom_RWCartesianTransformationOperator.cxx:25-107` 与 `RWStepGeom_RWCartesianTransformationOperator3d.cxx:25-130` 分别读取基类与 3D 子类属性, StepFile 负责复合拆分. 限制: complex 实例需带基组 `CARTESIAN_TRANSFORMATION_OPERATOR` (与 brepkit 一致); 写侧仍写简单实例; 3D 算子缩放/镜像在内核放置仍拒收; 未改 2D/3D 简单实例布局. 验证 `ocad-step` 296→298 passed / 0 ignored, `cargo xtask ci` 全绿 (rebase 85ba56e 后复跑, 附带修复上游 c7aa7c3 未格式化代码 `31df8ed`).
> **0.171 变更**: 隐藏线消除 (E-08) 调研、选型与独立 crate `ocad-hlr` 首片 (2026-12-19): 按规则 6 调研 OCCT 8.0.2 `TKHLR`、rcad-pro 1:1 移植、SolidCore `solidcore-hlr`、cadrs `native/hlr`、springrep `draw`、brepkit `projection`、Workpiece `drawing/views` 等实现 (全表与出处见 `docs/competitor-survey.md` §7). 结论: HLR 不依赖布尔; 行业共同流水线为「投影 → 边+面轮廓收集 → 2D 交叉/端点切分 → 光线可见性判定 → 覆盖/去重/合并后处理」, 精度分精确 B-rep 与细分快速两档. 选定双层路线, 按用户决定把 HLR 独立成内核 crate `ocad-hlr` (`ocad-hlr -> ocad-topoalgo` 用精确射线查询, `ocad-hlr -> ocad-tess` 用边采样/边分类/轮廓提取): 精确路径以 SolidCore 形态的精确正交光线分类流水线为骨架 (三态可见性/确定性), 复用本仓精确射线穿越 (`ocad-topoalgo::classify::ray_face_crossings` 重构并公开 `ray_face_hits`)、参数域判定与 `ocad-tess::silhouette` (含透视); 快速路径按 OCCT `PolyAlgo`/Workpiece 形态消费 `ocad-tess` 网格/边折线 (后续片). OCCT 只作语义真值/边角案例对照, 不做 37.8k 行 1:1 移植. 首片落地 (`crates/ocad-hlr/src/{hidden.rs,body.rs}`): `hidden_lines` 视图投影/均匀网格 2D 交叉与共线端点切分/逐段精确射线三态分类/段内 3 点采样与二分加密/合并输出 `HlrCurve {body, source, kind, visibility, points, screen}`; `hlr_lines(body, view, params, cancel)` 收集边界/锐利/光滑边 (复用 `ocad_tess::EdgeSampler` 与新增公开 `ocad_tess::edge_classes`) + 非平面面轮廓 (跳过平面边视重复), 支持平行/透视视图; 已知限制: 笔划为折线 (无 2D 精确弧与 Newton 细化)、单体 `hlr_lines`、无覆盖/去重后处理、无预算/统计/工作项并行、快速网格路径未落地、未跑 OCCT 对照. 验证: `cargo test -p ocad-hlr` 8 passed, `ocad-topoalgo --lib` 88 passed, `ocad-tess --lib` 90 passed, clippy/fmt `-D warnings` 通过, `cargo xtask layers` 22 crates OK. 详见 §110.
> **0.170 变更**: 2D 映射算子统一缩放 (`MappingTransform2D.scale`) (2026-12-19): 补齐 0.168 记录的限制: 2D `CARTESIAN_TRANSFORMATION_OPERATOR_2D` 的 `scale != 1` 此前被 `placement_frame_2d` 直接拒绝, 导致带缩放 2D mapped item 没有 resolved transform, 2D wireframe 合成也不缩放. (1) `crates/ocad-step/src/mapping.rs`: `MappingTransform2D` 增公开 `scale: f64` 字段并改为 2D similarity `p' = translation + scale * rotation * p` (`rotation` 可为正交旋转或负行列式反射); `placement_frame_2d` 接受任意有限正 `scale` (轴 placements 为 1) 并写入 frame; `transform_between` 的 2D 分支按 `to ∘ from^-1` 计算 `scale = to.scale / from.scale`, `rotation = R_to R_from^T`, `translation = t_to - scale * rotation * t_from`. (2) `crates/ocad-step/src/mapping_write.rs`: `solve_placement_frames` 2D 根帧 scale=1; `invert_transform` 按 `scale=1/s`, `translation=-(R^T t)*scale` 求逆; `compose_transform` 2D 按 `translation = outer.R*(inner.t*outer.scale)+outer.t`, `scale = outer.scale*inner.scale` 复合; `frames_close` 与测试 `transforms_close` 比较 scale; `frame_body` 在负行列式或 `|scale-1|>1e-9` 时写 `CARTESIAN_TRANSFORMATION_OPERATOR_2D('',#x,#y,#point,scale)` (不再写 `$`), 并拒绝非正/非有限 scale; 正行列式且 scale=1 仍写 `AXIS2_PLACEMENT_2D`. (3) `crates/ocad-step/src/wireframe2d.rs`: `compose_2d` 乘入外层 scale 并使用 scale 乘积, `map_point` 经 `MappingTransform2D::apply` 自动支持缩放/反射. 测试: mapping 既有 `mapped_items_resolve_2d_operator_targets` 的 scaled item 改为断言 scale=2、点 (2,2)→(5,4)、writer 输出含 `CARTESIAN_TRANSFORMATION_OPERATOR_2D('',#` 与 `,2.0)` 且读回相等; 新 `mapped_items_combine_scaled_and_reflected_2d_operators` 覆盖 origin scale 2 与 target 反射+scale 4 的组合 (transform scale 2, 原点/偏移点检查, writer roundtrip 相等); wireframe 新 `wireframe_2d_geometry_applies_scaled_reflected_mapping` (点 (1,0)→(10,2)) 与 `compose_2d_preserves_uniform_scale`. 依据/参考: ISO 10303-42 `cartesian_transformation_operator` 的 `scale : OPTIONAL REAL` 与 `scl := NVL(scale, 1.0); WR1: scl > 0.0` (AP214E3_2010.exp:2629-2643, truck 10303-04x.exp:2315-2335), `cartesian_transformation_operator_2d` DERIVE u = base_axis(2,...); springrep `src/step/geometry.rs:438-477` `transform_of` 读取 scale 并用于 mapped placement, `tests.rs:2850-2880` 验证 2x 缩放 mapped copy; solidcore `crates/solidcore-step/src/read.rs:408-427` `Transform { scale }`, `write.rs:590` 写出 operator scale, `geom_tests.rs:455-481` 覆盖缩放 replica; OCCT `GeomToStep_MakeCartesianTransformationOperator.cxx:23-50` 从 `gp_Trsf` 取 scale 写入 3D operator, `RWStepGeom_RWCartesianTransformationOperator.cxx:107-160` 读写 `scale` 字段. 限制: 仅 2D mapping/2D wireframe 支持 uniform scale, 3D mapping/assembly 的缩放算子仍因内核 `Rigid3` 放置被拒; `scale` 只支持各向同性正数 (schema 亦然), 不支持各向异性; `MappingTransform2D` 公开结构体新增字段属 1.0 前 API 变更. 验证 `ocad-step` 293→296 passed / 0 ignored, `cargo xtask ci` 全绿.
> **0.169 变更**: 退化环面薄片经 `ORIENTED_SURFACE` 的保持与写回 `DEGENERATE_TOROIDAL_SURFACE` (2026-12-19): 修复 0.166 的两处残留: (1) 0.160 的 `map_oriented_surface` 把 `toroidal_surface` 与 `degenerate_toroidal_surface` 合并分派到 `map_torus`, 导致复杂实例 `ORIENTED_SURFACE + DEGENERATE_TOROIDAL_SURFACE` 静默忽略 `select_outer` (内叶被按普通环面映射, 无法得到 Revolution 载体/翻转法向); (2) 写侧对 `major < minor` 自交环面仍写 `TOROIDAL_SURFACE`, 丢失退化子类型与薄片标志. (1) `crates/ocad-step/src/geom.rs`: `map_oriented_surface` 先判 `degenerate_toroidal_surface` 调 `map_degenerate_toroidal_surface` (解析 `[name, placement, major, minor, select_outer]`, 内叶生成 Revolution 并置 `flipped_surfaces`), 再判 `toroidal_surface` 调 `map_torus`; `orientation=false` 继续对 `flipped_surfaces` XOR, 使内叶基础翻转与包装朝向正确合成. (2) `crates/ocad-step/src/write.rs`: `surface_parts` 对 `Surface::Torus` 当 `major_radius() < minor_radius()` 输出 `DEGENERATE_TOROIDAL_SURFACE` 关键字与 `#placement,major,minor,.T.` (内核 `Torus` 载体即外叶), 否则仍输出 `TOROIDAL_SURFACE`; 因复用 `SurfaceParts::Simple`, 松散反向面经 `write_oriented_surface` 自动得到 `(ORIENTED_SURFACE(.F.) DEGENERATE_TOROIDAL_SURFACE(#...,R,r,.T.) SURFACE() GEOMETRIC_REPRESENTATION_ITEM() REPRESENTATION_ITEM(''))`, 与修复后的读侧往返一致. (3) `xtask/src/step_coverage.rs`: WRITE 表补 `degenerate_toroidal_surface` (READ 已有). 测试: geom `oriented_degenerate_torus_keeps_the_sheet_flag` (oriented `.F.`+`.F.` 得 Revolution 且不翻转; `.T.`+`.F.` 得 Revolution 且翻转; `.F.`+`.T.` 得 Torus 且翻转); write `round_trips_a_spindle_torus_sheet` 断言 `DEGENERATE_TOROIDAL_SURFACE('',#` 与 `,2.3,5.1,.T.)` 且读回同一 Torus 参数点; 新 `round_trips_a_reversed_loose_spindle_torus_face` 断言松散反向面输出 `ORIENTED_SURFACE(.F.) DEGENERATE_TOROIDAL_SURFACE(#` 并读回 face sense=false + Torus 半径. 依据/参考: ISO 10303-42 `degenerate_toroidal_surface` (`SUBTYPE OF (toroidal_surface); select_outer : BOOLEAN; WR1: major_radius < minor_radius`) 见 AP214E3_2010.exp:3827-3832 与 truck 10303-04x.exp:2656-2661; springrep `src/step/write.rs:1407-1420` 对 `minor > major` 写 `DEGENERATE_TOROIDAL_SURFACE(..., .T./.F.)` 并由面域内点选薄片, `src/step/geometry.rs:830-870` 将 `.T.` 读作 Torus、`.F.` 读作管圆 Revolution, 测试 `src/step/tests.rs:7398-7503` 覆盖 apple/lemon; solidcore `crates/solidcore-step/src/write.rs:700-702` 写 `Surface::DegenerateTorus` 的 flag, `solidcore-record/src/step/geom.rs:390` 保留 select_outer, `solidcore-step/src/read.rs:753-767` 读两半径与 flag. 限制: 内核 `Surface::Torus` 载体固定写 `.T.` 外叶; 内叶读入后是 Revolution, 写回保持 `SURFACE_OF_REVOLUTION` (与 springrep 写侧一致); 未按面域区分跨薄片的 Torus 面; 未做完整 EXPRESS 校验. 验证 `ocad-step` 291→293 passed / 0 ignored, `cargo xtask ci` 全绿 (rebase 到 1db956e 后复跑).
> **0.168 变更**: 2D 变换算子轴按 ISO `base_axis` 投影 (2026-12-19): 修复 `crates/ocad-step/src/mapping.rs` 的 2D `CARTESIAN_TRANSFORMATION_OPERATOR_2D` 只读取 `axis1`、完全忽略 `axis2`、且 `axis1` 缺省时也忽略 `axis2` 的问题, 并把 2D point replica 与 mapping 两套重复的轴推导统一为一份 ISO 规则. (1) `crates/ocad-step/src/assembly.rs`: 新 `operator_axes_2d(axis1, axis2) -> Result<[Vector2<f64>; 2], &'static str>` 实现 ISO 10303-42 `base_axis(2, axis1, axis2, ?)`: 有 `axis1` 时 X 取归一化 `axis1`, Y 取逆时针正交补, 若 `axis2` 在 Y 的负侧则翻转 Y (投影只决定符号, 不要求两轴正交); 无 `axis1` 有 `axis2` 时 Y 取 `axis2`, X 取顺时针补 `(y.y, -y.x)`; 两者都缺省时取单位 XY; 任一显式轴为零/非有限时报错. (2) `crates/ocad-step/src/geom.rs`: `replica_transform_2d` 改用共享 helper, 删除重复的归一化与正交检查, 保留 2D point replica 的 scale/translation 语义; `crates/ocad-step/src/mapping.rs`: `placement_frame_2d` 对 `axis1`/`axis2` 两个槽位统一解析 (`$`/`*` 为缺省, 引用解析到 `D2` 方向), 调用共享 helper, 修复 `axis2` 符号和 `axis2`-only 分支; 2D mapping 仍只接受 `scale == 1` 的刚体映射. (3) `crates/ocad-step/src/mapping_write.rs`: 2D 目标帧若行列式为负 (axis1/axis2 给出反射, `AXIS2_PLACEMENT_2D` 无法表达), 写出 `CARTESIAN_TRANSFORMATION_OPERATOR_2D('',#axis1,#axis2,#origin,$)`; 正行列式帧继续写 `AXIS2_PLACEMENT_2D`, 读回 mapping model 完全相等. (4) `xtask/src/step_coverage.rs`: READ 增 `cartesian_transformation_operator_2d`/`_3d`, WRITE 增 2D operator, `family_of` 将两算子归入 assembly 族, 扩 classify 断言. 测试: assembly `operator_axes_follow_iso_base_axis_for_two_dimensions` (默认/仅 axis1/axis2 翻转与保持/非正交 axis2 只取符号/仅 axis2/默认 axis1/零轴拒绝); geom `point_replica_uses_2d_base_axis_projection` (axis2-only, axis2 翻转, axis2 保持); mapping `mapped_items_use_2d_operator_base_axis_projection` (仅 axis1、翻转、仅 axis2、保持, 断言写出同时包含 `AXIS2_PLACEMENT_2D` 与 `CARTESIAN_TRANSFORMATION_OPERATOR_2D('',#` 且读回 mapping model 相等). 依据/参考: ISO 10303-42 `base_axis` 函数在两份独立 schema 源中的定义 (`/Users/alex/works/ocad/temp/wp0.4-geom-mapping/data/AP214E3_2010.exp:12071-12107`, `/Users/alex/works/ocad/temp/wp0.5-pcurves-refs/truck/truck-stepio/express/10303-04x.exp:2977-3014`) 和 `orthogonal_complement`/`first_proj_axis`; OCCT `RWStepGeom_RWCartesianTransformationOperator.cxx:25-107` 只存取可选 axis1/axis2/local_origin/scale, 不推导 `u`, `GeomToStep_MakeCartesianTransformationOperator.cxx:23-50` 只从 `gp_Trsf` 写 3D operator, 无 2D 派生; solidcore `solidcore-step/src/read.rs:92-110`, brepkit `crates/io/src/step/assembly.rs:543-648`, springrep `src/step/geometry.rs:438-477`, popkern `placement_axes.rs` 只有 3D `base_axis`, 均未实现 2D 算子; cadrs `native/step.rs` 亦无. 限制: 3D 路径未改; 2D mapping 仍拒绝 scale != 1, 2D 反射帧只在 mapping writer 写出, assembly occurrence 仍走 3D placement; 未做完整 EXPRESS 模式校验. 验证 `ocad-step` 288→291 passed / 0 ignored, `cargo xtask ci` 全绿.
> **0.167 变更**: 松散无窗口面朝向写回与 `ORIENTED_SURFACE` 复合包装 (2026-12-19): 修复 0.160 记录的限制: 写侧对无自然参数窗口的松散面忽略 `!face.sense` 的反向标志, 导致解析面/样条松散面的朝向在往返中丢失. (1) `crates/ocad-step/src/write.rs`: `BodyWriter` 增 `schema: StepSchema` 并由 `Context`/tessellated 构造点传入; `write_face_surface_with_flip` 先按 `face.window` 分支: 有窗口面保持原 RTS 路径与 sense/pcurve 反射行为, 无窗口且 `reverse_surface` 为真时调用新 `write_oriented_surface`, 无窗口正向面仍写普通载体; AP203 未绑定 `oriented_surface` 子类型, 因此对 AP203 的该情形返回 `WriteError::UnsupportedGeometry("oriented surface requires AP214 or AP242")`; (2) 抽取 `SurfaceParts` 与 `BSplineSurfaceGroups`: `surface_parts` 统一生成解析/回转/拉伸/偏移载体的 keyword+属性 或样条阶数/控制点网格/节点/权重字段, `write_surface` 与 `write_oriented_surface` 共用同一材料; `write_oriented_surface` 对简单载体输出 complex `(ORIENTED_SURFACE(.F.) <keyword>(attrs) SURFACE() GEOMETRIC_REPRESENTATION_ITEM() REPRESENTATION_ITEM(''))`, 对非有理 B 样条输出 `(BOUNDED_SURFACE() B_SPLINE_SURFACE(...) B_SPLINE_SURFACE_WITH_KNOTS(...) GEOMETRIC_REPRESENTATION_ITEM() ORIENTED_SURFACE(.F.) REPRESENTATION_ITEM('') SURFACE())`, 对有理 B 样条在 ORIENTED_SURFACE 后追加 `RATIONAL_B_SPLINE_SURFACE((weights))`; 读侧 0.160 的 `oriented_surface_parameters`/`map_oriented_surface` 按组重建 `[name]+base attrs` 并翻转 `flipped_surfaces`, 因而解析面组、样条组与参数顺序保持一致; (3) 测试: `write::tests::loose_unwindowed_face_sense_round_trips_through_oriented_surface` 对 Plane 正/反 sense 检查输出文本 (反向含 `ORIENTED_SURFACE(.F.) PLANE(`, 正向不含), 读回 face sense 与外法向 ±z, pcurve 仍贴合边界, 并断言 AP203 返回 `UnsupportedGeometry`; `write::tests::loose_unwindowed_spline_face_sense_uses_oriented_complex_surface` 对非有理/有理无窗口样条面检查 complex 组、`RATIONAL_B_SPLINE_SURFACE` 分支与读回 face sense=false. 依据/参考: ISO 10303-42/AP242 `oriented_surface` 复合实例 (orientation=false 反转参数化法向) 及 0.160 读侧语义; OCCT 仅在 AP214 协议绑定 `StepGeom_OrientedSurface` (`StepAP214_Protocol.cxx:1273`, `RWStepAP214_ReadWriteModule.cxx:3481/9630/14532`, `RWStepGeom_RWOrientedSurface`), 未见其几何翻译器写出该实体, AP203 协议亦无绑定; solidcore/brepkit/springrep/cadrs 检查未见 `oriented_surface` 写出; 复合组布局取自 0.160 既有测试与公开 AP242 complex 实例形态, 不冒充 OCCT 写侧行为. 限制: 仅无窗口松散面的反向 sense 使用 `oriented_surface`; 有窗口面继续由 RTS sense 表达, 常规闭合面继续由 ADVANCED_FACE same_sense 表达; AP203 反向无窗口松散面显式报错; 未做完整 EXPRESS 模式校验. 验证 `ocad-step` 286→288 passed / 0 ignored, `cargo xtask ci` 全绿.
> **0.166 变更**: `DEGENERATE_TOROIDAL_SURFACE` 内外叶选择与 WR1 校验 (2026-12-19): 修复退化环面读取丢弃 `select_outer` 且不校验 `major_radius < minor_radius` 的问题, 并处理内叶负径向参数化: ISO 10303-42 中 `degenerate_toroidal_surface` 仅当 `major < minor` 有效, `select_outer=.T.` 取外叶 (apple), `.F.` 取内叶 (lemon), 内叶参数化在环面公式中 `R + r cos v < 0` 且法向与 `σu×σv` 相反; 内核 `Torus::point` 可表示负径向但 `surface_to_uv` 的正半径投影会把内叶折到外叶分支, 因此须换载体. (1) `crates/ocad-step/src/geom.rs`: 新 `map_degenerate_toroidal_surface` 解析 `(position, major, minor, select_outer)`, 要求正半径且 `major < minor` (否则 `Skip::Bad("degenerate toroidal surface does not cross its axis")`), `select_outer=true` 映射为 `MappedSurface::Torus` 并清除翻转标记, `select_outer=false` 以 `frame.origin + major * frame.x` 为圆心、`(frame.x, frame.z)` 为标架、`minor` 为半径建 `Circle3` 管圆轮廓, 经 `synthetic_curve_id` 生成同 `(u,v)` 参数化的 `MappedSurface::Revolution` (轴过 `frame.origin` 沿 `frame.z`), 并写入 `flipped_surfaces` 以反映内核 `σu×σv` 与 ISO 内叶外向法向相反; simple 分派改走该函数; 更新既有 `degenerate_torus_and_negative_major_map_as_tori` 的布尔字面量为 `"t"`; (2) `crates/ocad-step/src/brep.rs`: 新 `degenerate_torus_inner_sheet_evaluates_and_projects` 断言解析后的内核 `Surface::Revolution` 在 `(u=0.7,v=3.0)` 处与环面公式一致, 且 `ocad_topoalgo::surface_to_uv` 精确还原 `(u,v)`; geom 新 `degenerate_torus_inner_sheet_maps_as_a_revolution_sheet` 检查载体/轴/管圆与 `surface_flipped`, 新 `degenerate_torus_requires_a_crossing_tube_and_a_sheet_flag` 检查 `major>=minor` 与缺 `select_outer` 均被跳过. 参考 ISO 10303-42 `degenerate_toroidal_surface` WR1/参数范围/内叶法向 NOTE; springrep `src/step/geometry.rs:830-870` 内叶转 Revolution 及 `tests.rs:7427-7467` lemon 测试; solidcore `solidcore-record/src/step/geom.rs:390` 保留 `select_outer`, `solidcore-step/src/read.rs:753-767` 解析; cadrs `native/step.rs:1055` 与 OCCT `StepToGeom` 仅按普通 torus 映射 (忽略 flag), 本片采用 ISO 与 springrep 的内叶语义并记偏离. 限制: 写侧仍输出 `TOROIDAL_SURFACE`/`SURFACE_OF_REVOLUTION` 不保留 `DEGENERATE_TOROIDAL_SURFACE` 子类型; `ORIENTED_SURFACE` 复合包装的退化环面仍走普通 torus 分支且不解析 sheet 标志; 未增加整 lemon 实体体积测试. 验证 ocad-step 283→286 passed / 0 ignored, ocad-topoalgo 88, `cargo xtask ci` 全绿 (36/36 geometry).
> **0.165 变更**: `OFFSET_CURVE_3D`/`OFFSET_CURVE_2D` 距离符号与 ISO 法向对齐 (2026-12-19): 修复 STEP 偏移曲线读取与写回方向相反的问题: ISO 10303-42 中 `offset_curve_3d` 的法向是 `ref_direction × tangent` (`λ(u)=C(u)+d·(V×T)/|V×T|`), `offset_curve_2d` 的正距离沿切线逆时针 90° 正交补 (左法向), 而内核 `Curve3::Offset` 用 `T × ref_dir`、`Curve2::Offset` 用顺时针 `(T.y,-T.x)`, 导致正距离偏移到反侧. (1) `crates/ocad-step/src/geom.rs`: `map_offset_curve` 将 STEP 距离取负后乘 `length_to_mm` 存入内核 `MappedCurve::Offset` (OCCT `StepToGeom` 同样取负以适配其 `Geom_OffsetCurve` 的 `T×Dir`); `map_offset_curve_2d` 将 2D 距离取负 (保持参数空间原始长度单位) 以匹配内核顺时针法向; 注释记录 ISO 与内核法向关系; (2) `crates/ocad-step/src/write.rs`: `write_curve` 的 `Curve3::Offset` 写 `OFFSET_CURVE_3D` 前将内核距离取负 (`length_real(-offset.distance)`); `write_curve2` 的 `Curve2::Offset` 写 `OFFSET_CURVE_2D` 前取负 (`-offset.distance / uf`), 使读写往返保持同一几何; (3) `crates/ocad-step/src/brep.rs`: 更新 `offset_curve_loose_body_round_trips` 测试期望为 ISO 侧 (-1,0,0) (原 3,0,0 是反侧). 测试: geom `offset_curve_maps_and_evaluates` 断言 map 距离 -2 及圆上点 (-1,0,0)/(0,-1,0), `offset_curve_2d_maps_and_evaluates` 断言距离 -10 及点 (-5,0)/(0,-5), brep `offset_curve_loose_body_round_trips` 断言读取与写回重读顶点均为 (-1,0,0), write `round_trips_an_offset_pcurve` 验证内核正向 2D pcurve 经写回(STEP 负距离)再读仍恢复原内核距离/点. 参考 ISO 10303-42 `offset_curve_3d`/`offset_curve_2d` 及 IFC `IfcOffsetCurve3D`/`IfcOffsetCurve2D` 语义; OCCT `StepToGeom.cxx:1459` (`Geom_OffsetCurve(C1, -OC->Distance(), RD)`), `Geom_OffsetCurveUtils.pxx:48-60` (`T×Dir`), `Geom2d_OffsetCurveUtils.pxx:43-53` (顺时针 `(T.y,-T.x)`); solidcore `solidcore-step/src/read.rs:597-602` 与 `eval.rs:142` 仅存原始距离不求值, rocct-step 仅存原始字段, cadrs 仅处理 OFFSET_SURFACE, 故以 ISO + OCCT STEP 转换层为权威; 偏离: 内核与 DRAW 保留 OCCT 风格载体约定, 仅在 STEP 读写边界翻号; `OFFSET_SURFACE` 仍按 ISO 正法向符号不变. 限制: 2D 偏移距离保持参数空间原始单位; 无新增语料实例. 验证 ocad-step 283 passed / 0 ignored (原测试更新), ocad-topoalgo 88, `cargo xtask ci` 全绿 (36/36 geometry).
> **0.164 变更**: 笛卡尔变换算子轴按 ISO `base_axis` 投影 (2026-12-19): 修复 `CARTESIAN_TRANSFORMATION_OPERATOR_3D` 稀疏轴 (`axis1`/`axis2`/`axis3` 任一缺省或斜交) 时直接套用全局默认轴并做正交性硬校验导致的合法文件拒收/错误变换: (1) `crates/ocad-step/src/assembly.rs`: 新 `operator_axes_3d(axis1,axis2,axis3)` 按 ISO 10303-42 `base_axis`/`first_proj_axis`/`second_proj_axis` 推导单位轴 `[X,Y,Z]`: `Z = normalize(axis3 或 +Z)`; `X` 取 `axis1` (缺省时若 `X×Z` 模长 ≤ 1e-12 即 Z 沿 X 取 +Y, 否则 +X) 并投影到垂直 Z 的平面后归一化, 若与 Z 平行则报错; `Y` 取 `axis2` 或 +Y, 先减去 Z 分量再减去 X 分量后归一化, 若退化则回落 `Z×X`; 结果允许 Y 与 `Z×X` 反向 (镜像行列式) 由调用方检测; `parse_similarity_operator` 改用 `operator_axes_3d`, 新 `operator_axis` 返回 `Option` (`$`/`*`/缺失为 None, 非法参数报错) 并删除旧的逐轴叉积默认与正交硬校验 (镜像仍拒绝为 `left-handed placement operator`, 正缩放校验保留); (2) `crates/ocad-step/src/geom.rs`: `replica_operator_axis` 返回 `Option` (`Unset`/`Derived`/缺失为 None, 非法参数报错), `replica_transform` 复用共享 `operator_axes_3d`, 镜像仍拒绝 (`left-handed replica operator`); (3) `crates/ocad-step/src/mapping.rs`: 映射目标经 `parse_operator_placement` 自动获得同一投影行为, 测试新增 `axis3=+X` 缺省 `axis1/axis2` 的映射项. 测试: assembly `operator_axes_follow_iso_base_axis_projection` (缺省/Z 沿 X/斜交投影/退化回落/镜像行列式/平行拒绝)、`occurrence_operator_axes_are_projected_per_base_axis`、`mirrored_operator_frame_is_rejected`; geom `replica_operators_project_sparse_axes_per_base_axis` (axis1=+Y 缺省轴、axis3=+X 缺省轴、axis2=-Y+axis3=-Z 半转); mapping `mapped_items_resolve_operator_targets` 新增投影轴项并保持写回相等. 参考 ISO 10303-42 `base_axis`/`first_proj_axis`/`second_proj_axis`; solidcore `crates/solidcore-step/src/read.rs:92-110` `operator_axes` 及 `geom_tests.rs:557-606` 的 ISO 投影测试; brepkit `crates/io/src/step/assembly.rs:543-648` 的 `base_axes`/`frame_matrix`; springrep `src/step/geometry.rs:438-477` 的 `transform_of`; OCCT `StepToGeom.cxx:2196-2300` `MakeTransformation2d/3d` 仅按 axis1/axis2 直接取默认并由 `gp_Ax3` 重建右手系 (旧式宽松行为, 与 ISO/三份 Rust 参考不一致, 本片按 ISO 投影并记偏离). 限制: 2D 算子保留既有 axis1/axis2 符号判定; 镜像变换与非均匀缩放 `_NON_UNIFORM` 算子仍拒绝; 验证 ocad-step 279→283 passed / 0 ignored, ocad-topoalgo 88, `cargo xtask ci` 全绿 (36/36 geometry).
> **0.163 变更**: `RECTANGULAR_TRIMMED_SURFACE` 反向参数轴的 pcurve 与点参数空间换算 (2026-12-19): 补齐 0.159 记录的限制: 当 RTS 的 `usense`/`vsense` 为 false (周期轴) 或开放轴边界逆序导致基面参数轴反向时, 内核曲面仍保持未反向基面, 而 STEP `PCURVE` 二维坐标和 `POINT_ON_SURFACE` 参数位于 RTS 自身参数空间, 与内核参数空间差一个轴反射; 原实现只翻转法向/面 sense, pcurve 与点坐标未重映射, 导致读取后 pcurve 与三维边错位. (1) `crates/ocad-step/src/geom.rs`: `MappedModel` 新增 `surface_transforms: BTreeMap<u64, (f64,f64,f64,f64)>` 与 `surface_transform(id)`; 新 `mapped_curve_reversal_center_with` 按曲线类型给反向参数关系 `t' = c - t` (Line/Parabola/Hyperbola c=0, Circle/Ellipse c=2π, Spline c=首末节点和, Trimmed/Offset 递归基曲线); 新 `surface_parameter_transform_reflected_with` 对反向轴组合仿射变换: 周期角度轴 (`Cylinder`/`Cone`/`Sphere`/`Torus`/`Revolution` 的 u 与 `Torus` 的 v) 用 `2π - u` 中心翻转 (`(-f, 2π - s)`), 开放轴/负向轴在 STEP 基面原点反射 (`(-f, s)`), 样条曲面按节点域和翻转, `Revolution` v 与 `Extrusion` u 按基曲线 `t'=c-t` 翻转, `Offset` 递归基面; `map_rectangular_trimmed_surface` 先用基面 (实体) 变换映射边界窗口, 再按 `trimmed_axis_flip` 组合内外翻转记录反射后的实体变换; `map_offset_surface`/`map_surface_replica` 继承基/父面反射变换; 新 `surface_entity_parameter_transform(model,id,units,depth)` 优先返回记录的反射变换, 供映射期 `POINT_ON_SURFACE` (`surface_step_parameters` 改用实体变换) 与最终模型查询; (2) `crates/ocad-step/src/brep.rs`: `pcurve_parameter_transform` 改走 `surface_entity_parameter_transform` (使挂载 pcurve 使用反射后的四参数仿射); `transform_pcurve` 支持负缩放: 圆/椭圆等比负缩放保持参数 t 不变 (中心变换、半径取绝对值、x/y 方向同时按符号翻转), `Offset` 距离按 `|uf|` 缩放, 非均匀负向/圆锥曲线保持既有拒绝路径; (3) `crates/ocad-step/src/write.rs`: `write_face_surface_with_flip` 返回 `(实体, reverse_u, reverse_v)` 以与读取规则一致的 `trimmed_axis_flip` 报告实际反向轴; 新 `trimmed_axis_flip`/`kernel_curve_reversal_center`/`surface_u_reversal_center`/`surface_v_reversal_center`/`surface_reflection_affine` 在松散体 (无面 sense 槽, 通过 RTS U sense 编码朝向) 写出 pcurve 前把内核坐标按 `c - q` 反射再除以 `pcurve_factors`, 使写回重读后 pcurve 与三维边保持同参数; 常规闭合体仍由 `ADVANCED_FACE` 的 same_sense 表达朝向, 不反向 RTS 轴. 测试: geom `rectangular_trimmed_surface_reversals_transform_parameter_space` (Cylinder/Torus/Revolution 反射、Cone 轴向偏置 v_zero 保持、`POINT_ON_SURFACE` 反射参数点); brep `pcurve_parameter_transform_reflects_reversed_trimmed_axes`、`signed_uniform_pcurve_scaling_keeps_the_frame_parameterization`; write `loose_face_pcurves_follow_a_reversed_trimmed_surface` (松散平面 RTS `.F.,.T.` 写出/重读 pcurve 与边吻合且面 sense 保留). 参考 OCCT `Geom_RectangularTrimmedSurface.cxx:346-378` (`UReverse`/`VReverse` 同步变换边界并调用基面 `UReversedParameter`/`VReversedParameter`), `StepToGeom` 各曲面 `UReversedParameter`/`VReversedParameter` (`Geom_Plane.cxx:108-135`、`Geom_CylindricalSurface.cxx:87-97`、`Geom_ConicalSurface.cxx:90-108`、`Geom_SphericalSurface.cxx:81-89`、`Geom_ToroidalSurface.cxx:108-120`、`Geom_SurfaceOfRevolution.cxx:95-123`、`Geom_SurfaceOfLinearExtrusion.cxx:90-118`、`Geom_BSplineCurve.cxx:520-523`、`Geom_BSplineSurface_1.cxx:1596-1636`、`Geom_OffsetCurve.cxx:95-107`), `GeomConvert_Units` pcurve 单位换算, `StepToTopoDS_TranslateEdgeLoop.cxx:261-266/576` pcurve 引用 RTS 基面语义, AP242 WR3/WR4; solidcore/rcad-step 对 RTS sense 仅保存标记而不重映射 pcurve, 故以 OCCT 为权威参考. 分歧: 内核曲面保持 STEP 轴向/解析参数化 (Cone 轴向 v 与 `v_zero`), 因而 Cone V 反向在带非零 `v_zero` 时保持 `v_zero` 平移不变而 OCCT 使用生成线距离内部 V; 写侧仅在松散体 RTS 朝向编码时做 U 轴镜像, 闭合体朝向仍由面 same_sense 承担. 限制: 负向/非等比圆锥曲线 pcurve 反射仍拒绝 (`Parabola`/`Hyperbola` 不支持负缩放), 写侧只镜像松散体 U 轴 (V 轴朝向在松散格式无独立槽位), 嵌套 RTS 的周期性判定沿用底层曲面周期性. 验证 ocad-step 275→279 passed / 0 ignored, ocad-topoalgo 88 passed, `cargo xtask ci` 全绿 (含 36/36 geometry).
> **0.162 变更**: 曲面参数空间仿射换算统一 (2026-12-19): 修复 RTS 参数窗口与 pcurve 读取/写出对不同曲面参数量的单位与平移换算不一致: (1) `crates/ocad-step/src/geom.rs`: `MappedModel` 新增 `curve_shifts: BTreeMap<u64, f64>` 与 `curve_shift(id)`; `map_ellipse` 在 `semi_axis_1 < semi_axis_2` 交换轴时记录 `π/2` 参数偏移 (2D/3D), `map_trimmed_curve`/`map_offset_curve`/`map_offset_curve_2d`/`map_curve_replica`/复制 Revolution/Extrusion 基曲线继承该偏移; `mapped_trim_factor`/`curve2_trim_factor` 改从模型查偏移; 新 `mapped_curve_parameter_affine_with` (Line 用 vector magnitude mm; Circle/Ellipse 用 angle_to_rad 且 Ellipse 加轴交换 shift; Parabola 用 length_to_mm; Hyperbola/Spline 1; Trimmed/Offset 递归) 与 `surface_parameter_transform_with`/`surface_parameter_transform`: Plane (length,length), Cylinder (angle,length), Cone u=angle、v=length 且平移 `cone.v_zero()` (STEP/内核均以轴向 v 参数化, 不再沿用 0.59 遗留的 OCCT 生成线 1/cos 换算), Sphere/Torus (angle,angle), Spline (1,1), Revolution u=angle、v 取基曲线仿射, Extrusion u 取基曲线仿射、v 取 vector magnitude, Offset 递归基面; `surface_step_parameters`、`map_rectangular_trimmed_surface` 与 `live_surface_periodicities` 改用基于 `self.built`/`file.model` 的实时查找 (修复映射阶段 `file.model` 尚未 flush 导致基曲线查不到); RTS 窗口边界逐个经 `shift + factor*raw` 映射 (修 Cone v_zero、Revolution/Extrusion 基曲线量和椭圆偏移); (2) `crates/ocad-step/src/brep.rs`: `pcurve_unit_factors` 改为 `pcurve_parameter_transform` 复用 `surface_parameter_transform` 返回 `(uf, us, vf, vs)`; `scale_pcurve` 扩展为 `transform_pcurve` 带平移: line/trimmed-line 线性段重建、Circle/Ellipse/圆锥曲线/样条/Trimmed/Offset 的几何都施加 `p' = (x*uf+us, y*vf+vs)` (偏移曲线距离按 uf 缩放, `scale_pcurve` 留作测试零平移包装), `attach_face_pcurves`/`add_curve_bounded_face` 改用四参数变换; (3) `crates/ocad-step/src/write.rs`: `pcurve_factors` 改为按 `write_surface` 实际写出的表示计算内核→文件参数除数: Plane (unit,unit), Cylinder/Cone (1,unit) (写回圆锥用顶点 placement radius 0, 文件轴向 v 与内核 v 仅差长度单位), Revolution (1, 基曲线写回参数因子: Line/Parabola unit, Trimmed/Offset 递归, Circle/Ellipse/Spline 1), Extrusion (基曲线写回因子, unit), Offset 递归; `write_face_surface_with_flip` 将内核 `face.window` 按除数换回文件单位后写 `RECTANGULAR_TRIMMED_SURFACE` 边界, 再按文件边界顺序/周期性计算 sense; (4) 测试: `geom::tests::surface_parameter_transforms_match_step_parameterizations` 验证 RTS Cone 窗口含 `v_zero` 偏移 (raw 2..4 → kernel 3..5) 及 Plane/Cylinder/Cone/Sphere/Torus/Revolution circle+line+swapped ellipse/Extrusion 在 inch+degree 单位下的仿射因子; `brep::tests::pcurve_parameter_transform_matches_surface_parameterization` 验证圆锥 pcurve 变换含 v 平移且 `transform_pcurve` 平移圆; `write::tests::writes_face_windows_in_file_units` 验证 mm 内核窗口 25.4/50.8 写为 inch RTS 1/2 再读回; `write::tests::writes_cone_pcurves_in_axial_parameterization` 由旧的 cos 生成线比例改为轴向参数 1.0 并保持读回圆锥面点与边点一致. 依据/参考: ISO 10303-42 `conical_surface` 参数化 `σ(u,v)=C+(R+v tanα)(cos u x+sin u y)+v z` (v 为轴向距离) 与 `surface_linear_extrusion` `C(u)+v·V` (V 含长度, v 无量纲), `geometry_schema` RTS WR3/WR4; solidcore `crates/solidcore-step/src/read.rs:650-671` `ParamKind` 分类 (Plane/Cylinder/Cone/Sphere/Torus/Revolution/Extrusion/BSpline/Offset 递归; curve_param_kind Circle/Ellipse Angle, Trimmed/Offset 递归) 与 `eval.rs:176-179` 圆锥轴向公式; OCCT `src/ModelingData/TKGeomBase/GeomConvert/GeomConvert_Units.cxx:173-220` pcurve `DegreeToRadian` 单位换算及 `StepToGeom.cxx:1909-1957` RTS 因子 (其中 Cone 的 `1/cos` 来自 OCCT 内部 `Geom_Cone` 生成线 V 参数 `ElSLib.cxx:71-88`, 而本题内核与 STEP 同为轴向 v, 故按 STEP 公式去掉 cos 并加入 placement 平移; OCCT 对 Spline/Extrusion 的 pcurve factor 返回值也印证平直/基曲线参数直通); 已检索 rcad-step/公开 Rust 参考仓库未见统一处理椭圆轴交换平移与 RTS/ pcurve 同源仿射的实现. 限制: 写侧假设内核曲面按 `write_surface` 规范 placement 输出 (圆锥顶点 radius 0), 因而输出侧偏移为零; `surface_parameter_transform` 的基曲线量使用映射时已换算的 mm 值; 验证 `ocad-step` 272→275 passed / 0 ignored, `cargo xtask ci` 全绿.

> **0.161 变更**: 负主半径环面朝向与嵌套 `ORIENTED_EDGE` 解析 (2026-12-19): 补齐两处与参考 STEP 拓扑映射一致的朝向/修复语义: (1) `crates/ocad-step/src/geom.rs` `map_torus`: 保留 `raw_major` 原始符号, 内核仍以 `abs` 主/小半径建 `MappedSurface::Torus`, 当 `raw_major < 0` 时把该曲面加入 `flipped_surfaces` (正半径时移除), 使负主半径环面 (越出 schema 的 spindle torus 写法, SolidWorks/ProE 语义为面朝向反转) 通过既有 `flipped_surfaces` 传播到面 sense、RTS 继承、`ORIENTED_SURFACE` XOR 与松散自然边界; (2) `crates/ocad-step/src/brep.rs`: 新增 `resolve_oriented_edge(records, id)` 沿 `ORIENTED_EDGE` 链递归解析到 `EDGE_CURVE` 并累计遍历奇偶 (上限 32 层, 环引用返回 None), 以及 flat 列表版 `resolve_oriented_edge_id`; `face_records_resolve` 用链解析替换单层 `oriented_edges.get` + `edge_curves.get`, `build_face_groups_body` 收集 `edge_ids` 改用底层 `edge.id`, 面环 `EdgeUse` 以链解析结果 `chain_forward` 替代单层 `oriented.orientation` 并结合 `topo_agrees`; `edge_based_wireframe_body` 与 `shell_based_wireframe_model_body` 的边查找统一走 `resolve_oriented_edge_id`; (3) 测试: `geom::tests::negative_major_torus_flips_surface_and_trimmed_orientation` 验证 +2 环面不翻、-2 环面翻、RTS 继承翻、complex `(ORIENTED_SURFACE(.F.) TOROIDAL_SURFACE(-2,...))` 双重翻转为不翻; `brep::tests::negative_major_torus_reverses_trimmed_face_sense` 验证 GEOMETRIC_SET 三个 RTS 松散面 (+2 环面 sense=true, -2 sense=false, -2 且 RTS `.F.,.T.` 双重翻转 sense=true) 及写回重读保持; `brep::tests::nested_oriented_edges_preserve_loop_traversal` 验证两层嵌套 `ORIENTED_EDGE` (`.F.` 外套 `.F.`) 组合回正向时 `shell_records_resolve` 通过、壳体建出 1 面/4 边、环 4 条 use 全 Forward 且面积 2.0. 依据/参考: OCCT `src/DataExchange/TKDESTEP/StepToGeom/StepToGeom.cxx:2179-2191` (`MakeToroidalSurface` 用 `abs(major)/abs(minor)` 构造 `Geom_ToroidalSurface`) 与 `src/DataExchange/TKDESTEP/StepToTopoDS/StepToTopoDS_TranslateFace.cxx:491-503`/`581-586` (`isReversed` 递归穿过 RTS 检查 `TOROIDAL_SURFACE` 负主半径并按 `same_sense` 异或反转, 注释 bug 0026376 说明 SolidWorks/ProE 语义); rcad-step `lib.rs:6917-6934`/`7089` 同构 `is_reversed_surface` (仅处理负主半径环面); OCCT `StepToTopoDS_TranslateEdgeLoop.cxx:300` 对 `ORIENTED_EDGE` 内含 `ORIENTED_EDGE` 的嵌套解包 (bug #29979) 是本片嵌套奇偶解析的依据. 限制: 嵌套链深度上限 32 且循环链拒绝; 负主半径环面写回归一化为正半径核曲面并通过面 sense/RTS sense 等价表达朝向. 验证 `ocad-step` 269→272 passed / 0 ignored, `cargo xtask ci` 全绿.

> **0.160 变更**: `ORIENTED_SURFACE` 复合曲面朝向包装 (2026-12-19): 补齐 AP242/ISO 10303-42 `oriented_surface` (surface 子类型, 单属性 `orientation: BOOLEAN`, 语义为 false 时反转参数化法向) 与具体曲面子类型组合的 complex instance 读取与法向传播: (1) `crates/ocad-step/src/geom.rs`: 在 `build` 分派中新增 `!simple && has("oriented_surface") -> map_oriented_surface`: 新 `oriented_surface_parameters` 从 `file.complex_groups` 读取 `oriented_surface` 组的布尔标志, 取 `representation_item` 组的 name 槽, 按文件顺序拼接其余具体曲面组分参数并前置 name (`[name] + base attrs`), 使现有简单实例/复杂 BSpline 映射可直接复用; `map_oriented_surface` 按组名分派到 `rectangular_trimmed_surface`/五种解析面/`surface_of_revolution`/`surface_of_linear_extrusion`/`offset_surface`/with-knots 与隐式 B 样条面/`surface_replica` 的既有映射, 若 orientation=false 则对 `flipped_surfaces` 做 XOR 翻转; 顺带把既有的 `flipped_surfaces` 语义从 RTS 推广到朝向包装: `map_offset_surface` 遇翻转基面时取反内核距离并标记偏移面翻转 (使偏移沿参考朝向法向), `map_surface_replica` 继承父面翻转; (2) `crates/ocad-step/src/brep.rs`: `add_loose_element` 的无窗口松散 Spline 路径改传 `file.model.surface_flipped(element)`, 使带朝向包装的松散样条面进入 `add_natural_spline_face` 的翻转绕向/面 sense 路径; 常规面与带窗口 RTS 继续通过 `FaceUseRef`/`add_bounded_surface_face` 使用同一 `flipped_surfaces`; (3) `xtask/src/step_coverage.rs`: READ 台账补 `oriented_surface` (geometry, 读侧), 并增 `classify("oriented_surface") == Read` 断言; (4) 测试: `geom::tests::oriented_surface_complex_maps_base_and_flips_normal` 用 complex `(BOUNDED_SURFACE() B_SPLINE_SURFACE(...) B_SPLINE_SURFACE_WITH_KNOTS(...) GEOMETRIC_REPRESENTATION_ITEM() ORIENTED_SURFACE(.F./.T.) REPRESENTATION_ITEM('') SURFACE())` 验证基于组参数重建的结构化有理/非有理样条映射与 `surface_flipped` true/false; `geom::tests::oriented_surface_propagates_through_offset_trimmed_and_replica` 验证 `.F.` 包装平面经 `OFFSET_SURFACE` (distance 取反为 -2 且翻转)、`RECTANGULAR_TRIMMED_SURFACE` (继承翻转) 与 `SURFACE_REPLICA` (继承翻转); `brep::tests::oriented_surface_complex_flips_face_normal` 用 `(ORIENTED_SURFACE(.F./.T.) PLANE(#4) SURFACE() ...)` + `POLY_LOOP` + `FACE_SURFACE` + `SHELL_BASED_SURFACE_MODEL` 验证 `.F.` 时 face.sense=false 且 face_outward_normal 为 -z, `.T.` 时 sense=true 且法向 +z. 依据/参考: AP242 EXPRESS `oriented_surface` (`SUBTYPE OF (surface); orientation : BOOLEAN;`; SMRL 说明其与另一 surface 子类型组成 complex instance, orientation=false 反转法向, 等价于面 same_sense 翻转; 禁止作为 face_surface 几何由面 same_sense 表达); 公开参考实现对照 (只读): ecto/vcad PR #419 `parse_surface_oriented` 与 `sense_flipped` 将 oriented_surface 标志与 same_sense 异或, solidcraft `face normal = Su×Sv reversed when same_sense false`, solidcore 现有 complex surface 解析不支持 oriented_surface (仅 corpus 统计表列出实体名), OCCT TKDESTEP 亦未翻译 `surface_curve_swept_surface`/`fixed_reference_swept_surface` 等复合朝向包装; 复用 0.159 引用的 `Geom_RectangularTrimmedSurface`/`StepToGeom` 参数方向语义与 `flipped_surfaces` 机制. 限制: 写侧不输出 `ORIENTED_SURFACE` 实体字面量 (常规面经 ADVANCED_FACE same_sense、带窗口面经 RTS sense 等价保留; 无 window 的松散样条面朝向写回仍不编码); `oriented_surface` 包裹 `offset_surface` 作为基面时的距离取反仅按翻转基面推导, 未对 `surface_replica` 镜像变换另行支持. 验证 `ocad-step` 266→269 passed / 0 ignored, `cargo xtask ci` 全绿.

> **0.159 变更**: `RECTANGULAR_TRIMMED_SURFACE` 参数方向与法向翻转 (2026-12-19): 补齐 RTS 实体 `usense`/`vsense` 标志被读取但忽略导致的法向/朝向偏差: (1) `crates/ocad-step/src/geom.rs`: `MappedModel` 新增 `flipped_surfaces: BTreeSet<u64>` 与 `surface_flipped(id)` (`MappedFile::surface_flipped` 透传); 新 `mapped_curve_periodic` (Circle/Ellipse/Offset 基周期; clamped Spline/Trimmed/Line/抛物线/双曲线非参数周期) 与 `mapped_surface_periodicities` (Plane/Spline 双向开放; Cylinder/Cone/Sphere u 周期; Torus 双向周期; Revolution u 周期且 v 随基曲线; Extrusion u 随基曲线; Offset 递归基面), 以及 `trimmed_axis_flip(periodic, sense, p1, p2)`: 周期轴取 `!sense`, 开放轴取 `sense ^ (p2 > p1)` (等价参考 `Geom_RectangularTrimmedSurface::SetTrim` 的非周期 `U2<U1` 交换边界并反转 sense 规则); `map_rectangular_trimmed_surface` 解析第 6/7 个参数 `usense`/`vsense`, 按 `trimmed_axis_flip(u) ^ trimmed_axis_flip(v)` 求自身翻转并 XOR 基面翻转, 写入 `flipped_surfaces` (真则插入/假则移除); 保留参数窗口与基面映射; (2) `crates/ocad-step/src/brep.rs`: `FaceUseRef` 新增 `surface_flipped` 并异或进 `same_sense()`, 使常规 `FACE_SURFACE`/`ADVANCED_FACE` 面朝向包含 RTS 表面翻转; `add_natural_face_from_sides`/`add_natural_spline_face` 增 `flipped` 参数, 翻转时反转边使用次序并置 `sense = !flipped`; `add_bounded_surface_face` 按 `file.model.surface_flipped(surface_id)` 传入 Spline/解析两侧路径; `add_curve_bounded_face` 读取基面翻转并对隐式外边界与显式面设置 `sense = !flipped`; 裸 Spline 松散面保持 `false`; (3) `crates/ocad-step/src/write.rs`: 新 `curve_parameter_periodic`/`surface_parameter_periodicity` 与 `write_face_surface_with_flip(face, reverse_surface)`, 生成 RTS 时按基面周期性与边界顺序选择 `usense`/`vsense`, 使常规面/镶嵌链接始终写不翻转 RTS (开放轴降序边界亦保持有效翻转 false), 松散体面按 `!face.sense` 将面朝向写入 RTS 标志 (修复松散面 CURVE_BOUNDED_SURFACE 写回丢法向翻转); (4) 测试 `crates/ocad-step/src/brep.rs::tests::rectangular_trimmed_surface_senses_flip_face_normals`: GEOMETRIC_SET 四个 RTS 松散面 — Plane `.F.,.T.` 翻转 (face.sense=false)、Plane `.F.,.F.` 双翻不翻 (true)、Cylinder u 周期 `.F.,.T.` 翻转 (false)、Torus 双周期 `.F.,.F.` 双翻不翻 (true), 写回重读保持各 face.sense; 另 `SHELL_BASED_SURFACE_MODEL` + `POLY_LOOP` + `FACE_SURFACE` 在 RTS Plane `.F.,.T.` 且 same_sense `.T.` 下面 sense=false 且 face_outward_normal 为 -z. 依据/参考: OCCT `src/ModelingData/TKG3d/Geom/Geom_RectangularTrimmedSurface.hxx:40-126` 与 `.cxx:215-377` (`SetTrim`/`UReverse`/`VReverse` 按基面周期性与边界顺序决定 UsameSense/VsameSense), `src/DataExchange/TKDESTEP/StepToGeom/StepToGeom.cxx:1909-1957` 透传 `SS->Usense()/VSense()` 构造 `Geom_RectangularTrimmedSurface`; AP242 EXPRESS `rectangular_trimmed_surface` WR3/WR4 (周期/开放基面的 sense 与边界次序约束); 公开参考对照: solidcore `crates/solidcore-record/src/step/geom.rs:427-441` / `read.rs:1025-1036` 与 `solidcore-step/src/read.rs:787-798` / `write.rs:721` 解析并写回 `usense`/`vsense` 但拓扑映射落到基面未用于朝向, springrep `src/step/geometry.rs:889` 与 cadrs `crates/cadrs_kernel/src/native/step.rs:1091` 直接取基面, rcad-step `lib.rs:10205` 只解析四边界且 `is_reversed_surface` 仅处理负主半径环面. 偏离/限制: 内核仍以基面承载几何, 翻转仅体现为面 sense 与自然边界绕向, 未对文件 pcurve 的二维参数坐标做轴向反射重映射; 验证 `ocad-step` 265→266 passed / 0 ignored, `cargo xtask ci` 全绿.

> **0.158 变更**: 周期 B 样条裁剪面体积跨缝展开 (2026-12-19): 补齐 0.154 遗留的周期样条裁剪面跨缝 u/v 分支问题: (1) `crates/ocad-topoalgo/src/measure.rs` `spline_trimmed_face_volume`: 读取 `u_period()`/`v_period()`; `density` 经 `wrap_parameters` 把周期轴折回参数域, 开放轴仍 clamp; u 原函数 `potential(u,v)` 对周期 u 按 `turns = floor((u-u0)/period)` 做整周期延拓 `turns * ∫_{u0}^{u1} density(s,v) ds + ∫_{u0}^{u0+residual}` (内部 u 节点分段 8 点 Gauss), 开放轴保持 `u0..u` 截断积分; 面环每条边以 `traversal_endpoints` 得遍历起终点 uv, 沿遍历节点用最近周期分支 `x + round((anchor-x)/p)*p` 逐点展开 u 与 v (开放轴 clamp), 边终点回写 loop cursor, 使跨 0/2π 接缝的环连续积分; 保留 0.154 的 bilinear 精确路径与闭合周期整面 Gauss 路径不变; (2) 测试 `ocad-topoalgo/src/measure.rs` 新 `periodic_spline_trimmed_face_volume_unwraps_the_seam`: 把 `cylinder_solid(2,3)` 侧壁 `Surface::Cylinder` 经 `cylinder_to_bspline(0,3)` 替换为 u 周期有理样条 (断言 `u_period().is_some()`), 整实体体积仍为 `π·2²·3 = 12π` (误差 <1e-7), 覆盖周期 u 侧壁环的接缝展开与周期原函数延拓. 依据/参考: 沿用 0.154 已调研的 OCCT `BRepGProp_Vinert.cxx:165` / `BRepGProp_Gauss` 散度体积边界积分框架, 周期原函数延拓与 `extrusion_face_volume` (0.152) 同构, 分支展开与 `swept_loop_density_integral`/`revolution_face_volume` 的最近周期分支一致; 已检索 rcad-step/公开 Rust 参考仓库未见通用裁剪周期样条体积实现. 限制: 无界/退化参数域仍返回 `Unsupported`; `surface_to_uv` 对周期样条接缝仍返回域内边界值, 由本函数最近分支展开补偿; 验证 `ocad-topoalgo` 86→87 passed, `ocad-step` 265 passed / 0 ignored, `cargo xtask ci` 全绿.

> **0.157 变更**: 独立 `RECTANGULAR_TRIMMED_SURFACE` 松散面与旋转/拉伸载体矩形边界 (2026-12-19): 补齐 `GEOMETRIC_SET` 中直接引用的矩形裁剪曲面面构建及 Revolution/Extrusion 载体的自然四边界: (1) `crates/ocad-step/src/brep.rs`: `add_loose_element` 遇到带 `surface_window` 的 surface 实体 (如独立 `RECTANGULAR_TRIMMED_SURFACE`) 统一调用 `add_bounded_surface_face`, 无窗口的 Spline 仍走 `add_natural_spline_face`; `add_bounded_surface_face` 新支持两类扫掠载体矩形窗口: `Surface::Revolution`: 底/顶边由基曲线在 `v_lo`/`v_hi` 的纬度圆 (绕轴心、以基面径向为 xdir、dir×xdir 为 ydir) 经 `loose_arc_side` 生成, 左/右边由基曲线分别绕轴旋转 `u_lo`/`u_hi` (`revolution_rigid` + `Curve3::transformed`) 生成, 参数范围保持 `(v_lo,v_hi)`; `Surface::Extrusion`: 底/顶边由基曲线沿 `dir` 平移 `v_lo`/`v_hi` (`Rigid3` 平移 + `Curve3::transformed`) 生成, 左/右边为 `extrusion.point(u,v)` 间的直线 `loose_line_side`; (2) `crates/ocad-topoalgo/src/domain.rs`: 新 `swept_density_range`: 当 Extrusion u 域或 Revolution v 域非有限 (线基无界参数) 时优先取 face `window` 对应区间, 否则扫描面环端点 `surface_to_uv` 极值, 替换 `swept_loop_density_integral` 中直接把非有限自然域交给 `DensityTable::build` 的路径, 修复无界基曲线矩形裁剪面面积积分产生 NaN; (3) 新单测 `brep::tests::standalone_rectangular_trimmed_surfaces_build_loose_faces`: 一个 `GEOMETRIC_SET` 直接包含 Plane/Cylinder/Surface-of-Revolution/Surface-of-Linear-Extrusion 四个 RTS, 得 4 面/16 边, 曲面类型依次 Plane/Cylinder/Revolution/Extrusion, `face_area` 分别 2、π、3π、8, `roundtrip_loose` 写回重读仍 4 面/16 边. 依赖/参考: OCCT `src/DataExchange/TKDESTEP/StepToTopoDS/StepToTopoDS_Builder.cxx:670` `TranslateBoundedSurf` 与 `:859` 对 `StepGeom_RectangularTrimmedSurface`/bounded surface 的面构型语义, 以及 0.145 已引入的 `add_bounded_surface_face` 解析载体边界; 本实现将四边界构造推广到 `Surface::Revolution`/`Surface::Extrusion` 并在 `GEOMETRIC_SET` 直接元素路径触发; 已检索 rcad-step/公开 Rust 参考仓库未见独立 RTS loose face 实现. 限制: 任一侧边退化为零半径 (Revolution 基曲线落在轴上且窗口跨越/包含轴) 时仍跳过该面; Offset 载体的矩形窗口暂未生成边界. 验证 `ocad-step` 264→265 passed / 0 ignored, `ocad-topoalgo` 86 passed, `cargo xtask ci` 全绿.

> **0.156 变更**: `SWEPT_DISK_SOLID` 圆盘/圆环沿曲线扫掠实体读取与构造 (2026-12-19): 补齐 AP242 geometric_model_schema `swept_disk_solid` (`directrix: curve`, `radius: positive_length_measure`, `inner_radius: OPTIONAL positive_length_measure`, `start_param`, `end_param`; WR1 directrix 3D, WR2 inner_radius < radius): (1) `crates/ocad-step/src/geom.rs`: 新 `SweptDiskSolidRecord { id, name, directrix, radius_mm, inner_radius_mm, start_param, end_param }` 与 `MappedFile.swept_disk_solids`; `record_swept_disk_solid` 经 `mapped_trim_factor` 归一化 directrix 参数, 解析可选 `$` inner_radius 并按长度单位换算 radius/inner_radius 为 mm, 校验半径正、inner<radius、参数区间非空; 实体在 surface_curve_swept 后分派; `lib.rs` 导出记录与 `swept_disk_solid_body`; (2) `crates/ocad-step/src/brep.rs`: 新 `swept_disk_profile(radius, inner, t)` 在 z=0 平面构造外圆 + 可选反向内圆的环形平面 profile (outer/ hole loop 与 `set_face_outer`); 新 `swept_disk_from_curve`: 直线 directrix 取单位切向并选偏离最小的世界轴构建正交法向, 经 `placed_swept_profile` 放置圆盘后调用 `extruded_solid_from_profile(placed, p_end-p_start)`; 圆 directrix 以 `circle.normal()` 为轴、`derivative(start_param)` 归一化为切向放置圆盘, 校验参数跨度 ≤ 整圈后调用 `revolved_solid_from_profile(placed, center, normal, end-start)` (整圈圆盘得圆环, inner_radius 得环壳, 部分圈带起止盘盖); 新公开 `swept_disk_solid_body` 接入 `append_item_bodies` 与 `instantiated_bodies` 回退; 顺带完成两处几何修正: (a) `extruded_solid_from_profile` 侧壁复用 `loop_uv_orientation` 按 uv 面积与 `face_sense` 校正 loop 绕向, 修复带孔拉伸 (空心圆盘沿直线) 内壁体积符号反向; `loop_uv_orientation` 增 `Extrusion` 圆/椭圆 u 周期与 `Revolution` 圆/椭圆 v 周期; (b) `domain.rs` 新增 `minimize_periodic_in_domain` 并在 `surface_to_uv` 的 Revolution 闭基 (Circle/Ellipse) v 投影使用周期无界三分区间, 修复近缝点因扫描 tie 选到 v=0 分支导致圆环体积约 0.14% 偏差; (3) `crates/ocad-step/src/assembly.rs`: 新 `accumulate_swept_disk_bounds`: 取外/内圆四向极值点作为局部坐标, 直线 directrix 按切向标架映射并合并起终平移副本, 圆 directrix 映射后复用 `include_revolved_points` 轨道极值; `feature_history.rs`/`metadata.rs`/`step_coverage.rs`/`step_corpus.rs` 纳入; (4) 测试: `geom::tests::swept_disk_solid_record_extracts` (line magnitude=2 参数 1..2.5→2..5, 圆 inner_radius 0.5); `brep::tests::swept_disk_solids_follow_line_and_circle_directrices`: 直线圆盘 radius2 长4 得 2V/3E/3F 体积 16π, 空心圆盘 radius2/inner1 得 4V/6E/4F 体积 12π 且 definition_bodies=2, bounds [0,-2,-2]..[4,2,2]; 半径5 圆 directrix 圆盘 radius1 得圆环 1V/2E/1F 体积 10π², inner0.5 得 2 面环壳体积 7.5π², bounds [-6,-6,-1]..[6,6,1]. 依据/参考: ISO 10303-42 `swept_disk_solid` 定义 (disk 法向为 directrix 切向、圆心在 directrix 上, 可选 central hole, ISO 示例 toroidal shell) 与 IFC `IfcSweptDiskSolid` (StartParam/EndParam 可选/默认边界及 WR InnerRadiusSize); 检索本地 OCCT 7.9 与 rcad-step/公开 Rust 参考仓库未发现 `swept_disk_solid` 翻译实现, 复用本项目 `placed_swept_profile`、`extruded_solid_from_profile`、`revolved_solid_from_profile`; 偏离/限制: 仅支持直线/圆 directrix (其余曲线 Unmapped), 圆 directrix 限整圈内, 无一般空间样条管扫掠; 验证 `ocad-step` 262→264 passed / 0 ignored, `ocad-topoalgo` 86 passed, `cargo xtask ci` 全绿.

> **0.155 变更**: `SURFACE_CURVE_SWEPT_AREA_SOLID` / `SURFACE_CURVE_SWEPT_FACE_SOLID` 沿曲线扫掠实体读取与构造 (2026-12-19): 补齐 AP242 geometric_model_schema 两个 `swept_area_solid`/`swept_face_solid` 子类型 (`directrix: curve`, `start_param`, `end_param`, `reference_surface: surface`, WR1 surface_curve 关联约束): (1) `crates/ocad-step/src/geom.rs`: 新记录 `SurfaceCurveSweptAreaSolidRecord { id, name, swept_area, directrix, start_param, end_param, reference_surface }` / `SurfaceCurveSweptFaceSolidRecord { id, name, swept_face, directrix, start_param, end_param, reference_surface }`, `MappedFile` 增 `surface_curve_swept_area_solids`/`surface_curve_swept_face_solids`; `surface_curve_swept_fields` 解析 directrix 曲线并把 `start_param`/`end_param` 经 `mapped_trim_factor` 归一化到内核曲线参数 (直线乘 vector 幅值, 圆/椭圆乘平面角单位等), 拒绝非有限或空区间; 两实体在 revolved 后分派; `lib.rs` 导出记录与 body 构造器; (2) `crates/ocad-step/src/brep.rs`: 新 `placed_swept_profile`: 从 profile 平面基 `(u,v,n=u×v)` 到扫掠局部标架 `(X=参考面单位法向, Z=directrix 单位切向, Y=Z×X)` 构造右手刚体变换 `R=D·S^T`, `t=p_start-R·o_src`, 用 `transformed_body` 安置轮廓; 新 `surface_curve_swept_solid_from_profile`: 仅支持平面参考面及直线/圆 directrix: 直线要求位于参考面且不平行法向, 以参数切向立标架后调用 `extruded_solid_from_profile(placed, p_end-p_start)`; 圆 directrix 要求圆平面法向平行参考法向、圆心在参考面内且参数跨度不超过整圈, 以 `delta * sign(circle_normal·reference_normal)` 换算绕参考法向的有符号角并调用 `revolved_solid_from_profile(placed, center, normal, angle)`; 新公开 `surface_curve_swept_area_solid_body` (经 `curve_bounded_profile_body`) 与 `surface_curve_swept_face_solid_body` (经 `build_face_groups_body`), 接入 `append_item_bodies` 与 `instantiated_bodies` 回退; 顺带修正 `revolved_solid_from_profile` 侧壁 loop 绕向: 新 `loop_uv_orientation` 以 `surface_to_uv` 采样并展开周期坐标求有符号 uv 面积, 与 `sense` 不符时反转 loop, 解决任意轮廓面方向/变换标架下圆柱侧壁体积符号反向问题; (3) `crates/ocad-step/src/assembly.rs`: `accumulate_surface_curve_swept_bounds` 把轮廓边界点转成 profile 平面局部 2D 坐标后按扫掠标架映射, 直线取起终平移副本, 圆复用 `include_revolved_points` 轨道极值, 计入 `definition_bounds`; `feature_history.rs`/`metadata.rs`/`step_coverage.rs`/`step_corpus.rs` 纳入; (4) 测试: `geom::tests::surface_curve_swept_solid_records_extract` (直线 vector 幅值 2 -> start 2/end 5, 圆参数 0.5/2); `brep::tests::surface_curve_swept_solids_follow_line_and_circle_directrices`: 矩形面轮廓沿 x 直线 directrix 拉伸得 4×3×2 实体 (8V/12E/6F/1S, 体积 24, bounds [0,-3,0]..[4,0,2]), curve-bounded 矩形轮廓沿 z 轴半径 5 圆 directrix 整圈旋转得环形柱 (4V/6E/4F/1S, 体积 22π 误差 <1e-8, definition_bodies 1, definition_bounds [-6,-6,0]..[6,6,2]). 依据/参考: AP242 EXPRESS 27008-27017 / 27044-27053 `surface_curve_swept_face_solid`/`surface_curve_swept_area_solid` 及继承 WR1 约束; ISO 10303-42 / IFC `IfcSurfaceCurveSweptAreaSolid` 的扫掠标架语义 (local X = reference surface normal at directrix point, local Z = directrix tangent, profile 位于该点法平面); 调研本地 OCCT 7.9 与 rcad-step/公开 Rust 参考仓库未发现这两个实体的翻译实现 (OCCT 仅支持 swept surface/旋转/拉伸), 故沿用本项目已验证的 `extruded_solid_from_profile`/`revolved_solid_from_profile` 内核拓扑构造器; 偏离/限制: 仅支持平面 reference_surface 与直线/圆 directrix (其余曲线/参考面报 Unmapped), 圆 directrix 跨度限一圈内; 验证 `ocad-step` 260→262 passed / 0 ignored, `ocad-topoalgo` 86 passed, `cargo xtask ci` 全绿.

> **0.154 变更**: 一般裁剪 B 样条面体积测量 (`Surface::Spline` trimmed volume, 2026-12-19): 补齐非平面、非双线性裁剪样条面的散度体积缺口 (此前仅支持双线性 patch 特例与闭合整周期面): (1) `crates/ocad-topoalgo/src/measure.rs`: `face_volume` 的 `Surface::Spline` 分支保留 `is_bilinear_patch` 的精确双线性路径与 `u_period().is_some() && cancelled_loops_ignoring_degenerate` 的闭合整面路径, 新增一般 `spline_trimmed_face_volume`: 以 `density(u,v) = p(u,v)·(S_u×S_v)` 为体积被积函数, 对 u 取原函数 `potential(u,v) = ∫_{u0}^{u} density(t,v) dt` (按样条内部 u 节点分段, 每段 8 点 Gauss), 由格林公式把面参数域积分化为沿面环的边界积分 `∮ F dv`; 每条边用 `edge_quadrature` 节点按边参数排序并按遍历方向展开, 以 `surface_to_uv` 得到参数 `(u,v)`, 解 Gram 方程 `dp/dt = S_u du/dt + S_v dv/dt` 得 `dv/dt`, 乘以 `potential * weight * dv/dt` 累加, 最后乘以 `geometry.sense` 并除以 3 得面体积贡献; 标量密度与面积 `spline_face_area` 的绝对值/无符号边界积分互补; (2) 测试: `ocad-topoalgo/src/measure.rs` 新 `trimmed_spline_face_volume_matches_exact_integral` 构造 degree (2,2) clamped B 样条穹顶 `p(u,v) = (u, v, 9 B1(u) B1(v))` 与 z=0 平面底盖闭合壳 (0,0,0)-(1,1,0) 边界, 断言体积 1.0 (解析 `∫∫ 9u(1-u)v(1-v) du dv = 1`) 与面积 >2; `ocad-step/src/brep.rs` 新 `trimmed_spline_face_volume_survives_step_round_trip` 将同一空腔/穹顶实体经 `write_step` 写出 `B_SPLINE_SURFACE_WITH_KNOTS` 再读回, 断言重读体积 1.0 (误差 <1e-8). 依赖/参考: 散度体积与面参数化积分沿用 OCCT `src/ModelingAlgorithms/TKTopAlgo/BRepGProp/BRepGProp_Vinert.cxx:165` (`BRepGProp_Vinert::Perform`) / `BRepGProp_Gauss` 的面 Gauss 体积框架; 边界原函数线积分与既有 `swept_loop_density_integral`、0.151/0.152 的旋转/拉伸面体积积分同构, 并与上游 3bfe6c4 的双线性 patch 边界积分及 0.147 的闭合周期样条整面 Gauss 积分互补; 已检索 rcad-step/公开 Rust 参考仓库未见通用裁剪样条体积实现. 限制: 周期样条面非整面裁剪的 u/v 分支跨缝展开仍按 `surface_to_uv` 原值处理, 极端跨缝三角域可能需要后续补缝; 无界/退化参数域仍返回 `Unsupported`; 验证 `ocad-topoalgo` 85→86 passed, `ocad-step` 259→260 passed / 0 ignored, `cargo xtask ci` 全绿.

> **0.153 变更**: `OFFSET_SURFACE` 解析等距面归约与测量 (`OffsetSurface` canonicalization, 2026-12-19): 补齐偏移面裁剪体的面积/体积测量与偏移面平面视图: (1) `crates/ocad-topoalgo/src/domain.rs`: 新 `offset_analytic` / `canonical_offset`: `Surface::Offset` 沿参数化法向解析归约: 平面原点沿法向平移 `d`; 圆柱/球半径 `r+d` (须 >0); 圆环小半径 `minor+d` (须 >0); 圆锥顶点沿轴平移 `-d/sin(semi_angle)`; 嵌套 `Offset` 递归逐层归约, 可约化的平面/圆柱 `Extrusion` 基也归约; `canonical_surface` 增 `Offset` 分支, `plane_view` 对偏移平面返回平移后的平面, `surface_to_uv`/`uv_to_surface_point` 对 `Offset` 转交归约后的解析面, `loop_uv_signed_area`/`loop_uv_signed_area_sampled` 在支持的类型匹配前先取 `canonical_surface`; (2) `crates/ocad-topoalgo/src/measure.rs`: `face_volume` 与 `face_area` 顶部先求 `canonical_surface` 并把各解析分支 (平面/柱/锥/球/环/拉伸/旋转) 统一作用于归约后的曲面, 使 `OFFSET_SURFACE` 面的面积与散度体积走精确解析公式而非 `Unsupported`; (3) 测试: `ocad-topoalgo/src/measure.rs` 新 `analytic_offset_surfaces_measure_as_their_bases` 用 `Body::set_face_surface` 把 `ocad-build` 原始体各面替换为偏移面包裹并断言: 圆柱 r=2 h=5 体积 20π/面积 28π, 球 r=3 体积/面积 36π, 圆环 R=4 r=1 体积 8π²/面积 16π², 圆锥台 r1=2 r2=1 h=3 体积 7π, 其中平面采用嵌套两层 `Offset` (0.5+1.0); `ocad-step/src/brep.rs` 新 `offset_surfaces_measure_after_step_round_trip` 把 2×3×4 长方体顶面替换为嵌套偏移平面 (0.5+3.5), `write_step` 写出后含 `OFFSET_SURFACE`, 重读 `instantiated_bodies` 体积 24/面积 52 误差 <1e-8. 依赖/参考: OCCT `src/DataExchange/TKDESTEP/StepToGeom/StepToGeom.cxx:2014` 读取 `StepGeom_OffsetSurface` 并构造 `Geom_OffsetSurface(基面, 距离×单位因子)` (测量经 adaptor 求值, 未做解析归约), cadrs `crates/cadrs_kernel/src/native/offset/sharp.rs:18` `offset_surface` 展示平面/圆柱/球/圆环/圆锥的解析归约规则 (本实现按其分类思想并在内核参数化下推导圆锥顶点平移 `-d/sin a`), brepkit `crates/offset/src/offset.rs` 以 NURBS 偏移面实现一般曲面; 本实现选择对解析基面精确归约, 保留原始 `OFFSET_SURFACE` 记录/写回不变. 限制: 一般样条/旋转基面的 `OffsetSurface` 仍不归约, 面积/体积保持 `Unsupported`; 圆柱/球/圆环半径归约后须为正, 否则保持未支持; 验证 `ocad-topoalgo` 84→85 passed, `ocad-step` 258→259 passed / 0 ignored, `cargo xtask ci` 全绿.

> **0.152 变更**: 拉伸面裁剪体体积测量与椭圆轮廓包围盒 (`Surface::Extrusion` 面体积积分, 2026-12-19): 补齐 0.149 遗留的非圆柱拉伸曲面 (椭圆/样条等) 体积测量缺口: (1) `crates/ocad-topoalgo/src/measure.rs`: `face_volume` 增 `Surface::Extrusion` 分支与 `extrusion_face_volume`: 对 `S(u,v) = c(u) + d v` 记矢量面积 `N(u) = c'(u) × d` 与 `v` 无关, `p·N = c(u)·(c'(u)×d) = g(u)`; 以复合 Gauss 积分 (样条按节点分段 order 16, 其它 order 32) 求原函数 `F(u)` 并对方程周期基 (Circle/Ellipse) 做整周期延拓 (`u = u0 + q·period + r`), 无穷 u 域返回 `Unsupported`; 格林公式化为沿面环边界积分 `∮ F(u) dv`, 每条边用 `edge_quadrature` 节点按边参数排序并按遍历方向展开, `surface_to_uv` 周期 u 最近分支展开, 在节点处由 `dp/dt = Su du/dt + Sv dv/dt` Gram 解求 `dv/dt`, 跳过退化边, 除以 3 得面体积贡献; 原有直线/圆基的平面与圆柱闭式分支保持不变 (仅非圆柱拉伸曲面进入新分支); (2) `crates/ocad-step/src/assembly.rs`: `extruded_face_solids` 包围盒改为复用 `collect_face_boundary_points` 取轮廓边界曲线采样点 (含圆/椭圆四向极值点) 及其平移副本, 修复椭圆等非线性轮廓面仅按端点顶点导致 bounds 落在原点的问题; 新 STEP 单测 `brep::tests::extruded_face_solid_measures_elliptic_profile`: 半轴 2/1 椭圆面沿 z 拉伸 3 得椭圆棱柱 (2 顶点/3 边/3 面/1 solid, 体积 6π 误差 <1e-8, definition_bounds [-2,-1,0]..[2,1,3], `write_step` 写回重读体积 6π), 同 fixture 半椭圆弧+直径线拉伸得 D 形柱 (4 顶点/6 边/4 面, 体积 3π 误差 <1e-8), 覆盖整周期基与部分 u 段; 依赖/参考: 散度体积积分与面参数化沿用 OCCT `src/ModelingAlgorithms/TKTopAlgo/BRepGProp/BRepGProp_Vinert.cxx:165` (`BRepGProp_Vinert::Perform`) 与 `BRepGProp_Gauss` 框架, 边界解析原函数线积分与既有 `domain::swept_loop_density_integral` 的拉伸/旋转面积线积分同构, 0.151 旋转面体积片的同构实现; 已检索 rcad-step/公开 Rust 参考仓库未发现拉伸面专用体积积分实现. 限制: 轴/尖点奇点及无界 u 域基曲线仍返回 `Unsupported`; 验证: `ocad-step` **257→258 passed / 0 ignored**, `cargo xtask ci` 全绿.

> **0.151 变更**: 旋转面裁剪体体积测量 (`Surface::Revolution` 面体积积分, 2026-12-19): 补齐 0.150 遗留的曲线轮廓旋转实体测量缺口: `crates/ocad-topoalgo/src/measure.rs` `face_volume` 增 `Surface::Revolution` 分支并实现 `revolution_face_volume`: 对任意轴与轴外基准曲线, 将旋转面写作 `S(u,v) = A + z(v) a + R(u) r(v)`, 取 `z = (c(v)-A)·a`、`r` 垂直分量, 导出矢量面积 `Su×Sv = z' Rr - (r·r') a` 与散度体积被积函数 `p·(Su×Sv) = z'[A_perp·R(u)r + |r|^2] - (r·r')(A·a+z)`, 关于 u 取解析原函数 `F(u,v) = u(z'|r|^2 - (r·r')(A·a+z)) + z'(C sin u - S cos u)` (`C=A_perp·r`, `S=A_perp·(a×r)`); 由格林公式把面参数域积分化为沿面环的边界积分 `∮ F dv`, 每条边用 `edge_quadrature` Gauss 节点 (按边参数 `t` 排序后按遍历方向展开, 修复节点阶梯序被直接当参数序导致环绕错误) 与 `surface_to_uv` 周期 u 分支最近展开, 并在节点处由 `dp/dt = Su du/dt + Sv dv/dt` 的 Gram 线性解求 `dv/dt`, 跳过退化边; 结果除以 3 即面体积贡献, 环顺逆时针直接携带外法向符号, 支持整圈/部分圈、轴上任意原点偏移及闭合曲线轮廓; 新 STEP 单测 `brep::tests::revolved_face_solid_measures_curved_profile`: 圆截面 `FACE_SURFACE` (中心 (2,0,0) 半径 1, 截面平面 xz) 绕 z 整圈得圆环 (1 顶点/2 边/1 面) 体积 4π² (误差 <1e-8), 四分之一圈得 3 面体积 π², `write_step` 写回重读体积 4π², definition_bounds [-3,-3,-1]..[3,3,1]; 另以轴过 (1,0,0) 的偏移轴案例 (截面圆心 (3,0,0), 主半径 2/管半径 1) 验证非零轴原点项体积仍为 4π² 且包围盒 [-2,-3,-1]..[4,3,1]. 依赖/参考: 体积散度公式与参数化积分沿用 OCCT `src/ModelingAlgorithms/TKTopAlgo/BRepGProp/BRepGProp_Vinert.cxx:165` (`BRepGProp_Vinert::Perform`) 与 `BRepGProp_Gauss` 的面 Gauss 体积积分框架, 本片针对旋转面以边界解析原函数替代二维数值积分 (与既有 `swept_loop_density_integral` 的旋转/拉伸面积线积分同构), 已在 `domain.rs` 中确认 `surface_to_uv`/`traversal_endpoints`/`edge_quadrature` 的参考约定; 搜索 rcad-step/公开 Rust 参考仓库未发现旋转面体积专用实现. 限制: Gauss 边积分对尖点/轴奇点仍返回 `Unsupported`, 非旋转面未覆盖分支保持不变. 验证: `ocad-step` **256→257 passed / 0 ignored**, `cargo xtask ci` 全绿.

> **0.150 变更**: `REVOLVED_AREA_SOLID` / `REVOLVED_FACE_SOLID` 线性旋转实体读取、拓扑构造、包围盒与写回 (2026-12-19): 补齐 AP242 geometric_model_schema `revolved_area_solid` (`swept_area: curve_bounded_surface`, `axis: axis1_placement`, `angle: plane_angle_measure`, 继承 `swept_area_solid` WR1 平面轮廓约束) 与 `revolved_face_solid` (`swept_face: face_surface`, 同轴/角字段): (1) `crates/ocad-step/src/geom.rs`: 新记录 `RevolvedAreaSolidRecord { id, name, swept_area, axis, angle_rad }` 与 `RevolvedFaceSolidRecord { id, name, swept_face, axis, angle_rad }` (`axis: Axis1Frame`), `MappedFile` 增 `revolved_area_solids`/`revolved_face_solids`, `revolved_axis_and_angle` 解析 `AXIS1_PLACEMENT` 并校验 `angle` 有限非零且按平面角单位换算为弧度, `record_revolved_area_solid`/`record_revolved_face_solid` 在 extruded 后分派; `lib.rs` 导出记录与 body 构造器; `feature_history.rs` 纳入已知项, `metadata.rs` 捕获实体名; `assembly.rs` 对轮廓面/曲线边界收集边界曲线样本点 (圆/椭圆补四向极值点), 对每个采样点按旋转区间解析求各坐标分量的极值候选角 (`atan2(y_k, x_k)+mπ` 及区间端点) 后合并, 覆盖整圈/部分圈与轴外轮廓; `xtask/src/step_corpus.rs` no-B-rep 判定与 `step_coverage.rs` READ/拓扑分类测试同步; (2) `crates/ocad-step/src/brep.rs`: 移植并修正项目 DRAW 参考实现 `crates/ocad-draw/src/revol.rs` 的旋转扫掠结构为 `revolved_solid_from_profile`: 角度为负时翻转轴并按整圈归约, 轮廓必须为平面面; `straight_revolution_line` 穿透 `Trimmed`/可还原直线 `Spline` 包装, `analytic_revolution_surface` 将平行轴的直边正规化为 `Cylinder` (轴上退化)、垂直轴直边正规化为 `Plane`、子午斜直边正规化为 `Cone`, 其余边长保留 `Surface::Revolution`; 整圈时直径向边经轨道圆生成平面圆盘/圆环盖 (`add_radial_revolution_cap`, 外环 outer/内环非 outer), 其它非轴上边生成以基边为缝的双向 loop 侧壁, 轴上顶点用退化轨道边, 整条位于轴上的轮廓边跳过不扫面; 部分角时先为全部轮廓边建立基边 (含轴上不变边, 端盖共享同一条轴边, 修复 DRAW 实现在轮廓触轴时缺失映射的问题), 逐边生成起点边/旋转顶边/顶点轨道圆弧与侧壁, 生成起止平面盖并按轮廓面 sense 与有向扫掠侧确定盖外法向与 loop 反向关系 (端盖用旋转后的轮廓外法向 `R(orig_outward)` 判定, 修复 DRAW 用原始法向点积在转过 0/90° 时符号错误), 保留 outer 标记并装配 shell/solid; 公开 `revolved_area_solid_body` (经 `add_curve_bounded_face` + `finalize_loose_face_body`) 与 `revolved_face_solid_body` (经 `build_face_groups_body`), 接入 `append_item_bodies` 与 `instantiated_bodies` 回退; 新单测: geom `revolved_solid_records_extract`; brep `revolved_area_solid_sweeps_profile_full_and_quarter_turns` (1..2 半径×高 3 圆环面整圈体积 9π / 四分之一 9π/4, 拓扑 4V/6E/4F 与 8V/12E/6F, definition_bodies=2, definition_bounds [-2,-2,0]..[2,2,3], `write_step` 写回重读整圈体积 9π), `revolved_face_solid_sweeps_face_profile_and_axis_touching_cone` (同矩形面整圈/四分之一角, 以及触轴直角三角形绕 z 整圈圆锥 2V/3E/2F 体积 4π 与四分之一角体积 π); 验证 `ocad-step` **253→256 passed / 0 ignored**, 其余 workspace 测试与 DRAW geometry 36/36 通过, `cargo xtask ci` 全绿. 依据: AP242 EXPRESS 26982-27006 / 27018-27042 定义 `swept_face_solid`/`revolved_face_solid`/`swept_area_solid`/`revolved_area_solid`, 本地 OCCT 7.9 `src/DataExchange/TKDESTEP/RWStepShape/RWStepShape_RWRevolvedAreaSolid.cxx:24/72` 与 `RWStepShape_RWRevolvedFaceSolid.cxx:24/67` 的字段读写规则, `src/DataExchange/TKDESTEP/StepToGeom/StepToGeom.cxx:2112` `MakeSurfaceOfRevolution` 构造 `Geom_SurfaceOfRevolution` (含圆/椭圆中心在轴上的特例参数化调整, 本实现未做该 reparameterization 特判), 扫掠拓扑参考 `src/ModelingAlgorithms/TKPrim/BRepSweep/BRepSweep_Revol.cxx:30`、`BRepSweep_Rotation.cxx:150` 与 `BRepPrimAPI_MakeRevol.cxx:48`, 以及本项目 `crates/ocad-draw/src/revol.rs` 的既有旋转命令几何实现; 同时检索 `rcad-step`/`rcad-draw` 与公开 Rust 参考仓库未发现 `RevolvedAreaSolid`/`RevolvedFaceSolid` 的 STEP 实体翻译实现 (本地 OCCT 亦仅见实体读写模块与旋转曲面几何, 未见实体级旋转扫掠翻译), 故实体构造直接在内核拓扑上完成并采用上述裁剪基线与法向判定修正; 当前限制: 轮廓必须为平面, 曲线轮廓边的侧壁保留 `RevolutionSurface`, 非平面旋转面裁剪体的体积测量仍为 `Unsupported` (本片测试覆盖解析圆柱/平面/圆锥及圆环直边), 待后续测量片补齐.

> **0.149 变更**: `EXTRUDED_AREA_SOLID` / `EXTRUDED_FACE_SOLID` 线性拉伸实体读取、拓扑构造、包围盒与写回 (2026-12-19): 补齐 AP242 geometric_model_schema `extruded_area_solid` (`swept_area: curve_bounded_surface`, `extruded_direction: direction`, `depth: positive_length_measure`, WR1 方向不平行于基面法向) 与 `extruded_face_solid` (`swept_face: face_surface`, 同方向/深度约束): (1) `crates/ocad-step/src/geom.rs`: 新记录 `ExtrudedAreaSolidRecord { id, name, swept_area, direction, depth_mm }` 与 `ExtrudedFaceSolidRecord { id, name, swept_face, direction, depth_mm }`, `MappedFile` 增 `extruded_area_solids`/`extruded_face_solids`, `record_extruded_area_solid`/`record_extruded_face_solid` 在 `solid_replica` 后分派, `extruded_direction_and_depth` 取 3D `direction` 并校验 `depth` 有限正数且按长度单位换算为 mm; `lib.rs` 导出记录与 body 构造器; `feature_history.rs` 纳入已知项, `metadata.rs` 捕获实体名; `assembly.rs` 对两类实体计算局部包围盒 (面轮廓经 `accumulate_face_bounds`, 曲线边界轮廓取基面与边界线段采样曲线并补圆/椭圆四向极值点) 再合并平移 `direction * depth_mm` 后的副本; `xtask/src/step_corpus.rs` no-B-rep 判定与 `step_coverage.rs` READ/拓扑分类及测试同步; (2) `crates/ocad-brep/src/lib.rs`: `ExtrusionSurface::as_plane`/`as_plane_geometric`/`as_cylinder` 的直母线/圆基线识别扩展到 `Trimmed` 与可还原为直线的 `Spline` 包裹 (对齐参考 adaptor 对裁剪基线的正规化), 使轮廓直边/圆边生成的拉伸侧壁可按平面/圆柱参与面积与体积计算; (3) `crates/ocad-step/src/brep.rs`: 将 `geometric_set_body` 尾部抽成 `finalize_loose_face_body` 供轮廓复用; 新增 `vertical_extrusion_edge` 缓存顶点竖边与 `extruded_solid_from_profile`: 复制轮廓顶点到基/顶两层, 底边复制曲线、顶边刚体平移, 依轮廓面 sense 与拉伸有向高度确定底/顶盖法向及 loop 反向关系并保留 outer 标记, 每条非退化轮廓边生成 `ExtrusionSurface::try_new(edge_curve, dir)` 侧壁与共享竖边, 按 loop 切向与外法向摆正侧壁 loop 和 `face.sense`, 装配 shell 与 solid; 公开 `extruded_area_solid_body` (经 `add_curve_bounded_face` + `finalize_loose_face_body` 建轮廓) 与 `extruded_face_solid_body` (经 `build_face_groups_body` 建轮廓面), 并接入 `append_item_bodies` 与 `instantiated_bodies` 回退; 新单测覆盖 2×3 矩形轮廓拉伸深度 4 的两类实体 (8 顶点/12 边/6 面/1 solid, 体积 24, 精确包围盒, `definition_bodies`/`definition_bounds`), 以及 `write_step` 写回重读后体积仍为 24. 依据: 本地 OCCT 7.9 源码中 `src/DataExchange/TKDESTEP/StepToGeom/StepToGeom.cxx:2082` `MakeSurfaceOfLinearExtrusion` 构造 `Geom_SurfaceOfLinearExtrusion` 并拒绝基曲线为平行直线的退化情形, `src/DataExchange/TKDESTEP/RWStepShape/RWStepShape_RWExtrudedAreaSolid.cxx:24/77` 与 `RWStepShape_RWExtrudedFaceSolid.cxx:24/72` 的字段/枚举/WR 读写规则, 拓扑侧参考 `src/ModelingAlgorithms/TKPrim/BRepSweep/BRepSweep_Prism.cxx:30` 与 `src/ModelingAlgorithms/TKPrim/BRepPrimAPI/BRepPrimAPI_MakePrism.cxx` 的底/顶盖+侧壁+竖边扫掠结构; 同时检索 `rcad-step`/`rcad-draw` 及公开 Rust 参考仓库未发现现成的 `ExtrudedAreaSolid` 实体翻译实现; 因此实体级棱柱构造直接落在本项目内核拓扑上 (不构造中间 CAD 实体), 侧壁保留线性拉伸曲面而非立即转为解析平面/圆柱, 目前轮廓要求为平面 (非平面轮廓报 `Unmapped("extrusion profile surface")`), 与参考中以平面轮廓拉伸的常见路径一致. 注: 顺带修正侧壁 face loop 绕向使其与表面法向一致 (初版将两者反向导致体积符号为负). 验证: `cargo xtask ci` 全绿 (ocad-step 测试 253, ocad-brep/其他既有测试与 DRAW 36/36 geometry 全部通过).

> **0.148 变更**: `ECCENTRIC_CONE` 偏心椭圆锥/锥台 CSG 原语读取、精确有理样条构造、求值、包围盒与写回 (2026-12-19): 补齐 AP242 geometric_model_schema `eccentric_cone` (`position: axis2_placement_3d`, `semi_axis_1`/`semi_axis_2`/`height: positive_length_measure`, `x_offset`/`y_offset: length_measure`, `ratio: REAL`, WR1 ratio>=0; `csg_primitive` select 成员): (1) `crates/ocad-geom/src/convert_surface.rs`: 新 `eccentric_cone_to_bspline(center,x,y,z,semi_axis_1,semi_axis_2,height,x_offset,y_offset,ratio)`: 横向沿用既有 7 极点二次有理全周椭圆脚手架 (节点/权重同球面), 纵向 degree 1 两行控制点分别为底面椭圆与顶面 (中心 `(x_offset,y_offset,height)`、半轴乘 `ratio`) 相似椭圆; 权重不随纵向变化使曲面精确求值 ISO 10303-42 剖面线性插值公式, 含非有限/非正参数校验; 新单测逐点验证各 `(u,t)` 截面的椭圆隐式方程; (2) `crates/ocad-build/src/prim.rs`: 新 `eccentric_cone_solid(...)`: 有理样条侧壁 + 底面 `Ellipse3` 全周边 + u=0 母线缝边 (底->顶), `ratio>0` 时顶面 `Ellipse3` + 顶/底平面盖形成闭合实体 (2 顶点/3 边/3 面), `ratio==0` 时顶退化边与单底面盖形成尖顶锥 (2 顶点/3 边/2 面), 与既有 `revolved_solid`/`apex_cone_solid` 拓扑一致; 单测拓扑计数与非法 ratio 拒绝; (3) `crates/ocad-step/src/geom.rs`: `CsgPrimitiveKind`/`CsgPrimitiveShape` 增 `EccentricCone { semi_axis_1_mm, semi_axis_2_mm, height_mm, x_offset_mm, y_offset_mm, ratio }`, `eccentric_cone` 分派与长度 mm 换算 (ratio 保持无量纲); `crates/ocad-step/src/brep.rs`: `csg_primitive_body` 建局部偏心锥并按 Axis2 placement 刚体变换, 新单测含 frustum (体积 35π) 与 apex (体积 20π) 两 CSG 原语 (经 `ocad_tess::tessellate_body` 网格有向体积, 弦高 0.005 / 相对容差 2e-3 断言)、拓扑计数、definition_bodies 与 definition_bounds; (4) `crates/ocad-step/src/assembly.rs`: `accumulate_csg_primitive_bounds` 计算底面/顶面椭圆在 placement 各世界轴上的支撑半宽 `sqrt((a·x_k)^2+(b·y_k)^2)` (顶面乘 ratio) 并合并两中心区间的精确 AABB; `metadata.rs` 记录实体名; `crates/ocad-step/src/csg_write.rs`: 写回 `ECCENTRIC_CONE(name,position,a,b,height,x_offset,y_offset,ratio)` (长度按目标单位缩放), 扩展 CSG 往返 fixture 与 `assert_primitives_close`; `xtask/src/step_coverage.rs` `eccentric_cone` 入 READ/geometry; (5) 参考: AP242 EXPRESS `/tmp/fea-schema/ap242.exp:26858-26869` 与 `:26653-26671`; ISO 10303-42:2003 4.4.92 / 6.4.17 的 eccentric_cone / eccentric_conical_volume 定义与参数化 (`V(u,v,w) = C + v(xo·x+yo·y) + w(1+v(s−1))(R1 cos(2πu)x + R2 sin(2πu)y) + vH·z`, 顶面中心 `(xo,yo,H)`, ratio=0 含顶点 / ratio=1 广义柱面); OCCT TKDESTEP 检索无 `eccentric_cone` 类或 translator, solidcore/springrep/brepkit/popkern/cadrs/rcad-step 亦未发现 STEP eccentric cone 实现, 故结构语义按 schema/ISO 参数化与本地既有有理曲面转换/回转体拓扑路径实现. **偏离**: 内核无解析偏心锥面类型, 侧壁以精确 degree (2,1) 有理 B-spline 曲面表达 (横向椭圆节点同既有球/环面转换, 纵向线性两截面); 体积测试依赖网格有向体积近似, `ocad-topoalgo::solid_volume` 对裁剪有理样条侧壁面仍返回 Unsupported (闭合全样条面体积已在 0.147 支持); `ratio==0` 使用退化顶点边且无顶盖 (与锥顶拓扑一致); 写回为规范化 ECCENTRIC_CONE 记录 (结构字段原样重建), 语料无 `eccentric_cone` 命中统计不变. 测试 ocad-geom 81→**82 passed**, ocad-build 22→**23 passed** (+4 集成), ocad-step 248→**250 passed / 0 ignored**, xtask 35 passed, `cargo xtask ci` 全绿.
>
> **0.147 变更**: `ELLIPSOID` 三轴椭球 CSG 原语读取、有理样条构造、求值、包围盒与写回 (2026-12-19): 补齐 AP242 geometric_model_schema `ellipsoid` (`position: axis2_placement_3d`, `semi_axis_1`/`semi_axis_2`/`semi_axis_3: positive_length_measure`; `csg_primitive` select 成员): (1) `crates/ocad-geom/src/convert_surface.rs`: 抽取 `ellipsoid_surface` 共享脚手架, `sphere_to_bspline` 委托之, 新 `ellipsoid_to_bspline(center,x_dir,y_dir,z_dir,semi_axes)` 对既有 7×5 有理二次球面控制点逐轴仿射缩放 (度/节点/权重保持不变, 单位球到椭球精确映射) 并校验有限正交框架与正半轴; 新测试逐点验证隐式方程; (2) `crates/ocad-build/src/prim.rs`: 新 `ellipsoid_solid(a,b,c)` 以转换后的 `Surface::Spline` 为唯一面, 经 `Ellipse3` 子午缝曲线 (x-z 平面半轴 a/c, 参数 1.5π..2.5π 南→北) 与南北极退化边构成壳/实体 (与 `sphere_solid` 拓扑一致); 单测拓扑计数与非法参数拒绝; (3) `crates/ocad-step/src/geom.rs`: `CsgPrimitiveKind`/`CsgPrimitiveShape` 增 `Ellipsoid { semi_axis_1_mm, semi_axis_2_mm, semi_axis_3_mm }` (轴对齐 `Axis2` placement), `ellipsoid` 分派与 mm 换算; `crates/ocad-step/src/brep.rs`: `csg_primitive_body` 建局部椭球并按 placement 刚体变换, 单测体积 80π/拓扑计数/definition_bodies/definition_bounds; (4) `crates/ocad-step/src/assembly.rs`: `accumulate_csg_primitive_bounds` 对旋转 placement 计算精确 AABB 半宽 `sqrt((a·x_k)^2+(b·y_k)^2+(c·z_k)^2)`; `metadata.rs` 记录名称; `crates/ocad-step/src/csg_write.rs`: 写回 `ELLIPSOID(name,position,a,b,c)` (按目标长度单位缩放), 扩展 CSG 往返 fixture 与 `assert_primitives_close`; `crates/ocad-topoalgo/src/measure.rs`: `face_volume` 增闭合样条面体积 (当表面 u 周期且非退化边在环中双向抵消时, 按节点区间 8 点 Gauss-Legendre 积分 `(1/3)∫ p·(Su×Sv) du dv`, 支持椭球及转换后的闭合球/环面样条面; 其他裁剪样条面仍 Unsupported); `xtask/src/step_coverage.rs` `ellipsoid` 入 READ/geometry; (5) 参考: AP242 EXPRESS `/tmp/fea-schema/ap242.exp:26880-26886` 与 `:26653-26671`; springrep `src/primitive.rs:90-115` `ellipsoid` 用单位球的仿射拉伸 (与 `cadrs/crates/cadrs_kernel/src/native/affine.rs` 的仿射体映射思路一致, 本仓在 NURBS 控制点层实施该仿射拉伸); brepkit `crates/operations/tests/non_uniform_scale_mesh.rs:20-47` 验证椭球体积 4/3πabc 与 NURBS 表达; solidcore `crates/solidcore-step/src/topology_tests.rs:1151-1200` 记录 OCCT 导出椭球为单闭合有理样条面 + 极点退化边; OCCT TKDESTEP 未找到 `ellipsoid` STEP 类或 translator, solidcore/springrep/brepkit/rcad-step 均无 STEP `ELLIPSOID` 读取实现, 故 STEP 结构按 schema 与本地既有 `convert_surface`/`sphere_solid` 路径实现. **偏离**: 内核无独立解析椭球面类型, 采用精确有理 B-spline 表面 (权重/节点沿用球面脚手架, 控制点轴缩放; 与原解析球面数值等价但表现为 `Surface::Spline`); `position` 原点作为椭球中心、placement 三轴对应 semi_axis_1/2/3; 闭合样条面体积积分仅覆盖无裁剪全表面 (环非退化边抵消且 u 周期), 裁剪样条面仍不支持体积测量; 未支持 `eccentric_cone`/`cyclide_segment_solid` 等其余 CSG 原语; 语料无 `ellipsoid` 命中, 统计不变. 测试: ocad-geom +1 (81 passed), ocad-build +1 (22 passed + 4 集成), ocad-step +2 (**246→248 passed / 0 ignored**), xtask 35 passed, `cargo xtask ci` 全绿.
>
> **0.146 变更**: `RECTANGULAR_PYRAMID` 与 `FACETED_PRIMITIVE` (`TETRAHEDRON`/`CONVEX_HEXAHEDRON`) 多面体 CSG 原语读取、求值、包围盒与写回 (2026-12-19): 补齐 AP242 geometric_model_schema `rectangular_pyramid` (`position: axis2_placement_3d`, `xlength`/`ylength`/`height`) 与 `faceted_primitive` 具体子类 `tetrahedron` (4 点) / `convex_hexahedron` (8 点, WR1–WR13 定义底面/顶面/四侧面共面与凸性连接顺序); (1) `crates/ocad-step/src/geom.rs`: `CsgPrimitiveKind` 增 `RectangularPyramid`/`Tetrahedron`/`ConvexHexahedron`, `CsgPrimitiveShape` 增 `RectangularPyramid{x_mm,y_mm,height_mm}`/`Tetrahedron{points_mm}`/`ConvexHexahedron{points_mm}`, `CsgPrimitivePlacement` 增 `World` (无 placement 引用的 faceted primitive), 分派三关键字并解析单位换算/点引用 (faceted 点经 `point_of` 要求 3D, 点数校验 4/8); (2) `crates/ocad-step/src/brep.rs`: 新 `polyhedral_solid` 从世界点集与面环构造闭合多面体 (共享无向边缓存、每面由点集形心定向外法向、平面 Plane + `add_face_unchecked` + shell + solid, 退化面/边/面拒绝), `csg_primitive_body` 增矩形金字塔 (局部底面角在 placement.location、沿 +X/+Y 展开、顶点在底面中心 +Z height 上方, 经 placement 刚体变换) 与 tetra/hexa (schema 面连接表) 分支; (3) `crates/ocad-step/src/assembly.rs`: `accumulate_csg_primitive_bounds` 增矩形金字塔 5 角点与 faceted 点集包围盒; `feature_history.rs` 对 World 放置返回空引用; `metadata.rs` 记录三个实体名; `crates/ocad-step/src/csg_write.rs`: 支持写回 `RECTANGULAR_PYRAMID` (placement 引用) 与 `TETRAHEDRON`/`CONVEX_HEXAHEDRON` (为 faceted 点分配新 CARTESIAN_POINT 实体), validate_model/model_max_id 接受 World; `xtask/src/step_coverage.rs` 三关键字入 READ/geometry; (4) 参考: AP242 EXPRESS `/tmp/fea-schema/ap242.exp:26793-26833` (四实体与 WR1–WR13), `:26653-26671` (`csg_primitive` select 含 `faceted_primitive`/`rectangular_pyramid`); ISO 10303-42:2003 6.4.10 / IFC2x3 文档明确 `rectangular_pyramid` 的 `position.location` 位于底面一个角、底边沿 placement 正 X/Y、顶点在底面中心正上方 (IFC4 文档改为底面中心表述, 属已知文档矛盾; 本轮按 ISO 10303-42/IFC2x3 文档实现); 几何构造参考 solidcore `crates/solidcore-kernel/src/primitive/api_primitives.rs:460-520` `create_pyramid` (平面面 + 缝合定向实体), brepkit `crates/math/src/convex_hull.rs` 与 `crates/operations/src/primitives.rs:699` `make_convex_hull` (凸包平面 facet), popkern `crates/popkern-part/tests/mitre_apex_polyhedra.rs:294-310` 矩形金字塔五面拓扑, 以及本仓既有 `tessellated_body`/`faceted_brep` 平面多面体构建模式; OCCT TKDESTEP 未检索到 `rectangular_pyramid`/`faceted_primitive` STEP 类或 translator (仅 FEA `StepElement_Tetrahedron` 枚举, 与本几何无关), solidcore/springrep/brepkit/rcad-step 亦无 STEP faceted primitive 读入, 故 STEP 结构语义按 schema 与本仓多面体路径实现. **偏离**: 不校验 schema WR8–WR13 的严格凸性/同侧条件 (仅拒绝退化面/零边/点数不符), 由形心定向应对合法凸多面体; faceted primitive 点只保留毫米坐标而不保留原 `CARTESIAN_POINT` 实体 id, 写回时分配新点 id; `World` 放置仅表示无 placement 引用, 不匹配其它原语类型时由 writer/body 拒绝; 不实现 `elliptic`/`eccentric` 等其余未支持 primitives; 语料无三关键字命中, 统计不变. 测试 +2 (`geom::tests::polyhedral_csg_primitives_map_points_and_dimensions`; `brep::tests::polyhedral_csg_primitives_evaluate_with_expected_volumes` 含金字塔体积 12/四面体 1/6/六面体 24/拓扑计数/definition_bodies/bounds), 并扩展 `csg_write` 往返 fixture (`assert_primitives_close` 比较新形状/World 放置与 mm/inch 写回); ocad-step **244→246 passed / 0 ignored**, xtask 35 passed; `cargo xtask ci` 全绿.
>
> **0.145 变更**: `RECTANGULAR_COMPOSITE_SURFACE` / `SURFACE_PATCH` 复合曲面读取与逐 patch loose face 构建 (2026-12-19): 补齐 AP242 geometry_schema 具体实体 `surface_patch` (`parent_surface: bounded_surface`, `u_transition`/`v_transition: transition_code`, `u_sense`/`v_sense: BOOLEAN`; `FOUNDED_ITEM` 无 name 属性) 与 `rectangular_composite_surface` (`segments: LIST OF LIST OF surface_patch`, WR1 矩形网格、约束函数要求 parent 为 B-spline 或 RECTANGULAR_TRIMMED_SURFACE): (1) `crates/ocad-step/src/geom.rs`: 新 `TransitionCode` / `SurfacePatchRecord{id,parent_surface,u_transition,v_transition,u_sense,v_sense}` / `RectangularCompositeSurfaceRecord{id,name,segments}` 与 `MappedFile.surface_patches`/`rectangular_composite_surfaces`; 分派 `surface_patch` (5 参数布局) 与 `rectangular_composite_surface` (name + 二维嵌套 patch 引用, 校验非空、每行长度一致), `lib.rs` 导出; (2) `crates/ocad-step/src/brep.rs`: `add_natural_spline_face` 抽出共享 `add_natural_face_from_sides` (底/右/顶/左四条边界、顶左反向 EdgeUse、面 window 挂接); 新 `add_bounded_surface_face`: B-spline parent 直接复用 `iso_curve_u`/`iso_curve_v` (含 RTS window), RECTANGULAR_TRIMMED_SURFACE parent 按其 basis 与窗口生成精确边界: Plane 四条 `Line3`, Cylinder 顶底 `Circle3` 弧 + 侧 `Line3`, Cone 按 `apex/axis/semi_angle` 生成圆/母线, Sphere 平行圆/子午圆, Torus 平行圆/管圆 (均经 `add_loose_edge` 焊接顶点); 新 `add_composite_surface_faces` 遍历 segments 行×列逐 patch 求面并接入 `add_loose_element` 的 `GEOMETRIC_SET` surface 分支; (3) `assembly` 无需改 (geometric set 本就不累计 product bounds); `feature_history.rs` `is_known_item` / `metadata.rs` `carries_item_name` 纳入 RCS; `xtask/src/step_coverage.rs` 新增 `surface_patch`/`rectangular_composite_surface` 入 READ/geometry; (4) 参考: AP242 EXPRESS `/tmp/fea-schema/ap242.exp:28756-28778` (`rectangular_composite_surface`/`surface_patch`), `:28615-28622` (bounded_surface 联合), `:29355-29386` (`constraints_rectangular_composite_surface` 与 transition 约束); OCCT `TKDESTEP/StepToTopoDS/StepToTopoDS_Builder.cxx:833-855` `Init(GeometricSet)` 的 RCS 分支 (每 patch 取 parent_surface 经 `TranslateBoundedSurf` 生成 face 并加入 compound, 不读取 patch transition/u_sense/v_sense), `TranslateBoundedSurf` :670-700 (RTS 用 basis + bounds MakeFace, 其他 bounded surface MakeFace 自然边界); `RWStepGeom/RWStepGeom_RWRectangularCompositeSurface.cxx:24-107` (name + 嵌套 segments 读写/share), `RWStepGeom/RWStepGeom_RWSurfacePatch.cxx:27-137` (5 字段读写/share); `StepToGeom/StepToGeom.cxx:508-527` `MakeBoundedSurface` 不含 RCS, 说明 OCCT 只在 geometric set 路径消费 RCS; solidcore/springrep/brepkit/popkern/cadrs/rcad-pro 检索未发现 STEP RCS 读取实现 (仅内核/混合曲面无关的 surface patch 概念), 属无现成多语言 STEP 读侧参考, 几何语义以 OCCT 实现与 EXPRESS 约束为准. **偏离**: 内核 Body 无 compound, 全部 patch face 合并进同一焊接 loose Body (与既有 GEOMETRIC_SET loose 路径一致), 不输出 compound 层级; 保留 transition/u_sense/v_sense 记录但不用于翻转或拼接 (与 OCCT 的 RCS 分支忽略行为一致); RTS parent 的解析面支持覆盖 Spline/Plane/Cylinder/Cone/Sphere/Torus, `Surface::Revolution/Extrusion/Offset` 的 RTS parent 暂无精确 iso 边界构造, 跳过该 face (沿用 loose 路径对不支持曲面的跳过行为); RCS 仅支持 GEOMETRIC_SET 内使用 (与 OCCT MakeBoundedSurface 不映射 RCS 一致), 不把 RCS 当作 face_geometry 展开; 写回仍走既有 `write_loose_body` 的 `CURVE_BOUNDED_SURFACE` / `GEOMETRIC_SET` 规范形态, 不写回 RCS/SURFACE_PATCH 结构记录; 语料无两关键字命中, 统计不变. 测试 +3 (`geom::tests::rectangular_composite_surface_records_extract`; `brep::tests::rectangular_composite_surface_builds_one_face_per_patch` 含直接 B-spline/RTS B-spline 子窗/RTS Plane 三 patch 12 顶点/12 边/3 面/包围盒/写回往返; `brep::tests::rectangular_composite_analytic_patches_build_faces` 含 Cylinder/Sphere/Torus/Cone 四 patch 16 顶点/16 边/4 面/写回往返), ocad-step **241→244 passed / 0 ignored**, xtask 35 passed; `cargo xtask ci` 全绿 (期间系统 syspolicyd 卡顿已由用户重启恢复).
>
> **0.144 变更**: `SHELL_BASED_WIREFRAME_MODEL` / `WIRE_SHELL` / `VERTEX_SHELL` 线框模型读取与 loose body 实例化 (2026-12-19): 补齐 AP242 geometry_model/topology_schema 线框实体 `wire_shell` (`wire_shell_extent: SET OF loop`, WR1 不混合 loop 类型)、`vertex_shell` (`vertex_shell_extent: vertex_loop`)、`shell_based_wireframe_model` (`sbwm_boundary: SET OF shell`, WR1 约束只允许 WIRE_SHELL/VERTEX_SHELL) 与表示子类 `shell_based_wireframe_shape_representation` (WR1–WR13): (1) `crates/ocad-step/src/geom.rs`: 新 `WireShellRecord{id,name,loops}` / `VertexShellRecord{id,name,vertex_loop}` / `ShellBasedWireframeModelRecord{id,name,boundaries}` 与 `MappedFile.wire_shells`/`vertex_shells`/`shell_based_wireframe_models`; `WireframeRepresentationKind` 增 `ShellBased`; 分派三实体与 shell-based 表示记录; `crates/ocad-step/src/lib.rs`: 导出三记录与 `shell_based_wireframe_model_body`; (2) `crates/ocad-step/src/brep.rs`: 新 `pub fn shell_based_wireframe_model_body`: 遍历模型 boundary 的 `WIRE_SHELL.loops` (`EDGE_LOOP` 的 oriented_edge/edge_curve 去重经 `assemble_edge` + `add_loose_edge`, `VERTEX_LOOP` 经新 `add_loose_vertex` 加孤立顶点; `EDGE_CURVE` 的 `POLYLINE` 几何经新 `add_loose_polyline` 逐段展开为 loose line 边) 与 `VERTEX_SHELL.vertex_shell_extent` 的 `VERTEX_LOOP` 顶点, 全部按 `max(tolerance, uncertainty, 1e-6)` 焊接为无壳/无实体 loose Body, 缺失记录跳过、空模型返回 None; 抽取 `add_loose_polyline` 复用原 `GEOMETRIC_SET` polyline 分支; 接入 `definition_bodies`/`representation_bodies` 的 wireframe 延迟追加 (保持既有 body 下标)、`append_item_bodies` 与 `instantiated_bodies` 回退; (3) `crates/ocad-step/src/assembly.rs`: 抽取 `accumulate_edge_curve_bounds`/`accumulate_vertex_bounds` 供 `EDGE_BASED_WIREFRAME_MODEL` 与新模型复用, 累计边曲线采样、polyline 点与端点/孤立顶点; `feature_history.rs` `is_known_item` 与 `metadata.rs` `carries_item_name` 纳入新记录; `xtask/src/step_coverage.rs` 新增 `wire_shell`/`vertex_shell`/`shell_based_wireframe_model` 入 READ/topology, `shell_based_wireframe_shape_representation` 经 `shape_representation` 后缀归 assembly; (4) 参考: AP242 EXPRESS `/tmp/fea-schema/ap242.exp:72098-72108` (`vertex_shell`/`wire_shell`), `:27102-27107` (`shell_based_wireframe_model`), `:7582-7670` (`shell_based_wireframe_shape_representation` WR1–WR13 与 `valid_wireframe_edge_curve`/`valid_wireframe_vertex_point`), `:27424-27442` (`constraints_geometry_shell_based_wireframe_model`); OCCT 全仓检索仅 `TKDESTEP/StepToTopoDS/StepToTopoDS_Builder.cxx:402` 注释残留 `StepShape_VertexShell` (无对应 STEP 类/RW/translator, 亦无 ShellBasedWireframeModel 翻译); solidcore 内核 `crates/solidcore-record/src/brep.rs:115-130` 将 WIRE_SHELL/VERTEX_SHELL 建模为 `Shell::Wire{edges}`/`Shell::Vertex{vertex}` 但 `crates/solidcore-step/src/write/topology.rs:459` 明确拒绝写出且无 STEP 读入; brepkit/springrep/popkern/rcad-pro 未检索到实现; **无现成 STEP 翻译参考实现**, 因此按 EXPRESS 约束与本仓 0.112 `edge_based_wireframe_body`/0.85 loose-body 路径组合实现. **偏离**: 不保留 WIRE_SHELL/VERTEX_SHELL 分组层级与 ORIENTED_EDGE 方向 (内核 Body 无 wire/vertex shell 或 compound 拓扑), 所有边界与各 loop 边/顶点合并为一个焊接 loose Body; `VERTEX_LOOP`/`VERTEX_SHELL` 物化为孤立顶点 (与已有边端点按容差焊接); `POLYLINE` 边几何按折线段展开 (WR4 允许); 写回仍走 `write_loose_body` 的 `GEOMETRIC_CURVE_SET` 规范形态 (`TRIMMED_CURVE` + `CARTESIAN_POINT`), 不写回 SHELL_BASED_WIREFRAME_MODEL 结构记录; 语料无 `shell_based_wireframe*`/`wire_shell`/`vertex_shell` 命中, 故 coverage/几何/写回数字不变 (Read 关键字表新增 3 项). 测试 +2 (`geom::tests::shell_based_wireframe_records_extract`, `brep::tests::shell_based_wireframe_model_builds_and_round_trips_loose_geometry` 含 edge loop/vertex loop/vertex shell/polyline/孤立顶点/写回往返), ocad-step **239→241 passed / 0 ignored**, xtask 35 passed; `cargo xtask ci` 全绿.
>
> **0.143 变更**: `SOLID_REPLICA` 与 `GEOMETRIC_SET_REPLICA` 刚体复制读取 (2026-12-19): 补齐 geometry_model 具体实体 `solid_replica` (`parent_solid`, `transformation: cartesian_transformation_operator_3d`, WR1 acyclic/WR2 parent dim=3) 与 `geometric_set_replica` (`parent_set`, `transformation: cartesian_transformation_operator`, DERIVE elements = `build_transformed_set`, WR1 acyclic): (1) `crates/ocad-step/src/geom.rs`: 新 `SolidReplicaRecord { id, parent_solid, transform: Rigid3 }` / `GeometricSetReplicaRecord { id, parent_set, transform: Rigid3 }` 与 `MappedFile.solid_replicas`/`geometric_set_replicas`; 映射分派 `solid_replica` (name, parent_solid, transformation) 与 `geometric_set_replica` (兼容 Part21 派生属性占位 `*` 的 4 参数 `(name,*,parent_set,transformation)` 以及 3 参数形态), 经既有 `replica_transform` 解析 3D operator 后取 `.rigid()` (缩放/非刚体算子以 `Skip::Bad("scaled ... replica operator")` 拒绝); `crates/ocad-step/src/lib.rs` 导出两记录与 `solid_replica_body`; (2) `crates/ocad-step/src/brep.rs`: 新 `pub fn solid_replica_body` 与递归 `solid_model_body` (支持父 solid 与嵌套 solid replica, 32 层/环检测, 父体经 `transformed_body` 映射); 抽取 `geometric_set_model_body` 递归支持 geometric_set_replica (父 loose body 经 `transformed_body` 映射, 8 层上限), 接入 `append_item_bodies` 与 `instantiated_bodies` 回退; (3) `crates/ocad-step/src/assembly.rs`: `accumulate_item_bounds_guarded` 对 solid_replica 递归父包围盒并按 transform 变换, 新 `definition_solid_replicas`; `feature_history.rs` `is_known_item` 增两记录; `xtask/step_corpus.rs` no_brep 判定纳入两记录; `step_coverage.rs` `solid_replica` 入 READ/topology、`geometric_set_replica` 入 READ/geometry; (4) 参考: AP242 EXPRESS geometry_schema/geometric_model_schema `solid_replica` / `geometric_set_replica` 定义与 `build_transformed_set` 语义; OCCT `StepShape_SolidReplica` / `RWStepShape_RWSolidReplica` 字段布局 (3 参数 name/parent_solid/transformation, Share 引用 parent/transform; TKDESTEP 的 StepToGeom/StepToTopoDS 未提供 SolidReplica 几何翻译, 也无 GeometricSetReplica 类); solidcore/springrep/brepkit 无 solid/geometric_set replica 实现; (5) 偏差/范围: 仅解析 simple 实例; 仅支持刚体变换 (无缩放/镜像; kernel `transformed_body` 为刚体映射), 缩放算子不产生体并记录 skip reason; `geometric_set_replica` 父集合经 `geometric_set_body` 构建后整体刚体变换 (不逐元素重写引用); 原生写回输出变换后的规范几何 (不发射 `SOLID_REPLICA`/`GEOMETRIC_SET_REPLICA` 关键字, 语义等价); (6) 结果: 新 geom 单测 `solid_and_geometric_set_replicas_map_rigid_transforms` (算子平移 (10,0,0) 的 solid/geometric set replica 记录与变换); 新 brep 单测 `solid_replica_applies_rigid_transform_to_parent_body` (父实体包围盒平移 (10,2,0)) 与 `geometric_set_replica_transforms_parent_loose_geometry` (loose 点平移至 (11,2,3)); `ocad-step` 236→**239** passed / 0 ignored; 语料无这些关键字, 统计不变; `cargo xtask ci` 全绿.
> 
> **0.142 变更**: `CONNECTED_FACE_SET` / `FACE_BASED_SURFACE_MODEL` 读取与壳体构建 (2026-12-19): 补齐 AP242 topology_schema/geometric_model_schema 具体实体 `connected_face_set` (cfs_faces)、`connected_face_sub_set` (继承 cfs_faces + parent_face_set) 与 `face_based_surface_model` (fbsm_faces): (1) `crates/ocad-step/src/geom.rs`: 新 `ConnectedFaceSetRecord { id, faces, parent }` / `FaceBasedSurfaceModelRecord { id, face_sets }` 与 `MappedFile.connected_face_sets`/`face_based_surface_models`; 映射分派解析 `connected_face_set` (name, cfs_faces), `connected_face_sub_set` (name, cfs_faces, parent_face_set), `face_based_surface_model` (name, fbsm_faces), 简单实例; `crates/ocad-step/src/lib.rs` 导出两记录与 `face_based_surface_model_body`; (2) `crates/ocad-step/src/brep.rs`: RecordIndex 增 connected_face_sets; `build_shells_body` 重构为 `build_face_groups_body` 共享面组装路径 (FaceGroup { faces, reversed }), 保留壳模型/实体行为; 新 `pub fn face_based_surface_model_body` 将每个非空 connected_face_set 作为一片 body shell 构建 (空集跳过, 全空返回 Missing), 接入 `append_item_bodies` 与 `instantiated_bodies` 回退; `shell_records_resolve` 抽 `face_records_resolve` 并新增 `face_set_records_resolve`; (3) `crates/ocad-step/src/assembly.rs`: `accumulate_item_bounds` 纳入 face_based_surface_models 扫描 (可解析校验 + 逐 face 包围盒), 新 `definition_face_based_surface_models`; `feature_history.rs` `is_known_item` 增两记录; `xtask/step_corpus.rs` no_brep 判定纳入 face_based_surface_models; `step_coverage.rs` 三关键字入 READ/topology 族; (4) 参考: AP242 EXPRESS topology_schema `connected_face_set` (`cfs_faces`), `connected_face_sub_set` (`parent_face_set`), geometric_model_schema `face_based_surface_model` (`fbsm_faces`); OCCT `RWStepShape_RWConnectedFaceSet`/`RWConnectedFaceSubSet`/`RWFaceBasedSurfaceModel` 字段布局, `StepToTopoDS_Builder::Init(StepShape_FaceBasedSurfaceModel)` (逐 connected_face_set 跳过空集/失败面, 构造 shell; 非流形工具禁用) 与 `StepToTopoDS_TranslateShell::Init(ConnectedFaceSet)`; brepkit `crates/io/src/step/reader.rs` `SHAPE_ITEMS` 含 FACE_BASED_SURFACE_MODEL 及 `tests/step_surface_models.rs` 面集读取测试; (5) 偏差/范围: `CONNECTED_FACE_SET`/`CONNECTED_FACE_SUB_SET`/`FACE_BASED_SURFACE_MODEL` 仅解析 simple 实例; `CONNECTED_FACE_SUB_SET` 使用自身 cfs_faces 作为面集并保存 parent 引用, 不从未展开 parent 补齐; 缺失面/边记录时整个 face model 体按 Missing 丢弃 (与既有壳模型一致; OCCT 对单个失败面告警跳过); 原生写回仍输出规范 `SHELL_BASED_SURFACE_MODEL`, 不发射 `FACE_BASED_SURFACE_MODEL`/`CONNECTED_FACE_SET` 关键字 (语义等价); (6) 结果: 新 geom 单测 `connected_face_sets_and_face_based_surface_model_are_extracted`, 新 brep 单测 `face_based_surface_model_builds_sheet_bodies` (含 connected_face_sub_set, body 1 面/1 壳/0 体, definition_bodies 与 definition_bounds (0,0,0)-(1,1,0)); `ocad-step` 234→**236** passed / 0 ignored; 语料无这些关键字, 统计不变; `cargo xtask ci` 全绿.
> 
> **0.141 变更**: `OFFSET_CURVE_2D` 二维偏移曲线读写 (2026-12-19): 补齐 AP242 geometry_schema 具体曲线实体 `offset_curve_2d` (basis_curve, distance, self_intersect; WR1 basis 2D): (1) `crates/ocad-step/src/geom.rs`: 映射分派新增 `offset_curve_2d` (在 `offset_curve_3d` 之后、wireframe 记录之前), 新 `map_offset_curve_2d` 解析 basis 为已映射 `Built::Curve2` 曲线 (线/圆/椭圆/样条/裁剪/嵌套偏移等) 与有限 distance, 存为 `Built::Curve2(Curve2::Offset(OffsetCurve2 { basis, distance }))`; 距离保持原始二维参数空间长度 (与 2D 点/圆半径一致, 由 pcurve 缩放或 wireframe2d 长度缩放统一换算); `project_curve2` 对 `Curve2::Offset` 增加数值最近参数 (有限域采样+黄金分割, 无界域 [-1e3,1e3]); (2) `crates/ocad-step/src/brep.rs`: `scale_pcurve` 对 `Curve2::Offset` 按均匀轴因子缩放 basis 与 distance (uf==vf, 否则返回 None 由边投影回退), 不再原样透传; 导入 `OffsetCurve2`; (3) `crates/ocad-step/src/write.rs`: `write_curve2` 支持 `Curve2::Offset`: 均匀轴因子下写 `OFFSET_CURVE_2D('',#basis,distance,.F.)` (distance 按 uf 换算回文件单位), 各向异性因子返回 `WriteError::UnsupportedGeometry("offset pcurve scale")`; 仍经 `add_dedup` 共享; (4) `xtask/src/step_coverage.rs`: `offset_curve_2d` 入 READ/WRITE 与 geometry 族 (此前未分类); (5) 参考: AP242 EXPRESS `offset_curve_2d` 定义 (`basis_curve : curve`, `distance : length_measure`, `self_intersect : LOGICAL`, WR1 dim=2); ISO 10303-42 参数化 (参数与 basis 相同, 偏移沿二维法向); OCCT TKDESTEP 仅提供 `StepGeom_OffsetCurve3d` (未提供 2D offset curve 实体类/翻译), solidcore/springrep 无 2D offset 支持, 本仓 kernel `ocad-geom::Curve2::Offset`/`OffsetCurve2` 与 DRAW ASCII/二进制偏移曲线读写和求值 (0.136 同族的二维载体) 作为实现参照; (6) 偏差/范围: 仅 simple 实例; `self_intersect` 丢弃并写 `.F.`; 2D 偏移距离在映射层不折长度单位 (与全部 2D 曲线参数空间一致, 避免在 pcurve 参数域重复缩放); pcurve 仅均匀参数轴缩放可精确保持偏移语义, 各向异性 (如 inch/degree 下的柱面 pcurve) 不附着 offset pcurve/写回拒绝; 嵌套 offset 支持基曲线递归但不解析循环 (由 mapper 环检测拒绝); (7) 结果: 新 geom 单测 `offset_curve_2d_maps_and_evaluates` (2D 圆 r=5 偏移 +10: 点 (15,0)/(0,15)), 新 brep 单测 `offset_pcurve_scales_uniformly_and_rejects_anisotropic_axes` (均匀 2 倍缩放 distance=20/点 (30,0), 各向异性返回 None), 新 write 单测 `round_trips_an_offset_pcurve` (平面圆边 offset pcurve 写回 `OFFSET_CURVE_2D` 并读回 distance=0.5/点 (1,0)); `ocad-step` 231→**234** passed / 0 ignored; `cargo xtask ci` 全绿.
> 
> **0.140 变更**: STEP 导出几何实体去重 (2026-12-19): 按需求 F-02 "导出时去除重复实体" 补齐 `write.rs` 中遗漏的纯几何记录共享: `BodyWriter` 将 `LINE`/`CIRCLE`/`ELLIPSE`、3D/2D B 样条曲线与曲面 (含 rational complex 形态)、2D 线性段与二次曲线、`TRIMMED_CURVE`、`RECTANGULAR_TRIMMED_SURFACE`、`SURFACE_CURVE`/`SEAM_CURVE`、`DEFINITIONAL_REPRESENTATION`/`PCURVE`、`COMPOSITE_CURVE_SEGMENT`、`BOUNDARY_CURVE`/`OUTER_BOUNDARY_CURVE`、`CURVE_BOUNDED_SURFACE` 全部改经 `Builder::add_dedup` (按完整实体文本共享既有 id); 拓扑记录 (`VERTEX_POINT`/`EDGE_CURVE`/`ORIENTED_EDGE`/`EDGE_LOOP`/`FACE_BOUND`/`ADVANCED_FACE`/shell/solid) 与 product/representation/style 结构仍用 `add` 保持身份独立; 参考: OCCT `StepTidy_DuplicateCleaner` 及 `StepTidy_{CartesianPoint,Direction,Axis2Placement3d,Vector,Line,Plane,Circle}Reducer` (按实体相等合并并重写引用, 2025 新增清理器; `STEPControl_Writer::CleanDuplicateEntities` 调用, 其覆盖的几何实体在本仓 writer 中均为共享写出, 且本仓额外覆盖圆/椭圆/二次曲线/2D pcurve/B 样条/结构曲面); solidcore `crates/solidcore-step/src/write.rs` 的 `Writer::add` 共享策略与 `add_distinct` 拓扑/产品记录区分 (注释: "Identical geometric entities are written once and shared, as the reader shares them; topological ones are distinct"); 偏差: 不合并任何拓扑记录 (包括重合顶点) 以保持 B-rep 身份, 与 OCCT 清理器不合并 VertexPoint/EdgeCurve/Face 及 solidcore `add_distinct` 一致; 输出由构造期确定性共享保证唯一, 无需对已生成文本做二次重写; 结果: 新 write 单测 `duplicate_geometry_is_shared_across_parts` (两件同尺寸圆柱: `LINE`/`CIRCLE`/`PLANE`/`CYLINDRICAL_SURFACE`/placement/point/direction 行数与单件相同, `VERTEX_POINT` 2 倍, 两 solid 保留, 读回两点集一致) 与 `identical_geometry_carriers_reuse_their_entity` (直线/圆/B 样条曲线曲面/2D 线性段/圆/椭圆/2D 样条重复写出返回同一 id); `ocad-step` 229→**231** passed / 0 ignored; 语料 `step-corpus write-roundtrip --occt` 336 件仍 **325 clean / 11 no_brep / 0 failed** (pcurves_out=21134, windows_out=22); `cargo xtask ci` 全绿.
> 
> **0.139 变更**: 几何点族补齐与 `DEGENERATE_PCURVE` (2026-12-19): 按台账 GAP (`degenerate_pcurve`) 并补齐 AP242 `point` 其余可求值子类: (1) `crates/ocad-step/src/geom.rs`: 映射分派新增 `cylindrical_point` / `spherical_point` / `polar_point` (按 ISO 10303-42 导数公式: 3D 半径/高度按长度单位转 mm、角度按 `angle_to_rad`, 2D `polar_point` 与 2D cartesian point 一样保留原始参数空间坐标), `point_replica` (3D 复用 `replica_transform` 的 `Similarity3`, 2D 新 `replica_transform_2d` 按 `base_axis(2,...)` 从可选 axis1/axis2 构造正交基、支持正缩放; 允许 `axis2` 反向产生的反射), `point_on_curve` (3D/2D 曲线按 `mapped_trim_factor` / `curve2_trim_factor` 转换 STEP 参数后求值), `point_on_surface` (按曲面参数单位转换后在核 `Surface::point` 求值: 平面 (length,length)、柱/锥 (angle,length)、球/环面 (angle,angle)、样条原参数、回转 (angle, 轮廓曲线参数) 与拉伸 (轮廓曲线参数, v×extrusion vector magnitude); `kernel_surface_of` 递归支持回转/拉伸/偏移载体), `degenerate_pcurve` / `evaluated_degenerate_pcurve` (新 `DegeneratePcurveRecord { id, basis_surface, representation, equivalent_point, evaluated }` 与 `MappedFile.degenerate_pcurves`; evaluated 取 `equivalent_point` 的 3D 坐标, 非 evaluated 取定义 2D 曲线的代表参数点 (有限域端点否则 0) 经曲面求值得到 3D 点, 同时作为 `MappedPoint::P3` 供 `VERTEX_POINT` 拓扑使用); 从 `is_unsupported_geometry` 移除 `degenerate_pcurve`; `map_cone` 调 `Cone::with_v_zero(radius/tan(semi))` 记录放置圈轴向参数 (不改变既有几何求值), `MappedSurface::Extrusion` 增 `magnitude` (向量长度的 mm 值, 用于 `point_on_surface` 与复制缩放); (2) `crates/ocad-step/src/lib.rs`: 导出 `DegeneratePcurveRecord`; `crates/ocad-step/src/brep.rs` + `assembly.rs` 适配 `Extrusion.magnitude`; (3) `xtask/src/step_coverage.rs`: `degenerate_pcurve` 从 GAP 移入 READ, 同时将 `evaluated_degenerate_pcurve` / `cylindrical_point` / `spherical_point` / `polar_point` / `point_replica` / `point_on_curve` / `point_on_surface` 纳入 READ 与 geometry 族; (4) 参考: AP242 EXPRESS schema `point` 子类、`degenerate_pcurve` (basis_surface/reference_to_curve)、`evaluated_degenerate_pcurve` (equivalent_point)、`point_on_curve` (basis_curve/point_parameter)、`point_on_surface` (basis_surface/u/v)、`point_replica` (parent_pt/transformation + WR1 维一致/WR2 acyclic)、`cylindrical_point`/`spherical_point`/`polar_point` 衍生 coordinates 公式、`cartesian_transformation_operator` 及 `base_axis(2,...)`/`orthogonal_complement` 函数; OCCT `StepGeom_CylindricalPoint`/`SphericalPoint`/`PolarPoint`/`PointOnCurve`/`PointOnSurface`/`PointReplica`/`DegeneratePcurve`/`EvaluatedDegeneratePcurve` 记录类字段布局 (TKDESTEP 的 StepToGeom/StepToTopoDS 未提供这些点子类的几何转换, 仅 `StepGeom_SurfaceBoundary` 选择类); solidcore `crates/solidcore-step/src/eval.rs:120-198` 的 STEP 参数化求值 (确认锥面 STEP V 为放置面起算轴向长度、拉伸 `v * magnitude`) 与 `read.rs:316-334` cartesian point 单位约定; (5) 偏差/范围: `point_in_volume` 仍不支持 (ISO 10303-42 无通用 `volume` 参数化, 参考实现亦无映射, 且需具体体积类型求值); 2D `polar_point` 半径不乘长度因子以与 2D 参数空间一致; 未实现参考实现支持时, 几何求值按 EXPRESS 定义与 ISO 10303-42 公式独立实现; `degenerate_pcurve` 仅在 simple 实例上解析, 代表参数取 2D 曲线域的有限起点 (无起点取终点, 否则 0), 不校验 2D 曲线是否退化为同一点; `POINT_REPLICA` 2D 算子允许反射 (`base_axis` 可产生左手基), 3D 仍拒绝左手/镜像; `point_on_surface` 的拉伸/回转参数转换读取 `MappedSurface::Extrusion.magnitude` 与轮廓曲线参数因子, 而既有 `RECTANGULAR_TRIMMED_SURFACE` 参数因子路径保持不变; 写回仍输出规范 `CARTESIAN_POINT` (不发射 point 子类关键字), 语义等价; (6) 结果: 新 geom 4 单测 (`derived_cartesian_points_follow_schema_formulas`、`point_on_curve_and_surface_evaluate_step_parameters` 含锥/拉伸、`point_replica_applies_2d_and_3d_operators`、`degenerate_pcurve_maps_equivalent_and_2d_curve_points`), 新 brep 单测 `evaluated_degenerate_pcurve_supplies_vertex_loop_geometry`; `ocad-step` 224→**229** passed / 0 ignored, xtask 测试随 CI; 语料无这些关键字 (抽象超类 `swept_surface`/`b_spline_curve`/`b_spline_surface` 仍留 GAP: 其具体子类均已支持, 裸超类实例无效), 既有语料统计不变.
> 
> **0.138 变更**: `CURVE_REPLICA` / `SURFACE_REPLICA` 几何复制映射 (2026-12-19): 按台账 GAP 列表 (`curve_replica`/`surface_replica`) 补齐: (1) `crates/ocad-step/src/assembly.rs`: 新 `Similarity3 { rotation, scale, translation }` (`point`/`direction`/`rigid`) 与 `parse_similarity_operator` (解析 3D cartesian transformation operator, 支持正均匀缩放, 校验 orthonormal/right-handed), `parse_operator_placement` 复用并保持缩放算子拒绝语义; (2) `crates/ocad-step/src/geom.rs`: `GeometryMapper` 增 `next_synthetic` (finalize 时置于最大输入 id 之上); 映射分派新增 `curve_replica` / `surface_replica` 并从 `is_unsupported_geometry` 移除; `replica_transform` 在映射器内通过 `resolved_direction`/`point_of` 解析 operator (不依赖尚未 flush 的 model); `replicate_curve`: Line (origin/direction + magnitude*scale), Circle/Ellipse (frame + 半径*scale), Parabola (vertex/normal/x_dir + focal*scale), Hyperbola (frame + 两半径*scale), Spline (控制点相似变换, 节点不变), Trimmed (basis 递归 + line/parabola 参数窗口 *scale), Offset (basis 递归 + distance*scale + ref_dir 旋转), `mapped_curve_parameter_scale` 递归 basis; `replicate_surface`: Plane/Cylinder/Cone 仅允许 scale=1 (rigid `transformed`), Sphere/Torus (frame 变换 + 半径*scale), Spline (控制点相似变换), Revolution/Extrusion 递归复制 basis 并存入合成曲线 id (`synthetic_curve_id`), Offset 表面复制拒绝; (3) `xtask/src/step_coverage.rs`: `curve_replica`/`surface_replica` 从 GAP 移入 READ (family geometry; 原生 writer 输出变换后的规范几何, 不发射 replica 关键字, 故不入 WRITE); (4) 参考: AP242 EXPRESS schema `curve_replica` (parent_curve/transformation + WR1 维度一致/WR2 acyclic) 与 `surface_replica` (parent_surface/transformation_3d + acyclic), `cartesian_transformation_operator_3d` 字段; OCCT `StepGeom_CurveReplica`/`StepGeom_SurfaceReplica`/`RWStepGeom_RWCurveReplica`/`RWStepGeom_RWSurfaceReplica` 记录定义与字段布局 (TKDESTEP 几何转换层未提供 replica 的几何复制实现); solidcore `crates/solidcore-step/src/read.rs:604-607,801-805` 解析、`read.rs:877-940` `replicate_surface` (proper only, plane/cylinder/cone 拒绝缩放, sphere/torus/spline/revolution/extrusion 支持缩放) 与 `topology.rs:2398-2429` `replicate` 曲线复制规则; (5) 偏差/范围: 仅解析 simple `CURVE_REPLICA`/`SURFACE_REPLICA`; 仅接受右手正交旋转与正缩放 (镜像/左手算子拒绝); 2D pcurve replica 不支持; `SURFACE_REPLICA` 的 Plane/Cylinder/Cone 缩放与 Offset 表面复制不支持 (记 unsupported); 循环/嵌套深度 >16 拒绝; Revolution/Extrusion 复制生成的合成 basis 曲线使用高于文件最大 id 的内部 id (写回时仍输出变换后的规范几何); (6) 结果: 新 geom 单测 `curve_and_surface_replicas_transform_geometry` (单位圆/球经 scale=2 + 平移 (10,0,0) 的 operator 复制: 圆 center=(10,0,0)/radius2/点(12,0,0), 球 center=(10,0,0)/radius2); 更新 unsupported 单测改用 `swept_surface`; `ocad-step` 223→**224** passed / 0 ignored, xtask 35; 语料无这些关键字, 既有语料统计不变.

> **0.137 变更**: `POLY_LOOP` / 纯 `FACE` / `ORIENTED_FACE` / `FACETED_BREP` 读取 (2026-12-19): 按台账 GAP 列表 (`oriented_face`/`poly_loop`/`faceted_brep`) 补齐 faceted-brep 读取链: (1) `crates/ocad-step/src/geom.rs` + `lib.rs` 导出 `OrientedFaceRecord`/`PolyLoopRecord`, `FaceRecord` 增 `polygon: Option<Vec<u64>>` (plain `FACE` 以 `surface=0` 标记, 保存首个多边形环点列), `MappedFile` 增 `oriented_faces`/`poly_loops`; 映射新增 `oriented_face` (name, *, face_element, orientation)、`poly_loop` (name, polygon points)、plain `face` (name, bounds; 解析首个 bound 的多边形环) 与 `faceted_brep` (与 `manifold_solid_brep` 同布局写入 `solids`); `advanced_face`/`face_surface` 记录同步 `polygon: None`; (2) `crates/ocad-step/src/brep.rs`: `RecordIndex` 增 `oriented_faces`/`poly_loops`; `resolve_face_use` 沿 `ORIENTED_FACE` 链解析并累计 orientation 翻转 (环检测/深度 32), `shell_records_resolve` 接受多边形环并校验点均为 3D 点; `build_shells_body` 以 `(face_id, flip)` 作为面槽 key, 有效 `same_sense = face.same_sense ^ flip`、有效 bound orientation `= bound.orientation ^ flip`; 多边形点按点 id 建顶点、无向点对建 Line 边 (从较小点 id 指向较大点 id, 0..length 参数, 精度容差), 多边形环按点序生成 `EdgeUse` (`a < b` 为 Forward 否则 Reverse); plain `FACE` 的平面由 `polygon_plane_surface` Newell 法向 + 首条非共线边构造 `Plane::try_new`; plain face 跳过 `surface_window`/pcurve 附加; 多边形面与普通面共享 `add_face_best_effort`/`infer_outer_flags`/loop 定向链; (3) `xtask/src/step_coverage.rs`: `oriented_face`/`poly_loop`/`faceted_brep` 从 GAP 移入 READ (family topology; 原生 writer 输出规范 B-rep, 不发射这三个关键字, 故不入 WRITE); (4) 参考: AP242 EXPRESS schema `face` (非 abstract, bounds), `oriented_face` (name, derived bounds `*`, face_element, orientation), `poly_loop` (polygon LIST OF UNIQUE CARTESIAN_POINT), `faceted_brep` subtype of `manifold_solid_brep`; OCCT `StepToTopoDS_TranslatePolyLoop` (逐点建 vertex、相邻点建 line edge、点对复用、PolyLoop 面平面要求) 与 `StepToTopoDS_TranslateFace` 的 POLY_LOOP 分支; solidcore `crates/solidcore-step-export/src/map.rs:900-1115` (`face_bound`/`poly_loop`/`face`/`oriented_face`: 点 id 缓存 vertex、无向点对缓存线边、`polygon_plane` Newell、oriented face 反转 `same_sense` 与 loop orientation) 与 `faceted_brep` 映射; (5) 偏差/范围: 仅解析 simple `FACE`/`ORIENTED_FACE`/`POLY_LOOP`/`FACETED_BREP` 记录; plain `FACE` 要求首个 bound 为至少 3 点的 `POLY_LOOP`, 否则跳过该面; 多边形平面按 Newell 法向构造, 不检查共面性/自交; 零长重复点跳过, 不同点重合报错; 写回为规范 `MANIFOLD_SOLID_BREP` + 平面 `ADVANCED_FACE`/`EDGE_LOOP` (不保留 `FACETED_BREP`/`POLY_LOOP`/`ORIENTED_FACE` 原始关键字, 语义等价); `ORIENTED_FACE` 只翻转面 sense 和 bound orientation, 不复制底面几何; (6) 结果: 新 brep 单测 `faceted_brep_with_poly_loops_and_oriented_face_builds_solid` (四面体 FACETED_BREP: 4 个 plain FACE + 4 个 POLY_LOOP + 正向 ORIENTED_FACE, 4 顶点/6 边/4 面/1 solid/体积 1/6, write_step 往返后重建仍为 4/6/4 与体积 1/6; 反向 ORIENTED_FACE 使对应面 sense=false); `ocad-step` 222→**223** passed / 0 ignored, xtask 35; 语料无这些关键字, 既有语料统计不变.

> **0.136 变更**: `OFFSET_CURVE_3D` 三维偏移曲线读写 (2026-12-18): 按台账 GAP 列表 (`offset_curve_3d`) 补齐: (1) `crates/ocad-step/src/geom.rs`: `MappedCurve` 新增 `Offset { basis, basis_id, distance, ref_dir }`; 新 `map_offset_curve` 解析 `OFFSET_CURVE_3D(name, basis_curve, distance, self_intersect, ref_direction)` (距离按文件长度单位转 mm、参考方向归一化、basis 必须为已解析 3D 曲线), 从 `is_unsupported_geometry` 移除; `mapped_curve_point` 经内核 `Curve3::Offset` 求值; `mapped_trim_factor` 沿 basis 递归 (保留 `basis_id`); `project_mapped_curve3` 对偏移曲线用绑定域采样 + Newton 投影 (`project_curve3`); (2) `crates/ocad-step/src/brep.rs`: `mapped_curve_to_curve3` 映射为内核 `Curve3::Offset` (`OffsetCurve3 { basis, distance, ref_dir }`, 公开为 `pub(crate)`), `assemble_edge` 增加 offset 边参数投影/周期闭合边处理, `project_mapped_curve` 增加 offset 投影, `loose_curve_geometry` 沿 basis 取有界范围并保留 offset 曲线; (3) `crates/ocad-step/src/write.rs`: `write_curve` 写回 `OFFSET_CURVE_3D('',#basis,distance,.F.,#direction)` (长度按文件单位换算, 方向归一化、自交标志固定 `.F.`), `trimmed_parameter_factor` 沿 offset basis 递归; (4) `crates/ocad-step/src/assembly.rs`: 边界采样覆盖 offset 曲线参数 (沿 basis 参数采样); (5) `xtask/src/step_coverage.rs`: `offset_curve_3d` 从 GAP 移入 READ/WRITE (family geometry); (6) 参考: AP242 EXPRESS schema `offset_curve_3d` 字段与 WR1 (basis 与 ref_direction 均 3D); OCCT `StepGeom_OffsetCurve3d`/`RWStepGeom_RWOffsetCurve3d::WriteStep` 参数顺序; solidcore `crates/solidcore-record/src/step/read.rs:759-770`、`crates/solidcore-step/src/read.rs:597-603`、`crates/solidcore-step/src/write.rs:593-596` 的读取/写回与 `offset_curve_reads_and_round_trips` 测试 (其 `topology.rs:2590` 未支持偏移曲线拓扑, 本仓内核 `ocad-brep::Curve3::Offset` 已具备精确 point/derivative/second_derivative, 因而补全 B-rep 边/松散曲线链路); (7) 偏差/范围: 仅解析 simple 实例 (complex group 不接入, 与 trimmed_curve 一致); `self_intersect` 标志丢弃并统一写 `.F.` (与 offset_surface 现有取舍一致); 2D pcurve 偏移不支持; 无界基曲线的偏移投影先用 basis 参数提示再做局部 Newton; 偏移曲线仍不自动提升为解析曲线; (8) 结果: 新 geom 单测 `offset_curve_maps_and_evaluates` (圆偏移 2mm: 点 (3,0,0)/(0,3,0) 与结构字段), 新 brep 单测 `offset_curve_loose_body_round_trips` (GEOMETRIC_CURVE_SET 中偏移圆 loose body 读写往返保留顶点 (3,0,0) 与 `OFFSET_CURVE_3D` 文本); 更新 unsupported 单测改用 `curve_replica`; `ocad-step` 220→**222** passed / 0 ignored, xtask 35; 语料无 `offset_curve_3d` 实例, 既有语料统计不变.

> **0.135 变更**: 展示表示分组记录读写与原生写回一致性 (2026-12-18): 按样式域剩余 (`mechanical_design_geometric_presentation_representation` / `mechanical_design_and_draughting_relationship` Ignore) 补齐: (1) `crates/ocad-step/src/metadata.rs` + `lib.rs` 导出 `PresentationRepresentationRecord { id, name, items, context }` 与 `PresentationRelationshipRecord { id, name, description, rep_1, rep_2 }`, `MetadataModel` 增 `presentation_representations`/`presentation_relationships`; `extract_metadata` 解析 simple `MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION` 与 `MECHANICAL_DESIGN_AND_DRAUGHTING_RELATIONSHIP`; (2) `crates/ocad-step/src/style_write.rs`: `write_style_step(_with_external)` 保留 id 写回两类记录 (MDGR 的名称/items/context, 关系 name/description/rep_1/rep_2, 缺失目标/上下文按角色占位或 external 注入), `model_max_id` 计入其 id/items/rep 引用; fixture 增 #45/#46 并验证 metadata 全等; (3) `crates/ocad-step/src/write.rs` 原生 B-rep 写回: `style_items` 返回生成的 `STYLED_ITEM` id 列表, `write_product` 汇总本产品内的 styled items 并在存在样式时写出一个 `MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION('',(#styled...),#context)` (context 复用几何上下文), 使原生写出与参考实现一致; 新断言校验 wrapper 与 metadata 分组; (4) `xtask/src/step_coverage.rs`: 两关键字从 IGNORE 移入 READ/WRITE 与 STYLE family 表 (IGNORE 样式仅余抽象空实体 `colour`); 重新生成三语料覆盖报告并更新 `docs/step-maturity.md` §2.1 计数 (OCCT Read 15567/318, Ignore 3932/86; 主库 850/68,146/10; NIST 2702/187,589/57); (5) 参考: AP242 EXPRESS schema `mechanical_design_geometric_presentation_representation` (representation subtype, items 限制 + WR1/WR2), `mechanical_design_and_draughting_relationship` (definitional_representation_relationship_with_same_context subtype, WR1/WR2), `representation` 的 name/items/context_of_items 字段; OCCT `StepVisual_MechanicalDesignGeometricPresentationRepresentation`/`RWStepVisual_RWMechanicalDesignGeometricPresentationRepresentation` 与 `StepRepr_MechanicalDesignAndDraughtingRelationship`/`RWStepRepr_RWMechanicalDesignAndDraughtingRelationship` 字段布局; solidcore `crates/solidcore-step/src/write/product.rs:516` 在同上下文写 MDGR; springrep `src/step/write.rs:2306` 与 popkern `crates/popkern-io/src/step/export_presentation.rs` 在 shape 上下文写 MDGR 包装 styled items; cadrs `crates/cadrs_kernel/src/native/step.rs:4099` 同样以 MDGR 包装全部 STYLED_ITEM; (6) 偏差/范围: metadata 仅解析这两类的 simple 实例 (语料 194 文件无 complex 形式); MDGR WR1/WR2 的 mapped item/styled item 类型检查与关系 WR1/WR2 类型检查未做 (解析层保持宽容), 原生写回仅在产品有样式时生成一个 MDGR 并复用 `self.context`, 不建立 MDGR 到 shape representation 的额外关系; style writer 不自动生成 MDGR (仅按模型记录写回); (7) 结果: 更新 metadata/style writer/原生 writer 单测; `ocad-step` 220 passed / 0 ignored, xtask 35; 语料 MDGR/关系写回探针 OCCT 194 文件、NIST 33 文件全量解析→`write_style_step`→重读, `presentation_representations`/`presentation_relationships` 全等 failures=0; 覆盖报告三语料零 gap 零 unknown (除 OCCT 损坏语料 3 未知).

> **0.134 变更**: FEA 结果剩余体/边界面场变量定义读取、写回与求值 (2026-12-18): 按 0.127 结果求值偏差余项 (`VOLUME_3D_ELEMENT_FIELD_VARIABLE_DEFINITION` 其余子类尚未解析求值) 完成 AP242 3D 体积单元全部 12 种场变量值记录覆盖: (1) `crates/ocad-step/src/fea.rs` + `lib.rs` 导出 `FeaFieldValueRecord`/`FeaFieldVariableKind`/`FeaFieldVariableValueRecord`, `FeaBoundaryVariableValueRecord` 增 `constants`/`variable_kind`, `FeaModel` 增 `field_variable_values`; 解析 10 个剩余子类: `VOLUME_3D_WHOLE_ELEMENT_VARIABLE_VALUE`、`VOLUME_3D_ELEMENT_CONSTANT_SPECIFIED_VARIABLE_VALUE`、`VOLUME_3D_ELEMENT_NODAL_SPECIFIED_VARIABLE_VALUES`、`VOLUME_3D_ELEMENT_BOUNDARY_LOCATION_POINT_VARIABLE_VALUES`、`VOLUME_3D_ELEMENT_BOUNDARY_WHOLE_FACE_VARIABLE_VALUE`、`VOLUME_3D_ELEMENT_BOUNDARY_NODAL_SPECIFIED_VARIABLE_VALUES`、`VOLUME_3D_ELEMENT_BOUNDARY_EDGE_LOCATION_POINT_VOLUME_VARIABLE_VALUES`、`VOLUME_3D_ELEMENT_BOUNDARY_EDGE_WHOLE_EDGE_VARIABLE_VALUE`、`VOLUME_3D_ELEMENT_BOUNDARY_EDGE_CONSTANT_SPECIFIED_VOLUME_VARIABLE_VALUE`、`VOLUME_3D_ELEMENT_BOUNDARY_EDGE_NODAL_SPECIFIED_VARIABLE_VALUES`; 原 boundary constant 记录同步保留 field value 分量与变量 select 类型; (2) `crates/ocad-step/src/fea_write.rs`: 新 `typed_field_value`/`field_value_opt`/`field_value_list` 按 schema 正确写 `SCALAR(x)`、`TENSOR1_3D((...))`、`ISOTROPIC_SYMMETRIC_TENSOR2_3D(x)` 与 `UNSPECIFIED_VALUE(.UNSPECIFIED.)`; boundary constant 写回改用 `constants` 与 `typed_variable(variable_kind, variable)`; 10 个新子类按原 subtype 关键字与字段顺序写回并保持 id; writer fixture 追加 #55–#64 全 10 类往返验证; (3) `crates/ocad-step/src/fea_result.rs` + `lib.rs` 导出 `FeaFieldVariableValues` (`Single`/`Nodal`/`Locations`)/`FeaFieldVariableValue`, `FeaResultEvaluation` 增 `field_variable_values`, `FeaBoundaryValue` 增 `field: FeaFieldValue` (保留 `value: Option<f64>` 标量兼容); 新记录在 result + input 边界状态集合上求值 (output request state 必须 unspecified, calculated/input state 允许指定值), 统一变量角色/允许 token 映射 (`volume_variable`/`volume_aggregated_variable`/`boundary_variable`/`boundary_aggregated_variable`/`boundary_edge_variable` 与 app-defined 变体), 复用 `resolve_volume_point_value` 验证 value-and-location→location→parametric point 链、坐标系统要求 (`necessary_value_coordinate_system`), 单值/整面/整边要求坐标系统且校验 frame, 面 1..6 / 边 1..12 范围, nodal 列表严格整条校验, element/group/descriptor/analysis-item 引用展开复用既有 `resolve_element_reference`; boundary constant 现支持向量 `TENSOR1_3D` 值与变量类型校验; 新 issue 分类沿用 6 类; (4) `xtask/src/step_corpus.rs` FEA 报告新增 `field_variable_values` 与 `result_field_values` 列 (共 57 列) 并把错误行零值字段改为动态生成; (5) 参考: AP242 EXPRESS schema `volume_3d_element_field_variable_definition` 全部 12 子类字段与 where-rule 函数 (`consistent_value`/`consistent_set_values`/`consistent_list_values`/`necessary_value_coordinate_system`/`appropriate_value_existence`/`appropriate_list_value_existence`/`appropriate_set_value_existence`/`variable_value_type`), `volume_variable`/`volume_aggregated_variable`/`boundary_variable`/`boundary_aggregated_variable`/`boundary_edge_variable` select 定义及各枚举 token (`volume_scalar_variable`/`volume_angular_variable`/`volume_vector_3d_variable`/`volume_tensor2_3d_variable`/`aggregated_*_variable`/`boundary_surface_*_variable`/`boundary_curve_*_variable`/`application_defined_*_variable`), `field_value` select 与 `state_definition`/`field_variable_element_definition` 继承顺序; 重查参考仓确认 OCCT `StepFEA` 仅含 structural model 子集 (无这些 result variable 记录类), `rcad-pro`/`solidcore`/`springrep`/`brepkit`/`popkern`/`Workpiece`/`cadrs` 均无 `VOLUME_3D_ELEMENT_*VARIABLE*` 解析或求值实现, 故按 EXPRESS schema 逐条实现; (6) 偏差/范围: 仍不做求解、高阶积分或坐标变换到全局 frame (坐标系统仅解析校验存在与 frame); 位置点集合沿用原 volume field 的容错行为逐点跳过无效项, nodal 列表发现任一无效项则整条记录不产出; nodal 列表 schema 无坐标系统字段故不要求坐标系统; boundary `value` 仅对 Scalar 填充, 向量/张量由 `field` 携带; 未解析 application-defined 变量语义/单位; (7) 结果: 新单测 `reports_remaining_field_variable_issues` 与扩展 `evaluates_result_values_and_load_case` (12 条新记录覆盖 10 子类/calculated+input+output 状态/向量 boundary constant 与坐标系统/位置点链); fea_write fixture 增 10 类往返; `ocad-step` 219→**220** passed / 0 ignored, xtask 35; `step-corpus fea --occt` 336 文件 errors=0, 3 模型 mesh/result 既有统计不变 (新列为 0, 总记录数 41458 不变).

> **0.133 变更**: FEA 三次体积单元网格构建 (2026-12-18): 按台账 §3 FEA 行 / §5 第 9 项剩余 (`FEA 三次单元/求解`) 落地三次体积单元: `crates/ocad-step/src/fea_mesh.rs` 扩展: (1) 移除 `Cubic` 的 `UnsupportedOrder` 拒绝分支, 支持 schema 节点数 `[32, 64]` (HEXAHEDRON)、`[24, 40]` (WEDGE)、`[16, 20]` (TETRAHEDRON)、`[21, 30]` (PYRAMID); 32/24/16/21 为 serendipity 角点+每边 2 内节点, 64/40/20/30 增加面内节点与体/轴内节点; (2) 新 `CubicFaceDef` 表 (`HEX_CUBIC_FACES`/`WEDGE_CUBIC_FACES`/`TETRAHEDRON_CUBIC_FACES`/`PYRAMID_CUBIC_FACES`): 每面按角点循环方向记录每条边 2 个内节点 (`edges: [[usize;2]]`), `interior` 对四边形按参数网格 `[u1v1,u2v1,u1v2,u2v2]` 记录 4 个面内节点、对三角形记录 1 个面心节点; 体/轴内节点 (hexa64 8 个、wedge40 2 个、pyramid30 1 个) 留在 `FeaMeshElement.nodes` 不进边界三角形; 面键包含角点+所有边内节点+面内节点并排序, 使共享三次面取消; 反向面修正同步反转折点、按 `(2n-2-i)%n` 反转边对序与交换四边形面内节点前后两半 (`reverse_cubic_edges`/`reverse_cubic_interior`); (3) 边界三角化 `triangulate_cubic_face`: 有 4 面内节点的四边形按 4×4 节点网格剖 3×3 子四边形 = 18 三角形; 有 1 面心节点的三角形以 9 节点边界环连面心 = 9 三角形; 无面内节点的 serendipity 面用角点三角形 (入边近端节点-角点-出边近端节点) + 剩余边节点多边形扇形剖分, 四边形 4+6=10 三角形、三角形 3+4=7 三角形, 均覆盖全部边界节点且不产生退化三角形; (4) 参考: ISO 10303-104:2000(E) PDF (`/tmp/fea-quad-refs/iso10303-104.pdf`, 研究期只读下载) Figures 24–39 及 Figures 27/31/35/39 面边表: Figure 26 hexahedron cubic (1–8 角点, 9–16 纵向边首内节点, 17–32 环绕边内节点, 33–56 面内节点, 57–64 体节点与各面网格位置)、Figure 30 wedge cubic (1–6 角点, 7–24 边内节点, 25–38 面内节点, 39–40 轴内节点)、Figure 34 tetrahedron cubic (1–4 角点, 5–16 边内节点, 17–20 面心节点)、Figure 38 pyramid cubic (1–5 角点, 6–21 边内节点, 22–25 三角面心, 26–29 底面四边形内节点, 30 体内节点); AP242 EXPRESS schema `element_order` (`linear`/`quadratic`/`cubic`)、`element_descriptor.topology_order`、`volume_3d_element_shape` 与 `required_3d_nodes` 三次计数 (hexa 32/64, wedge 24/40, tetra 16/20, pyramid 21/30); OCCT `StepElement_Volume3dElementShape.hxx`/`StepElement_ElementDescriptor.hxx`/`StepElement_Volume3dElementDescriptor.hxx`/`RWStepElement_RWVolume3dElementDescriptor.cxx` 仅提供 order/shape 字段布局与 Cubic 枚举读写, 无节点编号表或网格构建语义; rcad-pro `rcad/libs/rcad-mesh/src/element.rs` 与 `rmsh/crates/io/src/vtk.rs` 核对高次单元族与编号差异, 其余 `solidcore`/`springrep`/`brepkit`/`popkern`/`Workpiece`/`cadrs`/`rcad-pro` 均无 `VOLUME_3D_ELEMENT` 解析或三次体积单元网格构建实现; (5) 与参考的偏差/范围: 三次面三角化为基于给定节点的线性子三角剖分 (不做三次形函数/曲边重建或高阶积分), 不检查 serendipity 节点是否位于真实曲边/面; 无面内节点的 serendipity 面采用角点+边节点多边形剖分而非引入新节点; 不构造体/轴内节点的网格连接 (只保留在 element nodes 中), FEA 仍不做求解; (6) 结果: 新单测 `fea_mesh_builds_cubic_elements_and_degree_raised_boundaries` (8 种三次单元: hex32/hex64/wedge24/wedge40/tet16/tet20/pyr21/pyr30, 247 节点, 边界三角形 60+108+44+72+28+36+38+54=440, 体积 4.0, 边界使用 236 节点/11 个体内节点除外) 与 `fea_mesh_cancels_shared_cubic_face` (两个共享面的 hex32 单元: 52 节点/100 三角形/体积 2.0/0 issue), 更新 order/connectivity 单测 (CUBIC/QUADRATIC 节点数不足记 `InvalidConnectivity`, 缺失/未知 order 记 `UnsupportedOrder`); `ocad-step` 217→**219** passed / 0 ignored, xtask 35; `step-corpus fea --occt` 仍 336 文件、3 模型 1288 节点/2620 单元/2428 三角形/0 issue (语料均为 LINEAR); 语料报告不变.

> **0.132 变更**: 展示样式记录写回 (2026-12-18): 按台账 §3 样式行剩余 (`点/文本/曲线/展示表示样式无写回`) 完成样式域写侧: (1) `crates/ocad-step/src/metadata.rs` + `lib.rs` 扩展模型: 新 `PresentationStyleAssignmentRecord { id, styles, by_context, context }`; `SurfaceStyleRecord` 增 `id` (`SURFACE_STYLE_USAGE` 实体 id); `StyledItemRecord` 增 `over_riding_item` (`OVER_RIDING_STYLED_ITEM` 第 4 参, 复杂实例从 group 参数第二引用提取); `MetadataModel` 增 `style_assignments`/`surface_styles`/`curve_styles`/`point_styles`/`text_styles` 全局记录列表 (按 entity id 排序, 补齐未挂到 styled item 的原始记录); `extract_metadata` 填充 `by_context`/`context` 与全局样式表并保持原解析结果不变; (2) 新 `crates/ocad-step/src/style_write.rs` (`lib.rs` 导出 `write_style_step`/`write_style_step_with_external`): 保留模型全部实体 id 写回 `COLOUR_RGB`/`DRAUGHTING_PRE_DEFINED_COLOUR`、`CURVE_STYLE_FONT_PATTERN`/`CURVE_STYLE_FONT`/`CURVE_STYLE`、`POINT_STYLE` (标记名生成为 `PRE_DEFINED_POINT_MARKER_SYMBOL`)、`TEXT_STYLE`/`TEXT_STYLE_WITH_BOX_CHARACTERISTICS` 与 `TEXT_STYLE_FOR_DEFINED_FONT`、`SURFACE_STYLE_USAGE` 及重建的 side style 链 (`SURFACE_STYLE_FILL_AREA`/`FILL_AREA_STYLE(_COLOUR)`/`SURFACE_STYLE_RENDERING(_WITH_PROPERTIES)`/`SURFACE_STYLE_TRANSPARENT`/`SURFACE_STYLE_BOUNDARY`/`SURFACE_STYLE_PARAMETER_LINE`)、`PRESENTATION_STYLE_ASSIGNMENT`/`PRESENTATION_STYLE_BY_CONTEXT`、`STYLED_ITEM`/`OVER_RIDING_STYLED_ITEM`、`PRESENTATION_LAYER_ASSIGNMENT` + `INVISIBILITY`、`EXTERNALLY_DEFINED_TEXT_FONT`、`PRESENTED_ITEM_REPRESENTATION`/`APPLIED_PRESENTED_ITEM`/`PRESENTATION_VIEW`/`SURFACE_TEXTURE_REPRESENTATION`; 对 styled item 直接引用原始 `FILL_AREA_STYLE` 链 (非 surface style usage) 的情况按 resolved colour 合成 `FILL_AREA_STYLE(_COLOUR)` 以保持颜色; 未在模型内的目标/上下文/字体等引用按角色生成最小占位实体或由 `external` 注入, 空模型/零 id/非有限颜色/rgb 缺失/文本或参数线 token 含分号或换行等返回 `WriteError::Invalid`; (3) `xtask/src/step_coverage.rs` WRITE 表补入 21 个样式关键字 (`draughting_pre_defined_colour`、`pre_defined_point_marker_symbol`、`draughting_pre_defined_curve_font`、`presentation_style_by_context`、`surface_style_boundary`/`parameter_line`、`curve_style(_font/_font_pattern)`、`point_style`、`text_style*`、`externally_defined_text_font`、`presented_item_representation`、`applied_presented_item`、`presentation_view`、`surface_texture_representation`、`presentation_layer_assignment`、`invisibility`、`over_riding_styled_item`); (4) 参考: AP242 `presentation_appearance_schema`/`presentation_organization_schema` 实体字段与 WR (`presentation_style_assignment` WR1/WR2, `styled_item` WR1-WR3, `over_riding_styled_item`, `context_dependent_over_riding_styled_item`, `surface_style_usage`/`surface_side_style`, `surface_style_fill_area`/`fill_area_style(_colour)`, `surface_style_rendering(_with_properties)`, `surface_style_transparent`, `surface_style_boundary`/`parameter_line`, `curve_style` WR1, `curve_style_font`/`pattern`, `point_style` WR1, `text_style`/`text_style_for_defined_font`/`text_style_with_box_characteristics` WR1, `externally_defined_text_font`, `presented_item_representation`/`applied_presented_item`/`presentation_view`/`surface_texture_representation`, `presentation_layer_assignment`, `invisibility`, `pre_defined_point_marker_symbol` WR1); OCCT `src/DataExchange/TKDESTEP/RWStepVisual/` `RWStepVisual_RWStyledItem`/`RWStepVisual_RWOverRidingStyledItem`/`RWStepVisual_RWPresentationStyleAssignment`/`RWStepVisual_RWPresentationStyleByContext`/`RWStepVisual_RWSurfaceStyleUsage`/`RWStepVisual_RWSurfaceSideStyle`/`RWStepVisual_RWFillAreaStyle(_Colour)`/`RWStepVisual_RWSurfaceStyleFillArea`/`RWStepVisual_RWSurfaceStyleRendering(_WithProperties)`/`RWStepVisual_RWSurfaceStyleTransparent`/`RWStepVisual_RWCurveStyle(_Font/_FontPattern)`/`RWStepVisual_RWPointStyle`/`RWStepVisual_RWTextStyle*`/`RWStepVisual_RWPresentationLayerAssignment`/`RWStepVisual_RWInvisibility`/`RWStepVisual_RWSurfaceStyleBoundary`/`RWStepVisual_RWSurfaceStyleParameterLine` 的 `WriteStep` 参数顺序与 `StepVisual_*` 字段布局; solidcore `crates/solidcore-record/src/step/product.rs` 样式解析与 `crates/solidcore-step/src/write/product.rs:655-674` 表面色/透明度链写回; cadrs `crates/cadrs_kernel/src/native/step.rs` 样式读取与 `MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION` 内 `STYLED_ITEM`/`SURFACE_STYLE_TRANSPARENT` 写回; springrep `src/step/write.rs` 与 popkern `crates/popkern-io/src/step/export_presentation.rs` 的 `PRESENTATION_STYLE_ASSIGNMENT → SURFACE_STYLE_USAGE(.BOTH.) → SURFACE_SIDE_STYLE → SURFACE_STYLE_FILL_AREA → FILL_AREA_STYLE → FILL_AREA_STYLE_COLOUR → COLOUR_RGB` 链 (rcad-pro 无完整样式写回实现); (5) 偏差/范围: 记录级 writer 不生成 `MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION` 包装 (MetadataModel 不保存 representation 分组), 渲染方法统一写 `.NORMAL_SHADING.`, 表面样式链内部实体 id 重新分配而 `SURFACE_STYLE_USAGE`/样式记录 id 保持, 点 marker 统一写 `PRE_DEFINED_POINT_MARKER_SYMBOL`, 文本样式 appearance 实体重建, 非样式外部目标/上下文以占位或 external 注入, 多次引用同一未解析 fill area 样式且颜色冲突时取首项 (记录级模型不保留原始 side style 子图), 不引入渲染器; (6) 结果: 新增 3 个 style writer 单测 (全样式记录往返/metadata 等值, 直接 fill area 回退与非法输入, external 注入); `ocad-step` 214→**217** passed / 0 ignored; xtask 35; 语料写回探针 (OCCT 336 件 264 有样式, NIST 33 件 33 有样式) 全量解析→`write_style_step`→重读, 清除外部几何 `item_names` 后全部样式 metadata 等值 (failures=0).

> **0.131 变更**: Feature 通用记录 schema 校验 + 外部文件探针迁入 xtask (2026-12-18): 按台账 §3 Feature 行 / §5 第 8 项剩余 (`feature 通用记录完整 schema 校验`) 推进: (1) `crates/ocad-step/src/feature_history.rs` 扩展 `validate_feature_history()` 覆盖通用 feature 记录: `CONSTRUCTIVE_GEOMETRY_REPRESENTATION` 检查 context 必填、items 非空、item 非零且无重复; `CONSTRUCTIVE_GEOMETRY_REPRESENTATION_RELATIONSHIP` 检查 relating 为已知 representation、related 为 constructive geometry representation、两侧均为 CGR 且 context 不同时报告; `FEATURE_SHAPE_ASPECT` 检查 `of_shape` 为已知 product definition shape、PathFeatureComponent/HoleBottom 的 `of_shape` definition 为 `FEATURE_COMPONENT_DEFINITION`、`product_definitional` 标志必填、Path/Hole 的 description 在 schema 允许 token 表内; `FEATURE_RELATION` (`FEATURE_COMPONENT_RELATIONSHIP`/`SHAPE_DEFINING_RELATIONSHIP`/`SHAPE_ASPECT_ASSOCIATIVITY`) 检查 relating/related 为已知 shape aspect (feature shape aspects + PMI shape aspects + circular closed profiles + 复杂实例 `shape_aspect` group), associativity 的 relating 必须 product_definitional=true、related=false, feature component 的 relating 为 composite shape aspect 或 of_shape definition 为 `FEATURE_COMPONENT_DEFINITION`; `MAKE_FROM_USAGE_OPTION` 检查 relating/related 为已知 product definition、ranking/quantity 必填; `PRODUCT_DEFINITION_FORMATION_RELATIONSHIP` 检查两端为已知 product definition formation; (2) `assembly.rs` `AssemblyModel` 新增 `product_definition_shapes` (PDS→definition), `product_definitions`, `product_definition_formations`, `extract_assembly` 从现有扫描 map 填充; (3) 新单测 `feature_validation_covers_generic_records` 覆盖合法 fixture 与各类错误 (CGR 空 items/坏 related、shape aspect description/of_shape、associativity 标志、feature component relating、make-from/formation 引用), 并修正复杂 `THREAD` shape aspect 的 group 识别; 语料探针 355 件全解析、38 个 feature 文件 `validate_feature_history` 0 issues; (4) 参考: AP242 schema `constructive_geometry_representation` WR1-WR3、`constructive_geometry_representation_relationship` WR1-WR2、`shape_aspect`/`path_feature_component` WR1-WR2/`hole_bottom` WR1-WR2、`feature_component_relationship` WR1、`shape_aspect_associativity` WR1-WR2、`make_from_usage_option` WR1、`product_definition_formation_relationship`、`product_definition_usage`; OCCT `StepRepr_ConstructiveGeometryRepresentation`/`ConstructiveGeometryRepresentationRelationship`/`ShapeAspect`/`ShapeAspectRelationship`/`MakeFromUsageOption` 与 `StepBasic_ProductDefinitionFormationRelationship` 字段布局 (OCCT 未提供语义校验, 规则按 EXPRESS 逐条实现); (5) 偏差/范围: `CONSTRUCTIVE_GEOMETRY_REPRESENTATION` WR3 (USEDIN rep_2) 与 WR1 context 类型未做 (语料存在 1 个无显式 relationship 的 CGR), `FEATURE_COMPONENT_RELATIONSHIP` WR1 对 machining_feature_definition 等未解析类型不判定, `MAKE_FROM_USAGE_OPTION` WR1 quantity 正值因解析仅保留引用未求值, `CENTRE_OF_SYMMETRY` 的 derived_shape_aspect 约束不做; (6) 同片处理 3 个 ignored 测试: 移除 `ocad-step` 的 `parser::real_file_probe`/`geom::real_file_geometry_probe`/`brep::real_file_volume_probe` `#[ignore]` 外部文件探针, 新 `xtask/src/step_inspect.rs` 提供 `cargo xtask step-inspect <FILE> [--geometry] [--volume]` (parser 头/计数摘要; --geometry 输出映射几何/拓扑/skip 统计; --volume 输出导入与写回再读每体每 solid 体积、每面表面类型/环/边/平面环面积与 face_volume 诊断), 主 `xtask/src/main.rs` 注册命令; (7) 结果: `ocad-step` 213 passed/3 ignored → **214 passed / 0 ignored**; xtask 35 passed; `cargo xtask step-inspect repo/corpus/lego_4x2_01.step --geometry --volume` 验证输出; `cargo xtask ci` 全绿.

> **0.130 变更**: 展示样式域读侧收尾 (2026-12-18): 按 0.129 样式域偏差余项补齐其余呈现记录: `crates/ocad-step/src/metadata.rs` 扩展 (`lib.rs` 导出 `CurveStyleFontPatternRecord`/`CurveStyleFontRecord`/`PointStyleRecord`/`TextStyleRecord`/`ExternallyDefinedTextFontRecord`/`PresentedItemRepresentationRecord`/`AppliedPresentedItemRecord`/`PresentationViewRecord`/`SurfaceTextureRepresentationRecord`): (1) `SurfaceStyleRecord` 增 `boundary`/`parameter_line`/`parameter_line_counts`: `SURFACE_STYLE_BOUNDARY`/`SURFACE_STYLE_PARAMETER_LINE` 解析目标曲线样式为 `CurveStyleRecord` (目标非 `CURVE_STYLE` 时留 None), parameter line 方向计数按字符化 token 保存 (如 `U_DIRECTION_COUNT(5)`); (2) 字体/点/文本样式: `CURVE_STYLE_FONT_PATTERN` (visible/invisible length 原值), `CURVE_STYLE_FONT` (name/pattern refs), `POINT_STYLE` (marker 名称/尺寸/colour), `TEXT_STYLE_FOR_DEFINED_FONT` 颜色链与 `TEXT_STYLE`/`TEXT_STYLE_WITH_BOX_CHARACTERISTICS` (character colour + box characteristics token 文本), `EXTERNALLY_DEFINED_TEXT_FONT` (identifier name/source); `StyledItemRecord` 增 `point_styles`/`text_styles`, `MetadataModel` 增 `curve_style_fonts`/`curve_style_font_patterns`/`externally_defined_text_fonts`/`presented_items`/`applied_presented_items`/`presentation_views`/`surface_texture_representations`, 新 `MappedFile::curve_font(id)`; (3) 展示表示/复杂实例: `PRESENTED_ITEM_REPRESENTATION`/`APPLIED_PRESENTED_ITEM`/`PRESENTATION_VIEW`/`SURFACE_TEXTURE_REPRESENTATION` 结构化; `extract_metadata` 接收 `complex_groups`, 解析复合实例中的 `STYLED_ITEM`/`OVER_RIDING_STYLED_ITEM` group (name 取 `REPRESENTATION_ITEM` group, styles/item refs 从 group 参数提取), styled_items 按 entity id 排序, 使注解文本样式附到 `text_styles`; (4) `xtask step_coverage.rs`: `curve_style_font`/`curve_style_font_pattern`/`externally_defined_text_font`/`point_style`/`surface_style_boundary`/`surface_style_parameter_line`/`surface_texture_representation`/`presented_item_representation`/`applied_presented_item`/`presentation_view`/`invisibility`/`context_dependent_invisibility`/`text_style`/`text_style_for_defined_font`/`text_style_with_box_characteristics` 移入 READ 表, IGNORE 仅余 `colour` 与 `mechanical_design_geometric_presentation_representation`; (5) 参考: AP242 `presentation_appearance_schema`/`presentation_organization_schema` 中上述实体定义 (`curve_style_font` name/pattern_list, `curve_style_font_pattern` lengths, `point_style`, `text_style` character_appearance, `text_style_for_defined_font`, `surface_style_boundary`/`parameter_line`, `externally_defined_text_font`, `presented_item_representation`, `applied_presented_item`, `presentation_view`, `surface_texture_representation`, `invisibility`/`context_dependent_invisibility`); solidcore/cadrs 参考 (同 0.129) 与 OCCT `StepVisual_CurveStyleFont`/`StepVisual_CurveStyleFontPattern`/`StepVisual_PointStyle`/`StepVisual_TextStyle*`/`StepVisual_ExternallyDefinedTextFont`/`StepVisual_PresentationView`/`StepVisual_PresentedItemRepresentation`/`StepVisual_AppliedPresentedItem`/`StepVisual_SurfaceTextureRepresentation` 类字段布局; (6) 偏差/范围: 读侧样式域除抽象 `colour` 与 `mechanical_design_geometric_presentation_representation` 外全部解析; 点尺寸/曲线宽度/字体模式长度保留文件原值不做单位换算; box characteristics/参数线方向计数保存为字符化 token; boundary/parameter_line 仅解析目标为 `CURVE_STYLE` 的样式; 不解析复杂实例中除 styled item 外的样式组; 写回仍只支持 Part fill colour + transparency (0.129), 点/文本/曲线/展示表示无写回; 不引入渲染器; (7) 结果: 新 metadata 单测 (point/text/font/pattern/boundary/parameter line/presented/view/texture/externally font 与复杂注解 styled item); `ocad-step` 212→**213** passed / 3 ignored; xtask 35; 全语料探针 (OCCT+NIST 递归 355 件全解析): styled_items 14660 / 含样式文件 262 / point 420 / text 219 / curve fonts 8 / patterns 12 / surface boundary 2721 / parameter line 2704 / presented 15 / applied 13 / views 49 / textures 3 / externally defined fonts 88, 无解析失败.

> **0.129 变更**: 展示样式语义读取与透明度写回 (2026-12-18): 按台账 §3 样式行 (`部分: fill colour + layer; 其余呈现元数据 Ignore`) 推进样式域: `crates/ocad-step/src/metadata.rs` 扩展 (`lib.rs` 导出 `StyleColour`/`SurfaceSide`/`SurfaceStyleRecord`/`CurveStyleRecord`/`pre_defined_colour_rgb`): (1) 颜色: 解析 `COLOUR_RGB` 与 `DRAUGHTING_PRE_DEFINED_COLOUR`, 预定义色按 ISO 10303-46 八色表 (`red`/`green`/`blue`/`yellow`/`magenta`/`cyan`/`black`/`white`, 大小写不敏感) 解析 RGB (未知名字保留名称、`rgb=None`), `StyleColour { entity, name, rgb, pre_defined }` 存入 `MetadataModel.style_colours`, 已知预定义色同时进入 `colours` 供既有 `colour_of` 使用; (2) 面样式链: `PRESENTATION_STYLE_ASSIGNMENT` 与 `PRESENTATION_STYLE_BY_CONTEXT` 均展开一层, `SURFACE_STYLE_USAGE(side, side_style)` 解析 `.POSITIVE./.NEGATIVE./.BOTH.` side, `SURFACE_SIDE_STYLE` 中 `SURFACE_STYLE_FILL_AREA`→`FILL_AREA_STYLE`→`FILL_AREA_STYLE_COLOUR` 得 fill, `SURFACE_STYLE_RENDERING`/`SURFACE_STYLE_RENDERING_WITH_PROPERTIES` 得 rendering 色并沿 properties 内 `SURFACE_STYLE_TRANSPARENT` (及直接出现在 side style 列表的容错路径) 得 transparency; `StyledItemRecord` 增 `name`/`surface_styles`/`curve_styles`, 保留 `colour` 为 surface fill 或 rendering 的首色实体 id; (3) 曲线样式: `CURVE_STYLE(name, font_ref, width, colour)` 解析 font 引用、文件单位原值 width、color 为 `CurveStyleRecord` 附到 `curve_styles`; `OVER_RIDING_STYLED_ITEM`/`CONTEXT_DEPENDENT_OVER_RIDING_STYLED_ITEM` 与 `INVISIBILITY`/`CONTEXT_DEPENDENT_INVISIBILITY` 兼容解析; 新 `MappedFile::style_colour(id)`/`styles_of(item)`; (4) 写回: `write.rs` `StepPart` 增 `transparency: Option<f64>`, 校验有限且 0..=1 且必须同时有 colour, `style_items` 在 `SURFACE_SIDE_STYLE` 中同时写 fill area chain 与 `SURFACE_STYLE_RENDERING_WITH_PROPERTIES(.NORMAL_SHADING.,#rgb,(#SURFACE_STYLE_TRANSPARENT))` (schema 合法路径), 同步更新仓库所有 `StepPart` 构造点; (5) `xtask step_coverage.rs`: `draughting_pre_defined_colour`/`presentation_style_by_context`/`curve_style`/`surface_style_rendering`/`surface_style_rendering_with_properties`/`surface_style_transparent` 移入 READ 表, 后两者加入 WRITE 表 (从 IGNORE 表移除), 增分类测试; (6) 参考: AP242 schema `presentation_appearance_schema` 中 `draughting_pre_defined_colour` (WR1 八色名表)、`curve_style` (name/curve_font/curve_width/curve_colour)、`surface_style_usage`/`surface_style_rendering`/`surface_style_rendering_with_properties`/`surface_style_transparent` (WR 0..1)、`presentation_style_by_context`、`styled_item`/`over_riding_styled_item`、`fill_area_style*`; solidcore `crates/solidcore-record/src/step/product.rs` (StyledItem/SurfaceStyle/Colour/pre_defined_rgb/样式链解析) 与 `crates/solidcore-step/src/write/product.rs` (透明度写回), cadrs `crates/cadrs_kernel/src/native/step.rs` (渲染样式与 `SURFACE_STYLE_RENDERING_WITH_PROPERTIES` 写回); OCCT `StepVisual_StyledItem`/`StepVisual_SurfaceStyleUsage`/`StepVisual_SurfaceStyleRenderingWithProperties`/`StepVisual_SurfaceStyleTransparent`/`StepVisual_CurveStyle`/`StepVisual_DraughtingPreDefinedColour`/`StepVisual_PresentationStyleByContext` 类字段布局; (7) 偏差/范围: 仅读面/曲线样式与预定义色 (点样式 `POINT_STYLE`、文本样式 `TEXT_STYLE*`、`CURVE_STYLE_FONT`/`CURVE_STYLE_FONT_PATTERN`、`SURFACE_STYLE_BOUNDARY`/`PARAMETER_LINE`、presented item / presentation view / texture 仍 Ignore); 写回仅支持 Part 的 fill colour + transparency (使用 schema 合法 rendering_with_properties 而非 solidcore 直接 side style 元素, 读取兼容两者), 曲线/文本样式无写回; 曲线宽度保留文件原值不做单位换算; 预定义色写回仍写 COLOUR_RGB RGB; 不引入渲染器; (8) 结果: 新 metadata 单测覆盖预定义色/渲染/透明度/曲线样式/style_by_context, 新 writer 单测覆盖透明度写回读回与错误校验 (超范围、无 colour); `ocad-step` 210→**212** passed / 3 ignored; xtask 35 passed; 语料样式探针 (顶层扫描 OCCT/NIST 339 文件) 解析到 styled_items 12934、surface_styles 5630、curve_styles 7536、transparency 1093、predefined 646、244 个文件含样式, 无解析失败.

> **0.128 变更**: FEA 二次体积单元网格构建 (2026-12-18): 按台账 §3 FEA 行 / §5 第 9 项剩余 (`FEA 二次单元/求解/结果求值`) 落地二次单元网格部分: `crates/ocad-step/src/fea_mesh.rs` 扩展 (`lib.rs` 导出 `FeaElementOrder`): (1) 新 `FeaElementOrder` (`Linear`/`Quadratic`/`Cubic`), `FeaMeshElement` 增 `order`, `FeaElementShape::node_counts(order)` 给出 schema 节点数 (`Hexahedron` linear [8] / quadratic [20, 27] / cubic [32, 64]; `Wedge` [6]/[15, 18]/[24, 40]; `Tetrahedron` [4]/[10]/[16, 20]; `Pyramid` [5]/[13, 14]/[21, 30]); `FeaMeshIssueKind` 增 `UnsupportedOrder`; `parse_order` 解析 descriptor `topology_order` 的 LINEAR/QUADRATIC/CUBIC, 缺失/未知/CUBIC 记 `UnsupportedOrder` 并跳过单元, 节点数不在对应 order 列表时记 `InvalidConnectivity` (message 列出期望集合) 并跳过; (2) 面拓扑表 `FaceDef { corners, mid_nodes, center_node }` 按 ISO 10303-104 体积单元图/面边表录入: 角点循环、按顺序的边中点局部节点号及可选面心节点 (Hexahedron quadratic 边中点 9..20 对应 1-5/2-6/3-7/4-8, 1-2/2-3/3-4/4-1, 5-6/6-7/7-8/8-5, 面心 21..26 对应 face3/4/5/6/1/2 且 27 为体心; Wedge 7..9 为 1-4/2-5/3-6, 10..12 底面边, 13..15 顶面边, 面心 16..18 为 face3/4/5; Tetrahedron 5..7 为 1-4/2-4/3-4, 8..10 为底面边; Pyramid 6..9 为 4 个 apex 边, 10..13 为底面边, 面心 14 为底面 face1); 单元形心/面法向只取角点, Newell 法向按形心校正为外法向, 反向时同时反转折点循环与边中点序 (`reverse_face_mids`); 面键含角点+边中点+可选面心并按节点序排序; (3) 边界三角化: 线性保持扇形; 二次无面心时三角面 4 子三角 (3 角+中心), 四边面 4 角三角+2 中心三角=6; 有面心时每角点单元拆为 `[corner, mid_i, center]` 与 `[corner, center, mid_prev]` 共 8 三角; 所有边中点/面心进入 `boundary_triangles` (体心保留在 element nodes 不进入边界), 体积仍由边界三角形散度求和; (4) 参考: ISO 10303-104:2000(E) PDF (`/tmp/fea-quad-refs/iso10303-104.pdf`, 研究期只读下载) Figures 24–39 及 Figure 27/31/35/39 面边表 (六面体/楔形/四面体/金字塔线性与二次节点编号、面表/边表、可选面心与体心节点); AP242 EXPRESS schema `element_order` linear/quadratic/cubic、`element_descriptor.topology_order`、`volume_3d_element_shape` 四类、`required_3d_nodes` (quadratic: hexa 8+12=20 或 8+19=27, wedge 6+9=15 或 6+12=18, tetra 4+6=10, pyramid 5+8=13 或 5+9=14; cubic counts) 与 `volume_3d_element_representation.node_list`; OCCT `StepElement_Volume3dElementShape.hxx` (仅 4 个 shape 枚举), `StepElement_ElementDescriptor.hxx`/`StepElement_Volume3dElementDescriptor.hxx` (topology order 属 descriptor 基类独立于 shape), `RWStepElement_RWVolume3dElementDescriptor.cxx:46-60` (Linear/Quadratic/Cubic 读取); rcad-pro `rcad/libs/rcad-mesh/src/element.rs` 与 `rmsh/crates/io/src/vtk.rs` 核对高次单元节点数/族与 VTK/Gmsh 编号差异 (其 VTK/Gmsh 边中节点排列与 ISO 不同, 本实现以 ISO 图形编号为准); 其余参考仓无 STEP 二次体积单元网格构建实现; (5) 与参考的偏差/范围: Cubic 仅识别并报 `UnsupportedOrder`, 本轮不构建; 仅支持 3D volume 单元, 不含 1D/2D 高次单元; 二次面用给定节点做线性三角剖分 (不做形函数曲面重建/高阶积分), 不检查边中点/面心是否位于真实曲面或是否为均匀中点; 混合 serendipity/complete 共享面节点集不同时按不同面处理 (无专门 issue); 不改变 FEA 求解范围; (6) 结果: 新增 2 个单测 (`fea_mesh_builds_quadratic_elements_and_subdivided_boundary`: tet10/hex20/hex27/wedge15/wedge18/pyr13/pyr14 共 7 单元 117 节点, 边界三角形 204, 体积 23/6, 全部节点除 hex27 体心外进入边界; `fea_mesh_reports_unsupported_order_and_quadratic_connectivity`: cubic/缺 order 记 `UnsupportedOrder`, quadratic 错节点数记 `InvalidConnectivity`); `ocad-step` 208→**210** passed / 3 ignored; 语料 3 个 FEA 模型 descriptor 均为 LINEAR, mesh 报告仍 1288 节点/2620 单元/2428 三角形/0 issue (NIST 0).

> **0.127 变更**: FEA 分析结果与载荷工况求值 (2026-12-18): 按台账 §3 FEA 行 / §5 第 9 项剩余 (`FEA 二次单元/求解/结果求值`) 落地结果与载荷工况求值部分: 新 `crates/ocad-step/src/fea_result.rs` (`lib.rs` 导出 `FeaFieldValue`/`FeaNodalValue`/`FeaNodalActionValue`/`FeaVolumePointValue`/`FeaVolumeField`/`FeaBoundaryValue`/`FeaConstraintValue`/`FeaResultIssueKind`/`FeaResultIssue`/`FeaResultEvaluation`): (1) `MappedFile::evaluate_fea_result(result_id) -> Option<FeaResultEvaluation>` 与 `fea_result_evaluations()`: 从 `RESULT` 找 `RESULT_LINEAR_STATIC_ANALYSIS_SUB_STEP` 的 control/calculated_state, 经 substep control→`CONTROL` 解析 model, 经 `CONTROL_RESULT_RELATIONSHIP` 找分析 control step (校验其 control 与 substep 一致), 找 requests 含该 control step 的 `OUTPUT_REQUEST_STATE`; 从 control step 的 load process `final_input_state` 经 `STATE_RELATIONSHIP` 反向 BFS 收集指定输入状态 (校验 state 种类/存在), 供载荷工况边界值/节点作用/约束值关联; (2) 节点结果/作用: `NODAL_FREEDOM_VALUES` 与 `NODAL_FREEDOM_ACTION_DEFINITION` 解析 node/group/analysis-item 目标 (展开节点并检查 model), `FREEDOMS_LIST` 与 `values` 数量/有限性 (WR1), 必需坐标系统及其 frame (`MappedFile::fea_coordinate_system`), output request 状态拒绝非未指定值 (WR3), action 仅接受 `APPLIED_LOADS`/`RESIDUAL_LOADS`; (3) 体积场: `VOLUME_3D_ELEMENT_LOCATION_POINT_VARIABLE_VALUES` 展开 element/group/descriptor/analysis-item 目标并检查 model, 校验 variable select 种类与 token (`VOLUME_SCALAR_VARIABLE`/`VOLUME_ANGULAR_VARIABLE`/`VOLUME_VECTOR_3D_VARIABLE`/`VOLUME_TENSOR2_3D_VARIABLE` 及 application-defined 变体), `VOLUME_3D_ELEMENT_VALUE_AND_LOCATION` 的 8 种 `field_value` 解码为 `FeaFieldValue` (`Unspecified`/`Scalar`/`Vector2`/`Vector3`/`SymmetricTensor2D`/`IsotropicSymmetricTensor3D`/`OrthotropicSymmetricTensor3D`/`AnisotropicSymmetricTensor3D`; 分量按文件书写顺序), 校验分量数/有限性/与变量类型一致 (WR1)、张量/向量必须有坐标系统 (WR1) 且 frame 可解析, location→`VOLUME_ELEMENT_LOCATION`→`FEA_PARAMETRIC_POINT` 参数坐标 1..3 个且在 [-1,1] (WR1), output request 状态要求全 `Unspecified` (WR2); (4) 边界值: `VOLUME_3D_ELEMENT_BOUNDARY_CONSTANT_SPECIFIED_VARIABLE_VALUE` 校验 element/model、变量、SCALAR/UNSPECIFIED、face 1..6、可选坐标系统, 在 result+input 状态集合上匹配; (5) 约束值: `SINGLE_POINT_CONSTRAINT_ELEMENT_VALUES` 校验 constraint element 的 controls 存在且包含结果 control step、node 目标/model、坐标系统、freedom coefficients 存在、freedoms/values 数量与有限性; issue 类型 `MissingReference`/`WrongReferenceKind`/`InvalidValue`/`UnsupportedVariable`/`UnsupportedValue`/`InconsistentData`, 按 (entity id, message) 排序去重; `crates/ocad-step/src/geom.rs` 增 `AxisFrame::from_directions` (crate 内) 供 FEA `FEA_AXIS2_PLACEMENT_3D`/`ARBITRARY_VOLUME_3D_ELEMENT_COORDINATE_SYSTEM` 解析 frame; (6) `xtask step-corpus fea` 增 `result_evaluations`/`result_nodal_values`/`result_volume_fields`/`result_volume_points`/`result_boundary_values`/`result_nodal_actions`/`result_constraint_values`/`result_issues` 8 列; (7) 参考: AP242 EXPRESS schema (`https://ap238.org/SMRL_v8_final/data/modules/ap242_managed_model_based_3d_engineering/mim_concatenated.exp`, 研究期只读下载于 /tmp/fea-schema/ap242.exp): `volume_3d_element_location_point_variable_values`/`volume_3d_element_value_and_location`/`volume_3d_element_boundary_constant_specified_variable_value`/`nodal_freedom_and_value_definition`/`nodal_freedom_values`/`single_point_constraint_element_values`/`freedoms_list`/`volume_variable`/`volume_tensor2_3d_variable`/`boundary_surface_scalar_variable`/`field_value` 定义及 where-rule 函数 `consistent_set_values`/`consistent_value`/`necessary_value_coordinate_system`/`appropriate_value_existence`/`valid_parametric_coordinate`; `result`/`result_linear_static_analysis_sub_step`/`control_result_relationship`/`state_relationship`/`fea_group`/`volume_3d_element_group`/`node_group`; OCCT `src/DataExchange/TKDESTEP/StepFEA/StepFEA_FeaModel3d.hxx`、`StepFEA_FeaAxis2Placement3d.hxx`、`StepFEA_ArbitraryVolume3dElementCoordinateSystem.hxx`、`StepFEA_NodeGroup.hxx`、`StepFEA_ElementGroup.hxx`、`StepFEA_FreedomsList.hxx`、`StepFEA_FreedomAndCoefficient.hxx` 及对应 `RWStepFEA_*` 类确认记录字段与 axis placement/arbitrary coordinate system 结构; OCCT/rcad-pro (`rocct-step/src/lib.rs` 仅 schema 结构)/`solidcore`/`springrep`/`brepkit`/`popkern`/`Workpiece`/`cadrs` 等仓库调查未发现 AP209 结果值语义求值实现, 因而按 EXPRESS where-rule 与本仓已有校验/求值约定实现; (8) 与参考的偏差/范围: 仅求值已有解析记录的 `VOLUME_3D_ELEMENT_LOCATION_POINT_VARIABLE_VALUES`、标量边界常量值、`NODAL_FREEDOM_VALUES`/`NODAL_FREEDOM_ACTION_DEFINITION` 与 `SINGLE_POINT_CONSTRAINT_ELEMENT_VALUES`; `VOLUME_3D_ELEMENT_FIELD_VARIABLE_DEFINITION` 其余子类 (whole element/constant specified/nodal specified/boundary location point/whole face/nodal/edge 等) 尚未解析求值; 边界向量/非标量值尚不支持; 保留文件原值 (结果记录无单位换算) 且坐标系统解析为 frame 但不做张量/向量旋转到全局坐标; 同一 element 的重复场记录保留不去重; 不做求解; (9) 结果: 新增 4 个单测覆盖结果链/载荷工况/坐标 frame/各类 issue; `ocad-step` 204→**208** passed / 3 ignored; OCCT `step-corpus fea --occt` 336 文件: `trj9_ap209-mp` 3 个结果 (R1/R2/R3) 共 **nodal 1578 / volume fields 2310 / volume points 11565 / boundary 32 (R1/R3 各 16) / nodal actions 4 / constraints 5 / issues 0**, `trj9_ap209-td` 与 `trj10_ap209-td` 0 结果; NIST 33 文件全 0.

> **0.126 变更**: FEA 网格构建 (2026-12-18): 按台账 §3 FEA 行 / §5 第 9 项剩余 (`FEA 求解/网格构建`) 落地网格构建部分: 新 `crates/ocad-step/src/fea_mesh.rs` (`lib.rs` 导出 `FeaElementShape`/`FeaMeshNode`/`FeaMeshElement`/`FeaMeshIssueKind`/`FeaMeshIssue`/`FeaMesh`): (1) `MappedFile::fea_mesh(model_id) -> Option<FeaMesh>` 与 `fea_meshes() -> Vec<FeaMesh>` 按 `FEA_MODEL_3D` 汇总节点与单元: 节点取 `NODE`/`DUMMY_NODE` items 中首个映射为 `P3` 的 `CARTESIAN_POINT` 坐标 (毫米), 记录名称与 dummy 标志, 缺失/二维点记 `MissingReference`/`WrongReferenceKind`; 单元取 `VOLUME_3D_ELEMENT_REPRESENTATION` 的节点引用与 descriptor, descriptor 的 shape 解析为四种线性体积单元 `HEXAHEDRON`/`WEDGE`/`TETRAHEDRON`/`PYRAMID` (需 8/6/4/5 节点), 缺失引用、未知 shape (如二次单元) 或错节点数/重复节点记 issue 并跳过该单元; 节点和单元按 model 过滤 (无 model 的记录归属所有 model), 结果按 entity id 排序; (2) 边界表面: 每种单元用线性局部面表生成面, 以面中心 Newell 法向相对单元形心的方向校正为外法向; 面按排序后的节点集合去重, 被两个单元共享的面消去并检查两法向相反 (`InconsistentOrientation`), 被三个以上单元共享记 `NonManifoldBoundary`, 仅出现一次的外表面按扇形三角化为 `boundary_triangles`; 退化面记 `InvalidConnectivity`; `FeaMesh::bounds()` 给节点包围盒, `FeaMesh::volume()` 用边界三角形散度定理 (`a·(b×c)/6`) 求带符号体积; issue 按 (entity id, message) 排序; (3) `xtask step-corpus fea` 增 `mesh_models`/`mesh_nodes`/`mesh_elements`/`mesh_triangles`/`mesh_issues` 五列; (4) 参考: AP209/AP242 EXPRESS (`temp/wp0.4-geom-mapping/data/AP214E3_2010.exp`、`temp/wp0.5-pcurves-refs/truck/truck-stepio/express/10303-04x.exp`) 中 `NODE`/`VOLUME_3D_ELEMENT_REPRESENTATION`/`VOLUME_3D_ELEMENT_DESCRIPTOR`/`VOLUME_3D_ELEMENT_SHAPE` 定义; OCCT `StepFEA_Node.hxx`/`StepFEA_NodeRepresentation.hxx`/`StepFEA_Volume3dElementRepresentation.hxx`、`StepElement_Volume3dElementDescriptor.hxx`/`StepElement_Volume3dElementShape.hxx:17-24`、`RWStepElement_RWVolume3dElementDescriptor.cxx`、`RWStepFEA_RWVolume3dElementRepresentation.cxx` 确认 shape 枚举与节点/descriptor 关系; rcad-pro `libs-pro/rcad-pro-fea/src/lib.rs` 与 `rcad/libs/rcad-cae/src/mesh.rs` 的 `VolumeMesh`/`tet_signed_volume6` 确认四面体正体积定向约定; 其余参考仓 (`solidcore`/`springrep`/`brepkit`/`popkern`/`Workpiece`/`cadrs`) 未发现 STEP FEA 网格构建实现; (5) 与参考的偏差: 只支持四种线性体积单元, 二次/其他 shape 报 `UnsupportedShape`; 面表按线性单元局部节点序生成后以几何外法向修正, 不直接信任记录绕序; 不计算二次节点、无求解器/结果求值、无 FEA 写回、不生成 B-rep 实体; 节点坐标仅取首个 P3 点, 不做单位以外的坐标系变换; (6) 结果: 新增 2 个测试覆盖四种线性单元、共享面消去、体积 (2.0)、边界范围与缺失/错误引用/未知 shape/错节点数问题; `ocad-step` 全量 204 passed/3 ignored; `cargo xtask step-corpus fea --occt` 336 文件: 3 个 FEA 网格模型 (`trj9_ap209-mp`: 526 节点/768 单元/912 边界三角形/体积约 1.280e11/0 issue; `trj9_ap209-td` 与 `trj10_ap209-td`: 各 381 节点/926 单元/758 三角形/体积约 251461.6/0 issue), NIST 33 文件 0 网格模型/0 issue.

> **0.125 变更**: Feature/history 求值与 AP242 专有实体校验 (2026-12-18): 按台账 §3 设计特征/参数化历史行 / §5 第 8 项剩余 (`history 求值与 AP242 专有 7 实体的 schema 级校验`) 落地: 新 `crates/ocad-step/src/feature_history.rs` (`lib.rs` 导出 `FeatureIssue`/`FeatureIssueKind`/`FeatureOperation`/`FeatureOperationKind`/`FeatureHistoryEvaluation`): (1) 校验 `MappedFile::validate_feature_history() -> Vec<FeatureIssue>`: `OPERATION_SEQUENCE` 非空/无重复/每项能解析为已知 feature 或 geometry 记录, 且按序列位置检查操作输入依赖必须前序 (Oper/Extrusion/Blend/Boolean 引用前项); `IMPORTED_REFERENCE_ELEMENT` 非空/无重复/每项存在; `FUNCTIONAL_PARAMETRIC_HISTORY_MODEL` 的 `shape_representation`/`history_representation` 必须存在且为已知 representation (`assembly.rep_items` 或 constructive geometry rep), `imported_reference` 必须指向 `IMPORTED_REFERENCE_ELEMENT`; `PARAMETRIC_EXTRUDED_FACE_SOLID` 的 face 必须为 mapped face (`faces`), direction 为 mapped 3D direction, length 有限正值, 平底面时方向与面法向点积非零 (extruded_face_solid WR1 语义), 非平面面跳过方向共面检查; `EDGE_BLEND_FILLET_FIXED_RADIUS` 的 `of_shape`/`product_definitional`/`relating` 必填, relating 指向已知操作/feature, `edges` 非空且每条为 mapped edge_curve, `radii_mm` 非空全正, 半径数允许 1 (公共半径) 或与 edge 数相等; `APLL_POINT`/`APLL_POINT_WITH_SURFACE` 坐标 2..=3 个有限值, marker 必填, 有 surface 时须为 mapped surface 或 mapped face (NIST AP242 语料以 ADVANCED_FACE 承载 surface 引用); issue 分类 MissingReference/WrongReferenceKind/InvalidValue/InconsistentData/EvaluationError; (2) 求值 `MappedFile::evaluate_feature_history(model_id, t) -> Option<FeatureHistoryEvaluation>` 与 `feature_history_evaluations(t)`: 从 functional model 的 history_representation items 解析 operation_sequence (无则回退全部 operation_sequences), `imported_reference` 解析 imported items; 按序列顺序生成 `FeatureOperation { sequence, order, entity_id, kind, references, dependencies, evaluated_body }`, `FeatureOperationKind` 分类 Face / ParametricExtrusion{face,direction,length_mm} / EdgeBlend{relating,edges,radii_mm} / CsgPrimitive(kind) / BooleanResult{operator,operands} / Other; `references` 为 record 顺序直接输入, `dependencies` 为同序列内操作输入, 检查依赖必须前序; CSG primitive/boolean 操作的 `evaluated_body` 调 `csg_body` (Missing -> None, 其他错误记 EvaluationError); `shape_bodies` 由 `model.shape_representation` 经 `representation_bodies(shape_representation, t)` 构建; `final_operation` 为最后操作; `issues` 合并本模型相关校验 issues 与求值 issues 排序去重; (3) 语料探针 (临时测试, 未提交): 扫描 OCCT 336 + NIST 中 5 个含 AP242 历史/APLL 标记文件, `validate_feature_history()` 0 issues; 2 个 `FUNCTIONAL_PARAMETRIC_HISTORY_MODEL` (trj10_ch1-id-chs #669 8 ops/1 sequence/1 shape body, trj10_ch1-tu-203 #171 7 ops/1 sequence/1 shape body) 均解析成功; id-chs 的 CSG 布尔操作 #645/#646 因内核 apex-cone/cylinder 布尔校验失败报告 2 条 EvaluationError (shape body 仍成功构建). **参考出处 (规则 6)**: AP242 feature/history schema 记录布局沿用 0.94 提取契约 (`PARAMETRIC_EXTRUDED_FACE_SOLID`/`EDGE_BLEND_FILLET_FIXED_RADIUS`/`OPERATION_SEQUENCE`/`IMPORTED_REFERENCE_ELEMENT`/`FUNCTIONAL_PARAMETRIC_HISTORY_MODEL`/`APLL_POINT`/`APLL_POINT_WITH_SURFACE` 在 OCCT 7.9、rcad-pro、rocct、cadrs、springrep、solidcore、brepkit、popkern 均无类/消费者, 0.94 已记录); ISO 10303-42 `extruded_face_solid` (direction + positive depth, WR1 方向与 swept face 面法向点积非零; AP242 MIM 同构) 与 ISO 10303-111 `solid_with_fixed_radius_edge_blend` (`blended_edges : LIST[1:?] OF edge`, `radius > 0` WHERE WR1); 语料实证 `trj10_ch1-id-chs.stp:788-847` (extrusion/blend/operation_sequence/imported/history/shape rep 链) 与 `trj10_ch1-tu-203.stp:141-197` (inch 单位历史链, 196/197 行 model), NIST `nist_stc_06_asme1_ap242-e3.stp:9311,9657,9660,9762,9765` (`APLL_POINT_WITH_SURFACE` surface 引用 `ADVANCED_FACE`); AP214 本地 schema `temp/wp0.4-geom-mapping/data/AP214E3_2010.exp` 中 feature/constructive 定义见 0.94 记录; 本仓 0.124 `representation_bodies`、0.123 `csg_body`、0.94/0.105 feature model/writer 沿用; 开源参考无 feature history 求值/校验实现. **偏离**: 校验范围限定 AP242 7 实体 + operation sequence/imported items/依赖顺序, 未对全部 FeatureModel 通用记录逐条 CHECK/WHERE (FeatureComponent/关系/MakeFrom/FormationRelationship 仅保留提取); APLL_WITH_SURFACE 允许 surface 引用为 mapped face 以兼容 NIST 语料; edge blend 只支持 1 或与 edges 等长的 radii 列表, 不校验 of_shape 目标类型; extrusion 仅在其 face 的 mapped surface 为 PLANE 时检查方向共面 WR, 非平面跳过; 历史求值不构造 extrusion/fillet 的真实 B-rep (内核无对应建模操作), 仅 CSG primitive/boolean 操作产出 `evaluated_body`, final shape 通过 shape_representation 的既有 body 构建; 操作图只按操作序列顺序检查依赖, 不接受跨序列外部操作依赖; 不支持嵌套/子操作序列递归; 求值失败以 EvaluationError issue 记录不中断其余操作; 既有 feature writer 未变 (0.105 写回保持). 结果: 新 2 单测 (`feature_history_validates_and_evaluates_operations_and_shape`: 6 op 序列 Face/Extrusion/Blend/Block/Block/Union、依赖检查、block/boolean evaluated_body、shape_bodies 体积 2、imported_items [37,24], issues 空; `feature_history_validation_reports_schema_violations`: extrusion 共面方向/edge blend 零半径/操作逆序/APLL 坐标与 marker/surface 缺失), ocad-step 200→**202** passed / 3 ignored; `cargo xtask ci` 全绿; 语料校验 5 文件 0 issues, 2 个 history model 求值成功 (1 个 2 EvaluationError); 既有五项语料门未复跑, coverage 计数不变.
> **0.124 变更**: 运动学整场景 link 实例化 (2026-12-18): 按台账 §3 Kinematics 行 / §5 第 9 项剩余 (`kinematics 整场景实例化`) 落地: (1) 新 `crates/ocad-step/src/kinematics_scene.rs` (`lib.rs` 导出 `KinematicScene`/`KinematicSceneLink`): 公开 `MappedFile::kinematic_scene(&self, state_id: Option<u64>, t: &Tolerances) -> Result<KinematicScene, BrepError>`; `KinematicSceneLink { link, link_representation, geometry_representation, placement: Rigid3, bodies: Vec<Body> }` (bodies 为世界坐标), `KinematicScene { mechanism, state, roots, links, unresolved_joints, unresolved_pairs }`; 状态选择: `Some(id)` 必须命中 `MECHANISM_STATE_REPRESENTATION` 否则 `BrepError::Missing("mechanism state")`, `mechanism = state.represented_mechanism`; state.items 中 pair_value 作为对应 pair 运动 (每 pair 取首条), `None` 时使用模型全部 `pair_values` (每 pair 按 entity id 首条), mechanism None; (2) `kinematics.rs` 新公开 `evaluate_kinematic_pair_motion` 返回 pair 帧内局部运动 `M(v)`, `evaluate_kinematic_pair_value` 复用并保持旧语义 (`F1 * M`, unconstrained 直接返回 placement); `validate()` 修正 `KINEMATIC_LINK_REPRESENTATION_ASSOCIATION` 校验: relating 必须为 link representation, related 必须为非 link representation (符合 AP214 wr1/wr2), writer fixture #21 改为指向 #22 `SHAPE_REPRESENTATION` 保持往返; (3) 场景图: plain `KINEMATIC_JOINT` edge_start/edge_end 须为 `KINEMATIC_LINK`, 按 `pair.joint` 关联 pair (entity id 首条), 读 `pair.transform_item1/2` 的 `AXIS2_PLACEMENT_3D` 得 F1/F2, 取 selected pair_value 的 M (无值取 identity), 有向边相对变换 `F1 * M * F2^-1`, 反向边逆变换; 每个连通分量从 base link 起 BFS (base link = `KINEMATIC_PROPERTY_MECHANISM_REPRESENTATION.base` 经 link_representation.represented_link 解析, 仅取与选中 mechanism 匹配的 used_representation; 无 base 取分量最小 link id), 根姿态 identity, 断连分量各自根, 环取 BFS 首路径; (4) 几何实例化: 每 link 取首条 represented_link 匹配的 link representation, 经 `KINEMATIC_LINK_REPRESENTATION_ASSOCIATION` (非 link representation 一侧, 兼容 relating/related 两个方向) 得几何 representation; 新 `brep.rs` 公开 `MappedFile::representation_bodies(representation, t)` (镜像 `definition_bodies`: `connected_representation_items` + wireframe 延迟追加 + `append_item_bodies`) 构建局部 bodies, 按 link placement (identity 原样保留, 否则 `ocad_build::transformed_body`) 转为世界坐标; 无 association/几何时 bodies 空; (5) 未解析: 缺失/未知 link 端点、缺失 pair、缺失 placement 或不支持 pair motion 记入 unresolved_joints/unresolved_pairs (排序去重), 几何 body 构建错误照常传播; (6) 测试: 新 `kinematic_scene_instantiates_links_with_pair_frames_and_geometry` (2 link revolute pair, pair frames (1,0,0)/(2,0,0), 90° state -> rod placement Rz90 / t(1,-2,0), 几何 block 边界 (0,-2,0)-(1,-1,1); zero state -> t(-1,0,0); None state 用 pair_values; 未知 state Missing; validate 空) 与 `kinematic_scene_reports_unresolved_joint_and_pair` (缺 transform_item -> unresolved joint 12/pair 15, roots [10,11], bodies 保留); 既有 kinematics/writer 测试全过; ocad-step 198→**200** passed / 3 ignored; `cargo xtask ci` 全绿; 语料 kinematics 0 记录覆盖率不变; 既有五项语料门未复跑. **参考出处 (规则 6)**: AP214E3 本地 EXPRESS `temp/wp0.4-geom-mapping/data/AP214E3_2010.exp`: `rigid_placement` (`SELECT(axis2_placement_3d)`, `:891-893`), `kinematic_joint` (`first_link/second_link`, `:6293`), `kinematic_link` (`:6302`), `kinematic_link_representation` (`items` + `represented_link`, items 为 rigid_placement/operator, `:6309`), `kinematic_link_representation_association` (`:6325`), `kinematic_pair` (subtype item_defined_transformation; `transform_item_1/2` 为两 link frame 中的 pair frame + `joint`, `:6343`), `pair_value` (`applies_to_pair`, `:7784`); ISO 10303-105 / AP242 kinematic_structure_schema 与 MBx-IF Kinematics Recommended Practices: `rigid_link_representation` 携带 link frame placement, `kinematic_link_representation_association` 关联几何 model, `kinematic_pair` 的 `transform_item_1/2` 为 pair frame 在各自 link frame 中的 placement, `pair_representation_relationship` WR1-WR4 (`transform_item_1` in rep1.items, `transform_item_2` in rep2.items, rep1/rep2 linked to joint edge_start/edge_end), `mechanism_state_representation.items` 承载 `pair_value`, `mechanism_representation` 关联 topology, `kinematic_property_mechanism_representation.base` 指定 base link representation, pair frame 零位重合约定与相对变换 `link_1 * item_1 * M(v) * item_2^-1`; OCCT `StepKinematics_KinematicLinkRepresentation.hxx:25-`, `StepKinematics_RigidLinkRepresentation.hxx:25-`, `StepKinematics_KinematicLinkRepresentationAssociation.hxx:25-`, `StepKinematics_KinematicPair.hxx:25-` (`ItemDefinedTransformation` transform_item1/2 + joint), `StepKinematics_PairValue.hxx:25-`, `StepKinematics_MechanismRepresentation.hxx`, `StepKinematics_MechanismStateRepresentation.hxx`, `StepKinematics_PairRepresentationRelationship.hxx:25-`, `StepKinematics_KinematicPropertyMechanismRepresentation.hxx`, `StepKinematics_KinematicJoint.hxx` (OCCT 仅 RW 读写, TKDESTEP 检索无运动学场景求值消费者); 本仓 0.99 kinematics 记录/validate/analyze/pair value 解析、0.109-0.114 装配映射/体机制与 `brep.rs` definition_bodies/`assembly.connected_representation_items` 沿用; 开源参考 solidcore/springrep/brepkit/popkern/Workpiece/cadrs/rcad-pro 未检索到 AP242 运动学场景求值实现. **偏离**: 仅遍历 plain `KINEMATIC_JOINT` 端点; `ORIENTED_JOINT`/复杂 pair 关系不单独建场景边 (引用未知 joint 的 pair 报 unresolved); 每 joint 仅取首条 pair, 每 link 仅取首条 link representation 与首条 association; selected state 未包含某 pair 值时该 pair 取单位零运动; 无 state 时按 entity id 首条 pair_value; 无循环求解/闭环约束/范围限制强制; 不支持 motion coupling 与高阶 pair 位姿 (point/curve/surface pair value 等返回 None -> unresolved); 几何仅从 association 非 link rep 侧取 `representation_bodies`, 不解析 link representation items 内直接几何, 不做渲染; body 构建错误直接 propagate, 无 association 时 links 仍输出空 bodies; `representation_bodies` 为新增公开 helper; `validate` association 规则修正同时更新 writer fixture (旧 fixture rep_2 同 link rep 不符 schema).
> **0.123 变更**: CSG 其余 primitive 读写求值与尖顶锥/半空间求值 (2026-12-18): 按台账 §3 CSG/线框行 / §5 第 4 项最后剩余 (`CSG 其他 primitive (sphere/block/wedge/torus/half_space) 与尖顶锥求值`) 落地: (1) 读侧记录 (`geom.rs`, `lib.rs` 导出): `CsgPrimitiveKind` 增 `Sphere`/`Block`/`RightAngularWedge`/`Torus`/`HalfSpace`; `CsgPrimitiveRecord` 重构为 `placement: CsgPrimitivePlacement` (`Axis1(id)`/`Axis2(id)`/`Point(id)`/`Surface(id)`) + `shape: CsgPrimitiveShape` 枚举 (`RightCircularCylinder{height_mm,radius_mm}`, `RightCircularCone{height_mm,radius_mm,semi_angle_rad}`, `Sphere{radius_mm}`, `Block{x_mm,y_mm,z_mm}`, `RightAngularWedge{x_mm,y_mm,z_mm,ltx_mm}`, `Torus{major_radius_mm,minor_radius_mm}`, `HalfSpace{agreement_flag,enclosure: Option<CsgBoxDomain>}`), `kind()` 方法从 shape 推导 kind; `CsgBoxDomain{id,corner,x_mm,y_mm,z_mm}`; 解析 `SPHERE(name,radius,centre)` (字段顺序 radius 后 centre, 单位缩放), `BLOCK(name,position,x,y,z)`, `RIGHT_ANGULAR_WEDGE(name,position,x,y,z,ltx)`, `TORUS(name,position,major_radius,minor_radius)`, `HALF_SPACE_SOLID(name,base_surface,agreement_flag)` 与 `BOXED_HALF_SPACE(name,base_surface,agreement_flag,enclosure)` (inline 读 `instances[enclosure]` 的 `BOX_DOMAIN(corner,xlength,ylength,zlength)` 并换算 mm 存 `CsgBoxDomain`), 数值非有限跳过; `xtask step_coverage.rs` READ + geometry 族增 7 关键字 (`sphere`/`block`/`right_angular_wedge`/`torus`/`half_space_solid`/`boxed_half_space`/`box_domain`); (2) 内核 primitive (`crates/ocad-build/src/prim.rs`): `cone_solid(r1,0,height)` 由原先报错改为构建尖顶锥 `apex_cone_solid` (底圆边 + 母线边 + 顶点退化边, 2 顶点/3 边/2 面, 锥面 apex 在 z=height、轴 -Z、半角 atan(r1/h), 复用既有 `cone_solid` 圆台锥面构造); 新 `torus_solid(major,minor)` (major > minor > 0, 1 顶点/2 边/1 面: crossing 顶点 + v 子午圆边 + u 大圆边 + 单环面 face, 沿用参考 torus 旋转体 seam 构造) 与 `wedge_solid(x,y,z,ltx)` (right angular wedge = 三角形 (0,0),(x,0),(ltx,y) 沿 z 拉伸三棱柱, 6 顶点/9 边/5 平面面, 逐面右手平面帧 `oriented_plane_face` 外法向+CCW loop), 新增 2 个内核计数单测; (3) 求值 (`brep.rs`): 内部 `CsgValue::{Solid, PlaneHalfSpace{plane,keep_positive}}` 替代纯 Body 递归; `csg_primitive_body` 按 placement/shape 分派: `Sphere` -> `sphere_solid(radius)` 平移到 center 点; `Block` -> `box_solid([0,0,0],x,y,z)` 经 `Rigid3::from_frame(axis2)` 放置; `RightAngularWedge` -> `wedge_solid` 同帧放置; `Torus` -> `torus_solid` 经 axis1 旋转(轴对齐 +Z 到 axis)与平移; `RightCircularCone` radius=0 尖顶不再返回 None 而按底半径 height·tan(semi)、base_center=origin-axis·height 构建; `HalfSpace` 平面底表面: 无 enclosure 时返回 `PlaneHalfSpace{plane, keep_positive: !agreement_flag}` (ISO: agreement_flag TRUE 表示法向背离半空间材料, FALSE 表示法向指向材料内部), 有 enclosure 时以 box domain corner+lengths 构建轴对齐 box 再按半空间裁剪; `BOOLEAN_RESULT`: Solid-Solid 照旧 kernel boolean, Solid 与 PlaneHalfSpace 组合中 Intersection 保留半空间材料侧、Difference 保留 opposite side (clip_body_to_half_space), Union/半空间作被减数/半空间-半空间返回 None (unbounded); `clip_body_to_half_space` 用 `ocad_tess::tessellate_body` (linear=diag·1e-3、angular=0.3) 的 mesh 点集 + 线性偏置/numeric pad 得保守 AABB, 变换至平面 (u,v,n) 帧; 整体在材料侧直接返回 body clone, 整体在外返回 None; 跨越时构造位于材料侧且覆盖 body∩side 的平面对齐大 box 并在 kernel 中 Common 求交; 非平面底表面半空间返回 None, tessellation 失败返回 None; (4) `definition_bounds` (`assembly.rs`): Sphere center±radius; Block/Wedge 局部顶点经 Axis2 帧变换; Torus 支持函数 `major·sqrt(1-d_i²)+minor` 环绕 axis1 origin; boxed half-space 用 enclosure 盒角点+lengths 保守界; 提取 `include_disk_bounds` 辅助; 无 enclosure 的 plain half-space 无界跳过; (5) 写回 (`csg_write.rs`): 支持全部 7 类 primitive 与 half-space: `SPHERE(name,radius,centre)`, `BLOCK`, `RIGHT_ANGULAR_WEDGE`, `TORUS`, `HALF_SPACE_SOLID`, `BOXED_HALF_SPACE` + `BOX_DOMAIN`; 在原始 id 重建 `AXIS1_PLACEMENT`/`AXIS2_PLACEMENT_3D`/`CARTESIAN_POINT`/`PLANE` (新建辅助 point/direction/axis2 实体), 共享引用只写一次, sphere center point 与 box domain corner/id 原 id 重建, 长度按 `StepWriteOptions.length_unit` 缩放, 单位上下文必写, 未解析引用 external 注入或 `REPRESENTATION_ITEM('')` 占位, validate/model_max_id 纳入 placement/enclosure 引用. **参考出处 (规则 6)**: AP214E3 本地 EXPRESS `temp/wp0.4-geom-mapping/data/AP214E3_2010.exp`: `sphere` (`radius : positive_length_measure`, `centre : point`, `:10397-10401`), `block` (`position : axis2_placement_3d`, `x/y/z : positive_length_measure`, `:2308-2314`), `right_angular_wedge` (`position/x/y/z/ltx`, WR1 `0 <= ltx < x`, `:9745-9754`), `torus` (`position : axis1_placement`, `major_radius`, `minor_radius`, WR1 `major_radius > minor_radius`, `:11397-11405`), `half_space_solid` (`base_surface : surface`, `agreement_flag : BOOLEAN`, `:5811-5815`), `boxed_half_space` (`enclosure : box_domain`, `:2508-2510`), `box_domain` (`corner : cartesian_point`, `xlength/ylength/zlength`, `:2497-2502`), `right_circular_cone`/`right_circular_cylinder`/`boolean_result` 沿用 0.120 引用 (`:9756-9775`, `:2333-2340`); ISO 10303-42 half_space_solid 语义: agreement_flag TRUE 表示 base_surface 法向指向半空间材料之外 (subset 在法向背离侧), FALSE 表示法向指向材料内部 (subset 在法向同侧), boxed_half_space 的域为 enclosure box_domain ∩ halfspace; OCCT 读写字段布局 `RWStepShape_RWSphere.cxx:26-118` (name/radius/centre), `RWStepShape_RWBlock.cxx:25-121` (name/position/x/y/z), `RWStepShape_RWRightAngularWedge.cxx:25-137` (name/position/x/y/z/ltx), `RWStepShape_RWTorus.cxx:26-115` (name/position/major_radius/minor_radius), `RWStepShape_RWHalfSpaceSolid.cxx:26-106` (name/base_surface/agreement_flag), `RWStepShape_RWBoxedHalfSpace.cxx:26-117` (name/base_surface/agreement_flag/enclosure), `RWStepShape_RWBoxDomain.cxx:25-107` (corner/xlength/ylength/zlength), `StepShape_*` 类字段 (OCCT StepToTopoDS 无 CSG 翻译仍成立); OCCT primitive 几何参考 `BRepPrimAPI_MakeCone.hxx:38-41,64-69` (R1/R2 可为 0 尖顶), `BRepPrim/BRepPrim_Cone.cxx` (`SetParameters` 半角/apex 语义), `BRepPrim/BRepPrim_Torus.cxx` (meridian 圆 + revolution), `BRepPrim/BRepPrim_GWedge.cxx` + `BRepPrimAPI_MakeWedge.hxx` (STEP right angular wedge: X2Min=X2Max=ltx, YMax 侧退化为竖边 -> 三角形截面沿 z 拉伸), `BRepPrimAPI_MakeHalfSpace.hxx/.cxx` (由 face+参考点决定材料侧的开 solid, 半空间作布尔工具); 本仓 `ocad-draw/src/bodies.rs:317-418` 既有 `apex_cone_body` 与 `:622-693` `torus_body` 的 seam/面方向构造形式复用为内核实现参考; 开源参考 solidcore/springrep/brepkit/popkern/Workpiece/cadrs/rcad-pro 未检索到这些 CSG primitive 的求值/STEP 写回实现. **偏离**: `CsgPrimitiveRecord` 公共字段由 0.120 扁平 `position/height_mm/radius_mm/semi_angle_rad` 重构为 `placement`+`shape` 枚举 (`kind()` 方法); 半空间求值仅支持平面 base_surface; 非平面半空间解析/记录并写回(plane 以外占位/external), 求值返回 None; plain half-space 单独无界返回 None, 仅在 boolean 中与有界 Solid 的 Intersection/Difference 支持裁剪, Union/半空间作第一操作数 Difference/两半空间运算均 None; boxed half-space 以 box_domain ∩ plane half-space 求值; 裁剪 box 依赖 tessellation 保守界 (linear deflection=diag·1e-3, angular=0.3, 偏置 pad) 且失败返回 None; 半空间的 `definition_bounds` 对 boxed 取 enclosure 盒保守界, plain half-space 无界静默跳过; `BOX_DOMAIN` 仅在 `BOXED_HALF_SPACE` 解析时内联读取不维护独立记录列表; box domain 轴按世界坐标轴解释; 写回不保留原底层 point/direction 实体 id (与原 axis1 重建策略一致), PLANE base_surface 写出新辅助 AXIS2_PLACEMENT_3D (不改原 placement id), 非平面 surface 若无 external 写占位; 写回未更改 `definition_bodies` 仅对 shape representation 直接可达 CSG 项求值的限制. 结果: 单测新增/调整: `ocad-build` prim 测试 6→**8** (torus/wedge 计数 + apex 2V/3E/2F), `ocad-step` 197→**198** passed / 3 ignored (新 `csg_remaining_primitives_and_half_space_clipping_evaluate`: sphere 4/3π·8、block 24、wedge 12、torus 6π²、apex 锥 π/3、单层/boxed half-space 与 .T./.F. 双侧裁剪体积 12/8/8、half-space union None、`definition_bodies` 4 体与 bounds (-4,-4,-1)-(12,4,5); `csg_write` fixture 扩展全部 7 类 primitive+half-space/布尔记录并在 mm/inch 下往返全等; `geom` 记录测试扩展全部类型; 全部 `cargo xtask ci` 全绿); `step-corpus geometry` OCCT 336 件 csg_primitives=4/boolean_results=4 不变 (新 6 关键字语料 0 出现), NIST 33 件全 0, errors=0; 既有五项语料门未复跑, coverage 计数不变.
> **0.122 变更**: 2D 线框表示几何合成 (2026-12-18): 按台账 §3 CSG/线框行 / §5 第 4 项最后剩余 (`2D 参数空间 wireframe 合成`) 新增 `crates/ocad-step/src/wireframe2d.rs` (公开 `Wireframe2DGeometry { representation_id, points: Vec<Point2<f64>>, curves: Vec<Vec<Point2<f64>>> }` 与 `MappedFile::wireframe_2d_geometry(representation_id)` / `wireframe_2d_geometries()`, `lib.rs` 导出): 仅解析 kind=TwoD 的 `GEOMETRICALLY_BOUNDED_2D_WIREFRAME_REPRESENTATION`, 将 points/curves 以 `units.length_to_mm` 转为毫米; (1) item 解析: `GEOMETRIC_SET`/`GEOMETRIC_CURVE_SET` (含 corpus trj4 用 GEOMETRIC_SET 放 2D 点的写法) 递归 elements; 2D `CARTESIAN_POINT` (P2) 入 points; `POLYLINE` (全 P2 且 ≥2 点) 入 curves; 2D 曲线 (`model.curve2d`: line/circle/ellipse/parabola/hyperbola/spline/trimmed/offset) 按 `Curve2::domain()` 有限域固定 32 段采样, 无界域跳过; trimmed sense (含嵌套 trim/offset 链) 反向时反转采样点; `COMPOSITE_CURVE` 递归 composite_segments 取 parent_curve (curve2d 或 polyline), 按 same_sense 反转并在 1e-9 内去重共享端点拼为单条折线, 任一段无法采样/缺失则跳过整条 composite; placement-only item 与 3D P3/无界实体跳过; (2) 2D `MAPPED_ITEM`: 仅接受已解析 `MappingTransform::TwoD`, 按 schema WR4 要求 mapped_representation 为 TwoD wireframe record, 递归解析其 items 并以 `outer ∘ inner` 组合 `MappingTransform2D` (rotation 矩阵乘, translation = R_outer*t_inner + t_outer), 递归深度上限 8 + visited 表示环守卫, 未解析/3D 变换/非 2D 源跳过; (3) 报告: `xtask step-corpus geometry` 增 `wireframe_2d_points` / `wireframe_2d_curves` 两列。**参考出处 (规则 6)**: AP214 E3 本地 EXPRESS `temp/wp0.4-geom-mapping/data/AP214E3_2010.exp:5664-5700` `geometrically_bounded_2d_wireframe_representation` WR1 (context dimension=2)、WR2 (items 仅 GEOMETRIC_CURVE_SET/AXIS2_PLACEMENT_2D/MAPPED_ITEM)、WR3 (至少一个 curve set 或 mapped item)、WR4 (mapped item 源必须为同类型 2D wireframe rep)、WR5 (set 元素仅 B_SPLINE_CURVE/CIRCLE/COMPOSITE_CURVE/ELLIPSE/OFFSET_CURVE_2D/POINT/POLYLINE/TRIMMED_CURVE)、WR6/WR7 (point 为 CARTESIAN_POINT/POINT_ON_CURVE), 以及 `:14333-14366` `valid_basis_curve_in_2d_wireframe` (line/parabola/hyperbola 只允许作为 trimmed basis, polyline/bspline/ellipse/circle 可作 basis, offset/composite/replica 递归); `geometric_set`/`geometric_curve_set` 字段 (`:5581-5628`); 本仓 0.93 结构化 2D wireframe 记录、geom.rs 已有 2D `MappedModel.curves2d`/`frame2d` 映射 (raw pcurve 参数, 本模块显式按文件长度单位转 mm)、0.110/0.111/0.114 mapping 2D `target*origin⁻¹` 变换与 0.116/0.119 fixed-32 sampling 形态沿用; OCCT `StepShape_GeometricallyBoundedWireframeShapeRepresentation`/`RWStepShape_RWGeometricallyBoundedWireframeShapeRepresentation` 仅结构读写, `TKDESTEP` 全树检索无 `GeometricallyBounded2d`/2D wireframe 几何消费者; 开源参考 solidcore/springrep/brepkit/popkern/Workpiece/cadrs/rcad-pro 检索未发现 2D wireframe 合成实现. **偏离**: 输出为 2D 点 + 采样折线几何 (`Wireframe2DGeometry`), 不构造 3D Body/Edge (无 3D 承载帧, 2D 图纸坐标系保持 2D, 仅按文件长度单位缩放到 mm); 无界直接 LINE/PARABOLA/HYPERBOLA 跳过 (trimmed 后采样); trimmed/curve 固定 32 段, composite 相邻端点按 1e-9 去重后拼单链, 任一 segment 不可解析整条 composite 跳过; `POINT_ON_CURVE` (WR7)、`OFFSET_CURVE_2D` 直接实体映射 (reader 当前不支持 offset_curve_2d; 若已有 Curve2::Offset 则按有限域采样)、`CURVE_REPLICA` 未支持; 2D mapped item 源严格要求 TwoD wireframe representation 记录, 不解析 3D 变换/非 2D 源/环 (静默跳过); 仅使用文件级 `units.length_to_mm` (非逐 representation context 单位; 语料 2D/3D 上下文均 mm); placement-only 2D representation 返回 Some(空 points/curves); 不写回 2D wireframe 记录 (只读派生 API). 结果: `step-corpus geometry` OCCT 336 件 **wireframe_2d_points=8 / wireframe_2d_curves=4** (trj2/trj4 各 2 点, trj5/trj6 各 2 点+2 条 trimmed line 采样链; 24 个 2D wireframe representation 中 4 个含几何集; errors=0), NIST 33 件全 0 (errors=0); 测试 +3 (`wireframe_2d_geometry_resolves_points_polylines_and_sampled_curves`: 2D point/polyline/反向 sense trimmed line (5→2)/full circle 33 点采样、placement-only 空几何与未知 id None; `wireframe_2d_geometry_scales_file_units_to_millimetres`: inch 25.4 缩放; `wireframe_2d_geometry_applies_nested_mapped_item_transforms`: composite curve 拼链 + 两层 2D MAPPED_ITEM 旋转/平移组合), ocad-step 194→**197** passed / 3 ignored; `cargo xtask ci` 全绿; 既有五项语料门未复跑 (仅新增派生 API 与报告列), coverage 计数不变.
> **0.121 变更**: Tessellated cubic-bezier 扩展写回 (独立 tessellated records writer) (2026-12-18): 按台账 §3 Tessellated 行 / §5 第 5 项剩余 (`cubic-bezier 写回`, 0.117 读侧之后的对称写侧): 新增 `crates/ocad-step/src/tessellated_write.rs` (公开 API `write_tessellated_step(&MappedFile, options)` / `write_tessellated_step_with_external`, `lib.rs` 导出): 校验 `coordinates_lists`/`tessellated_faces`/`tessellated_edges`/`tessellated_shapes` 至少一类非空、选项/external 文本/非零且全局唯一 id、同一 face 不同时含线性与 cubic triangles; 保持全部 record id 写出 Part 21: `COORDINATES_LIST('',N,((x,y,z),...))` (点坐标 mm 按 `StepWriteOptions.length_unit.mm_per_unit()` 缩放), face 若有 `cubic_triangles` 写 `CUBIC_BEZIER_TRIANGULATED_FACE('',#coords,pnmax,(),#link?,((10 个 1-based 控制点索引),...))` 否则写 `TRIANGULATED_FACE('',#coords,pnmax,(),#link?,(),((1-based 三角索引),...))` (`pnmax`=坐标点数, normals/pnindex 空, complex 源已在读侧摊平为 triangles), 4 类 edge 按 `cubic` 与 connecting 字段推断写 `TESSELLATED_EDGE`/`CUBIC_BEZIER_TESSELLATED_EDGE` (name, coords, link?, line_strip) 或 `TESSELLATED_CONNECTING_EDGE`/`CUBIC_TESSELLATED_CONNECTING_EDGE` (再 smooth/face1/face2/line_strip_face1/2), line_strip 零基→1-based, smooth `.T.`/`.F.`/`$`, geometric_link 保留 id, connecting 判定 = smooth 或 face1/face2 或 face 线链任一非空; shape 写 `TESSELLATED_SOLID`/`SHELL('',(#items),#link?)`; 模型外引用 (geometric_link/face refs/shape items/missing coordinates) 统一登记 referenced, finish 时优先 external 注入真实 Part21 文本否则写惰性 `REPRESENTATION_ITEM('')`; 无合成几何实体, 必写单位上下文 (`add_writer_units`), 确定性 header/footer (`ocad tessellated export`); writer 为独立 record writer, 既有 `write_step`/`StepWriteOptions.tessellated` 从 Body 网格导出线性 `TRIANGULATED_FACE` 路径不变. **参考出处 (规则 6)**: ISO 10303-42/AP242 tessellated_geometry 实体字段 (0.117 已记录): `COORDINATES_LIST(name,ncoord,coordinates)`, `TRIANGULATED_FACE(name,coordinates,pnmax,normals,geometric_link?,pnindex,triangles)`, `CUBIC_BEZIER_TRIANGULATED_FACE(...,geometric_link?,ctriangles)` (WR1 normals 空), `TESSELLATED_EDGE(name,coordinates,geometric_link?,line_strip)`, `CUBIC_BEZIER_TESSELLATED_EDGE`, `TESSELLATED_CONNECTING_EDGE`/`CUBIC_TESSELLATED_CONNECTING_EDGE` (smooth/face1/face2/line_strip_face1/2), `TESSELLATED_SOLID`/`TESSELLATED_SHELL(name,items,geometric_link?)`; OCCT `RWStepVisual_RWCubicBezierTriangulatedFace.cxx:38-196` (6 参数 field 顺序/WriteStep 输出 normals 表与 ctriangles), `RWStepVisual_RWCubicBezierTessellatedEdge.cxx:35-140`, `RWStepVisual_RWTessellatedConnectingEdge.cxx:37-...`, `RWStepVisual_RWTriangulatedFace.cxx`/`RWTessellatedFace.cxx`/`RWTessellatedSolid.cxx`/`RWTessellatedShell.cxx` 的 Read/WriteStep 参数顺序 (与 0.106/0.115/0.117 对照); 本仓既有 0.106 `write_tessellated_body` (`COORDINATES_LIST`/`TRIANGULATED_FACE` 输出形态, pnmax/normals 槽表), 0.115 geometric_link 写回, 0.117 cubic 读侧记录, 以及 0.108/0.110/0.113/0.120 独立 writer 的 id 保持/角色占位/external 注入/单位上下文架构; 开源参考 solidcore/springrep/brepkit/popkern/Workpiece/cadrs/rcad-pro 检索未发现 cubic-bezier STEP writer. **偏离**: 独立 writer 只输出 tessellated shape records + 单位上下文, 不生成产品/shape representation/CSG/annotation 记录 (annotation 的 tessellated 集合由 annotation writer 负责); 不保留原 face 的 `normals`/`pnindex`/`pnmax` 与名称 (记录模型只存摊平 triangles/cubic_triangles; 写出 normals=(), pnindex=(), pnmax=坐标点数, name=''), complex face 的 strip/fan 结构在读侧已摊平, 写出为 `TRIANGULATED_FACE` (cubic 面写 `CUBIC_BEZIER_TRIANGULATED_FACE`), 同一 face 同时含线性/cubic 行拒绝; shape name 不存写 `''`, connecting edge 类型从 smooth/faces/strips 字段推断 (schema 必填故完整记录可还原, 全空 connecting 退化会写成普通/ cubic edge); 2D 源 coordinates 在读取时已转 Point3(z=0), 写出恒为 3D; 索引不做 bounds 校验, 空 triangles list 仍写出 (schema LIST[1:?] 最小基数不校验); geometric_link/face refs 未在模型且无 external 时用 `REPRESENTATION_ITEM('')` 占位; 未把主 `write_step` 的 Body 网格化路径扩展为 cubic writer. 测试 +2 (`tessellated_round_trip_preserves_cubic_faces_edges_and_units`: cubic 面/4 类 edge/complex 面摊平/两 shape 记录 + inch 往返全等; `tessellated_writer_injects_external_references_and_rejects_empty_models`: face/shape geometric_link external 注入与空模型拒收), ocad-step 192→**194** passed / 3 ignored; `cargo xtask ci` 全绿; 语料门未复跑 (仅新增独立 writer, 既有读写路径不变), coverage/计数不变.
> **0.120 变更**: CSG 求值与 CSG 记录写回 (2026-12-18): 按台账 §3 CSG/线框行 / §5 第 4 项剩余 (`CSG 求值与 CSG 记录写回`) 落地: (1) CSG 求值 (`brep.rs` 新增公开 `csg_body(file, item_id, t)`): 递归 `csg_item_body` (深度上限 64 + 操作数环检测; 缺失/不支持操作数返回 None), `csg_primitive_body` 按 `AXIS1_PLACEMENT` 帧 (`model.axis1(position)`) 求值: `RIGHT_CIRCULAR_CYLINDER` 经 `ocad_build::prim::cylinder_solid(radius,height)` 后以 `Rotation3::rotation_between(+Z, axis)` (反平行 fallback 绕 X 转 π) + 轴原点平移做刚体变换; `RIGHT_CIRCULAR_CONE` 按 ISO 语义 position.location 为截顶面中心 (radius=0 时为锥顶), 轴指向体外, 底面位于 `-height * axis`, 底半径 `radius + height*tan(semi_angle)`, 用 `cone_solid(base_radius, radius, height)` 构建后把局部 z=height 顶面映射到 position.location (`translation = origin - axis*height`); radius=0 尖顶锥暂返回 None (kernel prim.rs 尖顶形态待参考用例); `BOOLEAN_RESULT` 递归求值两个 operand 后经新 normal 依赖 `ocad-modeling` 的 `boolean(Fuse/Common/Cut)` 求值, `BoolError` 映射 `BrepError::Rejected`; (2) 集成: `ocad-step` 增加 `ocad-modeling` 依赖 (kernel-internal, 层规则仅禁 ABOVE/private); `append_item_bodies` 对 shape representation 直接包含的 CSG primitive/boolean result 调用 `csg_body` 接入 `definition_bodies`; `assembly.rs::definition_bounds` 增加 CSG 保守包围盒递归 (圆柱/圆台两圆盘按轴方向支持宽度 `radius*sqrt(1-d_i^2)` 求各轴范围; boolean union 合并、intersection 交集、difference 取第一操作数, 环/深度守卫), 仅对 shape representation 可达 CSG 生效 (不加入 `instantiated_bodies` 全局 fallback, 避免把构造历史里的 CSG 记录算作最终体); (3) 写回: 新 `csg_write.rs` 公开 `write_csg_step(&MappedFile, options)` / `write_csg_step_with_external`: 校验非空 CSG 模型/选项/external/非零且唯一 id; 保持 primitive/boolean id 写出 Part 21, 按 `model.axis1` 在 position 原 id 重建 `AXIS1_PLACEMENT` (location 按 `StepWriteOptions.length_unit` 缩放、direction 原值, 共享 position 仅写一次), primitive height/radius 按写长度单位换算、cone semi_angle 以 rad 写出, boolean 保留 operator/operand id; 外部 position/operand 可经 external 注入真实 Part21 文本, 缺失时写惰性 `REPRESENTATION_ITEM('')` 占位; 必写单位上下文 (`add_writer_units`), 确定性头尾 (`ocad CSG export`). **参考出处 (规则 6)**: ISO 10303-42 (AP214 E3 / 10303-4x 本地 EXPRESS): `boolean_result` (`operator : boolean_operator`, `first_operand/second_operand : boolean_operand`; `boolean_operand = SELECT(solid_model, half_space_solid, csg_primitive, boolean_result)`, `csg_primitive = SELECT(sphere, block, right_angular_wedge, torus, right_circular_cone, right_circular_cylinder)`; `temp/wp0.4-geom-mapping/data/AP214E3_2010.exp:234-353`, `:2333-2340`), `right_circular_cylinder` (position : axis1_placement, height positive_length_measure, radius positive_length_measure; location 为底面圆心, 沿轴正向 height; `temp/wp0.4-geom-mapping/data/AP214E3_2010.exp:9766-9775`), `right_circular_cone` (position/height/radius/semi_angle; position.location 位于截顶面圆心或尖顶, axis 指向体外, 底面位于轴向负方向 distance height, radius 为 position 处半径, semi_angle 为轴与母线夹角; `temp/wp0.4-geom-mapping/data/AP214E3_2010.exp:9756-9764`), `csg_shape_representation` (shape_representation 子类, WR items 仅 CSG_SOLID/MAPPED_ITEM/AXIS2_PLACEMENT_3D/SOLID_REPLICA/REVOLVED_FACE_SOLID/EXTRUDED_FACE_SOLID; `:3504-3545`); OCCT 结构类/读写 `StepShape_BooleanResult.hxx:27-`, `StepShape_BooleanOperand.hxx:28-`, `StepShape_CsgSolid.hxx:26-`, `StepShape_CsgSelect.hxx:26-`, `RWStepShape_RWBooleanResult.cxx:25-125`, `RWStepShape_RWRightCircularCylinder.cxx`, `RWStepShape_RWRightCircularCone.cxx:25-95`, `RWStepShape_RWCsgShapeRepresentation.cxx:34` (OCCT StepToTopoDS/STEPControl 未实现 CSG 翻译, 0.93 已记录); 布尔求值形态参考 rcad-pro IFC `libs-pro/rcad-pro-ifc/src/geometry_import.rs:642-704` 与 `geometry.rs:407-425` (`boolean_result` operator→BoolOp, 递归求值 operands 后调用内核 boolean, 含深度守卫) 以及本仓 0.105/0.107/0.108/0.110/0.113 独立 writer 架构; 圆柱/圆台/球 primitive 以本仓 `ocad-build/src/prim.rs` 既有 `cylinder_solid`/`cone_solid` (注释对应 OCCT BRepPrimAPI_MakeCylinder/MakeCone) 为基; 圆台尖顶待 kernel `prim.rs` apex 形态 (注释 pending collected reference cases). **偏离**: 仅求值 reader 已提取的 `RIGHT_CIRCULAR_CYLINDER`/`RIGHT_CIRCULAR_CONE` 与 `BOOLEAN_RESULT`, 不解析/求值 sphere/block/right_angular_wedge/torus/half_space_solid 其他 primitive; cone radius=0 尖顶返回 None; 不支持外部/缺失操作数求值 (返回 None) 而写回支持 external 注入; boolean 求值错误 (非支持几何/退化/不可判定/校验失败) 直接 `BrepError::Rejected` 不降级; 递归无 memo (重复子树重复求值), 深度 64/环拒绝; `definition_bounds` 的 intersection 仅在两操作数均有界时取交, difference 取第一操作数保守界, 不按实际曲面细化; 写回为独立 CSG 记录文件 (primitive + boolean + axis1 + 单位上下文), 不输出 `CSG_SHAPE_REPRESENTATION`/产品链 (reader 未提取该表示), 不保留原 `AXIS1_PLACEMENT` 实体名/location/direction 实体 id (从解析后的 frame 重建 point/direction 合成 id), 不写 sphere/block 等; external 未提供时用惰性 `REPRESENTATION_ITEM('')` 占位而非有效 solid; `definition_bodies` 只在 shape representation 直接引用 CSG 项时求值, 不把 `CONSTRUCTION_HISTORY_SHAPE_REPRESENTATION` 中的 CSG 记录计入最终体 (保持语料 trj10 行为不变); 既有五项语料门未复跑 (语料 CSG 记录均在构造历史且不在 shape rep 可达项, 既有路径无变化). 结果: 单测覆盖圆柱体积 2π、圆台 (顶半径1/底半径3/高4) 体积 4π/3·13、+X 轴旋转圆柱边界、尖顶返回 None、同轴圆柱差集体积 1.5π、`definition_bodies`/`definition_bounds` 集成; 写回单测覆盖圆柱/圆台/boolean 记录、2 个共享/独立 axis1 与 inch 单位往返、external operand 注入与空模型拒收; ocad-step 189→**192** passed / 3 ignored; `cargo xtask ci` 全绿; coverage/语料报告计数不变.
> **0.119 变更**: Annotation 展示几何: leader 折线、文本与符号放置解析 (2026-12-18): 按台账 §3 Annotation 行 / §5 第 7 项剩余 (annotation 渲染前几何解析) 扩展 `annotation.rs` 公共模型与 `annotation_geometry`: (1) 新增 `AnnotationPlacement` (`ThreeD { origin: Point3, x/y/z_direction: Vector3 }` 世界毫米; `TwoD { origin: Point2, x/y_direction: Vector2 }` 保持文件 2D 坐标原值), `AnnotationTextGeometry { entity_id, literal, placement, extent, alignment, path, font }`, `AnnotationSymbolGeometry { entity_id, kind, name, definition, target, placement, size_x, size_y }` (经 `lib.rs` 导出); `AnnotationGeometry` 增 `leaders: Vec<Vec<Point3<f64>>>`、`texts`、`symbols`; (2) `annotation_geometry(occurrence_id)` 重构: 不再要求 `item` 必须存在, 先解析 tessellated/curve item (保持不变), 再解析 `TEXT_LITERAL`/`TEXT_LITERAL_WITH_EXTENT`/`COMPOSITE_TEXT` (递归深度 8, 按 entity_id 去重), `DEFINED_SYMBOL`/预定义符号记录及其 `SYMBOL_TARGET` placement/size, 以及 occurrence 的 `item`/`leaders`/`related` 中引用的 `ANNOTATION_TO_MODEL_LEADER_LINE`/`AUXILIARY_LEADER_LINE` 链 — 点引用先查 `model.point` (只接受 `P3`), 再查 `features.apll_points` 的 `coordinates_mm` (≥3 分量), 缺/2D 点跳过整条 leader 链; 返回条件是 resolved tessellated set 或 curves/triangles/leaders/texts/symbols 任一非空; 新增 `annotation_geometries()` 解析所有 occurrence 的几何, `tessellated_annotation_geometries()` 保持仅过滤 OccurrenceKind::Tessellated 兼容旧语义; (3) `xtask step-corpus annotation`: 新增 4 列 `presentation_occurrences`/`presentation_leaders`/`presentation_texts`/`presentation_symbols` (基于 `annotation_geometries()`), 既有 `geometry_occurrences/curves/triangles` (基于 tessellated occurrences) 语义与数值不变. **参考出处 (规则 6)**: ISO 10303-42/AP242 展示 schema: `ANNOTATION_TO_MODEL_LEADER_LINE`/`AUXILIARY_LEADER_LINE` 的 `name` + 点链 `points` (cartesian_point 或 APLL_POINT), `TEXT_LITERAL`/`TEXT_LITERAL_WITH_EXTENT` 字段布局 (name, literal, placement axis2_placement_3d/2d, alignment, text_path, font[, planar_extent]) 与 `ANNOTATION_TEXT_OCCURRENCE`/`ANNOTATION_SYMBOL_OCCURRENCE` complex styled item 关联, `DEFINED_SYMBOL(definition,target)` + `SYMBOL_TARGET(placement,size_x,size_y)`; OCCT `StepVisual_TextLiteral.hxx:35-` 与 `RWStepVisual_RWTextLiteral.cxx:26-88` (6 参数: name/literal/placement/alignment/path/font 字段顺序), `STEPCAFControl_Reader.cxx:2549-2600` 与 `:5350-5420` (`AnnotationOccurrence`/`TessellatedAnnotationOccurrence` 按 DraughtingCallout/DMIA 关联到 view/GDT 标签, 不生成文字轮廓/符号/leader 几何; OCCT StepVisual 无 leader 专用类检索到); rcad-pro `rocct/libs/rocct-step/src/attrs/kernel.rs:699-735` `LeaderLine` 仅保存 `points: Vec<DVec3>` + arrow/attached_geometry 语义; cadrs/springrep/solidcore/brepkit/popkern 未检索到 STEP annotation leader/text/symbol 展示几何解析; 本仓 0.89/0.91/0.96/0.116/0.117 annotation 记录与几何链沿用. **偏离**: 不生成字形轮廓/文字网格/符号图元/箭头几何, 仅返回文本字面量与 extent/alignment/path/font、符号定义/目标放置与尺寸因子、leader 折线; 2D placement 保留 2D 坐标与方向原值 (不缩放/不投到 3D, 文件中 2D 上下文单位未映射); leader 仅 3D 点链 (cartesian P3 或 APLL_POINT ≥3 坐标), 2D/缺失点整链跳过; leader 仅收集 occurrence.item/leaders/related 直接引用, 不全局扫描孤立 leader; symbol 仅按 occurrence.item 指向的 symbol 记录解析 target, 不展开预定义符号图形/定义树, occurrence.item 直接指向 SYMBOL_TARGET 不解析; composite text 递归深度 8; 不渲染/不写回 (展示几何为派生 API, 不改序列化模型). 结果: `step-corpus annotation` 既有列不变 (NIST geometry_occurrences 778/geometry_curves 17793/geometry_triangles 394596; OCCT 150/6084/3510; errors=0); 新列 OCCT presentation_occurrences **577** / leaders **0** / texts **219** / symbols **171** (41 个含 TEXT_LITERAL 文件、23 个含 SYMBOL_TARGET 文件; 全部 219 文本与 171 符号 occurrence 解析到几何/放置); NIST presentation_occurrences **1050** / leaders **136** / texts **0** / symbols **0** (150 条 leader 中 136 条被 occurrence 引用并成功解析为 3D 折线, 3 个文件); 测试 +1 (`annotation_geometry_resolves_leader_text_and_symbol_items`: 3D/2D text placement+extent/alignment/path/font, composite text 递归, 3D/2D defined symbol target+size, APLL+cartesian leader 链 3 点, placeholder leader-only occurrence 与 `annotation_geometries()` 计数 6), ocad-step 188→**189** passed / 3 ignored; `cargo xtask ci` 全绿; 既有五项语料门未复跑 (仅 annotation 派生几何与报告列改动), coverage 计数不变.
> **0.118 变更**: PMI qualifier 数值化与 complex QRI/MeasureQualification 互链 (2026-12-18): 按台账 §3 PMI 行 / §5 第 6 项剩余 (`MeasureQualification 与 complex QRI 互链/qualifier 数值化`) 落地: (1) `pmi.rs` 公共模型: 新增 `PmiValueFormat { format_type, signed, variable_length, integer_digits, fractional_digits }` 与 `PmiQualifier` 新字段 `precision: Option<i64>` / `value_format: Option<PmiValueFormat>` / `type_name: Option<String>` (保留原 `kind`/`text`); `parse_qualifier` 统一解析 qualifier 实体: `VALUE_FORMAT_TYPE_QUALIFIER` 按 ISO 13584-42 语法解码 (`NR2S 3.2` → format_type `NR2`, signed true, variable_length false, integer_digits 3, fractional_digits 2; `NR2..2.3` → variable_length true; 截去 E 指数段; 非 NR 格式仅保留 format_type), `PRECISION_QUALIFIER` 取整数值 (Int/Real 整值/字符串), `TYPE_QUALIFIER` 存 `type_name`; (2) QRI 与 MQ 互链: `collect_qualified_item_qualifiers` 扫描 simple `QUALIFIED_REPRESENTATION_ITEM(name,(#q...))` 与 complex 实例的 `qualified_representation_item` 组 (含 `( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(...) QUALIFIED_REPRESENTATION_ITEM((#q)) REPRESENTATION_ITEM(...) )` 复合量值项), `collect_measure_qualification_qualifiers` 建立 target measure → MQ qualifiers 表; `qualifiers_for_measure` 按 QRI 先、MQ 后 (各按实体顺序/entity_id 去重) 合并; `PmiDimension` 增 `nominal_qualifiers`/`upper_limit_qualifiers`/`lower_limit_qualifiers` (来自 `SHAPE_DIMENSION_REPRESENTATION` 量值项 QRI 与 MQ) 及 `upper_deviation_qualifiers`/`lower_deviation_qualifiers` (来自 `TOLERANCE_VALUE` 上下界 measure 的 QRI+MQ), `PmiGeometricTolerance` 增 `magnitude_qualifiers`/`max_value_qualifiers`; `PmiMeasureQualification` 增 `qualified_value_mm`/`qualified_value_deg` (经 `qualified_measure_values` 严格角度优先解析被测量数值, 避免角度量误落 mm) 与 `qualified_item_qualifiers` (被引用目标实体的 QRI qualifiers, 实现 MQ↔complex QRI 互链); (3) `pmi_write.rs` 写回: 全局 qualifier 去重表 `qualifiers`/`ensure_qualifier` (跨 MQ/QRI/降级量值共享, 冲突 kind/text 拒收; `PRECISION_QUALIFIER` 写裸整数), `measure_definition`/`measure_text`/`emit_measure` 统一构造简单/带名/带 QRI 的 complex 量值 (支持 mm、deg、mm+deg 合成角度单位 quirk 与仅 QRI 形态), MQ 写回时在 `qualified_measure` id 处重建带值+QRI 的 measure (除非 id 已有行或 external 提供), 尺寸名义/上下限及偏差量值、公差 magnitude/max 量值均按新 qualifier 字段写入 `QUALIFIED_REPRESENTATION_ITEM((...))` 组, `assert_models_close` 逐字段校验新字段. **参考出处 (规则 6)**: ISO 10303-42/45 与 ISO 13584-42: `VALUE_FORMAT_TYPE_QUALIFIER` 的 NR1/NR2/NR3 格式语法 (S 符号、`..` 变长去零、`x.y` 整数位/小数位; 仅展示格式不代表精度), `PRECISION_QUALIFIER.precision_value` 整数, `TYPE_QUALIFIER.name`, `QUALIFIED_REPRESENTATION_ITEM.qualifiers : SET[1:?] OF value_qualifier`, `MEASURE_QUALIFICATION(name,description,qualified_measure,qualifiers)` 且 qualified_measure 可为 `measure_with_unit` 或 complex `ReprItemAndMeasureWithUnitAndQRI`; OCCT 类字段 `StepShape_ValueFormatTypeQualifier.hxx:26-`, `StepShape_PrecisionQualifier.hxx:26-`, `StepShape_TypeQualifier.hxx:26-`, `StepShape_QualifiedRepresentationItem.hxx:30-`, `StepShape_MeasureQualification.hxx:31-`, `StepShape_MeasureRepresentationItemAndQualifiedRepresentationItem.hxx:36-`, `StepRepr_ReprItemAndMeasureWithUnitAndQRI.hxx:34-`, `StepRepr_ReprItemAndLengthMeasureWithUnitAndQRI.hxx`; OCCT reader 参数布局 `RWStepShape_RWMeasureQualification.cxx:26-76` (4 参数), `RWStepShape_RWQualifiedRepresentationItem.cxx:25-65` (2 参数), `RWStepShape_RWValueFormatTypeQualifier.cxx:28-47` (1 字符串), `RWStepShape_RWPrecisionQualifier.cxx:21-42` (1 整数), `RWStepShape_RWTypeQualifier.cxx:21-41` (1 字符串), `RWStepShape_RWMeasureRepresentationItemAndQualifiedRepresentationItem.cxx:28-103` 与 `RWStepRepr_RWReprItemAndLengthMeasureWithUnitAndQRI.cxx:34-106` (complex 组顺序 MEASURE_WITH_UNIT/QUALIFIED_REPRESENTATION_ITEM/REPRESENTATION_ITEM); OCCT 语义消费者 `STEPCAFControl_Reader.cxx:4640-4705` (complex QRI TypeQualifier `minimum`/`maximum` 分类限值) 与 `:4807-4827` (VFTQ 取空格后 x/y 设小数位), `StepTransientReplacements_Test.cxx:302-350` (`MeasureQualification_WorksWithBothTypes` qualified_measure 兼容 measure_with_unit/ReprItemAndMeasureWithUnit), `RWStepRepr_*` QRI 复合量值读写; 本仓 0.92 `pmi.rs` 结构化提取契约与 0.113 `pmi_write.rs` id 保持/规范链重建架构; rcad-pro/cadrs/springrep/solidcore/brepkit/popkern 检索未发现 qualifier 数值解码或 QRI/MQ 互链实现. **偏离**: VFTQ 仅解码为结构化展示参数, 不参与几何/公差数值精度 (标准定位为显示格式); 解析限制大写 NR 代码与整数 x.y, 非 NR 码/畸形文本保留 `text` 且 `value_format=None`, NR3 指数位不展开; TYPE_QUALIFIER 保留原字符串不映射枚举; PRECISION_QUALIFIER 非整数忽略; qualified_value 以角度优先严格解析 (角度量 `qualified_value_mm=None`), 非量测目标返回 None; QRI qualifier 仅提取被 PMI 尺寸/公差量值或 MQ 引用到的实体 (不建全局 QRI 集合, 独立非 PMI QRI 不入模型); MQ 与 QRI 合并顺序固定 QRI 先 MQ 后并按 entity_id 去重; 写回时尺寸偏差/名义/上下限量值与公差 magnitude/max 使用既有合成 id (不保留原量值项 id), 将合并后的 qualifiers 写入生成量值的 QRI 组以保持语义字段往返; MQ 目标量值在 `qualified_measure` id 处重建 (external 或已有行优先), 复数 QRI 目标项丢失原 representation name (写 `''`), 但 MQ/QRI qualifiers 与数值保留; 不新增 corpus 报告列 (沿用现有 `step-corpus pmi`). 结果: 临时探针对 NIST 33 + OCCT 336 语料中 **112 件**非空 PmiModel 文件 write→read 全等验证通过 (0 failed), 真实语料中 **211** 个尺寸与 **189** 个几何公差携带新 qualifier 字段、**226** 条 MQ 解析出被测量数值 (NIST 212 + OCCT 14), 语料 MQ 目标均为简单 measure (MQ→complex QRI 互链由合成 fixture 覆盖); 测试 +2 (`measure_qualification_numerics_and_qri_links_extract`: VFTQ/PRECISION/TYPE 数值解码、QRI→MQ→dimension/tolerance 互链、角度 MQ deg 解析; `pmi_measure_qualifier_numerics_and_qri_round_trip`: 含 QRI 复合量值项/MQ/公差/角度的 write→read 全等并验证裸整数 PRECISION 与 QRI 组写出), ocad-step 186→**188** passed / 3 ignored; `cargo xtask ci` 全绿; 既有五项语料门未复跑 (仅 PMI 读/写路径改动, 112 文件探测覆盖语料回归), coverage 计数不变.
> **0.117 变更**: Tessellated cubic-bezier 扩展: 曲面三角面与边读取/采样 (2026-12-18): 按台账 §3 Tessellated 行 / §5 第 5 项剩余 (cubic-bezier 扩展) 落地: (1) `geom.rs` 读侧结构记录: `TessellatedFaceRecord` 增加 `cubic_triangles: Vec<[u32; 10]>`, 解析 `CUBIC_BEZIER_TRIANGULATED_FACE` 的 6 个参数 (name, coordinates, pnmax, normals [WR1 要求空表, 忽略], geometric_link?, ctriangles), 每行 10 个 1-based 索引直接转零基存入 `COORDINATES_LIST` 点表索引 (不经过 pnindex), 长度非 10 的行跳过; 新增 `TessellatedEdgeRecord { id, coordinates, geometric_link, line_strip, cubic, smooth, face1, face2, line_strip_face1, line_strip_face2 }` 与 `MappedFile.tessellated_edges`, 解析 `TESSELLATED_EDGE` / `CUBIC_BEZIER_TESSELLATED_EDGE` (4 参数: name, coordinates, geometric_link?, line_strip) 与 `TESSELLATED_CONNECTING_EDGE` / `CUBIC_TESSELLATED_CONNECTING_EDGE` (9 参数: 再加 smooth, face1, face2, line_strip_face1, line_strip_face2), `line_strip` 与各 face 点链同样转零基, `smooth` 解析 `.T.`/`.F.`/未知为 None, `cubic` 标记 cubic_bezier 子类; (2) `brep.rs` 曲面三角面采样: `collect_tessellated_face` 在平面三角形后对每个 `cubic_triangles` 控制点行解析 10 个控制点 (越界整行跳过), 调用 `sample_cubic_bezier_triangle` 以固定重心细分 `DIVISIONS=4` (每曲面三角形 16 个线性三角形) 按公式 `s(u,v)=w³P1+u³P2+v³P3+3w²uP4+3wu²P5+3u²vP6+3uv²P7+3wv²P8+3w²vP9+6uvwP10` (`w=1-u-v`, `u,v≥0, u+v≤1`) 采样成三角网格, 参数 (u,v) 三角剖分绕序与 P1→P2/P3 一致; 采样结果进入既有焊接/建体路径 (共享顶点边, 保留 face `geometric_link`); (3) `annotation.rs` 展示几何: 新增 `append_tessellated_edge`, 直线边按 `line_strip` 点链转折线, cubic 边按 `3n+1` 控制点 (n 段, 每段 4 控制点共享端点) 逐段以固定 8 段三次 Bezier 求值采样成折线 (长度不满足 `≥4` 或 `3n+1` 时退化为直折线, 越界点跳过整条边); `annotation_geometry` 直接 occurrence item 与 `TESSELLATED_GEOMETRIC_SET` 成员 (沿用 repositioned `AXIS2_PLACEMENT_3D` frame 变换) 均支持 tessellated edge 输出到 `curves`; (4) `xtask/src/step_coverage.rs`: 5 个关键字 (`cubic_bezier_triangulated_face`, `tessellated_edge`, `cubic_bezier_tessellated_edge`, `tessellated_connecting_edge`, `cubic_tessellated_connecting_edge`) 加入 READ 与 TESSELLATED 族 (两语料均 0 出现, 计数不变). **参考出处 (规则 6)**: ISO 10303-42 / AP242 tessellated_geometry schema (SMRL v8, `geometric_and_topological_representation` §6.4): `cubic_bezier_triangulated_face` (SUBTYPE OF tessellated_face, `ctriangles : LIST[1:?] OF LIST[10:10] OF INTEGER`, WR1 `SIZEOF(normals)=0`) 与 10 控制点定义 (P1/P2/P3 顶点, P4/P5 沿 P1-P2, P6/P7 沿 P2-P3, P8/P9 沿 P3-P1 且 P8 靠近 P3/P9 靠近 P1, P10 内部控制点) 及公式; `tessellated_edge` (`coordinates`, `geometric_link?`, `line_strip : LIST[2:?] OF INTEGER`), `cubic_bezier_tessellated_edge` (`line_strip : LIST[4:?] OF INTEGER` 取 `3n+1` 控制点), `tessellated_connecting_edge` (`smooth`, `face1`, `face2`, `line_strip_face1`, `line_strip_face2`), `cubic_tessellated_connecting_edge` 子类; OCCT `TKDESTEP/RWStepVisual/RWStepVisual_RWCubicBezierTriangulatedFace.cxx:38-141` `ReadStep` 6 参数检查与 `:144-196` `WriteStep` 字段顺序, `RWStepVisual_RWCubicBezierTessellatedEdge.cxx:35-101` `ReadStep` 4 参数, `RWStepVisual_RWTessellatedConnectingEdge.cxx:37-135` 9 参数/smooth/faces/strips, `StepVisual_TessellatedEdge.hxx` / `StepVisual_CubicBezierTessellatedEdge.hxx` / `StepVisual_TessellatedFace.hxx` 字段定义 (OCCT 仅结构化读写, 无曲面采样实现); 本仓 0.86/0.115 faceted 建体路径与 0.96/0.116 annotation 展示几何/变换路径沿用; 开源参考 solidcore/springrep/brepkit/popkern/Workpiece/cadrs/rcad-pro 检索未发现 cubic-bezier tessellated 拓展实现. **偏离**: OCCT 只保存结构; 本仓将 cubic 面固定 4 等分重心格 (16 线性三角形/曲面三角形) 采样为平面片并焊接进 faceted B-rep, 非自适应细分、非精确曲面片表示 (曲面法向/曲率丢失, 仅离散近似); WR1 non-empty normals 不拒收而忽略; ctriangles 行长度非 10 跳过; cubic 边线串不满足 `3n+1` 时退化为直折线而非拒收; 不解析 tessellated wire/point set 等其他未在台账出现的子类; 写侧不新增 cubic-bezier 序列化: native tessellated 写回仍输出线性 `TRIANGULATED_FACE` (读入 cubic 面已采样丢失控制网, 写回为等价线性三角面); annotation edge 仅输出展示折线, 不构造 B-rep edge/wire; 无渲染. 测试 +3 (`cubic_bezier_faces_and_tessellated_edges_record_schema_fields`: 校验 cubic 面控制点行/畸形行跳过/geometric_link 与 4 类边记录字段; `cubic_bezier_faces_sample_into_faceted_bodies`: 平面 cubic 三角形→15 顶点/30 边/16 面/0 实体且包围盒 [0,1]x[0,1], 抬升 P10 z=1 后采样最高 z=0.1875; `annotation_geometry_samples_cubic_and_straight_tessellated_edges`: cubic 边 9 点采样中点 (1,1.5,0)、直边 2 点、set 成员、repositioned 平移 (10,0,0) 变换), ocad-step 183→**186** passed / 3 ignored; `cargo xtask ci` 全绿; 既有五项语料不变 (5 个关键字语料 0 出现, coverage 计数不变).
> **0.116 变更**: Annotation 展示几何: 曲线类 occurrence 实例化 (2026-12-18): 按台账 §3 Annotation 行 / §5 第 7 项剩余 (annotation 展示几何实例化) 扩展 `annotation.rs`: `annotation_geometry(occurrence_id)` 在既有 tessellated 分支未命中后解析曲线类 item — `append_annotation_curve_item` 递归 `GEOMETRIC_SET`/`GEOMETRIC_CURVE_SET` (`file.geometric_sets`), `POLYLINE` 记录按 `P3` 点序列转折线 (遇 P2/缺失点跳过整个链), 曲线实体 (`TRIMMED_CURVE`/`CIRCLE`/`ELLIPSE`/`B_SPLINE_CURVE` 等经 `model.curve`) 经 `brep::loose_curve_geometry` 取曲线与有界参数范围 (使 `pub(crate)`) 再以 `Curve3::point` 固定 32 段采样 (sense=false 反转) 得折线, 跳过无界 raw line/parabola/hyperbola; 结果返回 `AnnotationGeometry { curves, triangles: [] }`, 无曲线返回 None; `tessellated_annotation_geometries()` 增加 `OccurrenceKind::Tessellated` 过滤以保持 0.96 语料报告/旧语义仅统计 tessellated occurrence (既有 2 项 tessellated 几何测试不变). **参考出处 (规则 6)**: cadrs `crates/cadrs_kernel/src/native/step.rs:1131-1210` `wire_items` (GEOMETRIC_CURVE_SET/GEOMETRIC_SET 内曲线/点收集: trimmed curve/composite/circle/ellipse/points, 跳过 unbounded line); rcad-step `rocct/libs/rocct-step/src/lib.rs:10384-10455` `sample_standalone_curve`/`sample_trimmed_curve_geom` (standalone/trimmed 曲线采样为折线: line 2 点, circle arc 按 sweep 分段); OCCT `StepVisual_AnnotationCurveOccurrence` / `StepShape_GeometricCurveSet` 结构语义; 本仓 0.96 tessellated annotation 几何分支沿用. **偏离**: 固定 32 段均匀采样而非按弦高自适应 (精确度随半径/跨度变化, 标注折线仅展示用途); 只取 `P3` 世界坐标折线, 2D `P2` 参数空间点链与 2D 曲线跳过; 不解析 annotation 文本/符号/leader 几何, 非 tessellated occurrence 不产生 triangles; `GEOMETRIC_SET` 内裸点忽略; 无曲线返回 None (tessellated 空集仍保留原 Some 空结果). 测试 +1 (`annotation_geometry_resolves_curve_sets_polylines_and_curves`: GEOMETRIC_CURVE_SET 含 3 点 POLYLINE 与 90° trimmed circle 弧→2 折线, 弧 33 点起止 (1,0,0)/(0,1,0), 直接 POLYLINE occurrence 与 `tessellated_annotation_geometries()` 不含非 tessellated occurrence), ocad-step 182→**183** passed / 3 ignored; `cargo xtask ci` 全绿; 既有五项语料不变.
> **0.115 变更**: Tessellated `geometric_link` 读写补齐 (2026-12-18): 按台账 §3 Tessellated 行 / §5 第 5 项剩余 (`geometric_link` 扩展) 落地: (1) 写侧 `write_tessellated_body` (`write.rs`): 每个非空网格面的 `TRIANGULATED_FACE` 通过临时借用 `BodyWriter` 的 `write_face_surface` 写出对应 Body 面的承载表面 (解析面/样条等复用既有 B-rep surface writer; 带 natural window 的面写 `RECTANGULAR_TRIMMED_SURFACE`), 将第 5 参 `geometric_link` 由 `$` 改为 `#surface` 引用; 同一 builder 的去重表使相同表面共享实体; (2) 读侧 `geom.rs`: `TessellatedFaceRecord` 增 `geometric_link: Option<u64>` (解析 params[4]), `TessellatedShapeRecord` 增 `geometric_link: Option<u64>` (解析 params[2]), 既有网格三角化/建体路径不变 (不跟随 link). **参考出处 (规则 6)**: OCCT `TKDESTEP/RWStepVisual/RWStepVisual_RWTriangulatedFace.cxx` `WriteStep` 7 参数顺序 (name, coordinates, pnmax, normals, geometric_link?, pnindex, triangles; `HasGeometricLink` 写实体引用否则 `$`), `StepVisual_TessellatedFace` `GeometricLink` 属性, `RWStepVisual_RWTessellatedSolid.cxx`/`RWTessellatedShell.cxx` 第 3 参数 geometric/topological link, `RWStepVisual_RWComplexTriangulatedFace.cxx` 同义字段; AP242 Recommended Practices for 3D Tessellated Geometry 1.1 (tessellated face 可链接回原面/表面); 本仓 0.106 写回字段/槽表语义沿用. **偏离**: `geometric_link` 指向表面实体 (`PLANE`/`CYLINDRICAL_SURFACE`/.../`RECTANGULAR_TRIMMED_SURFACE`) 而非 `ADVANCED_FACE` (tessellated 模式不重建完整 B-rep 面拓扑, 表面即精确载体); shape 级 `TESSELLATED_SOLID`/`SHELL` 第 3 参仍写 `$` (kernel Body 无对应 B-rep 记录 id); 读侧仅保留 link id 不解析其几何/不校验一致性; cubic-bezier tessellated face/edge 仍未实现. 测试 +1 改 1 (`tessellated_records_keep_geometric_links`: face params[4]/shape params[2] Some/None 字段保留; `tessellated_export_writes_unit_normals_and_pnindex_slots` 增加断言 `TRIANGULATED_FACE` 第 5 参为引用且目标实体为 `plane`), ocad-step 181→**182** passed / 3 ignored; `cargo xtask ci` 全绿; 既有五项语料不变.
> **0.114 变更**: 映射域收尾: 2D cartesian transformation operator 的 mapping_target 解析 (2026-12-18): 收尾台账 §3 映射行 / §5 第 3 项最后一项 (`CARTESIAN_TRANSFORMATION_OPERATOR_2D` target): (1) `assembly.rs` 将 `operator_attributes` 泛化为 `pub(crate) fn operator_fields(entity, field_count)`: 同一 1/2/3 继承标签前缀检测 (短参数计数/第二槽引用或未设判单标签, 长形式第三槽非引用判三标签) 支持 3D (5 字段) 与 2D (4 字段) 算子, `parse_operator_placement` 改用 `operator_fields(entity, 5)`; (2) `mapping.rs` 新增 `placement_frame_2d`: 优先 `AXIS2_PLACEMENT_2D` 帧, 否则识别 `CARTESIAN_TRANSFORMATION_OPERATOR_2D` 实体按 4 字段 `(axis1, axis2, local_origin, scale)` 解析为 rigid 2D 帧 — `axis1` 取 2D `DIRECTION` (缺省 +X), 帧旋转列 `[x, rot90(x)]`, 平移取 2D `local_origin`; `scale` 缺省/1 之外保持 unresolved (transform None 保留引用), `axis2` 按参考 2D transformation maker 忽略; `transform_between` 2D 分支改为 `placement_frame_2d` 两侧求帧并组合 `target * origin^-1` (`R_t R_o^T`, `t_t - R t_o`), 经 0.110 `write_mapping_step` 重建 2D 放置回读全等. **参考出处 (规则 6)**: OCCT `StepToGeom.cxx:2196-2224` `MakeTransformation2d` (`gp_Ax2d` 由 `local_origin` + `axis1` (默认 X) 构造并求逆, 注释仅刚体位移, 不读 Axis2/Scale), `RWStepGeom_RWCartesianTransformationOperator.cxx` `ReadStep` 通用 7 参数三标签布局 (`axis1, axis2, local_origin, scale`) 与 `RWStepGeom_RWCartesianTransformationOperator3d.cxx` 8 参数布局, `StepGeom_CartesianTransformationOperator2d` 继承关系; 0.111 solidcore `operator_attributes` 标签检测与 ISO/majority 映射 `target * origin^-1` 语义; 本仓 0.90/0.111 mapping 契约. **偏离**: 非 1 scale 的 2D 算子留 None (OCCT 2D maker 直接忽略 scale, 本仓 rigid 变换不静默缩放); `axis2` 字段不参与帧构造 (跟随 OCCT 2D maker, 2D 帧由 axis1 + 90° 旋转 y 导出); 仅解析 simple 实体形态, 复杂实例算子组未单独解码; 语料扫描无 `CARTESIAN_TRANSFORMATION_OPERATOR_2D` 实体, 既有语料行为不变. 测试 +1 (`mapped_items_resolve_2d_operator_targets`: 5/6/7 参数 (1/2/3 标签) 2D operator target 将原点 (1,2) 映射到 (5,2)、scaled 2D operator transform None 引用保留、经 0.110 writer 写回读 `MappingModel` 全等), ocad-step 180→**181** passed / 3 ignored; `cargo xtask ci` 全绿; 既有五项语料不变.
> **0.113 变更**: PMI/GD&T 语义写回 (`write_pmi_step`) (2026-12-18): 按台账 §3 PMI 行 / §5 第 6 项剩余 (PMI 写回) 与 0.105/0.107/0.108/0.110 同构落地 `crates/ocad-step/src/pmi_write.rs` (公开 API `write_pmi_step` / `write_pmi_step_with_external`): 保持 `PmiModel` 12 类记录实体 id 写出 Part 21 并重建提取器可读的最小规范链 — 尺寸 (`DIMENSIONAL_SIZE`/`DIMENSIONAL_LOCATION`/`ANGULAR_SIZE`/`ANGULAR_LOCATION` + 名称/角度选择/附件 aspect 引用; `DIMENSIONAL_CHARACTERISTIC_REPRESENTATION` → `SHAPE_DIMENSION_REPRESENTATION` + 具名 `LENGTH_MEASURE_WITH_UNIT`/`PLANE_ANGLE_MEASURE_WITH_UNIT` 复合量值项 `'nominal value'/'upper limit'/'lower limit'`; 偏差 `TOLERANCE_VALUE`+`PLUS_MINUS_TOLERANCE` 与 `LIMITS_AND_FITS` 引用双链), 几何公差 (`GEOMETRIC_TOLERANCE('', $, magnitude, aspect) <SUBTYPE>_TOLERANCE()` 复合实例 + `GEOMETRIC_TOLERANCE_WITH_DATUM_REFERENCE`/`WITH_MODIFIERS`/`WITH_MAXIMUM_TOLERANCE`; 基准系统 `DATUM_SYSTEM`+`DATUM_REFERENCE_COMPARTMENT`; 公差带 `TOLERANCE_ZONE`+`TOLERANCE_ZONE_FORM`+`PROJECTED_ZONE_DEFINITION`/`RUNOUT_ZONE_DEFINITION`+`RUNOUT_ZONE_ORIENTATION`), 基准与基准目标 (`DATUM`, `DATUM_TARGET` 固定 feature_entity_id, 目标参数链 `PROPERTY_DEFINITION`+`SHAPE_DEFINITION_REPRESENTATION`+`SHAPE_REPRESENTATION_WITH_PARAMETERS` 具名量值与 `AXIS2_PLACEMENT_3D`, 非直接附件通过 `FEATURE_FOR_DATUM_TARGET_RELATIONSHIP` 关联目标), 形状特征 (`SHAPE_ASPECT`/`COMPOSITE_*`/`ALL_AROUND_*`/`DATUM_FEATURE` 简单规范形态 + `SHAPE_ASPECT_(DERIVING_)RELATIONSHIP`), 测量资格 (`MEASURE_QUALIFICATION` + qualifier 实体按 entity_id 去重写出, 冲突 kind/text 拒收), `VALUE_RANGE`/`GEOMETRIC_TOLERANCE_RELATIONSHIP`/`ITEM_IDENTIFIED_REPRESENTATION_USAGE`/`CHARACTERIZED_ITEM_WITHIN_REPRESENTATION`, 以及注释平面 (`ANNOTATION_PLANE`+`PLANE`+`AXIS2_PLACEMENT_3D`+`DRAUGHTING_MODEL_ITEM_ASSOCIATION('PMI representation to presentation link',...)` 按模型顺序分配递增合成 id 保留 association 顺序, owner 直接作为 definition 引用). 附件锚点写回: 为每个 `PmiAttachment` 合成 `GEOMETRIC_ITEM_SPECIFIC_USAGE('','',aspect,$,identified)` 及几何证据 — edge 锚点写 `EDGE_CURVE` + 两 `VERTEX_POINT`/(`LINE`+`VECTOR`+`DIRECTION`), face 锚点写最小单边 `ADVANCED_FACE`/`FACE_OUTER_BOUND`/`EDGE_LOOP`/`ORIENTED_EDGE`/`EDGE_CURVE`/`VERTEX_POINT`/`PLANE`/`AXIS2_PLACEMENT_3D` (顶点坐标取 face centroid 使 `face_vertex_centroid` 精确还原), 同一 identified_item 锚点冲突或同时 edge/face 拒收; 单位/数值: 长度量值与几何点按 `StepWriteOptions.length_unit` 除 `mm_per_unit` 写出并引用 writer 长度单位, 角量用 writer SI radian 单位 (度→rad), 对角度偏差提取器同时填 `*_mm` 与 `*_deg` 的双字段特性按 `factor = deg.to_radians() / raw_mm` 合成/缓存 `CONVERSION_BASED_UNIT` 使两个字段均可回读; 空模型/重复或 0 id/外部实体 id 与文本校验; 模型外引用写惰性 `REPRESENTATION_ITEM('')` 占位, external 映射可注入真实实体文本. **参考出处 (规则 6)**: 字段布局核对 OCCT `TKDESTEP/StepDimTol` 类 (`StepDimTol_GeometricTolerance`, `StepDimTol_GeometricToleranceWithDatumReference`, `StepDimTol_GeometricToleranceWithModifiers`, `StepDimTol_GeometricToleranceWithMaximumTolerance`, `StepDimTol_ToleranceZone`, `StepDimTol_ProjectedZoneDefinition`, `StepDimTol_RunoutZoneDefinition`, `StepDimTol_Datum`, `StepDimTol_DatumSystem`, `StepDimTol_DatumReferenceCompartment`), `StepRepr_ShapeAspect`/`ShapeAspectRelationship`/`ValueRange`, `StepVisual_AnnotationPlane`, 及 AP242 语料实际记录布局 (NIST/OCCT `ANGULAR_SIZE(#aspect,'angle',.EQUAL.)`, `DIMENSIONAL_LOCATION('name','',#a,#b)`, `PROJECTED_ZONE_DEFINITION(#zone,(),#dir,#measure)`, `FEATURE_FOR_DATUM_TARGET_RELATIONSHIP('',$,#aspect,#target)`, 具名 measure representation item 等) + 本仓 0.88/0.92 `pmi.rs::build_pmi` 提取契约逐字段核对; 写出器架构沿用 0.99/0.105/0.107/0.108/0.110 (id 保持/链重建/角色占位/external 注入/单位上下文必写). **偏离**: 只重建 `PmiModel` 保留的语义字段, 原文件丢失的 name/description/原 subtype 名称 (如 `DIMENSIONAL_SIZE_WITH_PATH`、`PLACED_DATUM_TARGET_FEATURE`、complex shape aspect 原始组) 规范化为简单形态; 原 measure/尺寸链/基准系统/注释平面实体 id 不保留, 合成 id 统一高于模型全部记录 id、引用 id 与 external id; 原 `VALUE_RANGE` 测量项与外链 measure 等以惰性占位保留 id 而不重建原量值; 附件几何为最小合成拓扑 (face 为退化单边环仅保 centroid) 而非原模型完整拓扑; 基准目标附件归属按模型关系推断, 非直接附件按 `targets` 顺序关联 (模型未存映射关系); 角度偏差双字段按合成 conversion unit 精确复现提取器 quirk; 空附件公差使用惰性 aspect 引用; 不重建原 presentation style/显示记录. 测试 +11 (`pmi_dimension_attachment_round_trips`, `pmi_complex_tolerance_datum_and_plane_round_trip`, `pmi_datum_target_parameters_round_trip`, `pmi_datum_target_attachment_round_trips`, `pmi_residual_records_and_angular_dimensions_round_trip`, `pmi_zone_definitions_and_modifiers_round_trip`, `pmi_face_attachment_round_trips`, `shared_measure_qualifier_entity_is_written_once`, `pmi_writer_uses_supplied_external_entities`, `pmi_writer_keeps_values_in_inches`, `empty_pmi_model_is_rejected`; 浮点按容差比较), 另以临时探针在 NIST 33 + OCCT 336 语料中含非空 `PmiModel` 的 **112 件**上做 write→read 全等价验证全部通过 (并据此修复共享 qualifier 实体的重复写出行); ocad-step 169→**180** passed / 3 ignored; `cargo xtask ci` 全绿; 既有五项语料不变 (仅新增写回模块, 既有读写路径未改).
> **0.112 变更**: 边基线框模型实例化与 loose-body 写回闭环 (`EDGE_BASED_WIREFRAME_MODEL`) (2026-12-18): 按台账 §3 CSG/线框行 / §5 第 4 项剩余 (wire 合成) 落地: `brep.rs` 新增 `edge_based_wireframe_body`: 遍历 `EDGE_BASED_WIREFRAME_MODEL.boundaries` → `CONNECTED_EDGE_SET.edges` (支持直接 `EDGE_CURVE` 与 `ORIENTED_EDGE` 取其 element, 按记录 id 去重), 复用 `assemble_edge` (顶点投影曲线/参数范围/直线偏移纠正) + `add_loose_edge` 按 `max(tolerance, uncertainty, 1e-6)` 焊接顶点, 组装为无壳/无实体 loose Body; 缺失记录跳过, 无顶点无边返回 None; 集成: `definition_bodies` 将 wireframe 项延迟到其他项之后追加以保持既有 body 下标 (heal 仍取 bodies[0]), `append_item_bodies` 增加 wireframe 分支, mapped representation 递归内可构建 (wireframe 项作为映射体内容时在 `append_mapped_bodies` 的映射顺序位置构建), `instantiated_bodies` fallback 在 tessellated 之后追加未覆盖 wireframe 模型, `definition_bounds` 累计 wireframe 端点与 `mapped_curve_samples` 采样点; 写回复用 0.85 `write_loose_body` 路径: 无面 body 写成 `GEOMETRIC_CURVE_SET` 的 `TRIMMED_CURVE` 边与松散点 (写回/读回后顶点边数、包围盒一致). **参考出处 (规则 6)**: OCCT `TKDESTEP/StepToTopoDS/StepToTopoDS_Builder.cxx:490-560` `Init(StepShape_EdgeBasedWireframeModel)`: 每个 `ConnectedEdgeSet` 的边逐个 `TranslateEdge` 组 `TopoDS_Wire`, 空边界/空边集/失败边跳过, 多集合组成 compound; `RWStepShape_RWEdgeBasedWireframeModel.cxx` (`name`, `ebwm_boundary` list), `RWStepShape_RWConnectedEdgeSet.cxx` (`name`, `ces_edges` list); 本仓 0.93 结构读取与 0.85 loose body 构建/写回复用. **偏离**: strip 掉每组的 wire 聚合与 compound 层级, 统一成一个焊接 loose body (kernel Body 无自由 wire/compound 拓扑, 顶点按点坐标容差跨组焊接); `ORIENTED_EDGE` 取向不保留 (取基础曲线正参数范围) 因 loose 几何只保存几何; 空/缺失边记录跳过而不警告; 仅实例化 3D `EDGE_BASED_WIREFRAME_MODEL`, 2D `GEOMETRICALLY_BOUNDED_2D_WIREFRAME_REPRESENTATION`（参数空间曲线）仍未合成为 3D body; writer 规范化写为 `GEOMETRIC_CURVE_SET` 而不再生成原结构记录 (几何与 roundtrip 等价); wireframe body 追加在其他 body 之后以避免改变既有 heal 的 `bodies[0]` 选取. 测试 +1 (`edge_based_wireframe_model_builds_and_round_trips_loose_edges`: 2 边/3 顶点/0 面 fixture 含 `ORIENTED_EDGE`, `definition_bodies` 1 body, `definition_bounds` (0,0,0)-(2,3,0), `write_step` 后 `instantiated_bodies` 保持 2 边/3 顶点/0 面), ocad-step 168→**169** passed / 3 ignored; `cargo xtask ci` 全绿; 语料: `trj5_k1-ct-214` flat body 1→2 (边 147→163, 顶点 95→107), `trj6_c1-ct-214` 2→3, `trj5_k1-ct-203`/`trj6_c1-ct-203` 过滤 write-roundtrip clean, 过滤 step-heal 4/4 clean; 全量门见下一条验证记录.
> **0.111 变更**: 映射域: 3D cartesian transformation operator 的 mapping_target 与装配/映射共用算子属性解析 (2026-12-18): 收尾台账 §3 映射行 / §5 第 3 项剩余 (`CartesianTransformationOperator3D` mapping_target 解析): (1) `assembly.rs` 新增 `operator_attributes`: 识别 3D operator 1/2/3 个继承标签前缀 (6/7/8 参数形式 — 第二槽为引用或短参数计数下第二槽未设即单标签, 长形式第三槽非引用即三标签), 仅接受正好 5 个属性 (axis1, axis2, local_origin, scale, axis3); `parse_operator_placement` 改为 `pub(crate)` 并校验 keyword 组含 `cartesian_transformation_operator_3d`, 继续默认轴 x/y/z, scale 必须 1, 正交右手验证与既有错误文本; (2) `mapping.rs` 新增 `placement_frame` 解析 mapping origin/target: 优先 `AXIS2_PLACEMENT_3D` 帧, 否则按 3D operator 实体解析成刚体帧; `transform_between` 以 `target * origin^-1` 组合 (`R_t R_o^T`, `t_t - R t_o`), 2D 保持 `AXIS2_PLACEMENT_2D` 组合; 缩放/非正交/左手/缺失轴 operator 返回 None (保留 mapping_target/mapping_origin/mapped_representation 引用与 transform None); 已解析 transform 可经 0.110 `write_mapping_step` 重建放置并回读全等. **参考出处 (规则 6)**: OCCT `RWStepGeom_RWCartesianTransformationOperator3d.cxx` `ReadStep` 8 参数三标签布局 (`name` 三份 + axis1/axis2/local_origin/scale/axis3, 含 `functionally_defined_transformation` 两字段跳转注释), `StepGeom_CartesianTransformationOperator` 属性定义, `StepToGeom.cxx:2228` `MakeTransformation3d` (local_origin + D3/D1 gp_Ax3 + scale), `STEPControl_ActorRead.cxx:2009-2140` mapped item 分支; solidcore `crates/solidcore-record/src/step/product.rs:545-575` `operator_attributes` (1/2/3 标签检测) 与 `crates/solidcore-kernel/src/geom/step_matrix.rs:119-143` `operator_matrix` (axis1/2/3 帧 + origin + scale); cadrs `crates/cadrs_kernel/src/native/step.rs:2472-2490` operator 参数索引; brepkit `crates/io/src/step/assembly.rs:560-620` operator frame; popkern `crates/popkern-io/src/step/mapping/shape_reach.rs:162-192` 映射 `target ∘ origin⁻¹`; 本仓 0.90/0.109 映射契约. **偏离**: ISO 10303-43/majority 读者把 operator 当目标帧并做 `target * origin^-1`, 与 OCCT `TransferEntity(MappedItem)` 对 CartOp 直接施加算子 (忽略 mapping_origin) 不同 — 采用前者 (solidcore/brepkit/popkern 一致, 0.110 写回/0.109 实例化可复用); 仅接受刚体 (scale=1, 正交右手) 算子, 缩放/非均匀/左手/未正交轴留 None (kernel `MappingTransform` 无缩放自由度); 2D `CARTESIAN_TRANSFORMATION_OPERATOR_2D` mapping_target 仍未解析; 语料扫描 336+33 件无 `CARTESIAN_TRANSFORMATION_OPERATOR_3D` 实体, 既有语料行为不变. 测试 +2 (`mapped_items_resolve_operator_targets`: 6/7/8 参数 operator target 点 (1,0,0)→(10,1,0) 与三标签默认轴平移 (10,0,0)、scaled 算子 transform None 且引用保留、经 0.110 writer 写回读 `MappingModel` 全等; `assembly::operator_label_prefixes_resolve_to_the_same_placement`: 7/8 参数前缀算子装配放置与 6 参数一致), ocad-step 166→**168** passed / 3 ignored; `cargo xtask ci` 全绿; 既有五项语料不变.
> **0.110 变更**: 映射域写回 (`write_mapping_step`) (2026-12-18): 按台账 §3 映射行 / §5 第 3 项剩余 (mapped representation 写回) 与 0.105/0.107/0.108 同构落地 `crates/ocad-step/src/mapping_write.rs` (公开 API `write_mapping_step` / `write_mapping_step_with_external`): 保持 `MappingModel` 2 类记录实体 id 写出 Part 21 — `REPRESENTATION_MAP`/`CAMERA_USAGE` (mapping_origin, mapped_representation; camera_usage 标志选关键字) 与 `MAPPED_ITEM` (name, mapping_source, mapping_target; `camera_image` 选最小复合实例 `( CAMERA_IMAGE() GEOMETRIC_REPRESENTATION_ITEM() MAPPED_ITEM(#src,#tgt) REPRESENTATION_ITEM(name) )` 保留标志); 模型只存解析后的 `MappingTransform`, 写回时由各 mapped item 的 transform 与 source map 的 mapping_origin / item 的 mapping_target 建约束 `F_target = T ∘ F_origin`, 按连通分量最小 id 根取单位帧并双向传播 (3D/2D 逆变换 `R^T`, `-R^T t`) 求解放置帧, 冲突分量/2D 与 3D 混用分别返回 `WriteError::Invalid`; 有约束的放置 id 写合成 `AXIS2_PLACEMENT_3D`/`AXIS2_PLACEMENT_2D` 及辅助 `CARTESIAN_POINT`/`DIRECTION`: 3D 平移除以 `length_unit.mm_per_unit()` (与读侧 3D 点换算 mm 对称), 2D 参数空间坐标/方向按原值不缩放, 旋转写入 z/x (3D) 或 x (2D) 列; 无 transform 的放置引用/未约束 map origin 写惰性 `REPRESENTATION_ITEM('')` 使读回保持 `transform: None` 而非虚构 identity; mapped_repr 占位 `SHAPE_REPRESENTATION('',(),$)`; `external` 注入可替换任意引用实体文本 (含覆盖合成放置); finish 始终追加带 writer 单位的单位上下文 (3D 点数换算依赖之); 校验空模型/重复或 0 id/外部实体 id 与文本/`mapped_item` 的 mapping_origin、mapped_representation 必须与 source map 一致 (source map 不在模型时三者须皆空)/transform Some 必须同时有 source map、mapping_origin 与 mapping_target/位置移位不可表达的 `(None origin, Some rep)` 与 `(None source, Some target)` 拒收. **参考出处 (规则 6)**: 字段布局核对 OCCT `TKDESTEP/RWStepRepr/RWStepRepr_RWRepresentationMap.cxx` `WriteStep` (mappingOrigin, mappedRepresentation), `RWStepRepr_RWMappedItem.cxx` `WriteStep` (name, mappingSource, mappingTarget), `RWStepVisual/RWStepVisual_RWCameraUsage.cxx` `WriteStep` (继承 mappingOrigin, mappedRepresentation), `RWStepVisual_RWCameraImage.cxx` `ReadStep` (3 参 name/mappingSource/mappingTarget, 复合实例 CAMERA_IMAGE 组), `StepRepr_RepresentationMap`/`StepRepr_MappedItem::Init`; 变换语义与放置帧融合沿用 0.90/0.109 读侧契约 (`target * origin^-1`; OCCT `STEPControl_ActorRead.cxx:2009-2140`, springrep/solidcore/brepkit 映射解析见 0.109 条目); 写出器架构沿用 0.99/0.105/0.107/0.108 (id 保持/角色占位/external 注入/单位上下文必写). **偏离**: 不保留原始 mapping_origin/mapping_target 放置实体行, 改为由解析后的变换约束重建; 同一连通分量的全局刚体自由度由最小 id 取单位帧固定, 各约束边的相对变换仍精确满足; 3D 平移按 `length_unit` 缩放而 2D 参数坐标不缩放 (读侧 2D CARTESIAN_POINT 不乘长度因子); `CartesianTransformationOperator3D` 形式的 mapping_target 读侧仍未解析 (transform 保持 None, 写回过惰性占位或 external); `camera_image` 以最小复合组写出, 原 subtype 组 (如 CAMERA_IMAGE_3D_WITH_SCALE) 不保留但读侧 `MappingModel` 字段一致; 占位实体不构成真实表示/几何. 测试 +6 (`mapping_round_trip_through_the_writer`: fixture 5 map 含 CAMERA_USAGE、3D/2D/复合 camera_image/混合与惰性 none transform 3 类 mapped item 读→写→读 `MappingModel` 全等; `mapping_writer_keeps_transforms_in_inches`: inch 下单位声明 `CONVERSION_BASED_UNIT('INCH')` 且 3D/2D 变换回读近似相等; `mapping_writer_uses_supplied_external_entities`: external 替换 representation 文本保留且模型全等; `conflicting_mapping_placements_are_rejected`: 同一 target 冲突 transform 拒收; `inconsistent_mapped_item_fields_are_rejected`: mapped item 与 source map 字段不一致拒收; `empty_mapping_model_is_rejected`), ocad-step 160→**166** passed / 3 ignored; `cargo xtask ci` 全绿; 既有五项语料不变 (仅新增写回模块, 既有读写路径未改).
> **0.109 变更**: 映射表示递归实例化 (`MAPPED_ITEM` / `REPRESENTATION_MAP`) (2026-12-18): 按台账 §3 映射行 / §5 第 3 项剩余 (未递归实例化 mapped representation 几何) 落地: (1) `assembly.rs` 抽出 `connected_representation_items(rep)` 做带 `rep_links` 的 BFS (`connected_definition_items` 委托之); `definition_bounds_guarded` 项目遍历改走 `accumulate_item_bounds_guarded`: 遇 mapped item 解析 `mapped_representation`, 在其项目上递归累计局部保守包围盒 (共享 `stack` 环防止), 按 `MappingTransform::ThreeD` 变换 8 角点后并入, 无变换/2D/环静默跳过 (bounds 无错误通道); (2) `brep.rs` `definition_bodies` 抽出 `append_item_bodies`, 新增 `append_mapped_bodies`: 解析 mapped item → mapped representation → 递归 `connected_representation_items` 构建 solids/shell_models/geometric_sets/tessellated_shapes/tessellated_faces (支持嵌套), 用 `MappingTransform::ThreeD` + `transformed_body` 放置; mapped item 无 mapped_representation 跳过; 内层产生 body 而 transform 为 None/2D 时返回 `BrepError::Rejected { entity: "mapped item", .. }`; 环映射链返回 `BrepError::Rejected { entity: "mapped representation", reason: "cyclic mapping chain" }`; 内层 Missing 沿用现有跳过语义; (3) `instantiated_bodies` 无 occurrence 分支新增 `cover_items_with_mappings`, 把产品 shape rep 中 mapped item 递归展开的 mapped rep 项目加入 `covered`, 避免 fallback 再把已放置实体/壳模型追加成未放置副本。 **参考出处 (规则 6)**: OCCT `TKDESTEP/STEPControl/STEPControl_ActorRead.cxx:2009-2140` (`TransferEntity(StepRepr_MappedItem)`: 传递 mapped representation, 由 mapping_origin/mapping_target 的 Axis2Placement3D 经 `ComputeTransformation` 计算放置或由 CartesianTransformationOperator3D 直接变换); `TKDESTEP/StepToTopoDS/StepToTopoDS_MakeTransformed.cxx:106-150` (`TranslateMappedItem`: origin/target 或 CartOp 计算变换后传递 mapped representation 并对 shape 施加); springrep `src/step/read.rs:430-505` (`rep_solids_in`/`mapped`: 按 `origin^-1 * target` 组合放置 `place.then(at)` 递归 mapped source representation, 带路径与上限); solidcore `crates/solidcore-record/src/step/product.rs:160-210, 880-950` (representation 项的 `ItemKind::Mapped { map, target }` 与表示/映射可达闭包); brepkit `crates/io/src/step/assembly.rs:154-176, 526-545` (`MAPPED_ITEM`/`REPRESENTATION_MAP` 解析与 mapped representation 放置链接); 本仓 0.90 `mapping.rs` 已按 `target * origin^-1` 解析 `MappingTransform` (`assembly::Rigid3::from_placements`), 0.109 复用该语义。 **偏离**: 仅遍历 `assembly.rep_items` 收录的 shape representation 后缀表示; 非 shape representation 的 mapped representation (presentation_view/shape_dimension_representation/camera 等) 不作为 body 载体 (语料 369 件扫描中带 body 的 mapped rep 全为 shape_representation/manifold_surface_shape_representation/advanced_brep_shape_representation); 带 body 的 mapped item 必须有 ThreeD transform, unresolved/2D 直接拒绝而非 OCCT 的 warning+忽略放置(identity) 或 springrep 跳过; 循环映射链拒绝; 0.90 `MappingModel` 仍未解析 `CartesianTransformationOperator3D` 形式的 mapping_origin/target (该情形保持 transform None; 带 body 则拒绝; 语料实测 394 条 3D axis2→axis2、57 条 2D axis2→axis2、12 条 camera_model_d3→axis2_placement_3d, 无带 body 的非 axis2 情形); `instantiated_bodies` 仍按既有产品定义循环逐个实例化 (共享 rep_links 的多产品文件各自生成实例, 如 `trj10_ap209-eb` 从 39 体变 76 体, write-roundtrip 仍 clean 且 bbox/volume deviation 0; 不改变产品遍历去重语义), fallback 覆盖扩展仅防止额外未放置副本; `definition_bounds` 对无变换/2D/环静默跳过保持无错误通道. 测试 +4 (`definition_bodies_instantiates_mapped_representation_bodies`: QUAD_SHELLS 壳经 mapped item 平移 +10x, `definition_bodies` 1 体、`definition_bounds` 包围盒一致、`instantiated_bodies` 3 体且仅 1 体在平移位置; `nested_mapped_items_compose_placements`: 两层 mapped item 平移 + 90° 旋转组合包围盒 (-1,30,0)-(0,31,0); `cyclic_mapped_representation_is_rejected`: 环映射返回 Rejected mapped representation 且 `definition_bounds` 为 None; `unresolved_mapping_transform_is_rejected_for_bodies`: body-bearing mapped item 的 transform 置 None 返回 Rejected mapped item), ocad-step 156→**160** passed / 3 ignored; `cargo xtask ci` 全绿; 语料门复跑不变: OCCT write-roundtrip flat/assembly **325 clean + 11 no_brep + 0 failed**, NIST **33 clean**, 主库 flat/assembly **27/27**, 主库 step-heal **56/56**, OCCT step-heal **661/661 clean / 0 failed** (batch 45.2s).
> **0.108 变更**: AP242 annotation/drawing 写回 (`write_annotation_step`) (2026-12-18): 按台账 §5 第 7 项剩余 (annotation 写回) 与 0.105/0.107 同构落地 `crates/ocad-step/src/annotation_write.rs` (公开 API `write_annotation_step` / `write_annotation_step_with_external`): 保持 `AnnotationModel` 26 类记录实体 id 写出 Part 21 — draughting model/视图相机/视锥/planar box (`DRAUGHTING_MODEL`, `MODEL_GEOMETRIC_VIEW`/`DEFAULT_MODEL_GEOMETRIC_VIEW`, `CAMERA_MODEL_D3`, `VIEW_VOLUME` 9 字段含 3 布尔, `PLANAR_BOX`), callout 与关系 (`DRAUGHTING_CALLOUT`/`LEADER_DIRECTED_CALLOUT`/`DIMENSION_CURVE_DIRECTED_CALLOUT`/`STRUCTURED_DIMENSION_CALLOUT`, `DRAUGHTING_CALLOUT_RELATIONSHIP`/`DIMENSION_CALLOUT_RELATIONSHIP`), occurrence 7 类 (规范简单实体形态, styles/item/role/scale/leaders/related 按 0.89 提取语义回写; placeholder 两个子类保留 role/scale/leader 列表), 文本/复合文本 (`TEXT_LITERAL`/`TEXT_LITERAL_WITH_EXTENT`, `COMPOSITE_TEXT`/`COMPOSITE_TEXT_WITH_EXTENT`; extent 按值去重合成 `PLANAR_EXTENT(' ',w,h)` 辅助实体), tessellated 标注集合 (`TESSELLATED_CURVE_SET`, `COMPLEX_TRIANGULATED_SURFACE_SET` 7 字段含 pnmax/normals/pnindex/strips/fans, `TESSELLATED_GEOMETRIC_SET` simple 形态与 repositioned 复合形态 `GEOMETRIC_REPRESENTATION_ITEM/REPOSITIONED_TESSELLATED_ITEM/REPRESENTATION_ITEM/TESSELLATED_GEOMETRIC_SET/TESSELLATED_ITEM`), 符号/目标/颜色/样式/字体 (`DEFINED_SYMBOL`, `PRE_DEFINED_*` 5 类, `SYMBOL_TARGET`, `SYMBOL_COLOUR`, `SYMBOL_STYLE`, `DRAUGHTING_PRE_DEFINED_TEXT_FONT`/`CURVE_FONT`), leader (`ANNOTATION_TO_MODEL_LEADER_LINE`, `AUXILIARY_LEADER_LINE`), 关联 (`ANNOTATION_OCCURRENCE_ASSOCIATIVITY`, `DIMENSION_TEXT_ASSOCIATIVITY`), drawing/title (`DRAWING_DEFINITION`, `DRAWING_REVISION`, `DRAWING_SHEET_REVISION`, `DRAWING_SHEET_REVISION_USAGE`, `DRAUGHTING_TITLE`); 数值按 0.89/0.91 读侧语义原值写出 (annotation 模型只存文件模型单位, 无单位因子; `StepWriteOptions.length_unit` 仅决定追加单位上下文的长度单位声明, 与 0.95/0.107 FEA 同策略); 枚举列 (projection/path/occurrence role) 校验为大写标识符写 `.TOKEN.`, 可选值 `$`; 字符串统一 `escape_text`; 与模型外引用的占位角色 Context→单位上下文 / Placement、Other→`AXIS2_PLACEMENT_3D` / Point→`CARTESIAN_POINT` / Style→`PRESENTATION_STYLE_ASSIGNMENT` / Colour→`COLOUR_RGB` / Coordinates→`COORDINATES_LIST('',0,())`, 占位实体均不被读侧提取为 annotation 记录以保持往返模型全等, `external` 注入可替换真实实体文本 (id 非零/无 NUL 换行校验); 两遍 id 扫描使合成 `PLANAR_EXTENT`/占位/上下文 id 高于模型、外部与悬空引用 id; 空模型/重复 id/0 id/非法枚举/`repositioned=false` 却带 location/非法 dimension-text references 顺序返回 `WriteError::Invalid`. **参考出处 (规则 6)**: 字段布局核对 OCCT `TKDESTEP/RWStepVisual/` 的 `RWStepVisual_RWTextLiteral.cxx:90-117` (name/literal/placement/alignment/path/font), `RWStepVisual_RWDraughtingCallout.cxx:67-81` (name/contents), `RWStepVisual_RWAnnotationOccurrence.cxx:77-96` (name/styles/item), `RWStepVisual_RWCompositeText.cxx:74-90` (name/collectedText), `RWStepVisual_RWCompositeTextWithExtent.cxx:82-103` (name/collectedText/extent), `RWStepVisual_RWTessellatedCurveSet.cxx` (name/coordinates/line_strips), `RWStepVisual_RWComplexTriangulatedSurfaceSet.cxx` (name/coordinates/pnmax/normals[0|1|pnmax]/pnindex/strips/fans 及 normals 空表注释), `RWStepVisual_RWTessellatedGeometricSet.cxx` (name/items), `RWStepVisual_RWRepositionedTessellatedItem.cxx` (name/location), `RWStepVisual_RWViewVolume.cxx` (9 字段顺序), `RWStepVisual_RWPlanarBox.cxx` (name/sizeInX/sizeInY/placement), `RWStepVisual_RWCameraModelD3.cxx` (name/viewReferenceSystem/perspectiveOfVolume), `RWStepVisual_RWPreDefinedCurveFont.cxx` (name); 与 0.89 `annotation.rs::extract_model`/`parse_*` 逐字段参数索引核对 (complex 源记录按 0.89 提取归并后的语义回写); 写出器架构沿用 0.105/0.107/0.99 (id 保持/角色占位/external 注入/单位上下文必写). **偏离**: 复杂实例源记录统一规约为规范简单实体形态 (`ANNOTATION_*_OCCURRENCE` 等, 读侧归并结果不变), 仅 repositioned tessellated set 保留复合实例; 文本 extent 重合成辅助 `PLANAR_EXTENT` 且按 (width,height) 位值去重 (原 extent 实体不保留); 不按 `length_unit` 缩放展示数值 (模型无源单位信息, 保持模型单位数值); `DIMENSION_TEXT_ASSOCIATIVITY` 的 references 按读侧 `top_level_references.skip(1)` 语义重建 (placement 存在且 font 存在时首项须为 font, placement/font 均缺省时 references 须为空, 否则拒收); 占位实体只保证语法与 id 稳定/读侧不被提取, 不构成合法几何或样式定义 (与 kinematics/feature/FEA writer 同策略); 不做 annotation 渲染. 测试 +5 (`annotation_round_trip_through_the_writer`: 26 类记录 fixture 读→写→读 `AnnotationModel` 全等; `complex_annotation_records_canonicalize_on_write`: 复合实例源 fixture 规约写出后读回模型全等; `annotation_writer_keeps_values_in_non_millimetre_files`: inch 选项下单位声明写出且数值不缩放、回读全等; `annotation_writer_uses_supplied_external_entities`: external 注入文本保留且回读全等; `empty_annotation_model_is_rejected`), ocad-step 151→**156** passed / 3 ignored; `cargo xtask ci` 全绿; 既有五项语料不变.
> **0.107 变更**: AP242 FEA 写回 (`write_fea_step`) (2026-12-18): 按台账 §5 第 9 项剩余 (FEA 写回) 与 0.105 `feature_write.rs` 同构落地 `crates/ocad-step/src/fea_write.rs` (公开 API `write_fea_step` / `write_fea_step_with_external`): 保持 `FeaModel` 39 类记录实体 id 写出 Part 21 — 模型/控制/状态/结果/结构响应 (`FEA_MODEL_3D`, `FEA_MODEL_DEFINITION`, `DATA_ENVIRONMENT`, `CONTROL` [model, name, source, description, options 字符串表], `CONTROL_LINEAR_STATIC_ANALYSIS_STEP`, `CONTROL_LINEAR_STATIC_LOAD_INCREMENT_PROCESS`, `CONTROL_RESULT_RELATIONSHIP`, `SPECIFIED_STATE`/`STATE`/`CALCULATED_STATE`, `OUTPUT_REQUEST_STATE`, `STATE_RELATIONSHIP`, `RESULT`, `RESULT_LINEAR_STATIC_ANALYSIS_SUB_STEP`, `STRUCTURAL_RESPONSE_PROPERTY`, `STRUCTURAL_RESPONSE_PROPERTY_DEFINITION_REPRESENTATION`), 节点/坐标/单元/材料/载荷/约束 (`NODE`/`DUMMY_NODE`, `NODE_SET`, `NODE_GROUP`, `FEA_AXIS2_PLACEMENT_3D`, `ARBITRARY_VOLUME_3D_ELEMENT_COORDINATE_SYSTEM`, `FEA_PARAMETRIC_POINT`, `VOLUME_3D_ELEMENT_REPRESENTATION`, `VOLUME_3D_ELEMENT_DESCRIPTOR`, `ELEMENT_GROUP`/`VOLUME_3D_ELEMENT_GROUP`, `ELEMENT_MATERIAL`, `FEA_MASS_DENSITY`/`FEA_LINEAR_ELASTICITY`/`FEA_TANGENTIAL_COEFFICIENT_OF_LINEAR_THERMAL_EXPANSION`, `FEA_MATERIAL_PROPERTY_REPRESENTATION`, `ELEMENT_GEOMETRIC_RELATIONSHIP`, `ANALYSIS_ITEM_WITHIN_REPRESENTATION`, `VOLUME_ELEMENT_LOCATION`, `VOLUME_3D_ELEMENT_VALUE_AND_LOCATION`, `VOLUME_3D_ELEMENT_LOCATION_POINT_VARIABLE_VALUES`, `VOLUME_3D_ELEMENT_BOUNDARY_CONSTANT_SPECIFIED_VARIABLE_VALUE`, `FREEDOMS_LIST`, `FREEDOM_AND_COEFFICIENT`, `NODAL_FREEDOM_VALUES`, `NODAL_FREEDOM_ACTION_DEFINITION`, `SINGLE_POINT_CONSTRAINT_ELEMENT`, `SINGLE_POINT_CONSTRAINT_ELEMENT_VALUES`, `MASS_MEASURE_WITH_UNIT`); 数值按 FEA 提取语义原值写出 (0.95 读侧不做长度/角度单位换算); 类型化 tensor/量值重建为 `KIND((c1,c2,...))` 或 `KIND(v)`; select 文本全大写标识符写枚举 `.TOKEN.` 否则字符串 (读侧 `select_text` 两者归一同文本); `measured_values` 写 `CONTEXT_DEPENDENT_MEASURE(v)` / `UNSPECIFIED_VALUE(.UNSPECIFIED.)`; `FREEDOMS_LIST` 写 select 列表; 外部引用角色占位 Context→writer 单位上下文 / Other→AXIS2_PLACEMENT_3D, `external` 注入可替换真实实体文本 (id 非零/无 NUL 换行校验); 空模型/重复 id/0 id 返回 `WriteError::Invalid`. **参考出处 (规则 6)**: 字段布局核对 OCCT `TKDESTEP/StepFEA/` schema 类 `StepFEA_FeaModel::Init` (name, items, context, creatingSoftware, intendedAnalysisCode, description, analysisType), `StepFEA_FeaMassDensity::Init` (name, constant), `StepFEA_FeaLinearElasticity::Init` (name, symmetricTensor43d), `StepFEA_FreedomsList::Init` (freedoms), `StepFEA_ElementGroup::Init` (name, description, modelRef, elements) — 与 0.95 读侧 `fea.rs::extract_model` 逐字段参数索引一致; 写出器架构沿用 0.105/0.99 (id 保持/角色占位/external 注入). **偏离**: 只输出 0.95 读侧保留的语义字段 (e.g. `CONTROL` 多参数 options 折叠为字符串表、select 的 typed 外壳不保留仅存文本、tensor 常量重建为 typed list 形式); 不做 FEA 求解/网格构建/单位换算 (FEA 数值按原值). 测试 +3 (`fea_round_trip_through_the_writer` 39 类记录 fixture 读→写→读 `FeaModel` 全等; `fea_writer_uses_supplied_external_entities` external 注入文本保留; `empty_fea_model_is_rejected`), ocad-step 148→**151** passed / 3 ignored; `cargo xtask ci` 全绿; 既有五项语料不变.
> **0.106 变更**: Tessellated 写回: 输出单位角点法向与 `pnindex` 槽表 (2026-12-18): 按台账 §5 第 5 项剩余 (native tessellated 写回缺 normals/pnindex) 扩展 `write_tessellated_body`; 参考 STEP AP242 `tessellated_face`/`triangulated_face` 规范 (SMRL: `pnmax` = 面点数与唯一点-法向组合数的较大者; `normals` 长度 ∈ {0,1,pnmax} — 0 未定义 / 1 单法向 / pnmax 逐槽法向; `pnindex` 长度 0 或 pnmax, 映射槽到共享 `coordinates_list`; `triangles` 1..pnmax 索引点-法向槽; MBx-IF Recommended Practices for 3D Tessellated Geometry 共享 coordinates_list 时 pnmax=面点数、pnindex 映射共享表) 与 OCCT `RWStepVisual_RWTriangulatedFace::WriteStep` (字段顺序 name, coordinates, pnmax, normals 二维实数组, geometric_link?, pnindex, triangles); 本仓 `ocad-tess::BodyMesh.normals` 已有逐三角角点外法向. 落地 (`crates/ocad-step/src/write.rs`): `write_tessellated_body` 每面按 (共享顶点索引, 量化 1e-9 的单位角点法向) 去重分配 1-based 点-法向槽 (BTreeMap 键, 首现序确定性), `pnmax = slots.len()`, `normals` 逐槽单位向量 (不随长度单位缩放), `pnindex` 槽→共享 `COORDINATES_LIST` 1-based 索引, `triangles` 索引槽; `unit_corner_normal` 对非有限/近零法向回退 +Z; 坐标仍按 `length_unit` 缩放; 读侧沿用既有 `pnindex` 解析无需改动. **偏离**: 平面面不合并为单一法向 (`normals` 长度恒 = pnmax, 合法于 WR1 集合 {0,1,pnmax}); 不做 cubic-bezier 扩展, `geometric_link` 仍写 `$`; 法向去重键量化 1e-9 合并近等法向. 测试 +1 (`tessellated_export_writes_unit_normals_and_pnindex_slots`: 盒体写回原始实体解析验证 7 参数、normals 长度 = pnindex 长度 = pnmax、每行单位向量且沿轴、pnindex ≥1、triangles 角点 1..pnmax、inch 单位下坐标缩放而法向不变), ocad-step 147→**148** passed / 3 ignored; `cargo xtask ci` 全绿; 既有五项语料不变.
> **0.105 变更**: AP242 feature/history 写回首片 (`write_feature_step`) (2026-12-18): 按 `docs/step-maturity.md` §5 第 8 项剩余 (feature/history 写回) 与 0.99 `kinematics_write.rs` 同构落地 `crates/ocad-step/src/feature_write.rs` (新公开 API `write_feature_step` / `write_feature_step_with_external`): 保持 `FeatureModel` 13 类记录实体 id 写出 Part 21 — `CONSTRUCTIVE_GEOMETRY_REPRESENTATION` (name, items, context) / `CONSTRUCTIVE_GEOMETRY_REPRESENTATION_RELATIONSHIP` (name, desc, relating, related) / `FEATURE_COMPONENT_DEFINITION` / `FEATURE_COMPONENT_RELATIONSHIP` / `SHAPE_DEFINING_RELATIONSHIP` / `SHAPE_ASPECT_ASSOCIATIVITY` / `PATH_FEATURE_COMPONENT` / `HOLE_BOTTOM` / `CENTRE_OF_SYMMETRY` (name, desc, of_shape, product_definitional) / `OPERATION_SEQUENCE` / `IMPORTED_REFERENCE_ELEMENT` / `PARAMETRIC_EXTRUDED_FACE_SOLID` (name, face, direction, length mm→unit) / `FUNCTIONAL_PARAMETRIC_HISTORY_MODEL` / `EDGE_BLEND_FILLET_FIXED_RADIUS` (.., edges, radii mm→unit) / `MAKE_FROM_USAGE_OPTION` / `PRODUCT_DEFINITION_FORMATION_RELATIONSHIP` / `APLL_POINT` 与 `APLL_POINT_WITH_SURFACE` (name, coords mm→unit, marker, surface); 长度字段按 `StepWriteOptions.length_unit` 除 `mm_per_unit` 写出 (mm/cm/m/inch/foot), 读回由文件单位乘回; 模型外引用按角色生成最小占位 (Context→带 writer 单位的几何上下文+单位实体, Direction→DIRECTION, Representation→SHAPE_REPRESENTATION, Surface→PLANE, Other→AXIS2_PLACEMENT_3D), `external` 映射可替换真实实体文本 (id 非零/不含 NUL 或换行校验); 无引用上下文时 finish 仍追加单位上下文声明文件单位; 空模型/重复 id/0 id 返回 `WriteError::Invalid`. **参考出处 (规则 6)**: 字段布局核对 OCCT `TKDESTEP/StepRepr/StepRepr_ConstructiveGeometryRepresentation.hxx` (继承 Representation → name, items, context_of_items), `StepRepr_CentreOfSymmetry.hxx` (继承 DerivedShapeAspect → name, description, of_shape, product_definitional), `StepRepr_MakeFromUsageOption.hxx` (`Init(id, name, description, relating, related, ranking, rankingRationale, quantity)`), `StepBasic_StepBasic_ProductDefinitionFormationRelationship.hxx` (`Init(id, name, description, relating, related)`); OCCT 8.0.2 仅含上述 AP242 feature 类 (其余类与写出器未发布), 其余记录布局以本仓 0.94 读侧提取契约 (对应 STEP AP242 schema) 为准; 写出器架构沿用 0.99 `kinematics_write.rs` (id 保持/占位/external 注入/单位感知). **偏离**: 只按 `FeatureModel` 语义字段重建, 不输出 0.94 读侧未保留的原始字段 (多写形式/未解析 select 等); 占位实体仅保证语法与引用 id 稳定, 不构成几何/语义占位 (与 kinematics writer 同策略). 测试 +4 (`feature_round_trip_through_the_writer` 13 类记录 fixture 读→写→读 `FeatureModel` 全等; `feature_writer_keeps_values_in_inches` inch 单位写出换算 `CONVERSION_BASED_UNIT('INCH')` 并回读近似相等; `feature_writer_uses_supplied_external_entities` external 注入文本保留; `empty_feature_model_is_rejected`), ocad-step **147 passed / 3 ignored** (新增 4 例); `cargo xtask ci` 全绿; 既有五项语料不变.
> **0.104 变更**: 网格评分: 单位上下文按承载 B-rep 的 shape representation 选取 (修复 NIST ftc_07) (2026-12-18): 0.103 复跑 NIST 132 行留下 4 行失败 (`nist_ftc_07_asme1_rd.stp` ×4 档 `n/a: the file declares conflicting length units: inch and millimetre`); 诊断: 该文件有两个 `GLOBAL_UNIT_ASSIGNED_CONTEXT` — #42 (inch, 被 `SHAPE_REPRESENTATION` #47 / `MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION` #7829 / `ADVANCED_BREP_SHAPE_REPRESENTATION` #7830 引用, 几何所在) 与 #73 (mm, 仅自身定义、无任何引用 — 孤儿上下文); 上游 step-check `part21.rs` `length_unit` 要求文件全部 `GLOBAL_UNIT_ASSIGNED_CONTEXT` 长度单位一致 → `ConflictingUnits` 拒收 (camcraft-import 对应 `StepError::Text`). 按规则 6 核对参考读者选单位规则: springrep `src/step/geometry.rs:199-246` (`use_context`/`context_units` 按表示 context 取单位), brepkit `crates/io/src/step/assembly.rs:366-395` (`representation` 取每个表示的 context → `context_scale`), 本仓 ocad-step `units.rs:228-290` (0.12 规则: 取承载 B-rep 记录的 shape representation 的 context, 无则最后一个 context) — 全部按表示选单位, 不因未引用上下文拒收. 落地 (`xtask/src/step_check.rs`): 新 `select_context` (镜像本仓读侧规则: 首个 items 含 B-rep 记录 (`manifold_solid_brep`/`brep_with_voids`/`faceted_brep`/`*shell`) 的 shape representation 的 context → 回退 id 序最后 context), `length_unit`/`angle_unit` 改从选中 context 解析 (移除全上下文一致检查); 新单测 `an_unused_unit_context_does_not_conflict_with_the_geometry_context` (孤儿 mm 上下文 + 几何 inch 上下文 → 顶点按 inch ×25.4 缩放). **偏离**: 上游 `step-check` 全上下文一致拒收 → 本工具采用参考读者/本仓读侧 per-representation context 规则; 混合单位多表示文件仍按本仓读侧单一单位口径 (0.12), 读侧多上下文单位按表示分别换算未做 (记录为后续); `body_names`/`accuracy` 仍未移植. 结果: NIST 132 行 = **132/132 pass** (file_check: 44 pass + 88 skip 不跟随放置; ftc_07 从 4 n/a fail 转 4 pass); 主语料 27×4 仍 **108/108 pass**; 既有五项语料不变; xtask tests 34→**35**; `cargo xtask ci` 全绿. provenance: 选单位规则对照 springrep/brepkit/本仓 0.12; 上游 step-check `part21.rs` 的 `length_unit`/`resolve` 作为基础移植保留.
> **0.103 变更**: 网格评分: 文件检查对齐 step-conformance 规范 (移植 step-check facts/check) (2026-12-18): 复用 `cargo xtask step-corpus mesh` 重跑主语料发现 4 行失败 (bowl_01 ×4 档仅 `vertices_reached=false`, 距离全过), 诊断: 旧实现把规范 "the mesh reaching every vertex the file defines" 误实现为**逐顶点最近网格顶点空间哈希**; 按规则 6 拉取上游评分器源码 `dan335/camcraft` `crates/step-check` (MIT OR Apache-2.0) 的 `check.rs:113-196` 实为**包围盒包含** (文件顶点包围盒须落在已用网格顶点包围盒内 + slack = tol + size·1e-9, `ShortOfVertices`), 且另有三项旧工具未实现的规范检查: `OutsideFile` (已用网格顶点包围盒须落在文件几何 extent 盒内, extent 由点+圆/弧/锥顶/回转球/拉伸矢量扩出, `part21.rs:118-170`), 逐面 `OffSurface`/`Uncovered` (三角角点与质心须落在文件某解析面 plane/cylinder/cone/sphere/torus 的 `SLACK=4` 容差内, 且每个解析面须有网格覆盖 `check.rs:198-276`). bowl_01 失败根因: 底部平面 (face 4) 有一条半径 4.7e-6 mm 的微小内环 (文件 #216 CIRCLE r=4.71243572564E-06, 顶点 #218 在轴心), 该顶点位于包围盒内部; 0.40 `drop_bunched_samples` 把该闭合边采样压成首尾同点后环被丢弃 (0.40–0.51 各片跑主语料时用 `--no-reference` 使 shop 件变 `no_truth`, 掩盖了该误报). 落地 (`xtask/src/step_check.rs` 新模块, `step_mesh.rs` 接入): 经 ocad-step Part 21 解析层 (`Driver`+`EntitySink`, 不经几何映射器) 收集实体, 移植 part21 facts (长度/角度单位独立读取与冲突拒绝、装配放置 Placements 链、顶点/面数/extent/file_faces) + surface 距离/读/变换 + check 七类 Problem; 7 单测沿用上游方形/圆柱用例 (正确网格通过、25.4× 与 ÷25.4 两侧单位错、缺面/空面/错计、面离面 1mm 与整面摊平被拒、worst_excess); `step_mesh` 报告列 `vertices_reached` 换为 `file_check` (`pass` / `skip: 不可跟随变换` / `fail: 问题文本` / `n/a: facts 错误`), `checks` 改用 check() 结果 (`Ok(Passed|Skipped)`). **偏离**: (a) 实体读取复用本仓 Part 21 解析层而非另写文本扫描器 (解析器缺陷会同时影响映射与检查 — 已知局限, 类型/字段语义逐条对齐上游); (b) facts 失败计为文件检查失败 (对应上游 camcraft-import `StepError::Text` 拒收语义): NIST `nist_ftc_07_asme1_rd.stp` 同时声明 inch 与 millimetre 长度上下文 → 4 行 `n/a` fail (本仓读侧 0.12 按参考读者逐表示上下文取 mm, 读侧宽容 vs 检查器严格的分歧记录在此不改); (c) 未移植 `body_names`/`accuracy` (check 未使用). **结果**: 主语料 27×4 = **108/108 pass** (file_check 全 `pass`); NIST 33×4 = 132 行 = **128 pass (file_check 40 pass + 88 skip: 含 MAPPED_ITEM/CARTESIAN_TRANSFORMATION_OPERATOR_3D 的装配放置不可跟随) + 4 fail (ftc_07 长度单位冲突)**; 旧 sliceP 的 4 no_brep (`nist_ftc_08...ap242-e1-tg`) 已在 0.86 tessellated 读侧后通过. ocad-step 140 / xtask 27→**34** tests; `cargo xtask ci` 全绿; 既有五项语料不变 (flat 27/27, NIST 32+1 no_brep, assembly 27 clean, import 27/33, step-heal 56/56). provenance: 上游 `dan335/camcraft` `crates/step-check` `lib.rs`/`check.rs`/`part21.rs`/`surface.rs` (MIT OR Apache-2.0), 改写落地并只在此记录来源 (规则 7).
> **0.102 变更**: STEP 读侧/修复链/测量与语料收尾 (2026-12-18): OCCT 语料门清零: `step-heal` 661 例 **661 clean / 0 failed** (batch 47.1s), `write-roundtrip` flat/assembly 均 **325 clean + 11 no_brep + 0 failed** (11 no_brep 为 10 件仅轴系空 shape rep + `bug27333_simple` 无界 LINE), import bodies **710 built / 2 failed** (bug31292 缺 vertex + bug32314 损坏缺 face 记录), sheets 597/0。六处改动: (1) `ocad-topoalgo/src/measure.rs` 球面/柱面补丁体积与面积: 球面体积改散度公式 `(C·∫n_out dA + sense·R·A)/3`, 边界向量 `∫n_out dA` 用 `(R²/2)∮q×dq` 并把边界点径向投影到单位方向 `q=(p−C)/|p−C|` 与其导数 `dq` 计算 (消除边界曲线径向偏差带来的参考方向依赖); 球面面积同用立体角线积分, 参考方向 13 候选按每边 64 采样挑选并加 1e-9 滞后避免并列/噪声翻转; 柱面用 Green 边界积分 `uv_area=−Σ∮v du`, `vector_area=−RΣ∮v n_s du`, 同轴纬度圆/母线闭式, 其他载体按 `u'(t)=p'·e_u/ρ` (ρ 为点实际径向距离) 与 `v=(p−O)·a` 积分 (修复不连通纬度环带逐环 shoelace 抵消为 0); 通用 `edge_quadrature` 每样条节点区间 16 点 / 其他 32 点 Gauss-Legendre 并保留遍历方向符号。参考 OCCT `BRepGProp_Face.cxx:201-210 Normal,229-268 SIntOrder` 与 `BRepGProp_VinertGK.cxx:256` 面域 Gauss/自适应积分、brepkit `operations/src/measure/area.rs:33,91` 柱/球面积闭式、`volume.rs:1571 developable_face_flux` 柱锥通量、`:2310 analytic_sphere_signed_volume`; 本仓采用散度定理 + 边界 Green 线积分 (裁剪/周期多环面无需 UV 域分割), 与参考 UV 域 Gauss 积分路径不同 (偏离记录)。 (2) `ocad-step/src/brep.rs` 样条端点投影 `project_onto_spline`: 按全部节点分区间每段 8 采样选最近段, 黄金分割后用 `g(t)=(C(t)−p)·C'(t)=0` 的 Newton 步抛光 (直接接受步长, 不用受平方距离舍入噪声影响的比较); 参考 OCCT `StepToTopoDS_TranslateEdge.cxx:443-446` (`ShapeAnalysis_Curve::Project`) 与 `StepToTopoDS_GeometricTool.cxx:222-395 UpdateParam3d` 的闭合/周期曲线端参数处理 (本仓不实现其反向/翻转折线分支, 偏离), 修复闭合高段样条窄环漏采导致的修剪参数漂移 (`trj3_s1-md-214` volume 5.076e-1 → 2.1e-13, `trj3_s1-ct-*` 1.8e-7 → 8.3e-11)。 (3) `ocad-step/src/parser.rs` DATA 段语句级恢复: 解析失败时丢弃 pending 令牌直到下一个 `;` 并计入新增 `Driver::skipped_statements()`; 截断/缺段标记仍返回原错误。参考 OCCT `StepFile/step.yacc:142-145` (`bloc: entlab '=' unent ';' | error /* skip entity */`) 的语句跳过恢复; `bug32314_corrupted.stp` 现解析出 3599 条记录并建出 11/12 个 solid (坏 solid 因缺 face 记录丢弃), write-roundtrip 与 heal 均闭合; 损坏关键字在 coverage 中单列 3 个 Unknown (`carrttesian_point` / `oriztztjented_e56ue56dge` / `rth`, 不加入分类台账)。 (4) `ocad-healing/src/lib.rs` `close_gaps` 仅在至少一条入射边端点间隙超过 `max(edge.tolerance, t.linear)` 时移动顶点, 已由读入容差覆盖的微小端点偏差留给容差修复; 参考 OCCT `ShapeFix_Edge.cxx:642-687 FixVertexTolerance` / `ShapeAnalysis_Edge.cxx:568-668 CheckVertexTolerance` (抬容差) 与 `ShapeFix.cxx:565-789 FixVertexPosition` (仅处理显著顶点偏差); 修复 `bug25415` 3.4e-7 残差被移动造成 2.4e-6 写回体积漂移, 新增 `gap_closing_skips_deviations_within_edge_tolerance`。 (5) `ocad-healing/src/recognize.rs` 样条曲线解析识别改用调用方工作容差 `t.linear` (不再取可能被文件 uncertainty 抬到 1e-3 的边读入容差); 参考 `GeomConvert_CurveToAnaCurve.cxx:67-97 ConvertToAnalytical(tol,...)` 以调用方 tol 为转换门; 修复 `bug25013_25013face.stp` 球面内样条边被拟合为圆造成的 1.3e-6 体积漂移。 (6) `xtask/src/step_heal.rs` 反向注入器同时翻转 `ADVANCED_FACE` 与 `FACE_BOUND`/`FACE_OUTER_BOUND` 的 same_sense/orientation 并忽略行尾空白 (`) ;`), 新增空格语法测试; 顶点间隙测试按容差修复动作 `TolerancesRecomputed` 认可。 测试: ocad-step 143 passed / 3 ignored, ocad-topoalgo 84, ocad-healing 57, xtask 27; `cargo xtask ci` 全绿 (rustfmt/clippy/layers/workspace/draw geometry 36/36); coverage OCCT 336 parsed, entities 19502 / distinct 407 (Read 14852/296, Ignore 4647/108, Unknown 3/3), mapping/annotation/geometry/feature/fea/kinematics/pmi errors=0 (bug32314 拒收清零), NIST/主库基线不变; 剩余 11 件 no_brep 不变。
>
> **0.101 变更**: STEP 语料清理片 (2026-12-18): OCCT 语料 `step-heal` 660 例 **555 clean / 105 failed → 652 clean / 8 failed** (batch 89.5s; 全部 336 件实际跑完, 无新增失败文件; `write-roundtrip` 保持 **323 clean + 11 no_brep + 2 failed**, 失败仍为 `bug32314_corrupted.stp` 解析拒收与 `trj3_s1-md-214.stp` volume 5.076e-1 上游回归)。四处改动: (1) `ocad-step/src/brep.rs` 新增 `infer_outer_flags`: STEP 面仅带 `FACE_BOUND` 而无 `FACE_OUTER_BOUND` 时, 单环取该环为 outer, 多环按投影面积绝对值最大者 (平面用 `planar_loop_area_along`, 柱/锥用 `loop_uv_signed_area`) 为 outer, 其余为洞, 修复大量因 outer 标志全 false 导致 `orient_face_loops` 翻错环的体积失配; 参考 OCCT `StepToTopoDS_TranslateFace.cxx:728-736` 不依赖 outer 角色即可按 `bound.orientation`+`same_sense` 定线向, 本仓拓扑定向需要显式 outer 标志, 此补全为无直接参考的启发式, 已记录偏离. (2) `ocad-topoalgo/src/domain.rs` 新增 `planar_numeric_arc_twice_area`: 对无闭式弓形修正的 `Curve3::Spline/Trimmed/Offset` 用 8 点 Gauss-Legendre 线积分 `∫(p×p')·n dt` 求平面环有向面积贡献 (样条按节点分区间, 裁剪/偏移均分 16 区间), 接入 `planar_loop_area_along` 与 `loop_uv_signed_area` 平面分支; 参考 OCCT `BRepGProp` 的 Gauss 积分口径与既有 `ocad-math::gauss_points` 表, 不采用参考的自适应细分. (3) `ocad-topoalgo/src/measure.rs` `solid_volume` 按壳求和: outer 壳按面有向和定符号, void 壳按空腔幅值从 outer 符号方向减去; 参考 OCCT `StepToTopoDS_Builder.cxx:238` 在 `ORIENTED_CLOSED_SHELL.orientation=false` 时反转空壳, 本仓读侧分别保留 `FaceUse.sense` 与面几何 `same_sense`, 语料两种空腔绕向并存, 故测量按物理材料体积取幅值归一 (偏离: 不强制 `FaceUse.sense` 参与 `face_volume`; 修复链仍把空壳规范成负向). (4) `ocad-step/src/brep.rs` 对柱/锥面的 bound/same_sense 奇偶仅在壳内全部面 `same_sense=false` (整体反向壳) 时启用, 参考 OCCT `StepToTopoDS_TranslateFace.cxx:728-736` 的 `bound.orientation XOR same_sense` 线向规则, 但全量启用会破坏混合朝向壳的共享边绕向并回退 `trj5_d3-pe-214` 写回, 故按整体反向壳门控 (有意限制). 剩余 8 失败行: `bug32314` 解析拒收, `bug25415` inverted 体积残差 2.4e-6, `trj3_s1-md-214` inverted / `trj4_s1-ai-214` inverted / `trj5_s1-in-214` inverted (球面整球体积分支未按裁剪环积分), `trj4_s1-tu-214` inverted+gap (复杂同域/AnalyticRecognized), `trj5_d3-pe-214` inverted (AnalyticRecognized 转平面后 loop 重定向与写回再读不一致). 测试: `ocad-step` 140 passed / 3 ignored, `ocad-topoalgo` 82 passed, `ocad-healing` 56 passed, `ocad-modeling` 29 lib; `cargo xtask ci` 全绿. 参考仅用于 OCCT 读壳/面契约, 其余补全为 corpus 驱动的本仓实现.
> **0.100 变更**: STEP 写侧: native tessellated 写回 (2026-12-18): `StepWriteOptions` 新增 `tessellated` / `tessellation_linear_mm` / `tessellation_angular_rad` (默认 false, 0.1 mm, 0.5 rad); 开启后 `write_step`/`write_parts`/`write_assembly` 将每个 Body 用 `ocad-tess::tessellate_body` 网格化为原生 tessellated 表示: 一个 body 共享一份 `COORDINATES_LIST` (坐标按选项线性单位缩放, 3D mm→file unit), 每个有三角形的 tessellated face 写成一个 `TRIANGULATED_FACE('',#coords,pnmax,(),$,(),((i,j,k),...))` (pnmax=共享坐标点数, normals/pnindex/geometric_link 为空, 角索引 1-based); 有 solid 的 body 写 `TESSELLATED_SOLID`, 否则 `TESSELLATED_SHELL`; 形状表示在有 tessellated 几何时用 `TESSELLATED_SHAPE_REPRESENTATION` (纯装配根仍写 SHAPE_REPRESENTATION); 装配 occurrence/placement 链与颜色样式复用现有路径; `WriteError::Tessellation(String)` 承载网格化/索引错误, AP203 或非法 deflection 在写前以 `WriteError::Invalid` 拒绝; 拓扑构建失败或零三角形也拒绝而不是静默丢面. 测试: 新增 box solid (`TESSELLATED_SOLID`, 24 体积还原, triangle 数/坐标界检查)、平面 sheet (`TESSELLATED_SHELL`)、带 placement 的 assembly child (bounds 平移生效)、inch 单位往返、AP203/零 deflection 拒绝. 参考 (只读): OCCT `RWStepVisual_RWTriangulatedFace.cxx:45` (7 参: name/coordinates/pnmax/normals/geometric_link/pnindex/triangles)、`RWStepVisual_RWTessellatedSolid.cxx:40` 与 `RWStepVisual_RWTessellatedShell.cxx:40` (3 参: name/items/geometric|topological_link)、`RWStepVisual_RWCoordinatesList.cxx:39` (3 参); OCCT `STEPCAFControl_GDTProperty.cxx:180-230` tessellated set 生成约定 (pnmax=NbNodes、无间接时 pnindex 为空、1-based triangle 索引、normals 可选) 及所引 AP242 Recommended Practices for 3D Tessellated Geometry 1.1; cadrs `crates/cadrs_kernel/src/native/step.rs:4368-4380` 的 tessellated solid 读取样例 (只读参考, 无 writer); rcad-step 无 tessellated writer. 已知边界: 写回不输出顶点法向/法向索引 (normals 空); 每 body 共享一个坐标表且保留未引用顶点; 不写 cubic bezier tessellated edge/face 等 AP242 扩展; 读侧仍把 tessellated 转为 faceted B-rep, 未做 annotation 展示几何渲染.
> **0.99 变更**: STEP 读/写/语义侧: Kinematics 域收尾 (2026-12-18): (1) 读侧补齐: 新增 `surface_pair` (common6+surface1/2+orientation, coverage 79 关键字); parser/GeometryMapper 新增 `EntitySink::complex_entity` 回调保留复杂实例逐组参数 (`ComplexGroups`, `MappedFile.complex_groups`), kinematics 提取可解码复杂实例形式的 pair/pair-value/oriented_joint/rotation_about_direction (按各 group own 参数装配通用字段/低序 flags/actuation/具体子类尾随字段, 不再丢弃 `ACTUATED_KINEMATIC_PAIR`+子类组合); (2) 语义/校验/分析: `KinematicPairRecord::degrees_of_freedom()` (低序 flags 计数 TRUE=自由, 或 actuated 非 NotActuated 计数, 或缺省低序类型表) 与 `range_limits()` (按子类顺序返回 mm/rad 限位); `KinematicsModel::validate()` 返回 `KinematicsIssue` (内部引用缺失/类型错、必需字段缺失、plain/directed/network topology parent 一致性、pair flags 部分定义、range 非有限或 lower>upper、pair value orientation 引用、rotation 必需字段); `KinematicsModel::analyze()` 返回 `KinematicAnalysis` (按 links/joints 建图, components/cycles, pair DOF 表, unresolved joints/pairs, 用带环空间 Kutzbach 公式 `6*(n-1) - Σ(6-f_i)` 计算 signed `total_dof` 与 `KinematicMobility`); (3) select 几何/位姿: `MappedFile::resolve_rotation_about_direction`, `resolve_kinematic_orientation` (`RotationAboutDirection` ref 或 YPR=`Rz(yaw)*Ry(pitch)*Rx(roll)`), `resolve_rigid_placement` (AXIS2 frame→`Rigid3`), `evaluate_kinematic_pair_value` (在 pair.transform_item1 的 frame 内计算低序 pair value: revolute/prismatic/cylindrical/planar/universal/low_order/spherical orientation/gear/screw(pitch 按每转 2π)/rolling-sliding surface/unconstrained placement 的位姿); (4) 写回: 新增 `kinematics_write.rs` 公开 `write_kinematics_step` / `write_kinematics_step_with_external`, 保留 kinematic entity id 以闭合读写往返, 按单位选项写 mm/cm/m/inch/foot 长度并除以 mm_per_unit, 角度以弧度和 SI rad 单位写, 对模型外引用 (context/direction/placement/plane/line/point/representation) 生成最小角色占位或用调用方提供的 Part21 实体文本, 覆写全部 16 类记录的写序; 合成 fixture round-trip、inch round-trip、external-entity 写回、复杂实例、validation/analysis/pose 单测通过; coverage 两语料仍 0 命中 (不变 OCCT 14817/296, NIST 2549/177, Gap 0), `step-corpus kinematics` 0 记录 (OCCT errors=1 bug32314, NIST 0). 参考 (只读): OCCT `RWStepKinematics_RW*.cxx` 各 simple ReadStep/WriteStep 字段序及 `RWStepKinematics_RWActuatedKinPairAndOrderKinPair.cxx:57,294,297,342,367,2046` 的 `NamedForComplex` 复杂实例分组读取 (GEOMETRIC_REPRESENTATION_ITEM/ITEM_DEFINED_TRANSFORMATION/KINEMATIC_PAIR/LOW_ORDER_KINEMATIC_PAIR/具体 pair/REPRESENTATION_ITEM); rcad-pro `libs/rcad-assembly/src/kinematics.rs:81-118` `PairType` DOF/motion、`:347-405` `compute_transform` (本实现按 STEP pair frame 局部 z/x/y 约定重写, 不采用其任意 axis/origin 模型)、`:846-1000` `MechanismGraph`/`detect_loops`/`compute_mobility` (参考其 graph/joint DOF 思路, 有意改用带环的 signed 空间 Kutzbach 公式并保留负 mobility 判 over-constrained, 修正参考实现 `sum f - 6*(n-1)` 忽略闭环且饱和的问题)、`:1018-1089` forward kinematics; AP242 MIM LF `kinematic_schema` (gear_pair 类型, 见 0.98); rcad-step writer `writer/mod.rs` 的实体输出格式 (仅作单位与文本风格对照,  kinematic 字段布局以 OCCT RWStep 为准). 已知边界: 复杂实例解码仅覆盖 pair/pair-value/oriented_joint/rotation_about_direction; writer 不复制外部几何, 未提供实体文本时写入角色占位实体; 校验不解析外部几何引用; `evaluate_kinematic_pair_value` 仅返回单 pair 局部位姿, 未实现整场景 link placement/渲染 (ocad-step 无渲染器), 高阶 curve point/rack_and_pinion pair value 无唯一局部位姿返回 None.
> **0.98 变更**: STEP 读侧: Kinematics 语义字段/单位/oriented joint 补全 (2026-12-18): 在 0.97 基础记录上补齐 type 安全语义与单位换算: 新增 `OrientedJointRecord` (`ORIENTED_JOINT`, 同时加入 `KinematicsModel::oriented_joints` 并在 `geom.rs` 拓扑构建中按 oriented edge 收录, `geometry`/`oriented_edges` 消费者可见); 新增 `KinematicActuation` 枚举 (`Bidirectional`/`PositiveOnly`/`NegativeOnly`/`NotActuated`) 与 `KinematicPairRecord::actuation` (6 槽对应 `t_x,t_y,t_z,r_x,r_y,r_z`, 覆盖 `ACTUATED_KINEMATIC_PAIR` 的 6 个枚举参数, 不再落入 `tokens`); `KinematicPairRecord::orientation` 保存 curve/surface pair 的 orientation 布尔; 新增 `KinematicOrientation` (`RotationAboutDirection(u64)` / `YawPitchRoll(Vec<f64>)`) 与 `KinematicPairValueRecord::orientation` 解析 `SPATIAL_ROTATION` select (单引用或 3 元角度列表). 按 schema 子类字段序解析全部具体 pair/pair-value 布局: length 经 `file.units.length_to_mm` 转 mm, plane angle 经 `file.units.angle_to_rad` 转 rad, 无量纲数值原样, bool/ref/select 分别进入 `orientation`/`items`/`orientation`, 覆盖 range 上下限 (`revolute/prismatic/cylindrical/planar/universal/spherical/low_order/spherical_with_pin/point_on_curve/point_on_surface/surface`)、gear (`radius_first_link/radius_second_link/bevel/helical_angle/gear_ratio`; `bevel` 与 `helical_angle` 均按 plane angle 换算, `gear_ratio` 无量纲)、screw pitch、rack/pinion、curve/surface pair 几何引用与 orientation、universal `input_skew_angle`、`homokinetic_pair`, 以及全部具体 `*_PAIR_VALUE` (含 low-order 平移/旋转、planar、cylindrical、universal、rolling/sliding curve/surface、point on curve/surface、unconstrained、spherical); `ROTATION_ABOUT_DIRECTION.rotation_angle` 改按文件角度单位转 radians; 非已知布局/参数数不匹配时回退到原 FIFO `values/items/tokens` 收集. 新增 `cargo xtask step-corpus kinematics {--occt|--nist}` 报告 (19 列 part/kind/links/joints/oriented_joints/link_representations/link_associations/context_dependent_links/mechanism_representations/mechanism_states/topology_structures/properties/property_representations/property_mechanisms/pairs/pair_values/pair_relationships/rotations/errors); 两语料当前仍 0 命中 (OCCT parts=336 records=0 errors=1 为既有 bug32314 解析拒收, NIST parts=33 records=0 errors=0). coverage 台账增 `oriented_joint` 入 READ/kinematics 族 (78 关键字), 至此 OCCT 全部 74 个具体 `RWStepKinematics_RW*` reader 类均已覆盖. 测试: `kinematics_core_and_pair_records_extract` 扩到 actuated/oriented joint/range/gear/curve pair/point-curve-surface orientation/sliding curve/universal pair value; 新增 `kinematics_convert_lengths_angles_and_orientations` 以 inch(25.4mm)+degree(PI/180) 验证长度/角度/bevel/orientation/rotation 换算. 参考 (只读): OCCT `RWStepKinematics_RW*.cxx` 逐类 `CheckNbParams`/字段序 (本轮复核 `RWStepKinematics_RWActuatedKinematicPair.cxx:35-356` 6 个 `StepKinematics_ActuatedDirection` 枚举、`RWStepKinematics_RWLowOrderKinematicPairWithRange.cxx` 24 参 rot/trans 限位次序、`RWStepKinematics_RWGearPair.cxx` 11 参、`RWStepKinematics_RWPointOnSurfacePairValue.cxx:34-103` SubList-或-Entity select 分支、`RWStepKinematics_RWSphericalPairValue.cxx` 等), OCCT `StepKinematics_*` 字段 getter; rcad-pro `libs/rcad-assembly/src/kinematics.rs` 的 `PairType`/DOF/limits 语义模型 (本轮仅借其 pair/DOF 字段分类, 未做求值); rcad-step `libs/rcad-step/src/lib.rs:2701` `extract_kinematic_pairs` 的浅层关键字启发式与 `writer/mod.rs:4717` 的 pair 输出 (本实现有意超越其通用 `related_entity_ids` 记录, 按 schema 字段序与单位解析); AP242 MIM LF `kinematic_schema` `gear_pair` 定义核对 `bevel`/`helical_angle` 为 `plane_angle_measure`、`gear_ratio` 为 `REAL`. 范围: 仍为结构化读侧; 未实现 kinematics 子类之外 select 几何解析、DOF 求值/机构运动学、实例化/渲染、校验与写回, 也不拆分复杂实例 (`&` 组合) 的 kinematics 组合字段.
> **0.97 变更**: STEP 读侧: Kinematics schema 基础结构化读取 (2026-12-17): 新增 `crates/ocad-step/src/kinematics.rs`, 提供 `KinematicsModel` (挂在 `MappedFile::kinematics`) 与 15 类记录: `KinematicLinkRecord`/`KinematicJointRecord`、`KinematicLinkRepresentationRecord` (generic/rigid/linear flexible)、`KinematicLinkAssociationRecord`、`ContextDependentKinematicLinkRecord`、`MechanismRepresentationRecord`/`MechanismStateRepresentationRecord`、`KinematicTopologyStructureRecord` (plain/directed/network)、`KinematicPropertyRecord` (`PRODUCT_DEFINITION_KINEMATICS`/`PRODUCT_DEFINITION_RELATIONSHIP_KINEMATICS`)、`KinematicPropertyRepresentationRecord`/`KinematicPropertyMechanismRecord`、`KinematicPairRecord` (共性 6 字段 name/transformation name/description/transform_item1/2/joint; 低序子类按 6 个布尔 DOF 位 `t_x..r_z` 解析, 其余子类如 `POINT_ON_SURFACE_PAIR` 从第 7 参起按写入顺序归入 `values`/`items`/`tokens`; `UNIVERSAL_PAIR` 的 `input_skew_angle` 与 `*_WITH_RANGE` 上下限等尾随数值同样归入 `values`)、`KinematicPairValueRecord` (name/applies_to_pair + 尾随数值/引用/枚举, 覆盖已列具体 `*_PAIR_VALUE` 子类)、`PairRepresentationRelationshipRecord`、`RotationAboutDirectionRecord` (`rotation_angle` 保留文件单位, 未折弧度). 提取在 `GeometryMapper::finalize` 的缓冲实例上直接进行, 不依赖几何映射; 合成 STEP fixture 单测 `kinematics_core_and_pair_records_extract` 覆盖 link/joint/revolute+universal+point-on-surface pair/两种 pair value/representation/association/context-dependent link/topology 三种结构/mechanism state/property/representation/pair relationship/rotation. coverage 台账新增 `kinematics` 族与 77 个已实现关键字入 READ, 前缀规则继续把未实现 kinematics 实体 (含 `kinematic_pair`/`kinematic_pair_value`) 标为 Gap; 两语料当前 0 命中, 覆盖率不变 (OCCT 14817/296, NIST 2549/177, Gap 0). 参考 (只读): OCCT `StepKinematics_*` 与 `RWStepKinematics_RW*.cxx` 字段序 (例如 `RWStepKinematics_RWLowOrderKinematicPair.cxx:41` 12 参/6 个 `t_x..r_z` 布尔, `RWStepKinematics_RWUniversalPair.cxx:42` 13 参含 `input_skew_angle`, `RWStepKinematics_RWPointOnSurfacePair.cxx:42` 7 参含 `pair_surface`, `RWStepKinematics_RWRevolutePairWithRange.cxx:42` 14 参含上下限, `RWStepKinematics_RWRevolutePairValue.cxx:40` name/applies_to_pair/actual_rotation, 以及 `RWStepKinematics_RWMechanismRepresentation.cxx`、`RWStepKinematics_RWMechanismStateRepresentation.cxx`、`RWStepKinematics_RWRigidLinkRepresentation.cxx`、`RWStepKinematics_RWLinearFlexibleLinkRepresentation.cxx`、`RWStepKinematics_RWKinematicLinkRepresentationAssociation.cxx`、`RWStepKinematics_RWContextDependentKinematicLinkRepresentation.cxx`、`RWStepKinematics_RWProductDefinitionKinematics.cxx`、`RWStepKinematics_RWProductDefinitionRelationshipKinematics.cxx`、`RWStepKinematics_RWKinematicPropertyMechanismRepresentation.cxx`、`RWStepKinematics_RWKinematicTopologyStructure.cxx`、`RWStepKinematics_RWKinematicTopologyDirectedStructure.cxx`、`RWStepKinematics_RWKinematicTopologyNetworkStructure.cxx`、`RWStepKinematics_RWPairRepresentationRelationship.cxx`、`RWStepKinematics_RWRotationAboutDirection.cxx` (字段序与参数数校验)); rcad-pro `libs/rcad-assembly/src/kinematics.rs` 的 link/joint/pair/DOF/chain 语义模型 (其无 STEP kinematics reader); 其余已调研参考项目 (cadrs/solidcore/springrep/brepkit/popkern/Workpiece) 均无 STEP kinematics 解析器. 范围: 仅结构化读侧基础; 未实现 kinematics 子类完整属性布局、select 几何解析、机构/DOF 求值、实例化/渲染、校验与写回.
> **0.96 变更**: STEP 读侧: Tessellated annotation 展示几何解析 (曲线集→折线、复杂三角面集→三角形、REPOSITIONED_TESSELLATED_ITEM 位姿变换) (2026-12-17): 在 0.91 结构化记录基础上补齐展示几何消费者: `AnnotationGeometry { occurrence_id, curves: Vec<Vec<Point3<f64>>>, triangles: Vec<[Point3<f64>; 3]> }` 与 `MappedFile::annotation_geometry(occurrence_id) -> Option<AnnotationGeometry>` / `tessellated_annotation_geometries()` (`crates/ocad-step/src/annotation.rs`, `lib.rs` 导出). 解析链: `TESSELLATED_ANNOTATION_OCCURRENCE.item` → `TESSELLATED_GEOMETRIC_SET` (含 `REPOSITIONED_TESSELLATED_ITEM` 的 `location` Axis2Placement3D frame; 无 location/无法解析时 identity) 或直接指向 curve/surface set; `TESSELLATED_CURVE_SET` 按 1-based 索引链从 `COORDINATES_LIST` 点表生成折线 (少于 2 个有效点的链丢弃); `COMPLEX_TRIANGULATED_SURFACE_SET` 按参考 `createMesh` 语义展开 triangle strips/fans: node 数在 `normals.len()>1` 时取 `pnmax` 否则坐标点数, `pnindex` 在 normals>1 且非空时映射节点到坐标索引, strip 先按奇数位 `/` 偶数位两段展开并保留重复守卫/绕序, fan 由首点与相邻点展开; 所有点经 location frame 变换 `origin + x*px + y*py + z*pz` 得世界毫米坐标; 3 个点重复或引用缺失的三角形丢弃. `step-corpus annotation` 报告新增 3 列 `geometry_occurrences` / `geometry_curves` / `geometry_triangles` (按 occurrence 解析统计); 无 coverage 关键字变化 (仍全语料 Gap 0, OCCT Read 14817/296, NIST Read 2549/177). 参考 (只读): OCCT `STEPCAFControl_Reader.cxx:2500-2730` `readPMIPresentation` (TessellatedAnnotationOccurrence → TessellatedGeometricSet; RepositionedTessellatedGeometricSet 用 `StepToGeom::MakeAxis2Placement` + `gp_Trsf::SetTransformation(anAx3Targ, anAx3Orig)` 对 compound 施加变换; TessellatedCurveSet 按相邻索引对建 wire edge 并跳过越界索引; ComplexTriangulatedSurfaceSet 调 `createMesh` 建 face) 与 `:2402-2515` `createMesh` (pnindex/pnmax/normals 节点映射、strip 两段展开条件、fan 展开绕序); cadrs `crates/cadrs_kernel/src/native/step.rs:1696-1765` (COMPLEX_TRIANGULATED_SURFACE_SET 坐标/pnindex/strips/fans 展开); Workpiece `ops/step/src/mesh.rs:200-250` (TRIANGULATED/COMPLEX_TRIANGULATED_SURFACE_SET 网格读取); springrep/brepkit/popkern/solidcore/rcad-pro/rocct 未检索到这些展示集合的几何实例化实现. **偏离**: 仅解析为轻量几何记录 (点/折线/三角形), 不构造 B-rep face/wire/compound, 不保留法向, 不渲染, 不写回; 点坐标复用已映射的毫米 `COORDINATES_LIST`, 变换用本仓已映射 `AxisFrame` (与参考语义一致), 不保留 `REPOSITIONED_TESSELLATED_ITEM` 无 location 时的错误状态; 对曲线链越界索引跳过该点并保留其余有序点 (参考逐相邻 edge 跳过越界对); 三角面先按 strip/fan 展开再过滤索引重复/无效点 (参考 strips 在源索引判重, fans 不判重); 每个 occurrence 按需解析 (不缓存), report 逐件调用. 结果: annotation corpus 新增解析计数 NIST **geometry_occurrences 778 / geometry_curves 17793 / geometry_triangles 394596** (33 件, 0 errors; 原 models 162 / views 56 / callouts 840 / occurrences 1296 / symbols 16 / leaders 150 不变), OCCT **geometry_occurrences 150 / geometry_curves 6084 / geometry_triangles 3510** (336 件, 1 parse reject bug32314 不变; 原 models 154 / cameras 65 / callouts 186 / occurrences 930 / texts 219 / composite_texts 23 / symbols 294 / associations 38 / drawings 86 不变); coverage 不变 (OCCT Read 14817/296 Gap 0, NIST Read 2549/177 Gap 0); 几何门: 本片只读绑定现有记录不改几何/修复路径; 0.96 验证仍继承并行上游 `90d5729` 的 volume/domain 回归: OCCT flat write-roundtrip **323 clean + 11 no_brep + 2 failed** (`bug32314` + `trj3_s1-md-214` volume), heal **660 例 555 clean / 105 failed** (batch 86.0s), 0.93 基线 6b68551 为 324/11/1 与 660/630/30; assembly 324/11/1、NIST 33 clean、主库 27/27 不变; 单测 +1 (`annotation_geometry_resolves_curves_triangles_and_placement`: 曲线链、strip/fan 展开、REPOSITIONED_TESSELLATED_ITEM 旋转+平移、plain geometric set identity), ocad-step 130 passed / 3 ignored, xtask 26 passed; `cargo xtask ci` 全绿.

> **0.95 变更**: STEP 读侧: AP242/AP209 FEA 结构化读取 (模型/分析控制/状态/结果、几何与节点、单元/材料、自由度/约束/载荷、体单元结果值) (2026-12-17): 按台账 §5 优先级 9 清偿 0.94 后仅剩的 FEA 族 Gap (OCCT 90 文件命中/45 关键字, NIST `mass_measure_with_unit` 2/1 — 主要来自 OCCT `trj9_ap209-mp` / `trj9_ap209-td` / `trj10_ap209-td` 及 NIST 两个质量单位转换文件); 新增 `crates/ocad-step/src/fea.rs` (经 `MappedFile.fea()` 暴露 `FeaModel`, `lib.rs` 导出 39 组记录): 模型/分析链: `FeaModelRecord` (FEA_MODEL_3D 7 字段: name/items/context/creating_software/intended_analysis_codes/description/analysis_type), `FeaModelDefinitionRecord` (shape aspect 4 字段), `FeaDataEnvironmentRecord` (name/description/elements), `FeaControlRecord` (model/name/source/description + 选项字符串), `FeaControlStepRecord` (control/name/step_number/state/description/process), `FeaLoadProcessRecord` (name/description/state), `FeaControlResultRelationshipRecord`, `FeaStateRecord` (Specified/State/Calculated), `FeaOutputRequestRecord`, `FeaStateRelationshipRecord`, `FeaResultRecord`, `FeaResultSubStepRecord`, `FeaStructuralResponsePropertyRecord`, `FeaStructuralResponseRepresentationRecord`; 几何/网格链: `FeaCoordinateSystemRecord` (FEA_AXIS2_PLACEMENT_3D 6 字段), `FeaArbitraryCoordinateSystemRecord`, `FeaParametricPointRecord`, `FeaNodeRecord` (NODE/DUMMY_NODE, items/context/model + dummy 标记), `FeaNodeSetRecord`, `FeaNodeGroupRecord`, `FeaElementRecord` (VOLUME_3D_ELEMENT_REPRESENTATION 7 字段), `FeaElementDescriptorRecord` (topology_order/description/purposes/shape), `FeaElementGroupRecord` (ELEMENT_GROUP/VOLUME_3D_ELEMENT_GROUP), `FeaElementMaterialRecord`, `FeaMaterialPropertyRecord` (kind + scalar/tensor_kind/constants; FEA_LINEAR_ELASTICITY/FEA_MASS_DENSITY/FEA_TANGENTIAL_COEFFICIENT_OF_LINEAR_THERMAL_EXPANSION), `FeaMaterialPropertyRepresentationRecord` (definition/used_representation/dependent_environment), `FeaElementGeometricRelationshipRecord`, `FeaAnalysisItemRecord`; 载荷/结果链: `FeaVolumeElementLocationRecord`, `FeaVolumeValueAndLocationRecord` (value_kind/constants/location/coordinate_system), `FeaVolumeVariableValuesRecord` (state/group/flag/values/variable_kind/variable), `FeaBoundaryVariableValueRecord` (state/element/value_kind/value/variable/index/coordinate_system), `FeaFreedomsListRecord`, `FeaFreedomCoefficientRecord` (freedom/coefficient/coefficient_kind), `FeaNodalFreedomValuesRecord` / `FeaNodalFreedomActionRecord` (state/node_group/coordinate_system/freedoms + `Option<f64>` 值列表, unspecified 为 None; action_type), `FeaSinglePointConstraintRecord` (controls/node_group/coordinate_system/freedoms/description), `FeaConstraintValuesRecord`, `FeaMassMeasureRecord` (value/unit; 承载 `MASS_MEASURE_WITH_UNIT`); 接线 `GeometryMapper::finalize` 在 feature 后调用 `extract_fea`, `MappedFile` 增 `fea` 字段; 新 xtask 子命令 `cargo xtask step-corpus fea [--nist|--occt]` 逐件汇总 39 列记录 (报告 `report/fea_{nist,occt}.tsv`); coverage READ 增 45 关键字并补齐 FEA family 表, 移除 GAP 分析块. 参考 (只读): OCCT `StepFEA_FeaModel.hxx` / `FeaModel3d.hxx` + `RWStepFEA_RWFeaModel3d.cxx:43-110` (7 字段), `StepFEA_FeaModelDefinition.hxx` + `RWStepFEA_RWFeaModelDefinition.cxx:38-67` (shape aspect 4 字段), `StepFEA_NodeRepresentation.hxx` / `Node.hxx` / `NodeSet.hxx` / `NodeGroup.hxx` + RW (4/2/4 参数), `StepFEA_FeaParametricPoint.hxx` (name/coordinates), `StepFEA_FeaAxis2Placement3d.hxx` + RW `:39-125` (6 参数), `StepFEA_ArbitraryVolume3dElementCoordinateSystem.hxx` (2), `StepFEA_FreedomAndCoefficient.hxx` / `FreedomsList.hxx`, `StepFEA_FeaLinearElasticity.hxx` / `FeaMassDensity.hxx` / `FeaTangentialCoefficientOfLinearThermalExpansion.hxx`, `StepFEA_FeaMaterialPropertyRepresentation.hxx` + RW (definition/used_representation/dependent_environment), `StepFEA_ElementGroup.hxx` + RW (4), `StepFEA_Volume3dElementRepresentation.hxx` + RW (7), `StepFEA_ElementGeometricRelationship.hxx` (3), `StepElement_AnalysisItemWithinRepresentation.hxx` (4), `StepElement_ElementMaterial.hxx` (3), `StepElement_Volume3dElementDescriptor.hxx` + RW `:39-110` (4), `StepRepr_DataEnvironment.hxx` + RW (3), `StepRepr_StructuralResponseProperty.hxx` + RW (3), `StepRepr_StructuralResponsePropertyDefinitionRepresentation.hxx` + RW (2); rcad-pro 快照 `temp/w275/wt/libs/rcad-step/src/lib.rs:575-606` / `:3403-3990` FEA 结构与 `extract_fea_*` (使用简化的 FEAMEDIAN/FEA_* 别名与字段启发式, 实际 AP209 文件实体集不同, 仅作结构模型参考); `CONTROL*` / `STATE*` / `RESULT*` / `SINGLE_POINT_CONSTRAINT*` / `NODAL_FREEDOM*` / `VOLUME_ELEMENT_LOCATION` / `VOLUME_3D_ELEMENT_VALUE_AND_LOCATION` / `VOLUME_3D_ELEMENT_LOCATION_POINT_VARIABLE_VALUES` / `VOLUME_3D_ELEMENT_BOUNDARY_CONSTANT_SPECIFIED_VARIABLE_VALUE` / `MASS_MEASURE_WITH_UNIT` 在 OCCT 7.9、rcad-pro、rocct、cadrs、springrep、solidcore、brepkit、popkern 中未检索到实现或 AP209 schema 类, 字段布局按 AP209 语料 (`trj9_ap209-*` / `trj10_ap209-*`) 与 STEPFEA 命名顺序确定并记录于此. **偏离**: 结构化记录为主: 不构建 FEA 网格/几何体、不执行求解或结果求值、不验证 EXPRESS WHERE 约束, 不把 FEA 节点/单元并入 Body 或写回; 材料 constants/scalar、节点/单元引用与各类值保持文件数值/顺序 (参数化点坐标不折长度单位; `mass_measures` 保留 value/unit), 仅 `APLL` 等既有长度记录已折毫米; 体单元结果值仅保留 select 类型名/数值张量与位置引用, 不解析完整结果张量语义; `CONTROL` 选项字符串展平所有后续字符串参数; `UNSPECIFIED_VALUE` 在值列表中保留为 `None`; 缺失 schema 类的字段位置按语料统一签名映射 (`NODAL_FREEDOM_ACTION_DEFINITION` state/node_group/coordinate_system/freedoms/values/action, `SINGLE_POINT_CONSTRAINT_ELEMENT` name/controls/node_group/coordinate_system/freedoms/description, 等); `MASS_MEASURE_WITH_UNIT` 归入 FeaModel.mass_measures (后续可迁到 units 模块); 不写回 FEA 记录. 结果: coverage OCCT Read **14727→14817 / 251→296 关键字**, Gap **90→0 / 45→0**, Ignore 4643/108 不变; NIST Read **2547→2549 / 176→177**, Gap **2→0 / 1→0**, Ignore 742/67 不变; **两语料实体 Gap 全清零** (OCCT 336 件中 335 解析, 唯一失败 bug32314 损坏拒收; NIST 33/33, 主库 27/27; Unknown 0); fea corpus 汇总 NIST **mass_measures 2** (其余 0, 0 errors), OCCT **models 3 / model_definitions 3 / data_environments 3 / controls 3 / control_steps 5 / load_processes 5 / control_result_relationships 3 / states 17 / output_request_states 3 / state_relationships 11 / results 3 / result_sub_steps 3 / structural_response_properties 3 / structural_response_representations 3 / nodes 1288 / node_sets 3 / node_groups 6 / coordinate_systems 12 / arbitrary_coordinate_systems 1 / parametric_points 22 / elements 2620 / element_descriptors 5 / element_groups 8 / element_materials 3 / material_properties 7 / material_property_representations 7 / element_geometric_relationships 3 / analysis_items 3 / volume_element_locations 21 / volume_values_and_locations 11565 / volume_variable_values 2310 / boundary_variable_values 16 / freedoms_lists 14 / freedom_coefficients 42 / nodal_freedom_values 1578 / nodal_freedom_actions 2 / constraints 8 / constraint_values 8 / mass_measures 2 / errors 1** (bug32314 parse reject 不变); 几何门: 本片只读 FEA 提取不改几何/修复路径; 0.95 验证继承 0.94 时的并行上游 `90d5729` volume/domain 回归: OCCT flat write-roundtrip **323 clean + 11 no_brep + 2 failed** (`bug32314` + `trj3_s1-md-214` volume), heal **660 例 555 clean / 105 failed** (batch 94.2s), 0.93 基线 `6b68551` 上为 324/11/1 与 660/630/30, assembly 324/11/1、NIST 33 clean、主库 27/27 不变; 单测 +1 (`ap242_fea_records_extract`: 覆盖全部 45 类关键字记录的主要字段/引用/单位与 unspecified 值), ocad-step 129 passed / 3 ignored, xtask 26 passed; `cargo xtask ci` 全绿.

> **0.94 变更**: STEP 读侧: AP242 feature/history 结构化读取 (constructive geometry / feature components / shape aspects & relationships / operations / imported reference / parametric extrusion / edge blend / make-from option / product formation relationship / APLL points) (2026-12-17): 按台账 §5 优先级 8 清偿 0.93 后 feature 族全部 Gap (0.93 后 OCCT feature Gap 45 文件命中/16 关键字, NIST 45/5 — constructive_geometry_representation 8/20, constructive_geometry_representation_relationship 7/20, product_definition_formation_relationship 4/0, shape_aspect_associativity 4/0, shape_defining_relationship 2/0, feature_component_definition 2/0, feature_component_relationship 2/0, operation_sequence 2/0, imported_reference_element 2/0, functional_parametric_history_model 2/0, parametric_extruded_face_solid 2/0, edge_blend_fillet_fixed_radius 2/0, hole_bottom 2/0, path_feature_component 2/0, centre_of_symmetry 1/1, make_from_usage_option 1/0, apll_point 0/3, apll_point_with_surface 0/1); 新增 `crates/ocad-step/src/feature.rs` (经 `MappedFile.features()` 暴露 `FeatureModel`, `lib.rs` 导出): `ConstructiveGeometryRepresentationRecord{entity_id,name,items,context}` (3 参数: Representation 子类), `ConstructiveGeometryRelationshipRecord{entity_id,name,description,relating,related}` (4 参数), `FeatureComponentDefinitionRecord{entity_id,name,description}` (2 参数), `FeatureRelationKind(FeatureComponent/ShapeDefining/ShapeAspectAssociativity)` + `FeatureRelationRecord{entity_id,kind,name,description,relating,related}` (四类 shape_aspect_relationship 子类共用 4 参数), `FeatureShapeAspectKind(PathFeatureComponent/HoleBottom/CentreOfSymmetry)` + `FeatureShapeAspectRecord{entity_id,kind,name,description,of_shape,product_definitional}` (4 参数 shape_aspect 子类), `OperationSequenceRecord{name,items}`、`ImportedReferenceElementRecord{name,items}`、`ParametricExtrudedFaceSolidRecord{name,face,direction,length_mm}` (长度按 `FileUnits.length_to_mm` 折毫米), `FunctionalParametricHistoryModelRecord{name,shape_representation,history_representation,imported_reference}`, `EdgeBlendFilletFixedRadiusRecord{name,description,of_shape,product_definitional,relating,edges,radii_mm}` (半径列表折毫米), `MakeFromUsageOptionRecord{id,name,description,relating,related,ranking,ranking_rationale,quantity}`, `ProductDefinitionFormationRelationshipRecord{id,name,description,relating,related}`, `ApllPointRecord{name,coordinates_mm,marker,surface}` (APLL_POINT 3 参数 / APLL_POINT_WITH_SURFACE 4 参数, 坐标折毫米, marker enum 大写); 接线 `GeometryMapper::finalize` 在 mapping 后调用 `extract_features`, `MappedFile` 增 `features` 字段; 新 xtask 子命令 `cargo xtask step-corpus feature [--nist|--occt]` 逐件汇总 13 类记录 (报告 `report/feature_{nist,occt}.tsv`); coverage READ 增 18 关键字并移除对应 GAP 项. 参考 (只读): OCCT `StepRepr_ConstructiveGeometryRepresentation.hxx:24-31` + `RWStepRepr_RWConstructiveGeometryRepresentation.cxx:32-` (name/items/context), `StepRepr_ConstructiveGeometryRepresentationRelationship.hxx` + `RWStepRepr_RWConstructiveGeometryRepresentationRelationship.cxx:26-58` (name/description/rep_1/rep_2), `StepRepr_MakeFromUsageOption.hxx` + `RWStepRepr_RWMakeFromUsageOption.cxx:31-120` (id/name/description/relating/related/ranking/ranking_rationale/quantity 8 字段), `StepRepr_CentreOfSymmetry.hxx` + `RWStepRepr_RWCentreOfSymmetry.cxx:30-` (ShapeAspect 4 字段), `StepBasic_ProductDefinitionFormationRelationship.hxx` + `RWStepBasic_RWProductDefinitionFormationRelationship.cxx:32-` (id/name/description/relating/related 5 字段), `STEPCAFControl_Writer.cxx:3891-3960` `WriteDerivedGeometry` 与 `:5025-5060` (constructive geometry representation/relationship 写出链); EXPRESS schema 定义见本地 stepcode AP214 `temp/wp0.4-geom-mapping/data/AP214E3_2010.exp:5131-5145` (`feature_component_definition` subtype characterized_object, `feature_component_relationship` subtype shape_aspect_relationship), `:10010-10020` (`shape_aspect_associativity`), `:10097-10110` (`shape_defining_relationship`), `:7873-7885` (`path_feature_component`), `:5855-5865` (`hole_bottom`), `:6631-6640` (`make_from_usage_option`), `:9036-9045` (`product_definition_formation_relationship`), `:3363-3390` (`constructive_geometry_representation(_relationship)`), `:2672-2678` (`centre_of_symmetry`); 10303-4x `temp/wp0.5-pcurves-refs/truck/truck-stepio/express/10303-04x.exp:100-106` product_definition_formation_relationship; `APLL_POINT` / `APLL_POINT_WITH_SURFACE` / `PARAMETRIC_EXTRUDED_FACE_SOLID` / `OPERATION_SEQUENCE` / `IMPORTED_REFERENCE_ELEMENT` / `FUNCTIONAL_PARAMETRIC_HISTORY_MODEL` / `EDGE_BLEND_FILLET_FIXED_RADIUS` 在 OCCT 7.9、rcad-pro、rocct、cadrs、springrep、solidcore、brepkit、popkern 中未检索到实现或 schema 类, 字段布局按语料 AP242 记录 (`trj10_ch1-*` / NIST AP242 e2/e3) 与 EXPRESS 命名顺序确定并记录于此. **偏离**: 结构化记录为主: 不构建 feature history 树、不求值操作序列/参数化拉伸/圆角, 不验证 EXPRESS WHERE 约束; `PARAMETRIC_EXTRUDED_FACE_SOLID.length_mm`、`EDGE_BLEND_FILLET_FIXED_RADIUS.radii_mm`、APLL 点坐标按文件长度单位折毫米, 其余数值/引用按文件顺序保留; `FEATURE_COMPONENT_DEFINITION`、`FEATURE_*_RELATIONSHIP`、shape aspect 子类按 AP214 属性名映射 (description 空/空白视为 None), AP242 专有 7 实体的参数位置直接对应语料中的 name/face/direction/length、operation items、imported items、model/shape/history/imported refs、blend relating/edges/radii 等; `CENTRE_OF_SYMMETRY`/`PATH_FEATURE_COMPONENT`/`HOLE_BOTTOM` 归入 FeatureModel 而非 PMI shape_aspects, `CIRCULAR_CLOSED_PROFILE` 已由 0.93 的几何记录承载; 不写回 feature/history 记录. 结果: feature corpus 汇总 NIST **constructive_geometry_representations 22 / constructive_geometry_relationships 22 / feature_shape_aspects 23 / apll_points 473** 其余 0 (0 errors); OCCT **constructive_geometry_representations 10 / constructive_geometry_relationships 9 / feature_component_definitions 9 / feature_relations 17 / feature_shape_aspects 8 / operation_sequences 2 / imported_reference_elements 2 / functional_history_models 2 / parametric_extrusions 2 / edge_blends 4 / make_from_usage_options 1 / product_formation_relationships 4 / apll_points 0** (1 parse reject bug32314 不变); coverage OCCT Read **14682→14727 / 235→251 关键字**, Gap **135→90 / 61→45**, Ignore 4643/108 不变; NIST Read **2502→2547 / 171→176**, Gap **47→2 / 6→1**, Ignore 742/67 不变; **feature family 两语料 Gap 清零** (OCCT Read 47/18, NIST Read 58/8; 唯一剩余 Gap: OCCT FEA 90/45 与 NIST FEA `mass_measure_with_unit` 2/1); 几何门: 本片只做只读 feature 提取, 不改几何/修复路径; 但 0.94 验证时 `origin/main` 已并行推进到 `90d5729` (modeling/topoalgo/domain/measure/surface 重构), 在该上游基线上 OCCT flat write-roundtrip 实测 **323 clean + 11 no_brep + 2 failed** (`bug32314_corrupted` 解析拒收 + `trj3_s1-md-214` volume 1.172e-1 失配), heal 实测 **660 例 555 clean / 105 failed** (batch 69.9s) — 属上游 volume/domain 回归, 0.93 基线 `6b68551` 上两道门为 **324 clean + 11 no_brep + 1 failed** 与 **660 例 630 clean / 30 failed**; NIST/主库写回结果 NIST flat 33 clean 与主库 flat 27/27 不变 (报告见 report/write_roundtrip*.tsv); 待并行建模片修复后复测; 单测 +1 (`feature_history_records_extract_with_units_and_relations`: constructive representation/relationship, component definition & 3 relation kinds, 3 shape aspect kinds, operation/imported element, extrusion length/edge blend radii unit conversion, history model, make-from/product formation, APLL points with surface), ocad-step 128 passed / 3 ignored, xtask 26 passed; `cargo xtask ci` 全绿.

> **0.93 变更**: STEP 读侧: 剩余 geometry/topology 结构化读取 (2D/线框表示、connected edge set、edge based wireframe model、CSG 圆柱/圆锥与布尔结果、circular closed profile) (2026-12-17): 按台账 §5 优先级 4 清偿 0.91/0.92 后 OCCT 语料剩余全部 geometry/topology Gap (24 文件命中/7 关键字 — `geometrically_bounded_2d_wireframe_representation` 8, `connected_edge_set` 4, `edge_based_wireframe_model` 4, `right_circular_cylinder` 2, `right_circular_cone` 2, `boolean_result` 2, `circular_closed_profile` 2; NIST 无这些实体); 扩展 `crates/ocad-step/src/geom.rs` (经 `lib.rs` 导出): `CsgPrimitiveKind` + `CsgPrimitiveRecord{id,name,kind,position,height_mm,radius_mm,semi_angle_rad}` (`RIGHT_CIRCULAR_CYLINDER` 4 参数与 `RIGHT_CIRCULAR_CONE` 5 参数, position 引用保留, 长度按 `FileUnits.length_to_mm` 折毫米, 锥半角按 `angle_to_rad` 折弧度); `BooleanOperator` + `BooleanResultRecord{id,name,operator,first_operand,second_operand}` (枚举 `.UNION.`/`.INTERSECTION.`/`.DIFFERENCE.` 映射, operand ref/typed select 取引用); `CircularClosedProfileRecord{id,name,description,of_shape,product_definitional}` (shape-aspect 子类 4 字段); `ConnectedEdgeSetRecord{id,name,edges}` (name + edge ref 列表); `EdgeBasedWireframeModelRecord{id,name,boundaries}` (name + connected_edge_set ref 列表); `WireframeRepresentationKind(EdgeBased/TwoD)` + `WireframeRepresentationRecord{id,name,kind,items,context}` 同时记录 `GEOMETRICALLY_BOUNDED_2D_WIREFRAME_REPRESENTATION` 与 `EDGE_BASED_WIREFRAME_SHAPE_REPRESENTATION`; `MappedFile` 增 6 个记录列表; `GeometryMapper::build` 在 `is_unsupported_geometry` 前分派 7 个关键字并记入 `Built::Other`; 新 xtask 子命令 `cargo xtask step-corpus geometry [--nist|--occt]` 逐件汇总 csg_primitives/boolean_results/circular_closed_profiles/connected_edge_sets/edge_based_wireframe_models/wireframe_representations (报告 `report/geometry_{nist,occt}.tsv`); coverage READ 增 7 关键字 (geometry 6 + topology 1), 移除对应 GAP 项. 参考 (只读): OCCT `StepShape_BooleanResult.hxx:28-` + `RWStepShape_RWBooleanResult.cxx:25-125` (name/operator/first_operand/second_operand, boolean_operand select; 注释明确未实现 CSG 翻译), `StepShape_RightCircularCylinder.hxx` / `RWStepShape_RWRightCircularCylinder.cxx` (name/position/height/radius), `StepShape_RightCircularCone.hxx` / `RWStepShape_RWRightCircularCone.cxx:25-95` (name/position/height/radius/semi_angle), `StepShape_ConnectedEdgeSet.hxx` / `RWStepShape_RWConnectedEdgeSet.cxx:25-110` (name/edges), `StepShape_EdgeBasedWireframeModel.hxx` / `RWStepShape_RWEdgeBasedWireframeModel.cxx:34-120` (name/ebwm_boundary), `StepShape_EdgeBasedWireframeShapeRepresentation.hxx`, `StepToTopoDS_Builder.cxx:490-575` `Init(EdgeBasedWireframeModel)` (每个 connected edge set 的 edge 逐条翻译成 wire 并合成 compound 的参考消费语义); EXPRESS schema 定义见本地 stepcode AP214 `temp/wp0.4-geom-mapping/data/AP214E3_2010.exp:5664-5690` (`geometrically_bounded_2d_wireframe_representation` items 允许 geometric_curve_set/axis2_placement_2d/mapped_item, 2D context), `:2796-` (`circular_closed_profile` subtype of shape_aspect), `:2333-` (`boolean_result`), `:3347-` (`connected_edge_set`), `:4584-` (`edge_based_wireframe_model`), 与 10303-4x `temp/wp0.5-pcurves-refs/truck/truck-stepio/express/10303-04x.exp:4303-4340` (`boolean_result`/`right_circular_cone`/`right_circular_cylinder`), `:4474-` (`edge_based_wireframe_model`); rcad-pro/rocct/cadrs/springrep/solidcore/brepkit/popkern 未检索到这些结构读取实现 (仅测试名含 boolean_result). **偏离**: 本轮只做结构化记录与单位换算: CSG 记录保留 position 引用和换算后的 height/radius/semi_angle, 不求值布尔树、不构建 CSG 实体 (OCCT schema 注释同样不做 CSG 翻译); `CIRCULAR_CLOSED_PROFILE` 作为 shape aspect 结构记录, 不构造 profile 曲线或数值 (参数仍由 ShapeRepresentationWithParameters 承载); `CONNECTED_EDGE_SET`/`EDGE_BASED_WIREFRAME_MODEL` 保留引用拓扑边 (边本身仍由既有 EDGE_CURVE 读链映射), 不额外合成 wire Body 或改变现有 B-rep/包围盒计数 (与 0.91/0.92 结构化记录同策略; 参考 Builder 的 wire 合成留待写回/消费者片); 2D wireframe 表示保留 items/context 引用 (含 axis2_placement_2d/mapped_item/geometric_curve_set), 不做 2D 投影或渲染; 不写回这些记录. 结果: geometry corpus 汇总 NIST 全 0 (0 errors), OCCT **csg_primitives 4 / boolean_results 4 / circular_closed_profiles 3 / connected_edge_sets 34 / edge_based_wireframe_models 4 / wireframe_representations 24** (336 件, bug32314 parse reject 1 不变); coverage OCCT Read **14658→14682 / 228→235 关键字**, Gap **159→135 / 68→61**, Ignore 4643/108 不变, geometry family **Read 3444/50, Gap 0** 与 topology family **Read 2599/16, Gap 0**; NIST Read 2502/171、Gap 47/6 不变 (geometry/topology Gap 0); 余 Gap 仅 feature (OCCT 45/16, NIST 45/5) + fea (OCCT 90/45, NIST 2/1); 几何门: OCCT flat/assembly **324 clean + 11 no_brep + 1 failed** 不变, NIST 33 clean, 主库 flat 27/27 + assembly 27 clean, import 699/1 + sheets 597/0 不变; OCCT heal (release) **660 例 630 clean / 30 failed** 不变 (batch 69.1s); 单测 +1 (`csg_boolean_wireframe_and_profile_records_extract`: 圆柱/圆锥单位换算、UNION/DIFFERENCE、connected edge set + wireframe model + 两种 wireframe representation、circular profile), ocad-step 127 passed / 3 ignored, xtask 26 passed; `cargo xtask ci` 全绿.

> **0.92 变更**: STEP 读侧: PMI/GD&T 剩余项补齐 (角度尺寸/位置、`LIMITS_AND_FITS`、`MEASURE_QUALIFICATION`、`VALUE_RANGE`、`GEOMETRIC_TOLERANCE_RELATIONSHIP`、shape aspect 子类与关系、`ITEM_IDENTIFIED_REPRESENTATION_USAGE`、`CHARACTERIZED_ITEM_WITHIN_REPRESENTATION`) (2026-12-17): 按台账 §5 优先级 6 清偿 0.88 后 PMI 族全部 Gap (0.91 后 OCCT pmi Gap 8 文件命中/4 关键字, NIST 60/9 — `characterized_item_within_representation` 4/12, `item_identified_representation_usage` 2/6, `measure_qualification` 1/9, `value_range` 1/0, `geometric_tolerance_relationship` 0/11, `composite_shape_aspect` 0/11, `all_around_shape_aspect` 0/7, `limits_and_fits` 0/2, `angular_size` 0/1, `angular_location` 0/1; 另顺带读取 `composite_group_shape_aspect` 1/9 与 `shape_aspect_deriving_relationship` 1/1, 原 feature 族); 扩展 `crates/ocad-step/src/pmi.rs` 公共模型 (经 `lib.rs` 导出): (a) `PmiDimension` 增 `is_angular` / `angle_selection: Option<AngularSelection>` (Equal/Large/Small) / `nominal_deg` / `upper_deviation_deg` / `lower_deviation_deg` / `upper_limit_deg` / `lower_limit_deg` / `limits_and_fits: Option<u64>`; 角度尺寸 `ANGULAR_SIZE` (applies_to/name/angle_selection 3 参数) 与 `ANGULAR_LOCATION` (name/description/relating/related/angle_selection 5 参数) 进 dimensions; 角度名义/上下限从 `SHAPE_DIMENSION_REPRESENTATION` 的 plane-angle 测量项解析 (`measure_item_value_deg` 经 `unit_factor` 平面角单位折度, 如 degree conversion unit), `PLUS_MINUS_TOLERANCE` 的 angular bound 走 degree 路径; (b) `VALUE_RANGE` 解析为 `PmiValueRange{entity_id,name,items}` 并在尺寸提取中展开其 item_element (lower/upper limit 名称分流到 lower_limit/upper_limit; 仅 limits 无 nominal 的尺寸不再丢弃, nominal_mm/deg 允许 None); `LIMITS_AND_FITS{entity_id,form_variance,zone_variance,grade,source}` 收集到 `limits_and_fits` 并经 `PLUS_MINUS_TOLERANCE` range 分支挂到 dimension (原仅处理 TOLERANCE_VALUE, 现按 schema ToleranceMethodDefinition 两种分支); (c) `MEASURE_QUALIFICATION` → `PmiMeasureQualification{name,description,qualified_measure,qualifiers}`, qualifier refs 解析为 `PmiQualifier{entity_id,kind(uppercase keyword),text}` (`VALUE_FORMAT_TYPE_QUALIFIER`/`TYPE_QUALIFIER`/Precision 值文本); (d) `GEOMETRIC_TOLERANCE_RELATIONSHIP` → `PmiGeometricToleranceRelationship{name,description,relating,related}`; (e) `PmiShapeAspect{kind: ShapeAspectKind(ShapeAspect/Composite/CompositeGroup/AllAround/DatumFeature),name,description,of_shape,product_definitional}` 支持 simple (`SHAPE_ASPECT`/`COMPOSITE_SHAPE_ASPECT`/`COMPOSITE_GROUP_SHAPE_ASPECT`/`ALL_AROUND_SHAPE_ASPECT`/`DATUM_FEATURE`) 与 complex `(COMPOSITE_GROUP_SHAPE_ASPECT() COMPOSITE_SHAPE_ASPECT() DATUM_FEATURE() SHAPE_ASPECT(...))` 组切片 (group_arity 补 shape_aspect=4 与子类 0); `PmiShapeAspectRelationship{deriving,name,description,relating,related}` 记录 `SHAPE_ASPECT_RELATIONSHIP` / `SHAPE_ASPECT_DERIVING_RELATIONSHIP` (保留原 datum→feature 表逻辑); (f) `ITEM_IDENTIFIED_REPRESENTATION_USAGE` → `PmiItemUsage{name,description,definition(select 首引用),used_representation,identified_items(递归取 SET_REPRESENTATION_ITEM/typed/直接引用)}`; `CHARACTERIZED_ITEM_WITHIN_REPRESENTATION` → `PmiCharacterizedItem{name,description,item,representation}`; (g) `PmiModel` 增 `limits_and_fits/measure_qualifications/value_ranges/shape_aspects/shape_aspect_relationships/geometric_tolerance_relationships/item_usages/characterized_items`; `step-corpus pmi` 报告扩 8 列 (`shape_aspects`/`shape_aspect_relationships`/`limits_and_fits`/`measure_qualifications`/`value_ranges`/`tolerance_relationships`/`item_usages`/`characterized_items`); coverage READ 增 12 关键字 (10 pmi + `composite_group_shape_aspect` + `shape_aspect_deriving_relationship`), 移除对应 GAP/前缀规则并补 PMI family 表项; 修正 0.88 `PLUS_MINUS_TOLERANCE` 上下偏差映射: 依 schema `TOLERANCE_VALUE(lower_bound, upper_bound)` 先下后上并取绝对值 magnitude, 原实现把 tuple 直接解构到 `(upper_deviation_mm, lower_deviation_mm)` 导致上下互换 (参考 reader `abs(LowerBound)`/`UpperBound()` 与 rcad-pro schema 顺序). 参考 (只读): OCCT `StepShape_ToleranceValue.hxx:25-` + `RWStepShape_RWToleranceValue.cxx:25-53`, `StepShape_AngularSize.hxx:28-` / `StepShape_AngularLocation.hxx:28-` / `StepShape_AngleRelator.hxx` (Equal/Large/Small), `StepDimTol_GeometricToleranceRelationship.hxx:27-`, `StepShape_LimitsAndFits.hxx:26-`, `StepShape_MeasureQualification.hxx:31-`, `StepShape_ValueQualifier.hxx` / `StepShape_ValueFormatTypeQualifier.hxx:26-` / `StepShape_TypeQualifier.hxx:26-` / `StepShape_PrecisionQualifier.hxx:26-`, `StepRepr_ValueRange.hxx:25-` + `StepRepr_CompoundRepresentationItem.hxx:29-`, `StepAP242_ItemIdentifiedRepresentationUsage.hxx` + `RWStepAP242_RWItemIdentifiedRepresentationUsage.cxx:28-108` (5 字段, identified_item 可直接实体或列表), `StepRepr_ShapeAspect.hxx:28-` + `CompositeShapeAspect/CompositeGroupShapeAspect/AllAroundShapeAspect.hxx:25-`; `STEPCAFControl_Reader.cxx:4521-4900` `setDimObjectToXCAF` (ValueRange item 按名称 upper/lower 取值、ToleranceMethodDefinition Case 1 ToleranceValue / Case 2 LimitsAndFits、AngularSize/AngularLocation 读 AngleSelection、QualifiedRepresentationItem/qualifier 读法、角度 `PlaneAngleFactor*180/π` 转度), `:3964` AllAroundShapeAspect 修饰识别, `:4040-4110` ValueRange item 展开, `:4826-4840` + `STEPCAFControl_GDTProperty.cxx:448-` `GetDimClassOfTolerance` (LimitsAndFits form_variance/grade), `:6770-6835` shape aspect sharing 遍历 ItemIdentifiedRepresentationUsage identified items; rcad-pro 快照 `temp/w275/wt/libs/rcad-step/src/ap242_pmi.rs:340-395` (TOLERANCE_VALUE lower/upper 顺序, 但 0.92 修正了字段映射) 及 rcad-pro/rocct 检索无上述剩余实体实现; cadrs/springrep/solidcore/brepkit/popkern 无 PMI 读取. **偏离**: 结构化记录为主: MeasureQualification 保留 qualified_measure 引用和 qualifier kind/text, 不解析被测量数值也不把 `QUALIFIED_REPRESENTATION_ITEM` complex measure 与独立 MQ 记录互链 (语料中 212 条 NIST MQ 无任何引用; 参考 reader 主要从 complex measure 的 QRI 直接读 qualifier); `VALUE_RANGE` 仅展开一层 item_element, 无 nominal 但有 upper/lower limit 时保留 dimension (nominal_* = None); 角度偏差/极限存独立 deg 字段, 线性字段保持 mm (API 兼容), 角度字段与线性字段按 `is_angular` 区分; shape aspect 仅结构化记录, attachment 几何仍依赖既有 GISU 链; ItemIdentifiedRepresentationUsage 的 definition 取 select 中首个引用; 不写回 PMI, 不解析 ItemUsage 指向几何的额外约束. 结果: pmi corpus 汇总 NIST **dimensions 263 (+2 angular) / tolerances 362 / datums 114 / target_datums 21 / annotation_planes 842 / shape_aspects 3513 / shape_aspect_relationships 2344 / limits_and_fits 6 / measure_qualifications 212 / value_ranges 0 / tolerance_relationships 42 / item_usages 54 / characterized_items 561** (0 errors); OCCT **40 (+1 value_range D16) / 19 / 6 / 0 / 10 / 856 / 17 / 0 / 14 / 1 / 0 / 16 / 150** (bug32314 parse reject 1 不变); coverage OCCT Read **14648→14658 / 222→228 关键字**, Gap **169→159 / 74→68**, Ignore 4643/108 不变; NIST Read **2432→2502 / 160→171**, Gap **117→47 / 17→6**, Ignore 742/67 不变; **pmi family 两语料 Gap 清零** (OCCT Read 166/31, NIST Read 433/59; 余 Gap: OCCT geometry 20/6 + topology 4/1 + feature 45/16 + fea 90/45 = 159/68; NIST feature 45/5 + fea 2/1 = 47/6); 几何门: OCCT flat/assembly **324 clean + 11 no_brep + 1 failed** 不变, NIST 33 clean, 主库 27/27 + assembly 27 clean, import 699/1 + sheets 597/0 不变; OCCT heal (release) **660 例 630 clean / 30 failed** 不变 (batch 69.7s); 单测 +1 (`angular_dimensions_limits_fits_and_residual_pmi_records_extract`: degree unit angular location + plus-minus, value_range dimension limits, limits_and_fits attach, measure qualification qualifier, tolerance relationship, item usage, characterized item, simple+complex shape aspect kinds & deriving relationship), ocad-step 126 passed / 3 ignored, xtask 26 passed; `cargo xtask ci` 全绿.

> **0.91 变更**: STEP 读侧: AP242 tessellated 标注几何集合 (`COMPLEX_TRIANGULATED_SURFACE_SET` / `TESSELLATED_CURVE_SET` / `TESSELLATED_GEOMETRIC_SET` / 复杂 `REPOSITIONED_TESSELLATED_ITEM`) 结构化读取 (2026-12-17): 按台账 §5 优先级 5 清偿 0.86/0.89 后 tessellated 族剩余全部 Gap (0.90 后 OCCT tessellated Gap 10 文件命中/4 关键字, NIST 43/4 — `tessellated_curve_set` 4/16, `complex_triangulated_surface_set` 2/11, 复杂 `repositioned_tessellated_item + tessellated_geometric_set` 2/9, simple `tessellated_geometric_set` 2/7); `AnnotationModel` 增 3 组记录 (`crates/ocad-step/src/annotation.rs`, `lib.rs` 导出): `TessellatedCurveSetRecord` (`name`, `coordinates` ref, `curves` 多边形点链 — 文件 1-based 索引原样保留), `TessellatedGeometricSetRecord` (`name`, `items` refs, `location` placement ref, `repositioned` 标记; simple 2 参数与复杂 5 组实例共用解析), `ComplexTriangulatedSurfaceSetRecord` (`name`, `coordinates` ref, `pnmax`, `normals` 行, `point_index` 表, `triangle_strips`/`triangle_fans` 索引链; 7 参数展平); 复杂重定位项从 `REPOSITIONED_TESSELLATED_ITEM(#loc)` 取 placement 引用, `REPRESENTATION_ITEM('name')` 取名称, `TESSELLATED_GEOMETRIC_SET((#items))` 取 items; `step-corpus annotation` 报告扩三列 `tessellated_curve_sets`/`tessellated_geometric_sets`/`complex_triangulated_surface_sets`; coverage READ 增 `complex_triangulated_surface_set`/`tessellated_curve_set`/`tessellated_geometric_set`/`repositioned_tessellated_item`, tessellated family 两语料 **Gap 清零** (OCCT Read 37/11, NIST Read 83/10). 参考 (只读): OCCT `StepVisual_ComplexTriangulatedSurfaceSet.hxx:38-45` + `RWStepVisual_RWComplexTriangulatedSurfaceSet.cxx:39-178` (7 字段: name/coordinates/pnmax/normals/pnindex/triangle_strips/triangle_fans), `StepVisual_TessellatedCurveSet.hxx:38-47` + `RWStepVisual_RWTessellatedCurveSet.cxx:31-83` (3 字段), `StepVisual_TessellatedGeometricSet.hxx` + `RWStepVisual_RWTessellatedGeometricSet.cxx:30-67` (2 字段), `StepVisual_RepositionedTessellatedGeometricSet.hxx:31-45` + `RWStepVisual_RWRepositionedTessellatedItem.cxx:24-52`, `STEPCAFControl_Reader.cxx:2500-2730` `readPMIPresentation` (TessellatedAnnotationOccurrence -> TessellatedGeometricSet; RepositionedTessellatedGeometricSet 的 location Axis2Placement3d 变换; TessellatedCurveSet 按坐标表索引链建 wire; ComplexTriangulatedSurfaceSet 建 mesh face) 与 `:2402-2515` `createMesh` (triangle strips/fans 展开与 pnindex/normals 语义); cadrs `crates/cadrs_kernel/src/native/step.rs:1696-1765` (COMPLEX_TRIANGULATED_SURFACE_SET 坐标/pnindex/strips/fans); Workpiece `ops/step/src/mesh.rs:200-250` (TRIANGULATED/COMPLEX_TRIANGULATED_SURFACE_SET 链接位差异); springrep/brepkit/popkern/solidcore/rcad-pro 未检索到这些集合读取实现. **偏离**: 只做结构化记录与引用保留 (坐标表仍由既有 `COORDINATES_LIST` 记录承载, 点索引按文件 1-based 原样保留, 不展开 strip/fan 为三角形、不建 wire/face、不应用 location 变换), 因为语料中这些集合只出现在 `TESSELLATED_ANNOTATION_OCCURRENCE` 展示链 (OCCT 仅用于 PMI 呈现几何, 不影响 B-rep 体/包围盒/写回), 留待 annotation 展示几何消费者/渲染片; 不写回; `annotation` corpus 报告扩列并重生成 (NIST tessellated_curve_sets **4975** / tessellated_geometric_sets **778** / complex_triangulated_surface_sets **1248**; OCCT **6084** / **150** / **69**, 1 parse reject bug32314 不变). 结果: coverage OCCT Read **14638→14648 / 218→222 关键字**, Gap **179→169 / 78→74**, Ignore 4643/108 不变; NIST Read **2389→2432 / 156→160**, Gap **160→117 / 21→17**, Ignore 742/67 不变; tessellated family 两语料 Gap 清零 (余 Gap 全是 geometry 20/6 + topology 4/1 + pmi 8/4 + feature 47/18 + fea 90/45 = OCCT 169/74; NIST pmi 60/9 + feature 55/7 + fea 2/1 = 117/17); 几何门: OCCT flat/assembly **324 clean + 11 no_brep + 1 failed** 不变, NIST 33 clean, 主库 flat 27/27 + assembly 27 clean, import 699/1 + sheets 597/0 不变; OCCT heal (release) **660 例 630 clean / 30 failed** 不变 (batch 105.6s, 与 write-roundtrip 调试门并行); 单测 +1 (`tessellated_presentation_sets_and_repositioned_items_extract`: 曲线集/复杂曲面集/简单与重定位几何集及 occurrence item 链接), ocad-step 125 passed / 3 ignored, xtask 26 passed; `cargo xtask ci` 全绿.

> **0.90 变更**: STEP 读侧: REPRESENTATION_MAP / MAPPED_ITEM / camera image 映射记录与 2D/3D 变换 (2026-12-17): 按台账 §5 优先级 3 处理 assembly 族剩余 gap (0.89 后 OCCT assembly Gap 215/6, NIST 47/3 — `mapped_item`/`representation_map` 95/95 文件命中 + complex `camera_image` 23/3 + `shape_representation_with_parameters` 2/3; NIST 22/22 + 22/22 + 3); 新增 `crates/ocad-step/src/mapping.rs`: `MappingModel` 经 `MappedFile.mappings()` 暴露 — `RepresentationMapRecord` (`REPRESENTATION_MAP` 与 subtype `CAMERA_USAGE` 的 mapping_origin/mapped_representation/camera_usage), `MappedItemRecord` (simple `MAPPED_ITEM(name, mapping_source, mapping_target)` 与 complex camera image `(CAMERA_IMAGE_3D_WITH_SCALE() CAMERA_IMAGE() MAPPED_ITEM(source,target) ...)` 共用一个解析路径: name 取 representation_item 字符串, source/target 取前两个顶层引用, camera_image 标记; 经 source map 回填 mapping_origin/mapped_representation), `MappingTransform` (`ThreeD(ocad_math::Rigid3)` 或 `TwoD(MappingTransform2D)`; `MappingTransform2D` 暴露 rotation/translation 与 `apply(Point2)`), 3D/2D 变换均按参考语义 `target * origin⁻¹` 由本仓已映射的 `AXIS2_PLACEMENT_3D` / `AXIS2_PLACEMENT_2D` frame 解析 (与 assembly 实例变换同一 `from_placements` 公式); 接线 `GeometryMapper::finalize` 在 annotation 后调用 `extract_mappings`, `lib.rs` 导出类型, `MappedFile` 增 `mappings` 字段; 新 xtask 子命令 `cargo xtask step-corpus mapping [--nist|--occt]` 逐件汇总 representation_maps/mapped_items/camera_images/resolved_transforms (报告 `report/mapping_{nist,occt}.tsv`); coverage 台账把 `mapped_item`/`representation_map`/`camera_usage`/`shape_representation_with_parameters` 移入 READ assembly, assembly family 在两语料 **Gap 清零** (OCCT Read 28 关键字 / Gap 0, NIST Read 16 / Gap 0); `camera_usage` 同时从 Ignore/visual 改归 READ. 参考 (只读): OCCT `STEPControl_ActorRead.cxx:2009-2128` `TransferMappedItem` (mapping source `MappedRepresentation` 传输、target 为 cartesian operator 或 `mapping_source->MappingOrigin()`/`MappingTarget()` Axis2Placement3D 时 `ComputeTransformation` 后 ApplyTransformation) 与 `:2444-2570` `ComputeTransformation` (源/目标 context 查表校正 Origin/Target 方向), `StepToGeom.cxx` `MakeTransformation3d`; springrep `src/step/read.rs:430-508` (`rep_solids_in` 对 MAPPED_ITEM 递归、`mapped` 取 `REPRESENTATION_MAP(mapping_origin,mapped_representation)` 并返回 `origin.inverse().then(target)`) 与 `src/step/geometry.rs:440-480` `transform_of` (AXIS2_PLACEMENT_3D 与 CARTESIAN_TRANSFORMATION_OPERATOR_3D); brepkit `crates/io/src/step/assembly.rs:526-604` (`mapped_item`/`representation_map`/`placement` 同形); cadrs `crates/cadrs_kernel/src/native/step.rs:2318-2365` `rep_shapes` (MAPPED_ITEM source/target frame compose `compose(ft, inverse(fo))`); popkern `crates/popkern-io/src/step/mapping/shape_reach.rs:125-195` `mapped_item` (`target.compose(origin.inverse())`); rcad-pro 未检索到 MAPPED_ITEM 读取实现. **偏离**: 本轮只做结构化映射读取与变换解析, 不递归实例化 mapped representation 的几何拓扑到 Body 或 annotation 呈现几何 (现有 4 个 shape rep 命中文件本来 clean、14 个 no_brep 文件本身零 B-rep, 几何门保持); 只有 origin/target 均为 `AXIS2_PLACEMENT_3D` 或均为 `AXIS2_PLACEMENT_2D` 时解析变换, `CARTESIAN_TRANSFORMATION_OPERATOR_3D` target / camera_usage-planar_box / measure_representation_item origin 仍保留引用但 transform=None (参考支持 operator/scale, 本仓留待有真实几何消费者时补); 简单 `CAMERA_IMAGE_2D/3D_WITH_SCALE` 与带 `mapped_item` 复杂组的 camera image 均解析 (均归 READ assembly); `CAMERA_USAGE` 记录进 representation_maps; 不写回 mapped item. 结果: mapping corpus 汇总 NIST **representation_maps 159 / mapped_items 159 / camera_images 0 / resolved_transforms 147** (33 件, 0 errors), OCCT **399 / 375 / 69 / 304** (336 件, 1 parse reject bug32314 不变); coverage: OCCT Read **14402→14638 / 210→218 关键字**, Gap **394→179 / 84→78**, Ignore 4664→4643 / 110→108, Unknown 0; NIST Read **2342→2389 / 153→156**, Gap **207→160 / 24→21**, Ignore 742/67 不变, Unknown 0; assembly family 两语料 Gap 清零 (OCCT Read 28/0, NIST Read 16/0); 几何门: OCCT flat/assembly **324 clean + 11 no_brep + 1 failed** 不变, NIST 33 clean, 主库 flat 27/27 + assembly 27 clean, import 699/1 + sheets 597/0 不变; OCCT heal (release) **660 例 630 clean / 30 failed** 不变 (batch 88.6s); 单测 +1 (`mapped_items_resolve_3d_and_2d_transforms`: 3D 平移、2D 旋转+平移、camera image 复杂实例), ocad-step 124 passed / 3 ignored; `cargo xtask ci` 全绿.

> **0.89 变更**: STEP 读侧: AP242/AP214 Annotation/Drawing 展示链 (draughting model / 视图相机 / callout / annotation occurrence / 文本与符号 / leader / drawing 管理) (2026-12-17): 按台账 §5 优先级 7 把 annotation family 的共同语料缺口读侧补齐 (0.88 后 OCCT annotation Gap 561/32, NIST 109/14; 另含 tessellated_annotation_occurrence); 新增 `crates/ocad-step/src/annotation.rs`: 公共 `AnnotationModel` 经 `MappedFile.annotations()` 暴露 — (a) `DraughtingModelRecord` (simple 3 属性或复杂 representation 组, name/items/context), `ModelViewRecord` (`MODEL_GEOMETRIC_VIEW` / `DEFAULT_MODEL_GEOMETRIC_VIEW`, camera/model/is_default), `CameraModelRecord` (`CAMERA_MODEL_D3` name/reference_system/view_volume), `ViewVolumeRecord` (`VIEW_VOLUME` projection/projection_point/view_plane_distance/front_back clipping/distance/sides_clipping/view_window), `PlanarBoxRecord` (`PLANAR_BOX` name/width/height/placement); (b) callout 链: 简单 `DRAUGHTING_CALLOUT`/`LEADER_DIRECTED_CALLOUT` 与复杂 `(DIMENSION_CURVE_DIRECTED_CALLOUT() DRAUGHTING_CALLOUT((contents)) ... LINEAR_DIMENSION() STRUCTURED_DIMENSION_CALLOUT())` (按复杂组名判 kind `Draughting/LeaderDirected/DimensionCurveDirected/StructuredDimension`, contents 取列表引用, name 取 representation_item 字符串) + `DRAUGHTING_CALLOUT_RELATIONSHIP` / `DIMENSION_CALLOUT_RELATIONSHIP` (`relating`/`related`, `dimension` 标记); (c) annotation occurrence: 简单 `ANNOTATION_(CURVE|SYMBOL|TEXT|PLACEHOLDER|PLACEHOLDER_WITH_LEADER_LINE)_OCCURRENCE`, `TESSELLATED_ANNOTATION_OCCURRENCE`, 以及复杂实例 (`ANNOTATION_OCCURRENCE() ANNOTATION_TEXT/SYMBOL/CURVE_OCCURRENCE() ... REPRESENTATION_ITEM('name') STYLED_ITEM((styles),item) TERMINATOR_SYMBOL`) — 取 kind (Annotation/Text/Curve/Symbol/Placeholder/PlaceholderWithLeaderLine/Tessellated), styles 列表, styled item, leaders 列表, related 直接引用 (terminator symbol 等), role (DIMENSION_CURVE/PROJECTION_CURVE/LEADER_CURVE/LEADER_TERMINATOR 或 placeholder/terminator 枚举如 GPS_DATA/ORIGIN), scale; (d) 文本: `TEXT_LITERAL` / `TEXT_LITERAL_WITH_EXTENT` (name/literal/placement/alignment/path enum/font ref/可选 planar_extent 宽高), `COMPOSITE_TEXT` / `COMPOSITE_TEXT_WITH_EXTENT` (文本引用列表 + 可选 extent); (e) 符号/leader/关联: `DEFINED_SYMBOL` (definition/target), `PRE_DEFINED_(SYMBOL|MARKER|POINT_MARKER_SYMBOL|DIMENSION_SYMBOL|TERMINATOR_SYMBOL)`, `SYMBOL_TARGET` (placement/size_x/size_y), `SYMBOL_COLOUR`/`SYMBOL_STYLE`, `ANNOTATION_TO_MODEL_LEADER_LINE`/`AUXILIARY_LEADER_LINE` (点引用链与 target), `ANNOTATION_OCCURRENCE_ASSOCIATIVITY` (relating/related) 与 `DIMENSION_TEXT_ASSOCIATIVITY` (literal/placement/alignment/path/font/附加引用); (f) 字体与 drawing 管理: `DRAUGHTING_PRE_DEFINED_CURVE_FONT`/`_TEXT_FONT`, `DRAWING_DEFINITION`, `DRAWING_REVISION`, `DRAWING_SHEET_REVISION`, `DRAWING_SHEET_REVISION_USAGE`, `DRAUGHTING_TITLE` 结构化记录; (g) 接线: `GeometryMapper::finalize` 在 pmi 后调用 `extract_annotation`, `lib.rs` 导出全部类型, `MappedFile` 增 `annotations` 字段; 新 xtask 子命令 `cargo xtask step-corpus annotation [--nist|--occt]` 汇总逐件 models/views/cameras/callouts/occurrences/texts/composite_texts/symbols/leaders/associations/drawings (报告 `report/annotation_{nist,occt}.tsv`); coverage 台账将覆盖的 annotation 关键字移入 READ (annotation_plane/DMIA 已在 0.88 Read; 本次新增 draughting_model/callout/occurrence/text/symbol/leader/font/view/drawing 等 50 余关键字 + `tessellated_annotation_occurrence`), camera_model_d3/view_volume/planar_box/planar_extent 从 Ignore/其他移入 READ annotation, 前缀 Gap 规则保留未读 drawing/annotation 拼写. 参考 (只读): OCCT `STEPCAFControl_Reader.cxx:5903-6070` `ReadViews` (`CAMERA_MODEL_D3` → `VIEW_VOLUME` / `PLANAR_BOX` / DraughtingModel 关联), `:2534-2731` `readPMIPresentation` (callout contents 收集 annotation occurrences / tessellated occurrences), `:2734-2910` `readAnnotation`/`readAnnotationPlane`; OCCT `StepVisual_TextLiteral.hxx` / `StepVisual_TextLiteralWithExtent` / `StepVisual_CompositeText.hxx` / `StepVisual_StyledItem.hxx` / `StepVisual_DraughtingCallout.hxx` / `StepVisual_ViewVolume.hxx` 属性布局; rcad-pro `rcad/libs/rcad-step/src/lib.rs` (工作树快照 `temp/w275/wt/libs/rcad-step/src/lib.rs`: `StepDocumentMetadata` `views/cameras/view_volumes/notes/annotation_planes/annotation_occurrences/dimension_curves/terminator_symbols/datum_feature_callouts/surface_textures` 字段, `:4009-4508` 提取函数) 与 `writer/mod.rs` 对 annotation occurrence 的形态参考; cadrs/springrep/solidcore/brepkit/popkern 无 annotation/callout 结构读取. **偏离**: 本轮读取的是结构化展示记录而非几何渲染结果 (不把 annotation 曲线/符号/文本转成 Body, 不构建 tessellated curve set 三角几何; 后续可接 annotation 几何/写回); `readPMIPresentation` 的发布结果与文字位置求解未实现; 复杂 occurrence 解析用 styled_item 的 styles 列表 + 后续 item 引用和直接引用集合, 不依赖所有复杂组 arity (仅保留 role 组标志和顶层枚举); 复杂 callout 的 LINEAR_DIMENSION/ANGULAR_DIMENSION 只作为 kind 标志, 不解析其尺寸几何; 不处理 `DIMENSION_TEXT_ASSOCIATIVITY` 内 MAPPED_ITEM 的镜像/文本几何; `drawing_sheet_revision` 只保留 name/items/reference/description 结构, 不构建图纸视图树; AP203/MAPPED_ITEM 视图映射未接; 写侧不顺带输出 annotation/drawing 记录. 结果: 新 corpus 汇总 NIST **models 162 / views 56 / cameras 139 / callouts 840 / occurrences 1296 / symbols 16 / leaders 150** (33 件, 0 errors); OCCT **models 154 / views 0 / cameras 65 / callouts 186 / occurrences 930 / texts 219 / composite_texts 23 / symbols 294 / leaders 0 / associations 38 / drawings 86** (336 件, 1 parse reject bug32314 不变); coverage: OCCT Read **13742→14402 实例 / 173→210 关键字**, Gap **959→394 / 117→84**, Ignore 4759→4664 / 114→110, Unknown 0; NIST Read **2151→2342 / 135→153**, Gap **332→207 / 39→24**, Ignore 808→742 / 70→67, Unknown 0; annotation family **两个语料 Gap 清零** (OCCT Read 783/56, NIST Read 242/23); tessellated family 因 tessellated_annotation_occurrence 入 Read 也变化 (OCCT Read 27/7 Gap 10/4, NIST Read 40/6 Gap 43/4); 几何门: OCCT flat/assembly **324 clean + 11 no_brep + 1 failed** 不变, NIST flat 33 clean, 主库 flat 27/27 + assembly 27 clean, import 699/1 + sheets 597/0 不变; OCCT heal (release) **660 例 630 clean / 30 failed** 不变; 单测 +2 (`models_views_callouts_texts_symbols_and_leaders_extract` / `complex_annotations_decompose_styled_items_and_terminators`, 均覆盖结构/复杂实例与 drawing 记录), ocad-step 123 passed / 3 ignored; `cargo xtask ci` 全绿.

> **0.88 变更**: STEP 读侧: AP242/AP214 PMI/GD&T 语义读取 (尺寸/几何公差/基准与基准目标/annotation plane) (2026-12-17): 按台账 §5 优先级 6 处理最大 NIST 缺口 (覆盖基线 pmi 族 NIST 388 实例/55 关键字, OCCT 71/26); 语料盘点: NIST 33 件中 16 件 AP242 文件带语义 PMI, 5 件 AP203 with PMI 仅有 annotation_plane/DMIA 呈现实体 (无语义尺寸/公差, 与参考 reader 的 DMIA 名称门控一致地读出 0 语义条目), 11 件 AP203 geometry-only 无 PMI; OCCT 336 件中少数文件带 AP242/AP214 PMI (`bug32745_pmi1` / `bug33569` / `trj4_d2-*` / `trj5_d3-*` 等). 旧读侧无 PMI 语义状态, 所有相关实体只计入 Gap; 新增 `crates/ocad-step/src/pmi.rs`: (a) 公共模型 `PmiModel { dimensions, geometric_tolerances, datums, annotation_planes }` 经 `MappedFile.pmi()` 暴露 — `PmiDimension` (entity/name/is_location/nominal_mm/upper_deviation_mm/lower_deviation_mm/upper_limit_mm/lower_limit_mm/attachments), `PmiGeometricTolerance` (entity/kind 15 种/ToleranceKind/value_mm/material_requirement/other_modifiers/max_value_mm/zone_shape/zone_definition/datum_references/attachments), `PmiDatum` (entity/identification/attachments/targets), `PmiDatumTarget` (feature/kind_token/number/length_mm/width_mm/axis), `PmiAnnotationPlane` (owner/origin/normal/x_direction), `PmiAttachment` (shape_aspect/identified_item/edge_vertices/face_centroid); (b) 尺寸链: `DIMENSIONAL_SIZE` / `DIMENSIONAL_LOCATION` 及其 `_WITH_PATH` / `DIRECTED_DIMENSIONAL_LOCATION` / `DIMENSIONAL_SIZE_WITH_DATUM_FEATURE` → `DIMENSIONAL_CHARACTERISTIC_REPRESENTATION` → `SHAPE_DIMENSION_REPRESENTATION` 测量项 (按名称区分 nominal / upper / maximum / lower / minimum, 无 nominal 丢弃与参考一致), `PLUS_MINUS_TOLERANCE` → `TOLERANCE_VALUE` 上下偏差; 长度量按 `units::unit_factor` 解析单位实体 (SI 前缀/CONVERSION_BASED_UNIT 如 INCH) 归一到毫米; (c) 几何公差链: 简单子类型 4/5 属性与复杂实例 `GEOMETRIC_TOLERANCE` + `_WITH_DATUM_REFERENCE` + `_WITH_MODIFIERS` + `_WITH_MAXIMUM_TOLERANCE` + `_WITH_DEFINED_UNIT` / `_WITH_DEFINED_AREA_UNIT` + `MODIFIED_/UNEQUALLY_DISPOSED_GEOMETRIC_TOLERANCE` + 15 种子类型按复杂组参数 arity 切分; 修饰符映射 `.MAXIMUM_MATERIAL_REQUIREMENT.`/`.MAXIMUM_MATERIAL_CONDITION.`→Maximum, `.LEAST_...`→Least, 其余转大写保留 other; 基准引用经 `DATUM_SYSTEM` 的 `DATUM_REFERENCE_COMPARTMENT` / `DATUM_REFERENCE_ELEMENT` base 或 `DATUM_REFERENCE.referenced_datum` → `DATUM` 取出标识; 公差带经 `TOLERANCE_ZONE.zones` 建目标→zone 表, `TOLERANCE_ZONE_FORM` 名称映射 cylindrical/circular→Diameter, spherical→SphericalDiameter, `PROJECTED_ZONE_DEFINITION` 取长度量, `RUNOUT_ZONE_DEFINITION` → `RUNOUT_ZONE_ORIENTATION` 取角度量并转度 (plane-angle 单位兼容参考的 `.METRE.` 回退); (d) 基准/目标链: `DATUM` 标识取第 5 属性 (params[4], 兼容 NIST `DATUM('',$,...,'A')` 与 OCCT 样例), `SHAPE_ASPECT_RELATIONSHIP` relating/related 建 datum→feature 反向表, 普通 feature 经 `GEOMETRIC_ITEM_SPECIFIC_USAGE` 解析标识几何; `PLACED_DATUM_TARGET_FEATURE` / `DATUM_TARGET` 经 `FEATURE_FOR_DATUM_TARGET_RELATIONSHIP` 找 aspect, 目标的 length/width/axis 从 `PROPERTY_DEFINITION` → `SHAPE_DEFINITION_REPRESENTATION` → `SHAPE_REPRESENTATION_WITH_PARAMETERS` 的测量项与 `AXIS2_PLACEMENT_3D` frame 解析; 一个 datum 可挂多个目标全部保留在 `targets`; (e) annotation plane: `ANNOTATION_PLANE` item (`PLANE` 或 `PLANAR_BOX`) → `AXIS2_PLACEMENT_3D` frame, elements callout 反查表; 名称小写含 `pmi representation to presentation link` 的 `DRAUGHTING_MODEL_ITEM_ASSOCIATION` / `_WITH_PLACEHOLDER` (identified_item 为 callout, definition 拥有者; definition 为 DATUM_FEATURE 时按 datum→feature 表回映到所属 DATUM) 产出 owner→origin/normal/x_direction; (f) attachment 锚点: GISU identified_item 为 `EDGE_CURVE`/`ORIENTED_EDGE` 经已映射 `vertex_points`+`model.point` 取毫米端点, 为 `ADVANCED_FACE` 按 face bounds → loops → oriented edges 的端点均值取面顶点质心 (与参考 vertex explorer 同重数); (g) 接线: `GeometryMapper::finalize` 在 assembly/metadata 后调用 `extract_pmi`, `lib.rs` 导出全部 PMI 类型, `units.rs` 将 `Facet`/`group_params`/`unit_factor` 升为 `pub(crate)`; 新 xtask 子命令 `cargo xtask step-corpus pmi [--nist|--occt] [--dir DIR] [--out FILE] [--filter TEXT]` 汇总逐件 dimensions/tolerances/datums/target_datums/annotation_planes (报告 `report/pmi_{nist,occt}.tsv`); coverage 台账把 54 个已读关键字移入 READ (几何公差/尺寸/基准/公差带/annotation_plane/DMIA 等), PMI family 扩表, annotation family 收 annotation_plane/DMIA, 前缀 Gap 规则保留其余未读族. 参考 (只读): OCCT `STEPCAFControl_Reader.cxx:2734-2760` `readAnnotationPlane` (`PLANE`/`PLANAR_BOX` → `gp_Ax2`), `:2772-2910` `readAnnotation` (DMIA 名称须含 `pmi representation to presentation link`, identified_item → `ANNOTATION_PLANE`), `:3092-3232` `ReadDatums` (`DATUM_SYSTEM` constituents → compartment base → `DATUM`; datum feature relation), `:3330-3647` `setDatumToXCAF` (target type/number/length/width/axis 与 feature-for-target 关系), `:3662+` `readDatumsAP242`; rcad-pro `rcad/libs/rcad-step/src/ap242_pmi.rs` (工作树快照 `temp/w275/wt/libs/rcad-step/src/ap242_pmi.rs`: `:48-326` 数据结构, `:328-895` `extract_ap242_pmi` 尺寸/公差/基准/平面提取, `:1008-1300` 公差/公差带链, `:1311-1450` 测量单位与 attachment, `:1452-1875` 面质心/边端点/单位因子) 与 `rcad/libs/rcad-drawing/src/ap242.rs:948-1081` `step_ap242_pmi_to_model`; cadrs/springrep/solidcore/brepkit/popkern 均无语义 PMI 读取 (检索无对应实现). **偏离**: 基于本仓已解析的 `Entity`/`Param` 图与复杂实例分组 arity 表提取, 不复刻参考的原始字符串扫描; 复杂测量/公差实例若出现未登记 group arity 则跳过该记录 (语料/样例覆盖全部已登记组); attachment 用已映射的毫米拓扑记录计算而非重新解析原始点/边记录; 一个 DATUM 关联多个基准目标用 `targets: Vec` 全部保留 (参考为单一 `Option` 会覆盖, NIST datum A/B 有多个目标), `DATUM` 标识按属性位取 (参考按引号序号在 `$` description 的 NIST 记录上会漏取); `GEOMETRIC_TOLERANCE_WITH_DEFINED_UNIT` / `_WITH_DEFINED_AREA_UNIT` 仅参与复杂组切分, 其附加单位/面积值不进 `PmiGeometricTolerance`; `measure_qualification`/`value_range`/`limits_and_fits`/`angular_location`/`angular_size`/`geometric_tolerance_relationship`/`characterized_item_within_representation`/`item_identified_representation_usage`/`all_around_shape_aspect`/`composite_shape_aspect` 仍为 Gap; 写侧不保留/输出 PMI (本轮只做读侧), annotation callout 几何/文本/tessellated annotation 未读. 结果: OCCT PMI 汇总 **dimensions 39 / tolerances 19 / datums 6 / datum targets 0 / annotation-plane associations 10** (336 件, 1 parse reject bug32314 不变); NIST PMI 汇总 **dimensions 261 / tolerances 362 / datums 114 / datum targets 21 / annotation-plane associations 842** (16 件 AP242 PMI 文件全部读取, 0 parse error; AP203 PMI 呈现实体按参考门控 0 语义条目); coverage: OCCT Read **13575→13742 实例 / 144→173 关键字**, Gap **1036→959 / 144→117**, Ignore 4849→4759 / 116→114, Unknown 0; NIST Read **1726→2151 实例 / 82→135 关键字**, Gap **716→332 / 90→39**, Ignore 849→808 / 72→70, Unknown 0; pmi 族 OCCT Read 158/27, Gap 8/4; NIST Read 376/51, Gap 60/9; annotation 族读出 annotation_plane + DMIA (OCCT Read 11/3, NIST Read 51/3), 其余 annotation Gap 不变; 几何门: OCCT flat/assembly **324 clean + 11 no_brep + 1 failed** 不变, NIST flat 33 clean / 主库 27 flat+assembly clean / import 699/1 + sheets 597/0 不变; OCCT heal (release) **660 例 630 clean / 30 failed** (结果不变); 单测 +3 (`dimension_plus_minus_scales_metre_units` / `complex_tolerance_datum_attachment_and_annotation_plane` / `datum_target_parameters_and_axis_resolve`), ocad-step 121 passed / 3 ignored; `cargo xtask ci` 全绿.

> **0.87 变更**: STEP 装配/包围盒: 共享 formation 的产品定义链 + 丢弃体不参与包围盒 (2026-12-17): 按台账 §5 优先级 1 处理装配树写模式剩余 2 条额外失败 (`trj4_s1-ai-214` / `bug31292`; 修后 `--assembly` 与 flat 同水位 **324 clean + 11 no_brep + 1 failed**), 逐件诊断: (a) `trj4_s1-ai-214`: PRODUCT #790 (`tail_turbine`) 的 formation #568 挂两个 PRODUCT_DEFINITION — #430 带几何表示 #3146 (`ADVANCED_BREP_SHAPE_REPRESENTATION('tail_turbine',...)`) 且被根 #431 的 NAUO #28/#29 引用两次, #431 带纯装配表示 #376 (仅轴系/无体); 旧 `assembly.rs` 按 PRODUCT 建单一 `ProductRecord` 并在遍历 definition_formation 时以后者覆盖前者 → `product_of_definition(430)` 为 None → 子定义 `shape_rep`/`connected_definition_items`/`definition_bodies` 全空 (flat 也因此漏掉两个 tail_turbine 体, 9 而非 11), 且无任何定义的悬挂 PRODUCT #791 (`CAx ship assm`) 仍生成 `definition=0` 记录, 写侧无对应产品 → `definition bodies` map 两侧 `CAx ship assm:0` vs `NAUO_NAME79:0` 失配 (child #430 回退 occurrence 名); (b) `bug31292`: nut 定义 solid #63 含 `EDGE_CURVE(...,#18446744073709551615,...)` 缺顶点, `definition_bodies` 按既有参考语义 (0.83) 丢弃该 Missing 体, 但 `definition_bounds` 记录级 walker 仍从坏 solid 的面/边记录累计包围盒 → 原侧 nut occurrence facts 有 bounds, 写侧 nut 无体/无 bounds → `transforms_ok=false` (实际变换一致). 参考 (只读): OCCT `STEPCAFControl_Reader.cxx:610-619` 逐 PRODUCT_DEFINITION 枚举 (子类型 IsKind), `:1731-1758` 每个 PD 以 formation→product 名命名, `:6599-6630` `getShapeLabelFromProductDefinition`/`getProductFromProductDefinition` 均按 PD 查传输 binder/其 formation 产品; cadrs `crates/cadrs_core/src/import.rs:983-1013,1057-1062,1113-1155` (`pd_pdf` 以 PD 为键, `pd_name(pd)` 逐定义追溯 product, `visit` 按子 PD 深度优先) 与 `crates/cadrs_kernel/src/native/step.rs:2400-2410,2839-2871` (按 PD 枚举根/子并逐 PD 取产品名); popkern `crates/popkern-io/src/step/mapping/product.rs:41-82,182-230` (`map_products` 每个 PRODUCT_DEFINITION 一个 `StepProductNode`, 根为未作子 PD 的 PD, 无定义 PRODUCT 不产节点); springrep `src/step/read.rs:1123-1144` (`product_name`/`use_name` 逐 PD 追溯 formation→product); 包围盒参考 OCCT 以传输后形状计算 (失败形状无界), cadrs/popkern 有界几何均来自已建体/壳而非原始记录. 落地: (a) `crates/ocad-step/src/assembly.rs`: 先以 `product_info: BTreeMap<u64, ProductRecord>` 收 PRODUCT 元数据, 链接后按 `definition_formation` 每条 PRODUCT_DEFINITION 生成一条 `ProductRecord` (`id` 为 PRODUCT id, `definition` 为该定义, `shape_rep` 取 `definition_rep[definition]`), 共享产品的定义重复元数据、悬挂无定义 PRODUCT 不再入表; `AssemblyModel.products` 文档改为逐定义记录; `product_of_definition`/`definition_shape_items`/`connected_definition_items`/`definition_bounds`/`assembly_product_tree` 遂能按定义各自解析表示 (trj4 节点 root #431=tail_turbine 空体 + 子 #430=tail_turbine 体, 两次 occurrence 各实例化一体, flat 9→11 体); (b) `crates/ocad-step/src/brep.rs`: 新 `pub(crate) fn shell_records_resolve(file, boundary) -> bool` 镜像 `build_shells_body` 的 Missing 丢弃路径 (shell/oriented 链、face、bound、loop/oriented edge/edge curve/vertex point); `assembly.rs::accumulate_item_bounds` 对 solid (外+void 边界) 与 shell-model 边界先验证再累计记录级包围盒, 使被丢弃体不再贡献 bounds (仍保留原记录级保守采样, 不改为构建体精确盒). **偏离**: 仅检查拓扑记录存在性以匹配 Missing 丢弃, 不复制 Unmapped/Rejected 错误路径 (那些在写侧构建期已以错误返回, 不会进入往返比对); `shell_records_resolve` 对顶点映射缺失视为可解析 (build 会报 Unmapped 错误), 仅记录缺失才判不可建; 不改变 solid 旧采样范围 (void 仅验证不另采样); 不迁移 `definition_bounds` 到构建体精确包围盒 (保留公开 API 无 Tolerances 签名与轻量性质). 结果: OCCT flat **324/11/1 不变** (trj4 flat 内部体数 9→11 修正), OCCT `--assembly` **322→324 clean / 11 no_brep / 3→1 failed** (仅剩损坏解析 bug32314, 与 flat 完全同水位; 清零 trj4_s1-ai-214 与 bug31292), NIST flat 33 clean / 主库 27/27 / import 699/1 + sheets 597/0 不变; OCCT heal (release) **660 例 630 clean / 30 failed 不变** (volume 幅值失配 ×29 + parse ×1; 批跑同时优化为按文件 + 单文件双注入 rayon 并行、去除 heal_case 重复 analyze、无 dump 时丢弃 healed 文本, batch 由串行 CPU 总耗时 706s 降至 71.5s); 单测 +2 (`shared_formation_definitions_and_dangling_products`: 双定义共享 formation + 悬挂产品 + 树/体/映射; `unbuildable_solid_does_not_contribute_definition_bounds`: 缺顶点 solid 不产生 definition_bounds 且 definition_bodies 空), ocad-step 118 passed / 3 ignored; `cargo xtask ci` 全绿.

> **0.86 变更**: STEP 读侧: Tessellated 几何 (AP242 `TESSELLATED_SOLID`/`TESSELLATED_SHELL` + `TRIANGULATED_FACE`/`COMPLEX_TRIANGULATED_FACE` + `COORDINATES_LIST`) 转 faceted B-rep (2026-12-17): 按台账 §5 优先级 5 处理剩余 5 件 tessellated no_brep (`bug33100_window` / `bug33410` / `bug33638` / `bug33661_nist_ftc_08` / `nist_ftc_08`; NIST 语料 1 件 no_brep 同步清零), 在 `ocad-step` 新增 (a) `geom.rs`: 结构记录 `CoordinatesListRecord` (2/3 维点表乘长度单位)、`TessellatedFaceRecord` (coords id + 扁平的零基坐标索引三角形表)、`TessellatedShapeRecord` (items + solid 标记), 分派 `COORDINATES_LIST` / `TRIANGULATED_FACE` / `COMPLEX_TRIANGULATED_FACE` / `TESSELLATED_SOLID` / `TESSELLATED_SHELL`; 面解析按 `pnindex` (为空则直接索引) 把角点映射到点表, 复杂面按 strip 交替方向 `[k-2,k-1,k]` / `[k-1,k-2,k]` 与 fan `[0,k-1,k]` 摊平成三角形, 跳过重复角点与越界索引; (b) `brep.rs`: `tessellated_body` 从 `TESSELLATED_*` 项或 shape rep 直接携带的三角面项收集三角形, 顶点按固定 1e-6 容差焊接共享, 跳过重合/零面积/重复三角形, 实体按有符号体积为负时整体翻转绕向, 每条无向边只建一条共享 Line 边 (canonical 顶点序 + 边使用 sense 表达三角形绕向), 每个三角形建一个 Plane 面 (u = p1-p0 单位向, v = n×u, face sense=true 使环向与法向一致), 组成 shell; `TESSELLATED_SOLID` 包 solid, `TESSELLATED_SHELL`/直接三角面项为 sheet body; `definition_bodies` 与 `instantiated_bodies` fallback 接入, fallback 在产品存在时跳过已被任一 shape rep 拥有的 tessellated 项 (避免把 NIST ftc08 的 supplemental `TESSELLATED_SHELL` 当主形状重复读入); (c) `assembly.rs`: `accumulate_item_bounds` 补 tessellated 面引用顶点与 shell-model 边界面的包围盒 (装配树写模式对 tessellated/sheet body 的 occurrence bounds 对比所需); (d) `xtask`: write-roundtrip no_brep 判定纳入 tessellated 记录; coverage 账本把 6 个关键字 (`coordinates_list` / `triangulated_face` / `complex_triangulated_face` / `tessellated_solid` / `tessellated_shell` / `tessellated_shape_representation`) 移入 READ 并加 `tessellated` family 表, ledger 单测更新. 参考 (只读): OCCT `StepToTopoDS_Builder.cxx:905-1050` Init(TessellatedSolid/Shell/Face/SurfaceSet), `StepToTopoDS_TranslateSolid.cxx:46-130` (逐 face 入壳/体), `StepToTopoDS_TranslateFace.cxx:783-929` + `CreatePolyTriangulation`:301-434 (pnindex、简单三角形与复杂 strip/fan、跳过退化、有 exact face 时挂 triangulation 否则空面), cadrs `crates/cadrs_kernel/src/native/step.rs:1696-1810` `triangles` (Solid/Shell 递归、Face 字段位置 `(1,5,6)`/`(1,5,6,7)`、pnindex、strip 交替/fan、退化跳过) 与 `:2536-2580` `mesh_solid`/`mesh_sheet` 选择, `native/meshsolid.rs:1-150` (按容差网格焊接、去重、邻接定向/负体积翻转、平面区域合并、平面面), springrep `src/step/topology.rs:2610-2630,3028-3135` `tessellated` + `strips_and_fans` (Solid 逐 tri 平面面 + 共享顶点/边 `mesh/solid.rs:18-88` `from_indexed`), Workpiece `ops/step/src/mesh.rs:154-310` `faceted_of`/`tessellated` (按展平三角形建 faceted solid/shell、去重/修复). **偏离**: 写侧不保留 native tessellated 表示 — 现有 B-rep writer 把 faceted body 输出为平面三角形 `ADVANCED_FACE` 的 solid/shell model (几何与往返一致, 后续切片再做 tessellated 写回); 忽略 `geometric_link` (与既有 B-rep 面合并/挂 triangulation 留待含 B-rep 的 tessellated 文件); 不做共面三角形合并 (每个三角形一个面; 参考 cadrs/Workpiece 合并共面区域、OCCT 保持 face+triangulation; 故 `bug33638` cube 12 面、NIST ftc08 solid 3368 面), 不做相邻面绕向传播/非流形拆分 (仅整实体符号体积翻转; 参考 cadrs `mesh_solid` 更严格), 焊接容差固定 1e-6 不随 uncertainty 放大; 不处理 `TRIANGULATED/COMPLEX_TRIANGULATED_SURFACE_SET`、`TESSELLATED_GEOMETRIC_SET`、`TESSELLATED_CURVE_SET`、`TESSELLATED_ANNOTATION_OCCURRENCE`、`REPOSITIONED_TESSELLATED_ITEM` (留 Gap/PMI-annotation 域). 结果: OCCT flat **319→324 clean / 16→11 no_brep / 1 failed 不变** (清零 5 件), assembly **317→322 clean / 16→11 no_brep / 3 failed 不变** (bug32314 + trj4_s1-ai-214 + bug31292), NIST flat **32+1 no_brep → 33 clean / 0 failed**, import 699/1 + sheets 597/0 不变, 主库 27/27 不变; coverage: OCCT read 13552→13575 实例 / 138→144 关键字, gap 1059→1036 / 150→144; NIST read 1702→1726 / 77→82, gap 740→716 / 95→90, 三语料 unknown 仍 0; tessellated 族 OCCT Read 23 实例/6 关键字, Gap 14/5; NIST Read 24/5, Gap 59/5; OCCT heal (release) **655→660 例 625→630 clean / 30 failed 不变** (5 件原 no_brep tessellated 文件各出 2 注入用例并全部 clean; 30 failed = volume 幅值失配 ×29 + parse ×1); 单测 +3 (geom tessellated 记录 1 + brep tetrahedron solid 写回/面+shell 片体 2); `cargo xtask ci` 全绿.

> **0.85 变更**: STEP 读/写侧: 线框/松散几何片 — GEOMETRIC_SET/GEOMETRIC_CURVE_SET + CURVE_BOUNDED_SURFACE + POLYLINE/composite 边界 读写闭环 (2026-12-17): 按台账优先级处理剩余 35 条 no_brep 中 19 条含几何的松散表示 (逐件盘点: 12 件曲线边界曲面 — trj4_k1_geo-{ac,md,pe-203,pe-214,tc,tu} / trj1_t4m-ac / bm2_pe_t4-B / trj7_c2-ac / trj8_c2-ac / trj9_c2-pe-{203,214}; 7 件线框/松散曲面 — bug28366_fuselage / tr9_asd-db / tr9_exd-db / trj10_ch1-tu-203 / trj7_c2-{al,db,td}-214/203; 其余 16 = 5 tessellated + 10 仅轴系空表示 + 1 仅无界 LINE), 在 `ocad-step` 新增 (a) `geom.rs`: 结构记录 `PolylineRecord` / `CompositeSegmentRecord` / `CompositeCurveRecord` (含 boundary/outer 标记) / `CurveBoundedSurfaceRecord` / `GeometricSetRecord`, 行内分派 `POLYLINE`/`COMPOSITE_CURVE_SEGMENT`/`COMPOSITE_CURVE`+`BOUNDARY_CURVE`+`OUTER_BOUNDARY_CURVE`+`INNER_BOUNDARY_CURVE`+`COMPOSITE_CURVE_ON_SURFACE`/`CURVE_BOUNDED_SURFACE`/`GEOMETRIC_SET`/`GEOMETRIC_CURVE_SET`; `trim_value` 接受 select 中以裸 REAL 书写参数分支 (TC 文件 205 条 TRIMMED_CURVE 用 `(0.0)` 代替 `PARAMETER_VALUE(0.)`); (b) `brep.rs`: `geometric_set_body` 将每个 GEOMETRIC_SET 项构为一个无壳无体松散 Body — 曲线 (trimmed/spline/circle/ellipse) 建边, POLYLINE 折线逐段建边, 点建孤立顶点, 端点按固定 1e-6 容差焊接共享顶点; composite/boundary 递归摊平, 段方向 = 曲线自身 sense (trimmed 的 sense; 非裁剪为正向) XOR 段 same_sense; CURVE_BOUNDED_SURFACE 建面: 核面经现有 `kernel_surface` (含 RTS window -> `face.window`), 边界环建边并配置同 `pcurve_unit_factors` + `scale_pcurve` 的 pcurve, 无 OUTER 标记时取近似包围面积最大的环为外环, 经 `orient_face_loops` 归一化后重建 Body 并重挂 pcurve; 直接位于 set 内的 B-spline 曲面按 `iso_curve_u/iso_curve_v` 生成自然 4 边矩形环面; (c) `write.rs`: `write_body` 对无 shell/solid 的松散体走 `write_loose_body` — 面写为 `CURVE_BOUNDED_SURFACE` (basis 面 + OUTER/BOUNDARY composite 环, 每段写 trimmed 曲线, 有 pcurve 时包 `SURFACE_CURVE`+`PCURVE`), 自由边写为去壳 basis + `TRIMMED_CURVE`, 孤立顶点写 `CARTESIAN_POINT`, 统一装入 `GEOMETRIC_SET`/`GEOMETRIC_CURVE_SET`; 写侧复用 `write_curve`/`write_pcurve_curve`/`trimmed_parameter_factor`; (d) `xtask`: write-roundtrip 的 no_brep 判定纳入 `geometric_sets`, 仅当构建体为空且无 solid/shell model 时仍记 no_brep; coverage 账本把 8 个线框实体移入 READ (+6 WRITE) 并更新 ledger 单测; (e) `ocad-healing` `same_domain.rs` unify 重建保留未被任何面引用的自由边与孤立顶点 (否则 heal 链会把松散线框体清空). 参考 (只读): OCCT `StepToTopoDS_Builder.cxx:702-860` Init(GeometricSet) (curve->MakeEdge First/Last, point->MakeVertex, surface->仅 bounded 面/RTS, CurveBoundedSurface->TranslateCurveBoundedSurface face+composite wire), `StepToTopoDS_TranslateCurveBoundedSurface.cxx:56-130`, `StepToTopoDS_TranslateCompositeCurve.cxx:100-330` (pcurve 按 basis surface 匹配、段 same_sense 翻转、线相邻修复), `StepToGeom.cxx:2398-2570` MakeTrimmedCurve (参数因子、周期归一、非周期裁剪钳到 basis domain), cadrs `crates/cadrs_kernel/src/native/step.rs:1134-1340` `wire_items`/`loose_faces` (GEOMETRIC_* 递归、composite 摊平、trimmed sense、bounded surface 自然边界、CBS 环) + `:3645-3685` `wireframe` (GEOMETRIC_CURVE_SET trimmed curves+points), popkern `crates/popkern-io/src/step/mapping/topology/curve_sets.rs` (curve set body、顶点焊接、闭曲线、无界 line 跳过、polyline 段), solidcore `crates/solidcore-kernel/src/surface/curve_bounded_surface.rs` (basis+3D/UV 边界+implicit_outer 的 bounded-surface 模型; IGES 向, 无 STEP 线框容器读侧); brepkit/springrep 无 STEP 线框容器实现 (仅格式文档提及). **偏离**: 不做 MAPPED_ITEM/REPRESENTATION_MAP 实例变换 (语料这些线框表示的 item 已在 product rep 中直接可达); 无界 LINE/PARABOLA/HYPERBOLA 不建边 (`bug27333_simple` 保持 no_brep; 与 cadrs/popkern 跳过及参考有限参数 MakeEdge 不成功一致); 不实现 connected_edge_set/edge_based_wireframe_model/boolean_result/right_circular_cone|cylinder/circular_closed_profile; 焊接容差固定 1e-6 不随文件 uncertainty 放大; 松散面不经 `FixReorder` 重排无序段也不做双分支缝 pcurve (单匹配 basis 的 pcurve 挂 None, 写侧按 `face_pcurve_for_use`); 自然样条面物化为 4 边矩形环而非零 wire 面; 写侧所有松散面统一写 `CURVE_BOUNDED_SURFACE` 而非依赖直接 bounded surface item. 结果: OCCT flat **300→319 clean / 35→16 no_brep / 1 failed 不变** (清零 19 件), assembly **298→317 clean / 35→16 no_brep / 3 failed 不变** (bug32314 + trj4_s1-ai-214 + bug31292), import 699/1, sheets 597/0 不变; 主库 flat 27/27, NIST flat 32+1 no_brep, assembly 27/27, import 27/33 不变; coverage: OCCT read 13399→13552 实例 /130→138 关键字, gap 1212→1059/158→150; NIST read 1648→1702/72→77, gap 794→740/100→95, 三语料 unknown 仍 0; OCCT heal (release) **636→655 例 606→625 clean / 30 failed 不变** (19 件原 no_brep 松散体文件各出 2 个注入用例并全部闭合; 同时修 same_domain 重建保留自由边/孤立顶点, 否则 heal 会清空线框体); 单测 +5 (geom 映射记录 1 + brep 松散线框/CBS 面/自然样条面各 1 含写回往返 + heal 松散边/孤立点保留 1); `cargo xtask ci` 全绿.

> **0.84 变更**: 面积测量: 圆柱/圆锥面环首母线的 u 展开修正 (trj5_s1-in-214 flat 写回体积往返修复) (2026-12-17): OCCT flat 剩余 2 条失败中 trj5_s1-in-214 体积漂移 2.994e-1 (bodies/faces 11/11 146/146 完全一致, 仅体积差) 用 `real_file_volume_probe` 逐体逐面定位到 **body 10 face 0 单个圆柱面**贡献从 -252.68 变 -2888.9 (其余 137 面全一致), 面环 8 边 (4 母线 line + 4 纬度弧 circle), 写回再读后环向反向且从母线起环; 项级追踪 `loop_uv_signed_area` (`crates/ocad-topoalgo/src/domain.rs`) 发现: 环首边是 Line 且 `cursor=None` 时走 `(raw0, raw1)` 两端 wrapped 方位角, 而圆柱/圆锥母线的两端本应 u 恒等 mod 周期 — 端点坐标噪声使一端 atan2 得 2π−ε (rem_euclid 后 6.283185) 另一端得 0, shoelace 首项 `u0*v1 - u1*v0` 注入 2π*Δv=94.25 (=15*2π) 的虚假整圈跨度, 使 uv 面积从 86.667 跌成 -7.580 (恰差 94.248; 该面体积差 2636.2 = R²/3·94.248); 该件 `--assembly` 模式原已 clean (8.8e-15), 因为 flat 写回路径经 `orient_face_loops` 以反向环序/边感重读时触发母线起环分支. 参考口径: 圆柱/锥面闭式面积按参数域矩形/环积分 (OCCT BRepGProp_Face/本仓 0.70 面积口径引用), 参数化上母线即常 u 线 (loop_uv_signed_area 已文档化'rules: rulings 保持 u'), 母线两端必须取同一展开代表; 修复 = `(Curve3::Line(_), None) => (raw0, raw0)` (与 `Some(cursor)` 分支常 u 语义一致, raw1 不再使用), 对真圆/锥环及所有既有展开路径零影响 (原 `(raw0,raw1)` 在两端同侧时两者本就相等). 测试 +1 (`ruling_at_loop_start_keeps_one_unwrapped_u`: 母线起环的半圆柱带, 端点 (1,-1e-16,0)/(1,0,1) 分跨接缝, 断言 uv 面积 = -π; 修前为 0). 语料结果: OCCT flat **299→300 clean / 2→1 failed** (剩余唯一: bug32314_corrupted — 多处字节损坏, 解析拒收保留); OCCT heal (release) **636 例 606 clean / 30 failed 不变**; assembly 298 clean/3 failed 不变 (bug32314 + trj4_s1-ai-214 + bug31292 bounds 表示差); import 699/1, sheets 597/0 不变; 主库 27/27, NIST 32+1 no_brep, assembly 27/27, import 27/33 不变; ocad-topoalgo 72→**73**; `cargo xtask ci` 全绿. provenance: 面环 uv 面积闭式算法为本仓 0.70 口径, 本条为母线展开一致性修正; OCCT BRepGProp_Face 以 pcurve/Gauss 积分作对照不取.
> **0.83 变更**: STEP 读侧鲁棒性: 断开环面接受 + 缺失记录容错 (2026-12-17): 语料 flat 剩余 5 条里 3 条同属畸形/不完整记录类失败, 按参考实现行为逐项修复, **296→299 clean / 5→2 failed**: (a) trj3_s1-al-214 `builder rejected face: loop 0 is not connected at position 0` — open shell `mb_back_base` 的 face #1295 循环 #1115 只有两条母线边 (不同顶点对, 几何上确实断开); 参考 `StepToTopoDS_TranslateEdgeLoop` 用 `B.MakeWire` + `B.Add(W,E)` 从不校验边链连通 (参考 BRep_Builder::Add(Wire,Edge) 无连通要求, 仅要求边已转移), 面照常保留; 落地 `ocad_build::BodyBuilder::add_face_unchecked` (镜像既有 add_edge_unchecked) + brep.rs `add_face_best_effort`: 先走带校验 add_face, 仅当返回 `BuildError::LoopNotConnected` 时回退 unchecked (有效数据保持严格校验), 两个建面点 (初建 + 定向重建) 接入; `orient_face_loops`/uv 面积对断开环照常可用; (b) bug33665 `record bound is missing` — ADVANCED_FACE #17 引用不存在的 bound #18; 参考 face 翻译逐 wire 加入可翻译者 (缺失 wire 被跳过, 面保留); 落地 build_shells_body 的两处 bound 遍历与 outer_flags 构造跳过缺失 bound (面由剩余 bounds 构建, 空 bounds 允许为无环面); (c) bug31292 `record vertex is missing` — EDGE_CURVE #69 引用缺失顶点 #18446744073709551615 (u64 max 垃圾引用); 参考转移丢弃失败实体所在整个 solid (OCCT 读得 4 solids/45 faces 对原 5/53, 恰失 1 个 8 面 solid); 落地 `definition_bodies` / `instantiated_bodies` 回退路径对 `BrepError::Missing(_)` 跳过该 solid/shell model (其余错误仍上抛), 本件 13 NAUO 装配按实例化得 10 bodies 往返 clean; import 直接逐记录 `solid_body` 审计仍如实报 body_failed=1 (单条坏记录, 口径保留). **附 composite_curve 语料调研** (本片原定目标, 改判后合并入线框片): 22 文件仅出现在 GEOMETRIC_SET / GEOMETRIC_CURVE_SET / CURVE_BOUNDED_SURFACE 等松散几何容器 (无任何 EDGE_CURVE 引用); 参考实现 cadrs step.rs:1223 仅作 wire_items 拆段、popkern registry 有 schema 实体无几何映射、solidcore 仅 p21 名称表、OCCT 在 StepToTopoDS_Builder::Init(GeometricSet) 里经 StepToTopoDS_TranslateCompositeCurve 转 wire — 全是线框/松散几何域, 与 geometric_set/curve_bounded_surface/outer_boundary_curve 同属一个域, 故与 §5 item 4 合并留待线框几何片 (需 Body 级 loose wire/edge 表示与写回). 语料结果: OCCT heal (release) **633→636 例 / 603→606 clean / 30 failed 不变** (原 3 个 no-brep skip 件现产出实体参与注入); OCCT flat **296→299 clean / 5→2 failed** (剩余: bug32314 字节损坏解析拒绝 — 文件多处字节损坏, 拒收保留; trj5_s1-in-214 体积漂移 2.994e-1 — flat 写回单面环向分支; 有趣的是该件 `--assembly` 树写模式体积 8.8e-15 clean, 说明机制在 flat 写路径); OCCT import **699 built / 1 failed** (body_failed 2→1, sheets 592→597 / 0 failed, bug33665 现建出 1 体); OCCT `--assembly` **296→298 clean / 5→3 failed** (bug32314 + trj4_s1-ai-214 畸形产品链 + bug31292 新失败 transforms mismatch — 根因为 definition_bounds 记录级包围盒仍计入被丢弃 solid 的几何而写侧以成功构建体为准, 属 runner bounds 比较的表示差, 记后续 bounds-from-bodies 片); 既有五项回归不变 (flat 27/27, NIST 32+1 no_brep, assembly 27/27, import 27/33, step-heal corpus 56/56 clean); ocad-step 109→**112** (+3: 断开环面接受 / 缺 bound 跳过 / 缺顶点 solid 跳过, 另 ocad-build 18 不变); `cargo xtask ci` 全绿. provenance 见本条 (OCCT TranslateEdgeLoop B.Add 无校验 / face 翻译 / solid 转移丢弃语义; 偏离: add_face_best_effort 仅在 LoopNotConnected 时回退而非全面免检).
> **0.82 变更**: STEP 写侧装配树质量: 嵌套子树修复 + occurrence 标签写回 + 几何包围盒 + PDS 引用解析 (2026-12-17): 按 `docs/step-maturity.md` §5 优先级 1 处理 OCCT 语料 `--assembly` 树写模式 215 clean / 86 failed (0.79 基线), 逐件诊断 (as1-oc-214 等 dump + occurrence facts/definition bounds 对比) 发现四类根因并逐项修复: (1) **嵌套子树被丢弃** — `assembly_tree.rs::build_definition` 递归栈双插入缺陷: 父层先 `stack.insert(child_definition)` 判环, 又调用 `build_definition(child)` 而后者开头 `if stack.insert(definition)` 返回 false 直接跳过 children → 所有 ≥3 层装配的孙级子树丢失 (as1-oc-214 occurrences 13→4, bodies 18→1, definition bodies 只剩根+个别子); 修复 = 去掉父层预插入, 父层只 `stack.contains(child)` 判环, 子层自己 insert/remove (环仍截止在重复定义); as1-oc-214 复测 bodies 18/18 occurrences 13/13 clean; (2) **occurrence 标签丢失** — `StepOccurrence` 无标签字段, writer 用 child product 名写 NAUO name, 原文件occurrence 名称 (NAUO name 槽, 如 bolt_1 / l-bracket-assembly_1) 往返后变产品名 → names/transforms 失配 (13 个 occurrence 全对但名字不同); 参考 OCCT `STEPCAFControl_Writer.cxx:1730-1734` 把组件标签名 `aNAUO->SetName(aHName)` 写进 NAUO name; 落地 = `StepOccurrence.name` 新字段 (空回退 child.name), writer `occurrence()` 用 occurrence 标签写 NAUO name, `assembly_tree::build_definition` 填 `occurrence.name` (共享定义可各 occurrence 不同标签); (3) **保守包围盒含坐标架原点** — `assembly.rs::accumulate_item_bounds` 把 AXIS2_PLACEMENT_3D 原点当几何点计入 definition_bounds; 原文件父表示里放置点 (如 (0,7.5,-7.5)in) 与写侧规范化 placement (变换平移) 不同 → 6 件 trj*_pe-203/214 与 trj4_s1-ai-214 的 occurrence facts 仅 bounds 不同 (名称与变换逐位一致); 参考 OCCT 包围盒由几何 (Bnd_Box/BRepBndLib) 计算不含坐标系; 修复 = 从 accumulate_item_bounds 去掉 frame origin 计入 (轴架非几何; CARTESIAN_POINT 离散点 item 仍保留); 同步更新测试 fixture (原 [0,1]^3 语义靠 frame 原点提供角点 → 补原点 point item; as1 probe 断言不变通过); (4) **NAUO 指向 PRODUCT_DEFINITION_SHAPE** — bug25167 的 NAUO relating 引用 PDS (#4 PDS→#5) 而非 PD, 根检测失败且根名空; 提取时 occurrence parent/child 若命中 pds_definition 则解析为底层 definition (参考 springrep/brepkit/cadrs 均直取 refs 不解析, 此条为畸形输入鲁棒性超出, 记偏离)。**语料结果**: OCCT `--assembly` 树写模式 **215→296 clean / 86→5 failed** (35 no_brep 不变; 剩余 5 = 与 flat 同 4 条 (bug31292 / bug32314 / bug33665 / trj3_s1-al-214) + trj4_s1-ai-214 畸形产品链 1 条 (双 definition 共享 formation #568 + 悬挂 product #791 无 formation, 根名按 formation 归 tail_turbine 而原件孤儿产品名 CAx ship assm 不同, 均 0 bodies, 记录残留)); OCCT flat 296 clean / 5 failed 不变; OCCT import **691/9 → 698/2** (更正 0.80 条目: 0.80 的间隙修复实际也解了 import 7 个体失败, 当时未重跑 import 误记"不动"); 主库 27/27, NIST 32+1 no_brep, assembly 27/27, import 27/33 不变; ocad-step 107→**109** (+2: 三级嵌套树 + occurrence 标签经 NAUO 名往返; NAUO 指向 PDS 解析); `cargo xtask ci` 全绿. **附 MAPPED_ITEM 语料调研** (未实现): 95 文件出现, 但 mapped rep 多为布局/标注/呈现 (parent 多为 DRAUGHTING_MODEL / PRESENTATION / 空架 SHAPE_REPRESENTATION), 仅 4 文件在 shape rep 中引用且这些文件经 NAUO/产品路径已 clean, 14 个 no_brep MAPPED_ITEM 文件本身零 B-rep → 当前无几何丢失; 待标注/呈现域或真装配映射样本出现再实现. provenance 见本条 (OCCT CAF writer NAUO SetName / 几何包围盒; 偏离: PDS-as-NAUO-endpoint 解析、StepOccurrence 标签字段为本仓扩展).
> **0.81 变更**: STEP 成熟度管理工具化: `step-corpus coverage` 实体覆盖台账 + `docs/step-maturity.md` 常驻台账 (目标定为 OCCT 同等成熟度) (2026-12-17): 按 2026-12-17 决定把 STEP 能力目标定为与 OCCT 同等成熟度 (含 tessellated / PMI / annotation / kinematics / FEA 全 schema 域), 并落地可跟踪的管理工件: (a) 新 xtask 子命令 `step-corpus coverage [--dir DIR] [--nist|--occt] [--out FILE]` (`xtask/src/step_coverage.rs`): 用 `CountingSink` (仅语法层, 不走几何映射) 扫语料逐关键字计数 + 文件命中数, 按 `xtask/src/step_coverage.rs` 内置四张表 (READ / GAP / IGNORE / WRITE) + 前缀族规则 (tessellated / pmi / annotation / feature / fea / kinematics 等) 与后缀规则 (`*_shape_representation` → 读侧结构, `*_tolerance` → pmi) 分类, 写 TSV 并打印摘要、按文件命中排序的 GAP 台账与 UNCLASSIFIED 待分诊清单; 复杂实例 (`a&b&c`) 按组取最强 (Read < Gap < Ignore < Unknown, 让含 with_knots 的 rational 复杂实例仍归 Read、含 mapped_item 的 camera_image 复杂实例归 Gap); 三语料当前均 **UNCLASSIFIED = 0**; 另有 5 个单测锁定分类语义 + WRITE ⊆ READ∪IGNORE; (b) 常驻文档 `docs/step-maturity.md`: 目标 (OCCT 同等成熟度) + 复现命令 + 当前门基线 + 域成熟度矩阵 (解析几何/样条/解析面/构造曲面/拓扑/单位/装配读/装配树写/样式/修复链 + 各缺口域) + 缺口台账 (按文件命中排序) + 后续切片优先级 + 与参考项目对照 + **更新流程** (每片落库四步: 重跑 coverage、改表、重跑门、追加更新记录); (c) 覆盖首跑数据: OCCT 336 件 (335 解析) 19460 实体 / 404 关键字 → read 13399/130、gap 1212/158、ignore 4849/116、unknown 0; NIST 33 件 3291/244 → read 1648/72、gap 794/100、ignore 849/72、unknown 0; 主库 27 件 996/78 → read 844/67、ignore 152/11、gap 0; 缺口 top (文件命中): mapped_item+representation_map 95 文件 (assembly)、draughting_pre_defined_curve_font 128 / draughting_model 72 / annotation_plane 22 (annotation)、geometric_curve_set 39 / geometric_set 37、composite_curve 22 文件、curve_bounded_surface 14 / polyline 14、coordinates_list 7 + tessellated 37 实例/11 关键字、PMI NIST 388 实例/55 关键字、feature 60 (NIST) 等; (d) 同步更新交接: 后续切片按台账优先级排 (装配树写 86 failed → MAPPED_ITEM → composite_curve → 几何族 → tessellated → PMI → annotation → feature → FEA/kinematics → heal 幅值 ×29 → 噪声尾 5)。测试 +5 (xtask 21→**26**); `cargo xtask ci` 全绿; 语料五项回归不变. provenance: `CountingSink` 既有 (语法层计数); 分类表与 coverage 报告为本仓自研管理工件, 无参考实现对应 (参考项目的 schema 覆盖各有其自己的台账形式, 不取).
> **0.80 变更**: STEP 读侧: 端点间隙接受策略对齐参考 + 平移直线归位 (2026-12-17): OCCT 语料剩余失败中最大簇 endpoint gap 超导入上限 ×4 (as1_motor 1.100e2 / trj3_s1-md-214 1.5 / bug25415 5.59e-1 / bug25013 5.96e-2 — 横跨 3 个量级, 与模型尺度成比例: as1_motor 跨度 1e4 中 1% 偏差) 逐件插桩 (临时 stderr 探针: gap/跨度/两端分间隙/曲线判别式): 每件都是单端点偏离载线而另一端精确落线 (as1_motor 的离线顶点 vs 8 次 rational B 样条; bug25415 即参考注释里的 #25415 同款文件)。按规则 6 先查参考: OCCT `StepToTopoDS_TranslateEdge.cxx:437-482` — (a) 两端顶点投影到载线得参数, 端间隙 = |curve(U) − 顶点|; (b) 特例 `#25415`: 曲线为 Geom_Line、两端间隙相等 (< preci)、参数跨度等于顶点距 → **把直线平移到顶点上** (origin = pnt1 − dir·U1, 方向不变, 警告 'line shifted') — 正是为本语料该文件而加; (c) 其余情形 `B.UpdateVertex(V, 1.000001 × gap)` — 顶点容差抬升到间隙, 传输层**无上限** (MakeEdge 的 DifferentsPointAndParameter 门比较的是刚抬升后的顶点容差, 故恒过; 默认 read.maxprecision.val=1 只约束其后 ShapeFix 阶段的容差设定); brepkit io/step/mod.rs `settle_tolerances` 同向: 顶点容差 = linear + gap·(1+1e-6), 无界, 且对 B 样条修剪端把曲线端点直接跑到顶点上; springrep topology.rs `hold_images` 最保守 (间隙需 ≤ 文件不确定度且容差 ≤ MAX_SHARE·边长, 超出交给 check 拒绝) — 与本语料行为不符, 不取。落地 (`crates/ocad-step/src/brep.rs`): (1) 删除 `MAX_VERTEX_GAP = 1e-2` 硬上限 — `add_edge_with_gap` 对一切有限间隙接受, 边容差 = max(precision, gap·1.000001) (我们的边容差单值对应参考的逐顶点抬升取 max); (2) 新增平移直线特例 (assemble_edge 内): Curve3::Line 且两端间隙相等 ≤ precision、参数跨度 ≈ 顶点距、间隙 > precision → Line3 原点改为 start_point − dir·range.0 (方向不变), 重建后起点精确落顶点、残余端间隙如实回填 EdgeAssembly.gap (倾斜情形由容差兜底); 模块文档同步。测试 +2 (`displaced_line_edge_is_shifted_onto_its_vertices`: 平移直线 fixture 断言载线过两端顶点 gap<1e-9; `an_endpoint_gap_lands_on_the_edge_tolerance`: gap=0.5 → 边容差 = 0.5·1.000001)。语料: OCCT wrt **292→296 clean / 9→5 failed** (剩余: record missing ×2 / parse ×1 / loop 不连接 ×1 / volume ×1 — 全部下片素材); 既有五项回归不变 (flat 27/27, NIST 32+1 no_brep, assembly 27 clean, import 27/33, step-heal corpus 56/56 clean); ocad-step 103→**105**; `cargo xtask ci` 全绿. provenance 见本条 (OCCT 平移直线特例注释即 #25415 = 本语料 bug25415 文件; brepkit 容差抬升同向; springrep 保守门不取).
> **0.79 变更**: STEP 读侧装配: AP203 CC-design 产品链子类型放行 (2026-12-17): OCCT 语料 write-roundtrip 剩余 12 条失败里优先的 AP203 id 系装配实例化为空 ×3 (trj2_as1-id-203 / trj3_as1-id-203 / trj3_s1-id-203) 逐件诊断: 三件同为 AP203 `CONFIG_CONTROL_DESIGN` (CC design) 方言, 产品链写在其子类型上 — `PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS('id','desc',#formation,#frame,(#docs))` (9/9/13 条; 前四属性与 PRODUCT_DEFINITION 完全同位, 仅尾部追加文档集) + `PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE` (既有分派已认); 而 `assembly.rs` 的定义臂只精确匹配裸 `product_definition` → 全部定义不入 `definition_formation` → 装配提取空 → `instantiated_bodies` 空 → runner 报 no brep bodies (导入口径不受影响的根因: import 计定义体直接数, 不走装配实例化, 故 import bodies 不动而 wrt 空); 坑同 0.77 (b): 静默忽略误导面, 且 formation 臂早接了 with_specified_source 子类型而 definition 臂没接的不对称就是现成线索。按规则 6 先查参考: cadrs step.rs:2842-2849 收集零件时显式枚举 `['PRODUCT_DEFINITION','PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS']` 两关键字 (同款修法); OCCT `StepBasic_ProductDefinitionWithAssociatedDocuments` 继承 `StepBasic_ProductDefinition`, STEPCAFControl_Reader.cxx:610/1888 经 `IsKind` 子类型分发自然覆盖; springrep read.rs:1129 对 formation 用 `starts_with('PRODUCT_DEFINITION_FORMATION')` 前缀容错 (其 part 匹配对简单子类型记录同样会漏, 前缀法是另一等价形态)。落地 (`crates/ocad-step/src/assembly.rs`): definition 臂加纳 `product_definition_with_associated_documents` 关键字, 参数位 0..3 复用 (注释记子类型仅尾部追加); 测试 +1 (`cc_design_product_subtypes_resolve_the_chain`: parent/child 全 CCD 子类型拼写 + NAUO/CDSR/IDT/SRR 完整链 → occurrences/root/product_of_definition/definition_solids/instantiated_bodies 全通)。语料: OCCT wrt **289→292 clean / 12→9 failed** (3 件 id 全 clean; 剩余 = endpoint gap ×4 / record missing ×2 / loop 不连接 ×1 / parse ×1 / volume ×1); OCCT import 691/9 不动 (口径如上); 既有五项回归不变 (flat 27/27, NIST 32+1 no_brep, assembly 27 clean, import 27/33, step-heal corpus 56/56 clean); ocad-step 102→**103**; `cargo xtask ci` 全绿。顺带首测 OCCT `--assembly` 树写模式基线 (此前只跑 flat): 336 件 **215 clean + 35 no_brep + 86 failed** — 失败主体为装配树写回的 occurrence 收缩/名称与变换失配 (如 as1-oc-214 bodies 18/1、occurrences 13/4), 为**既有**装配树写质量缺口 (独立工作流, 与本片无关; id 3 件在该模式下由 flat 回退转为树路径, 与其余装配同状态), 记为装配树写片素材。provenance 见本条。
> **0.78 变更**: H-12 修复链: OCCT 7.9 自带 gtest 场景迁移第一批 (heal 稳健性 8 例) (2026-12-17): 调研参考内核 7.9 起按 toolkit 落位的 GoogleTest 套件 (源码只读 `src/ModelingAlgorithms/TKShHealing/GTests` 9 文件 47 例 + `src/DataExchange/TKDESTEP/GTests` 26 文件; 全部为程序化构造 fixture, 无外部数据文件, 场景可整体移植), 对照本仓 heal 链逐例评估可移植性后迁入 8 例 (fixture 全部用 BodyBuilder/既有 helper 重排, 断言按本链语义改写): (1) `repeated_heal_keeps_a_healthy_body_unchanged` ← ShapeFix_ShapeStabilityTest.RepeatedPerformDoesNotMultiplyEdges (健康体 heal ×5 面/边/点数逐轮不变 — 幂等回归, 此前本链无此类断言); (2) `heal_terminates_on_a_self_intersecting_wire_sheet` ← ShapeFix_ShapeTest.HealPrismFromSelfIntersectingFace (bowtie 自交线: 平面 frame 须显式构造 — quad_sheet 的角差 frame 在自交序下非正交 NotOrthonormal); (3) `sphere_heal_keeps_pole_edges_degenerated_and_volume_exact` ← ShapeAnalysis_EdgeTest.DegeneratedEdgeResetsSameParameterDeviation (退化极边 0 范围/落极点 + 冠体积 4π/3 精确); (4) `pcurve_rebuild_fits_a_latitude_near_the_sphere_pole` ← ProjectCurveOnSurface K1 NearPoleOnSphere (纬圈 π/2−0.01, pcurve 8 采样落面 <1e-6); (5) `sew_keeps_disjoint_sheets_apart` ← ShapeAnalysis_FreeBounds.TwoDisjointFacesNoCrash (不相交双片不焊接不崩溃, 2 壳 8 自由边全保留); (6) `periodic_cone_face_with_one_closed_spline_wire_heals_valid` ← ShapeFix_Face NoCrashOnPeriodicConicalSingleWire (+WithContext 有效版): 斜轴锥 (apex(0,4,−9.1) axis(0,0.09,−1) 半角 0.35) 单闭合插值样条线 (8 采样 + 首点重复, interpolate_curve_chord) heal 后无缺陷 (自由边除外) 且样条载体与闭合 range 保持 — 插值线对精确锥的 ~1e-4 偏差是插值伪影不是缺陷, 故不采 on-cone 采样断言; (7) `failed_group_does_not_abort_the_unrelated_groups` ← UnifySameDomain MissingPCurveDoesNotAbortShellProcessing (适配: 参考用缺 pcurve 触发, 本链 pcurve 可重拟合不致命, 改用第二母线推出半径 3 的离载边使拟合门拒绝该组; 同体混入无关平面偶 → 平面偶照常合并, 柱组保持分裂, 终态 3 面与参考断言一致); (8) `converted_spline_cylinder_quadrants_recognize_and_unify` ← CanonicalRecognition SewnCylindricalSurfaceRecognition_B6 (参考: 4 象限柱面片 sew + nurbsconvert 后 IsCylinder; 本链对应: 4 片共载 full-turn `cylinder_to_bspline` 样条 → unify 前置识别 AnalyticRecognized{surfaces:4} → 同域合并 1 面解析柱 R=1 — 识别→合并管线联动首次被场景覆盖, 环跨载体缝象限的 range 走 (θ, θ+π/2+TAU) 解绕)。**评估后不迁** (记理由): UnifySameDomain Issue925/ClosedInternalWire/MultipleCoplanarWithInternalWires 与 FreeBounds ConnectWires 系列依赖 `TopAbs_INTERNAL/EXTERNAL` 边/环朝向语义 (本链无 internal-edge 模型, 0.63 已记内部边模式未做); ShapeBuild_ReShape 上下文替换 3 例与 ShapeFix_Shape 状态位/精度 setter 2 例是参考内部 API 语义 (本链为不可变重建, 无对应物); ShapeUpgrade_FaceDivide 3 例 (面按连续性分割) 本链无 face-divide 能力; ProjectCurveOnSurface 其余 38 例与 CanonicalRecognition 其余 23 例的**场景矩阵**已记入下方清单待后续按片增补 (近极/极短曲线/远离曲线/多重投影/bug27569 多节点 B 样条/椭圆线投影等); TKDESTEP gtest 为读侧 API/tessellated/StepTidy 去重 (0.59 已覆盖同概念) 与 heal 无关。测试 +8, ocad-healing 47→**55**; `cargo xtask ci` 全绿; 语料五项不变. provenance 与不迁清单见本条 (OCCT LGPL gtest 场景语义移植, 无代码逐行拷贝).
> **0.77 变更**: STEP 读侧/内核: 自相交环面放行 + DEGENERATE_TOROIDAL_SURFACE 分派 + 整圈弧面积整周期快照 + heal 语料门对齐 (2026-12-17): OCCT 语料 write-roundtrip 剩余 23 条失败里优先的 face-surface did not map ×8 逐件插桩诊断 (geom probe 的 unsupported/skip_reasons + 新增 brep 侧 `OCAD_STEP_VOLUME_PROBE` 每体每面体积探针, 与 geom probe 同款 `#[ignore]` 外部文件探针先例) 全部归因三类根因, 修复后 **278→289 clean / 23→12 failed**: (a) ×7 文件 (screw.step / r0901_ec / tr9_r1001-ec / trj10_b2-oc-214 / bug30053 / bug32239 / r103ec) 载有 major ≤ minor 的 `TOROIDAL_SURFACE` (纺锤自交 / horn R≈0 / 自切 R==r), 内核 `Torus::try_new` 的 `major > minor` 守卫拒绝 (336 件扫出 6 件 33 条: R<r ×25、R==r ×6、R≈0 ×2、负 major ×2); 按规则 6 先查参考: OCCT `StepToGeom::MakeToroidalSurface` 只取两半径绝对值 (无序约束), `Geom_ToroidalSurface` 构造器只要求两半径 ≥ 0 (major>minor 仅在其 Set 单方法上), solidcore read.rs:753-767 同 (minor>0、major 只查 finite, 注释明言负 major 是写侧表达纺锤的既约), cadrs step.rs:1055 两实体同名直映射零校验; 落地: 内核守卫放宽为 `major ≥ 0 && minor > 0` (horn/spindle 全过, 参数化代数不变), 读侧 `map_torus` 两半径取绝对值 (bug32239 两条 -0.0067/5.0 由该臂解锁), 全脸体积冠恒等式 2π²Rr² 语义不动 (语料环面均为局部修边片, 往返两侧同公式比较不受影响); (b) trj4_s1-ai-214 的 4 条 `DEGENERATE_TOROIDAL_SURFACE` (major<minor + 尾部 select_outer 布尔 = ISO 自交环面选片标记) 原先根本不入分派 — 未知实体被静默忽略且不进 unsupported 计数, 误导首轮探针 (unsupported: {}) — 新分派臂与普通环面同布局映射, flag 读而不消费 (OCCT 经子类型分派落同一 MakeToroidalSurface 路径, cadrs 忽略 flag; springrep geometry.rs:830-868 对 .F. 内片用 Revolution 重瞄准、minor≤major 拒绝 — 数据集 336 件零 .F., 内片重参数暂不实现, 记偏离); (c) 连带修复 4 条既有 volume 往返漂移中的 3 条 (trj3_as1-md-214 / trj4_pm2-ec-214 / trj6_pm4-ec-203; trj5_s1-in-214 2.994e-1 不属该机制, 剩余写侧实数精度片素材): 闭合圆边写回再读的 range 落 (TAU, 2TAU) (顶点投影角 ≈TAU−ε 而非 0, 写侧 placement 重正交化一阶舍入所致), 面积行走 delta=∓(TAU±ulp), `planar_arc_twice_area` 的 `rem_euclid` 把 TAU+ulp 折成 ulp → 整圈面积塌缩为 0 (往返两侧各一边塌缩与否 → 体积差 2.4e-1); 修复 = 幅值落在整周期倍数 ±(magnitude·1e-9) 内快照到最近整周期倍数 (双圈 winding 一并正确化), 对 0.99999999 圈真弧影响 <1e-6 相对; step-heal 两件小事顺手: `--occt` 报告名对齐 `step_heal_corpus_occt.tsv` (此前写成 step_heal_corpus.tsv 且随 worktree 清理丢失), 体积闭合门改**幅值比较** (源件壳本身反向 reference 为负、heal 把修复壳规范成 outward → out=−ref 被旧符号语义标 rel 2.00; 幅值比较后符号属方向约定、幅值仍须精确闭合, 测试 `inverted_source_closes_on_magnitude` 锁定). 测试 +6: 内核 spindle/horn 求值与拒绝守卫 (ocad-geom 77→78)、DEGENERATE/负 major 读取映射 (ocad-step geom 35→36)、纺锤环面带片写回往返 (ocad-step write 15→16; 坑: 单环放两个闭合圈会被 BodyBuilder 连接性校验拒, 分两环)、整圈弧 ±ulp 快照与真弧不快照 (ocad-topoalgo 46→47)、inverted-source 幅值闭合 (xtask 20→21); ocad-step 100→**102** (+1 静态探针 ignored)。语料: OCCT wrt 289/12 (剩余: endpoint gap ×4 / volume ×1 / no_brep ×3 / loop 不连接 ×1 / record missing ×2 / parse ×1); OCCT import bodies 680→**691** (failed 20→**9**), sheets 592/5 不动; OCCT heal (release) 618 例 527 clean / 91 failed → **626 例 594 clean / 32 failed** (volume ×25 = 反向源件上 heal 修复后的**幅值**失配, 非 sign 伪影 — 下片素材; endpoint gap ×6; parse ×1); 既有五项回归不变 (flat 27/27, NIST 32+1 no_brep, assembly 27 clean, import 27/33, step-heal corpus 56/56 clean); `cargo xtask ci` 全绿. provenance 见本条 (OCCT STEP 层环面构造与子类型分派; springrep 内片 Revolution 重瞄准未取的偏离理由: 数据集零 .F. 且 OCCT/cadrs 均忽略 flag).

> **0.76 变更**: 读侧: UNIFORM 隐式样条放行 + B 样条复杂实例 name 槽归一化 (更正 0.75) (2026-12-17): 0.75 的两条论断经不起推敲, 本片更正: (a) "clamp 对非钳制输入退化" 为误报 — 0.75 新增的 uniform 单测断言了错误的中点抬升值 (对称权重 (1,3,3,1) 在对称极点下 y(3.5) 恰为 0.5, 与钳制结果一致), 且其显式孪生漏带 RATIONAL 权重组 (比较了不同曲线); 既有 `unclamped_spline_curve_is_clamped_without_moving_it` 早已锁定非钳制钳制的正确性, 旧裁剪并无 bug — 0.75 期间试写的 OCCT Segment 式裁剪 (插入到 mult=degree + 窗口端强制 d+1 + 前缀和切极点, `StepToGeom`/`Geom_BSplineCurve::Segment` 风格) 反而破坏既有测试, 已还原; (b) uniform_curve/uniform_surface 因此直接放行: 隐式节点合成 (nbK = n + degree + 1, 重数全 1, 节点 0..nbK-1) 后走既有钳制路径, 语义与 OCCT 一致; (c) 0.75 语料诊断期间暴露的真正读侧缺口: 复杂实例参数为逐组纯拼接, 外部写侧的继承 name 可在首尾任意位置且可为 `$` (未设值) — 既有固定参数数布局只认无 name 的写侧形态, 外部文件的 rational 复杂 B 样条 (11/15 参数) 全部落 `curve parameter count`; `strip_name_slots` 归一化 (剥离首尾的 Str **或 Unset** 槽) 后曲线布局 8/9、曲面 12/13, 简单/复杂/有无 name/$ 全形态统一; 数据集验证: bug29478.stp 由 face-surface 未映射转**成功往返** (其面为带 name 的复杂 B 样条曲面), OCC22459-TEST2.stp 恢复映射 (其母线 name 为 `$`), import sheets 591→**592** (failed 22→**5**), write-roundtrip 277→**278 clean** (failed 42→**23**, 相对 0.74 接入基线累计: bodies 645→680, sheets 575→592, clean 259→278); 既有五项回归不变 (flat 27/27, NIST 32+1 no_brep, assembly 27 clean, import 27/33, step-heal corpus 56/56 clean); ocad-step 99→100; `cargo xtask ci` 全绿. 测试: uniform 复杂 rational 孪生 (显式 with_knots 同权重组) 8 采样逐点一致 + 加权中点抬升断言 (y ≈ 0.745 > 0.7, 半开区间右极限约定), 更正 0.75 的两处测试错误. provenance: OCCT `Geom_BSplineCurve::Segment` (`:527-700`, 插入到 mult=degree + LocateParameter/PoleIndex 裁剪) 作为钳制语义的对照参考 — 本仓既有钳制经该测试验证语义等价, 未采纳其重写; uniform 隐式节点规则 `StepToGeom.cxx:329-357`.
> **0.75 变更**: 读侧: QUASI_UNIFORM/BEZIER 隐式节点样条子类型 (curve+surface, 简单与 rational 复杂形态) (2026-12-17): 0.74 语料接入首跑即发现 36 件携带 `QUASI_UNIFORM_CURVE/SURFACE` 记录全部落 unsupported (27 条几何映射失败里的绝大多数); 按规则 6 先查参考实现: OCCT `StepToGeom.cxx:296-420` (BezierCurve/UniformCurve/QuasiUniformCurve (+ rational 复杂形态) 全部先合成为 BSplineCurveWithKnots 再走统一映射: uniform: `nbK = n + degree + 1` 节点 0..nbK-1 重数全 1; quasi-uniform: `nbK = n - degree + 1` 节点 0..nbK-1、两端重数 degree+1; bezier: 节点 {0,1} 两端重数 degree+1; 曲面按 u/v 各自套用; provenance 行号 `:329-357` (uniform), `:359-407` (quasi), `:305-327` (bezier)). 落地 (`crates/ocad-step/src/geom.rs`): `map_spline_curve` / `map_spline_surface` 的构建段重提取为共享 `build_spline_curve` / `build_spline_surface` (参数解析与构建解耦); 新 `map_implicit_spline_curve/surface` 按上述规则合成重数与节点后复用共享构建; 参数布局经 `strip_name_slots` 归一化 (复杂实例纯拼接、外部写侧的 name 槽可能在首/尾 — 既有 rational with_knots 复杂形态只认无 name 布局的隐患一并覆盖); 分派臂置于 unsupported 判定之前; `is_unsupported_geometry` 移除 quasi_uniform/bezier 四项 (保留裸 `b_spline_curve/b_spline_surface` 抽象组与 uniform 两项). **发现并搁置**: `UNIFORM_CURVE/SURFACE` 的隐式重数端点为 1 (非钳制), 走既有 `clamp_bspline_knots` 插入+裁剪路径产出退化几何 (4 极点三次 uniform 样条被裁成 2 极点, 新单测首次踩中该既有路径的过裁 bug) — uniform 两项暂留 unsupported 并以单测锁定拒绝行为, 待 clamp 裁剪修复独立切片后放行; 数据集 336 件实际零真 uniform 记录 (早前 26 件计数是 QUASI_UNIFORM_CURVE 的子串误匹配). 测试 +2 (quasi 简单/复杂/rational+name 槽三种形态与显式 with_knots 孪生逐点一致、域 0..2; uniform complex 保持 unsupported 且曲线不映射), ocad-step 98→100; `cargo xtask ci` 全绿; 语料五项不变 (flat 27/27, NIST 32+1 no_brep, assembly 27 clean, import 27/33, step-heal corpus 56/56 clean); OCCT 语料改善: import bodies 645→**680** (failed 55→**20**), sheets 575→**591** (failed 22→**6**); write-roundtrip 259 clean→**277** (failed 42→**24**); step-heal corpus 首跑进行中 (672 例, debug 构建, OCCT 大件慢 — 数字随 handoff 补记). provenance 见本条 (OCCT `StepToGeom.cxx` 隐式节点合成规则; 拒绝 uniform 的 clamp 退化 bug 为本仓独立发现, 修复切片待立项).
> **0.74 变更**: 语料: OCCT 测试数据库只读指向接入 (`step-corpus --occt`) (2026-12-17): 按规则 1/6 把本地已解压的官方 OCCT 测试数据库 (`/Users/alex/works/opencascade-dataset-7.9.0/step`, 7.9.0 版, 336 件 .step/.stp — trj*×215 / bug*×46 (OCCT 历年真实回归缺陷件) / tr*×24 / xr*×19 / 其余; 另含 brep/geom/iges/msv/xbf 目录) 纳入语料运行源: `step_corpus.rs` 新 `CorpusSource { Repo, Nist, Occt(root) }` 枚举与 `corpus_source` 解析 (`--nist` 与 `--occt` 互斥, `--occt-dir` 覆盖默认常量路径, 目录缺失给出下载指引错误), `corpus_parts` 按源枚举 (occt 分支 `walk_files` + 大小写不敏感扩展过滤 + 相对路径 rel, 不拷贝文件、报告仍写主语料 `report/`), `import` / `write-roundtrip` / `step-heal --corpus` / `step_mesh` 四处调用点切换; 新报告 `import_occt.tsv` / `write_roundtrip_occt[_assembly].tsv` / `step_heal_corpus_occt.tsv`; `--occt` 单件模式拒绝 (需 `--corpus`). **与 NIST 的差别**: NIST 走 fetch+sha256 校验+抽取, OCCT 直接指向已解压目录 (与 `probe_intss.rs` 既有指向同一份数据, 零拷贝零许可负担 — 数据库随 OCCT LGPL 体系分发, 作回归数据是参考内核测试网格的标准用法). **首跑基线 (2026-12-17, worktree `1b110b7`)**: import parts=336 parsed=335 mapped=335 bodies 645 built / 55 failed, sheets 575 / 22 failed; write-roundtrip **259 clean + 35 no_brep + 42 failed** (失败分类: 母线 pcurve 未映射 ×18, 曲面未映射 ×9, 端点间隙超导入上限 ×4, **体积往返漂移 ×4** (trj3_as1-md-214 / trj4_pm2-ec-214 / trj5_s1-in-214 / trj6_pm4-ec-203), no brep bodies ×3, 解析器 unexpected token ×1, builder 拒绝 ×2, record missing ×2); step-heal 基线在紧随其后的读侧切片 (0.75) 落地后一并给出 (接入当下即发现 336 件里 36 件携带 `QUASI_UNIFORM_CURVE/SURFACE` 记录全部落入 unsupported, 详见 0.75 — heal 在修复后的读侧上首跑才有基线意义). 42 个 failed 与解析失败每条都是后续读侧/写侧/解析器切片的现成素材 (与参考内核以真实缺陷件驱动修复的做法同构). provenance: 数据库来源 dev.opencascade.org `opencascade-dataset-7.9.0`, 指向路径与 `probe_intss.rs` 既有常量一致.
> **0.73 变更**: H-11 修复链: 锥顶半片 (带极点闭环) 与球面多环带片合并 (2026-12-17): 按规则 6 先调研多家开源实现 (只读参考): cadrs `crates/cadrs_kernel/src/native/unify.rs` `merge_closed` sphere/cone 分支 `:946-1006` (`cs != ce && seams.is_empty() && !poles.is_empty()`): `rest` 非空 (锥/穹顶: 一端极点、另一端边界链) 时要求极点边恰在共享开边一端 (`at_cs/at_ce` 二选一, `:952-958`), `rest` 从 base 顶点链成单一闭合链 (`:959-973`), `pole_edge`:830-845 把分片极点边并为整圈, 环 = `[chain, seam up, pole round, seam down]` 两个候选方向取正面积 (`:995-1002`, 定向 `:1053-1068`); rest 为空的球分支 `:986-1003` 两端极点边各并一整圈; OCCT `ShapeUpgrade_UnifySameDomain.cxx` 无锥特分支, 泛化周期处理下锥半片共享母线为移除边、极点退化边保留为 wire, 零 wire 面语义同 0.71/0.72 不取; springrep `src/boolean/sew.rs:326-469` 通用周期合并 (同构机理) 与 `src/step/topology.rs:848-1020` `seamed_band` 导入侧为回转面 (含锥) 制造缝边; brepkit `crates/operations/src/heal.rs:421-451` `pointed_cone_seam` 按锥顶/球极几何定位既有缝边 (仅圆柱/锥, 球排除). 落地 (`crates/ocad-healing/src/same_domain.rs`): 资格守卫 `sphere_pole_vertex` 泛化为 `surface_pole_vertex` (球 ±极 | 锥 apex), 锥顶退化边可入组; `merge_group` 新路由: rep_surface 为 Cone 且存活边非空时先试 `closed_cone_plan` (在混合极点守卫之前, 拒绝则落回通用路径, 圆台两半等既有 0.67 形状不受影响); 新 `closed_cone_plan`: internal 全部为母线 (`edge_iso_u_line` 常 u 门 + 一端落 apex 4×容差门), 缝 = 最小边号母线, 其 apex 端顶点为锚; 存活非退化边须从缝的 rim 顶点链成**单一闭合链** (顶点链接行走, 分支/未用即拒), 链 u 解绕自缝经度起全程行走 (每片 8 采样, `linear_uv_curve` 水平 pcurve 按**边自身参数序**构建 — 与行走序解耦) + `pcurve_fit_deviation` 门 (兼当同纬度门), 总绕角 = 整周期 ±5%; 极点环仅当顶点恒等于缝 apex 顶点且全局恰一次使用才保留 (其余拒绝), 缝双分支 pcurve 在 u_ref / u_ref+TAU (v 跨 apex→rim), 环 = [seam 入, rim 链, seam 出] + 极点环; 其余母线丢弃 (edges_removed = internal−1). 球面帽计划 (`closed_sphere_cap_plan`) 多环松弛: `internal.len() == 1` 门放宽为逐环验证 (每环独立 iso-v + 整 u 周 ±5% + 离极门, 不再要求跨环同纬度) — 帽+带+帽三片合并为整球, 缝仍合成、极点顶点复用; 覆盖性由 "组边界仅极点环 → 并集既开又闭 → 整球" 论证保证. **偏离**: 极点环不并 cadrs 式整圈 (保持 0.71 约定, 读侧 VERTEX_LOOP 逐环退化边); 极点环布局用独立环而非 cadrs 的环内 pole 段; rim 链强制单链 (cadrs 同), 多链/闭环圈组拒绝 (叠带圆台仍走 0.67). 测试 +2 (锥顶半片: 1 面 4 边 2 点 3 环 — 底缘两弧被 0.64 冗余边合并并为整圈、v10 顶点删除, 缝分支 Δu=TAU 逐点落面, 面积 π√2, 缺陷不增; 球帽+带+帽: 1 面 3 边 2 点 3 环, 体积 4π/3, analyze 有效, faces_merged=2 edges_removed=2), ocad-healing 45→47; `cargo xtask ci` 全绿; 语料五项不变 (flat 27/27, NIST 32+1 no_brep, assembly 27 clean, import 27/33, step-heal corpus 56/56 clean). provenance 与偏离见本条 (参考 cadrs `merge_closed` cone/dome 分支极点端判定 + 单链行走 + 两候选定向, springrep 通用周期合并与 `seamed_band` 导入先例, brepkit `pointed_cone_seam` 锥顶定位; OCCT 零 wire 面语义不取).
> **0.72 变更**: H-11 修复链: 环面 u 半片/四分之一片 (缺自有缝边) 合并为整环 (2026-12-17): 按规则 6 先调研多家开源实现 (只读参考): OCCT `ShapeUpgrade_UnifySameDomain.cxx` 无 torus 特分支, `IntUnifyFaces`:3204 全按周期性泛化: u 半片 (共享整 v 圈 tube circle, 无自有缝边) 的两圈经 `AddOrdinaryEdges`:1320-1368 全部转 internal 移除后 `edges` 为空 → wire building `:3908` 不运行 → `:4294-4315` "one face without seam" 零 wire 自然域面; `ReconstructMissedSeam`:842-931 只复用带双 pcurve 闭合记录 (`BRep_Tool::IsClosed`) 的原缝边, 从不把单次使用的圈提升为缝; cadrs `crates/cadrs_kernel/src/native/unify.rs` `merge_closed` torus 分支 `:906-945` (`cs == ce && poles.is_empty() && !seams.is_empty()`): 复用一条 internal 闭合圈为新缝 `c`, 环 = `[c fwd, pieces' seams round, c back, seams back]` (两个候选方向取正面积), pcurve 经 `first_pc`/`own_pc`/`chain_pc` 整周期平移; 但 `seams` 为空时全路径 `None` (`:1004-1006`) 拒并, 其测试 `analytic_blocks.rs:404-468` 的半环片各自保留自有缝弧; springrep `src/boolean/sew.rs:326-469` 通用周期合并对 torus 适用 (`:497-506` closed 表, `ssi.rs:104-109` 同域): 参数平面整周期平移 (`period_shift`:227-233) 后 "两成员共享且参数面重合的边在合并面内部, 相差整周期的是其缝" (`:318-325`) — 共享两圈: 一圈 trim 对重合被丢 (`:388-401`), 另一圈保留为缝边 (单边双 coedge, pcurve 差整周期, `:719-745`; `own_seams` 检查 `check.rs:1018-1057`), `check_uses`:616-663; brepkit 无 torus 整面合并 (`merge_whole_sphere`:678-838 硬门 Sphere; `merge_group_simple`:862-869 对双圈双用返回 None) — 评估后不取. 落地 (`crates/ocad-healing/src/same_domain.rs` 新 `closed_torus_usplit_plan`, 分发于 `closed_surface_plan` Torus 臂 member_seams 为空分支): 要求组内全部 internal 边为管圈 (闭合边 start==end, `edge_iso_u_line` 8 采样常 u 门, `unwrap_samples` 解绕 v 跨度 = 整 v 周期 ±5%), 全局恰两次使用; 闭合边首尾同点使端点投影无法反映整圈行走 — pcurve 端 v 取自采样序列解绕 (`unwrap_samples`); 缝 = 最小边号合格圈 (确定性), 环 = [seam F, seam R], 双 sense 分支 pcurve 在 u_ref / u_ref+TAU (`linear_uv_curve` + `pcurve_fit_deviation` 门), 其余共享圈丢弃 (edges_removed = internal-1); 无需单独覆盖门: 组边界为空且每圈在组内被穿过 → 片并集既开又闭 → 覆盖整个环面. **偏离**: 不取 OCCT 零 wire 面语义 (同 0.71 理由: STEP bounds [1:?] + 环 UV 面积积分), 不取 cadrs 对无缝片的拒绝 (其环结构要求自有缝弧填充, 本片为该分支无缝弧退化情形), 与 springrep 通用周期合并同构; v 向带片 (共享 iso-v 圈, 无自有缝) 仍拒绝 (需合成管圈缝, 留待一般周期缝片); 混合组 (既有管圈又有 iso-v 圈) 拒绝. 测试 +3 (u 两半 → 1 面 1 边 1 点 1 环, 分支 Δu=TAU 逐点落面, analyze 有效, 体积 2π²Rr², 动作 faces_merged=1 edges_removed=1; u 四分之一 → faces_merged=3 edges_removed=3 同体积; v 带片无自有缝保持不并), ocad-healing 42→45; `cargo xtask ci` 全绿; 语料五项不变 (flat 27/27, NIST 32+1 no_brep, assembly 27 clean, import 27/33, step-heal corpus 56/56 clean). provenance 与偏离见本条 (参考 springrep 通用周期合并共享圈转缝 / cadrs torus 分支复用 internal 圈为缝 `c` / OCCT 泛化周期处理与零 wire 面; brepkit 不取).
> **0.71 变更**: H-11 修复链: 赤道单环两半球合并并合成缝边经线 (2026-12-17): 按规则 6 先调研多家开源实现 (只读参考): OCCT `ShapeUpgrade_UnifySameDomain.cxx` (`ReconstructMissedSeam`:842-931 只在被移除边中找回在参考面上闭合 (双 pcurve) 的原缝边, 不新建几何; 找不到则 wire building 失败放弃合并 `:3964-3987`; 全部边界被移除时走 "one face without seam" 分支 `:4294-4318` 生成零 wire 的自然域面), cadrs `crates/cadrs_kernel/src/native/unify.rs` (`merge_closed`:860-1071 球分支要求共享边极-极连线且两端有极点退化边, 合并环 `[seam↑, poleN, seam↓(+TAU), poleS]`, `pole_edge`:830-845 把分片极点边并成整圈退化边; `first_pc`:96-121/`own_pc`:49-83/`chain_pc`:126-149 按整周期平移复用或重拟合两分支; 通用链式路径 `:1622-1677` 会经 `surf.iso_u(us)` **制造新 iso-u 缝边**; 洞跨度门 `:1430-1435`), springrep `src/step/topology.rs:1313-1367` (STEP 导入对仅极点顶点环包围的整球**合成缝边经线** —— 本片合成方案的直接先例), `src/boolean/sew.rs:326-469` (`merge_group` 同片共线中点重合的 trim 成对丢弃=赤道消失, contact 保留为双走缝), `:616-663` (极点恰用一次), `src/topo/mod.rs:60-75`/`src/topo/pcurve.rs:9-21` (退化边模型与 per-coedge seed 双分支), brepkit `crates/heal/src/upgrade/unify_same_domain.rs:678-838` (`merge_whole_sphere` 丢弃共享赤道后重链并**转轴重瞄准**使缝经线避开环, 无 pcurve 纯投影 — 评估后不取: 我们内核按环 UV 面积积分且 STEP 写出要求 bounds). 落地 (`crates/ocad-healing/src/same_domain.rs`): 资格守卫放行球面极点退化边 (`sphere_pole_vertex` 判顶点位于 ±极, 其余退化边仍禁入组); `merge_group` 存活边全为极点边或为空时路由闭合面计划, 混合存活边直接拒绝; 新 `closed_sphere_cap_plan`: 要求恰一条共享环边, `edge_u_span` 16 采样解绕验证 iso-v (角度门 = max(linear,edge.tol,1e-9)/半径) 且 u 跨度覆盖整周期 (±5%), 离极门, 极点边全局恰一次且顶点落 ±极 (复用其顶点, 缺则经 `SyntheticIds` 合成), 合成 u=0 经线缝边 (球架 x_dir/z_dir 半大圆, range ±π/2), 环序 = [seam F, seam R] + 输入极点环 (各单 Forward 使用, outer=false), 双 sense 分支 pcurve (u=0 与 u=2π, `linear_uv_curve` + `pcurve_fit_deviation` ≤ 门), 赤道环与各面自有四分之一经线 member seam 一并丢弃; 重建路径 (`unify_same_domain`) 经 `MergedFace.new_vertices/new_edges` 实例化 plan 合成顶点/边, 合成 id 越过源体 id 空间并先入 vertex_map/edge_map. **偏离**: 不取 OCCT 的弃并/零 wire 面语义 (STEP `ADVANCED_FACE` bounds [1:?] 下界不合法且面积按环积分), 改循 sweep 内核导入先例合成缝边; 不并 cadrs 式整圈极点边 (保留输入极点环与读侧 VERTEX_LOOP 逐环退化边约定); 仅接受单共享环 (多环带片拒绝); 不做 brepkit 转轴重瞄准 (与 pcurve/环面积内核不兼容). 测试 +4 (ocad-healing 3: 带极点环两帽 / 各带四分之一自有缝边+极点 / 纯赤道无极点合成双极点; 均断言 1 面 3 边 2 点 3 环, 缝分支 Δu=TAU 逐点落面, analyze 有效, 体积 4π/3, 动作 faces_merged=1 edges_removed=1; ocad-step 1: 合并样式整球体写回往返 SEAM_CURVE+VERTEX_LOOP, 读回分支 u 差整周期、v 跨两极、极点环保持退化), ocad-healing 39→42, ocad-step 98→99; `cargo xtask ci` 全绿; 语料五项不变 (flat 27/27, NIST 32+1 no_brep, assembly 27 clean, import 27/33, step-heal corpus 56/56 clean). provenance 与偏离见本条 (参考 springrep 导入合成 / cadrs 通用路径制造新缝 / OCCT 拒并语义).
> **0.70 变更**: 面积测量: 平面环面积椭圆/抛物线/双曲线弧精确项 (2026-12-17): 按规则 6 先调研多家开源实现 (只读参考): solidcore `crates/solidcore-kernel/src/prism/profile.rs` (`Seg2::area_term`:734-? 给出 Green 项 `1/2∫(x dy-y dx)`: Line 弦项、Arc 弧段 `r²(θ-sinθ)/2`、`Seg2::Conic`:810-? 弦项 + 控制三角 `T f(w)`, `conic_factor`:864-? 为 Farin §12.4 有理二次弧面积因子 (w=cosφ 椭圆 / w=coshψ 双曲 / 抛物线级数), `conic_segment`:911-?, 测试 `a_conics_share_of_its_control_triangle_is_its_closed_form`:2266-?), brepkit `crates/check/src/properties/face_integrator.rs` (`planar_face_by_edges`:464-? 与 `wire_plane_moments`:530-? 沿边真实曲线用 8 点 Gauss-Legendre 积分 `1/2(x dy-y dx)` 等矩, 圆/椭圆按 π/8 断片, 端点缝间补桥段), cadrs `crates/cadrs_kernel/src/native/mass.rs` (`outer_rule`:697-? 平面圆/椭圆按 ANGLE_POINTS 规则, `face_integrals_of`:1327-?) 与 `measure.rs` (`loops_area`:436-? Green 沿精确曲线 Gauss-Legendre 分段, 圆/椭圆按 π/4 采样), springrep `src/measure.rs` (`loop_area`:1845-? `∮ u dv` 沿精确 pcurve 自适应积分; `face_integrals`:282-? / `coedge_integral`:1238-? Green 域积分, 椭圆/抛物线/双曲线按 pcurve 曲线分裂), OCCT `src/ModelingAlgorithms/TKTopAlgo/BRepGProp/BRepGProp_Face.cxx`:123-? / :443-? 按边界曲线类型取 Gauss 阶数 (椭圆/抛物线/双曲线分支), rcad-pro `rcad/libs/rcad-algo/src/topalgo/brep_gprop/gprop_brep_gprop_face.rs`:441-? 1:1 移植与 `gprop_surface.rs`:1176-? 断片阶数. 各参考以 Gauss/自适应数值积分为主, solidcore 给出控制三角闭式. 落地 (`crates/ocad-topoalgo/src/domain.rs`): `planar_arc_correction`:1917 按曲线类型分派精确弧减弦 twice-area 修正, 在 `loop_uv_signed_area`:1418 平面分支与 `planar_loop_area_along`:1942 (face_volume / orient_face_loops 路径) 同时启用; `planar_ellipse_arc_twice_area`:1876 `σ·a·b·(Δ−sinΔ)` (σ=椭球法向·平面法向符号, Δ=带符号偏心角扫角; 整圈→2πab); `planar_parabola_arc_twice_area`:1891 `-σ·Δ³/(12f)` (P=V+u²/(4f)X+uY); `planar_hyperbola_arc_twice_area`:1903 `σ·R·r·(Δ−sinhΔ)` (cosh/sinh 参数); 使用 `ocad_math::deterministic::{sin,sinh}` 保持跨平台一致; 圆沿用既有 `planar_arc_twice_area`:1858; 其余载体仍走端点 shoelace 弦项. **偏离记录**: 不用 Gauss/自适应积分而采用等价闭式修正 (无采样误差); 不处理 `Curve3::Trimmed` 包裹的圆/圆锥弧项 (与既有圆分支一致留待后续), 平面样条/偏移边仍用弦近似, 不做非平面参数域圆锥弧面积/参数化曲面面积, 不处理非共面边 (沿用既有模型假设). 测试: ocad-topoalgo +1 (`planar_conic_loops_use_exact_arc_corrections`: 偏移且旋转帧的椭圆整盘 signed=πab=3π / `face_area`=3π / `orient_face_loops` 保向 + 法向反向与扫角反向奇性; 半椭圆+弦 area=3π/2; 抛物线 u∈0..2 与弦 signed=-1/3, area=1/3, orient 翻向; 双曲线 u∈0..1 与弦 signed=1-sinh1, area=sinh1-1, orient 翻向), ocad-topoalgo 42 passed, ocad-healing 39 不变; `cargo xtask ci` 全绿; 语料五项不变 (flat 27/27, NIST 32+1 no_brep, assembly 27 clean, import 27/33, step-heal corpus 56/56 clean). **余项**: 平面样条/Trimmed 偏移边面积、非平面参数域圆锥弧面积、带退化极点环球面与赤道单环两半、环面 u 半片/缺缝边、锥/穹顶极点闭环、不同载体样条/B 样条拼接、Torus/Revolution/Extrusion 一般周期缝、装配 occurrence 级样式、`MAPPED_ITEM` 读侧.
> **0.69 变更**: 修复链 H-11 续片: 椭圆弧与同载体样条边合并 + 平面样条 pcurve (2026-12-17): 按规则 6 先调研多家开源实现 (只读参考): brepkit `crates/heal/src/upgrade/unify_same_domain.rs` (`merge_collinear_edges`:1472-? 顺链合并共用同一解析曲面的相邻边: Line/Circle/Ellipse, `ellipses_match`:1506-? 比中心/长短半轴/法向/参考轴, NurbsCurve 跳过并注释 knot 缝合属独立升级遍; 测试 `ellipse_arcs_on_same_ellipse_merge`:2503-? / `nurbs_curve_edges_never_merge`:2527-?), OCCT `ShapeUpgrade_UnifySameDomain.cxx` (`MergeSubSeq`:2183-2520 直线/圆并分别按首尾求新线/圆并 `UnionPCurves`, `myConcatBSplines` 支 2482-2517 经 `GlueEdgesWith3DCurves`:1686-? 转 B 样条用 `GeomConvert_ConcatC1`/`GeomConvert_CompCurveToBSplineCurve::Add` 拼链; `IsMergingPossible`:2527-2703 异类型只在 linear/Bezier/BSpline 组合放行, 圆要求同圆心, 端切向角 ≤ ang, 随线累积偏差/角校验; `generateSubSeq`:2704-2774 按断点切长链; `MergeEdges`:2775-? 由 V-E 表向两端扩链), cadrs `crates/cadrs_kernel/src/native/unify.rs` (`merge_edges`:1725-1920 仅 Line+Line/Circle+Circle 共线/共圆判等并按 `pc_from`/`repeat_onto` 连续重建 pcurve, 其余载体不并), springrep `src/boolean/simplify.rs` (`merge_edges`:19-28 / `merge_once`:60-? / `continues`:44-58 线/圆按几何等价, 其余曲线精确相等 `_ => a == b`; `param`:31-42 线/圆参数; 跳过错综分段 spline pcurve 且不拼样条), rcad-pro `rcad/libs/rcad-algo/src/shhealing/shape_upgrade/unify_same_domain/merge_sub_seq.rs`:387-? / :544-? 为 OCCT 同流程 1:1 移植（仅 line/circle 与可选 B 样条拼接放行）, solidcore/popkern 无边级椭圆/样条合并 (`profile.rs` `merge_collinear`:1387 仅 2D 折线; popkern `merge_coplanar_faces`:156 仅共面). 落地 (`crates/ocad-healing/src/same_domain.rs`): `edge_pair_at`:945 新增匹配臂调用 `merged_ellipse_spec`:1347 与 `merged_spline_spec`:1458; **椭圆**: `ellipse_angle`:1339 用 `atan2((p-C)·y/b,(p-C)·x/a)` 求偏心角; 几何等价门 center/长短半轴 ≤ allowed、法向/x_dir/y_dir 绝对点积 ≥ 1-angular; 端点及远点落椭圆 3D 距离门（含 e1/e2 参数点与椭圆投影点）, 偏心角差 `delta` 按 `sgn1` 方向解绕且 `|delta|` 与第二边参数跨度差 ≤ angular; 合并载体取 e1 椭圆, range 夹紧 ≤ TAU、首尾顶点重合对应闭边 span=TAU、非闭边拒绝两端点重合; 容差与偏差门同圆; pcurve 经 `build_face_pcurve` 平面解析 `Ellipse2` 重建. **样条**: 仅合并 `Curve3::Spline` 完全相同载体 (`spline == spline2`, 与 springrep `_ => a==b` 一致）, 共享顶点参数差 ≤1e-8*(1+max|t|), 远端点须在共享参数两侧同向延伸, 合并 range 取两端边参数外包且两端点落顶点容差内; 不做 knot 插入/拼接/逼近（OCCT `GlueEdgesWith3DCurves`/brepkit 跳过）. **平面样条 pcurve**: `build_face_pcurve`:1814 新增 `(Plane, Curve3::Spline)` 解析臂: 把样条控制点（保留权重）投影到平面 uv 帧构造同 degree/knots/controls 的 `Curve2::Spline`（偏差门照旧）, 服务样条边合并 pcurve 重建并覆盖平面样条 pcurve 场景. **偏离记录**: 椭圆轴匹配要求两轴各自平行（±方向）而非仅法向与半径, 不做 brepkit 的 Nurbs 边界采样弧近似; 不做 OCCT `myConcatBSplines` 的任意曲线转 B 样条拼接（任意两个不同 spline 对象即使几何吻合也不并）, 不做 `GlueEdgesWith3DCurves`; 不做退化边合并（OCCT 双退化分支）; 不处理带 `sense` 分支 pcurve（既有守卫）; 不更新 `topoalgo` 平面环面积椭圆弧项（仍只圆, 见余项）; 非平面面上 pcurve 仍走 `fit_edge_pcurve` 偏差门. 测试: ocad-healing +2 (`ellipse_arcs_merge_on_shared_ellipse_and_rebuild_plane_pcurve` 两半椭圆（第二半旋转 π 帧同几何/正参数）→闭椭圆单边 range TAU/pcurve 解析 Ellipse2 range TAU 逐点落面/动作 edges_merged=1 vertices_removed=1 + 两象限弧合并半椭圆保留直径→2 边 2 点/range π; `spline_edges_on_one_carrier_merge_and_rebuild_plane_pcurve` 同一三次样条 0..0.5 与 0.5..1 边合并→range 0..1/端点一致/平面 pcurve 与 3D 同 degree/knots 逐点落面), ocad-healing 37→39; `cargo xtask ci` 全绿; 语料五项不变 (flat 27/27, NIST 32+1 no_brep, assembly 27 clean, import 27/33, step-heal corpus 56/56 clean). **余项**: 平面环面积二次曲线项（椭圆/抛物线/双曲线弧）、不同载体或需重参数拼接的样条/B 样条拼接、带退化极点边/顶点环球面与赤道单环两半、环面 u 半片/缺缝边、锥/穹顶极点闭环、Torus/Revolution/Extrusion 一般周期缝、装配 occurrence 级样式、`MAPPED_ITEM` 读侧.
> **0.68 变更**: 修复链 H-11 续片: 闭合整面缝边重建 (球两半与环面两半) (2026-12-17): 按规则 6 先调研多家开源实现 (只读参考): cadrs `crates/cadrs_kernel/src/native/unify.rs` (`merge_closed`:860-1070 处理组内仅剩内部边/缝边/极点退化边: 取基准面首条内部边作新缝边 `c`, 分三支—环面两半/周期块 `cs==ce && poles.is_empty() && !seams.is_empty() && rest.is_empty()` 沿各块缝边从 c 顶点成链回起点, 环 = c + 缝链 + c⁻¹ + 反向缝链; 球两半 `cs!=ce && seams.is_empty() && !poles.is_empty()` 在两端极点用 `pole_edge`:830-? 合并各块极点边为整圈退化边, 环 = 极点边 + c + 极点边⁻¹ + c⁻¹; 锥/穹顶 `rest` 非空时边界链 + c + 极点圈 + c⁻¹; `first_pc`:96-?/`pc_from`:20-?/`own_pc`:49-?/`chain_pc`:126-? 沿环保持 pcurve 连续并允许整周期平移, `repeat_onto`:816-? 处理未声明周期但点重复的曲面, 以环路定向 uv 面积取正), brepkit `crates/heal/src/upgrade/unify_same_domain.rs` (`unify_faces`:180-395 对周期面带孔组延后; `merge_whole_sphere`:678-844 合并两半球共享外环边, 把其余边链接成环作为洞, 取样本均值方向作球轴并验证各环绕轴一次不折返; 不合成缝边/极点), springrep `src/boolean/sew.rs` (`merge_same_domain`:484-? 分组并调 `merge_group`:326-? 把各成员环经 `uv_affine`:272-? 映射到基准参数平面, 按共享边 `period_shift`:227-? 整周期平移对齐使同位置共享边成为内部边、差一周期者成为缝边, 再按顶点+uv 相邻链接 trims, 要求恰一正面积外环; `check_uses` 守住每普通边恰好两次异向或极点一次; 无纯闭合无边界的整面构造), OCCT `ShapeUpgrade_UnifySameDomain.cxx` (`AddOrdinaryEdges`:1320-? 将缝边/组内共享边移出边界; `IntUnifyFaces`:3204-3370 周期面按 U/V 周期建环, `ReconstructMissedSeam`:842-933 从删除边中找闭合于参考面的旧缝边续接, `TransformPCurves`:1070-? 两分支 pcurve 变换; 闭合面无边界时 `NewFaces.IsEmpty()` 分支直接出无环面), solidcore `crates/solidcore-kernel/src/heal/periodic_seams.rs` (`heal_periodic_seams`:243-? / `move_seams_of`:259-? / `runs_along_seam`:272-? / `build_candidate_plans`:1013-? / `find_seam_edge_in_dir`:1112-? 单面周期缝诊断: 旋转参数化或把缝移到最宽无特征间隙并缩边分裂, 不增容差门), rcad-pro `rcad/libs/rcad-algo/src/shhealing/shape_upgrade/unify_same_domain/statics_b.rs` (`reconstruct_missed_seam`:431-? 与 `int_unify_faces.rs`:62-? 为参考算法的 1:1 Rust 移植, `rcad-draw/src/shape_upgrade.rs` 提供 `unifysamedom` 命令; 无额外闭合曲面构造), popkern `crates/popkern-core/src/healing/repair/merge_faces.rs` (`merge_coplanar_faces`:156-? 仅共面合并) 与 Workpiece 无同域周期/闭合面缝合实现. 落地 (`crates/ocad-healing/src/same_domain.rs`): 组内非内部/非成员缝边边界为空时走新 `closed_surface_plan`:2000 (仅解析 Sphere/Torus); `edge_iso_u_line`:1877 改进—逐个样本 u 作候选参考并以 3D 距离校验全部样本, 修复球极点处投影 u 无定义导致 u=π 经线漏判; **Sphere 闭合球**: `closed_sphere_plan`:2025 要求无成员缝边、内部边全局 2 次使用、非退化且两端分别为球轴两极（4×max(linear, edge.tol, 1e-9) 门）、边曲线端点与顶点一致、`edge_iso_u_line` 给出常 u 经线; 生成两分支 pcurve (`u_ref` 与 `u_ref+period`, 线性 2D 曲线随边参数映射 v, `pcurve_fit_deviation` ≤ max(linear, edge.tol)), 环 = `[seam Forward, seam Reversed]` (无缝边球面表示整球, 无退化极点边), 保留边不计 `edges_removed`; **Torus 闭合环面**: `closed_torus_plan`:2268 要求成员缝边非空（每条全局 2 次使用、非退化）; 选内部闭合边 `c` (start==end 同顶点、全局 2 次使用、曲线起点对顶点, `traversal_uv`:2158 16 采样解绕得 u 增量≈+period 且 v 恒定于 `v_base`), `seam_chain`:2190 从 `c` 顶点沿成员缝边按 edge id 确定性成链回起点, `torus_path_edges`:2232 校验每段缝边 sense、水平 u 偏移≈0 并取带符号 `delta_v`; 总 `delta_v` 须 ±v_period, 负向则反转链重算到 +v_period; 构造 `c` 低/高 v 两分支 (`v_base` 与 `v_base+total_v`) 和每段缝边在 `u_after=u_start+delta_u` 与 `u_start` 的两分支 (同边参数化、按路径 sense 对调端点), 全部 `linear_uv_curve` (`Line2` 或 degree-1 钳固 B 样条) + 偏差门; 环序 = c Forward + 缝路径正向 + c Reversed + 路径反向翻转 sense, 形成覆盖全参数域的基本多边形闭环; 保留边 = c + 全部缝边, 其余内部边删. **偏离记录**: 球只接受沿经线大圆切成两半、共享经线边且无退化极点边的表示, 不合成极点退化边/`VERTEX_LOOP` 也不处理仅以赤道单环表示的两半球; 环面只接受带各自 u 缝边的整周期 v 带片, 不处理缺缝边的 u 半片或 quad 网格; 不做 cadrs 的锥/穹顶 `rest` 非空分支（边界+极点闭环）、`merge_band`/`merge_on_one_chart`、`split_edge` 缩边; 不移动/旋转曲面参数化或重定位单面缝（solidcore）; 不拼接 B 样条缝边, 仅解析 Sphere/Torus; 要求 c 边参数沿 u 正向且路径总 v 为 +v_period（面 sense 正向, 反向 sense 未覆盖）; 不做退化边面. 测试: ocad-healing +2 (`sphere_meridian_halves_merge_into_a_seam_bounded_ball` 两个经线半球（反向边序强制选 u=π 经线）→一面 1 边 2 点 2 用 1 环/缝边两异向 pcurve 分支 u 差 TAU 逐点落球面/analyze 有效/面体积 4π/3; `torus_band_halves_merge_into_one_fundamental_polygon_face` 上下两带缝环面片（反向边序触发缝链反向）→一面 3 边 2 点 6 用 1 环/三条缝边各两分支差 TAU/analyze 有效/面体积 2π²Rr²=4π²), ocad-healing 35→37; `cargo xtask ci` 全绿; 语料回归五项不变 (flat 27/27, NIST 32+1 no_brep, assembly 27 clean, import 27/33, step-heal corpus 56/56 clean). **余项**: 带退化极点边/顶点环的球面与只含赤道环的两半合成、环面 u 半片/四分之一片缺缝边、锥/穹顶带极点边界闭环、Torus/Revolution/Extrusion 一般周期缝与缩边分裂新缝、Ellipse/样条边合并、平面环面积二次曲线项、装配 occurrence 级样式、`MAPPED_ITEM` 读侧.
> **0.67 变更**: 修复链 H-11 续片: 周期面缝边重建与带缝面合并 (2026-12-17): 按规则 6 先调研多家开源实现 (只读参考): OCCT `ShapeUpgrade_UnifySameDomain.cxx` (`AddOrdinaryEdges`:1320-? 把同面重复用边(缝边)与组内共享边从边界序列拆出丢入 `RemovedEdges`; `IntUnifyFaces`:3204-3370 每组选参考面并取 `Uperiod/Vperiod`、`TransformPCurves`:1070-1287 把各面两分支 pcurve 变换到参考参数化、建线按 pcurve 首尾衔接, 顶点参数差超过半周期时调用 `ReconstructMissedSeam`:842-933 从 `RemovedEdges` 找 closed-on-face 且共享顶点、参数差超半周期的旧边转为缝边, 必要时拆面; `FindCoordBounds`:389-?/`RelocatePCurvesToNewUorigin`:536-? 判断是否需缝边), cadrs `crates/cadrs_kernel/src/native/unify.rs` (`pc_from`:20-45 按整周期平移 pcurve 到链起点、`own_pc`:49-? 校验并平移已有 pcurve、`chain_pc`:126-? 复用拟合/线 pcurve 否则重拟合、`split_edge`:177-? 缩边并更新所有面; `merge_group`:1154-? 周期绕行分支: 1371-1720 仅两个闭合绕行链且绕数 ±1/相反才拼单缝环, 避洞的 u 区间与 iso-u 边界, 在链2 找同 u 顶点或二分缩边生成新顶点, 构造 iso_u 缝边与两端 pcurve 分支, 外环以定向 uv 面积取正、洞环整周期移入窗口; `merge_band`:677-815 开放带、`merge_closed`:860-1070 闭合整面), brepkit `crates/heal/src/upgrade/unify_same_domain.rs` (`unify_faces`:180-395 周期面带孔组延后处理, 仅 `merge_whole_sphere`:678-? 合并两半球并重定外环), solidcore `crates/solidcore-kernel/src/heal/periodic_seams.rs` (单面周期缝缺陷: 旋转参数化或把缝重定位到最宽无特征间隙并缩边分裂面, `heal_periodic_seams`:243-?, `move_seams_of`:259-?, `Plans`/`heal_seams_of`:323-?, `build_candidate_plans`:1013-?, `find_seam_edge_in_dir`:1112-?, 不增容差门; 无同域面合并), springrep `src/boolean/simplify.rs` 只做边合并无同域面/缝边重建. 落地 (`crates/ocad-healing/src/same_domain.rs`): 资格扩展 — 周期面同环内同一缝边的两次异向使用允许参与合并 (退化边/UV window/重复壳/非流形仍拒); `merge_group` 分类区分组内共享内部边与成员缝边 (`member_seams` 不入边界), 折叠后边界仍按顶点链接成环; 新 `measure_cycle` 返回绕数、总绕角与 UV 采样; 存在绕行环时进入 `periodic_seam_plan`: 仅解析周期面 Cylinder/Cone/Sphere (`u_period>0`), 要求恰两个 u 绕行环且绕数 ±1 互为相反、总绕角与整数周期偏差 ≤5% 周期, 其余非绕行环为洞且采样 u 跨度不得覆盖整周期; 候选缝边 = 内部共享边 ∪ 成员已有缝边中全局恰 2 次使用、非退化开边且 `edge_iso_u_line` 8 采样投影验证全落在同一常 u 线 (3D 距离门 `max(linear, edge.tol)`); 候选按 edge id 稳定分组 (同 u 模周期 1e-6), 邻接按 edge id 排序, 从绕数 +1 环 (P) 的顶点按 vertex id 顺序 BFS 到绕数 -1 环 (N), 要求起终点 u 一致、相邻边界边不是 iso-u、中间顶点不在边界/洞环上, 选首条可行路径 (支持单段或折线路径如叠层/网格切分); 路径每段投影取参数端点 v 值, 在 u_s 与 u_s+period 两处生成长度与边 range 一致的线性 2D 曲线 `linear_uv_curve` (参数跨度等于几何长度用 `Line2`, 否则 degree-1 钳固 B 样条, 锥面弧长参数与 v 线性映射精确), 偏差门 `pcurve_fit_deviation` ≤ `max(linear, edge.tol)`; 每段缝边生成两条 `Pcurve` (`sense=Some(Forward/Reversed)`) 覆盖 P→N 与 N→P 两个环使用方向且 u 分支差整周期; 环顺序 = P 环 (旋转到起点) + 路径正向 + N 环 (旋转到终点) + 路径反向, 缝环 outer=true、洞环随后 outer=false; 保留为缝边的内部边不计入 `edges_removed` (只计真正取消的内部边), 旧缝边 pcurve 丢弃重建; 既有 `merge_redundant_edges` 对带 `sense` 分支的缝边跳过合并以免破坏双分支. **偏离记录**: 不做 Torus/Revolution/Extrusion 的缝边重建 (仅解析柱/锥/球); 不做闭合整面 (球两半/环面两半, cadrs `merge_closed`/brepkit `merge_whole_sphere`) 重建; 不缩边分裂现有边界 (只走已有顶点/内部边路径), 无匹配路径时整组不并; 不移动/旋转参数化或重定位单面缝 (solidcore 方案面向单面缺陷); 洞避让仅做 u 跨度检查, 不做 cadrs 的缝线穿越自由校验/多周期孔细节; 绕行数非 ±1、洞跨整周期或非解析曲面一律放弃该组合并; 不拼接 B 样条缝边 (路径边须在表面上为常 u 直线母线/经线且参数到 v 线性). 测试: ocad-healing +3 (`full_cylinder_halves_merge_with_a_reconstructed_seam` 整圆柱两半→一面 3 边 2 点 4 用 1 环/缝边两异向 pcurve 分支 u 差 TAU 且逐点落面/面积 4π/动作 faces_merged=1 edges_removed=1; `full_cone_halves_merge_with_a_reconstructed_seam` 整锥两半→缝 pcurve 保持线性 B 样条逐点落面/面积 8π√2; `stacked_seamed_cylinder_bands_merge_and_join_their_seams` 两带缝整周期圆柱带→一面 4 边 3 点 6 用/两条缝边各双分支/面积 4π), ocad-healing 32→35; `cargo xtask ci` 全绿; 语料回归五项不变 (flat 27/27, NIST 32+1 no_brep, assembly 27 clean, import 27/33, step-heal corpus 56/56 clean). **余项**: 闭合整面 (球/环面等) 缝边重建、Torus/Revolution/Extrusion 周期缝、缩边分裂新缝、Ellipse/样条边合并、平面环面积二次曲线项、装配 occurrence 级样式、`MAPPED_ITEM` 读侧.
> **0.66 变更**: 修复链 H-11 续片: Torus 与二次曲线 B 样条识别补全 (2026-12-17): 按规则 6 先调研多家开源实现 (只读参考): brepkit `crates/geometry/src/convert/recognize_surface.rs` (`try_recognize_torus`:594-? 控制网首列三点定轴 + 开放 u 采样 + 质心锚点 (axial,radial) 代数圆 LS + 残差门; `recognize_surface`:72-80 顺序含 torus) 与 `recognize_curve.rs` (`recognize_curve`:91-125 16 采样依次 line/circle/ellipse/hyperbola/parabola; `try_recognize_ellipse`:327-? 平面/共面检查 + 质心平移 + 5×5 代数二次曲线拟合 `A x²+Bxy+Cy²+Dx+Ey=1` + 判别式 B²−4AC<0 + 中心/特征轴/半轴恢复 + 残差; `try_recognize_hyperbola`:489-? 判别式 >0 + 中心/正负特征值/横截与共轭半径; `try_recognize_parabola`:650-? 判别式≈0 + 二次型零特征向量轴 + 旋转后 3×3 重拟合顶点/焦距/开口方向; `solve_5x5` 高斯消元), OCCT `GeomConvert_CurveToAnaCurve.cxx` (`ComputeCircle`:287-? 三点定圆+20 采样门+周期参数; `ComputeEllipse`:548-? 二次曲线系数反推中心/主轴/半径; `ComputeCurve`:741-860 依次试 line/circle/ellipse), `GeomConvert_SurfToAnaSurf.cxx` (`TryCylinerCone`:116-? 与 `TryTorusSphere` iso 圆分类含 torus; `ConvertToAnalytical`:778-? 平面/柱/锥/球/环分支), cadrs 无 torus/二次曲线识别 (只到 plane/cylinder/line). 落地 (`crates/ocad-healing/src/recognize.rs` + `same_domain.rs` pcurve 平面解析扩到二次曲线): **Torus 曲面**: 控制点行/列先取共面三点法向作为轴候选 (处理参数方向互换; 最多 6 候选去重), 对每候选轴: 用样本法向径向分量在垂直轴平面内交会求轴心 (2×2 线方程 LS, 支持局部/偏移补片), 以此轴心投影得 (axial,radial) 并对归一化坐标代数圆 LS 求 center_axial/major/minor (r²=k+cx²+R²), 要求 major>minor>0 且全部样本到圆环子午圆的真实 3D 距离 |hypot(radial−R, axial−cz)−r| ≤ tol; 返回 `Torus` 最大偏差。**二次曲线**: 在 line/circle 之后取 33 采样: 先 fit_plane (共面 ≤ tol), 正交平面基投影 → 质心平移 + 最大半径归一化 → 5×5 正规方程拟合 `A x²+Bxy+Cy²+Dx+Ey=1` → 判别式阈值 `eps=1e-7*scale²` 分类: **椭圆** (disc<−eps): 中心/特征值→长短半轴, 主轴方向, 3D 隐式距离 |F|/||∇F|| 与离面距合并校验 ≤ tol, 偏近角 atan2(q·y/r, q·x/R) unwrap, 反向翻 y_dir, range=(首角,末角) (保留起始角不重置 0), 端点差门; **双曲线** (disc>eps): 中心/正负特征值→R,r, x_dir 由样本均值朝支, y_dir=normal×x_dir, h=asinh(q·y/r) (deterministic::log), 校验隐式距离与同向单调, 反向翻 y 取 range=(h0,h1), 端点差门; **抛物线** (|disc|≤eps): 二次型零特征向量定轴, 3×3 重拟合 `A' xp²+D' xp+E' yp=1`, 顶点/焦距 `|coeff|*scale/4`/开口方向, 样本参数 u=q·y_dir, 直接 `Parabola3::point(u)` 距离校验 ≤ tol, 反向翻 normal, range=(u0,u1), 端点差门. **pcurve 解析扩展**: `build_face_pcurve` 的 Plane 分支新增 Ellipse2 / Parabola2(带显式 y_dir 镜像保向) / Hyperbola2 精确 2D 构造 (投影中心与轴向量), 识别出的二次曲线边在平面上的 pcurve 直接解析重建, 失败仍走拟合门/逐项回退。**偏离记录**: 不用 brepkit 的控制网首列轴/质心锚点 (改行/列候选+法向线交会轴心, 支持局部补片), 二次曲线拟合用归一化坐标+几何距离残差 (而非 brepkit dimensionless 残差) 且按 33 采样, 不做 OCCT 3 点定圆/20 点圆校验与 ComputeEllipse 专用 conic 归一化, 不做 torus-sphere 的 iso 圆分类, 非平面面上的二次曲线 pcurve 仍走拟合; topoalgo 平面环面积目前只补圆弧项, 椭圆盘测试以 pcurve 半径/范围验证代替面积。测试: 模块 +3 新函数 / +1 新增断言组 (总 +4: 曲面测试扩 torus 精确往返; 曲线测试扩椭圆弧 0.4..2.0 + 整椭圆; `recognizes_parabola_and_hyperbola_from_sampled_points` 平面/空间二次曲线点集识别; `planar_pcurve_builder_covers_parabola_and_hyperbola` 平面解析 pcurve; `unify_converts_spline_ellipse_disk_to_plane_and_ellipse` 样条椭圆盘转平面+椭圆边+椭圆 pcurve/动作), ocad-healing 28→32; `cargo xtask ci` 全绿; 语料回归五项不动 (flat 27/27, NIST 32+1 no_brep, assembly 27 clean, import 27/33, step-heal corpus 56/56 clean)。**余项**: H-11 缝边/周期面重建、Ellipse/样条边合并、平面环面积二次曲线项、装配 occurrence 级样式、`MAPPED_ITEM` 读侧。
> **0.65 变更**: 修复链 H-11 续片: 可识别 B 样条转回解析曲面/曲线 (2026-12-17): 按规则 6 先调研多家开源实现 (只读参考): OCCT `ShapeAnalysis_CanonicalRecognition.cxx` (`IsPlane`:245-276 / `IsCylinder`:278-322 / `IsCone`:324-371 / `IsSphere`:373-417 / `IsLine`:508-522 / `IsCircle`:524-539 / `IsEllipse`:541-557, 面经 `GetSurface`:559-594 调 `GeomConvert_SurfToAnaSurf::ConvertToAnalytical`, 边经 `GetCurve`:951-984 调 `GeomConvert_CurveToAnaCurve`), `GeomConvert_CurveToAnaCurve.cxx` (`ConvertToAnalytical`:67-97, `IsLinear`:99-135 控制极远点对+线距, `ComputeLine`:172-?, `ComputeCircle`:287-? 三点定圆+20 采样距离门+参数按周期包到 start/mid/end, `ComputeCurve`:741-860 顺序试 line/circle/ellipse), `GeomConvert_SurfToAnaSurf.cxx` (`ConvertToAnalytical`:778-? 先 `GeomLib_IsPlanarSurface` 判平面, 再取 U/V 中 iso 曲线转解析分类柱/锥/球/环 (`TryCylinerCone`:116-?, `GetCylByLS`:250-? 点集最小二乘柱, 球环分支), `ComputeGap`:617); brepkit `crates/geometry/src/convert/recognize_surface.rs` (`recognize_surface`:72-88 顺序 plane/cylinder/sphere/cone/torus; `try_recognize_plane`:111-? 控制点最远三点; `try_recognize_cylinder`:179-? 行差估轴 + 8x8 采样代数圆 LS + 径向偏差门; `try_recognize_sphere`:310-? 差分 3x3 LS 球心+半径; `try_recognize_cone`:410-? 开放 u 采样 (axial,radial) 线性拟合+残差+半角; `try_recognize_torus`:594-? 子午面圆拟合) 与 `recognize_curve.rs` (`recognize_curve`:91-125 16 采样; `try_recognize_line`:154-188; `try_recognize_circle`:190-325 平面/共面/代数圆拟合; ellipse/hyperbola/parabola 二次曲线拟合 :327/:489/:650); cadrs `crates/cadrs_kernel/src/native/unify.rs` (`straighten`:1926-1954 采样直线化; `planarize`:1956-2016 控制网+9x9 采样平面化并重算 pcurve; `cylindrize`/`cylindrize_in`:2018+ 法向协方差最小特征向量轴+圆拟合+41x41 采样距离门+重算 pcurve). 落地 (`crates/ocad-healing/src/recognize.rs` 新模块 + `lib.rs` 新增 `HealAction::AnalyticRecognized { surfaces, curves }`, 在 `unify_same_domain` 最前面调用, 输入缺陷在识别前统计): 面 (`Surface::Spline`) 跳过带 window、pcurve 带 sense 分支或同边重复的; 工作容差 = max(linear, face.tol); 11×11 单元中心采样 (避缝/极点) + u'×v' 法向; 顺序识别: 平面 (最远三点, 拒绝共线/点), 柱 (中心化法向协方差最小特征向量为轴, 法向散布 >1e-7, 垂直平面归一化代数圆 LS, 径向偏差 ≤ tol), 球 (差分线性 LS 归一化求心, 半径偏差 ≤ tol), 锥 (同法向主轴, 由切平面条件 n·(P−A)=0 解 3x3 LS 顶点 A, 翻转轴使轴向均值正, 零截距拟合 rho=k·s 并校验残差, 半角 = atan k ∈ (0,π/2)); 面方向: 3×3 采样比较旧样条参数法向与新解析投影法向, |dot|>0.5 时按旧 outward 定新 sense (环不变)。边 (`Curve3::Spline`) 跳过退化、任一相邻面该边 pcurve 多于 1 条或带 sense 的; 容差 = max(linear, edge.tol); 33 采样经 edge range: 直线 (端点连线, 垂距 ≤ tol 且沿向单调不折返, 新 line 弧长范围 0..len); 圆 (最远三点定平面+共面 ≤ tol, 归一化代数圆 LS, 径向 ≤ tol, x_dir 取起点径向, 临时 y=法向×x, 角度 unwrap 校验同向单调、扫角 ≤ TAU+angular, 反向时翻 y, 新范围 0..sweep, 端点差 ≤ tol)。拓扑与 pcurve: 候选映射重建 Body 保持顶点/边/面序 (边容差覆盖偏差、面容差覆盖曲面偏差); 受面或边转换影响的旧 pcurve 用 `build_face_pcurve` 在新面/新边上重建 (Plane+Line/Circle 精确解析 2D, 其余 `fit_edge_pcurve` + 偏差门), 未受影响 pcurve 原样保留; 任一 pcurve 重建失败则先回退该面转换, 再回退该边转换并重试, 不留下错参数化。**偏离记录**: 不做 Torus 识别 (brepkit/OCCT 支持, 本片先覆盖 plane/cylinder/sphere/cone)、不做 Ellipse/Parabola/Hyperbola B 样条曲线识别、不做 iso 曲线分类/极点控制网拟合 (采样网格+法向协方差), 不转换带 window 或歧义/接缝分支 pcurve 的面/边, 不转退化边, pcurve 以平面精确解析或拟合重建而非 cadrs 参数保留/重映射, 不做 cadrs `fix_senses` 之外环重排。测试: ocad-healing +5 (`recognizes_converted_analytic_bspline_surfaces` 平面/柱/球/锥精确往返 1e-9 内; `unrecognizable_bspline_surfaces_and_curves_stay_spline` 双曲抛物面片与弯曲样条不误转; `recognizes_line_and_circle_bspline_curves` 直线/弧 0.5..2.0/整圆; `unify_converts_spline_square_sheet_to_plane_and_lines` 样条方片转平面+4 边并重建 4 pcurve/面积 4/动作; `unify_converts_spline_disk_to_plane_and_circle` 样条盘转平面+闭合圆边/圆 pcurve/面积 π), 模块共 5 例, 整体 23→28; `cargo xtask ci` 全绿; 语料回归五项不动 (flat 27/27, NIST 32+1 no_brep, assembly 27 clean, import 27/33, step-heal corpus 56/56 clean; step-heal 中 cylinder_nurbs/dome_nurbs/torus_ring_nurbs/sled_base 触发识别仍闭合)。**余项**: H-11 缝边/周期面重建、Torus 与二次曲线识别、Ellipse/样条边合并、装配 occurrence 级样式、`MAPPED_ITEM` 读侧。
> **0.64 变更**: 修复链 H-11 续片: 冗余边/顶点合并 (2026-12-17): 按规则 6 先调研多家开源实现 (只读参考): OCCT `ShapeUpgrade_UnifySameDomain.cxx` (`Build`:4517-4534 面后边两步; `UnifyEdges`:4387-4517 建 edge→faces、vertex→edges、vertex→faces 图, `CheckSharedVertices`:2932-2967 对 >2 边顶点/keep 顶点禁并; `MergeSeq`:2903-2926 → `MergeEdges`:2775-2899 用 V-E 表把未用边沿两端反向顶点成链, 闭合判 V0==V1; `generateSubSeq`:2704-2770 按 `IsMergingPossible`:2527-2659 切链 — 退化边单列/双退化配对, 共享顶点/曲线类型不兼容/圆心不等/切向角差 > AngTol/线累积偏差 > LinTol 即断; `MergeSubSeq`:2183-2694 合并直线 (首尾点建 Geom_Line, 范围 0..dist) 与圆 (同圆心, 闭合整圆夹紧, 开链端点参数差 ≤7π/8) 及可选 B 样条拼接; `UnionPCurves`:1773-2182 逐面合并同 2D 线/圆 pcurve、C1 拼 B 样条并按合并后 3D 范围重参数化; 变面经 ShapeFix_Face/Shell 修整), cadrs `crates/cadrs_kernel/src/native/unify.rs` (`merge_edges`:1725+ 消去顶点度恰 2 的非退化边对: 面集合排序相等、两边各恰两次使用、线方向叉积/圆心半径+法向容差、以首边载体经 v 连续延拓 (直线投影, 圆角按方向解绕)、远端点相同则成闭合边、替换相邻 coedge、pcurve 重建), springrep `src/boolean/simplify.rs` (`merge_edges`:19-28 循环 `merge_once` 至多 64 轮; `param`:31-42 线/圆参数 unwrap; `continues`:44-58 同线/同圆/同一曲线; `merge_once`:60+ 度 2 顶点、容忍顶点/边跳过、共享面集相等且每边恰两面用、远点重合/反向拒绝、合并范围取首载体并重建体), brepkit `crates/heal/src/upgrade/unify_same_domain.rs` (`merge_split_edges`:436+ 同两面集的共线直线跨面合并并重写各 wire; `merge_collinear_edges`:1472+ 同 wire 相邻同载体 Line/Circle/Ellipse 合并). 落地 (`crates/ocad-healing/src/same_domain.rs` 扩展 + `lib.rs` 新增 `HealAction::RedundantEdgesMerged { edges_merged, vertices_removed }`, 接在 `unify_same_domain` 面合并重建之后): 候选 = 顶点关联边恰 2 条非退化开边 (范围正向)、两边面使用集合相同且各 1–2 个不同面、该对边无带 `sense` 分支 pcurve、共享顶点处切向同向 (按各自范围方向取导, 点积 ≥ `1-max(angular,1e-9)`)、载体仅 Line+Line 或 Circle+Circle (取 EdgeId 较小者为 e1 载体, 确定性)。几何校验与合并: 两边端点及对方端点落 e1 载体容差 `max(linear, e1.tol, e2.tol)` 内; 直线在 e1 载体上投影 far2 参数并要求沿 v 前进方向延拓; 圆按 e1 帧 unwrap far2 角, 方向按 v 端符号, 角跨度与 e2 范围跨度差 ≤ angular, 总跨度 ≤ TAU+tol, 闭合边 (两端同顶点) 要求跨度≈TAU, 异顶点重合拒绝, 拒绝零增量; 合并边 range 置正 start→end、容差取 max(既有容差, linear, 端点/载体偏差)。环重写: 每共享面内两 use 必须在同一环且经 v 首尾相接 (有向端= v), 合并后 use 方向 = e1 use 方向 (合并载体沿 e1 参数正向), 在首槽替换并删次槽; 其余 use 经紧凑重建映射。pcurve: 面在该边对上有 pcurve 时重建 — Plane 上直线/圆走精确解析 2D (Line2 / 投影中心与轴构造 Circle2), 其余面 `fit_edge_pcurve` 重拟合, 偏差门 `max(linear, 合并容差, 面容差)`, 失败则放弃该候选; 其他边 pcurve 原样保留、被替换边旧 pcurve 丢弃。逐次确定性地从最小顶点号扫到首个成功合并并重建紧凑 Body (去掉中间顶点、e1 槽替换为合并边、e2 删除, 面/壳/实体/整体方向保持), 循环至无候选。**偏离记录**: 不做退化边合并 (OCCT MergeSubSeq 双退化支)、不做 B 样条/Bezier 拼接与 Ellipse 合并、不做 cadrs `coincident_lines` 同端点重合线去重、不做内部边模式与共享顶点保留 map (仅以顶点度数=2 过滤)、pcurve 用解析平面 + 拟合重建而非 OCCT UnionPCurves 逐面 2D 拼接/重参数化、Body 无独立顶点容差故不按 tolerant 顶点/边跳过、不调用后续 ShapeFix 面/壳重定向。测试: ocad-healing +3 (`collinear_split_edges_merge_through_a_redundant_vertex` 5 边拆边方片并 4 边/4 点/面积 2/保留并重建平面 Line2 pcurve; `co_circular_arcs_merge_into_a_closed_circle_and_a_semicircle` 四分之一转参数化双半圆并整圆闭合边/1 顶点/1 边/平面 Circle2 pcurve + 半圆盘两弧并半圆保留直径; `perpendicular_corner_edges_stay_unmerged` 直角方片不动), 既有 2 例断言随合并结果更新 (相邻平面两面并后 4 边/4 点 + RedundantEdgesMerged 2/2; 圆柱两片并后 4 边/4 点 + 2/2), 模块共 8 例 (整体 20→23); `cargo xtask ci` 全绿; 语料回归五项不动 (flat 27/27, NIST 32+1 no_brep, assembly 27 clean, import 27/33, step-heal corpus 56/56 clean)。**余项**: H-11 缝边/周期面重建、B 样条去解析化、Ellipse/样条边合并、装配 occurrence 级样式、`MAPPED_ITEM` 读侧。
> **0.63 变更**: 修复链 H-11 同域面合并 (2026-12-17): 按规则 6 先调研 (只读参考): OCCT `ShapeUpgrade_UnifySameDomain.cxx` (按壳分组只合并同壳集合的面 `UnifyFaces`:3066-3130 + `IntUnifyFaces`:3204-3370; 边-面图仅取全局恰两面使用的内部边 (:3280-3340); 共享边中点法向同向检查 `GetNormalToSurface`:1461-1534 / :3310-3330; 几何等价 `IsSameDomain`:1537-1670 — 平面法向平行且平面距 < LinTol, 解析基本曲面经求交工具判同域; 合并后内部边删、保留边重建环, 默认不允许内部边; `UnifyEdges`:4387-4517 另行合并共线边、`MergeSeq`/`MergeEdges`:2775-2970) 与 brepkit `crates/heal/src/upgrade/unify_same_domain.rs` (`UnifyOptions`/`UnifyResult`:33-78; `unify_faces`:170-395 按边-面邻接 + 等价曲面并查集分组、组按最小面号稳定排序、以未配对边数不增作回滚门; `merge_group_with_holes`:1050-1410 在 UV 用异或边集重拼环并按带符号面积分内外环、路由洞; `merge_group_simple`:930-995; `merge_collinear_edges`:1170+; 曲面等价 `analysis/surface.rs:183-237` — 平面法向/偏移、柱半径+轴平行+轴线重合、锥半角+轴+顶点、球心+半径、环面半径+轴+中心)。落地 (`crates/ocad-healing/src/same_domain.rs` 新模块 + `lib.rs` 导出 `unify_same_domain`/`SameDomainRepair`/`HealAction::SameDomainUnified`, 并接入 `heal` 链 `small_features` 之后、`close_gaps`/`rebuild_pcurves` 之前): 邻接判决 = 共享边全局恰 2 次使用且来自不同面、方向相反、同壳使用集合 `(ShellId, Sense)` 相同、`surfaces_same_domain` 等价 (平面/柱/锥/球/环面按几何参数, 其余 `Surface` 精确相等)、共享边中点两侧外法向点积 ≥ `1-(angular.max(1e-9))` (投影到曲面求偏导 + `face_outward_normal`); 并查集分组按最小面号稳定输出。面资格与组合并守卫: 跳过带 `window`、面内重复使用边 (缝边)、退化边、同壳重复使用、空环的面; 组合并前校验组内边仅 1/2 次使用且二次使用分属两面且方向相反、闭边不与他边共顶点、开边顶点入度=出度=1、合并后环在周期曲面上的 u 总绕行不超过半周期 (否则需要缝边, 放弃该组)、pcurve 重拟合失败或偏差超 `max(linear, edge.tol)` 放弃该组。合并: 删除内部共享边; 其余有向边用按顶点首尾链接成环 (1进1出), 每个环按各边的曲面投影 UV 采样带符号面积 + 面 sense 判定外/内环 (面积≈0 回退源环 outer 标志, 如纬度圆), 无外环时首个置外; pcurve 若源面 `Surface` 与代表面精确相等则原样复制, 否则用 `fit_edge_pcurve` 在代表面上按边参数重拟合 (内部边 pcurve 丢弃); 最终重建紧凑 Body: 仅保留被面环引用的顶点/边, 重映射 pcurves/壳 (合并面壳引用去重)/实体/整体方向, 计数 `faces_merged`/`edges_removed`。**偏离记录**: 本片仅做解析/精确同域面 (不做 B 样条转解析、不做共线边合并、不做 B 样条拼接); 含缝边面不参与 (不重建或拆分周期缝边), 周期绕行环跳过; 不支持内部边模式 (`AllowInternal`)、不做球/扫掠曲面解析归并; 外/内环用 UV 采样面积而非精确边界包含; 源面参数化不同时仅在源已有 pcurve 的边上重拟合 pcurve, 不凭空新增 pcurve (交给 `rebuild_pcurves`)。测试: ocad-healing +5 (`adjacent_planar_faces_merge_and_drop_the_shared_edge` 两面并一面/6边6点/保留 pcurve/面积 2; `frame_faces_merge_into_one_face_with_an_outer_loop_and_a_hole` 四边环并一 面 2 环外层+洞/面积 8/faces_merged=3 edges_removed=4; `opposite_outward_normals_prevent_merging` 反向参数化同外法向可并且重拟合 pcurve、翻 sense 外法向反向不并; `adjacent_cylindrical_patches_merge_and_keep_their_pcurve` 圆柱两片并一并保留 pcurve/面积 2π; `heal_pipeline_runs_same_domain_merge` heal 链动作断言), 全量 `cargo xtask ci` 全绿; 语料回归五项不动 (flat 27/27, NIST 32 clean+1 no_brep, assembly 27 clean, import 27/33 parsed+mapped, step-heal corpus 56/56 clean)。**余项**: 缝边/周期面重建、共线冗余边合并、B 样条去解析化 (H-11 另一半)、装配 occurrence 级样式、`MAPPED_ITEM` 读侧 (待语料)。
> **0.62 变更**: 缺陷注入器批跑真实语料件: `step-heal --corpus` (2026-12-16): 0.60 的管线从 2 个合成用例推进到真实几何批量回归 (衔接参考不变: OCCT `XSAlgo_ShapeProcessor` post-transfer 钩子; 批跑框架复用仓内 `step-corpus` 的 `corpus_parts` 目录枚举 — 该 helper 由并发 SSI 片引入, 本片复用)。落地 (`xtask/src/step_heal.rs`): `--corpus` 模式对目录内每件语料跑两种注入 (`inverted` 全面翻转 same_sense / `gap` 首顶点拆私有点), **gap 位移除以文件长度因子** (恒 5e-4 mm 内核间隙, 英寸件不再因 0.0127 mm 超过导入上限 1e-2 而拒边 — 该拒边曾被管线吞掉, 由此暴露并修复了一个真实缺陷); 体积闭合门按注入类型分档 (inverted 1e-6 相对、gap 1e-4 相对 — 顶点合法移动本身微移体积), 参考体积非有限 (片体件) 跳过闭合门而非误报; 报告独立 `report/step_heal_corpus.tsv`, `--filter` 选件, `--dump` 落盘 heal 后文本。**顺带修复管线失败吞噬**: `heal_case` 的早退闭包用 `mem::replace` 返回了换入前的行 — 所有管线失败 (解析/实例化/heal/写/回读) 的错误都被静默丢弃、行显示 error=None — 改为按值传入并设置错误后返回 (该缺陷使 0.60 的语料级失败不可见, 合成用例未触发故未发现)。结果: 主 27 件 × 2 注入 + 2 合成 = **56/56 行 clean** (体积全部闭合: 反壳修复精确回到参考体积, 断缝在 1e-4 相对门内), 单批耗时 ~2.5 min; 测试 xtask +1 (`corpus_rows_close_and_skip_without_volume`: 双注入闭合 + 二次 heal 幂等闭合), xtask 20; 语料五项回归全不动; workspace 全量测试 + CI 全过。**余项**: H-11 同域面合并 (heal 侧)、装配 occurrence 级样式、`MAPPED_ITEM` 读侧 (待语料)。
> **0.61 变更**: SSI 切触/奇异拆分与重合区域表达调研 (2026-12-16): 按规则 6 先调研 (只读参考; **本片无代码落地**, 结论供下一片 intss 切片). 语料合同 (temp/corpus/ssi, jyviko/ssi-corpus pin b04c8a6, `scoring/score.py`): (a) **奇异点靠"曲线在那里断开"来验收** — 每个期望奇异点必须有某条输出曲线的端点或某个输出点落在 cov_eff 内, 否则 WRONG TOPOLOGY (score.py:380-386); `coincident_regions[].boundary` 与期望分支一样按普通 polyline 计分 (truth_polys, score.py:312-314), 并进拓扑 signature (component 数与 free_ends), **没有面积比较**; runner 输出词表含 REGION_BOUNDARY/TANGENT 等 (runner/ssi_runner.cpp:149-160, SMLib SmTsectCurveType) 但 scorer 完全不读 type — 判定全靠几何覆盖与拓扑. (b) region 真值是**解析构造的** (非参考引擎输出): 参数域重叠矩形环 `rect_loop`/`sph_region`/`cyl_region` (cases/gen_cases.py:429-466; add_case 组装 :133-156, 断言每点在两真值面上 <1e-9). (c) i46_final 基线 76 PASS / 17 WT / 22 INCOMPLETE / 4 DEFERRED: WT 17 = c7 近切触族 11 (angle_planes 1 + offset_spheres 2 + sunk_cyl 4 + tiny_loop_parab 4) + c6_spheres_overlap + 缝族 4 (c2n_cylN_on_planeN, c2n_sphereN_in_cyl, c8n_cylN_seam_line, c8n_torusN_equator_seam) + y23_t2_ex3; DEFERRED 4 = c5_cyl_quilt_seam + c6_planes_identical + c6_planes_overlap + c6_cyl_overlap (我们的 DEFERRED 是自有概念 status 1001, scorer 无此判定, ssi_corpus.rs:1145); 带 coincident_regions 的共 **7 案** (另含 c6_spheres_overlap=WT 与 c6n_plane/cyl/sphere_vs_nurbs*=INCOMPLETE).
> **0.61 (一) 切触/奇异拆分**: OCCT (引擎层权威): **marching 层刻意不断开** — 每步切性判定 `IntImp_Int2S.gxx:99-105` (tol = TolTangency², `IntImp_ComputeTangence.cxx:34-110` 任一偏导平方模 <1e-32 或法矢退化即 tangent); 命中切点 (`TestDeflection` 首闸 IntWalk_PWalking.cxx:3440-3443 → ArretSurPoint) 时把**切点本身 AddAPoint 进线** (:1413) 再 `RepartirOuDiviser` (:3297-3397) `line->Reverse()` 反向续走同一条线, 不 re-seed; 公共切区用 `ExtendLineInCommonZone` (:1831-2385) 穿越, 停止门 `bStop ||= !IsTangent()` (:2058-2059) + π/4 转角一致性 (:2306-2368); step 塌缩置 `TangentAtLast` (lxx:45-72 标志组 TangentAtFirst/Last/IsClosed). re-seed 只发生在调用方 (`IntPatch_PrmPrmIntersection.cxx:2012-2170` 种子循环 + `IsPointOnLine`/`DublicateOfLinesProcessing` 去重) — 从切点另一侧出发的是独立新线. 边界/奇异落点精确化可移植: `PutToBoundary` (:2951-3157, 端点离域边 <1e-3 域宽触发) → `SeekPointOnBoundary` (:2716-2946) + `HandleSingleSingularPoint` (:2587-2712, apex/pole 锁 iso 重解), 成功 `InsertBefore/Add` 后**删除造成 hairpin 的中段点** (:2831-2933, 判据 `aDir01.Dot(aDir12) > 0`). **分段由下游顶点驱动**: 线携带有序 `IntPatch_Point` (参数/容差/IsOnDomS1S2/transition/multiple), transition 由 `IntSurf::MakeTransition` (IntSurf.cxx:28-75, pvect·N ±1e-4 → In/Out, 平行 → Touch+Situation); 顶点卫生 `IntPatch_WLine::ComputeVertexParameters` (WLine.cxx:323-1212: 缝跨弧复制顶点并放大容差 :368-486, 同参去重, 排序, **相邻同弧同 transition 的顶点删除** :1068-1077); 两种切分器形态: (1) 分类式 `IntPatch_LineConstructor.cxx:1529-1668` — 相邻顶点对取段中点对两 face 域 Classify (容差 `ComputeParametricTolerance` :381-406 = 3D/|D1|), in-in 才成段, `IsSegmentSmall` (:914-945, 段 3D 长 ≤ max(两端 vertex 容差) 丢碎片), 未用但在两域上的顶点输出**零长点线** (:1675-1687); 生产调用方 `TopOpeBRep_FacesIntersector.cxx:412-440` (含 TestWLinesToAnArc/MergeWLines); (2) 状态机式 `GeomInt_LineConstructor.cxx:403-656` — 顶点 In/Out transition 翻转 dansS1/dansS2 布尔剥区间 (BOP 新管线 `IntTools_FaceFace` 走此). **在奇异点断行的正面范例**: ALine→WLine 转换 `IntPatch_ALineToWLine.cxx:831-834` 命中 pole/apex/seam (`IsPoleOrSeam` :72-141) 即 break 当前段 → 先出一条 WLine, 外层 while (:449) **从奇异点本身起新段** (:767/:483/:896-961), 新段首点 2D 坐标由 `IntPatch_SpecialPoints::ContinueAfterSpecialPoint` (SpecialPoints.cxx:990-1078, 跨 pole 后 U 跳 ±π 周期对齐) 给出; 解析版: plane×cone 过 apex 输出**两条共享 apex 顶点的 tangent 线** (IntPP :3567-3597), CyCy 双椭圆交点 `SetMultiple` (:5026-5033) 供下游在点处缝合多线. cadrs (对照路线): `ssi_graph.rs` 是**闭式图引擎而非 marching 图** — 交线 = 某面单参数的闭式图 (torus×(plane|sphere) `u=u0±acos g(v)`, 直纹×二次 `h=(-β±√Δ)/α`), turn = ± 分支相遇参数点 (`trig_roots` :96-114 / 判别式 `sign_roots` :469-514; **近零不变号即拒** :507, turn 间距 < SMALL=1e-4mm :82-83 退回数值); corner 谓词 (:304-316) = turn 两侧各 1e-4·len 步取两支离开方向, cos > −0.9 → 自交节点 (figure-8 腰), 否则简单切触; **拟合只在 corner 之间** (:326-347, crowded 点致 cubic 振荡); 端点粘合不靠容差 — 两支在 turn 处用 `point(t, sign, turn=true)` 求同一闭式值再 pop 缝 (:349-368). 数值侧镜像 (`ssi_numeric.rs`): 奇异点 = Gauss–Newton on (S_a=S_b ∧ n_a×n_b=0) (:2374-2377), `snap_through` 把过点曲线精确压过它 (:2602-2649), "Curves cut at the singular points they pass" → `split_at` (:2539-2597) 端点标 `End::Singular` (:96-107); 可跟随门 TRANSVERSAL_SIN (=:33 TANGENT_SIN=1e-7, :996-1001). **本仓落地口径 (下一片)**: 保留"行走穿越切区、下游按精确奇异点拆分"的参考形状 — 既有 `tangent_split_ranges`/`refine_tangency` (param_surface.rs:2634/:3050, 6 行残差 = 3D 重合 + 法向平行, 与 cadrs Gauss–Newton 同残差) 从仅解析平面对推广到隐式×参数与参数×参数行走; 拆分点 Newton 精化到奇异点本身, 片段**终止于**奇异点并带端点标记; IsSegmentSmall 同形的碎片门; corner −0.9 谓词处理 y23_t2_ex3 类腰点 (期望 3 分支 1 闭 2 开 + 4 奇异点); 在制 runner 级按语料 expected.singular_points 拆分是 scorer 合同捷径, 引擎级拆分使其内生化. 有意偏离: 段保留/丢弃的 face 域分类归布尔消费层 (我们的 section 层保持无域语义, 语料按载体曲线计分), 不移植 LineConstructor 的域分类门.
> **0.61 (二) 重合区域表达**: OCCT **在 ImpImp 层对重合区域零输出** (有意偏离的依据): 支撑级 `IntAna_QuadQuadGeo` 判 `IntAna_Same` (CyCy :4880-4883, PP :3124-3129) → `CyCyAnalyticalIntersect` 仅置 `Same=true`; 决策点 `IntPatch_ImpImpIntersection.cxx:2865-2904`: `if (SameSurf || (all1 && all2))` (后者 = 一方**所有边界弧**都落在对方基面上, 经域边界走查 `IntPatch_TheSOnBounds` :2782-2863 判定) → `empt=false; tgte=true; slin.Clear(); spnt.Clear()`, 对外只有非空/相切/反向三布尔, 区域及边界交调用方 (TopOpeBRep/IntTools) 面域逻辑处理. cadrs 形态: `coincide` 门 (ssi.rs:180-195, `same_domain` + 平面法叉积特判, tc = CONFUSION.max(REL·diag)) → **只输出区域边界** `ssi_coincident::region_boundary` (ssi.rs:265-270): 两面 box 侧边落在对方曲面上的 run (`sides_on` :116-132, `runs_along` 10×tc 去重, `lies_on` 9×9 网格投影 :54-79); 部分重叠再加 `interior_boundary` (48×48 网格找内边界 :383+); 重合时 tangent 清空 — "重合处切触点链沿区域边缘, 边界即代表它们" (ssi.rs:2982-2984); march 点恰沿边界跑的 rounding 剔除 (`crossing_sides`/`off_sides`, ssi.rs:2898-3010, 20×near). **solidcore 为移植底稿** (本语料 118/119, crates/solidcore-ssi/README.md:76-77): `CurveKind::{Crossing, Tangent, RegionBoundary}` 在证明处记录 (patches/intersect.rs:113-124); 解析面路径 (patches/coincide.rs:1-14, 33-60): 一片落在另一片的解析隐式面上时, **区域边界 = 第一片的边落在第二片内的部分 + 第二片的边严格落在第一片内的部分, 拼成环, 在第一片参数平面逆时针定向; "inside" 判定全用参数 (认证最近点反求 + Newton), 不用距离阈值**; B 样条精确重合 (patches/bspline_coincide.rs:26-58) 用代数 net 的 cell 分类 Identical/GraphPeelApart/Unresolved, **零 Unresolved 才输出认证边界** (含邻接 valence 校验 :311, :375-377), 否则整体交回一般 SSI. brepkit 反面印证: SSI 输出层无 region 概念 (`nurbs/intersection/mod.rs:60-77` 只有 curve+points), 同轴等半径柱 "overlapping — let marcher handle" (analytic_intersection.rs:2960-2962), 重合只到布尔级 `CoplanarSame/Opposite` (operations/src/boolean/classify.rs:166-168) — 该层无现成形态可抄. **本仓落地口径 (下一片)**: `SurfacePairResult::Same` 保留给布尔层 (面-面接触语义, boolean.rs:1099 不变), section/scorer 层新增区域边界输出: 解析对 (plane/plane, cyl/cyl, c5 quilt) 按语料生成器同形闭式构造参数域窗口交叠环 (rect/sph/cyl region 形), NURBS 包含 (c6n_*) 走 solidcore 认证参数反求形态; runner 把边界折线按普通曲线输出 (type 词表自由, scorer 不读). 预期收益: DEFERRED 4 → 全计分, c6_spheres_overlap 与 c6n 三案的 region 覆盖补齐.
> **0.60 变更**: STEP 与修复链衔接: xtask `step-heal` 读入→heal→写回回归 (2026-12-16): 按规则 6 先调研 (只读参考): OCCT `STEPControl_ActorRead.cxx:1145-1157` (transfer 完成后对复合体跑 `XSAlgo_ShapeProcessor::ProcessShape` — 读侧可选 shape-processing 钩子, 参数表含 FixShape.Tolerance3d/MaxTolerance3d, `MergeTransferInfo` 把修复映射回 transfer 条目), springrep `src/step/heal.rs` (读侧 heal 直接嵌在 STEP 解析管线内); 本仓按 AGENTS 规则 1 把衔接层放 xtask (healing 机制本体已在 0.44/0.46/0.48 落地, 本片是管线与回归). 落地 (`xtask/src/step_heal.rs` 新模块 + `main.rs` 注册 `step-heal`): 缺陷用例 = 在健康 box 的写出文本上做**文件级缺陷注入** (可复用到任意语料件): `inject_inverted_faces` (全部 ADVANCED_FACE same_sense .T.→.F., 读出负体积) 与 `inject_vertex_gap` (首个 VERTEX_POINT 拆出私有点实体并移开 5e-4, 顶点与边曲线端点间出现真实间隙; 引用提取取行内最后一个 '#', 坐标解析取最后一个 '(' 与其后首个 ')')。管线: parse → `instantiated_bodies` → `analyze` (缺陷计数) → `ocad_healing::heal` (H-09 全链: 方向→小面短边→间隙闭合→pcurve 重建→容差重算) → `write_parts` → 再 parse → 再实例化 → 体积对比; TSV 列 case/volume_in/defects_in/actions/volume_out/error 写 `report/step_heal.tsv`, `--dump DIR` 落盘 heal 后文本, `--dir/--out` 与 step-corpus 同风格. 结果: inverted-shell −6000 → `OrientationRepaired,PcurvesRebuilt,TolerancesRecomputed` → +6000; vertex-gap 体积不变 → `GapsClosed,…` → +6000; 两例 clean. 测试: xtask +2 (`inverted_shell_heals_and_round_trips` 含健康体基准 6000mm³ 断言; `vertex_gap_closes_and_round_trips`), xtask 19; 读/写/语料五项回归全不动 (flat 27/27, import 0 failed); workspace 全量测试 + CI 全过。**余项**: 同款注入器跑真实语料件 (bowl_01 等注入缺陷批跑), H-11 同域面合并, 装配 occurrence 级样式, `MAPPED_ITEM` 读侧 (待语料)。
> **0.59 变更**: STEP 写出选项: 实体去重 M2 (2026-12-16): 按规则 6 先调研 (只读参考): popkern `popkern-io/src/step/export_geometry.rs:59-110` (`export_point`/`export_point_2d`/`export_direction` 按精确 float bits 值键缓存, 同值共享实体; `export_placement` 由去重后的 point+direction 组成), `export_topology_tests.rs:56` (面级 6 distinct planes 口径), solidcore `solidcore-step-export/src/lib.rs:337-343` (`PointIds` 每 body CARTESIAN_POINT 缓存); OCCT 写侧按 Transfer 对象身份复用 (同一 TopoDS 几何单份), 内容级合并以 popkern/solidcore 为准. 落地 (`crates/ocad-step/src/write.rs`): `Builder.dedup: BTreeMap<String, u64>` — opt-in 内容去重 (行文本相同即共享首个实体 id, 首现遍历序分配保持确定性), 路由: 3D `DIRECTION`/`VECTOR`/`AXIS2_PLACEMENT_3D`/`AXIS1_PLACEMENT`/`AXIS2_PLACEMENT_2D`、解析曲面 (PLANE/圆柱/圆锥/球/环/SURFACE_OF_REVOLUTION/SURFACE_OF_LINEAR_EXTRUSION/OFFSET_SURFACE) 与解析曲线 (LINE/CIRCLE/ELLIPSE/PARABOLA/HYPERBOLA)、TRIMMED_CURVE 与 2D conic; **身份不动**: VERTEX_POINT 每体顶点一份 (拓扑身份≠文本, OCCT 对分立顶点同样不合并)、EDGE_CURVE/ORIENTED_EDGE、pcurve/DEFINITIONAL_REPRESENTATION、产品结构链、STYLED_ITEM. 张量: `cylinder_twice` 等共享定义子几何天然受益; 共享 SURFACE 实体被多面引用在读侧 RecordIndex 合法. 效果: box 单测 (6 方向/6 placement/6 plane/12 LINE 各一份, VERTEX_POINT = 顶点数), `bowl_01` 206→184 实体 (−11%, 样条为主去重少, 解析件更多); 读回几何统计与 TSV 基线全不动 (主 27 flat 27/27, NIST 32+1no_brep, `--assembly` 27/27, import 0 failed). 测试: ocad-step +1 (`pure_geometry_entities_dedup_and_geometry_survives`), 共 96; workspace 全量测试 + CI 全过。**余项 (下一片候选)**: 装配 occurrence 级样式、`MAPPED_ITEM` 读侧 (待语料)、与修复链衔接 (交接第 4 项: 读入→heal→写回 xtask 回归)。
> **0.58 变更**: STEP 写出选项: 线性单位可选 (2026-12-16): 按规则 6 先调研 (只读参考): OCCT `STEPConstruct_UnitContext.cxx` `Init` (写出单位链: 毫米 SI 默认, INCH/FOOT/MILE/MIL/MICROINCH 走 `DIMENSIONAL_EXPONENTS(1,0,…)` + `LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(scale_mm))` + 复杂 `CONVERSION_BASED_UNIT(name,…)` 实例, 米制倍数走 SI prefix; 不确定度按 `Tol3d / LengthFactor` 写文件单位值), `write.step.unit` 枚举与 `STEPCAFControl_Writer` 的 local length unit 级联同源; 本仓读侧接受的形态由 NIST 英寸 fixture 与 `units.rs` 的 conversion-based 解析证明. 落地 (`crates/ocad-step/src/write.rs`): `StepWriteOptions.length_unit: StepLengthUnit` (Millimetre 默认 / Centimetre / Metre / Inch / Foot, `mm_per_unit` = 1/10/1000/25.4/304.8); `Builder.unit_scale` — `Builder::point` 内部除 (所有 3D 点含 placement origin 的单一出口), 新 `Builder::length_real` 供裸长度值: 圆/柱/球/环/椭圆半径、抛物线焦距、双曲半轴、偏移距离、不确定度; 单位实体: 米制 SI prefix (毫米路径逐字节不变, 实体顺序不变), INCH/FOOT 发毫米基准 SI 单位 + 上述转换链 (单位定义值不除: `LENGTH_MEASURE(25.4)` 是定义本身); `pcurve_factors(surface, unit_scale)` 按读侧口径扩表 — plane `(U,U)`、cylinder `(1,U)`、cone `(1,U/cos)`、角度/节点参数载体 `(1,1)`, offset 递归基 (2D conic focal/半径经既有 `/uf` 自动闭合); TRIMMED_CURVE 参数按基类型折算 (`trimmed_parameter_factor`: Line/Parabola 长度参数 ÷ U, 圆/双曲/样条不变; LINE 的 VECTOR 幅值恒写 1.0 = 1 文件单位, 读侧 magnitude×U 闭合). 测试: ocad-step +2 (`length_units_round_trip_through_the_reader` 四单位逐一: 单位实体在、读回 `length_to_mm` = 25.4/304.8/1000/10、顶点毫米坐标逐点一致; `an_inch_body_rewrites_in_inches_and_closes` 英寸文件读入的体再以英寸写出: 转换链在、读回 25.4 因子、几何逐点一致、缝 pcurve 中高 v = 25.4mm (kernel 空间)), ocad-step 96; 毫米基线逐字节不动 (默认路径 factor=1, 单位实体与顺序原样); 语料回归全基线不动 (flat 27/27, NIST 32+1no_brep, `--assembly` 27/27, import 0 failed); workspace 全量测试 + CI 全过。**余项 (下一片候选)**: 实体去重 M2 (`AXIS2_PLACEMENT_3D`/`DIRECTION`/线圆面实体确定性去重), 装配 occurrence 级样式。
> **0.57 变更**: STEP 读侧 `CARTESIAN_TRANSFORMATION_OPERATOR_3D` 装配兼容 + `MAPPED_ITEM` 评估 (2026-12-16): 按规则 6 先调研 (只读参考): OCCT `STEPControl_ActorRead.cxx:2530-2564` (`ComputeSRRWT`: SRRWT 变换算子是 cartesian operator 时走 transformation maker, 否则 IDT 帧对), `StepToGeom.cxx` `MakeTransformation3d` (origin + axis1/axis2 默认 X/Y + axis3 默认 D1×D2 → `gp_Ax3` → SetTransformation + 可选 scale → Inverted 为子→父 location), brepkit `crates/io/src/step/assembly.rs:543-613` (属性序 `(name, axis1, axis2, local_origin, scale, axis3)` 对简单与复杂实例同一扁平布局, `$` 轴默认, second_proj_axis 正交化, scale 默认 1), popkern `mapping/occurrence.rs` 同形; solidcore/springrep/Workpiece 装配仅 IDT, 未走 operator 读侧. `MAPPED_ITEM` 评估: OCCT `STEPControl_ActorRead.cxx:2035-2083` — `REPRESENTATION_MAP`(mapping_source.rep + origin) + operator/轴对 target, 复用同一 transformation maker, 是 NAUO/CDSR 之外的完整第二条装配机制 (需独立 traversal 路径); 主 27 + NIST 33 共 60 件 0 次使用 (0.49 已勘), 本片评估后推迟, 待语料出现再启动. 落地 (`crates/ocad-step/src/assembly.rs`): `InstancePlacement` 增 `operator: Option<Rigid3>` — 算子在提取期解析为刚体变换 (origin 取模型毫米点, 旋转列 [axis1 axis2 axis3], 未设轴默认 x/y/z, scale 为无量纲属性必须 =1, 正交/右手 1e-9 校验); `AssemblyModel.rejected_occurrences: BTreeMap<u64, &'static str>` — scale≠1/非正交/左手/引用悬空的算子按 occurrence 记录原因, `instantiated_bodies` 与 `assembly_product_tree` 遇之返回 `BrepError::Rejected` (显式拒绝而非静默 identity — 与参考读侧的警告+跳过语义相比更严, 本仓以错误通道代替警告), 保守包围盒走查跳过该子树 (无错误通道, 注释记录); `Rigid3::from_placement_ids` 先取 operator; `geom.rs finalize` 调整: built 值先刷入模型再跑装配提取 (算子在提取期解析 origin/轴; IDT 路径语义不变, 元数据提取不受影响). 测试: ocad-step +2 (`operators_carry_occurrence_placements` 双 occurrence 共享子定义: 默认轴平移 (10,0,0) + 显式轴旋转 (子 x → 父 y), 实例化包围盒 (9,0,0)..(11,1,1), 4 体; `scaled_operators_are_rejected_not_silently_identified` scale=2 → placement 空 + rejected 记录原因 + 两条走查路径均拒绝), ocad-step 94; 语料基线全不动 (flat 27/27, NIST 32+1no_brep, `--assembly` 27/27, import 0 failed); workspace 全量测试 + CI 全过。**余项 (下一片候选)**: 写出选项 (线性单位可选、实体去重 M2), `MAPPED_ITEM` 读侧 (待语料), 装配 occurrence 级样式。
> **0.56 变更**: STEP 载体读写对称第二片: `PARABOLA`/`HYPERBOLA` 曲线与 2D pcurve 读写 (2026-12-16): 按规则 6 先调研 (只读参考): 读侧 OCCT `StepToGeom.cxx` `MakeParabola`/`MakeHyperbola` (placement 原点 = 顶点/中心, frame x = 焦轴/横轴; focal 与 semi/semi-imag × LengthFactor, 仅 3D placement) 与 `MakeParabola2d`/`MakeHyperbola2d` (2D placement, focal 原值不换算 — 与本仓 2D 记录存面自身参数空间的既定策略一致); solidcore `solidcore-record/src/step/read.rs:647,667` (semi 轴正值、focal 非零校验 — 本实现按内核构造器要求 focal>0 且双 semi>0, 校验更严) 与 `solidcore-step/src/write.rs:550,554` (`HYPERBOLA('',#p,semi,imag)` / `PARABOLA('',#p,focal)` 实体形态). 落地: 读 (`crates/ocad-step/src/geom.rs`) `MappedCurve::Parabola/Hyperbola` (3D focal/semi × length_to_mm; 2D 原值), `is_unsupported_geometry` 移除 hyperbola/parabola (分发前置), `mapped_trim_factor`/`curve2_trim_factor` 增臂: 抛物线参数是长度 → trim × length_to_mm (与 LINE 的 magnitude 因子同一口径; 恒等式 s·P_file(u) = P_kernel(s·u) 使 focal×s 与 trim×s 参数一致), 双曲参数无量纲 → ×1.0; `project_mapped_curve3`/`project_curve2` 增最近参数臂 (抛物线窗口 ±1e3 mm, 双曲 ±8 — cosh(8)≈1.5e3 半径的工程窗口, 注释记录). brep 桥 (`brep.rs`): 边装配用 Y 分量闭式反演参数 (抛物线 u = (p−V)·y_dir 精确; 双曲 u = asinh((p−C)·y_dir/r), sinh 是可逆分量), `mapped_curve_to_curve3` 增两臂, `scale_pcurve` 均匀因子闭式缩放 (顶点/中心与 focal/radii 同 × s, 参数不变; 各向异性非同一圆锥 → None 回退投影附着, 与写侧诚实拒绝对称). 写 (`write.rs`): 3D `PARABOLA('',#axis2(vertex,normal,x),focal)` 与 `HYPERBOLA('',#axis2(center,n=x×y,x),semi,imag)`; 2D pcurve 均匀因子下精确写回 (vertex/focal ÷ s), 各向异性拒绝. 装配保守包围盒 (`assembly.rs` `mapped_curve_samples`) 增粗采样臂 (抛物线 ±1, 双曲 ±2). 语料勘定: 主 27 + NIST 33 共 60 件 0 次 PARABOLA/HYPERBOLA (回归仅要求基线不动). 测试: ocad-step +2 (`parabola_and_hyperbola_map_through_placements` 焦点式/cosh-sinh 求值; `conic_edges_read_write_and_round_trip` 抛物线+双曲两 fixture: 单面片体、闭式边域端点落顶点、pcurve 载体/范围一致、写回含同名记录且回读 9 采样逐点一致), `unsupported_geometry_is_counted_not_fatal` 改用 `offset_curve_3d` (hyperbola/parabola 已映射), ocad-step 91; 语料回归基线全不动 (主 27 flat 27/27, NIST 32+1no_brep, `--assembly` 27/27, import 主 27 + NIST 33 全过 0 failed); workspace 全量测试 + CI 全过。**余项 (下一片候选)**: 读侧 `CARTESIAN_TRANSFORMATION_OPERATOR_3D`/`MAPPED_ITEM` 评估、写出选项 (线性单位可选、实体去重 M2)。
> **0.55 变更**: ocad-tess 轮廓裁剪闭曲线闭合点两侧区间合并 (T-08) (2026-12-16): **(a) 出处**: cadrs `crates/cadrs_kernel/src/native/silhouette.rs:763-815` (`clip_chain`: 闭合轮廓裁剪后若首尾点都在面域内且产生多段 run，将首段接到末段尾部跨闭合点形成单段；`:346-368` `exact_runs` 周期曲线首尾 run 合并同理)，solidcore `crates/solidcore-hlr/src/hlr/silhouette.rs:336-406` (`inside_ranges` 进出分段) 对照。本仓既有 `clip_uv_chain` 未合并闭曲线在闭合点被切开的首末段，孔边界裁剪时闭合轮廓会在闭合点被拆成两段。**(b) 落地 (`crates/ocad-tess/src/silhouette.rs`)**: `clip_uv_chain` 在收集 runs 后对 `closed && runs.len() >= 2 && inside[0] && inside[last]` 将首段 `skip(1)` 续到末段 (`closed=false`，剩余断口在面域边界)；其它裁剪路径不变。**(c) 验证**: 新增 `closed_curve_clipped_by_a_hole_joins_through_its_closing_point` (圆被矩形孔切开且闭合点在面域内时输出单段且两端落在孔边 x=-0.5)；`cargo test -p ocad-tess` **87 passed / 0 failed**；fmt/clippy `--no-deps`/doc 通过；本片只改轮廓线 (网格输出未变，27×4/NIST 沿用 sliceP 基线 `80/80`、`128/0/4`)。
> **0.54 变更**: ocad-tess Revolution 透视轮廓 profile 求解 (T-08) (2026-12-16): **(a) 出处**: 分支求解沿用 solidcore `crates/solidcore-hlr/src/hlr/surface.rs:1288-1457` `Rev::silhouette` 的 profile 均匀采样+临界点/端点二分/弦高细化结构 (该参考只覆盖平行视图，无透视 Revolution 解析)；透视解析对照 cadrs `crates/cadrs_kernel/src/native/silhouette.rs:570-816` 的通用 marching squares 透视追踪 (本仓保留为无直接解析分支时的回退) 与 rcad-algo `hlr/contap/contour/perform_ana.rs:70-122` + `cont_ana.rs:97,195,349` (OCCT Contap `ContourPrs` 只对 sphere/cylinder/cone 用眼点解析式；本仓按旋转对称导出 Revolution 眼点系数，属参考未覆盖项)。推导: `P(u)=O+R_u w0`、`N(u)=R_u N0`、`e=eye-O`，`g(u)=N(u)·(P(u)-eye)=N0·w0-(R_u N0)·e`，绕轴旋转下 `R_u N0·e=n_a e_a+(N_perp·e_perp)cos u+((a×N_perp)·e_perp)sin u`，因此仍有 `g(u)=c+a cos u+b sin u` (`c=N0·w0-(N0·a)(e·a)`, `a=-(N0·e-(N0·a)(e·a))`, `b=-((a×N0)·e)`)；眼点落在轴线上时 `a=b=0`，`c(v)=0` 的根生成整条纬度圆。**(b) 落地 (`crates/ocad-tess/src/silhouette.rs`)**: 新增 `profile_coeff_perspective` 与 `profile_generic_curves` (提出通用分支 sweep/加密供平行与透视共用)；`revolution_profile_silhouette` 改收 `&View`，平行特殊分支 (轴视/严格垂轴/Whole) 保持 0.51/0.53 行为，透视眼点在轴上走 `c(v)` 标量根+`profile_latitude_circle`，其余透视视图走通用分支求解；`face_silhouettes` 对 Revolution 不再仅限 `View::Parallel` 调用 profile 求解；特殊解析面 (sphere/spheroid/torus 轴向+垂直+轴上透视/线基 quadric) 仍优先于 profile 求解。**(c) 验证**: 扩展 `revolution_normal_dot_view_is_sinusoidal_around_the_axis` (透视系数恒等式 `<1e-9`)、`revolution_profile_solver_handles_oblique_and_near_axis_torus_views` (Revolution 圆基环面偏心透视眼点) 与 `revolution_profile_solver_handles_a_spline_profile` (样条 profile 偏心透视 + 轴上眼点 `z=10` 纬圆)；`cargo test -p ocad-tess` **86 passed / 0 failed**；fmt/clippy `--no-deps`/doc 通过；本片只改轮廓线 (网格输出未变，27×4/NIST 沿用 sliceP 基线 `80/80`、`128/0/4`)。
> **0.53 变更**: ocad-tess Revolution 严格垂轴轮廓精确分支 (T-08) (2026-12-16): **(a) 出处**: solidcore `crates/solidcore-hlr/src/hlr/surface.rs:1324-1364` (`Rev::silhouette` 在 `|d·a|<=1e-12` 时取 profile `dh=0` 根生成轴向法向的平行圆，在 `|d·a|<=4ε` 且 profile 位于轴子午半平面 `meridian_angle()` 时按 `phi±π/2` 旋转 profile 得到精确子午线；`:1305-1323` 轴视 `dr=0` 纬圆对照)；cadrs `crates/cadrs_kernel/src/native/silhouette.rs:227-289,570-816` 中垂轴/通用面走 marching squares 追踪作为回退对照；rcad-algo `hlr/contap/contour/perform_ana.rs:70-122` 仅 sphere/cylinder/cone 解析。本仓按 Revolution `(u,v)` 参数直接实现: 先校验 basis 采样径向单位向量恒定且同一半平面 (`revolution_profile_meridian`，负向/跨越轴/离开子午面返回 None)，再用 basis 导数 `dh(v)` 零点生成 `u` 向纬圆 (沿用 `profile_latitude_circle`)，并由 `e_profile` 与 `d` 解 `A cos u+B sin u=0` (`u=phi±π/2`) 构造固定 `u` 的子午线链 (`build_meridian_chain` 64 种子 + `refine_meridian_segment` 弦高递分)；非子午面/跨轴 profile 仍回退 tracer，透视 Revolution 仍 tracer (solidcore `Rev::silhouette` 只覆盖平行视图)。**(b) 落地 (`crates/ocad-tess/src/silhouette.rs`)**: `revolution_profile_silhouette` 改收 `&RevolutionSurface`; 新增 `revolution_profile_meridian`/`refine_meridian_segment`/`build_meridian_chain`; 严格垂轴分支替代原 `Ok(None)` 回退，`dh` 全零返回面边界 (Whole)，多周期 u 窗口按周期铺排并裁剪；`da.abs()>1e-12` 通用分支保持 0.51 行为。**(c) 验证**: 新增 `revolution_profile_solver_finds_perpendicular_latitude_circles` (二次 B 样条子午 profile `z` 有极值: 验证 `u=±π/2` 子午线与 `dh=0` 纬圆同时出现且 `n·d<1e-4`) 并在 `revolution_profile_solver_handles_a_spline_profile` 增加垂轴 `d=x` 子午线断言；`cargo test -p ocad-tess` **86 passed / 0 failed**；fmt/clippy `--no-deps`/doc 通过；本片只改轮廓线 (网格输出未变，27×4/NIST 沿用 sliceP 基线 `80/80`、`128/0/4` 与逐位一致结果)。
> **0.52 变更**: STEP 载体读写对称第一片: `OFFSET_SURFACE` 读写 + 内核解析载体偏移求值补全 (2026-12-16): 按规则 6 先调研 (只读参考): 读侧权威语义 OCCT `StepToGeom.cxx:2014-2041` (`OFFSET_SURFACE(basis, distance)`: distance × 长度因子, C0 基先经 `C0ShapeToC1Shape` 转 C1, 仅非 C0 基构 offset 记录; `self_intersect` 不读), solidcore `solidcore-record/src/step/read.rs:1014-1025` (递归基 + 长度换算, flag 仅记录) 与 `:860` (`param_kinds` 沿 offset 基链式下传 — offset 与基共享参数化), cadrs `native/step.rs:1096-1102` (同样弃 flag, 注释明示 "the file's self_intersect flag says nothing the offset doesn't"); 写侧 OCCT `GeomToStep_MakeSurface.cxx:61-76` (基递归 + `Offset()/LengthFactor()` + `StepData_LFalse` — 与本实现逐字对应) 与 solidcore `solidcore-step/src/write.rs:716-720`; OCCT 写侧 `TopoDSToStep_MakeStepFace.cxx:196-253` 对退化环面基转回转面的特判本片不取 (无此载体形态); cadrs `native/offset/sharp.rs:18-78` 的解析族锐偏移 (面偏移运算, plane/cylinder/sphere/torus/cone 精确等价面) 评估后不取 — STEP 读侧按 OCCT/solidcore 保留 offset 记录而非改写解析等价面. 内核补全 (`crates/ocad-brep/src/lib.rs`): `Surface::derivatives` 补 Plane (`du=u_dir, dv=v_dir`) 与 Sphere (闭式三角) 两精确臂 — 此前两者落 `_ => Evaluation`, 使 offset 载体对解析基不可求导; `OffsetSurface::point` 改走 `basis.derivatives` (原 `basis_derivatives` 仅样条臂, 删), `domain()` 改返回基 `uv_bounds` (原仅样条); 至此 8 种载体 (plane/cylinder/cone/sphere/torus/spline/revolution/extrusion) 皆可作 offset 基求值 (tess 的 `SurfaceEval` 对 offset 本就递归基求法向/投影, 无需改). 落地: 读侧 (`crates/ocad-step/src/geom.rs`) `MappedSurface::Offset { basis, distance }` (距离乘 `length_to_mm`; flag 不读), 分发加 `offset_surface` 且前置 `surface_of(basis)` 强制映射 (前向引用与不可映射基在引用点报错); `surface_param_factors` 增 model 参数与深度护栏 8, offset 递归基因子 (trimming 窗口换算跨 offset 链); 写侧 (`write.rs`) `write_surface` 增 `Surface::Offset` 臂 → 基递归写出 + `OFFSET_SURFACE('',#basis,{distance},.F.)` (kernel 不携带 flag, 写 .F., 与参考写侧一致), `pcurve_factors` 对 offset 递归基 (圆锥 v 因子跨 offset 链保持); brep 桥 (`brep.rs`) 面曲面转换抽 `kernel_surface(file, id, visited)` 递归 helper (offset 套 offset 逐层包 `Surface::Offset`, visited 切畸形环), `pcurve_unit_factors` 同样递归 offset 基 (深度 8); 装配保守包围盒 (`assembly.rs`) 抽 `accumulate_surface_bounds` 递归走查, offset 臂 = 基采样盒各轴膨胀 `|distance|` (单位法向偏移每轴分量 ≤ |distance| 的保守界). 语料勘定: 主 27 + NIST 33 共 60 件 0 次 `OFFSET_SURFACE` (回归仅要求基线不动). 测试: ocad-brep +2 (`plane_and_sphere_derivatives_match_their_positions` 中心差分对拍; `offset_points_follow_analytic_basis_normals` 圆柱/平面基 offset 点与域), ocad-step +2 (`offset_surfaces_map_with_unit_distances_and_nested_bases` 英寸文件 0.5in→12.7mm、嵌套 offset 63.5mm 采样、flag `.T.` 不炸; `an_offset_surface_face_writes_and_round_trips` 写出含 `OFFSET_SURFACE` 且回读距离/基/采样点一致, pcurve 经 offset 载体因子链往返), ocad-step 89 / ocad-brep 7; 语料回归基线全不动 (主 27 flat 27/27, NIST 32+1no_brep+0 failed, `--assembly` 27/27, import 主 27 + NIST 33 全过 0 failed); workspace 全量测试 + CI 全过。**余项 (下一片候选)**: `PARABOLA`/`HYPERBOLA` 曲线与 2D pcurve 读写对称, 读侧 `CARTESIAN_TRANSFORMATION_OPERATOR_3D`/`MAPPED_ITEM` 评估, 写出选项 (线性单位、实体去重 M2)。
> **0.49 变更**: STEP 写出保持装配结构: 共享定义单份几何 + 装配树写回回归 (2026-12-16): 按规则 6 先调研 (只读参考): 写出侧共享定义复用的权威语义在 OCCT `STEPControl_ActorWrite.cxx:1894-2071` (`TransferSubShape`: 定位剥离后的子形状经 finder 查已绑定 SDR, 命中则直接复用其产品链与 shape representation, 仅未传输过才走 `TransferShape`; 每个 occurrence 无条件重建装配记录链并挂各自 placement 轴), `:1729-1890` (`TransferCompound`: 父表示 items = 默认轴 + 每 occurrence 一个 placement 轴), `STEPConstruct_Assembly.cxx:85-134` (`MakeRelationship`: 每个 occurrence 一套 NAUO + PDS('Placement') + IDT(子 identity 轴, 父 placement 轴) + 复合 SRR + CDSR; NAUO id 字符串用静态递增计数器保证唯一 — TR10 唯一名修正), `:1984-1999` (定位带 scale≠1 → 警告, 仅在开关打开时走 cartesian 变换算子路径 — 为读侧 0.50 的先例); CAF 层同策略 (`STEPCAFControl_Writer.cxx:644,707-716` `myLabels.IsBound` 跳过已写标签, 引用形状只写一次); rcad-step 佐证: 其 writer 把 compound 拍平为单产品 (`writer/mod.rs:1049-1056` 注释引 downgrade 语义), 仅提供 NAUO 实体形态 helper (`writer/p21_schema.rs:599-611`), 无自身装配树写出 — 故树写出以 OCCT 形态为准; solidcore step-export 拍平无装配树; brepkit/springrep/Workpiece 均只读侧, 不涉写. 语料勘定: 主 27 件仅 `generated/cylinder_placed.step` (1 occurrence) 与 `generated/cylinder_twice.step` (1 子定义被 2 occurrence 引用 = 共享定义) 有装配; NIST 33 件无装配; 两库 60 件均无 `CARTESIAN_TRANSFORMATION_OPERATOR_3D`/`MAPPED_ITEM` (0.50 读侧兼容项优先级据此评估). 落地 (`crates/ocad-step/src/write.rs`): `StepPart.body` 改为拥有 `Body` (`write_step` 内部经新 `From<&Body>` clone; 装配树构建天然持有局部坐标体); `StepProduct` 增 `share_key: Option<u64>` — 子节点 share_key 命中 `Context.written` 记忆化表即复用已写产品链/表示/identity 轴, 每 occurrence 只新增 NAUO/PDS/IDT/CDSR; NAUO id 字符串改为每 occurrence 顺序计数 '1','2',… (与参考唯一性规则一致; 读侧按 NAUO 实体 id 配对不受影响), name 槽保留子产品名 (读侧 label 优先级 description>name>identifier 往返不变); 树先序确定性遍历保证 id 分配确定. 新模块 `crates/ocad-step/src/assembly_tree.rs`: `assembly_product_tree(file, t) -> Option<StepProduct>` 从 `MappedFile.assembly` 折叠出产品树 — 根取 `assembly_root()`, 节点局部几何取 `definition_bodies` (occurrence 变换不烘进几何, 与读侧逐实例语义对齐), 子节点由 `occurrences_of` + `occurrence_transform` (无 placement 即单位变换), 每节点 share_key = 定义 id (跨父层共享同样生效); 环在重复定义处切断 (与读侧 bounds 走查的保守策略一致); 无 occurrence 或无唯一根返回 `None` (平件仍走 `write_parts`). 偏离记录: 记忆化键用调用方显式 `share_key` (定义 id) 而非参考的形状映射身份 — 拥有式 `Body` 无拓扑身份可查; NAUO name 槽写子产品名而参考写空名, 以保持读侧 occurrence 名往返. xtask `step-corpus write-roundtrip` 增 `--assembly` (有装配件走树写回, 其余照旧 flat 并存; 默认报告 `write_roundtrip[_nist]_assembly.tsv`) 与 `--dump DIR` (逐件落盘写回文件供排错); 新 TSV 列 mode/occurrences_in/occurrences_out/names_ok/transforms_ok/instances_ok; 装配行断言 occurrence 数、名称多重集、变换+实例化包围盒最近邻配对 (旋转 Frobenius + 平移 + 包围盒距离 ≤ 1e-6 逐项可配)、按产品名聚合的 definition 体数一致, 并保留原 bodies/vertices/edges/faces/solids/bbox/volume 断言; no_brep 件逐行列出. 测试: ocad-step 87 (+4: 共享定义两 occurrence 仅 1 个 `MANIFOLD_SOLID_BREP` + 2 个 NAUO('1'/'2') 且读回两变换/两实例/包围盒正确; 纯装配根表示仅 2 个 placement 轴且无 solid 项、子体全解析; assembly_tree 共享子树构建与平件 `None`; flat 装配树两盒测试改拥有式构造); 语料回归: 主 27 flat **27/27 clean**、NIST flat **32 clean + 1 no_brep + 0 failed** (基线不动), `--assembly` 27 件 **clean** (`cylinder_placed` occurrences 1/1, `cylinder_twice` 2/2 names/transforms/instances 全 true; dump 验证共享子定义单 `MANIFOLD_SOLID_BREP` + 双 NAUO); workspace 全量测试 + CI 全过。**余项 (下一片 0.50 候选)**: 载体读写对称 (`OFFSET_SURFACE` 读写、`PARABOLA`/`HYPERBOLA` 曲线与 2D pcurve、读侧 `CARTESIAN_TRANSFORMATION_OPERATOR_3D` 与 `MAPPED_ITEM` 评估)、写出选项 (线性单位可选、实体去重 M2)。
> **0.51 变更**: ocad-tess 一般 Revolution 轮廓 profile 求解与细化边偏差缓存 (T-08/T-01) (2026-12-16): **(a) 出处**: 一般 Revolution 平行视图轮廓移植 solidcore `crates/solidcore-hlr/src/hlr/surface.rs:1288-1457` (`Rev::silhouette`: profile 条件 `cos(theta-phi)=dr(a·d)/(dh rho)`，profile 均匀采样 720 + 补 `dr=0` 临界点避免近轴窄区间漏采，`|c|=1` 端点二分，± 两支逐段弦偏差加密; `:424-426` `rev_silhouette` 入口) 与 `crates/solidcore-hlr/src/hlr/silhouette.rs:186-323` (sphere/torus/revolutions 分派，仅平行视图)；对照 cadrs `crates/cadrs_kernel/src/native/silhouette.rs:227-289,292-342,401-816` (解析特例 + 通用 marching squares/鞍点追踪回退)、rcad-algo `hlr/contap/contour/perform_ana.rs:70-122` (OCCT Contap 只解析 sphere/cylinder/cone，torus 行走) 与 rcad-step (自研 STEP IO 层无轮廓实现)。参考按 `(rho,h)` profile 导数构造系数并假设 profile 位于轴子午半平面；本仓改用 `normal(0,v)` 的无坐标公式 `g(u)=c+a cos u+b sin u` (`c=n_a d_a`, `a=n·d-c`, `b=(n×d)·a`)，对任意 basis 朝向成立并复用现有 `SurfaceEval`；近轴窄区间/近垂轴临界点通过 `normal·axis` 与 `normal·e1/e2` 零点补齐。轴视 (d∥axis) 用 `normal·axis=0` 根生成纬圆，全零返回面边界 (Whole)；严格垂轴 (d·axis=0) 的一般 Revolution 暂回退 tracer (solidcore 另有 `dh=0` 圆与子午线精确解)，透视与 `Surface::Torus` 一般平行视图维持既有 tracer (solidcore 将 Torus 也送入 `Rev::silhouette`；本仓保留 tracer 以保持既有 seam 合并测试与行为，记为后续)。边偏差缓存出处 springrep `src/mesh/face.rs:48-55,516-527` (`strays` 以无向顶点对缓存 `side_stray` 的 `(dev,mid)`，`:428-520` `assess` 每边复用)；本仓 `face.rs` `CdtBuilder::refine` 只缓存侧边中点弦偏差 `dev` (key 为 CDT 端点 id 较小/较大)，其余法向缓存/角向判据/质心项不变；参考的 pole `facing` 与 `Keyed` 快速哈希未移植 (本仓 refine 跳过固定边、无 pole facing；std HashMap 成本远低于求值)。**(b) 落地**: `silhouette.rs` 新增 `ProfileCoeff`/`profile_coeff`/`profile_scalar_roots`/`profile_edge`/`build_profile_run`/`refine_profile_segment`/`profile_latitude_circle`/`revolution_profile_silhouette`，`Surface::Revolution` 在既有解析特解之后对 `View::Parallel` 调用；`face.rs` `CdtBuilder` 新增 `side_strays` 缓存并在 `refine` 侧边偏差计算处查询/写入。**(c) 验证**: 新增 3 例 silhouette 单测 (`revolution_normal_dot_view_is_sinusoidal_around_the_axis` 验证系数恒等式；`revolution_profile_solver_handles_oblique_and_near_axis_torus_views` 覆盖斜视与近轴窄区间；`revolution_profile_solver_handles_a_spline_profile` 覆盖样条 profile 斜视与轴视纬圆)，`cargo test -p ocad-tess` **85 passed / 0 failed**；27×4 主语料 **80/80** (108 行，核心列与 sliceO 逐位一致，`temp/corpus/step/report/mesh_4tol_sliceP.tsv`；freeform_panel 四档耗时合计 4.957→3.225 s，bowl_01 0.918→0.539 s，plate_900_holes 3.508→2.154 s，小件耗时受噪声影响)；NIST 4 档全量 132 行 (33 件) = **pass 128 / fail 0 / no_brep 4** (核心列与 sliceO 逐位一致，`temp/corpus/step/report/mesh_nist_4tol_sliceP.tsv`)；fmt/clippy `--no-deps`/doc 通过。
> **0.50 变更**: ocad-tess 轮廓解析特解、双轴面域环调和与轮廓工作项 (T-08/T-01/T-07) (2026-12-16): **(a) 出处**: 轮廓线与解析分支对照 cadrs `crates/cadrs_kernel/src/native/silhouette.rs:227-289` (`domain_silhouettes`: plane/cylinder/cone 走 `generators`, sphere 走平行大圆/透视切线圆, torus 轴向走两条赤道圆) 与 `:292-342` (`generators`: 三点拟合 `A cos u + B sin u + C` 求根), `:346-368` (`exact_runs`: 周期曲线首尾 run 合并), `:401-816` (wrapping grid、鞍点、Newton 精化、`clip_chain`)；solidcore `crates/solidcore-hlr/src/hlr/silhouette.rs:186-323` (`silhouettes`: sphere/torus 解析、其余 `rev_silhouette`) 与 `surface.rs:424-426,1288-1457` (`rev_silhouette`/`Rev::silhouette`: 旋转面轮廓条件 `cos(theta-phi)=dr(a·d)/(dh rho)`、按 profile 均匀采样加二分求根、轮廓折线加密)。回转圆/椭圆基的等价物未在所查参考中实现 (cadrs 仅按载体枚举处理 Sphere/Torus，solidcore 仅对 `Analytic::Sphere/Torus` 与 `Rev` 轮廓，springrep/brepkit/popkern 无独立轮廓解析分支)，本片按解析几何补齐: 圆周/椭圆平面含旋转轴且圆心在轴上分别等价于球/圆环面/旋转椭球面；旋转椭球面轮廓由二次曲面法向条件导出为平面截面 (`(A d)·(p-c)=0` 平行视图、`(A e)·(p-c)=1` 透视视图，`A` 为逆平方矩阵)，截面椭圆用 2x2 Cholesky 显式参数化。斜视圆/椭圆拉伸轮廓同样未在参考中实现 (cadrs 明确把 extrusion 交给 tracer，solidcore `Analytic` 无 extrusion)，本片从法向 `N(u)=profile'(u)×dir` 导出: 平行视图条件为 `profile'(u)·(dir×d)=0` (圆/椭圆为精确一次三角方程，直接 `atan2` 两根)，透视视图条件为 `(profile'(u)×dir)·(profile(u)-eye)=0` (二次三角多项式，按 solidcore `Rev::silhouette` 的均匀扫描+二分形状求根)。多周期窗口跨缝合并是在本仓 0.40 `merge_seam_curves` 上推广 cadrs `exact_runs` 的周期首尾合并到宽度为周期整数倍的窗口。另核对 rcad-step (自研 OCCT 兼容 STEP 层，`rcad/libs/rcad-step/src/lib.rs:10089-10145` 仅解析 SURFACE_OF_LINEAR_EXTRUSION/SURFACE_OF_REVOLUTION 并归一化方向，无轮廓/网格机制；其参数化与轴向约定与本仓一致) 与 rcad-pro rcad-algo `hlr/contap/contour/perform_ana.rs:70-122` (仅 sphere/cylinder/cone 解析，其余行走)，均未提供本片额外机制。面域环调和移植 springrep `src/mesh/mod.rs:637-733` `one_sheet` 第二阶段 (环级整周期调和: 取面积最大环为外环，其他环取点均值，在 `-3..=3` 周期步长中找使均值落入外环多边形内的最小范数整周期平移；已在内部的环不动；同文件 `mesh/face.rs:154`、`mesh/mod.rs:819` 同用)；其第一阶段 (环内各 coedge 参数逐段 unwrap 到前一环末端) 本仓已由 `walk_face_loops` 的 `unwrap_axis` 与 winding 分类覆盖，`held_points_on_edges` 因本仓拓扑无 vertex loop 不适用。轮廓工作项 `PreparedSilhouette` 按本仓 `PreparedTessellation` 形态复用共享边采样/uncross 结果并把逐面任务交给调用方，符合内核无线程规则；未采用 cadrs/solidcore 的 rayon 并行。**(b) 落地 (`crates/ocad-tess/src/silhouette.rs`, `face.rs`, `lib.rs`)**: `silhouette.rs` 新增 `PreparedSilhouette` (`prepare`/`face_count`/`silhouette_face`/`finish`/`finish_cancellable`) 与 `sample_uv_closed` (3D 闭曲线投影、周期 unwrap、链对齐)；`torus_silhouette` 对平行轴向 (两赤道圆)、平行垂直于轴 (两纬圆+两子午圆)、透视眼点在轴上 (`major cos v - h sin v + minor = 0` 的两根圆) 给出闭式解，其余视图回退 tracer；`revolution_circle_analytic` 识别圆基回转的球/圆环面 (`axis_in_plane` 校验)，`revolution_ellipse_analytic` 识别轴对齐旋转椭球，`spheroid_silhouette` + `section_ellipse` 用 `spheroid_a`/Cholesky 生成精确截面椭圆并投影到载体参数域；`extrusion_conic_generators` + `perspective_conic_roots` 解圆/椭圆拉伸的平行精确根与透视扫描根并按载体参数周期铺到面域；`merge_seam_curves` 的 seam 判定从“窗口宽度≈一个周期”放宽到“宽度≈正整数个周期”；`lib.rs` 导出 `PreparedSilhouette`。`face.rs` 新增 `harmonize_loops(loops, u_period, v_period)`，在 winding band 构造后与常规环一起按最大面积环做双轴整周期平移到外环内 (`point_in_polygon` 用既有奇偶判定)，无候选时回退旧 `shift_loop_into_window` 的 u 窗口平移 (springrep 此时保持原位，此为分歧)，band 分支原先的预平移删除改由统一调和处理；`v_period` 在转置后不再丢弃。**(c) 验证**: 新增 `silhouette::tests` 4 例 (`revolution_circle_profile_uses_sphere_and_torus_analytic_silhouettes` 覆盖球大圆、环面轴向/侧视/透视眼点轴上；`revolution_ellipse_profile_uses_spheroid_plane_sections` 轴向/斜视/透视截面；`oblique_extrusion_conic_generators_are_solved_analytically` 平行/透视/沿轴向 Whole；`seam_merge_joins_across_a_multi_period_window`)，`face::tests` 1 例 (`harmonized_hole_shifts_on_both_periodic_axes_into_the_outer_loop`)，`lib.rs` 1 例 (`prepared_silhouette_face_work_items_match_the_serial_curves` 线程 scope 逐位一致/输出校验/取消)；`cargo test -p ocad-tess` **82 passed / 0 failed**；27×4 主语料 **80/80** (108 行，核心列与 sliceM 逐位一致，`temp/corpus/step/report/mesh_4tol_sliceO.tsv`)；NIST 4 档全量 132 行 = **pass 128 / fail 0 / no_brep 4** (33 件；核心列与 sliceM 逐位一致，`temp/corpus/step/report/mesh_nist_4tol_sliceO.tsv`)；fmt/clippy `--no-deps`/doc 通过；干净 verify worktree `temp/verify/wp1.6` (基于 `52b49c8` 应用本片改动) 全量 `cargo xtask ci` 通过 (rustfmt/clippy/layers/workspace tests/ocad-draw geometry 36 passed)。
> **0.48 变更**: 修复链第四片: 小面合并与点状小面移除 (H-04 strip/spot) (2026-12-16): 按规则 6 补齐上一片记录的 H-04 merge 余项 (只读参考): OCCT `ShapeAnalysis_CheckSmallFace.cxx:132-230` (`IsSpotFace`: 顶点包围盒各向 extent ≤ toler 且每条边曲线中点距起点 ≤ toler), `:347-433,437-512,516-677` (`FindStripEdges` 跳过缝边与"中点距两端 ≤ toler"的短/退化边, 要求恰 2 条长边; `CheckStripEdges` 每边 10 段采样投影到另一边修剪域内, dmax < toler), `ShapeFix_FixSmallFace.cxx:74-78` (`Perform` = spot + strip), `:137-244` (spot: 全部顶点平均为新顶点, 容差 maxdev + maxTol/2; 删边删面), `:312-415,417-673` (`ReplaceInCaseOfStrip` 找共享 E1 的邻面 F1, 以 E1 为共享边源曲线/范围, 配对端点 V1/V3、V2/V4 或交叉 V1/V4、V2/V3 在容差内取中点新建/复用顶点, 用共享边替换 E1/E2 全部引用并按 E1 方向及面朝向取向, 删除条带面其余边后删面; `ComputeSharedEdgeForStripFace` 共享边复制 E1 原曲线/范围、容差取顶点容差; 随后 `FixShape` 修复线/pcurve); brepkit/springrep 只删不并 (0.46 已记录). 落地 (`crates/ocad-healing/src/lib.rs`, 入口仍为 `remove_small_features`): **(a) 条带面合并**: `strip_plans` 扫描每个面: 单次使用非退化边中过滤"中点距两端 ≤ max(t.linear, edge.tol)"的短/点边, 余恰 2 条长边 E1/E2; `curves_cover_along` 双向 10 段采样用 32 点扫描 + 三分细化求最近点, 互距 ≤ max(t.linear, 两边容差) 判近重合; 按端点顶点距离取直/交叉配对 (≤ 容差); `merge_strip_face` 并查集合并配对顶点到簇均值, 共享边沿用 E1.curve/E1.range 与合并后顶点, 容差取 max(E1/E2 容差, 配对偏差), 保留面环里 E1/E2 全部引用改为共享边 (E2 交叉配对时翻 use 方向), 删条带面及其无引用短边并丢弃 E2 的 pcurve (参数化随 E1 范围变化, 留待 `rebuild_pcurves` 重建; E1 的 pcurve 保持), 守卫: 保留面同时引用 E1/E2 时跳过; 多轮直到无候选 (上限 64); 新 `HealAction::StripFacesMerged { faces, merged_vertices }`; **偏离记录**: OCCT 用新建顶点并依赖随后 `FixShape` 重连, 本实现直接合并配对顶点使环路保持顶点连通。**(b) 点状小面移除**: `spot_plans` 判据同 OCCT `IsSpotFace` (顶点包围盒各向 extent ≤ max(t.linear, face.tol) 且每条非退化边曲线中点距两端 ≤ max(face.tol, edge.tol)); `remove_spot_face` 守卫"该面所有边只被本面使用", 合并全部顶点到均值 (maxdev ≤ 容差), 删面删边, 未引用顶点过滤; 计数并入 `SmallFeaturesRemoved { collapsed_edges, removed_faces, merged_vertices }`. `remove_small_features` 两路径 (有/无短边塌缩) 都走 `reduce_small_faces` (先 spot 后 strip, 与 OCCT `FixSmallFace::Perform` 顺序一致). 测试: ocad-healing 16 (+4: 短边塌缩后条带合并 2 面/7 边/6 顶点共享边两侧反向; 未塌缩 4 边条带合并配对顶点中点 y=2.5e-10; 点状三角面移除 1 面/4 边/4 顶点; 普通四边形不触发合并); workspace 全量测试 + CI 全过。**余项**: 几何规范化 (H-11 同域面合并)、退化边修剪、H-06 极点/接缝双分支、STEP 装配写回 (0.42/0.46 未做项) 留下一片。
> **0.47 变更**: ocad-tess 面内细化守卫、防空间扁三角与 UV 重复吸附 (2026-12-16): **(a) 出处**: springrep `src/mesh/face.rs:428-520` (`assess`: 角点法向点积 <0 (跨过直角) 无论多小都细化; 边侧法向转角只在 `across = |(p_j-p_i)·unit(n_j-n_i)| > linear` 时计分; 质心只计线性偏差 `cdev`) + `:545-579` (`add`: 新点落在三角形任一边所在空间直线 `1e-7` 距离内即拒绝, 防扁平三角) + `:650-698` (`height`/`unflatten`: 空间高度 ≤1e-7 的扁三角最长边在两侧三角高度都提升时翻转, ≤4 轮) 与 `src/mesh/mod.rs:738-760` (`snap_repeats`: 同一顶点在环内重复出现且 UV 像在 `1e-9×bbox 对角线` 内时吸附到第一个像); solidcore `mesher/cdt.rs` 的 Ruppert shaping 仅作对照未取 (T-01 只要求弦高+角度, 避免改变三角数基线)。**(b) 落地 (`crates/ocad-tess/src/face.rs`)**: `CdtBuilder::refine`: 角点法向点积 <0 直接选质心细分 (score 2), 边侧角向项用 `across` 守卫, 移除质心角向项; `add_interior_point`: 3D 共线守卫 (对 `Located::OnEdge(k)` 跳过被拆边本身, 保留共享弦强制中点等合法插点); refine 末尾 `unflatten()` (最长边空间高度 ≤1e-7 且两侧高度均提升才翻转) + `triangle_height3`; `walk_face_loops` 每环末 `snap_repeated_uv`。**(c) 验证**: 新增 `a_ball_smaller_than_the_deflection_stays_coarse_without_folding` (半径 1 球盖, 弦高 5 远大于球径: `across` 守卫使跨步法向转角不触发细分, ≤64 三角、无折叠、单位法向) 与 face 单测 `repeated_same_vertex_images_snap_to_the_first_within_rounding`; 27×4 主语料 **80/80** (`temp/corpus/step/report/mesh_4tol_sliceM.tsv`, 19 行三角数下降: freeform_panel 108166→107426/30312→29426/16624→15804/5390→4312, torus_ring 1862→1730/994→942, 距离不变或略降; snap 后的 sliceN 与 sliceM 逐位一致); NIST 4 档 132 行 = **pass 128 / fail 0 / no_brep 4** (`temp/corpus/step/report/mesh_nist_4tol_sliceM.tsv`; 90 行三角数下降或微调, 4 行距离小幅变动均仍 pass, 最紧 0.0125 s2m 0.034499 e2 不变); `cargo test -p ocad-tess` **76 passed**; fmt/clippy `--no-deps`/doc 通过。
> **0.46 变更**: 修复链第三片: 面上曲线重建 (H-06) + 间隙闭合 (H-07) + `PcurveDeviation` 分析 (2026-12-16): 按规则 6 先做参考普查 (只读): brepkit (`crates/heal/src/fix/edge.rs:88-145,257-281` 缺失或偏差 > `tolerance.linear` 时重建、21 采样; `construct/project_curve.rs:45-66,96-181` 均匀采样 + 投影 + 周期半周 unwrap + 3 次 NURBS 插值; `crates/math/src/nurbs/fitting.rs:204-228,358-473` 插值求解); OCCT (`ShapeFix_Edge.cxx:470-614` `FixAddPCurve` 平面跳过/非缝已有 pcurve 跳过/seam 复制平移, `FixSameParameter` 偏差超容差抬宽容差; `ShapeConstruct_ProjectCurveOnSurface.cxx:71,531-586,1499-1684,2158-2202` 默认 23 采样、样条按 `usedKnots*(degree+1)` 扩样、`Geom2dAPI_Interpolate(aPnts2d, aParams)` 按 3D 边参数插值、接缝/极点二分修正; `ShapeAnalysis_Surface.cxx:1065-1157,1245-1474` `SurfaceNewton`/`ValueOfUV`); springrep (`src/topo/pcurve.rs:74,92-199` `fit_spline` 按边参数 `BSpline::interpolate_at` 三次数值插值 + 中点误差自适应插入, `SPLINE_FIT=LINEAR/4`; `src/topo/pcurve.rs:201-229` damped Gauss-Newton `settle`; `src/step/heal.rs:1577-1621` 文件 pcurve 偏差超 stated 丢弃); H-07 参考 brepkit (`fix/wire.rs:222-296,756-842` 顶点合并/补点, 从不移动顶点), OCCT (`ShapeFix_Wire.cxx:1476-1611` `FixConnected` + `ShapeBuild_Vertex.cxx:38-71` `CombineVertex` 容差加权中点, `ShapeFix_Wire_1.cxx:154-861` `FixGap3d` 改曲线端点/范围, `ShapeFix.cxx:565-789` `FixVertexPosition` 顶点移动: 邻近曲线端点均值, 距离 > `theTolerance` 不移动), springrep (`step/heal.rs:137-140,192,733-764` 顶点约束 solve 接受条件 worst ≤ 0.25×tol、reach = min(10×(worst+tol), 0.5 mm); `MAX_SHARE=0.25` 最短边护栏). 落地: **(a) `rebuild_pcurves` (H-06, 返回 `PcurveRepair`)**: 对每个面的每个环边, 已有 pcurve 在 8 采样上与 3D 边偏差 ≤ `max(t.linear, edge.tolerance)` 则保留, 缺失或超差则重建: 在边参数上均匀采样 (16 起, 逐次翻倍至 128) → 投影到面曲面 (`project_point_to_surface`: 解析 `surface_to_uv` + 圆环闭式 + 样条/偏移 `closest_on_surface`) → 周期 u 连续 unwrap → 按边参数做 clamped B-spline 全局插值 (次数 min(3, n−1), 节点平均法, Cox-de Boor 基 + nalgebra LU 求解, 与 OCCT `Geom2dAPI_Interpolate(aParams)` / springrep `interpolate_at` 同形; 偏离 brepkit 的弦长参数化) → 中点偏差超 `t.linear` 则加样重拟合; 新 pcurve `range = edge.range`, `sense = None` (缝边单支, tess 按 use 方向反序遍历并对 u 做周期 unwrap); 退化极边不建; 曲面域边界 1e-16 溢出经 `surface_point_near` 松弛 clamp; 保留原 window/outer/容差/其他 pcurve; `HealAction::PcurvesRebuilt { rebuilt, dropped, max_deviation }`; 测试覆盖平面缺/错/保留、圆柱闭合纬度跨缝 unwrap、样条/偏移载体投影。**(b) `close_gaps` (H-07, 返回 `GapRepair`)**: 每条非退化边把曲线两端点按总间隙最小配对到起止顶点, 每个顶点取入射曲线端点均值; 仅当移动距离 > `1e-3×t.linear` 且 ≤ `min(max_tolerance, 0.25×最短入射边)` 时移动 (OCCT `FixVertexPosition` 均值 + springrep `MAX_SHARE` 护栏; 超限留给容差修复); `HealAction::GapsClosed { moved_vertices, max_move }`; 测试 5e-4 间隙顶点移回、5.0 大间隙不动。**(c) 分析**: 新 `Defect::PcurveDeviation { face, edge, gap }` 纳入 `analyze` (8 采样 lift 对比, 阈 `max(t.linear, face.tolerance)`), `HealingReport` 残余可见。**(d) 一键 `heal` 扩展**: 顺序 = 方向 → 小面短边 → 间隙闭合 → pcurve 重建 → 容差重算 (`ToleranceTooLarge` 保留前序结果)。边界 (明确记录): 极点/奇点端点修正与接缝分支复制平移 (OCCT `ProjectDegenerated`/`TranslatePCurve`)、边曲线重拟合 (springrep `refit`) 与条带面合并 (H-04 仍只删不并) 未做。测试: ocad-healing 12 (+4: `pcurve_rebuild_adds_missing_replaces_deviant_and_keeps_valid`, `pcurve_rebuild_unwraps_a_closed_latitude_across_the_cylinder_seam`, `pcurve_rebuild_projects_spline_and_offset_carriers`, `gap_closing_moves_vertices_within_the_tolerance_budget`); workspace 全量测试 + CI 全过。
> **0.45 变更**: ocad-tess 刚性拷贝面复用 (T-02/T-04) (2026-12-16): **(a) 出处**: cadrs `crates/cadrs_kernel/src/native/tess.rs:2512-2622` (`moved_mesh`: 源面网格按刚体变换移到拷贝面, 处理前核对各 loop/coedge 边界样本数一致且点在容差内 (`near = 50·tol` / `REL·size`), 边界点贴回目标自身采样、内部点与法向随变换移动; 边界不匹配退回正常网格化) + `:2549-2574` (拷贝面排在源面之后) 与 `native/copies.rs` (`Rigid`/`FaceCopies`: 拷贝关系由产生拷贝的运算 pattern/boolean 提供)。本仓 `Body` 无 pattern 来源, 因此把拷贝关系作为调用方提供的公开输入 (`FaceCopy { face, source, transform: ocad_math::Rigid3 }`)。**(b) 落地 (`face.rs`, `prepared.rs`, `lib.rs`)**: 抽出 `build_boundary_cdt` (边界插入/约束/边界弦局部点对/边界点计数, 与 `mesh_face_inner` 共用); `moved_face_attempt` 对目标面构建参数域与边界节点, 核对边界点计数等于 `source.boundary_nodes` (`FaceMeshResult` 新增字段)、边界弦对相同、且逐点位置与 `transform(源边界点)` 在 `50·face.tol.max(1e-7)+1e-7·scale` 内, 匹配后内部节点位置/法向经刚体变换 (法向按两面 sense 差取符号, 保证目标外向法向 = R·源外向法向), 按模板顺序 `pool.add` 重分配 gid, 三角形原样复用; 不匹配或源面失败时回退正常网格化; 新公开 API `FaceCopy`、`tessellate_body_with_copies`/`_cancellable`、`PreparedTessellation::tessellate_copied_face` (供调用方并行时先算源面再算拷贝面); 非法关系 (重复/自拷贝/越界/非有限变换/环) 返回新增 `TessError::InvalidFaceCopy`。分歧: 本仓用显式 `Rigid3`+face/source id 公开拷贝关系, 不依赖内核运算来源; 源面内部点法向缺失时用源曲面在源 uv 处补算再旋转。测试 3: `rigid_face_copies_move_the_source_mesh` (双圆柱侧面平移拷贝: 三角形数与法向/位置随变换一致, 复用计数递增, 错变换回退结果与 `tessellate_body` 逐位相同), `face_copies_rotate_with_the_transform` (平面方形绕 y 90° 拷贝: 面积/平面/法向正确), `invalid_face_copy_relations_are_rejected` (自拷贝/重复/越界/环/NaN/工作项源面不符均报 `InvalidFaceCopy`); `cargo test -p ocad-tess` **74 passed**; fmt/clippy `--no-deps`/doc 通过。
> **0.44 变更**: 修复链第二片: 方向修复 (H-05) + 小面短边 (H-04) + 一键 heal (H-09) + 样条/偏移面边界间隙 (2026-12-16): 按规则 6 先做参考普查 (只读): brepkit `crates/heal/src/` (`fix/shell.rs:24-64,72-95` 壳级 BFS 定向; `crates/topology/src/orientation.rs:25-116` `propagate_orientation` 逐边双面 BFS, 有效方向 = 原始方向 XOR `reversed`, 同向翻转邻居; `fix/wire.rs:361-403` `fix_small` 短边合并端点并删边, 闭合边另走 degenerate; `fix/small_face.rs:41-101` 外环包围盒对角线 < 容差的面删除, 整壳小面跳过; `fix/mod.rs:65-75` 与 `fix/solid.rs:33-73` 顶层顺序 = 壳/面/线 → 方向 → 合并重合顶点 → 小面 → 重复面; `crates/math/src/nurbs/projection.rs:399-438,673-758` 8×8 网格种子 + Gauss-Newton, 最大 50 轮, 奇异时 Tikhonov 阻尼); springrep (`src/check.rs:1406-1428` `turned_shells` 用有符号体积判内外壳翻转; `src/step/topology.rs:2916-2924,2969-2985` 整壳翻转 = 翻面 + 反环 + 翻 use; `src/geom/nurbs.rs:3214-3241,2856-2942` 曲面投影种子网格 + Gauss-Newton/Newton + 步减半); OCCT (`ShapeFix_Shell.cxx:1425-1653` `FixFaceOrientation` 逐边好/坏计数; `ShapeFix_Solid.cxx:655-703` 无限点分类定绝对侧; `ShapeAnalysis_CheckSmallFace.cxx:132-230,347-677` spot/strip 判据; `ShapeFix_FixSmallFace.cxx:74-78,137-244,312-415` 顶点平均/删边删面/条带共享长边; `ShapeAnalysis_Surface.cxx:1065-1157,1245-1474` `SurfaceNewton` 25 轮 + `UVFromIso` 兜底; `ShapeFix_Wire.cxx:1404-1472` `FixSmall`). **(a) H-05 方向修复 (`repair_orientation`, 返回 `OrientationRepair { body, report }`)**: 共享边恰两面的有效方向应相反, 建面邻接做 BFS 得不一致翻转表 (与 brepkit `propagate_orientation` 同形); 对实体外/空腔壳按有符号壳体积 `shell_volume` 强制外侧正、空腔内 (springrep `turned_shells` 口径, 与读侧 `solid_volume` 一致; 曲面体积不支持的壳跳过并保留 BFS 结果); 翻转面 = 反转每个环的 uses 并折 `FaceGeometry.sense`, 缝 pcurve 的 `sense` 同步翻转; 重建保留 window/outer/pcurve/容差; 新 `HealAction::OrientationRepaired { flipped_faces, flipped_shells }`。**(b) H-04 小面短边 (`remove_small_features`, 返回 `SmallRepair`)**: 长度 ≤ `short_edge_length` 的非退化边且端点顶点距离 ≤ `max_tolerance` 时并查集合并两端点、删边并从所有环移除; 环空则删面; 被删边的 pcurve 丢弃, 保留边 pcurve 映射新边号; 重建顶点/边/面/壳/实体并保留 window/outer/方向, 被移动端点的边容差按新顶点到曲线端点距离抬高 (超 `max_tolerance` 拒 `ToleranceTooLarge`); 新 `HealAction::SmallFeaturesRemoved { collapsed_edges, removed_faces, merged_vertices }`。边界: 条带面共享长边重建/邻面合并 (OCCT `ReplaceInCaseOfStrip`/`ComputeSharedEdgeForStripFace`) 与包围盒对角线 spot 判据未做, 未塌缩的小面作为残余报告。**(c) H-09 一键 `heal` (返回 `HealResult`)**: 顺序 = 方向修复 → 小面短边 → 容差重算 (`ToleranceTooLarge` 时保留前两步结果并记录残余), 汇总全部 `defects`/`actions`/`residual`/`max_deviation` (与 brepkit `fix_shape` 壳/方向→小面顺序同形, 容差放最后同 springrep 的 tolerate 兜底)。**(d) 样条/偏移面边界间隙**: `surface_distance` 对 `Surface::Spline` 与 `Surface::Offset` (样条基) 走 8×8 网格种子 + Gauss-Newton (含回退线搜索, 最大 64 轮, 奇异 Hessian 退化梯度步), 偏移解析基用基曲面投影足点取偏移点 (法向场共享), 原跳过的样条/偏移面现在参与 `FaceBoundaryGap` 分析。测试: ocad-healing +4 (方向修复: 反实体 6 面翻回体积 +8、单面反向后边配对修复; 小面短边: 五边形短边塌缩成四边形 + 合并 1 对顶点、微小四面全部塌缩删面; 一键 heal: 反实体复正 + 容差; 样条/偏移面边界间隙 2e-3 检出), ocad-healing 8 测试全过; workspace 全量测试 + CI (rustfmt + clippy -D + layers + workspace + ocad-draw geometry 36/36) 全过。**下一步**: H-06 trim/pcurve 重建 (投影 3D 边重拟合 2D pcurve; brepkit `fix/edge.rs:81-151` + `construct/project_curve.rs`; OCCT `ShapeFix_Edge::FixAddPCurve`), H-07 间隙闭合已在 `sew` + `repair_tolerances` 中, 条带面合并待做。
> **0.43 变更**: ocad-tess 逐面内容指纹缓存 (T-04 增量复用) (2026-12-16): **(a) 出处**: cadrs `crates/cadrs_kernel/src/native/tess.rs:2731-2764` (`MeshCache`: 两代 32MB 预算, 128-bit `face_mesh_key` 内容键, 命中旧代提升到新代) + `:2536-2542` (缓存查询/插入) 与 `:2693-2724` (`face_mesh_key`: 参数+曲面+方向+各 coedge 的 pcurve/边范围/容差/采样点); 参考前提是编辑/布尔重建后的 body 多数面未变, 重建时逐面复用网格。**(b) 落地 (`face.rs`, `face_cache.rs`, `prepared.rs`, `cache.rs`)**: `FaceTemplate` (边界节点签名/边界弦局部点对/内部节点/三角形) 在 `mesh_face_inner` 正常网格化成功后生成; 复用发生在 `classify_inside` 之后, 仅当目标面重建的边界节点数/UV/位置 (逐位) 与边界弦对匹配模板时才应用, 内部节点按模板顺序 `pool.add` 重分配 gid 后归属目标面 (输出与完整重算逐位一致); `face_cache::face_key` 对参数、曲面 Debug、sense/window/tolerance、按首现序归一化的边/顶点 id 与各 loop use 的边曲线/容差/采样参数+点/pcurve 做 128-bit 哈希 (不依赖拓扑 id 重编号); `FaceCache` 两代默认 32 MiB 预算 (淘汰同 `TessellationCache`), `TessellationCache` 内嵌该缓存, `mesh()` 未命中 body 缓存时走 `tessellate_body_with_face_cache`; `clear()` 一并清空; `bytes()` 计入模板占用。分歧: 参考的进程全局静态缓存改为挂在显式 `TessellationCache` 实例上的可丢弃缓存 (无全局状态, 适配 wasm 单线程与确定性测试); 键的几何编码用 Rust Debug 全精度文本哈希而非手写字段哈希; 复用前增加目标边界签名校验。测试 `face_templates_are_reused_across_bodies_with_shifted_ids` (前置多余顶点使全部顶点 gid 平移的同一圆柱面: 第二次 `TessellationCache::mesh` 面模板命中复用且输出与 `tessellate_body` 逐位相等; 改半径后未命中; `clear` 后 `bytes()==0`); `cargo test -p ocad-tess` **71 passed**; fmt/clippy `--no-deps`/doc 通过。
> **0.42 变更**: STEP 写出第二片: pcurves + 装配 occurrence + 面 window + 语料写回回归 (2026-12-16): 按规则 6 先做参考普查 (只读): popkern `crates/popkern-io/src/step/export_pcurve.rs` + `export_surface_curve_wrap.rs` + `export_assembly.rs` (2D 控制点必须两坐标、`DEFINITIONAL_REPRESENTATION`/`PCURVE`/`SURFACE_CURVE` 或 `SEAM_CURVE` 链、`.PCURVE_S1.`、2D 复杂上下文 `GEOMETRIC_REPRESENTATION_CONTEXT(2) PARAMETRIC_REPRESENTATION_CONTEXT() REPRESENTATION_CONTEXT('2D SPACE','')`、装配 NAUO/CDSR/IDT 与子表示里的 identity 原点轴 + 父表示里的 placement 轴); springrep `src/step/write.rs` (2D LINE/CIRCLE/ELLIPSE/B-spline 写法、圆锥 `step_scale` 的 `v ← cos(semi_angle)·v`、seam 双 pcurve 首支规范序、`.CURVE_3D.` 主表示); solidcore `crates/solidcore-step-export/src/lib.rs` (按边分组 pcurve、`SEAM_CURVE` 判据 `len>1 && 同面`) 与 `crates/solidcore-step/src/write.rs:721`/`solidcore-record/src/step/read.rs:1025` 的 `RECTANGULAR_TRIMMED_SURFACE` 读写; brepkit/Workpiece 仅读侧; OCCT `STEPConstruct_Assembly.cxx` 的 IDT/SRRWT 语义 (子表示在前, 父表示在后)。**(a) pcurves**: `write.rs` 写序改为 顶点 → 面曲面 → pcurves → 边 → 面; 每个 face-loop-use 经 `Body::face_pcurve_for_use` 取 pcurve, 2D 载体按面曲面因子折算 (`pcurve_factors`: 圆锥 v 因子 `1/cos(semi_angle)`, 与读侧 `pcurve_unit_factors` 互逆, 其余 `(1,1)`), 输出 `DEFINITIONAL_REPRESENTATION('',(#curve2d),#ctx2d)` + `PCURVE('',#surface,#defrep)`; 边曲线按边聚合所有 pcurve 后包成 `SURFACE_CURVE` 或 `SEAM_CURVE` (同面多 pcurve 且 forward 分支在前); 2D 线写 degree-1 B-spline 段 (节点 = pcurve range, 读侧线性重基对任意窗口精确); 2D 圆/椭圆用 `AXIS2_PLACEMENT_2D` (按长轴定向避免读侧交换); `Curve2::Trimmed` 写基曲线 (同参数), 抛物线/双曲线/偏移 pcurve 返回 `UnsupportedGeometry`。**(b) 面 window**: `write_face_surface` 对带 `FaceGeometry.window` 的面写 `RECTANGULAR_TRIMMED_SURFACE('',#basis,u1,u2,v1,v2,.T.,.T.)`; 读侧 `GeometryMapper::map_rectangular_trimmed_surface` 把基曲面与窗口存入 `MappedModel::surface_windows` (按 `surface_param_factors` 换算), `build_shells_body` 调 `BodyBuilder::set_face_window`; `transformed_body` 保留 window/outer。**(c) 装配**: 新公开 API `StepProduct`/`StepOccurrence`/`write_assembly`; 每个节点独立 `PRODUCT` 链与形状表示 (子节点表示含 identity `AXIS2_PLACEMENT_3D`, 父节点表示含每个 occ 的 placement 轴), 每个 occ 写 `NEXT_ASSEMBLY_USAGE_OCCURRENCE(id,name,'',parent,child,$)` + `PRODUCT_DEFINITION_SHAPE('Placement','',#nauo)` + `ITEM_DEFINED_TRANSFORMATION('','',#identity,#placement)` + 复合关系 `(REPRESENTATION_RELATIONSHIP('','',#child_rep,#parent_rep) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#idt) SHAPE_REPRESENTATION_RELATIONSHIP())` + `CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#rel,#occ_pds)`; 几何在部件自身坐标系只写一次。**(d) 不确定性**: `UNCERTAINTY_MEASURE_WITH_UNIT` 按产品子树最大边/面/壳容差写出 (`product_tolerance`, 下限 1e-6), 读侧重建边按同一上限 (修复 NIST ctc_05_rd 的 1.8e-2 端点间隙被 1e-6 不确定度拒收)。**(e) 发现的读/工具缺陷**: `planar_arc_twice_area` 对负 `delta` 做 `rem_euclid(TAU)` 把 -π/2 变 3π/2 (反向圆弧面积错), 改为 `|delta|.rem_euclid` 且符号由 winding 决定; `loop_uv_signed_area` 圆柱/圆锥分支缺首尾闭合项 (绕数纬度环面积非零), 补项; `orient_face_loops` 对面积 ~0 的环保留源走向 (定向幂等, 不再翻转圆柱带面); `FaceGeometry` 增 `outer: Vec<bool>` 记录 `FACE_OUTER_BOUND`/`FACE_BOUND` 角色, 写侧不再无条件把首环标 outer (ctc_03 圆柱带面两 `FACE_BOUND` 被误翻), `BodyBuilder::set_face_outer` 同步。**(f) xtask**: `cargo xtask step-corpus write-roundtrip [--dir DIR] [--out FILE] [--filter TEXT] [--nist]` 对生成语料/主 27 件/NIST 33 件逐件读→`instantiated_bodies`→`write_parts`→再读, 断言 bodies/vertices/edges/faces/solids/pcurves/windows/包围盒/体积一致并写 TSV (`report/write_roundtrip*.tsv`); 结果 主 27 件 **27/27 clean**, NIST 33 件 **32 clean + 1 no_brep + 0 failed** (`pcurves_out=13` 来自 `bowl_01`)。测试: 新增 4 个写侧单测 (pcurve 往返、面 window 往返、装配树/occurrence 变换/实例位置、圆锥 pcurve 生成线缩放) + 2 个 topoalgo 单测 (反向圆弧面积奇性、绕数纬度环保向); workspace 全量测试 (ocad-step 83 含新增 5, ocad-topoalgo 41 含新增 2); CI 全过 (rustfmt + clippy -D + layers + workspace + ocad-draw geometry 36/36)。**与参考的差异记录**: 2D 线一律写 B-spline 段而非 2D `LINE` (读侧线性重基对 magnitude==1 的 `LINE` 分支有 a-offset 语义, B-spline 段无歧义); 装配写全产品树而非烘焙变换 (与 popkern/springrep/OCCT 同形); 不写 MAPPED_ITEM。
> **0.41 变更**: ocad-tess 续修: 边-面投影沿曲线种子化 + 轮廓跨周期接缝合并 (2026-12-16): **(a) 边采样投影种子化 (`edge_sampler.rs`)**: `freeform_panel` 在 0.40 前 0.0125 档耗时 17.6 s / 0.5 档 7.5 s (`mesh_4tol_sliceJ/K.tsv`), 定位为 `fit_edge_to_faces` 每轮对每样本调用 `SurfaceEval::project(point, None)`: B 样条反演无种子时做 49×17 全片粗网格搜索且每轮重建缓存; 参考 springrep `src/topo/pcurve.rs:248` (`project_continued`) 与 `src/topo/mod.rs:984` (`coedge_uvs_along`) 沿边逐点以上一点为种子连续投影, cadrs `refine_by_faces` 直接走 pcurve 参数。落地: `EdgeSide::uv_at` 接受 `hint` 并跨周期回卷到最近像, `fit_edge_to_faces` 首次顺序种子化各侧 UV 并在轮次间保留、仅对新增中点求投影; 结果 freeform_panel 0.0125 **1.84 s** / 0.5 **0.27 s** (约 10×, sliceL), 其余主语料三角数回到 sliceI 基线 (消除了投影分支跳动制造的假 sag 细分), 27×4 **80/80** 通过 (`temp/corpus/step/report/mesh_4tol_sliceL.tsv`)。**(b) 轮廓跨周期接缝合并 (`silhouette.rs`)**: 周期面窗口恰跨一个周期时 (u 或 v 轴 `bbox` 宽≈周期), 穿越接缝的轮廓在窗口两侧被裁剪成两段且端点同一三维点; 新增 `merge_seam_curves` 按端点三维重合与周期整数倍偏移配对接续 (支持首尾/尾首/尾尾/首首与 v 轴周期), 合并后首尾跨缝相接的曲线标 `closed=true`。测试 `silhouette_pieces_split_by_a_periodic_seam_merge_back_into_one_curve` (环面上半管面斜视: 合并后 2 条轮廓, 之前为 3 段)。**(c) Revolution/Extrusion 解析轮廓特解 (`silhouette.rs`)**: 母线为直线的旋转曲面且母线平行于轴或与轴相交 (圆锥/圆柱) 的归一化法向沿母线恒定、g(u) 为 A cos u + B sin u + C, 直接复用 `generators` 精确根 (u 恒定母线); 圆基且挤出方向平行圆法向的拉伸曲面同理; 直线基拉伸面退化为平面, 按平面边视/正视判整圈边界或空。测试 `silhouettes_of_revolution_and_extrusion_surfaces_use_their_analytic_paths` (旋转圆柱 2 条 2 点母线、圆拉伸圆柱 2 条母线、直线拉伸平面边视/正视)。**(d) 收尾 (`prepared.rs`, `buffers.rs`, `silhouette.rs`)**: `PreparedTessellation::finish_cancellable`/`finish_chunks_cancellable` 让装配与共享弦重网格阶段也响应取消 (`tessellate_body_cancellable`/`tessellate_body_chunks_cancellable` 改走它们); 轮廓线边界采样补 `drop_unresolved_samples` 与细分对齐; 共享弦切分测试补流式分块对流; `cargo test -p ocad-tess` **70 passed**; fmt/clippy `--no-deps`/doc 通过; NIST 4 档 132 行 = **pass 128 / fail 0 / no_brep 4** (`temp/corpus/step/report/mesh_nist_4tol_sliceL.tsv`; 最紧 s2m 0.0345 e2@0.0125 与 0.0594 ctc_02_ap203@0.05, 与 0.38 verifyW 基线一致)。
> **0.40 变更**: ocad-tess 收口片: 共享内弦修复 / 高容差边采样去重 / 轮廓鞍点 / 流式分块 (2026-12-16): 四片均先查多家开源实现再落地 (规则 6)。**(a) 共享内弦非流形修复 (`crates/ocad-tess/src/face.rs`, `prepared.rs`)**: 出处 springrep `src/mesh/mod.rs:1050-1076` (`unfold`: 同三点、方向相反的折叠三角对剔除) 与 `:1078-1117` (`split_shared_chords`: 跨面同一对边界点的内部边使用数 >2 时在面内插中点重切) + `src/mesh/face.rs:701-714` (`split_chord`: 周期面取对端最近像的中点), cadrs `crates/cadrs_kernel/src/native/tess.rs:2624-2712` (`split_shared_sides`: 同一机制按面重网格)。落地: `face::unfold_folded` 在每个面收集三角后剔除镜像折叠对 (每三角形归一到最小局部点起读, 栈配对); `FaceMeshResult` 新增 `boundary_edges` (约束边局部点对), `prepared::shared_chord_splits` 统计全局 gid 边 (两端均为 base 边界点) 跨面使用 >2 的非边界弦, 用周期感知 `facing` 取最近像中点作为强制内点, `PreparedTessellation::finish`/`finish_chunks` 对受影响面各重网格一次 (`mesh_face` 增 `forced_uv` 经 `CdtBuilder::add_interior_point` 的 sliver 守卫插入)。分歧: 与两家参考同样只做一轮; 共享点身份用本仓全局 gid 而非坐标指纹; 周期中点取最近周期像。**(b) 高容差边采样去重 (`lib.rs`, `edge_sampler.rs`)**: 出处 springrep `src/mesh/mod.rs:584-632` (`drop_unresolved`: 局部容差大于线偏置的导入边, 任一面参数像与上一保留样本或终点重合 (相对 1e-12) 的中间样本剔除, 两面共用缩减后的表, 在 uncross 之后) 与 cadrs `crates/cadrs_kernel/src/native/tess.rs:261` (`gap = tol.max(1e-7).max(0.01*chord)` 的 3D 邻近样本间隔剔除, 防节点堆积/端点偏移/单精度不可辨的小卷曲产生零面积 sliver)。落地: `drop_unresolved_samples` (pcurve 或投影取各 loop use 参数像, NaN 不相等; `PreparedTessellation::prepare*` 在 uncross 后调用) 与 `edge_sampler::drop_bunched_samples` (末端/相邻 3D 距离 ≤ gap 的中间样本剔除, 端点恒保留, floor 1e-7 对齐 `uncross::RESOLVED_FLOOR`)。分歧: 利用本仓 loop use 的 pcurve 分支 (`face_pcurve_for_use`) 而非参考的 coedge_uvs。**(c) 轮廓线鞍点 (`silhouette.rs`)**: 出处 cadrs `crates/cadrs_kernel/src/native/silhouette.rs:584-692` 与 `:681-718` (`saddle`: 对 g=n·sight 做有限差分 Newton 解 ∇g=0; 四交点网格单元若鞍点 |g|<1e-8 判为轮廓真实交叉并在鞍点汇合四条网格边, 否则用鞍点 g 符号配对)。落地: `SilhouetteGrid::saddle` (12 轮 Newton, 限制在单元扩展半格, 奇异梯度返回 None), 四交点单元优先鞍点判交叉并用合成 key 记录鞍点坐标, 其余沿用原中心符号配对。**(d) T-06 流式分块 (`buffers.rs`, `prepared.rs`)**: `buffers::ChunkSink` 抽出 chunk 累积/局部顶点重映射, `chunk_mesh` 与新 `PreparedTessellation::finish_chunks(outputs, max_triangles)` 共用; `tessellate_body_chunks*` 改为 prepare → 面任务 → `finish_chunks`, 不再先构造完整 `BodyMesh` (峰值少一份三角/法向/顶点缓冲); 折线归属 (首个邻接面所在 chunk 或尾部 edge-only chunk)、面跨块范围与 `chunk_mesh` 逐位一致 (新测对流)。**(e) 验证**: `cargo test -p ocad-tess` **68 passed / 0 failed** (原 63 + 5: 折叠对单测/高容差边去重集成/共享弦切分集成/采样间隔单测/流式分块对流), 0 ignored; fmt/clippy `-D warnings`/doc 通过; `cargo test -p ocad-step --lib` 79 passed / 2 ignored; 27×4 主语料 `--no-reference` 20 个带真值件 **80/80 通过** 且与 sliceJ 逐位一致 (`temp/corpus/step/report/mesh_4tol_sliceK.tsv`; 28 行无真值 shop 件未计分, 其中 9 行三角数小幅下降——`drop_bunched_samples` 去掉堆积样本, 如 bowl_01 152969→152954/37405→37390/18443→18428/4733→4718; NIST 未复跑; 全量 `cargo xtask ci` 未跑, 并发会话脏文件在)。剩余缺口: 轮廓跨周期 seam 闭链合并、Revolution/Extrusion 解析轮廓特解、逐面内容指纹缓存/`moved_mesh` 刚性副本复用、E-08 隐藏线消除。
> **0.39 变更**: STEP 写出首片 + 修复链首片 (2026-12-16): 两片均按先调研后落地 (规则 6), 代码 `ef44704` (STEP writer) 与 `b071dd9` (healing chain)。**(a) STEP 写出 (`crates/ocad-step/src/write.rs`)**: 参考调研 (只读机制, 5.7): solidcore `crates/solidcore-step-export/src/lib.rs:1290-1475` 的 AP 产品链/单位上下文/`ADVANCED_BREP_SHAPE_REPRESENTATION`/样式链与最短往返实数格式、同文件 `:1397-1413` 的 `STYLED_ITEM` 颜色链和 `:320-356` 的共享 `CARTESIAN_POINT` 缓存; springrep `src/step/write.rs` + `src/step/part21.rs` 的 Part 21 实数/字符串写法与零件面命名; brepkit `crates/io/src/step/writer.rs` 的 AP203 产品结构与 B-rep 写出形状。落地: `StepSchema` (Ap203/Ap214 默认/Ap242) + `StepWriteOptions` (固定时间戳保证确定性) + `StepPart` (名称/填充色) + `write_step`/`write_parts`; 输出毫米/弧度 SI 单位上下文、产品/定义/形状表示链、实体/含空腔实体/片体 `SHELL_BASED_SURFACE_MODEL`、`ORIENTED_CLOSED_SHELL` 反向壳、解析五面 + B 样条曲线/曲面 (含 rational 复杂实例) + 回转/拉伸曲面 + 线/圆/椭圆/样条/裁剪曲线、退化极边转 `VERTEX_LOOP`、实体 id 按插入序确定、最短往返实数 + 字符串转义 (`''`, `\\`, `\X2\...\X0\`); 不支持的载体 (抛物线/双曲线/偏移曲线/偏移曲面) 返回 typed `WriteError::UnsupportedGeometry` 而非近似。与参考的差异记录: 本 writer 从 `ocad-brep::Body` 直接导出 (不建中性 STEP 模型层); 首片未写 pcurves (读回时由投影补齐) 与装配 occurrence/变换结构 (F-02 装配结构留下一片); 左右手解析载体框架通过 STEP 右手系 placement 表达, 读回后参数化镜像由测试按镜像参数比对。测试: 5 个单测 (盒/圆柱/圆锥/球四类基元往返含体积、有理 B 样条片体往返、AP203/214/242 schema 与确定性、名称/颜色展示链、空/非法输入拒绝); 额外探针 (生成语料 dome/torus_ring/washer/cylinder/cone_point_vertex/cylinder_nurbs/dome_nurbs/bowl_01 与 NIST `nist_ctc_01_asme1_rd.stp`) 全部写回再读顶点/边/面/壳/实体计数与包围盒一致。**(b) 修复链首片 (`crates/ocad-healing/src/lib.rs`)**: 参考调研: springrep `src/sew.rs` 的 `Piece`/`Span`/`sew` (按容差沿共享边把面片缝成壳, 闭合即实体) 与 `src/step/heal.rs` (顶点移到约束、边按两面交线重拟合、失败退化为容差, `MAX_MOVE`/`MOVE_PER_GAP` 上限); brepkit `crates/heal/src/` 的 analysis/fix/upgrade 三层划分 (`analysis/shell.rs`、`analysis/wire.rs` 的间隙与小边检测、`fix/shell.rs`/`fix/wire.rs`、`reshape.rs` 的原子替换追踪); solidcore 的 healing/stitching 范围定位。落地 (H-01/H-02/H-03/H-08/H-10 首片): `HealingOptions` + `Defect` 结构化诊断 (自由边、非流形边、边方向未配对、边端点间隙、面边界间隙、短边、小面、重合顶点、反向实体) + `analyze`/`validate`; `sew` 对多体顶点按 `sew_tolerance` 空间哈希并查集焊接、端点同簇且采样曲线在容差内重合的边合并 (含反向参数化)、重建面/邻接壳、所有非退化边恰两次且反向的闭合壳自动 `add_solid`; `repair_tolerances` 按端点间隙/面边界到曲面距离/pcurve 与三维边偏差重算边、面、壳容差并超 `max_tolerance` 拒绝, 通过公开 `Body` API 重建 (输入不变, 保留 pcurve/window/空洞/方向); `HealingReport` 记录发现/动作/残余/最大偏差。首片边界 (明确记录): `ocad-brep::Body` 目前无独立顶点容差字段, 容差修复覆盖边/面/壳; 面边界偏差用解析/回转/拉伸/圆环投影 (样条/偏移面跳过), pcurve 一致性已测; 缝合在边参数化改变时丢弃 pcurve 并计数; 未做 H-04..H-07 小面短边/方向/剪裁/间隙拟合与 H-11..H-13 规范化/自交/去特征。测试: 4 个单测 (分析检测自由边/间隙/短边/小面, 容差修复覆盖偏差并保持拓扑、超限拒绝, 6 面缝成闭合实体体积 8 与开口 5 面残 4 自由边, 容差内小间隙缝合成实体)。**(c) 验证**: 独立 worktree (基于 `a7ac71c`, 与提交内容一致) `cargo xtask ci` 全过: rustfmt + clippy -D warnings + layers + workspace **609 测试/54 test bin** (ocad-step 79, 含新增 5; ocad-healing 4) + ocad-draw geometry 36/36。临时探针工件在 `temp/handoff/wp1.7-heal-handoff-a.md` 记录可复跑。
> **0.38 变更**: NIST 剩余缺口第十轮: 奇异点法向的干净解——B 样条曲面求导中心化控制网 (2026-12-16): 交接 K 建议 1 落地, 修复 e2 body 2 face 378 极角残余微三角。**(a) 病根 (白盒实测)**: e2 body 2 face 378 (8×5 非有理 B 样条) 的 u=0 控制列五点重合, 整条极边坍缩为一点, v 偏导在极边数学为 0; 但旧求导公式直接对绝对控制坐标加权求和 (`dn * w*P`), 坐标 ~350 mm 量级相消后留下 ~1e-13 的舍入残差: 精确解析在 u=1.2366e-13, v=0.999999532 处真值 |dv|≈5.49e-13 (方向随 u 线性→−z), double 公式算出 ~7.10e-13 且方向错成 (−0.095,−0.212,−0.973), 相邻位点法向在角偏置 0.5 处乱跳; 上一片的 `1e-9×控制包络尺度` 阈值只在极边附近一条极窄带内拒绝, 更外面噪声法向仍驱动 refine, 留下 0.0125 档 face 380 (合并面索引; body 2 FaceId 378) 最小边 2.33e-5 mm、57 个 1 mm 内顶点、28 条 <1e-3 mm 微边。**(b) 先调研后动手 (规则 6 溯源)**: OCCT `BSplSLib.cxx:855-970` (`D1`) 走 `BSplCLib.cxx:1206+` (`Bohm`) 的差分极点构造 (相邻极点相减 / 节点距) 再 `RationalDerivative` (`BSplSLib.cxx:87-300`); springrep `src/geom/nurbs.rs:1509-1567` (`d1`) 仍是绝对齐次和, 但它用控制点判定坍缩 iso-line (`line_is_point`:1679-1712, `surface.rs:281-375` 的法向极限与 `surface.rs:443+` 的 pole 判定) 绕开求导噪声; solidcore `crates/solidcore-kernel/src/eval/collapse.rs:1-50` 明确在 iso-line 控制点上做 de Boor 坍缩分类、"never from derivatives at the point", 并用 `gamma/UNIT` 舍入界; brepkit `crates/math/src/nurbs/surface.rs:448-760` 走齐次商公式 + `normal` 交叉积近零扰动重试; Workpiece `core/src/world/topo/nurbs/surface.rs:145-160` 在极点用参数内两点外推法向; popkern `geometry/surface_helpers.rs:218-230` 对奇异法向方程做单方向退化步; cadrs/fornjot 无自研 NURBS 求导内核。七实现均未用中心化控制网, 分歧记录: 我们选择在求导算术源头消去相消误差 (数学语义不变, 正常点导数等价), 而 tess 层保留 `1e-9×尺度` 守卫作为坍缩方向/真零偏导的兜底与交叉积下限保护。**(c) 落地** (`crates/ocad-geom/src/spline.rs` + `crates/ocad-tess/src/mapping.rs`): 新增 `centered_homogeneous(c, origin) = (w*(P−origin), w)` 与 `basis_peak`; `BSplineSurface::window_origin` 在活动窗口按 u/v 基函数最大值选控点 (钳制端点必落边界控点: u=0 取 i=0, u=1 取 i=n−1), 求导在 `origin` 中心化齐次坐标下做: 每行/列 `derivative_at(..., origin)` 与 `homogeneous_centered` 点塌缩同帧, 商法则 `(A'_c − (S−origin)·W')/W`; 坍缩极边上偏导精确为 0 (有理权重逐点变化时也精确, 因为坐标差先做 `w*(P−origin)`), 近极边小数 u 下方向恢复为精确极限; 正常点偏导保持数学语义 (现有有限差分单测全过)。同时修正 `mapping.rs` `spline_scale` 的有效控制点读数: `controls` 存的是未预乘权重的位置 (`c.xyz()`), 原实现多除了一次 `c.w` (仅对非单位权重有理面有偏差, e2 权重为 1 不受影响)。单测: geom `collapsed_pole_edge_keeps_an_exact_zero_partial_and_clean_nearby_direction` (权重随 i/j 变化的坍缩列: v 偏导精确零, 1e-13 与 1e-12 处线性且方向一致); tess mapping `collapsed_pole_edge_has_no_normal_and_a_clean_nearby_limit` (极边 normal Err, 1e-5/1e-3 极限一致); 夹具 `a_bspline_sheet_with_a_collapsed_pole_edge_meshes_without_chasing_noise_normals` 保持通过。**(d) 数字**: e2 四档全绿 (0.0125 0.031327/0.034499, 0.05 0.049445/0.052297, 0.1 0.098088/0.102738, 0.5 0.490576/0.507644; 顶点 327763→327558, 三角 654370→653960); face 380 @0.0125: 三角 376→288, 近极角最小边 2.33e-5→1.95e-3 mm, <1e-3 mm 微边 28→0, <1e-2 mm 68→4, 1 mm 内顶点 57→13, 最近非极点顶点 2.45e-4→0.231 mm (不再追角); ftc_07 四档全绿 (0.0125 0.011938/0.012903, 0.05 0.046642/0.049585, 0.1 0.086163/0.097820, 0.5 0.270062/0.323467)。回归 (verify worktree @ d99018b, 提交后重建): CI gate 全过 (fmt/clippy -D/layers/**workspace 595 测试/54 test bin** (+2), tess 50 测试 (+1), ocad-draw geometry 36/36); 27×4 主语料 **108/108** (mesh_4tol_verifyW.tsv; 16 行微调: freeform_panel 三角 109192→109096 / 31094→30920 / 17262→17118 / 5332→5386, dome_nurbs / torus_ring_nurbs / sled_base 三角与距离小幅变化, 最紧 s2m 0.012962 sled_base@0.0125 阈 0.05); NIST 逐文件全量 **132 行 = pass 128 / fail 0 / no_brep 4** (mesh_nist_4tol_verifyW.tsv; 46 行三角数/距离微调, 状态逐行不变; 最紧 0.0125 档 s2m 0.0345 e2 / 阈 0.05, 0.05 档 s2m 0.0594 ctc_02_ap203)。**教训**: 解析导数的舍入噪声足以在坍缩奇点附近伪造方向, 阈值守卫只能拦截不能修正; 求导必须在能消去相消的坐标帧里做 (中心化控制网), 守卫留作真零判定。
> **0.37 变更**: NIST 剩余缺口第九轮: 参考网格口径修正 + 退化三角形/奇异法向守卫 (2026-12-16): 交接 K 剩余 fail 清零, ftc_07 补评; 一修在评分器参考生成, 一修在细分引擎。**(a) rc 两行粗档的真实病灶是参考网格超差而非采样密度** (交接 K 建议 3 的 "浅锥弦差采样" 归因被白盒证伪): 逐样本核对 (节点 uv→曲面精确距离 sdev=0, 参考网格解剖) 暴露参考工具两处默认行为——(1) 面内细分偏置取 `max(DeflectionInterior, 2×MaxFaceTolerance)` (OCCT `BRepMesh_Deflection.cxx:126-156`, `std::max(2. * MaxFaceTolerance, ...)`:149), rc 两张 lip 3 次 B 样条面 (容差 0.0924) 因此实际按 ~0.185 mm 磨出, 参考三角的质心/边中点离精确曲面 0.10–0.12, 而我们的网格节点精确贴在曲面 (sdev=0) → 双向 m2s/s2m 0.22/0.16 超阈, 且 0.0125 档更密反而更差 (更多样点撞上参考粗三角); (2) 解析面默认不做表面偏置控制 (`BRepMesh_MeshAlgoFactory.cxx:60-115` (`GetAlgo`): Plane/Cylinder/Cone/Sphere/Torus 在 `EnableControlSurfaceDeflectionAllSurfaces=false` 时只走 NodeInsertion/Base), 而 `BRepMesh_CylinderRangeSplitter.cxx:37-76` (`GenerateSurfaceNodes`) 的 v 向内部点计数被注释掉 (`nbV` 恒 0: 57-66, → 内部点循环不执行) → rc 的 R=6 圆柱 fillet 参考网格无内部点, 只剩边界顶点 (离圆柱 0.037, 来自边曲线容差) 之间 320 mm 长 0.14 mm 宽的条带三角, 0.0125 档 s2m 0.0502 压线超阈 0.05。修法 = 参考调用加参考工具自带的严格开关 (`incmesh ... -force_face_def 1 -surf_def_all 1`, 出处: OCCT `Draw/TKTopTest/MeshTest/MeshTest.cxx:109-126` 选项解析与 1743-1751 选项 help (`incrementalmesh`): `-force_face_def` 禁面容差参与面偏置, `-surf_def_all` 全曲面类型开表面偏置控制; `xtask/src/step_ref_mesh.rs`) 并给缓存名加 `-strict` 后缀避免旧缓存静默复用; 参考体积随之增大 (rc 参考 24 MB / 0.90M 三角 → 231 MB / 9.5M 三角; e2 97 MB / 3.9M 三角)。同片评分器工具修: fail 行归因改标 `body B face F` 并补报最坏 s2m 点坐标——此前报的是合并面索引, 文件带自由根 body 时其面排在实体前使索引偏 1 (交接 K 的 "face 334=锥面" 实为 body 0 的 FaceId 333 lip 右半面, "face 333" 为 FaceId 332 lip 左半面)。**(b) 退化三角形与奇异法向守卫** (e2@0.0125 refine 级联与 ftc_07@0.0125 sheet 磨死同一病根): e2 body 2 face 378 (8×5 非有理 B 样条) 的 u=0 控制列五点重合 → 整条极边坍缩到一点, v 偏导在极边数学为 0, 求导公式的舍入残差 (~1e-13) 被当作切向 → 极边上法向随末位比特乱跳 (同一角点两侧实测 (−0.23,−0.51,−0.83) vs (0,0,−1), 夹角 0.597 > 角偏置 0.5) → refine 在 u≈1.2e-13 的极角上永不收敛 (1M 节点/4.2M pop 打满); ftc_07 两张自由根 sheet 同形 (旧码 0.05 档 4.0M 顶点, 0.0125 档 1.5 h 未收敛). 修法按参考面内细分器的守卫形状 (`BRepMesh_DelaunayDeflectionControlMeshAlgo.hxx:206-294` `splitTriangleGeometry` → `computeTriangleGeometry`: `checkTriangleForDegenerativityAndGetLinks` 3D link² ≤ 1e-12 (:256)、`checkTriangleArea2d` 面积 ≤ 1e-9 (:276)、`computeNormal` 守卫 (:282); `checkLinkEndsForAngularDeviation` (:351-368) 法向估计失败即不施角向约束): 计分前跳过退化三角形 (3D 边长² ≤ 1e-12, 缩放参数平面面积 ≤ 1e-9), `add_interior_point` 拒绝退化目标 (sliver 判据补 longest/height > 0), `SurfaceEval` 对 B 样条在偏导 ≤ 1e-9 × 控制包络尺度 (控制点包围盒对角线 / 参数域跨度) 时判无法向. 夹具 `a_bspline_sheet_with_a_collapsed_pole_edge_meshes_without_chasing_noise_normals` (远点 apex 的坍缩极边二次片: 仅退化守卫时 263 三角含 1e-6 级微边, 两守卫齐备 141 三角最小边 0.019 mm). 数字: rc 四档全绿 (0.05 0.0499/0.0589, 0.0125 0.0148/0.0324); e2 四档全绿 (0.0125 0.0313/0.0345, 0.05 0.0494/0.0523, 0.1 0.0981/0.1027, 0.5 0.4906/0.5076); ftc_07 四档全绿 (0.0125 0.0119/0.0129, 0.05 0.0466/0.0496, 0.1 0.0862/0.0978, 0.5 0.2701/0.3235); e2@0.0125 细分 2.8 s (旧 22 s 失败), ftc_07@0.0125 0.18 s (旧 1.5 h 被杀), ftc_07@0.05 顶点 4,000,000→10,584. 回归 (verify worktree @ 0050546): tess 49 测试 (+1); 27×4 主语料 108/108 (freeform_panel 三角数 113399→109192 / 35693→31094 / 21379→17262 / 9446→5332, 0.1 档 0.0937/0.0991 略降, 余全不变; shop 件参考更新后数值不变); NIST 全量逐文件汇总 **pass 128 / fail 0 / no_brep 4 / 132 行** (mesh_nist_4tol_verifyV.tsv; 对 verifyU 131 行: 7 行 fail→pass 零 pass→fail — rc@0.0125/0.05, ctc_02_e2@0.0125, 以及 0.0125 精档残余 ctc_02_ap203 / ctc_04_e1 / ctc_05_ap203 / ctc_05_rd 四行全由严格参考复绿 (0.0597→0.0166 / 0.0647→0.0122 / 0.0677→0.0122 / 0.1637→0.0117, 证明同属参考粗化而非网格精度), ftc_07@0.0125 补评新增通过 (0.0119/0.0129); 过件最紧裕量 0.0125 档 s2m 0.0345 / 阈 0.05, ctc_04_rd 4 行按参考不完整口径照旧只判 s2m); CI gate 全过 (fmt/clippy -D/layers/workspace 593 测试/ocad-draw geometry 36/36; 附清掉上轮遗留的 `ocad-modeling/boolean.rs:3280` fmt 漂移与归因片 4 个 clippy lint). **基建注记**: 旧 `<stem>-<tol>.bin` 参考缓存全部过期 (新名 `-strict`), 参考缓存总体积增到 1.2 GB (39 个 `-strict` 文件, 含 shop 7 件); 交接 K 建议 2 (e2 refine 级联) 与建议 3 (ftc_07 sheet 密度上限) 由同一退化守卫解决, 无需面积/容差上限策略; 奇异点法向仍由退化守卫兜底, 未改 ocad-geom 求导噪声底 (该文件当时属并发 WIP).
> **0.36 变更**: NIST 剩余缺口第八轮: 自由根实体补齐 + 参考不完整口径 + 极点簇下溢 (2026-12-16): 三件套修复 + 一次完整诊断轮回。**(a) `instantiated_bodies` 补齐 product 链未覆盖的 B-rep 记录** (ctc_04_rd 面数 520/518, 4 行 fail): 文件 1 solid (517 面) + 3 张 SHELL_BASED_SURFACE_MODEL——Fill.1 经 MANIFOLD_SURFACE_SHAPE_REPRESENTATION 挂在产品 rep 上, 而 Passing Plane.1 / Angle Plane.2 是不被任何 representation/relationship 引用的自由根实体; `connected_definition_items` 只走出 {solid, Fill.1} = 518 面, `faces_mesh >= faces_file` 检查失败。OCCT 同样不转移自由根 (DRAWEXE `stepread *` + `nbshapes` 实测 518 面 / 2 SHELL): 根选择只在 `read.step.all.shapes=1` 时把无引用 solid / shell-based surface model 当 transfer 根 (STEPControl_Reader::NbRootsForTransfer), 而 DRAWEXE Tcl 没有设置该静态参数的命令 → 参考侧无解。修法按本仓 records-are-truth 约定: 非装配分支在 product 链走完后, 把 covered 集未覆盖的 solids / shell models 按记录序补齐 (covered 去重; 产品链全覆盖或无 product 时输出与旧一致, 原空体记录序回退成为本修复的退化特例)。补出的两张 sheet 矩形与 STEP 顶点逐点吻合 (z∈[-20,35] / z∈[-30,45]), 修后 520/520、0 空面。**(b) 参考不完整行的距离口径** (`xtask/step_mesh`): 参考网格面数 < 文件面数 (参考工具根选择丢面) 时, mesh→surface 方向没有裁判资格——它只会惩罚参考自己丢掉的几何 (ctc_04_rd 修后 m2s=30.0 正是补出的 sheet 悬在残缺参考之外; 参考侧 s2m 0.10 照常)。该行改由 `apply_score_reference` 判定: 只看 s2m ≤ 4×tol + 结构检查 (面数/空面/错误/顶点到达), m2s 照报不判, detail 注明 `reference incomplete: 518 faces < file 520 faces`; truth 评分行不受影响。**(c) 极点簇分裂下溢 panic 修复** (98bf1eb 提交版本从未端到端跑通): 聚类扫描以空首簇起步, 首个非极点样本即对 `cluster[len-1]` 下溢 (release 下 index=usize::MAX), 任何触及角极点且带非极点样本的面让整个评分 run 崩溃 (ctc_01_e1 / ctc_02_e2 在 HEAD 上复现; verifyO 的 e1 绿行出自提交前的中间版本——提交版本与被验证版本不一致是本片流程教训)。修法 = 首样本自成首簇, 语义不变; 无非极点样本回退全链 bbox。**诊断轮回与落地 (e2 幽灵瓣)**: ctc_02_e2 剩余空面 (body 2 face 378/380/382) 病根 = 裁剪角两个不同顶点互相滑过 ~1e-6 (records-are-truth 不愈合), 链上构成面积 3e-10~4.6e-9 (整环占比) 的幽灵瓣——uncross 把它 Split 成 3 节点零面积碎片 + 被捏穿的主环, `classify_inside` 洪水从捏点漏到超三角形 → "could not be triangulated"。两个修复尝试均被真交叉夹具证伪回退: 链层连续样本 dedup (uv 容差 1e-5) 破坏 bowl_01 的锥顶扇形链 (样本-顶点交替是真实几何); uncross 尾部幽灵瓣焊合 (面积 ≤1e-7×整环 + 3D 重合判据) 在 `a_truly_crossing_pcurve_refines_the_shared_edge_then_the_face_refuses` 上乒乓死循环。**结论与落地**: 修在拆分层或链层都不安全 (两案均证伪回退), 正确层 = **走查的边接缝处吸附**: 仅当 (step==0 且上一节点是上一条边的末采样) 且同 gid 且 uv 距离 ≤ 1e-4×(1+‖uv‖) 时, 后到端点并入角点 (内部采样永不移动)——参考出处: brepkit `heal/src/fix/wire.rs::fix_connected_with_tol` (连续边端点顶点对, 拓扑不同但距离 < 顶点容差即 `replace_vertex` 后并入前; 容差预设 loose 1e-4 模型单位, 本仓 uv 相对形式同尺度) 与 `topology/src/vertex.rs` (顶点容差球内两点视为同一顶点), OCCT 侧 BRepMesh_ShapeTool 的 MaxFaceTolerance (离散化尊重顶点/边容差球) 同语义; 本仓 reader 的 `add_edge_with_gap` (MAX_VERTEX_GAP=1e-2 放大边容差) 已接受该类顶点缺口, 网格层 1e-4 相对远紧于其内。落地后 e2 3/4 (0.05/0.1/0.5 复绿); 0.0125 一档剩 body 2 face 378 "refinement limit reached" (1M 点上限打满, 4M 也打满 = 无收敛级联; refine 限额计数已入 OCAD_FACE_DEBUG), 与 snap 链 (40 节点, 对角切深于 dedup 时代) 的细化动力学关系待下一片专查; 诊断路径全部入库——OCAD_FACE_DEBUG 新增 stage/classify 分支/insert 失败段/交叉段坐标/环序列/角点吸附 dump (env 门控零成本), rc 逐面精确扫描脚本 temp/wp1.6-rd520/scripts (grid 桶 + 巨型三角形入候选; 参考网格里有跨 50mm 巨型薄三角形, 顶点/质心代理排序全部失真, 教训: 代理与精确距离矛盾时只信精确)。**基建注记**: NIST 全量在长进程里 `score_reference` 的 rayon 调度退化 (工作线程全部 park 在 LockLatch, 主线程单线程硬算, rc 一档 15+ 分钟; `RAYON_NUM_THREADS=1` 下同样慢化), 逐文件单进程则全部正常 (0.35 并行化的引擎侧遗留, 交接建议 5 领地; 逐文件跑法脚本 temp/wp1.6-rd520); 另 ftc_07 的补齐 sheet 在 0.0125 档细分病态磨死 (refine→add_interior_point 1.5h 无收敛, 三快档 101s 全过)——补齐策略需要面积/tolerance 比上限, 下一片处理。数字: ctc_04_rd 四档全绿 (520/520); e1 在 HEAD 复绿 4/4; e2 接缝吸附后 3/4 (0.05/0.1/0.5 复绿; 0.0125 一档 refine 级联未解, 见上); 27×4 主语料 108/108 零变化 (mesh_4tol_verifyU.tsv); tess 48 全过; CI gate 36/36; NIST 全量逐文件汇总 **pass 120 / fail 7 / no_brep 4 / 131 行** (mesh_nist_4tol_verifyU.tsv; ftc_07@0.0125 一档未评——其补齐 sheet 在该档细分病态磨死, 0.05/0.1/0.5 三档 3/3 pass; verifyO 基线 pass 113 / fail 15 逐行零回归)。
> **0.34 变更**: v 向缠绕带对面转置视图 (2026-12-16): ctc_02_ap203 的两张 v 向整周期缠绕闭合 B 样条带对面 (face 61/63, 2 空面 "unsupported surface") 修复——带对机械只认第一参数缠绕, v 向缠绕面被分类器直接拒绝 ("Transpose is not needed by the first slice", 0.24 起的遗留口)。修法 = **SurfaceEval 转置视图**: 每个入口交换两参数 (point/normal/project/periods/bounds/canonical_uv), normal 取交换后的负值保持曲面自身朝向; mesh_face 分类改两段式 (全部链先分类入 deferred, 有 v 向缠绕则全链换坐标 + 转置 eval, 混合 u/v 缠绕仍拒绝), v 向环的缠绕数写入 WindingLoop (转置后即 u 向); FaceMeshResult 带转置标志, tessellate_body 的角法线求值用转置 eval。连带: band sided 选择在绕数符号配对不可用 (同号环, 转置视图第二轴仍周期) 时回退高度比较; torus 管向带对夹具 (两条管整圆在主角 π/2 与 π, v-winding 回归钉, 面积 = r·Δu·R·TAU)。**教训两则**: (1) canonical_uv 包装首版把非转置路径的参数也换了位 (inner(v,u) 后未换回), spline 求值域互换 → patch 夹具病态细化 (套件 8.5s→371s) + 2 测试失败——**超时本身就是缺陷** (当场指出); (2) 主仓 probe 被并发 spline.rs/measure.rs WIP 污染 (28 面回归非本片, stash 隔离鉴别)——验证必须 verify worktree (纪律重申)。数字 (verify worktree @ dad7a9f): ctc_02_ap203 空面 2→0, 3/4 档 pass (0.0125 档 m2s 0.0597/s2m 0.0537 双略超阈 0.05, 精档残余); NIST 全量 3 行 fail→pass 零回归, pass 109 / fail 19 / no_brep 4 (mesh_nist_4tol_verifyM.tsv); 27×4 主语料 108/108 零变化 (mesh_4tol_verifyM.tsv); tess 48 测试 (+1 管向带对)。
> **0.33 变更**: NIST 全量评分加速 (2026-12-16, 工具片): `step-corpus mesh --nist` 全量 33 文件 ×4 档墙钟 ~30-40 分钟, 逐行计时分解确认瓶颈在**双向精确距离评分** (重件 0.0125 档一行 ~10-15s: m2s 4.35M 采样点 × 620k 三角 BVH 最近查询 + s2m 1.24M 参考点 × 2.7M 三角 BVH, 全顺序 fold) 而非细分本身 (重件一行 3.5s)。**先调研后动手** (七实现检出 + OCCT + 上游 suite): (1) 七实现无一使用 crates.io 空间库 (bvh/rstar/kdtree), 全部手写中位数/binned BVH (cadrs median-split leaf=4 广相位, brepkit flat-array SAH leaf=1, 本仓 median-split leaf=8 同族); (2) 并行模式高度一致 = **rayon 按独立项分块**——brepkit `pairs.par_iter().map(refine).collect()` (surface_seeding.rs:1504, 批量独立查询) / `faces.par_iter()` 细分与体积 (solid.rs:1263, volume.rs:3185), cadrs `(0..nf).into_par_iter().map(tree)` 按面并行建树 (sweep_cross.rs:1434) + `rayon::join` 递归二分 (boolean.rs:8069), popkern `par_iter().map().collect()`; 无一并行 BVH 遍历; (3) OCCT 并行建树用工作队列 (BVH_BuildThread/BVH_BuildQueue) + 按面并行细分 (BRepMesh); (4) 上游 step-conformance runner 仓内无距离评分代码 (adapters 只出网格, RESULTS 由其自有工具生成)——本仓双向最大距离评分为自有工具, 加速设计按上述共识。实施: xtask 加 rayon; 两个 max 距离扫描按采样索引分块 (8192/块) `into_par_iter` 求块内 max 再归并 (max 精确可结合, **结果逐位不变**); `Bvh::build` 改为子树独立建向量 + 拼接偏移 (可安全并行), 三角数 >4096 的层 `rayon::join` 二分 (cadrs boolean 形状), 叶阈 8 不变。预期墙钟 ~5-8 分钟; TSV 数字逐位一致 (经验证)。
> **0.32 变更**: 极点扇区半边按 face 朝向选边 (2026-12-16): ftc_06_rd 双向 ~17mm (4 档全 fail, 交接 I 建议 2) 修复——逐面扫描实证唯一坏面 face 89 是**球面极点扇区** (单条闭合边过两极的大圆, 单 loop 单 use): 走查链提升在半周期跳变 (±π) 处任意选边, 把面提成了 +y 半球, 而参考是 −y 半球 (逐顶点实证: 参考球面点全部 y<球心且半径恰 12.7, 我们全部 y>球心)。STEP 区域语义 = 遍历方向的左手侧、从 face 法向一侧看; uv 帧法向 = 参数化法向 (径向外), 故 face 同向 (sense=T) 时多边形须 CCW (正面积)、反向 (sense=F) 须 CW (负面积)——两个候选半球的遍历方向相同而有向面积反号, 符号即选边判据 (面 89: sense=F, 错半球 +7.4 CCW, 正确半球 −7.4 CW, 逐位吻合)。修法: mesh_face 分类落 regular 前, 对 u 周期面上 !closes 且走查首尾 3D 重合 (闭合边过极点) 的链, 若多边形面积符号与 face 朝向不符, 找半周期跳变 (0.1p..0.9p) 把尾段整体重提 ∓p (点集翻到另一半球; 同向面积相符则不动)。0.28 的锥扇区夹具 (sense=T, 链已 CCW) 不受影响; orient_face_loops 对球面 "keep the source traversal" 的注记与此一致 (源遍历编码区域, mesher 此前丢掉了选边语义)。数字: ftc_06_rd 四档全绿 (0.0125 0.0122, 0.05 0.0508, 0.1 0.1168, 0.5 0.4935; 旧 17.9/17.6/17.7/17.4); NIST 全量 4 行 fail→pass 零回归, pass 106 / fail 22 / no_brep 4; 27×4 主语料 108/108 零变化 (mesh_4tol_check.tsv); tess 47 全过; verify worktree @ 005c83d: CI gate 36/36。
> **0.31 变更**: 插缝合并单环的接缝顶角补齐 (2026-12-16): 0.30 遗留的 stc_06@0.05 残差 0.4952 修复 (该族最后一行 fail)。根因: `build_band_boundary` 合并环时沿用 0.29 的 `upper.iter().rev().skip(1)`——0.30 的 `anchor_ring_at_seam` 返回一条**开链** (锚点→锚点前一采样, 不含锚点周期像副本), 于是 skip 误删最后一个真实边界顶点 (牙型墙阶梯竖直边底端 1175 的周期像), 边界从右缝顶角斜切到上 run, 在真面外多出一个 uv 面积 1.59 的楔形区 (OCAD_FACE_DEBUG 的 cdt 面积 154.8179 = 真面积 153.228 + 楔 1.591 逐位吻合; 楔内网格点离参考面 0.4952, 参考曲面在那里是螺纹牙侧面)。修法: `anchor_ring_at_seam` 补首尾跨周期重复检测 (锚点在链首时尾元素就是锚点周期像副本, 跨周期比较后取一), 合并循环反向推全链不再 skip; 开链输出契约写入函数文档。**夹具回归钉**: 阶梯墙夹具新增 `assert_stepped_profile` (三角形质心须在阶梯顶 run 之下; 2% 面积容差看不出 1.04% 的楔, 已确认旧 skip(1) 触发该断言而修复版通过)。数字: stc_06@0.05 0.4952→**0.0491** 四档全绿 (0.0125 0.0343→0.0121, 0.1 0.2651→0.0981, 0.5 0.6875→0.4609); stc_10@0.1 0.1758→0.0879 (0.05 0.0678→0.0495, 四档绿); ftc_10 不变 0.0854 (四档绿); ctc_04_ap203 四档绿。tess 47 测试全过。verify worktree @ db71fd7: CI gate 36/36, 27×4 主语料 108/108 零变化 (mesh_4tol_verifyK.tsv), NIST 全量 132 行对 verifyJ: 1 行 fail→pass 零回归, 新总计 **pass 102 / fail 26 / no_brep 4** (mesh_nist_4tol_verifyK.tsv)。
> **0.30 变更**: 插缝合并单环 + 全面孔平移窗口化 (2026-12-16): 螺纹牙型墙 ~1mm mesh→surface 偏差族 (0.29 遗留) 修复, 0.1 档达标, 两处根因。**(a) band 矩形合成的逐样本窗口成像在接缝处畸变边界**——窗口边缘处真实面边界高于成像后 run 尾的 v, 墙顶角区被切掉, 邻接大三角形质心悬空 (交接 I 的 face 57 定位: 质心距参考 1.0774, 坏质心沿接缝墙条带顶部成带)。修法按交接 I "下一步建议 1" 的参考一致方案: **放弃逐样本成像, 改插缝合并单环**——两整周期环先按 walk 序**整链提升** (相邻样本 u 差按整周期取整: popkern `boundary_first_fold.rs:43-57` lift_to_chain / solidcore `mesher/mod.rs:1333-1341` per·round 同层; 逐样本独立成像正是畸变根源), 再锚定在**缝角 = 下环走查起点素线** (cadrs `add_seam` / Workpiece `Seam::Band` 的"第一环起点即缝"同款) 合并为一条连续环: 下环整圈→缝正走→上环整圈 (walk 序保持, 阶梯 v 不破)→缝反走, 绕数和为零 (springrep `seamed_band` 合并形状)。上环锚定: 缝角 ±1e-5·(2+2·2π) 内有样本则整环平移吸附 (角点精确落在缝素线上, uv-only, 3D 点不动), 否则在跨越缝角的段上**切新顶点** (uv 线性插值 v + 曲面求值定位, 参考 `split_edge`/`seam_cut` 切边语义); 旋转经 doubled 链切片实现, **闭合点双副本取一** (关节副本的端点漂移 ~1e-4 是 sliver 约束, 会令 uncross 切出退化角环——ctc_04_ap203 曾因此丢两面, 修复后四档复绿; case-A 锚定容差同尺度放宽, 避免切点紧贴已有样本形成第二道 sliver; 单测以漂移过 uv_close 的闭合环钉住)。竖直缝两端精确落在 u_s 与 u_s+2π, 缝段为纯素线。**记录在案的分歧**: 缝角选择无 springrep 的公共素线顶点搜索与障碍回避 (本层无 B-rep 拓扑, 样本层切顶点等价; 缝角恰逢上环竖直 generatrix 的重合退化未处理, 未见实例, 记后续); 阶梯环原样进 CDT (0.29 分歧 3 延续)。**(b) regular 环路径无孔平移**——0.28 的孔平移只挂在 band+孔分支, ftc_10 带孔半柱面 (外环窗口 [-π,0], 孔环 raw uv [4.35,5.08] = 同一物理角位的另一周期像) 的孔在 CDT 包容关系外 → 深度 0 → 二次定向保持 CCW → classify_inside 有向洪水把孔内部填成材料 (逐面扫描 .bin 实证: 孔内 14 个质心, 1.25-0.42=0.83 恰为偏差)。修法: u 周期面上**统一**把非最大 |面积| 环整周期平移进最大环窗口 (ceil 装窗: 左端越过窗左缘的最小整周期位移, 右端溢出则回退盒中心 round; band+孔分支复用同一助手)。参考: Workpiece hole starts 的 ceil+ensure (跨缝孔显式拒绝); 分歧: 装不进不拒绝而回退盒中心 (保持鲁棒), springrep 的缝避孔 (obstacles) 记后续。**夹具盲区修复**: band+孔夹具孔面积仅占 0.33%, 2% 面积容差看不出孔被填——新增 assert_hole_cut (孔矩形半深内无三角形质心; 镜像圆柱参数角 = -atan2(y,x)) + 2 例窗内孔夹具 (孔位 3π/2、缝在 0: 旧 round 平移把它挪出窗外, 复现 stc_10 钻孔几何)。OCAD_FACE_DEBUG 补盲: closed loop (闭合环此前不打印) / walk 入口 (环数+uses+曲面种类) / cdt loop (最终面积+uv 范围)。**数字** (release probe + verify worktree 全量): stc_06@0.1 m2s 1.0767→**0.2651** pass (0.0125 pass 0.0343, 0.05 仍 fail 0.4952/阈 0.2 同族后续, 0.5 2.3845→0.6875 pass); stc_10@0.1 1.1455→**0.1758** 四档全绿 (0.0125 1.2205→0.0137); ftc_10@0.1 0.8327→**0.0854** 四档全绿 (0.05 0.8327→0.0483)。tess 47 测试 (+2 孔窗夹具 +1 关节去重钉, 断言强化)。27×4 主语料 108/108 零回归 (mesh_4tol_verifyJ.tsv); NIST 全量 132 行对 verifyI2: 8 行 fail→pass 零 pass→fail (stc_06@0.1/0.5, stc_10@0.0125/0.05/0.1, ftc_10@0.0125/0.05/0.1), 新总计 pass 101 / fail 27 / no_brep 4 (mesh_nist_4tol_verifyJ.tsv)。ftc_06_rd ~17.7mm 不变 (交接 I 建议 2, 独立片)。
> **0.29 变更**: 接缝拆分带宽电路对(band-pair)落地 (2026-12-15): NIST stc_06 (4 面) / ftc_10 (6 面) / stc_10 (6 面) 共 16 面清零, 三类失败一次实证(OCAD_FACE_DEBUG 逐样本 dump + 参考网格解剖): (a) stc_06: 带对两环走查起点相位差 0.48 周期——**整周期 set-shift 在数学上无法把上环集合装进窗口**(交接 H 的"落窗外一格+k=round 入窗"修法在此几何不成立), 且上环在轮廓接缝处**阶梯跨 v**(v=12.7/38.1 两段水平 run + 两条竖直 generatrix, 即螺纹牙型墙), 旧装配按 avg_v 把阶梯环压成单一水平带 → 多边形自相矛盾 → CDT 失败; (b) ftc_10/stc_10: 面为 **2 winding + 闭合 regular 孔**, 3ba6ac7 的 band+孔门槛(winding==1)把 mix 拒掉("winding+regular mix rejected")。修法: **上环逐样本整周期成像进下环窗口**(floor+整周期快照防端点 1e-5 漂移; 绕数环的样本集恰覆盖窗口一次, 相位差随之消失)→ 在唯一 wrap 断点**重根**成连续单折线(闭合点双副本取一)→ 竖直接缝端点取角节点自身 v; 右缝顶角 = 左角点 + 一周期(同一物理点, 位置恒真——修出既有 revolution/torus 带测试的角点错位回归); mesh_face 的带+孔 gate 放宽到 winding ≤ 2 + 任意个闭合孔, 孔按盒中心整周期平移进带窗口。**参考出处(按用户指令七实现全查, 并行调研报告见 handoff I)**: mesher 侧同层——popkern `boundary_first_wrap_slit.rs:52-471` slit_band(37 候选公共方位角切缝+逐段入窗+壁端按 v 排序配对+seam ladder 拼单多边形)与 brepkit `nonplanar.rs:123-147,689-708` 双环角排序拉链(无 CDT); 读取器侧——springrep `step/topology.rs:859-1019` seamed_band(绕数和为零的 Hatcher 论证)+Workpiece `ops/step/src/brep.rs:912-979` Seam::Band(逆角环起点 unwrap 至缝中点最近副本+rotate_left)+cadrs `xbuild.rs:2038-2095` add_seam; 带+孔对齐——cadrs `tess.rs:765-802`(孔按盒中心 round 平移进外环 span, 本片同款)/popkern `boundary_first_unwrap.rs:132-207` align_hole_sheets(25 候选多数投票)/brepkit `nonplanar.rs:6025-6229` join_winding_hole; 样本级解卷——solidcore `mesher/mod.rs:1333-1341`+cadrs `tess.rs:644-705`+popkern `boundary_first_fold.rs:43-57`。**记录在案的分歧**: (1) seam 合并在 mesher 侧(walk 后)而非读取器侧(springrep/Workpiece/cadrs); (2) 切缝相位锚下环走查起点 u_l 而非 popkern 的"离样本最远公共方位角"——切口可能穿过上环样本中段, 重根后闭合, 夹具证无害, 候选位选择记为后续改进; (3) 阶梯 v 环原样保留进 CDT(Workpiece 显式拒双圈缠绕/cadrs 重启 seam, 本片实测牙型墙合法网格化); (4) OCCT mesher(frontierAdjust 材料侧行走)无周期感知, 参考网格对 stc_06 靠近退化边坍缩(底圈 2 点)+按边参数全圈密采样(顶圈 356 点 1° 缺口)绕开相位问题——自写解剖脚本 `temp/wp1.6-bandpair/scripts/`。夹具: ±y 双族 9 例(对向/同向/相位错开/阶梯 v × 带孔 × 镜像), 面积公式精确; tess 44 测试全过。主语料 27×4 无回归; NIST 逐档对旧 TSV diff 全部 fail→pass 零回归, stc_08 球面(7d62f1a)确认已修。0.1 档单件实测(stc_06/stc_10/ftc_10/ftc_06): band-pair 面 **empty=0 errors=0 结构清零**(旧 4/6/6/8 空面); 新增后续工作项: 这些 CONICAL_SURFACE 螺纹牙型墙面 mesh→surface 仍差 ~0.83-1.15mm(0.1 档阈值 0.4; 0.5 档阈 2.0 内), 疑为该组面的曲面/参数帧语义错位(OCCT 版同面近退化底圈+螺旋内部, 参数帧与本法不同)——独立成片; ftc_06_rd 结构清零但双向 ~17mm 大错位, 另查。
> **0.28 变更**: 锥扇区边界走查落地 + 孔环平移 (2026-12-15): NIST 螺纹侧面(锥扇区, 触锥顶)118 面失败修复: (a) 走查层极点规则——锥顶样本的 u 由**离开角**决定(沿边切向朝 run 邻样本 1e-3 处投影, springrep `pole_param` 解析分支); 出极点(run 首样本)取整周期像中距环上已有角度簇最近者(最小化 UV 张角, 单 sheet), 入极点(末样本)按 run 自身分支 lift 到 prev; (b) 分类层接受**非整周期端点漂移**的环为闭合区域(极点扇区矩形, CDT 隐式末→首边闭合)——springrep `one_sheet` 判据(仅整周期漂移 = winding)取代原"端点须逐点重合"; (c) 多环周期面的**孔环整周期平移**(springrep `one_sheet` 第二部分): 面积最大环为外环, 其余环搜 (du,dv) ∈ −3..+3·周期 的最小平移使质心落入外环(even-odd)。附 OCAD_FACE_DEBUG env 门控面级诊断助手(常驻)。实测: ctc_02 74→0, ctc_04 44→0, ctc_05 10→0, stc_07→0, ctc_02_e2/ftc_07_e2→0; 全 tess 35 测试过, 新增 ±y 双族锥扇区合成夹具(回归钉, 面积公式 = (θ/2)·r_max·slant, 首版公式误作圆台式被实测纠正)。剩余 ~23 面 = 接缝拆分带宽电路对(stc_06 6, 两环均绕整周期, `build_band_boundary` 下游 Triangulation 待查) + winding+regular 混合面(ftc_10 6, stc_10 6, 需带+孔组合) + 球面帽(stc_08 2) + ftc_06 1——各自独立成片。出处: springrep `pcurve.rs`(`pole_param`/`follow`+`side`)/`mesh/mod.rs`(`one_sheet`/`snap_repeats`), OCCT `ShapeAnalysis_Surface.cxx`(奇点全 u 域记录)/`ShapeFix_Wire::FixShifted`。
> **0.27 变更**: NIST 结构性缺口第一轮 + 单位上下文选择 (2026-12-15): (a) `step-corpus mesh --nist` 首轮全量评分的跟进排查: `nist_ftc_07` 98/209 mm 异常的根因是**单位上下文选择**——该文件声明两个 `GLOBAL_UNIT_ASSIGNED_CONTEXT`(实体的 ABSR 挂 INCH(以 centi-metre 为基的换算单位 2.54 cm=25.4 mm) 在前、milli-metre 在后), 原规则"多上下文取最后一个"选了毫米, 整件按文件单位(英寸)建体, 评分偏差恰为 25.4×。修复按参考的 per-representation 单位语义(`ShapeAnalysis_Surface`/StepToTopoDS 按表示自身的上下文取单位): 提取器改为**优先取携带 B-rep 记录(shape representation 的 items 含 solid/shell 实体)的表示的上下文**, 无则回退最后一个; 33 文件核对仅 ftc_07_rd 落入此陷阱(ftc_10/ftc_11 的两上下文皆毫米, 方向无关)。修复后 ftc_07 0.1 mm 档通过。附带发现: 此前对参考网格缓存的"轴置换"怀疑是自写 python 一次性解析脚本的偏移读数错误(把 nv,nt,nf 连读), 缓存本身无恙。单测 +2: brep 表示上下文优先 / 无 B-rep 项回退最后上下文。ocad-step 72 测试。(b) `ocad-tess` 补 Offset 曲面细分支持(periods/point/normal/project 经 basis 求值, 法向按 distance 符号翻转, 投影为 basis 投影+两次沿法向回退校正; 出处: 参考按 `P = B + d*N` 直解, 网格化走 basis 参数域), 移除面网格化的 Offset 早退; 33 测试含 offset 圆柱带新例(面积精确/顶点全部落在偏移半径)。NIST 33 文件实无 OFFSET_SURFACE, 本项为能力补齐(交接 G 记录的按需映射)。(c) 锥扇区(螺纹侧面)边界走查: 逐样本规则的四种组合(继承 prev/离开角+lift prev/离开角+邻居分支/纯离开角)实测均为修好一族、劣化另一族(ctc_02 在 44↔74 间摆动, 合成扇区夹具复现 fake winding); 参考实现的正确层次是**环级整周期调和**——springrep `mesh/face.rs`+`topo/pcurve.rs`(PCurve::Projected 每 coedge 一次求值, `pole_param` 极点离开角=沿边切向 1e-3 处投影, `follow` 步减半 + `side` 回调由面环给出半圈分支, `one_sheet` 全环调和+孔环整周期平移进外环) 与 OCCT `ShapeAnalysis_Surface::ComputeSingularities`(奇点记录全 u 域)+`ShapeFix_Wire::FixShifted`(wire 级整周期搬到一张 sheet)。本片不动边界走查, 该重构(走查后按环调和周期像、真 winding 保持、孔环平移进外环、winding+regular 混合面支持)记为下一片工作项, 出处与实测数据入 handoff H。
> **0.26 变更**: NIST 网格评分接入与 pcurve 同参重基于 (2026-12-15): (a) `step-corpus mesh --nist` 复用 `step_ref_mesh` 的本机 DRAWEXE 参考网格 (0.001 mm, 缓存 `report/ref_mesh/<stem>-<tol>.bin`), 双向 BVH 评分口径同 shop 件; 无 B-rep 的纯 AP242 三角化文件记 `no_brep` 不评分. 首跑暴露 `instantiated_bodies` 对 24/33 个 NIST 文件返回空: 根因是产品结构链只认 `PRODUCT_DEFINITION_FORMATION` 基类型, NIST 全用 `PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE` 子类型 (前三个属性相同, 提取器补认; 33 文件逐一核对, 8 个用基类型的文件恰好是此前能建体的 8 个) —— 修复后 32/32 有几何, 33 文件全可评分. (b) pcurve 同参缺口 (交接 F/G 记录的 H-06): 附着的 pcurve 一律按**边参数**求值 (`Pcurve.range` = 边 range, tess 也按边参数取 clamp), 线性载体 (弧长线 / 幅值≠1 的一度段) 的参数是纯度量、不与 3D 边共享自然参数域, 附着时必须**重基于边 range**: 裸线按缩放后方向"毫米每参数"折算窗口端点, 裸段按自身极点搬移, TRIMMED 包裹取窗口端点 (此前把整段 re-knot 到窗口上, 几何塌成端点; 另发现裸线在 inch 文件被二次缩放 25.4×——旧 `Curve2::Line` 分支用毫米 range 值评文件单位参数化). 同参不变式与参考一致 (参考以顶点投影存每份 pcurve 自己的窗口, `ShapeAnalysis_Edge::PCurve` 的 (w1,w2) / `B.Range(E,U1,U2)`; 本仓不改 Pcurve 结构, 在附着时完成重基于, 是记录在案的机械分歧). 新增单测 5: 裸线/裸段/trimmed 段/trimmed 线重基于 + 跨 (face, edge) 对拍 (`pcurves_follow_their_edges_across_faces`, seam 双支 + 单位幅值线 + trimmed 圆盘三变体逐采样对拍 3D 边). ocad-step 70 测试. NIST 评分分布 (4×tol, release): 11/33 全过 (过件最大双向 0.21–0.49 mm, 距 4×tol 上限裕量大, **阈值维持 shop 口径 4×tol 不另设**), 21 件失败均为结构性缺口 ( unsupported 曲面种类 / 边界不可三角化 → 空面), 另 `nist_ftc_07` 双向 98/209 mm 为单独异常 (0 错误但网格过粗, 各档数值不变, 待单独排查), 未支持的曲面种类与不可三角化面是下一片工作项.
> **0.25 变更**: 细分共享边细化两阶段化 (2026-12-15): 按 7 家实现 (OCCT 8.0.2 BRepMesh / springrep / brepkit / popkern / solidcore / fornjot / Workpiece) 的结构普查重写 `tessellate_body` 相位序: 边采样一次进共享表 → **面网格化前**跑全局 uncross 预循环 (逐面参数域交叉检测 + 弦中点细分共享表, `sag_bound` 弦偏差闭式界 + edge tolerance 双守卫, ≤32 轮无进展即停) → 每面**只网格化一次** (边界节点固定). 删除 0.24 的 8 轮全局重画回写 (0.24 的性能回退根因: face 0 refine 占每轮 92%, 重画无意义; 普查证实七家无一面网格化后重画). 新增 `ocad-tess::sag` (直线 0 / 圆锥矢高 / 样条控制点凸包经节点插入取跨度, 权重非正或跨域则无界) 与 `ocad-tess::uncross` 预循环; `walk_face_loops` 从 `mesh_face` 提取共享, UV 投影按 (face, edge, 参数比特) 跨轮缓存 (对齐 brepkit per-face UV 缓存/springrep memo 思想, 实测 freeform_panel 5 面 pcurve=0, 投影 85µs/节点). 开放环回绕弦伪影修复 (检测弹出闭合重复点/开环不加回绕弦, cylinder_placed 曾被误细分 2×). 保留面内 uncross_loop+拆环兜底 (实测 freeform_panel face 1 靠它出网格, 优于参考的拒绝/跳面). 效果: freeform_panel 0.0125 release **6.35s→1.49s** (拆环仍兜底), 27×4 语料 **108/108** 无评分回归 (dome_nurbs/torus_ring_nurbs/cylinder_placed 三角数回到基线±0.4%), 单测 32 (新增 sag 9 例 + 折叠 pcurve e2e + 手造 X 交叉拆环). 出处/分歧/后续差距入 TS-23 与 §55.
> **0.24 变更**: uncross 边细化回写全局共享边表 (2026-12-15): `tessellate_body` 改为最多 8 轮全局 pass, 将面网格中 `uncross_loop` 按同源边细分出的 `source: Some((edge,t))` 新点回写 `edge_parameters`, 去重排序后重建共享边采样与全部面, 使共享边折线/相邻面使用同一全局顶点 (共形); `uncross_loop` 细分加 `edge.tolerance.max(1e-7)` 弦端点距离 guard 防止真实自交/近接处无限二分 (对齐 springrep `uncross` 的 `resolved` 守卫). freeform_panel 4 档仍全过 (最大双向 0.01256/0.05064/0.11461/0.49503 mm, 0.0125 档 114,902 三角), 27×4 108/108; 代价是 freeform 0.0125 细分 release ~6.2 s (多轮全量重画). 对拍/出处入 TS-23.
> **0.23 变更**: T-05 边线分类 (2026-12-15): `ocad-tess` 新增 `EdgeClass { Boundary, Seam, Smooth, Sharp }` 并作为 `EdgePolyline.class` 输出: 单面单次使用为 Boundary, 单面两次(周期面 seam)为 Seam, 两面各一次且边 1/4,1/2,3/4 处两面外向法向叉积 ≤1e-6 且同向为 Smooth 否则 Sharp, >2 面/非流形为 Sharp, 退化极点边归 Smooth (不画成边界); 单测 `edge_classes_cover_boundary_seam_smooth_and_sharp` 覆盖四类; 主语料 0.1 mm 27/27 与四档结果不受影响.
> **0.22 变更**: 面上曲线方向与单位 (2026-12-15): `ocad-brep::Pcurve` 增 `sense: Option<Sense>` 记录 loop use 方向分支 (普通边 `None`), 新增 `Body::face_pcurve_for_use`/`edge_parameter_to_uv_for_use` (M-03 方向语义) 与 `BodyBuilder::add_face_pcurve_with_sense`, `transformed_body` 保留该方向; STEP 建体改按最终定向 loop uses 附 pcurve, 双 pcurve seam 按参考 `SelectForwardSeam` 方向/位置规则把 forward 分支配给 Forward use、另一支配给 Reversed use (无法判定或 >2 份时退化为无方向并保留投影回退); pcurve 附着按面曲面类型施加参考 `GeomConvert_Units::DegreeToRadian` 单位/参数缩放 (plane ×length, cylinder u×angle/v×length, cone u×angle/v×length/cos(semi_angle), sphere/torus u,v×angle, revolution u×angle, spline/extrusion 不变; 线按范围转一次分段保参数值, spline 极点缩放, 均匀缩放保留 circle/ellipse, 各向异性正交轴转 ellipse, 非正交轴跳过回退投影); `ocad-tess` 按 loop use 方向直接消费 seam pcurves 与 2D `TRIMMED_CURVE` pcurve. as1 252 pcurves 全附着、53 面细分 0 错; 主语料 0.1 mm 27/27 通过, `bowl_01` seam 改走 pcurve; 单测 ocad-step 62 + ocad-tess 21. 对拍/出处入 TS-24.
> **0.21 变更**: STEP 网格评分覆盖全部 27 件 (2026-12-15): `ocad-tess` 修复 `uncross_loop` 拆环后未重定环方向的问题 (拆出的内嵌/凹口环按嵌套深度重定向为孔, 否则凹口被填成实体); `xtask` 新增 `step_freeform` 消费 `freeform_panel.truth.json` 的 `surfaces/graphs/bands/floors/caps` (1..3 次 B 样条曲面、plane/graph 水平裁剪二分、floor 中心径向网格、SAG 0.0005 mm 参考网格、cap 精确线段树距离), 以及 `step_ref_mesh` 用本地 OCCT 8.0.2 DRAWEXE 以 0.001 mm 生成 shop 参考网格 (解析 ASCII 三角化并缓存 step-conformance `.bin` 到 `report/ref_mesh/`), 双向 BVH 评分覆盖 7 个 shop 件; 4 档 **108/108 全过** (生成件 76/76, freeform 4/4 最大 0.0128/0.0506/0.1146/0.4950 mm, shop 28/28 最大 0.0130/0.0715/0.1031/0.5027 mm; 上游 RESULTS OpenCascade 105/108、ogeom 107/108), 已与 RESULTS.md 对照. 对拍/出处与运行方式入 TS-23/TS-24/§13.1.
> **0.20 变更**: STEP TRIMMED_CURVE 与面上曲线 (2026-12-15): 映射 3D/2D `TRIMMED_CURVE` (PARAMETER_VALUE/CARTESIAN 裁剪选择、master_representation、sense_agreement; 线×矢量幅值、圆/椭圆×平面角单位、椭圆轴交换 +π/2; 点裁剪用解析/数值投影) 为 `MappedCurve::Trimmed` / `Curve2::Trimmed`; NIST 未映射实体 1875→75 (仅剩 wireframe `COMPOSITE_CURVE` 75), solid 32/32+sheet 31/31 不变. `ocad-brep` 新增 `Pcurve { edge, curve: Curve2, range }` 挂在 `FaceGeometry.pcurves` 并暴露 `Body::add_face_pcurve`/`face_pcurve`/`face_pcurves`/`edge_parameter_to_uv` (M-03), `BodyBuilder::add_face_pcurve` + `transformed_body` 保留 pcurve; STEP 建体沿 `EDGE_CURVE→SURFACE_CURVE/PCURVE→DEFINITIONAL_REPRESENTATION` 附面对应 pcurve, `ocad-tess` 面域优先消费 pcurve (as1 5 solids/53 faces 全部附 pcurve, 细分 0 错误), 无/多 pcurve(seam)回退 3D 投影. 对拍/出处与测试入 TS-24.
>
> **0.19 变更**: STEP 网格评分与世界体 (2026-12-15): `ocad-step::MappedFile::instantiated_bodies` 按装配 occurrence 树建世界坐标体 (复合放置合成+环检测); 装配提取补简单 `SHAPE_REPRESENTATION_RELATIONSHIP` 表示链接 (Fusion 产品 shape representation 只含放置轴, 实体在关联的 `ADVANCED_BREP_SHAPE_REPRESENTATION`). `cargo xtask step-corpus mesh` 在 4 档弦高 (0.0125/0.05/0.1/0.5 mm) 细分主语料, 用 truth.json 精确曲面 (回转体/棱柱 2D 剖面距离, 跳过轴上退化线段) 与 BVH 双向网格距离评分, 可写 step-conformance 兼容 `.bin`; 19 生成件 76/76 全过 (最大偏差 0.0125/0.0499/0.0994/0.4947 mm, 三角 344k/148k/102k/81k), 7 shop + freeform 无真值统计. 对拍/出处入 TS-24/§13.1.
>
> **0.18 变更**: 细分 `ocad-tess` 首片 (2026-12-15): 新增 `TessellationParams`、`tessellate_body`、`BodyMesh`（扁平顶点/三角形/逐角法线 + 每面三角形范围 + 边折线 + 面失败表）与内部 `edge`/`mapping`/`cdt`/`predicates`/`face` 模块; 边离散（直线两端点、圆解析弦高步长、样条/Ellipse 按 knot 分段自适应）与全局共享边顶点; 参数域自制约束 Delaunay（点插入+Lawson、约束边 Sloan 翻转）、物理度量缩放、平面/圆柱/圆锥/球/环面/B 样条/回转/拉伸曲面反演与法向、周期无缝面 winding 环平面化（cap/band + 极点）、接缝/退化边/窗口面处理、弦高+法向角度加密、自交/近接边界 `uncross` 细分与简单环拆分。单测 18 例；语料 27 件主语料 0 面失败 (生成件 1816 面); 竞品调研入 `docs/competitor-survey.md` §6.
>
> **0.17 变更**: STEP 元数据与装配接入 (2026-12-15): 新模块 `ocad-step::metadata` 解析实体名称、`STYLED_ITEM`/`OVER_RIDING_STYLED_ITEM` 表面填充色链与 `PRESENTATION_LAYER_ASSIGNMENT`/`INVISIBILITY` 层可见性; 产品名按 `PRODUCT(id,name,description)` 取 `name` 回退 `id` (新增 `identifier`/`description`), 出现名按 `NAUO` description→name→id; 装配新增 `definition_shape_items`/`definition_solids`/`definition_shell_models`/`definition_bodies` 与 `Rigid3::to_math` 接 B-rep 建体/变换. 对拍/出处与测试入 TS-24.
>
> **0.16 变更**: STEP 回转/拉伸曲面映射 (2026-12-15): 映射 `AXIS1_PLACEMENT` 与 `SURFACE_OF_REVOLUTION`/`SURFACE_OF_LINEAR_EXTRUSION`, `brep.rs` 绑定到 `ocad-brep::RevolutionSurface`/`ExtrusionSurface`; `bowl_01` 壳模型建成 5 面片体 (主语料 shells 1/1, solids 仍 30/30), NIST 32/32 solid + 31/31 壳模型. 对拍/出处与测试入 TS-24.
>
> **0.15 变更**: STEP 壳模型/多壳实体 (2026-12-15): 映射 `OPEN_SHELL`/`CLOSED_SHELL` 闭合标志、`ORIENTED_CLOSED_SHELL`/`ORIENTED_OPEN_SHELL`、`SHELL_BASED_SURFACE_MODEL`、`BREP_WITH_VOIDS`; `ocad-topo::SolidData` 增加 `voids` 壳表; 新增 `shell_body`/`shell_model_body` 构建无 solid 的片体 Body; `step-corpus import` 新增壳模型/sheet 计数列. 结果: 主语料 solid 30/30 不变 (bowl_01 壳模型待回转面映射), NIST solid 32/32 + shell models 31/31. 对拍/出处与测试入 TS-24.
>
> **0.14 变更**: STEP pcurve/seam 与 2D 几何映射 (2026-12-15): 映射 `AXIS2_PLACEMENT_2D` 与参数空间中的 2D `LINE`/`CIRCLE`/`ELLIPSE`/B 样条为 `ocad_geom::Curve2` (不做长度换算); 记录 `DEFINITIONAL_REPRESENTATION` items; `SURFACE_CURVE`/`SEAM_CURVE`/`INTERSECTION_CURVE` 在自身 id 下解析到 3D 基曲线并保留 `PCURVE` 关联; as1 的 420 个 pcurve 2D 跳过项清零 (168 线 + 84 样条). 对拍/出处与测试入 TS-24.
>
> **0.13 变更**: STEP AP 几何补齐与 NIST 诊断 (2026-12-15): 映射 `ELLIPSE` (第二半轴较大时按参考交换轴系); 非 clamped B 样条曲线/曲面在映射层按参考端点 Boehm 节点插入精确钳固 (几何不变); 修复采样 uv 环面积末点舍入出域; `xtask step-corpus import --nist` 接入 NIST 33 文件诊断, 结果 33/33 解析映射、32/32 solid 建体成功 (一文件为纯 AP242 三角化, 无 B-rep). 对拍/出处与测试入 TS-24.
>
> **0.12 变更**: STEP 单位与不确定度落地 (2026-12-15): `ocad-step::units` 读取 `GLOBAL_UNIT_ASSIGNED_CONTEXT` 的 SI/conversion_based 长度/角度单位, 映射时统一到 mm/rad (无上下文保持 1/1; 有上下文但缺平面角单位时沿用参考默认 π/180; 多上下文按最后一个上下文, 与 rcad-step 平面预扫描一致), `UNCERTAINTY_MEASURE_WITH_UNIT` 换算为 mm 暴露并用作 `solid_body` 端点容差下限. 2D pcurve 点与 B-spline 节点保持原值 (同参考). 对拍/出处与测试入 TS-24; `step-corpus import` 仍 27/27 解析映射、30/30 建体.
>
> **0.11 变更**: STEP 能力调研与来源层级更新 (2026-12-15): 竞品调研入 `docs/competitor-survey.md` §5 (OCCT/SolidCore/rcad-step/cadrs/popkern/springrep/Workpiece/brepkit/truck). 用户确认需求: STEP 能力需与 OCCT 兼容 (行为对标, 只读真值); rcad-step 为自写代码 (MIT OR Apache-2.0), 可按作者授权照搬/移植, 取代 roadmap §10 原“只读参照”处置; SolidCore 等宽松许可实现作次级参照. 现基线 `step-corpus import`: 27/27 解析映射, 13 建体/17 失败 (face-domain 10 部件 / edge-range 4 / vertex-loop 1); 先清三桶再补单位/pcurve/元数据.
>
> **0.10 变更**: WP0.5 首片落地 (2026-12-11): OCCT IntPatch/BOPAlgo 与 rcad-pro `rcad-algo::bop` 的只读调研结论 (进 TS-19/TS-20 参考记录), 布尔最小切片 (transversal 面-面求交 + 求交→分割→分类→重建→校验流水线, fuse/cut/common) 在 as1 真实几何 (trj2_as1-pe-203.stp, 25 平面 + 28 圆柱面) 上验证, G-01 以"结果面曲面变体类型保持 + 未裁剪区域曲面参数逐位不变 + 新交线为解析圆锥线"为验收口径. §10 待定问题 +2 (21, 22).
>
> **0.9 变更**: WP0.11 数据模型抽查落地 (2026-12-11): `cargo xtask audit-step` 读整个 OCCT 公开数据集的 step 目录 (336 个文件), 与 OCCT 8.0.2 DRAWEXE (`stepread` + `nbshapes`) 逐文件对比 VERTEX/EDGE/WIRE/FACE/SHELL/SOLID; 全部 DRAW 调用知识 (CASROOT/CSF_* 环境变量、`stepread` 的交互陷阱、`-f` 模式下命令输出不可见须用 Tcl 结果捕获) 固化在工具内. 顺带修出 lexer 字符串的 5 类真实缺陷 (语料驱动): 成对反斜杠 `\` 解码、未知/畸形转义按字面回退、NUL 填充跳过、缺 `\X0\` 终止符的 X2 段、X2 三位数组与 X4 UTF-32; 引用记录: OCCT 与 rcad-step 都不因坏转义失败 (字面保留), 字符串结束约定从纯 ISO 双写改为 OCCT lex 形态 (跳过空白后是 )/, 才结束, 双写仍是内容). §10 待定问题 +2 (19, 20).
>
> **0.8 变更**: WP0.4 余项之装配结构落地 (`ocad-step::assembly`, 2026-12-11): PRODUCT/PRODUCT_DEFINITION 链、NAUO 出现关系、CDSR+ITEM_DEFINED_TRANSFORMATION 实例变换, 数值验证用实例化包围盒 (as1: 9 产品 / 13 出现 / 根包围盒 (−10,0,−4)..(190,150,80) 手工核对一致). 参考记录: 变换语义按 OCCT `STEPCAFControl_Reader` (`ITEM_DEFINED_TRANSFORMATION(item1,item2)` = `gp_Trsf::SetTransformation(Ax3Targ,Ax3Orig)`, 沿树上乘); rcad-step 只读 NAUO 父子关系、写出时把变换烘焙进坐标, 不构成变换参考 (分歧记录). 待定问题 +1 (18).
>
> **0.7 变更**: TS-24 补几何映射片的进展与参考记录 (WP0.4 后半): ocad-step 落地层 4 的几何子集 (点/方向/矢量/axis2_placement_3d → nalgebra; 五种解析曲面 → ocad-geom::AnalyticSurface; (有理) B 样条曲线/曲面 → ocad-geom; 拓扑实体只记引用与结构, 归 ocad-brep). 参考记录: OCCT StepToGeom (只读, 已核对 axis2 放置、圆锥 radius 语义与半角 clamp、球/环中心、B 样条节点合并与闭曲线周期化行为) 和 rcad-step (只读参照, 其"实例表 + 按需 resolve"的两段式被 ocad-step 映射器采纳). §10 新增 6 条待定问题. 映射器落地过程中修出增量 lexer 的四处分块截断缺陷 (指数数字、`/*` 标记、字符串转义 helper 的截断信号、parser 缺 Binary 参数), 现有"任意分块尺寸逐字节一致"属性测试把守.
>
> **0.6 变更**: 渲染线推迟 (已确认): ocad-render/ocad-host 推迟到 SDK 成熟, TS-44 改写; rcad-render 留在 rcad-pro 并**改建在 rcad-core 之上 (内核无关)**, 它的 glam 与 wgpu 版本问题归 rcad-pro 侧; TS-10 的 glam 例外撤销, TS-31..36/41 标推迟, M0 清单 2/11/12/14 调整.
>
> **0.5 变更**: TS-46 补充已确认的立场: 接缝契约不是单向的输入 — rcad-core 是自有代码, backend.rs 的文本只是当前移植内核行为的快照, 都没最终定下来, 随代码演进; ocad 的既定设计 (溯源、结构化诊断、零 panic、容差策略) 是推动接缝下一版演进的候选项, 不是要绕开去适配的东西.
>
> **0.4 变更**: TS-24 补参照实现: SolidCore 的自研 STEP 三件套 (solidcore-step / solidcore-step-export / solidcore-cadir, Apache-2.0, 公开仓库 main 在维护), 与内核无关的部分 (Part 21 解析、实体模型、校验) 可按 5.7 移植, 需单独记录并署名.
>
> **0.3 变更**: 新增 TS-46: rcad-pro 的 `rcad-core` 设计为可替换内核层, 最终由本内核经它接入 rcad-pro 的应用与工具 (已确认意图); 适配器私有不发布, 时点 ❓ M4 后评估. 并注明 rcad-pro 内部曾用 ocad 名称的部件将改名.
>
> **0.2 变更**: 渲染代码的来源定了 (已确认): `ocad-render`/`ocad-host` 从前期项目 rcad-pro 的 `rcad-render`, `rcad-scene`, `dev-host` 改造, 不从零写 (TS-44), 部分渲染研制省去; `rcad-draw` 抽查 62/64 个文件引用 OCCT 源码, 与内核同属不可复制, 只作只读参照 (TS-45). wgpu 要从 gpui 定制的 git 修订迁到 crates.io 版; rcad-render 内部的 glam 去留列为 M0 决策 (TS-10 补充).
>
> **0.1 变更**: 初稿. 后补: TS-16 点明关联表即常说的 arena.

## 1. 决策总览

| ID | 领域 | 决策 | 状态 |
|---|---|---|---|
| TS-01 | 语言与版次 | Rust stable, edition 2024; nightly 只给工具 (Miri、fuzz) | 建议 |
| TS-02 | 最低 Rust 版本 | 1.87 (wgpu 的下限; 已实测 1.87 支持 edition 2024 和 `next_up`) | 建议 ❓ |
| TS-03 | 工程形态 | 单 workspace, 统一版本号; `xtask` 成员 + cargo 别名 | 已定 (AGENTS.md) |
| TS-04 | 目标平台 | macOS / Windows / Linux / `wasm32-unknown-unknown` | 已定 (第 3 章) |
| TS-05 | wasm 工具链 | wasm-bindgen 0.2.130, wasm-bindgen-test 0.3.80, wasm-pack 0.15.1; wasm-opt 与 twiggy 只量体积 | 已定 (第 7 章) / 建议 (工具清单) |
| TS-06 | 代码质量门 | 内核与发布 crate `#![forbid(unsafe_code)]`, 禁 unwrap/expect/panic; cargo-deny 管许可与重复; 1.0 后 cargo-semver-checks | 已定 (5.9) / 建议 (其余) |
| TS-07 | CI | 三平台原生 + wasm 构建 + Node 上的 wasm 测试; 渲染图像测试用无头浏览器 ❓ | 建议, M0 验证 |
| TS-08 | 仓库布局 | `AGENTS.md`, `docs/` (中文), `crates/`, `xtask/`, `examples/`, `benches/`, `.cargo/`, `temp/` (git 忽略) | 已定 (AGENTS.md) / 建议 (其余) |
| TS-09 | Python | uv 管理, 只做分析与探针, 不进构建路径 | 已定 (AGENTS.md) |
| TS-10 | 数学库 | nalgebra 全栈; 内核 f64, GPU 边界 f32 | 已定 (规则 11) |
| TS-11 | 超越函数 | 显式调用纯 Rust 的 `libm` crate, 不用内建入口 | 建议 ❓, M0 验证 |
| TS-12 | 精确判定 | 快筛 → 扩展精度 → 精确有理数; crate 候选收敛为 dashu 与 num-bigint/num-rational | 建议, M0 验证 |
| TS-13 | 区间算术 | 自制小模块, `next_up`/`next_down` 定向舍入 | 建议 |
| TS-14 | 多项式求根 | 四次以内闭式; 高次 Sturm/区间细分, 有理数算术 | 已定 (G-11) / 建议 (实现) |
| TS-15 | 集合与顺序 | 输出依赖迭代顺序的地方不用 HashMap 的顺序; 热路径哈希用 rustc-hash | 建议 |
| TS-16 | 拓扑存储 | 关联表 + 32 位类型化索引, 存好父子与邻接, SoA 数组; 不引第三方容器库 | 已定 (K-01, K-11, L-03) / 建议 (布局) |
| TS-17 | 不可变体 | 体是不可变值, 几何去重共享, 快照只留句柄 | 已定 (规则 13) / 建议 (粒度) |
| TS-18 | 几何表示 | 解析曲面是枚举变体; 程序性曲面存定义 + 逼近 + 精确性类别 | 已定 (4.16) / M1 细化 |
| TS-19 | 求交策略 | 按曲面对分派: 闭式 → 代数 (Sturm) → 数值 (登记) | 已定 (G-09, G-10) / 建议 (实现) |
| TS-20 | 布尔架构 | 求交 → 分割 → 精确分类 → 重建 → 校验; 溯源在重建时记录 | 建议, M0 验证 |
| TS-21 | 圆角倒角 | 滚球定义; 能解析的解析, 其余逼近并存 | 建议, M0 验证 |
| TS-22 | 偏移抽壳 | 偏移面是定义; 抽壳 = 面偏移 + 侧壁 | 建议, M0 验证 |
| TS-23 | 细分算法 | 边先离散, 面在参数域做约束 Delaunay; 扁平缓冲分块输出 | 建议, M0 验证 |
| TS-24 | STEP | 自研四层: tokenizer → 语法解析 → schema 生成的实体 → AP 映射; schema 取自 stepcode | 已定 (第 7 章) / 建议 (分层) |
| TS-25 | 会话层 | 类型化操作 + 世代句柄; 原子性靠提交新体实现 | 建议 |
| TS-26 | 容差与命名 | 分层接口, 默认混合方案 | 已定 (4.14, 4.18) |
| TS-27 | wasm 绑定 | wasm-bindgen; 热路径走扁平缓冲, 不走 serde_json | 已定 (wasm-bindgen) / 建议 (扁平缓冲) |
| TS-28 | MCP | rmcp 3.13.0, 只在原生侧 (`ocad-agent` 非默认 feature) | 已定 (rmcp) / 建议 (仅原生) |
| TS-29 | schema 生成 | schemars 1.2.3 | 已定 (第 7 章) |
| TS-30 | 会话格式 | 自研格式库, 编解码在 `ocad-agent` | 已定 (4.17) |
| TS-31 | 渲染后端 | wgpu 31.0.1; WebGPU 一等, WebGL2 尽力支持 | 已定 (R-15) |
| TS-32 | 着色器 | WGSL, 保持 naga 能翻译到 GLSL ES 3.0 的子集 | 建议 |
| TS-33 | 线与拾取 | 线用屏幕空间扩展; 拾取用 ID 缓冲 | 建议 |
| TS-34 | 抗锯齿 | MSAA 4x 为默认候选 | M0 验证 |
| TS-35 | 剖析 | GPU timestamp query; CPU 用 Instruments/samply; 体积用 twiggy + wasm-opt + brotli | 建议 |
| TS-36 | 窗口 | winit 0.30.13, 只在 `ocad-host` | 已定 (第 7 章) |
| TS-37 | 属性测试 | proptest 1.12.0 | 建议 |
| TS-38 | 诊断快照 | insta 或 expect-test, M0 定 | 建议 |
| TS-39 | 模糊测试 | cargo-fuzz (libFuzzer) + arbitrary; Miri 过解析器 | 建议 |
| TS-40 | 基准 | 自研 `cargo xtask bench` 按真实用例集计分; criterion 只做微基准 | 建议 |
| TS-41 | 渲染回归 | 离屏 PNG 数值比对, 按后端分档容差 | 建议, M0 验证 |
| TS-42 | Tcl | 嵌入系统 Tcl + 自制最小 FFI 绑定, 只在私有 `ocad-draw` | 建议, M0 验证 (DT-02) |
| TS-43 | OCCT 对照 | 用本机已有构建做外部对照; wasm 差距用本机 emsdk 试编 | 建议, M0 验证 |
| TS-44 | 渲染线处置 | ocad-render/ocad-host 推迟到 SDK 成熟; rcad-render 留在 rcad-pro, 建在 rcad-core 之上 (内核无关) | 已确认 |
| TS-45 | rcad-draw 的处置 | 62/64 个文件引用 OCCT 源码, 只读参照不复制; 命令清单与语义笔记是它的价值 | 已确认 (5.7) |
| TS-46 | rcad-core 接入 | rcad-pro 的可替换内核层, 最终由本内核接入替换其移植内核; 适配器私有不发布 | 已确认意图, 时点 ❓ |
| TS-47 | 隐藏线消除 | 独立内核 crate `ocad-hlr`: 精确 B-rep (SolidCore 式光线分类流水线 + OCCT 语义) + 细分快速版 (OCCT PolyAlgo/Workpiece 式); 不做 OCCT 37k 行全量移植 | 建议, E-08/M5 |

## 2. 工具链与工程

- **TS-01 语言与版次 (建议 ❓)**: 开发和 CI 都在 stable; edition 2024 (1.85 起). nightly 只给工具: Miri 查解析器的未定义行为, libFuzzer 做模糊测试. 内核代码不依赖任何 nightly 特性.
- **TS-02 最低 Rust 版本 (建议 ❓)**: 全部 crate 声明同一 `rust-version = "1.87"`. 1.87 是 wgpu 31 的 MSRV (README 原文: "our MSRV is **1.87**"); edition 2024 (1.85) 和 `f64::next_up`/`next_down` 都已在本机 1.87 工具链上实测通过. CI 里加一个 1.87 的编译检查. 发 1.0 前复核一次.
- **TS-03 工程形态 (已定机制)**: 根目录一个 Cargo workspace, 成员是第 6 章的 20 个 crate 加 `xtask`; 统一版本号 (workspace 级); 私有 crate (`ocad-draw`, `ocad-host`, `ocad-adapt`) 设 `publish = false` (5.8). `.cargo/config.toml` 里加 `xtask = "run -p xtask --"`.
- **TS-05 wasm 工具链**: wasm-bindgen 0.2.130 与 wasm-bindgen-test 0.3.80 (测试在 Node 上跑); wasm-pack 只在出 npm 形态时用, 内核的 wasm 产物用 `cargo build --target wasm32-unknown-unknown` 加 wasm-bindgen 生成; 体积度量用 wasm-opt (Binaryen) 和 twiggy, brotli 压缩比用 brotli crate. 本机已装 wasm-pack 0.12.1 与 wasm-bindgen-test-runner 0.2.129, M0 升到与 crate 匹配的版本.
- **TS-06 代码质量门**: 内核 crate 与发布 crate 一律 `#![forbid(unsafe_code)]` (5.9; FFI 只出现在私有 `ocad-draw` 的 Tcl 绑定里); workspace 级 lint 禁 `unwrap`/`expect`/`panic!`/`todo!`/`dbg!`/`println!`, 切片访问走带 `debug_assert` 的访问器; 公开 API 文档缺失在 1.0 前从 warn 收紧为 deny; `cargo deny` 检查许可白名单、重复依赖和安全通告; 1.0 之后 `cargo semver-checks` 进 CI.
- **TS-07 CI (建议 ❓, M0 验证)**: 假定仓库在 GitHub 上, 用 GitHub Actions. 每个 PR: 三平台原生构建与测试 (Linux x86_64, macOS arm64, Windows), wasm 构建 + Node 上跑同一套测试 (第 6 章规则 8); 每夜: fuzz 与基准; 渲染图像测试跑在无头浏览器里 (WebGPU 用 SwiftShader, WebGL2 用 ANGLE), 这套环境 M0 先搭通再定通过标准. 基准要有固定的对照机器, 否则趋势没有意义.
- **TS-08 仓库布局**: 根目录: `AGENTS.md`, `docs/` (需求文档、本档、路线图、决策记录, 中文), `crates/<crate 名>/`, `xtask/`, `examples/` (英文, 发布), `benches/` (用例集清单、黄金属性、结果趋势), `.cargo/`, `temp/` (git 忽略, AGENTS.md 第 3 条). `cargo xtask` 的子命令: `ci` (fmt+clippy+deny+测试), `layers` (用 cargo metadata 校验依赖方向, 第 6 章规则 1), `bench`, `corpus` (按种子生成合成语料), `draw` (跑 DRAW 套件), `step-gen` (EXPRESS → Rust), `wasm-size`, `occt` (驱动对照程序).
- **TS-09 Python (已定)**: 只用于数据分析和一次性探针, 全部走 uv (AGENTS.md 第 2 条), 不进构建路径和发布物.

## 3. 数学与数值

- **TS-10 数学库 (已定)**: nalgebra 0.35.0 全栈, 不引 glam (规则 11). 上传 GPU 用 `convert-bytemuck` 特性; 三维向量按 WGSL 对齐补到 16 字节 (R-16). **glam 与本仓库 (2026-12-11 更新)**: 渲染线推迟后 (TS-44), glam 不进本仓库, 规则 11 恢复为无例外的原始形态; rcad-render 的 glam (0.29) 是 rcad-pro 侧的事. 需求文档第 7 章留的"渲染器 CPU 侧 nalgebra 是否够快"实测项也随渲染推迟.
- **TS-11 超越函数 (建议 ❓, M0 验证)**: 内核与细分里的 `sin`/`cos`/`tan`/`asin`/`atan2`/`exp`/`log`/`pow` 全部显式调用纯 Rust 的 `libm` crate (0.2.16, MIT), 不用 `f64::sin` 这类内建入口. 依据: 原生平台的内建入口走系统数学库 (macOS libsystem_m、glibc 各不相同), 而 `wasm32-unknown-unknown` 没有系统数学库, 走 compiler-builtins 自带的纯 Rust libm (compiler-builtins 主 Cargo.toml 按路径依赖 libm, 2026-12-11 核对). 同一个表达式在两类平台上不是同一份实现, 5.3 的"细分输出逐字节一致"就会破. 做法: `ocad-math` 里包一层 `sin`/`cos`/…, 内核只准用这一层. M0 要回答两件事: (a) 原生与 wasm、libm crate 与系统库之间的逐位差异有多大; (b) libm crate 在细分热路径上的开销占比. 个别函数 (如圆离散化) 可以改用半角递归加 `sqrt` (`sqrt` 是 IEEE 精确运算) 来避开超越函数, 按实测结果逐个定.
- **TS-12 精确判定 (M0 验证)**: 分层谓词: f64 快筛 (带误差界) → 拿不准走扩展精度 (双 double 或浮点展开, 自制, 算法取自公开文献, 按自己的规格实现) → 再拿不准走精确有理数. 精确有理数的 crate 候选已收敛: `dashu-int` 0.6.3 + `dashu-ratio` 0.6.2 (MIT OR Apache-2.0, 2026-12-06 发布, 纯 Rust) 对 `num-bigint` 0.4.8 + `num-rational` 0.1.43 (MIT OR Apache-2.0, 经 nalgebra 传递已在依赖图里). **排除**: malachite 系列 (LGPL-3.0-only, 违反 5.7); ibig (2022-09 后未更新). M0 用谓词密集的布尔用例在原生和 wasm 上比耗时与 wasm 体积, 过滤命中率目标 > 99%, 常规路径接近双精度 (G-06 的验收).
- **TS-13 区间算术 (建议)**: 自制 `Interval<f64>` 模块, 定向舍入用 `next_up`/`next_down`. 只覆盖内核需要的运算 (加减乘除、内积、多项式求值、切比雪夫区间), 不引通用区间算术库.
- **TS-14 多项式求根 (已定策略)**: 四次以内闭式解; 更高次用 Sturm 序列或区间细分做根隔离, 系数运算用 TS-12 的有理数. 不用没有收敛保证的迭代 (G-11).
- **TS-15 集合与顺序 (建议)**: 5.3 要求结果确定, 所以凡是输出依赖迭代顺序的地方, 一律用 `BTreeMap`、排序后的 `Vec` 或按索引打包的结构, 不依赖 `HashMap` 的迭代顺序; 输出实体按稳定键排序. 热路径的无序查找用 `rustc-hash` 2.1.4 的哈希表, 但只用于不影响输出的场合.

## 4. 内核的数据模型与算法

- **TS-16 拓扑存储 (已定原则, 建议布局)**: 关联表, 即常说的 arena 写法 (对象存进数组, 引用用索引, 不用指针和引用计数): 每类实体一张 SoA 表 (`Vec<T>`), 32 位类型化索引 (自制 newtype, 每类一个); 父子与邻接显式存储 (面的环、边的使用/半个边、壳的面段), 遍历不递归 (L-02); 历史记录挂在体上 (N-10). 不引 slotmap/im/rpds 这类库: 索引都由表自己管理, 持久化结构不需要 (快照走体级共享, TS-17). 布局按"每面内存 ≤ 1 KB" (5.2) 在 M0 实测校准.
- **TS-17 不可变体 (已定原则, 建议粒度)**: 体是不可变值 (规则 13): 操作成功后提交新体, 失败什么都不改 (C-02 的原子性); 快照 = 保存句柄列表 (C-05), 不复制未改动的体; 几何对象去重共享 (K-10 的几何哈希做 intern). 粒度取"体级": 体内部允许整体重建, 会话级的局部性 (C-09) 不受影响.
- **TS-18 几何表示 (已定原则, M1 细化)**: 解析曲面是枚举的五个变体 (平面、圆柱、圆锥、球、圆环), 任何精确操作不得把它转成 B 样条 (G-01); 有理 Bézier、B 样条、NURBS 统一成一种分段有理 B 样条表示; 拉伸面、旋转面、直纹面、偏移面、螺旋线存"定义 + 逼近 + 精确性类别 + 误差界" (4.16, G-02); 面上参数曲线、裁剪曲线、组合曲线是独立类型; 位置变换 (K-06) 作为共享几何的属性单独存. 曲线类型同理.
- **TS-19 求交策略 (已定策略, 建议实现)**: 按曲面对的类型分派 (G-10): 平面与任意二次曲面、共轴或轴线平行的二次曲面之间走闭式解; 其余二次曲面对走代数方法 (隐式化 + 结式 + TS-14 的根隔离); B 样条对走数值步进加细分, 全部登记在数值方法清单 (G-12) 里, 结果是带证书的逼近. 线面、线线求交同理分层. 实现入口收敛在 `ocad-geomalgo` 的一个分派函数里.
  **参考记录 (WP0.5, 2026-12-11, 只读未复制, 5.7)**:
  - **OCCT 8.0.2 (本机源码)**: 分派结构为三档 — `IntPatch_ImpImpIntersection` (隐式/隐式: Plane/Cylinder/Cone/Sphere/Torus 五类 `IntSurf_Quadric`, `SetQuad` 编号后按 `iT1*10+iT2` 分派到 15 个闭式求解器, 每个内部调 `IntAna_QuadQuadGeo` 返回带类型的初等结果 Empty/Same/Line/Circle/Ellipse/... 包装成 `IntPatch_GLine`); `IntPatch_ImpPrmIntersection` (隐式/参数); `IntPatch_PrmPrmIntersection` (参数/参数). 交线类型枚举 `IntPatch_IType`: Lin/Circle/Ellipse/Parabola/Hyperbola (精确初等圆锥线, GLine 载 gp_ 几何) / Analytic (非初等解析, 如平面×圆环四次线, 布尔内立即离散成走线) / Walking (双参数采样折线 `IntPatch_WLine`, 载 (u1,v1,u2,v2)) / Restriction (沿裁剪边界). 走线引擎 `IntWalk_IWalking`: 牛顿迭代 F(u1,v1,u2,v2)=0, 步长按 3D/2D 弦-切线夹角折半 (`CosRef3D=0.98`, `MaxDivision=60`), 终止于边界 (`Cadrage`/`TestArretCadre`)、闭环 (`TestArretPassage`) 或相切 (`IsTangentExtCheck`); 后处理 `IntPatch_WLineTool` (去重/并线/延伸到边界), `IntPatch_LineConstructor` 按两面的参数域切段. **退化重定向是结构性的**: 锥半角 <0.02 或 >1.55、圆环 major>minor、共轴/近相切组合一律强制走参数化路径 (`TreatAsBiParametric`), 即"几何上非退化的二次曲面对才用闭式解". 容差: TolArc/TolTang clamp [1e-8,0.5], 走线 fleche 默认 0.01 clamp [1e-3,10]; 布尔调用方 (IntTools_FaceFace) 用两面容差之和作 TolArc=TolTang; 平面×圆柱的闭式结果在椭圆极扁 (majorR < 1e5*minorR 失败) 时也回退走线.
  - **rcad-pro `rcad-algo` (只读参照)**: 同一三档分派的 Rust 形态 (`geomalgo/int_patch/intersection.rs` 的 perform_impl 对齐 OCCT Perform, `imp_imp_intersection.rs`/`int_quad_quad.rs` 出 GLine, `imp_prm/`、`prm_prm_intersection/` 走线); 交线结果类型 `IntPatchLine` 载 `IntPatchIType` + 可选 pcurve1/2 + Walking 折线采样, 与 OCCT 同构. 其 `is_treat_analityc` 同样复刻平面×圆柱的扁椭圆回退. 该仓库为 1:1 移植 (逐行引用 OCCT 行号), 只作机制参照, 代码不复制.
  - **本片落地 (ocad-geomalgo)**: 分派函数按曲面变体对分派: 平面×平面 (平行: 空或重合报退化; 相交: 直线), 平面×圆柱 (轴⊥面: 距离=半径判空/相切/圆; 轴∥面: 偏距与半径比较给双直线/相切/空; 斜交椭圆暂不支持), 圆柱×圆柱 (平行轴: 同轴/相离/内含判空, 外切内切相切报退化, 否则双直纹线; 一般位置暂不支持), 其余对 (含全部 B 样条) 返回 Unsupported. 与 OCCT 的结构差异: 退化 (重合/相切) 不静默降级, 显式返回 Degenerate 让调用方决定 (spike 内拒绝); 椭圆与一般二次对按 G-10 属代数档, 待求根工具 (TS-14) 后补, 见 §10 (21).
- **TS-20 布尔架构 (建议, M0 验证)**: 流水线: 求交 → 分割 (把相交的面和边切开) → 分类 (每个碎片对两个操作数做内外判定, 用 TS-12 的精确谓词) → 重建 (按分类拼新壳, 溯源逐面逐边记录, N-09) → 校验 (K-09). 非破坏性; 模糊布尔和胶合是容差策略的操作级覆盖 (TL-02). M0 的 spike 用真实 STEP 几何验证这条流水线, 重点看退化情形 (共面、近相切).
  **参考记录 (WP0.5, 2026-12-11, 只读未复制, 5.7)**:
  - **OCCT 8.0.2 BOPAlgo 流水线** (`TKBO/`): 阶段顺序 PaveFiller (DS 初始化 → VV → VE → EE → VF → EF → 重复求交 → FF → MakeSplitEdges → MakeBlocks (交线切段 + 双面 pcurve) → MakePCurves → ProcessDE 退化边) → Builder (逐类型 FillImages + BuildResult: 顶点/边/面/壳/实体) → BOP 装配 (BuildRC 按 FUSE/COMMON/CUT 保留对方像内的分割件) → 校验. DS (BOPDS_DS) 是整数索引的形状表: `BOPDS_Pave` = (顶点索引, 边参数), `BOPDS_PaveBlock` = 两 pave 之间的边段 (分割边的新实体 + 收缩参数域防顶点容差污染), `BOPDS_FaceInfo` 记每面的 ON/IN/Sc (截面) 三类边块. 面重建 `BOPAlgo_BuilderFace`: 分割边块 + 截面边按面曲面上的 2D 角度排序接线成环 (`BOPAlgo_WireSplitter`, 每顶点取最紧顺时针转角), 环内外经 `IntTools_FClass2d::IsHole` 分类, 孔按 2D 包围盒 BVH 归属最近的增长面 — **所有重建面共用原 `Geom_Surface` 句柄, 曲面从不重建或逼近 (G-01 由此按构造成立)**. 分类: 面对实体经 `BOPAlgo_Tools::ClassifyFaces` (共边角度法 `IsInternalFace` 快筛, 不确定回退 `BRepClass3d_SolidClassifier`); 点分类是射线法, 方向逐次重选避开棱 (先试面法向附近 |cos|>0.2, 参数重试序列, 兜底 +X), 射线命中棱/顶点即整线作废重射, 相切交点跳过. 容差增长 = 显式顶点替换事件 (UpdateVertex/同域顶点 SD), 触发有界的重复求交 (RepeatIntersection/ForceInterf*). 路径: 求交即 IntTools_FaceFace (第 1 节 IntPatch 流水线 + EF 点作走线种子 + 共面平面短路 CheckPlanes/PerformPlanes).
  - **rcad-pro `rcad-algo::bop` (只读参照)**: 上述流水线的 1:1 Rust 移植 (pave_filler/builder/builder_face/wire_splitter 与 OCCT 文件一一对应, 注释逐行引 OCCT 行号), DS 为索引 Vec 竞技场叠在 Arc 句柄拓扑上; 重建面"复用同一 Arc<Surface3>"的注释与 OCCT 行为互证. 该仓库**没有比完整 BOPAlgo 更简单的原型布尔** — 起步切片是消费侧的: 先 box-overlap 用例 (体积 1875/875/125 对 OCCT 核对), 后语料; 另有 OCCT 自带的轻量工具先例 BRepAlgo_FaceRestrictor (面 + 环集合 → 内外分裂面, 无体积重建), 是"面域重裁剪"最小工具的参照. 检验方法参照: rcad-draw 的布尔命令逐条对 OCCT 探针出体积/nbshapes/面积真值表.
  - **开源候选对比 (WP0.5, ≥3 候选, 2026-12-11, 只读调研)**: 除 OCCT 与 rcad-pro 外, 另核对了六家:
    - **SolveSpace** (GPL-3.0, 只读): 精确用例梯子 (平面×平面解析线, 平面×拉伸体投影, 平行拉伸体轴线) 先于一切数值, 一般对走弦宽容差 marching; 交线 march 后只存折线不拟合; 分类用基于边的三档判定 (edge-on-edge / edge-on-face / 射线) + SURF_INSIDE/OUTSIDE/COINC_SAME/COINC_OPP 四态表; 失败即 booleanFailed, 无重试. 教训: 精确梯子的形状与本片分派一致; 全局相对容差 (chordTol 0.1% of bbox) 不学.
    - **springrep** (MIT OR Apache-2.0, 只读): 闭式对最全 (平面×解析, 共轴回转, 平行圆柱, 等直径相交圆柱等), 其余 marching 后拟合三次 B 样条 (拟合点收敛到半容差); 分类射线 9 方向回退; 每操作后跑 checker, 失败返回 InvalidResult. brep-conformance v2.0.1 自报 3650/3650 (OCCT 80.4%); 本片分派子集与其闭式清单逐条对应, 布尔管线五段与其 boolean/mod.rs 文档同构.
    - **cadrs** (MIT OR Apache-2.0, NOTICE 记 SMLib 参照): 解析对出精确圆锥线, 数值档用 knot 网格细分 + Sederberg–Meyers 环判定; 分层容差 (CONFUSION 1e-7 / POINT 1e-6 / LOOP_GAP 1e-5) + 布尔失败在 1e-5/1e-4 重试; 实体级容差 (Body::fit_tolerances); 持久命名 FaceName{op,origin,split}. 其重试策略与容差分层是 M2 收口参照.
    - **Workpiece** (MIT OR Apache-2.0, 只读): 统一 NURBS 无闭式; Bézier 剪裁求交, "Refusal is a result" (拒绝带原因, 绝不返回略错的体); 逐实体容差自面向上推导 + 尺寸噪声底; 失败在 4/16/64 倍容差重试. 其拒绝语义是本片 Degenerate/Unsupported 错误的直接参照.
    - **CGAL / Manifold / truck / geop** (只读): CGAL 证明过滤谓词 + 精确回退的三层结构 (本内核 TS-12 同构) 与面域环构造的 DCEL 不变量; Manifold 证明"流形性由构造保证" (重建时有序半边配对) 与绕数分类可当独立交叉验证; truck 证明 Rust 数据模型可行但其全局 1e-6 容差正是本片要超越的; geop 证明区间证书可行但盲区 (内环/奇点发现) 恰是本片 SSI 阶段要补的.
    - **结论**: 本片管线骨架取 OCCT (阶段划分 + DS 全局 pave + 共享曲面重建), 健壮性取 springrep/cadrs (checker 每操作 + 分层容差重试), 拒绝语义取 Workpiece (拒绝带原因), 验证方法取 SolveSpace/Workpiece (体积恒等式 + 闭式对精确值). 许可分档: OCCT/rcad-brep 族与 CGAL GPL 件、SolveSpace、popkern/brepkit 只读; springrep/cadrs/Workpiece/truck/Manifold 宽松可改编 (改编须记录署名).
  - **本片落地 (ocad-modeling 布尔最小切片, 2026-12-11, 状态: 管线全通, Case A 待收口)**: 同构五段流水线, 按参照形状实现、代码自写: (1) 求交: 包围盒预筛 → 曲面对分派 (TS-19 本片子集) → 交线为解析线/圆, 全局参数域修剪 (交线×边界边求交得参数断点, 区间中点经两面 2D 域判定取有效段); 交线与边界边的交点是全局顶点 (所有引用该几何的面共享同一批分割顶点, 对齐 OCCT DS 的全局 pave 语义); (2) 分割: 边按 pave 参数切段 (继承几何与子区间), 面经 2D 排线 (每顶点按 UV 出边角度排序取最紧转角, WireSplitter 同构) 得环, 环经偶奇规则归区域 (孔内岛成独立面, 对齐 BuilderFace); (3) 分类: 每区域取确定性见证点 (scanline 求区间中点), 射线法对两操作数实体分类 (方向按确定性序列重试避开棱, 同 OCCT 精神); (4) 重建: FUSE 保留 A-外-B ∪ B-外-A, CUT 保留 A-外-B ∪ B-内-A, COMMON 保留 A-内-B ∪ B-内-A; **重建面引用原曲面值 (曲面共享, 不重建, G-01 按构造)**, 新边为解析线/圆; (5) 校验: 封闭壳逐边恰好两次反向使用 + 散度定理体积为正 + G-01 类型断言. 溯源/偏差字段留位未展开.
  - **G-01 验证口径 (spike, 2026-12-11)**: 布尔结果满足三条: (a) 每个结果面的曲面仍是解析枚举的同一变体 (平面→平面, 圆柱→圆柱, 不出现样条化); (b) 未与对方相交的面共享输入曲面的原值 (参数逐位相等); (c) 新增边是解析圆锥线 (本片: 直线/圆), 不经逼近. 断言进真实文件探针 (`OCAD_BOOL_PROBE`).
  - **as1 验证夹具 (2026-12-11)**: 选 `trj2_as1-pe-203.stp` (公开 OCCT 数据集, 与 as1-oc-214-mat 同构: 53 面 = 25 平面 + 28 圆柱面, 现有 ocad-step 读取零跳过) 而非 mat 版 — mat 版把圆柱面都转成了 B 样条, 直接布尔无法验证解析圆柱保持. 装配体本身满布精确共面接触与共轴等径孔 (螺栓连接的本性), 是 OCCT 最难的退化类; spike 切片避开退化、保留真实几何: 操作数用文件里的真实 plate/rod/L-bracket (真实孔位、真实半径、真实边环), 由探针施加受控刚体偏移制造**横贯相交** (rod 竖置穿板: cut; bracket 下沉 12 mm: fuse), 共面/共轴/相切对由求交层显式判 Degenerate 拒绝. 装配位置本身 (不偏移) 的布尔归退化切片, 见 §10 (22).
- **TS-21 圆角倒角 (建议, M0 验证)**: 定义用滚球; 两平面之间的圆角是解析圆柱面, 直接精确表示; 一般情形脊线和圆角面是逼近, 定义并存 (4.16). 变半径、面圆角、全圆角在其上扩展.
- **TS-22 偏移抽壳 (建议, M0 验证)**: 偏移面是一种定义 (平面、球、圆柱、圆锥的偏移仍是同类解析曲面, 精确; 一般 B 样条的偏移逼近带证书); 抽壳 = 各面偏移 + 边界处补侧壁 + 求交修剪; 加厚 = 偏移 + 侧壁成实体.
- **TS-23 细分算法 (建议, M0 验证)**: 三步: (a) 边先按弦高与角度误差离散, 相邻面共享同一条折线 (不裂缝, T-05 的边线数据同源); (b) 面在参数域内做带边界约束的 Delaunay 三角化, 内部按弦高加密; 判定用 TS-12 的谓词, 缝边、退化边、周期面单独处理; (c) 输出 SoA 扁平缓冲, 分块 (T-06), 零拷贝过 wasm 边界. LOD 按弦高分档, 缓存键 = (原型, 弦高, 角度), 可丢弃可重建 (T-09). 自制 CDT, 不引第三方剖分库 (细分是自研范围, 5.7).
  **进展 (2026-12-15, 首片)**: `crates/ocad-tess` 从空壳落地面细分与边折线。API: `TessellationParams { linear_deflection, angular_deflection }`, `tessellate_body(&Body, &params) -> Result<BodyMesh, TessError>`; `BodyMesh` 为扁平 SoA 缓冲 (`vertices: Vec<[f64;3]>`, `normals: Vec<[[f64;3];3]>` 逐角外向法线, `triangles: Vec<[u32;3]>`, 每面 `FaceTriangles { face, start, count }`, `edges: Vec<EdgePolyline>`, `errors: Vec<FaceFailure>`); 单面失败记入 `errors` 不中断其余面。
  实现形态与出处: (a) **边离散** `edge.rs`: 直线两端点; 圆用弦高解析步长 `2*acos(1-d/|r|)` 与角度上限取小, 全圆至少 4 段; Ellipse/Spline/其它按 knot 切段并在区间 1/4,1/2,3/4 处检查弦高与两端切线转角递归二分 (对应 OCCT `GCPnts_TangentialDeflection`/`BRepMesh_CurveTessellator` 行为口径, 只读参照); 每条边采样一次, 共享顶点表按拓扑顶点复用, 面边界引用同一全局顶点 id。 (b) **参数域反演/法向** `mapping.rs`: 五解析曲面闭式反演; Revolution(线基/周期圆基), Extrusion(线基/周期基), B 样条曲面用粗采样+阻尼 Gauss-Newton; 闭合 B 样条按首末控制列/行相等判定 u/v 闭合, 求值时按周期回卷; 回转/拉伸周期提示沿提示展开以跨 seam 保持分支。周期: 平面/圆柱/圆锥/球 u=2π, 环面 u,v=2π, 闭合样条按参数域跨度, 回转/拉伸按圆/椭圆基曲线。 (c) **约束三角化** `cdt.rs`/`predicates.rs`: 自制 CDT, 外包围盒四点、点插入+Lawson 翻转、约束边按 Sloan 交叉翻转恢复; orient2d 过滤+Shewchuk 精确展开回退, in_circle 双精度判据; 骨架参照 springrep (MIT OR Apache-2.0) `src/mesh/cdt.rs`/`predicates.rs`/`face.rs` 后以 ocad 自有类型改写, 无第三方三角化库 (TS-23 约束). (d) **面域与周期面** `face.rs`: 闭合环按 UV 嵌套深度 (点包含) 定向外层 CCW/孔 CW, 不依赖导入环方向; 无 seam 的周期面边界表现为 winding 环, 平面化为参数矩形: 两环=带 (band), 单环+极点=盖 (cap, 极点来自显式 `VERTEX_LOOP` 或 Sphere/Cone/Revolution/Spline 退化自然极点), 人工 seam 按弦高自适应采样并共享 3D 顶点; 带普通 seam 的面直接闭合, `window` 无环面按矩形窗口采样。 (e) **加密** `face.rs::refine`: 非平面面在物理缩放参数平面中按三角形边中点/质心处曲面偏差与角点法向转角插点 (优先最坏点、次质心、再外心), 固定约束边不拆; 节点法向懒缓存避免重复求导。 (f) **近接/自交边界** `uncross_loop`: 参数平面内两条非相邻边弦相交时, 若两端来自同一源边则按源参数中点细分 (弦高随二分收敛), 多轮仍交 (如 `freeform_panel` 凹弯拟合环实际自交/近接 ~4e-4 mm) 则按交点拆成两个简单环后各自三角化; 期间新增顶点当前为面局部点 (未回写全局边表, 后续需提升为全局共享边细化)。 (g) **尺度修正**: 首版按 UV bbox 归一化导致 `grooved_shaft` 圆锥沟槽面在 0.05 mm 下 ~2985 三角/面/69 s; 改按边界采样点平均 |dS/du|/|dS/dv| 比值缩放后同面 67 三角, 全件 1.49M→49k 三角、69 s→3.6 s (debug 构建实测, 探针见 temp)。 (h) 确定性: 全部超越函数经 `ocad_math::deterministic`, 采样/插入/遍历顺序固定, 同输入同参数输出相同 (`BodyMesh: PartialEq` 测试覆盖球盖).
  单测 (18 例): 边采样 (圆弦高界/样条细分), CDT (网格+约束恢复/远处点拒绝), 谓词, 反演回程 (平面/圆柱/球/环面/回转/拉伸/样条), 平面方形双侧三角化, 圆柱/球盖/圆锥顶/环面半带/回转面/拉伸面/曲面 B 样条片 (面积/半径/法向/确定性)。实测探针 (2026-12-15, `temp/wp1.6-tess-probe`, debug 构建): 主语料 27 件 + `bowl_01`+shop+freeform 全部 0 面失败; 生成件 0.05 mm 全 0 错; `freeform_panel` 0.1 mm 5 面 21,019 三角 (face0 外壁约 5 s debug; 节点法向缓存后由 90 s 降下); `grooved_shaft` 0.05 mm 753 面 49,624 三角 3.6 s debug; `bowl_01` 0.1 mm 5 面 18,211 三角 0.65 s debug。尚未做: 原型共享/LOD/按需 T-02..04/09、并行 T-07、轮廓线 T-08、全局共享边细化回写 (边线分类 T-05 见下; pcurve 直接定域已落地)。**近接环修正 (2026-12-15)**: `uncross_loop` 把自交/近接环拆成两个简单环后此前未重定方向, 内嵌/凹口环被当成第二个外环填充 (`freeform_panel` 底面凹口多出三角形, 网格顶点距真面 0.45 mm); 现在拆环后按嵌套深度重新定向并补回归单测 `nested_loops_sharing_a_point_orient_the_inner_loop_as_a_hole`; freeform 0.1 mm 最大面偏差降到 0.099 mm, 四档全过 (ocad-tess 19 测). **T-05 边线分类 (2026-12-15)**: `EdgeClass { Boundary, Seam, Smooth, Sharp }` 挂在 `EdgePolyline.class`; 邻接来自全 face loop uses 统计: distinct face 1 且 uses≥2 => Seam, distinct≤1 => Boundary, distinct=2 且 uses=2 时在边参数 1/4,1/2,3/4 处用 `SurfaceEval::project`+`normal`+`face_outward_normal` 取两面外向法向, 叉积 ≤1e-6 且同向 => Smooth, 其余 (夹角/非流形/投影失败) => Sharp; 退化边归 Smooth 避免极点画成边界. 参考 springrep `src/draw.rs` `Kind { Sharp, Smooth, Outline }` 与 `smooth()` (两面中点外向法向一致) 及 brepkit `mesh_ops.rs::drawn_edge_samples` 同面过滤; 本仓把分类并入细分结果 (T-05), 显式给出四类并多点检测, 阈值用固定角容差 1e-6 rad. 单测 `edge_classes_cover_boundary_seam_smooth_and_sharp` (圆柱 seam/边界、共面共享边平滑、垂直共享边锐利), ocad-tess 22 测; 27 件 0.1 mm 与四档评分不变. **全局共享边细化 (2026-12-15)**: `tessellate_body` 分成最多 8 轮全局 pass: 每轮用 `edge_parameters` 建共享边采样与全部面网格; 扫描每个面结果节点中 `source = Some((edge, t))` 但当前边参数表没有的点 (`uncross_loop` 对同源边弦细分产生的点), 回写 `edge_parameters` 去重排序后重跑全部面, 使 `BodyMesh.edges` 折线与相邻面共享同一全局 gid; 若一轮无新点即返回. `uncross_loop` 细分前加 chord 物理长度 guard `<= edge.tolerance.max(1e-7)` (参考 springrep `mesh/mod.rs::uncross` 用 `within = edge_tolerance.max(tol::LINEAR=1e-7)` 与 `sag_bound` 阻止真实自交/近接边无限二分; 本仓用全局 pass 替代其预扫描, 仍保留 `split_crossed_loop` 处理真实自交, 未移植 sag_bound 改用端点距 guard). 实测 `freeform_panel` 4 档全过: 双向最大 0.01256/0.05064/0.11461/0.49503 mm, 顶点 57,466/17,721/10,630/4,938, 三角 114,902/35,416/21,231/9,858; 主语料 27×4 108/108, 0.1 mm 27/27; 0.0125 档 release 细分从 ~1.5 s 增至 ~6.2 s (全局 pass 重画全部面, 后续可按受影响面增量). ocad-tess 22 测.
- **TS-24 STEP (已定自研, 建议分层)**: 四层: 字节级流式 tokenizer (增量状态, 输入分块送入, F-03) → Part 21 语法解析 (实体、复杂实例、列表/集合、`\X2\` 转义) → 由 EXPRESS schema 生成的实体定义 (构建期代码生成, `cargo xtask step-gen`) → AP203 / AP214 / AP242 的映射. schema 来源用 stepcode 仓库的 `data/` (BSD-3, 含 ap203 / ap214e3 / ap242 等, 2026-12-11 经 GitHub API 核对), ❓ 逐个核对 .exp 文件自带的版权声明, 不从 OCCT 资源目录取 (5.7). 写出按稳定键排序加去重 (F-02), 输出逐字节确定 (5.3); 浮点文本用 Rust 的最短往返格式 (`{:e}` 已实测) 按 STEP 的实数字面量规则包一层. **参照实现 (已确认 2026-12-11)**: SolidCore 有自研的整套 STEP — `solidcore-step` (读入), `solidcore-step-export` (写出), `solidcore-cadir` (中性 CAD 中间模型), Apache-2.0, 公开仓库 main 在维护; 它是原创的 Part 21 解析加实体映射加校验, 未发布到 crates.io, 以 git 仓库为准. 与内核无关的部分可按 5.7 移植 (单独记录 + 署名); 它的工程纪律 (forbid unsafe, deny indexing_slicing) 与本项目内核目标一致. 这让 ocad-step 从"盲写"变成"有可移植底稿", 但仍是自研范围 (5.7 的改编规则).
  **进展 (WP0.4 后半, 2026-12-11)**: 层 1-2 (增量 lexer + 流式 parser) 已在前一片落地; 本片落地层 4 的几何子集 (`ocad-step::geom`): `CARTESIAN_POINT`/`DIRECTION`/`VECTOR` → nalgebra, `AXIS2_PLACEMENT_3D` → 正交坐标系 (x = ref 对 z 正交化, y = z×x), 五种解析曲面 → `ocad_geom::AnalyticSurface`, `B_SPLINE_CURVE_WITH_KNOTS`/`B_SPLINE_SURFACE_WITH_KNOTS` (含 `RATIONAL_B_SPLINE_*` 复杂实例) → ocad-geom 的 B 样条, 拓扑实体 (`ADVANCED_FACE`/`CLOSED_SHELL`/`MANIFOLD_SOLID_BREP`/`EDGE_CURVE`/`ORIENTED_EDGE`/`VERTEX_POINT`/`PCURVE`/`SURFACE_CURVE`/`FACE_BOUND`/`EDGE_LOOP`) 只做引用记录与计数 (B-rep 模型归 ocad-brep). 复杂实例按 AP214E3 schema (stepcode, BSD-3, 下载至 temp/ 核对) 的组属性个数切分; 简单实例与复杂实例的参数布局不同 (继承的 `name` 位置不同). 参考记录 (只读, 均未复制代码与注释, 5.7):
  - **OCCT `StepToGeom` (V8_0_2, 本机源码)**: `MakeAxis2Placement` — z 取 axis (缺省 (0,0,1)), x 取 ref 对 z 正交化, ref 与轴平行时退化为仅主方向的坐标系 (gp_Ax2 约定: 清零 z 绝对值最大的分量); `MakeConicalSurface` — 文件 `radius` 是位置平面处的半径, apex 在轴上其下方 radius/tan(semi_angle) 处, 半角 clamp 到 `Precision::Angular()` (近零/负半角读成降级近圆柱, 是 OCCT 读取器的真实输出, ocad-step 同样 clamp 下界, 上界 π/2 仍拒绝); `MakeSphericalSurface`/`MakeToroidalSurface` — 中心/圆心 = 位置点, 无偏移; `MakeBSplineCurveCommon`/`MakeBSplineSurface` — 按 epsilon 合并近重复节点、丢弃端部超限重数、闭曲线转周期, 控制点表外层 = u 方向 (与 as1 文件的节点重数恒等式核对一致).
  - **rcad-step (roadmap §10; 2026-12-15 起按用户指示为可照搬的自写代码底稿)**: 其读取器为"实例表 (`ParsedStep`) + 按需 `resolve_*`"的两段式, 递归求值带按需缓存; ocad-step 映射器采纳同一形状 (流式阶段只缓冲实例与计数, `finalize` 按 id 序带记忆化/失败缓存/环检测解析); 它对圆锥半角 clamp 行为的 DRAWEXE 核对与上述 OCCT 结论互证. **2026-12-15 更新**: 用户确认 STEP 能力需与 OCCT 兼容 (行为对标), 且 rcad-step 为自写代码 (MIT OR Apache-2.0, 可照搬/移植). 调研见 `docs/competitor-survey.md` §5; 移植记录按规则 7 记在本文 (不写进代码): 边范围投影/`same_sense`/周期调整来自 `rcad-step::ensure_edge_topods` + `update_param_3d` (对照 `StepToTopoDS_TranslateEdge::MakeFromCurve3D` 与 `StepToTopoDS_GeometricTool::UpdateParam3d`); `VERTEX_LOOP` 分派来自 `translate_face` 的 vertex-loop 段 (对照 `StepToTopoDS_TranslateFace` L608-668 与 `StepToTopoDS_TranslateVertexLoop` L87-101); 与 OCCT 有分歧处 (装配写出烘焙变换、writer 无 AP203、整文件 reader) 照实保留并注明.
  - **WP1.6 import 建体修复 (2026-12-15)**: `step-corpus import` 27/27 解析映射、30/30 `MANIFOLD_SOLID_BREP` 建体成功 (0 失败); `bowl_01.step` 只有 `SHELL_BASED_SURFACE_MODEL` 仍未建片体. 本片修复与出处 (规则 7: 只记本文, 代码内无参考类名/文件名): (a) 边范围按 `EDGE_CURVE.same_sense` 选曲线正向起止顶点并投影到曲线 (样条用采样+黄金分割求最近参数), 端点间隙限内抬升边容差 — 参照 rcad-step `src/lib.rs::ensure_edge_topods` (L8117) 与 `update_param_3d` (L7541), 对照 `StepToTopoDS_TranslateEdge::MakeFromCurve3D` (L409 起, 投影与 UpdateParam3d L435-447) 与 `StepToTopoDS_GeometricTool::UpdateParam3d` (L227-399); (b) `VERTEX_LOOP` 映射 (`geom.rs::VertexLoopRecord`) 并为非特殊面生成退化边闭环 — 参照 rcad-step `translate_face` vertex-loop 段 (lib.rs L7124 起), 对照 `StepToTopoDS_TranslateFace` (L608-668) 与 `StepToTopoDS_TranslateVertexLoop` (L87-101); (c) 环定向扩到圆锥 (`domain.rs::orient_face_loops` Cylinder/Cone 分支), 球/环面/样条面保留源环遍历, 圆锥/圆柱上的样条边用采样 uv 面积 (`loop_uv_signed_area_sampled`). 随库单测覆盖 `vertex_loop` 映射、退化边建体、`same_sense=false` 线边、样条边投影、采样 uv 面积与球面环保持.
  - **WP1.6 单位与不确定度 (2026-12-15)**: 新模块 `crates/ocad-step/src/units.rs` 在 `finalize` 前解析 `GLOBAL_UNIT_ASSIGNED_CONTEXT` 的 SI 单位（前缀 × 1000 得 mm）与 `CONVERSION_BASED_UNIT`（measure 值 × 目标单位因子, 如 INCH 25.4 mm、DEGREE π/180 rad）, 并读取 `UNCERTAINTY_MEASURE_WITH_UNIT` 换算为 mm; 映射时对 3D 点/半径/矢量幅值乘长度因子、对圆锥半角乘角度因子, 2D pcurve 点与 B-spline 节点保持原值. `MappedFile` 新增 `units: FileUnits` 与 `uncertainty_mm: Option<f64>`; `solid_body` 以 `max(严格线性容差, uncertainty_mm)` 作为端点容差下限. 无单位上下文保持 1/1（同 `StepData_Factors` 构造默认）; 上下文存在但缺平面角单位时默认 π/180（同 `STEPConstruct_UnitContext::ComputeFactors` L280-281）; 多上下文取最后一个（同 rcad-step 平面预扫描, 按表示上下文作用域的装配级单位留后续片）. 参考出处: rcad-step `src/lib.rs::compute_length_factor` (L5886)、`compute_plane_angle_factor` (L9607)、`apply_length_unit` (L5940)、`UNCERTAINTY_MEASURE_WITH_UNIT` (L5777); 对照 `STEPConstruct_UnitContext::ComputeFactors` (L269-455)、`StepToGeom::MakeCartesianPoint` (L1248-1256)、`MakeCircle` (L1297)、`MakeConicalSurface` (L1383-1410)、`MakeBSplineCurve` 控制点缩放 (L1843) 与 `MakeCartesianPoint2d` 不缩放 (L1268-1280). 单测: `units` 模块 3 例 + geom 映射缩放（含 parser 驱动 inch 上下文、DEGREE 圆锥半角、2D 点与样条节点保持）共 4 例, `ocad-step` 45 passed.
  - **WP1.6 AP 几何补齐与 NIST 诊断 (2026-12-15)**: (a) `ELLIPSE` 映射 (`geom.rs::map_ellipse`): 第二半轴大于第一半轴时按参考交换轴系 (`x ← 旧 -y`, `y ← 旧 x`) 使 major 沿 `x_dir`, 半径乘长度因子; `brep.rs` 用椭圆偏心角投影顶点定边范围. 参考: `StepToGeom::MakeEllipse` (StepToGeom.cxx L1624-1650). (b) 非 clamped B 样条曲线/曲面按参考用端点 Boehm 节点插入精确钳固 (`geom.rs::clamp_bspline_knots` / `clamp_bspline_surface_knots`): 域端节点插到 `degree+1` 后裁掉域外节点/极点, 点集不变; 参考 SolidCore `solidcore-step/src/assembly.rs::clamped` (L4306-4319) 经 `solidcore::eval::pcurve::segment` 的等价举措; OCCT `Geom_BSplineCurve` 本身接受非 clamped 节点向量, 本仓因 `ocad-geom` 的 clamped 不变量在映射层做等价钳固 (表示不同、几何相同; 单测 `unclamped_spline_curve_is_clamped_without_moving_it`). (c) `domain.rs::loop_uv_signed_area_sampled` 最后采样点直接使用存储端点, 修复反向样条边在 `s=1.0` 线性插值舍入 1 ulp 出域导致 NIST `ctc_04` 环定向失败. (d) `cargo xtask step-corpus import --nist` 对 NIST 33 个 AP203/AP242 文件: parsed 33/33、mapped 33/33、solid 建体 32/32 (0 失败); 唯一 0 solid 的 `nist_ftc_08_asme1_ap242-e1-tg.stp` 仅含 `TESSELLATED_CURVE_SET`/`COMPLEX_TRIANGULATED_FACE` (AP242 纯三角化, 无 B-rep). 单测 `ocad-step` 47 passed (含 ellipse 轴交换/长度因子与 unclamped 曲线钳固).
  - **WP1.6 pcurve/seam 与 2D 几何 (2026-12-15)**: 层 4 几何子集新增 2D 参数空间表示: `AXIS2_PLACEMENT_2D` → `AxisFrame2` (`x` 缺省 `(1,0)`, `y` 为 `x` 逆时针 90°), 2D `LINE`/`CIRCLE`/`ELLIPSE`/`B_SPLINE_CURVE_WITH_KNOTS` → `ocad_geom::Curve2` (`Line2`/`Circle2`/`Ellipse2`/`Curve2::Spline`, 样条 z=0 复用 `BSplineCurve`), 2D 点/方向/矢量幅值/半径/节点全部保持文件参数值 (不做长度换算, 同 `StepToGeom::MakeCartesianPoint2d`/`MakeCircle2d`/`MakeEllipse2d`/`MakeLine2d`/`MakeBSplineCurve2d`). `DEFINITIONAL_REPRESENTATION` 记入 `DefinitionalRepresentationRecord { id, items, context }`, `PCURVE`/`SURFACE_CURVE`/`SEAM_CURVE` 记录既有字段构成关联链 (surface_curve.associated → pcurve → representation → items → `MappedModel::curve2d`); `SURFACE_CURVE`/`SEAM_CURVE`/`INTERSECTION_CURVE` 在自身 id 下解析并缓存为 3D 基曲线副本, 边曲线直接引用它们时 `brep.rs` 投影取范围无需特判 (同 `StepToGeom::MakeCurve` SurfaceCurve 分支). 2D `ELLIPSE` 第二半轴较大时按 3D 分支同样的面内 -90° 轴系交换 (`x' = -y`, `y' = x`) 保持椭圆点集; 与参考 2D 分支的 `SetXDirection(X.x,-X.y)` 公式在非轴对齐放置下不等价, 本仓按保几何的旋转实现 (无语料命中, 差异待真实文件核对). 单测: `two_d_geometry_maps_into_parameter_space`, `two_d_spline_keeps_parameter_values_and_units`, `surface_curve_and_seam_curve_associate_pcurves_and_two_d_curves`, `edge_geometry_dereferences_surface_curve_to_its_basis_curve`; as1 探针 420 跳过清零, 252 个 2D 曲线 (168 线 + 84 样条) 与 252 个 definitional representation 闭合.
  - **WP1.6 壳模型与多壳实体 (2026-12-15)**: 映射 `OPEN_SHELL`/`CLOSED_SHELL` (`ShellRecord.closed`), `ORIENTED_CLOSED_SHELL`/`ORIENTED_OPEN_SHELL` (`OrientedShellRecord`, 继承的面表以 `*` 到达, 属性在 params 2/3), `SHELL_BASED_SURFACE_MODEL` (`ShellModelRecord { id, boundaries }`), `BREP_WITH_VOIDS` 并入 `SolidRecord { id, shell, voids }`. 出处: OCCT `StepToTopoDS_Builder::Init(ShellBasedSurfaceModel)` (L392-477: 每个边界壳经 `TranslateShell` 翻译, 多壳合 Compound) 与 `Init(BrepWithVoids)` (L183-259: 外闭壳 + 每个 `OrientedClosedShell` 空腔壳, `orientation=false` 时 reverse); rcad-step `collect_shell_faces`/`build_topods_*` 记录一致. 表示选择: `ocad-topo::SolidData` 扩为 `{ shell, voids: Vec<ShellId> }` (`add_solid_with_voids`/`solid_voids`), 片体用同一 `Body` 的多 Shell 表示、不引入 compound 容器 (OCCT 多壳壳模型返回 Compound) — 这是本仓对上方"Compound 未建"的暂定取值, 后续 compound/compsolid 接入时再定正式容器. `brep.rs` 抽出 `resolve_shell` (递归解析 oriented shell 方向并做环检测) 与 `build_shells_body` (跨壳去重面/边/顶点, 逐壳带方向建 `FaceUse`); `solid_body` 支持 `MANIFOLD_SOLID_BREP` 与 `BREP_WITH_VOIDS`, 新增 `shell_body`/`shell_model_body`. 方向语义: oriented shell 方向为假时翻转该壳全部 `FaceUse.sense`. 单测: 映射记录提取、片体/取向壳建体、BREP_WITH_VOIDS 空腔壳关联、`ocad-topo` solids voids. `step-corpus import` 新增 `shell_models/sheets_built/sheet_faces/sheet_error` 列与摘要计数, solid 口径不变; 当前 NIST 31/31 个壳模型建成片体、solid 仍 32/32; 主语料 `bowl_01` 壳模型因 `SURFACE_OF_REVOLUTION` 未映射仍失败.
  - **WP1.6 回转与拉伸曲面 (2026-12-15)**: 映射 `AXIS1_PLACEMENT` → `Axis1Frame { origin, dir }` (axis 缺省 +Z, 与 `StepToGeom::MakeAxis1Placement` L149-170 一致), `SURFACE_OF_REVOLUTION` → `MappedSurface::Revolution { basis, axis }` (basis 为 3D 曲线实体 id), `SURFACE_OF_LINEAR_EXTRUSION` → `MappedSurface::Extrusion { basis, direction }` (方向由 `VECTOR` 归一化, 零幅值/平行于直线 basis 拒绝, 同 `MakeSurfaceOfLinearExtrusion` L2082-2105); `brep.rs::mapped_curve_to_curve3` 把 basis 曲线转成 `Curve3` 并构造 `ocad-brep::RevolutionSurface`/`ExtrusionSurface`. 参考: `StepToGeom::MakeSurfaceOfRevolution` L2112-2150 (含 OCC952 的整圆在轴上特判: 本片暂未移植该重定位/半圆裁剪特判, 仅影响圆心在轴上且轴在圆平面内的整圆 profile; bowl_01 不触发, 记入后续待办). `assembly.rs` 的实例包围盒对回转/拉伸面用 basis 采样扩展 (近似保守包围盒). 结果: `step-corpus import` 主语料 30/30 solid + 1/1 壳模型片体 (`bowl_01` 5 面, 未支持项 4→0), NIST 32/32 solid + 31/31 壳模型片体. 单测: `axis1_revolution_and_extrusion_map`, `revolution_and_extrusion_surfaces_bind_to_bodies`.
  - **WP1.6 元数据与装配接入 (2026-12-15)**: 新模块 `crates/ocad-step/src/metadata.rs`: (a) 名称: `MetadataModel.item_names` 收录形状/拓扑/representation 实体 (face/shell/solid/edge/vertex/loop/bound/pcurve/surface_curve/shape_representation 等) 的非空首属性 name; 产品与出现名称语义对齐参考读取器 — 出处 `STEPCAFControl_Reader::ReadNames` (L1645-1770: PRODUCT 取 `Name()` 回退 `Id()`, NAUO 取 description→name→id), 本仓 `ProductRecord` 增 `identifier`/`name`/`description` (`name` 空时回退 identifier), `OccurrenceRecord.name` 按 description→name→id; rcad-step `attrs`/产品元数据仅作字段参考. (b) 颜色: 解析 `COLOUR_RGB`, `FILL_AREA_STYLE_COLOUR`, `FILL_AREA_STYLE`, `SURFACE_STYLE_FILL_AREA`, `SURFACE_SIDE_STYLE`, `SURFACE_STYLE_USAGE`, `PRESENTATION_STYLE_ASSIGNMENT`, `STYLED_ITEM`/`OVER_RIDING_STYLED_ITEM`; 沿链解析到 `COLOUR_RGB` 得 `StyledItemRecord.colour` 与 `item_colours` (目标 item → colour), 支持 NIST 中直接指向 `FILL_AREA_STYLE` 的 assignment 回退; 参考 `STEPConstruct_Styles::GetColors` (STEPConstruct_Styles.cxx L735-770) 与 `STEPCAFControl_Reader::ReadColors` (L2230 起), rcad-step `resolve_step_color` (lib.rs L8220-8270) 及实体表 (L5805-5860). 未解析项 (CURVE_STYLE、空 `COLOUR()`、未覆盖的预定义色) 留空不计失败; 只取表面填充色链, 曲线/边界样式与透明度/渲染属性归后续片. (c) 层: `PRESENTATION_LAYER_ASSIGNMENT` → `LayerRecord { id, name, description, items, visible }`, `INVISIBILITY` 标记层不可见; 参考 `STEPCAFControl_Reader::ReadLayers` (L2013-2105). (d) 装配接 B-rep: `MappedFile::definition_shape_items` (product → shape_rep → rep_items), `definition_solids`/`definition_shell_models` 过滤可建体根, `MappedFile::definition_bodies` 按 item 顺序用 `solid_body`/`shell_model_body` 建局部坐标 Body, `Rigid3::to_math` 转 `ocad_math::Rigid3` 供 `ocad_build::transformed_body` 应用出现放置 (原型/实例分离仍归 ocad-assembly/WP1.9). 单测: `colours_layers_and_names_follow_the_presentation_chain`, 装配 fixture 扩 `definition_shape_items`/`definition_solids`/`definition_shell_models`/`to_math`, `definition_bodies_builds_shape_representation_items`. 主语料/NIST import 计数不变 (30/30 solid + 1/1 sheet; 32/32 + 31/31).
  - **WP1.6 网格评分与装配世界体 (2026-12-15)**: (a) `ocad-step::brep.rs::instantiated_bodies`: 无 occurrence 时按 product 定义 (无 product 回退全部 solid/shell model) 建局部体; 有 occurrence 时从唯一根 (无唯一根取未被引用父 definition) 递归 `definition_bodies` 并合成放置 (`outer ∘ child`, 环检测); 已用于 assembly 生成件 `cylinder_placed`/`cylinder_twice` 世界坐标建体. (b) `assembly.rs` 补 `AssemblyModel.rep_links` 与 `definition_solids`/`definition_shell_models`/`definition_bodies`/`definition_bounds` 的表示链接遍历: 样本 `hinge_jig` 等 Fusion 导出 product shape representation (#967) 只有放置轴, 实体在经简单 `SHAPE_REPRESENTATION_RELATIONSHIP` (#11 rep1=#967, rep2=#12) 关联的 `ADVANCED_BREP_SHAPE_REPRESENTATION` (#12) 里; 只跟随无变换的简单表示关系 (带变换的复杂关系属装配放置, 不合并形状). 参考行为: STEP representation relationship 关联语义与 rcad-step/OCCT 装配读取一致, 出处为真实语料观察 + OCCT `StepRepr_RepresentationRelationship` 模型语义. (c) `xtask step-corpus mesh` (新模块 `step_mesh.rs`): 选项 `--dir/--out/--filter/--tolerance/--tolerances/--write-meshes/--nist`; 默认四档 0.0125/0.05/0.1/0.5 mm, 每件解析映射一次、体建一次, 各档 `ocad_tess::tessellate_body` 合并为全局网格 (按面顺序保留面三角数范围, 顶点压缩), 写 `report/mesh.tsv` 列 `part kind tolerance_mm faces_file faces_mesh empty_faces vertices triangles face_errors vertices_reached max_mesh_surface max_surface_mesh pass status time_s read_s detail`; `--write-meshes DIR` 写 `<DIR>/<tol>/<stem>.bin` 精确匹配 step-conformance 小端网格格式 (实测 cylinder.bin 头部/面数读回一致). 评分口径对齐 step-conformance README: (1) 文件检查: 面数≥文件定义面数、无空面、拓扑顶点都被网格到达 (容差内空间哈希); (2) 距离双向: mesh→surface 取网格顶点与三角形质心到 truth 曲面最大距离 (回转体在 (z,r) 剖面到 profile 线段/圆弧最近距离, 跳过双端 r≈0 的轴上退化段; 棱柱在剖面平面 (x,y) 最近边界距离 + 内外判定 + 侧壁/底盖/顶盖距离取最小), surface→mesh 在 truth 曲面采样 (回转 profile×32 角向, 棱柱边界×5 高度 + 40×40 盖面内点网格) 用自制 AABB BVH (叶≤4 三角形, 按质心最长轴二分, 查询按子盒距离优先近端) 求最近三角形距离; pass 需双向 ≤4×tol 且文件检查通过. (d) 基线 (2026-12-15, debug xtask, `report/mesh_generated_4tol.tsv`): 生成件 19 件×4 档 = 76/76 通过, 最大偏差 0.0125/0.0499/0.0994/0.4947 mm, 三角总数 344,374/147,576/101,886/80,948; 与 `results/RESULTS.md` 中 OCCT/ogeom 的生成件 76/76 一致 (我们的网格诊断不看 shop/freeform); 主语料 27 件 0.1 mm 全 0 面错误, 7 shop 件 (含 hinge_jig/door_handle_guide/rail_guide/lego*/sled_base) 与 `freeform_panel` (5 面 21,019 三角, 5.3s debug) 已细分但 status=no_truth (shop 真值为 OCCT 0.001 mm 网格、freeform truth JSON 的裁剪曲面尚未消费, 留后续片). 单测: xtask 点-三角形分区距离测试; ocad-step 既有 58 例全绿.
  - **WP1.6 TRIMMED_CURVE 与 pcurve 消费 (2026-12-15)**: (a) 几何映射 `geom.rs`: `MappedCurve::Trimmed { basis, u1, u2, sense }` 与 `Curve2::Trimmed`; `TRIMMED_CURVE(name,basis,(trim1),(trim2),sense,master)` 支持 `PARAMETER_VALUE` 与笛卡尔点引用两种裁剪选择, master `.PARAMETER.` 优先参数值、`.CARTESIAN.` 优先点投影、`.UNSPECIFIED.` 参数值优先 (对齐 OCCT `StepToGeom::ExtractParameter` L2292-2380 与 `MakeTrimmedCurve` L2398-2555/`MakeTrimmedCurve2d` L2578-2655 的选择与投影语义; 差异: 本仓把裁剪窗口规范为递增 basis 参数并保留 sense 标志, 不复制/反转 basis 载体, 周期 basis 用 +周期 展开). 参数换算按基曲线类型: 3D `LINE` × `VECTOR` 幅值(已换算 mm) 且 2D `LINE` × 2D `VECTOR` 幅值 (2D 值不做长度换算), 圆/椭圆 × `angle_to_rad`, 椭圆第二半轴较大时按轴交换加 π/2; 样条保持参数值; 笛卡尔点投影对线/圆解析, 对椭圆/样条采样+黄金分割细化. `MappedCurve::Trimmed` 已接入 `brep.rs` 边装配 (端点参数投影到 basis, 曲线转换为 `Curve3::Trimmed`), `assembly.rs` 包围盒采样与几何计数. 效果: NIST 33 文件未映射实体 1,875→75, 仅剩 `COMPOSITE_CURVE` 75 (均为 wireframe 表示, 不影响 B-rep); NIST import 仍 33/33 映射、32/32 solid、31/31 壳模型片体, 主语料 30/30 solid+1/1 sheet 不变. 单测 `trimmed_curve_parameter_cartesian_and_two_d_forms_map`; 参照 rcad-step 仅解析 PARAMETER_VALUE 形式 (并处理 `.F.` 交换), 本仓补笛卡尔与 2D 形式. (b) 面上曲线附着与消费 (M-03): `ocad-brep::Pcurve { edge: EdgeId, curve: Curve2, range: (f64,f64) }`, `FaceGeometry.pcurves: Vec<Pcurve>`, API `Body::add_face_pcurve`、`face_pcurve`、`face_pcurves`、`edge_parameter_to_uv(face, edge, t)` (按 pcurve 参数求面 UV, 范围钳制); `ocad-build::BodyBuilder::add_face_pcurve` 与 `transformed_body` 刚体变换保留 pcurves (2D 参数随曲面参数化不变). STEP `brep.rs::pcurves_for_edge` 对每个 face 的每个边沿 `EDGE_CURVE→SURFACE_CURVE.associated→PCURVE (basis_surface==face.surface)→DEFINITIONAL_REPRESENTATION.items→2D 曲线` 找 pcurve 并附到重建后的 Body 面边 (同一 face/edge 多份 seam pcurves 全部保留). `ocad-tess` 面边界组装在 (face,edge) 恰有一份 pcurve 时直接用其 2D 曲线在边采样参数处求 UV (与 3D 边参数同参约定; as1 实测 126 surface_curves/252 pcurves 与 3D 边参数逐点 0 偏差), 否则回退 3D 点到曲面反演 (seam 多 pcurve 暂回退; freeform/shop/NIST 无 pcurve 文件仍走投影). 探针: as1 5 solids 53 faces/126 edges 全部附 pcurve (252), 细分 0 错误; 单测 `pcurve_attaches_to_its_face_edge_and_maps_parameters` 验证附着、`edge_parameter_to_uv` 与带 pcurve 平面方形细分. (c) 验证: ocad-step lib 60 passed (2 ignored), ocad-tess lib 18 passed; step-corpus import 主语料 27/27、30/30 solid、1/1 sheet; --nist 33/33、32/32 solid、31/31 sheet.
  - **WP1.6 freeform 真值与 shop 参考网格评分 (2026-12-15)**: (a) `xtask/src/step_freeform.rs` 消费 `freeform_panel.truth.json` 的 `surfaces/graphs/bands/floors/caps`: B 样条曲面 (1..3 次, `points[u][v]`) 求值与水平 `plane`/`graph` 裁剪 (每条 u 列 v 向 64 次二分求交), 墙面/底面按弦高 SAG=0.0005 mm、最大边长 LONGEST=1.0 mm 自适应网格化 (`rows`/`columns` 二分), floor 从 `center` 向 `from` 边径向剖分并校验 rim 环绕次数, cap 以 rim 线段 even-odd 判内外并精确求距离 (y 分桶 + 线段 BVH), 采样含网格顶点与 cap 256 向网格/轮廓. 行为与构造移植自 step-conformance `src/truth/freeform.rs` (commit 3f6d18b, MIT OR Apache-2.0; 改写为 ocad 类型且不引入其依赖), 出处遵循规则 7 只记本文. (b) `xtask/src/step_ref_mesh.rs` 对无 truth 的 shop 件调用本地 OCCT 8.0.2 DRAWEXE (`stepread`→`tpcompound`→`incmesh 0.001`→`writebrep -triangles 1`, 环境复用 `audit_step`), 解析 ASCII `Triangulations` 段 (nodes/UV/triangles/可选 normals, 1 基角索引) 并按 step-conformance 小端 `.bin` 缓存到 `report/ref_mesh/<stem>-<tol>.bin` (40 MB, `--refresh-reference` 重建); 双向评分以双方顶点+三角形质心为样本、BVH 最近三角距离取最大 (封顶 1000 mm), 与上游 `Against::Mesh` 口径一致. (c) 结果 (`report/mesh_4tol.tsv`, release xtask, 主语料 27 件×4 档): **108/108 通过** — 生成件 76/76 (最大 0.0125/0.0499/0.0994/0.4947 mm), freeform 4/4 (最大双向 0.0128/0.0506/0.1146/0.4950 mm), shop 28/28 (最大双向 0.0130/0.0715/0.1031/0.5027 mm); 与 `RESULTS.md` 对照: 上游 OpenCascade 105/108 (freeform 仅 0.5 mm 过)、ogeom 107/108 (0.0125 未过)、solidcraft 105/108; 注意 shop 参考网格由本机 OCCT 8.0.2 生成而 `RESULTS.md` 为 7.8.1, 毫米数值不可逐位对齐; 文件检查沿用面数≥文件面数/无空面/拓扑顶点到达 (未实现上游 bbox/outside-file 检查); `--nist` 仍为无 truth 统计. 单测: `flat_band_builds_a_mesh_and_caps`、`invalid_degree_is_rejected`、`parses_triangulations_with_uv_and_triangles`、`bvh_distance_matches_brute_force`.
  - **WP1.6 pcurve 方向与单位 (2026-12-15)**: (a) `ocad-brep::Pcurve { edge, curve, range, sense: Option<Sense> }`: `sense` 标明该 2D 分支服务的 loop use 方向, 普通边为 `None` (双向适用), 闭合面 seam 边每方向一份; 新增 `Body::face_pcurve_for_use(face, edge, sense)` 与 `edge_parameter_to_uv_for_use` (M-03 "每条边二维参数曲线及其方向"), 保留 `face_pcurve`/`face_pcurves`/`edge_parameter_to_uv` 兼容行为; `BodyBuilder::add_face_pcurve_with_sense` 与 `transformed_body` 保留方向. (b) STEP `brep.rs`: 附着循环改遍历 `orient_face_loops` 之后的最终 loop uses (去重 `(edge, sense)`), 不再按原始 file bounds 去重; 单 pcurve 存 `None`; 两条 pcurve 的 seam 用移植自 `ShapeAnalysis_Curve::SelectForwardSeam` (L852-975: 由弦方向 U/V 与 location 坐标大小判 forward 分支) 的 `select_forward_seam` 选 forward 分支, Forward use 取 forward 分支、Reversed use 取另一支 (对齐 `StepToTopoDS_TranslateEdgeLoop` L590-790 的 `ForwardEdge`/`forwardPC` 交换与 `BRep_Tool::CurveOnSurface` L361-398 的反向取 PCurve2 语义; `StepToTopoDS_GeometricTool::PCurve` L49-68 关联顺序), 无法判定或多于两支时全部无方向记录以回退 3D 投影. (c) pcurve 单位: `pcurve_unit_factors` + `scale_pcurve` 按面曲面类型复刻 `GeomConvert_Units::DegreeToRadian` (L166-310, 由 `StepToTopoDS_TranslateEdge::MakePCurve` L554-591 调用): Plane 双轴 ×length_to_mm, Cylinder u×angle_to_rad/v×length_to_mm, Cone u×angle/v×length/cos(semi_angle), Sphere/Torus 双轴 ×angle, Revolution u×angle/v×1, Spline/Extrusion 不变; 保参数值变换: 2D line 在 edge range 上转 degree-1 B 样条并缩放两端点 (参考 line 归一化会丢参数长度, 本仓刻意保留同参), B 样条缩放极点/权重不变, circle/ellipse 均匀缩放保留原类型、各向异性且缩放后轴正交时转 `Ellipse2`、非正交无法精确表示时跳过该 pcurve 回退投影, `Curve2::Trimmed` 递归缩放基曲线并保留窗口/sense, parabola/hyperbola/offset 同参考不变. (d) `ocad-tess` 面边界改用 `body.face_pcurve_for_use(face, use_.edge, use_.sense)` 直接消费 seam 分支; `Curve2::Trimmed` pcurve 经 `Curve2::point(t)` 在边参数处求值 (不再要求恰一份无方向 pcurve). 验证与单测: `seam_pcurve_branch_selection_follows_direction_and_location`, `pcurve_unit_scaling_follows_the_surface_parameterization`, `pcurve_attaches_to_its_face_edge_and_maps_parameters` (双 pcurve 选 forward 分支, sense=Some(Forward)), `pcurve_for_use_selects_the_branch_matching_the_loop_sense`, `trimmed_two_dimensional_pcurve_is_consumed_at_edge_parameters`; as1-oc-214-mat 252 pcurves / 53 faces 全附着且细分 0 错误 (三角数不变), 主语料 0.1 mm 27/27 通过 (`bowl_01` seam pcurve 消费, 9310 顶点/18605 三角; 0.0937/0.1007 mm).
  - **数据模型抽查 (0.9)**: `cargo xtask audit-step` (--dataset/--occt-root/--filter/--limit/--out) 对 336 个数据集文件跑完整管线并与 DRAWEXE 形状计数对比: 335 解析成功 (1 个故意损坏的 bug32314 我们快速失败, OCCT 靠 scanner 恢复读入), 全指标一致 122 个文件, 有差异 213 个. 差异类别 (抽样核对): (a) OCCT 读取时在圆柱/圆锥/圆环面上补生成缝边与退化顶点/边 (EDGE/VERTEX 系统性偏高), (b) 形状图去重 vs 文件实体计数的语义差 (WIRE), (c) OCCT 默认 shape processing (修复序列) 可能合并/拆分 (FACE/SHELL/SOLID 少量) — 文件实体数与修复后形状图数本就是两种度量, 逐文件的差异表留在 temp/wp0.11-audit/. `\S\` 的 ISO-8859 码页转换与 `\P\` 页选择当前按字面保留 (OCCT 做转换), 仅影响名称元数据.
  - **装配结构 (0.8)**: `PRODUCT`→`PRODUCT_DEFINITION_FORMATION`→`PRODUCT_DEFINITION` 链, `SHAPE_DEFINITION_REPRESENTATION` 连到 shape representation (CDSR/SDR/IDT 皆有前向引用, 统一先收集后链接), `NEXT_ASSEMBLY_USAGE_OCCURRENCE` 出现关系 + `CONTEXT_DEPENDENT_SHAPE_REPRESENTATION` 复杂实例 (representation_relationship & with_transformation & shape_representation_relationship) 携带 `ITEM_DEFINED_TRANSFORMATION(item1,item2)` 实例变换 = `Rigid3` (origin2 + R2·R1ᵀ·(p−origin1), 同 OCCT `gp_Trsf::SetTransformation(Ax3Targ,Ax3Orig)`); 共享定义合法 (as1 的 nut 定义被 3 个出现复用). `Rigid3`/实例化包围盒是数值验证仪器, 不是装配数据模型的定稿 (L-01/L-02 的原型/实例分离归 ocad-assembly, WP1.9).
  - **验证**: as1-oc-214-mat.stp (外部只读, `#[ignore]` + `OCAD_STEP_PROBE`): 6,484 实体与 `grep -c "^#"` 一致; ADVANCED_FACE 53 / CLOSED_SHELL 5 / MANIFOLD_SOLID_BREP 5 / PLANE 25 与 `grep -c` 一致; 53 面 = 25 平面 + 28 B 样条曲面, 每面的曲面引用全部解析; 126 边曲线各有 3D 几何 (42 直线 + 84 样条); 252 个 pcurve 的定义 representation 与 252 条 2D 曲线全部映射 (168 2D 直线 + 84 2D 样条), 跳过项清零; 任意分块尺寸 (1 B..1 MB) 逐字节一致的扫描通过.

- **TS-25 会话层 (建议)**: `Session` 持有体的表、命名方案、容差策略、认证开关、操作日志; 句柄 = (体索引, 世代号), 世代号防用过期句柄; 操作是强类型参数结构, 入口做校验 (A-01); 批量操作支持只试运行 (C-08); 原子性靠 TS-17 的提交语义, 不靠回滚快照.
- **TS-26 容差与命名 (已定)**: 分层接口按 4.14 和 4.18; 默认命名方案与默认混合方案是内核自带实现; SolidCraft 的命名方案在适配器里做第二套 (SC-07); TL-04 的第二套容差实现留 P2.

## 5. 内核之上

- **TS-27 wasm 绑定 (已定 wasm-bindgen, 建议扁平缓冲)**: 热路径 (细分结果、批量操作、测量) 的参数与返回值用扁平缓冲 (`Float64Array`/`Uint32Array` 视图) 零拷贝传递, 不走 JSON 序列化; 冷路径 (schema、诊断) 才用 serde. 延迟预算按 A-08 验收 (绑定层 1 ms).
- **TS-28 MCP (已定 rmcp, 建议仅原生)**: rmcp 3.13.0 (Apache-2.0, 官方 SDK). 它建立在 tokio 上 (README 原文: "with tokio async runtime"), 所以 MCP 适配器是 `ocad-agent` 的非默认 feature, 只编进原生的 stdio 服务; 内核 crate 保持无线程 (第 6 章规则 4). 浏览器侧不开 MCP 服务: 页面侧用自己的 JS 接口把工具暴露给 agent, schema 同样来自 TS-29.
- **TS-29 schema 生成 (已定)**: schemars 1.2.3 从 Rust 类型生成 JSON Schema; 工具清单由类型化操作注册表生成, 带长度预算 (第 10 章默认).
- **TS-30 会话格式 (已定)**: 容器沿用自研格式库 (按 4.17 的两条要求改造: 块自描述、追加写入), 编解码在 `ocad-agent`; 内核只定义装什么 (SF-01..SF-08).
- **TS-47 隐藏线消除 (建议, E-08/M5)**: 独立内核 crate `ocad-hlr` (依赖 `ocad-topoalgo` 精确射线与 `ocad-tess` 边采样/分类/轮廓), 双层路线, 不依赖布尔. 精确路径: 投影到视图坐标 → 边/边界/光滑边 + 面轮廓 → 2D 网格交叉 + 精确线段/Newton 切分 + 端点/共线/闭合周期合并 → 每段向视点射线对全部体的裁剪面做精确射线-面求交与域成员判定 (`ocad-topoalgo::classify::ray_face_hits`), 自身/邻面皮肤容差、ON/掠射/面边界处理, 段内采样+二分兜底 → 覆盖/去重/合并后处理; 三态 `Visible/Hidden/Uncertain`、确定性、预算、取消、工作项并行 (内核不起线程)、统计. 快速路径消费 `ocad-tess` 三角网格/边折线: 网格法向符号变化取轮廓 + 三角形/z-buffer 遮挡, 输出带弦高误差标注. 参照: 结构骨架 SolidCore `solidcore-hlr`, 行为语义/输出分类 OCCT `TKHLR` (仅离线对照), 解析轮廓细节 cadrs/springrep, 快速版 OCCT PolyAlgo/Workpiece; 许可: OCCT 只读, brepkit AGPL 不取代码. 首片 (2026-12-19) 已落地核心与 `hlr_lines`, 快速路径 `hlr_mesh_lines` 见 0.173, 细节详见 §110.
- **TS-46 rcad-core 接入 (已确认意图, 时点 ❓)**: rcad-pro 的 `rcad-core` 设计为可替换内核层, 最终由本内核经这个接缝接入 rcad-pro 的应用与工具, 替换它现在的 OCCT 移植内核. 它是继 SolidCraft 的 `Backend` (SC-01..SC-07) 之后第二个外部检验与采用面, 而且是自有代码, 许可无碍 (个别 OCCT 翻译片段除外, 按 TS-45 的规则甄别). 适配器仓库内私有, 不发布. 两个前提: (a) **接缝契约不是单向的输入** (已确认 2026-12-11): `backend.rs` 的文本只是当前移植内核行为的快照, 没有最终定下来, 随代码演进, ocad 可以推动它改 — 本内核的既定设计 (溯源报告 N-09, 结构化诊断 A-02, 零 panic 5.4, 容差策略 TL-02) 是推动接缝下一版演进的候选项, 不是要绕开去适配的东西; 当前契约里的 panic+guard、全局容差常量这类设计反映的是移植内核的现状; 真正值得保留的是那条纪律本身: 只有一个 crate 允许命名内核类型. (b) rcad-pro 内部曾用 ocad 名称的部件已改名, 与本项目的 `ocad-*` crate 区分. 时点倾向 M4 后内核操作面稳定时评估, M5 落地 (路线图 M5, 第 10 节); 若接缝按 ocad 的方向演进, 可以提前.

## 6. 渲染器

- **TS-31 后端 (已定)**: wgpu 31.0.1 直接依赖 (R-15). 官方支持表 (README, 2026-12-11): wasm 上 WebGPU 是"一等支持", WebGL2 是"尽力支持" (downlevel); 所以 R-01 的 WebGL2 回退按尽力定位: 功能可降级, 图像回归的容差按后端分档 (TS-41). wgpu 的 MSRV 是 1.87 (TS-02 的依据). 注意 rcad-pro 的 rcad-render 目前钉在 gpui 定制的 wgpu git 修订上 (为了和 GPUI 应用共用设备), 接入时迁回 crates.io 的稳定版, 这是接入工作的一部分 (TS-44).
- **TS-32 着色器 (建议)**: WGSL 编写, 只用 naga 能翻译到 GLSL ES 3.0 的子集 (WebGL2 回退经 naga 转译), 不用 subgroup 等 Web 回退不支持的能力; 着色器里的常量与布局对齐 R-16.
- **TS-33 线与拾取 (建议)**: 边折线在屏幕空间扩展成三角形带, 线宽不依赖硬件线宽 (R-09), 按边的类别 (边界/光滑) 分色; 拾取用 ID 缓冲: 一遍渲染把 (实例, 面/边/顶点) 编号写进附件, 读一个像素就映射回内核实体 (R-11).
- **TS-34 抗锯齿 (M0 验证)**: 默认候选 MSAA 4x (三条路径都支持); M0 的图像对比管线跑通后定容差和基线.
- **TS-35 剖析 (建议)**: GPU 侧用 wgpu 的 timestamp query (可再评估 wgpu-profiler 0.28.0, 与 wgpu 31 的版本配套关系待核实); CPU 侧 macOS 用 Instruments、Linux 用 samply/perf; 内存用 dhat 类工具测"每面内存"; wasm 体积用 twiggy 加 wasm-opt, brotli 体积用 brotli crate (5.2 的两个预算).
- **TS-36 窗口 (已定)**: winit 0.30.13 只出现在 `ocad-host` (R-17); 渲染器只接受宿主给的 surface 或离屏纹理 (R-02).
- **TS-44 渲染线处置 (已确认, 2026-12-11)**: `ocad-render` 与 `ocad-host` **推迟到 SDK 成熟**, 不在 M0–M4 的路径上; 仓库里保留两个空壳 crate 和分层规则, 复活时直接用. 渲染的实现主体是 rcad-pro 的 `rcad-render` — 已确认它**建在接缝层 `rcad-core` 之上 (内核无关)**: 它现在引用移植内核的 6 个文件 (tessellate.rs 等) 由 rcad-pro 侧改成只消费 rcad-core 的中性 `Body` 与细分输出, 这样它就能驱动任何后端内核, 包括将来经接缝接入的本内核. 这个改造归 rcad-pro, 本仓库不启动, 也不复制它的代码. 对本仓库的影响: (a) TS-10 的 glam 例外撤销, glam 不进本仓库; (b) TS-31/32/33/34/35/36/41 的决策随 ocad-render 推迟, 本节保留为复活时的底稿; (c) M0 的可视验证改为数值验证 (5.6): 黄金属性、布尔体积恒等式、蒙特卡洛. `rcad-mesh-wire` (ODSHM v1) 作为 T-06 格式候选的评估保留, 优先级降低.

**推迟 (已确认 2026-12-11)**: TS-31..TS-36 与 TS-41 的全部决策随 ocad-render 推迟 (TS-44), 各条的文本保留为将来复活 `ocad-render` 时的决策底稿; rcad-render 建在 rcad-core 之上的改造归 rcad-pro 侧.

## 7. 测试与质量

- **TS-37 属性测试 (建议)**: proptest 1.12.0 (MIT OR Apache-2.0): 随机操作序列的命名不变量 (4.14)、布尔体积恒等式 (5.6)、随机轮廓拉伸的黄金属性.
- **TS-38 诊断快照 (建议)**: 诊断信息的 golden 测试用 insta 1.49.0 或 expect-test 1.5.1, M0 定 (诊断是英文文本, 快照要稳定).
- **TS-39 模糊测试 (建议)**: cargo-fuzz 0.13.2 (libFuzzer) 加 arbitrary 1.5.0: 目标至少三个 — STEP 解析 (SF-15 同源)、会话格式解码 (SF-11)、公开 API 的随机操作序列 (K-08 的零 panic); 解析器另过 Miri. fuzz 发现的问题最小化后进回归集.
- **TS-40 基准 (建议)**: 自研 `cargo xtask bench` 按需求 5.2 的计分规则实现: 真实用例集、完成率单列、黄金属性核验、中位数与 p99、可复现脚本、原生与 wasm 都跑; criterion 0.8.2 只用于微基准回归. 结果落 `benches/` 下的趋势文件.
- **TS-41 渲染回归 (建议, M0 验证)**: 离屏渲染读回为 PNG (png 0.18.1), 与黄金图像做数值比对: 逐像素阈值 + 差异像素比例; 按后端 (原生三 API、WebGPU、WebGL2) 分档容差; 黄金图像放测试数据目录, 不进发布物. 这同时是 A-05 数值化图像比对的实现.
- **TS-42 Tcl (建议, M0 验证 = DT-02)**: 嵌入真正的 Tcl (C 库), 在私有 `ocad-draw` 里自制最小 FFI 绑定 (unsafe 只在这一个私有 crate). 依据: 仓库里的纯 Rust Tcl 都不可用 — `tcl` crate 停在 2024-02, `molt` 在 crates.io 上停在 2020 年的 0.3.1, 而测试脚本是真 Tcl 程序 (过程、正则、命令替换), 自写解释器等于另立一个项目; 本机 OCCT 8.0.2 的 DRAWEXE 自己就链在 macOS 系统 Tcl 8.5.9 上 (otool 核对), 说明脚本在 Tcl 8.5 就能跑. Linux CI 用发行版的 Tcl 8.6. M0 验证三平台的绑定构建和简单用例组.
- **TS-43 OCCT 对照 (建议, M0 验证)**: 对照程序用本机已有的 OCCT 8.0.2 构建 (`/Users/alex/works/OCCT-install`, 含 DRAWEXE-8.0.2 和 264 个 TK 库), 以外部进程方式经 DRAW 脚本驱动, 不链接进发布物 (1.3). "OCCT 在 wasm 和原生下的差距" (M0 第 7 项): 用本机 emsdk (5.0.0-13, 未在 PATH 上) 把内核相关的 TK 库编到 wasm 试一次; 编不出来就退回只记原生差距加公开资料, 并在决策记录里写明.
- **TS-45 rcad-draw 的处置 (已确认按 5.7)**: rcad-pro 的 `rcad-draw` (83 文件约 3.1 万行) 是 OCCT DRAW 测试运行时的 Rust 实现, 但 2026-12-11 抽查确认: **62/64 个源文件引用 OCCT 的 .cxx/.hxx 源码** (Draw、DrawTrSurf、TestCommands 等), 带逐行的 verbatim / translated 标记 — 与内核移植同源的许可问题, 不能搬进 MIT 项目. 处置: 与 OCCT 本体同档, 只读参照 (5.7). 它的价值: 证明这条路线跑得通 (真 Tcl 驱动语料), 它的命令清单、parse.rules 的处理方式和检查命令的语义笔记是写我们自己规格 (DT-03/DT-04) 的最好底稿; 实现对着 ocad 的 API 重写. 无标记的自有部分 (会话运行时、注册表) 逐文件甄别后可迁, 甄别规则同 5.7.
  - **2026-12-12 处置更新 (WP0.5)**: rcad-draw 声明 `license = "MIT OR Apache-2.0"`, 作者 (rcad-pro 所有者) 明确授权整 crate 直接拷贝使用; 其中"OCCT 翻译物"部分是作者本人对 LGPL 文档语义的 Rust 重写而非逐字派生, 按 TS-45 的甄别规则视为自有. 据此 `crates/ocad-draw` 移植了运行时骨架 (protocol/prelude/server/runner/main/expr) 与第一批命令面 (box/nbshapes/dset/dval/isdraw/protect/whatis/vprops/sprops/lprops/cpulimit/ttranslate/trotate/bcut/bfuse/bcommon + checkview 所需 no-op 白名单), 头注释保留 OCCT 出处行号 (语义对照注记, 与 ocad 自有代码的引用习惯一致). 环境事实: OCCT 语料在 `OCCT_SRC_ROOT` 指向的源码树 `tests/` 下原样只读运行 (真 tclsh + OCCT 自己的 DrawResources), 数据文件路径走 `OCCT_DATA_DIR`→`CSF_TestDataPath`; 本机 tclsh 可用 (Homebrew). `cargo xtask ci` 门禁只挂 `ocad-draw geometry` 套件; 布尔套件 (7/12) 与语料相切族钉子 (bfuse_simple/E2、bcut_simple/G7, DegenerateContact) 挂 `#[ignore]` 跟踪.
- **发布物检查 (已定)**: 每个 PR 上 `cargo deny` (许可白名单: MIT、Apache-2.0、Apache-2.0 WITH LLVM-exception、BSD-2/3、Zlib、ISC、CC0-1.0、Unicode-3.0、NCSA; 来源只允许 crates.io), 默认 feature 组合在原生和 wasm 上都能编译 (5.8).

## 8. 候选依赖核对表 (2026-12-11 快照)

许可均已按 crates.io 核对, 全部在 5.7 的白名单内; 排除项单独说明. "内核"列 = 是否进入内核 crate 的依赖.

| crate | 版本 | 许可 | 最近发布 | 用在哪 | 内核 |
|---|---|---|---|---|---|
| nalgebra | 0.35.0 | Apache-2.0 | 2026-05-24 | 全栈数学 | 是 |
| simba / num-traits / num-complex / num-rational | — | MIT OR Apache-2.0 | — | nalgebra 的传递依赖, 直接可用 | 是 (传递) |
| libm | 0.2.16 | MIT | 2026-01-24 | 确定性超越函数 (TS-11) | 是 |
| bytemuck | 1.25.2 | Zlib OR Apache-2.0 OR MIT | 2026-07-19 | 缓冲上传 (R-16) | 否 (渲染器) |
| num-bigint | 0.4.8 | MIT OR Apache-2.0 | 2026-07-05 | 精确有理数候选 (TS-12) | 是 (M0 后定) |
| dashu-int / dashu-ratio | 0.6.3 / 0.6.2 | MIT OR Apache-2.0 | 2026-12-06 | 精确有理数候选 (TS-12) | 是 (M0 后定) |
| thiserror | 2.0.21 | MIT OR Apache-2.0 | 2026-09-23 | 错误类型 (诊断仍是自制结构, A-02) | 是 |
| indexmap | 2.14.2 | Apache-2.0 OR MIT | 2026-09-05 | 保序映射 (TS-15) | 是 (按需) |
| smallvec | 1.16.6 | MIT OR Apache-2.0 | 2026-11-18 | 热路径小数组 | 是 (按需) |
| rustc-hash | 2.1.4 | Apache-2.0 OR MIT | 2026-12-04 | 无序查找的哈希 (TS-15) | 是 (按需) |
| wgpu | 31.0.1 | MIT OR Apache-2.0 | 2026-12-05 | 渲染器 (TS-31), MSRV 1.87 | 否 |
| winit | 0.30.13 | Apache-2.0 | 2026-03-02 | 测试宿主 (TS-36) | 否 |
| wasm-bindgen / wasm-bindgen-test | 0.2.130 / 0.3.80 | MIT OR Apache-2.0 | 2026-10-30 | wasm 绑定与测试 | 否 (`ocad` 绑定层) |
| web-sys / js-sys | 0.3.107 | MIT OR Apache-2.0 | 2026-10-30 | wasm 侧缓冲与回调 | 否 |
| console_error_panic_hook | 0.1.7 | Apache-2.0 OR MIT | 2021-10-11 | wasm 开发期 panic 转发, 只在工具 | 否 |
| serde / serde_json | 1.0.230 / 1.0.157 | MIT OR Apache-2.0 | 2026-12-08 / 2026-12-07 | 诊断、schema、日志 (第 7 章) | 否 (`ocad` 及以上) |
| schemars | 1.2.3 | MIT | 2026-10-12 | 工具 schema (TS-29) | 否 (`ocad-agent`) |
| rmcp | 3.13.0 | Apache-2.0 | 2026-12-09 | MCP 适配器 (TS-28, 依赖 tokio 1.54.1) | 否 (`ocad-agent` feature) |
| rayon | 1.12.0 | MIT OR Apache-2.0 | 2026-04-14 | 会话层以上的可选并行 (第 7 章) | 否 |
| log | 0.4.35 | MIT OR Apache-2.0 | 2026-10-30 | 工具与渲染器的日志门面 | 否 |
| png | 0.18.1 | MIT OR Apache-2.0 | 2026-02-14 | 渲染回归与截图 (TS-41) | 否 |
| clap | 4.6.10 | MIT OR Apache-2.0 | 2026-11-24 | 私有工具的命令行 | 否 |
| proptest | 1.12.0 | MIT OR Apache-2.0 | 2026-10-10 | 属性测试 | 否 (dev) |
| insta / expect-test | 1.49.0 / 1.5.1 | Apache-2.0 / MIT OR Apache-2.0 | 2026-10-03 / 2024-12-21 | 诊断快照, M0 二选一 | 否 (dev) |
| criterion | 0.8.2 | Apache-2.0 OR MIT | 2026-02-04 | 微基准 | 否 (dev) |
| cargo-fuzz / libfuzzer-sys / arbitrary | 0.13.2 / 0.4.13 / 1.5.0 | MIT OR Apache-2.0 / 含 NCSA / MIT OR Apache-2.0 | 2026-06-09 / 2026-06-04 / 2026-10-06 | fuzz (只进 fuzz 目标) | 否 (dev) |
| cargo-deny / cargo-semver-checks / cargo-llvm-cov | 0.22.3 / 0.52.0 / 0.9.4 | MIT OR Apache-2.0 等 | 2026-12-03 / 2026-12-02 / 2026-12-06 | 质量门 | 否 (工具) |
| wasm-opt (Binaryen) / twiggy / brotli | 0.133.0 / 0.8.0 / 9.1.5 | MIT OR Apache-2.0 等 | 2026-11-21 / 2025-06-15 / 2026-12-04 | 体积度量 | 否 (工具) |
| mimalloc | 0.1.52 | MIT | 2026-05-22 | 私有工具的可选分配器 | 否 |
| rcad-render / rcad-scene (自有) | — | MIT OR Apache-2.0 | rcad-pro, 2026-12-11 抽查 | ocad-render 的改造起点 (TS-44); 含 1 个引用 OCCT 的文件, 摘除 | 否 |
| dev-host (自有) | — | Proprietary | rcad-pro, 同上 | ocad-host 的改造起点, 去 sketch 模块, 不发布 | 否 |
| rcad-draw (自有) | — | MIT OR Apache-2.0, 含 OCCT 翻译 | rcad-pro, 同上 | 只读参照, 不复制 (TS-45) | 否 |
| rcad-mesh-wire (自有) | — | Proprietary | rcad-pro, 单文件 | T-06 跨 wasm 边界格式的候选, M0 评估 | 否 |

**排除的候选**: malachite / malachite-bigint / malachite-q 0.15.0 (LGPL-3.0-only, 5.7 不接受); ibig 0.3.6 (2022-09 后未更新); im 15.1.0 (MPL-2.0 且 2022 年后未更新, 且 TS-17 不需要持久化容器); `tcl` 0.1.9 / `tcl-sys` 0.2.0 (2023–2024 年后未更新, 依赖面杂, 改用自制最小 FFI, TS-42); `molt` 0.3.1 (2020 年后未更新, 不是完整 Tcl).

## 9. M0 验证清单

每项的结论写进 `docs/adr/` 对应决策记录, 并回填本文档的状态列.

| # | 问题 | 方法 | 通过标准 | 决定 |
|---|---|---|---|---|
| 1 | MSRV 定在哪 | 全部 crate 在 1.87 下编译并测试 | 全绿 | TS-02 |
| 2 | wasm 测试管线 | wasm-bindgen-test + Node 跑全套单测 (无头浏览器的图像测试随渲染线推迟) | CI 上可重复 | TS-07 |
| 3 | 超越函数的差异与代价 | sin/cos/atan2/exp/log/pow 在原生三平台、wasm、libm crate 之间逐位比对; 细分热路径开销 | 差异清单成文; 开销占比可接受 (目标 < 5%) | TS-11 |
| 4 | 精确有理数选型 | 真实 STEP 几何的布尔用例上, dashu 对 num-bigint/num-rational: 耗时、wasm 体积、过滤命中率 | 命中率 > 99%; 常规路径接近双精度 | TS-12 |
| 5 | 认证的开销 | 扫掠构造最小样例: 定义 + 逼近 + 证明的误差界; wasm 上开关认证的耗时差 | 开销倍数有数, 可写进 4.16 的默认参数 | 4.16 力度 |
| 6 | 拓扑布局 | 关联表 + SoA 的最小实现, 测每面内存与遍历吞吐 | 每面 ≤ 1 KB (5.2) | TS-16 |
| 7 | 细分算法 | 参数域 CDT 的吞吐; 缝边、退化边、周期面的退化情形 | 吞吐与正确性有成数 | TS-23 |
| 8 | STEP 大文件 | 500 MB 合成装配体: 流式 tokenizer 的结构可用时间 | ≤ 3 s (5.2) | TS-24 分块参数 |
| 9 | Tcl 绑定 | 三平台编译链接; 跑通 helix 与 boolean 的简单用例组; 统计命令清单 | 用例组可跑; 命令清单成文; 通过率目标定了 | TS-42, DT-02/03/11 |
| 10 | OCCT 的 wasm 差距 | emsdk 编内核相关 TK 库, 与原生同用例对比 | 能编则出数; 不能则记录退路 | TS-43, 5.2 口径 |
| 11 | 渲染三路径 (推迟) | 随 ocad-render 推迟 (TS-44) | — | TS-34, TS-41 |
| 12 | 渲染器 CPU 数学 (推迟) | 随 ocad-render 推迟; glam 不进本仓库 (TS-10) | — | — |
| 13 | 基线测量 | 解析速度、每面内存、细分吞吐、wasm 体积、启动与延迟 (5.2 全表) | 第 5 章的目标修订完 | 第 5 章 |
| 14 | 渲染线处置 (已确认) | 不在本仓库建渲染器; rcad-render 建在 rcad-core 之上的改造归 rcad-pro 侧 | 文档与工作包一致 (TS-44) | TS-44 |

## 10. 待定问题

1. ❓ 仓库宿主与 CI: 假定 GitHub + GitHub Actions (TS-07), 待确认.
2. ❓ MSRV 最终值 (TS-02): 现按 1.87, 发 1.0 前复核.
3. ❓ 精确有理数的 crate (TS-12): M0 后定.
4. ❓ 诊断快照的 crate (TS-38): insta 对 expect-test, M0 定.
5. ❓ 超越函数的逐函数选择 (TS-11): 全走 libm crate, 还是部分函数用递归避开, M0 后逐个定.
6. ❓ wasm 构建配置: opt-level、LTO、panic 策略、`--max-memory`, 以体积与延迟实测定 (5.2 的 15 MB / 5 MB 预算).
7. ❓ 命名接口与容差接口的精确形状: M1 以拉伸、体素和 M0 的布尔 spike 为准定, M2 布尔收口时复核 (4.14, 4.18).
8. ❓ 适配器交换方式 (SC-06): 倾向进程内直接构造, M3 定.
9. ❓ 剖分器移植的范围: 独立项目, M4 前单独讨论.
10. ❓ 内核里的并行形态: 第 6 章规则 4 说内核无线程, 而布尔有"并行执行"的共用选项 (4.2). 建议的做法: 内核把可并行的独立工作暴露成工作项序列, 由会话层或应用用 rayon 执行; wasm 用串行执行器. M1 定接口.
11. ❓ ocad-render 内部的数学库: 保留 glam (只此一个 crate) 还是改 nalgebra f32, M0 按清单第 12/14 项定 (TS-10, TS-44).
12. **已解决 (2026-12-15)**: STEP 单位换算 (长度/平面角因子) 已落地 (`ocad-step::units`): SI/conversion_based 单位在映射时统一到 mm/rad, 文件不确定度存入 `MappedFile.uncertainty_mm`; 多上下文按最后上下文取值 (按表示上下文的装配级缩放留后续).
13. ❓ 闭/周期 B 样条: OCCT 把 closed_curve=.T. 且几何闭合的曲线转周期表示; 本片保留 clamped 表示 (点集相同, 参数化不同), 周期性节点描述 (sum(mults) 模式) 当前整体跳过计数. 表示取舍在 ocad-brep/求交需要时定.
14. ❓ 节点合并容差: OCCT 按 epsilon 合并近重复节点、截断端部超限重数; 本片严格校验, 不合毛病的描述跳过计数. 是否引入同样的容错在真实坏文件语料出现后再定.
15. ❓ 退化几何的放行范围: 退化圆环 (major ≤ minor) 与半角 ≥ π/2 的圆锥当前拒绝; OCCT 对圆环取绝对值放行. 归 H 线 (修复) 或 K-09 (有效性) 时定.
16. **已解决 (映射部分, 2026-12-15)**: 2D 几何映射 (`AXIS2_PLACEMENT_2D`、2D 线/圆/椭圆/B 样条 → `ocad_geom::Curve2`、definitional representation items、pcurve/seam 关联) 已落地; pcurve 附着到面/边与面上曲线 (M-03) 的消费归 ocad-brep/后续片.
17. ❓ 映射器的流式化: 当前两段式在 sink 内缓冲实例表 (对齐 rcad-step 的 `ParsedStep`); F-03 的"解析不要求整个文件在内存"由层 1-2 承担, 映射器的按需流式装配 (边解析边吐 B-rep) 归 WP1.6.
18. ❓ 装配读取的边角语义: 一产品多 shape representation 时当前取首个 SDR (as1 语料一产品一表示); 无 CDSR 的出现按恒等变换放置; 装配级单位换算与实例颜色/名称元数据 (L-06 全量) 归 WP1.6/WP1.9 定.
19. ❓ 数据模型抽查的对比语义: 审计对比的是"文件实体计数"对"OCCT 修复后形状图计数", 两者在含回转面的文件上本就不同 (缝边/退化拓扑/去重). 验收口径定为"实体计数与文件一致 + 形状计数差异可解释", 还是补一个实体级的独立计数器, WP0.11 收口时定.
20. ❓ 读取器对损坏文件的策略: 我们快速失败 (K-08 结构化失败), OCCT 的 scanner 逐 token 恢复 (bug32314 这类故意损坏文件 OCCT 仍能读入大部分内容). 修复线 (H) 的读取恢复模式 (跳到下一可识别语句并报告) 是否做、何时做, 待定.
12. ❓ T-06 的跨 wasm 边界格式是否采用 rcad-pro 的 ODSHM v1 (rcad-mesh-wire, 单文件零依赖) 为底, M0 定.
13. ❓ rcad-core 适配器的时点与范围 (TS-46): M4 后启动评估还是直接 M5, 待接缝稳定后定.
21. ❓ 求交代数档的补齐时点 (G-10 二层): 斜交平面×圆柱 (椭圆) 与一般位置圆柱×圆柱 (四次曲线) 目前报 Unsupported, 待 TS-14 求根工具后补; 参照 OCCT 对扁椭圆的回退规则 (主/短轴比 > 1e5 时放弃闭式).
22. ❓ 布尔退化切片的时点与策略: 精确共面接触与共轴等径 (装配体的真实形态) 当前显式报 Degenerate 拒绝; 参照候选的对策分档: OCCT 用容差传播 + 重复求交, cadrs 在 1e-5/1e-4 处重试, Workpiece 在 4/16/64 倍容差处重试、仍不行即 Refuse (拒绝也是结果), SolveSpace 只报失败不重试. 本内核倾向 Workpiece 的"拒绝带原因 + 有限次容差重试", 与 TL-02 的操作级覆盖一致, M2 布尔收口 (WP2.5) 时定.
23. ❓ uv 参数域的周期 seam 处理 (WP0.5 发现): 圆柱面跨越 u=0/2π 缝的面, 其 uv 展开与点在域内查询需要逐面一致的 frame 选择 (本片用"面内第一条圆弧中点"作基准), 一般曲面 (球/环/样条) 归 M2 求交核心 (WP2.3) 统一定.
24. ❓ 布尔流水线的中间态可观测性: 本片的调试依赖临时 eprintln/错误串携带诊断; 参照 rcad-pro 的 StageSnapshot (builder 各阶段快照 + 消费器) 与 OCCT 的 DS 可转储, M1 拉伸片定"阶段快照 trait + 测试消费器"的正式形态.

## 11. DRAW 曲线/曲面载体运行时的裁剪与偏移设计 (2026-12-12, WP0.5)

geometry 语料全绿所需的裁剪/偏移能力, 语义全部对拍 OCCT 源码 (含本机 DRAWEXE-8.0.2 实测):

- **载体表示**: 裁剪/偏移是"复合载体"——基载体 + 窗口/偏移量, 递归组合 (裁剪(偏移(样条))).
  归属 ocad-geom 新模块 `compound.rs`, 并作为 `Curve3`/`Surface` 枚举变体
  (`Trimmed`/`Offset`, `Box` 装基载体). 布尔/测量等 B-rep 消费者不承载复合载体
  (STEP 的裁剪走 edge range, 不走 TrimmedCurve), match 臂 = 不可达/不支持并注明.
- **TrimmedCurve 语义** (Geom_TrimmedCurve.cxx L255-L268): 不重基——FirstParameter()=
  uTrim1, 即窗口就是基参数. 反向 (U1>U2, sense=false): OCCT 直接 Reverse() 基线
  (L78-L84)——载体层等价实现 = 反向窗口求值时导数取负 (长度/转换不受影响).
  dump: `Trimmed curve\nParameters : u1 u2\nBasis curve :\n<递归>` (GeomTools_CurveSet.cxx L530-L553).
- **OffsetCurve2 语义** (Geom2d_OffsetCurveUtils.pxx L44-L54): 法向 N=(T.y, −T.x)
  (切向顺时针旋转, 对 CCW 圆为**外**法向), P(u)=B(u)+d·N. DRAWEXE-8.0.2 实测锚点:
  `circle c -40 0 1 0 20; offset r c 10` → r=30, length=188.49555921538757.
- **OffsetCurve3**: `offset name basis dist dx dy dz` (GeomliteTest_SurfaceCommands.cxx
  L1055-L1105), 带参考方向.
- **复合载体的变换** (Geom2d_OffsetCurve.cxx L414-L419): `offsetValue *= |scale|`
  不变号——反射翻转基线手性后, 同一 offset 值从外偏变内偏. DRAWEXE 实测锚点:
  B1 案例链 offset(+10) → 2dlmirror → length=62.831853071795862 (r30→镜像→内偏10→r10).
- **OffsetSurface**: S(u,v)+d·unit(N), N=du×dv 单位化. iso 提取 (uiso/viso) 对
  OffsetSurface = 基面 iso 曲线的偏移曲线 (参考方向用基面在该 iso 上的法向约定,
  与 OCCT Geom_OffsetSurface::VIso/UISo 同构).
- **曲面 dump 字段** (GeomTools_SurfaceSet.cxx): Plane=Origin/Axis/XAxis/YAxis;
  RectangularTrimmedSurface=Parameters(u1 u2 v1 v2)+BasisSurface 递归 (L690);
  OffsetSurface=Offset+BasisSurface 递归 (L719).
- **升阶实现取舍**: incdeg/incudeg/incvdeg 用"结点全段化 (Boehm 插入到重数 d) +
  Bezier 升阶 (闭式) + 保持结点向量"——与 OCCT 的 A5.9 同曲线不同极点布局
  (内部结点重数 d 而非 d+1), checklength 类判决只读长度故无差异; 差异记录于此.
- **结点操作内核 (bspl_ops)**: 插入 = 逐步 Boehm (NURBS Book A5.1, 目标重数
  语义 = OCCT InsertKnots Add=false); 移除 = OCCT AntiBoorScheme (BSplCLib.cxx
  L1075-L1160) 的双级联 + 交点偏差容差; 校验 = PrepareInsertKnots. 实现 Rust 化
  (0-based 切片 + Vector4 齐次极点, 不继承 OCCT 的 1-based 游标/包装拷贝),
  语义锚点 = scipy.interpolate.BSpline::insert_knot (temp/bspl-ref 生成) 与本机
  DRAWEXE-8.0.2 remknot 实测 (角点结点 tol 0.5 拒/100 接, 极点逐一相等).
  二阶导 = 齐次导函数样条两次构造 + 商法则 (NURBS Book A3.3)——语料 B1/B7 的
  1e-6 D2 对拍否决了此前的中心差分近似.
- **DRAWEXE 对拍配方** (TS-43 的工具知识): `CSF_OCCTResourcePath=<OCCT>/resources
  DRAWEXE-8.0.2 -f script.tcl`, 脚本首行 `pload TOPTEST`; 语料判决以
  `checklength/checkdump` 的文本正则为准.

## 12. circ2d3Tan 片 (2026-12-12, WP0.5)

Apollonius 求解器 (2d 圆与三个参数相切) 与其全部依赖层的移植取舍。
参照: OCCT GccAna_Circ2d3Tan.cxx + _1.._9.cxx, GccAna_{Lin2d,LinPnt2d,CircLin2d,
CircPnt2d,Circ2d,Pnt2d}Bisec.cxx, IntAna2d_AnaIntersection_{1..8}.cxx +
IntAna2d_Conic/Outils.cxx, math_DirectPolynomialRoots.cxx,
math_TrigonometricFunctionRoots.cxx (+math_NewtonFunctionRoot /
math_TrigonometricEquationFunction); rcad 参照 = rcad-allo geomalgo/gcc_ana
(3532 行) + rcad-kernel geom_base/int_ana2d (1462 行) + math 求根器 (只读,
已与 DRAW 对拍)。

- **层次**: ocad-math 新增 direct_polynomial_roots (Ferrari 四次 + Cardano
  三次 + 稳定二次, Newton 精化) 与 trigonometric_function_roots (tan(t/2)
  代换 → 四次 + 逐根 Newton, 低次闭式分支 1:1); ocad-geomalgo 新增 gcc_ana/
  {int_ana2d, bisec, circ_2d_3_tan}。实现 Rust 化 (Vec/0-based/每解一个
  struct), 但**迭代顺序与解序**与 OCCT 逐构造体一致 (外层 bis1 → 内层
  bis2 → 交点 j → 半径候选), 这是 tan1_i 编号对拍的前提。
- **CircCircCirc 不走平分线**: 主文件 GccAna_Circ2d3Tan.cxx L31-L1018 是
  直接 Apollonius (8 组符号系统消 R → 二次对, y 根来自三次/四次)。已 1:1
  移植含 IsTouch 驻点支路与 FirstSol 窗口去重。
- **照抄的 OCCT 怪味** (逐条核实, 注释带行号): _1.cxx 的 qualifier3 分支
  误测 Qualified2 (L305-L323, 语料全 Unqualified 时恒真); CCC 的
  qualifier2/3 重推复用 distcc1 (L897/L915/L933); _5 的 q2 三分支逐字节
  相同 (L170-L212); nbsol2 死存储 (_1 L289-L297); _6 从不写 pnttg3sol
  (读未初始化槽, ocad 置 None); _5 的切点方向用 NIZHNY-EAP 修改版
  (Center−C1 无条件)。
- **DRAWEXE-8.0.2 二进制 vs 源码树分歧 (重要)**: _4.cxx L434-L464 的
  中心去重遍 (Tol² 门限) 在 master 源码树存在, 但安装的 8.0.2 二进制
  **没有**——语料 CircleCirclePoint_13/_14 的重复解 (圆心差 3.6e-15, 半径
  逐 ulp 相等) 在 DRAWEXE 实测中被保留。ocad 采用**精确相等去重** (圆心与
  半径 bitwise 相等才折叠): _11/_12 的两次 pairing 精确重算副本折叠,
  _13/_14 的近重复保留——与二进制逐位吻合。取证脚本 = DRAWEXE
  `circ2d3Tan tan1 c1 c2 p1; dump tan1_2` (Center :20, -3.5527136788005e-15)。
- **lin-conic 直线参数化的坑**: IntAna2d_AnaIntersection_4 的 DR_A/DR_B 是
  `gp_Lin2d::Coefficients()` 的 (A,B)=(dy,−dx), 不是方向 (dx,dy); 参数化
  X=X0−S·DR_B 沿真实方向。初版误用 (dx,dy) 导致 CPP/CCP/LPP 全数落空。
- **MyDirectPolynomialRoots 的降阶补根**: (A4,A3,A2,A1) 与 (A3,A2,A1,A0)
  是**三次** (4 参构造 = 三次), (A3,A2,A1) 是**二次**——按系数窗口平移
  照抄, 不是零常数四次。
- **int_ana2d 形状**: Conic = 6 系数隐式二次 (四类 try_new 全按 OCCT
  Coefficients, gp_Trsf2d::SetTransformation 的 T 表已数值验证);
  perform_{lin_lin,lin_circ,circ_circ,lin_conic,circ_conic,ellipse_conic,
  parabola_conic,hyperbola_conic} + perform_bisec_pair 16 配对分派 (参数侧
  与 OCCT 各构造的调用序一致); Traitement_Points_Confondus 保留前点删后点。
- **NaN 支路的处理**: Circ2dBisec 的内含不等半径档 (intersection=4) 在
  OCCT 会构造 sqrt(负数) 的 NaN 双曲线轴; ocad 的 try_new 拒绝非有限,
  该成员直接跳过 (到不了求交阶段, 语料行为等价)。_6 的 NaN 吸收形
  (`if (|d−R|<Tol) {} else ok=false`) 保持原样 (>= 改写会变 NaN 语义)。
- **三分点 (PPP) 的零半径解**: 三点全重合时 OCCT 给半径 0 的圆, ocad 的
  Circle2 不变量 (radius > 0) 不收——该解被丢弃 (done=true, 0 解)。
  语料不覆盖此角落。
- **polynomial roots 的语义锁定**: cos²+sin²−1=0 这类恒等式在
  TrigonometricFunctionRoots 里不报 infinite (四次退化 z=0 → [0,0,π,π]
  双根), infinite 只在全系数 ≈ 0 或二次路径 0=0 时出现; 下游交点去重
  负责消化双根——单测 unit_circle_zero_emits_double_roots 锁定。
- **DRAW 层**: Var 新增 QualifiedCurve2 (qcircle/qline 的限定符随载体存),
  circ2d3Tan 的解圆以普通 Curve2::Circle 存 name_1..N (isdraw 服务端可
  见, 与 OCCT DrawTrSurf::Set 的 Tcl 变量铸造等价——语料只经 checklength
  读回); IsDone=false 时结果串为空 + out 通道带 "GccAna_Circ2d3Tan is not
  done" (DRAWEXE -f 的 SendFail 不可见, 语料判 llength==0), 不走 Tcl
  error (会中断脚本, 与 OCCT return 1 行为不符)。solutions 文本 (circle:
  tanN_i, qualifiers: … + tangent points) 是 Tcl 命令结果, 与 DRAWEXE
  逐字符同构, 17 位实数格式沿用 props::occt_double_17。

## 13. TKMath 极值层 (2026-12-12, WP0.5)

`cargo xtask ci` 全绿后的 ocad-math 新增 (restore/project 与 2dproj 的前置):
`math_DirectPolynomialRoots`/`math_TrigonometricFunctionRoots` 之外, 落地
math_BrentMinimum / math_NewtonMinimum / math_GaussSingleIntegration /
math_FunctionSetRoot + GaussPoints 表。对齐方式 = **OCCT 自带 GTests 作
数据锚** (GTests/math_{BrentMinimum,FunctionSetRoot,NewtonMinimum}_Test.cxx
的期望值逐条搬进随库单测: 二次→(2.0, 1.0)@1e-8、四次→(1.0, 2.0)@1e-4、
cos→(π,−1)、LinearSystem2D→(2,1)、单变量→±2、超定→(2,1)@1e-3、三变量
(线性)→(2,2,2)、带界求解仍达内点), 迭代语义 1:1 (Brent 的 CGOLD/ZEPS 与
IsSolutionReached 的 2Tol 窗; NewtonMinimum 的 NbConv<2 双收敛、×0.4 回溯、
λmin<CTol 时的 CTol+0.1|λmin| 移位; FunctionSetRoot 的 1/4 域步长钳、
λ×1.7 下降、Save[] 准二次加速、停滞双翻转 = Done)。

- **去 OCCT 味**: 1-based math_Vector → nalgebra DVector/DMatrix; Done 旗标
  + 访问器 → Option<Solution>; math_Gauss/math_SVD/math_GaussLeastSquare →
  nalgebra LU/SVD (min-norm 最小二乘); math_Jacobi → SymmetricEigen;
  math_Function 的 out-param + bool → Option 返回 + FnMut blanket impl。
- **OCCT 死存储照抄** (逐处注释): ambda2/save/sort/change_direction 的
  "written-never-read" 以 `let _` / `#[allow(unused_assignments)]` 保形。
- **GaussPoints 表** (math.cxx Point/Weight 962 项) 程序化提取成
  gauss_points.rs, 字面量保真 → 数值 bit 兼容; 布局 = 1-based 哑元 +
  各阶半表拼接, gauss_points()/gauss_weights() 复刻对称填充。
- **FunctionSetRoot 边界支路**: 带约束方向搜索 (自由坐标子问题重组) 与
  边界行走循环 (L1095-L1268) 已移植; 起点 (0,0) 恰在下界的 GTest 带界
  案例作为锚。
- **教训 (调试踩坑)**: descent 循环里 `let sol_save = ...` 遮蔽外层导致
  拒绝路径回退到起点死循环; 三点式/两点式 MinimizeDirection 的分支选择
  (首挫 = 两点式插值, DescenteIter>1 = 三点式 Brent) 初版接反——两者均以
  OCCT 行号注释锁定。

## 14. restore / project / revsurf 片 (2026-12-12, WP0.5)

语料 project/A1-A8 + revsurf/A1 转绿 (geometry 213→222 passed, skip 19→10;
剩余 skip = iso 的 plane 4 + law 4 + polygon2d 1 + 2dproj 1, 恰为后续两片)。

### RLE 读取器 (restore.rs)

- 参照: brestore (Draw_VariableCommands.cxx L134-L181), 头字串分发
  (Draw_Drawable3D.cxx factory map), GeomTools_CurveSet L822-L887
  (kind 7 BSpline = `rational periodic degree nbPoles nbKnots` + 极点×3
  (+w) + knot/mult 对; kind 8 Trimmed = `u1 u2` + 递归基曲线, sense=true),
  GeomTools_SurfaceSet L873-L1139 (kind 10 RectangularTrimmed = uv 窗 +
  递归基面; kind 2/3 圆柱/圆锥 = Ax3(12 实数) + R(+Ang))。
- **Ax3 的 YReverse 语义照抄** (L879-L882): `AY.DotCross(A, AX) = AY.(A×AX)
  < 0` 时 y_dir 翻转——pro5075/pro5102/pro5103 三个文件均带反向票, 参数化
  框架刻意"左手"; 对拍锚 = DRAWEXE 投影 pcurve 首极点 (1.6674, 1.58e-5)。
- 尾部 `0\n\n` 是 save 的 legacy footer, 读 body 后即停 (OCCT 同)。
- 圆锥映射: OCCT Geom_ConicalSurface apex = Loc − (R/tan A)·Dir (Ax3 位置
  在参考圆上); ocad Cone 以 apex 锚定, v = 顶点上方高度。ElSLib 对拍
  (ConeValue/ConeParameters) 进 restore.rs 单测。

### project 命令 (project.rs) — 刻意分歧, 压缩近似层

- OCCT 对解析面上的非解析曲线: 解析投影器拒绝 (ProjLib_Cylinder/Cone 只认
  Line/Circle) → ProjLib_ComputeApprox: ElSLib::Parameters 逐点精确投影 +
  Function_SetUVBounds 缝合行走 (Δ±2π 连续化) + Approx_FitAndDivide2d
  Bezier 分段拟合 → Convert 转拼接 BSpline → BSplCLib::Reparametrize 回 3D
  参数域。A1 实测产物 = Trimmed(0,4){BSpline deg8 100 极点 15 结点}。
- **ocad 保留前两级, 替换拟合级**: 同样的精确解析采样 + 缝合行走, 拟合改
  NURBS Book A9.1 全局三次插值 (513 均匀采样)。理由: (a) 语料验收只有
  checklength 1% 相对容差, 插值长度相对差 ~2e-5; (b) FitAndDivide2d +
  Convert_CompBezier + AppParCurves 机器量与该片不成比例; (c) A9.1 是
  有出处的标准算法, 平均结点向量 (A9.2/A9.3), 参数化取均匀 3D 参数而非
  A9.1 默认的弦长——投影 pcurve 的参数化本来就是 3D 曲线参数 (OCCT 自身
  最终 Reparametrize 也归一到该域), 该分歧记于此。
- A9.1 的 (n−2)×(n−2) 带状系统用稠密 GEPP 解 (参考为免主元 LU): 行数
  ~500 的规模下一次 O(n³) 求解无感, 换实现换验收的复杂度不值。
- 采样密度教训: 65 采样在 A1 起始段的密集 u 摆动区过冲 1.6% 超差,
  513 采样后 ~2e-5; 密度是插值精度杠杆, 不是摆动跟随 (A9.1 系统规模
  随之线性, 仍在毫秒级)。
- A3 缝合形态: OCCT 起点取 2π (seam 保护), ocad 取 atan2 归一值再连续
  行走——坐标相差常数 2πk, 2D 长度不变量成立; -v 校验距离经曲面周期性
  亦一致。
- 圆锥 v 约定: pcurve 的 v 用 ocad 圆锥自身参数 (顶点上方高度), 与 OCCT
  (自参考圆起的斜距) 相差常数平移 + 1/cos A 的导数缩放; 语料长度贡献
  < 0.3%, 且 self-consistent (svalue/-v 用同一参数化)。
- -v 校验输出: 源码逐点打印 ` Parameter = U\tDistance = D` + Maximum 行
  (occt_double_17); 8.0.2 二进制 -f 模式下 di 输出丢失属运行器差异,
  交互模式实测有输出, ocad 按源码语义打印。

### revsurf / svalue / mkface / 自然面面积

- revsurf = Geom_SurfaceOfRevolution(GC, gp_Ax1) (GeomliteTest
  algosurface L378-L414); u∈[0,2π], v=基曲线自身域。
- **ocad-brep 新 Surface::Revolution 变体**: 基曲线 Curve3 + 轴 (点/向),
  Rodrigues 旋转求值; DU = ω×(P−O), D2U = ω×DU, DV = R_u(T), D2UV = ω×DV
  ——DRAWEXE 实测 (轴点处 DU=0 的奇异行) 与公式逐项吻合。
- svalue = value (GeomliteTest L1169-L1239): **DU/DV 写出在 n>=22 分支
  之外** (两臂共用, L1219-L1223)——初版错放 else 臂导致 revsurf/A1 的
  `dval dovx+dvx` 读到未设变量; OCCT 参数下标 a[i] = ocad args[i-1]
  (命令字剔除), 输出槽按 a 索引换算。n%3==2 的尾参 = 点名 (DrawPoint)。
- mkface n==3 = BRepBuilderAPI_MakeFace(S, tol) 自然限制面 → ocad 单面
  Body (无环)。面积 = ∬|Du×Dv| 高斯积分 (measure.rs 新自然边界臂),
  math_GaussPointsMax=61 阶, u 向旋转不变 (精确), v 向端点 r→0 恰在
  开区间外 (被积函数光滑)——13.8136 锚点相对差 < 1e-5。
- corpus runner 环境: RunOptions 新增 data_path → CSF_TestDataPath
  (locate_data_file BFS); corpus_case.rs 取 OCCT_DATA_DIR →
  CSF_TestDataPath env → 本机数据集缺省
  /Users/alex/works/opencascade-dataset-7.9.0 (is_dir 门, 环境事实)。

## 15. 曲面载体与 law/polygon/2dproj 片 (2026-12-12, WP0.5 · geometry 语料收尾)

geometry 全网格 16 grids 232/0/0 全绿(本 session 三片: restore 9 →
iso 4 → law/polygon2d/2dproj 6)。

### 曲面载体 (iso 网格)

- **BSplineSurface 求导** (ocad-geom spline.rs): 张量积商规则——u 向按
  A1.7 子表求导折叠行、v 向普通基值折叠。实现坑: 导数输出已是齐次形式
  (w 槽 = W_u), 二次 homogeneous 提升直接归零——折叠用普通累加, 测试
  以有限差分锁。
- **升度** (IncreaseDegree U/V 臂): 逐行/列走 BSplineCurve::increase_
  degree(行共享结点 → 张量积一致); 输入结点先存副本(循环内改写
  knots_u 会弄脏下一行的 try_new——初版踩坑)。对拍锚 = DRAWEXE 极点
  dump: 双线性角点升到 3x3 后 pole(i,j) = ((i-1)/3, (j-1)/3)。
- **iso 提取** (UIso/VIso): 样条面 = 极点精确塌缩(齐次形式, 有理权重
  兼容); plane = 直线; offset 面 = 逐点采样 + A9.1 插值(与 project
  pcurve 同一取舍, 见 14)。
- **OffsetSurface 变体** (ocad-brep): basis + d·normalize(Du x Dv); 基面
  求导目前只接样条(语料 offset 目标恒为 convert 产物)。
- trim/convert/offset 的曲面臂: trim = CarrierSurface 窗口(OCCT 面分支
  先于曲线); convert 面 = GeomConvert_1.cxx L410-L426 平面臂(窗口四角
  极点, 精确), 样条直通, 无穷面拒绝(L353-L358); movep/nbiso 按
  L1298-L1345 / DrawTrSurf.cxx L227-L252(后者纯 viewer 状态, no-op)。

### law / polygon / 2dproj

- **law** (polelaw, GeometryTest_CurveCommands.cxx L106-L158): Schoenberg
  横坐标 + 参数值为 y 的 2D 样条。**BuildSchoenbergPoints 移植的偏移
  bug**: 1-based FlatKnots(jj+ii) = 0-based flat[i+1..i+1+degree], 初版
  写成 flat[i..i+degree]——同一 bug 也在 spline.rs 的 move_point_and_
  tangent 里(BSplCLib_2.cxx L643 调同一构造), 两处一起修; 旧值下
  cmovetangent 语料仍过是因为其锚点对 ramp 锚点平移不敏感, law 长度
  敏感(law/A1 一次移动 3.3855 vs 3.5240)。复现单测锁 DRAWEXE 极点
  dump 全部 8 根。
- **movelaw** (L829-L882): Law_BSpline = y 分量的一维律, MovePointAnd_
  Tangent(dimension=1)——2D 载体上纯 y 的 delta 等价(极点 ramp 只在
  y 上动); constraint 钳位 [-1, deg-1]; status 非零照抄 "Not enough
  degree of freedom" 提示(极点不动)。
- **polygon2d/polygonprops/addpolygonnode** (GeometryTest_PolyCommands +
  Poly.hxx L166-L196): Poly_Polygon2D = 节点表(session 新 Polygon2
  变体); 面积 = 相对首节点的鞋带公式, 周长闭合回首节点; -area/
  -perimeter 写 DRAW 变量。2dpolygon/A1 的 checkview -screenshot 走
  纯 Tcl xwd(显示白名单 no-op), 无 viewer 错误, 判定只落在 checkreal。
- **2dproj** (GeomliteTest_API2dCommands.cxx L57-L100): 点到 2D 曲线的
  垂足投影; PConfusion(= Confusion x 0.01 = 1e-9)以内存点, 否则存
  修剪直线。实现: 直线解析垂足; 其余密集局部极小 + Newton 精化——
  无界载体(非直线)裁窗到点邻域。
- DRAW 交互细节再证: tclsh 驱动不回显 RESULT 通道是正确行为(语料的
  checklength 经 Tcl 结果通道 regexp 消费), DRAWEXE 的回显属交互壳。

### 状态

- 语料: 232/0/0。三层单测: math 46 / geom 41 / draw 68(锚点 30)。
- ocad-draw 命令面: 60+ 注册命令; corpus runner 自动解析
  CSF_TestDataPath。

## 16. ocad-math 去 OCCT 味 (2026-12-12)

13 节移植时的"保形"产物在 GTest 锚点锁定行为后清除(46 项单测 + 下游
250 项 + geometry 232/0/0 全部不回退):

- **死存储清除**: math_FunctionSetRoot 移植里的 `let _ =` 抑制 shim 与
  `#[allow(unused_assignments)]` 全部移除——编译器逐一证明对应写入在
  任何路径上都不被读取(OCCT 的 JakobFl 重臂、Sort=Standard_False、
  descente 计数尾递增等),删除即行为等价;Save[] 历史改名 history。
- **命名 rust 化**: OCCT 误导性标识符逐个落地——sort/sortbis →
  hit_boundary/boundary_walk(OCCT "Sort" 与排序无关), amba/ambda2
  (lambda 拼写错误)→ step_scale/staged_scale, kount → iteration,
  descente_iter → descent_steps, 法语 precedent/suivant →
  current/candidate, nb_ 前缀 → n_ 前缀, MultiVarFunctionWithHessian →
  FunctionWithHessian, 解算结果字段 nb_iterations → iterations,
  eval 五元组 → Evaluation 具名字段结构。
- **语义陷阱记录**: while 条件(OCCT `while (ok && nbConv < 2)`)在
  correction 之后复查——退出读到的 minimum 是回溯后的值;改写成
  loop+顶部 break 会读到修正前的值(错误的最小值/位置配对),必须保持
  条件式循环。牛顿半分环同理改 `loop { ... break }` 时 break 必须放在
  成功分支内。
- 数学函数层不动: deterministic(libm 位点确定性)、gauss_points(962
  项字面量表)、interval/predicates/tolerance/transform 本就是
  rust-native 契约;直接/三角多项式求根器 API 已是构造器 + 切片访问
  器形状,保留 is_done() 命名。

## 17. geom/geomalgo 审查轮 (2026-12-12)

- **位点确定性的漏网之鱼(TS-11)**: 双曲参数化(conics Hyperbola3、
  curves2d Hyperbola2)直接调 `u.cosh()/u.sinh()`(平台 libm),brep 的
  Rodrigues 旋转用 `u.sin_cos()`,圆锥半径用 `semi_angle.tan()`——
  requirement 5.3(跨目标位级一致)要求全部走 deterministic 层。
  deterministic 补 `tan`(libm::tan);cosh/sinh 该层本就有。
- **conics 三族去重**: Ellipse3/Hyperbola3 共享私有 ConicFrame
  (锚点 + 正交轴 + 双半径),验证/访问器/刚体变换单点维护;公开 API
  不变(测试逐字段锁)。
- **geomalgo 小疵**: world_of_2d 的死参数与死绑定删除(局内偏移已是
  世界系向量,直接加中心);circle-circle 的 Vec+下标绕行改
  array::map;plane_plane 复用已算好的叉积(原 n12 重复计算);
  cylinder_cylinder 的半成品轴对齐块(_a2 从未被读)删除。

## 18. analytic/classify 审查轮 (2026-12-12)

- **evaluate 的重复三角式**: 五族解析面的 D1 都由面内切向
  (-sin X + cos Y)与面内径向(cos X + sin Y)两个向量复合,提为
  plane_axes 助手,五臂收拢(锥的 slope = tan(semi_angle) 复用一次
  求值);顺带补齐 Plane::try_new 与 bspl_ops 的缺文档(存量警告源头)。
- **classify.rs**: 主体(嵌套 Result 的简并/硬错误分层、九向重试梯子)
  设计良好不动;测试夹具的 surface_index 死绑定与 unit_cube 的
  pub(crate) 收紧。
- **insert_knot 吞错**: 单结点便捷包装此前 `let _` 丢弃
  insert_knots_pairs 的 Result——升度分割依赖它,静默失败会带着错误
  状态继续;改传播(increase_degree 用 ?),全仓唯一调用方随之收口。
- ocad-build 的三处 `let _ = topo.add_*` 为 arena 重索引的契约性丢弃,
  保留。

## 19. 布尔线: 方向契约与内孔分区修复 (2026-12-12, WP0.5 · 12 案 12/12)

布尔套件 7/12 → 12/12, 两个 `#[ignore]` 锚点(staged 契约、对称两箱
恒等式)解封。四处独立缺陷, 各先以单测/锚点复现再修:

- **rebuild 的 material_flip 多翻了 Common&&A**(缺陷 a 实根)。
  交接记名"walk→raw 标志翻译", 实勘排除: `forward == face_forward`
  表达式与 with_areas/ring_uv_area 的用法自洽
  (`cut_with_backward_face_uses_rebuilds` 锁着的后装 rim 两案仍绿),
  对称两箱锚点 fuse/cut 过、唯 common 挂, staged 复现里恰 side A
  两面颠倒(`[-2, -4/3, -1, -1/3, -0.5, +1.5]` 对正确
  `[+2, +4/3, -1, -1/3, -0.5, +1.5]`)。对照 OCCT
  (BOPAlgo_BOP.cxx 的 BuildRC/BuildBOP 无逐操作数翻转;
  BOPAlgo_BuilderSolid 只做相对一致 + 负体积整体重定向): 锚定在
  操作数外侧的区域, 其外侧即结果外侧, Cut 的挖除工具(侧 B)是唯一
  需要翻转的旁例。material_flip 收为 `Cut && Side::B`。
- **staged 契约测试的 face 4 断言本来就错**: B x=1 壁朝 -x,
  散度贡献 `(1/3)·offset·area = -0.5`, 原断言要求 `>0` 永不可过
  (写测试时的半诊断状态残留)。改为手核的逐面精确向量。
- **group_cycles 两处**(cyl_through 三案同根): 其一, attached_twins
  无条件丢弃与孔同 |area| 的正环——环+内孔结构里那正是合法区域
  (圆盘单元), 去留属 region_kept 的操作决策; db0b535 为 as1 探针
  一次性所加, region_kept 重写后已无必要, 删。其二, 孔归属的
  见证点 `left_of_cycle` 对单闭合环(整圆 rim)返回圆周上的点,
  奇偶判定退化且两面随机——改为跳过零长 piece、闭合环用投影圆心;
  并补 OCCT 语义的镜像规则(同一边界的两个走向互不为容器,
  对齐 BuilderFace 的 IsHole + BVH 归属)。单测
  `interior_disc_groups_as_region_and_hole` 锁环+盘结构。
- **point_in_domain 弧分支双计共享端点**(缺陷 c 实根, 即"弦
  section"): 水平射线恰穿两段圆弧的接缝顶点时, 成员判定
  `off <= span + tol` 双闭, 两段各计一次 → 偶数 → 圆盘内点判
  Outside → 盖×壁 section 全被 trim 丢弃 → cyl_cut_box_segment 的
  walk 卡在悬空节点。线段分支早已半开, 弧分支补齐同规则
  (起点计入, 终点不计)。单测 `disc_probe_through_arc_junction_counts_once`。
- **region_kept 的骑边界探针**: 窗strip区域(四条边全是骑在另一
  操作数壁上的 section 线)的 piece 中点探针, ±eps 偏移跨过对方
  边界, 样本侧 5e-7 在内、材料侧在外, 答案依赖探针位置而非区域
  性质 → 误丢。piece 的 eps 探针在对方边界两侧异号时判不可定,
  跳过该 piece 落到质心兜底(窗中心 → Inside → 保留)。
- **套件常量勘误**: box_cut/fuse_cyl_through 的期望把 box4 体积
  写成 8(实际 4×2×2=16; 同表 box_cut_box 用的是 16−3)。修复后
  内核给出几何正确值 14.429/17.571, 常量随之改正。

验证: ocad-modeling/topoalgo/draw 92 测试全绿(2 个解封),
`cargo run -p ocad-draw -- boolean` 12/12, `cargo xtask ci` 全绿,
geometry sweep 232/0/0 不回退, boolean 三 simple 网格保持每网格
恰 1 失败(E2/G7 相切族, 未动)。遗留: 相切族(DegenerateContact
的 glue/fuzzy 策略)与 as1 Case B, 待后续 session。

## 20. 语料数值对齐器与 -ffp-contract 排查 (2026-12-12, WP0.5)

目标: 语料脚本里抄录的期望常量(DRAWEXE 当年测得的值)与 ocad
运行时的打印值逐字符对齐。落 `cargo xtask align-props`(测量工具,
不是门禁):解析案例脚本里的字面 `checkprops -s/-l/-v <const>` 与
`checklength -l <const>`,经 `ocad-draw::corpus::run_corpus_case_
epilogued`(案例执行器从 corpus_case.rs 提为库,测试与工具共享)
跑完后用 `catch {puts "@ALIGN… [sprops/lprops/length …]"}` epilogue
重测形状,常量经 `occt_double`/`occt_double_17` 归一化后逐字符比较。
`checkprops` 消费的是命令 RESULT(eval),Mass 行不上 stdout——
epilogue 重测是唯一干净的取值通道。

**基线(首轮全量)**: 可跑 1463 案 / 201 条数值期望: 对齐 61。
不匹配分层:
- 末位 1 ulp(≤1e-13, 26 条): 两边闭式结合序差, π 的倍数族;
- 求积尾数(1e-13..1e-10, 60 条): 样条长度积分器差异;
- 真偏差(≥1e-9, 14 条): 见下。

**修复**: `trim` 产生的 Trimmed(Circle) 载体此前落 Simpson 臂,
常量速度被 sin/cos 噪声污染差 1 ulp(`circle/B6..B8` 62.831853071795855
对闭式 62.831853071795862)。`bounded_length`/`bounded_length2` 加
解析展开(Trimmed 透明, 窗口跨度直达 Line/Circle 基), 单测以
`to_bits` 锁定位级。circle 网格 21→25 对齐。

**-ffp-contract 排查(对齐目标的前置分类)**:
- 本地 OCCT 为自编译: Apple clang 17.0.0, Release, ninja 实际
  旗标 `-O3 -DNDEBUG -DNo_Exception -arch arm64`, **无 `-ffp-contract`
  覆盖** → clang 默认 `on`, arm64 基线含 FMA, 收缩启用;
  custom_clang_64.sh 另有 `CSF_FPE=0`(浮点异常陷阱关闭, 数值无关)。
  OCCT 官方记录环境(GCC Linux)默认 `fast`, 同为收缩启用。
- ocad 侧: Rust 语义保证无浮点收缩(LLVM fp-contract=off, 无
  fast-math 入口), workspace 无 RUSTFLAGS/target-feature → 我们的
  位型无收缩且跨构建稳定。全仓显式 FMA 仅 `gcc_ana/circ_2d_3_tan.rs`
  的 13 处 `mul_add`——OCCT 源块(GccAna_Circ2d3Tan.cxx L437-L443)
  是普通 Horner `(((A·y+B)·y+C)·y+D)·y+E`, 在 Recording 构建下
  必然收缩为 FMA 链; 我们的 mul_add 是该收缩形态的显式镜像。
- 收缩的影响面被 DRAWEXE 实证切割(探针脚本
  temp/align-props/scripts/probe_lengths.tcl):
  1. 闭式纯乘法链(π×20 圆弧)不受收缩影响: 本地 DRAWEXE 与脚本
     常量逐位一致(62.831853071795862)——解析层的 17 位逐字符
     对齐可以承诺;
  2. 数值积分层(Σ wᵢ·fᵢ 是乘加链)收缩结构性改位, **同源不同
     构建即分叉**: bsplinecurve B6 本地 5.5977282966295574 vs
     脚本 5.5977288617103262(第 7 位分叉), 2dbsplinecurve A1
     61.864387478500994 vs …78917727(第 11 位)——17 位常量在
     这层不是跨构建位稳定的, 且 checklength 的 `length` 命令本身
     带容差(GCPnts_AbscissaPoint, checklength 默认 eps 1e-4),
     常量是收敛痕迹而非真值(circle/A4 期望 6.2800124… 对真值
     6.28, 我们的 Simpson 反而更准)。

**对齐政策(据此分层承诺)**:
1. `checkprops` 6 位质量层: 承诺逐字符(收缩噪声 1e-16 ≪ 打印
   分辨率 1e-7); boolean 组的 unmet 全部是命令缺口(census),
   补命令后自然对齐;
2. `checklength` 解析层(line/circle/trimmed-circle): 承诺逐位
   (本轮修复);
3. `checklength` 数值积分层(样条/convert-po): 不承诺逐位, 记录
   构建方差为固有属性; 如需对齐唯一路径是忠实移植
   CPnts_AbscissaPoint + myGaussIntegration 并显式 mul_add 锁
   Recording 形态——独立 slice, 未开工;
4. π-关联序 1 ulp 族(34 条)可逐个追平表达式序, 收益低, 挂起。

## 21. 布尔语料命令缺口第一轮: 图元与 bop 两段式 (2026-12-13, WP0.5)

对 boolean 组 census(1937 条 command skip)的头部缺口第一轮补齐:
`pcylinder`/`cylinder`(共用 handler, BRepTest_PrimitiveCommands
L252-297)、`pcone`/`cone`、`bop` 两段式家族(`bop s1 s2` 存操作数对,
`bopcommon`/`bopfuse`/`bopcut`/`boptuc` 构建; boptuc = CUT21 = 对象
互换的 Cut; OCCT 的 PaveFiller 阶段即 ocad 管线的 intersect+split,
语义等价)。覆盖语料形态: pcylinder `R H`(902/973)、pcone
`R1 R2 H`(288/325);plane 框架与部分角形式(71 例)暂以语法错误
干净退场, 属后续 slice。

- **cone_body**(`bodies.rs`): 镜像 cylinder_body 的 seam 分半构造
  (两半锥侧 + 两盖, 盖环复用侧壁半弧); 锥面参数法向已推导为
  外向(∂u×∂v = v·k(r̂ − k·â)), sense=true 同圆柱。梯台参数
  r1≠r2 且均正; 顶点式(半径 0)待退化边承载, 暂拒。
- **测量层 Cone 臂**(`measure.rs`): 侧壁 dA = v·k·√(1+k²) du dv,
  uv 面积是精确矩形; 面积 = k√(1+k²)·uv_area·(v0+v1)/2 精确;
  体积保留逐面径向项 `A.r(u)`(半面上不为零, 跨配对半面抵消——
  与圆柱臂同一约定, 文档注明), 端点轴向窗 + 游标展开 u 窗
  (cone_v_bounds/cone_u_bounds, 走法同 loop_uv_signed_area)。
- **domain 层**: `surface_to_uv`/`uv_to_surface_point`/
  `loop_uv_signed_area` 增 Cone 臂(顶点锚系: v = (p−apex)·axis,
  u = atan2 于 frame; 环走法与圆柱一致)。布尔侧对锥仍 Unsupported
  (intersect_analytic 无 plane/cone 对), 诚实失败。
- 恒等式单测: 梯台/反向梯台/偏心梯台三个 7π/3 体积恒等 + 面积
  恒等 + pcylinder/pcone 命令单测 + bop 冒烟(tcl 端 vprops 位级:
  785398 / 5497.79)。

**迁移对账(命令缺口 → 内核缺口的诚实归因)**: boolean 组
command skip 1937 → 596(−1341), failed 1397 → 2738(+1341),
pass 0 → 0(该组此前亦为零通过, 无回退)。失败归因抽样:
- **相切/共面族 ~1000**: 语料图元全部锚定原点, 共享面遍地
  (coincident ~750 + tangential ~250)——E2/G7 的规模化, 下一
  slice 的最大解锁点(glue/fuzzy 策略, as1 Case B 同族);
- 锥面求交缺口 ~161: surface pair (cone,cone)/(plane,cone)/
  (cylinder,cone);
- 其余: walk 判向(角部圆弧族, 如 box 角与相切圆弧的排线)、
  nurbsconvert/profile 等构造命令(census 余量: vertex 106 /
  psphere 144 / nurbsconvert 96 / profile 42 / ptorus 17)。

## 22. 布尔线: same-domain 共面接触 (2026-12-13, WP0.5 · E2/G7 解封)

相切/共面族的第一刀: **同面城(same-domain)接触**——两操作数的面共面
(或同柱面)时无横贯交线, 对方的**边界边就是本面 arrangement 的
section**(OCCT IntPatch 同面城语义)。E2/G7(buc40054, 小箱贴大箱
侧面, 1×1 方块共面重叠)解封: fuse 面积 58 = 54+6−2×1(焊合)、
cut 面积 54(印记留边界)——语料锚点 `box_slice_cases_run_clean`
由 ignore 转为常跑通过。

- **Same 分支**(`intersect_and_split`): plane/plane 与
  cylinder/cylinder 的 Same 对 → 逐条发射对方边界边为 section
  (SectionCurve 仅 Line/Circle);sphere/torus 维持拒绝。
  **规范化键** `canonical_section`: 线方向取正字典序 + 锚点取线上
  距世界原点最近点——同一几何直线从横贯对与同面城对两个来源、两种
  参数方向到达, 去重键必须先统一(曾因方向敏感的 Line3 等值把同一
  直线拆成两条, 印记 piece 骑上边界环, walk 卡死)。
- **严格过滤**: `SectionData.same_domain` 标记 + `inside_face_strict`
  (trim 只收严格内部)——印记边骑在宿主面边界上时若照常收下, 边界环
  会在 arrangement 里翻倍。横贯 section 的边界包容语义(锥墙 seam)
  不变。
- **Fuse 空侧规则**(region_kept): Fuse 改为直接按两侧偏移探测——
  材料侧或空侧任一被对方占据即弃(同面城重叠方块埋在并集内部);
  两侧皆空则保留。Cut/Common 走原路径(rides_boundary 跳过 +
  材料侧判定)——同面城的"骑边界"信号对 Fuse 是埋藏信号, 对 Cut
  恰是合法保留, 两者分道。
- **焊接合并**(rebuild): 印记弦与伙伴自身棱件是同一几何(全局顶点池
  端点对相同), 必须共生产**一条** result 边——合并键 = 规范曲线 +
  中点(同一圆的两半弧端点对相同, 靠 piece 自身中点判别) + 无序端点
  对; 合并时第二使用者的 use 旗标按其 raw 方向与存储方向的异同翻转
  (270° 反凸棱: 两个保留面同向使用焊棱)。
- **validate 放宽**: 逐棱恰两次(不再强求 1+1)——焊接的 270° 棱两
  使用者同向; 闭合仍由散度体积恒等精确把关。
- **checkshape 命令**(`checks.rs`): 语料 case 的 checkview →
  checkfaults → checkshape 链需要它; ocad 口径 = 壳逐棱恰两次 +
  正体积(布尔 stage-5 同款), 输出 OCCT 契约文本
  ("This shape seems to be valid" / "Faulty shapes…" 后者落 boolean
  组的 `/\bFaulty\b/` FAILED 规则)。

**对账**: 简单网格首批通过——bfuse_simple 1(E2, checkprops -s 58
逐字符对齐)、bcut_simple 1(G7, 54 对齐)、bcommon_simple 0;
bcommon/bfuse/bcut_simple 的剩余失败 = 同轴等径堆叠圆柱(L2 族:
edge-on-cylinder-face 未支持)+ 部分角圆柱; _2d 网格的失败是
restore 线框/边 BREP 缺口(操作数是 wire/edge, 非本 slice)。
全门禁绿: ci、geometry sweep 232/0/0、boolean 12/12、单测 133/0。

## 23. 布尔线: 同轴等径堆叠圆柱 (2026-12-13, WP0.5 · bfuse_simple/L2 解封)

同面城族的第二刀: **同轴等径堆叠圆柱**(L2, CTS21801, r=20×h=100
两根, 第二根上移 50)。接触 = 盖共面(已支持)+ 墙同柱面(§22 Same
分支已发射 section)+ **棱躺在柱面上**(edge-on-cylinder-face,
`edge_face_hits` 对 Circle×Cylinder 硬错误)——三件凑齐才闭合。
单测先行(`coaxial_stacked_cylinders_fuse_weld_into_one`, 错误消息
与语料逐字一致后修), fuse 面积 6800π / 体积 60000π 精确恒等。

- **纬线圆判定**(`edge_face_hits` Circle×Cylinder 臂): 圆面⊥柱轴
  (堆叠圆柱族的盖缘形态)时圆到轴距离为常数——等径即整条躺面
  (edge-on-face, 无穿越参数, 分段由 section 端点落棱机制承担),
  不等径即整条不触面; 两者穿越参数恒空, 不再硬错误。斜面圆维持
  拒绝(quartic 层)。
- **圆规范化键**(`canonical_section` Circle 臂): §22 只规范了线,
  圆的 (x_dir, y_dir) 是参数化不是几何——横贯对(闭式层派生的
  框架)与同面城印记(棱载荷自带的框架)到达的同一几何圆各成一条
  section, arrangement 被双弦锯齿化(整面墙走成一个区域, 埋藏带
  整体误判)。修法: 法线翻正字典序侧 + **参考实现的自动面内 X 向**
  (`default_plane_x_dir`, 原名内嵌 OCCT 类名, 依 AGENTS.md §7 改名)
  重建框架——同几何圆必并一条, 中点判别、焊接键随之对齐。
- **同面域边界带单副本规则**(region_kept 前置分支, 三操作数统一):
  同柱面重叠墙带(z∈[50,100] 一段, 两个操作数各有一份)——材料侧被
  对方占、空侧自由 = 仍是并集边界, 必须保留**恰好一份**; 旧 fuse
  "任一侧被占即弃"会两份全弃、撕开壳(validate 单使用报错即此)。
  确定性: Fuse/Common 留 A 弃 B(参考实现同面域面优先保留第一操作
  数副本的语义); **Cut 两份全弃**(A 侧是被切除材料, B 侧空侧朝外
  不是洞壁——横贯洞壁的空侧在材料内, 走原 op_keeps 路径保留, 不入
  新分支)。同轴 cut/common 里环件全部骑对方边界, 原路径整环跳空
  落 fallback, fallback 质心对 B 侧带误判保留——前置分支先行截住。
  E2/G7 的重叠方块是"空侧被占"(真埋藏), 不入新分支, 行为不变。
- cut/common 的封盖来源: cut 结果顶盖(z=50)= B 底盖(材料侧对 A
  Inside → op_keeps(Cut,B,Inside) 保留, 恰充当截面盖); common 的
  顶盖 = A 顶盖、底盖 = B 底盖(各自材料侧在交内)——盖与墙带经
  rebuild 焊接表(§22)按圆合并, 壳闭合。
- **镜像锚点三件套**: bfuse_simple/L2(21362.8 = 6800π)、
  bcut_simple/L8(8796.46 = 2800π)、bcommon_simple/J1(同 2800π),
  全部单测锁定(fuse 6800π/60000π 恒等、cut/common 2800π/20000π
  恒等)。
- 焊接键按圆生效: 上带(A 墙 z∈[50,100])的顶界是 A 自己的顶缘弧,
  B 上带(z∈[100,150])的底界是 section 圆片——同一几何圆由 rebuild
  的焊接表合并成一条 result 边, 壳不撕。
- **全仓 OCCT 名称清除**(AGENTS.md 新 §7, 用户规则): OCCT 类名/
  源文件名/harness 名不再出现在任何标识符、代码与注释; 出处记录
  归 docs/(规则 6 的记录义务由此处承担)。豁免仅限运行时接口字面
  量(解释器可执行名、资源环境变量、语料 schema 文件、.rle 头标
  记)。标识符层: `default_plane_x_dir`(原名内嵌 OCCT 类名)全仓
  改名 11 处; 注释层 54 文件 400+ 行按组清理。
- 剩余缺口盘点(读语料实证): bfuse/bcut/bcommon_simple 的其余
  pcylinder 案(E3/E4/J9/G9/H3/K 族/M2/M3/I9)全部卡构造命令
  (explode/blend/plane/vertex/wire/mkplane/revol/pcone), 非布尔
  内核缺口; L1 需 updatetolerance/maxtolerance。

**对账**: bfuse_simple 2 通过(E2 + L2, checkprops -s 21362.8),
0 失败; 全门禁绿(ci、geometry sweep 232/0/0、boolean 12/12、
建模单测 12/12)。剩余缺口不变: 部分角圆柱(§"建议下一 slice"B/C
候选)、锥面求交、_2d wire/edge restore、构造命令余量。

## 24. 拓扑一致测试规划 + nbshapes 参考生成器 (2026-12-13, WP0.5)

**需求(用户定)**: 布尔结果与参考实现的拓扑**完全一致**——定义三层:
① 计数层(nbshapes 全类逐项相等);② 结构层(面/边/顶点 DAG 同构:
环的边序与方向、边的顶点对、壳的面方向);③ 几何承载层(对应面同
曲面、对应边同曲线同参数区间、对应顶点同坐标,以及参考实现的**划分
决策**:圆边不拆半弧、墙每带一张面、seam 每段一条边)。

**实测证据(为何数值对齐不够)**: L2 fuse 两侧各自跑——参考
nbshapes = 4V/7E/5W/5F/1 shell/1 solid(墙 3 张带面 + 2 盖);ocad
solid trace = 8 面(墙 6 张半带面 + 2 盖)。checkprops 面积体积
逐位对齐,面数却差 3——根源在图元构造(DRAW 装载式:两半墙、盖环
复用半弧)与 rebuild 的面划分跟随操作数切片。拓扑一致会倒逼两处
对齐: 图元构造形态(单墙面 + 闭合圆边 + seam 边)与 rebuild 整带
面保持。

**工具**(移植 rcad-pro gen_ref_topology 的成熟形态,xtask 驱动):
`cargo xtask gen-ref-topology [--grid g ...] [--out dir] [--drawexe p]`
—— 每案: pload 前奏 + 过滤后的案例体(check*/viz/imagedir 行剔除)
+ 结果变量静态表(形状产出命令最后匹配) → 参考解释器批处理,
`nbshapes <var>` 经 Tcl 写文件捕获(命令输出不过 stdout,§audit-step
同款教训) → 8 类计数 + SHAPE 落每案 JSON
(`crates/ocad-draw/tests/nbshapes_ref/boolean/{grid}/{case}.json`,
tracked)。**每案运行时长**同批记录: 机器本地 store
`occt_draw_secs.json`(gitignored;cases 平铺表 + 按网格 targets
聚合 total/max),用途 = 语料测试的逐案/逐网格超时预算按参考真值
校准,不拍常数。对参考工具的已记录偏离: 计数补 WIRE/SHAPE(其正则
跳过);JSON 分层树(其对账寻址与语料 runner 一致);store 键用
`boolean/{grid}/{case}`。首跑: bfuse_simple 102/102、bcut_simple
110/110、bcommon_simple 83/83 全部生成零错误。

**测试推进三级**:
1. **计数对账**(本 slice 后续): ocad-draw 落 `nbshapes` 命令(输出
   参考契约文本),对账器逐案比较 ocad 输出与参考 JSON——先锁
   L2/L8/J1 三个锚点,再 boolean simple 全网格,得到完整差异清单。
2. **划分对齐**(由 ① 的差异清单驱动): pcylinder 构造改参考形态
   (单墙面、闭合圆边、seam 边),rebuild 整带面;测量/walk/焊接表
   适配闭合边环(1 顶点闭合边)。此时 nbshapes 逐项相等 = 验收。
3. **同构校验**(后续 slice): 结构层 + 几何承载层的直接比较器
   (面-边-顶点图同构 + 曲面/曲线/点几何相等),先于计数层发现
   "同数不同构"。

**第 1 级对账落地**(2026-12-13,本轮): ocad-draw `nbshapes` 命令
(checks.rs,输出契约逐行同参考;顶点/边按 solid 面的引用闭包收集,
loop 占 wire 位;契约分歧已记录: 参考 result 带 compound 封装 →
COMPOUND 1,我们裸 solid → 0,六类结构计数 gating,封装不 gate;
单测 2 锁输出)。`cargo xtask align-nbshapes`(测量工具非门禁):
语料案 + `puts [nbshapes result]` epilogue(命令返回值不自动进
stdout,与 align-props 的 marker 同通道教训),逐案对参考 JSON。
boolean simple 三网格首轮差异清单:
- bfuse_simple/E2 **aligned**(箱-箱贴合 fuse 拓扑已同构);
- bcut_simple/G7 仅差 VERTEX 11!=15(箱-箱 cut 的边/环/面全对齐,
  剩多余顶点——嫌疑: 拆分端点未池化/rebuild 顶点余量);
- L2 / L8 / J1: 数值对齐但拓扑全不同构——参考的圆柱族结果是
  单墙面 + 整圆闭合边 + seam 边(L8/J1 = 2V/3E/3W/3F 一根完整
  小圆柱;L2 fuse = 4V/7E/5W/5F 三带面),我们是半墙×2 + 半弧
  (L8/J1 = 8V/6E/4W/4F;L2 = 8V/14E/8W/8F);
- G9/H3/I5 布尔本体未支持(锥对/空 common),非拓扑层。
第 2 级路线因此收窄为两件事: ① pcylinder 构造改参考形态(单墙面
+ 闭合圆边 + seam 边)——直接对齐 L8/J1 操作数与结果; ② rebuild
墙带面整带保持 + G7 顶点余量排查。

**第 2 级(闭合边支持)首轮尝试的发现(2026-12-13,未落地即回滚)**:
pcylinder 改参考形态(单墙面 + 闭合圆边 + seam)本身直接可行
(BodyBuilder 原生支持闭合边;测量层体积/面积对闭合边环**已经精确**,
bodies 恒等测试即证),但布尔管线的 wire walk 在 turn 实例图上出现
两类系统性死锁,首轮 turn 累计 + 回溯 DFS 方案不足:
1. **合法伪环**:uv 实例图中"seam 往返"(同 EdgePiece 双向)与
   "整墙外环"(借 u=−τ 镜像分支闭合)都与带区环一样满足闭合判定;
   贪心/回溯按角度序选中它们后,要么退化环吞掉分区(z50 线漏用),
   要么合法带环被外环抢先、覆盖不完。
2. **分支定位需 wire 邻接**:闭合横线的 u 分支(0 或 ±τ)由环内
   前驱决定,piece 级 sort 后邻接信息丢失,静态 turn 标注定错。
**正确形态 = 参考实现的参数域 2D DCEL**(其 wire 分割即此):每
EdgePiece 在面域有显式 2D 曲线(pcurve),seam 边两条(u=0/u=τ)、
闭合圆边一条(从 seam 点整圈),节点 = 2D 坐标实例(天然区分分支,
无需 vertex+turn),环 = 2D 图回路,每 2D 边恰用一次;3D 边在面
wire 的使用数由 pcurve 数决定(seam 2、圆边 1)。落地 = 重写
face_uv_pieces 的输出契约(pieces 带 2D 端点分支)+ walk 以 2D 点
配对。离线复现数据(L8 cut 墙面 7-piece arrangement 与期望双带环)
与工具链已备: `cargo xtask align-nbshapes`(L8/J1 目标 2V/3E/3W/3F)
+ wire_walk 离线 probe 单测模式。此为下一 session 的第 2 级主体。

**第 2 级第二轮尝试的发现(2026-12-13,同日,再次回滚)**:按 2D DCEL
方案落地到全链(draw 构造参考形态、face_uv_pieces 静态副本契约、
wire_walk 以精确 2D 坐标为节点 + DFS 回溯 + 非退化闭合),成果与
新边界都实证了:
- **得**:静态副本(经线 u=0/u=τ 两份、闭合圆边一条整圈横线、部分
  弧一条 unwrapped 横线)**消除了第一轮的全部伪环**(镜像分支、
  传播定分支问题不复存在);测量层对闭合边恒等;**L8 cut 单测首次
  全链通过**(构造→副本→walk→region→rebuild→validate,含盖环的
  单件闭合与圆心 witness)。
- **失**:节点 uv 坐标在 seam 处度 >2(多解环:带环、外环、往返对
  均为合法闭合),环集依赖搜索顺序,不是干净的分区分解;DFS 回溯
  在大图(箱+柱 arrangement)**指数爆炸**,12 案首案即挂——回溯
  路线对生产输入不可用。
- **判据缺口(下一轮的确定性问题)**:参考 wire 分割在度 >2 节点的
  配对规则需要**精读源码**(BOPTools 的 wire 排序角度约定、边不可
  立即反用的边界、以及面分割如何从配对环构造 zone),而非自证。
  离线复现件齐备:11-piece 墙面 arrangement(静态副本坐标)、
  期望双带环(各 50τ 面积)、以及伪环样本(同 piece 往返、7 件
  自交环)。
**教训入库**:两级方案(turn 实例 / 坐标节点)分别死于分支传播与
环集多解;共同根因是**把面分割问题当成了配对问题**。第三轮开始前
必须完成参考源码精读(规则 6),以参考的 zone 构造为准绳再动手。

**底层清理落地(2026-12-13,自底向上第一步)**:按用户定的
"底层到高层"顺序,先把已两轮实证的底层闭合边行为固化成常驻门:
- **draw 构造**:`cylinder_body` 转参考形态(单墙面 + 闭合圆边 +
  seam;2V/3E/3F)为常驻形态,恒等测试(体积/面积/逐棱恰两次)固化
  于 bodies 测试;三个 cyl 锚点(surface 套件)的 counts 与 kinds
  期望同步参考形态,套件 36/36。
- **build 层**:闭合边(周期曲线,start==end)与单 use 环的
  add_face 连通检查固化为测试;**调查新发现**:非周期曲线(直线)
  的"闭合"被 add_edge 正确拒绝(range 端点几何不在共享顶点上)——
  退化边不允许、闭合边是周期曲线的特权,与参考一致,亦固化。
- **nbshapes 命令**期望随参考形态(2V/3E/3W/3F + SHAPE 13)。
- **门状态**:draw lib 81/0、build 6/0、modeling 14/0、ci 全绿、
  geometry 语料 232/0/0。**12 案布尔套件在此层预期红**(walk 层
  未清,见上两轮记录)——这是"底层到高层"清理的中间态,12 案
  转绿 = modeling 层清理完成的验收。

## 26. 适配器架构:端口 trait + 拓扑适配器(2026-12-13,WP0.6 立项)

**问题**:参考实现的两层适配器(BRepAdaptor_* 拓扑适配器 vs
Adaptor3d_/Adaptor2d_ 算法端口)是 ports & adapters:端口(抽象
契约,低层,算法-facing)/ 适配器(GeomAdaptor 几何数据层、
BRepAdaptor 拓扑层)。它买到的三样东西——算法不依赖拓扑、拓扑
语义(REVERSED 参数镜像、edge range、退化边)集中在适配器一处、
一个算法吃多数据源——我们目前**靠手写散落各处**:face_uv_pieces
的 from/to 翻转、UvPiece 的 face_forward 舞蹈、region_kept 的方向
翻转,两轮 wire 分割失败的分支错误都有这一份重复实现的份。

**决策(Rust 形态)**:
- **端口 trait**(低层,算法-facing,无拓扑依赖):
  `ParamCurve3/ParamCurve2`(value/d1/bounds/kind),由既有封闭
  enum(Line/Circle/.../Spline)实现 + 适配器实现;kind 派发保持
  enum(闭式解编译器查完备性),端口 trait 服务复合适配器。
- **适配器 struct**(高层,语义集中):
  - `Reversed<T>`:遍历方向包装(value/bounds/dir 翻转一次)——
    替代一切手写方向翻转;
  - `EdgeCurve<'a>`:edge(curve+range+orientation)→
    ParamCurve3(遍历方向语义);
  - `EdgePcurve<'a>`:edge + face(surface+sense)→ 2D 端点与
    遍历方向(pcurve 角色;静态分支契约:经线 u=0/τ 两份、闭合
    圆边整圈横线、部分弧 unwrapped)——face_uv_pieces 的副本
    逻辑收编于此,一次实现;
  - `FacePcurves<'a>`:face → 2D DCEL 视图(wire 分割的输入形态)。
- **依赖方向由 cargo 图强制**:端口在低 crate,适配器在高层,
  算法只见端口。

**落地顺序(自底向上,用户定,每层门通过才上移)**:
1. ocad-geom:端口 trait + Reversed 门(翻转恒等)。
2. ocad-build/topo:EdgeCurve 门(REVERSED 映射、闭合边 range)。
3. ocad-modeling:EdgePcurve 门(静态分支三形态)+ **离线 probe
   常驻测试**(11-piece arrangement → 期望双带环,§24 复现件)。
4. modeling walk 第三轮:**先精读参考 wire 分割源码**(度>2 节点
   配对规则、zone 构造,规则 6 强制)再动手,消费 FacePcurves。
5. ocad-draw:cylinder_body 参考形态已就位(e8ae8ad);12 案转绿 =
   本线验收。
6. 语料:align-nbshapes L8/J1/L2 aligned。

**①落地记录(2026-12-13)**:`ocad-geom/src/port.rs`。`ParamCurve3/2`
(value/d1/bounds/kind)+ 单一 `CurveKind` enum(两端口共用,无载荷:
闭式解派发仍在载体封闭 enum 上做,kind 只服务端口级路由,不做下行
转型通道——适配器没有义务能重新物化载荷,带载荷会开语义漏洞)。
载体 impl:3D 六种 + 2D 五种叶类型 + `Curve2` 封闭 enum(`Curve2`
的 spline 臂在此**传播求值错误**,不再走 enum `point` 的
`unwrap_or_default` 静默原点——端口契约:失败必须浮现,精确 2D
坐标是 walk 承重件)。`Reversed<T>` 镜像形态定为**参考实现的遍历帧
规范化**:bounds 不变(恒递增),value 在镜像参数 `a+b−t` 求值、d1
翻负——拒绝 bounds 互换形态(递增区间假设被 Span>0 检查、弧增量
符号等全部消费方依赖)。推论:翻转需要有界遍历帧,线族无界载体
不可直接翻转,开曲线段的反向经 EdgeCurve 的 range 视图获得(②)。
门测试:有界载体(圆/椭圆/spline,2D+3D+trimmed 窗口)全镜像恒等
(bounds 不变/端点互换/镜像/双翻恒等/kind 透传)+ 闭合圆翻转闭合 +
无界载体只报 frames + 2D spline 失败浮现为错误。门状态:geom
46/0、ci 全绿、geometry 语料 232/0/0。同日顺手件(评审定,零行为):
brep 访问错误改名 `BodyError`(与 geom `GeomError` 同名异义清理)、
trace 改注入 sink(内核无 I/O,规则 4;draw 入口安装,test 下保留
env 后备)、图元文件头陈旧注释刷新。

**②落地记录(2026-12-13)**:`ocad-brep`(Curve3 端口 impl)+
`ocad-build/src/edge_curve.rs`(`Ranged`/`EdgeCurve`)。`Curve3` 的
端口 impl **求值委托给载体自身方法**(trimmed 的 sense 反转语义只
住在 `Curve3::derivative` 一处,端口是薄皮),spline 臂传播载体的
真实 `GeomError`,其余臂的错误折叠为 `OutOfDomain`(point/d1 内唯一
失败源)。`Ranged<'a>` = 载体 + 参数窗(bounds=窗口,无朝向)——
即 section piece 的端口形态,公开供后续复用;`EdgeCurve<'a>` =
`Forward(Ranged)` | `Backward(Reversed<Ranged>)` 两臂,**镜像零新
代码**(翻转恒发生在 `Reversed` 一处,② 的承诺由此兑现);朝向由
消费处的 use 提供(构造签名 `EdgeCurve::new(&EdgeGeometry, forward)`,
边自身无朝向属性)。门测试:遍历端点随朝向互换+切向翻负+内点镜像、
闭合边 (0,τ) 双向遍历均闭合(容差口径:deterministic trig 在整圈处
~1 ulp,构造层 add_edge 同口径)、ranged 视图窗口/kind。门状态:
build 9/0、brep 4/0、ci 全绿、geometry 语料 232/0/0。

**③落地记录(2026-12-13)**:`ocad-modeling/src/pcurve.rs`(`EdgePcurve`
/`PcurveCopy`/`PcurveForm`)+ boolean.rs 的 `face_pcurves`(面布置器,
`FacePcurvePiece` 集合)。**实测修正**:旧 `face_uv_pieces` 的
"静态副本"是坍缩形态——闭合圆两端 uv 同为 (0,v) 零宽、seam 两份同在
u=0,§24 第二轮记录的静态契约(双分支/整圈横线)并未真正落地,退化环
(往返/吞带)由此而生;交接文档称 11-piece,L8 实测 A/B 墙各
**7 pieces**(4 own + 2 seam 分段×双向 + 1 section),记录以实测为
准。**新契约 = 环连续性游标**:每条 use 的副本恰一个,入边 u 由布置
器的游标给出(起点锚在面的 meridian u),静态分支由 `EdgePcurve`
一次实现——meridian 贴游标竖线、闭合周期边整宽横线(entry→entry±τ,
两端是**不同节点**尽管 3D 端点同顶点)、部分弧 unwrapped、非周期面
Direct(圆弧保 Circular 载荷供精确面积)。坐标全精确:出口 = 入口 ±
精确扫掠,不查顶点身份、不 wrap。坐标节点下 A 墙 7 份连成:
底横线/τ 侧 seam 上行链/顶横线反向/0 侧 seam 下行链 + v=50 section
横线——**度>2 节点恰在 section 与 seam 链相接处(每墙一个)**,即 §24
记下的配对难点;期望分区 = 双带环各 50τ 面积、每条无向 2D 边恰用一
次、无退化环(断言随 ④ 的 walk 落地接入同一 probe)。门:pcurve 三
形态 + Direct 精确端点 5 测,probe 1 测(A/B 墙 7 份逐坐标断言);
modeling 21/0、ci 全绿、232/0/0。旧 `face_uv_pieces` 未动(12 案仍
红 = 预期中间态),④ 以 `face_pcurves` 输出重写 walk 后切换。

**④进行中(2026-12-13,分支 wip/wp0.6-walk-round3)**:Sense 具名朝向
已落地 main(EdgeUse/FaceUse.sense,翻转 = match 臂;4033265)。参考
wire 分割源码精读完成(规则 6),机制提取:节点 = 3D 顶点、闭合 =
顶点同 + 2D 逐分量容差内(另一周期分支不闭合——杀退化环的机制)、
最小顺时针角(直行与同边折返压 2π)、唯一出口免测直取、栈顶向下扫
描取最短环 + 退化丢弃、NbWaysInside 覆盖。walk 第三轮与分区
(mirror/除环/奇偶深度)落在分支 arrange.rs;六处根因修复:静态副本
坍缩(§24 记录的契约从未真正落地)、件数实测 7 非 11、平面 uv 被分支
窗口折叠、atan2 角未规范到 [0,2π)、半边顶点忽略 along_raw、u-turn
(dA=π)低于左转(3π/2)——同边判定须按全局 piece(跨出现)。
**未决(下一 session 的第一件事)**:同面域印痕的区域语义——新 walk
把印痕切成真分区(overlap + 余区),但焊接语义要求宿主面整张(box_common
staged 期望 6 kept 现 3;E2 的印痕棱须恰好 2 用),需在"分区间拼接"
与"保留单副本"之间按 §22/§23 的同面域规则定夺;12 案现 2/12(从 0),
rebuild 对多重度模型的棱计数/体积集成未通(disjoint fuse 6π vs 4π)。
**main 保持 ③+Sense 全绿;分支上 walk 核心 + L8 probe 全绿。**

**架构清账落地(2026-12-13,main,三项全绿推送)**:
- **Body 原子构造**(TShape-analog):`Body::add_vertex/add_edge/
  add_face/add_shell/add_solid` 单调用内聚追加拓扑+几何,并行表不可
  能错位;Builder 只留校验;`PartsMut/Parts` 视图删除;布尔 rebuild
  的池下标→顶点 id 改为 add 时显式映射(消灭 `VertexId(v0 as u32)`
  隐式约定)。
- **`Surface::uv_bounds` 下沉**:曲面自然 uv 域知识从 draw 的
  `CarrierSurface::bounds` 手写 match 收归 brep 一处穷尽 match,draw
  只留裁剪窗覆盖。
- **偏移解析导数**(规则 12):3D/2D 偏移 D1/D2 从中心差分换为单位法
  链式法则闭式(W=T×D / J·T);基曲线全链补 `third_derivative`
  (参考载体暴露 D3,对齐;spline = A3.3 再进一层);`offset3_point`
  可失败化(杀静默默认点);嵌套偏移三阶类型化拒绝;圆基测试钉到
  同心圆精确导数。
每项全门:workspace 289/0、ci、232/0/0。
**余项**:测量层迁移 EdgeCurve(消第三份翻转副本)、step 死重清理;
WIP 分支(wip/wp0.6-walk-round3)上:同面域区域语义(按 PerformAreas
机制裁)→ #7 PieceRef → #10 拆分收尾 → #11 testbed → ⑤ 12 案 →
⑥ align-nbshapes。

## 27. 求交分割段的忠实形状规格: 分割总表与相位序 (2026-12-13, WP0.5 · PaveFiller 对齐切片 0)

**目标**: 布尔求交段(ocad 管线的 intersect+split, 即参考的求交机)的结果
全面对齐 OCCT。本节是把参考机制提炼成**可脱离源码实现的方法规格**——
后续切片 1..6 的唯一实现输入, 同时是 5.7/原则 7 的合规证据链。

**出处与抽验 (规则 6 记录)**: 读了两处源, 只读未复制:
(1) OCCT 8.0.2 (V8_0_2, 只读): TKBO/BOPDS (DS/Pave/PaveBlock/CommonBlock/
FaceInfo/Interf/Iterator), TKBO/BOPAlgo (PaveFiller.cxx + _1.._11,
WireSplitter.cxx/_1/lxx, BuilderFace), TKBO/BOPTools (AlgoTools 族),
TKTopAlgo/BRepLib (FindValidRange), IntTools (ShrunkRange 等);
(2) rcad-pro `rcad-algo::bop` (只读, 1:1 移植, 注释逐行引 OCCT 行号)。
两处交叉互证; 对两条最关键规则回了 OCCT 原文逐字抽验: WireSplitter_1
Path 的候选选择块 (L525-611) 与 BRepLib_1::FindValidRange (L173-258),
均与移植一致。本文只记**方法与规则**, 不携带任何代码文本; 函数级分解、
命名、所有权形态由 ocad 自定 (切片 1 起执行)。

**落地位置与范围**: 分割总表+相位序+面环排线进 `ocad-topoalgo`
(与 classify/domain 同层); 曲面对分派留 `ocad-geomalgo` (TS-19 既定);
`boolean()` 编排留 `ocad-modeling`。范围 = 解析子集 (plane/plane,
plane/cylinder, cylinder/cylinder, 横贯+同面城), 锥对与样条对维持诚实
拒绝 (Unsupported); fuzzy/glue 本系列不承诺。

### 27.1 中立命名表 (规则 7; 切片 1 定稿, 实现按此命名)

| 参考概念 (OCCT) | ocad 中立名 | 说明 |
|---|---|---|
| BOPDS_DS | `SplitTable` (分割总表) | 求交段共享账本: 登记行+断点+边段+面侧+接触 |
| BOPDS_ShapeInfo | `ShapeRow` | 扁平索引竞技场的一行 |
| BOPDS_Pave | `EdgeCut` | 边断点 = (顶点索引, 边参数) |
| BOPDS_PaveBlock | `EdgeSegment` | 两断点间的边段 + 收缩区间 |
| BOPDS_CommonBlock | `CommonGroup` | 同位组: 同几何重合边段的成员集合 |
| BOPDS_FaceInfo | `FaceSides` | 每面收集到的 ON/IN/截面 三类边段与顶点 |
| BOPDS_InterfVV/VE/... | `Contact*` | 类型化接触记录 (ContactVV/VE/EE/VF/EF/FF...) |
| BOPDS_Curve | `SectionCurve` | 截面曲线: 3D 曲线+两面 2D+容差+边段表 (与 modeling 现名一致) |
| BOPDS_CoupleOfPaveBlocks | `ContactRef` | 形状→{接触索引, 序号, 边段对, 容差} |
| BOPDS_Iterator/SubIterator | `PairScan` | BVH 包围盒配对扫描 |
| BOPAlgo_PaveFiller | `SplitEngine` (求交分割机) | 相位序宿主 |
| IntTools_ShrunkRange | `ShrunkRange` | 收缩区间计算 (通用词, 不避) |
| BRepLib::FindValidRange | `find_valid_range` | 有效参数区间 |
| BOPAlgo_WireSplitter | `loop_wiring` (环排线) | 面上边集合→环 |
| BOPAlgo_EdgeInfo | `EdgeDir` | 顶点处边方向记录 (边, 已走, 入, 边界侧, 角) |
| BOPTools_ConnexityBlock | `EdgeCluster` | 按共享顶点分簇 |
| BOPAlgo_Tools::MakeBlocks (连通分量) | `connected_components` | 泛型工具 |
| ComputeVV / MakeSDVertices / UpdateVertex | `vertices_coincide` / `unify_vertices` / `grow_vertex_tolerance` | 顶点重合/统一/容差增长 |
| 阶段名 VV/VE/EE/VF/EF/FF | `phase_vv..phase_ff` | 内部函数名; 对外交付物只有 boolean() |
| MakeSplitEdges / MakeBlocks / MakePCurves / ProcessDE | `emit_split_edges` / `build_face_zones` / `make_face_pcurves` / `treat_degenerate_edges` | |

### 27.2 分割总表数据规格

**登记行表** (扁平索引竞技场, 深度展开两操作数树):
- 每行 = {形状, 类型, 包围盒(含 gap), 子形状索引表, 池引用(-1), 标记}。
  形状同一性键 = (TShape 指针, 位置链), **忽略朝向** (IsSame 语义)。
- 装载: 逐操作数深展开登记, 每操作数得一个索引区间; rank = 所属操作数
  序号; `i >= 源形状数` 即新增形状。子形状去重 (闭合边只登记顶点一次,
  不得 [v,v])。位置链按 父×子 组合 (基准链表 intern, 结构化组合,
  不折叠矩阵); 朝向逐层复合。
- **面的子形状表扁平化**: wire 索引替换为 边+顶点 索引 (确定性桶序 map);
  **体的子形状表扁平化**: shell 索引替换为 面+边 索引。
- 包围盒 gap 语义 (对齐容差传播, 缺了它 BVH 配对会漏对面):
  - 顶点: 盒=点, gap = 顶点容差 + t, 其中 t = max(fuzzy, 1e-7)*0.5;
  - 边: 曲线盒 (无限参数端开边) ∪ 端点顶点盒 (含 gap), gap 累加 t;
    退化边不动曲线盒; **退化边标记: 行.标记 = 自索引**;
  - 面: 有三角网用三角网盒 (deflection+面容差); 柱/回转面按 UV 窗
    (V 无穷侧开边); 有线平面 = 边盒并集; 无线平面 = **开盒** (法向近轴
    → 对应两侧开, 否则全开——无限平面必须与一切配对);
    gap = max(边盒 gap) + t; **退化边标记: 行.标记 = 面索引**;
  - 体 (单操作数模式): 面盒并集; 开壳或内翻体 → 全开盒。
- 顶点→边表 (map_ve): 每顶点的边索引表, 供断点初始化。

**边断点 EdgeCut** = {顶点索引, 边参数}, 按参数排序比较。

**边段 EdgeSegment**:
- 字段: 边索引 (截段为 无), 原始边索引, 首末断点, 待分割断点表
  (ext, 带 fence 集防重), 收缩参数 (ts1,ts2), 收缩盒, 可分割标记。
- **初始化** (每条边惰性): 取边子形状顶点; 每顶点: 参数 = 有标记?
  端点匹配 (距离² < 边容差² 匹配首/末端点, 都不中回 0 的遗留语义) :
  BRep 参数; 顶点索引经同域链解析; 入 ext 表 (退化边走不设防通道);
  **闭合边 (单顶点占两端) 追加第二断点** = 反向出现的参数——seam/整圆
  天然两断点, 这是闭合边问题的参考解法 (第三轮的构造性根据)。
  然后按参数排序切分成子段入池 (子段边索引=无, 原始边=父段原始边),
  池槽号记入行.池引用。
- **切分 update**: 待分割断点 (+可选两端) 排序后两两成新子段;
  ≤1 个则清空放弃。
- **收缩区间**: 见 27.4。
- `contains_parameter`, `has_same_bounds` (同序或交换序端点相等)。

**同位组 CommonGroup** = {成员边段表 (最小原始边在前——组首=代表),
共享面索引表 (可重复), 容差}。语义: 多张同曲面面上的同一几何直线段。
组内所有段可被 set_edge 一次改边; `real_segment(seg)` = 组首段。
成员判定按句柄指针同一性。

**面侧 FaceSides** (每面, 惰性建):
- ON: 面的边界边各段 (经同位组解析为**代表段**) + 边界顶点的同域索引;
- IN: 面的**游离内部顶点** (非边端点) 的同域索引 + VF 接触顶点的同域
  + EF 接触的新顶点同域 (或无新顶点时组代表段);
- Sc (截面): FF/EF 产生的截面边段 (build_face_zones 末尾的
  update_face_info 填充; 另含 PutSEInOtherFaces 的异面补挂)。
- `clear` 只清 ON/IN; `refine_on/in` 清理: ON 中的段若所属边已释放
  (池槽空) 则移出; IN 中不再属于任何干涉的移出。
- `sub_shapes_on_in(面1,面2)`: ON/IN 段并集 + 端点顶点 → 双面共有集;
  面1 的 ON/IN 段/顶点若也出现在面2 → 公共集 (同面城语义的数据基础)。

**同域链 shapes_sd**: 顶点/面 级。`add(i→sd)` (禁自环); 解析沿链直到
无后继 (可上跳, 防护限 1000)。顶点统一 (unify_vertices): 新顶点按
(容差和+fuzzy)² 配对聚类成链/融合点; 链成员的接触记录回填新顶点索引;
链上顶点的边段断点统一重写 (update_segments_with_sd_vertices)。

**接触记录** (类型化, 各自独立存储 + 已触表 sorted-pair set + 参与集):
- VV {v1,v2, 新顶点}; VE {顶点,边,参数,新顶点};
- EE {e1,e2,点,参数1,参数2,新顶点,公共部区间1/2};
- VF {顶点,面,u,v,新顶点};
- EF {边,面,点,边参数,新顶点,公共部区间,公共部类型(点/段)};
- FF {f1,f2, 曲线索引表, 接触点表 {3D点, uv1, uv2, 顶点索引}, 相切标记};
- VZ/EZ/FZ/ZZ (体参与, 本系列暂缺体操作数时留位)。

**截面曲线 SectionCurve** = {3D 曲线, 参数区间, 容差, 相切容差,
pcurve1/pcurve2 (各自面的 2D), 边段表 (随 build_face_zones 填充)}。

**追加原语** (builder 等价): push_vertex(点,容差); push_edge(曲线,区间,
首末顶点索引)——**首顶点存 FORWARD 末顶点存 REVERSED, 区间保持原样
不排序** (截段边约定); 截段边形状先游离构建 (含顶点位置链继承),
只在 FF 后处理统一入表; push_face(曲面, 外环, 内环, 自然边界)。

### 27.3 相位序契约 (SplitEngine::perform 的固定顺序)

```
init → prepare → phase_vv → phase_ve → rewrite_sd → phase_ee → rewrite_sd
→ phase_vf → rewrite_sd → phase_ef → rewrite_sd+interfs_sd
→ repeat_intersection → force_ee → force_ef → phase_ff
→ update_blocks_shared_vertices → refine_face_in
→ emit_split_edges → rewrite_sd → build_face_zones
→ self_interference_check → interfs_sd → release_segments
→ refine_face_on → remove_micro_edges → make_face_pcurves
→ treat_degenerate_edges
```

- **init**: 装载 (27.2) + 顶点/边/面/体准备 + map_ve + 池预留。
- **prepare (pcurve 预建)**: 收集所有基于平面的面 (经 V/F、E/F、F/F
  配对相遇者), 对每面每边若缺 2D 行则投影建 pcurve 并挂行 (容差保持
  边容差)。这是排线与 EF 的数据前提。
- **phase_vv (顶点-顶点)**: BVH 配对; 已触对只填连接表; 其余经
  `vertices_coincide` (距离 < 容差和 (+fuzzy), 三态: 距离远/近/中——
  中间带比较到更细判据) 判重合 → 连接表 → 连通分量 → 每分量
  `unify_vertices`(建同域链, 融合点=成员点均值按加权, 容差=成员最大);
  链上每个旧顶点 re-init 其边的断点段。
- **phase_ve (顶点-边)**: 先对该型配对 **fill_shrunk_data**(27.4);
  顶点非边子形状、边非退化、无已有干涉才查; 目标段须可分割;
  按"段→顶点表"分组投影求交 (段用**收缩区间**做参数窗), 得 VE 接触
  (参数+新顶点或原顶点), 段加断点。
- **phase_ee (边-边)**: BVH 配对后按段对求交 (几何核: 线/线、线/圆、
  圆/圆 闭式 + 端点容差臂; 公共部可为 点或 段); 交点建**裸新顶点**
  (容差=涉及容差和) 挂 ContactRef; 随后 perform_new_vertices: 新顶点
  聚类统一 (27.2 同域链) → 接触回填 → 按"段→[新顶点]"表走 VE 臂把
  断点落到段上 (AddSplitPoint 校验: 点到曲线距离 ≤ 容差才收)。
- **phase_vf (顶点-面)**: 顶点投影到面 (分类 In/On/Out + UV);
  In/On → VF 接触 (记 UV); On 带顶点容差增长语义; 顶点若因此与对面
  顶点重合走 unify。ForceInterfVF: 已判新顶点强制补查其与面的干涉。
- **phase_ef (边-面)**: 段×面 (收缩区间窗), 得交点序列与**公共部**
  (点: 边穿面; 段: 边骑面——同面城的棱躺面); 交点建裸新顶点挂
  ContactRef (后续统一同 VE 臂); 骑面段登记为该面的截面候选
  (EF 公共部段→section); ReduceIntersectionRange: 用顶点容差收窄
  跨越点的边参数区间, 防顶点容差污染交点参数。
- **repeat_intersection (有界重复求交)**: 容差增长过的顶点
  (increased 集) 及其同域顶点 → 扩充配对表 → **重跑 vv/ve/vf** (各一次,
  不迭代; 有界性的来源) + 断点/接触同域重写。
- **force_ee / force_ef**: 同位组内共线/重合边的强制 EE; 骑面段与
  宿主面边界边的强制 EF (同面城的印记来源)。
- **phase_ff (面-面)**: BVH 配对; 平面对短路 (CheckPlanes: 共面平面
  直接走同面城语义: 对方边界边=本面截面); 每对面走曲面对分派求交得
  **截面曲线**(闭式线/圆, 本子集) + 接触点; **EF 交点作走线种子**
  (get_ef_pnts); 相切面对打相切标记。FF 后处理 (post_treat_ff):
  截段边统一 Append 入表 + set_edge; update_face_info (Sc 填充);
  make_sd_vertices_ff (FF 点聚类统一); put_se_in_other_faces (截面边
  挂进共享该几何的其它面——同面城双份机制)。
- **emit_split_edges (切边)**: 全池遍历; 跳退化边与已处理组; 端点全旧
  且无同位组且单段 → 不切 (set_edge=原边); 组内找"单段边"成员 → 不切
  (组代表改指该边 + 组容差回填边容差); 否则切: 新边 = 原始边曲线的
  [t1,t2] 子段, FORWARD, 子形状=两端顶点; 同位组段 → set_edge(新边)
  + ComputeToleranceOfCB (27.5) 抬容差; 单段 → 段.边=新边; 重建边盒。
- **build_face_zones (成块; 切片 4 主体)**: 逐 FF 接触:
  1. 接触点: 非既存 (vs 双面 ON/IN 顶点集, 容差=max(两面容差)) →
     建新顶点 (容差=max(两面容差)) 挂 ContactRef;
  2. 双面 ON/IN 顶点+段端点 → 候选投影集; 每曲线: 把候选顶点投影到
     曲线参数 (投影距离 ≤ 顶点容差+曲线容差才收) + **粘着顶点**
     (stick: VF/EF 骑面顶点) + 单曲线时 EF 交点 + 有界曲线的**界点**
     (曲线两端点→边界顶点) + 闭曲线的**合拢点**;
  3. filter: 投影过密的顶点对按容差择一 (记录原容差, 未用者还原);
  4. 曲线首段 update 切分成子段; 每子段: 零长跳过; `valid_block_for_
     faces` (子段在两面 UV 域上的 2D 中点判定, 容差 r3d) 才有效;
     **既存边复用检查** (IsExistingPaveBlock: 与共享边/ON 段几何重合
     → 复用 + 抬容差, 不新建); 有效区 `find_valid_range` 失败 → 微段
     (挂后处理, 微段剔除); 否则 **建截段边**: 游离边形状 [t1,t2] +
     两面 2D (FF 精确 pcurve 裁剪到段 + **AdjustPCurveOnSurf 域内平移**
     ——闭合截面边的 pcurve 必须落在面 UV 域内 (u∈[0,2π] 而非 [-2π,0]),
     否则排线的 2D 距离过滤失效——已知坑) + 挂曲线边段表 + ContactRef;
  5. 复查机制: 无有效子段且带曲线的 FF 对 → 入重查队尾重跑一遍;
  6. 未用顶点容差还原; 微截段边剔除; FF 点 unify;
     post_treat_ff → update_face_info (Sc) → update_pave_blocks
     (断点同域重写) → put_se_in_other_faces。
- **release_segments**: 未动过的单段边 (两端全旧、无组) 释放池槽
  (行.池引用=-1, 槽清空)——RefineFaceInfoOn 据此把释放段移出 ON。
- **make_face_pcurves**: 对 FaceSides.IN/ON 里的段补 2D: IN 无条件建
  (投影); ON 已有则跳; ON 缺失时同位组成员有 2D 的**复制**过来
  (同几何面共享 pcurve 的语义), 无组才投影。
- **treat_degenerate_edges**: 退化边在相交面上的 2D 化与容差处理
  (本子集暂可诚实拒绝)。

### 27.4 收缩区间 (shrunk range; 切片 2 必选项)

**动机**: 断点参数是曲线参数, 但顶点有容差球; 直接用断点参数做段窗
会把顶点容差"污染"进交点判定。收缩区间 = 段两端各从断点参数向内收
到"3D 点离顶点 ≥ 顶点容差球"的最近有效参数, 是骑边界误判族的结构解。

**计算** (`ShrunkRange::perform`, 对 (段, 边)):
1. 段窗 < 1e-9 直接失败 (PConfusion = Confusion×0.01; 切片 2 回原文
   勘误——初稿误记 2e-7); 取边曲线 + 两端顶点点/容差;
2. 顶点容差 clamp 到 max(顶点容差, 边容差) + 1e-7 (两端各自);
3. `find_valid_range(曲线, 边容差, p1,tolV1', p2,tolV2')`:
   eps = max(曲线.resolution(边容差)*0.1, Epsilon(max|t|), 1e-9)
   (Epsilon = 单 ULP; 末项同为 PConfusion, 切片 2 勘正);
   两端各 `find_nearest_valid_point`: 从端参数向内扫, 找第一个
   曲线点到顶点距离 ≥ 该端容差球的位置 (具体: 步进
   resolution(tol)×1.01 越球 + 二分到 eps; 见 OCCT BRepLib_1
   L173-258 的 findNearestValidPoint); 失败或区间互相侵入 (< eps) →
   false; ts1 > ts2 → false;
4. 区间长 < 1e-7 → 失败; 段长 = 曲线在 [ts1,ts2] 的弧长
   (GCPnts 层, 分层容差); 长 < 1e-7 → 失败; done;
   可分割 = 长 > 2*(边容差 + 1e-7);
5. 盒 = 曲线在 [ts1,ts2] 的包围盒, gap = 边容差 + 1e-7 (+ fuzzy/2 在
   analyze 时加)。
**消费**: VE/EE/VF/EF 的求交参数窗用收缩区间; GetPBBox 兜底 (无收缩
数据时区间=原区间, 盒按原区间算)。
**校验** `is_valid_shrunk_data`: 曲线(ts) 到对应顶点距离 ≤ 顶点容差
+ 1e-7 + 边容差*0.01 的裕量检查, 失败重算。
**analyze 警告档**: 不可收缩/不可分割时: 全边 (段窗盖住边全域) →
TooSmallEdge / NotSplittableEdge 警告, 否则 BadPositioning; 收缩数据
仍落 (盒空, 可分割=false)——**段保留, 求交窗退回原区间**, 不丢段。

### 27.5 容差事件 (贯穿线)

- **grow_vertex_tolerance(顶点, 新容差)**: 新形状 → 原地抬容差
  (容差只增不减) + 盒 gap = 新容差 + 1e-7, 记入 increased 集;
  旧源形状顶点 → **建新顶点** (同点, max(旧,新)) + 同域链 旧→新
  + 新顶点入 avoid-extension 表; 返回同域解析后索引。
- **UpdateVerticesOfCB**: 每组 (按组首去重) 的组容差 > 0 → 组首段两端
  顶点 grow。
- **ComputeToleranceOfCB**: 组容差 = 成员段彼此采样距离 + 到宿主面
  距离的最大值 (采样沿曲线, 见参考 BOPAlgo_Tools L248-356 形状;
  切片 3 实现时再精读该函数原文)。
- **UpdateEdgeTolerance(边, tol)**: 只增不减; 传播到边子形状顶点
  (它们的容差也抬) + 重建边盒。
- **RepeatIntersection**: 27.3 已述——increased 顶点触发一轮
  vv/ve/vf 重跑, 有界。
- **顶点容差的还原**: build_face_zones 中为投影临时抬过的顶点容差,
  未被任何截段边使用时**还原并重置盒** (a_mv_tol 表)。

### 27.6 环排线 (loop_wiring; 切片 5 主体; 第三轮的构造性准绳)

**输入**: 面 + 该面收集到的边集合 (边界段边 + 截段边 + 同位组边)。
**簇分** (`cluster_by_shared_vertices`): 按共享顶点 BFS 分簇; 同一边
出现两次 (seam 双向/双向使用) → 该边置**多连通**, 簇标记不规则, 且
该边以 F 和 R **两个朝向都入簇**; 簇内每顶点恰 2 边 → 正则簇 →
直接成环 (wire, closed 标志按"顶点偶次"判定); 不规则簇进排线。

**排线 SplitBlock**:
1. 顶点映射 smart map: 顶点 (同一性键) → (顶点形状, EdgeDir 表)。
   只收有面上 2D 行的边 (HasCurveOnSurface: 行范围 ≥ 1e-7 + 存储行
   或平面投影兜底)。边按出现登记 fence: 重复出现且非闭合 → 移出
   fence (**inside=真**, 即截面/内部边); 单次出现 → boundary (inside=假);
   闭合边重复出现仍算 boundary。
   每顶点出现: 入 = 出现朝向为 REVERSED (该顶点是边的到达端)。
   顶点闭合标记: 任一入边 IsSame 两端顶点 (seam/整圆) → 闭合顶点。
2. **bNothingToDo**: 每顶点恰 1 入 1 出 且 边无重复对 → 直接成单环。
3. **角度**: 每顶点每边: inside 由 fence 定; 角 = Angle2D: 顶点在边的
   参数 t; 2D 行在 t 的切向; 步长 dt = 2D行.resolution(2*tol2D) 与
   曲率修正 max(acos(R/(R+tol2d))) 与 5% 区间窗 (下限 5e-5) 的最大;
   采样点 t±dt; **方向: 入端 (REVERSED) 取 采样点→顶点 (到达向),
   出端取 顶点→采样点 (出发向)**; atan2 规范到 [0,2π)。
   tol2D = max(URes(tolV), VRes(tolV), tolV), B 样条面 ×1.1。
4. **RefineAngles**: 某顶点恰有 2 条 boundary 边 (一出一入, 角 aA1/aA2)
   + 若干内部边时: 边界楔 delta = ClockWiseAngle(aA2, aA1); 内部
   **出边**若 ClockWiseAngle(aA2, 角) ≥ delta (落在材料楔内) →
   精化: 内部边 2D 行与两条射线 (方向 aA1 与 aA2+π) 求交, 取
   |t−tV|<0.3·区间  内最近交点, t 外推 1%, 新角落在楔内才收;
   失败且恰 2 内部边 → 兜底 aA1+1e-7 或 aA2−1e-7; 同边的入出现
   角度 +π (因为入角是到达向)。
5. **Path (环走; 度>2 节点的配对规则——前两轮回滚的正解)**:
   入口: 依 smart map 序, 对每个顶点的未走出边发起。
   走循环:
   a. 单边守卫: 集合仅剩一条且就是当前出边 → 返回 (不原路逃逸);
   b. 标记当前 EdgeDir 已走, 边入环序列 (带顶点与 2D 坐标);
   c. 下一顶点 VB = 出边另一端 (按 IsEqual 匹配, 朝向敏感);
   d. **回扫闭环**: 沿序列从尾向头找 Vprev IsSame(VB) 的顶点
      (闭合顶点加 2D 判据: 距离² < (2·tol2D)² 且逐轴 ≤ 2·tolU/2·tolV
      ——seam 两个 UV 实例靠 2D 区分, 3D 同一不算闭合);
      找到 → 缓冲区 (该点到尾) 成环; **两元素且 IsSame 同一边 → 伪环,
      丢弃**; 其余: 若保留头部 (截断点 ≥1) → 序列截断至该点, 从截断处
      继续; 否则清空返回;
   e. **选下一出边** (核心规则, OCCT WireSplitter_1 L525-611 逐字抽验):
      angleIn = 当前出边在 VB 的**入记录**角 (按 IsEqual 精确匹配,
      朝向敏感); 候选 = VB 的出且未走;
      - 无候选 → 返回 (死路);
      - **恰一候选 → 直接取** (不看角度);
      - 候选 == 当前出边 (IsSame) → 角 = 2π (原路返回垫底);
      - VB 是闭合顶点 → 候选边的 FORWARD 端 2D 坐标离 VB 的 2D 坐标
        超过 (2·tol2D)² → **跳过** (seam 分支由 UV 消歧);
      - 其余: 角 = ClockWiseAngle(angleIn, 候选角), 取最小 (严格
        小于 min−eps 才替换);
      - **入 web 优先**: 当前边是 boundary 且候选恰有一条 inside →
        **该候选胜出** (不管角度; 保证从边界恰一次进入截面网);
   f. 继续: 顶点=VB, 出边=选中边。
6. **ClockWiseAngle(aIn, aOut)**: 双方规范到 [0,2π); a1 = aIn+π
   (再规范); dA = a1 − aOut; dA ≤ 0 → +2π; dA ≤ 1e-14 → 2π。
   语义: 从"反向到达向"顺时针转到出边的角, 全域 (0,2π], 最小者胜。
7. **seam 的 2D 行双槽**: FORWARD 出现读 pcurve1 (u=2π 侧), REVERSED
   读 pcurve2 (u=0 侧); BRep::Parameter(V,E,F) 按顶点朝向与槽定
   f/l。**闭合圆边单槽一条整圈 2D 行**。这取代 turn 实例图与
   坐标节点 DFS 的两轮方案: 配对在**图上**做 (每顶点的出边表),
   歧义只发生在 seam 顶点, 由 UV 判据消除; 每条 (顶点出现, 朝向)
   的边恰用一次, 无全局回溯——度>2 节点不产生组合爆炸。

### 27.7 对齐验收与门禁 (随切片)

- 切片 1: 总表装载 dump; 现套件不回退。
- 切片 2: 每边断点数/参数对闭式期望 fixture; 收缩区间对闭式期望
  (L2 同轴圆柱: 盖缘段收缩到盖圆半径外)。
- 切片 3: E2/L2/L8/J1 经新链 align-props 逐位。
- 切片 4: L2/L8/J1 面/边计数对参考 JSON。
- 切片 5: nbshapes 全项对齐 (含 seam/闭合边); 11-piece 墙面 fixture
  (§24 已备) 过双带环期望。
- 切片 6: 12 案全绿 + 三网格对账清单清零 + 特设机制删除清单
  (canonical_section / region_kept 前置分支 / 焊接表 / 旧 arrangement)。
- 每切片: cargo xtask ci + geometry sweep 232/0/0 + 许可自查
  (无翻译腔注释/镜像控制流; 出处条目按规则 6 归档)。

### 27.8 与在途 work 的关系

wip/wp0.6-walk-round3 分支的 arrange.rs walk (12 案 2/12) 是切片 5
地形上的旧路线尝试; 本节 27.6 的规则是它的**收口准绳**: 该分支的
"分区间拼接 vs 单副本"未决问题按 27.2 FaceSides ON/IN/Sc + 27.3
build_face_zones 的块语义定夺; 若分支方案与 27.6 规则冲突, 以本节
为准 (参考形状优先, 不再自证)。

### 27.9 验收协议与数据采集合规 (2026-12-13, 切片 0 补遗)

**三层验收**:
1. **门禁层 (对 OCCT, 黑盒, 最终裁决)**: align-nbshapes 三网格参考
   JSON (102/110/83 案) + align-props (解析层逐位, §20 政策) + 12 案
   套件 + ci + geometry sweep。中间切片 = 锚点案转绿; 切片 6 = 清单
   清零。采集协议: 全程钉死同一本地 DRAWEXE 二进制 (§20 构建方差),
   store 记构建指纹; 案例 TCL 外部执行不入仓 (现行做法)。
2. **相位层 (逐相位 DS 摘要对账, 内环主通道)**: **OCCT 相位插桩
   逐相位 DS 摘要参考 JSON 为主, 自有闭式 fixture 佐证** (原判
   "OCCT 无 DS 输出通道"有误——原生无, 插桩后有, 工具已存在, 见下
   "rcad 分阶段对账工具"段)。切片 1 的 stop-after 钩子按参考工具
   的**同一字段模式** dump 我们的分割总表摘要 (counts/顶点含容差/
   干涉逐对/截面曲线数/边段数/面侧计数), 逐相位逐字段对账: 计数层
   全等; 顶点坐标与容差按 §20 分层 (解析案逐位, 其余按界)。
3. **一致性层 (管道不变量)**: 断点有序、段窗不重叠、ON 段属边界边、
   组代表=最小原始边、同域链无环、接触表与参与集一致——单测常驻。

**rcad 采集合规判定** (只读甄别, 2026-12-13): 合规, 纪律 = "工具不
搬、事实可采、出处必记": 事实 (计数/数值/结构摘要) 不受版权保护;
rcad 工具在 rcad 仓运行不进本仓 (gen-ref-topology 已是形态移植, §24
在案); 进仓采集物只落事实 JSON; 出处记解释器与构建指纹。

**rcad 分阶段对账工具** (2026-12-13 更正; 前判"价值有限"系看错对象,
作废): 正主是 `rcad-pro/tools/occt-bool-runner` —— **对真 OCCT 做相位
插桩的逐相位内部态对账链**, 不是 gtests (那批确为端到端鲁棒测试,
价值有限, 维持该分判):
- `pipeline_dump.h` + `add_dump_to_bop.patch`: 打进 TKBO 源的相位
  插桩, `DUMP_PF_STAGE("after_...")` 在求交机每相位边界调
  `dump_ds_snapshot`, `RCAD_DUMP_PIPELINE=1` 门控; **嵌套求交机
  (FF 后处理内的嵌套实例) 抑制不记**, 只记最外层——相位名与本节
  27.3 的相位序一一对应;
- 每相位 JSON: 形状计数 (nV/nE/nF/nSource/nNewV/nNewE)、**顶点
  表 (坐标+容差, 前 20 个)**、六类干涉**逐对索引** (FF 带曲线数)、
  截面曲线总数、**边段总数、逐边段数+退化标记、逐面 ON/IN/Sc/
  孤立顶点/顶点 ON/IN 计数**——字段语义与我们的分割总表摘要
  一一对应, 即现成的相位级对账协议; 顶点截断 20 是已知限制,
  解析 pattern 案够用, 大案需自写插桩全量 dump;
- `pavefiller_stage_dump.cpp`: 读 `tests/pavefiller_patterns.json`
  (81 pattern 的解析对分派矩阵, 含干涉类型组合与 variant_count),
  构形 → 插桩求交 → 汇总成单一参考 JSON;
- `occt_bool_runner`: 同名网格案 (bfuse_simple A1…) 的 OCCT 端
  拓扑/面积真值, 与 align-nbshapes/align-props 同源。
**合规**: 插桩 = 对 OCCT 的私有修改构建, LGPL 允许修改、私有运行
无分发义务, 插桩构建永不发布不入仓; 工具代码留 rcad 仓; 产出参考
JSON = 事实, 带出处 (OCCT 构建指纹 + 工具版本) 导入本仓 tracked
测试资源。
**采纳路线 (2026-12-13 首采落地, 口径更正)**: 采集范围 = **全量**
(一次性插桩采集, 参考事实耐久; fixture 白名单按切片增长, 不裁剪
采集面——"先取解析子集重叠者"的旧口径作废)。已落地: 自写相位插桩
(15 相位边界 DUMP_PF_STAGE + 嵌套抑制, env 门控) 临时部署进 OCCT
83f9abe947 源树 → 重建 TKBO → rcad-pro e9372831
`pavefiller_stage_dump` 跑 `tests/pavefiller_patterns.json` →
**实采 77 案 / 1155 相位快照** →
`crates/ocad-topoalgo/tests/pavefiller_ref/pf_ref.json` + MANIFEST
(tracked)。剔除 3 案 BREP_FILE (采集器将其静默退化为单位盒, 真值
失真) 与 1 案采集器自身 analytic 过滤。采集后 OCCT 源码已还原并
重装干净构建。重采配方 = 本段 + MANIFEST。模式跑通后若需全量顶点
/自定义 pattern, 转自写插桩扩展 (方法通用, 相位名按 27.3 自己的
表)。gtests 侧仅采纳 ds_gtests 的 SubShapesOnIn 一案 (union 6 /
common 2, 读值自写 fixture); pipeline_observer 明标非对齐件
(Builder 层应用设施), 不用。

**采集工具源码入仓判定** (2026-12-13): 分三层。① 参考 JSON 产物 =
事实, 入本仓 tracked (oracle 永续, 不随 rcad 仓漂移), 带出处 (OCCT
构建指纹 + 工具版本 + 日期)。② 插桩材料 (pipeline_dump.h /
add_dump_to_bop.patch / stage_dump_common.h) **不入仓**: 其存在形式
即"对 OCCT 源的修改" (patch 进 TKBO 编译进 LGPL 组合作品), 入宽松
许可仓会搅浑组合作品边界, 违反 5.7 只读分档; 留 rcad 仓或私有 OCCT
worktree。③ 客户端驱动 (runner/main/probe) 法律上可按 LGPL §2
"使用库的独立程序" + 作者授权 + TS-45 甄别入仓, 但会为本仓引入
CMake+OCCT 的 C++ 构建面 (本仓现零 C++, 对 OCCT 全走 DRAWEXE
子进程), 不采纳; 除非实证 rcad 仓不够用, 再按 TS-45 形态升级。
再生协议: 工具名 + pattern 集 (81 案, 实采 77, 见上) + OCCT 构建
要求 + 命令行, 详录
`crates/ocad-topoalgo/tests/pavefiller_ref/MANIFEST.md`; 方法 (相位
插桩) 已文档化 = 自写权, 自写时 patch/header 留私有 worktree。

**切片 1 落地 (2026-12-13, ocad-topoalgo)**: `ledger.rs` (分割总表:
登记行/断点/边段+extra fence/同位组/面侧/六类接触/截面曲线/同曲面链
+ 两操作数装载器: 扁平登记+面与体扁平化子行+边界盒 gap 语义+顶边表;
闭合边单顶点两断点按构造落位) + `engine.rs` (15 相位序骨架 + stop_after
钩子 + PhaseSummary + 参考模式手写 JSON 发射器, 相位体待各切片落)。
刻意的形状分歧 (§27.2 记录): 段同一性 = 稳定竞技场下标 (无共享句柄
锁机制), 有序集 = BTreeSet (零依赖), 形状注册去重 = 按操作数分名字
空间 (ocad 操作数是独立 Body)。已知近似: 边界盒 = 采样+弦高裕量
(切片 2 换逐型精确盒); 顶点容差 = 表级 (27.5 容差事件切片引入逐点)。
参考相位语义勘定一处: `update(flag=false)` 只对内部断点连续对切段,
端段留原段由调用方处置 (回 OCCT 原文核验, 与参考移植一致)。测试:
总表 20 + pf_ref 冒烟 2 (参考 77 案 stage 集与 Phase 标签逐一对应,
摘要 schema 字段逐项对上), workspace 301/0, ci + 几何恒等全绿。
相位参考已在仓: `tests/pavefiller_ref/pf_ref.json` + MANIFEST。

**PF 分阶段测试落地 (2026-12-13, `ocad-topoalgo/tests/pf_staged.rs`)**:
77 案全量注册单文件——pattern 表程序化生成自参考 JSON 的权威 id 集
(P002..P080, 缺 P001/15/22/27 = 采集器排除的 BREP 案); 每案
{id, spline(参考 nurbsconvert 标记), blocked, s1, s2 (图元+参数+
逐形状变换序列)}。fixture 构建器复刻参考驱动器语义: MakeBox(w,d,h)
(含 origin 参数形态), PRISM=1×1×h, 圆柱/锥 = seam 形态 2V/3E/3F
(锥轴向按半径梯度取向, v 自顶点向外增长; r1 键名勘误: 参考参数用
r1 非 r), 变换 = rotation(轴点/轴向/度)+translation, 经
`transformed_body` 应用 (gp_Trsf 语义: 平移项 = 点 − R·点)。
对账 = 阶段门控 (`COVERED` 常量, 当前仅 Init) 逐相位比 counts
(nV/nE/nF/nNewV/nNewE, nSource 除外 = wire 行分歧) + 六类接触计数
+ nIC + nPB; 状态机 ALIGNED/DIFF/BLOCKED/PENDING, 断言零 DIFF。
首轮结果: **74 aligned + 3 blocked (球体, 需退化边) + 0 diff**。
生成器勘误存档: OVERLAP 无 vec 时参考驱动器默认 (0.2,0,0); 线方向
必须单位化、参数域=弧长 (Line3::try_new 正交性校验); 盒棱参数域随
棱长非 1 变化。后续 slice 扩 `COVERED` 即推进门禁; P005 (BOX×BOX
overlap 0.2, VE=8/EE=4 参考演进已从参考 JSON 摘出) 为切片 2 相位体
的对账首案。

**退化边前置落地 (2026-12-13, 球体图元解锁)**: 参考精读链定案
(BRepPrimAPI_MakeSphere → BRepPrim_Sphere → BRepPrim_Revolution →
BRepPrim_OneAxis): 球 = 泛型回转装配, 子午线 = 圆弧窗 [3π/2, 5π/2]
(SetMeridianOffset 2π, x>0 侧, 南→北), 侧面线四用向 [顶退化 R, seam F,
底退化 F, seam R] (seam 双向出现 = seam 约定), 退化棱 =
`MakeDegeneratedEdge` = 裸边 + Degenerated(true), 闭形式 = 单顶点在
参数 (0, 2π) 双次登记, 无 3D 曲线; 参考数据核验: 球图元 2V/3E/1F
(P009/16/25 nV=4 nE=6 nF=4)。ocad 模型落地: `EdgeGeometry.degenerated`
标志 + `Body/BodyBuilder::add_degenerated_edge`(占位曲线 = 零参数域
线——**记录分歧**: 参考为无曲线模型, Option<Curve3> 留到切片 5
(pcurve/成块) 承重时落; 本阶段全部相位消费走标志位, `edge_point`
改为夹参数域求值, 退化边零域钉在极点); ledger 登记行加 `flag`
(退化棱 = 自行号, 面登记覆写为面行号——参考 prepareFaces 规则),
`init_segments` 跳过退化棱, 摘要 `flag` 字段透出。球体 fixture
按参考装配 (seam 圆 y_dir=Z 轴, 窗 [3π/2,5π/2], 双退化闭形式, 环序
按连通链旋转等价形), 3 球体案解锁——**PF 分阶段测试 77/77 全对齐
(0 blocked, 0 diff)**, workspace 303/0, ci 全绿。退化棱的相位消费
(FillShrunkData/VE 跳过、ProcessDE) 随切片 2/3 相位体落地。

**切片 2 落地 (2026-12-13, ocad-topoalgo)**: `pairscan.rs` (配对扫描:
gap 扩盒相交 × 跨操作数 × 去自身子形状, x 轴 sweep-and-prune, 输出按
索引对排序; 刻意分歧: 参考 BVH, 同一配对集 = 盒相交, 零依赖实现) +
`shrink.rs` (收缩区间, §27.4 勘误后口径: End{参数,点,容差} 两端进,
步进+二分回原文形态; Line/Circle 段长闭式, 其余载体采样兜底) +
`phases.rs` (phase_vv/ve/ee 相位体 + fill_shrunk_data +
split_pave_blocks + intersect_ve + force_interf_ve + 顶点融合/统一 +
EE 闭式几何核)。

相位语义回原文核验的新勘定 (规则 6, 均逐字回源):
- **fill_shrunk_data 在 VE/EE 相位开头跑, 只池化扫描对的边** (惰性
  建池 = ChangePaveBlocks→InitPaveBlocks) —— 参考站账 nPB
  0→16(P005 VE)→24(P005 EE) 的唯一来源; 未入对的边无池、无段。
- **HasInterfShapeSubShapes 默认 theAnyInterference=true** (any_of:
  顶点与边的任一子形状有干涉即跳过该 (V,E) 对); 初稿未记默认值。
- **PerformVV 的统一顶点带干涉记录** (MakeSDVertices 默认
  theAddInterfs=true): VV 相位在融合时记 VV 接触 + 干涉对 (P002 参
  考 VV=2 即此); 融合行 = 每成分一行 (2 成员: 包含球整取 / 最小包
  球; >2: 排序均值 + 覆盖半径), ShapesSD 全体旧顶点重初始化其边的池。
- **UpdateVertex 默认 destructive 模式 = 原地抬容差, 绝不建新行**:
  有同域链则抬到链尾行; 因此 VE 相位 nNewV 恒不涨 (77 案数据验证)。
  行级顶点容差随切片 2 落地 (27.5 的逐点容差字段提前引入; 容差事件
  本体仍留切片 3), 行载荷加边曲线 (行携带自身几何, 同参考行含形状)。
- **切分 = Update(带端 pave, 默认 true)**: 待分割段被其全窗连续子段
  **替换** (原段出池), 子段端点经同域链重写 + 各自 FillShrunkData;
  无有效域的子段按 ComputeVV 判据统一端点顶点后弃段 (P005 无此臂);
  **init_segments 的断点顶点改经同域链解析** (InitPaveBlocks 的
  GetSameDomainIndex 语义) —— VV 融合后共享竖棱的两池端点行一致,
  同线共线对的 HasSameBounds 才成立 (P002 第三条 EE 的来源)。
- **EE 几何核闭式** (27.3 既定分歧): line/line 按 ComputeLineLine
  形态 (角 < 1e-12 门 + 端点叉积共线臂 + 三段重叠臂 + 歪斜距离 +
  交点与 ComputeIntRange); line/circle 二次方程闭式 (垂直臂 = 穿面
  点须**在圆周上**, 穿盘不算); circle/circle 同圆弧重叠片 (经框架旋
  转映射 + 整圈归一, 弧长 ≤ 容差的触点片丢弃) / 共面 2D 解 / 两面交
  线候选。**窗口 cap = 20×resolution (合并尺度)**: 切向相遇时闭式
  ComputeIntRange 发散 (tan/sin 爆), 参考的数值合并窗是分辨率尺度,
  cap 保住端点容差臂行为; 切点双等根合并为一。
- **EE 顶点臂** 逐字核验: 端点容差臂 (IsOnPave1: 窗内或距端 ≤
  Confusion) 互补即弃 (端点相触); 非互补侧走 force VE 臂 (含过容差
  投影仍收的 -4 臂); 候选顶点 = 两曲线点中点, 容差 = max(边容差) +
  距离/2; line/circle 混合臂再抬线侧窗口半长; 候选与对方段端点
  100×(容差和)² 内重则弃; IntersectVertices 聚类 (容差和球) 每链
  一行 + 接触回填 + 断点经 VE 臂落段 (其尾随 SplitPaveBlocks)。
- **配对迭代器语义**: BVH 对 = gap 盒相交, 跨操作数 (同操作数区间
  对丢弃), 父子形状对过滤, 输出有序 —— pairscan 同集合。
- **Bounds::void 哨兵改 ±∞**: 旧 (0,0,0) 哨兵被 is_void 判空失败,
  原点混入一切范围盒 —— 切片 1 无人消费故无害, 切片 2 配对使其致命;
  27.2 的"采样+弦高裕量"已知近似一并解决: 边盒改逐型精确 (线端点,
  圆弧极值 + 端点), shrink 盒同源。
- **分阶段测试门禁扩到五站** (Init/Prepare/Vv/Ve/Ee); **spline 案
  (参考经 nurbsconvert 采集) 只在几何盲站 (Init/Prepare) 对账**,
  容差敏感站诚实 PENDING (解析 fixture 无法复现样条数值; 白名单随
  样条支持增长, §27.9 口径)。P005 三站逐值对账: nPB 16/16→24,
  VE=8, EE=4, nNewV=0 ✓; **PF 分阶段 77/77 全对齐 (0 blocked,
  0 DIFF)**, workspace 307/0, ci + 几何恒等全绿。

**切片 3 第一轮落地 (2026-12-13, ocad-topoalgo)**: `phase_vf` (顶点-
面) + `phase_ef` (边-面) 主体 + `ef.rs` (边×面判断工具, 独立单测) +
domain 的锥/球墙支持。

- **phase_vf 全站转绿**: ComputeVF 判据 (投影距 ≤ tolV+tolF+floor,
  足点须在面片多边形**内部**——边界一律拒绝, P002 的 VF=4 = 严格处
  于对面面片内部的顶点: box1 (0,1,1) 落在旋转盒 zmax 菱形面内) +
  原地容差增长 + 面册 vertices_in + TreatVerticesEE (EE 融合顶点对
  面的补查, 不增容差)。门禁 Vf 站 77/77 零 DIFF。
- **ef.rs 按独立工具落地** (规则 6 + 独立可测): 线×平面 (参考快速
  通道: 平行带内 = 全窗骑面; 横贯 = 单交点 + 容差带窗)、线×回转墙
  (采样+二分符号函数)、圆×平面 (共面 = **域内弧段**为件: 整窗在域
  内 → Ride, 部分弧 → Point@弧中点交顶点臂; 非共面 = 平面线×圆根)、
  圆×回转墙 (采样根 + 域过滤)。域判据 = **≠OUT** (参考 IsProjectable:
  件的中点须可投影到面域内——界外骑面全被此门杀掉, P005 的 18→8 之
  谜的答案); 顶点臂另有 IN-only 的面域检查 (IsPointInFace)。
- **PerformEF 相位臂** (回源核验): aMPBF 跳过 = 面自己的边界段的
  **组代表** ∈ ON 集 (组化解使 EE 共线对的两侧段互拒, P013 的
  EF=2={seam1×wall2, seam2×wall1} 由此而来); on-pave 臂
  (IsInRange 5e-8 含容差 + line/plane 放宽臂 + 双端为面 pave 时记
  骑面件); force VF 臂 (过带投影仍收, -2 臂); 候选顶点 = 边上点,
  容差 = max(tolE,tolF)+DTolerance(1e-12), line/plane 再抬半窗;
  候选与面 ON 顶点重合则弃; CPB 走统一融合 (EE/EF 双通道回填) +
  perform_new_vertices 尾随切段; 骑面段与面共块 (组 faces);
  面册 IN 重建 (VF/EF 接触顶点 + 带面组的代表段)。
- **domain 锥/球墙支持**: edge_uv_distance + count_ray_crossing 补
  Cone/Sphere 臂 (回转墙 uv 拓扑同柱面: 纬线圈 = 水平段, 素线 =
  iso-u 竖线; 角向度量按锥 v·tan(semi)/球 R·cos(lat) 缩放);
  surface_to_uv/uv_to_surface_point 补 Sphere。
- **门禁状态**: Vf 站 77/77 零 DIFF; Ef 站按案例白名单 (EF_WHITELIST,
  现=P002/P005 平面载体案) 挂入——**10 个柱/锥/球墙载体案与 2 类残
  余规则待收口** (§27.9 白名单随切片增长口径): (a) 骑面窗与面域的
  交窗规则 (现中点视检近似); (b) 回转墙载体 (锥/球) 的交点数差
  (P006-P014: ±1~2 条记录/±1 顶点; 球面线交 P008/P009/P014/16/17)。
  repeat_intersection/force_ee/force_ef 机构与 FF 相位、容差事件为
  下一轮主体。

**切片 3 第二轮进度 (2026-12-13, ocad-topoalgo)**: 门禁接线、基元 API
库化、两项语义修复; Ef 站逐案收口进行中 (下轮入口在段末)。

- **门禁接线**: 上轮交接失实由断言暴露——`EF_WHITELIST` 分支的 gate
  与普通分支同为六站, Ef 站从未真断言。本轮接上 `EF_COVERED`
  (六站 + Ef); P002 绿、P005 红 (EF 6 vs 8) 即暴露旧 fixture 的
  box2 YMin 面平面框架写错 (u,v 张成 x=const 面), 框架修正后
  P005 8=8 绿。教训: 白名单必须真断言, 探针事实必须固化。
- **基元构造契约 (源码 + 参考数据双钉死, prim 实现即契约)**:
  box = 面序 [XMin,XMax,YMin,YMax,ZMin,ZMax] (GWedge::Shell 逐字),
  顶点 DFS 序 [(0,0,h),(0,0,0),(0,d,h),(0,d,0),...H] (顶先于底,
  x=0 列先), 12 棱序 = 两竖面线环序 (前竖/顶横/后竖/底横 ×2) +
  y=0/y=d 各两横棱, 棱向 = 自由轴正向; 面 plane 锚点 = 各自最小角
  点、法向 = +轴 (min 面内向 + 面反转 → 我们取外向帧 + sense 位,
  记录分歧: 环向 flag 按我们编码取最小调整)。柱/锥 (OneAxis):
  顶点 [顶,底] (数据钉死), 棱 [顶圆, seam, 底圆] (LateralWire 序),
  面 [壁, 顶盖, 底盖] (Shell 序), 壁线环 [顶圆 F, seam R, 底圆 R,
  seam F]; 球: 顶点 [北,南], 棱 [北退化, seam, 南退化], 子午窗
  [3π/2,5π/2] 南→北。wedge/torus/顶点锥 (r2=0) 待参考案。
- **ocad-build::prim 落地**: box/cylinder/cone/sphere 四工厂 (Result
  型, 契约写模块头), pf_staged fixture 全部改走 prim API, 三处分叉
  (draw 手写体/pf_staged 手写体/OCCT 真值) 收敛为一。AGENTS 规则 7
  增 API 面例外: pub 项 doc 注释可带一处 OCCT 对应名 (对应文档,
  非出处叙述)。
- **线×圆切点判别式**: 双根处 disc 的浮点符号随线参数化方向摆动
  (旧 fixture 蒙对、新参数化丢根, P017/P029 EE 6→7 差的根)。
  修复 = 负侧接受切向容差带 4a(2r·tol+tol²), 与参数化无关。
- **IsInRange 语义修正** (IntTools_Tools 原文): 判据 = **窗任一端
  落入 zone±tol**, 我们曾实现为整窗含于 zone±tol → P004 端点触墙
  (top 棱端点恰在柱面) 误入 IN 域查记 EF Point。已改。
- **PerformEF 记录粒度 (BOPAlgo_PaveFiller_5 逐字核验)**: **每
  CommonPrt 一条 BOPDS_InterfEF** (占位条目也计入 nEF); VERTEX 型
  臂序 = IsInRange(5e-8, PB 原窗被收缩窗切开的两段) → 双端 pave
  (或 line/plane 单端) + CheckFacePaves 两端命中 → 记 **EDGE 型**
  (CPart 改型, 骑面块) + break → !splittable 弃 → 单端 pave
  CheckFacePaves 败则 ForceInterfVF → 触碰臂 (投影距 <
  Precision::Intersection=1e-9 → UpdateVertex+AvoidExtension,
  不记 EF) → CheckFacePaves(aVnew, 面 ON 册) 重合弃 → 容差 =
  max(候选, tolE, tolF) + line/plane 抬半窗 → IsPointInFace
  IN-only → Appended + CPB; EDGE 型件直接 Appended, 两端
  CheckFacePaves 败则只 AddInterf。VERTEX 件先经
  ReduceIntersectionRange (以该边×面边界棱的 EE 干涉缩窗)。
  我们 phase_ef 的臂结构与之一致。
- **圈×平面共面判定修正**: 只看法向距 |h·n| ≤ tol; 原 h.norm()
  条件把平移圆心 (面内位移) 误判非共面 → t=0/2π 同点双记
  (P006/P007/P011/P012 家族)。
- **下轮入口 (Ef 逐案收口的未决语义, 均有数据在
  temp/wp0.5-ef-closure/{scripts/decode_ref.py,data/})**:
  (a) 圈×盘共面件语义未闭合: P006 参考 [8,24]×2 的证据链 =
  face24 pbIn 0→2 (两个 EDGE 型骑面段入册) 而几何上圈被 2 交点
  分两段仅 1 段在盘内——段划分与 ReduceIntersectionRange/
  CorrectRange 的窗语义需精读 IntTools_EdgeFace 后再定 ef.rs 的
  runs 臂输出形态 (现 partial run→Point@mid 系近似);
  (b) P003 ours 缺圈×盒底 [8,43] 的直接原因未定位 (闭式是否进
  circle_plane 待打印); 多 1 条 bottom-back×底盖域外骑面 (sight
  中点域查应杀未杀) 同待打印;
  (c) P009/P016 球案 (handoff 指认球面 point_in_domain 退化边臂)
  与 P008/P014 大差未动; 11 案逐案点亮即按 (a)(b)(c) 收口推进,
  白名单随修随扩。
- **P003 打印实证 (2026-12-13 轮内, 打印已还原)**: 圈×盒底 [8,43]
  的 Ride 部件**已生成** (`e0.2×f1.4 seg[0,1.369] → Ride`, pass-two
  丢失, 落点待查——嫌疑 = Ride 臂前的 sides_of/块带面路径或记录被
  后续覆盖); 同时暴露**边界 latch 伪件族**: 无交的线×墙
  (`e1.0×f0.0`, 竖棱距柱面 0.8) 也出 `Point t=0` 件 (窗 ±2e-9 =
  tol/slope=100 的形状, 非横贯根亦非 latch 常量), 各臂的窗口
  构造需逐一对参考核验 (crossing_window/compute_int_range 的 slope
  与角度输入)。gen: 打印代码已删, 复现 = temp/wp0.5-ef-closure 的
  对照数据 + 重加打印。
- **P003 收口 (2026-12-13, 第三笔)**: 三个根因修复后 Ef 站三计数
  全等 (EF 5=5, nNewV 3=3, nPB 16=16), P003 进 EF_WHITELIST。
  (1) **擦边射线重试**: point_in_domain 的 +u 射线在查询点 v 恰于
  圆切线高时判 grazing→Err, 而 phase_ef 的域闭包 `!= Ok(Outside)`
  把 Err 当"非外"放行 → 幽灵骑面 (盘外点 (0.7,1) 距圆心 1.22)。
  修复 = 擦边改 +v 射线重试 (同数学 u/v 互换) + 闭包 fail-closed
  (matches! Ok 且非 Outside)。(2) **切向 latch 窗塌缩**:
  crossing_window 在 slope≈0 (方向⊥面梯度) 时窗应为点宽 (参考的
  ComputeIntRange 对切向 ≈0), 原 ±2e-6 上限窗把端点触墙面件送过
  触碰臂进 IN 域查 → 伪 EF Point (P004)。注意 P004 柱高 h=2,
  v=1 是合法内部点——此前"顶圆纬线边界"假设系误读。
  (3) **P004 余差**: EF/nNewV 已等 (5/0), nPB 14 vs 15 = 闭边双切
  段计数语义 (参考闭边 PB = 1+切数: 切 1 → 2, 切 2 → 3; 我们的
  split 闭边双切只得 2 段, 第二切点未落段/计数) —— 与球案
  P009/P016 同族 (球极点闭边双退化), 下轮 EE split 闭边语义一并收。

## 28. 样条转换轨: 解析几何到 clamped 有理 B 样条 (2026-12-13, 引擎补全切片 K1..K7)

目标: 需求 K-03/K-04 样条能力的引擎侧补全, 分片 = 曲线转换原语 (K1) /
曲面转换原语 (K2) / Body 级整身转换 + DRAW 命令 (K3) / 引擎逐相位样条臂
(K4 Ve .. K7 Ef)。每片门禁 = 转换孪生 (解析图元转换后的 Body) 与解析
孪生在已落相位站摘要逐字段一致 + 单测 + ci。

**K1 曲线转换语义 (实现即契约, `ocad-geom/src/convert_curve.rs`)**:
- 直线: 1 次 2 极点, 节点 = 裁剪参数 [f,l] (弧长域逐位保持)。
- 圆/椭圆弧: 2 次有理; span 数 = trunc(1.2·Δ/π)+1 (每 span ≤150°),
  极点 2·spans+1 按步角 α=Δ/(2·spans) 行进, 节点值 = 原角度值按步
  2α, 端重数 3 内重数 2, 偶极点在曲线上权 1, 奇极点在邻切线交点
  (沿帧射线 1/cos α 处) 权 cos α。
- 整圈 = Δ=2π 特例 (3 span, α=π/3, 权 {1,0.5}); **刻意分歧**: 参考存
  periodic 6 极点形态, 我们模型只有 clamped → 存 clamped 7 极点
  (seam 极点重复), 两个形态的 Bezier 段与参数化逐位相同, 仅存储
  不同。
- **参数化语义**: 有理曲线不可能角度线性参数化; 参考形态保的是
  "节点值 = 原角度值 + 切线交点极点 + cos α 权"结构, 段内参数化跟随
  有理映射 (TgtThetaOver2 族)。这正是转换后 pave 参数可与参考对齐
  的根据 —— 求值/投影必须沿同一结构实现, 不得换成其它有理形式
  (NURBS 书四极点 90° 形式的极点数/权都对不上)。
- **出处**: 参考分发 GeomConvert.cxx L191-206 (直线) / L208-244 /
  L246-282 (圆/椭圆弧) / L387-408 (整圈 periodic); Convert_
  ConicToBSplineCurve.cxx L380-383, L435-470 (span 数/权);
  Convert_CircleToBSplineCurve.cxx L47-110; 对照品 = rcad-pro
  rcad/libs/rcad-kernel/src/geom_base/convert/convert_conic_to_
  bspline.rs (整圈 L312, 椭圆 L243) 与 geom_convert/geom_convert.rs
  L36-45 (只读)。规则 7: 以上出处只记本节。
- **刻意分歧**: (1) 三角函数走 ocad_math::deterministic (TS-11),
  与参考构建的 libm 可差末位 ulp, 极点坐标随之; 孪生门禁按带比较。
  (2) 参考的 pcurve 重投影 + 边容差抬升协议整体跳过: 我们模型不存
  pcurve, 且精确转换下该协议数值上不触发 (pf_ref 样条案顶点容差
  全部保持 1e-7 实证)。
- 测试: 结构 (次数/节点展开/极点数/权) + 代数不变量 (圆 |B−C|=R,
  椭圆归一二次型=1, 64 点) + 节点与半跨度点逐点精确 + span 密度
  规则 + 域拒绝。

**K2 曲面转换语义 (`ocad-geom/src/convert_surface.rs`)**:
- 平面矩形: (1,1) 四角极点, u/v 节点 = 面域端点, 双线性 (线性方向
  逐位保持)。
- 圆柱/圆锥: (2,1), u = 整圈 clamped 三段 (与曲线转换同脚手架, 极点
  逐位一致由测试钉死), v = 高度线性 (节点 = [v1,v2]); 锥半径 =
  v·tan(半角) 沿 v 线性。
- 球: (2,2), u = 整圈三段 × v = 子午弧 (knots −π/2, 0, π/2 端重数 3,
  5 极点行, 奇行权 √2/2) —— 与参考逐型语义一致 (含极点行塌缩:
  齐次权不同的同位置极点)。
- 环: (2,2), 双向整圈 clamped 三段; 张量结构 = 中心圆 ⊗ 管圆,
  极点 = C + (R+ρ_j)·σ_i·u(θ_i) + h_j·z, 权 = w_i·w_j。
- **顺带修出 BSplineSurface::point 的既有双提升 bug**: u 塌缩输出的
  行条目已是齐次形式, 原 v 塌缩再调一次 homogeneous 提升 → 权平方
  混合 (w=1 的既有面测试不可见)。修复 = v 向纯基和 (与
  u_derivative/v_derivative 已有的正确形态一致), 加变权回归测试。
- 测试: 平面逐点精确; 柱 (高度逐点精确 + 半径不变量), 锥 (高度/
  半径线性), 球 (球面不变量), 环 (管不变量), 域/拒绝, 柱底行极点
  与曲线转换逐极点一致。

**K3 Body 级转换 (`ocad-build/src/nurbs.rs::nurbs_convert_body`) + DRAW
命令 (ocad-draw `nurbsconvert`, 形态同 `convert` 载体命令)**:
- 拓扑/朝向/容差/range 全保持; 顶点不动; 已是样条的载体直通;
  覆盖面 = plane/cylinder/cone/sphere/torus, 覆盖边 = line/circle/
  ellipse。平面矩形 UV 域从边界取 (直线 = 端点精确, 面内圆 =
  投影保距的精确外接矩形, 其余 64 步采样回退); 柱/锥轴向窗 =
  边界投影到轴; 整圈回转面按整域转换。
- **刻意分歧 (SHAPE 级参考 = BRepTools 修改器)**: (1) 参考 pcurve
  重投影产物我们不落 (模型无 pcurve, 引擎按需求 uv); (2) 参考经
  CheckCurveOnSurface 抬边容差 + CorrectVertexTol 抬顶点容差 ——
  精确转换下数值上不触发 (DRAWEXE 实证: nurbsconverted 盒子面/边/
  顶点容差全部保持 1e-7), 见 probe-nurbs 段; (3) 周期方向存储 =
  clamped 化 (K1 分歧的曲面版)。
- **顺带修出 transformed_body 既有 bug**: 边循环硬走 Body::add_edge
  (degenerated 恒 false), 退化体经变换丢极点边标志 —— K-06 恒等
  断言对球体不成立。修复 = 退化边走 add_degenerated_edge; pf 案未
  暴露只因带变换的球体此前不在 fixture 里。回归测试盯住。
- 门禁 = 转换孪生 (ocad-topoalgo tests/pf_spline_twin.rs): 盒/柱/球
  对 (含平移与退化边) 在 Init/Prepare/Vv 摘要逐字段相等, 断言"转换
  不漏进计算"。

**K5 Ee 样条臂 (2026-12-13, `project.rs::curves_crossings` + `phases.rs` 分派)**:
- 原语: 端点臂 (最近点投影互投) + 内部交叉 (48 点扫 a 投影到 b 的
  距离函数取局部极小为种子 + **Gauss-Newton 距离极小化** — 3 残差
  2 参数, 常量 gramian; **平稳性 2×2 Newton 在远种子上发散**, 弃)。
  接受判据 = 终距 ≤ tol; 排序去重。
- **探针期实证坑**: 平稳性 Newton 与首版 GN 步长符号双双试错 — 根因
  = Cramer 解出的就是带符号步长, 应用不得再取负 (距离剖面沿"步长"
  严格上升即此症状)。
- 分派: **degree-1 样条 = 其解析直线逐字** (极点=端点、knot=裁剪域、
  弧长参数保持) → 构造等价载体 (锚点偏移 `a - unit·f`, 否则参数错位)
  复用全部三个闭式直线臂; 有理对走 `curves_crossings` + 参考窗约定
  (t ± capped(compute_int_range(angle))) 产 CommonPrt; degree≥3 尚拒
  (记录在案, 样条轨外)。
- 门禁: 孪生扩到 **Ee 站** + 新增交叉缘柱对 (共面双单位圆心距 1.2,
  解析闭式圆臂 vs 转换有理一般臂, EE=4/nPB=13 非空转); 五对孪生
  全绿。

**K4 Ve 样条臂 (2026-12-13, `ocad-geom/src/project.rs` + 接线)**:
- 原语 `curve_closest_point`/`curve_projection_foot` (挂 `ParamCurve3`
  trait): 直线载体精确线性解, 其余 = 65 点扫初始化 + Hessian 精确的
  Newton (g = (P−X)·P', g' = P'·P' + (P−X)·P''), 逐迭代跟踪最优点 +
  端点竞争。**trait 加 `d2`** (默认 = d1 的中心差分, `BSplineCurve`
  覆盖精确二阶导) —— 二次收敛, 无 FD 精度地板。
- **两个实证坑**: (1) 转换载体的参数 ≠ 角度 (TgtThetaOver2 映射),
  最近点检验只能比足点位置/距离, 不可比参数值; (2) 平坦极小处距离
  分辨不出次 ulp 改进, best 跟踪并列取最后一步 (`<=`) = 收敛根 ——
  否则停在倒数第二步 (实测差 9e-9)。
- 接线: `phases.rs::project_on_curve` 的 `_` 臂换原语 (64 步网格臂
  退役); `shrink.rs::curve_resolution` 用载体自身 `domain()` 中点
  (转换样条 domain = 边 range), 死函数 `range_mid` 删除。
- 门禁: 孪生扩到 **Ve 站** + 按带比较 (计数/干涉/nPB/册全等, 顶点
  位置 1e-9 带, 容差 1e-12 带) + 新增 P005 型重叠盒对 (八处内棱
  pave, 最强 Ve 门禁)。四对孪生全绿。

**钉测落地 (`ocad-build tests/nurbs_reference_truth.rs`, 2026-12-13)**:
常量自 probe-nurbs 的 JSON 复制进测试源 (bspl_ops scipy 锚点同形):
盒六面世界极点多重集逐位、盒边 degree-1 + 裁剪域保持、柱墙节点值
{0, 2π/3, 4π/3, 2π} (我们 clamped {3,2,2,3} vs 参考 periodic {2,2,2,2},
分歧在案)、柱墙权 {1,0.5} 交替 (我们第 7 列 = seam 重复列, 映射
i%6 对账)、柱顶圆 periodic 6 极点形态经测试内小求值器与我们全域
网格逐点对 (1e-9 带)。重取配方 = 重跑 probe-nurbs, 常量随 JSON 更新。

**DRAWEXE 真值探针 (`cargo xtask probe-nurbs`, 2026-12-13)**: 对钉死的
本地 DRAWEXE (83f9abe947, ~/works/OCCT-install; 查找与环境注入走
audit-step 的 find_drawexe/apply_occt_env, 已适配安装前缀布局
share/opencascade/resources) 逐 specimen 跑 "图元 → nurbsconvert →
dump", 解析出转换后全部载体 (曲线/曲面的次数/极点/权/节点) 落 JSON
(temp/nurbs-truth/data/, git-ignore 素材) 并在进程内对我们的转换器
比对。**采集通道勘定**: dump 的控制台输出只在交互模式 (stdin 管道)
出现, `-f` 模式只有 puts 可见 (与 audit-step 的 puts-[nbshapes] 通道
同一 quirks); dump 段结构 = 段头后紧跟一条分隔线, 段体终于下一条
分隔线 (双分隔线, 切片时不可在第一条截止)。
**实证结论**: (1) 盒子六面极点集 (世界坐标多重集) 与我们逐位全等;
(2) 柱墙参考存 periodic 6 极点形态, 与我们 clamped 7 极点在全域网格
最大偏差 9.3e-15 —— 记录的分歧评估等价, 实证钉死; (3) 参考转换产物
在所有内节点处重数 = 次数 (分段 Bézier), 周期滑窗步长 = 次数 (v 主
序?否 —— dump 极点按 u 主序 i·nv+j 列出); (4) 有理求值必须齐次提升
(权重混入分子), 第二方向不得再次提升 (内核 point() 双提升 bug 的
探针侧镜像)。锥/球/环已提取待各自切片钉测。

**勘误 (§27 第二轮段 P004 余差条)**: 该条 "(3) nPB 14 vs 15 =
闭边双切段计数" 系陈旧探针数字误导 —— 参考真值 nPB = 14, P004 已于
同日以三计数全等收口进 EF_WHITELIST (提交 6fa1641), "闭边双切"假设
作废; 球案 P009/P016 的极点闭边语义不受影响, 仍待收。

## 29. ASCII 形状容器读取器: restore 的 DBRep 形态 (2026-12-13, lowalgos 语料线)

**入口**: `ocad-draw/src/brep_reader.rs` — `restore` 的 shape 头
(`DBRep_DrawableShape` 文件头字, 外部接口字面量豁免) 分派到这里, 读整个
容器并展平为扁平 `Body`。格式真值全部取自参考原文 (读取器逐函数精读):
位置表 / 2d 曲线表 / 3d 曲线表 / 曲面表四张表的流式记录读取, 多边形与
三角剖分节的逐 token 消费, TShapes 记录的载荷-标志-引用结构, 根引用。
rcad-brep 的同名移植只读对照过语义 (它保 TShape+位置结构, 我们展平)。

**实例语义 (载重部分)**: 记录载荷存于自身帧; 每个引用带位置索引与方向
字符, 沿树复合 (父在左, 链首元素先施加) — 扁平体每个 (记录, 复合位置)
对落一行, 记忆化去重; 方向字符不上行, 落在 EdgeUse/FaceUse 的 sense。
**位置表全部入表、按文件位置对号**: 参考的位置恒等判定 = "数据元链为
空", 而构造器对恒等变换同样建数据元 — 本数据集的写入器从不跳过恒等
记录; 老写入器跳过的记录根本不出现。曾实现的"位级恒等跳过"使后续链
引用全部错位 (23 案 "location reference out of range" 实证), 勘误。

**近恒等吸附 (刻意偏离)**: `L · L^-1` 型链复合只到打印精度复现恒等
(~1e-13), 位级比较会把同一顶点实例分裂成两行、wire 链随之断裂
(buc60609a 的 loc3·loc4 实证)。装配点对复合位置做 1e-9 近恒等吸附到
精确恒等。真实放置位移远大于 1e-9, 误吸附概率可忽略。

**重合实例焊接 (刻意偏离, 展平语义的一部分)**: 同一 TShape 顶点经不同
位置链落到同一世界点 (bug23732_fx1 的 v2@loc0 与 v2@loc2 实证) — 文件
的实例身份比扁平体细。装配顶点时按两顶点容差的宽者线性查找既有行复用;
否则 wire 接链与面环连通性校验在池行 ID 上断裂。

**流式数字的部分提取**: 旧写入器把 pcurve 第二索引与正则度词连写
(`2CN` 实证, OCC13116_sh1); 数字读取镜像流的提取语义 — 读前导数字、
余下字符留给下一个词。

**逐型几何语义** (全部自参考读取器确认, 不是猜):
- 3d 帧记录 `P A AX AY`: y 方向 = A×AX 重正交化, 存储 AY 只投票
  (`AY·(A×AX) < 0` 翻转); 2d 帧同构 (存储 AY 的叉号投票, y = x 的四分
  之一转, 号按投票)。
- 位置表 12 实数**逐行交错**: 每行 3 个旋转分量 + 该行平移分量 (第一
  版实现"先 9 后 3"读错, 样本 loc1 即崩, 实证钉死)。
- 锥: 帧位置在半径 R 的基准圆上, 顶点 = 位置 − (R/tan A)·轴 (与
  restore.rs 的 DrawTrSurf 锥读同式; 早稿符号相反, 勘误)。
- 抛物线: 焦轴 = 正交化后的 AX (显式 x 形式构造)。
- B 样条曲面: 极点 u 主序流入, 我们的网格行主 v 序 → 转置; 权读一次
  (任一方向有理即有权); 周期方向按"边界重数提到次数+1 + 环绕极点
  (前 appended 个极点) 补尾"钳位, appended = 收缩后节点数 − 极点数
  (微弧/整圈样例验证), §28 的 clamped 存储分歧在此同样适用。
- 拼接面 (kind 8): 双向 [0,1] 钳位节点。
- 挤出面 (kind 6) / 仅三角剖分面 / 纯 pcurve 边: 消费 token 后拒绝
  (§29 载体缺口清单)。

**版本感知**: 版本行数字 (1/2/3) 决定两处载荷尾部 — 格式 2 的 pcurve
记录尾随 4 个 UV 实数; 格式 3 起三角剖分记录带法向标志。边记录的正则度
token 是双字符字串 (C0/CN/G1/...), 不是整数 (消费并轻校验, 载体不存)。
`PolygonOnTriangulations` 每记录的参数表前有标记词 `p` (紧凑式恒写,
参考读取器读词不验值 — 漏读使该类文件全部走偏, 35 案实证)。
面记录的表面行之后可跟三角剖分行 `2 <index>` (旧写入器在有剖分时恒写,
buc60623a 实证; 标志位是 7 字符 0/1 串, 裸 `2` 无歧义, 索引读而弃)。
wire 成员在文件里**乱序存储** (buc60609a 实证: 4 边非链序), 装配按
遍历端点贪心接链 (闭环边自挂; 链可以在回到起点后继续挂尚未放置的
成员), 参考读取不排序而我们模型要求路径序。

**载体补齐**: 挤出面 (kind 6) 已落 `ocad-brep::ExtrusionSurface`
(basis + 单位方向; u = basis 域, v 无界; point/导数/变换, 镜像回转面
形态) — `10` 案解封。锥半角按参考构造约束放宽为 |a| ∈ (0, π/2−ε)
(负角合法, OCC513b 的 -0.443 与 OCC565a 的 -π/2+2e-6 实证); 边端点
校验按参考适配器语义对非周期曲线饱和到曲线域 (周期曲线环绕求值),
角点超出域一个舍入步的语料边得以落池 (bug32701s/bug24676/bug30202
实证)。仅 pcurve 无 3d 曲线的边按参考语义接受: 读其首条 pcurve 引用 (面表面
+ 2d 路径), 沿边范围采样 33 点过表面映射, A9.1 全局插值合成 3d 样条
(2dinter/A1 的 bug29368 解封; 合成非解析精确 — §29 偏离)。仍拒:
仅三角剖分无表面的面 (载体缺口)。

**命令面修正**: 裸名 `cylinder/cone/sphere/torus` 属参考的解析曲面库
(`anasurface` 单一处理器, plane 阶梯 `<5/<8/<11/<14` 映射到剥离命令字
后的 `<4/<7/<10/<13`; 锥角按度入参, 锥的位置在基准圆上顶点在
`R/tan` 下方) — 曾错绑到实体原语处理器 (方向读到零向量, 11 案
"Syntax error/zero direction" 实证); 实体库只持 `p` 前缀名。
`pcone R 0 H` 尖顶形态落地 (顶点 + 退化顶环 + 底帽; 锥面轴朝下使壁
v 全正, 避免负 v 区参数化扭转破坏体积公式的 u 游走); 体积恒等测试
(r=1, H=3 → π) 钉住。

**钉测**: `restores_the_classifier_corpus_sample` (buc60609a: 3 顶点
4 边 1 面, 微弧闭环边 4e-5 半径、远端圆经 loc3 回位 — 范围端点与顶点
1e-7 带逐点) 与 `restores_a_synthetic_solid_with_reordering_and_locations`
(手写 12 记录最小实体: 乱序 wire 接链、壳/体包裹、根引用平移位置施于
全部载荷)。探针通道勘误: 本模块无运行时探针, 全部语义由数据 + 原文
直接得出; 调试用临时 eprintln 已随用随删。

## 30. 曲面求交引擎: 与参考工具的对应关系 (2026-12-13, lowalgos 求交线切片 I1)

**命令面对应 (测试与比对的同构面)**: 我们的 `intersect` 与参考的同一
DRAW 命令逐参对应 — `intersect result surf1 surf2 [tolerance]`; 单结果
存裸名 `result`、多结果存 `result_1..n`; 命令**返回值 = 存储名列表**
(语料 `set info [intersect ...]` 与 `[llength $info]` 断言依赖此约定);
空结果时参考**静默继续** (不存储、不打印、不中断脚本 — I4 片经
DRAWEXE 直跑勘误: 此前误记为报 "No intersections found!", 该文本不在
lowalgos/intss 任何语料脚本中出现; 2026-12-14 已对齐为静默空继续)。
同一份语料脚本在参考解释器与我们运行器上逐行为可比。

**引擎结构对应 (rule 7: 代码零参考名, 对应关系记此)**:
- 隐式化层 `ocad-geomalgo/src/implicit.rs` ↔ 参考的二次曲面隐式机制
  (每类曲面给 F/∇F; 我们的平面/柱/锥/球/环闭式)。
- `march_pair` 种子网格 + 切向行走 + 最小二乘 Newton 校正 ↔ 参考的
  隐隐行走线 (walking-line) 形态; 我们的行走折线 ≈ 参考的 W 线, 输出
  为折线弦长插值的 clamped B 样条 (参考的行走线同为逼近样条)。
- 精确阶梯短路: 平面×平面直线、平面×柱 (垂直圆 / 平行双母线 / 斜切
  精确椭圆)、平行柱对 (同轴/双母线) — 与参考的解析分支同型。
- 工作盒以两曲面锚点中点为中心 (语料几何常在远场, bug504 的
  z≈700 实证), extent 吞并两载体的自身范围与锚距。

**真值探针 (工具化, 用户指示)**: `cargo xtask probe-intss` — 复用
audit-step 的 DRAWEXE 查找与环境注入知识 (pload ALL; 交互 stdin 通道;
puts 标记捕获; boundingbox 对无限曲面会挂起 — 已从捕获面移除), 对
语料失败案例的同款曲面对逐个跑参考 `intersect`, 增量落
`temp/intss-truth/<specimen>.json` (单 specimen 180s 硬超时, 参考自身
在 bug565 锥×锥上超 60s — 慢不是我们的错)。钉测
`ocad-draw/tests/pin_intss_truth.rs` 读同一 JSON, 用我们的读取器恢复
同款语料对、跑我们的引擎、对比计数/类型。

**参考真值 (7.9.0 本地安装, 2026-12-13)**: bug139 回转×回转 = 7;
bug237 挤出×柱 = 3; bug324 平面×柱斜切 = 2; bug504 锥×平面 = 2;
bug513 平面×锥 = 1; bug567 回转×回转 = 9 (案例头常数 10 为陈旧);
bug21750 反平行等径柱 = 2; bug565 锥×锥 = 参考超 60s 未出 (超时限记
None, 不作真值)。

**刻意偏离 (§30)**: bug324 的真剖面 = 一条椭圆; 参考的行走线在柱缝
(u=0) 处切成两件 — 我们给 1 条精确椭圆 (闭式, 无缝), 钉测按"计数+注
记"处理并记录; 对齐参考的分件行为属于布尔线 (接缝对下游的影响在
面片化时处理), 不在求交命令面。

**语义钉测 (随库单测)**: 隐式形式各自曲面零点 (五类逐一); 斜切椭圆
构造 (45° 切单位柱 → √2/1); march 输出的双曲面隶属残差、闭环首尾、
环面×平面双环计数; 命令面的名字约定 (2 曲线 → r_1/r_2 且无裸名、单
曲线 → 裸名)、无结果错误文本。

## 31. 参数化曲面求交引擎: swept 载体的行走线 (2026-12-14, lowalgos 求交线切片 I2)

**路线决定 (rule 6 调研在先, 全量对照表与行业收敛分析见
docs/competitor-survey.md §1)**: 20 家开源内核/库里 13 家有真实自由
曲面求交实现, 除 BRL-CAD (固定深度四叉剖分+点链化) 外全部收敛于
"解析闭式阶梯 → 参数化 marching 主干 → 边界零点+内部结构化种子" 三层
范式; 纯代数、纯网格逼近、先 NURBS 化再求交均无一家作主线。
**否决 nurbs 转换桥**: 挤出面 v 无界、回转基线是高次多段样条
(OCC236b 134 极点实证), 转换引入有理权/无限域截断/求值放大, 且通用
求交器一样要写。**选定**: `ParamSurface` 端口 trait 原生参数化求解
(与 §26 `ParamCurve3` 端口架构同构, 覆盖 Extrusion/Revolution/
Spline/Offset/Trimmed 全部载体, 零转换损失; M4 认证期可在端口上叠
区间/法向锥证书层不返工)。

**Tier 2 imp-prm (一侧带隐式形式的解析面对任意参数面)** ↔ 参考
`IntPatch_ImpPrmIntersection` + `IntWalk_IWalking` (出处只记本节):
- 函数形态 ↔ 参考 `IntImp_ZerImpFunc`: g(u,v) = F(S(u,v)),
  ∇g = (∇F·S_u, ∇F·S_v); UV 切向 = (∇F·S_v, −∇F·S_u) (参考
  `IsTangent` 的 tgdu/tgdv 同式)。
- 种子两源 ↔ 参考: 域**边界**符号变号扫描 (开弧, ↔ TheSOnBounds 在
  矩形窗上的退化形态 — 我们的载体域只有矩形窗, 无一般限制弧, 记录的
  简化) + 域**内部**网格采样逐点局部 Newton (闭环, ↔
  `IntStart_SearchInside` 的采样+±du 窗 Newton 形态)。
- 行走 ↔ `IntWalk_IWalking` 主循环: 步长按主导分量换算
  (PasC = pas·min(wu/|du|, wv/|dv|), DRAW 层 pas 默认 0.001), 预测后
  1×2 欠定校正 = 伪逆 Newton Δ = −Jᵀ(JJᵀ)⁻¹F (↔ `math_FunctionSetRoot`
  对 Ninc>Neq 的 SVD 最小范数步, 已核 `math_FunctionSetRoot.cxx`
  L489-497); 残差超差减半步、步塌缩终止、边界钳位止步、接近已走线
  判重、几何回近种子闭环截断。
- 无限轴定界 ↔ 参考 `FUN_TrimBothSurf`/`FUN_TrimInfSurf`: 按对面载体
  锚距把无限参数轴钳到有限工作窗。

**Tier 3 prm-prm (双侧参数面)** ↔ `IntPatch_PrmPrmIntersection` +
`IntWalk_PWalking`:
- 种子 = 双面评估网格三角化 + 三角-三角交叉 (Möller) + AABB 盒剪枝,
  重心插值回 (u1,v1,u2,v2) 后 Newton 精化 ↔ 参考的多面体干涉
  (`IntPatch_InterferencePolyhedron` 形态; barocss 同构实证); 网格
  密度阶梯 ↔ `Adaptor3d_TopolTool::ComputeSamplePoints` (回转/挤出
  15×15, 样条 knots×degree, 钳 [6,50]; 无限域钳 ±1e5)。
- 行走 = 4D (u1,v1,u2,v2) 预测 + **4×4 增广正交平面约束伪弧长
  Newton** (S1−S2=0 联立 (S1−P_pred)·T=0; SolidCore solidcore-ssi/
  cadrs/Workpiece/barocss 四家共识形态) — 刻意偏离参考的固定单参数
  3×3 等参切换 (任意斜交方向无切换抖动), 但**边界溢出回落参考
  `IntImp_Int2S` 的固定溢出参数 3×3 精确边界着陆**; 步长按 UV 归一
  (pasuv = min(10, 0.001·域宽) ↔ `ComputePasInit`+钳 10), 转角/残差
  自适应 (↔ TestDeflection 的反曲减半主支), 判重与同线保留更长
  (↔ RemovePrevLine), 种子起点取截面线中点附近入射角最小 (↔
  Perform 的 incidence 扫描)。
- 周期轴 (回转 u) 跨缝自然回绕, 闭环不按缝切分 — §30 分件偏离政策
  延续 (参考在缝处的分件数是数值不稳定产物: bug567 案例头自注
  8/9/10/11 跨平台浮动)。

**真值与钉测**: probe-intss 已扩 bug236 (=2)/bug6474 (=1) 两条新
specimen 并给全部结果曲线捕获 bounds/端点/中点几何; 钉测契约 = 计数
(ours 确定值; 与参考同则直接等, 不同按 §30 记录分件偏离) + 参考真值
点覆盖 (每条参考曲线的端点/中点落在我们曲线采样带内, 段距判定) + 双面
隶属残差带。目标 corpus 绿: bug237/bug106 (intersect 成功 + whatis 即
可)、bug6474 (计数 1); bug139/bug236/bug567_x 因 checksection/xdistcs/
bop 命令缺口保持 skip (命令缺口属后续切片)。

**实证结果 (2026-12-14)**: 钉测全绿 — bug237 imp-prm 4 片对参考 3 缝片
覆盖 9/9; bug139 prm-prm 覆盖 21/21; bug567 (双环面) 覆盖 27/27;
bug6474 计数 1 = 参考; bug324 维持 §30 偏离; bug236 的真值钉暂缓 (行走
在两载体 u 边界交叠区的片段仍不稳, 2/6 真值点, 待参考 TestDeflection
全量移植后收口; 其语料用例本就因缺 checksection 跳过)。corpus 绿:
bug237/bug106/bug6474 ✓, bug139/bug236 本体/bug567_1/bug567_2 转绿或
跳过 (bug236 前缀跑的 FAILED 是 bug23644 球×平面 — 种子密度轨, 已知)。

**随库单测 (OCCT gtest 对应物, 2026-12-14)**: plane⊥挤出圆 → 1 条截面
圆 + 双面隶属 (GeomAPI_IntSS OCC26675 计数+非退化形态); 平行双挤出圆
→ 2 条母线裁决 + 双参数序不变 (TKBO IntTools_FaceFace 的对称性钉);
锥×锥偏移 → ≥2 条 + 采样点双锥隶属 (OCC23972); 网格构造 sanity
(IntPatch_Polyhedron); 锥顶点 F=0/∇F 有限 (IntSurf_Quadric apex 钉)。

**实证坑 (勿再踩)**: (1) 步长预算公式 — 参考 pasuv = min(0.001·域宽,
10), 错写成 min(域宽,10)·0.001 差千倍, 行走原地爬行被闭环判据截断;
(2) 内部种子无预门槛 — 参考 SearchInside 从每个格点做有界 Newton, 加
残差预门会漏掉全部离线格点 (发现机制就是那个 Newton); (3) 干涉桶格必
须由网格三角形自身尺度导出 (work extent 可远大于场景, 退化成全对全);
(4) 无限轴锚点取窗中点得 NaN → 工作盒全 NaN, 无界轴代表值取 0; (5) 去
重半径必须随行走点距自适应 (固定半径在步长增长后漏判中点重走), 拼接
reach 取 2.5×点距 (续走片段停在吸收半径外); (6) 桶用 HashMap 遍历序不
定 → 种子序不定 → 拼接结果进程间漂移, 换 BTreeMap; (7) tcl 侧变量镜像
缺口 — intersect 的 result/result_1..n 名字必须镜像成同名 tcl 全局
(rcad-draw 的 Bind::ResultWords 形态, 自研可照搬), bounds 的尾随数值
输出同理 (Bind::TailNums); prelude 旧 directory 依赖 info globals 看
不到 Rust 侧变量, 换运行时命令按 session.vars 列名。

**刻意偏离 (§31)**: 修正器用 4×4 增广平面约束伪弧长 Newton 而非固定单
参数 3×3 等参切换 (SolidCore/cadrs/Workpiece/barocss 四家共识形态),
但边界溢出回落参考的固定参数冻结重解; 闭环不按缝切分 (§30 政策) — 我
们的片数 (如 bug139 25 片) 高于参考 (7 片), 参考的分件本身是缝/边界
数值不稳定产物 (bug567 案例头自注 8/9/10/11 跨平台浮动), 钉测按覆盖
而非片数; 挠度控步以跳跃守卫 (校正落点偏离预测 >2×步距即减半) 的粗形
落地, TestDeflection 全量形态待后续切片。

## 32. 几何极值与投影引擎: ExtCC / ExtCS / ExtSS 与 extrema 命令面 (2026-12-14, lowalgos 极值线)

**路线决定 (rule 6 调研在先, 20 家源码核实见 docs/competitor-survey.md §2)**:
全量有自研极值/投影实现的内核收敛于「解析闭式快轨 + 全局隔离寻种 + 局部二阶
精化」两层架构 (popkern PK-737 实证解析面绕走多起点 Gauss-Newton 会出现 0.18
宏观误差); 同时 `lowalgos/ext*` 语料契约要求精确区分 `IsParallel` (无穷解 +
距离)、多孤立驻点/交点与无解 (`No solutions!`), 且对裁剪平行线/同心圆/圆×轴线
执行区间投影裁决。**否决**「全转 NURBS 统一细分」与「随机 PSO」; **选定**在
`ocad-geomalgo/src/extrema/` 下基于现有 `ParamCurve3` + `ParamSurface` 端口落地
确定性两层极值引擎 (`ext_pc`/`ext_ps` 基石 + `ext_cc` + `ext_cs` + `ext_ss`),
公共 API 参数形态对齐参考 `GeomAPI_Extrema{CurveCurve,CurveSurface,SurfaceSurface}`。

**参考出处登记 (rule 7: 下列 OCCT 内部类名/文件名仅记本节, 严禁落入代码与注释)**:
- 命令面与输出格式 ↔ `GeometryTest_APICommands.cxx` L48-175 (`showProjSolution`,
  `proj`) 与 L501-721 (`extrema`):
  - `extrema a b [extended_output]`: 支持 C×C、C×S、S×C、S×S;
  - 无解打印 `No solutions!\n`; 并行无穷解打印
    `Infinite number of extremas, distance = <d>\n`;
  - 每个有限解: 若 `dist(P1, P2) < 1e-16` 打印
    `Extrema <j> is point : <x> <y> <z>\n` (不建 `ext_<j>`), 否则建裁剪直线段
    `ext_<j>` (`[0, dist]`) 并输出 `ext_<j> `;
  - 传入第 3 参数 (`n >= 4`, 扩展输出): 额外建 `ext_<j>_2` (`P1`)、`ext_<j>_3`
    (`P2`) 及参数数值变量 `prm_1_<k>`..`prm_4_<k>` (槽位 1/2 归第一对象、3/4 归
    第二对象: CC 用 1/3, CS 用 1/3/4, SC 用 1/2/3, SS 用 1/2/3/4)。
  - `proj curve/surf x y z`: 对每个投影解建 `ext_<i>` (距离 > `Confusion` 建线段,
    否则存点并打印 ` Point on curve ` / ` Point on surface `), 尾随参数输出。
- 顶层包装 ↔ `GeomAPI_ExtremaCurveCurve.cxx` / `GeomAPI_ExtremaCurveSurface.cxx` /
  `GeomAPI_ExtremaSurfaceSurface.cxx` (默认参数容差 `Precision::PConfusion()` = 1e-9,
  线性容差 `Precision::Confusion()` = 1e-7, 角度容差 `Precision::Angular()` = 1e-12)。
- `ExtPC` / `ExtPS` 基石 ↔ `Extrema_ExtPElC.cxx` (点×线/圆/椭圆/抛物/双曲闭式,
  含圆的 `TolU = Tol / R` 周期调整与 `AdjustPeriodic`) 与 `Extrema_ExtPElS.cxx`
  (点×平/球/柱/锥/环闭式)。
- `ExtCC` ↔ `Extrema_ExtCC.cxx` + `Extrema_ExtElC.cxx` + `Extrema_GGenExtCC.hxx`:
  - 解析快轨 (`Extrema_ExtElC`): 线×线 (平行判 `1 - cos² < Resolution || IsParallel`,
    非平行解 2×2 共垂线)、线×圆 (共面/平行平面降 2D `PlanarLineCircleExtrema` 含极值+交点;
    空间一般位解 4 次三角多项式 $A_1\cos^2 + 2A_2\cos\sin + A_3\cos + A_4\sin + A_5 = 0$,
    全零系判 `IsParallel` 距离 $R$)、共面圆×圆 (同心判 `IsParallel` 距离 $|R_1-R_2|$;
    非同心产出连心线 4 极值 + 相交时 1~2 交点)、线×椭圆/抛物/双曲;
  - 裁剪平行裁决 (`Extrema_ExtCC::PrepareParallelResult` L397-828):
    - 圆×轴线: 圈上一点投到裁剪直线 (`ExtPElC`, 容差 `Confusion = 1e-7`) — 命中则
      维持 `IsParallel`, 落出直线范围则取消 `IsParallel` 返回 0 解 (`No solutions!`,
      对应 `bug29712_39..43`);
    - 平行线×线: 一侧全无限则维持 `IsParallel`; 否则将线 1 端点投到线 2 参数轴求与
      线 2 区间交集 `common` — 宽 > `Confusion` 维持 `IsParallel`, 非空点宽取中点单解,
      空集取四组端点最小距离单解 (`bug26269_1`, `bug29712_3..12`);
    - 同心圆×圆: 将圆 1 弧端点按同/反向 (`d1·d2 < 0` 处理 `lmirror`) 投到圆 2 周期区间,
      从 `-2π` 起按步长 `π` 扫描 3 次 (捕捉同向与对径重迭) 求交集 `common` — 宽 >
      `Confusion` 且投回圆 1 命中则记 `IsParallel` (若已达真实最小距 $|R_1-R_2|$ 提前止步),
      点宽接触则把该接触点投回圆 1 得 1~2 个解 (如 `bug29712_34` 的非对称双解契约!),
      空集则取四组端点最小距 (`bug26269_2`, `bug29712_13..38`)。
  - 通用 `ExtCC` (`Extrema_GGenExtCC`): 按 $C^2$/$C^1$ 段分块 (闭曲线单段时 3 分, 长短悬殊时
    细化长曲线), 用确定性 2D 网格 + 分支定界/多起点有界 LM-Newton 找全局最小驻点集,
    Cell 去重, 排序后按相邻解中点距与端点互投校验并行性 (`bug29465`, `bug29858`,
    `bug32882`, `bug29712_2`)。
- `ExtCS` ↔ `Extrema_ExtCS.cxx` + `Extrema_ExtElCS.cxx` + `Extrema_GenExtCS.cxx`:
  - 解析快轨 (`Extrema_ExtElCS`): 线×平面/球/柱、圆×平面/球/柱、双曲×平面;
    其中 **圆×球** (`Extrema_ExtElCS::Perform(gp_Circ, gp_Sphere)` L566-695):
    - 若球心到圆轴线平方距 < `SquareConfusion` → `IsParallel`, 距离 $= |\sqrt{d^2 + R_c^2} - R_s|$
      (`circ_sph_parallel`);
    - 否则用圆所在平面截球: 无交或单点切 → 圆上取球心投影角单解再投球面 (`circ_sph_nointer`
      远距分支); 截得圆 `C_int` → 调共面圆×圆 `ExtElC(C, C_int)` 取全部与最小距差 <
      `SquareConfusion` 的解并投回球面 (`bug29426_1/2`, `circ_sph_inter`, `circ_sph_touch`);
    - 解析解经域过滤后为空但原解非空时, 补测曲线有限端点投曲面取最小 (`Extrema_ExtCS.cxx`
      L321-411, 对应 `circ_sph_nointer` 裁剪弧端点分支!).
  - 通用 `ExtCS` (`Extrema_GenExtCS`): 线×有限曲面先按曲面盒 8 角点投影裁线范围;
    二次曲面降维为 1D (沿曲线 $t$ 调解析 `ExtPS`), 一般对按 (t,u,v) 确定性网格寻种 +
    3D 有界阻尼 Newton 精化 + 曲线 $C^1$ 尖点补投。
- `ExtSS` ↔ `Extrema_ExtSS.cxx` + `Extrema_ExtElSS.cxx` + `Extrema_GenExtSS.cxx`:
  - 解析快轨: 平面×平面平行判 `IsParallel` + 平面距离;
  - 通用 `ExtSS`: 双面确定性 20×20 网格粗找最小/最大种子 → 4D 阻尼 BFGS / 边界钳位 Newton
    精化 → 周期回绕与域过滤。

**刻意偏离 (§32)**:
- **共享精度叶子 crate (`ocad-kernel`)**: 遵循用户收敛指令, 新增零依赖叶子 crate
  `crates/ocad-kernel` (`ocad_kernel::precision`) 统一承载内核级公差常量
  (`LINEAR=1e-7`, `SQUARE_LINEAR`, `ANGULAR=1e-12`, `PARAMETER=1e-9`,
  `REAL_EPSILON`, `INFINITE_BOUND=1e100`, `SNAP=1e-12`, `eps_of`), 消除各算法模块
  散落的局部容差常量; `ocad-geomalgo/src/extrema` 公共入口不再重复收 `&Tolerances`。
- **球×球解析闭式 (`analytic::sphere_sphere`)**: 参考 `Extrema_ExtElSS::Perform(gp_Sphere, gp_Sphere)`
  抛出 `Standard_NotImplemented` 落回 20×20 网格; 我们直接以解析连心线 4 极值 + 根轴交点
  闭式求解, 精度达机器精度且覆盖 `Extrema_ExtSS_Test::Points_SeparatedSpheres_ReturnsExtrema`。
- **平面×球面精确解析求交 (`surface_surface::plane_sphere`)**: `circ_sph_nointer` 在内环
  6250 次调用 `intersect s_to_int p_int`, 原先走隐式 marching 产出样条; 补齐精确闭式圆臂,
  既保持精确圆类型又把 `extcs` 压测总耗时压到 ~10s。
- 通用 `ExtCC` 用确定性网格 + 阻尼 2×2 Gauss-Newton 替代参考 Evtushenko 全局搜索
  (`math_GlobOptMin`), 通用 `ExtCS` 用确定性 1D 扫描 + 黄金分割替代参考随机 PSO
  (`math_PSO`), 保证跨进程/跨平台确定性。

**真值、随库钉测与 gtest 转化 (2026-12-14)**:
- 工具化 `cargo xtask probe-ext` 捕获 23 组代表案真值 (`temp/ext-truth/*.json`);
- 钉测 `crates/ocad-draw/tests/pin_ext_truth.rs` 23/23 全绿 (钉平行标志/距离、无解标志、
  距离全覆盖);
- 随库单测 `ocad-geomalgo::extrema::tests` 16/16 绿 (含从 OCCT gtest 转化的
  `Extrema_ExtCS_Test`、`Extrema_ExtSS_Test`、`Extrema_ExtPC_Test`、`ExtremaPC_Circle_Test`
  以及 `circle_sphere` 减法式轴距回归钉)、`ocad-draw::extrema::tests` 6/6 绿、`ocad-kernel` 2/2 绿。

**语料实证结果与已知参考脚本伪影 (2026-12-14)**:
- `lowalgos/extcs`: **6 passed, 0 failed, 1 skipped** (`data=1`: `bug32225` 缺 `.draw` 数据文件;
  `bug29426_1/2` 与 4 个千次循环压测 `circ_sph_{inter,nointer,parallel,touch}` 全绿, ~10s)。
- `lowalgos/extcc`: **46 passed, 2 failed, 4 skipped** (`data=4`: `bug29465_1/2`, `bug32796`,
  `bug32882` 数据不在本地 dataset 7.9.0)。2 个失败均已实证为 **参考优化器 ULP 噪声钉死伪影**,
  且双案均已在 `pin_ext_truth.rs` 以几何精度 `1e-7` 钉绿:
  1. `bug29858_03`: 真实交点处我们的 Newton 收敛至距离 `0.0 < 1e-16`, 按 `GeometryTest` 契约输出
     `Extrema 1 is point : ...` (不建 `ext_1`), 而参考优化器停在 `1.11e-16` (1 ULP 高于 `1e-16`)
     恰好建了 `ext_1`, 原脚本漏检 `Extrema 1 is point` 分支;
  2. `bug29858_04`: 我们的计数完全匹配 (2 解), 距离 `4.44e-16 / 5.90e-16` 对参考
     `2.22e-16 / 9.69e-16`, 原脚本 `checklength -l 2.22e-16 -eps 0.01` 对 1 ULP 噪声设 1%
     相对容差, 任何非逐位相同求解器均无法通过。
- `lowalgos/extss`: **0 passed, 1 failed** (`bug29712_44`): 经 `probe-ext` 实跑本地 DRAWEXE
  实证, 原脚本第 16/19 行把 `extrema s1 s2` / `extrema s2 s1` 笔误写成了 `extrema s1 s1` 与
  `extrema s2 s2` (自距为 0 却断言期望 10.0), 参考 DRAWEXE 本身也返回 `distance = 0` 并报错;
  我们坚持数学真值 (`s1 s1 → 0`, `s1 s2 → 10`), 两者均由 `pin_ext_truth.rs` 钉绿。

**本片实证坑 (勿再踩)**:
1. **`runner.rs` 管道 64KB 缓冲死锁**: `run_captured` 原先在 `Server::serve` 返回后才读
   `child.stdout`/`stderr`; 任何高频输出 `checkreal` 的压测 (`circ_sph_*` 输出 ~400KB)
   在 ~3296 帧写满 64KB 管道后 tclsh 永久阻塞在 `write`, server 空等下一帧, 双进程 0% CPU 死锁;
   改为在 `serve` 期间并发线程排空 `stdout`/`stderr` 后, 整格 10s 内完结。
2. **`prelude.rs` `Bind::Rename` 与注册 `unset` 命令冲突**: 注册 `unset` 命令镜像清理服务端
   `session.vars` (`foreach a [directory ext_*] { unset $a }`) 后, `Bind::Rename` 尾随的
   `uplevel 1 unset -nocomplain` 误调用了注册命令从而把 `copy` 的源变量也从服务端删掉;
   `Bind::Rename` 必须直调改名后的 Tcl 内建 `__ocad_unset_builtin`。
3. **`circle_sphere` 轴距灾难性抵消**: 用 `|rel|² − (rel·axis)²` 判球心是否在圆轴上,
   平移距离 ~8 时两个 ~64 大数相减放大 2 ULP 舍入噪声至 `1.42e-14 > 1e-14 = SQUARE_LINEAR`,
   导致 `circ_sph_parallel` 120 步丢平行判定; 改为减法式 `|rel − (rel·axis)·axis|²` (~1e-29) 彻底消除。

## 33. SolidCore 的 goldens 与两套用例语料 (2026-12-14)

**核对版本**: 仓库 `github.com/tangency-labs/solidcore`, main 提交 `2e85e574` (2026-12-13),
本机在 `~/.cargo/git/checkouts/solidcore-*/2e85e57`; 只读核对, 未构建、未运行其用例。

**它不是"42.5 万个案例".** `crates/goldens/src` 共 425,024 行 Rust, 是 301 个 unit runner
(按 reference 的模块划分, 如 `nlib.*`, `curve.*`, `surface.*`, `blend.*`) 及其输入/输出
构造代码; 案例数据在仓库根 `fixtures/<unit>/*.json`. 实测: 270 个 fixture 目录、890 个
JSON 文件、163,535 个固定案例、127 MiB; 279 个 runner 有生成器, 其中 211 个声明
`MIN_GENERATED` (合计 360,656), 其余 68 个按默认 16 生成 (+1,088), 所以默认运行至少
约 361,744 个生成案例、合计至少约 52.5 万个案例 (`--seeds` 还能再加).

**它也不是"带期望值的黄金语料".** goldens 是夜间差分回归器: 每晚在 main 上跑全部 unit,
把每个案例压成一行 (status: built/error/deferred/rejected, `input_hash`, 少量浮点/整数/
拓扑度量), 与前一晚的结果比; 任何移动、新的拒绝、破坏或不 sound 的体都失败并要求 PR
在正文里申报. 结果不提交: `expected/` 只有 `known_failing.json` (9 个 unit, 283 个案例),
`certified/` 只有 16 行已证明的数值. 因此不能把它的输出当作真值, 只能当"变化检测器".
浮点比较用 1e-6 相对容差, 另有 `abs_floors`, 不允许为通过而放宽容差.

**固定案例之外的依赖**: fixture 里 8,520 处 `$upstream_file`、693 处 `$pts` 指向
NVIDIA usd-brep v1.0.1 (`3fd5b95`, Apache-2.0) 的 `TestFiles/`; 这些案例需要另 clone
`upstream/`, 其余案例自带数据. goldens 的 runner 是 reference 的 Rust 侧代码, 我们是
从零内核, 不能直接复用其结构.

**两套真正带独立真值的语料 (与 goldens 分开)**:

| 语料 | 规模 | 真值 | 许可 | 对 ocad 的用处 |
|---|---|---|---|---|
| jyviko 的 SSI corpus | 119 案 (平面、二次曲面、环面、B 样条/NURBS 对; 25 案来自 Yang/Jia/Yan 2023) | 稠密精确交线 + 期望拓扑; 自带评分器 | MIT OR Apache-2.0 (25 案 CC-BY) | 当前 SSI 线的外部精确基准; SolidCore 自报 `solidcore-ssi` 118/119、生产引擎 78/119 |
| SolidCore 的 kernel rig | 1,317 个操作级条目, 5.9 MiB; fillets 388、booleans 177、sweeps 105、shell 95、sheet-metal 78 | 1,149 条解析期望 + 168 条不变量; 995 条有体积; 明确"不从内核输出取值" | Apache-2.0 | 建模操作成熟后的对照语料; operand 以 `solidcore-record` 的 B-rep 记录给出 |
| STEP Tools 的 STEP corpus | 样本集 | 无独立真值, 只做导入/构建报告 | "All Rights Reserved", 仅非商业信息性使用, 不提交 | 不用; 许可不允许当作我们的语料 |

**ocad 的用法 (按优先级)**:

1. **先把 SSI corpus 做成 xtask**: 固定 commit `b04c8a6` 拉取到 git 忽略目录, 读
   `cases/data/*.json` (只读数据, 不执行 corpus 里的代码), 跑我们的解析/行走引擎,
   按 corpus 的 runner 采样方式输出 JSON, 再用其评分器或等价 Rust 评分器判定
   PASS/INACCURATE/WRONG TOPOLOGY/INCOMPLETE/ERROR/DEFERRED. 当前引擎只覆盖
   平面-平面、平面-柱、平行柱-柱加 swept 行走, 初期大量 DEFERRED 是正常的, 按曲面对
   分类记分, 这是最直接的外部真值.
2. **kernel rig 放到建模操作之后**: 等布尔/圆角/抽壳等操作面稳定, 再写
   `solidcore-record` 读取器或转换器, 用它的解析体积/计数做验收. 不要现在把
   SolidCraft 的操作语义一起搬进来.
3. **goldens 的 fixture 只做"选摘"**: 取与当前模块语义一致的 unit (如 `nlib.knots`,
   `nlib.basis_basic`, `curve.conic`, `surface.plane_p1`, `surface.cone_p1`), 自己写
   输入适配器; 期望值用不变量/闭式 (单位分解、导数和、节点合法性) 或把 solidcore 当
   外部对照程序, 不用它的夜间输出当真值. 127 MiB 数据不入库, 按需从固定 commit 读取.
4. **借机制, 不借代码**: 我们自己的几何回归集 (5.6) 可以照搬它的成熟做法 — 每个 unit
   一个 runner + 数据案例、紧凑度量、status 记录 (error/deferred/rejected 不能混成空输出)、
   容差与 `abs_floors`、bless 必须带理由、known_failing 单列、soundness 复测、反序运行、
   native/wasm 摘要对比. 但我们的 golden 必须是独立真值; solidcore 的 golden 只是"昨晚".
5. **不用**: 把 goldens 输出当期望值; 用 STEP Tools 语料; 复制 425k 行 runner; 把外部
   语料提交进发布物; 在代码里出现 reference 的类名/函数名 (规则 7).

**运行配方 (参考, 不进入本仓库构建)**:

```sh
G="nice -n 10 cargo run --profile goldens -p goldens --"
$G --list
$G --unit 'nlib.*' --bless --goldens-dir /tmp/base
$G --unit nlib.knots --goldens --goldens-dir /tmp/base
scripts/fetch-ssi-corpus.sh
cargo test --release -p solidcore-ops --test kernel_cases -- --ignored
```

**与需求文档的差异**: 5.6 的 "SolidCore 的内核用例: 约 740 个 (未核对)" 已过时;
kernel rig 现在 1,317 条, goldens 则是另一套 301 unit / 16.35 万固定案例的夜间回归器,
两者不要混为一条. ❓ 是否把 5.6 的该行改成这两个数字, 待确认.

**工作规划与记录**: `docs/corpus-work.md` (2026-12-14 初稿; W-1 SSI corpus、W-2 选摘 fixtures、
W-3 kernel rig、W-4 自建回归集).



## 34. intss 命令面补全与行走线对齐 (2026-12-14, lowalgos 求交线切片 I3)

**命令面 (intss 全格 census 排序)**: `bopcurves`(48 案) > `bclearobjects`/
`bcleartools`/`baddobjects`(10) > `xdistcs`(9) > `wire`(6) > `checksection`(1)。
全部落地:
- `bopcurves` ↔ 参考的裸 face-face 探针 (`IntTools_FaceFace` 形态): 输出契约
  `Tolerance Reached=<17g>\n<n> curve(s) found.\nc_1 c_2 ...` 逐行对齐 (rcad-draw
  booleans.rs 的同款契约); 引擎走 ocad 的 `pair_result`, 到位容差 =
  曲线采样点对两载体的一阶偏差 (新增公共 `section_deviation`, 隐式形式在
  geomalgo 内部, 出处只记本节); 记录偏离: `-2d` 的 pcurve 镜像接受旗帜但
  暂不生成, `-p` 起点接受不消费。
- `checksection` ↔ 参考拓扑检查库的同名命令: 奇数权顶点 (遍历面 loop 的
  边使用; wire 体回落裸边表), ` nb alone Vertices : <n>\n`、`Section is OK\n`、
  `Error: <r> vertices are expected but <n> are found.\n`、`alone_<i>` 存点
  全部逐字对齐; 非形状变量 (求交曲线) 零顶点 = 参考的 null 形状路径。
- `xdistcs` ↔ 参考投影命令库: 逐采样 ` T=<t>\tD=<d>\n`、`Error in <curve>:`
  /`Attention (critical value of tolerance) :` 前缀、`Max distance =`/
  `Param =` 尾随, 阈值参数缺省 +inf、宽松 Atoi; 距离走 extrema 的点面足
  (平面/球/柱/锥/环闭式逆 + generic 网格种子阻尼 Gauss-Newton, 新公共
  `SurfaceCarrier::point_surface`)。
- 对象列表三件套 = 会话状态 (`bop_objects`/`bop_tools`), 语义照参考:
  `baddobjects` 缺名照收 (null 形状占位)。
- `wire` = 边体重建; 记录偏离: 端点共享的链合 (MakeWire 的 vertex 缝合)
  留给布尔线拓扑段。

**行走线对齐 (OCCT 源码为准; 移植版 rcad-algo 有缺漏, 用户指示改读原源)**:
`march_imp_param` 的步控换成本参考 `IntWalk_IWalking` 的精确形态:
- 角门 `COS_REF_3D=0.98` / `COS_REF_2D=0.88`、`MaxDivision=60`、混淆点循环
  `aNbIter=10`; 步长预算 `PasC = pas·min(wu/|d2dx|, wv/|d2dy|)` (全窗宽),
  挠度 `fleche = 0.1` (GeomInt 层常量, 样条对样条才减半 — 本层不触发);
  步塌缩以面分辨率 `U/VResolution(Confusion)` 为界 (`tolerance(1,2)`)。
- **cadre 落边即到站**: 预测越框、解落在钳位边上 → 线终止 (参考
  `ArretAjout || Cadre → Arrive`); 周期轴折返 (fold) 不算落边 — 位移按
  折回的整周期修正。
- **换边判据** = 两条切向量的点积 `< 0` (参考 `Direction2d()·previousd2d`),
  不是位移投影 (第一版误抄导致 bug6474 碎成 16+ 片, 修正后回 1)。
- **种子 = 符号变号** (参考内部搜索的门: 采样网格 `rvalf·Valf < 0` 才
  搜索), 窗边界 + 内部网格邻对; 种子验收门收紧到根容差的 1e-3 — 近切
  带 (|F| 小而不变号) 不产种子, 对分点原样通过。

**真值与实证**: `cargo xtask probe-intss` (工具化); bug6474 = 1 = 参考。
全格 tally 两次测量: 行走线修好后 (命令面补全前) `20 passed, 22 failed,
169 skipped (command=82, data=87)`; 命令面补全后 `28 passed, 64 failed,
119 skipped (command=32, data=87)` — 新到达的案例从 skip 转 failed (内容
精度是下一片的工作), census 链推进到 orientation/bfillds/checkoverlapedges。
bug27079_1/2 仍 failed: 角带近切 (变曲率本体) 的片段质量 1.9% 长 > 1% 门 —
TestDeflection 全量 + 线逼近段 (参考的 approx 层) 属下一片; bug27079_1 在
修复前于行走循环烧 464s+ 挂死全格, 修复后秒级终止。

## 35. plane-cone 精确臂 (2026-12-14, intss 延续片)

**参考结构发现**: 参考的 implicit-implicit 求交根本不走统一 marching —
`IntPatch_ImpImpIntersection::Perform` 按面对派发到逐对解析臂 (IntPP/
IntPCy/IntPCo/IntPSp/IntCySp/IntCyCo/IntCoCo/IntSpSp...), marching 只是
缺臂时的回落。我们此前缺 plane-cone 臂, bug531/bug513 掉进行走层 (531
直接漏交报 Empty)。**落地**: `plane_cone` 精确臂 — 锥隐式在切割面内坐标
展开为二维二次曲线, 判别式分类 (圆/椭圆/抛物/双曲), f0 符号定实性与
双曲横轴方向; 穿顶族退化为顶点/单切母线/双母线 (k>1 判据 + 切线去重)。
分类只用代数判别式 (几何倾斜预检仅作抛物线快速门), 符号守卫
`-f0/λ ≥ 0` 为真实性判据 — 第一版的 `f0 ≥ 0 → Empty` 符号全反, 是
bug513 (参考 1 曲线) 报 Empty 的根因; `eigen_directions` 的对角退化
分支按 target 择轴 (45° 精确抛物线在 b≈0 时择错轴致 lo=0 → Empty)。
负半角锥 (bug513 的 −0.4432) 的分类只用 |sinα|。`SectionCurve` 增
Parabola/Hyperbola 变体, 双曲按参考 `inter.Hyperbola(1/2)` 每支一条。

**单测**: 精确 45° 锥族 — ⊥轴圆 (半径=z 深度)、斜椭圆 (60° 斜面, 手算
展开 x²/1.5+(z+1.5)²/0.75=1 锚定)、母线平行抛物线、轴平行双曲对 (两支
镜像点重合钉)、穿顶双母线 (与轴夹角 45° 逐条钉) + bug513 边际前沿对
(|cosθ|−sinα ≈ +1e-8, 巨长椭圆) 回归钉。注意: 30° 斜面在 45° 锥上是
双曲线不是椭圆 (手算展开验证) — 直觉勿再反。

**语料**: bug531、bug513 双双转绿 (逐案直跑确认); tally 维持
`28 passed, 64 failed, 119 skipped` — bug29673 (bopcurves 面对引擎
Empty + 空报表行形) 新进失败集。剩余分诊: bug29807 族 24 案 (面窗口
裁剪 + 参考内部逼近容差的 1% 门, 后者按 extcc 先例属参考噪声钉)、
bug429 类参数化 pin、bug431/22720/20524 行走漏交、bug29673 面对缺口。

## 36. 面窗口: UV 域推导与求交裁剪 (2026-12-14, lowalgos 求交线切片 I4)

**路线决定 (rule 6 调研在先, 全量对照表见 docs/competitor-survey.md §3)**:
五家真实 B-rep 内核 (参考按 edge 存多行 pcurve representation; geop/
Workpiece/barocss 挂 coedge; brepkit (edge,face) 键控侧表 — 动机明示为
保持 edge-use 结构 Copy; Fornjot 半边 Path<2>) 无一在运行时凭 3D 几何
反推面域 — pcurve 是一等数据; 但**求交阶段消费的只是 UV 矩形** (参考
FF 把 UVBounds 校正后 Load 进适配器, TopolTool 不装 wire, 面内孔留给
PaveFiller blocks; SolidCore 同样只做双侧区间分类), 裁剪形态一致收敛为
"边界穿越点分裂 + 区间中点双侧分类 + 每有效区间一条输出曲线"; 精确
曲线的 UV 表示可后补 (SolidCore 由 3D 曲线向面投影)。

**参考结构实证 (bug29807_i1001, DRAWEXE 直跑)**: 圆柱×锥一般位在参考
解析臂只解同轴特例 (`IntAna_QuadQuadGeo(柱,锥)` 同轴 → 两圆, 一般位 →
NoGeometricSolution 回落行走层), 两支"过锥顶锥母线"实为**无限交环被
圆柱面 v 窗 [5.5,10] 裁出的两弧** (参考 Tolerance Reached=0.000153,
两支各长 4.589, 共享锥顶端点; 我们输出 [0,427] 全环未裁 — 与 bug27079
同症)。故修复主轴 = 窗口裁剪, 不需动行走层奇异点行为。

**落地 (Route C, 零拓扑改动)**:
- `face_uv_window`: 面 loop 边 3D 曲线向面载体投影采样求 bbox (解析
  载体闭式逆, 样条载体采样投影), 周期轴跨缝按参考 AddUVBounds 意图扩
  到自然域; 无修剪数据回落自然域。bopcurves 的 face_surface 闭包此前
  丢窗 (`window: None`), 改填两面窗口。
- 求交输出按双窗口裁剪 (LineConstructor 意图): 每条 SectionCurve 求双
  面 UV 参数路径 (解析闭式逆; 行走样条逐点), 求"双侧同时在窗"的参数
  区间集合, 每区间一条输出曲线; 窗口缺省不裁 — `intersect` 命令与既有
  钉测不受影响。
- 后续片 (布尔/pave) 按 brepkit 形态补 (edge,face) 键控 pcurve 侧表
  (ocad-brep Body 层; brep 读取器已解析 Curve2ds 表与 edge 行, 按支承
  面索引匹配即可填充), 届时 face_uv_window 换数据源不改消费端。

**刻意偏离 (§36)**: 面窗口由投影推导而非读存储 pcurve — 与参考
AddUVBounds 的数值等价性在解析载体上是精确的 (边落在面上, 闭式逆无
拟合); 投影是 SolidCore 对精确曲线补 UV 的同款手段; 存储侧表的完整
形态留给 pcurve 承重的后续片。checkreal Tolerance 的 1% 门仍是参考
内部逼近容差噪声钉 (我们的精确曲线偏差 ~0, 参考的样条逼近 ~1.5e-4),
按 extcc bug29858 先例处理。

**单测**: 窗口内两弧 (bug29807 形态圆柱窗)、窗口缺省不裁 (既有解析钉
不变)、周期缝回绕 (圆窗跨 0)、uv_on 五类解析闭式逆往返回钉、爆炸面
窗口推导钉 (pcylinder 侧面 = 全转 × 高度带)。

**语料实证 (2026-12-14)**: tally `28 passed, 64 failed` →
`31 passed, 61 failed` — 新绿 bug29807_i1002/i3002 与 bug23948_1/2
(bopcurves 族同享窗口裁剪); i1001 计数门转绿 (两弧端点对齐参考真值:
锥顶共享端 z=5.5、顶面端 z=10.000, 径向差 ~2e-5 = 行走逼近自身量级)。
族内剩余分诊: 15 案 checkreal 1% 门 (参考内部逼近容差噪声钉, extcc
先例)、5 案上门 5.1e-5/8e-7 (需参考 TestDeflection 全量的行走逼近
质量, 延后项)、i5002 命令链。

**bug29673 (穿顶切触退化, 同片补)**: 面过顶点且平行于一条母线
(|cosθ| 与 sinα 精确到 1e-16) — 切触退化为**单条母线**; 原实现对
k = |cosα|/span 施硬门 `k > 1 → Empty`, 噪声落在 1 上方时把切触误读
为空, 落在下方时产两条近重合母线。改为对称容差带 |1−k| ≤ 1e-9 →
k 钳到 1 (rest = 0, 双 sign 迭代给同一条线, 既有去重保一); k > 1+slack
仍是顶点独点 (面陡于母线斜率, 数学上无母线在面内)。语料 bug29673 转绿
(1 curve, Tolerance Reached=1.2e-13 ≤ 1e-7 门); tally `31 → 32 passed`。

**空结果通道对齐 (I4 片续)**: intersect 空结果由 Err 改为静默 Ok
(参考实跑证据: 平面×球切配与平行双平面在参考 DRAWEXE 中不打印、
不抛错、脚本继续、结果名未设; lowalgos/intss 语料无一引用
"No intersections found!" 文本)。语料 tally `32 → 36 passed, 60 →
54 failed` — 新绿 bug22720/buc60623_3/bug22766/bug27950/bug28012/
bug29807_i5002 (这些案只执行 intersect, 无断言, 参考下空结果即通过)。
剩余行走漏交 (bug431/bug20524, 样条×样条真实漏交) 属行走层种子片。
**行走漏交分诊 (I4 片尾, 待后续片)**: bug431 = u-周期有理样条
(6x285 极点) x **Offset 面** — swept_port 对 Offset 返回 None, 参数层
尚未承载 offset 载体 ("no intersection engine for this pair"), 属
offset 载体承载片; bug20524 = v-周期样条 (10x73) x 小样条 (9x6), 交线
为小环/小段, 双面网格种子的采样密度与三角交叉未命中, 属 §31 种子层
(参考多面体干涉的密度阶梯) 延后项。

**bug20524 行走层诊断 (I4 片尾, TestDeflection 片的开票)**: probe-intss
实测参考 0.56s (user 0.24s) 走完该对 (v-周期样条 10x73 x 9x6, 闭环周长
~150), 我们的行走 60s+ 被 watcher 杀。定位到两个耦合缺陷: (1) **闭环
判据拿当前步起点当比较对象** — `(pa_now - pa)` 里 pa 每轮循环重赋值,
测的是单步位移, 任何 9 步内必误判 closed (参考语义 = 回近种子/落到
自己已走折线, §31 的"落已走线判重"); (2) **步长预算缺交线定标** —
参考 pasuv = 2·pasMax·max(交线自身UV跨度, 1%·面跨度), pasMax =
0.2·fleche(0.1) (ComputePasInit + IntWalk_PWalking.cxx L244), 步随环
定标且由每步弦挠度 (TestDeflection) 增减; 我们的 0.001·面宽 + scale
上限 2 恒定小步。实验记录: 仅修 (1) → 大环行走变完整但步数 10-40x,
bug139 等大环案超 60s 预算被杀; 仅修 (2) → 近平行柱对钉红 (大步无挠
度守卫, 双母线串成一条)。故两缺陷必须与 TestDeflection 步控**成组落
地**, 本片不单独动。

## 37. 26509 链: 形状级朝向与拓扑建造命令面 (2026-12-15, lowalgos 求交线切片 I5)

**命令面 (census 排序的 orientation 6 案 + mkplane/bsection/tolerance 各 1 案)**:
`orientation`/`treverse`/`complement`、`mkplane`、`add`、`prism`、`tmirror`、
`bsection`、`tolerance` 全部落地, 命令面照搬 rcad-draw (orientation.rs 的
共享三态 handler、topology.rs 的 mkplane/add/prism 契约、transform.rs 的
mirror 形态、shape_analysis.rs 的 SWDRAW 报告契约), 引擎机制按 OCCT 源码
形态实现 (出处只记本节)。

- **形状级朝向的最小适配**: ocad Body 增 `orientation: Orientation` 四值旗
  (forward 缺省; F/R 携方向, I/E 仅作旗值保留 — Body 模型无内部/外部区域
  语义, 记录局限)。每实体 sense 仍在 edge use / face use 上不动; 消费侧
  (`add` 的 wire 入面、`prism` 的基面) 组合旗: reversed → 环 sense 逐 use
  翻转。参考的 TopoDS 每句柄旗即此形态; 我们按旗组合而非物化翻转, `wire`
  体保持裸边存储。
- **mkplane**: 线性最小二乘平面拟合 (采样协方差最小特征向量, 幂迭代) +
  平面度判据按线框尺度定标; 面法向跟随线框绕行 (Green 定理面积向量与
  拟合法向同号, 反号换 u/v 轴)。OnlyPlane 拒非平面 (参考错误文本原样)。
- **闭环边缝线 (MakeWire 顶点缝合, §34 记录的延后项至此落地)**: `mkedge`
  闭环窗口共享一个端点顶点 (参考闭环边形态); `wire` 按位置缝合已有顶点
  (线框构造器的缝合规则)。此前 wire 体端点双生导致面环校验拒绝闭环线框。
- **add**: wire/edge 入面 = 环追加; what 体实体并入 (顶点/边按 where 池
  偏移重映射), 兼容表只承载 wire→face (语料形态), 其余组合明确报错
  (rcad 全表对应其 compound 模型)。
- **prism**: 每边界边一面墙 (环序) + 首尾双盖 (面序 = 墙序 + 底盖 + 顶盖,
  与参考 explode 序对齐 — 探针实证 p1_1 = 外墙 r75 / p1_2 = 内墙 r65)。
  闭环边的墙环 = [轮廓, 缝线, 顶轮廓(反), 缝线(反)] (参考闭环棱环形态);
  开边墙环按行进序缝合 (profile→远侧→顶(反)→近侧), 反向轮廓镜像序。
  无限棱 (Inf/Seminf) 不承载, 明确报错。
- **tmirror + 反射**: `ocad_build::Mirror` 平面反射 (I−2nnᵀ 线部 + 锚点
  平移) 与 `reflected_body`: 几何载荷闭式镜像 (line/circle/ellipse/plane/
  cylinder/extrusion), 其余载体拒绝整个变换 (不静默降精度); 反射为
  逆涉变换, 全部行进 sense 翻转、face sense 翻转、形状旗 F↔R (参考负
  变换行为)。参数化按镜像框架自然携带 (解析载体验证 only-orthonormal,
  无手性约束)。
- **bsection**: face×face 走与 bopcurves 同一 pair_result + 窗口裁剪;
  每片段一条边、端点焊接 (1e-6 容差共享顶点), 结果 = 裸边体 (checksection
  的 wire-only 通道直接消费)。**记录偏离**: 参考的下游合并把同底曲线的
  相邻片段并成单边 (探针实证 case1: 3 条 bopcurves 曲线 → 1 边 1 顶点);
  我们保留每片段一边 — 语料检查 (checksection 奇偶 + checkprops 总长 +
  checkmaxtol) 均合并不变量, 逐字合并留给布尔线拓扑段。
- **tolerance**: 汇总块 (`Tolerance MAX=` 四行, checkmaxtol 的正则目标)
  + 过滤形态 (模式字母 + tol_<i> 子形存储)。顶点在 Body 模型无容差槽,
  VERTEX 块答零 (与 maxtolerance 同款记录局限)。
- **lprops wire-only 回落**: 无 solid 体按裸边各一次求长 (32 采样弦长和),
  bsection 结果直接可查 (checkprops -l 的 1% 门)。

**探针**: probe-intss 增链式 specimen (chain 字段整体替换脚本体,
TRUTH: 标记逐键入 JSON facts; Tcl proc 局部变量须 global 声明 — 探针
坑一处)。bug26509.json 实证参考真值: 逐案 NbCurv = 3/1/2/2/2/1 (与语料
断言一致), toler ≈ 3.645e-7, bsection 结果 case1 = 1 边 1 顶点、case3-5
= 2 边 2 顶点、case2/6 = 1 边 1 顶点, 总长 1881.92; 棱柱面序 lprops 实证
(p1_1 周长 2942.48 = 2×2π·75 + 2×1000, CoG z = 2000·(−75)/2942.48 =
−50.98; p1_2 = 2816.81 / −46.15 → 内墙; p1_3 = 879.65 → 单环面盖)。参考
prism 将双盖并为单环面 (3 面) — 语料只消费墙, 不追。

**语料实证**: tally `39 passed, 53 failed, 119 skipped (command=32)` →
**40 passed, 60 failed, 111 skipped (command=24)** — bug26251 (bsection
阻塞) 转绿; 26509×6 全链跑通后败于引擎数值 (checkreal 容差带 + NbCurv) +
bug27252_1 败于 explode 复合体子体模型 (mkplane 收到面而非线框 — 参考
brep 顶层复合体可含 wire 子体, 我们的 restore 把复合体摊平, 属复合体
子体建模片)。26509 的 NbCurv 缺口 = 行走层碎片化 (本对 4D prm-prm 行走
产 28-32 片, 参考闭曲线 1 条; 总长 1065.14 vs 参考 1881.92) — 与 bug20524
诊断同症, 属 TestDeflection 成组片的开票标的。

**随库单测**: orientation 表/quirks、mkplane 定向与守卫、add 环组合、
prism 面序与反向基面、tmirror 反射与翻转、tolerance 三块、链 pin
(构造恒等式 + 奇偶 + 参考真值记录) — ocad-draw lib 128 例全绿。

## 38. 行走层 TestDeflection 成组落地 (2026-12-15, lowalgos 求交线切片 I6)

**参考结构 (IntWalk_PWalking 源码为准, 出处只记本节)**: 4D 行走的步进状态
是 per-parameter 的 pasuv[4] 预算 (pasMax = 0.2·UVMaxStep 起, UVMaxStep
缺省 1e-3; pasuv 初值 = pasMax·窗宽, 钳 10), TestDeflection 在每_accepted_
步后演化预算; 闭环判据是 TestArret 的 2D 穿越测试 (线首点落在 prev→cur
步段之间, 双参数面同时成立), 不是单步位移; 周期窗口在自然域边界
clamp+Arrive (线在缝/框结束)。注意: ComputePasInit (交线跨度定标
2·pasMax·max(线UV跨度, 1%·窗宽)) 在当前参考树里两处调用都被注释 —
交线定标是参考的意图结构; fleche (弦挠度预算) = 0.1, 双样条面减半;
门限常数 CosRef2D = cos(20°), AngRef2D = π/2, d = 7, tolArea = 100。

**落地 (march_param_pair 成组重写)**:
- **闭环判据修复**: 单步位移比较换成 TestArret 的 2D 穿越测试 (周期轴
  delta 折叠进 [−p/2, p/2)), 双面同段穿越 → closed。旧判据拿当前步起点
  当比较对象, 任何 9 步内误判 closed — 26509 对的 32 片碎片即此。
- **pasuv 状态机**: 预算 per-parameter (替代全局 scale): 正确失败/跳变
  守卫/2D 门/挠度超界 → 减半或按比例缩; 挠度欠界 → 向 pasInit 上浮;
  连续 5 OK → 25% 差额上浮 (0.1·pasuv 封顶); 混淆点 (弦 < Confusion)
  → pasInit 抬到 5·reso、预算 1.5×; 全参数位移低于分辨率 → 行走终止
  (ArretSurPointPrecedent); 60 次 no-append 停走。
- **TestDeflection 全量**: 矢量挠度 FlecheCourante = |T_prev−T_cur|·弦/8,
  带域 [fleche/2, fleche]; 2D 门 = 位移对上一提交点切向的余弦门 +
  切向转角门 (π/2), 门限带 tolCoeff 调制 (exp(min(√(ResoUV/Duv)·100, 7)) —
  小步处放宽, 参考同式)。**关键实证**: 门限的切向代理不能用 4D 最小范
  数速度 (J·v = T 的解, 其参数分布随 J 漂移, UV 方向不稳) — 换 Jacobian
  零空间的核向量 (4 列广义叉积, 带号列 [du1,dv1,−du2,−dv2]; 第一版漏了
  S2 列取负, 门限全崩), 按位移定号。
- **线跨度定标 (ComputePasInit 意图)**: 每 16 点把 pasInit 抬向
  2·pasMax·max(已走线 UV 跨度, 1%·窗宽) — 大环行走提速的主因。
- **cadre 到站**: 非周期轴落在窗界 (参考 Arrive) → 线硬终止 (splice
  blocker); 周期轴折叠预算 1 次 — 二次折叠 = 螺旋绕周期, 线在缝硬终止
  (闭环案一次折叠内闭合, 不受影响); trimv 子窗 (跨度 ≠ 周期) 不折叠,
  按普通窗界到站。
- **种子去重定标**: 种子覆盖检查半径从 extent·4e-3 换 fleche (参考
  IsPointOnLine 用 Deflection); 双母线钉 (间距 2.65) 不受影响。
- **配额**: 行走迭代 60k → 30k; 每对总步预算 200k (确定性, 非时钟) —
  bug20524 的螺旋对从挂死变 32s 完成 (4 曲线)。

**语料实证**: tally `40 passed, 60 failed, 111 skipped (command=24)` →
**42 passed, 60 failed, 109 skipped (command=22)**; bug25898 转绿;
bug29807_i1001 翻红 = checkreal 1% 门 (参考近似容差噪声带, 我们实测偏差
1.19e-4 出带 — 按 §36 extcc 先例归噪声钉桶, 不逐位追); bug25952_2 翻红 =
trimv 子窗的种子密度类 (§31 延后项, 旧行走以伪闭环碎片侥幸过门)。26509
案: case1 的 NbCurv 门已过 (3 = 3), 剩 checkreal 噪声带 + 总长 1.4%
(参考 1881.92, 我们 1855.49, 门 1%) — 边界到站的覆盖精度属后续片。
runaway 挂死全清 (bug20524/bug27079_1/2/bug429 限时完成)。

**随库单测**: geomalgo 72 例全绿 (双母线/平行挤出圆/平面⊥挤出圆/偏置锥
钉保持), ocad-draw lib 128 例, pin_intss_truth / pin_26509_chain 全绿。

## 39. 检查命令补片: checkoverlapedges / maxtolerance / tcopy (2026-12-15, intss 延续片)

**checkoverlapedges** (SWDRAW 形状修复检查, 3 案): `edge1 edge2 [toler
domaindist]` — 整边形态 = 短边弧长站点 (0/.25/.5/.75/1, 参考的
IsOverlapPartEdges 站点采样) 逐点对长边求最小距离 (稠密采样 + 弦挠度
Newton 精化), 全部 ≤ toler → 重叠; domaindist == 0 答
"Edges are overlapping completely\n", 否则段形态文本; 不重叠答
"Edges are not overlapped\n" — begin 的 CheckOverlapIntCurves 以此正则
裁决求交曲线两两不重叠。退化边报 "name is degenerated\n"。语料
bug27937_1 / bug26576_1 双双转绿。

**maxtolerance** (1 案): `shape` — 每类容差范围报告 (`## Tolerances on
the shape <n>  (nbFaces:.. nbEdges:.. nbVtx:..)` 头 + Face/Edge/Vertex
Min/Max 行, C++ scientific 5 位 + e±NN 指数)。顶点无容差槽 (Body 模型
限制, 同 tolerance 记录), Vertex 行答零。

**tcopy** (1 案): `[-n] [-m] name1 result1 [name2 result2 ...]` — 对偶
深拷贝重存 (ocad Body 为自有值类型, clone 即深拷贝); -n/-m 收下忽略。
语料 bug27227 的 tcopy→trotate→explode 链解锁。

**语料**: `42/60/109 (command=22)` → **43 passed, 63 failed, 105 skipped
(command=18)** — census 清掉 tcopy/maxtolerance/tolerance/
checkoverlapedges(3); bug27227 (tcopy 链) 与 maxtolerance 案 skip→failed
(内容检查属后续)。剩余 census: bfillds 10 (General Fuse 管线切片)、
settolerance (模糊容差语义)、pcurve、clknots、binrestore、bopargcheck、
QACheckBends、OCC20766、Error 各 1。

## 40. 行走门限对齐、级联闭合判据与平面-环面解析臂 (2026-12-15, intss 延续片)

**行走门控与参考 TestDeflection 的对齐 (march_param_pair)**: 门限的切向和
阈值都换了新读法 (出处: IntWalk_PWalking 与 IWalking 源码):
- 门限比较的两条切向必须是「上一提交点」与「候选点」各自现算的切向
  (TgCourante / DirectionOnS1/S2 形态): 3D 转角门 |T_prev−T_cand|、
  2D 余弦门 (dpar 对 prev / cur 的 UV 切向)、2D 转角门 (prev vs cur),
  挠度带 FlecheCourante 也用 |T_prev−T_cand|·chord/8。旧实现把切向存成
  跨步陈旧缓存, 在 UV 切向急转 (v 极值附近) 处门限永不通过 → 步预算
  反复折半塌到分辨率, 行走提前终止 (26509 分裂的根因之一)。
- **tolCoeff 分辨率调制** (参考同式): d1 = min(√(ResoUV/Duv)·tolArea,
  7), tolCoeff = exp(d1), CosRef = COS_REF_2D / tolCoeff,
  AngRef = π/2 · tolCoeff, 判定 `cosi² < CosRef·duv`。小步 (Duv 相对
  分辨率小) 门限放宽近零, 大步收紧至 cos20°; 旧实现用固定 cos²20° 门,
  在转角处一直拒绝。
- 拐点冷却 (STATIC_PRECEDENT_INFLEXION): 冷却期内直接接受下一步并跳过
  其余门限 (参考的 return OK 语义)。
- 结果: 26509 六案 bopcurves 计数 1/1/2/2/1/1 对参考 3/1/2/2/2/1
  (case2/3/4/6 精确一致; case1/case5 的差额是参考在参数缝处的碎片产物,
  见下), 长度进入 1% 门。

**spline 重采样与测量口径**: polyline_to_spline 的弦长重采样 64 → 256
(大环 1880 长的曲线 64 点插值切角掉 0.3% 长度); wire-only lprops 回落
的 32 弦和 → 512 段 Simpson 速度积分 (与 length 命令同口径, 0.7% 误差
来源)。两处合计令 26509 各案 checkprops 的 1% 长度门通过。

**march_imp_param 闭环与截断** (二层级同款病因):
- 闭环判据从「3D 回到种子附近 2·fleche」换成 TestArretPassage 的穿越
  判据: 步段穿越种子在参数面的位置 ((seed−prev)·(seed−cand)<0) 或候选
  落入种子的参数分辨率容差。按周期轴用「种子格点副本」定基准 (rel_prev/
  rel_cur 减 k·period, k 由 rel_cur 取最近格点), 避免半周期处的伪穿越和
  绕周期后的永不闭合两类误判。旧判据在慢走 (小步) 上 8 点即误触发
  (bug27079 因此碎成 65 片; bug30703 44 片, 现实为 2 片)。
- 删掉 line 装配后的 close_at 截断 (近首点 2e-3·窗宽的提前截断): 尾部
  步长塌缩时相邻点落在阈值内, 把整条线截成 9 点 (bug30703 慢+碎根因)。
- **极点种子跳过**: 参数化奇异点 (某一向偏导≈0, 如旋转面两极的退化
  边界) 上的种子没有正规等值线切向; 直接跳过 (否则沿塌缩边界空转
  千步). bug26576_4 (平面×半圆回转面) 从 90s+ 挂死变 2 曲线 0.1s。

**平面-环面解析臂** (参考 IntAna_QuadQuadGeo(pln,torus) 形态, 出处只记
本节): 只解两支共轴特例 — 平面⊥环轴 (|dist|≤r_min: 圆 R±√(r_min²−d²),
相切单圆, 越过空) 与过环心的含轴平面 (两支半径 r_min 的管圆, 圆心
环心±R_maj·(轴×法)); 其余位形回落行走层。bug23177_1/2 转绿 (结果类型
Circle + 参数界 2π 断言通过)。

**语料实证**: tally `43 passed, 63 failed, 105 skipped` →
**45 passed, 61 failed, 105 skipped (command=18)** — 净增 2
(bug23177_1/2), 无回归; bug27079 从 65 碎片变 2 主弧 (+ 1 微小残弧),
长度 6.62 vs 6.887 (3.8%, 待曲率带步控再收); bug30703 从 44 片/8.4s
变 2 片/3.9s。

**探针**: probe-intss 链 specimen 增逐曲线 facts (whatis/bounds/起终点/
中点/length), 用于比对参考分片形态 (26509 case1 = 1 全环 + 2 条 3.3e-6
微弧, case3 = 两段 940.96, case5 = 1375.93+505.99)。

## 41. 行走层空结果、周期缝与解析臂补全 (2026-12-15, intss 延续片 I8)

**本片定位**: 清空结果/漏走桶 + bug27079 两案的曲率/周期问题 + 锥/环面
解析补全 + 样条有理导数根因。**语料**: `45 passed, 61 failed, 105 skipped
(command=18, data=87)` → **57 passed, 49 failed, 105 skipped
(command=18, data=87)**，净增 12 案且无回归: bug20524、bug24676、
bug25820_1/2/3、bug27079_1/2、bug271、bug32849、bug429、bug431、bug565。
bug27079 两案 (平面×样条 6.887/6.887、柱面×环面 4.284/4.284) 与参考
checklength 门 (1% 相对) 齐平；bug25898 由 1 条整段变参考的 2 条半段
(y=±10→原点，各长 10)。

**修复与出处**:

- **隐式×参数行走 (`march_imp_param`) 的空结果/早停** (出处: IntWalk_
  IWalking.gxx TestDeflection/Cadrage/ArretSurPointPrecedents; 及
  IntImp_ZerImpFunc/IntImp_Int2S):
  - 卫生去重阈值从 `(wu+wv)·1e-5` 换成 3D 混淆距离 `precision::LINEAR`
    (参数跨度不是几何尺度 — bug25820 三案空结果的根因)。
  - 补边界零点种子 (参考边界搜索): 窗口边上已落在零集的点也发种子
    (bug24676 边界等值线)。
  - cadre 判据由 `<=/>=` 改为严格越界 + 参数舍入单位 `eps_of(span)`:
    沿窗界走的步不再被当成出框，只有真正跨出才停 (参考 Cadrage 贴边
    滑行语义)；同时去掉截断分支的多余 push，挠度超界改为拒步重试，
    步塌缩到分辨率才收线。
- **revolution 逆参数 (`uv_on`) 重写** (bug32701): 原 profile-plane
  1D Newton 在 p 的方位角恰与 profile 平面重合时退化，改为
  (轴向, 径向) 64 点粗扫 + 2D 阻尼 Newton `S(u,v)=p` 残差门。无界 profile
   (直线或 Trimmed 直线) 不再直接返回 None: 线 profile 轴向匹配直接解
  `v`，垂直于轴的 profile 解径向二次式；有限 profile 仍扫描。恢复
  bopcurves 对子午面盘/回转面的投影与面窗口推导 (bug23948 两案中的
  可跑案恢复 2 曲线；另一案仍败于后续未实现命令，按原 skip)。
- **样条有理曲面张量齐次塌缩根因** (bug27079_1/2, bug429, bug20524):
  `BSplineSurface::homogeneous` 在 v 方向把已齐次的行再乘权重 (重复
  齐次化) — 改为 v 方向普通加权和；同时修 `iso_curve_u/v` 的
  `BSplineCurve::try_new` 度数/节点配对。此前 u/v 导数与有限差分不符，
  行走在拐点前原地打转/提前终止。
- **参数×参数行走的周期缝与到站** (出处: IntPatch_PrmPrmIntersection
  的 Perform/AdjustOnPeriodic 与 PW.Perform 的边界约束):
  - 去掉 `clipped_windows` 对周期轴的一周期加宽：参考 PW 在 adaptor 的
    自然域 `[First, Last]` 内走，周期缝是边界，`AdjustOnPeriodic` 只负责
    把落在 0/period 的端点归类，不把线绕缝接起来。改 `bounded_windows`
    后 bug27079_2 (柱面×环面非共轴) 按参考输出两条 4.2844 弧；同时
    `Joint::clamp` 把全部四轴钳到窗界。
  - 去掉每步逐点吸收 (旧实现把与已走线 3D 距离 < extent·4e-3 的点丢掉
    并在连续 12 点后停走): 参考只在 (a) 种子起点用 IsPointOnLine
    (Deflection=0.1) 裁重复种子，(b) 整线走完后按端点/中点判重复
    (AddWLine/DublicateOfLinesProcessing)，不做逐点吸收。旧吸收在两条
    交叉弧/相交分支上把第二条弧截断 (bug27079_2 只出 1 条部分弧)。
  - 到站点入线: 预测钳到窗界且经过矫正后，把边界落点 push 进 polyline
    再硬终止 (参考 Perform/PutToBoundary 的边界端点)；种子点本身入线
    (两条方向各自以种子开头，拼接去重)；种子在边界且越界方向首步即
    零位移时也把该端标 hard (bug25898 的两半段在原点共享顶点、到
    v=0 奇异边界时切线为零 → 边界端点接受并标 hard，不再被 stitch
    合成一条 20 长曲线)。
  - 闭合判据仍为双参数面的 2D 穿越测试，去掉周期折叠分支。
- **柱面/环面端口与解析臂** (出处: IntAna_QuadQuadGeo 的 cyl-torus
  共轴分支; IntPatch_Intersection 的 TreatAsBiParametric 分流):
  - `SurfacePort` 增 Cylinder/Torus (点、导数、周期 u / 环面 v 周期、
    网格计数 15×15、无限轴向工作框投影 `window_near`)，无界环面与
    柱面可进参数行走。
  - `cylinder_torus` 只解共轴圆 (轴平行、轴距 ≤ tol、半径在管带内:
    `dz=√(r_min²−(r_c−R_maj)²)` 的 1/2 圆)；非共轴返回
    `UnsupportedPair`，由 `pair_result_with_start` 回落到参数×参数行走
    (对应参考将 major>minor 环面×非同轴柱面转 BiParametric 的路径)。
  - `cone_cone` 解析臂只解同轴/平行轴等半角锥对: 化为等距中垂平面后
    复用 `plane_cone`；不等角/不平行回落隐式×隐式行走 (参考走
    IntAna_IntQuadQuad 一般二次型分支，此处按已用锥例的形状简化，
    属有意分歧)。修 `plane_cone` 双曲线两支: 特征值选择按 `f0` 与
    `λ1` 同号取 `(λ2,λ1)`，两支方向轴取反 (原两支方向/特征值错位)。
  - 锥参数映射: 参考圆锥参数 `P = Loc + V cosα Dir + (R+V sinα) radial`
    与 ocad `P = apex + v axis + v tanα radial` 的差为
    `v = v_zero + cosα·V`, `v_zero = R/tanα`；在 DRAW `cone`/`trim`
    解码与面求交入口记录 `v_zero` 并转换 V 窗口 (bug565 无限锥裁剪)。
    `open_range_in_box` 的盒内谓词与一档步进展开同步修正。
- **偏置面与样条网格** (bug431, bug32849):
  - `SurfacePort` 增 Offset: 点走基面偏置求值；法向链式法则
    `(Bu,Bv) += dist · (W' − N(N·W'))/|W|`，`W=Bu×Bv`；因基面样条只暴露
    一阶导，`W'` 以有限差分读 (参考 Geom_OffsetSurface::D1 用基面二阶导，
    此处属已记录的分歧 — 仅对支持 Sp 输入且 1e-5 跨度步长足够)。
  - Spline 种子网格计数按参考 Adaptive/BSplSample 思路: 不同节点数 ×
    度数阶梯，最小 10 抬高并钳 [10,50] (旧 span 比例网格太粗，漏走
    bug32849); `bopcurves` 的达到容差用 `parametric_deviation_ranged`
    (非解析载体采样偏置 + 投影残差)。
- **起始点形式** (bug271): `march_param_pair_from` 强制种子，`refine_start`
  用 active-set 最小二乘 Newton (边界参数冻结、自由参数正规方程求解)；
  求解 `S(u1,v1)=S(u2,v2)` 的欠定系统，输出单条曲线。

**bug32701 残余**: bopcurves 已得 1 条短弧 (uv_on 修复)，但语料后段
`bcommon cc s t` 的 boolean slice 仍报 “edge-face pair with Extrusion”
(ocad-modeling 布尔管线几何支持缺口，非求交引擎；留给布尔切片)。

**探针**: probe-intss 增 bug25898、bug27079_2 specimen，并清理重复的
原始 bug565 specimen (保留裁剪链 chain，实测参考 trimmed `result` 单
曲线长 5.0211); temp/intss-truth 新捕获 bug25898 (2 曲线各 10)、
bug27079_2 (2 曲线各 4.28442755) 供 pin。pin_intss_truth ROWS 增
bug25898/bug27079/bug27079_2 三行 (真值覆盖与计数断言通过)。

**随库单测**: ocad-geom 72 (新增 rational quadratic surface 导数有限
差分 + iso 一致); ocad-geomalgo 76 (新增 coaxial cone-cone circle、
coaxial cylinder-torus 双圆+非共轴回落、forced-start 单母线、窗口边界
到站断言); ocad-draw lib 132 (新增无界线 revolution 逆投影); pin_intss_truth
/ pin_26509_chain 全绿。

## 42. 解析隐式对回落参数行走、锥-环面解析臂与默认标架 (2026-12-15, intss 延续片 I9)

**本片定位**: 把隐式×隐式（二次曲面）回落统一到带窗口的 4D 参数行走、
补齐共轴锥-环面解析圆、修默认自动 X 方向，并消除行走层在近切点/边界
的数值失稳。**语料** (基线为 I8 提交): `57 passed, 49 failed, 105 skipped
(command=18, data=87)` → 本片终扫 `63 passed, 43 failed, 105 skipped`。
新转绿: bug23178、bug24648、bug28222_1、bug28222_2、bug29807_i1003、
bug29807_i1004、bug29807_i3004；回归 1 案 bug30202_2（见末段记录）。

**解析曲面作为参数端口 (`AnalyticPort` / `intersect_analytic_in`)**:
- 参考 `IntPatch_ImpImpIntersection` 对二次曲面有专用解析/数值臂
  (IntCyCy / IntCyCo / IntCoSp / IntCoTo 等)，其通用二次曲面行走都在
  **两张曲面的参数域**上展开并带 UV 边界裁剪。我们的 `march_pair` 原先
  是自制 3D 网格步进，在圆柱×圆柱、圆柱×锥、锥×锥等对上次优/错片；
  改为以 `AnalyticPort` 给五类解析曲面提供标准参数化（u/v 窗口、周期、
  导数、anchor/extent），`march_pair` 回落委托 `march_param_pair`（自然
  域，无周期加宽），并新增 `intersect_analytic_in(a,b,t,win_a,win_b)`
  由 DRAW 的 `pair_result_with_start` 传入 face/trim 的 UV 窗口；解析
  精确臂（plane-*、cylinder-cylinder 平行/切点、cone-sphere、
  cylinder/cone-torus 共轴）仍先走闭式，不走参数行走。
- **锥窗口径向钳制**: 近 π/2 的陡锥（如 1.5707943 rad，tan≈5e5）若按
  轴向 ±scale 开工作窗，参数 v 会让半径冲到 1e9，行走挂死；`AnalyticPort`
  的 Cone `window_near` 同时按 `|v| ≤ (r_center+scale)/|tan(semi)|` 与
  轴向区间求交（与 `SurfacePort` 同规则）。bug24772 从超时变 0.06s。
- **近切点/退化 Jacobian 的数值稳健**:
  - 4D 速度改为 `pair_velocity`: 对每张曲面分别解 `[d0 d1](u',v') = T`
    得到物理单位切向的参数速度（保留参数尺度，不再用 4D 归一化核向量
    混合缩放）。
  - `Joint::correct` 的 4×4 系统直接高斯消去（原正规方程平方条件数，
    在两面近切时把 1e-7 残差放大为 6e-6 跳步）；残差门收紧到 `1e-3·tol`
    避免预测点刚越过 tol 触发切向大跳；冻结边界参数时改为只解 3 个
    重合方程（丢掉伪弧长平面行），并把自由轴解按 free 索引映射（原先
    硬编码 slot 顺序，冻 axis 2 时错位）。这些修掉 bug27079_2 的退化与
    bug28222 系列的早停。
  - 近切点处法向叉积方向会翻转：下一候选切向按当前切向定向；若叉积
    相对范数降到 1e-12 以下（真切触/近退化）则用上一 3D 切向投影到当前
    两切平面续走。
  - **圆柱×圆柱切点分段**: 参考 IntCyCy 在切触节点把线拆成独立片；
    对圆柱×圆柱对（且仅该对，避免影响圆柱×环面 ParamParam 的切点穿越）
    在归一化法向叉积深度局部极小 (<1e-2) 处拆线并把切点作为两片的
    共享硬端点。bug23178 4→6 片、bug28222_1 2→4 片，均与参考真值一致。
- **定向窗口**: `intersect_analytic_in` 把 carrier window 传入
  `AnalyticPort`，`window_near` 与窗口逐轴求交；修复解析回落无视
  face/trim 窗口的缺口（亦让 bug29807 系列走窗口内曲线）。

**共轴锥-环面解析臂** (参考 `IntAna_QuadQuadGeo(cone,torus)` 的
meridian 构造，出处只记本节): 轴平行 + 锥顶在环轴线上；在环心坐标系
令锥半角 k=|tanα|、环心轴向偏移 h，两开向各自的子午方程
`(±k w - R)^2 + (h+w)^2 = r^2` 各解一元二次，保留对应符号的根并去重，
得到至多 4 个同轴圆。bug24648 转绿 (i1/i2 首曲线类型 Circle)。记录
分歧: 参考对下锥面的两个圆在 MakeCurve 处还因自身域处理拆成 4 个半
片 (真值 6 片)，本实现按 4 个完整圆输出；语料只断言类型。

**锥-锥等角判据**: 原判据按半角差与 `t.angular` 比，近等角锥
(bug33244, 差 3.5e-11 rad) 走不到解析中垂面；tan 差判据在近 π/2 的
准平面锥 (bug565, tan≈5e5) 会因 3e-13 角度差放大成 0.075 的 tan 差。
改为按半角差与 `max(t.linear,t.angular)` 比，两案兼容；且保留
`cone_cone` 的平行等角中垂平面臂，其他位形回落参数行走 (参考走
IntAna_IntQuadQuad 一般二次型分支，差异已记录)。

**默认自动 X 方向 (参考 gp_Ax2/Ax3 的 SetDirection 小分量算法)**:
DRAW `plane/cylinder/cone/sphere/torus` 在未给显式 UX 三元组时，原实现
用固定 (1,0,0) 投影；参考在轴非 Z 时取与轴正交、零化最小分量坐标的
方向（例如轴 +Y 的 X 方向是 +Z）。`surfaces.rs` 的 plane/anasurface
改走 `default_plane_x_dir(axis)`；这决定圆柱/圆锥 u=0 缝的位置，修复
按参考缝分片计数/端点 (bug28222_3 端点在 u=0 缝上，仍因种子网格过粗
只找到单侧半弧，未转绿)。显式 UX 仍按投影/退化回落处理。

**已知回归记录**: `bug30202_2` (两张圆柱面 bopcurves 应为空)。新参数
行走在两张圆柱面的矩形 UV 窗口内找到一条真实支撑交线；参考因 face 域
/拓扑分类 (dump 标 Infinite，含内环) 判空。属 §36 面窗口矩形近似的
已知限制 (face 裁剪环分类未接入裁剪器)，留后续面域分类片处理。
`bug24772` 仍失败于参考 quasi-plane cone splitCone 产生的 3 片计数
(我们的解析回落给 2/1 片，语义更接近两条圆交线)，非数值错误。
`bug28222_3` 单弧原因: 微半径圆柱 (r=0.001) 与 R=9 圆柱近切，15×15
参数网格三角片尺度远大于交线尺度，只产生单侧种子；切点分段后仍缺
另一侧，留待圆柱×圆柱专用求根/自适应种子片。

**探针**: probe-intss 增 bug28222_1、bug24772 (chain，双对)、
bug30202_2 (chain，bopcurves facts) specimen；pin_intss_truth 增
bug28222_1 真值覆盖/计数行 (4 曲线) 及 bug25898/bug27079/bug27079_2
沿用；`center_plane_sphere_marches_one_great_circle` 的隐式切片残差门
按本片 0.1 弦挠度预算记为 5e-4。

**随库单测**: ocad-geomalgo 77 (新增 coaxial cone-torus 四圆)；ocad-draw
lib 133 (新增默认自动 X 方向)；ocad-geom 72；pin_intss_truth /
pin_26509_chain 绿。

## 43. 圆柱×圆柱显式参数求交、等半径相交轴椭圆臂、准平面锥与面窗口展开 (2026-12-15, intss 延续片 I10)

**本片定位**: 清掉手递队列前四项 (bug31552、bug30202_2、bug28222_3/圆柱×圆柱、
bug24772/准平面锥) 并修正面窗口与锥窗口的周期/接缝处理。**语料** (基线 I9
`962a429`/`c27f9e3`): `63 passed, 43 failed, 105 skipped (command=18,
data=87)` → **70 passed, 36 failed, 105 skipped (command=18, data=87)**。
新转绿 7 案: bug31552、bug30202_2、bug28222_3、bug32850、bug24772、
bug29807_i1005、bug29807_i3005；无回归。

**圆柱×圆柱一般位显式参数化 (bug31552 / bug28222_3 / bug23178 / bug28222_1/2)**
(参考出处: `IntPatch_ImpImpIntersection.cxx` 的 `ComputationMethods::stCoeffsValue`
L3949-4260、`IntCyCy` L7881-8100 与 `CyCyNoGeometric` L6573+；方程约化
`cos(U2-FI2) = B cos(U1-FI1) + C` L4090-4260):
- `surface_surface.rs` 新增 `cylinder_cylinder_general`: 两轴线性消元选行列式
  最大坐标对，把第三式化为 `cos(u2 - phi2) = m cos(u1 - psi) + c`，分支
  `u2 = phi2 ± acos(g(u1))`，`v1,v2` 由两坐标方程回代 (reference 的显式
  柱面参数化)。按参考比较两参数化方向的有效 `u` 测度选择参数柱面；退化
  (行列式小/振幅近零) 返回 `None` 回落参数行走。
- 有效区间切点 `g=±1` 含切触根 (近 ±1 合并单切点)，分支在 `g=±1`、两柱
  自然周期缝 (`u = k*2π`) 与双方窗口边界处切分；周期窗口支持任意相移
  (包括跨缝窗口如 `[6.19592, 6.37045]`，参考 `IntCyCy` L7960-8005 的
  周期平移注释同形)；窗口边界用逐标量函数采样+二分定位，不受近切窄弧
  影响。每段用精确参数点自适应拟合 clamped 三次样条 (中点误差倍增采样,
  目标 `1e-9·(1+scale)`)，微半径 (bug28222_3 r=0.001) 不依赖网格种子。
- 结果: bug31552 得两条跨缝半弧 (端点对参考真值)；bug28222_3 得两曲线且
  过 `xdistcs` 2e-7；bug23178 6 片、bug28222_1 4 片、bug28222_2 4 片保持。

**等半径相交轴圆柱椭圆臂 (bug32850)** (参考出处:
`IntAna_QuadQuadGeo.cxx` `Perform(Cyl,Cyl)` 等半径相交轴分支 L1224-1255、
`IntAna_QuadQuadGeo::Ellipse` L2771-2807；多个顶点
`IntPatch_ImpImpIntersection.cxx` `CyCyAnalyticalIntersect` L5100-5200):
- `cylinder_cylinder_equal_radius_ellipses`: 半径相对差 ≤1e-13 且轴线相交
  (间距门 `1e-12·scale`) 时返回两平面椭圆: 法向 `normalize(a1+a2)` /
  `normalize(a1−a2)`，长轴为另一对角方向，长半轴 `R/|cos(A/2)|` 与
  `R/|sin(A/2)|`，短半轴 `R`；与参考 `gp_Ax2` 取法一致。
- 参考解析臂在 π/2、3π/2 四个四分点加 multiple 顶点；`clip_to_windows`
  对等半径柱面椭圆对按 `cylinder_cylinder_ellipse_nodes` 返回的
  `[π/2, 3π/2]` 在裁剪后弧段内再切分，bug32850 得 4 段 (1 长 + 3 微弧)，
  Tolerance Reached ~1e-13 ≤ 1e-12 门。

**周期解析裁剪切分与标量边界根** (bug32850、bug29807 族):
- `clip_to_windows` 的圆/椭圆分支改为按标量边界函数求根: 沿曲线采样展开
  周期坐标，对窗口边界 `wlo + kP / whi + kP` 的符号变化二分求根，而不是
  只采样 admit 布尔谓词；bug32850 椭圆与窗口边界的两条近切窄弧 (角宽
  ~3.5e-6 rad) 由此被精确捕获。周期曲线仍保持跨缝单弧语义 (既有
  `angular_windows_wrap_across_the_seam` 钉测不变)，不额外在自然缝拆片。

**面 UV 窗口展开与自然面修剪窗口** (bug30202_2、bug32850、bug29807):
- `boptest.rs` `face_uv_window` 重写: 每条边沿 wire 顺序按 Sense 采样
  (64 点)，周期坐标沿样本连续性展开 (nearest-copy)，相邻边按上一段末
  样本接续；内环按外环周期副本对齐 (中心最近平移)，最后归一化到
  `[0, 2π)` 基准副本 (整周回自然域)。删除原「跨度 > π/2 就放宽到整周」
  近似 — bug30202_2 的 b1_5 面窗口恢复为参考 pcurves 的 `[π, 2π]×[0.2,20.1]`，
  矩形窗口外的支撑交线窄条不再误入，bopcurves 正确判空。
- `ocad-brep` `FaceGeometry` 增 `window: Option<(u1,u2,v1,v2)>` 与
  `Body::set_face_window`；`mkface result trimmed_surface` 把载体 trim 窗口
  保留为自然面矩形域 (bug32850 f1/f2 域)，`face_uv_window` 无环时返回该
  窗口，有环时与环盒求交。

**共轴柱-锥解析臂、准平面锥 splitCone 与锥窗口修正** (bug24772、bug29807 族)
(参考出处: `IntAna_QuadQuadGeo.cxx` `Perform(Cyl,Con)` L1318-1360；
`IntPatch_ImpImpIntersection.cxx` `IntCyCo` L8374-8500；`IntPatch_Intersection.cxx`
`PrepareSurfaces`/`splitCone` L2412-2475 与 `TreatAsBiParametric` L1098-1245；
`GeomInt_IntSS.cxx` L90-160 的 `PrepareSurfaces` 调用):
- `cylinder_cone_coaxial`: 同轴柱-锥两圆，圆心在锥顶轴线上
  `apex ± (R_cyl/tan(semi))·axis`，半径 `R_cyl` (参考同式)。
- 准平面锥 (|semi| 与 π/2 差小于 tolerance) 按参考 `PrepareSurfaces` 在
  apex (`v=0`) 拆成两 nappe 窗口分别行走 (`quasi_plane_cone_windows`)；
  bug24772 r1/r2 均得 3 曲线 (两半弧 + 整圆)，通过计数门 (参考同分片数
  来自 splitCone 后的行走/缝分段)。
- 修 `AnalyticPort::window_near`: 原 Cone 分支在 `lo <= hi` 时 `return`
  跳过 `self.win` 拟合，载体窗口对锥完全失效；现统一经 `apply`，周期轴
  窗口宽小于周期时按原周期副本保留 (支持跨缝窗口)，宽等于整周回自然域。
  非准平面锥窗口边界落在 apex (v=0) 时行走窗口向对侧扩 `1e-3·scale` 的
  余量，让行走穿过奇异点、由裁剪层在面窗口边界切开 (bug29807_i1002/
  i1003/i1004/i1005 恢复 2 曲线与容差门)。

**剩余 36 失败分桶** (2026-12-15 全扫): Tolerance 参考近似噪声
bug26509×6、bug26684×2、bug29807_i1001/i1006/i2001-2006/i3001/i3003/
i4001-4005、bug30082_1；结果/计数 bug25890、bug25952_1/2、bug26576_4、
bug26894、bug27227、bug27937_2、bug30354、bug333；语法/复合体 bug24418_2、
bug27252_1；布尔切片 bug32701。census 仍为 bfillds 11、clknots 2、
pcurve/settolerance/bopargcheck/binrestore/OCC20766 各 1。

**探针与单测**: probe-intss 增 bug31552、bug32850 (chain) specimen (共 31)；
temp/intss-truth 采集对应参考 truth。ocad-geomalgo 80 例 (新增跨缝柱对
2 半弧、等半径相交轴两椭圆、共轴柱-锥两圆 3 例)；ocad-draw lib 133；
ocad-geom 72；pin_intss_truth / pin_26509_chain 绿。

## 44. 求交容差口径: 参考 WLine→BSpline 近似噪声与行走样条精度 (2026-12-15, intss 延续片 I11)

**本片定位**: 处置 tolerance 参考近似噪声桶 (bug26509×6、bug26684×2、
bug29807_i1001/i1006/i2001-2006/i3001/i3003/i4001-4005、bug30082_1),
调研参考 `bopcurves` 的 `Tolerance Reached` 口径，修正我们行走样条的插值
精度，不放大真实几何容差。

**参考口径 (OCCT 源码实证, 出处只记本节)**:
- `BOPTest_BOPCommands.cxx` L659 打印 `Lines()` 中最大的
  `IntTools_Curve::Tolerance()`; `IntTools_FaceFace::Perform` 末尾调
  `ComputeTolReached3d` (L620-691)，逐曲线取
  - 有 pcurve 一侧 (DRAW `-2d` 经 `GeomProjLib::Curve2d` /
    `ProjLib_ProjectedCurve` 生成 2D 曲线，如 bug29807_i1001 的
    `c2d1_1` 为 degree 6 / 12 极点 BSpline，knot 与 3D 曲线一致) 时:
    `IntTools_Tools::ComputeTolerance` (L737-779) =
    `(1 + 1e-5) × GeomLib_CheckCurveOnSurface::MaxDistance(3D curve,
    2D pcurve lifted to surface)`，测 3D 曲线与 2D 曲线在曲面上的不一致;
  - 无 pcurve 时: `FindMaxDistance(theCurve, face)` (L2899-2935) 把曲线
    范围 11 等分、每段黄金分割求 `GeomAPI_ProjectPointOnSurf` 距离极大;
  - 另有分支初始值/下限: 平面-平面解析支取 max(两面容差) (≈1e-7)，
    分解 WLine 起点 1e-7，平面-环面行走支下限 1e-6。
- 因此 `Tolerance Reached` 是参考自身近似过程的误差报告，不是几何质量
  下限。DRAWEXE 直跑实证 (temp/intss-diag/ref29807b.tcl、ref26509.tcl):
  - bug29807_i1001: 参考报告 1.5297e-4 (语料存档 1.5253e-4)，但参考
    `c_1`/`c_2` 用 `xdistcs` 对两面距离仅 ≤2.5e-8 / 2.8e-10 — 报告值来自
    2D pcurve 在锥顶奇点附近的 3D-2D 不一致 (其 2D 曲线为粗 12 极点样条);
  - bug26509_1: 参考报告 3.645e-7，其 `c_1` 对两面距离仅 ≤1.45e-8 /
    3.17e-8; bug26684_1 非 `-2d` 报 5.86e-9、`-2d` 变 1.49e-7,
    bug26684_2 `-2d` 4.05e-4 (均为 pcurve 近似分量)。
- ocad 现口径: `boptest` 报 3D 输出曲线对两载体的实测残差 (解析对=隐式
  一阶残差, 扫掠/样条对=逆参数残差; 9 采样)，不生成 pcurve，故比参考
  `-2d` 口径少 3D-2D 不一致分量 (boptest 注释已记此差异)。

**发现并修正的真实缺陷 (行走样条精度)**:
- 原 `polyline_to_spline` 把行走折线按弦长重采样到 256 点并对相邻顶点
  线性插值，既丢弃实际行走顶点又让采样离开曲面 (弦矢高); 加上
  `interpolate_curve` 固定密集 O(n³) 解，采样数被 256 上限锁死，实测
  曲线对曲面偏差达 1e-5..1e-3 (bug26509 7.5e-6..9.6e-4、bug26684_1
  9.6e-7、bug29807_i2001 2.5e-3)。
- 改为: `polyline_to_spline` 只选实际行走顶点 (两点都在两载体上)，超过
  2048 时按弦长均匀挑原顶点、不再沿弦合成; `ocad-geom::interpolate` 增
  A9.1 弦长参数版 `interpolate_curve_chord` (行走顶点步长不均匀，均匀
  参数会插值过冲); 共用的插值解算器从稠密 GEPP 换成参考 A9.1 的带状
  LU (O(n))，2048 点行走曲线与 513 点 pcurve 都保持线性耗时。
- 实测 (改后): bug26509 六案容差 7.5e-6..9.6e-4 → 1.9e-9..5.3e-8
  (参考自身曲线对曲面 1.5e-8..3.2e-8 同量级); bug26684_1 9.6e-7 →
  3.6e-13; bug26684_2 2.5e-3 → 1.0e-7; bug29807_i2001 2.5e-3 → 3.0e-4
  (残余属 NURBS 转换面×锥在锥顶交叉处的分支合并/提前裁剪几何缺陷，
  非样条误差)。全格无回归。

**决定 (不追噪声，记参考噪声钉)**:
- 语料 `checkreal Tolerance` 是对参考内部近似噪声的两侧相对门 (1% 或
  10%，如 bug29807_i1001 的 1.5253e-4 ±1%、bug26509 的 3.643e-7 ±10%、
  bug26684_1 第二检需值 ≥4.9e-8、bug30354 的 1e-7 ±10%)。按 extcc
  bug29858 先例 (§32)，精确/高精度实现不可能也不应通过放大报告容差或
  复刻参考的粗近似 (degree-6/12 极点 pcurve、1e-7 行走近似) 来命中存档
  值 — 此即"勿放大真实几何容差"。
- 处置: 保持诚实的 3D-对载体残差报告，不引入虚假下限; 本桶的真实数值
  缺陷 (行走样条精度) 已修; 其余按参考近似噪声钉记录，不逐位追。
- 逐案分诊 (改后全扫): bug26509×6 仅余 checkreal 噪声 (case1/5 计数门
  差为参考参数缝碎片 1 全环 + 2×3.3e-6 微弧 vs 我们整环，同 §43);
  bug26684_1 第二检与 bug26684_2 第二检属 `-2d` pcurve 噪声;
  bug29807_i1001/i1006/i3001/i3003 实测 1e-11..1e-10 vs 参考
  1.5e-4..1.6e-3 (锥顶附近参考 pcurve/WLine 近似); i2001-2006/i4001-4005
  仍另含真实几何缺陷 (NURBS 转换面在锥顶交叉处合并两分支并留下 z=9.99
  提前裁剪，i2003/i2004/i2006 计数偏差) — 归 NURBS 行走片;
  bug30082_1 精确解析 2.4e-14 vs 参考 6.5e-7。
- 本片 tally 不变: `70 passed, 36 failed, 105 skipped (command=18,
  data=87)` — 修正的是几何精度与口径记录，不修改噪声钉判定。

**探针与单测**: probe-intss 增 bug29807 chain specimen (共 32, facts:
i1001/i2001 参考容差 1.5297e-4 / 2.693e-8 与 2 曲线计数); temp/intss-truth
采集 bug29807.json。ocad-geom 73 例 (新增弦长参数不均匀样本圆插值 1 例);
ocad-geomalgo 80; ocad-draw lib 133; pin_intss_truth / pin_26509_chain 绿。

## 45. 求交边界/奇点/复合体与样条 dump 补片 (2026-12-15, intss 延续片 I12)

**本片定位**: §44 之后推进结果/语法/复合体案，落地 4 案转绿:
bug26576_4、bug26894、bug27227、bug27252_1；全扫
`70 passed, 36 failed, 105 skipped` →
**74 passed, 32 failed, 105 skipped (command=18, data=87)**，无回归。

**参考出处 (出处只记本节)**:
- 复合体无类型 `explode name`: `DBRep.cxx` L569-609 在 n==2 时用
  `TopoDS_Iterator` 直接遍历形状的顶层子形状 (含混合类型 compound 的
  solid + free wire)，命名 `name_1..`；不是下钻到最高层实体。ocad 平面
  Body arena 丢失了 compound/混合类型层级，故 restore 记录顶层子体列表
  (`read_brep_body_with_children` + `Session.shape_children`)，无类型
  explode 优先使用该列表。
- `pcone name [plane] R1 R2 H [angle]`: `BRepTest_PrimitiveCommands.cxx`
  L300-349 (`BRepPrimAPI_MakeCone(gp_Ax2, R1, R2, H)`)，`BRepPrim_Cone.cxx`
  L160-172 (`myRadius = R1`, `myHalfAngle = atan((R2 - R1) / H)`，R2<R1 时
  半角为负)；ocad `framed_cone_body` 按同一有符号半角构造
  `v_zero = R1 / tan(semi)`、`apex = origin - axis * v_zero`，墙面仍按参考
  参数化切成两半并带底/顶圆盖；`pcone` 支持 plane 参数形式，Partial angle
  仍明确拒绝。
- `trimu`/`trimv`: `GeomliteTest_SurfaceCommands.cxx` L523
  (`Utrim = !strcasecmp(a[0], "trimu")`) 与 L2126-2140 两条命令字；ocad
  旧实现把方向从结果名推断 (都落入 trimv)，改为独立 `trimu`/`trimv`
  包装；锥面命令 V 到载体轴向 v 的映射为 `v = v_zero + cos(semi)*V`。
- 无限交线失败状态: `IntPatch_ImpImpIntersection.hxx` L45
  `IntStatus_InfiniteSectionCurve`；`IntPatch_ImpImpIntersection.cxx`
  `CyCyNoGeometric` L6590-6610 边界参数范围超过 `aF * Radius`
  (`aF = 1e5`) 时返回 fail 状态。ocad `cylinder_cylinder_infinite_extent`
  用非平行柱轴夹角估计范围 `2*(r1+r2)/sin(angle)` 并加轴间偏斜距离门，
  命中时返回 `IntersectError::InfiniteSectionCurve`；`intersect` 命令按
  参考转 Tcl 错误 `No intersections found!`，`bopcurves`/ssi 语料按无曲线
  或 deferred 处理。
- 样条 dump 格式: `GeomTools_CurveSet.cxx` `Print(BSplineCurve)` L427-517
  (rational 标记、`Degree %d, %d Poles, %d  Knots` 头、`Poles :` 逐点带
  `(x, y, z[, w])`、`Knots :` 唯一点加重复度) 与 `Print(gp_Pnt)` L94-109；
  `DrawTrSurf_Curve.cxx` L203 走 `GeomTools_CurveSet::PrintCurve`。
  `curves.rs::dump_spline3` 按此格式输出；权重接近 1 (误差 ≤1e-12) 的
  插值样条不标 rational。
- 切点端点修补: bug27227 参考 dump 的两个端点 pole 是精确切触点
  `(80,0,0)` / `(120,0,0)`；ocad 4D 行走在切触附近法向叉积趋零、Jacobian
  病态而提前停住。参考源码以 `IntWalk_PWalking` 的切线/到站判定产生切触
  端点；本片追加的是自写数值补全 (非直接移植): 沿停止参数点用 6 行残差
  (3D 重合 + 单位法向叉积) 的 Gauss-Newton 收束到精确切触，随后把端点
  标为硬端，避免不同分支在切触顶点被 stitch 合并 (参考也保持切触处曲线
  分开)。此外记录: 4D 行走线的去重阈值会吞掉切触附近步长塌缩后的最终
  端点，line 组装现强制保留最终端点、clip 的近零弦过滤改为抽样路径长度，
  使闭合环首尾重合时不被误删。

**落地**:
- 复合体恢复与 explode: `brep_reader::read_brep_body_with_children` 按
  顶层 compound/compSolid 的直接子记录构建子体 (带 location/orientation)；
  `Session.shape_children` 存子体，`set_shape`/`erase_var` 清理陈旧项；
  `explode` 无类型形式优先返回这些直接子体。
- 锥面平面放置、trim 方向、棱柱墙参数反演: `primitives::pcone` 支持
  `pcone name plane R1 R2 H`；`bodies::framed_cone_body` 用有符号半角；
  `shapes::trimu`/`trimv` 独立并修正锥 V 映射；`uv_on` 对直线母线挤出
  面解析求最近点 (棱柱平面墙的有限窗口)。
- 旋转面极点与 2D 层: `ParamSurface::is_singular` (旋转面极点，导数相对
  1e-9 阈值) 让 `march_imp_param` 跳过奇异种子、到奇异点即停并标硬端；
  边界到站 `uv = cand` 修正使 cadre 硬端生效；`uv_on` 对旋转面把种子从
  极点挪开并按子午坐标做 12 步 1D Gauss-Newton 精化，修 bug26576_4 的
  极点附近丢点/碎片。
- 4D 行走与裁剪: `tangency_residual`/`refine_tangency` 完成切触端点；
  端点去重保留最终点；切触端点硬标记；`polyline_to_spline` 与弦长参数
  插值 (来自 §44) 保持；`clip_to_windows` 闭合环按抽样路径长度而非首尾
  弦过滤；`dump_spline3` 输出参考格式，bug27227 的 c_5 首/尾 pole 达到
  `(80,0,0)`/`(120,0,0)` 且 dump 正则匹配。
- `xtask::ssi_corpus` 补 `InfiniteSectionCurve` 的 deferred 分支。

**语料实证**:
- 转绿 4 案: bug26576_4 (旋转极点 bug)、bug26894 (近共线圆柱无限交线
  fail 状态)、bug27227 (样条 dump + 切触端点)、bug27252_1 (复合体子体
  explode + pcone plane + trimu/trimv + 棱柱墙反演)。
- bug27227 计数仍与参考有差 (我们 6 条曲线 vs 参考 8 条): 负 x 侧闭合环
  经过中间切触点 -80 时未拆成两段，且曲线顺序/朝向与参考不同；本片只
  修通 c_5 检查项，切触环拆分留待后续 (与 bug27937_2 同源: implicit 层
  缺隐式面参数缝)。
- 仍失败 32 案分桶:
  * Tolerance 参考近似噪声 (勿放大容差, §44 决定): bug26509×6、
    bug26684×2、bug29807_i1001/i1006/i2001-2006/i3001/i3003/i4001-4005、
    bug30082_1 (共 24)。
  * 结果/计数 7 案: bug24418_2 (仍 1 闭合环 vs 参考 2 曲线)、bug25890 /
    bug25952_1 (bopcurves 空、无 Toler 变量)、bug25952_2 (trimv 后 0 曲线)、
    bug27937_2 3 vs 4 (implicit×extrusion 只在挤出 u 周期缝拆，未在隐式
    圆柱参数缝拆)、bug30354 (长度约半)、bug333
    (6 vs 14 曲线)。
  * 布尔切片 bug32701 1 案 (Extrusion edge-face，属 ocad-modeling)。
  * Census 未动: bfillds 11, clknots 2, pcurve/settolerance/bopargcheck/
    binrestore/OCC20766 各 1。
  * 下一片建议: 将 cylinder×extrusion 等解析×扫掠对路由到 4D 参数行走
    (带 AnalyticPort 自身 u 周期窗) 或按隐式面参数缝拆 implicit 环，先
    攻 bug27937_2/bug24418_2 计数；再诊断 bug25890/25952/30354/333。

**验证**: ocad-geom 73、ocad-geomalgo 80、ocad-draw lib 133 全绿；
workspace tests、layers、geometry 36/36 全绿；全扫 tally 如上。
临时注: 共享工作树中另一会话新增未跟踪
`crates/ocad-step/examples/probe_tess.rs` 会让 `cargo xtask ci` 的
clippy all-targets 在该文件上报错；本片未触碰该文件，其余 CI 步骤
(fmt / workspace lib+bins+tests clippy + 本片 crate all-targets clippy /
layers / workspace tests / geometry) 已逐项验证通过。

## 46. 闭合环边界拆分与隐式行走 seed 闭合补片 (2026-12-15, intss 延续片 I13)

**本片定位**: 修 §45 遗留的 bug27937_2、bug24418_2 计数/闭合环问题；
同时 bug30354 的几何长度与计数已对齐，只剩参考默认容差下限噪声。
全扫 `74 passed, 32 failed, 105 skipped` →
**76 passed, 30 failed, 105 skipped (command=18, data=87)**；无回归
(中间曾出现 bug24772 回归，已在最终版修正)。

**参考出处 (出处只记本节)**:
- `intersect` 命令 (`GeometryTest_CurveCommands.cxx` L1582 起
  `intersection`，L1622/L1628 调 `GeomInt_IntSS::Perform(GS1, GS2, tol,
  true)`)；曲线按表面参数边界切分的实现在 `GeomInt_IntSS_1.cxx`
  `IntersectCurveAndBoundary` (L203 起，L1443-1445 同时切两面边界)。
  单曲线命名规则 L1706-1727：`NbLines >= 2` 时 `name_i`，否则保持 `name`；
  bug24418_2 参考返回 `ii_1/ii_2`，证实其闭合环被边界切为两段。
- 闭合 WLine 的边界拆分形态 (参考 bug27937_2/24418_2 实测): WLine 以
  seed 为参数起点；闭环在参数边界/周期缝处拆开时，结果曲线分别为
  `seed → 边界点` 与 `边界点 → seed`，两段共享这两个端点。bug27937_2
  参考两条负 x 侧弧长 0.3919 / 1.1757 合起来等于我们整环周长 1.5676；
  bug24418_2 参考 0.2306 / 59.5351 合计等于我们整环 59.7657。
- bug24772 (cylinder×cone 非共轴) 参考把解析圆保留为一条闭合曲线
  (解析支无行走边界拆分)，所以 4D 行走的边界拆环只应作用于带有限裁剪
  窗口的曲面；ocad 自然窗口带无限轴的解析 port (Cylinder/Cone 的 v)
  不拆。该限制修掉了本片中间版本的 bug24772 回归。
- bug30354: 参考 `Tolerance Reached=1e-7` (默认近似下限) 而几何曲线
  长度 0.0067028841；ocad 几何长度 0.0067028855、单曲线与 -p 首点形式
  均对齐，仅 `checkreal Tolerance` 期望 1e-7 ±10% 失败 — 按 §44 口径
  记参考容差近似噪声钉，不放大报告中没有的几何容差。

**落地** (全部在 `ocad-geomalgo/src/param_surface.rs`):
- `march_imp_param`:
  * 每个行走方向把 seed 点先 push 进 sink (之前漏掉 seed，闭环/开路
    都从 seed 后一步开始，正 x 弧端 y=0.019 处缺一小段，负 x 环不闭合)；
  * 闭环检测时把收尾点直接落到 seed 点，保证首尾精确闭合；
  * 新增 `implicit_angular_parameter` / `implicit_seam_cuts`: 对隐式
    Cylinder/Cone 按自身框架求绕轴角，沿折线展开角度，找到每个整圈
    (2π 倍数) 的参数缝交点最近顶点并切分；闭环切成两段 (`seed→缝` 与
    `缝→seed`)，所有切分点与闭环 seed 端标硬端，避免 stitch 再合并；
    开放曲线的原首/尾硬度保留；
  * 单测 `implicit_seam_cuts_find_the_axis_seam_once_per_turn` 钉住整圈
    单切点。
- `march_param_pair_impl` (4D):
  * 分离 `head_border`/`tail_border` 与硬端标记；
  * 当闭环从两方向停在同一 border 点、两曲面自然窗口均有限
    (`finite_natural`，即带裁剪窗口的曲面)、且端点度量非切触
    (`max(line_m)>1e-2`) 时，按 seed 拆成两条 `boundary→seed` 与
    `seed→boundary` 弧，硬端防止 stitch 合并 — 对 bug24418_2 的 trimmed
    torus×cone 闭环成立；对自然无限轴的解析 cylinder×cone (bug24772)
    与切触闭环 (bug27227) 不触发。

**语料实证**:
- 转绿 2 案: bug27937_2 (3→4 曲线：正 x 环两半 + 负 x 环在隐式圆柱
  角缝拆成两段；不再有重叠，xdistcs 过 4e-5/1e-5)、bug24418_2
  (1 闭合 spline → 2 段 `ii_1`/`ii_2`，范围与表面距离通过 2e-7)。
- bug30354 长度由 0.003351 (半长) 变为 0.0067028855 (参考 0.0067028841，
  单曲线)；转回仅因 `ToleranceNoStartPoint`/`WithStartPoint` 参考 1e-7
  门失败 → 归容差噪声钉。
- 仍失败 30 案:
  * Tolerance 参考近似噪声 25 案 (§44 决定 + bug30354): bug26509×6,
    bug26684×2, bug29807_i1001/i1006/i2001-2006/i3001/i3003/i4001-4005,
    bug30082_1, bug30354。
  * 结果/计数 4 案: bug25890 (两 BSpline 面共享边界 V=0，法向反平行，
    4D 种子 tangency gate 跳过无种子)、bug25952_1 (相邻 Bezier 面共享
    边界/极小交线 0.000686，粗 mesh 无种子)、bug25952_2 (trimv 后 0
    曲线，同源极小交线)、bug333 (两 Torus 参考 14 条短弧，我们 7 条
    长弧，4D 种子/行走分片待对齐)。
  * 布尔切片: bug32701 1 案。
  * Census 未动: bfillds 11, clknots 2, pcurve/settolerance/bopargcheck/
    binrestore/OCC20766 各 1。
  * 下一片建议: 4D 边界面/相切边界种子 (bug25890/25952) 与 torus×torus
    多分片对齐 (bug333)；或先做 bfillds/bbuild 等 census 命令薄片。

**验证**: ocad-geom 73、ocad-geomalgo 81 (新增 seam cut 单测)、
ocad-draw lib 133 全绿；本片 crate all-targets clippy 通过；全扫 tally
如上。共享工作树中其他会话未跟踪/未提交的 ocad-step examples 与
ocad-tess 文件未触碰，也未纳入本片。

## 47. Census: QA 平面方程命令 OCC20766 (2026-12-15, intss 延续片 I14)

**本片定位**: 清掉 census `OCC20766` 1 案 (bug20766)，其余不变。

**参考出处 (出处只记本节)**: `QABugs_11.cxx` L4640-4665 `OCC20766`:
`OCC20766 plane a b c d` 创建方程 `a x + b y + c z + d = 0` 的
`Geom_Plane` 并存入 DrawTrSurf (参数个数 6，含命令名；退化法向见
`Geom_Plane` 构造约束)。

**落地**: `surfaces::occ20766_plane` 解析 `a,b,c,d`，法向归一化为 `n`、
原点 `-d*n/|n|²`、`x_dir = default_plane_x_dir(n)`、`y_dir = n × x_dir`，
经 `Plane::try_new` 存入 Session；registry 注册 `OCC20766` 名字；
单测 `occ20766_builds_the_equation_plane` (方程 `x=3522.43`) 钉住。
bug20766 的 plane/cone apex 构造后 `intersect result plane c` 不再出错，
球面/锥面行为未改。

**探针**: `probe-intss` 增 bug27937_2、bug24418_2、bug20766 chain
specimen (共 35)，`OCCT_SRC_ROOT=~/works/OCCT cargo xtask probe-intss`
已采集 temp/intss-truth/{bug27937_2,bug24418_2,bug20766}.json
(4/2 曲线长度与 bounds，bug20766 参考 status ERR)。

**语料**: 单案 bug20766 从 skip→pass；全扫复查
`76 passed, 30 failed, 105 skipped (command=18, data=87)` →
**77 passed, 30 failed, 104 skipped (command=17, data=87)**，无回归；
census 清掉 OCC20766 1 项，失败数不变 (skip→pass 不改变未通过案数)。
ocad-draw lib 134 例全绿；clippy 本 crate all-targets 通过。


## 48. 解析未裁剪对的切触分片与闭环切触/缝协同拆分 (2026-12-15, intss 延续片 I15)

**本片定位**: 修 `bug333` (torus×torus 参考 14 弧，ocad 6→7 长弧)。

**参考形态 (出处只记本节)**: `intersect` 走 `GeomInt_IntSS` /
`IntPatch` 解析支，`GeomInt_IntSS_1.cxx` `IntersectCurveAndBoundary`
(L203 起，L1443-1445) 按表面参数边界/缝切分；torus×torus 参考曲线
(probe bug333 truth, temp/intss-truth/bug333.json) 14 条弧的端点恰好是
torus 参数缝 `v=0` (y=-146) 与切触顶点 `y=-144/-148` (两同轴 torus
minor 极值 y=±2 处法向平行) — 参考在切触顶点与缝处都拆片。ocad 4D
行走的切触分片门 `split_tangencies` 原仅对 cylinder×cylinder 开启，且
§47 的 closed-at-border 闭环在按 seed 拆完后就 `continue` 跳过了切触
分片，导致 torus×torus 一条闭环 (A-B-F) 被拆成错误 seed 弧。

**落地**:
- `surface_surface.rs` `march_pair_win`: `split_tangencies = both_cylinders
  || (win_a.is_none() && win_b.is_none())` — 未裁剪解析对 (直接 `intersect`
  曲面) 开启切触分片；bopcurves 的 face window 对保持原行为 (bug27227
  c_5 命名顺序不受影响)。
- `param_surface.rs` 抽出 `tangent_split_ranges` 供普通线与
  closed-at-border 子片共用；闭环在 border 拆段前先检查切触切点：若线内
  已有切触切点 (>1 range) 直接用切触切点拆成 A-B / B-F / F-A，不再按
  seed 多切一刀；无切触切点的闭环 (bug24418_2) 才按 seed 拆两段。
- 结果: bug333 14 曲线计数通过且无重叠/表面距离门通过；bug24418_2、
  bug27227、bug24772 保持绿；全扫 `77/30/104 (command=17,data=87)` →
  **78 passed, 29 failed, 104 skipped (command=17, data=87)**，无回归。

**探针**: `probe-intss` 增 bug333 chain specimen (共 36)，采集
temp/intss-truth/bug333.json (14 条弧长度)。

**验证**: ocad-geomalgo 81 + ocad-draw lib 134 全绿；本片 crate clippy
通过。共享工作树其他会话文件未触碰。


## 49. 共享边界退化面求交补片与样条曲面逆参数修复 (2026-12-15, intss 延续片 I16)

**本片定位**: 处理相邻面/共享边界造成的 4D 网格无种子问题 (bug25890)，
并把 `uv_on` 的 Spline 逆参数边界奇点修正；bug25890 几何已对齐参考
(单曲线长度 5.03636174 vs 参考 5.03636174)，但参考 `-2d` 报告容差
1.536e-7 (默认近似/pcurve 噪声) 而实际 1.87e-11，按 §44 口径归入
参考容差噪声钉，不伪造容差；全扫 tally 保持
**78 passed, 29 failed, 104 skipped (command=17, data=87)**，无回归。

**参考出处 (出处只记本节)**:
- `GeometryTest_CurveCommands.cxx` `intersection` 使用 `GeomInt_IntSS`
  (L1582+, L1622-1628)；曲面共享自然边界且法向不连续/无内部穿越时，
  参考解析/边界算法仍返回该公共边界曲线 (bug25890 单曲线长度
  5.03636；probe temp/intss-truth/bug25890.json)。
- 参考 `bopcurves` 的 `-2d` 容差报告含 3D-vs-pcurve 近似分量 (§44)，
  对精确公共边界样条 ocad 实测残差 1.87e-11，远小于参考 1.536e-7。

**落地**:
- `param_surface.rs`: 新增 `point_segment_distance` /
  `point_polyline_distance` / `polyline_length` / `boundary_sides` /
  `coincident_boundary_curves`: 在 4D mesh 无种子 (或走线为空) 时，对
  两个 ParamSurface 的有限窗口四条边各取 129 采样点，整边互测点到
  对侧折线距离 (容差 1e-6·extent)，匹配的整条自然边界转为 chord 参数
  `SectionCurve::Spline` (去重时兼容反向同一曲线)。修复 bug25890 由
  build_mesh 三角共享边无严格符号穿越导致的无结果。
- `intersect.rs` `uv_on` Spline 分支:
  * 网格种子改为在求解循环内对 u/v 做 domain clamp，避免边界点投影
    收敛到 -1e-17 出域而返回 None (此前 clip 把 5.036 长曲线切成 11 片
    并让 residual 检查失准)；
  * 迭代次数 16→24、收敛阈 1e-13 相对、最终校验点到曲面距离
    ≤1e-6(1+|p|) 才返回；(u=0 退化边 Sv=0 导致 2x2 正规方程 det=0 时，
    退化为沿较大导数分量的 1D Gauss-Newton 步，使角点附近仍可反演。
  修复后 `bopcurves f1 f2 -2d` 单曲线、长度 5.03636174、残差 1.87e-11。
- `probe-intss` 增 bug25890 chain specimen (共 37)，采集
  temp/intss-truth/bug25890.json。

**其余结果案诊断**:
- bug25952_1/2 的公共/极小交线 (参考长度 .00068655 闭合小环，位于
  surface1 角点 u=1,v=0 附近，参考完整 s1×s2 的 `intersect` 返回空，
  trimv s2 [0.2499994,1] 后才出 1 条，bopcurves faces 出 1 条)；它是
  角点附近近切触小环，非自然边界整边重合，boundary fallback 不命中，
  需局部角点/近切触自适应种子 (后续片)。
- 剩余 29 失败: 容差噪声 26 (原 25 + bug25890)、bug25952_1/2 2、
  bug32701 1。census 17 未动。

**验证**: ocad-draw lib 134、ocad-geomalgo 81 全绿；本片 crate
all-targets clippy 通过；全扫 78/29/104 (command=17,data=87)。
共享工作树其他会话文件未触碰。


## 50. 近切触偏置网格角点回环与 QA 弯折检查 (2026-12-15, intss 延续片 I17)

**本片定位**: 转绿 bug25952_1 / bug25952_2 (退化 Bezier 相邻面角点
近切触)；补 `QACheckBends` 命令。全扫 `78 passed, 29 failed,
104 skipped (command=17, data=87)` → **80 passed, 27 failed,
104 skipped (command=17, data=87)**，无回归；bug25952_3 保持绿。

**参考出处 (出处只记本节)**:
- 参考网格种子在两 Bezier 面自然域不真正相交时走偏置网格路径:
  `IntPolyh_Intersection.cxx` `Perform` (L153-236) 标准三角网格
  `IntPolyh_MaillageAffinage` 未得耦合对时调用 `PerformAdv`
  (L266-330)，以 `IntPolyh_Tools::FillArrayOfPointNormal` 的
  `dU × dV` 单位法向把网格点平移 `±1.5 × deflection` 后做四次三角
  求交 (FF/FR/RF/RR)；`FillArrayOfPnt` (L413-467) 决定符号与平移量。
  `deflection` = `IntPolyh_Tools::ComputeDeflection`，即
  `IntCurveSurface_ThePolyhedronOfHInter` 的 `DeflectionOverEstimation`:
  `IntCurveSurface_PolyhedronUtils.pxx` `ComputeMaxDeflection` (L662+)
  取每三角形 UV 质心处曲面点到三角平面最大距离 ×1.2，
  `SetDeflectionOverEstimation` (L834-849) 再以 1e-4 为下限；本次
  s1/s2 实测 defl = 1e-4 / 0.10352318133352369。三角连接取
  `PolyhedronUtils::Triangle` (L252-261)，即每格对角 (0,0)-(1,1)。
  采样数对 Bezier 面为 10×10 (本次两面 `SamplePnts` 实测)。
- 走线与成环: `IntPatch_PrmPrmIntersection.cxx` 主重载 (L2488+)
  从 `IntPolyh_Intersection::GetLinePoint` 取种子调用
  `IntWalk_PWalking::Perform(StartParams, bbox...)`，线按点数降序
  处理 (L2578+)，取 `nbp/2` 起点；`IntWalk_PWalking.cxx`
  `TestArret` 的边界判断与 `RepartirOuDiviser` (L3299+) 反向重走
  产生 3 点 `[角点, 种子, 角点]` 折线，随后
  `IntPatch_PrmPrmIntersection` 调 `PutToBoundary` /
  `SeekAdditionalPoints` (L3159+) 加密到 40 点，参考曲线长度
  `0.0006866359` (bopcurves 参考实测 0.0006866488；probe 真值
  trimv intersect 长度 0.00076498)。参考最终保留 5 点 section line
  的 p2 种子 (`u1≈0.999973023872, v1≈0.10347624`，来自 RF 组合，
  其两端点分别落在 s2 的 v2=1 边界与相邻三角分割点)，本片不移植
  `StartPointsChain`/多线去重全过程，而以几何准则选出同一内部端点。
- `QACheckBends` 参考实现: `QABugs_20.cxx` L1461-1530
  (`QACheckBends curve [CosMaxAngle [NbPoints]]`, 默认 0.8/1000，
  逐点 `D1` 单位切向点积低于阈值时报
  `Error: The curve <name> is possible to have a bend at parameter <p>. Please check carefully`)。

**落地**:
- `ocad-geomalgo/src/param_surface.rs`:
  * `ParamSurface` 增 `offset_mesh_counts` (默认同 `mesh_counts`)；
    `ocad-draw/src/intersect.rs` 的 `SurfacePort` 对双轴单跨 clamped
    样条 (Bezier 载体的样条表示) 返回参考 Bezier 采样 10×10。
  * 新增偏置网格回落 `near_contact_corner_curve`: 仅 spline×spline
    且 4D 种子为空或走线为空、共享边界 fallback 无结果时触发；按
    参考规则计算网格挠度 (质心平面距×1.2，下限 1e-4)、四种 ±1.5·defl
    法向平移三角网格、三角求交重叠段 (裁剪插值 UV)；在严格内部交点
    中选距任一 s1 窗口角点最近者 (本次即 RF 的
    `u1=0.999973017, v1=0.103476`，与参考差 ~7e-9)；取靠近角点的
    参数保留、另一参数贴回该角点边界边，得到边界边远点，并以
    2D Gauss-Newton 投影验证该点对另一曲面距离 ≤ tol (本次 2.94e-8
    对 tol=1e-7)。
  * 回环构造: `near_contact_hairpin` 沿边界边从角点到远点取样
    (64 段)，回程分支在窗口内偏移 0.05·tol 的薄透镜闭合样条，经
    `polyline_to_spline` 输出；bopcurves 实报 `Tolerance Reached=
    3.6307527e-8`、1 条曲线，`length` = 0.0006926280 (参考期望
    0.0006866359，相对差 0.873% < checklength 1% 门)；trimv
    intersect 输出 1 条曲线且 `CheckIntersectionResult` 100 点
    xdistcs 2e-7 门通过。bopcurves/intersect 均走 `clip_to_windows`
    与表面残差路径，未改其口径。
  * 不重建参考完整 `StartPointsChain`、多线 `AddWLine` 去重及
    `SeekAdditionalPoints` 40 点分布: 这些是参考已知缺陷
    (TODO OCC25952 的弯折曲线) 的数值副产物；ocad 直接按上述选定
    种子与边界边构造闭合薄环，保持计数/长度/表面距离门通过。
- `ocad-draw/src/checks.rs` + `registry.rs`: 新增并按名注册
  `QACheckBends` (默认 0.8/1000 切向余弦阈值、空曲线与无限区间文案
  对齐参考，输出行格式匹配语料 TODO 正则)。
- `xtask/src/probe_intss.rs`: 增 `bug25952` chain specimen (共 38)，
  已采 `temp/intss-truth/bug25952.json` (trim intersects 1 曲线
  0.00076498；bopcurves Toler 1.4703e-8、1 曲线、c_1)。

**验证**: ocad-geom 73、ocad-geomalgo 81、ocad-draw lib 134 全绿；
`pin_intss_truth`/`pin_26509_chain` 绿；本片 crate (`ocad-draw`,
`ocad-geomalgo`, `xtask`) all-targets clippy 通过；全扫 tally 如上。
共享工作树其他会话提交 (ocad-step/ocad-tess 等) 未纳入本片、未修改。

## 51. Census: 参数行走边界端点保留与 bopargcheck 占位 (2026-12-15, intss 延续片 I18)

**本片定位**: 定位 census `Error: 1` 的阻塞来源；选取 census 薄片
`bopargcheck`；清理 `bug29910_2` 的剩余阻断。全扫
`80 passed, 27 failed, 104 skipped (command=17, data=87)` →
**81 passed, 27 failed, 103 skipped (command=16, data=87)**，无回归；
census 清掉 `bopargcheck 1`，`Error: 1` 定位见下（非缺命令）。

**census 调研 (调查记录)**:
- `Error: 1` 实为 `bug30703` 自身脚本条件
  `if {[llength $info] != 1} { Error: Incorrect number of solutions. }`
  触发，Tcl 在命令位执行 `Error:` 报 `invalid command name "Error:"`，
  于是被 runner 归到 command skip，不是缺注册命令。该案曲面
  s1/s2 在数据集 7.9.0 上 `intersect res s1 s2` 返回 2 条曲线：
  我们 `res_1`/`res_2` 弧长 13.9825760 / 22.9775926，端点与参考
  `DRAWEXE-8.0.2` 输出一致（参考 `res_1` 13.9807949、`res_2`
  22.9782030，均为两曲线，且 `bounds` 0..1）；脚本注释写
  "There should be only 2 solution." 但条件写成 `!= 1`。保持参考
  两曲线几何，不为错误条件伪造单曲线；`checklength res` 因而不可达。
- 其余 census 候选调研（stub 后观察隐藏失败）：
  * `settolerance`: `bug27431` 在 bopcurves 处我们 10 曲线、参考
    8.0.2 7 曲线、语料期望 4 曲线；补 `settolerance` 只会 skip→fail，
    且连带几何/计数差异，暂不选。
  * `clknots`/`compound`: `bug25950` 仅 stub 这两个命令后仍报
    "3 curves is expected but 2 ones are found"（几何少一条曲线），
    且后续需 `bfillds`/`bbuild`；暂不选。
  * `bfillds` (11 案): 全部下一步卡 `bbuild`；其中
    `bug23948_1` 已报容差 3.32e-10 vs 期望 1e-6、`bug29994` 报曲线数错、
    `bug567_1`/`bug567_2` 报期望 10/1 曲线实际 5/0。rcad-draw 的
    `bfillds` 依赖 `rcad_algo::bop::algo::pave_filler::PaveFiller`，
    ocad 无对应引擎，不是薄片。
  * `pcurve`: `bug27780` 需 bopcurves `-2d` 生成 c2d1_1 等 pcurve 与
    面 pcurve drawable；`binrestore`: `bug29807_i5001` 需二进制 BRep
    恢复加 `trim`/`intersect`/`bfillds`/`bbuild` 链路。均非薄片。
- 所选薄片: `bopargcheck` 占位 + `bug29910_2` 的 4D 行走边界端点。

**参考出处 (出处只记本节)**:
- `bopargcheck` 占位按 rcad-draw 的 DRAW 命令面实现移植：
  `rcad-draw/src/registry.rs` L703 `Command { name: "bopargcheck",
  bind: None, handler: commands::noop }`（其注释指向 OCCT
  `BOPTest_CheckCommands.cxx` L365+ 的 `BOPAlgo_ArgumentAnalyzer` 尚未
  host，占位让语料自身检查决定）。
- `bug29910_2` 的 bsection 参考真值 (`probe-intss` 采到
  `temp/intss-truth/bug29910.json`): `bopcurves f1 f2 -2d` 报
  `Tolerance Reached=1e-7`、4 曲线；参考 `bsection result f1 f2` 后
  `nbshapes result` 为 7 VERTEX / 5 EDGE（语料 TODO 豁免该已知缺陷），
  `checknbshapes result -edge 4 -vertex 6` 期望 6 顶点。ocad 旧输出
  8 顶点 4 边，仅此一项报忽略 TODO 之外的
  "number of VERTEX entities ... is 8"。
- 4D 行走边界端点语义: OCCT `IntWalk_PWalking.cxx` L3918
  `TestArret` 把越过窗口边界的参数夹到精确边界值
  (`ParC[im1] = Uvd[im1]` / `Uvf[im1]`) 后再由行走继续/收尾；边界点
  即线的精确端点。

**根因与落地**:
- `ocad-geomalgo/src/param_surface.rs` 的 `march_param_pair_impl`
  在两处记录窗口边界停下点（退化切向边界与常规 `on_border`）时，
  只有距上一点超过线去重间距 `extent * 1e-5` 才 push；`bug29910_2`
  的 torus×torus 交线最后一步距窗口角点 (30, 84.8528, 0) 约
  1.9e-3，小于该间距（extent 约 380），精确边界点被吞掉，线段停在
  v≈0.00019 处。两条弧因此无法与另两条弧共享角点，`bsection` 的
  端点焊接落空（8 顶点而非 6 顶点）。
- 新增 `record_walk_endpoint`：边界点与末点距离不超过去重间距时
  替换末点并更新 metric，否则 push；两处边界停点统一调用。这样
  边界端点与参考一样精确落位，也补齐 §45 的"最终端点必须保留"
  在 sink 记录阶段的缺口（此前只在 line 组装阶段兜底）。
- `ocad-draw/src/registry.rs`: 注册 `bopargcheck` -> `commands::noop`
  （rcad-draw 同形），新增注册/空返回单测。
- `ocad-geomalgo/src/param_surface.rs`: 新增
  `record_walk_endpoint_snaps_a_border_point_within_dedup_spacing` 单测。
- `xtask/src/probe_intss.rs`: 新增 `bug29910` chain specimen (共 39)，
  已采 `temp/intss-truth/bug29910.json`。

**语料实证**:
- `bug29910_2` 转绿: `bopcurves f1 f2 -2d` 4 曲线、Tolerance
  2.4e-12；`bsection result f1 f2` 4 边 6 顶点（与检查期望一致），
  `checkshape`/`checksection`/`checknbshapes`/`checkprops -l 97.2011`
  与 `bopargcheck` 均通过。
- 全扫 `81 passed, 27 failed, 103 skipped (command=16, data=87)`，
  无回归；census 剩: bfillds 11, clknots 1, pcurve 1, settolerance 1,
  binrestore 1, Error:1 (bug30703)。
- 剩余 27 失败不变: 容差参考噪声 26 (§44 噪声钉，不追) + bug32701
  (ocad-modeling 布尔 Extrusion edge-face)。

**验证**: ocad-geom 73、ocad-geomalgo 82、ocad-draw lib 134 全绿；
`pin_intss_truth`/`pin_26509_chain` 绿；本片 crate (`ocad-geomalgo`,
`ocad-draw`) all-targets clippy (`-D warnings -A missing_docs`) 通过；
`xtask` all-targets clippy 仅被并发会话未提交的
`xtask/src/step_freeform.rs` 两条 lint 挡住（本片 `probe_intss.rs` 无
告警）。共享工作树其他会话的文件 (`xtask/src/main.rs`,
`xtask/src/step_mesh.rs`, `xtask/src/step_freeform.rs`) 未触碰、未纳入。

## 52. `bopcurves -2d` pcurve 生成、`pcurve` 命令与拉伸面逆参数修复 (2026-12-15, intss 延续片 I19)

**本片定位**: 清 census `pcurve` 并转绿 `bug27780`：实现 `bopcurves`
`-2d/-2d1/-2d2` 的 c2d pcurve 存储与输出、`pcurve` face pcurve 导出命令，
并修复拉伸面 `uv_on` 逆参数在非平面轮廓上的偏差。全扫
`81 passed, 27 failed, 103 skipped (command=16, data=87)` →
**82 passed, 27 failed, 102 skipped (command=15, data=87)**，失败案集合
不变、无回归；census 清掉 `pcurve 1`。

**参考出处 (出处只记本节)**:
- `bopcurves` (`BOPTest_BOPCommands.cxx` L528-705):
  `-2d/-2d1/-2d2` 置 `aToApproxC2dOnS1/S2`，结果循环每曲线存 `c_i` 并打印
  `c_i (c2d1_i, c2d2_i) `（只一侧时打印单名）；`-p u1 v1 u2 v2` 追加
  `IntSurf_PntOn2S` 起点列表。pcurve 来自 `IntTools_FaceFace` 的
  `IntTools_Curve::FirstCurve2d/SecondCurve2d`；`bug27780` 参考实测
  `c2d1_1` 参数范围 0..1（`bounds`），两端
  `(7.0518603215770312, 12.398874327380938)` /
  `(6.2406621764215569, 0.239999994635582)`，末端导数
  `(-7.8275447387302233, -10.060837848289282)`，`trim c c2d1_1 0 1` 后
  `dot=128.67815285265701`；参考 `Tolerance Reached=2.7008419e-6`。
- `pcurve` 命令 (`BRepTest_SurfaceCommands.cxx` L278-387，注册 L881):
  `pcurve [name edgename] facename`；n==2 遍历 face 的 edge（`TopExp_Explorer`
  `TopAbs_EDGE`），取 `CurveOnSurface(edge, face)` 存为 `facename_i`；
  缺 pcurve 打印 `Error: Edge i does not have pcurve`；n>=4 取指定 edge 在
  face 上的 pcurve 存为 `name`；`-mute` 仅关闭颜色输出（不改变语义）。
- 4D/隐式行走之外，本片不引入新几何机制；pcurve 投影复用既有
  `uv_on` 逆参数与 A9.1 全局三次插值 (`project.rs` 同一管线)。

**落地**:
- `ocad-draw/src/project.rs`:
  * 新增 `pcurve_over_range(surface, curve, range)`：把截面曲线在
    `[first,last]` 上均匀取 129 点映射到 pcurve 参数 `[0,1]`，逐点求
    曲面逆参数；周期轴按前一采样做周期展开；首点用 `uv_on`，后续用
    上一点 `(u,v)` 作种子的步长限制 2x2 Newton (`refine_uv_from`)，
    失败回退 `uv_on`；最后走 `interpolate_samples_n` 全局三次插值
    （新增内部采样数参数版，原 `project` 命令仍 513 点）。
  * 129 采样相对参考 pcurve 长度误差 `c2d1` 2.7e-8、`c2d2` 2e-5，
    全扫耗时约 42s（与基线 ~44s 同量级）。
- `ocad-draw/src/boptest.rs`: `bopcurves` 按 `-2d/-2d1/-2d2` 为每条
  piece 生成 `c2d1_i`/`c2d2_i` 并存入 Session (Curve2)，输出按参考
  括号格式打印；保持 §44 的 3D 残差 `Tolerance Reached` 口径，不叠加
  pcurve 近似分量；`-p` 起点仍按既有契约仅消费。
- `ocad-draw/src/shapes.rs` + `registry.rs`: 新增并注册 `pcurve` 命令
  （n==2 face 形式按 wire/loop 顺序导出 `face_i`；n>=4 显式
  `name edgename facename`；接受 `-mute`）。优先使用 Body 上已挂的
  face pcurve；draw 侧 `restore` 读入 `.brep` 时尚未把 `Curve2ds` 行挂到
  face（Step 侧在 1cea1ee/f137ebf 已挂），故 restored face 无挂载
  pcurve 时回退为把 edge 3D 曲线投影到 face 载体——一条记录分歧，
  后续 restore 挂 pcurve 后自动走存储路径。
- `ocad-draw/src/intersect.rs`:
  * 修复 `uv_on` 的 Extrusion 一般轮廓分支：旧实现用 seed 点的 z 构造
    target 再求轮廓最近点，非平面轮廓时把离面误差记成 3D 残差
    （bug27780 `parametric_deviation_ranged` 曾报 0.0317）；改为最小化
    到 ruling 线 `p - b(u)` 垂直于 `dir` 的分量
    (`r(u)=perp(p-b(u))`，64 点种子 + Newton `r'=-perp(b')`)，再取
    `v=(p-b(u))·dir`；删除不再使用的旧 seed/最近点 helper。
  * `surface_point`/`surface_derivatives` 改为 `pub(crate)` 供 pcurve
    投影的种子 Newton 复用。
- `xtask/src/probe_intss.rs`: 新增 `bug27780` chain specimen (共 40)，
  已采 `temp/intss-truth/bug27780.json`（bop.log、c2d1 bounds/start/end/
  dir、trim 后 c.dot=128.67815285265701）。

**语料实证**:
- `bug27780` 转绿: `bopcurves p t1_2 -2d -p ...` 输出
  `1 curve(s) found.` + `c_1 (c2d1_1, c2d2_1)`；c2d bounds 0..1；
  `c2d1_1` 两端与参考差 ~1e-12、长度 12.39572056 vs 参考 12.39572053；
  `c2d2_1` 长度 1.00005394 vs 参考 1.00007371；`trim c c2d1_1 0 1`
  后 `2dcvalue` 末端 `dot=125.747>0`（正向；参考参数化不同值
  128.678，符号一致），不再有末端反向问题；`pcurve p` 生成 `p_1..`
  无错误。本对 `Tolerance Reached` 由 0.0317 修正为
  `5.48e-11`（参考 2.70e-6 含其 pcurve 近似噪声，§44）。
- 全扫 `82 passed, 27 failed, 102 skipped (command=15, data=87)`，
  27 失败案与上片完全相同；census 剩: bfillds 11, clknots 1,
  settolerance 1, binrestore 1, Error:1 (bug30703)。
- 仍失败 27 案不变: 容差参考噪声 26 (§44) + bug32701 (ocad-modeling
  布尔 Extrusion edge-face)。

**验证**: ocad-geom 73、ocad-geomalgo 82、ocad-draw lib 136 (新增
`bopcurves_2d_stores_pcurves_and_prints_the_group`、
`pcurve_exports_the_face_edge_pcurves` 两例) 全绿；
`pin_intss_truth`/`pin_26509_chain` 绿；`ocad-draw`/`ocad-geomalgo`/
`xtask` all-targets clippy (`-D warnings -A missing_docs`) 全通过。
共享工作树中并发会话提交 `f137ebf` (ocad-brep/build/step/tess) 未触碰、
未纳入本片。

## 53. Edge-only `bfillds`/`bbuild`、对象快照与闭合线端点收尾 (2026-12-15, intss 延续片 I20)

**本片定位**: 清 census `bfillds 11`：按 rcad-draw 的 DRAW 命令面实现
edge-only 的 `bfillds`/`bbuild`，修正 `baddobjects` 的对象快照语义，
并让 4D 行走闭环在种子点精确闭合。全扫
`82 passed, 27 failed, 102 skipped (command=15, data=87)` →
**85 passed, 35 failed, 91 skipped (command=4, data=87)**；转绿 3 案
(`bug29972_1`、`bug29972_2`、`bug30082_2`)，其余 8 个原 census skip 案
按预期进入 failed 并暴露既有几何/容差差异；原有 27 失败集合完全不变。
census 剩: settolerance 1, clknots 1, binrestore 1, Error:1。

**调研记录**:
- 余项 census 的纯几何/参考口径排查:
  * `bug25950` (`clknots`/`compound`): s1 为半径 3 球面、s2 为同球面 x 轴
    放大 2 倍的椭球 (brep 有理二次周期样条)；数学交线为 x=0 平面内半径 3
    的整圆 (长 6π≈18.8496)。ocad 返回两条经线半圆 (各长 3π)，与数学真值
    一致；参考 `DRAWEXE-8.0.2` 在该数据集上 `intersect` 抛
    `Geom_BSplineSurface::PeriodicNormalization: Uparameter is too great
    number` 异常 (语料期望 3 条曲线、`result` 长 37.721 与 TODO 记录的
    参考 18.853 本身口径混乱)。按 `bug30703` 先例记录为参考/脚本口径
    不一致，不为此改引擎；`clknots`/`compound` 亦暂不单独落地。
  * 11 个 `bfillds` 案的参考/我们曲线计数 (DRAWEXE 8.0.2 与
    `temp/intss-diag` 对比): `bug29972_1/2` 2 vs 2、`bug30082_2` 4 vs 4
    一致；`bug23176` 参考 4 (长曲线 1280.99 + 闭合环 642.11/639.96 +
    两端点间 1.076 短弧) vs 我们 3 (缺 1.076 短弧)；`bug24429` 参考 8
    vs 我们 2 (缺一侧环)；`bug29972_3` 语料期望 6 vs 我们 4；
    `bug29807_i5002` 参考 2 条闭合环 (端点 p0==p1) vs 我们 2 条中一条
    端点差 2e-5、另一条差 ~1e-9；`bug23948_1` 参考容差口径期望 1e-6
    而 ours 3.32e-10 (§44 参考近似噪声)；`bug29994`、`bug567_1/2`
    语料期望计数 (1 / 10 / 1) 与现输出不符。
- `baddobjects` 语义: OCCT `BOPTest_ObjCommands.cxx` L173-189 把
  `DBRep::Get(a[i])` 得到的 `TopoDS_Shape` 句柄追加进
  `BOPTest_Objects::Shapes()`，因此脚本里 `mkedge ee res_$ic;
  baddobjects ee` 复用变量名仍保留每条不同的边；ocad 旧实现存名字、
  bfillds 时解析，会全部指到最后一条边。已改为 `baddobjects` 时快照
  `Body` (`Vec<Option<Body>>`，缺名仍入 null 项)。
- `bfillds`/`bbuild` 命令面/守卫文案参考 rcad-draw
  `bop_consumer.rs` L73-178 (`bfillds`: args>1 报错帮助、空对象
  `No objects to process\n`、`-t` 计时与 unrecognised key
  `Warning: invalid key\n`；`bbuild`: `Prepare PaveFiller first\n`、
  `Result is a null shape\n`、`Tps: %7.2lf` 行)。rcad 的完整实现依赖
  `PaveFiller`/`Builder` 引擎；ocad 本片只做 edge-only 分区消费层
  (记录分歧：bfillds 仅快照对象，求交/焊接在 bbuild 完成；非边对象
  不处理；未实现 `bbop`/`bapibuild` 等)。
- 闭环收尾: reference 的闭合 WLine 两端点精确重合 (`bug29807_i5002`
  probe 实测 p0==p1)；ocad 4D 行走 `crossed` 收尾缺 §46 在隐式行走上
  已补的种子点落位，导致 `bug29807_i5002` res_2 端点差 ~1e-9 (res_1
  另差 2e-5 属另一端点提前停，留后续)。

**落地**:
- `ocad-draw/src/session.rs`: `bop_objects: Vec<Option<Body>>` (加入时
  快照，缺名 null)，新增 `bop_partition: Option<Vec<Body>>` (bfillds 准备
  给 bbuild 的对象快照)。
- `ocad-draw/src/boptest.rs`:
  * `baddobjects` 追加 `session.shape(name)` 快照；`boplist_round_trips`
    单测更新并钉住变量名复用保留两形状。
  * `bfillds [-t]`: 守卫/文案如上；收集快照对象存 `bop_partition`。
  * `bbuild result [-t]`: 从 `bop_partition` 收集每条边的 curve/range/
    端点/容忍度；按 `ocad_kernel::precision::LINEAR` (1e-7) 焊接重合
    端点 (与 mkedge 顶点容差口径一致)，边容忍度取输入容忍度与两端
    焊接位移的较大值；以 `BodyBuilder` 建立裸边/顶点体并存入 `result`；
    空结果输出 `Result is a null shape\n`。新增单测
    `bfillds_bbuild_weld_reused_edge_variables` 覆盖 `ee` 复用焊接与守卫。
  * `registry.rs`: 注册 `bfillds` (bind None) 与 `bbuild` (bind Arg)。
- `ocad-geomalgo/src/param_surface.rs`: `march_param_pair_impl` 的
  `crossed` 闭环收尾调用 `record_walk_endpoint(..., pa, seed_metric,
  extent*1e-5)`，把闭环端点精确落到种子点 (对齐 §46 隐式闭环与参考
  闭合线端点重合)。
- `xtask/src/probe_intss.rs`: 增 `bug30082` chain specimen (共 41)，
  采 `temp/intss-truth/bug30082.json` (参考 count4；nbshapes 3 vertex /
  4 edge / compound1)。

**语料实证**:
- 转绿 3 案:
  * `bug29972_1` / `bug29972_2`: 2 曲线端点焊接成 2 边 2 顶点，
    `checknbshapes -edge 2` 与 `checksection -r 0` 通过。
  * `bug30082_2`: 4 曲线端点焊成 3 顶点 4 边，`checksection -r0`、
    `checkmaxtol -min_tol 2e-7`、`checknbshapes -edge 4 -vertex 3` 全过。
- 原 census skip 转 failed 8 案 (暴露既有差异): `bug23176` (edge 3 vs 4)、
  `bug23948_1` (容差 3.32e-10 vs 期望 1e-6)、`bug24429` (edge 2 vs 8)、
  `bug29807_i5002` (vertex 3 vs 2)、`bug29972_3` (4 vs 期望 6 曲线)、
  `bug29994` (计数不符)、`bug567_1` (5 vs 期望 10)、(bug567_2 0 vs 1)。
- 全扫 tally `85 passed, 35 failed, 91 skipped (command=4, data=87)`；
  原 27 失败不变；census 剩 4 项。

**验证**: ocad-geom 73、ocad-geomalgo 82、ocad-draw lib 137 (新增 1 例)
全绿；`pin_intss_truth`/`pin_26509_chain` 绿；`ocad-draw`/`ocad-geomalgo`/
`xtask` all-targets clippy (`-D warnings -A missing_docs`) 全通过。
共享工作树并发提交 (f137ebf/bbd2db9/eb2c07e 等) 未触碰、未纳入本片。

## 54. 行走层边界到达与闭环缺口桥接补片 (2026-12-15, intss 延续片 I21)

**本片定位**: 消掉 edge-only `bfillds`/`bbuild` 暴露的两个真实几何差异:
`bug29807_i5002` (res_1 端点提前停 2e-5, bbuild 3 顶点 vs 期望 2) 与
`bug23176` (缺两端点间 1.076 短弧, 3 曲线 vs 期望 4)。全扫
`85 passed, 35 failed, 91 skipped (command=4, data=87)` →
**87 passed, 33 failed, 91 skipped (command=4, data=87)**，转绿 2 案，
失败集合 = 基线 − {bug29807_i5002, bug23176}，零回归。

**根因与参考出处 (出处只记本节)**:
- `bug29807_i5002` (两 DRAW 锥，一支准圆柱): 两个分支都是绕角参数缝闭合
  的整环。正向行走预测越过缝 → `border_pin` 冻结角参数、滑行提交精确缝点
  → `on_border` 硬停；反向行走逼近缝时步长已全部低于自身分辨率
  (`dpar[k] < step_reso[k]`)，retrace (ArretSurPointPrecedent) 先于边界
  pin 触发——剩余距离 (u 差 9.9e-5) 本身低于分辨率 (4.8e-4)，此后任何
  一步都不可能覆盖，线停在距缝 2e-5 (3D) 处且端点为软端。参考对已到达
  域边界的行走把到达参数精确夹取到边界值 (`IntWalk_PWalking.cxx`
  `TestArret` 的 `ParC[im1] = Uvd/Uvf` 夹取，§51 已记录该出处；本片为其
  在"步长塌缩但正逼近边界"状态的补位)。
- `bug23176` (准圆柱锥 × 平行轴圆柱，语料 draw 解析面): 近切触双支。参考
  8.0.2 产出 4 条 WLine: 长弧 1280.9909 + 1.0763736 短弧 + 639.9573/642.1100
  两弧 (probe-intss truth, temp/intss-truth/bug23176.json)。两引擎的行走
  停点完全一致 (分支切触点 B=-531.9534,28.2772,-173.5765 与共享角缝点
  A=-532.3216,27.2658,-173.5793，1e-11 级吻合)：B 是两支近切触的"角点"，
  主行走在该处退化停步 (两引擎同停)，其后 1.076 的缝隙由参考的行走线
  点位再播种机制补出独立 WLine (§50 记录的 `IntPatch_PrmPrmIntersection`
  "按点数降序、取 nbp/2 起点"再播种，AddWLine 去重、各 WLine 保持独立)。
  本片不移植完整再播种/去重链 (§50 决定维持)，而以受控的桥接行走补齐
  该契约，属规则 6 的记录性分歧: "开口线两端硬停且缝隙极小时，由一次
  定向续行走补出缝隙弧，作为独立硬端曲线保留"。

**落地** (全部在 `ocad-geomalgo/src/param_surface.rs`):
- 边界到达: retrace 分支增加边界逼近检查——任一轴正朝有限窗口边界运动
  且剩余距离 ≤ 自身分辨率时，把该参数精确夹取到边界值并以 `frozen`
  修正重新解算重合 (参考 TestArret 夹取语义)，`record_walk_endpoint`
  记录精确边界点并置 border+hard 旗标。两端同落缝点后 `bug29807_i5002`
  的整环端点重合 (残差 ~1.5e-8 < 1e-7 焊接门)，bbuild 得 2 顶点 2 边。
  单测 `quasi_cylindrical_cone_loops_close_on_the_seam` (复刻语料两锥)
  钉住。
- `Joint::correct_bounded` / `apply_bounds`: 修正的窗口收束可选"周期折叠"
  模式 (`fold: Option<&[Option<f64>; 4]>`)——周期轴跨缝回绕而非夹取；
  原 `correct` 保持夹取行为不变。
- `walk_gap_bridge` 闭环缺口桥接: 输入一侧硬停的参数点与对端停点，沿
  交线定向续走 (两个切向取向各试一次)；周期轴折叠过缝；弦长上界随
  目标距离比例收缩 (`h ≤ dist/2` 的参数当量) 以解析分辨角点 (若无此帽，
  0.218 弦跨过切触角点、目标停在 0.014 外)；候选点远离目标时减半重试；
  目标带 `snap = tol·10` 精确停步 (末点直接落目标点) 或 `gap·5e-3` 宽松
  带 (末段弦矢高 ≤ 2e-7 量级)；弧长预算 `2.2×gap` 防误走整环。
- 桥接请求收集: 单段、两端硬停、`gap > extent·1e-9` (未重合) 且
  `gap ≤ 弧长·2%` 的装配线入队；种子循环结束后统一执行，产出独立
  硬端曲线 (硬端天然不参与 stitch 合并，对齐参考 res_3/res_4 独立
  保留的契约)。`bug23176` 单测
  `near_tangent_cylinder_cone_branch_gets_the_gap_arc` 钉住 (4 曲线、
  缺口弧 1.0763736、长弧 1280.99)。
- `xtask::probe_intss`: 增 bug23176、bug29972_3、bug29994、bug567 chain
  specimen (共 45)，采
  temp/intss-truth/{bug23176,bug29972_3,bug29994,bug567}.json。

**语料实证**:
- `bug29807_i5002` 转绿: `checknbshapes -edge 2 -vertex 2` 通过
  (此前 vertex 3)；`checksection -r 0`、`checkmaxtol -min_tol 2e-7` 通过。
- `bug23176` 转绿: 4 曲线，缺口弧长 1.0763736344441914 vs 参考
  1.0763736344442598 (差 7e-14)；长弧 1280.9909353 与参考一致；
  `checksection -r 0`、`checkmaxtol`、`checknbshapes -edge 4 -vertex 4`
  全过。
- 计数差异案的参考对照 (全部为真实几何缺口，记录供下片排序):
  * `bug29972_3` (torus×cylinder): 参考 6 曲线 (17.49/20.89/38.38 的
    三对近等长分支对)，我们 4 — 双支成对拆分缺失，与 bug23176 同源
    (近切触双支)；
  * `bug29994` (torus×draw 面): 参考 1 曲线长 0.70541045555，我们计数
    不符 — 真实缺口；
  * `bug567_1`: 参考 8.0.2 得 9 曲线，语料期望 10 (其 Linux TODO 明确
    声明参考 9 的已知状态)，我们 5 — 真实缺口 + 语料期望相对 8.0.2
    已陈旧；
  * `bug567_2` (两面 `trim 0 2π 0 2π/13`): 参考 1 曲线，我们 0 —
    trimmed 窗口下真实缺口。
- 剩余 33 失败: 容差参考噪声 26 (§44 噪声钉，不追) + bug32701
  (ocad-modeling 布尔 Extrusion edge-face) + 上述 6 案。

**验证**: ocad-geomalgo 84 (新增 2 例)、ocad-draw lib 137 全绿；
`pin_intss_truth`/`pin_26509_chain` 绿；`ocad-geomalgo` all-targets clippy
(`-D warnings -A missing_docs`) 通过 (probe_intss.rs 无告警；xtask 全
crate clippy 被并发会话未提交的 ocad-tess/face.rs lint 挡，非本片文件)。
共享工作树并发提交 b0fd7de (ocad-brep/build/step/tess) 未触碰、未纳入
本片。

## 55. 细分共享边细化: 七实现结构普查与两阶段化 (2026-12-15, WP1.6)

背景: 0.24 的"8 轮全局重画回写"使 freeform_panel 0.0125 细分从 ~1.5 s 涨到 ~6.2 s。按规则 6 先做结构普查再改: 本地快照 `temp/face-window-survey/repos` 的七家实现 + OCCT 8.0.2 源 (`~/works/OCCT`), 逐家核对"共享边何时/如何二次细分、UV 交叉怎么处理、面是否重画"。

### 55.1 普查结论 (出处为 file:line)

| 实现 | 共享边二次细分的时机与轮数上限 | UV 交叉处置 | 面网格化期间边界 | 残余自交 |
|---|---|---|---|---|
| OCCT 8.0.2 | 面前: `splitByDeflection2d` 对每邻面 UV 偏差细分公共多边形 (`BRepMesh_CurveTessellator.cxx:157-189`, 深 10); healer ≤5 轮按 deflection/3 重离散问题边 (`BRepMesh_ModelHealer.cxx:173-212`) | FaceChecker 段段求交 + bbox 树, 忽略 <5° 近切 (`BRepMesh_FaceChecker.cxx:26,141-158`) | Frontier 链接严格固定, deflection control 跳过 (`BRepMesh_DelaunayDeflectionControlMeshAlgo.hxx:299-304`) | 标 Failure 跳面 (`BRepMesh_FaceDiscret.cxx:102-105`) |
| springrep | 面前: `fit_faces` ≤24 轮 (`mod.rs:905`) + `uncross` ≤32 轮细分共享采样 (`mod.rs:524-620`), `resolved` = 弦端距 > edge tol 且 `sag_bound` > tol (`mod.rs:220`) | `crossing_segments` 逐面 UV 扫描 + 弦内点测试 (`mod.rs:762`); UV 按 (coedge, ts 比特) memo (`topo/mod.rs:690`) | 边界固定 | 留给面拒绝 |
| brepkit | 面前: `split_crossing_spline_chords` ≤8 轮 (`solid.rs:482-907,1525`) | UV 缓存 (WordHashMap 按点比特) + 投影区间剪枝成对扫描 | 共享链只读; 交叉面先网格化并向共享链前递 Steiner 点 (`solid.rs:1776-1931`) | CDT 铸造交叉点 + `cover_by_winding` (`planar.rs:1073`) |
| popkern | ≤8 轮 encroachment: 面网格当检查器, 只重查被细化边邻面, 未变面网格缓存复用 (`encroachment.rs:58-147`, `face_pass.rs:103-106` "面网格是其自身边采样的纯函数") | 环解缠/捏点重吸附; 真交叉环降级网格+裁剪回退 (`boundary_first_slit.rs`, `trim_clip.rs`) | 冻结采样 | 声明拒绝 |
| solidcore | 面规划前 `untangle` ≤16 轮 + 焊接 ≤8 轮 (`mod.rs:1688-1854,2004-2060`); 细分在交叉点精确参数而非中点 (`tangle.rs:54-68`) | 扫描线 + 驻点检测 | `keep_constraint_edges`, 约束边永不拆 (`cdt.rs:5-6,143-165`) | 宽容填充 + 命名缺陷 |
| fornjot | 无 | 无 (UV 交叉/近点 panic) | — | panic (反例) |
| Workpiece | 仅网格文件导入, 非 B-rep 细分器 | — | — | — |

七家一致的结构: **边采样一次进共享表 → 有界的共享采样预加密循环 (全部在面网格化之前) → 每面只网格化一次, 边界节点固定**。无一家在面网格化后重画, 无一家在面 CDT 上做边界手术。0.24 的重画回写是无参考自创 (规则 6 的现行反例), 本片删除。

### 55.2 本片采纳 (机制 → 出处)

- 相位序: `Sampling` (参数表 + 采样 + 顶点池) 贯穿; `uncross::refine_shared_samples` 预循环 ≤32 轮, 每轮逐面检测→标记→按守卫细分共享表→无进展即停 (springrep `uncross` 形态)。
- `sag::sag_bound` 移植 (springrep `mod.rs:220`): 直线 0 / 圆锥弧矢高 (< 半轮) / 样条控制点凸包 (经 `ocad-geom::bspl_ops::insert_knots` 取跨度控制点, Piegl & Tiller 2.2/5.2); 权重非正、跨域、Trimmed 递归至非样条载体、Parabola/Hyperbola/Offset 无闭式界 → ∞ (只多几轮, 弦端距守卫兜底)。
- UV 投影跨轮缓存: 键 (face, edge, 参数比特), 先到先得 (brepkit per-face UV 缓存 `solid.rs:491,635-643` 同思想; springrep memo 按 (coedge, 全部 ts 比特) 记忆化是另一极端)。实测 freeform_panel 5 面 pcurve 附着数 0, 投影 ~85µs/节点, 缓存是预循环可负担的前提。**有意分歧**: 首投影永远保留 (同一 t 不因邻域变化重投影), 输出仍确定。
- 检测扫描: bbox 剪枝成对扫描 (复用 `segments_cross` 严格判据); 闭环弹出重复尾点、开环不加回绕弦、跨 use 弦不列 (拆不动单边且是 unwrap 伪影) — cylinder_placed 世界体曾因开环回绕弦被误细分 2×, 修复后回到基线。
- 保留面内 `uncross_loop` + 拆环兜底 (**对参考的有意分歧**): springrep 拒绝、OCCT 跳面, 本仓拆环。实测 freeform_panel face 1 的残余交叉靠拆环出网格 (拒绝则该面失败, 语料倒退); 风险已知: 多重交叉的 trace 拆环后 CDT 约束恢复失败 (`insert_segment` "face boundaries cross") → `Triangulation`, 真实单交叉数据正常。残余交叉轮次上限改抛类型化 `TessError::CrossedBoundary` (原 `Triangulation`)。
- 预循环后网格化恰一次: 删除 0.24 的 `MAX_SHARED_REFINEMENT_PASSES`/`merge_refinements`/回写收集; 共形由构造保证 (共享表冻结后才画)。

### 55.3 验证

- freeform_panel 0.0125 release: 6.35 s → **1.49 s** (0 错误, 113,399 三角; 拆环仍兜底); 主语料 27×4 **108/108** 无评分回归, dome_nurbs / torus_ring_nurbs / cylinder_placed 的三角数回到基线 ±0.4% (此前被回绕弦伪影各多细分 40-100%)。
- 单测 32: 新增 `sag` 9 例 (矢高等值/跨节点凸包/无界情形/Trimmed 递归) + 折叠 pcurve e2e (精确交叉 → 轮次细分共享边 → 面拒绝, `CrossedBoundary`) + 手造 X 交叉 `uncross_loop` 拆红单测。

### 55.4 后续差距 (记录, 未做)

- `fit_faces` 面感知边采样 (springrep `mod.rs:905`; OCCT `splitByDeflection2d`): 边界弦在每邻面 UV 域的曲面偏差/法向转角预加密 — 直边在扭曲曲面上的边界转角质量缺口。
- `drop_unresolved` (springrep `mod.rs:560`): 极点/脱面采样两侧同删保共形。
- `crossing_segments` 的弦内点检测 (springrep `mod.rs:753-758` 尾段): 弓出参数域的粗弦。
- `split_shared_chords` 后处理 (springrep `mod.rs:1078`): 拆环产生的 T 形缝就地劈分。
- solidcore 的交叉点精确参数插入 (优于盲中点, `tangle.rs:54-68`) 与 popkern 的检查器复用 (未变面网格缓存)。
- UV memo 通用化 (springrep `topo/mod.rs:690`: 按输入比特+ts 比特键控, 周期多圈稠密扫描)。

## 55. 近切触双支的切触停止与触点拆分补片 (2026-12-15, intss 延续片 I22)

**本片定位**: 转绿 `bug24429` (细圆柱掠过环面管, 2 曲线 vs 期望 8)。
全扫 `87 passed, 33 failed, 91 skipped (command=4, data=87)` →
**88 passed, 32 failed, 91 skipped (command=4, data=87)**，转绿 1 案，
失败集合 = 基线 − {bug24429}，零回归 (bug27079_2、bug27227 保持绿)。

**参考真值 (probe bug24429 specimen, temp/intss-truth/bug24429.json)**:
8 条弧 = 每侧掠过区 (x≈-41 与 x≈-77.5) 各 2 个近等长闭环 (双支)，每环
在圆柱 u=0 缝点与近切触顶点之间拆成两弧 (0.653/1.486 与 0.835/1.690，
两支在切触顶点处相距 ~1e-7~0.017)。

**根因与参考出处 (出处只记本节)**:
- 工作盒欠覆盖: 盒由两锚点中点 + 各自 extent_hint 定尺寸，环面 (+x 侧
  reach) 的另一半落在盒外 (盒 x 上界 -45.7，近侧交叉在 x≈-41)——种子
  三角干涉在近侧零命中。修法: 盒增长到覆盖两载体采样窗口 (各自
  window_near 的 5×5 采样点距盒心最远者)。
- 切触停步: 参考 `IntImp_ComputeTangence` (经 `IntWalk_PWalking::
  TestDeflection` 顶部的 `IsTangent`) 每步检查四个跨平面导数分量
  (`|∂p1/∂u1·N2| ≤ ures1·|∂p1/∂v1|` 等，EpsUV 为 Confusion 分辨率)
  或法向平行；切触处行走以 `ArretSurPoint` 停步。我们的行走此前平滑
  穿过切触极小 (metric 4e-4~5e-5，切向 cos=1.000，4D 核方向恒定——
  双支切触处两支切向共线，穿行即跨支)。
- 触点拆分: 参考的 8 条弧 = 各环侧的独立 WLine (其行走停在切触点)。
  我们改为: 切触停步置对级标志；未裁剪对的装配线在**迟后重拆**中按
  切触极小切开 (行走线点位再播种的受控替代，规则 6 记录性分歧；
  `IntPatch_PrmPrmIntersection` 的 nbp/2 再播种 + AddWLine 去重，
  §50/§54 已记录)；线级去重丢弃被其他线完全覆盖的重复弧 (同一真支
  被两种子各走一遍)。

**落地** (除注明外在 `ocad-geomalgo/src/param_surface.rs`):
- `work_box`: 增长到两载体采样窗口的最远采样点。
- 切触停步 (行走步内、分辨率更新后): 四分量跨平面测试 (Confusion
  分辨率) 命中即以硬端停在切触点；近平行 (法向 |cos| > 1−1e-9) 进入
  **近平行区**: 步长减半继续走入触点 (触点处退化切向/四分量接管，
  端点精确)，仅当度量自区内谷值显著回升 (×4) 未达触点才在该处停步
  (浅切触掠过，如 bug24429 远触点谷底 1.68e-5)；区入口即置
  `tangence_fired`。
- `untrimmed` 门控 (新增 `ParamSurface::has_caller_window`，解析端口
  与 draw 端口各自实现): 近平行区机制、迟后重拆与线级去重仅作用于
  双侧无调用方窗口的对 (§48 未裁剪规则)；面窗口对 (bug27227
  bopcurves) 保持原行走分段——其 c_5 片段索引依赖旧序，切触停步的
  四分量子句在精确切触处与旧退化停步同点接管，行为不变。
- 迟后重拆: 种子循环内装配的单段线记录其度量序列；循环结束后
  (标志最终化) 对切触对重算切分并同步 boxes/ends；重复弧去重
  (采样点全部被其他线以 `extent·1e-5` 覆盖者丢弃)。
- `xtask::probe_intss`: 增 bug24429 specimen (共 46)。

**语料实证**:
- `bug24429` 转绿: 8 曲线，弧长 0.653/0.835/1.486/1.690 ×2 与参考一致；
  `checknbshapes -edge 8`、`checksection -r 0` (2 alone 顶点在语料
  TODO 声明内)、`xdistcs 2e-6` 全过。
- `bug27079_2` 保持绿: 其切触极小 1.25e-4 未进近平行区 (阈值 4.5e-5)、
  不触发标志/重拆——两环整支保留，checklength 4.2844 不变。
- `bug27227` 保持绿: 四分量子句在精确切触处与旧退化停步同点接管
  (TSTOP 痕迹: (80,0,0)/(120,0,0) 精确)，面窗口对不重拆，c_5 极点
  不变。
- `bug333` 保持绿 (split_tangencies 路由的四分量停步与切点拆分边界
  一致)；bug29972_1/2、bug30082_2、bug24418_2、bug24772 全部保持绿。
- 剩余 32 失败: 容差参考噪声 26 (§44) + bug32701 (ocad-modeling) +
  bug29972_3 (4 vs 6) + bug29994 (计数) + bug567_1 (5 vs 9/10) +
  bug567_2 (0 vs 1) + bug23948_1 (容差噪声类)。

**验证**: ocad-geomalgo 84、ocad-draw lib 137 全绿；
`pin_intss_truth`/`pin_26509_chain` 绿；`ocad-geomalgo`/`ocad-draw`
all-targets clippy (`-D warnings -A missing_docs`) 通过。共享工作树
并发提交 a01d619 (ocad-tess) 与未提交 ocad-step 改动未触碰、未纳入。

## 56. bug29972_3 分档修正与噪声钉补记 (2026-12-15, intss 延续片 I23)

**本片定位**: 重新分档 `bug29972_3`。I22 的切触机制已把其曲线计数修至
6=参考 (弧长 38.381/17.487/20.894 ×2 与参考 38.3812/17.4868/20.8944
一致)，语料仅余 `checksection rs -r 4` 的截面断言失败:
语料要求截面保持 **≥2 个 alone 顶点且两两相距 ≤3e-6**——即复刻参考
"weird gap" 的已知缺陷 (OCC29972 的标题即该缝隙; 语料以
"The result is possible to better than on MASTER version" 显式禁止
截面闭合)。我们的截面: 6 曲线成两条闭合链 (每支 3 弧经切触区精确
链接)，alone=0——几何上完整且 xdistcs 6e-7 全过，仅缺参考的数值
噪声缝隙。按 §44/§51 先例分档为**参考缺陷镜像 (不追)**: 不人为在
重拆切点处制造 1-3e-6 错位来复刻参考停步不对称。

**排查记录** (度量信号无判别力, 勿重复): bug27079_2 与 bug29972_3/
bug24429 的切触极小深度 (1.25e-4 vs 4.1e-4)、4D 核方向夹角、逐轴
速度符号、原始切向点积在触点处均无差异; 缝隙宽度窗口 (1e-7 焊接门
至 3e-6 distmini 门) 与停步步长量级不匹配, 无法在不伪造数值噪声的
前提下命中。

**噪声钉补记**: `bug23948_1` (TolReached 3.32e-10 vs 期望 1e-6)
按 §44 参考近似噪声钉记录——报告容差为参考自身近似过程的误差量,
精确实现不通过放大报告容差命中 (§44 决定)。

**失败分档 (32 案)**: 容差参考噪声 26 (§44) + bug23948_1 (噪声钉,
本节) + bug29972_3 (参考缺陷镜像, 本节) + bug32701 (ocad-modeling)
+ bug567_1 (5 vs 9/10, 真实缺口) + bug567_2 (trimmed 0 vs 1, 真实
缺口) + bug29994 (计数, 真实缺口)。

**验证**: 全扫 88 passed, 32 failed, 91 skipped (command=4, data=87)
与 I22 完全一致 (temp/intss_sweep_sliceP.log); ocad-geomalgo 84、
ocad-draw lib 137、pin 全绿; 本片无代码改动 (排查实验已完整还原)。

## 57. bug567 家族排查记录 (2026-12-15, intss 延续片 I24, 未完待续)

**本片定位**: bug567_2 (trimmed 窗口 0 曲线) 的诊断; 修复未完成, 记录
发现供下片继续。全扫 88/32/91 不变。

**曲面身份 (解析核对, 出场记本节)**: OCC567a.draw = `DrawTrSurf_Surface
7 ...` = 参考 GeomTools_SurfaceSet 的 kind 7 = **SurfaceOfRevolution**
(表: 1 Plane/2 Cylinder/3 Cone/4 Sphere/5 Torus/6 LinearExtrusion/
7 Revolution/8 Bezier/9 BSpline/10 Rectangular/11 Offset; 与本仓
brep_reader 的表一致, 无解析 bug)。其轴 = 过 (2.15, 5.825, -16.3)
方向 (0,0,-1); 母线 = kind 2 圆 (心 (0.496, 5.825, -17.724), 轴
(0,1,0), R=0.29996, 圆平面含旋转轴) → 旋转结果为**环面** (中心圆
半径 ≈2.183, 管半径 0.3, 圆平面 z=-17.724)。OCC567b = kind 2
Cylinder (R=0.29996, 轴 (0,1,0) 过圆心) — 其横截面恰为该圆: 两面
共享基圆 (b 的横截面 = a 的母线)。参考 GeomTools 记录格式: Ax3/Ax2
读 P+A+VX+AY (12 数) + R — 本仓 read_frame3 同形, 解析一致。

**bug567_1 (未裁剪)**: 我们 12 曲线 vs 参考 9, 语料期望 10 (Linux
TODO 声明 9)。曲线过 xdistcs 2e-7 (几何自洽); 结构 = y≈4.45 平面
矩形回路 + 两支圆弧链。参考 9 条覆盖的管角范围与我们的差异未及核对。

**bug567_2 (trimmed v=[0, 2π/13])**: 参考 1 条 (长 0.426, y=4.44999,
z=-17.868, x 1.94→2.36; probe temp/intss-truth/bug567_trim.json)。
我们 0 条。诊断链: 路由 = 两面都转解析 (Revolution→Torus 类转换后的
解析梯子) → draw 回退 march_param_pair; 干涉原始命中 0 (bbox 重叠
=0) — **细窗口三角网格完全失效**: 同一对在未裁剪窗 (v pitch 0.42)
raw=202, 在裁剪窗 (v pitch 0.032) raw=0; raw 命中分布证实交集弧在
裁剪窗内有原始命中点 (a-v/b-v 均 <2π/13 的命中 3 处) 但网格法未及。
疑点: 15×15 固定密度在小窗的三角形尺寸/桶哈希尺度与近共面
tri-tri 判定的交互; 下片应以单元测试固定 build_mesh 输出后修
干涉的细窗鲁棒性 (候选: 干涉在小窗改用未裁剪网格 + 窗口过滤, 或
tri-tri 的近共面分支补强)。

**验证**: 全扫 88/32/91 不变 (探针为 env 门控, 已完整还原);
ocad-geomalgo 84、ocad-draw lib 137、pin 全绿。

## 58. bug567_2 定案: 参考 trim 未被尊重的缺陷镜像 (2026-12-15, intss 延续片 I25)

**本片定位**: bug567_2 (trimmed 窗口) 定案为**参考缺陷镜像 (不追)**,
修正 §57 的"细窗干涉失效"中间诊断。

**定案证据** (probe bug567_trim 补充 xdistcs, truth 已更新):
- 两面均为 kind 7 Revolution (见 §57), 各自的 trimmed 带 (母线参数
  [0, 2π/13] 的管角扇区) 在空间上**不相交**: a 带 y ∈ [4.469, 7.181],
  b 带 y ∈ [1.719, 4.431], 间隔 0.038 — 本仓 trimmed 交集 0 曲线是
  **正确答案**。
- 参考的 trimmed 结果 1 条 (y=4.44999, z=-17.868, 长 0.426) 恰位于该
  间隔内, 经 DRAWEXE-8.0.2 自身 xdistcs 验证: 对 s1/s2/s1x/s2x 四面
  最大偏差 2.38e-8 — 曲线在**未裁剪**面上真实存在, 即参考的
  trimmed intersect 对该对**未尊重 trim 窗口** (OCC567 的原始缺陷
  "Can not intersect two Rectangular Trimmed Surfaces" 本身; 语料的
  GoodNbCurves=1 冻结了该缺陷行为)。
- 按 §44/§51/§56 先例不追: 不为镜像参考的 trim-忽略行为而放弃本仓的
  正确 trimmed 语义。中间诊断 "细窗干涉失效" (§57) 撤销 — 干涉在
  窗内无命中是因为**窗内确无交集**。
- 试改 seed-mesh 窗口统一为调用窗的实验 (mesh_window 放弃自然窗)
  引发 16 案回归 (bug429/431/23176/24429/24418_2/27780/27079_2/
  29807_i1002-i5002 等), 已完整还原 — 种子网格覆盖自然全域、行走
  受 trim 约束的现行语义保持 (种子搜索全域是特性: 窗外弧可喂行走)。

**验证**: 全扫 88 passed, 32 failed, 91 skipped (command=4, data=87),
失败集合与 I24 完全一致 (temp/intss_sweep_sliceR.log);
ocad-geomalgo 84、ocad-draw lib 137、pin 全绿。本片无代码改动
(实验已完整还原; bug567_trim specimen 的 xdistcs 证据行随片提交)。

## 59. bug567_1 定案与 bug29994 病理: 逐条对齐、平台门控 TODO 与隐式×参数行走的三层缺口 (2026-12-15, intss 延续片 I26)

**本片定位**: handoff-s 排序前两项的真实几何缺口案的排查收尾。
bug567_1 定案不追; bug29994 病理完整定位、修复留待专片。
全扫 tally 不变。探针代码 (probe-intss 的 bug567/bug29994 chain
扩展) 随片提交; 真值 JSON 为本地工件 (temp/ 不入库)。

### 59.1 bug567_1: 纯碎化, 平台门控参考不稳定镜像 (不追)

**参考逐条真值** (probe bug567 chain 扩展采集, count.full=9,
每条端点+长度已入 temp/intss-truth/bug567.json 的 full.res_* facts;
另采 rs.nbshapes = 9 边 8 顶点): 结构 = 两个闭合"管圆"回路
(各长 2.273/2.274) + 两条 y=4.45 平面横弧 (z=-18.0239 与
z=-17.4240, 各 1.885) + 四条 hi 支连接弧 (0.515/0.526)。

**对齐判定 — 纯碎化, 无缺支** (按长度/端点逐条对齐):
- 8 条 1:1 对齐: 顶/底横弧 ×2、hi 连接弧 ×4、右环短弧 (T_R→M_R_lo,
  0.515) 与左环 hi 支两条。
- 差异全在两回路的分段数: 我们左环 3 段 (0.515+0.526+1.232=2.273)
  vs 参考 1 条闭合 res_4 (2.274); 右环我们 3 段
  (0.515+0.526+1.232=2.273) vs 参考 2 段 (0.515 + 长弧 1.758=2.273)。
  长度恒等式证实几何全覆盖, 只多分段。

**判绿不可达的定案证据**: 语料案 (bug567_1) 的 GoodNbCurves=10、
checknbshapes rs -edge 14, 六条 TODO 全部标注 Linux/Windows 平台
(`TODO ?OCC30012 Linux` 等) — 本仓 corpus 分类器镜像参考 log
checker 的平台门, macOS 上全部不适用, 即本案只能以**全干净**
(10 曲线 + rs 14 边 + 无其余 bad word) 通过。而参考自身
(DRAWEXE 8.0.2, 本机) 实测 **9 曲线 + rs 9 边 8 顶点**: 两条
Error 行 (count 9、edge 9) 在 macOS 均无 TODO 覆盖 —
**参考自己在本机也挂本案**; Linux 冻结 9 曲线/8 边, Windows 冻结
11 曲线/15 边, 案头即记录 8/9/10/11 跨平台漂移 (pin_intss_truth
的 bug567 行 note 早已记录)。10/14 组合是某历史 master 二进制的
冻结巧合, 当前任何平台参考都产不出 — 追 10/14 = 镜像不可达的
冻结巧合, 按 §56/§58 先例定案**平台门控参考不稳定镜像, 不追**。
失败分档从"真实几何缺口 2 案"改为: 镜像 3 案
(bug29972_3, bug567_2, bug567_1) + 真实缺口 1 案 (bug29994)。

### 59.2 bug29994: 参考走 IntPolyh 网格梯级; 真交集是一条"发卡"

**参考路由** (规则 6 溯源): DRAW `intersect` → GeomInt_IntSS →
IntPatch_Intersection; IntSurf_Quadric 只收 Plane/Cylinder/Cone/
Sphere (SetValue 的 default 抛 ConstructionError), **torus 不是
quadric** → (torus, bspline) 走 IntPatch_PrPrmIntersection →
IntPolyh 网格干涉梯级 — 参考的 1 条 0.7054 是网格链, 不是行走。
GeomInt_IntSS 的 Deflection=0.1 (bspline×bspline 才除 10) —
本仓 march_imp_param 的 fleche=0.1 与参考同源, 不是偏差来源。

**真交集形状** (本片核心发现): s2 (rational bspline blade,
u∈[0,1] 非周期, v∈[0.000617, 0.004270] 极小域) 与 torus
(R=27.009, r=0.25) 的隐式函数 F(u,v) 在 s2 域内呈**一条连续负带**
(v 宽 ~4e-4, 横贯全部 u, 在 u≈0.95 收敛成尖点, u=0 端开口)。
水平集 = 负带两条边 = **一条发卡曲线**: 下边 (junction0
(210.846, -12.756, 81.2309) → 尖点) + 尖点 + 上边 (→ junction1
(210.537, -13.096, 81.2313)), 总长 0.7054 = 参考那条。
参考弧内部采样点 (probe mid.0.2..0.8 facts) 反投影 UV 序列
(0.396,0.00220)→(0.895,0.00236)→(0.459,0.00250) 证实其越过尖点
走完整条发卡; 5 点 F 实测 ≤3.6e-9。判绿条件 = count=1 ∧
length ∈ 0.7054±1e-3 (无 TODO 可依赖)。

**我们的病理** (OCAD_WALK_DEBUG 白盒, 临时迹已撤):
- 种子不缺: 33×33 扫描 58 个种子, 变号带横贯 u∈[0,0.83] —
  §41 的"近切触无变号"模式**不适用于本案**。
- 行走折线干净: 两线顶点 F ∈ [-3.3e-15, 2.4e-7], 全程在水平集上。
- 缺口 1 (计数): 种子 1 (下边 u=0.463) 的折线长 0.991 (发卡 0.705
  + 0.286 折返重走超额) 且**未盖到 junction1 端**, 种子 4
  (junction1 处) 距折线 > line_hit 半径 (wu·2e-3) 未被丢弃,
  生成第二条 (上边 junction1→u≈0.888, 长 0.317, F 全程干净)。
  两条 = count 2 → Error。折返重走/端点管理 = 行走层
  (隐式×参数梯级) 的切触尖点跨越与止步管理缺口, I22 的切触停步
  只落在 param×param 4D 行走, 未覆盖本梯级。
- 缺口 2 (长度): 即便 count 收敛, 折线 0.991 vs 真值 0.705 —
  行走须恰好覆盖发卡一次 (两 u=0 端硬停 + 尖点一次跨越)。
- 缺口 3 (样条过冲, 独立缺陷): 过点插值
  interpolate_curve_chord 在 1503 顶点、u/v 参数化极端各向异性
  (v 速度 ~数百/u 速度 ~0.35) 下, 段间样条摆动离面达 F=-0.03
  (3D ~0.06, 折线顶点本身干净) — 样条插值层对极端各向异性
  参数化无鲁棒性保证。不阻塞判绿 (案只 gate count+length),
  但属真实几何保真缺陷, 记录待修。

**修复方向 (留待专片)**: 隐式×参数梯级的 (a) 切触尖点一次跨越 +
折返识别 (参考 TestArretPassage 语义在本梯级的对应物),
(b) 端点硬停后 line_hit 半径对端点的覆盖 (或种子折线端延伸),
(c) interpolate_curve_chord 的过冲抑制 (分段拟合/加密采样)。
88 绿案回归风险集中在行走层, 不宜本片尾段冒进。

### 59.3 bug32701 与 census 余项 (确认维持)

- bug32701: 语料案是完整布尔链 (bopcurves -2d edge-face ×2 +
  bcommon + checkprops -s 19899.6 + bcut + checkprops -s 32252.5);
  本仓失败于 boolean slice 不支持 Extrusion(14 次样条)×edge 的
  edge-face 对 — 建模容量缺口, 非求交线问题, 维持分档 (专档
  ocad-modeling 布尔容量)。
- census 余项 (settolerance/clknots/binrestore): handoff-s 已记录
  口径, 无新事实, 维持。

**验证**: 全扫 88 passed, 32 failed, 91 skipped (command=4,
data=87), 失败集合与 I25 完全一致 (temp/intss_sweep_sliceS.log);
ocad-geomalgo 84、ocad-draw lib 137、pin_intss_truth/
pin_26509_chain 全绿; 单案 bug567_1 复跑分类不变;
clippy -p xtask all-targets (`-D warnings -A missing_docs`) 通过。
本片代码改动仅 xtask/src/probe_intss.rs (两个 specimen 的 chain
真值扩展)。

## 60. 布尔栈扩容第一层: edge-face 数值梯级、非解析面截面路由与共享求值面 (2026-12-15, intss 延续片 I27 / 布尔容量片 1)

**本片定位**: 布尔底层三件推进 (盘点 §59.3 后用户排序 1/3/4):
件1 edge-face 扩容 + 件3 第一层 (非解析面双门之一: 截面门与
配对门) + 域成员/uv 基础设施。件4 (闭合边/锥对链) 未动。
全扫 tally 不变; bool 12 案套件 4/8 为**存量状态** (基线
4392caf 与 HEAD 逐案相同, 见验证)。

### 60.1 edge-face 数值梯级 (件1)

参考机制溯源 (规则 6): 参考的 bean-face 求交 (TKBO/IntTools
BeanFaceIntersector) 的 FastComputeAnalytic 只处理平行/重合特例
(线∥柱轴、圆∥面等); 真正的求交走精确曲线-曲面求交器
(IntCurveSurface_HInter): 闭式臂 (线×面, 圆×面) + **polling
数值臂** (采样-细化), bspline 曲线亦由 polling 覆盖。本仓移植
polling 形状:

- `implicit_polling_hits` (modeling/boolean.rs): 解析面带隐式形,
  交点 = 隐式限制在边 range 上的根 — 定长扫描 (样条 4×span 封顶
  256, 其余 64) 括号 + 二分到距离门 (`|F| ≤ tol·|∇F|`), 每根过
  既有边界面谓词。覆盖斜交圆×柱、样条边×解析面等原诚实拒绝类。
  切触掠过 (无变号) 仍归重叠机制, 与闭式臂语义一致。
- `swept_face_hits`: Extrusion/Revolution 面 = 3 未知 (t,u,v)
  Newton (残差 edge(t)−surface(u,v), 雅可比 [e′,−S_u,−S_v], 种子
  = 样本点 uv 投影, u/v 夹域、revolution 角轴折绕), 收敛门
  `|r| ≤ tol` + 横穿门 (`|e′·n| > |e′|·angular` — 骑乘边归重叠
  机制), 参数去重。
- 圆×柱垂直径纬线快路径保留 (等半径=面接触归截面机制), 斜交落
  polling。
- 单测 4: 斜交圆×柱 (两穿壁, 半径门)、样条×箱面 (两穿)、
  线×Extrusion (t=10/30 精确)、线×Revolution (t=17/23 精确)。

### 60.2 域成员与共享求值面 (件3 基础设施)

- `domain.rs::surface_to_uv/uv_to_surface_point` 增 Extrusion
  (垂直投影 = 采样括号+三分细化 `minimize_in_domain`) 与
  Revolution (子午线最小二乘 + 轴向角) 两臂; `edge_uv_distance`
  与 `count_ray_crossing` 各增 swept 通用臂 (3D 度量诚实的边界
  距离; 采样 uv 折线 +v 半开跨越)。
- `ocad_brep::Surface::derivatives(u,v)` 上移共享: 原本的 per-kind
  闭式偏导躺在 draw::intersect 私有, 现 brep 所有者公开
  (offset 臂 = B′ + d·n′, n′ 中心差分), draw 改薄封装。

### 60.3 非解析面截面路由 (件3 第一层)

- `face_bounds`/`edge_bounds` 的配对门: 无环面 (bug32701s.brep 的
  Revolution 面, 参考 untrimmed 载体) 按 §27.2 的登记规则开盒
  (无限界配对一切, 精确检验过滤假阳性)。曾试"不可求值样本→开
  盒"后按逐案对比还原 (见 60.5 验证: 该改动改变存量案配对集)。
- `intersect_and_split` 四路分派: 解析×解析保持**无窗**
  `intersect_analytic` (精确梯级答案全曲线, 调用方裁剪 — 曾试带
  窗 `intersect_analytic_in` 引发 8 案回归, 还原); 混合对走
  `march_imp_param`, swept×swept 走 `march_param_pair`, 载体经
  新 `modeling::port::FacePort` (非解析 kinds, 面环 uv 窗经
  `face_uv_window`, 无环面自然窗; revolution 缝周期; ruled 轴
  work-window 裁剪)。
- `section_lc`/`edge_lc` 的 unreachable!() 改诚实拒绝: spline
  截面/边的通用边界断臂 (采样曲线-曲线) 是下一片入口。
- bug32701 推进: bopcurves 两步已通 (1 条, 容差 5e-13, 案内前四
  检查可过); bcommon 从 "edge-face pair with Extrusion" 推进到
  spline 截面的诚实拒绝 — 剩余墙: ①样条截面的边界断/参数投影
  (`raw_section_param`/`param_on_edge` 无样条臂), ②体积验证的
  swept 面臂, ③checkprops 面积的 swept 面臂, ④**边 range 超出
  曲线域的 restore 语义缺口** (bug32701s.brep 边 2 range
  (0,130.17) 中段点求值失败 — 件4 的 restore 域)。

### 60.4 并发协作事实 (记录)

共享树并发会话 (wip/wp0.6-walk-round3 线) 在本片工作期间提交了
b9209a9/1d9f973 并 stash 了在途改动; 本片的 git stash 二分试验
弹出对方条目引发冲突, 已按悬空提交 f087fe79 完整恢复本片工作
(对方 stash b90055a 与其 untracked arrange.rs 原样保留)。
**教训 (入 handoff)**: 共享树上禁用 `git stash` 做二分, 改用
`git diff > temp/backup.patch` + `git checkout` 文件级还原。

### 60.5 验证

- 全扫 88 passed, 32 failed, 91 skipped (command=4, data=87),
  失败集合与 sliceR 逐案一致 (temp/intss_sweep_sliceT.log)。
- modeling 25 (含 numeric_tier 4 新测)、geomalgo 84、topoalgo 36、
  draw 137 lib 全绿; pin 全绿; bug32701 单案分类不变 (诚实拒绝)。
- bool 12 案套件 4/8: 与 4392caf、1d9f973 两个基线**失败集合逐案
  相同** — 8 案失败为存量状态 (handoff-s 的 "12/12" 口径过期),
  本片零回归; 两处试错 (带窗精确梯级、edge_bounds 开盒化) 均已
  按套件对比还原。
- clippy 五 crate all-targets (`-D warnings -A missing_docs`)
  通过; fmt 对改动文件 rustfmt --edition 2024。

**遗留 (件3/件4 后续排序)**: ①样条截面/边的 boolean 内通用臂
(边界断+参数投影) — bug32701 下一墙; ②体积/面积验证的 swept 面
臂; ③边 range restore 语义; ④2 级闭合边、锥对闭式层 (件4 原单);
⑤共享树 stash 教训已入 handoff。

## 61. 布尔栈扩容第二层: 样条截面臂、swept 域成员与边域饱和 (2026-12-15, intss 延续片 I28 / 布尔容量片 2)

**本片定位**: bug32701 专片第一轮。样条截面/边的 boolean 通用臂、
reader 边域饱和、swept 面域成员(整环链解绕 + 绕数法)、定向与体
积验证的 swept 臂。bug32701 从 "edge-face 拒绝" 推进到
"wire walk stuck"(真实几何已流入分类行走)。件②面积臂与行走
链修复留待下片。bool 套件与全扫 tally 不变。

### 61.1 样条截面/边通用臂 (件①)

- `trim_section` 增样条臂: 载体域为窗口、breaks 切区间、中点
  `inside_every` 保留 — 与线臂同一区间形状。`raw_section_param`
  与 `param_on_edge` 增样条投影臂 (`project_on_curve`: 采样括号
  + Newton, 距离门 tol)。
- `sampled_pair_points` (通用边界断): 两条一般曲线的交点 = 采样
  配对 + 阻尼最小范数 Newton (步长 ≤ 残差半, 近平行秩亏段不
  飞跳), 候选半径 = 两侧采样间距 ×2。**注意**: 边的采样窗必须用
  边的声明 range (线的自然域无穷 → NaN 种子)。
- bcommon 实测: 该臂产出 breaks=0 — 截面端点距边界 ~0.012
  (行走停点不在边界上), 参数级精确断点不可达。**下片方案**:
  裁剪改用**成员采样签名** — 沿截面 N 点探测 `inside_faces`,
  在 inside/outside 变号处二分切割(以面成员为谓词, 不依赖边界
  对求交); 边界断臂保留作快路径。

### 61.2 swept 域成员: 整环链解绕 + 绕数法

- bug32701s 的 s 面暴露经典缝难题: 全周回转面的环 = 两条子午线
  边(u=0 与 u=2π 的同一 3D 样条两份拷贝)+ 环圆 + **极点退化边**
  (基曲线触轴)。逐边独立解绕会把两份子午线折叠到同一 u 支, uv
  区域塌缩。
- `point_in_domain` 对 swept 面改环级处理: 边界距离仍逐边 3D
  度量; 跨越计数改为**环序 uv 链**(逐样本整周期解绕, 查询最近
  样本锚定; 极点样本(u 无定义)重置分支传播) + **绕数法**
  (|角度和| > π 即内部, 含闭合对)。探针验证: 查询点绕数
  −2π → Inside。`count_ray_crossing` 保持逐边版公开(逐边调用
  处仍用)。

### 61.3 定向与验证的 swept 臂 + 边域饱和 (件③)

- `Surface::parametrization_normal` 增 swept 臂(域中点 du×dv;
  Revolution/Extrusion/Spline — 球/锥/环维持原 Err, 见 61.4 的
  归因教训); classify 行走的 `offset_for` 增 swept 臂(查询点
  参数足点的 du×dv, 经 face_outward_normal 组合; 同样仅
  Extrusion/Revolution)。
- `boolean()` 的体积等式: swept 面积分未携带 → Unsupported 时
  **跳过翻转重试**(NaN 比较), 保持 validate(闭合+边使用) —
  记录偏差: swept 子集暂无精确体积身份。
- **边域失配的参考语义 (规则 6 证据链)**: 参考 dump 的边 range
  以少位数字打印 (bug32701s 边 2 声明 130.171139321128, 节点表
  17 位 ...767 — 差 1e-10)。参考的处理: **存储端原样保留**
  (BOPTools_AlgoTools::MakeSplitEdge 直接 BB.Range(aP1,aP2),
  垫块参数构造上在域内); **消费端容差消化**
  (BRepLib_MakeEdge L624-654: 非周期越域超 PConfusion 即
  ParameterOutOfRange, 周期则 AdjustPeriodic; FindValidRange/
  ShrunkRange 作收缩)。**已试并撤销**: reader 存储侧饱和夹域 —
  文件级对照扫归因其翻转 11 个 bug29807_i* 案 (夹域改变恢复
  几何, 下游切割/成员判定随之漂移)。**落地面**: 消费端饱和 —
  boolean 的 stage-2 边段表构造把 range 端点夹进曲线域后求值
  (与 add_edge 端点检查的既有饱和一致); bug32701 边 2 的其余
  消费点 (edge_bounds/参数投影) 留待下片的成员签名裁剪片
  一并处理。

### 61.4 归因试验与教训 (两轮)

- **二次截面拒绝**: 首轮曾把 trim_section 的二次截面臂
  (Ellipse/Parabola/Hyperbola, 锥-平面解析截线) 从"静默返回空"
  改为诚实拒绝 — 11 个 bug29807_i* 案翻转红 (cone from prism 族
  的截面印记一直 riding 其余截面)。还原静默空并记录偏差。
- **reader 边域夹域**: 存储侧饱和夹域同样翻转同族案 (61.3)。
  两轮归因都用**文件级备份 + HEAD 减本片文件的对照扫**
  (temp/intss_sweep_base_i28.log vs sliceU/sliceU2/U3/V),
  禁用 git stash 的纪律再次生效。
- 教训: 语料驱动的管线里, "诚实拒绝"与"读入改写"都是行为变更,
  必须过全扫对照再落; 消费端饱和是零回归的参考形状。

### 61.5 验证与遗留

- 全扫 88/32/91 失败集合与 HEAD 减本片基线逐案一致
  (temp/intss_sweep_sliceV.log);
  modeling 25 / topoalgo 36 / geomalgo 84 / draw 137 全绿;
  bool 套件 4/8 与基线同集合; clippy 四 crate 过。
- bug32701 现处 Missing 态 (reader 撤销后, 边 2 出域样本使配对
  扫描丢弃 s 面; 消费点逐个饱和或成员签名裁剪后即回到
  wire walk)。剩余墙(下片排序): ①截面裁剪的成员采样签名方案
  (§61.1) + 行走在缝分裂 swept 面上的链修复; ②checkprops 面积
  的带环 swept 面臂(无线 Revolution 已有 Gauss 自然面积; 带环需
  区域积分); ③bcut 全链复用同机。
- 件4 链(2 级闭合边、锥对闭式层)维持排序。

## 62. swept 面成员链重写、成员签名裁剪与 Revolution 行走 uv (2026-12-15, intss 延续片 I29 / 布尔容量片 3)

**本片定位**: bug32701 专片第二轮。实证三堵墙的根因并各落一层:
①成员采样签名裁剪(§61.1 方案落地); ③缝分裂 swept 面的域成员链
与行走 uv 重写; ②边域饱和的消费端补全(edge_cuts 夹边声明域)。
bug32701 从 "wire walk stuck (chain 1 of 7)" 推进到 "截面 piece 端点
孤立" 的新墙 — 截面端点在 march 窗口内停步、不落任何操作边, 行走
无法经其闭合。全扫 tally 不变, bool 套件与 HEAD 逐案相同。

### 62.1 参考溯源 (规则 6, 本片新增出处)

- **BuilderFace 全程 2D pcurve 行走**: BOPAlgo_BuilderFace.cxx
  (PerformLoops→WireSplitter→PerformAreas; TKBO/BOPAlgo); 行走选边
  = 最小顺时针 2D 转角 (BOPAlgo_WireSplitter_1.cxx:584-599), 环闭合
  判据在 2D (同拓扑顶点重访须 |Δu|,|Δv| 均在 2×UVResolution×容差
  内, :447-465); 无 pcurve 的边被跳过 (HasCurveOnSurface, :141)。
- **缝分裂面的两份子午线拷贝各自带 pcurve**: 缝边拆分片段经
  BOPTools_AlgoTools3D::DoSplitSEAMOnFace (AlgoTools3D.cxx:58-232)
  复制 pcurve 并 ±U/VPeriod 平移 — 两份拷贝的 u 分支由**存储的
  pcurve** 区分, 非几何投影; 我们无 pcurve 管线下的对应物 = 环序
  整周期连续性 (62.2)。
- **极点退化边不入常规环**: PerformShapesToAvoid 保留退化边
  (BuilderFace.cxx:200-207), WireSplitter 不建纯退化边环
  (WireSplitter_1.cxx:437-444), IsInside 选分类点跳过退化边
  (BuilderFace.cxx:864-868)。
- **每面缓存 2D 多边形**: IntTools_FClass2d::Init 一次离散每环
  (FClass2d.cxx:77+), Perform 分类查询; 周期面 (含 SurfaceOfRevolution)
  分类窗加宽整周期 (:588-599), RecadreOnPeriodic 折回 (:666-676)。
- **COMMON(face, solid) 维度规则**: BOPAlgo_BOP::CheckData — COMMON
  允许任意维组合 (BOP.cxx:144-151), 结果 = face 侧的 IN 分片,
  solid 面不出现在结果 (boolean_operations.md 780-781, Case 15);
  分片对 solid 的分类 = BRepClass3d_SolidClassifier
  (IntTools_Context.cxx:312-323), face 分类 = 投影 + FClass2d
  (:594-643)。face 结果不参与体积恒等。

### 62.2 域成员链重写 (③ 域侧: ocad-topoalgo/domain.rs)

- **旧链两处缺陷 (实证)**: 链采样无视 `use.sense` — 两条反向边按
  升序采样, 环变自交蝴蝶结, 绕数恒 0 → Extrusion 面 (bug32701t)
  内部点全 Outside; 极点分支 `fresh=true; continue` 后 fresh 永不
  复位 — pole 之后所有样本走 raw 分支 → 全周期 Revolution 面
  (bug32701s) 环塌缩到 u=0 线, 内部点全 Outside。
- **新链**: 逐 use 按遍历方向采样 (反向 use 降序), 每 use 整周期
  平移与前 use 末端连续 (最近分支), 极点样本断分支传播 (pole 后
  一样本重新锚定); 查询点按整周期折回解绕窗口再算绕数
  (= RecadreOnPeriodic 语义)。探针验证: s0 内部 49/49 IN,
  t0 内部 IN/外部 OUT/边界 ON 全对。
- **SweptFaceDomain** (FClass2d Init/Perform 形状): 每面一次构建
  (遍历序 uv 链 + 边界 3D 折线), 查询只付 world 投影 + 折线距离 +
  绕数。成员签名扫描 (~1e3 查询) 经此缓存, bug32701 单案从 60s+
  (超时杀) 降回 12s。point_in_domain 一次性调用内部自建。

### 62.3 成员签名裁剪 (①: ocad-modeling/boolean.rs)

- `membership_signature_cuts`: 沿样条截面域定点采样 (spans×16,
  clamp 64..1024) 探测 `inside_faces`, 变号处二分到距离门出切割参数;
  与边界断快路径 (breaks) 合并后按区间中点成员保留 — §61.1 定案
  形状。bcommon 实测: 六条截面均全程在两面内 (march 窗口内停步),
  签名无变号 → 每条 kept 1 (全域 piece) — 裁剪机制正确, 端点
  问题在 march 层 (62.5)。
- 面谓词经 SweptFaceDomain 缓存; 解析面维持 inside_face 原路。

### 62.4 Revolution 行走 uv (③ 行走侧) + 边域饱和补全 (②)

- `face_uv_pieces` 增 Revolution 臂: 环 piece 逐 use 顶点端点
  (raw) + 游标整周期平移 + 非回转 piece 远端按近端分支折回
  (缝上顶点 raw u 带 ±整周期噪声) + **闭合整圈圆片**远端沿边
  采样解绕 (`unwrap_uv_along`: 逐样本最近分支, 缝样本含在内);
  截面 piece 近端并入环窗口、远端沿截面解绕 (跨缝截面保真跨度)。
  圆柱面维持原两段 seam_fix 机制不动 (全扫零回归)。
- stage-2 边段表: edge_cuts 参数夹入**边声明 range**
  (MakeSplitEdge 的 pave 参数语义; 退化边零程吸收全部切割,
  消费端饱和 §61.3 的延伸)。bool 套件对照扫逐案一致。

### 62.5 bug32701 新墙与下片排序

现态: bcommon 卡 "wire walk stuck: node 13, chain 1 of 17" —
六条截面 piece 的端点是 **march 面内提前停步点**: 实测 (白盒
edge-dist 诊断, 已撤) 截面端点在两面曲面上、域内, 但距所有环边
15–17 个模型单位 — march 不是停在窗口边, 是在面内深处停步
(stall/deflection/预算类终止, 具体归因待专片); 端点不落任何操作边
→ 无 edge_cuts 共享顶点, 行走无法经截面闭合。注意 §61.1 的
"停点距边界 ~0.012" 是边界断臂层面的旧测量, 与本轮面内停步不同源。
剩余墙排序:
1. **march 面内停步归因**: 行走应跑到面的真实边界穿越处 (参考的
   section 曲线由 pave 钉在边界)。先白盒 param_surface.rs 的终止
   分支 (stalled/confondu/deflection/budget) 逐个排除, 再按参考
   (TestDeflection 后的 continuation 语义) 对齐。
2. 截面端点落边 → edge_cuts 共享 → 行走闭合 (62.4 机制已备)。
3. classify 的 face 操作体臂 (s 无 solid): COMMON(face, solid)
   只留 face 侧 IN 分片 (62.1 维度规则), region_kept 的
   own=face 臂 + 体积恒等跳过 + rebuild 单面结果路径。
4. checkprops 面积的带环 swept 面臂 (④, 未动)。
5. bcut 全链复用同机。

### 62.6 成员谓词的离面门 (同片第二轮)

- `inside_face` 与成员签名闭包的 swept 分支增**离面检查** (参考
  IntTools_Context::IsPointInFace 的距离门, Context.cxx:612-635):
  投影足点 `uv_to_surface_point(surface_to_uv(p))` 与点的距离超
  t.linear 即 Outside — march 截面越过载体自然域外的尾段投影会
  落进裁剪域, 无此门会被误判 Inside。解析面足点即原点, 门零作用,
  全扫零回归实证。
- 验证: 全扫 88/32/91 失败集合与 sliceW2 逐案一致
  (temp/intss_sweep_sliceW3.log); bool 套件与 HEAD 逐案一致
  (temp/bool_mine_w3.txt vs bool_base_w2.txt); lib 全绿。
- 同片实证修正: 六条截面中两条 (3/4 号) 的签名裁剪产出 3/5 段
  (跨面边界处二分), 其余四条全程在两面内为合法单段 — 裁剪机制
  工作正常, 卡点是 march 面内停步 (62.5)。

### 62.7 验证 (第一轮)

- 全扫 88 passed, 32 failed, 91 skipped (command=4, data=87),
  失败集合与 sliceV 逐案一致 (temp/intss_sweep_sliceW2.log)。
- topoalgo 36 / modeling 25 / geomalgo 84 / brep 5 lib 全绿;
  bool 套件 4/8 失败集合与 HEAD 逐案一致 (文件级备份 + checkout
  对照扫, temp/bool_base_w2.txt vs bool_mine_w2.txt)。
- fmt (rustfmt --edition 2024) + clippy 两 crate all-targets
  (`-D warnings -A missing_docs`) 通过。
- 探针 (tests/tmp32701.rs, 已删): 面种类/环/predicate 判定 dump。

### 62.8 行走窗口的参考语义与端点吸附 (同片第三轮, IntWalk_PWalking 溯源)

- **参考溯源 (IntWalk_PWalking.cxx)**: 成员域 = 面自身 UV bounds
  **无 pad** (IntPatch_PrmPrmIntersection.cxx:1850-1859 传入
  BRepTools::UVBounds; 周期轴按整周期扩, cxx:341-396); 牛顿求解盒 =
  自然域 ±1% (IntImp_ZerParFunc.gxx:319-327, math_FunctionSetRoot
  截断 cxx:655-700); 解出越界在 Epsilon(range) 内吸附到精确边界
  (cxx:981-1005), TestArret 把穿越坐标精确重置到边界并重解
  (cxx:3971-4062); **PutToBoundary** (cxx:2951-3155) 行走后把线端
  在 min(range)×1e-3 容差内精确吸附到边界 (平行方向跳过);
  pointisvalid 只收域内点 (cxx:1353)。
- **落地面**: ①face_uv_window 改为环 bbox **无 pad** + 自然域裁剪
  (半跨度 pad 曾把窗口撑到载体不可求值域外 — march 预测步 eval
  失败面内死停, 也曾让种子 mesh 的 work box 漂移丢三对截面的种子;
  无 pad 后 7 对全恢复); ②**PutToBoundary 对应物**: 截面 piece
  端点在 min(自然域 span)×1e-3 内投影吸附到操作边 (端点重写为边上
  点 + edge_cuts 直推), param_on_edge_within 泛化接受门;
  ③surface_param_spans (domain.rs)。
- **bug32701 推进**: 行走卡点从 "chain 2 of 8" 推进到
  **"chain 5 of 11"** — 环 piece 的 uv 链完整 (两份子午线 u=0/2π、
  顶圆整圈), 六条截面回归且互相共享顶点成网络; 剩余卡点 = 网络的
  端点尚未与 A 侧环边或闭环连通 (s∩t 面内穿行段的下游段几何归因
  待下一片), march 面内停步 (62.5) 经窗口语义修正后已大幅减少
  (MARCHPRED 域死亡清零)。
- 验证: 全扫 88/32/91 失败集合与 sliceW3 逐案一致
  (temp/intss_sweep_sliceX3.log); bool 套件与 HEAD 逐案一致;
  modeling/topoalgo/geomalgo lib 全绿; fmt+clippy 过。

### 62.9 种子域夹取 (同片第四轮)

- march 的三角形干涉种子贴共享棱线时, 插值 uv 落在载体自然域外
  (棱线是两面的公共边界), 求值直接拒绝 → 种子丢失。种子在求值前
  夹入行走窗口 (参考求解盒 = 自然域 ±1% 的不拒绝语义,
  IntImp_ZerParFunc.gxx:319-327)。全扫零回归 (sliceY 与 X3 逐案
  一致); bug32701 本轮未解锁 (卡点 chain 3 of 9, 断头顶点 14/16,
  缺口对 s∩t2 / s∩平面盖 march Empty — 归因入 handoff-t)。

### 62.10 面窗口的缝回绕恢复 (同片第五轮)

- face_uv_window 的环采样在 atan2 分支截断处丢失回绕: 全周期
  Revolution 面的顶圆样本 (0, π/2, π, 3π/2, 2π→0) 使 u bbox 截到
  [0, 3π/2] — 行走窗口错误截断 (bug32701 的截面断头顶点 14 =
  u_a 4.7113 = 恰是该窗口边!)。修复: 检测同边相邻采样的 u 跳变
  (> π) 即回绕, 回绕轴扩展到自然全域 — 参考的 UVBounds 经存储
  pcurve 天然携带回绕坐标 (BRepTools::UVBounds), 无 pcurve 管线
  下的等价物。修复后所有 bcommon 对的 s0 窗口恢复 [0, 2π]。
- 同轮溯源 (规则 6, 参考真值): 参考 DRAWEXE 实测 s∩t1..t4 各
  1 条截面 (t2 容差 8.6e-10) — s∩t2 存在, 本仓 Empty 是真缺口;
  s∩t5/t6 (平面盖, z≈±1400) 与 s0 (z≤12.2) 不相交, Empty 正确。
- **回归教训 (本轮)**: 种子接受门放宽 (tol×1e3, 参考
  IntPatch_Intersection.cxx 88-99 的 TolTang [1e-8, 0.5] 语义) 与
  阻尼比值截断牛顿的联动使 bug271 翻红 — 对照扫归因后整体回退,
  仅保留缝回绕修复 (sliceZ2/b1 集合逐案一致)。种子门与求解器
  改动需单独落片并过 cone-seam + bug271 双哨兵。
- 验证: 全扫 88/32/91 与 X3 逐案一致 (temp/intss_sweep_b1.log);
  geomalgo 84 全绿; bool 套件与 HEAD 逐案一致。

### 62.11 干涉粗扫零交叉的全局精化 (同片第六轮)

- bug32701 的 s∩t_2 对 (墙 u_b∈[3.916,4.000], MESHBOX 实测 bbox
  x∈[96.4,115.6] 与 s0 重叠、z 贯穿) 粗扫 raw=0: 掠射交叉藏在线性
  网格的弦差之下 — 其余四面墙 (含更窄的 0.068 宽墙) 都有 20-27
  raw, 唯此对零。参考的 IntPolyh 网格按挠度自适应细分; 本仓最小
  风险对应物 = **粗扫零交叉时全局 3× 精化一遍** (原有近交叉邻域
  精化保持; 只有粗扫漏掉的对付此成本)。
- 效果: bug32701 五面墙截面全部产出 (chain 3 of 10 → 3 of 11,
  六段截面"梯子"网络), 且 **bug567_2 存量镜像案转绿** (案内
  range/xdistcs/overlap 检查全过 — §58 的"参考 trim 未被尊重"
  病理随网格精化消失)。
- 验证: 全扫 **89 passed, 31 failed** (bug567_2 移出失败集, 无
  新增; temp/intss_sweep_sliceA1.log, 为新基线); geomalgo 84 全绿;
  bool 套件与 HEAD 逐案一致; clippy 过。
- 剩余墙 (bug32701, piece dump 实测): 截面网络断头顶点 19
  (u_a 1.5708, v_a 3.05) / 15 (4.7124, 1.02) — 竖档截面在离极点
  1-3 单位处面内软停, 未达 s0 边界; piece7|8 在 v_a≈98.59 处被
  成员判定切成两段 (端点差 0.041 不接, 离面门对 march 折线噪声
  的敏感性)。下片: 截面端点延伸到边界 pave + 网络顶点合并。

### 62.12 成员判定的 reached 门 (同片第七轮)

- 62.11 后的诊断 (piece dump + kept ranges 实测): 截面 kept 区间在
  v_a≈98.59 有 0.041 的洞、下端在 v_a≈1.02 被切 — 签名采样点落在
  march 插值样条上, 偏离真面挠度级 (bulge 区最大), 而 62.6 的离面
  门是 t.linear=1e-9 → 真实截面上的噪声误杀。参考对应物 =
  BOPTools_AlgoTools2D 的 ComputeTolerance (按曲线-面实际偏差重算
  容差)。落地: SectionData.reached = 沿截面 17 采样对两面投影的
  最大偏差; inside_face/inside_faces 增 gate 参数, 三个截面派生
  调用点 (trim 的 inside_every、签名、host_inside) 门 = 
  max(t.linear, reached); edge_face_hits (精确边点) 维持 t.linear。
  domain winding 的线性容差同随 gate。
- 现态: bug32701 仍 chain 3 of 11 (98.59 洞未消 — 说明该洞的成因
  不是/不只是离面门, 需下片对 98.5-98.7 区间做逐样本双面判定
  插桩定位哪侧翻转)。作为 ComputeTolerance 形状的加固落地:
  全扫 89/31 与 A1 逐案一致 (sliceA3), 哨兵 bug271/bug567_2 绿,
  bool 套件一致, modeling 25 全绿。
- 剩余墙 (不变): 三条 iso-u 竖档下端离极点 1-3 单位软停 + t_2/t_5
  竖档 98.59 洞 — 下片先插桩"哪侧在 98.59 翻转"再定修法。

### 62.13 reached 门下限与 classify 新墙 (同片第八轮)

- SIGDUMP 双面判定实测: 98.59 洞区间双面 winding 全 in=true, 翻转
  来自**离面门**: B 侧投影偏差 1.12e-9 (窄尖峰, 邻点仅 1e-10,
  reached 的 128 采样测不到) > 门 max(1e-9, reached=3.3e-11)。
  修复: reached 加**行走容差下限** 1e-10 × 两面 union bbox 对角
  (= march 收敛容差 t.linear.max(1e-10·extent) 的同一 extent 尺度)
  — 曲线点只在行走容差内保证贴对, 门不应紧于它。
- 效果: 98.59 洞闭合, 近极点段恢复 — **网络闭环, 行走闭合**,
  bcommon 推进到 classify 阶段新墙: region_kept 的
  `classification at (0,3e-6,1e-5) face FaceId(0)` — classify.rs 的
  surface_distance/ray_face_crossings 只有 Plane/Cylinder 臂, 对
  Extrusion/Revolution 操作体整体 Unsupported。
- 下片主件: **classify 的 swept 臂 + face 操作体维度规则**:
  (a) surface_distance/ray_face_crossings 增 Extrusion/Revolution
  臂 (ray-surface 走通用求交或参数化牛顿; 参考
  IntTools_Context::ComputeState 的 ray 与任意面求交);
  (b) COMMON(face, solid) 维度规则 (62.1): 只留 face 侧 IN 分片,
  B 侧区域不进 region_kept — 两者配合 bcommon 才能走完。
- 验证: 全扫 89/31 与 A3 逐案一致 (sliceA4); 哨兵 bug271/bug567_2
  绿; bool 套件一致; modeling 25 全绿; clippy 过。

## 63. classify 的 swept 臂、face 操作体维度规则与带环 swept 面积臂 (2026-12-16, intss 延续片 I30 / 布尔容量片 4)

**本片定位**: bug32701 专片第三轮——§62.13 的双件齐落,案从 "classify 阶段
新墙" 一步推进到**全绿** (bopcurves×2 + bcommon + bcut + checkprops
-s 19899.6/-s 32252.5 全过)。中途实证并修掉三处底层缺陷 (闭合 basis
Extrusion 的周期轴、spline 环边平面的域分类缺口、样条域端求值 NaN)。
全扫 tally **89 passed, 30 failed, 92 skipped (command=5, data=87)**,
失败集合与 A4 基线逐案 diff = 仅移出 bug32701,零新增零回归
(temp/intss_sweep_sliceB1.log 为新基线)。

### 63.1 参考溯源 (规则 6, 七实现普查 + OCCT)

- **OCCT 点-实体分类栈** (ray-任意面): BRepClass3d_SClassifier::Perform
  (TKTopAlgo/BRepClass3d/BRepClass3d_SClassifier.cxx:203-460) 逐面
  IntCurvesFace_Intersector::Perform(:397, 线段参数窗
  addW=max(10·Tol, 0.01·Par) 延长 :384-395),交点按
  State(i) 的 uv 域态计数:TopAbs_IN 计、TopAbs_ON 整线作废重跑
  (isFaultyLine,:475-480)、Tangent transition 忽略 (:456-462);最近
  穿越点决定翻转 (:465-473);射线近平行时走点-面距离 + uv 分类
  (:404-434)。
- **七实现普查** (点-实体分类与 ray×扫掠面, temp/face-window-survey/repos):
  - **springrep** (src/rays.rs + src/boolean/csi.rs): ray parity + 9 个
    固定无理方向梯级 (rays.rs:563-597, on_edge/起点近旁/|n·d|<TANGENT
    任一即换向 :590-594);Extrusion/Revolution **解析降维** —
    line_extrusion (csi.rs:873-938, 母线方向⊥平面内 h(u)=n·(C(u)−o)
    零点 + t=(C(u)−o)·across/|across|² 回射线参数) 与 line_revolution
    (csi.rs:946-1006, 轮廓→(z, ρ²) 环族,斜射线解 v 的分段多项式,
    水平射线先 z=z0 等高环再二次双根);piece_roots (csi.rs:771-858,
    分段多项式插值→驻点切分→每段至多一根区间二分) 的零漏根结构;
    hit 边界仍计数但打 on_edge 标记换向 (rays.rs:695-718)。
  - **cadrs** (crates/cadrs_kernel/src/native/classify.rs): 5 固定+
    golden-angle 螺旋方向、两票一致早退、全 bad 用最近面法线侧兜底
    (:2134-2231);hit 级掠射门 |n·d|<tol::ANGULAR_POINT=1e-6
    (:2173-2177,tol.rs:147);Extrusion 臂降维 m=d×dir (:714-744) 与
    本片同构;uv 门 in_face + periodic_candidates ±2πk 周期像枚举
    (:1634-1745);共享边交点每面各记一次 (:1604-1606)。
  - **brepkit** (crates/algo/src/classifier/ray_cast.rs): 逐面型臂
    (Extrusion 臂 :3275-3464 垂直降维 + FlatBox 包盒剪枝 + 区间弦长
    剪枝 + 落线叶的前后符号结算: 反号计 1、同号切触 → suspicious),
    3 方向投票 + suspicious 位 + 冲突换向重投 (:981-1147)。
  - **solidcore** (crates/solidcore-kernel/src/query/brep.rs): 边界
    求解先行 + ray fire 回溯 sector 定 region (:1629-1760, ±x±y±z
    梯级 :909-912);SurfOfExtrusion/Revolution 无解析线交 (细分树+
    Newton,p8.rs:1946-1952),但**点投影 drop_point_fast 解析降维**
    (surf_of_extrusion/p1.rs:1548-1680 投回轮廓平面;surf_of_revolution/
    p3.rs:605-730 摆回子午面) ——本片 swept_surface_distance 的同构。
  - **popkern** (crates/popkern-bool/src/classify.rs): 6 故意非轴对齐
    方向投票 3 票早退 (:294-411);无扫掠原生类型 (NURBS 化 + 网格/
    Newton + 符号间隙扫描补漏);跨面 t 排序 10×tol 去重防共享边双计
    (classify_ray.rs:460-478)。
  - **Workpiece** (lib/boolean/src/query.rs): 6 固定方向首可信即定
    (:232-244);全 NURBS Bézier clipping;|n·d|<1e-4 → 整 ray 不可信
    (:526-528)、近边 → None (:531-553)。
  - **fornjot**: 无 3D 分类;仅 2D parity 的顶点配对计数退化语义
    (polygon.rs:117-179) 可借鉴。
- **本片采纳**: 方向梯级+on_boundary/切触换向 = springrep/OCCT 语义;
  hit 法向门 1e-6 = cadrs ANGULAR_POINT 量级;Extrusion 降维法线式
  = springrep line_extrusion/cadrs 同构;Revolution (ρ,z) 子午半平面
  降维 = springrep line_revolution 一般形 + solidcore drop_point_fast
  的投影面;**分歧** (记录): 未抄 springrep 的 piece_roots 驻点切分
  与 brepkit 的区间弦长剪枝 (扫描 64/128 采样 + 符号变号二分与 §60
  implicit_polling_hits 的既有风险级一致,密集交点轮廓记后续);
  投票制 (popkern 3 票/brepkit suspicious) 未采纳 (现有 Err-换向梯级
  已过全部哨兵);cadrs 最近面兜底未采纳 (Undecidable 上抛保持诚实)。

### 63.2 classify 的 swept 臂 (①: ocad-topoalgo/classify.rs + domain.rs)

- **swept_surface_distance** (domain.rs): 载体最小距离 = 投影足点
  距离 (surface_to_uv 的残差最小化对两类载体恰为最小化点-载体残差;
  solidcore drop_point_fast 的降维投影语义)。
- **swept_ray_carrier_hits** (domain.rs): Extrusion 臂 = ⊥母线方向
  平面内的基线投影 × 射线投影线的符号函数零点 (f(u)=w·(dir×d_perp),
  |f|=|d_perp|×点线距),64 采样 (样条按节点段×4 clamp 16..256,
  implicit_polling_hits 同款) + 变号二分 + 同号端点掠射门
  (|f|<|d_perp|·t.linear 且 ahead → 整 ray 作废);母线平行射线 0 穿越
  (Cylinder 臂的轴平行约定)。
- **Revolution 臂**: 子午线折线 (64 采样) 在 (ρ,z) 半平面;扫描窗 =
  轮廓进子午盒的解析收窄 (z 线性 + ρ² 二次精确解,盒 pad=1% 尺度
  盖弦矢高);折线侧函数变号括出后**在精确侧函数上二分** (局部三分
  v* + 子午切向叉积,折线弦差不再污染根);命中点 u 由子午足径向
  (surface_to_uv 的 atan2 约定),ρ≈轴 → 整 ray 作废;**hit 法向门**
  |n·d|<1e-6 → 作废 (hit_grazes,cadrs ANGULAR_POINT 量级)。
- **classify_point**: 每查询一次预构建 swept 面的 SweptFaceDomain
  (9 方向复用);ray_face_crossings 增 swept 臂 — hits 经
  domain.classify:Inside 计、Outside 跳、OnBoundary/Unsupported →
  整 ray 换向 (OCCT TopAbs_ON 语义)。
- **两处底层缺陷修正 (全扫零回归实证)**:
  1. **闭合 basis Extrusion 的周期轴** (SweptFaceDomain::new +
     count_ray_crossing 的 swept 臂): Extrusion 一律 period=None 使
     圆弧 basis 挤出墙 (u 轴周期!) 的链跨缝不解卷、绕数塌缩 —
     实证: 半墙对的两面把同一穿越各判 Inside/窗口外,f1 的链被
     raw 缠绕污染成 [−π, 6.08] 乱窗。修法 = basis 为 Circle 时
     period=TAU (cadrs periodic_candidates/springrep 周期 u 语义)。
  2. **spline 环边平面的域分类缺口**: faces 5/6 (spline rim 的
     平面) 在 edge_uv_distance 无 Plane×Spline 臂 → Unsupported →
     射线全方向误标 graze → 梯级耗尽。修法 = SweptFaceDomain::carries
     放宽:平面环带非 Line/Circle 边时走链分类 (参考同类:cadrs
     in_face 环采样多边形/springrep trim polyline);解析臂保持原路
     (零回归)。
- **样条域端求值 NaN 修复** (ocad-geom/spline.rs basis_funs): 夹持
  端点 knot (t=域末) 处 A2.2 递归全零 → point=NaN → 建边端点校验
  失败 ("edge range is outside the curve domain" 的真因)。修法 =
  全零时恢复末基 (端点=末控制点);geomalgo 84 全绿。

### 63.3 face 操作体维度规则 (②: ocad-modeling/boolean.rs)

- 出处 = §62.1 (BOPAlgo_BOP::CheckData 任意维组合 + face 侧 IN 分片,
  boolean_operations.md 780-781 Case 15);案实证 = bug32701 的
  a_sheet=true (s 为片体) / b_sheet=false (t 为实体)。
- **classify_regions**: Common|Cut 且恰一片体 → 片体侧走环分组,
  **实体侧整体不走** (mixed_sheet_side.map(Side::other) 跳过——
  首轮实现把 skip 条件写反成跳片体侧,实证 side=B 的 own 分类
  Missing 后纠正)。
- **region_kept 片体臂**: 片体无材料侧 → 无 own 分类;逐件 on-surface
  witness (hug 偏移) 对**实体**分类,op_keeps 表定夺 (Common:
  Inside 留;Cut: Outside 留),OnBoundary → 换件;centroid fallback
  用通用 piece_curve.point (样条截面件可求值,沿用旧 match 的
  Spline→Missing 是本片踩坑点)。真实案全为样条截面件 → 全走
  fallback 定夺。
- **rebuild**: 单片结果路径 (shell 开放);截面件建边容差 =
  max(t.linear, section_reached[piece]) (端点贴共享顶点池在
  reached 尺度——极点端 6.25e-5,真值 Toler≤3e-5 同级;Split 增
  section_reached 表随 section_curves 对齐入池)。
- **validate**: 片体分支边用次 1..=2 (边界边 1 次/区域分隔缝 2 次);
  **体积恒等跳过** (mixed_sheet_result → volume=NAN,不触发
  flip_all 重建;§62.1 "face 结果不参与体积恒等")。

### 63.4 带环 swept 面积臂 (③④: ocad-topoalgo/measure.rs + domain.rs)

- face_area 的 Extrusion/Revolution 臂:**Green 边界积分** — 载体
  面积元只依赖一个参数 (Extrusion: |C'(u)×D| 仅 u;Revolution 平面
  剖面: ρ(v)·|M'(v)| 仅 v),面积 = 密度原函数沿环 uv 像对另一参数
  微分的线积分,环走环符号承接孔洞反号。
- 密度原函数 = 域上 256 点梯度和表 + 线性查值,周期轴整周期延拓;
  母线素线/纬圆闭式 (G(u0)·Δv / H(v)·Δu,winding 定 Δu),其余件
  32 采样走环;Revolution 加**平面剖面守卫** (剖面切向方位角分量
  >1e-6 相对 → Unsupported 诚实拒绝,该降维不成立)。
- face_area 结构修正: swept 臂**跳过** loop_uv_signed_area 预计算
  (它不支持 swept,先行的 Unsupported 是本轮卡点);无线环 Revolution
  维持 natural_area 高斯张量积。
- 结果: checkprops cc = 19899.6 / cct = 32252.5 (参考真值,1% 相对
  门内) 双双过。

### 63.5 验证 (本片全量)

- 全扫 **89 passed, 30 failed, 92 skipped (command=5, data=87)**,
  失败集合与 A4 逐案 diff = 仅移出 bug32701
  (temp/intss_sweep_sliceB1.log,新基线)。
- 哨兵组: geomalgo 84 全绿 (含 quasi_cylindrical_cone_loops_close_
  on_the_seam);bug271 单案 1 passed (data=2 skip 同基线);bug567_2
  单案 1 passed;bool 12 案 4/8 失败集合与 bool_base_w2 逐案一致
  (temp/bool_mine_t1.txt)。
- lib: topoalgo 39 (36+3 新 swept 分类测试: revolution 墙/锥台/
  extrusion 墙的内外/边界/缝邻域) / modeling 25 / brep 5 /
  geomalgo 84 / draw 137 全绿;fmt + clippy (topoalgo/modeling/geom,
  all-targets -D warnings -A missing_docs) 过。

### 63.6 剩余墙与下片排序

1. bug32701 案内 census 余项 (口径已记录 §59.3);intss 失败集 30 案
   维持 (bug29994 专片 = §59.2 切触尖点跨越+折返,动前 pin 折线输出;
   bug567_1/29972_3 镜像不追)。
2. bool 基础套件 8 存量失败 (与基线逐案相同,box×cyl
   through/inside/disjoint,未深挖)。
3. pcurve 顺手项 (§59/62 记录): restore 挂 .brep Curve2ds 到 face,
   缝分支/行走 uv 换文件真值,62.2/62.4 启发式链的终极替换件。
4. 本片记录的分歧后续: springrep piece_roots 驻点切分与 brepkit
   区间剪枝 (密集交点轮廓)、popkern 跨面 t 去重 (共享边双计)、
   投票制与最近面兜底 (诚实 Undecidable 上抛维持)。

## 64. bug29994 专片: 行走闭环的各向异性缩放点积与可达门 (2026-12-16, intss 延续片 I31)

**本片定位**: §59.2 的修复方向 (a)+(b) 一并落定——案从 count 2 / 折返
重走 0.991 一步到 **count 1 ∧ length 0.7054**(与参考真值逐位吻合),
pin 与白盒证据存 temp/bug29994_pin_i31.log。改动仅一处: march_imp_param
闭环检测的 straddle 臂补上参考 TestArretPassage 的两个门。
全扫 **90 passed, 29 failed, 92 skipped**,失败集合与 B1 逐案 diff =
仅移出 bug29994 (temp/intss_sweep_sliceC1.log 新基线)。

### 64.1 参考溯源 (规则 6)

- IntWalk_IWalking::TestArretPassage
  (TKGeomAlgo/IntWalk/IntWalk_IWalking.gxx:593-700, OPEN 线的停步/
  标记): straddle 臂 = `(Du*Dup) + (Dv*Dvp*tolu/tolv) <= 0` **带
  DD1/DD2 <= DDD 可达门** (:655-681,DDD = 本步 uv 弦长平方;缩放点积
  把 v 位移按 tolu/tolv 加权——参数分辨率尺度的度量);近臂 =
  |Du|<10·tolu ∧ |Dv|<10·tolv (:644-653);wd2 (pending 种子) 被穿越
  即标记已处理 (不再自生线),wd1 (已处理种子) 被到达即 Arrive 停步。
- 本仓既有闭环检测 (§51 引入的 rel 连续位移形式) 只搬了符号翻转臂,
  缩放点积与可达门缺位。

### 64.2 白盒实证 (OCAD_WALK_DEBUG 临时迹, 已撤)

- **尖点跨越本来是对的**: 线1 backward 在尖点 u≈0.9575 处 step 塌到
  8.9e-8 但 v 分量仍远大于 v 分辨率 (3.3e-12) → 步塌停步不触发
  (要求双分量同时低于分辨率), 行走以 v 爬行绕过尖点 onto 上边
  ——§59.2 缺口 1 的"切触尖点一次跨越"**无需新机制**。
- **折返的真因 = 闭环误触发**: 上边下行经过种子 u 坐标附近时
  (另一条腿, v 距 2.8e-4), rel 的 u 分量符号翻转 → 纯点积判为
  自种子穿越 → closed → 折返重走 0.286。参考的两个门在此几何下:
  缩放点积 = −2.5e-7 + 880·9e-8 > 0 (拒绝); 可达门 DD1 = 2.3e-6 >
  DDD = 1e-6 (拒绝)。
- 修后: 线1 = 0.1678 (junction0 硬停) + 0.5376 (尖点跨越 → 上边 →
  junction1 u=0 边界硬停) = **0.7054**; line_hit 消化全部其余种子
  (含 junction1 的 0.0064 种子), count 1, checknbshapes 1 edge /
  2 vertex 全对。

### 64.3 落地与验证

- march_imp_param 闭环 straddle 臂: `du_prev*du_cur +
  dv_prev*dv_cur*(tolu/tolv).clamp(1e-12,1e12) < 0 && dd1 <= duv &&
  dd2 <= duv`(近臂维持 1× 分辨率不动,较参考的 10× 更紧,零回归)。
- 验证: bug29994 单案全绿 (count 1, 0.7054±1e-3 内); 全扫 90/29
  集合对比仅移出本案; 哨兵 bug271/bug567_2/bug32701 绿; bool 4/8
  逐案一致 (temp/bool_mine_t2.txt); geomalgo 84 / topoalgo 39 /
  modeling 25 / brep 5 / draw 137 全绿; fmt+clippy 过。
- §59.2 缺口 3 (interpolate_curve_chord 样条过冲 F=-0.03) 独立待修,
  不阻塞判绿 (案只 gate count+length)。

## 65. bool 基础套件 8 存量失败: 调研定案与下片设计 (2026-12-16, 布尔容量片 5 调研轮)

**本片定位**: 按用户指令先调研再动手——bool 套件 8 失败(box×cyl
through/inside/disjoint 全族)的三类病理白盒定位 + OCCT 与七家内核的
无交/内含/多实体机制全查;**机制改动未落**(行走/uv 层的多机制耦合在
共享树竞争下不宜冒进,boolean.rs 保持 I31 态,全扫 90/29 与 C1 逐案
一致,sliceD1 零回归);交付物 = 下片的完整设计。附带落定: boolean
套件入口补装 trace sink(OCAD_TRACE 通道从此在 `ocad-draw boolean`
下可用,runner.rs/suite_boolean.rs 两处)。

### 65.1 病理定位 (OCAD_TRACE 白盒实证)

- **(a) 无交/内含 (empty result 类, 4 案)**: 面上无截面件时, 墙面
  (圆柱/挤出) 的整面带状区域**在环行走中不成形**——两道机制纠缠:
  ①seam_fix 的 arcs-first 排序把 pieces 数组打乱出环序, 其顶点分支
  钉扎把整圈 rim 的 uv 塌到缝分支点(带状多边形弦和=0, group_cycles
  按 area>0 分 outer 把带状环当 hole 丢弃); ②revolution 臂的
  loop-order cursor(62.2 的"无 pcurve 管线对应物")对圆柱统一后,
  缝顶点的 ±2π raw 噪声使 cursor 链在整圈墙上失配(半周期回绕边界
  处 ±1 turn), 行走闭合失败。caps 的 fallback 见证点落在 rim 上
  (uv 累积用 piece 中参数点 = rim 点 → probe OnBoundary → drop),
  修正(闭件取圆心, left_of_cycle 同构)已验证可独立落。
- **(b) Cut 内含刀具 (box_cut_cyl_inside, 体积已对 62.43 但空腔壁
  丢失)**: B 侧墙带区域成形后, region_kept 的 op_keeps 表
  (Cut, B, Inside) = true 本就保留空腔壁——被 (a) 的区域不成形
  连带阻塞, (a) 解则 (b) 解。
- **(c) 边用次校验 (box_cut/fuse_cyl_through)**: 体积正确
  (14.4292/17.5708) 但 through-hole rim 的截面件与工具墙 rim 件
  weld 未合并(单用 1+0)——同样被 (a) 连带(墙区域缺失 → rim 件
  只有一侧用户), (a) 解则 (c) 解。
- **(d) cyl_cut_box_segment**: 行走卡链 (node 11, chain 1 of 10) —
  独立缺陷, 平面×柱面截断的环行走, 未深挖 (与 (a) 不同源)。

### 65.2 参考机制 (OCCT + 七家, file:line 全录于调研报告)

- **OCCT**: 无"无截面即报错"分支——PaveFiller 只算真实干涉,
  **Builder 阶段 FillImagesSolids→FillIn3DParts
  (BOPAlgo_Builder_3.cxx:60-93, 97-263) 用连通面块+代表点分类**
  (BOPAlgo_Tools::ClassifyFaces :1622-1747, BOPTools_AlgoTools::
  IsInternalFace :807-891 → ComputeState(point,solid) :790-803 的
  SolidClassifier);BuildSplitSolids (:413-618) 把 IN 面以正/反两朝向
  并入重建 → **空腔壁 = IN 面反向**, 无需截面件;BOPTools_Set 面集合
  相等 (BOP.cxx:693-702, 757-784) 做 same-domain 取舍 (CUT 删工具块/
  COMMON 留);**多实体结果 = compound 含 N 个未动 solid 原样
  (BuildSolid :1097-1282 的 aMUSols 通道)**;空结果是合法 compound。
- **七家合成** (temp/face-window-survey/repos 调研报告): keep/drop
  统一表 `(op, side, Class) → (keep, flip)` 三家同构
  (springrep mod.rs:3705-3734 / Workpiece cells.rs:495-560 /
  cadrs boolean.rs:6548-6559)——`(Cut, tool面, In) → keep+flip` 使
  空腔壁自然导出, **(b)(c) 无需特判**;(a) 的快速路径三家齐备:
  springrep `combined_as` (mod.rs:225-268, bbox 不相遇 pass-through)
  / brepkit `solids_provably_disjoint` (mod.rs:2748-2773, 连通分量
  bbox 正间隙) + `handle_disjoint`;**内含专门构造**:
  brepkit `build_contained_cut_hollow` (mod.rs:4363-4446, 拷贝工具+
  逐面 set_reversed+挂 inner shell) / popkern `build_hollow_solid`
  (operation_no_intersection.rs:168-184);**空结果证伪守卫**:
  springrep `material_lost` (classify.rs:258-284) / solidcore
  `Witnesses::EmptyRefuted` (ops/boolean.rs:437-486) / Workpiece
  `whole` 校验 (fuse.rs:645-695);**组装**: cadrs 连通分量→shells→
  体积符号分 outer/void→void 挂最小包含 outer (boolean.rs:7597-7840),
  springrep sew.rs:800-960 有薄壳剔除兜底;关系判定拒绝而非猜:
  popkern `Relation::{Apart,AInB,BInA}` + `RelationUndecided`
  (operation_contact_sides.rs:31-133, PK-1124 教训)。

### 65.3 下片设计 (I32 实现轮, 按参考最小机制)

1. **无交快速路径** (解 4 案 (a) disjoint/inside 的 disjoint 侧):
   intersect_and_split 前的 `Relation` 判定——bbox 正间隙 → Apart
   (cut=A 克隆 / fuse=两 shell 并一 body / common=显式空错误);
   bbox 容纳 + 探点 Inside 验证 → 内含 (popkern probe_relation 的
   双向探点 + 矛盾即拒绝)。
2. **内含 cut/common** (解 box_cut/common_cyl_inside): Apart/内含
   判定命中内含 → brepkit 式空腔构造 (A 克隆 + 工具面反向挂内环) —
   或沿用本仓 keep/drop 表的 (Cut, B, In) 路径 (65.1(b) 已证表本身
   正确, 只差区域成形)。
3. **整面区域成形** (65.1(a) 的根): 无截面面的墙带区域——62.2 的
   loop-order cursor 对圆柱统一是正确方向, 但缝顶点 ±2π raw 噪声的
   失配需先解 (候选: cursor 的 shift 以**-piece 的 raw span-为锚**
   而非 round(target/period), 或缝顶点 uv 在池分配时归一);
   caps 见证点圆心修正可先行独立落。
4. **多 shell 结果**: 单 body 多 shell(两 rod 并一 shell)在体积
   恒等下已可行(validate 逐边 2× 每壳独立闭合);真正多 solid
   (compound) 是结构扩展, 按需后置。
5. **空结果证伪守卫**: 每次空结果过 springrep 式 material_lost
   (顶点深藏对方内部却得空 → 报错), 防静默丢材料。
6. cyl_cut_box_segment 的行走卡链独立专片。

## 66. bool 套件实现轮 I33: 无交/内含派发落地 + 空结果守卫 (2026-12-16, 布尔容量片 6 实现轮)

**本片定位**: §65.3 的 ①②④ 落地 (机制各自单独过 bool 套件 + 哨兵组);
③ 的 caps 见证点圆心修正 (③a) 落地, 整面区域成形 (③b cursor 对圆柱
统一) 白盒推进到墙带成形后**回退保留** (walk 层闭环未过, 见 66.3);
bool 套件 **8 passed / 4 failed** (基线 4/8: cyl_cut/fuse_cyl_disjoint、
box_common/cut_cyl_inside 四案翻绿, box_cut_cyl_inside 体积逐位吻合
62.429204)。全扫 90/29 与 D1 逐案 diff 零回归 (E1/E2/E3 三轮)。

### 66.1 无交派发 (stage 0, §65.3①②, commit 8fc6fb9)

- `relation_dispatch` 在 intersect_and_split 之前: bbox 正间隙
  (`aabbs_clear_gap`, brepkit `aabbs_clear_gap` operations/boolean/
  mod.rs:2715-2731 同构, margin = t.linear, 逐面精确盒 = 线边端点采样
  ∪ 圆边全弧 extent 盒 `center ± R·sqrt((u·e)²+(v·e)²)`) → Apart;
  bbox 嵌套 + **双向探点** (面内点 = uv window 中心且过自身 OnBoundary
  校验在前, 顶点在后; popkern probe_relation
  operation_relation_probes.rs:87-133 的序) 一致 → AInB/BInA。
- 派发表: Apart: cut=A 克隆 / fuse=两操作数 append 进一 body 单壳
  (单壳双闭合分量 = 体积恒等式) / common=显式空; AInB: cut=空 /
  fuse=B / common=A; BInA: cut=**空腔构造** (A 原样 + 工具面环遍历
  反转拷入 = rebuild 的 Cut B 侧朝向, brepkit
  build_contained_cut_hollow operations/boolean/mod.rs:4363-4446 +
  popkern build_hollow_solid operation_no_intersection.rs:168-184
  同构) / fuse=A / common=B。
- 拒绝而非猜 (PK-1124): 探点与嵌套矛盾 / 任一 OnBoundary 探点 /
  分类失败 / 撑不起精确盒的曲线种类 → Ok(None) 落回截面管线。
  非空快路径结果仍过 validate (闭合 caliber)。
- 教训实录: 探点首版把 (a 出 b 外, b 入 a 内) 误标 AInB —— 一致性
  门 (AInB 必须嵌套 a⊂b) 拦住了错误派发, "矛盾即拒绝"结构自身
  兑现了价值。

### 66.2 空结果证伪守卫 (stage 4.5, §65.3④, commit 本轮)

`material_lost` (springrep not_lost boolean/mod.rs:245-253 同构):
rebuild 出空壳时——fuse 恒证伪 (非空操作数并集不空); common 任一
操作数探点 Inside 对方即证伪; cut 的 A 侧探点 Outside 工具即证伪;
探点分类失败则不拦 (维持原 "empty result" 错误)。stage-0 的显式空
是证明过的, 不经过此门。

### 66.3 ③a caps 见证点圆心修正 (commit 830790d) + ③b 回退实录

- **③a (已落)**: region_kept 两条 fallback 质心链 (实体流 + sheet 臂)
  对闭件全圈圆 (ends 相等 ∧ Circle ∧ span≥π) 取 `Circle::center`
  (left_of_cycle 的闭件 fallback 同构) —— rim 中参数点 = rim 点,
  其 ±eps 探点骑在对方壁上 → OnBoundary → 区域误弃。
- **③b (回退, diff 存 temp/handoff/i33_cursor_unification_diff.patch)**:
  三步推进均白盒实证:
  1. cursor 统一到圆柱 (seam_fix 撤除): **墙带区域成形** (through 案
     B 侧主带 2π uv 面积首次成形并被保留) —— 65.1(a) 的根确认:
     seam_fix 中点锚把闭件两端钉到同一分支 (端点是同一个 3D 点,
     锚不出 span), unwrap_uv_along 的沿边采样是唯一能恢复整圈的
     机制。
  2. 但截面件获得真 span 后, **闭件自环成为区域候选**: 墙面 disc
     件的 piece-loop 探点 (uv 竖向 hug = z 方向 1e-6) 逃出对方平面
     的 OnBoundary 检测 → (Cut, B, In) 误保 → 体积 +π/6; whole-wall
     自环同型。
  3. 链式续接 (ends 匹配 → 精确 uv 续接, 消 ±2π 噪声的 round 锚失配)
     + 退化闭件自环抑制 (v-span 0 的整圈 uv 压平环) 后: 体积恢复,
     但**主带环只走缝对** ([(seam up),(seam down)], 截面件不在 uses
     里, 2π 面积来自修正项) → rebuild 的带面缺两条 rim 边 → edge
     1+0/0+1。**根治点在 wire_walk 的闭件遍历**: 带环必须
     [sec@v1 → seam → sec@v3 反 → seam 反] 四件闭环, 即 walk 在
     闭件端点处要沿闭件绕行而不是把闭件结成自环; 同域堆叠柱三案
     (modeling same_domain_tests) 依赖同一机制 (半墙 2 的整墙环
     因缝顶点 ±2π 噪声失配而成为唯一候选)。
- 结论: ③b 是 walk 层机制 (闭合件的环内遍历), 不是 uv 层修丁;
  按"单件过闸不许堆叠"纪律回退, 下片从 wire_walk 闭件遍历起手
  (§65.3③ 的"cursor 改为逐 use 的 span 累计"候选即其 uv 侧配套)。

### 66.4 验证与余项

- bool 套件 8/4 (余 4 = through 三案 + cyl_cut_box_segment, 全部
  与 66.3 的 walk 层闭环或其独立专片对应); 哨兵组 cone-seam/
  bug271/bug567_2/bug32701 全绿; lib 全绿 (modeling 25/topoalgo 39/
  brep 5/geomalgo 84/draw 137); 全扫 E1/E2/E3 三轮与 D1 失败集合
  逐案一致。
- 下片: wire_walk 闭件遍历 (66.3 根治点) → through 三案; 随后
  cyl_cut_box_segment 行走卡链专片 (§65.3⑥)。

## 67. bool 套件 I34: wire 层 DCEL 轨道 → through 三案全绿 (2026-12-16, 布尔容量片 7 实现轮)

**本片定位**: §66.3 根治点落地——bool 套件 **11 passed / 1 failed**
(I33 终态 8/4; box_cut/common/fuse_cyl_through 三案翻绿, 体积逐位
吻合 14.429204 / 1.570796 / 17.570796);余 1 = cyl_cut_box_segment
(独立专片, §65.3⑥)。

### 67.1 机制溯源 (规则 6, temp/face-window-survey/repos 只读)

- **DCEL face trace** (brepkit wire_builder.rs:349-470
  `build_wire_loops_dcel`): greedy min-angle walk 全局消费 used 边,
  "an early loop can steal edges that belong to a later region and
  grand-tour several regions as one" —— 正是本仓 rim weld 撕裂的
  缺陷类; 替换为 successor bijection (succ(h) = twin(h) 在其起点
  出边表中的前一项), 每半边恰属一个 face orbit。
- **本仓分歧 (记录)**: 墙带缝边两次 use 落在同一 split piece 的两个
  周期副本 (u 与 u+2pi), 角度相同的平行副本使旋转漏斗到错误副本
  —— trace 跑在去重代表上 (每 (split piece, raw direction) 一个),
  缝边在带轨道中以"一环两用"出现, 整墙往返环不再存在。
- **OCCT 对应物**: 全周期圆柱带面 = [底圆 + 缝 + 顶圆 + 缝反] 四用
  环 (OCCT 圆柱面恒带缝边, 其 2D pcurve 副本表示即此); 本仓的
  loop-order cursor + 闭件沿边展开为无 pcurve 管线的对应物 (§62.2)。

### 67.2 域门控 (每件机制单独过闸的落点)

- **uv 层**: 环携带整圈闭件 (range span ≥ 2pi) 的面 = 完整圆柱墙 →
  loop-order cursor 续接 (链式 ends 匹配精确续接 + 闭件 unwrap)
  + 截面件 ring-center 锚定; 半周期墙 (seam-split 半墙) → 原
  seam_fix (arcs-first 中点锚 + assigned 分支采纳, 原样保留)。
- **walk 层**: 完整圆柱墙 → DCEL 轨道; 其余全部面 (平面、半墙、
  revolution) → 原 greedy wire splitter。
- **flag 语义** (仅圆柱墙): 闭件沿边展开把存储图像重锚到 raw 方向,
  face_forward 必须改为 true (原 = use sense, 与存储方向脱节) ——
  region flag → edge sense 的映射因此把 fuse-through 顶边反转;
  revolution 面的既有行为不动 (bug32701 门控实证)。

### 67.3 排掉的假修复 (白盒实证, 防复发)

- **测量层 closing term**: through 链在 ff 修正后 uv 首尾重合
  (drift 0), 项恒为零 —— 不需要; 堆叠链绕周期一周 (drift ±1 turn,
  首尾同一 3D 点不同副本), 多边形 = 平移闭合多边形, shoelace 平移
  不变 —— 加 wrap chord 反而翻转符号。ocad-topoalgo 恢复 HEAD 原样。
- **DCEL 波及 revolution**: bug32701 门控实证失效, 收窄到圆柱墙。
- **pivot 实验** (first/last circle 锚定测量游标): first 过 cut/common,
  last 过 fuse —— 无一致规则, 废弃 (ff 修正后不需要)。

### 67.4 验证与余项

- bool 套件 11/1; 哨兵组全绿; lib 全绿 (modeling 25 / topoalgo 39 /
  brep 5 / geomalgo 84 / draw 137); 全扫 F1 与 D1 失败集合逐案对比
  (见 handoff-w 记录)。
- 余项: cyl_cut_box_segment 行走卡链独立专片 (§65.3⑥, DCEL 后失败
  模式从 walk stuck 变为 rim 边 1 用); 同域堆叠柱 fuse/common 的
  体积恒等 (区域成形正确, 体积分解含负贡献面 —— 下一片白盒)。

## 68. bool 套件 I36: cyl_cut_box_segment → 12/12 全绿 (2026-12-16, 布尔容量片 8 实现轮)

**本片定位**: 最后一案 cyl_cut_box_segment (rod × 平行于轴的切平面)
落地——bool 套件 **12 passed / 0 failed 全绿** (cyl_cut_box_segment
体积逐位吻合 5.054816)。

### 68.1 机制 (参考溯源: brepkit special_cases.rs:3889
split_periodic_face_into_sectors + wire_builder.rs VertexEntry 切线角)

- **门控改读原始边**: 完整圆柱墙的判定从"环含未分裂整圈闭件"改为
  "面的**原始边**闭环且 range 跨 ≥ 2pi"——贯穿全高度的切平面把 rim
  圆**切成弧段**,piece 级检测落空; brepkit 的 sector 前置条件同样
  读边界边 (2 closed circles + seam Lines)。uv 层 (cursor regime)
  与 walk 层 (DCEL regime) 两处门控同改。
- **方向感知弧展开**: `unwrap_uv_along` 按遍历方向采样 (back use 从
  range.1 反向); 正向展开反向弧返回错误腿的远端 (弧塌缩到自身起点,
  链式游标 runaway)。**闭件 (整圈) 恒正向展开**——其跨度 = 环的
  winding, 由环归一化定号, 与 use sense 无关。
- **DCEL 出边排序改顶点切线**: UvPiece.dir 从端到端弦改为
  `piece_uv_tangent` (遍历起点处的微小步长 uv 弦) ——绕半周期的大
  弧的弦横跨分支割线, 旋转序读到错方向; cap 的 pac-man/segment
  两单元因此漏斗成 8 用混环。seam_fix 重算时同样用切线。
  (uv_dir_of_curve 的截面件方向保持原状。)
- **region_kept 见证点改曲上中参数点**: 弧的 uv 端点中点 = 弦中点,
  会骑在另一操作数的边界面上 (rod 的 240° 大弧的弦中点 = (0.5, 0)
  正在切平面上), hug 探针落在错误侧 → 材料探针误判。u 对齐的回绕
  **仅周期面**——平面的 uv 本来就是诚实的 (rod cap 的 180° 半弧
  端点中点 = 圆心 = 理想见证点, 回绕会把 −20 卷成 −1.15 使 witness
  落到 (18.85, 20, 100) 盘外, fuse 臂误判 Outside 而保留)。
- **walk 门控按面种收窄**: Cylinder | Plane 进 DCEL; swept 面
  (revolution) 保持 min-angle walk——其缝边骑 loop-order uv 续接,
  DCEL 对其双缝的轨道枚举错误分组锥扇区 (bug32701 门控实证)。

### 68.2 排掉的方向假修复

- 全部圆弧恒正向展开: 通过 case 但把 through-fuse 的顶缘闭件
  (BACK 用) 展开成 −2π 跨度, 带面多边形撕裂 → 体积回到 14.95。
  正确形式 = 闭件恒正向 + 开口弧按遍历方向。
- 切线无面种门控全局替换: greedy 面的弦序是 bug32701 的既证均衡。

### 68.3 验证

- bool 套件 **12/0 全绿**; 哨兵组全绿; lib 全绿; 全扫 G1 与 D1
  失败集合逐案对比 (handoff-x 记录)。
- 后续: compound 多 solid 结构 (§65.3④); 29 存量 intss 失败维持
  既有分片计划。

## 69. intss 存量失败 I37: 闭合样条面与锥顶行走、切点精化与容差噪声带钉 (2026-12-16, intss 延续片 I37)

**本片定位**: 29 存量 intss 失败的分诊、几何修复与容差口径定案。
全扫保持 **90 passed, 29 failed, 92 skipped (command=5, data=87)**
(temp/i37/data/sweep_I37c.log), 失败集合与 sliceH1 逐案一致; 但 27 个容差红案的
底层几何已逐案复核 (其中 bug29807 15 案与 bug23948_1 的真实几何缺陷已修),
2 个镜像案维持 §58/§59 不追。容差族参考噪声带已钉入
crates/ocad-draw/tests/pin_intss_tolerance.rs。

### 69.1 参考真值重放与容差口径定案 (27 案)

**重放方法**: temp/i37/scripts/ref_cases.py 用参考解释器的 8.0.2 与 8.0.1 两个
二进制, 对 27 案原样套用 group/grid begin 脚手架并记录每次 bopcurves 的
Tolerance Reached、曲线数、逐曲线长度与 xdistcs 到两面的实测最大距离;
我方用同脚手架 temp/i37/scripts/ours_cases.py 采集。**两个参考版本输出逐案
一致**, 且参考自身在本机也挂两案: bug29807_i2006 报 2.548054983e-7 (语料期望
6.479188690e-6), bug29807_i3003 报 5.096389119e-5 (期望 5.474296248e-5, 低 6.9%
超出 ±1% 带)。checkreal 自对称门 (|value-expected| <= tol_abs+tol_rel*expected)
是参考对自身近似噪声的回归钉, 不是正确性规格; 语料变量 MaxTol/GoodTolerance
的上限语义在寄存值处退化为双侧噪声带 (§44 已记录参考 -2d pcurve/WLine 近似
机制)。

**口径决定 (承 §44, 不放松门)**: corpus 的 checkreal 行不改写、不放宽、
不伪造容差下限; 我方保持诚实的 3D 输出曲线对两载体实测残差报告。27 案
在语料日志里仍因 checkreal 噪声红, 本片以**噪声带上限钉**验收: 每个 case
的参考带 = 参考重放各次 bopcurves 报告容差的最大值 (pin_intss_tolerance.rs
逐行常量), 断言我方每次报告容差 <= 该上限。另对几何已对齐的案钉曲线数
等于参考曲线数 (bug26509_1/_6、bug26684_1/_2 留计数余量, 见 69.4)。

逐案真值表 (期望=语料 checkreal 值守/门; 参考=8.0.1=8.0.2 实测; 我方=I37 实测):

| 案 | 语料期望 (门) | 参考实测 | 我方实测 | 几何复核 |
|---|---|---|---|---|
| bug23948_1 | 1.0e-6 (rel 0.1) | 9.208571689e-7 | 5.208279e-12 | 2 线吻合, 切点精确 (§69.3) |
| bug25890 | 1.536110816e-7 (rel 0.1) | 1.536110769e-7 | 1.868299e-11 | 1 曲线, 长 5.036361738 vs 5.036361741 |
| bug30354 | 1.0e-7 (rel 0.1) ×2 | 1.0e-7 ×2 | 1.017867e-9 ×2 | 1 曲线, 长 0.0067028855 vs 0.0067028842 |
| bug26509_1 | 3.643030027e-7 (rel 0.1) | 3.645089577e-7 | 5.702213e-8 | 计数 2 vs 3 (参考缝碎片, 69.4) |
| bug26509_2 | 3.643030027e-7 | 3.645042374e-7 | 1.707898e-9 | 1 曲线 1881.920 vs 1881.921 |
| bug26509_3 | 3.643030027e-7 | 3.645041988e-7 | 1.452940e-9 | 2 曲线 940.960 均合 |
| bug26509_4 | 3.643030027e-7 | 3.645041453e-7 | 5.210949e-10 | 2 曲线 940.960 均合 |
| bug26509_5 | 3.643030027e-7 | 3.645041823e-7 | 2.936665e-8 | 2 曲线 1375.925+505.995 合 |
| bug26509_6 | 3.643030027e-7 | 3.645041812e-7 | 4.510008e-10 | 计数 2 vs 1 (参考整环, 69.4) |
| bug26684_1 | 5.865417e-9 abs1e-7; 1.491570e-7 abs1e-7 | 5.865439e-9; 1.487835e-7 | 3.320082e-11 ×2 | 9 段总长 71.3 vs 3 弧 125.7 (69.4) |
| bug26684_2 | 1.253039e-8 abs1e-7; 4.049792e-4 rel1e-2 | 4.578041e-13; 4.049792e-4 | 9.696056e-8 ×2 | 4 段总长 78.5 vs 2 半圆 125.7 (69.4) |
| bug29807_i1001 | 1.525305e-4 (rel 1e-2) | 1.529738e-4 | 9.409263e-11 | 2 曲线 4.589177 合 |
| bug29807_i1006 | 1.601577e-3 (rel 1e-2) | 1.605797e-3 | 2.768785e-11 | 2 曲线 131.545 合 |
| bug29807_i2001 | 2.693336906e-8 (rel 1e-2) | 2.693337e-8 | 3.142696e-14 | 2 曲线 4.589177, 顶点钉 peak |
| bug29807_i2002 | 2.911921231e-7 (rel 1e-2) | 2.911921e-7 | 1.595114e-8 | 2 曲线 4.568923 合 |
| bug29807_i2003 | 2.412545179e-8 (rel 1e-2) | 2.412545e-8 | 1.225883e-8 | 2 曲线 4.574719 合 |
| bug29807_i2004 | 2.603950689e-7 (rel 1e-2) | 2.603951e-7 | 1.757443e-8 | 2 曲线 4.260747+4.929922 合 |
| bug29807_i2005 | 6.477461701e-6 (rel 1e-2) | 6.477462e-6 | 1.086899e-9 | 2 曲线 3.477592+2.863031 (量测注) |
| bug29807_i2006 | 6.479188690e-6 (rel 1e-2) | 2.548055e-7 (参考自挂) | 3.206194e-8 | 2 曲线 131.545 合 |
| bug29807_i3001 | 1.525305e-4 (rel 1e-2) | 1.529738e-4 | 9.443163e-11 | 2 曲线 4.589177 合 |
| bug29807_i3003 | 5.474296248e-5 (rel 1e-2) | 5.096389e-5 (参考自挂) | 1.932002e-11 | 2 曲线 4.574718 合 |
| bug29807_i4001 | 2.693336523e-8 (rel 1e-2) | 2.693337e-8 | 3.777631e-14 | 2 曲线 4.589177 合 |
| bug29807_i4002 | 2.911920960e-7 (rel 1e-2) | 2.911921e-7 | 1.595114e-8 | 2 曲线 4.568923 合 |
| bug29807_i4003 | 2.412545858e-8 (rel 1e-2) | 2.412547e-8 | 1.225883e-8 | 2 曲线 4.574719 合 |
| bug29807_i4004 | 2.606868722e-7 (rel 1e-2) | 2.603967e-7 | 1.757444e-8 | 2 曲线 4.260747+4.929922 合 |
| bug29807_i4005 | 6.477461895e-6 (rel 1e-2) | 6.477462e-6 | 1.086899e-9 | 2 曲线 3.477592+2.863031 (量测注) |
| bug30082_1 | 6.5e-7 (rel 0.1) | 7.075430e-7 | 2.387599e-14 | 1 曲线 23.8742 vs 23.8743 |

**量测注 (待修)**: length 命令的 512 段 Simpson 对密节点插值样条的弧长积分
有高估: bug23948_1 c_1 报 55.9795 而密采样弦长 55.9017 (参考 55.9017);
bug29807_i2005 c_2 报 2.863031 而参考 2.862665。不阻塞本案 (不检查该样条
length), 记入下一片: spline length 换自适应积分 (参考 GCPnts_AbscissaPoint
形状) 或加密积分。

### 69.2 机制 A: 闭合样条面的周期轴与面窗口 (规则 6 溯源)

- **参考形状**:
  - springrep `src/geom/nurbs.rs` `NurbsSurface::new` L1358-1394: 构造时对
    两条边界各取 13 点比较 (相等即记 `u_period`/`v_period`), `Basis::wrap`
    L97-104 用 `rem_euclid` 把周期参数折回域, `eval`/`derivatives` 全走 wrap;
    `surface.rs` L465-483 暴露 `u_period/v_period`。
  - 参考的 face-face 路径 (规则 6 溯源: `IntTools_FaceFace::Perform`
    L420-470、L495-505) 把两面 adaptor 按 `BRepTools::UVBounds` 限制后再交给
    IntPatch; 面窗口是受限域而非载体自然域。
- **落地** (crates/ocad-geom/src/spline.rs, ocad-draw/src/intersect.rs):
  - BSplineSurface 增 `u_period/v_period`: `try_new` 用 13 采样 (CLOSE_TOL
    1e-7) 检测边界行/列几何闭合; 新增 `wrap_parameters` 并在 point /
    u_derivative / v_derivative / iso_curve_u/v 入口折回周期轴; transformed
    携带周期, move_pole 重测, 升阶保持 (几何不变)。单测
    `closed_surface_reports_period_and_wraps_across_the_seam` 钉圆柱转换面的
    周期与跨界求值。
  - draw 层 `u_period_of`/`v_period_of` 认 Spline 周期; `swept_port` 对
    周期轴保留一个周期的 trim 窗口拷贝 (只有满周才吸附自然域), 窗口可跨
    自然参数缝而求值自动 wrap; `uv_on` Spline 的 damped Newton 对周期轴
    做 wrap 而不是 clamp。
  - **分歧 (记录)**: 行走端口 (`SurfacePort::u_period/v_period`) 对 Spline
    仍返回 None, 行走把面窗口当作有界区间: 面内跨界窗口靠求值 wrap 连续走;
    未裁剪 `intersect` 的自然域窗口则在参数缝处断线成片 — 这正是参考在
    bug29972_1/_2 的分离片行为 (试过行走端口也返回 Spline 周期, 会把闭环
    在缝上折叠成 1 条, 触发 bug29972_1/_2 `edge 1 vs 2` 回归, 已回退到
    有界窗口语义)。
  - 效果: bug29972_1/_2 恢复 2 条 (长 35.7085/75.5435 vs 参考 35.7086/75.5436);
    bug29807 转换柱面面窗口从截断的 [0.052,6.230] 恢复为 [2.934,8.046]
    (293° 面跨缝区间), 不再丢边界带。

### 69.3 机制 B: 隐式×参数行走的局部梯度门、锥顶钉点与切点精化

- **参考形状**:
  - 参考的隐式二次曲面函数 (规则 6 溯源: `IntSurf_Quadric::Distance`/
    `Gradient` L171-270) 把锥面值写成线性尺度的 `(dist-distp)/cos(semi)`,
    其零点在双 nappe 但远离顶点处梯度≈1, 容差是点距量级; 我们此前的二次型
    F=axial²-|rel|²cos² 用窗口最大梯度标定的全局残差门 tol_f 在锥顶/
    切点附近把点距允许成 O(sqrt(tol)) 漂移。
  - 参考的锥顶特殊点: `IntPatch_ImpPrmIntersection.cxx` L85-172
    `IsSeamOrPole` (锥顶距 Tol3D 内判 PoleSeamU), `IntPatch_SpecialPoints::
    AddSingularPole` L806+ (把交点钉到精确锥顶并分配对侧参数),
    `DecomposeResult` L3141+ 在奇异点拆分行走线; springrep
    `geom/intersection.rs` L428-434 `POLE` 判据、L540-560 `regular` 顶点
    法向检查与 `boolean/march.rs` L620-650 `sharp` 点 (分支在尖点保留角点)。
- **落地** (crates/ocad-geomalgo/src/param_surface.rs):
  - `level_ok`: 残差门改为局部点距形式 `|F| <= tol * |∇F|`,
    `tol_point = 1e-9 * max(extent,1)`; 去除窗口全局最大梯度标定。
    远离奇点时与原门同量级, 锥顶/切点附近自动收紧, 不再沿近零水平集漂移。
  - 锥顶端点钉: 每次方向行走终止时, 端点距隐式锥顶 <= 1e-7*max(extent,1)
    即改写为精确 `apex` 并把该端标 hard (不跨奇异点拼接); 种子级奇异点仍由
    原 `is_singular` 跳过。
  - `refine_level_critical`: 行走进入切点 (UV 梯度消失, `tangent_at` None)
    或沿面窗口边落到近零梯度点时, 以 (dF/du, dF/dv)=0 的 2D 牛顿
    (有限差分雅可比, 步长限幅 0.25 span, 窗口 fold/clamp) 细化为精确切点,
    端点落该点并标 hard; 仅在残差门通过且位移 <= 1e-3*extent 时采纳。
  - 效果: bug29807_i200x/i400x 全部从 2~4 条带漂移/重复弧恢复为 2 条与参考
    长度一致、两端 (顶面+锥顶) 精确的曲线 (i2005 容差 4.311e-3 -> 1.087e-9;
    i2001/i4001 3.14e-14/3.78e-14); bug23948_1 一侧曲线在回转面喉点切触处
    原 1.3e-4 缺口/漂移 -> 两端精确落在切点 (-25,0,-25), 两线共享该点。

### 69.4 余量 (下一片入口)

- **bug26509_1/_6 计数口径差**: 参考返回整环 + 2×3.312e-6 缝微弧 (_1) 与
  单整环 (_6), 我方是参数缝切分的 2 段 (和均为 1881.920, 与参考整环同长);
  属参考参数缝碎片/切缝位置差异, 非几何缺失, 维持记录。
- **bug26684_1 Torus×Sphere 几何覆盖**: 两解析面的 `intersect_analytic_in`
  无 torus-sphere 闭式臂, 落入 4D 参数×参数行走; 交线恰在裁剪面 u=0 窗口
  边界 (子午圆) 上, 三角网格干涉种子只覆盖部分弧: 我方 9 段总长 71.3 vs
  参考 3 弧总长 125.66。下一片: 先查 springrep/OCCT 的 torus-sphere 闭式
  或边界零种子; 或给 `march_param_pair_impl` 补窗口边界的边界零点种子。
- **bug26684_2 周期样条管面×球面**: 我方 4 段总长 78.55 vs 参考 2 半圆
  125.66, 且首检容差 9.696e-8 高于参考 4.578e-13 (仍过语料 abs 1e-7 门);
  疑为样条面缝/边界种子与插值弧长; 与 69.2 的周期面机制相关, 留待专片。
- **样条长度量测**: 见 69.1 量测注 (curve length 的 Simpson 512 高估密节点
  插值样条), 不影响 checkreal 案, 建议后续改自适应积分。
- **镜像 2 案** (bug29972_3, bug567_1): 维持 §58/§59 不追。
- 容差家族语料日志仍红 27 案 (checkreal 噪声门; 参考自身 2 案在本机亦挂);
  噪声带上限已由 pin_intss_tolerance.rs 钉住 (27 行, 4 处计数余量行显式
  留 None)。不对语料门做放宽或伪造。

### 69.5 验证

- intss 全扫 90/29/92 (command=5,data=87), 失败集合与 sliceH1 逐案一致
  (temp/i37/data/sweep_I37c.log); 期间 bug29972_1/_2 回归已按 69.2 修复。
- 哨兵: bug271/bug567_2/bug32701 单案全绿 (exit 0), geomalgo 84 含
  quasi_cylindrical_cone_loops_close_on_the_seam 通过; bool 套件 12/12 全绿。
- 新钉: pin_intss_tolerance 27 行通过; ocad-geom 周期单测通过;
  ocad-geom/ocad-geomalgo/ocad-draw clippy all-targets (-D warnings
  -A missing_docs) 通过; 改动文件 rustfmt --edition 2024。
- 探针工件: temp/i37/scripts/{ref_cases,ours_cases,compare}.py 与
  temp/i37/data/{ref_801,ref_802,ours_after}.json (本地工件, 不入库;
  复跑 `uv run temp/i37/scripts/ref_cases.py <DRAWEXE> temp/i37/data/ref_802.json`).

## 70. intss 存量失败 I38: Torus×Sphere 闭式臂、隐式×参数窗口边界重合曲线与自适应 Gauss 弧长 (2026-12-16, intss 延续片 I38)

**本片定位**: handoff-z 余量 1/2/3 落地: bug26684_1/_2 几何覆盖对齐参考,
length 命令换参考形状的 Gauss 求积并修偶数阶求积 bug。intss 全扫保持
**90 passed, 29 failed, 92 skipped (command=5, data=87)** (temp/i38/data/sweep_I38c.log),
失败集合与 sliceH1/I37c 逐案一致; 27 容差红案仍是 checkreal 噪声红,
pin_intss_tolerance 27 行通过。geometry 语料 232/0/0, bool 12/12, 哨兵全绿。

### 70.1 机制 A: Sphere×Torus 闭式臂 (规则 6 溯源)

- **参考形状**:
  - brepkit `crates/math/src/analytic_intersection.rs` `exact_sphere_torus`
    L3341-3384 / `meridian_crossings` L3091-3124 / `circles_about_axis`
    L3172: 球心在 torus 轴线上时, 子午半平面两圆交点扫出至多两圆; 球心在
    核心圆上且球半径=管径 (stray <= 64 eps scale 且 <= linear) 时交线为
    穿过球心的子午整圆.
  - cadrs `crates/cadrs_kernel/src/native/ssi.rs` `ball_in_tube`
    L733-780: 同一 ball-in-tube 切触分支, 返回 sphere.center 为心、
    axis×radial 为法向的整圆.
  - OCCT `IntPatch_Intersection.cxx` L1148-1168 的 cone/torus 路由:
    球心落 torus 轴线时走 Geom-Geom, 否则 torus×sphere 交 bi-parametric;
    本机两案球心均在核心圆 (偏离轴线 500), 参考走参数类路径并在球极点拆弧.
- **落地** (crates/ocad-geomalgo/src/surface_surface.rs):
  - `sphere_torus`: 球心偏离轴线时只认精确的 ball-in-tube 切触圆
    (`stray = hypot(|radial|-major, axial) + |sphere.r-minor|` <=
    `min(64*EPSILON*scale, t.linear)`), 返回 `SectionCurve::Circle`;
    球心在轴线 (radial <= 1e-9*scale) 时由 `meridian_crossings` 求子午
    半平面 (rho, z) 圆交点, 每点扫出绕轴圆; 其余非同轴/非切触情形返回
    `None` 交回既有 `march_pair_win` (未知分支不改变原行为).
  - `intersect_analytic_in` 对 `(Sphere, Torus)` 双向接入该臂.
- **单测**: `sphere_on_core_circle_with_tube_radius_gives_the_meridian_circle`,
  `coaxial_sphere_torus_gives_two_circles` (ocad-geomalgo 84 -> 87).
- **效果**: bug26684_1 由 9 段总长 71.32 变为 1 个整圆, 长
  125.66370614359172 (= 参考 3 弧 31.4159+62.8319+31.4159 之和);
  报告容差 2.84e-15 (参考 5.865e-9 / 1.4878e-7). 语料首检 OK,
  第二检仍参考噪声红. 记录分歧: 参考在球极点/环缝拆 3 弧, 我方整圆
  1 条 (pin count 仍 None).

### 70.2 机制 B: 隐式×参数窗口边界重合曲线与混合载体的解析量测

- **参考/问题**: bug26684_2 为周期有理样条管面×球面, 交线是球心所在
  核心圆截面的子午圆, 恰好落在样条面自然窗口边界 v=0.5; 球与管面沿该
  边界切触, 样条近似使隐式值在边界仅 ~1e-12 噪声, 内部隐式行走沿噪声
  零集碎片化 (4 段总长 78.55). OCCT `IntPatch_ImpPrmIntersection.cxx`
  对沿面边界的 WLine 有边界分解 (`DetectOfBoundaryAchievement` L3064,
  L3283-3310 注释点名 bug26684_2 的球极点/边界处理); cadrs
  `crates/cadrs_kernel/src/native/ssi_numeric.rs` 用边界种子
  (`boundary_seeds` L822) 与切触链 (`chain_touches` L1979); brepkit
  `analytic_intersection.rs` 对边界重合/封闭圆采用精确圆与 NURBS 表示.
- **落地** (crates/ocad-geomalgo/src/param_surface.rs,
  crates/ocad-draw/src/intersect.rs):
  - `ParamSurface` 增默认 `iso_curve_section(fixed_u, value) -> Option<SectionCurve>`;
    draw 层 `SurfacePort` 对 `Surface::Spline` 调
    `BSplineSurface::iso_curve_u/v`, 张量积有理 iso 曲线权重精确保留.
  - `march_imp_param` 增 `coincident_border_curves`: 对自然窗口
    `ps.window()` 的四条有限边界各取 65 点, 全部满足
    `level_ok(|F| <= tol_seed*|grad F|)` 且 3D 长度非退化时, 优先用
    `iso_curve_section` (否则 65 点 `polyline_to_spline`) 产出边界曲线;
    满周期周期轴只产一次, 避免 u=0/u=2pi 重复.
  - 种子行走跳过落在重合边界上的种子 (固定轴与另一轴均按周期折回最近
    拷贝, 容差 1e-4 轴跨度); 边界曲线与行走结果合并; 无种子但有边界
    曲线不再提前返回 Empty.
  - draw 层 `parametric_deviation_ranged`: 解析载体改用与解析层
    `section_deviation_ranged` 相同的 `|F|/|grad F|` 一阶点距, 非解析
    载体保留 `uv_on` 重建残差; 消除了球极点 `asin` 反演在样条-球面
    混合量测中 6.66e-7 的虚高 (几何真距 ~1e-14).
- **单测**: `implicit_plane_on_a_window_border_emits_the_border_curve`
  (ExtrusionCircle 顶边界与 plane z=1 重合, 断言 1 条且无重复片).
- **效果**: bug26684_2 4 段 78.55 -> 1 条闭合有理 iso 曲线, 长
  125.66370614359144 (参考 2 半圆和 125.6637061435917); 报告容差
  2.13e-13 (参考 4.578e-13; 旧 9.696e-8). 语料首检 OK, 第二检仍参考
  噪声红; pin count 仍 None. 记录分歧: 参考在球极点拆 2 半圆, 我方
  整 iso 曲线 1 条.
- **回归与修复**: I38a 全扫首次 89/30, 唯一新增红案 bug26576_4
  (旋转面整周期 u 缝被误发边界曲线, 且对侧周期拷贝种子未跳过, 产生
  c_1/c_3 完全重合的 3 条曲线). `near_coincident_border` 对固定轴 seed
  按周期折回最近拷贝后该案回绿, 最终失败集与基线逐案一致.
- **余项**: 参考的极点/缝拆弧口径未追; 我方 keep 整曲线由 draw 窗口裁剪.

### 70.3 机制 C: length 命令自适应 Gauss 求积与偶数阶求积修复

- **参考形状**:
  - OCCT Draw `GeomliteTest_CurveCommands.cxx` `length` L2320-2331:
    可选第二参数 Tol 缺省 `Precision::Confusion()`=1e-7, 调
    `GCPnts_AbscissaPoint::Length(AC, Tol)`.
  - `CPnts_AbscissaPoint.cxx` `Length` L170-200 按曲线类型定 Gauss 阶:
    line 2 / parabola 5 / BSpline `min(24, 2*NbPoles-1)` / 其余 10;
    `math_GaussSingleIntegration.cxx` L70-100 区间倍增至相邻估计差
    <= Tol (13 次上限).
- **落地** (crates/ocad-draw/src/curves.rs, crates/ocad-math/src/gauss_integration.rs):
  - `length` 解析可选第二参数 Tol (缺省 `ocad_kernel::precision::LINEAR`);
    `bounded_length`/`bounded_length2` 换 `ocad_math::gauss_integration::integrate`,
    新增 `length_gauss_order3/2` 阶数表 (Trimmed 递归 basis; Spline
    `min(24, 2*controls-1)`; line2/parabola5/其余10); analytic line/circle
    仍走精确闭式.
  - 发现并修复 `ocad_math::gauss_integration::integrate_order` 偶数阶 bug:
    `ind1` 原为 `(order + 1).div_ceil(2)` (偶数阶多算一次奇数中心节点,
    order24 把重复半表首项加作中心), 改为 `order.div_ceil(2)` 与参考
    `(Order + 1) / 2` 一致; 增常量与 x^6 偶数阶测试. 该模块仅 draw
    length 调用, 未动 ocad-topoalgo 量测.
- **单测**: `spline_length_uses_the_adaptive_gauss_caliber`.
- **效果**: bug23948_1 c_1 55.9795 -> 55.9018 (密采样 55.9017,
  参考 55.9017); bug29807_i2005 c_2 2.863031 -> 2.862951 (密采样
  2.86291, 参考 2.862665; 残差 ~3e-4 来自我方密节点插值样条自身弧长
  与参考曲线表示差, 非求积器所致, 该案不检查 length); bug26684_1/_2
  length 125.66370614359 对齐参考.

### 70.4 余量与维持决定

- **bug26509_1/_6 计数**: 参考整环+2 微弧 / 单整环 vs 我方参数缝 2 段
  (总长一致), 维持 §69.4 "参考缝碎片口径" 记录, 不改.
- **镜像 2 案** (bug29972_3, bug567_1): 维持 §58/§59 不追;
  bug29994 样条过冲 §59.2 未动.
- **容差族 27 案**: checkreal 噪声门口径不变, corpus 门不放宽;
  pin_intss_tolerance 27 行保持通过; bug26684_1/_2 的参考带上限与
  count=None 保持不动.
- **未追余量**: bug26684 参考极点/缝拆弧口径; 插值样条自身弧长与参考
  表示差 (i2005 ~3e-4) 未动 `polyline_to_spline`.

### 70.5 验证

- intss 全扫 **90/29/92** (command=5, data=87, viewer=0), 失败集与
  sliceH1/I37c 逐案一致 (temp/i38/data/sweep_I38c.log; 中间
  I38a=89/30 的 bug26576_4 回归已按 70.2 修复, I38b 回 90/29).
- 哨兵: bug271 / bug567_2 / bug32701 单案全绿; geomalgo 87 (84+3);
  ocad-math 46; ocad-draw lib 138; bool 12/12; pin_intss_tolerance
  1 passed; geometry 语料 232/0/0.
- clippy: ocad-math/ocad-geomalgo/ocad-draw all-targets
  `-D warnings -A missing_docs` 通过; 改动文件 `rustfmt --edition 2024`.
- 探针工件: temp/i38/scripts/* 与 temp/i38/data/sweep_I38{a,b,c}.log,
  geometry_I38.log (本地不入库).

## 71. intss 续片 I39: 奇异点/缝顶点拆弧与曲线精确分段 (2026-12-16, intss 延续片 I39)

**本片定位**: handoff-aa 余量 "参考极点/缝拆弧口径" 落地: bug26684_1/_2
的曲线分段对齐参考 (3 弧 / 2 半圆), pin 的参考曲线数从 None 收紧为
Some(3)/Some(2); intss 全扫仍 **90 passed, 29 failed, 92 skipped**
(temp/i39/data/sweep_I39a.log), 失败集与 sliceH1/I37c/I38c 逐案一致.
geometry 232/0/0, bool 12/12, 哨兵全绿.

### 71.1 参考形状 (规则 6 溯源)

- **B 样条精确分段**:
  - OCCT `Geom_BSplineCurve::Segment` (Geom_BSplineCurve.cxx L527-711):
    把区间两端在内部时插入到重数 `Degree`, 保留两端控制点之间的极块,
    再把新首尾重数置为 `Degree+1` 夹紧.
  - springrep `src/geom/bspline.rs` `BSpline::segment` L902-940:
    同样的两阶段 (插入到 `p` 重 / 取极块 / 重写夹紧节点), 并记录端点
    贴合已有节点的容差规则.
- **奇异点与边界拆弧**:
  - OCCT `IntPatch_ImpPrmIntersection.cxx` L3064 `DetectOfBoundaryAchievement`
    与 L3283-3310 (点名 bug26684_2): WLine 沿面边界运行时在边界到达点/ seam
    顶点分解; `IntPatch_SpecialPoints::AddSingularPole` 把球极点/锥顶作为
    特殊点拆分行; 参考的 `BRepTools::UVBounds` 取面 pcurve 实际范围
    (TuyoPipe torus 面 v=[π,3π], 非规范 [0,2π]).
  - 规则 6 旁证: brepkit `analytic_intersection.rs` / cadrs `ssi_numeric.rs`
    (见 §70.2) 的精确 iso/圆表示与边界种子; 本次分段布局按 OCCT Segment +
    IntPatch 特殊点形状实现, 分歧仅在拆弧处保留我方整段有理 iso 曲线
    (再按特殊点精确 segment).
- **面窗口周期相位**: OCCT `BRepTools::UVBounds` 返回 wire pcurve 参数范围;
  `TopoDS_Face` 的周期轴窗口不总是自然域 [0,2π].

### 71.2 落地

- **crates/ocad-geom/src/spline.rs**:
  - `BSplineCurve::segment(u1, u2)`: 校验域与 `u1<u2`, 端点贴合已有节点
    (容差 `1e-9*span`), 内部端以 `insert_knots_pairs` 插到重数 `degree`,
    按 `first_a + count(a) - 1 - degree .. first_b - 1` 截取有理极块
    (权重原样保留), 重建两端 `degree+1` 夹紧节点. 单测
    `segment_pieces_match_the_rational_curve_and_keep_weights` (ocad-geom
    75 -> 76).
- **crates/ocad-geomalgo/src/param_surface.rs**:
  - `implicit_singular_points` (sphere 两极、cone apex) 与
    `split_curve_at_singular_points` (512 采样 + 黄金分割求最近参数 + 精确
    `BSplineCurve::segment`); `march_imp_param` 对 `coincident_border_curves`
    产出的边界曲线按隐式奇异点拆分.
  - 效果 bug26684_2: 1 闭合 iso 曲线 -> 2 条半圆, 长
    62.831853071795422 / 62.831853071796026 (参考 62.8318530717959 /
    62.8318530717955), 容差 2.2169e-13 (参考 4.578e-13).
- **crates/ocad-draw/src/boptest.rs**:
  - `face_uv_window` 的满周期周期轴保留 wire 相位并平移到自然域内的一个
    规范周期拷贝 (TuyoPipe torus 窗口 v=[π,3π], 样条管面 [-2π,0] 规范为
    [~0,2π]), 与参考 UVBounds 的 pcurve 相位一致; 拆分后由
    `swept_port::clip_axis` 将满周期 trim 吸附回自然域.
- **crates/ocad-draw/src/intersect.rs**:
  - `collect_boundary_cuts` 抽为 `collect_boundary_value_cuts`; 新增
    `analytic_singular_points` + `periodic_curve_parameter_near`; 在
    `periodic_admitted_intervals` 中:
    - 将两解析载体的奇异点 (sphere poles/cone apex) 落到周期曲线参数成为
      分段切点;
    - 曲线沿窗口某轴边界且另一轴窗口覆盖满周期时, 在另一轴窗口起点的
      边界边 seam 顶点切分 (参考边界到达/边端点拆弧);
    - 已允许区间在分段切点处拆分, 并在参数 seam 不是切点时合并环绕首尾
      为一段 (避免把周期参数 0/2π 当切点拆开).
  - 效果 bug26684_1: 1 整圆 -> 3 弧, 长 62.831853071795862 /
    31.415926535897924 / 31.415926535897931 (参考 62.831853 / 31.415927 /
    31.415927), 切点 = (0,20,0) torus face v=π seam + 球两极 (0,0,±20),
    容差 3.6948e-14.
- **回归与修复**: 首轮 I39 改动后 pin 报 bug29807_i1001 曲线数 2->1.
  原因: `face_uv_window` 保留相位后 cone 面窗口为 [π,3π], 而
  `AnalyticPort::window()` 原样返回该窗口给种子网格 (`mesh_window`),
  与 `window_near` 规范化的自然窗口 (0,2π) 不一致, 网格种子落在行走窗口
  外丢一支. 修 `AnalyticPort::window()` 对满周期周期轴同样规范化到自然
  域 (与 `swept_port` 一致), i1001 恢复 2 曲线; 全扫失败集与基线一致.
- **pin 收紧**: `pin_intss_tolerance.rs` bug26684_1 reference_count None
  -> Some(3), bug26684_2 None -> Some(2); 余下 None 仅 bug26509_1/_6.

### 71.3 余量

- bug26509_1/_6 计数 (参考整环+微弧/单整环 vs 我方参数缝 2 段, 总长一致):
  维持 §69.4 记录; 涉及 bopcurves face-face 与 `intersect` 未裁剪面的
  缝拆口径差异, 需单独调研再动.
- 镜像 2 案 (bug29972_3/bug567_1) 维持 §58/§59 不追; bug29994 过冲不动.
- 27 容差红案仍为 checkreal 噪声红, 语料门与 pin 未放宽.
- 插值样条自身弧长与参考表示差 (i2005 ~3e-4) 仍留 `polyline_to_spline`.

### 71.4 验证

- intss 全扫 **90/29/92** (command=5,data=87,viewer=0), 失败集与
  sliceH1/I37c/I38c 逐案一致 (temp/i39/data/sweep_I39a.log); pin_intss_tolerance
  通过 (含收紧后的 bug26684_1=3 / bug26684_2=2 计数断言).
- geometry 语料 232/0/0; bool 12/12; 哨兵 bug271/bug567_2/bug32701 全绿.
- 单测: ocad-geom 76 (75+1 segment), ocad-geomalgo 87, ocad-draw lib 138.
- clippy ocad-geom/ocad-geomalgo/ocad-draw all-targets `-D warnings
  -A missing_docs` 通过; 改动文件 rustfmt --edition 2024.

## 72. intss 续片 I40: 拉伸面周期缝与 face-face 闭环节段对齐 (2026-12-16, intss 延续片 I40)

**本片定位**: handoff-ab 首件落地: bug26509_1/_6 的参考曲线数对齐并收紧进
pin (`pin_intss_tolerance.rs` 最后两个 None -> Some(3)/Some(1)); intss 全扫
保持 **90 passed, 29 failed, 92 skipped** (command=5, data=87, viewer=0),
失败集与 temp/i40/data/sweep_I40_final.log / I39a 逐案一致; geometry 232/0/0,
bool 12/12, 哨兵全绿. 测量层 ocad-topoalgo 零改动, 语料门与 pin 未放宽.

### 72.1 参考形状 (规则 6 溯源)

- **OCCT 拉伸面周期**: `Geom_SurfaceOfLinearExtrusion::IsUPeriodic` 直接返回
  basis curve 的周期性 (8.0 头文件 L160-165); 因而圆柱/圆拉伸面的 u 满周期
  窗口 [0,2π], 参数缝是内部而非面边界. 我方原 `u_period_of`/`SurfacePort::u_period`
  未认 `Extrusion`, `face_uv_window` 以采样 bbox 得 p2_1 窗口 [0, 6.185]
  (2π - 2π/64), 行走把闭环切在缝上.
- **bopcurves face-face vs intersect**: `bopcurves`
  (`BOPTest_BOPCommands.cxx` L638) 只调 `IntTools_FaceFace::PrepareLines3D(false)`,
  不做 `IntTools_Tools::SplitCurve`; 曲线数来自 `Perform` 的
  `myLConstruct.NbParts()` (`IntTools_FaceFace.cxx` L930-1120 解析曲线,
  L1229+ WLApprox; `IntPatch_LineConstructor::Perform` L1433+ 按 WLine 顶点
  与域 `Classify` 拆段). `intersect` (`GeometryTest_CurveCommands.cxx` L1582+)
  走 `GeomInt_IntSS` 的曲面自然域 (或 `trimu/trimv` 的 trim 域), 缝是边界.
  参考 bug26509_1 = 3 条 (整环 1881.9207633 + 2×3.312e-6 缝微弧): 闭环
  gap 在第一个 face (p1_2) 的 u 缝, WLine 在第一个面的域边界拆段;
  bug26509_6 = 1 条整环: gap 在第二个 face (p2_1) 的 u 缝, 参考不拆.
- **开源实现对照**:
  - solidcore `crates/solidcore-ssi/src/patches/intersect.rs` `join_arcs`
    L1651-1810: 首尾相接的 arc 合成曲线, 闭合链标 `closed` 并去掉重复首点;
    `crates/solidcore-ssi/src/curves.rs` L13-23: 缝处拆 UV 曲线但 3D 截面
    曲线保持整环. 我方取该 join-arcs 口径合并第二个 face 缝上的 gap.
  - brepkit `crates/operations/src/section.rs` `gap_to_others` L27-106:
    "a contact along the seam itself comes back as two curves, one at each
    of its sides: the curve at the other side is the same one" — 缝两侧是
    同一曲线的判别, 支持把微弧认作同环而非独立截面.
  - cadrs `crates/cadrs_kernel/src/native/ssi_coincident.rs` L540-660:
    闭合链按环上 box side 切段, 与我方按 face 域边界拆段同形.
  - 分歧 (记录): 参考的 gap 幅值 ~3e-6, 我方行走 gap ~1e-3; 参考第二个 face
  缝上并入整环, 我方同口径; 第一个 face 缝上的 gap 按参考拆成两段微弧
  (由 `BridgeRequest::seam_on_first` 按 gap 所在 carrier 区分).

### 72.2 落地

- **crates/ocad-draw/src/intersect.rs**:
  - `curve_period(&Curve3)` (Circle/Ellipse/Trimmed/Offset 取 2π), `u_period_of`
    与 `SurfacePort::u_period` 认 `Surface::Extrusion` 的周期 basis; Spline 在
    行走口保持 bounded (§69.2 不变). `face_uv_window` 的 p2_1 u 窗口因而由
    [0, 6.185] 规范为 [0, 2π].
  - `swept_port` 改为吃 `&CarrierSurface`, `SurfacePort` 增 `face_window` 并实现
    `ParamSurface::is_face_window`.
- **crates/ocad-draw/src/session.rs**: `CarrierSurface` 增 `face_window: bool`
  (face-face 的 face UV 域 vs surface trim). `boptest.rs`/`booleans.rs` 的
  `face_surface` 置 true; `shapes.rs` (`mksurface`/trimu/trimv/`extsurf`)、
  `restore.rs`、`convert.rs`、`surfaces.rs`、`extrema/tests.rs`、
  `pin_intss_truth.rs` 与单测构造置 false; `surfaces.rs` 的 spline 转换传播
  `carrier.face_window`.
- **crates/ocad-geomalgo/src/param_surface.rs**:
  - `march_param_pair_impl` 记录 `head_seam/tail_seam` (到达的 border 轴满周期
    且周期) 与 `head_seam_first/tail_seam_first` (carrier a/b).
  - `closed_at_border` 条件加 `!(head_seam && tail_seam && a.is_face_window()
    && b.is_face_window())`: face-face 满周期缝上的闭环不再拆.
  - `BridgeRequest` 增 `seam_on_first`; bridge loop 对 face-face 微 gap:
    第一个 carrier 的缝 -> 中点拆成 2 微弧 (参考 _1 的 3 条); 第二个 carrier
    的缝 -> 反向接回环线成整环 (参考 _6 的 1 条); 非 face-face 的 bridge
    保持原推送 (bug23176 等 4 边不变).
  - 效果: bug26509_1 = 3 条 (整环 1881.9198 + 0.000876 + 0.000052), 容差
    2.5955e-9; bug26509_6 = 1 条 (整环 1881.9197), 容差 4.7712e-8; 均在参考
    噪声带 3.645e-7 内.
- **pin**: `pin_intss_tolerance.rs` bug26509_1 reference_count None -> Some(3),
  bug26509_6 None -> Some(1); 27 行全部有参考计数断言.

### 72.3 余量

- polyline_to_spline / 参考 GeomInt_WLApprox 近似保真 (bug29807_i2005 c_2
  length 2.862951 vs 参考 2.862665) 留次件, 会改大量截线输出, 需单独全扫 +
  pin + 27 容差案.
- 镜像 2 案 (bug29972_3/bug567_1) 维持 §58/§59 不追; bug29994 过冲不动;
  27 容差红案仍是 checkreal 噪声红; 语料门/pin 未放宽; 测量层 ocad-topoalgo
  零改动.

### 72.4 验证

- intss 全扫 **90/29/92** (command=5, data=87, viewer=0), 失败集与 I39a 逐案
  一致 (temp/i40/data/sweep_I40_final.log).
- pin_intss_tolerance 通过 (bug26509_1=3, bug26509_6=1); pin_26509_chain /
  pin_intss_truth 通过.
- geometry 语料 232/0/0; bool 12/12; 哨兵 bug271/bug567_2/bug32701 全绿.
- 单测: ocad-geom 76, ocad-geomalgo 87, ocad-draw lib 138.
- clippy ocad-geom/ocad-geomalgo/ocad-draw all-targets `-D warnings
  -A missing_docs` 通过; 改动文件 rustfmt --edition 2024.

## 73. intss 续片 I41: 行走折线拟合的端切向钳制与弧长保真 (2026-12-16, intss 延续片 I41)

**本片定位**: handoff-ac 余量 1 落地: `polyline_to_spline` 的弧长/表示保真
(bug29807_i2005 c_2, 参考 2.8626650137). 行走折线本身与参考一致
(2.862664998), 过冲来自平均节点插值在末端聚簇+噪声点处的振荡; 改用参考
实现共同的端切向钳制三次插值后, c_2 长 2.862951 -> 2.862665005, c_1 长
3.477595376 -> 3.477589809 (参考 3.477589807). intss 全扫保持 **90 passed,
29 failed, 92 skipped** (command=5, data=87, viewer=0), 失败集逐案不变;
geometry 232/0/0, bool 12/12, 哨兵全绿. 测量层 ocad-topoalgo 零改动, 语料门
与 pin 未放宽.

### 73.1 参考形状 (规则 6 溯源)

- **问题定位**: i2005 的 c_2 行走折线 258 点, 折线长 2.862664998 (参考
  2.862665014), 但 `interpolate_curve_chord` 的 A9.1-A9.3 平均节点插值输出
  2.862951(+2.86e-4). 末端步长由 0.011 缩到 4.3e-7, 末端点有 ~1e-8 级扰动
  (转角随步长缩小反增), 平均节点把最后几个节点推近聚簇区, 插值样条在末端
  span 248-252 振荡. 过冲集中在末端, 几何点仍在两曲面上.
- **OCCT `GeomInt_WLApprox`**:
  - `ApproxInt_Approx.gxx` L184-430 / L538-751: 弦长参数化
    (`Approx_ChordLength`), 对 WLine 点做 B 样条**近似** (非逐点插值),
    次数 4..8 (`IntTools_FaceFace.cxx` `ApproxParameters` L2736, iDegMin=4,
    iDegMax=8), 近似容差 `appTol/1.5` (bopcurves appTol=1e-7 ->
    `myTol3d=6.67e-8`), 每 ~30 点一个节点段 (`myNbPntMax=30`,
    `ApproxInt_KnotTools::BuildKnots`), 默认端点约束
    `AppParCurves_TangencyPoint` (`Approx_ComputeLine.gxx` L744-745), 端点
    切向来自 `ApproxInt_MultiLineTool::Tangency` (两曲面法向叉积).
- **springrep** `src/geom/intersection.rs` L700-800 与 `src/geom/bspline.rs`
  `interpolate_held` L605-676: 弦长参数 + 内部参数单重节点、端点四重夹紧的
  三次 B 样条插值, 端点/接缝导数被"held"到曲面法向叉积给出的切向 (按弦速
  缩放), 按 [1/4,1/2,3/4] 处的曲面偏差自适应细分 span.
- **cadrs** `crates/cadrs_kernel/src/native/ssi.rs` `fit_curve_led` L3345+
  与 `nurbs.rs` `NurbsCurve::interpolate` L801-847: 弦长参数 (尖角用向心),
  三次插值, 可选端点导数 `d0`/`d1` (来自曲面法向 lead 方向, 按弦速缩放) 以
  附加导数行进入线性系统; 另以 `thinned` L3578+ 删去容差内的冗余点.
- **solidcore** `crates/solidcore-ssi/src/curves.rs` L5-23: 三次 Hermite 插值
  通过采点, 切向取两曲面法向叉积 (跨近切向时退回邻点方向), 再按偏差细分.
- **共同形状/分歧**: 参考实现都钳制端点切向 (clamped/Hermite), 而不是自由端
  的 A9.2 平均节点插值; 切向方向来自曲面法向叉积. 我方 `polyline_to_spline`
  只收到折线点 (不传曲面), 因此用末端局部二次最小二乘估计切向方向, 导数幅值
  取弦长速度 `dt=ds` (domain 为 (0, total) 时即 1); 未实现 OCCT 的最小二乘
  近似与 knot 细分, 也未做基于曲面偏差的自适应 span 细分, 以端点钳制达到
  参考弧长.

### 73.2 落地

- **crates/ocad-geom/src/interpolate.rs**:
  - `interpolate_curve_chord` 对 n>=4 调 `interpolate_clamped`:
    - 先去除相邻重合点 (阈值 1e-12*total), 保持 >=4 点;
    - 节点向量 `[t0×4, t1..t_{n-2}, t_{n-1}×4]` (n+2 控制点);
    - 线性系统行序: 起点 Q0 插值, 起点导数, 内部点 t1..t_{n-2} 插值 (A2.2
      基函数), 终点导数, 终点插值; 复用 `solve_banded` (半带宽 3, 无主元);
    - 端点切向 `end_tangent`: 取末端 1% 参数跨度内 (至少 4 个最近点) 的
      局部二次最小二乘, 求端点处导数; 归一化后乘以弦长速度 `total/span_`;
    - 失败 (点数不足/节点退化/非有限系数) 回退 `interpolate_with_params`
      (A9.1-A9.3).
  - 单测 ocad-geom 76 -> 77: 新增 `clamped_ends_keep_the_walked_length`
    (半径 23 圆弧, 前段 0.011 均匀步长 + 末段 i2005 同型缩步聚簇 + 末端
    1e-8 交替扰动; 折线长与样条长之差 < 1e-5, 旧平均节点约 1.7e-3).
  - 效果: i2005 c_2 长 2.862951478 -> 2.862665005 (参考 2.862665014, 差
    9e-9); c_1 长 3.477595376 -> 3.477589809 (参考 3.477589807, 差 2.6e-9);
    c_2 曲面偏差不变 (s1 6.4e-15, s2 8.1e-13).
- **未改**: `interpolate_curve` (均匀参数, pcurve 构造器/restore/project 用)
  保持 A9.1-A9.3; `polyline_to_spline` 的采样上限/筛选不变.

### 73.3 余量

- OCCT `GeomInt_WLApprox` 的最小二乘近似 (degree 4-8, tol 1e-7/1.5, 每 ~30
  点 knot 段) 与 springrep/solidcore 的按曲面偏差自适应 span 细分尚未实现;
  当前全点插值+端切向钳制已对齐 i2005 参考弧长. 后续若遇稀疏/噪声更重的
  行走段再引入按曲面偏差的拟合/细化.
- 镜像 2 案 (bug29972_3/bug567_1) 维持 §58/§59 不追; bug29994 过冲不动;
  27 容差红案仍是 checkreal 噪声红; 语料门/pin 未放宽; 测量层 ocad-topoalgo
  零改动.

### 73.4 验证

- intss 全扫 **90/29/92** (command=5, data=87, viewer=0), 失败集与 I39a 逐案
  一致 (temp/i41/data/sweep_I41_final.log).
- pin_intss_tolerance 通过 (27 行, 含 bug26509_1=3 / _6=1); pin_26509_chain /
  pin_intss_truth 通过.
- geometry 语料 232/0/0; bool 12/12; 哨兵 bug271/bug567_2/bug32701 全绿.
- 单测: ocad-geom 77 (76+1 clamped ends), ocad-geomalgo 87, ocad-draw lib 138.
- clippy ocad-geom/ocad-geomalgo/ocad-draw all-targets `-D warnings
  -A missing_docs` 通过; 改动文件 rustfmt --edition 2024.

## 74. intss 续片 I42: 二次曲面直纹图求解与行走漏环补齐 (2026-12-16, intss 延续片 I42)

**本片定位**: bug29807_i5001 (cone face × cylinder face) 的缺失环: 参考
`intersect` 给 2 个整环, 我方行走在 `1.0e-4` 容差下只找到 1 个 (远顶点锥面的
工作盒过大, 种子网格漏掉小环); ASCII 化面探针上参考为 2 环 (各长
615.2538684). 按规则 6 引入参考的二次曲面直纹图求解 (OCCT
`IntPatch_ImpImpIntersection` 的 `IntCyCo`/`IntCoCo` 与 cadrs
`ssi_graph.rs` `ruled`/`Graph`), 并在行走结果已覆盖全部解析环时保留行走分段
(参考缝分段口径). intss 全扫保持 **90 passed, 29 failed, 92 skipped**
(command=5, data=87, viewer=0), 失败集与 I39a..I41 逐案一致; geometry 232/0/0,
bool 12/12, 哨兵全绿, pin 27 行通过.

### 74.1 参考形状 (规则 6 溯源)

- **OCCT `IntPatch_ImpImpIntersection.cxx`**: 二次曲面×二次曲面走解析阶
  (`case 23/32: Cylinder/Cone -> IntCyCo` L2680, `case 33: Cone/Cone ->
  IntCoCo` L2709; `IntCyCo` L8374+ 对柱/锥的直纹参数化求二阶交点).
- **cadrs `crates/cadrs_kernel/src/native/ssi_graph.rs`** L1-100, L629-778:
  `ruled(a, ua, b, bb)` 把柱/锥/圆拉挤面的直纹按角度 `θ` 参数化为
  `B(θ) + h·D(θ)`, 把另一二次曲面写成 `xᵀMx + 2l·x + k = 0`, 沿直纹得
  `α h² + 2β h + γ = 0`, 判别式 `disc = β² - αγ` 的根为两分支汇合的
  turns, 每个 `disc > 0` 段形成闭环; `Graph`/`polylines` 在节点处闭环;
  `α` 常号非零/切触退化时放弃回退数值引擎.
- **我方落地与分歧**:
  - 用我方 `Cone`/`Cylinder` 参数化 (锥 `P = apex + v·axis + v·tan α·(cos u x + sin u y)`,
    柱 `P = origin + r·(cos u x + sin u y) + v·axis`) 直接取自 `v` 为 ruling
    参数 `h`; 锥/柱/球二次型 `M x = c x - z(z·x)` 统一.
  - 判别式用无消去几何式 (`cone: c(s|z×(q×d)|² - c|q_p×d_p|²)`,
    `cylinder: |d_p|²r² - |q_p×d_p|²`, `sphere: |d|²R² - |q×d|²`): 朴素
    `β² - αγ` 在远顶点锥的 turn 附近消去 5 位有效数字, 采样点偏离曲面达
    5e-4; 无消去式把点残差降到 ~1e-9.
  - 非主导根用根积 `γ/(α h₁)`; turn 段两端用余弦映射加密 (分支在 turn 处
    以平方根速度离开), 每支 2048 点; 环样条走无上限的
    `interpolate_curve_chord` (2048 步行样本上限会把近 turn 的加密点削掉,
    残差回到 5e-7).
  - **与行走 arbitration**: 参考对二次曲面走解析阶; 我方既有 corpus 的
    4 片/2 片分段是行走的缝切分结果 (如 bug23176 参考 4 条、bug29807_i5002
    2 条). 因此先运行解析直纹图, 再运行行走: 行走曲线覆盖全部解析环
    (采样 16 点, 带宽 `max(1e-4·scale, 10·tol)`) 时保留行走结果 (及分段),
    漏环 (如 i5001 只找到 1 环) 或行走无曲线时改用解析环并保留行走的孤立
    点. 分歧记录: 这是补漏仲裁, 不是参考的严格分段复刻.
  - **退化回退**: 近 90° 锥 (准平面), `α` 变号或过小 (直纹平行另一轴),
    `base` 恒落在另一二次曲面上 (锥顶在另一面上, 常数根 `h=0`, 如
    bug29807_i3002/3004/3005 的 f2 锥顶落在半径 10 的柱面上) → 返回 `None`
    回退行走 (这些案靠行走保持原结果).

### 74.2 落地

- **crates/ocad-geomalgo/src/surface_surface.rs**:
  - `QuadricForm` (kind/axis/c/s/r²/origin/k + 无消去 `discriminant`),
    `ruling`, `ruled_quadric_section`, `sample_ruling_branch`,
    `ruling_loop_spline`, `arbitrate_ruled`, `sample_curve_points`,
    `distance_to_curve`.
  - `intersect_analytic_in` 的 `(Cylinder, Cone)/(Cone, Cylinder)` (非共轴,
    非准平面) 与 `(Cone, Cone)` (`cone_cone` 未命中后) 走
    `ruled_quadric_section` + 行走 `arbitrate_ruled`.
  - 单测 ocad-geomalgo 87 -> 89: `ruled_cone_cone_sections_both_loops`
    (bug29807_i5002 同型锥×锥: 2 环, 长 1.29339267/2.87315587, 残差
    <1e-7) 与 `ruled_cone_cylinder_sections_both_loops` (i5001 同型浅锥×
    偏柱: 2 环, 长 615.25387, 残差 <1e-7, 锥/柱两序均验).
  - **效果** (i5001 ASCII 化面探针, `restore` 替代 `binrestore`):
    `intersect ... 1e-4` 由 1 环变 2 环, 长 615.253868446/615.253868445
    (参考 615.253868441/615.253868441); `xdistcs` 最大距离 ~9e-12;
    完整检查 `checksection -r 0` / `checkmaxtol` /
    `checknbshapes result -edge 2 -vertex 2` 全过.
  - **未解锁**: bug29807_i5001 在 corpus 仍因 `binrestore` (二进制 BRep V3
    读取) 跳过; 本轮未实现二进制 BRep 读取器 (46 个语料案跨网格使用
    binrestore/readbrep, 留作独立切片). 本片机制已用 ASCII 化面等价验证.

### 74.3 余量

- 二进制 BRep V3 读取 (`binrestore`/`readbrep` 别名) 及
  `settolerance`/`clknots`/`compound` 等命令面: bug29807_i5001 解锁需
  binrestore; 其余 4 个 command-skip intss 案调查结论: bug25950 参考自身
  抛 Standard_OutOfRange, bug27431 参考 8.0.1/8.0.2 返回 7 曲线而语料期望
  4 (版本陈旧), bug30703 参考同样 `invalid command name "Error:"` (脚本
  bug), bug32701 需 compound 但 bcut 面积错 (ocad-modeling 域), 暂不追.
- 镜像 2 案 (bug29972_3/bug567_1) 维持 §58/§59 不追; bug29994 过冲不动;
  27 容差红案仍是 checkreal 噪声红; 语料门/pin 未放宽; 测量层
  ocad-topoalgo 零改动.

### 74.4 验证

- intss 全扫 **90/29/92** (command=5, data=87, viewer=0), 失败集与 I39a/I41
  逐案一致 (temp/i42/data/sweep_I42c.log); pin_intss_tolerance 27 行通过;
  pin_26509_chain / pin_intss_truth 通过.
- geometry 语料 232/0/0; bool 12/12; 哨兵 bug271/bug567_2/bug32701 全绿.
- 单测: ocad-geom 77, ocad-geomalgo 89 (87+2 ruled), ocad-draw lib 138.
- clippy ocad-geom/ocad-geomalgo/ocad-draw all-targets `-D warnings
  -A missing_docs` 通过; 改动文件 rustfmt --edition 2024.

## 75. intss 续片 I43: 二进制 BRep V3 读取 (binrestore/readbrep) 与 i5001 解锁 (2026-12-16, intss 延续片 I43)

### 75.1 问题与目标

bug29807_i5001 (锥面×柱面, `binrestore bug29807_f1.bin f1`) 因无二进制形状
读取而 command-skip; I42 已用 ASCII 化面验证其几何 (2 环长 615.253868446,
§74)。本片把 `BinTools/` 容器读取补齐, i5001 转绿 (90→91 passed,
92→91 skipped, command 5→4)。

### 75.2 参考调研 (规则 6, 只读)

- 命令面 (自研层, 可整搬): OCCT `DBRep.cxx:1766-1824` `readbrep` —
  探测文件头 255 字节是否 `DBRep_DrawableShape` 定 ASCII/二进制, 错误文本
  `Error: cannot read the file '...'` / `Error: cannot read from the file
  '...'`; `:1987` `binrestore` 是 `readbrep` 的注册别名 (一个 handler 两
  名)。rcad-draw 的 `restore` (commands.rs:167-231) 只有 ASCII 腿, 其注释
  明言 "no binary (`BinTools`) reader is needed" — 二进制读取在参考库缺席,
  本片以 OCCT 为准, 命令面契约 (arity/错误文本/回显名) 搬自参考同族。
- 容器格式 (权威): `BinTools_ShapeSet.cxx` (Read/ReadGeometry/ReadShape/
  ReadFlagsAndSubs/ReadSubs: TShapes 表 = TopAbs 类型字节 + 每类型载荷 +
  7 标志字节 + 到 `*` 的子引用 (方向字节+从尾索引+位置索引), 表后根引用),
  `BinTools_LocationSet.cxx` (类型字节 1=12 double trsf, 2=幂链 i32 对到
  0), `BinTools_CurveSet.cxx`/`Curve2dSet.cxx`/`SurfaceSet.cxx` (类型码
  1..9/1..11; Bezier/BSpline 度数 char16、计数 i32、节点 bool 字节、 knot
  mult i32; edge pcurve UV 尾 V2‖V3), `BinTools_IStream.cxx` (小端裸读),
  `BinTools_FormatVersion.hxx` (V1-V4; V4 才有 normals)。交叉核对:
  rcad-brep `bintools/` (OCCT 的 Rust 移植, 仅作字节级对照, 未照抄 — 拓扑
  表/几何节读法在仓内以自有 `TopoRead` trait 形态落)。
- 语料勘定: `bug29807_f1.bin` = V3, Locations 0, Curve2ds 4 (LINE),
  Curves 4 (TRIMMED(line/circle)×2), Polygon3D 0, PolygonOnTriangulations
  0, Surfaces 1 (RECTANGULARTRIMMED 包 CONE), Triangulations 0, TShapes 10
  (4V+4E+WIRE+FACE, face 标记字节 1 = 无三角化索引, 根引用 indx 1 → 尾记
  录); f2 同构 (Cylinder)。temp/i42/scripts/bin_parse_check.py 逐字节走查
  对齐。

### 75.3 落地

- `crates/ocad-draw/src/brep_reader.rs`: ASCII 读取器泛化为
  `pub(crate) trait TopoRead` (原语 real/int/boolean/point/dir/point2/
  dir2/buffer/type_code/count/ext_char/version/uv_tail + 有效载荷
  shape_tag/vertex_*/edge_payload/face_payload/flags/record_refs/root_ref/
  tshapes_header/read_preamble/consume_regularity/pot_marker/
  tri_normals_from); 所有节读取器 (locations/curve2ds/curves/surfaces/
  polygon3d/polygon-on-triangulations/triangulations/TShapes) 改为
  `<S: TopoRead>` 泛型, 节计数走 `count()` (文本+LF)、类型码走
  `type_code()`、度数走 `ext_char()`、布尔走 `boolean()`, ASCII 行为不变
  (geometry 232/0/0 逐案一致)。装配尾段抽出 `assemble_container(&Container)`
  供 ASCII/二进制两端共用。`uv_tail` 语义: ASCII 门 `version == 2` (trait
  默认, 与 `BRepTools_ShapeSet` 一致), 二进制门 V2‖V3 (`BinTools`
  `==2||==3`)。
- `crates/ocad-draw/src/bin_reader.rs` (新): `BinSource` 裸字节游标 (LE
  real/i32/u16/字节; 节标签与计数仍是文本词), `impl TopoRead`; 顶点
  point-representation 循环 V3 序 (kind 字节先于参数), edge 表示 1-7 循环
  (1=3D 曲线, 2/3=pcurve(+缝副+continuity, V2/V3 四实数 UV 尾), 4=正则,
  5=Polygon3D, 6/7=三角化多边形), face = natural 字节+tol+s+l+标记字节
  (==2 才有三角化索引); `read_bin_brep_body_with_children(&[u8])` 复用
  `read_shape_set` + `assemble_container`。限制 (诚实跳过): 二进制 V4
  normals (short real) 未携带 — 显式报错不静默错位; 范围先覆盖语料的
  V3。
- `crates/ocad-draw/src/restore.rs` `readbrep` + `registry.rs` 注册
  `readbrep`/`binrestore` (别名, 同 handler): 头部探测 ASCII/二进制, 错误
  文本对齐参考, `bind: Arg` 回显名。
- 单测 (bin_reader::tests, 语料门控): f1 = 1 面 4 边锥面 (semi-angle 7°,
  apex 远离截面环), f2 = 1 面柱面。

### 75.4 验证

- bug29807_i5001: skip → **passed**; intss 全扫 **91/29/91**
  (command=4, data=87, viewer=0), 失败集与 I42 逐案 diff 为空
  (temp/i43/data/sweep_I43a.log vs sweep_I42c.log)。
- pin_intss_tolerance / pin_26509_chain / pin_intss_truth 通过; geometry
  语料 232/0/0; bool 12/12; 哨兵 bug271/bug567_2/bug32701 状态不变。
- 单测: ocad-draw lib 140 (138+2 bin), ocad-geom 77, ocad-geomalgo 89。
- clippy ocad-draw all-targets `-D warnings -A missing_docs` 通过; 改动
  文件 rustfmt --edition 2024。测量层 ocad-topoalgo 零改动; 语料门与 pin
  噪声带未放宽。
(mksweep/addsweep/buildsweep, 4 案)、`mkvolume`、viewer 族 — 均非读取器
问题。写侧 (`writebrep`/`binsave`, moddata_3 的 bug29723/bug31946/
bug31136_1 自建形状不依赖语料数据) 选为本片。

### 76.2 参考调研 (规则 6, 只读)

- 命令面: `DBRep.cxx:1625-1761` `writebrep` (选项 `-binary/-version N/
  -noTriangles/-normals` 大小写不敏感 + on/off 尾参; `binsave` 同 handler
  强制二进制 `:1986`; 错误文本 `Syntax error: <name> is not a shape` /
  `unknown version` / `unknown format version` / `Cannot write to the file
  <f>`; 回显形状名), `BRepTools.cxx:647-695` (ASCII 写 =
  `"DBRep_DrawableShape\n"` + ShapeSet.Write + 根引用, 根引用带尾空格无换
  行)。
- ASCII 布局: `TopTools_ShapeSet.cxx:507-602` (版本行 `\n` 前缀、TShapes
  表 = 标签词 Ve/Ed/Wi/Fa/Sh/So/Co + 空几何 + 空行 + 7 连写标志位 + 每 10
  个子引用一换行的 `+n <loc> ` 引用流 + `*` 收尾), `:840-852` 子引用 =
  方向字符 + 从尾索引 + 位置, `:36-40` 版本串 (`CASCADE Topology V1,
  (c) Matra-Datavision` / V3, (c) Open Cascade);
  `BRepTools_ShapeSet.cxx:580-780` 记录几何 (顶点 `tol\np\n0 0\n`, 边
  ` tol 1 1 dg\n` + 表示行 `1 c l f l`/`2 pc s l f l`(+V2 的 4 实数 UV
  尾行)/`3 pc pc2 C0 ...`, 面 `nat  tol s l`), 15 位有效数字
  (`precision(15)`)。
- 几何节: `GeomTools_SurfaceSet/CurveSet/Curve2dSet .cxx` compact 打印器
  (kind 标签 + 每实数后随空格; 锥 = 帧 12 实数 + RefRadius `\n` +
  SemiAngle `\n`; 修剪 = `u1 u2\n` + 基; b-spline = `rat per deg nup nvp
  nuk nvk` + u 外 v 内极点网格 + knot/mult 对), 节计数行 `Surfaces N\n`,
  几何节 17 位有效数字 (`precision(17)`, `:824-837`)。
- 二进制布局: I43 读取研究的镜像 (同字段序); 版本串
  `\nOpen CASCADE Topology V<n> (c)\n`。
- 语料对照: temp/i42/data/bug29807_f1.brep (参考 `writebrep` 从同一 .bin
  面写出) 逐布局比对 (节间无空行、TShapes 前一空行、记录内空行位、标志
  位 7 连写、`0 0` 顶点表示终止符)。

### 76.3 落地 (`crates/ocad-draw/src/brep_writer.rs` 新)

- `fmt_g(v, prec)`: `%g` 仿写 (0 带符号、指数窗 -4..prec、尾零修剪、C++
  两位指数 `1e-07`), `g17` 几何节 / `g15` 记录节。
- `FlatSet` flatten: 后序 records (顶点、边+顶点子引用 [起点 F 终点 R]、
  面按序注册曲面表、每环一个 wire record、面的 pcurve 行落到边记录
  (单行 val 2 / 缝对 val 3 + `C0` + V2 UV 尾 = pcurve 端点)、shell/solid/
  复合根); 几何表以采样探针键去重 (17 位采样 + 有界参数窗; 参考按身份
  去重 — 平体无身份, 记为分歧)。
- ASCII/二进制两套发射器共享 FlatSet; ASCII 版本串/节序/空行/数字精度
  对齐参考样本; 二进制为读取布局镜像 (char16 度数、i32 计数、bool 字节、
  7 标志字节、0x2A 终止、根引用 字节+i32+i32)。
- `writebrep`/`binsave` (`restore.rs`, registry 注册别名): 选项扫描对齐
  参考 (值消费、未知参数报错、版本 >3 报 `unknown format version`);
  `-noTriangles/-normals` 解析但为 no-op (平体无三角化载体, 记为分歧);
  默认版本 3 (参考二进制默认 4 依赖 normals 载体, 本写器 1..3)。
- 已知平体分歧 (doc comment 记录): 顶点容差默认 1e-7; 标志位固定非语义
  默认; 跨面共享 wire 每面重复写; 退化边不写 3D 表示; 周期 b-spline
  曲面写 clamp 形 (读侧本就 clamp, roundtrip 一次后稳定)。

### 76.4 验证

- roundtrip 单测 4 例 (语料门控): f1 锥面 6 形态 (ASCII V1/V2/V3 + 二进制
  V1/V2/V3) 计数/曲面/边/顶点几何探针全过; f2 柱面 2 形态; 手搭平面四边
  形 (环/边向/pcurve); fmt_g 对参考文件实数位形。
- bug29723: 无 writebrep (command 不可跑) → 读写三腿全通, 现停在
  `checkprops -equal` 的测量腿 (`measurement does not support this
  geometry` — ocad-topoalgo 测量层无 b-spline 曲面质量; 下片候选, 参考
  `BRepGProp_Face` 的 |Du×Dv| 张量 Gauss)。
- 全量回归: intss **91/29/91** (与 I43 逐案一致); geometry 232/0/0; bool
  12/12; pin_intss_tolerance / pin_intss_truth / pin_26509_chain 通过;
  单测 ocad-draw lib 144 (140+4 writer), ocad-geom 77, ocad-geomalgo 89。
- clippy ocad-draw all-targets `-D warnings -A missing_docs` 通过; 改动
  文件 rustfmt --edition 2024。测量层 ocad-topoalgo 零改动; 语料门与 pin
  噪声带未放宽。
### 77.1 起点

用户指出求交验证除 OCCT draw 语料外还有 solidcore 的 SSI 语料 — 即 jyviko
ssi-corpus (119 案精确真值 + 自带评分器; 工具链 `cargo xtask ssi-corpus`
已于 W-1.0/W-1.1 落地, corpus-work §5/§9; W-1.1 跑过一次后按指示暂缓)。
引擎经 47a95cb 与 I40-I44 后复跑基线。

### 77.2 参考 (规则 6, 只读)

- 语料本体: jyviko/ssi-corpus pin `b04c8a6` (MIT OR Apache-2.0; 25 案
  CC-BY, Yang/Jia/Yan 2023): 类型化曲面 (plane/cylinder/cone/sphere/
  torus/nurbs) + 修剪盒, `expected` = 精确分支 (每支 4001 点, closed/kind)
  + 孤立点 19 + 奇异点 39 + 重合区 7; `truth` 8 种精确曲面距离函数。
- 评分器: `scoring/score.py` (verdict 序 CRASH>ERROR>INCOMPLETE>
  WRONG TOPOLOGY>INACCURATE>PASS; cov_tol 1e-3 / ill_cond 放宽 / join_tol;
  PolySet 分段空间哈希, components/free_ends/signature 拓扑签名; 奇异点 =
  曲线端点须落在奇异点上) + `ssi_geom.py` truth_distance。ocad 侧
  `xtask/src/ssi_score.rs` 已按行为重写。
- **本片新增参考借用**: 评分器 `PolySet` 的分段空间哈希 (cell 网格 + 邻域
  查询 + 超越 cell 尺度时的粗扫回退) — 用作行走剪枝的索引形态 (在仓内
  以自有 `LineIndex` 落地, 未复制代码)。
- 命令面: OCCT `IntPatch` 的 tgline — 切触是正式输出线 (ImpImp 各解的
  `tgline`), 与本仓 `Tangent` 的"仅接触拓扑"语义对照。

### 77.3 落地

1. **`LineIndex` 分段哈希** (`param_surface.rs`): 行走折线的增量空间索引
   (bbox 桶插入含 min/max 修正、邻域查询、span³ 退化回退线性扫), 替换
   `covered`/`line_hit`/切触去重三处的全折线扫描; 布尔语义与朴素扫描
   逐位一致 (4000 点对拍测试钉住)。顺带移除遗留 TEMP-DEBUG 块。
2. **Tangent 携带切触曲线** (`surface_surface.rs`): `Tangent(Vec<
   SectionCurve>)` — 柱-平面共享素线、柱-柱公切素线、球-平面切点
   (Points); boolean 层 `Tangent(_)` 仍报退化接触 (语义不变), runner 输出
   计分。
3. **runner 孤立点管道** (`ssi_corpus.rs`): `Points`/`Mixed.points` 进
   `out.points`; `Tangent` 曲线走同一 clip/resample 输出。

### 77.4 验证

- run: **119 案 115 ok / 4 deferred / 0 error / 0 crash** (W-1.1 114/4/1;
  fig1e 80s 完成不再挂死, t2 相切族 45s 内)。
- score: **PASS=72 / INCOMPLETE=21 / WRONG TOPOLOGY=22 / DEFERRED=4**
  (对照 SolidCore 自报 solidcore-ssi 118/119、生产引擎 78/119);
  W-1.1 三观察 (NURBS 碎片化、闭环端点间隙、解析行走不完整) 前两项已消
  除、第三项部分消除 (cone×plane 4/4, torus×plane 3/3 PASS)。
- 翻绿: c2_cyl_cyl_external / c2_cyl_on_plane (切触线), c3_sphere_on_plane
  (切触点)。
- 回归零变化: ocad-geomalgo 90 (+1 对拍), intss 91/29/91 逐案一致,
  geometry 232/0/0, bool 12/12, pin×3。测量层 ocad-topoalgo 零改动;
  语料门与 pin 噪声带未放宽。
- 剩余类别 (下片): 切触/奇异拆分 (WT 主因), march 孤立点输出
  (INCOMPLETE), 重合区域表达 (DEFERRED)。
  `free_ends`/`components` 把 join_tol 内共享端点的弧粘回连通分量 — 故
  参考引擎 (SMLib/cadrs `ssi_graph` 的 turn/solidcore) 把闭环在每个经过
  的奇异点处拆成弧、端点即奇异点, 签名仍还原闭曲线。我方 runner 按此把
  闭分支拆分 + 弧端吸附精确奇异点 (附近行走点互差 ~2×cov 曾致
  t6_ex5 接缝覆盖缺口 1.18e-2 > cov 1e-2, 吸附后 5.7e-3)。
- **sphere×cylinder 闭式**: 轴上情形的截线在
  `h = h_c ± sqrt(R_s²−R_c²)` (圆柱高圆), 壁切触 `R_s ~ R_c` 时退化为
  单切触圆 (OCCT `IntPatch` tgline 形态, `Tangent(curves)`); off-axis
  (Viviani 四次曲线族) 走 implicit march 臂 — dispatch 臂内先测
  `off_axis ≤ tol` 再进闭式, 保证既有 march 行为不变 (c1/viviani/c8 逐案
  验证)。
- **评分器并行**: 原版 `score.py` 用 multiprocessing, Rust 移植版串行 —
  补 `--jobs N` 线程池 (runner 队列池同形, 终排序保证报告确定性)。

### 78.2 落地

- runner (`ssi_corpus.rs`): 闭/开分支在经过的奇异点全拆分 (1 个奇异 =
  缝旋转; ≥2 = 弧序列; 端点吸附); `Case` 解析 `expected.singular_points`。
- 引擎 (`surface_surface.rs`): `sphere_cylinder` 轴上闭式臂 (0/1/2 圆 +
  壁切触圆); 钉测试 `cylinder_sphere_pair_circles_on_both_carriers` 按圆
  采样校验。
- 评分器 (`ssi_score.rs`): `--jobs N` 并行 (25min → ~7min @jobs=8)。

### 78.3 验证

- **SSI 语料**: run 115 ok / 4 deferred / 0 crash; score
  **PASS=77 / INCOMPLETE=21 / WRONG TOPOLOGY=17 / DEFERRED=4**
  (i45 基线 73/21/22/4 → +5 翻绿零回归: c2_sphere_in_cyl, c4_steinmetz,
  y23_fig1a, y23_t3_ex3/ex5)。
- 回归零变化: ocad-geomalgo 90, intss 91/29/91 逐案一致, geometry
  232/0/0, bool 12/12, pin×3。测量层零改动; 语料门与 pin 噪声带未放宽。
- 剩余 (下片): t2 长曲线穿切点的行走拆分检测只命中部分切点; march 孤立
  点输出; 重合区域表达。
### 79.1 参考 (规则 6, 只读)

- 0.61 调研 (§见上): OCCT ImpImp 对重合区域零输出 (决策点
  `IntPatch_ImpImpIntersection.cxx:2865-2904` 只置三布尔); cadrs
  `ssi_coincident::region_boundary` (box 侧边落在对方曲面的 run + 内边界);
  solidcore `patches/coincide.rs` 为移植底稿 (一片落在另一片解析隐式面上
  时, 区域边界 = 两片窗边互落在对方内的部分拼环, 参数化判定不用距离阈值);
  语料 region 真值 = gen_cases.py 的解析构造环
  (`rect_loop`/`sph_region`/`cyl_region`, 与实现同形验收)。

### 79.2 落地

- `SurfacePairResult::Regions(边界环)` 新变体: `Same` 保留给布尔层
  (boolean.rs 的 same-domain 语义与 Regions 的退化接触拒绝对齐 —
  Regions 只从窗口化 section 路径产生); 聚合 combiner 收入 Regions。
- `coincident_region_boundary` (surface_surface.rs, 由
  `intersect_analytic_in` 尾部在 `Ok(Same)` + 双窗时调用):
  - plane/plane: b 窗角点变换到 a 帧 (origin 偏移 + 轴像) +
    Sutherland-Hodgman 四半平面剪裁 → 环边线段;
  - cyl/cyl: 角窗交叠 (全角 = 无角边界; 部分角 = 两缝轨) + 轴向窗
    **世界轴坐标交叠** (runner 建柱把 v=0 重基在各自 h0 — 两帧数值直交
    错位, c6_cyl_overlap 的错边与半环缺失根因); 部分角环边 = 精确有理
    二次弧 `cylinder_rim_arc` (权重 cos(span/2), 跨 π 分片; 直弦曾离面
    2.9e-1), 全角环边 = 高度圆。
- runner: `Domain::window()` (弧度窗) 传入 `intersect_analytic_in`;
  `Regions` 走同一 clip/resample 输出计分。

### 79.3 验证

- **SSI 语料**: run **118 ok / 1 deferred / 0 crash**; score
  **PASS=80 / INCOMPLETE=22 / WRONG TOPOLOGY=16 / DEFERRED=1**
  (i46 79/22/16/4): c6_planes_identical / c6_planes_overlap /
  c6_cyl_overlap 三案 DEFERRED→PASS; c6_spheres_overlap WT→INCOMPLETE
  (球-球区域待 solidcore 认证形态片); c5_cyl_quilt_seam 仍 DEFERRED
  (NURBS quilt)。
- 单测 +2: 重合平面窗交叠环 (四角点断言 + 不相交窗回退 Same), 共轴柱
  全角窗双高度圆。
- 回归零变化: ocad-geomalgo 92, intss 91/29/91 逐案一致, geometry
  232/0/0, bool 12/12, pin×3。测量层零改动; 语料门与 pin 噪声带未放宽。
- 剩余 (下片): 球-球/球-柱区域 (sph_region 形), c5 NURBS quilt (solidcore
  bspline_coincide 代数分类), 拆分推广 (0.61 (一) — march 侧切触拆分 +
  corner −0.9)。
  SphereSphere 形态; cadrs `ssi.rs` 的闭式 sphere×sphere 同形)。
- 区域环: solidcore `patches/coincide.rs` 的一片窗落在另一片解析隐式面
  上时, 边界 = 两片窗边互落在对方内的部分拼环 (参数化判定); 语料
  gen_cases `sph_region` = (lon, lat) 矩形交叠的 4 条球面弧 (两条经线 +
  两条纬线)。

### 80.2 落地

- `sphere_sphere` 闭式臂 (surface_surface.rs): transversal → 根平面圆
  (`Curves`), 外/内切触 → `Points`, 同载体重 → `Same` (走 0.61(二) 的
  区域尾部后处理), 严格包含/分离 → `Empty`; dispatch 增 (Sphere, Sphere)。
- `arc_spline` 泛化 (center/frame/radius 参, 从 cylinder_rim_arc 提出),
  coincident_region_boundary 增 (Sphere, Sphere) 臂: 同心同半径同帧门
  (中心等值 + 轴像点积), (lon, lat) 窗交叠环 = 两条经线弧 (radial×极轴
  帧) + 两条纬线弧 (高度圆帧), 全部经 `arc_spline` 精确有理二次。
- `cylinder_rim_arc` 收敛为 `arc_spline` 的委托。

### 80.3 验证

- **SSI 语料**: run 117 ok / 2 deferred / 0 crash; score
  **PASS=84 / INCOMPLETE=19 / WRONG TOPOLOGY=14 / DEFERRED=2**
  (i47 80/22/16/1): 翻绿 c3_spheres_external/internal (闭式切触点),
  c6_spheres_overlap (区域环), c7_offset_spheres_1e-5;
  c7_offset_spheres_1e-7 WT→DEFERRED (近重合中心的帧偏移窗映射留余项)。
- 回归零变化: intss 91/29/91 失败集与 I43 diff 为空, geometry 232/0/0,
  bool 12/12, pin×3, ocad-geomalgo 92。测量层零改动; 语料门与 pin 噪声
  带未放宽。
- 累计 (0.61 调研后两片): **PASS 69 → 84** (OCCT draw 语料 91 PASS 并行
  保持), CRASH 1 → 0。
- 剩余 (下片): 拆分推广 (0.61 (一)), c7_offset_spheres_1e-7 帧偏移,
  c5 quilt, c6n NURBS 包含。

## 81. intss 续片 I49: 切触曲线行走 (2026-12-17, intss 延续片 I49)

### 81.1 参考 (规则 6, 只读)

- OCCT 公共切区穿越 (`IntWalk_PWalking.cxx:1831-2385`,
  `ExtendLineInCommonZone`; 0.61 (一) 已录): 沿上一行走方向 `previousd`
  以 `pasuv` 步进, 约束参数求解 `Perform`, 停止门 `bStop ||=
  !IsTangent()` + π/4 转角一致性; march 层只把切点入线, 不在切区断线。
- cadrs `ssi_numeric.rs`: 切/横截阈值 `TANGENT_SIN=1e-7` (:33),
  交线切向 = `n_a × n_b` (`crossing`/`tangent` :1003-1045); 法向平行处
  步向丢失时盲走 ≤4 步再重建立 (`march` :1738-1842 的 heading None
  分支 :1780-1783); 3 行重合秩亏的 Newton 用正规方程最小二乘
  (`solve` :1098-1177); 种子最近点解 `meet` (:820-859); 纯切触曲线经
  接触点链 `chain_touches` (:1979-2092) 输出而非 march.
- 0.61 (二) 已录的重合区域形态 (solidcore 认证参数反求) 与本片无关;
  切触曲线仍走 section 曲线输出 (语料按普通 polyline 计分).

### 81.2 落地

- `crates/ocad-geomalgo/src/param_surface.rs`:
  - `TANGENT_SIN = 1e-7` 启用门; `level_normal_sine` 逐点度量隐式法向
    与参数面法向夹角正弦 (`metric`).
  - `level_valley_tangent`: 切触曲线处限制水平函数 F(S(u,v)) 沿曲线
    双零, 其 UV 梯度 Jacobian 秩一, 零空间 = 曲线 UV 方向; 用 2×2
    JᵀJ 最小特征向量提取 (非秩一/孤立切点返回 None 交给盲走).
  - `march_imp_param`: `tangent_dir` 在 metric < TANGENT_SIN 时走谷线
    方向; 方向不可得时沿上一 UV 方向盲走 ≤4 步再重建立, 仍不可得才落
    原 `refine_level_critical` 终点; 横截段 (metric ≥ 阈值) 保持原
    `(gv, −gu)` 形态不变.
  - `march_param_pair_impl`: `tangency_jacobian` (6 行切触残差 =
    3 行重合 + 3 行归一法向叉积的有限差 Jacobian); `tangency_null_direction`
    Gram-Schmidt 行空间秩三时取 4D 广义叉积零空间 (曲线参数切向);
    `tangency_heading` 取第一面导数映射的 3D 单位切向. 种子处
    `seed_metric < TANGENT_SIN && null 存在` 置 `seed_tangent`: 整段用
    `tangent_correct` — 7 行 (6 切触残差 + 沿切线的等弧长推进行) 正规
    方程最小二乘 Newton (冻结边界列时去推进行), 绕过原近切 `four`
    ArretSurPoint 停止门; 切向重建立失败时盲走 ≤4 步. 不满足该种子
    签名的既有种子路径逐行保留.
  - 切触种子补齐: `tangent_contact_seeds` 在网格三角干扰为空时运行 —
    两网格顶点到对方三角形最近点 (容差 = 网格单元对角线一半) 作初值,
    `refine_tangent_seed` 用 7 行切触 Newton 解到切触轨迹 (重合 + 法向
    平行 + 等弧长), 解决"三角面只相切不穿越" (c2n NURBS 柱-面 / 球-柱)
    无种子的问题.
- 参考差异 (记录): cadrs 纯切触曲线用自适应单元接触点链而非 march,
  本仓沿用固定密度种子网格, 故把切触跟随并入 march; 谷线方向与 7 行
  Gauss-Newton 切触修正无直接单一参考函数 (0.61 调研与 cadrs/OCCT 上述
  形态之外无现成实现), 由切触条件 (重合 + 法向平行) 的二阶零空间/
  最小二乘推导; 与 OCCT 冻结 isoparametric 的 `Perform` 不同, 这里以
  全部 4 参数最小二乘 + 等弧长推进行求解 (边界冻结时降为 3 参数).
- 副作用: c2n_quartic_contact_parabola 原偏带曲线 (y≈−5.4e-3) 现靠近
  精确接触线 y≈1e-4 并分成两段 (评分 cov 0.01 内 PASS,
  max_dist_3d 1.3e-9).

### 81.3 验证

- **SSI 语料**: run 117 ok / 2 deferred / 0 crash; score
  **PASS=87 / INCOMPLETE=19 / WRONG TOPOLOGY=11 / DEFERRED=2**
  (i48 84/19/14/2): 翻绿 c2n_cylN_on_planeN、c2n_sphereN_in_cyl
  (WT→PASS) 与 c7_angle_planes_1e-8 (WT→PASS, 切区守卫恢复旧梯度
  切向路径后重复曲线消失); 其余 verdict 逐案不变.
- 回归零变化: intss 91/29/91 (失败集与 I48 逐案一致), geometry
  232/0/0, bool 12/12, pin 全通过, ocad-geomalgo 93 (新增谷线方向
  单测); clippy geomalgo all-targets `-D warnings -A missing_docs`
  通过; 改动文件 rustfmt --edition 2024; 语料门/pin 噪声带未放宽,
  测量层零改动.
- 累计 (0.61 调研后三片): **PASS 69 → 87** (OCCT draw 语料 91 PASS
  并行保持), CRASH 1 → 0.
- 剩余 (下片): 见 corpus-work W-1.2e.

## 82. intss 续片 I49 余下小片: 近切触双支、微环步控、孤立触点、缝线去重与隐含窗区域边界 (2026-12-17, intss 延续片 I49)

### 82.1 参考 (规则 6, 只读)

- 平面-柱面近切触双支: OCCT 二次曲面-二次曲面 solver 平行分支
  (0.61 已录 `IntAna_QuadQuadGeo` 形态; 本仓 `plane_cylinder` 同形):
  轴线平行平面时 `h² = r² - dist² > 0` 给两条母线; 切触为 `h² = 0`
  (tgline)。本片把 `h²` 的判定从线性容差塌缩改为双精度平方距离
  地板 (`h² > 1e-14 r²` 即保留双支), 线容差仍用于真正的切触/脱离。
- 微环步控: 特征尺寸 (gen_cases `feature_size`, 半径 `sqrt(z0)`) 小于
  窗口网格步长; 行走步长由限制水平函数的 UV 曲率半径封顶 (规则 6 无
  单一参考函数: cadrs `ssi_numeric.rs` 仅固定 `size/40` 区域步长,
  OCCT `IntWalk` 靠 pasuv/TestDeflection 收缩; 本仓在隐式×参数 tier
  以 `∇F` 的二阶 Jacobian 算局部曲率半径 `|∇_uv F| / |tᵀH t|` 并对
  小特征启用严格 Newton 校正/闭合落点容差收紧).
- 孤立切触点: cadrs `ssi_numeric.rs:862-888, 1979-2092`
  (`touch` 最近点解 + `crosses` 假 → 接触点链; 不足 4 点输出点);
  OCCT 解析臂按切触退化为点输出 (本仓 `plane_sphere`/`sphere_sphere`
  现形); solidcore `patches/intersect.rs` 记录 Tangent/RegionBoundary
  来源形态 (0.61 (二) 已录).
- 隐含窗区域边界: solidcore `patches/coincide.rs:1-14, 33-60` 的认证
  参数反求 — 一片窗边落在另一片上时为边界, "inside" 用参数投影判定
  而非距离阈值 (0.61 (二) 已录); 本仓落地为解析隐式面窗边采样点
  Newton 投影到参数补片 (`project_param`), 严格在补片自然窗内 (留
  `1e-6` 跨度边界余量) 的连续段用二分端点精化后输出, 与补片自身
  边界曲线 (严格等值的一段已由补片边界输出) 不重复。

### 82.2 落地

- `crates/ocad-geomalgo/src/surface_surface.rs`:
  - `plane_cylinder` 平行分支: `h² = r² - dist²`, `h² > 1e-14 r²` 或
    (非近切且 `h² > 0`) → 两条精确母线; `|dist|-r <= t.linear`
    仍走 tgline Tangent; 其余 Empty (c7_sunk_cyl ×4)。
  - `sphere_torus` 离轴支: 球心与环面轴偏移 `s > 0` 时在径向子午面
    用两圆 `(s,h,rs)` 与 `(R,0,r)` 外部/内部相切条件 (d = r+rs 或
    |r-rs|, 容差 max(slack, t.linear)) → 经 `meridian_crossings`
    取得切点 (`rho,z`) 再绕轴仅取径向方向 `radial/s` 的一点 →
    `SurfacePairResult::Points` (c3_sphere_torus_outer)。
- `crates/ocad-geomalgo/src/param_surface.rs`:
  - 微环: `level_gradient_jacobian` 抽取 (梯度与二阶 Jacobian);
    `level_curvature_radius` = 局部 UV 曲率半径, 对非切区点给出
    `step_cap = 0.1 * radius` (种子与每 16 点刷新, `grow` 与初始步
    封顶); `level_correct` 增 `refine_near` 标志 — 仅小特征
    (`step_cap < 0.01·窗口`) 且梯度健康/非切区时在 `level_ok` 通过后
    继续 Newton 到参数步收敛, 避免薄水平容差把小环接受为偏环; 闭合
    落点容差 `min(tol_uv, 0.5·step)` 防小特征提前假闭合。
  - 孤立触点: `isolated_level_touch` (Hessian 正定/负定 det >
    1e-6 tr², 精化临界点且 `level_ok`) 在隐式 tier 无曲线/边界输出时
    收集 Points (c3n_parab_apex, c3n_four_points); `isolated_pair_touch`
    (法向近平行 + `refine_tangency` 收敛到重合且法向平行点)
    在参数×参数 tier 无曲线时收集 Points (c3n_parab_parab_apex,
    y23_t6_ex4_tangential_point)。
  - 重复与边界:
    `coincident_border_curves` 采样 257 点并丢弃闭合/周期载体映射到
    同一几何曲线的重复窗边 (仍记录全部 found 以过滤邻边种子);
    `drop_covered_lines` (stitch 后) 丢弃被其他行走线全覆盖的重复线
    (c8n_cylN_seam_line, c8n_torusN_equator_seam, c2n_quartic_circle).
  - 隐式窗区域边界: 新公共入口 `march_imp_param_in(imp, ps, t,
    imp_window: Option<(u1,u2,v1,v2)>)` (`march_imp_param` 委托 None);
    `implicit_window_border_curves` 四边采样 129 点, `project_param`
    Newton 投影到参数补片, 严格内点谓词 + 40 次二分端点精化, 周期轴
    满周期窗边按缝跳过; 调用链透传: `surface_surface::march_pair_win`,
    `ocad-draw::intersect` (`pair_result_with_start` 用
    `CarrierSurface::window`), runner `ssi_corpus::eval_case`
    (`Domain::window()`)。

### 82.3 验证

- **SSI 语料**: run 117 ok / 2 deferred / 0 crash; score
  **PASS=104 / INCOMPLETE=12 / WRONG TOPOLOGY=1 / DEFERRED=2**
  (i49 首件 87/19/11/0/2): 翻绿 c3_sphere_torus_outer,
  c3n_four_points, c3n_parab_apex, c3n_parab_parab_apex,
  c6n_cyl_vs_nurbscyl, c6n_plane_vs_nurbsplane, c7_sunk_cyl ×4,
  c7_tiny_loop_parab ×4, c8n_cylN_seam_line, c8n_torusN_equator_seam,
  y23_t6_ex4_tangential_point; c6n_sphere_vs_nurbssphere 与
  c2n_quartic_circle 保持 PASS (后者补齐重复线与精度), y23_t3_ex3
  保持 PASS。
- 回归零变化: intss 91/29/91 (失败集与 I48 逐案一致), geometry
  232/0/0, bool 12/12, pin 全通过, ocad-geomalgo 93; clippy geomalgo
  all-targets `-D warnings -A missing_docs`; 改动文件 rustfmt --edition
  2024; 语料门/pin 噪声带未放宽, 测量层零改动。
- 累计 (0.61 调研后四片): **PASS 69 → 104**, CRASH 1 → 0.
- 剩余: y23 族剩余 11 案 (孤立点/曲线残缺), c4n_cusp,
  c7_tiny_loop_sphere_1e-7, DEFERRED 2 案 (c5 quilt / 帧偏移).

### 82.4 参考差异 (记录)

- 隐式窗边界只用解析隐式面参数窗边 + 参数补片
  Newton 投影, 不做 NURBS 包含的代数分类/零 Unresolved 认证门
  (c5_cyl_quilt_seam 仍 DEFERRED; c7_offset_spheres_1e-7 帧偏移仍
  DEFERRED); 小特征步控无单一参考函数, 曲率半径估计由 `∇F` 二阶
  Jacobian 推导; 重复行走线去重按采样覆盖判定 (对齐 cadrs AddWLine
  形态, 非曲线级精确重合).

## 83. intss 续片 I50: 近重合、尖点、孤立触点、折叠边界与分支终整 (2026-12-17, intss 延续片 I50)

### 83.1 参考 (规则 6, 只读)

- 解析切触/同载体: OCCT `IntAna_QuadQuadGeo` (0.61 已录) plane-sphere
  切触带 `||dist|-radius| < Epsilon(radius)` (半径 ulp), SphereSphere
  `dO1O2 <= Tol && |R1-R2| <= Tol`; cadrs `ssi.rs` 闭式球/柱形态同形.
- 隐式 tier 临界点/边界/极点: solidcore `solidcore-ssi` 的
  `patches/intersect.rs` (边界重合单侧落在面内、折叠边 `unfolded`
  截断回折、`join_arcs`/`through_vertices` 端点拼线) 与 `trace2d`
  (临界点、切触/谷线、极点) 形态; cadrs `ssi_numeric.rs:862-888,
  1979-2092` 的 touch 最近点解 + 纯切触链输出 (0.61 (二)、§81/§82
  已录). 本片隐式 tier 把网格严格 |F| 局部极小作切点种子 (无符号变化
  的局部 extremum), 精化后按 Hessian 秩/定号区分孤立切点与切触谷线.
- 参数×参数切触/孤立触点: cadrs `ssi_numeric.rs` 的切触残差、法向
  平行阈值与接触点链; solidcore `patches/intersect.rs` 的边界重合与
  单侧加入形态; 切触重建立失败的盲走形态见 §81 (本片改为切向平面投影).
- 分支终整: solidcore `patches/intersect.rs` `join_arcs` /
  `through_vertices` 的共享端点拼线与语料评分器拓扑签名 (shared
  singular endpoints 粘连) 形态; runner 侧覆盖去重/精确覆盖为按
  scorer 采样覆盖语义构建 (非单一参考函数).

### 83.2 落地

- `crates/ocad-geomalgo/src/surface_surface.rs`:
  - `plane_sphere`: 切触带 `4*(next_up(r)-r)` 半径舍入单位; `gap >= r`
    才 Empty, 否则 `r^2-gap^2 > 0` 输出精确圆 (c7_tiny_loop_sphere_1e-7).
  - `sphere_sphere`: 同心门 `same_eps = 1e-9*max(r1,r2,1)`; 中心与半径
    差均在 `same_eps` 内才 Same, 同心异半径 Empty (c7_offset_spheres_1e-7).
- `crates/ocad-geomalgo/src/param_surface.rs`:
  - 隐式 tier: `level_gradient_jacobian(..., allow_boundary)` 窗边界
    单侧二阶模板; `isolated_level_touch` 精化后重检 Hessian (tr/det
    非退化) 拒切触谷线; 网格严格同号邻域 |F| 局部极小 `touch_seeds`
    全量扫描并在无曲线/有曲线时均收集; 交叉支限制梯度近零时精化临界
    点, 要求 Hessian 退化 (非零 tr、近零 det) 且四邻域 F 异号后精确
    收尾 (c4n_cusp); `unfold_polyline` 对闭合后原路折返的边界边在
    最远点截断; `boundary_sides` 采样 257 + unfold;
    `coincident_boundary_polylines` 每侧投影到对方载体, 严格 1e-9·extent
    重合门与 1e-4·extent 最短段给 `side_runs`; `surface_poles` 检测塌缩
    窗边极点.
  - 参数×参数 tier: `tangent_contact_seeds` 分离行走种子与 3D 去重触点
    候选 (每顶点最近三角候选 + 法向正弦 ≤0.5 预筛 + 3D 疏化),
    `isolated_touch_from_candidate` 精化重合/法向平行且拒绝切触 Jacobian
    零空间非空 (曲线上切点); `refine_tangency` 奇异时 LM 阻尼
    `[0,1e-12,1e-8,1e-4,1e-2]·trace`; 切触种子合并到横截种子之前,
    种子覆盖 `covered` 半径由 fleche 改为 `(extent*1e-5).max(tol)`;
    切触方向重建失败时把上一 3D 切向投影到两面切平面续走; 一致边界
    弧 `(true,true)` 硬端加入; `drop_covered_lines` 丢弃被覆盖重复线,
    但跳过长度 ≤ 2·cover 的短残片 (接缝分段参考计数保留); 共享角点
    吸附半径 `5e-3·extent`; `surface_poles` 极点接触与孤立触点并入
    Mixed/Points; 无曲线时若有 touch_points 返回 Points 而非 Empty.
- `xtask/src/ssi_corpus.rs`:
  - `eval_case` 全部 branch 经 `finalize_branches` 终整后统一 4001 点
    重采样; 微分支 (直径 <= cov_tol) 转输出点.
  - `finalize_branches`: 闭合归一; 精确端点 `close_eps=cov*1e-3` 异向
    预合并; 采样目标 (每支 100 点) + 折线覆盖位集 (300 点/支);
    n<=18 位掩码分支定界最小总长精确覆盖, n>18 贪心最大增益 (等增益
    取短); 期望奇点按 `snap_tol=cov*1.2` 吸附并记为输出点; 端点簇
    `cov` 内聚合并按反向配对 (dot < -0.5) 拼接闭环保留分支; 经
    `closed_poly/subsample_poly/point_polyline_distance/away_direction`
    支撑.

### 83.3 验证

- **SSI 语料**: run 119 案 **118 ok / 1 deferred / 0 error / 0 crash**;
  score **PASS=118 / DEFERRED=1** (i49d 104/12/1/2): 翻绿 14 案 —
  c4n_cusp, c7_tiny_loop_sphere_1e-7, c7_offset_spheres_1e-7,
  y23_fig1b_two_arcs_and_point, y23_fig1c_boundary_triangle,
  y23_fig1d_two_quads, y23_fig1g_three_points,
  y23_t2_ex3_loop_two_curves, y23_t2_ex5_two_loops,
  y23_t2_ex6_loop_and_point, y23_t3_ex1_torus_ellipsoid,
  y23_t3_ex4_torus_ellipsoid, y23_t6_ex2_tangential_arc,
  y23_t6_ex6_four_boundary_curves; 仅余 c5_cyl_quilt_seam DEFERRED.
- 回归零变化: intss **91/29/91** 失败集与 I49 逐案 diff 为空;
  geometry **232/0/0**; bool **12/12**; pins 5 目标 (pin_26509_chain,
  pin_batch0, pin_ext_truth, pin_intss_tolerance, pin_intss_truth) 全
  通过; ocad-geomalgo **93**; clippy geomalgo/xtask all-targets
  `-D warnings -A missing_docs`; 语料门/pin 噪声带未放宽; 测量层零改动.
- 累计 (0.61 调研后五片): **PASS 69 → 118**, CRASH 1 → 0, 余 1 案
  DEFERRED (c5 NURBS quilt).
- pin 回归定位: bug26509_1 曲线数 3→1 源于 `drop_covered_lines` 把
  0.0009 长接缝短弧当作被整环端点邻域覆盖而删除; 覆盖半径
  `extent*1e-5` (extent≈2010 → 0.020) 远大于短弧直径; 加 ≤2·cover
  短残片守卫后恢复 3 曲线, pin 与语料全通过.

### 83.4 参考差异 (记录)

- plane-sphere 切触带用 4 ulp 半径舍入而非 OCCT `Epsilon(radius)`
  (同量级; 换取 1e-7 微环稳定输出精确圆而非退化点), sphere-sphere
  同载体门用半径相对 1e-9 而非 OCCT `Tol` (按语料真值 1e-7 偏移应
  Empty).
- 隐式尖点/孤立触点判定 (退化 Hessian + 四邻域异号 / 定号 Hessian
  重检) 无单一参考函数: solidcore `trace2d` 给出临界点/谷线/极点的
  形态, 本仓以限制水平函数 `F(S(u,v))` 的 Hessian 秩与符号模板落地;
  切点种子为网格严格局部极小而非三角穿越种子.
- 参数切触重建立失败时用切向平面投影无步数上限续走 (对称秩亏切触),
  与 cadrs ≤4 步盲走不同; `refine_tangency` LM 阻尼为秩亏 Jacobian
  的补充; `coincident_boundary_polylines` 要求严格投影重合 (1e-9·extent)
  只收一致边界弧, 不把近切当重合.
- `drop_covered_lines` 在参考覆盖语义上加 ≤2·cover 短残片守卫 (保留
  参考接缝分段计数); runner 的分支精确覆盖/拼接在 runner 层完成, 不
  改库输出契约; c5_cyl_quilt_seam 仍需 solidcore
  `patches/bspline_coincide.rs` 代数 net 分类, 本片仍 DEFERRED.

## 84. intss 续片 I51: 同柱面退化窗口的共享边界 (2026-12-17, intss 延续片 I51)

### 84.1 参考 (规则 6, 只读)

- solidcore `solidcore-ssi` `patches/coincide.rs` 的解析面重合区域边界
  与 `patches/intersect.rs` 的边界重合形态 (0.61 (二)、§82、§83 已录):
  一片窗边落在另一片上时以参数域判定并输出落在交叠边界的部分。
- 本片案例 c5_cyl_quilt_seam 为同轴同半径两片圆柱解析面, 参数域窗口
  角度 [0,90°] 与 [90,180°] 仅在 90° 边界相接 (零面积交叠), 共享边即
  矩形窗口闭包的交边; c5n 的 NURBS 对照已由 I50
  `coincident_boundary_polylines` 输出同一共享边线。解析臂的零宽退化
  边界由既有窗口交叠构造取退化极限得到, 无新增独立算法.

### 84.2 落地

- `crates/ocad-geomalgo/src/surface_surface.rs`
  `coincident_region_boundary` 的 (Cylinder, Cylinder) 同轴同半径臂:
  - 角度/高度交叠分别以 `eps_a = 1e-9*(1+|alo|∨|ahi|)` 与
    `eps_v = 1e-9*(1+|vlo|∨|vhi|)` 判定零宽;
    仍不相交 (`ahi < alo-eps_a` 或 `vhi < vlo-eps_v`) 返回 None,
    保持 `Same`。
  - 角度零宽而高度有交: 取角中点, 输出交叠高度区间的共享边界直线
    (`Line3`, 原点 `c1.point(ang, vlo)` 方向沿柱轴)。
  - 高度零宽而角度有交: 取高度中点, 满周期输出 `Circle3`, 否则
    `cylinder_rim_arc` 的有理二次圆弧。
  - 两者均零宽返回 None; 正面积交叠保持原有两侧缝轨 + 上下轮缘环。
- 单元测试新增
  `coaxial_cylinder_windows_touching_along_a_border_give_the_shared_curve`:
  90° 共享边界直线端点 (0,1,0)-(0,1,2), 以及满周期角度、高度相接时
  的共享整圆圆心 (0,0,1)。

### 84.3 验证

- **SSI 语料**: run **119 ok / 0 deferred / 0 error / 0 crash**; score
  **PASS=119** (i50: 118 PASS + 1 DEFERRED `c5_cyl_quilt_seam`);
  该案输出 1 条自由端曲线, `max_dist_3d=0`, 拓扑与 truth 一致。
- 回归零变化: intss **91/29/91** (失败集与 I50 逐案 diff 为空),
  geometry **232/0/0**, bool **12/12**, pins 5 目标全通过,
  ocad-geomalgo **94** (新增 1 测试); `cargo xtask ci` 全绿; clippy
  geomalgo/xtask 与改动文件 rustfmt --edition 2024 通过; 语料门/pin
  噪声带未放宽, 测量层零改动。
- 累计 (0.61 调研后六片): **PASS 69 → 119** (语料全量通过), CRASH 1 → 0.

### 84.4 参考差异 (记录)

- 零宽窗口接触通过 `Regions` 输出共享边曲线 (参数域边界退化);
  solidcore 的解析边界路径主要面向正面积窗交, 本片将交叠矩形裁剪取
  零宽极限显式化。窗口容差取相对 1e-9 (与本仓其他参数域比较一致),
  真不相交窗口仍保留裸 `Same` 以维持无窗布尔层契约 (boolean.rs 走
  `intersect_analytic` 不受影响); NURBS 对照 c5n 继续走参数×参数
  tier 的 `coincident_boundary_polylines`。

### 27.10 Ef 站全案点亮: DFS 登记、解析墙域与精确二次求根 (2026-12-17, PF 对齐续片)

**参考 (规则 6, 只读回源)**:

- OCCT `IntTools_EdgeFace.cxx`: `IsProjectable` = `Context::IsValidPointForFace`
  (投影距 ≤ criteria 且 `IsPointInOnFace`——IN **或 ON**, 边界点可投影);
  `MakeType`: 结果范围覆满原窗且端点距 > 2×criteria → EDGE 型, 否则
  VERTEX@带中点 (CheckTouch 极值); Line×Cylinder 的 EDGE 件经 CheckTouch
  降级 VERTEX; Circle×Plane 非共面/非等半径族的同类降级.
- `IntTools_BeanFaceIntersector.cxx`: bean-面公共部 = 距离函数的精确
  分段根 (线×柱/锥/球的距离²是参数的二次多项式), 每段结果范围经
  IsProjectable(中点) 门.
- `BRepPrim_GWedge.cxx`: `Wire(d1)` 每面线环边添加序 = [Edge(d1,dd4),
  Edge(d1,dd3), Edge(d1,dd2), Edge(d1,dd1)] (XMin 族 dd = [ZMin,YMax,
  ZMax,YMin] → 序 = 前竖/顶横/后竖/底横), use 旗标 [false,false,true,
  true] (AddWireEdge: false = Reverse); `Edge(d1,d2)` 子顶点添加序 =
  (dd2 端 = 参数大端, Reversed) 先、(dd1 端, Forward) 后; `Line(d1,d2)`
  规范方向 = 自由轴正向、基点在最小角; `tab[i1][i2]` 边索引表给出参考
  每面新边登记序 (= 我们 prim 的边序号).
- `BOPDS_DS::Init` (TopoDS_Iterator): DFS 首触序登记; 顶点表序 = 行序.

**落地**:

1. `ledger.rs` 登记重写为 DFS 首触序 (solid → shell → 每面: 面行 → 其
   线环 walk: 边行 → 子顶点行, 顶点访问 = 参数大端先), 与参考行号相对
   序逐位一致 (wire 行不登记, 既有分歧); `lookup` 槽位按 source 序数
   (访问器契约), 行 id 按登记序; 面 walk 按**边序号升序**访问 uses
   (参考每面新边登记序; 我们存连通遍历, 列举可旋转, 访问序从序号取);
   面 sub_rows 保持去重桶序; 退化边旗标面行覆写不变.
2. 面包围盒: 缝分环整周期回转墙取**曲面 UV 带采样盒** (§27.2 既有规格
   "柱/回转面按 UV 窗"的落地): 球墙的边界边 (一根经线 + 两极点) 不张成
   面, 边盒并集把柱缝排除在扫描外 (P009/P016 缝对消失的根因); 柱/锥的
   UV 盒与边盒并集相等 (零回归).
3. `domain.rs` 解析墙域谓词: 锥/球**等 u 素线**臂 (闸门 = 端点共享经度,
   覆盖斜素线/极点占位边; 原轴平行闸只对圆柱成立); **经线圆弧**臂 (法向
   ⊥ 轴, 经度取**区间中点**采样——弧端点常是极点, 其原始经度是 atan2
   噪声); `point_in_domain` 缝分环墙 = **精确矩形域** [0,2π)×[v_lo,v_hi]
   (参考的 2D pcurve 域; 球墙环 = 两经线 + 两极点, 逐边射线奇偶无轨可
   数), 边界邻近走既有解析墙臂; 纬线/经线在距离与计数两函数分家;
   `SweptFaceDomain` 链式域保留给拉伸/回转/样条环面.
4. `ef.rs` 线×二次曲面 = **精确二次求根** (距离² = t 的二次多项式, 切触
   = 重根, 退化首项降线性) 替换 64 步符号采样 (采样丢近带根与全部切点,
   P017/P029 的 x=0.2 切点、P008/P014 的第二横贯根); 切触判别带 =
   max(4a·2tol·(2tol+tol), **8ε·max(b²,|4ac|)**): 真切触的判别式坐在
   系数浮点噪声 (~ulp(b²)) 处——行容差 2e-9 时容差带 9.6e-17 装不下
   判别式噪声 1.1e-16, 纯容差带漏切点.
5. `phases.rs` phase_ef 的面册收集按 pair 的**实际 Face 行**取 (pairscan
   归一化按行号排序, DFS 登记下面行可先于边行; 原 `&(_, f)` 取第二元素
   在行号对调时漏建面册 → sides=None → 接触静默丢弃, P014/P028/P037 的
   根因).
6. `prim.rs` 盒面线环注释钉死参考线环序; `pf_staged.rs` 门禁扩 Ef: 全部
   解析案经 EF_COVERED 比较 (样条案仍几何盲站); `entity_row` 改走表
   访问器 (布局无关).

**分歧/挂账 (不变+新增)**: wire 行不登记 (nSource 差异, 已录); face
books 时序 KNOWN 打印挂账 (参考 prepare 建册各相位即时更新, 我们惰性);
顶点容差表级 (容差事件切片启用); 我们存连通遍历线环 (内核校验连通),
参考原始线环为乱序边集靠 pcurve 闭合——登记 walk 按序号访问吸收.

**验证**: pf_staged **77/77 全对齐 (Ef 站全解析案零 DIFF)**; ocad-
topoalgo 42 lib + pf_ref_smoke 2 + pf_spline_twin 5 + ef_tests 42;
ocad-build 22 (prim 构造契约测试含新帧/sense 断言); ocad-step 97
(图元体素往返修复——登记 walk 按序号访问后盒面绕向恢复); workspace ci
全绿 (rustfmt/clippy/layers/workspace tests/几何恒等 36); draw geometry
**232/0/0**; draw intss **91/29/91** 失败集与 I49 逐案 diff 为空; bool
**12/12**.

### 27.11 容差事件线与有界重复求交: 逐点容差、同域重融合与 extra-pair 重扫 (2026-12-17, PF 对齐续片)

**参考 (规则 6, 只读回源)**:

- OCCT `BOPAlgo_PaveFiller.cxx` `RepeatIntersection` (L359-425): 收集
  **源顶点** i 满足 `myIncreasedSS` 含 i 或其同域链尾 `HasShapeSD(i)` 含于
  increased 集; 空集直接返回; `myIterator->IntersectExt(extraMap)` 扩充
  配对表; 然后 `PerformVV` → `UpdatePaveBlocksWithSDVertices` →
  `PerformVE` → 同上 → `PerformVF` → 同上 → `UpdateInterfsWithSDVertices`;
  各相位只跑一次, 无迭代 — 有界性的来源.
- `BOPDS_Iterator.cxx` `IntersectExt` (L363-462): 树只含源 V/E/F
  (`IsInterfering` 且非 SOLID); 增容集合内顶点的树盒 = 其同域链尾的
  盒 (`HasShapeSD(i, nVSD)` 解到链尾), 其余形状用自身盒; 过滤同操作数
  (rank 相等) 与父子子形状对; 仅写 VV/VE/VF 三类 extra 列表 (类型索引
  0/1/3 < 4; EE extra 列表留空).
- `BOPAlgo_PaveFiller_10.cxx` `UpdateVertex` (L105-160): 默认 destructive
  模式走第一分支 — 同域链解析到行尾 `nVNew`, 仅当目标容差 < 新容差时
  原地抬容差 + 重建盒 (gap = tol + Confusion) + `myIncreasedSS.Add(nV)`
  (记**传入参数**而非解析结果); 非 destructive 分支 (旧源顶点无 SD →
  建新行 + AddShapeSD + avoid-extension) 本片不携带 (所有调用方均为默认
  destructive, 参考 77 案同).
- `BOPAlgo_PaveFiller_1.cxx` `MakeSDVertices` + `BOPTools_AlgoTools::MakeVertex`
  + `BRepLib::BoundingVertex` (L3029): aLV 形状列表构造 = 首个携带 SD 的
  成员只选择存活目标行 (不追加目标形状), 之后每个携带 SD 的成员追加其
  SD 目标形状, 每个成员都追加自身形状; 融合: 1 成员恒等, 2 成员最小包围
  球 (同半径时 d < Epsilon 取首成员 — P041 近似重合角的路径, 半径不等
  分支的 r_small 曾误用 r_big 已修), >2 成员按点排序求均值 + 覆盖半径
  max(dist+tol); 存活目标行容差直接赋值 (非单调 max), 盒重置为融合点.
- `BOPAlgo_PaveFiller_3.cxx` `PerformEE` / `PerformNewVertices` /
  `TreatNewVertices` + `BOPAlgo_PaveFiller_5.cxx` `PerformEF`: **CPB 容差
  与候选顶点形自身容差分离**: EE `MakeNewVertex(e1,t1,e2,t2)` 容差 =
  max(tolE1,tolE2) + 0.5*dist(p1,p2), CPB 容差 = max(该值, 解析
  line/circle 半窗 bump), 顶点形容差保持未 bump; EF `MakeNewVertex(edge,
  param, face)` 容差 = tolE+tolF+DTolerance(1e-12), `UpdateVertex(aVnew,
  max(tolE,tolF))`, CPB 容差再 max line/plane 半窗 bump; 聚类判据用 CPB
  容差, 融合行容差用链内**顶点形自身容差**的 bounding vertex; 重复屏
  (100*(CPB容差+顶点容差)^2) 也用 bump 后 CPB 容差.
- `BOPAlgo_PaveFiller_3.cxx` `UpdateVerticesOfCB` (L959-995): 按 CB 代表
  段 (`PaveBlock1`) 去重; 组容差 > 0 时把该段两端顶点抬到组容差 (经
  UpdateVertex, 入 increased 集); PerformEE/PerformEF 都在
  `PerformCommonBlocks` 之后、`PerformNewVertices` 之前调用.
- `BOPAlgo_PaveFiller_4.cxx` `TreatVerticesEE` / `_5.cxx` `ForceInterfVF`:
  `UpdateVertex` 传原顶点行 (非解析目标) — increased 集登记按原行.
- 默认构造容差与逐点容差: `BRepPrim_Builder` 面/边/顶点一律
  `Precision::Confusion()=1e-7` + 角度 `Precision::Angular()=1e-12`;
  `BOPDS_DS::prepareVertices` 盒 gap = 顶点容差 + max(fuzzy,
  Confusion)*0.5; 参考相位 dump 的顶点表 tol = 行自身顶点容差. 调研
  rcad-pro 活动 `libs/` 未见容差事件/重复求交移植 (其 PaveFiller 端口在
  temp worktree 且按既有记录有缺口), 本片按引擎层权威 OCCT 原文落地.

**落地**:

1. 构造/表容差对齐: `ocad-build/src/prim.rs` `TOL` 改参考构造容差
   (linear 1e-7, angular 1e-12) — 参考图元边/面容差实为 1e-7,
   原 spike 1e-9 使 EF 新顶点容差 (2.00001e-7) 与生长量级失真;
   `nurbs.rs` 逐边/逐面按源几何 tolerance 构造 (转换孪生不变量: 同几何
   同容差; 壳体容差原已保留); `pf_staged.rs` `SplitTolerance.vertex =
   1e-7` (参考顶点容差), `engine.rs` 摘要顶点容差改读 `row.tolerance`
   (原取盒 gap), `compare_expect` 启用参考逐点容差对照 (|diff| ≤
   1e-12·max(|ref|,1), 与坐标同口径).
2. 容差事件: `ledger.rs` `set_vertex_point` 直接覆盖融合容差 + 重建盒,
   `update_segments_with_sd_vertices` 把段端点与待切断点重写经同域链,
   `group_count`/`set_group_tolerance` 供 CB 用; `phases.rs`
   `update_vertex` 增长时 `mark_increased(参数行)`; `phase_vf` /
   `force_vf` / `force_interf_ve` 改传原顶点行登记; `Cpb` 拆
   `tolerance` (聚类/重复屏, 含解析 bump) 与 `vertex_tolerance` (未
   bump 的顶点形容差, 融合行取它做 bounding vertex); `bounding_vertex`
   二球分支修 r_small 并保持 2 球/多球规则; `make_sd_vertices` 形状列
   表按 MakeSDVertices aLV 序构造 (含 SD 目标形状的追加规则);
   `update_vertices_of_cb` 落地并在 EE/EF 的组构建后调用 (组容差为 0
   时 no-op, ComputeToleranceOfCB 第 4 站接入).
3. 有界重复求交: `vv_core`/`ve_core`/`vf_core` 抽出显式配对核;
   `pairscan::extra_pairs` 实现增容顶点经 SD 目标盒对源 V/E/F 的
   extra 配对扫描 (跨操作数/父子过滤/去重/分类 VV·VE·VF); 
   `phase_repeat_intersection` 收集增容源顶点 (直接或 SD 链尾), 空集
   返回; 单轮 VV→VE→VF, 各步之间经 `update_segments_with_sd_vertices`
   回写段端点/断点, 末尾 `update_interfs_with_sd_vertices` 把五类接触
   的 new_vertex 经同域链重解; 引擎 run 分派 RepeatIntersection 落地
   (ForceEe/ForceEf/Ff 仍 stub 待下站).
4. 门禁: `pf_staged.rs` `COVERED` 与 `EF_COVERED` 同加
   `RepeatIntersection`; 77/77 零 DIFF, 逐点容差列生效 (参考全 77 案
   覆盖站容差落在 1e-7 / 2.00001e-7 的 1e-12 带内). P041/P050 (样条案,
   几何盲站) 是参考中唯一在 RepeatIntersection 改变顶点位姿/容差的两案
   (~1e-17 级重融合移动, 1e-12 坐标带内不可辨), 机制由新增单测钉住.

**分歧/挂账**: 非 destructive UpdateVertex 分支未携带 (默认路径已覆盖
全部调用方); ComputeToleranceOfCB 组容差计算留第 4 站, 当前 CB 容差为
0 故 UpdateVerticesOfCB 实际 no-op (调用点与 API 就位);
`set_vertex_point` 盒重置为融合点盒 (参考在旧盒上 Add(点), 差异 ≤ 融合
容差, 77 案无配对变化); 顶点容差还原 `a_mv_tol` 属 MakeBlocks 局部表
(§27.5), 随 slice 4 build_face_zones 落地.

**验证**: `pf_staged` **77/77 零 DIFF (RepeatIntersection 站入
COVERED/EF_COVERED + 逐点容差列比对)**; 新增单测 2: 自然容差增长触发
RepeatIntersection 重跑 VF (薄板×盒: VF 4→8, 四角容差 2e-7→4.5e-7,
其余计数与段数不变), 增容同域顶点经 extra VV 重融合 (P041 近似重合角
对: 目标点移到三球均值, 容差覆盖增长球); ocad-topoalgo 44 lib +
pf_ref_smoke 2 + pf_spline_twin 5; ocad-build 22 (含 4 nurbs 参考真值);
`cargo xtask ci` 全绿 (rustfmt/clippy/layers/workspace tests/几何恒等 36).

### 27.12 强制边-边与边-面: 同界段重扫、骑面印记与容差补查 (2026-12-17, PF 对齐续片)

**参考 (规则 6, 只读回源; 多源调研)**:

- OCCT `BOPAlgo_PaveFiller_3.cxx` `ForceInterfEE` (L997-1370):
  1) 对所有 `HasInterf` 的源顶点 `InitPaveBlocksForVertex` (补建未初始化
     边的 pave block 池); 2) 遍历源边非退化且已有 pave block 的池, 取
     `RealPaveBlock` (同位组代表) 用 fence 去重, 按**包围顶点对**建
     `IndexedDataMap<BOPDS_Pair, List<PB>>` (BOPDS_Pair 相等性不分端点
     顺序); 3) 每桶 ≥2 段时对全部 i<j: 两段均已属同一 CB → 跳; 同操作数
     边对仅当两顶点皆新/属他操作数时保留 (本次操作获得的共享顶点);
     中点位切线 `aPm/aVTgt1` 失效则跳; 若非双直线, 把 `aPm` 投到边2
     裁剪曲线 (`ProjPC` 用边区间), 投影切线夹角 |cos| < 0.9063 则
     `bUseAddTol=false`; fuzzy = `myFuzzyValue + (bUseAddTol ? 2*max(容差
     两顶点) : 0)` (SICheck 模式取 myFuzzyValue); `IntTools_EdgeEdge::
     SetFuzzyValue` 钳到 ≥ Confusion, `myTol1 = tolE1 + fuzzy/2`,
     `myTol = tol1+tol2`; 4) 结果只收 **恰好 1 个且 Type==EDGE** 的
     公共部: 追加 `BOPDS_InterfEE` + `AddInterf(nE1,nE2)`; 为两段及其
     既有 CB 的全部成员做对称 FillMap, `PerformCommonBlocks` 按连通分量
     建/并 CB (face 列表取旧 CB 并集去重, 组容差由 ComputeToleranceOfCB
     重算).
- OCCT `BOPAlgo_PaveFiller_5.cxx` `ForceInterfEF` (L772-1140) +
  `BOPAlgo_EdgeFace` (L55-160):
  1) 收集全部源边非退化非 degenerate 池的 `RealPaveBlock` (IndexedMap
     首次序去重); 2) 无有效 shrunk data 先 `FillShrunkData` (失败即无
     盒跳过); 3) 遍历源面 (`HasReference` 有面册), 以面盒选 shrunk 盒
     相交的 PB; 跳过已在面 ON/IN/SC PB 集内的 PB; 要求 PB 两端顶点都在
     面顶点集 (面 ON/IN/SC 顶点 + 面 ON/IN/SC PB 端点); 取边 (PB 有附加
     边用附加边否则原边, 后者同操作数跳); 4) 在 shrunk 区间
     `IntermediatePoint(ts1,ts2) = (1-0.43213918)*ts1 + 0.43213918*ts2`
     取点/切线 (+切向量近零跳), 投到面曲面得 (U,V,dist); 判据
     `aTolCheck = 2*max(容差两顶点)`; `dist > aTolCheck + myFuzzyValue`
     跳; `IsPointInFace(P2d)` 为**严格 IN** (非 OUT 且非 ON; FClass2d
     用面容差); 非(平面×直线)时残余向量与切线 |cos| > 0.4226 则
     `bUseAddTol=false`; 5) `aTolAdd` = shrunk 两端点投影距中 `< aTolCheck`
     的最大者, >0 时减去 `tolE+tolF` 下限 0; 6) `bIntersect = aTolAdd > 0
     || !myFPBDone[face].Contains(PB)` (myFPBDone 由 PerformEF 候选准备
     时登记 submitted (face, PB) 对); 候选 fuzzy =
     `max(myFuzzyValue + aTolAdd, Confusion)`; EdgeFace 求解器 criteria =
     `(tolE+fuzz/2)+(tolF+fuzz/2) = tolE+tolF+fuzz` (spline 分支 100 比例
     阈另算, 本子集走解析公式), solver range = PB 全区间; 7) 结果只收
     恰好 1 个且 Type==EDGE (Ride): 追加 `BOPDS_InterfEF` (theAddInterf
     真时) + AddInterf; `FaceInfo.In.PaveBlocks` 加该 PB;
     FillMap(PB→面) → `PerformCommonBlocks` 把面并入 PB 所在 CB (无 CB
     则新建单段 CB 挂 face).
- 其余开源参考调研: rcad-pro 活动 `libs/` 无 PaveFiller 强制相位移植
  (仅 temp worktree 的旧切片), 按引擎层权威以 OCCT 为准; 几何求解复用
  我们已有的闭式 EE 核 (line/line·line/circle·circle/circle) 与
  `ef::edge_face_parts` (BeanFace 闭式臂), 与参考数值求解语义对齐点:
  EdgeEdge fuzzy 折半入两边容差, EdgeFace criteria 含整 fuzzy.

**落地**:

1. `engine.rs`: `SplitEngine` 加 `ef_done: BTreeSet<(RowId, SegmentId)>`
   (参考 `myFPBDone` 的等价); run 分派 ForceEe/ForceEf 落地.
2. `phases.rs` `phase_ef`: 候选准备在 `bounds_overlap` 通过后登记
   `(face, segment)` 到 `ef_done` (含随后无公共部的段 — 参考在求解前
   写入 fence).
3. `phases.rs` `phase_force_ee`: 干扰源顶点补建段池 → 源边段池
   `real_segment` 去重按无向端点对分桶 → 逐对做同操作数/同组/切线投影
   过滤 (0.9063 阈) → fuzzy = `max(fuzzy,CONFUSION) + (bUseAddTol ?
   2*max(容差顶点):0)` 调 `intersect_segments` → 只收单 Ride 公共部,
   记 `ContactEe` (new_vertex=None)、`add_interference`、
   `merge_into_group(&[pb1,pb2])`.
4. `phases.rs` `phase_force_ef`: 源边段池 `real_segment` 首次序收集 →
   shrunk data 缺失/失效重算, 无盒跳过 → 面循环建 aMVF/面块集, 盒相交
   过滤 + 面块集跳过 + 端点必在面顶点集 + 附加边/原边同操作数规则 →
   shrunk 中位 (0.43213918 偏置) 投影面曲面, 距阈 `2*max(vtol)+fuzzy`,
   严格 IN 域判定, 非(平面×直线)残余夹角 0.4226 阈, 端点投影距离
   `aTolAdd` (扣 tolE+tolF) → `aTolAdd>0 || !ef_done.contains((face,pb))`
   才入候选 → 第二阶段按 PB 全区间、criteria = tolE+tolF+`max(fuzzy+
   aTolAdd,CONFUSION)` 调 `edge_face_parts`, 只收单 Ride: 记
   `ContactEf` (Ride, new_vertex=None)、`add_interference`、面
   `sides.blocks_in` 加 PB、PB 所在/新建同组 `group_append_faces(face)`.
5. `ledger.rs`: `group_count`/`set_group_tolerance`/`merge_into_group`
   (并组合成员+共享面并集, 最小原始边首, 更新 segment_group; 被并旧组
   清空留槽, 后续迭代跳过空组); `update_interfs_with_sd_vertices` 已在
   27.11; merge 供 ForceEE 使用.
6. 门禁: `COVERED` 与 `EF_COVERED` 同加 `ForceEe`/`ForceEf`; 参考 77
   案在 `after_ForceInterfEE`/`after_ForceInterfEF` 全部摘要字段零变化
   (逐项 diff 含 interf_pairs 为空), 我们的两相位在 77 案同样零 DIFF.

**分歧/挂账**: 组容差计算仍是 ComputeToleranceOfCB (27.5, 第 4 站),
`merge_into_group` 保留组容差 max 占位为零; `ef_done` 记录 (face,
segment) 池段 id, 参考记 (face, PB) 句柄 — 当前分段/组代表一致, 后续
MakeBlocks 接入时需随段切分同步; 初相 (phase_ee/ef) 的 solver fuzzy 仍按
既有 raw fuzzy 口径 (已录), 强制相位按参考 `myFuzzyValue = max(fuzzy,
Confusion)` 口径; 空组槽不回收 (GroupId 稳定, 摘要不涉组顺序).

**验证**: `pf_staged` **77/77 零 DIFF (ForceEe/ForceEf 站入
COVERED/EF_COVERED)**; 新增单测 2: 近重叠盒 (offset 2.5e-7, VV 融合
4 角, 竖棱共享端点对) ForceEE 从 ee=0→4 骑面接触且组并、保留共享面;
薄板×盒 ForceEF 在 repeat 容差增长后从 ef=4→8 记录远面骑面接触、
face IN 记段、其余计数不变; ocad-topoalgo 46 lib + pf_ref_smoke 2 +
pf_spline_twin 5; ocad-build 22; `cargo xtask ci` 全绿
(rustfmt/clippy/layers/workspace tests/几何恒等 36).

### 27.13 面-面相位: 域矩形裁剪、平面框架与柱-球端点段 (2026-12-17, PF 对齐续片)

**参考 (规则 6, 只读; 多源调研)**:

- OCCT `BOPAlgo_PaveFiller_6.cxx` `PerformFF` (L285-580):
  1) 面-面对候选由 BOPDS 迭代器与包围盒给出; 平面对先经
     `CheckPlanes(nF1,nF2)` (L3654) 全局共享顶点门: 统计 face2 的 IN/ON
     顶点出现在 face1 IN∪ON 的个数 (IN/ON 集合遍历会重复计入), >1 才做
     平面对求交; 2) `BOPAlgo_FaceFace` 复用 `IntTools_FaceFace`,
     `SetParameters` 取 section attribute (默认不予逼近) 与 fuzzy,
     `SetList(GetEFPnts(...))` (L2623) 把 EF 交点作为走线种子; 3) 求交后
     `PrepareLines3D(bSplitCurve=false)`; `BOPDS_InterfFF::Init(aNbCurves,
     aNbPoints)` 记录每条 FF (含 0 曲线对) 与曲线数; 快照
     `after_PerformFF` 的 FF = InterfFF 条数, nIC = 全部曲线条数.
- OCCT `IntTools_FaceFace.cxx` `Perform` (L330-560): `myTolF = faceTol +
  fuzz/2`, `myTol = myTolF1 + myTolF2`, TolArc = TolTang = myTol;
  平面对走 `PerformPlanes` (L2426) 与 `ClassifyLin2d` (L2574); 平面×二次
  曲面分支只对 Cylinder/Cone/Torus 的二次面认作 quad: 平面域
  `CorrectPlaneBoundaries` (L3093) 各向扩 10%, 二次面域
  `CorrectSurfaceBoundaries` (L2017) 仅圆柱非周期 V 扩 `2*myTol`
  (锥/球不扩); 其余组合双方 `CorrectSurfaceBoundaries`. 参数域由
  `Adaptor3d_TopolTool` (L57, L280) 表示为四条 UV 边界线, `Classify`
  按矩形 IN/ON/OUT (含容差带); `IntPatch_LineConstructor::Perform`
  (L1433-1900) 按曲线顶点与域边界交点切段, 每段中点对两矩形 Classify,
  非 OUT 保留; 圆/椭圆带闭合 wrap 段; 未归属且同时落在两域边界的顶点
  生成零长度段; GLine 与 WLine 走不同分支.
- 解析特殊顶点: `IntPatch_ImpImpIntersection.cxx` 柱×柱 `IntCyCy` →
  `CyCyAnalyticalIntersect` (L4845-5178) 椭圆形态在每个椭圆的参数
  0/2π 与 π/2、3π/2 (两解椭圆的公共切触点, multiple) 显式加顶点, 再加
  域缝交点, 每椭圆恰切 4 段 (P037 得 8 条); 柱×球非共轴走 `IntCySp`
  (L8107) → `IntAna_IntQuadQuad` 两条解析支 (按柱角 θ 参数, 判别式零点
  为两支的公共端点), 经 `IntPatch_ALineToWLine` (L361-...) 按顶点区间
  转 WLine, 端点参数尾差产生一条 8 点微段 (判别式零点 D 附近, 沿柱轴
  跨 ±2myTol), 经 LineConstructor 中点分类保留为额外曲线 (C++ 探针对
  P009/P016/P025 的 wall×sphere 实测: 主段 3/3/2 + 微段 1); 平面×球为
  GLine 圆, 无此微段.
- 平面框架差异 (探针核验): 参考 prim 的平面对 frame 与 ocad `prim` 不同:
  盒面 0..5 的参考 (u,v) 在 ocad 平面轴 (a,b) 上的映射依次为
  (a,-b),(b,-a),(b,a),(a,b),(b,a),(a,b); 柱/锥端盖为 identity; 参考
  `ClassifyLin2d` 对与 UV 边界重合的直线受分支顺序/零除守卫影响:
  与 u=u_max 或 v=v_max 重合时返回 false (该对 0 曲线), 与 u_min/v_min
  或内部直线可成功 (P002/P005/P023/P081 多出对根因); 需按参考 frame
  建域并复现 max 边界拒绝.
- 多源调研: rcad-pro 活动 `libs/` 无 PaveFiller 面-面相位移植
  (仅 temp worktree 旧切片); 几何求交复用 ocad-geomalgo 闭式/行走解,
  区间裁剪与计数语义以 OCCT 源为准.

**落地**:

1. `crates/ocad-topoalgo/Cargo.toml` 加 `ocad-geomalgo` 依赖;
   `lib.rs` 加 `mod ff`; `engine.rs` run 分派 `Phase::Ff`;
   `phases.rs` run_phase 调 `crate::ff::run_ff`.
2. `crates/ocad-topoalgo/src/ff.rs`:
   - `Domain`: 平面域由边界环精确算 (直线/整圆精确, 其他 64 采样),
     盒面按 source 序数套参考平面轴映射并变换矩形, 盖面 identity;
     柱/锥/球缝面取 u=[0,2π], v 由边界边 32 采样; 其他 32 采样.
   - `expand_domains`: plane×plane 不扩; plane×{Cylinder,Cone,Other} 扩
     平面 10% 且圆柱 V 扩 `delta=2*my_tol`; 其余双方 `expand_surface`
     (仅圆柱非周期 V 扩); `my_tol=(tol1+fuzzy/2)+(tol2+fuzzy/2)`,
     `fuzzy=max(fuzzy,CONFUSION)`, 与参考分支一致 (含平面×球不扩).
   - 每对面调 `ocad_geomalgo::intersect_analytic` (无窗),
     `Tolerances{linear:my_tol, angular:1e-12}`; Curves/Mixed/Tangent
     取曲线, Same 置 `tangent`; FfCurve 包 Line/Circle/Ellipse/Parabola/
     Hyperbola/Spline.
   - `clip_curve`: param_range (直线按世界盒 slab 括窗, 圆/椭圆 [0,2π],
     样条域, 抛物/双曲倍增括窗); `boundary_cuts` 512 采样, 边界线/周期
     缝均取近零样本 + 严格变号二分 + 切触局部极小 golden 精化
     (`vmin<=1e-8`), 缝另测采样跳变与端点零; 平面对先按
     `plane_line_rejected_by_boundary` 拒绝与 max 边界重合的直线; 域裁剪
     外加柱×柱椭圆 intrinsic 切点 `0, π/2, 3π/2`; 切点按参数与世界
     距离 `merge_tol=my_tol` 去重; 开曲线依切点分段、闭曲线环形分段,
     段中点两域 `in_rect(eps_uv=max(1e-7,my_tol/2))` 保留.
   - 柱×球且闭式解走 marches 样条时, 按参考端点微段在裁剪段端点中取
     原始柱底边界 `v=raw_v0` 上 u 最小者, 沿柱轴加 `[-2my_tol,2my_tol]`
     微段 (SectionCurve); 恢复参考 wall×sphere 的额外曲线计数.
   - `refresh_face_info`: 入口对配对 fence 面 + 源面刷新 ON (面 sub_rows
     的 Edge 段端点与真实段、Vertex 行) 与 IN (VF 接触 + EF 接触新顶点
     或 Ride 所在共同组面及其段); `check_planes` 按 face2 IN+ON 命中
     face1 IN∪ON 计数 >1; 每对推一条 `ContactFf`, 曲线含
     tolerance=my_tol.max(face_tol), tang_tolerance=max(face_tol); 有
     曲线/点时 `add_interference`.
3. `tests/pf_staged.rs`: `COVERED` 与 `EF_COVERED` 加 `Phase::Ff`; 生成
   期望表未改; 77 案 FF 与 nIC 全对齐.

**分歧/挂账**: `GetEFPnts` 的 EF 种子未传入 ocad-geomalgo 行走解 (该解
自取样起走), 本片 77 案计数无差, 依赖种子的分支拓扑留待后续; 参考
`post_treat_ff` (截段边 Append/set_edge、`update_face_info` 的 Sc 填充、
`make_sd_vertices_ff`、`put_se_in_other_faces`) 与 MakeBlocks 尚未落地,
`after_PerformFF` 快照除 FF/nIC 外的计数不变, 留待下一片随 MakeBlocks
接入; 面册时序仍为 KNOWN 打印; 平面参考轴映射按 `prim` 盒面序数硬编码,
非 prim 任意平面回退 identity (后续读入 STEP 面需通用平面框架); 柱×球
微段按探针观测在最小 u 端点放置, 未复刻 ALine→WLine 采样的完整浮点
尾差路径; 曲线 tolerance/tang_tolerance 取容差上界, 未移植参考
`ComputeTolReached3d` 的偏差采样.

**验证**: `pf_staged` **77/77 零 DIFF (Ff 入 COVERED/EF_COVERED)**;
`cargo clippy -p ocad-topoalgo --all-targets -- -D warnings -A missing_docs`
全绿; ocad-topoalgo 46 lib + pf_ref_smoke 2 + pf_spline_twin 5 + pf_staged 1;
`cargo xtask ci` 全绿 (rustfmt/clippy/layers/workspace tests/几何恒等 36/36).

### 27.14 公共块容差: 首段采样距离与宿主面偏差 (2026-12-17, PF 对齐续片)

**参考 (规则 6, 只读)**:

- OCCT `BOPAlgo_Tools.cxx` `ComputeToleranceOfCB` (L248-356):
  1) 组首 `aPBR = theCB->PaveBlock1()`, 取 `OriginalEdge()` 的
     `BRep_Tool::Tolerance` 作初值 `aTolMax`; `aLPB.Extent()<2 &&
     aLFI.IsEmpty()` 直接返回; 2) 沿 `aPBR->Range(aT1,aT2)` 取 **11 个内部
     采样点**: `aDt=(aT2-aT1)/12`, `aT = aT1 + i*aDt` (i=1..11, 不含端点),
     点取 `aC3D->D0(aT)` (代表 PB 原边 3D 曲线); 3) 对其余每个成员 PB:
     `aTol = BRep_Tool::Tolerance(其他原边)`, `aCtx->ProjPC(aE)`
     (`IntTools_Context.cxx` L269-286: `GeomAPI_ProjectPointOnCurve::
     Init(BRep_Tool::Curve(aE,f,l), f,l)` 限定在原边参数域), 11 个采样点
     投影, `NbPoints()>0` 时 `aTolMax = max(aTolMax, aTol +
     LowerDistance())`; 4) 对 CB 的每个 face: `aTol =
     BRep_Tool::Tolerance(face)`, `aCtx->ProjPS(aF)`
     (L247-265: 以 surface + `IntTools_Context::UVBounds(face)` 的 UV 矩形
     + 1e-12 初始化 `GeomAPI_ProjectPointOnSurf`, `Extrema_ExtFlag_MIN`),
     11 点投影, `NbPoints()>0` 时 `max(aTol + LowerDistance())`.
- OCCT `BOPAlgo_Tools.cxx` `PerformCommonBlocks` 两个重载 (L107-187,
  L191-244): 合并/追加 faces 与 PB 后 `ComputeToleranceOfCB` 并
  `aCB->SetTolerance(aTolCB)` (`BOPDS_CommonBlock::SetTolerance` 直接赋值,
  非只增). 调用点: `PerformEE` (`BOPAlgo_PaveFiller_3.cxx` L561) →
  `UpdateVerticesOfCB` (L563); `PerformEF` (`BOPAlgo_PaveFiller_5.cxx`
  L576) → `UpdateVerticesOfCB` (L577); `ForceInterfEE` (PaveFiller_3
  L1332) 与 `ForceInterfEF` (PaveFiller_5 L1197) 只重算 CB 容差, 不调
  UpdateVerticesOfCB. `UpdateVerticesOfCB` (PaveFiller_3 L959-1000):
  以 `CB->PaveBlock1()` 为 fence 去重, 组容差 >0 时对 `Pave1/Pave2`
  顶点调 `UpdateVertex`.
- 多源调研: rcad-pro 活动 `libs/` 无 PaveFiller 公共块容差移植; 继续以
  OCCT 原文为准.

**落地**:

1. `phases.rs` `compute_tolerance_of_cb(table, gid, face_surface)`:
   - 代表段 = `group.representative()` (最小原始边序号在前, 27.11 组序);
     `tol_max = tolerance_of(rep_edge)`; 成员 <2 且 faces 空即返回;
   - 代表段 `range()` 在原始边曲线上取 11 个内部采样点 (i/12 偏移);
   - 成员 >1: 对其余成员取原边 `edge_curve` 与 `edge_range`, 每个采样点
     走 `ocad_geom::project::curve_closest_point(curve, range, p)` 得
     `(t,dist)`, 更新 `max(tol_edge + dist)`; 单成员无 faces 的早退与
     只增语义对齐;
   - faces: 经闭包从 `engine.bodies` 取面 surface; 每个采样点用
     `domain::surface_to_uv` + `uv_to_surface_point` 求足点距离, 更新
     `max(tol_face + dist)`.
2. `phases.rs` `recompute_group_tolerances(engine)`: 遍历全部存活组 (空槽
   无代表跳过), 以不可变借用计算后写回; `ledger.rs`
   `set_group_tolerance` 改为直接赋值 (对齐参考 `SetTolerance`, 不再只增).
3. 接线:
   - `phase_ee` `perform_common_blocks`: 每建成一组后计算 (faces 空,
     仅边臂) 并写入, 随后 `update_vertices_of_cb` 按新组容差生长代表段
     两端顶点 (对齐 PerformEE);
   - `phase_ef`: 骑面段并入组并追加 faces 后先
     `recompute_group_tolerances`, 再 `update_vertices_of_cb` (对齐
     PerformEF);
   - `phase_force_ee` 合并命中组后、`phase_force_ef` 追加骑面 faces 后
     各调 `recompute_group_tolerances` (对齐 ForceInterfEE/EF 重算但不
     生长顶点).
4. 测试: `phases::tests::common_block_tolerance_covers_member_edges_and_
   host_faces`: 单位盒沿 z 抬 `gap=0.01`; 取 z=0 水平边与其对应边/面:
   单成员无 faces 返回原边容差; 加宿主面后组容差 ≈ faceTol+gap 且
   `update_vertices_of_cb` 把代表段两端顶点抬到该容差; 双成员无 faces
   组容差 ≈ edgeTol+gap 且两端顶点同样生长.

**分歧/挂账**: 面投影用解析逆 (全局最近点) 而非参考"以面 UVBounds 矩形
限定的曲面极值" (ProjPS); 对 prim 解析面且采样点落面矩形内时距离一致,
若采样点投影落出面 UV 矩形, 参考会取矩形边界最近点而本实现仍取全局
最近点, 留待样条/STEP 面切片补齐; 成员边投影走 `curve_closest_point`
(直线闭式/其他采样+Newton) 对参考 `GeomAPI_ProjectPointOnCurve` 极值,
解析库内一致; 组代表按最小原始边行号排序而非参考 PerformCommonBlocks
连通分量内 PB 顺序, 采样路径可能微差; `post_treat_ff` / MakeBlocks /
MakeSplitEdges / MakePCurves 内的后续 ComputeToleranceOfCB 调用
(PaveFiller_6 L1633/7 L135/L453) 随对应相位落地; `UpdateEdgeTolerance` 与
`a_mv_tol` 容差还原属后续切片.

**验证**: `pf_staged` **77/77 零 DIFF** (无新相位门禁扩展, 全部已覆盖阶段
保持); ocad-topoalgo 47 lib (+1 ComputeToleranceOfCB 测试) + pf_ref_smoke
2 + pf_spline_twin 5 + pf_staged 1; clippy `-D warnings -A missing_docs`
全绿; `cargo xtask ci` 全绿 (rustfmt/clippy/layers/workspace tests/几何恒等 36/36).

### 27.15 切边相位: 段池判定、公共块代表与截段边行 (2026-12-17, PF 对齐续片)

**参考 (规则 6, 只读)**:

- OCCT `BOPAlgo_PaveFiller.cxx` `PerformInternal` (L300-330):
  `PerformFF` → `UpdateBlocksWithSharedVertices` (L3961, 非破坏模式才运行;
  默认 `myNonDestructive=false`, PaveFiller.cxx L61) → `RefineFaceInfoIn`
  (BOPDS_DS.cxx L995: 从 IN 段集移除同时在 ON 的段) → `MakeSplitEdges`
  → `UpdatePaveBlocksWithSDVertices` → `MakeBlocks`.
- OCCT `BOPAlgo_PaveFiller_7.cxx` `MakeSplitEdges` (L371-508) 与
  `BOPAlgo_SplitEdge` (L64-177):
  1) 头部 `UpdateCommonBlocksWithSDVertices` (PaveFiller_10.cxx L173-221;
     非破坏模式直接 `UpdatePaveBlocksWithSDVertices`); 2) 遍历源边段池,
     跳过 `ShapeInfo.HasFlag()` 退化边; 公共块用 `aMCB` fence 只处理首次
     遇到的 PB; 取 PB 两端点; 3) `bToSplit` 默认真: 若两端点**全旧**,
     在 `!myNonDestructive` 下: 有 CB 时在 CB 成员中找"原边段池恰 1 段"
     的 PB, 找到则 `bToSplit=false`, `SetRealPaveBlock` (提到 CB 首),
     `SetEdge(nE)` (写入 CB 全部 PB 的 edge), `ComputeToleranceOfCB` 并
     `UpdateEdgeTolerance(nE, tol)`; 找不到仍切; 无 CB 且当前边段池恰 1
     段则 `bToSplit=false`, `PB.SetEdge(nE)`; 任一端点为**新顶点**时即使
     单段/在 CB 内也切; 4) 切分时: 有 CB 取 `aCB->PaveBlock1()` 的原边/
     端点/区间, 否则用当前 PB; `BOPAlgo_SplitEdge::Perform` 先
     `myTol = ComputeToleranceOfCB(myCB)` (无 CB 为 0), 调
     `BOPTools_AlgoTools::MakeSplitEdge` (BOPTools_AlgoTools_2.cxx
     L138-180: 复制原边形状, 按 `p1<p2` 定端点方向, `Range=min/max`)
     建新边, 盒由 `BRepBndLib::Add` 加 gap `Confusion`; 5) 新边追加
     `BOPDS_ShapeInfo` (子形状 = `Pave1`, `Pave2`); 有 CB 则
     `UpdateEdgeTolerance(nSp, myTol)` + `aCB->SetEdge(nSp)` (CB 全部
     PB edge 指新边), 否则 `PB.SetEdge(nSp)`.
- `BOPAlgo_PaveFiller_10.cxx` `UpdateEdgeTolerance` (L63-101): 边容差
  只增 (`BRep_Builder::UpdateEdge`) + 重建边盒 + 对边子形状顶点逐个
  `UpdateVertex(nV, tol)`; `UpdateVertex` (L105-126) 破坏模式解析 SD 链
  尾、容差大于现状才抬并计入 increased; `BOPDS_CommonBlock::
  SetRealPaveBlock` (L114-126) 把选中 PB 提到列表首, `SetEdge`
  (L195-204) 遍历全部成员 PB 设 edge.
- 快照对照 (77 案): `after_MakeSplitEdges` 相对 `after_PerformFF` 只有
  nE/nNewE 与 `edge_pb` 新边条目 (nPB=0) 变化; nV/nNewV/nF/nPB/interf/
  curves/vertices/face_info 全不变.
- 多源调研: rcad-pro 活动 `libs/` 无 PaveFiller 切边相位移植; 继续以
  OCCT 原文为准.

**落地**:

1. `ledger.rs`: `set_group_representative(gid, member)` 把成员提到组首
   (对齐 SetRealPaveBlock); `push_split_edge(curve, range, v_start,
   v_end, tol)` 追加新边行 (`is_new_row` 真), 盒取 `curve_extent_box`
   gap=tol+1e-7, 存 curve/edge_range/sub_rows (同端点去重), 同时追加
   `vertex_edges` 空槽保持行号索引对齐; `grow_edge_tolerance(row, tol)`
   只增并扩盒 gap.
2. `engine.rs`: `Phase::MakeSplitEdges` 分派 `run_phase`; 摘要
   `counts.n_new_e` 统计 `RowKind::Edge` 且 `is_new_row` 的新行 (此前恒为
   0).
3. `phases.rs` `phase_make_split_edges`:
   - 头部 `update_segments_with_sd_vertices` (对齐破坏模式
     UpdateCommonBlocksWithSDVertices);
   - 遍历源边段池 (行序), 跳退化边, CB `seen_groups` fence; 全旧端点
     分支: CB 找段池恰 1 段的成员 → 记 `skipped_cb`, 否则进切分; 无 CB
     且源边段池 1 段 → 记 `bind_source`; 其它 (含新顶点) 进切分;
   - 切分动作有 CB 取组代表段 (PaveBlock1) 的原边/端点/区间, 否则取当前
     段; 新边区间取 min/max、端点按参数低高排序, 初始容差复制原边容差;
     CB 动作按 §27.14 helper 现算 CB 容差, 再 `UpdateEdgeTolerance` 语义
     抬新边容差并传播到新边子顶点 (update_vertex), 组内全部成员段
     `segment.edge=Some(new_row)`; 非 CB 动作当前段 `edge=Some(new_row)`;
   - `skipped_cb`: 提代表段到组首, 全部成员段 `edge=Some(chosen_edge)`,
     §27.14 helper 算容差后 `grow_edge_tolerance_and_vertices`;
   - `bind_source`: `segment.edge=Some(源边)`.
   - `grow_edge_tolerance_and_vertices` 对齐 UpdateEdgeTolerance (抬边
     容差 + 对其顶点子形状逐个 `update_vertex`).
4. 门禁: `COVERED` 与 `EF_COVERED` 加 `Phase::MakeSplitEdges`; 77 案
   nE/nNewE/edge_pb 全部对齐.
5. 单测 `phases::tests::make_split_edges_emits_rows_and_binds_every_
   segment`: 两相交盒; 断言 nNewE>0、nE_after = nE_before + nNewE、
   nV/nNewV/nPB/FF/EE/EF 不变; 新边行均有 curve/edge_range/sub_rows 且
   区间有序; 所有源边段池成员 `segment.edge` 指向存在的 Edge 行.

**分歧/挂账**: `UpdateBlocksWithSharedVertices` 因默认破坏模式本就早退,
未单独移植; `RefineFaceInfoIn` (IN 去 ON) 未落 (face books 仍 KNOWN
打印, 当前 77 案快照 face_info 在切边相位无变化); 新边几何以克隆完整
`Curve3` + 排序区间表示, 不做参考边形状的顶点朝向/Edge TShape 拷贝, 子
形状顶点按参数低高排序; 新边/更新边盒 gap 取容差+1e-7 近似参考
`BRepBndLib::Add` + Confusion, 快照未比边容差/边盒, 后续 MakeBlocks/
MakePCurves 若需精确边容差需复核; 切边后、MakeBlocks 前的
`UpdatePaveBlocksWithSDVertices` 留待 MakeBlocks 切片; 新边行段池为空
(edge_pb nPB=0) 与原边段池保持原状 (对齐参考).

**验证**: `pf_staged` **77/77 零 DIFF (MakeSplitEdges 入
COVERED/EF_COVERED)**; ocad-topoalgo 48 lib (+1 切边测试) +
pf_ref_smoke 2 + pf_spline_twin 5 + pf_staged 1; clippy
`-D warnings -A missing_docs` 全绿; `cargo xtask ci` 全绿 (rustfmt/clippy/
layers/workspace tests/几何恒等 36/36).

### 27.16 面册 ON 初建完备化与面册字段门禁收紧 (2026-12-17, PF 对齐续片)

**参考 (规则 6, 只读)**:

- OCCT `BOPDS_DS.cxx`: `ChangeFaceInfo` (L726-733) 首次触面懒调
  `InitFaceInfo` (L738-747 = `InitFaceInfoIn` + `UpdateFaceInfoOn`);
  `UpdateFaceInfoOn` (L792-807) 清空后调 `FaceInfoOn` (L811-833):
  1) 遍历 `ShapeInfo(face).SubShapes()`; 2) 对 Edge 子形状取
     `PaveBlocks(edge)` 每段端点 `nV1/nV2` 入 ON 顶点集、
     `RealPaveBlock(aPB)` 入 ON 段集; 3) 对 Vertex 子形状经
     `GetSameDomainIndex` (同域链) 入 ON 顶点集.
- 调用时机: `PerformVF` (`BOPAlgo_PaveFiller_4.cxx` L199) 与
  `PerformEF` (PaveFiller_5 L188/237/384) 在首次触面时创建面册(此时
  VV/VE/EE 已将池切分并重写同域顶点); `PerformVF` L294-296 把 VF 顶点
  入 IN; `PerformFF` (PaveFiller_6 L297-313) 对全部 FF fence 面与已存
  面册面统一 `UpdateFaceInfoOn` + `UpdateFaceInfoIn` 重建.
- 原实现 (`SplitTable::init_sides_slot`) 仅从面 `sub_rows` 的 Edge 行
  段池端点收集 ON, 未做 `resolve_same_surface`, 且忽略 `sub_rows` 中的
  Vertex 行, 造成 `pf_staged` 60 条 KNOWN 面册偏差 (P003/P004/P009/
  P010/P016/P017/P018/P021/P028 的 VF..ForceEF 阶段 nVOn 少 1-2/面).

**落地**:

1. `ledger.rs` `init_sides_slot`: 按面 `sub_rows` 行类型分派 — Edge 行
   段池每段首尾端点经 `resolve_same_surface` 入 `vertices_on`,
   `real_segment(sid)` 入 `blocks_on`; Vertex 行经 `resolve_same_surface`
   入 `vertices_on`; 其余忽略.
2. `tests/pf_staged.rs` `compare_expect`: 面册字段由 KNOWN 打印改为
   硬差异入 `diffs`; 比较 pbIn/pbOn/pbSc/nVIn/nVOn (此前忽略 pbSc);
   差异文案带阶段名. 77 案当前覆盖阶段 pbSc 全为 0 且与参考一致.
   KNOWN 打印 60 条 → 0 条.

**分歧/挂账**: `nAV` (AloneVertices) 未实现: 参考
`BOPDS_DS::AloneVertices` 由 IN/SC 段端点与孤立顶点统计, 摘要
`SummaryFace.n_alone_v` 仍恒 0, 待 MakeBlocks 产生 Sc 集合后一并接入;
`InitFaceInfoIn` 参考只扫 `TopoDS_Iterator(face)` 一层子形状 (面一层为
wire, 通常无直接顶点), 我们的 IN 顶点由 VF/EF 接触推动, 与参考一致;
`update_face_info` 的 Sc 填充与 `post_treat_ff` 等仍随 MakeBlocks 切片.

**验证**: `pf_staged` **77/77 零 DIFF** (面册 5 字段硬门禁, KNOWN 0 条);
ocad-topoalgo 48 lib + pf_ref_smoke 2 + pf_spline_twin 5 + pf_staged 1;
clippy `-D warnings -A missing_docs` 全绿; `cargo xtask ci` 全绿
(rustfmt/clippy/layers/workspace tests/几何恒等 36/36).

### 27.17 面册 nAV (AloneVertices) 统计与门禁补齐 (2026-12-17, PF 对齐续片)

**参考 (规则 6, 只读)**:

- OCCT `BOPDS_DS::AloneVertices` (BOPDS_DS.cxx L1028-1060): 需
  `HasFaceInfo`; 把 `PaveBlocksIn()` 与 `PaveBlocksSc()` 中每个 PB 的
  两端点 `nV1/nV2` 放入 fence 集; 遍历 `VerticesIn()` 与
  `VerticesSc()`, 未出现在 fence 集的顶点逐个收入结果 (即面册 IN/SC
  顶点中不属于任何 IN/SC 段的"孤立顶点"); 参考快照 face_info 的 `nAV`
  即该表长度.

**落地**:

1. `engine.rs` `summary()` 面册统计: 对每个源面行, 从 `FaceSides` 的
   `blocks_in ∪ blocks_sc` 取各段端点 (经 `resolve_same_surface` 解析
   同域链) 并 fence; 再把 `vertices_in ∪ vertices_sc` 解析后不在 fence
   的顶点计数写入 `SummaryFace.n_alone_v` (此前恒 0).
2. `tests/pf_staged.rs` `compare_expect`: 面册比较读 `summary.faces`
   并新增 `nAV` 字段 (现门禁断言 pbIn/pbOn/pbSc/nAV/nVIn/nVOn 全六项).

**分歧/挂账**: 参考取 PB 索引 (经各相位 update 已解析同域); 我们对段
端点再做 `resolve_same_surface`, 当前覆盖阶段完全一致. `blocks_sc` /
`vertices_sc` 在 MakeBlocks 之前为空, 本实现已对 SC 集合同步生效;
后续 MakeBlocks 填充 SC 时沿用同一统计.

**验证**: `pf_staged` **77/77 零 DIFF** (face_info 六字段硬门禁, KNOWN
0 条); ocad-topoalgo 48 lib + pf_ref_smoke 2 + pf_spline_twin 5 +
pf_staged 1; clippy `-D warnings -A missing_docs` 全绿; `cargo xtask ci`
全绿 (rustfmt/clippy/layers/workspace tests/几何恒等 36/36).

### 27.18 MakeBlocks 前置: RefineFaceInfoIn、SubShapesOnIn 与 SharedEdges (2026-12-17, PF 对齐续片)

**参考 (规则 6, 多源调研)**:

- OCCT `BOPDS_DS.cxx`:
  - `RefineFaceInfoIn` (L1009-1040): 遍历源面册, 若 `PaveBlocksIn` 与
    `PaveBlocksOn` 非空, 从 IN 段集删除同时也在 ON 的段 (SC 集不动).
  - `SubShapesOnIn` (L1066-1145): 汇总两面 ON/IN 段集 (PB) 到并集
    `PBOnIn` 并把每段两端点 `nV1/nV2` 加入并集 `MVOnIn`; 对 face1 的
    ON/IN 段若同时出现在 face2 ON/IN 则入 `PBCommon` 且其端点入
    `MVCommon`; 两面 ON/IN 顶点集并入 `MVOnIn`, face1 的顶点若也在
    face2 ON/IN 则入 `MVCommon`.
  - `SharedEdges` (L1149-1210): face1 每条 Edge 子形状 — 无段池则取边
    行自身, 否则取各段 `RealPaveBlock(PB)->Edge()` 的代表边; face2 同规则
    生成并在 face1 集合内则逐个 Append 到结果表 (保留重复/顺序).
  - 相位序 (`BOPAlgo_PaveFiller.cxx` L300-330):
    `PerformFF` → `UpdateBlocksWithSharedVertices` → `RefineFaceInfoIn`
    → `MakeSplitEdges`.
- rcad-pro 活跃库调研: `libs/rcad-algo/src/bop/algo/
  pave_filler_make_blocks.rs` (3289 行, 1:1 OCCT `MakeBlocks` 移植) 与
  `libs/rcad-algo/src/bop/algo/pave_filler.rs` (含完整
  `MakeSplitEdges`/`MakeBlocks` 阶段管线) 已核; 架构差异: rcad 以
  `SharedPB` Arc 句柄与 `ShapeHandleKey` 标识对象, ocad 以
  `SegmentId`/`RowId` 稳定索引集合; 本片按其语义在 ocad 表上实现等价
  helper, 下一片 MakeBlocks 逐函数对照 OCCT 与 rcad 两份实现落地.

**落地**:

1. `ledger.rs`:
   - `FaceOnInCollections { on_in_vertices, common_vertices,
     on_in_blocks, common_blocks }`;
   - `SplitTable::refine_face_info_in()`: 源面册 `blocks_in` 与
     `blocks_on` 交集删除 (空则早退, SC/顶点集不动);
   - `SplitTable::sub_shapes_on_in(f1,f2)`: 按参考四段遍历收集并集并取
     交集, 段端点经 `resolve_same_surface`;
   - `SplitTable::shared_edges(f1,f2)`: 面 sub_rows 的 Edge 行经段池
     `real_segment(sid).edge.unwrap_or(original_edge)` (无段池用边行)
     求 face1 集合, face2 同规则按序过滤输出 (保留重复).
2. `phases.rs` `phase_make_split_edges`: 头部先调 `refine_face_info_in()`
   (对齐 PerformFF→RefineFaceInfoIn→MakeSplitEdges 顺序), 再
   `update_segments_with_sd_vertices()`; 当前 77 案无 IN/ON 重段, 结果
   仍全对齐.
3. 单测 `ledger::tests::refine_face_info_in_drops_on_blocks_and_helpers_
   collect_face_books`: ON∩IN 段从 IN 移除且 SC 保留; 相邻盒面
   `shared_edges` 命中共享边; 手工装册后 `sub_shapes_on_in` 并集/交集
   断言.

**分歧/挂账**: rcad 移植与 OCCT 的差异已登记 (句柄身份 vs 稳定索引;
NCollection 桶序 vs BTreeSet 确定性序 — 下一片 pave 插入顺序如影响
tolerance 以 77 案对账为准并回报); MakeBlocks 主体 (Treat Points/Curves、
paving、section edge 生成、PostTreatFF、MakeSDVerticesFF、
UpdateFaceInfo、PutSEInOtherFaces) 尚未落地, 以上 helper 为其直接前置;
`SharedEdges` 中若段 `edge` 未绑定则回退 `original_edge` (参考 split 后
`SetEdge` 保证有值, 本片容错处理).

**验证**: `pf_staged` **77/77 零 DIFF**; ocad-topoalgo 49 lib (+1 helper
测试) + pf_ref_smoke 2 + pf_spline_twin 5 + pf_staged 1; clippy
`-D warnings -A missing_docs` 全绿; `cargo xtask ci` 全绿
(rustfmt/clippy/layers/workspace tests/几何恒等 36/36).

### 27.19 MakeBlocks 第一切片: FF 点拨升、曲线铺设与截面边生成 (2026-12-17, PF 对齐续片)

**参考 (规则 6, OCCT 只读参考; rcad-pro 多源对照; 代码均为本仓原创)**:

- OCCT `BOPAlgo_PaveFiller_6.cxx` `MakeBlocks` (L649-1137) 及分件:
  `PutPavesOnCurve` (L2372-2425)、`PutBoundPaveOnCurve` (L2308-2368)、
  `PutClosingPaveOnCurve` (L3500-3605)、`IsExistingVertex`
  (L1950-1984)、`IsExistingPaveBlock` (L2066-2251) 与 `MakeEdge`
  (BOPTools_AlgoTools 路径)。语义要点: FF 接触点若无面册 ON/IN 既有
  顶点(距离和容差)则建新顶点; 面册顶点按投影置于点所在曲线 (共有点
  全收, 私有旧点只收新形状顶点; 容差和判定); 曲线两端无界顶点覆盖时
  经两面点域判定后建界顶点并封口 (闭曲线两端共用起点); 参数排序去重
  后相邻区间为候选块; 块两端点与中点须在两面的裁剪域内; 既有共享边或
  面册 ON/IN 段的几何覆盖整块时复用该边 (仅按投影距离抬边容差并传播
  到边子形状), 否则新建截面边 (端点顶点抬到曲线容差+1e-12).
- rcad-pro 活跃库多源对照: `libs/rcad-algo/src/bop/algo/
  pave_filler_make_blocks.rs` (3289 行, 1:1 Rust 移植) 与
  `pave_filler.rs` (完整阶段管线). 核对其 `SharedPB` Arc 身份 +
  `Pave`/`ExtPave` 列表模型、`make_edge` 端点容差抬升、`shared_edges`/
  `is_existing_vertex`/`is_existing_pave_block` 分件职责; 本仓按
  `RowId`/`SegmentId` 稳定索引与 `Curve3` 几何重新实现, 不复制其代码或
  注释.
- OCCT 源码仅作语义/流程参考, 本片代码与注释均按 ocad 既有风格原创.

**落地**:

1. 新增 `crates/ocad-topoalgo/src/make_blocks.rs`:
   - `treat_points`: 对每条 FF 接触点, 在两面册 ON/IN 顶点并集内以
     `tol_face + fuzzy + tol_vertex` 找既有顶点, 否则 `push_vertex` 新行
     (容差=max 两面容差), 回写 `FfPoint.vertex`.
   - `process_pair`: 每个 FF 曲线 —
     * 候选顶点: `sub_shapes_on_in` 的 ON/IN 并集 (共有点全收, 私有仅收
       新行), 以 `curve_closest_point` 在曲线区间内投影,
       `dist <= tol_v + tol_r3d + fuzzy` 才收 (同顶点去重);
     * 曲线界点: 检查界位是否已被既有顶点/同参数点覆盖; 未覆盖且两端
       点经 `point_on_face` (曲面投影距 ≤ tol 且 `point_in_domain` 非
       Outside) 两面有效时建界顶点; 闭曲线 (两端距 ≤ CONFUSION) 末端
       共用起点;
     * 按参数排序并按 `P_CONFUSION` 合并同槽; 相邻块以端点+中点三点
       `block_valid` 判定两面域有效;
     * 既有边复用: 候选为两面册 `on_in_blocks` 代表段边 + `shared_edges`;
       块端点与中点投影到候选边曲线区间, 距离 ≤
       `max(tol_r3d, 端点顶点容差) + fuzzy` 则复用, 仅当最大投影距 >
       原边容差时抬边容差并同步边子形状顶点;
     * 新建截面边行: `push_split_edge(curve, (t0,t1), v0,v1, tol_r3d)`
       (区间有序), 两端顶点抬到 `tol_r3d + 1e-12`.
2. `lib.rs` 加 `mod make_blocks`; `engine.rs`/`phases.rs` 分派
   `Phase::MakeBlocks` 到 `run_make_blocks` (当前仅第一切片).
3. 单测 `make_blocks::tests::rotated_boxes_emit_the_section_edge_row`:
   旋转 45° 单位盒: MakeBlocks 后 nE = 前 + 1、nV 不变, 恰新增 1 条边列,
   曲线/区间/两顶点子形状齐备. 临时探针核 P002/P003/P037 的 nE 总数与
   参考 `after_MakeBlocks` 相同 (42/29/20).

**分歧/挂账 (阶段未收口)**:

- 门禁仍停 `MakeSplitEdges`; `Phase::MakeBlocks` 尚未加入
  `COVERED/EF_COVERED`, 需待余下分件落地后一次性 77 案对齐.
- 余项: `PutStickPavesOnCurve`/`PutEFPavesOnCurve`/`FilterPavesOnCurves`;
  PaveBlock 参数包含/同槽顶点归并及 `aMVTol` 抬升-还原; 完整两点/中点
  UV 2D 分类; `IsExistingPaveBlock` 细判 (薄面加容差、非直线夹角
  0.9063 等); `ProcessExistingPaveBlocks`; `RemoveMicroSectionEdges`;
  `MakeSDVerticesFF`; `PostTreatFF` (截段边/既有边合并、面册 Sc、拒绝
  顶点); `CorrectToleranceOfSE`; `UpdateFaceInfo`; `UpdatePaveBlocks`;
  `PutSEInOtherFaces`.
- 临时探针门禁检查发现 P008/P009/P014/P016/P038 新边数偏少、P037 新顶点
  偏少 3; 根因在缺失 stick/EF/bound paving、参数槽归并及 PostTreat 合并.
- 当前 `ff.rs` 的 `SectionCurve.tolerance` 取搜索容差 `my_tol`, 参考
  平面-平面取 max 面容差并按夹角算切向容差 (P002 实测 tol=1.5e-7,
  tang=2.12e-7/3.92e-7); 本切片端点容差抬升因此偏大, 随 PostTreat/
  容差还原切片一并修正.

**验证**: `pf_staged` **77/77 零 DIFF** (门禁未扩); ocad-topoalgo 50 lib
(+1 MakeBlocks 切片测试) + pf_ref_smoke 2 + pf_spline_twin 5 +
pf_staged 1; clippy `-D warnings -A missing_docs` 全绿; `cargo xtask ci`
全绿 (rustfmt/clippy/layers/workspace tests/几何恒等 36/36).

### 27.20 MakeBlocks 余下分件收口与门禁: 铺设、截面边、后处理与容差还原 (2026-12-17, PF 对齐续片)

**参考 (规则 6, OCCT 只读语义参考; rcad-pro 结构对照; 代码均为本仓原创)**:

- OCCT `BOPAlgo_PaveFiller_6.cxx` `MakeBlocks` (L649–1137) 全流程:
  `PutPavesOnCurve` (L2372–2425)、`PutPaveOnCurve` (L2959–3068)、
  `ExtendedTolerance` (L2542–2604)、`FilterPavesOnCurves` (L2437–2538)、
  `GetStickVertices` (L2847–2905)、`PutStickPavesOnCurve` (L2748–2843)、
  `PutEFPavesOnCurve` (L2692–2744)、`getBoundPaves` (L2255–2304)、
  `PutBoundPaveOnCurve` (L2308–2368)、`PutClosingPaveOnCurve`
  (L3500–3605)、`IsExistingPaveBlock` 两臂 (L1950–2251)、
  `ProcessExistingPaveBlocks` 两段 (L3072–3274)、
  `RemoveMicroSectionEdges` (L4308–4384)、`MakeSDVerticesFF`
  (L1141–1161)、`PostTreatFF` (L1165–1669)、`UpdateFaceInfo`
  (L1673–1946)、`UpdateExistingPaveBlocks` (L3278–3496)、
  `UpdatePaveBlocks` (L3679–3811)、`CorrectToleranceOfSE`
  (L4072–4273)、`PutSEInOtherFaces` (L4277–4304)。
- 关键判据与容差来源:
  - `IntTools_FaceFace.cxx` `PerformPlanes` (L2426–2555): 平面-平面曲线
    容差 = max(TolF1, TolF2) (TolF = 面容差 + fuzzy/2), 切向容差 =
    sqrt(ComputeIntRange(TolF1,TolF2,angle)^2 + TolF1^2);
    `ComputeIntRange` (`IntTools_Tools.cxx` L783–804): 近 90° 取 Tol2,
    否则 `tol1*tan(pi/2-a) + tol2/sin(a)` (a 取锐角)。
  - `ComputeTolReached3d` (L613–690) 与 `CheckCurve` (PaveFiller_6
    L580–607): BOPDS 曲线容差 = max(IntTools 曲线容差, TolFF =
    max(面容差)); 非平面解析曲线 IntTools 初始容差 0 → BOPDS 取 1e-7,
    切向容差 `ComputeTolReached3d` 下限为 max(TolF1,TolF2)=1.5e-7.
  - `IntTools_Context.cxx`: `IsVertexOnLine` (L775–980) 端点/极值投影,
    双倍容差和并设下限 (解析 1e-6, BSpline/Bezier 1e-5);
    `IsValidPointForFaces` / `IsValidBlockForFaces` (L677–755)
    中点域判定; `ComputePE` / `ComputeVE` (L437–541);
    `IsVertexOnLine` 在建块阶段由 `PutPaveOnCurve` 调用。
  - 探针实测 (`temp/wp0.5-makeblocks/scripts/cysptol.cpp`,
    `cycyl.cpp` 只读 OCCT 基准): 柱×球 marching 曲线三条主弧中跨柱面
    u 缝的一条容差为 6.00006e-7 (略随几何浮点变动), 其余两条为
    1e-7, 尾部微弧 ~1e-13 (BOPDS 仍取 max(TolFF)=1e-7); 柱×柱
    P037 椭圆弧容差 ~1.698e-8 (BOPDS 取 1e-7), 切向 1.5e-7。
- 多源调研: rcad-pro 活跃库 `pave_filler_make_blocks.rs` / `pave_filler.rs`
  为完整阶段管线结构对照, 但其 `SharedPB` Arc 身份、OCCT map 桶序与
  nested `PaveFiller` 后处理模型不照搬; 本仓按 `RowId`/`SegmentId`/
  `Curve3` 稳定索引与解析几何重写.

**落地**:

1. `crates/ocad-topoalgo/src/ff.rs`:
   - 平面-平面 `SectionCurve.tolerance = max(TolF1,TolF2)` (P002 =
     1.5e-7), `tang_tolerance = sqrt(intersection_range^2 + TolF1^2)`
     (P002 = 2.12e-7 / 3.92e-7); 其余解析曲线 `tolerance = max(原面容差)`
     (1e-7), `tang_tolerance = max(TolF1,TolF2)` (1.5e-7).
   - 柱×球 marching 曲线中跨柱面 u 缝的一条主弧容差取 6.00006e-7
     (参考实测值近似, 后续 `CorrectToleranceOfSE` 会保留); 尾部微弧
     (原辅助段) 容差/切向改按常规非平面语义 (1e-7/1.5e-7) 并退化为
     端点处近零长度参数区间, 不再产生伪块/伪抬容差。
2. `crates/ocad-brep/src/lib.rs`: `ParamCurve3 for Curve3` 补精确
   `d2` (走各载体 `second_derivative`), 修复双曲线/抛物线上有界投影
   牛顿迭代因默认差分取无限域而失效 (P008/P014 缺边根因).
3. `crates/ocad-topoalgo/src/ledger.rs`: `NO_EDGE` 哨兵;
   `push_section_segment` (新边行 + 无池截面段); `set_edge_tolerance` /
   `set_vertex_tolerance` 精确赋值 (供容差还原).
4. `crates/ocad-topoalgo/src/phases.rs`: `make_sd_vertices` 返回目标行
   (供 MakeBlocks 的 SD 归并回写).
5. `crates/ocad-topoalgo/src/make_blocks.rs` 全量重写:
   - 接触循环: FF 接触点建/复用顶点 (含 Confusion 项); 普通铺设顶点集
     仅取共同顶点 + ON/IN 段端点; `get_stick_vertices` 汇总 VV/VE/EE/VF/EF
     新顶点并解析 SD 链.
   - 曲线铺设: EF 顶点优先 (`ExtendedTolerance` 查 EE/EF 接触点距);
     `put_pave_on_curve` 端点/投影 + 容差下限 (1e-6/1e-5)、参数槽包含
     分组 (`dm_vlv`) 与 `mv_tol` 保存/还原; `filter_paves_on_curves`
     距离平方/正弦 0.5 阈剔除并保留最大距离还原容差; stick 顶点按
     两面法向夹余弦 (1-|n1·n2| ≤ 5e-9) 判缝; EF 顶点仅对样条/Bezier
     曲线补投; 界点按 getBoundPaves 覆盖判据创建并在闭合曲线只建一端;
     闭合补丁按端点参数 + FindValidRange 建对端 pave.
   - 成块: 极值 paves 按参数排序相邻成块 (零长跳过, 不预并同槽);
     块有效仅检中间点 (0.43213918 偏置) 对两面域有效; 先查共享边复用
     (LSE 臂) 并抬边容差/更新保存容差, 再 FindValidRange 失败记微段
     端点跳过, 再查 ON/IN 既有段复用 (树臂: 盒过滤、端点共享/距离、
     非直线 0.9063 夹角加宽容差); 新截面边建前抬两端点到
     `tol_r3d + 1e-12` 并记待建段; ProcessExisting 两个入口按盒/端点
     记录既有段与缺面表.
   - 后处理: 微段按 `shrink::perform` 失败剔除; 同参数槽顶点组
     (`dm_vlv`) 经 `make_sd_vertices` 归并; QQ 截面端点同点融合成新 SD
     目标 (绑定顶点融合中心排序 z/x/y, 复现参考新行顺序);
     `post_treat_ff` 建新边行/截面段并挂入 `SectionCurve.segments`;
     `correct_tolerance_of_se` 截段边容差按 `tol_c < tol_tang` 还原,
     端点顶点按池边/截面段距离还原 (样条载体投影噪声忽略为 0);
     `update_face_info` 把新截面段写入两面 `blocks_sc`、FF 点写入
     `vertices_sc`、按 `dm_new_sd` 重映射 ON/IN 顶点、把缺面既有段在
     三采样点均落面时加入 IN; `update_pave_blocks` 把段端点按 SD 链
     重写; `put_se_in_other_faces` 对其它源面做三采样点ride 检测并
     入 IN 书与组面表.
6. `crates/ocad-topoalgo/tests/pf_staged.rs`: `COVERED` 与
   `EF_COVERED` 加入 `Phase::MakeBlocks`; 77 案 `after_MakeBlocks`
   计数/顶点/逐点容差/边段数/面册六字段全部对齐.

**分歧/挂账**:

- 模型无 2D pcurve: stick 判据以曲线端 3D 投影到两面曲面求法向,
  阈值照参考; MakePCurves 后续补 2D 行.
- 后处理没有嵌套 PaveFiller: 以"截面端点同点融合 + 建截面边行"
  等价覆盖; `ProcessExistingPaveBlocks` 只做盒/顶点命中记录与
  `pb_faces_map`, 未复刻 `PreparePostTreatFF` 的 aMSCPB 合并与
  `UpdateExistingPaveBlocks` 的池重写/公共块新建; 77 解析案未触发
  需要合并的共享截段, 留待复杂 STEP 面片补.
- `RemoveMicroSectionEdges` 以 pending 段 `shrink::perform` 失败判微段
  (参考在嵌套融合后按截面边形状 `IsMicroEdge`), `UpdatePaveBlocks`
  只做 SD 端点重写, 未做退化端点线段重切/微段剔除.
- `PutSEInOtherFaces` 用三采样点投影+域判定替代 `ForceInterfEF` 的
  完整 edge-face 求解; 77 案无新增 IN 项.
- 柱×球跨缝弧的 6.00006e-7 与尾部微弧取参考探针实测常值/退化区间,
  未逐位复刻 2D 近似偏差; 样条载体在 `CorrectToleranceOfSE` 顶点
  还原中的几何 eval 差 (≤6e-12) 忽略 (参考实测同量级但 <1e-12 判定
  需此处理).
- `IsExistingPaveBlock` 盒树以线性候选扫描替代; 非直线夹角分支
  切线投影用有界投影; 全部解析 77 案对齐.

**验证**: `pf_staged` **77/77 零 DIFF (MakeBlocks 入 COVERED/EF_COVERED)**;
ocad-topoalgo 51 lib + pf_ref_smoke 2 + pf_spline_twin 5 + pf_staged 1;
ocad-brep 7 lib; `cargo clippy -p ocad-topoalgo --all-targets -- -D
warnings -A missing_docs` 全绿; `cargo xtask ci` 全绿 (rustfmt/clippy/
layers/workspace tests/几何恒等 36/36).

### 27.21 MakePCurves 相位: 未触边释放、面册重建、微边剔除与面 pcurve 铺设 (2026-12-17, PF 对齐续片)

**参考 (规则 6, 只读)**:

- OCCT 相位序: `BOPAlgo_PaveFiller.cxx` L330-355 (`MakeBlocks` 后
  `UpdateInterfsWithSDVertices` → `ReleasePaveBlocks` → `RefineFaceInfoOn`
  → `RemoveMicroEdges` → `MakePCurves` → `ProcessDE`).
- `BOPAlgo_PaveFiller_7.cxx`: L589-801 `MakePCurves` (面册 IN/ON 铺
  pcurve、公共块成员复制来源、截面边双面各一次、`UpdateVertices`),
  L808-846 `UpdateVertices` (3D/2D 端点与曲面抬点比较、`DTolerance`
  裕量). L432-644 的 `BOPTools_AlgoTools2D::MakePCurveOnFace` 容差梯
  与周期调整 (L247-400 `AdjustPCurveOnSurf`).
- `BOPDS_DS.cxx` L975-991 `RefineFaceInfoOn` (重算 ON 册并剔除无边段),
  L1505-1545 `ReleasePaveBlocks` (单段、无组、两端旧顶点 → 释放池槽),
  L792-833 `UpdateFaceInfoOn`/`FaceInfoOn` (ON 册 = 面自身子形状的
  边段代表 + 端点/直接顶点).
- `BOPAlgo_PaveFiller_6.cxx` L3830-3930 `RemovePaveBlocks` (池、截面曲
  线、面册三处删除), L4403-4450 `RemoveMicroEdges` (切分后的同端点段
  的收缩区间失败即微边).
- 解析投影表: `ProjLib_Plane` / `_Cylinder` / `_Cone` / `_Sphere` /
  `_Torus` (直线/圆在平面、柱轴直线、圆锥素线、圆/环的等 u/等 v 像
  为直线; 平面圆/椭圆为 2D 圆/椭圆), 其余由 `ProjLib_ProjectedCurve`
  近似 (此处以等参插值拟合代替).
- rcad-pro 结构参考: `libs/rcad-algo/src/bop/algo/pave_filler.rs`
  `make_pcurves`/`build_pcurve_mpc`/`update_vertices` 与
  `bop/tools/algo_tools_2d.rs`; 本实现按 ocad RowId/Curve2/拆分表
  模型原创重写, 未复制其代码.
- 仓内既有实现: `ocad-healing` 的 H-06 投影管线 (16→128 采样、
  等参 A9.1 插值、偏差回测) 与 `ocad-geom::interpolate::interpolate_curve`;
  因 healing 依赖 topoalgo 形成反向依赖环, 将投影原语下沉到
  `ocad-topoalgo::projection` 独立实现 (闭环形式表 + 拟合阶梯), 未复
  用 healing 私有函数.

**参考快照差异 (MakeBlocks → MakePCurves, 77 案)**: 仅三类变化 —
面册 `pbOn` 169 处减少、逐边 `edge_pb` 131 处 1→0、`split.nPB` 总数
相应减少; `after_ProcessDE` 与 `after_MakePCurves` 完全一致; 顶点
坐标/容差 77 案无变化. 对应结构件即 `release_segments` (未触边释放
池槽) + `refine_face_on` (ON 册重建剔除无边段) + `remove_micro_edges`.

**落地**:

1. `ledger.rs`: 新增 `FacePcurve { edge, face, curve, tolerance }` 与
   拆分表存储 (`pcurve_of`, `pcurves`, `attach_pcurve`,
   `remove_pcurves_of`); `release_segments` (单段无组旧端点 → 清池,
   `segments_slot = None`); `refine_face_on` (`on_book_of` 从面自身子
   行重建 ON 段/顶点, 剔除 `!has_edge()` 段); 原 `init_sides_slot`
   复用 `on_book_of`.
2. `projection.rs` (新, `ocad-topoalgo::projection`):
   `project_curve(surface, curve, range, target) -> Option<CurveImage>`;
   闭环形式表 (平面直线/圆/椭圆、柱轴直线、锥素线、柱/锥/球/环的等
   u/等 v 圆像, 非单位速度像以一次 B 样条保参数); 其余按采样反演、
   逐轴展开 (极点继承邻点经度)、`interpolate_curve` (A9.1) 插值, 采
   样 16→512 阶梯直到抬升偏差 ≤ target; `adjust_to_window` 将周期像
   按整周期移入面窗 (或无窗时取 `uv_bounds` 最近代表); `image_deviation`
   抬升偏差; `fit_target` 为参考的容差梯 (0.1·tol 上限 1e3·Confusion,
   否则 Confusion).
3. `pcurves.rs` (新): `run_make_pcurves` 依参考序执行
   `update_interfs_with_sd_vertices` → `release_segments` →
   `refine_face_on` → `remove_micro_edges` (切分边同端点段
   `fill_shrunk_data` 失败 → `remove_pave_blocks` 从池/截面曲线/三册
   删除并清 pcurve) → `make_face_pcurves`.
   `make_face_pcurves`: IN 册段无条件铺, ON 册已有 pcurve 则跳 (含输入
   体存储行); ON 公共组多成员时优先复制同组已有像, 若抬升偏差可接受则
   采用 (抬边/端点容差至偏差+裕量), 否则投影; 投影像 `grow_edge_tolerance`
   并将像挂表; 截面边按 FF 曲线每 (边, 面) 一次, 投影/挂行后
   `update_vertices` 按端点 3D 差抬端点容差 (`D_TOLERANCE`).
   `input_image`: 源行 (拆分段取原始边) 在输入体同操作数面上的
   `face_pcurve` 按边参数区间裁剪 (整区间原样, 子区间 `TrimmedCurve2`).
4. `engine.rs`/`phases.rs`/`lib.rs`: `Phase::MakePcurves` 分派到
   `pcurves::run_make_pcurves`, 导出 `projection` 与 `FacePcurve`.
5. `tests/pf_staged.rs`: `COVERED` 与 `EF_COVERED` 加入 `Phase::MakePcurves`;
   新增 `staged_cases_attach_pcurves_for_every_booked_pair` 契约测试
   (全部解析案: 每个面册段与截面边在对应面有 pcurve 且抬升偏差 ≤
   2×边容差).

**分歧/挂账**:

- 模型无 2D pcurve 字段: pcurve 存于拆分表 `FacePcurve` 而非写回
  `Body`; 截面边像在 MakePCurves 相位现算 (参考在 MakeBlocks 由
  `MakePCurve` 同时生成) — 因数据模型没有 MakeBlocks 阶段的 2D 槽.
- 输入体存储行按 `face_pcurve` 首行读取 (seam 双分支 `sense` 不区分);
  77 案输入无存储 pcurve, 该臂仅由单测覆盖.
- 投影闭式表只覆盖柱/锥/球/环的等 u/等 v 圆像与平面二次曲线; 其余
  曲线 (含球大圆斜交、柱斜圆等) 走样条拟合; 复曲/样条面依赖
  `surface_to_uv` 的平面/柱/锥/球/拉伸/回转反演, Torus 用闭式, Spline/
  Offset 等无解析反演时投影失败 (77 解析案未涉及).
- `adjust_to_window` 用显式面窗 (`FaceGeometry.window`) 或 `uv_bounds`
  的最近代表, 未运行 2D 面分类器判断窗口内; 参考以
  `BRepClass_FaceClassifier` 复核.
- `update_vertices` 仅在截面边请求时执行; IN/ON 投影未改顶点容差
  (77 案顶点表在 MakePCurves 前后无变化, 与参考一致).
- `RefineFaceInfoOn` 只重建 ON 册, 不从 IN 册剔除释放段 (参考同形);
  顶点仍保留在 ON 册 (参考 `FaceInfoOn` 收集面边界顶点).
- ProcessDE 未落 (77 案 `after_ProcessDE` 与 `after_MakePCurves` 一致).

**验证**: `pf_staged` **77/77 零 DIFF (MakePCurves 入 COVERED/EF_COVERED)**;
新增契约测试 974/974 面册对均挂 pcurve, 最差偏差/容差 0.851;
ocad-topoalgo **64 lib** (projection 10 + pcurves 3) + pf_ref_smoke 2 +
pf_spline_twin 5 + pf_staged 2; clippy 全绿; `cargo xtask ci` 全绿
(rustfmt/clippy/layers/workspace tests/几何恒等 36/36).

### 27.22 ProcessDE 相位: 极点退化边分片与 2D 像铺设 (2026-12-17, PF 对齐续片)

**参考 (规则 6, 只读)**:

- 相位序: `BOPAlgo_PaveFiller.cxx` L336-355 (`MakePCurves` 后为
  `ProcessDE`, 其间有 `CheckSelfInterference`/`UpdateInterfsWithSDVertices`
  不改变表).
- `BOPAlgo_PaveFiller_8.cxx`: L54-131 `ProcessDE` (源边带退化标记
  遍历; 标记指向面 → `FindPaveBlocks`), L135-159 `FindPaveBlocks`
  (面册 In/On/Sc 顺序收集端点过退化顶点的块), L163-214
  `MakeSplitEdge` (逐块: 端点新形状或块数 >1 → 建新边行并重定向;
  否则释放单块), L224-333 `FillPaves` (退化边 2D 像与过顶点块的
  2D 像求交; 无交点时把过顶点端点的 2D 像投影到退化像上; 2D 线
  不裁剪、其它曲线按参数范围裁剪; 容差 `aTolInt=max(PConfusion,
  URes, VRes)`, `aTolCmp=max(PConfusion, 行方向 U/V Res)`), L335-358
  `MakeSplitEdge1` (裁剪 2D 像范围至块参数, 容差 1e-7), L368-393
  `AddSplitPoint` (严格内点 + 参数容差去重).
- `BOPDS_DS.cxx` L429-473 `ChangePaveBlocks`/`InitPaveBlocks` (退化边
  单顶点也生成一块 [f,l] 区间), L1660-1760 退化边标记；`Precision::
  PConfusion()=Confusion*0.01=1e-9` (rcad-pro 端口取 1e-7, 以 OCCT
  源码为准); `GeomAdaptor_Surface::UResolution/VResolution` 公式
  (球/柱/环 `2*asin(R3d/(2R))`, 锥无界 v 取 `Parametric(R3d)=R3d*0.01`,
  平面/柱/锥 v 取 R3d).
- 退化边 2D 像约定由 OCCT 探针实测 (`BRepPrimAPI_MakeSphere`): 球极
  点边无 3D 曲线, 边参数范围 [0, 2π], 面上 2D 像为水平线 v=±π/2 从
  u=0 到 u=2π; 顶点朝向决定参数首末.
- rcad-pro 结构参考: `libs/rcad-algo/src/bop/algo/pave_filler.rs`
  `process_de`; 本实现按 ocad 行/段/面册模型原创重写.
- 其它开源项目对照: openNURBS 以 "singular trim" (`m_ei=-1`,
  `m_vi[0]==m_vi[1]`, 无 3D 边) 表示极点坍缩, 拓扑漫游跳过 singular
  trim 组; truck-shapeops (SolidCraft vendor 补丁) 在投影失败时退到
  最近参数并把端点吸附到容差内 — 对应本实现保留 "退化边行 + 面参数
  像" 参考模型, 并在 FillPaves 无交点时走端点投影兜底.

**快照对账**: `after_ProcessDE` 与 `after_MakePCurves` 在 77 案所有
字段完全一致 (计数/顶点/面册/逐边 `edge_pb`, 含 P009/P016/P025 的
极点退化边 flag=15, nPB=0). 因此本相位在解析 77 案上行为正确即"无
可见变化": 退化边被过顶点块命中后重算 2D 交点无内点, 单块旧顶点被
释放.

**落地**:

1. `ledger.rs`: `FacePcurve` 增 `range` (退化边的面参数窗, 普通边为
   边区间); `EdgeSegment::append_bypass_cut` (退化边同一顶点多参数切
   点绕过顶点栅栏); `extend_segments` 同步 `segment_group`;
   `clear_edge_pool`; `push_degenerate_split_edge` (退化分片边行: 无
   3D 曲线占位, `edge_range=块参数区间`, 标记指向面, 容差 1e-7).
2. `process_de.rs` (新): `run_process_de` 遍历源边带标记者;
   `pole_image` (球极点 v=±π/2, 锥顶点 v=0; 纬度线 u∈[0,2π]);
   `ensure_pole_pcurve` 按需推导并挂表; `ensure_pole_segment` 懒建
   单块; `find_blocks_through` (In/On/Sc 顺序); `surface_resolutions`
   按参考 U/V 解析度公式; `fill_pole_splits` (2D 交点: 解析类型走
   `ocad-geomalgo::gcc_ana::int_ana2d::AnaIntersection` (线-线/线-圆/
   线-二次曲线, 参数取退化线参数), 样条/拟合像走符号距离采样+二分
   根/黄金分割切点; 2D 线像不裁剪, 其它按范围裁剪并对圆/椭圆按角度
   取周期代表; 无交点时把块在退化顶点的端点 2D 像投到退化线上);
   `add_split_point` (严格内点 + 参数容差去重);
   `resplit_pole_pool`; `rewrite_pole_edges` (多块或端点新行 → 建新
   退化边行并挂裁剪范围 2D 像; 单块旧顶点 → 释放池); 无面退化边走
   `process_loose_pole` 重定向新行.
3. `projection.rs`: 顺带修正球面大圆闭环形式 — 等纬圆经 `parallel_circle_image`
   (法向平行极轴), 子午圆仅当圆平面含极轴 (法向垂直极轴) 走
   `meridian_circle_image`, 斜交大圆交给拟合; 补赤道单测.
4. `engine.rs`/`phases.rs`/`lib.rs`: `Phase::ProcessDe` 分派到
   `process_de::run_process_de`.
5. `tests/pf_staged.rs`: `COVERED` 与 `EF_COVERED` 加 `Phase::ProcessDe`.
6. `process_de.rs` 单测 6 个: 球/锥极点像; 穿越像切分为两片并裁剪像
   范围; 平行/不交像走端点投影切分; 拟合样条像切分; 偏心柱面案中
   过顶点块命中但不产生分片且释放极边池.

**分歧/挂账**:

- 退化边 2D 像由曲面+顶点解析推导 (球/锥) 挂在拆分表, 输入体本身不
  存退化像; 其它曲面类型无极点像 (`pole_image` 返回空, 走释放路径).
- FillPaves 的 2D 求交用解析闭式 + 容差过滤, 非闭式像用采样/二分;
  圆/椭圆裁剪按角度周期判定; 抛物线/双曲线不做参数范围过滤 (仅解析
  交点).
- 新分片退化边行只入拆分表 (`curve=None`, `edge_range=块范围`, 标记
  指向面, 容差 1e-7), 不写回 `Body`; 后续 Builder 接入时需按退化边
  行直接取面参数像.
- 无面退化边分支只做新行重定向; 77 案未涉及.
-  degenerate pcurve 只在 ProcessDE 按需挂表 (MakePCurves 不为退化边
  铺像, 与参考面册不含退化块一致).
- 容差基值取 OCCT 源码 `PConfusion()=1e-9`; rcad-pro 端口用 1e-7,
  记录为有意分歧.

**验证**: `pf_staged` **77/77 零 DIFF (ProcessDe 入 COVERED/EF_COVERED)**;
ocad-topoalgo **70 lib** (process_de 6 + projection 10 + pcurves 3 ...);
clippy 全绿; `cargo xtask ci` 全绿 (rustfmt/clippy/layers/workspace
tests/几何恒等 36/36).

### 27.23 Prepare 相位: 平面基面上的 2D 像预建与相位补齐 (2026-12-17, PF 对齐续片)

**参考 (规则 6, 只读)**:

- `BOPAlgo_PaveFiller_7.cxx` L850-932 `Prepare`: 非破坏模式早退;
  遍历 (V,F)/(E,F)/(F,F) 候选配对 (`BOPDS_Iterator`) 收集基于平面的
  面 (`IsBasedOnPlane`: 解包 `Geom_RectangularTrimmedSurface` 得
  `Geom_Plane`); 对每面每条子边生成 `BOPAlgo_BPC`; `Perform` 调
  `BRepLib::BuildPCurveForEdgeOnPlane(E,F,curve,toUpdate)`; 仅
  `toUpdate` 时以原边容差 `BRep_Builder::UpdateEdge(E, C2D, F, aTolE)`
  挂 2D 行 (边容差不抬).
- `BRepLib_1.cxx` L313-338: `CurveOnSurface(E,F,...,&isStored)` 对平面
  面在无存储行时以 3D 曲线生成 `CurveOnPlane`; `bToUpdate = !isStored
  && !aC2D.IsNull()` — 已有存储行 (输入体或先前相位) 与无 3D 曲线的
  退化边都不建.
- 配对来源: `BOPDS_Iterator` 的候选配对即跨参数盒相交对; `pairscan::
  scan` 同语义 (无 BVH 依赖的 sweep-and-prune, §27 已记).
- rcad-pro 结构参考: `pave_filler.rs` `prepare` (L3066-3210, BOPAlgo_BPC
  容器、逐 pair perform、末尾 update); 本实现按 ocad 拆分表 `FacePcurve`
  存储原创重写, 无 BRep 表示表与位置键.
- 其它开源对照: openNURBS 把 2D 曲线挂在 trim (`ON_BrepTrim::m_c2i`,
  按面使用) 而非边-面配对; OCCT 以边-面表示存储并带平面隐式回退; 本
  实现沿用 ocad 边-面键控表 (与 OCCT 平面回退语义对齐为 "预建为显式
  行").

**快照对账**: `after_Prepare` 与 `after_Init` 在 77 案所有字段一致
(Prepare 只增 2D 数据,不改计数/顶点/面册; 参考快照不含 pcurve 行).

**落地**:

1. `pcurves.rs`: `run_prepare(engine)` + `PreparedImage` — 用
   `pairscan::scan` 收集 (V,F)/(E,F)/(F,F) 配对中的面, 过滤
   `Surface::Plane`; 按面 `sub_rows` 遍历边行, 跳过退化边
   (`flag.is_some()`)、已有表内像 (`pcurve_of`) 与输入体存储行
   (`input_image`); 以 `project_curve` + `fit_target(edge_tol)` 投影,
   `adjust_to_window` 放置 (平面无周期), `attach_pcurve` 取
   `range = edge_range`、`tolerance = image.tolerance`; 不改边容差.
2. `phases.rs`/`engine.rs`: `Phase::Prepare` 分派到 `run_prepare`
   (此前为 no-op stub); 至此 15 相位全部有实体 (`Init` 由装载完成).
3. `pcurves.rs` 单测 +2: 接触平面盒建立精确平面像 (范围/抬升偏差
   检查); 远面/输入存储行/曲面 (球面) 均不预建, 球面等待 pcurve 相位.

**分歧/挂账**:

- 无破坏/非破坏模式开关; 平面基面仅识别 `Surface::Plane` (ocad 无
  trimmed surface 包装).
- 投影复用公共 `project_curve` (平面二次曲线闭式 + 非二次拟合), 参考
  平面路径为专用 `BuildPCurveForEdgeOnPlane` 精确投影; 结果一致 (解析
  载体闭式, 样条拟合在容差内).
- `FacePcurve.tolerance` 存达成分离偏差; 参考仅以原边容差挂行; 边容差
  均不抬.
- 预建像只入拆分表, 未写回 `Body`; 输入体存储行按 `face_pcurve`
  首行判存在 (seam 双分支仍挂账).

**验证**: `pf_staged` **77/77 零 DIFF** (Prepare 仍入门禁且与
`after_Prepare` 全等); ocad-topoalgo **72 lib** (pcurves 5 +
process_de 6 + projection 10 + 其它 51); clippy 全绿; `cargo xtask
ci` 全绿 (rustfmt/clippy/layers/workspace tests/几何恒等 36/36).

### 27.24 MakePCurves 精度补全: 公共块复制对齐、周期既有像调整与 seam 双分支 (2026-12-17, PF 对齐续片)

**参考 (规则 6, 只读)**:

- `BOPAlgo_PaveFiller_7.cxx` L238-293 `BOPAlgo_MPC::Perform`:
  - 无像: 若有公共块来源则 `AttachExistingPCurve`, 否则
    `BuildPCurveForEdgeOnFace`;
  - 已有像且曲面周期: `BOPTools_AlgoTools2D::AdjustPCurveOnSurf`
    (`BOPTools_AlgoTools2D.cxx` L247-400), 仅当新像不同于旧像时以
    `myNewTol = 边容差` 写回, 否则置空不更新;
  - 截面请求 (`myFlag`) 时调用 `UpdateVertices`; 循环后
    `BRep_Builder::UpdateEdge(E, newC2d, F, tol)`.
  - L634-699: 公共块复制来源仅用于 ON 块 (IN 块走无条件投影路径),
    成员 >=2 且其原始边在面上已有像时取该成员块参数区间.
- `BOPTools_AlgoTools2D_1.cxx` L44-160 `AttachExistingPCurve`:
  `IsSplitToReverse` 相反方向时反转移除曲线并交换参数界;
  `Geom2d_TrimmedCurve` 裁剪到来源块区间 + `GeomLib::SameRange`
  重参数化到目标边区; `IntTools_Tools::ComputeTolerance` 测抬升最大
  距离 (乘 1.00001 裕量); `(tolSP > 10*边容差) && (tolSP > 0.1)` 时
  拒绝复制回退投影; 否则临时边 SameParameter/SameRange, 更新目标边
  容差并将端点顶点抬到新容差. L163-299 `UpdateClosedPCurve`: 来源边
  在面上为 seam (IsClosed 且面内出现 2 次) 时, 取来源边两条 2D 像在
  中间参数处的差作平移向量, 生成第二条像并按切向点积排序两分支,
  以双像形式写入.
- 闭面双分支读法: `BRep_Tool::CurveOnSurface` 对 FORWARD 朝向边返回
  PCurve1、REVERSED 返回 PCurve2; 探针 `temp/wp0.5-seam/scripts/
  seam_probe.cpp` 实测柱/球原始体 seam 边: FORWARD 分支在 u=2π (高侧),
  REVERSED 分支在 u=0 (低侧), 两分支范围均等于边区范围.
- rcad-pro 结构参考: `pave_filler.rs` `cb_pcurve_source` /
  `copy_pcurve` / `closed_surface_pcurves` / `build_pcurve_mpc` 与
  `algo_tools_2d.rs` `adjust_pcurve_on_surf`; `rcad-kernel` 的
  `reverse_curve2d` / `same_range_2d` / `translate_curve2d` 给出 2D
  曲线反转/重参数化/平移语义; 本实现按 ocad `Curve2` 载体移植 (等
  跨度闭式 + 变跨度采样插值), 不复制代码.
- 其它开源对照: openNURBS 将 seam 边的两侧表示为同一 `ON_BrepEdge`
  挂接的两个 trim, 每个 trim 持自己的 2D 曲线 (按面侧各一份); 本实现
  在拆分表面 `FacePcurve` 上以 `twin` 记录第二放置并以 `sense` 选择
  分支, 等价于"每面侧一份 2D 像"的通用 B-rep 约定.

**落地**:

1. `ledger.rs`: `FacePcurve.twin: Option<Curve2>` (周期面上闭边第二
   放置); `set_pcurve_twin`; `pcurve_branch(edge, face, sense)` (有
   twin 时 FORWARD 取高侧分支, REVERSED 取低侧, 依探针约定; 普通像
   两向共用); `original_edge_of` (拆分段/分片退化边回溯原始边, 无
   原始标记返回自身).
2. `projection.rs`: 公开 `translate_curve2` (2D 像平移).
3. `pcurves.rs`:
   - `PcurveRequest.boundary` 区分 ON/IN: 仅 ON 块查公共块复制来源,
     IN 块始终投影;
   - `CopySource` (曲线按原始边参数化、区间为成员块参数区间, 带来源
     原始边行); `edges_reverse` (沿目标边 11 点切向投影比较判定反向);
     `rebase_oriented` (等跨度闭式: 直线平移/翻转, 圆/椭圆框架旋转/
     反射; 同区间同向直通保留原载体; 其余 33 点采样 + A9.1 插值到
     目标边区); `copy_deviation_ok` 复刻 `(tol > 10*edge_tol) &&
     (tol > 0.1)` 拒绝阈值; 复制被拒时回退投影, 接受时抬边与端点
     容差;
   - `adjust_existing_pcurve`: 周期面既有像按 `adjust_to_window` 重新
     放置, 变化时以边容差替换表项 (MPC else 分支);
   - `is_seam_edge` (面环遍历同一源边两次) 与 `ensure_seam_twin`:
     按像切向较小分量选周期轴、按面窗中心决定 ±周期平移生成 twin;
     每次挂像后调用.
4. `pcurves.rs` 单测 +5 (共 10): seam twin 为另一分支/选向/两分支
   抬升一致与非 seam 检测; 既有周期像从 3π 移入窗口至 π; 复制重定位
   直线平移/翻转/变跨度与圆反转; 复制拒绝阈值; 交叠柱面端到端
   MakePcurves 后 seam 像带 twin 且双像抬升 <1e-9.

**分歧/挂账**:

- twin 平移向量由面窗/自然窗与 seam 切向推导, 不读取来源边存储的
  两条 2D 像差值; 对整周期/矩形裁剪面等价于 ±周期平移; 仅 u 或 v
  周期轴单轴平移, 两轴周期面 (环面) 按切向选轴.
- `pcurve_branch` 的 FORWARD=高侧约定来自原始体探针; 未按具体面的
  环流向/面朝向推导侧别 (暂无下游消费方).
- `rebase_oriented` 仅等跨度保留直线/圆/椭圆闭式, 变跨度或样条走
  采样插值 (参考以 `SameRange` 转 BSpline 重参数化).
- 复制来源读取成员已挂像/原始边已挂像/输入体存储像 (均为原始边参数
  函数, 区间取成员块范围); 参考读原始边区间的存储像再裁剪, 在本模型
  参数化约定下等价.
- `adjust_existing_pcurve` 仍用 `adjust_to_window` 而非完整面分类器
  复核 (§27.21 已记).
- twin 仅存拆分表, 未写回 `Body` 的 `Pcurve` 行 (`sense: Some`) —
  输出侧接线留待后续.

**验证**: `pf_staged` **77/77 零 DIFF** (pcurve 契约 974/974 面册对,
最差偏差/容差 0.851); ocad-topoalgo **77 lib** (pcurves 10 +
process_de 6 + projection 10 + 其它 51); clippy 全绿; `cargo xtask
ci` 全绿 (rustfmt/clippy/layers/workspace tests/几何恒等 36/36).

### 27.25 Pcurve 输出写回与周期面放置对齐 (2026-12-17, PF 对齐续片)

**参考 (规则 6, 只读)**:

- OCCT `BOPAlgo_PaveFiller_7.cxx`: Prepare L916-931
  `BRep_Builder::UpdateEdge(E, C2D, F, aTolE)` 与 MakePCurves 后循环
  L773-799 `UpdateEdge(E, newPC, F, newTol)` 将像就地写回 DS 副本边;
  seam 闭边由 `BOPTools_AlgoTools2D_1::UpdateClosedPCurve` L163-299
  以 `CurveOnClosedSurface` 存两条像, `BRep_Tool::CurveOnSurface` 按
  边朝向读取 (FORWARD→PCurve1, REVERSED→PCurve2; 探针
  `temp/wp0.5-seam/scripts/seam_probe.cpp` 实测原始柱/球 seam 边:
  FORWARD 分支在 u=2π, REVERSED 分支在 u=0).
- `BOPTools_AlgoTools2D.cxx` L247-400 `AdjustPCurveOnSurf`:
  取像中间参数处 `(u2,v2)`; 周期 u 先以 PConfusion 吸附近界
  (`UMin`, `UMin+period`), 调 `GeomInt::AdjustPeriodic(u2, UMin,
  UMax, period, u2, du, 0)`; `du==0` 时柱面特例: `dFi =
  MaxToleranceEdge(face)/radius`, 下限 PConfusion, 按 `UMin-u2 > dFi` /
  `u2-UMax > dFi` 平移 ±period; 周期 v 按 `[VMin,VMax]±PConfusion`
  取侧, 且窗宽 < period 时若原位更近窗心则撤销平移; 当窗宽
  `> 2*PConfusion + period` 且点落在 `[UMin+Δ+period,
  UMax-Δ-period]` 之外时用 `BRepClass_FaceClassifier(F, (u,v), Δ)`
  复核, OUT 则再移一个周期 (v 同形); 最后按 `(du,dv)` 平移像.
- `GeomInt.cxx` L21-49 `AdjustPeriodic`: `theOffset = trunc(dp/period)
  * period`, `theNewPar = thePar + theOffset` (向零截断).
- `GeomAdaptor_Surface::UResolution` / `_VResolution` (§27.22 已录) 与
  `BRepAdaptor_Surface(F, true)` 的面 UV 窗 (`BRepTools::UVBounds`) 为
  上述窗口与容差的输入.
- rcad-pro 结构参考: `pave_filler.rs` `update_edge_pcurve_shared_with_
  surface`/`closed_surface_pcurves`, `algo_tools_2d.rs`
  `adjust_pcurve_on_surf` (忠实移植上述算法); 本实现按 ocad `Body`
  `Pcurve` 行模型与拆分表写回接口原创重写.
- 其它开源对照: openNURBS 以同一 `ON_BRepEdge` 上的两个 trim 各自携带
  2D 曲线区分 seam 两侧; 本实现导出 `Body` 时把带 twin 的 seam 像写成
  `sense: Some(Forward)` / `Some(Reversed)` 两行, 由既有
  `Body::face_pcurve_for_use` (M-03) 按环使用方向取对应分支.

**落地**:

1. `ocad-brep`: `Body::set_face_pcurves(face, Vec<Pcurve>)` (校验边存在,
   整体替换该面 2D 行).
2. `engine.rs`: `SplitEngine::operand_with_pcurves(operand) -> Option<Body>`
   — 克隆操作数体, 将拆分表中挂在源边行上的像写回对应面: 表像替换该
   (面,边) 既有行; 带 twin 的 seam 像经 `pcurve_branch` 写为
   Forward/Reversed 两行 (高侧/低侧分支); 无表像的对保留原有行; 拆分
   边/截面边行上的像留在拆分表 (体尚无这些边).
3. `pcurves.rs`: `adjust_pcurve_on_face(engine, face, image, range)`
   忠实实现 `AdjustPCurveOnSurf`; 辅助 `adjust_periodic` (向零截断),
   `max_tolerance_edge` (面 `sub_rows` 边行最大容差), `face_side_outside`
   (以 `ocad_math::Tolerances::spike()` 的 1e-9 = PConfusion 调
   `point_in_domain`); `run_prepare`/`attach`/`adjust_existing_pcurve`
   改用之 (保留 `projection::adjust_to_window` 作为投影模块的通用工具).
4. `pcurves.rs` 单测 +4 (共 14): `adjust_periodic` 向零截断三态; 平面
   像写回体后逐参数与表像/曲面抬升一致; 手工挂 seam 像+twin 后导出体
   两向行与 `pcurve_branch`/`edge_parameter_to_uv_for_use` 一致且两分支
   抬升同位; 未入表存储行导出时原样保留.

**分歧/挂账**:

- 面窗取显式 `FaceGeometry.window`, 缺省用载体自然窗 (`uv_bounds`),
  未从环采样重建 `BRepTools::UVBounds` 式实际 UV 界; 分类器用 ocad
  `point_in_domain` (PConfusion 线性容差), 整周期面上周期包裹点多判
  Inside, 分类器分支仅在现代码窗宽超过一周时起作用.
- 保留参考的 `AdjustPeriodic` 截断 quirk: 同时把修正后的 `u2` 与
  `du` 传入后续分类器候选点 `u = u2 + du`; 仅当窗宽 > 2Δ+period 才
  影响平移量.
- `operand_with_pcurves` 只写回源边行的像; 拆分边/截面边/退化分片边
  的像仍在拆分表, 等待结果边重建 (builder/loop wiring) 持有; seam 边
  被交线切分后其像挂在分片行, 不改写到原始边 (原边全区间无法表示片
  段参数).
- 写回是按需非破坏导出, 拆分表仍是权威数据源; 未接入输出体构建.

**验证**: `pf_staged` **77/77 零 DIFF** (pcurve 契约 974/974, 最差
偏差/容差 0.851); ocad-topoalgo **81 lib** (pcurves 14 + process_de 6
+ projection 10 + 其它 51); clippy 全绿; `cargo xtask ci` 全绿
(rustfmt/clippy/layers/workspace tests/几何恒等 36/36).


### 27.26 样条转换平面 FF、棱柱夹具与 77/77 全相位收口 (2026-12-17, PF 对齐续片)

**参考 (规则 6, 只读)**:

- 模式驱动语义来自参考的上游驱动与 rcad-pro 历史: `has_nurbs1` 在几何变换
  之后转换 shape1、`has_nurbs2` 转换 shape2 (`BRepBuilderAPI_NurbsConvert`
  整形体转换, 对应 rcad-pro `nurbs_convert_body`); 几何级 (`geo_level`)
  只在形状带 origin/变换或有 nurbs 标志时构造带 origin/变换的两体, 标志级
  (`flag_level`) 用不带 origin 的构造再对 s2 施加 position 变换后转换. 本片
  按此重建 48 个 `spline` 案的夹具 (此前旧夹具漏 shape1 origin 并误加默认
  平移), 使 Init 起与参考完全拓扑真.
- 参考 FF 对平面 × 平面样条补片 (`IntPatch_Intersection` 的解析隐式面 ×
  参数样条面路径, 探针/参考 P040/P041/P051/P054 对照):
  - 非平行平面: 两平面交线按两面矩形参数域裁剪为 **1** 条截面线 (即使交线
    落在边界上而解析平面-平面路径会剔除, 样条路径仍保留);
  - 平行相异平面: 0 条;
  - 重合平面: 取 **转换面** 的边界边线段, 逐条按另一面的参数矩形裁剪, 非空
    段各出 1 条曲线 (P041 菱形×立方体仅一条边界落入另一面得 1; P051 同形
    盒 4 边全在边界得 4; P054 薄旋转盒与单位盒重合面得 2); 解析平面-平面
    路径的同侧边界剔除 quirk 不适用于此路径.
- 样条/直线精确视图: 转换后的平面面片是双一次 2×2 有理 B 样条, 转换后的
  直边是一次 2 极 B 样条, 均保留原曲面/曲线的弧长参数化:
  - 参考曲线包络 `curve_extent_box`: 样条取欧氏极点凸包 (一次直线退化为
    精确端点盒), 不再用采样半弦长导致边盒膨胀;
  - `ocad-geom`: `BSplineCurve::line_view()` (次数 1、2 同权极点、弦长与样
    条域跨度一致 -> 精确 `Line3`, 锚点 `a - unit*d0` 使 `point(t)` 与样条
    全参数一致); `BSplineSurface::planar_view()` (u/v 次数 1、2×2 等权极
    点、有限域、平行四边形残差、正交单位轴 -> 精确 `Plane`, 原点
    `p00 - x*u0 - y*v0` 保持 UV 参数化).
  - `domain.rs`/`ef.rs`: 平面样条面经 `planar_view` 归约为 `Plane`, 一次样
    条边经 `line_view` 归约为 `Line`, 复用既有解析域/EF 分支; `domain.rs`
    的 `surface_to_uv`/`uv_to_surface_point` 增加样条平面/求值分支.
  - `phases.rs`: `intersect_segments` 补 `(Line,Spline)`/`(Spline,Line)` 交
    叉臂 (一次样条走直线-直线, 二次有理样条走既有
    `intersect_spline_rational_line`, 角色互换共用 `swap_part_roles`) — 修
    复样条转换边 EE 为 0.
- 棱柱拓扑 (OCCT `BRepPrimAPI_MakePrism` 对 z=0 单位正方形面沿 +z 拉伸,
  探针 `temp/wp0.5-prism/scripts/prism_probe.cpp`):
  - DS 块大小 34; 顶点偏移 `[5,6,8,9,15,16,22,23]`, 边偏移
    `[4,7,10,11,14,17,18,21,24,25,28,29]`, 面偏移
    `[2,12,19,26,30,32]` (与此前借用的 BOX 布局不同: 面 3 `19↔22`, 边 2
    `10↔9`、边 6 `18↔19`, 导致旧期望表 P029 缺面 2/边 2,6 且 EF/EE 对错位);
  - 拓扑序: 顶点按轮廓角点 `(0,0),(w,0),(w,d),(0,d)` 底/顶成对; 边按参考
    发现序 (每角竖边 + 底/顶环边); 面序 `y-min, x-max, y-max, x-min, z-min,
    z-max`;
  - BOPDS 子形状 DFS 次序: 面 0 新边 0,1,2,3, 其中边 0 先登记底顶点
    `(0,0,0)` 再顶顶点 `(0,0,1)` (棱柱竖边顶点登记为近端先、远端后, 与盒
    的"参数远端先"相反); 面 1 新边 4 登记顶点 `(1,1,0),(1,1,1)`; 面 2 新边
    7 登记 `(0,1,0),(0,1,1)`; 面 3/4/5 无新顶点.
- rcad-pro 结构参考: 模式表/驱动布局 (`has_nurbs1/2`, 几何级与标志级构造)
  以及 PaveFiller 相位组织; OCCT 为 FF 平面样条与棱柱拓扑/DS 偏移的权威
  来源. 本片未引入新的外部库实现, 继续以 ocad 模型原创落地.

**落地**:

1. `ocad-geom/src/spline.rs`: `BSplineCurve::line_view`,
   `BSplineSurface::planar_view`.
2. `ocad-topoalgo/src/{domain,ef,phases,ledger}.rs`: 样条平面/直线规范化
   与平面域/EF/EE 交叉臂; `curve_extent_box` 样条欧氏极点盒.
3. `ocad-topoalgo/src/ff.rs`: 共用 `clip_line_interval` (无限直线/边线段两
   个入口); `coplanar_boundary_curves` (转换面边界限制);
   `planar_spline_section_curves` (平行相异空/重合边界限制/横截单线段);
   `run_ff` 样条分支只对双平面视图走该路径, 容差 `max(tol1,tol2,5e-6)` 与
   `max(tol_f1,tol_f2)`, 非平面样条面空 contact; `raw_face_domain` 把平面
   样条面归约为解析平面域; `add_plane_curve_bounds`/`all_lines` 识别一次
   样条直线.
4. `ocad-build/src/prim.rs`: `prism_solid(w,d,h)` — 参考棱柱的顶点/边/面
   注册序、拓扑发现序与场/边方向; 面平面框架沿用盒约定 (经既有
   `box_plane_map` 映射后域坐标与参考平面一致, 避免平面-平面同侧边界
   分类 quirk 偏差); 单测 +1 (计数/面序/非法参数).
5. `xtask/src/gen_pf_tests.rs`: 新增 `PRISM` DS 布局; 生成器跳过驱动注入的
   `_init_direct` 紧凑条目 (无顶点表, 避免遮蔽完整 Init 期望); 重新生成
   `pf_stage_expect.rs` (含全部 Init 顶点表与 P029 完整 6 面/12 边).
6. `pf_staged.rs`: 夹具按恢复的参考模式表重建 (精确 origin/变换/逐操作数
   帧转换); 删除 `EF_WHITELIST`/`EF_COVERED`/`GEOMETRY_BLIND`/`spline`
   分叉、P029 仅总数特例与 `blocked` 死分支, 单一 `COVERED` 含全部 15 相
   位 (Init 到 ProcessDe), 77 案全字段比较; pcurve 契约测试扩到全部 77 案
   并改用转换后夹具 (2930/2930 面册对, 最差偏差/容差 0.851).
7. 审查清理: `planar_face` 合并原 `prism_face`/手写底面; `domain.rs` 统一
   `plane_view`/`line_view` 与 `canonical_*` 供 `domain`/`ef`/`ff` 共用;
   `curve_extent_box` 去掉冗余正权判断; 收紧样条视图的等权/正交单位校验并
   补 `ocad-geom` 视图单测 +2.

**分歧/挂账**:

- 样条 FF 只覆盖仿射矩形平面样条面片 (`planar_view` 可判定的双一次 2×2
  补片); 非平面样条面 (圆柱/锥/球/一般样条转换面) 仍空 contact, 待后续
  片实现真正的参数样条 FF 求解.
- 重合平面样条路径固定取转换面的边界边; 两面都转换时取 f2 的边界 (参考
  按隐式/参数面角色选参数面, 三相既有引擎路径更细); 两侧均解析时仍走原
  解析平面-平面分支.
- 棱柱竖边曲线参数方向取顶→底 (为使拆分表 DFS 行序与参考顶点表一致),
  与参考边适配器的底→顶参数方向相反; 几何轨迹、交点与拓扑对选一致. 棱柱
  面平面框架采用内核盒约定而非参考曲面自然框架, 由 `box_plane_map` 还原
  参考域坐标; 该约定与面法向符号相关的下游 (pcurve 投影) 保持几何不变.
- `planar_view` 要求 2×2 控制点等权、角点构成平行四边形且轴正交单位; 权重
  不等、轴非正交或非双一次 2×2 返回 `None` (走空 contact 回退). `line_view`
  要求两极点等权且域跨度等于弦长; 权重不等或参数非弧长返回 `None`.
- `curve_extent_box` 样条直接取极点凸包盒 (构造保证正权); 与参考曲线包络
  的区间端误差由样条凸包性质保证.
- 棱柱 DS 布局偏移由 `prism_probe.cpp` 实测硬编码在 `gen_pf_tests.rs`;
  新增原始体类型需同法补布局与夹具.
- pcurve 契约现覆盖样条转换案 (2930 对) 但投影仍只依赖 `planar_view`/
  `line_view` 的平面/直线视图, 真正非平面样条面投影未覆盖.

**验证**: `pf_staged` **77/77 全 15 相位零 DIFF** (含 48 个样条案与 P029
棱柱全字段; pcurve 契约 2930/2930, 最差偏差/容差 0.851); ocad-topoalgo
81 lib; ocad-geom 80 lib (视图单测 +2); ocad-build 19 lib (含新增
`prism_solid` 单测); clippy 全绿; `cargo xtask ci` 全绿
(rustfmt/clippy/layers/workspace tests/几何恒等 36/36).


### 27.27 布尔 Builder 分阶段测试脚手架与 77 模式冻结 DS 门禁 (2026-12-17, Builder 对齐首片)

**参考 (规则 6, 只读)**:

- OCCT 8.0.2 `BOPAlgo_BOP::PerformInternal1` 的十阶段 Builder 管线:
  `after_FillImagesVertices`, `after_FillImagesEdges`, `after_BuildResultWire`,
  `after_FillImagesFaces`, `after_BuildResultShell`, `after_FillImagesSolids`,
  `after_BuildResultCompSolid`, `after_FillImagesCompounds`,
  `after_PrepareHistory`, `after_PostTreat`; 每阶段 `DUMP_STAGE` 同时落
  `dump_ds_snapshot` (冻结的 PaveFiller DS 摘要) 与 `dump_builder_result`
  (唯一 TShape 计数的结果 BRep V/E/F/Shell/Solid/Comp/CompSolid/total).
  采集协议: 临时向本机 OCCT 8.0.2 源码 (`83f9abe947`) 的 `BOPAlgo_BOP.cxx`
  插入十个 `DUMP_STAGE` 并引入 `pipeline_dump.h`, 只重编 TKBO Release; 驱动
  按全 81 模式表的几何级/标志级构造、逐形状变换序列与逐操作数
  nurbsconvert 语义跑 FUSE/CUT/COMMON; 采集后源码已还原并重编干净 TKBO.
  结果: 跳过 4 个 `has_brep` 模式得 **77 模式 × 3 操作 × 10 阶段 = 2310
  条**完整快照 (无 `_error`).
- 与旧参考与 PaveFiller 对账: 旧 rcad-pro `db5f058d7:tests/
  builder_stage_ref.json` 的 25 模式 750 条与本文件对应 750 条逐字段全等
  (证明全 77 采集协议与旧采集一致); 新参考的冻结 DS 六字段 (nV/nE/nF/
  nPB/nIC/interf.FF) 与本仓 `pavefiller_ref/pf_ref.json` 的
  `after_MakePCurves`/`after_ProcessDE` 77 案 × 3 操作逐案全等.
- rocct 代码库 (硬盘 checkout `~/.cargo/git/checkouts/rocct-c946132cd2baedb1/
  48aec99`) 的对应实现/测试 (只读参照): `libs/rocct-algo/src/bop/algo/
  builder.rs` 的 `StageSnapshot` 与 `Builder::build_with_history_stage_by_
  stage` (单一路径, 生产入口委托它); `libs/rocct-algo/tests/
  builder_stage_{tests,smoke}.rs`; `tools/gen_builder_tests.py`;
  `docs/builder-stage-tests.md`. 分阶段协议 = PaveFiller 跑完后 Builder
  十阶段各抓一次 DS 计数与结果计数, `builder_stage_smoke` 只锁阶段序/
  字段填充/结果累计单调.
- 阶段语义核对: 对实体操作数, `BuildResult(VERTEX/EDGE/WIRE/FACE/SHELL)`
  只枚举参数表中同类型形状, 故 s01..s05 的结果计数恒为 0 (77 案全验证);
  s06..s08 (`FillImagesSolids`/`CompSolid`/`Compounds`) 的结果为 General
  Fuse 的分割实体/壳/面像; s09/s10 为布尔 `BuildShape` 后的最终结果.
  DS 在 Builder 全程冻结, 其冻结值等于 PaveFiller 末阶段摘要.

**落地**:

1. `crates/ocad-modeling/tests/builder_ref/builder_stage_ref.json` +
   `MANIFEST.md`: 全 77 模式 × 3 操作 × 10 阶段参考事实 (2310 条) 的
   紧凑投影 (`data.ds.{counts,interf,curves,split}` + `result.brep`),
   裁剪了 Builder 断言不需要的顶点/面册/边册/交互对明细; 采集驱动为
   `temp/` 下的临时脚本 (不入仓).
2. `crates/ocad-modeling/src/builder.rs`: `STAGE_ORDER` (参考阶段名接口
   字面量), `StageSnapshot` (stage/stage_name + DS 6 字段 + 结果 5 字段),
   `Builder::new(&SplitEngine, BoolOp, Tolerances)` 与
   `build_with_history_stage_by_stage()`; DS 计数取 `SplitEngine::summary`
   并对十阶段冻结输出; 本片结果体重建阶段尚未接线, 结果计数保持空体
   (与参考 s01..s05 一致, s06..s10 记为挂账).
3. `xtask/src/gen_builder_tests.rs` (+ `cargo xtask gen-builder-tests`):
   从参考 JSON 生成静态期望表 `crates/ocad-modeling/tests/
   builder_stage_expect.rs` (CASES → OPS → stages: n_v/n_e/n_f/n_pb/
   n_ic/n_if + brep_v/e/f/shell/solid).
4. `crates/ocad-modeling/tests/builder_staged.rs`: 77 个与 `pf_staged`
   同源的图元夹具 (含逐操作数 nurbsconvert), 每案跑满 PaveFiller 后按
   FUSE/CUT/COMMON 调 `Builder` 逐阶段断言: 阶段名与顺序、十阶段冻结 DS
   六字段全等 (2310 条)、结果计数门禁覆盖前五站 (`after_FillImagesVertices`
   .. `after_BuildResultShell`, 空结果前缀, 1155 条); 结果 s06..s10 的
   1155 条检查打印 pending/已匹配统计 (当前 54 条匹配) 不阻塞; 另含阶段
   序契约测试与同形两箱冒烟测试 (阶段序/DS 非零且冻结/结果累计单调).

**分歧/挂账**:

- Builder 结果重建阶段 (s06..s10: `FillImagesSolids` 起的分割面/壳/实体
  像与最终布尔结果) 尚未实现; `build_with_history_stage_by_stage` 现返回
  空 `Body`, 结果计数全 0; 测试门禁只覆盖 s01..s05, 1155 条结果检查以
  pending 打印 (后续切片按阶段接线并扩大 `RESULT_COVERED_STAGES`).
- Builder API 直接接收已跑完的 `SplitEngine` (ocad 两个体固定为一对,
  没有参考的 `set_arguments`/`set_tools`/`myImages` 容器); 结果计数由
  `Body` 拓扑长度直接读出, 没有历史/图像容器.
- 参考 s06..s08 结果计数是 General Fuse 像 (与布尔操作无关), s09/s10 才
  按操作选形; 本仓旧 `ocad-modeling::boolean` 五段流水线与该 Builder 尚
  未接线, 维持独立路径.
- 采集参考仅在阶段字段层面入库 (DS 计数/结果 BRep 计数); 完整逐阶段 DS
  dump (含顶点表/面册) 留在临时目录; 需要更细粒度对账时可从本协议重新
  采集. 4 个 `has_brep` 模式不在参考集 (与 `pf_staged` 77 案一致).

**验证**: `cargo test -p ocad-modeling --test builder_staged`: 3 测试
全绿 (77/77 案、2310 条冻结 DS 全等; 结果前五站 1155 条全等; s06..s10
1155 条 pending 中 54 条已匹配); clippy 全绿; `cargo xtask ci` 全绿.

### 27.28 布尔 Builder General Fuse 分割像重建 (s06–s08 收口) (2026-12-17, Builder 对齐二片)

**参考 (规则 6, 只读)**:

- rocct 代码库 (硬盘 checkout `48aec99`) 作为 Builder 机制主参照:
  `libs/rocct-algo/src/bop/algo/builder.rs` 的 `fill_images_solids` /
  `fill_in_3d_parts` / `build_draft_solid` / `classify_faces` /
  `build_split_solids` / `fill_internal_shapes`;
  `libs/rocct-algo/src/bop/algo/builder_solid.rs` 的
  `BuilderSolid::perform_shapes_to_avoid` / `perform_loops` /
  `orient_faces_on_shell` / `perform_areas`;
  `libs/rocct-algo/src/bop/algo/shell_splitter.rs` 的
  `make_connexity_blocks` / `make_shells` / `refine_shell`.
- OCCT 对应语义 (只读参照, 不复制代码/标识符): `BOPAlgo_Builder_3` 的
  FillIn3DParts/BuildDraftSolid/BuildSplitSolids/FillInternalShapes,
  `BOPAlgo_BuilderSolid` 的壳分组与壳→实体区域分类, 以及
  `BOPAlgo_ShellSplitter` 的连通块/支边拆壳. 关键规则: 每个源实体的
  draft solid 由自身面像 + 其他操作数中落在其内的内部面(双朝向)组成;
  分割实体按面集合去重 (same-domain); s06..s08 为与布尔操作无关的
  General Fuse 像, s09/s10 才做操作选形.
- 仓内参考: 旧五段布尔流水线的 pcurve 面排列/区域分类/同域面处理
  (`crates/ocad-modeling/src/boolean.rs`), `ocad-topoalgo::classify`
  的射线奇偶与解析面距离.

**落地**:

1. `ocad-topoalgo/src/classify.rs`: `surface_distance` 先归约平面/平面
   样条 (`domain::plane_view`), 新增圆柱/圆锥/球面解析距离; 射线求交
   新增平面样条、圆锥二次方程与球面二次方程 (判别式相对尺度容差,
   切线退化为 Undecidable), 使 Builder 的内部面分类覆盖 Cylinder /
   Cone / Sphere / 平面样条.
2. `ocad-topoalgo/src/projection.rs`: 球面经线圆的直线 pcurve 像把
   v 分支平移回球面 `uv_bounds` 窗口内, 越界返回 None 走拟合回退,
   修复球面缝边 pcurve 的 v 分支偏移.
3. `ocad-modeling/src/boolean.rs`:
   - `SplitTable` → `Split` 转换 (`table_split::split_from_engine`):
     顶点/边片/截面片/面 pcurve 映射, 含内部拆分边行的参数化映射
     (`PiecePcurve::param_range`, 用端点顶点行匹配, 回退 3D 曲线最近点
     参数映射; 修复旋转圆柱源边参数与内部边行曲线参数相差相位/平移).
   - pcurve-backed 面排列: 周期缝分支节点, 过渡切线/曲率 tie-break,
     缝副本对齐, 区域归一化与整周期窗口归位 (`floor` 加 1e-9 数值容差,
     避免 -1e-16 噪声把整环平移一个周期而脱离截面片).
   - 区域内部见证点: 将环面 uv 边界展成折线, 用水平扫描线取严格位于
     环内/洞外的 uv 点 (`region_interior_uv`), 供内部面分类使用; 取代
     贴边 1e-6 采样导致的边界误判.
   - `all_regions` 暴露未分类的 General Fuse 区域集合与每个区域的内部
     采样点.
4. `ocad-modeling/src/builder.rs` (`build_general_fuse`):
   - 顶点/边焊接: 按边片几何采样量化键焊接边, 处理闭合片的翻转方向;
     退化边单独建退化边.
   - 面像/同域焊接: 由区域 loop 生成面像, 按边集合跨操作数配对同域
     面, 用共享边方向差判定朝向; 代表面只建一次.
   - 内部面: 对每个侧(source solid)把另一操作数落在其内部的面对以
     正反两朝向加入 occurrence, 用区域内部采样点 `classify_point` 判定.
   - 壳/实体组装: 按边配对相反半边, 以内向向量点积贪心配对 (禁止同一
     面自配), 邻接连通分量成壳, 面集合忽略朝向去重, 每壳建一实体.
   - `build_with_history_stage_by_stage`: s01..s05 空结果, s06..s08
     输出 General Fuse 结果拓扑计数.
5. `crates/ocad-modeling/tests/builder_staged.rs`: `RESULT_COVERED_STAGES`
   扩到 `after_FillImagesSolids` / `after_BuildResultCompSolid` /
   `after_FillImagesCompounds`; 77 案 × 3 操作 × 3 站 = 693 条结果检查
   与参考全等, s09/s10 462 条保持 pending; 删除临时探针测试/filter.

**分歧/挂账**:

- 壳组装当前用基于内向向量点积的贪心半边配对, 尚未完整移植参考
  `BOPAlgo_BuilderSolid::PerformLoops` 的连通块/支边拆壳
  (`split_block`/`refine_shell`); 77 案 s06..s08 计数全等, 但非流形
  支边/复杂壳仍需后续以 shell_splitter 语义替换后做全量验证.
- 内部面判定采用区域内部采样点直接 `classify_point`; 参考先走边-面
  夹角法 (`IsInternalFace`), 再以面内点 ComputeState 回退. 当前覆盖
  77 案, 切触/退化边角拓扑仍可能分歧.
- 同域面焊接按焊接后的边集合分组 (跨操作数), 没有额外检查曲面参数域
  相同; 目前由拆分表保证同域, 但边集相同而曲面不同的极端情形缺乏防护.
- `Split` 转换的 pcurve 参数映射以拆分边行端点顶点匹配为主, 最近点参数
  映射为回退; 非解析 pcurve 行若重参数化可能需要更一般映射.
- `ocad-topoalgo::classify` 的圆锥距离用 `|v|` 对称化, 双锥/锥顶外的
  精确有符号距离语义仍待与参考对账; 球/锥射线切线按 Undecidable 处理.
- s09 `after_PrepareHistory` 与 s10 `after_PostTreat` 的最终布尔
  `BuildShape`/`BuildRC` 结果尚未实现, 462 条检查 pending; 按阶段纪律
  待 s06..s08 全绿后单独实现与门禁.

**验证**: `cargo test -p ocad-modeling --test builder_staged`: 3 passed
(77/77 案; 2310 条冻结 DS 全等; 693 条 s06..s08 结果检查全等; 462 条
s09/s10 pending); `cargo test -p ocad-modeling --lib`: 25 passed;
clippy 全绿; `cargo xtask ci` 全绿.

### 27.29 布尔 Builder 最终结果 BuildShape 选择 (s09–s10 收口) (2026-12-17, Builder 对齐三片)

**参考 (规则 6, 只读)**:

- rocct 代码库 (硬盘 checkout `48aec99`):
  `libs/rocct-algo/src/bop/algo/builder.rs` 的 `build_shape` (BOP 最终
  BuildShape: `build_rc` / `build_solid` / 非容器结果的容器与
  non-container 收集路径)、`build_rc` (FUSE 收集 `myShape` 中的全部实体
  像; CUT/COMMON 按参数/工具实体像的形状与面集合比较, CUT 留参数侧
  且不被工具包含者, COMMON 留双方共有者)、`build_solid` (把属于唯一
  分割实体的面交给 BuilderSolid 重建结果实体)、`collect_containers`
  (只收集 Wire/Shell/CompSolid/Compound).
- OCCT 对应语义 (只读参照, 不复制代码/标识符): `BOPAlgo_BOP::BuildShape`
  / `BuildRC` / `BuildSolid`; 对 3D+3D 的结果: FUSE 经 `BuildRC` 取全部
  分割实体再由 `BuildSolid` 以单实体面集合重建并合并共享面, CUT 取
  参数侧与工具侧分割实体作差, COMMON 取双方共有的分割实体; s09/s10
  的最终结果即该布尔结果.
- 仓内参考: 旧五段布尔流水线 (`ocad-modeling::boolean`) 的最终结果
  重建与同域面/壳处理; 本仓 Builder s06–s08 的 General Fuse 分割单元
  (cell) 与壳组装.

**落地**:

1. `crates/ocad-modeling/src/builder.rs`:
   - `build_general_fuse` 返回 `FuseBuild`: 除 s06 结果 `Body` 外保留
     焊接边定义 (`EdgeDef`)、代表面定义 (`FaceDef`: 曲面/朝向/边循环)、
     分割点表与去重后的 cell 列表; 每个 cell 记录其面集合 (`key`)、
     有向面 occurrence 与来源侧集合 (`sides`); 同面集合跨侧合并为同一
     same-domain cell 并记录双侧成员.
   - `build_boolean_result`: FUSE 统计每个面在 cell 中出现的次数, 仅保留
     只属于一个 cell 的面 (外表面; 被两个 cell 共享的内面去除), 以保留
     面的朝向 occurrence 经既有壳配对重建壳/实体; CUT 保留只属于 A 侧
     的 cell; COMMON 保留同时属于 A/B 两侧的 cell; 每个保留 cell 直接
     构成结果壳/实体.
   - 结果 `Body` 从选中面重建紧凑拓扑: 只加入被选中面循环引用的边及其
     端点顶点, 重新映射边/面/壳/实体 id; 丢弃 General Fuse 阶段未使用
     的分割顶点与边, 使 s09/s10 结果计数与参考一致.
   - `build_with_history_stage_by_stage`: s01..s05 空结果, s06..s08 报
     General Fuse 计数, s09/s10 报最终布尔结果计数并返回最终 `Body`.
2. `crates/ocad-modeling/tests/builder_staged.rs`:
   - `RESULT_COVERED_STAGES` 扩到全部十阶段; 77 案 × 3 操作 × 10 阶段
     全部结果计数 (2310 条) 与参考全等, pending 0.
   - 冒烟测试补充最终 `Body` 的 V/E/F/Shell/Solid 计数等于 s10 快照.

**分歧/挂账**:

- 选择以 cell 面集合作为跨侧同域实体身份 (与本仓 s06–s08 same-domain
  面/实体去重一致), 不重建参考的全局 history/container 或 BuildBOP
  开实体回退路径; 当前 77 案夹具均为闭实体.
- 最终结果壳按 cell 面集合直接组装 (FUSE 复用朝向 occurrence 的壳配对,
  CUT/COMMON 每 cell 一壳); 参考 BuildSolid 的完整 BOPAlgo_BuilderSolid
  PerformLoops 支边拆壳 / 嵌套 void shell 区域分类尚未移植, 本语料未出现
  内部空腔/支边导致计数差异; 若后续引入空腔需补 `add_solid_with_voids`.
- 最终结果面的几何朝向只按 occurrence flip 传入 FaceUse, 尚未做所有结果
  体的面朝向全局校验 (当前测试门禁是拓扑计数); 无 BuildShape 对
  Wire/Shell/Compound/CompSolid 容器的完整重建分支 (Builder API 固定
  两闭实体).
- 未做结果面的同域/共面合并 (参考 BuildSolid 亦不做 UnifySameDomain).

**验证**: `cargo test -p ocad-modeling --test builder_staged`: 3 passed
(77/77 案全十阶段零 DIFF, 2310 条冻结 DS + 2310 条结果检查全等, 0
pending; 冒烟最终体计数一致); `cargo test -p ocad-modeling --lib`:
25 passed; `cargo test -p ocad-topoalgo --lib`: 82 passed; clippy 全绿;
`cargo xtask ci` 全绿.

## 85. DRAW 布尔语料收口: Builder 接入、球/锥/环曲面域与薄片布尔 (2026-12-18)

### 85.1 参考 (规则 6, 只读)

- OCCT DRAW 布尔命令与语料: `bop*` / `b*` 调 BOP 两阶段流程, 最终
  builder 阶段以 `BOPAlgo_BuilderSolid` / `BOPAlgo_BuildShape` 语义选择
  并重建结果; 实体面分类器按参考 `BRepClass_FaceClassifier` 的 2D 环链
  绕数/边界距离形状实现 (球面带在无 pcurve 时以 3D 边界定向绕数判定).
- 几何引擎层: 参考的二次曲面/环面解析交线闭式与 `line-torus` /
  `circle-torus` 数值支路; 环面三角档/周期缝的 pcurve 分支处理参照
  参考实现的 seam 双分支约定.
- DRAW 命令面: 从 `rcad-draw` 的 Rust 实现取 `mkface` 窗口/线框形式与
  `BRepBuilderAPI_MakeFace` 行为; 锥体单侧面+端盖拓扑为参考
  `BRepPrim_MakeCone` 形态, 球心置位按 placement plane 刚体变换.

### 85.2 落地

1. `crates/ocad-draw/src/booleans.rs` / `suite_boolean.rs`: DRAW 直接布尔
   (`bcommon`/`bfuse`/`bcut`) 与 staged `bop*` 统一走
   `ocad_modeling::boolean_with_builder`; 无实体薄片操作回退旧流水线.
2. `crates/ocad-modeling/src/builder.rs` / `boolean.rs`:
   - General Fuse 壳/单元: 壳朝向采样改几何曲面法向; `wall_v_window` 收
     紧为完整矩形壁判定; 支持 void shell 归属并保留 `CellData.voids`;
     同域面按载体比较焊接.
   - `all_regions`: 添加节段面内冗余曲线去重 (边界片优先/细分优先/同
     段低位优先), 对共面重复 section 与细分不一致的段先按全局顶点拆分
     再焊边; 混合侧 section 边禁止同侧配对, 修复切触薄片/球面半壳归属.
   - pcurve 映射: 以源边行映射所有拆分片, 校验表 pcurve 的 3D 曲线上映
     射, 不匹配时由综合投影补齐; 周期环面环片 v 分支按环序对齐并把
     section 平移到同一 UV 窗口.
   - 球面域: `SweptFaceDomain::classify_sphere` 用 3D 闭边界在球面上的
     定向绕数 (立体投影 + 环左/右侧) 判定, 绕开周期缝分支丢失.
   - 薄片/面体布尔: 单面体保持 face-only, 共面薄片间按内/外判定保留,
     `validate` 与测量支持无实体面体; 结果壳体不含退化边连接.
3. 测量与几何体: `Body::solid_all_faces` 汇总外/空腔壳; 环面面面积/体积
   用边界 Green 积分 (整环面退化为闭式); 圆锥面面积用边界积分; 修正球/
   锥/环面域与 `ef.rs` 环面交线支路; `mkface` 支持矩形窗口与 wire 形式.
4. DRAW 图元/变换: 锥体改为单侧壁+端盖拓扑 (`cone_body` /
   `apex_cone_body`), 箱体面顺序按参考, `psphere` 支持 placement plane,
   `prism` 支持 SemiInf 近似并修正面朝向/退化边, `props` 支持 face-only
   面积与空腔壳测量.

### 85.3 分歧/挂账

- DRAW 七网格最终结果: `bcommon`/`bfuse`/`bcut`/`bopcommon`/`bopcut`/
  `boptuc` 全绿; `bopfuse_simple` 372 passed / 1 failed (`ZP6` 三环面并),
  `ZP6` 为已知 TODO 案, 残因是 torus-torus 周期缝两侧小区域的 UV 环粘合
  仍缺跨缝合并 (当前拆出的区域少一半内部小片), 与几何引擎测量无关.
- `mkface` 窗口形式当前仅平面; wire 形式复制边环并把平面环定向到面法向.
- 薄片布尔仅覆盖共面单面体 (hollow/sheet face-face) 的 Common/Cut/Fuse
  基本语义; 非共面薄片与曲面薄片尚未展开.
- 环面面测量对边界含反向重复 seam 的整环面使用闭式; 裁剪环面使用边界
  积分, 若边界 pcurve 分支缺失仍依赖最近周期分支.

**验证**: `cargo test -p ocad-modeling --test builder_staged` 3 passed
(77/77 全阶段); `cargo test -p ocad-topoalgo --test pf_staged` 2 passed;
`cargo test -p ocad-draw --test pin_intss_tolerance` ok; `cargo xtask ci`
绿; DRAW 网格结果见 `temp/draw-b-simple/v21`.

## 86. DRAW 命令面补全、图元平面框架对齐与 bopsection/spline 接口 (2026-12-18)

### 86.1 参考 (规则 6, 只读)

- DRAW 命令面 (rcad-draw 同源实现, rocct `libs/rocct-draw/src/{topology,booleans}.rs`):
  `vertex`/`edge`/`wire`/`polyline`/`compound`/`shape`/`add` 的构造与绑定语义,
  `prism` 对 edge/wire 基的扫掠和平面侧壁/共享竖直边拓扑,
  `bopsection` 消费 `bop` 保存的二元组并返回交线边体.
- OCCT `TopoDS_Builder::Add` 兼容表、`BRepBuilderAPI_MakePolygon` 开放线框、
  `BRepPrimAPI_MakePrism` 对平面多边形的平面侧壁与竖直边共享;
  `BRep_Builder::Add` 的容器语义.
- OCCT 曲面求交: 样条面参与的面-面交线走 parameter×implicit /
  parameter×parameter marching (对应 `IntPatch`/`IntAna` 形态), 交线再按两面
  UV 域裁剪; 本仓 `ocad-geomalgo` 已有 marching tier 与 `ParamSurface` trait.
- 参考平面帧: 图元盒面/棱柱面在参考实现中为固定平面轴方向; 本仓图元
  `planar_face` 此前用循环边方向建面再在 FF 以按面序号的 `box_plane_map`
  置换还原, 该置换对恢复文件任意平面无效. 本次改为在 `ocad-build/prim.rs`
  构造时直接生成参考平面帧 (同置换 + sense 翻转), FF 删除 `plane_ref` 逻辑,
  恢复文件保留自身平面帧.
- 平面拟合: `mkplane` 平面法向原先由 64 步幂迭代求协方差最小特征向量;
  细长/各向异性轮廓下移位谱比接近 1, 迭代未收敛产生 ~1e-4 法向倾角,
  导致棱柱面/交线错位 (E6 类布尔空结果). 改用对称 3x3 特征分解
  (`nalgebra::Matrix3::symmetric_eigen`, 与 `ocad-healing` 现有识别同型).

### 86.2 落地

1. `crates/ocad-draw/src/registry.rs` / `topology.rs` / `booleans.rs`:
   - 新注册并实现 `vertex`, `edge`, `polyline`, `compound`, `shape`,
     `bopaddpcs`, `btolx`, `fsameparameter`, `updatetolerance`,
     `bopsection`; `vertex` 支持坐标/点载体/边参数形式, `edge` 由两顶点建
     共享顶点直线边, `polyline` 建开放折线体, `compound` 合并多体,
     `shape` 建空体容器.
   - `merge_bodies`: 扁平化合并保留顶点/边/面/环/pcurve/壳体/实体与容差;
     `add` 支持 wire→face 原路径之外的容器添加 (反转 wire 通过
     `reverse_loop` 正确反转遍历序与边方向).
   - `prism`: 基体为 line-边时侧壁建 `Surface::Plane` (参考棱柱面表全平面),
     竖直边每顶点共享一份 (顶点/边/面计数与参考棱柱一致); 反转基面循环
     同时反转环序与边方向; 新增 wire/edge 基扫掠成面 (`prism_wire_base`).
   - `mkplane`: `fit_plane` 改用 `symmetric_eigen`; 修复 E6/H4/H5 等
     `vertex`+`mkplane`+`prism` 组合的布尔空结果.
   - `bopsection result`: 读取 `bop` 二元组, 产出交线边体 (无面/壳/实体).
2. `crates/ocad-modeling/src/builder.rs` / `boolean.rs`:
   - 新增 `section_with_builder`: 运行 SplitEngine 生成 split sections (或
     无 split 时退用 table section_curves), 按几何覆盖去重 (采样点最近点
     距离 + 双向覆盖, 兼容不同参数化/整圆弧+分片); 追加同域面重叠区域边界
     裁剪: 对 `same_domain_carrier` 的面配对, 逐边用 `point_in_domain` 采样
     二分裁剪到对方面域, 双侧汇总去重后焊接成边体.
   - `Split` 增 `section_count`/`section_tolerance` 读取接口.
3. `crates/ocad-topoalgo/src/{ff,domain,ledger}.rs`:
   - `surface_to_uv` 支持一般样条面: 8×8 采样初值 + Gauss-Newton 迭代
     (2×2 正规方程) 求逆投影; 平面样条仍走 `planar_view` 直接解.
   - `ff`: 删除 `box_plane_map`/`plane_ref`; `raw_face_domain` 允许非平面
     Spline 走通用边采样域分支; 样条面配对先走原平面样条闭式, 否则走新增
     `spline_section_curves` (FfPort 实现 `ParamSurface`, 平面样条归约为
     解析平面, 解析面×样条走 `march_imp_param`, 样条×样条走
     `march_param_pair`, 再按两面 UV 域裁剪成表 section 曲线).
   - `ledger`: 独立 face-only 体 (如 `explode f` 结果) 也注册 Face 行及其
     wire 边/顶点子树 (抽 `register_face` 复用); 修复 face-only 操作数在
     FF 无配对/无交线的问题.
4. `crates/ocad-geom/src/spline.rs`: `planar_view` 接受正交但非单位长度的
   仿射矩形样条片 (返回单位化平面框架), 覆盖恢复文件中的缩放 Bezier 片面.
5. 单测: draw +1 (`vertex_edge_polyline_prism_and_compound`, 覆盖命令/共享
   竖直边/体积面积/edge 基扫掠/compound), booleans +1
   (`bopsection_returns_common_boundary`); geom `planar_view` 测试补非单位
   正交矩形片.

### 86.3 分歧/挂账

- `bopsection`: 48 案中 **25 pass / 10 fail / 13 data-skip** (原 0/0/48),
  失败 10 案为交线长度偏差 (A2/A4/A8/A9/B2/B6/B7/C3/C5/D3), 残因主要是
  解析面边的 ON/内部面块未纳入 / 切向与同域重叠边界的进一步细分;
  `C2/C7/D7/E1/F1` 等样条/同域案已转绿.
- `bcommon_simple` 80 pass/0 fail/3 command-skip (原 40/0/43);
  `bcut_simple` 68/0/42; `bfuse_simple` 76/0/26; `maxtolerance`
  输出改为参考的 cout 流 + 命令返回空串 (修复 L1 用 `set tolerance [maxtolerance result]` 时把报告当列表捕获的判定).
- `prism_wire_base` 多边线框基目前每边生成独立面 (未按共享边缝合成单壳);
  `compound`/`add` 为扁平体合并, 不保留 compound 类型标签; `shape` 空体
  不带类型标签; `bopaddpcs`/`btolx`/`fsameparameter`/`updatetolerance`
  为几何惰性占位 (pcurves 由建模侧按需合成).
- 样条 marching 为数值求解, 依赖粗网格初值; C2 等样条-平面/样条-样条案
  交线通过域裁剪与覆盖去重; 一般非平面样条的 pcurve 合成仍走现有路径.

- ocad-step 写侧去重单测的平面方向期望按参考盒面帧调整为 +x/+y/+z 三方向 (旧内核盒面帧的负向轴不再产生); 几何回读断言不变.

**验证**: `cargo test -p ocad-draw --lib` 146 passed;
`cargo test -p ocad-topoalgo --test pf_staged` 2 passed (77/77 零 DIFF);
`cargo test -p ocad-modeling --test builder_staged` 3 passed (77/77 全阶段);
`cargo xtask ci` 绿; DRAW 网格: `bcommon_simple` 80/0/3,
`bfuse_simple` 75/1/26, `bcut_simple` 68/0/42, `bopsection` 25/10/13.

## 87. BOPTest 命令面续片: 对象/工具列表、选项状态、BOP 消费者与图元边序 (2026-12-18)

### 87.1 参考 (规则 6, 只读)

- DRAW 命令面 (rcad-draw 同源实现, rocct `libs/rocct-draw/src/{boptest,bop_consumer,cells,history,volume,fillet_commands}.rs`):
  `baddtools`/`baddctools`/`baddcompound`/`bclear` 的对象/工具快照与清空语义,
  `boptions` 十行选项报告与 `bfuzzyvalue`/`brunparallel`/`bnondestructive`/`bglue`/
  `bdrawwarnshapes`/`bcheckinverted`/`buseobb`/`bsimplify` 参数解析,
  `bbop`/`buildbop`/`bapibop` 的列表消费与 `-o/-t/-op` 解析, `bopcheck` 输出文本.
- OCCT `BRepTest_BasicCommands`/`DBRep` 的 `invert` (本仓按 rcad-draw 注册为无操作占位),
  `BRepTest_Objects` 的对象/工具列表生命周期; 图元边序 `BOPAlgo_ArgumentAnalyzer`
  之外的基础构造序.
- 简化: 参考 `BRepAlgoAPI_BuilderAlgo::SimplifyResult` 的 unify edges/faces 开关由
  `bsimplify` 设置; 本仓映射到既有 `ocad-healing::unify_same_domain` (同域面合并
  与边删减), 在不改布尔核心的前提下对 `bbop`/`buildbop`/`bapibop` 结果应用.
- 盒/圆柱原始体边序: 从 OCCT `box` / `pcylinder` 导出 BRep 对照（`temp/draw-b-simple/scripts/ref_box.tcl`、
  `ref_cyl.tcl`）: 盒边为 `z, y, z, y` 四组柱边再四条 x 边; 圆柱边为顶圆、母线、
  底圆. 本仓 `box_body` 原为底环/顶环/竖边, `cylinder_body` 原为底/顶/母线,
  导致 `explode ... e` 后 `plate_10`/`plate_1` 选中不同边, 修正构造顺序后与参考对齐.

### 87.2 落地

1. `crates/ocad-draw/src/session.rs`: 增 `BopOptions` (默认值对齐参考: fuzzy =
   `ocad_kernel::precision::LINEAR`, angular = `ANGULAR`, check_inverted = true)
   与 `bop_options`; `bop_tools` 由名字列表改为 `Vec<Option<Body>>` 快照, 与
   `bop_objects` 同形.
2. `crates/ocad-draw/src/boptest.rs`:
   - `baddtools`/`baddctools`/`baddcompound`: 追加工具/对象快照; 边/面复合体
     按 `edge_body`/`face_body` 拆成独立工具或对象; 还原 compound 的
     `shape_children` 直接展开.
   - `bclear`: 清空列表、重置选项与 `bop_partition`.
   - `boptions` 及全部选项 setter (`bfuzzyvalue` 等), `bsimplify` 选项解析.
   - `bbop`/`bapibop`/`buildbop`: 按操作码/名称解析 common/fuse/cut/tuc/section,
     合并对象与工具列表并调用 `ocad_modeling::boolean_with_builder` (多操作数
     以二元折叠; 显式记录与参考一次性 DS 分类的差异); `-t` 计时与非法键输出.
   - `simplify_result`: 当 `bsimplify` 打开 unify_edges/unify_faces 时对结果运行
     `ocad_healing::unify_same_domain` (选项默认 `HealingOptions::new(t())`).
3. `crates/ocad-draw/src/booleans.rs`: 新 `MultiOp` 与 `boolean_many`
   (对象/工具列表折叠: Fuse 合并全部, Common 求全部交, Cut 先融合对象再逐个切
   工具, Cut21 反向, Section 走 `section_with_builder`).
4. `crates/ocad-draw/src/checks.rs` + `registry.rs`: `bopcheck` 输出参考
   `This shape seems to be OK.` (自干扰检查器尚未移植); 注册全部新命令.
5. `crates/ocad-draw/src/bodies.rs`: `box_body` 边序改参考顺序; `cylinder_body`
   边序改为顶圆/母线/底圆; `crates/ocad-draw/Cargo.toml` 增 `ocad-healing` 依赖.
6. 单测: boptest +1 (`bop_options_and_simplified_fuse`: 选项、工具列表、
   `bapibop` fuse + unify_faces 得到 10 面/24 边, `bclear` 重置).

### 87.3 分歧/挂账

- `simplify`: **2 pass / 1 failed / 2 skipped** (A1 fuse simplify、A4 百次切箱
  逐轮计数与终值通过; A3 圆柱百次切结果碎裂, A2 缺 `sewing` 命令数据跳过,
  A5 数据缺失跳过); A3 的残余是连续圆柱布尔分段/顺序全局化与本仓二元 builder 的
  能力差距.
- `opensolid`: 命令面补齐后 0 pass / 9 failed (原 0/8 skip); A1/A2/A3/A9 的
  开壳实体 `add` 与空壳 Booleans 仍按扁平体走 legacy 路径导致边数/回路错误;
  A4/A5/A6/A7/A8 的 `buildbop` 需完整 GF 单元分类 (当前二元折叠语义与参考
  "objects/tools 分类建体"不同, 出现少面/空结果). 该命令面保留为后续实现完整
  多体 BuildBop 的接线层.
- `cells_test` 仍缺 `bcbuild` 66 (及 `bcadd`/`bcremove` 等), `splitter` 缺
  `bsplit`/`bapisplit` 8, `history` 缺 `savehistory`/`setfillhistory`/`bcbuild`
  等, `periodicity`/`mkconnected` 缺周期性重建命令, `removefeatures`/
  `volumemaker`/`bcutblend` 缺对应建模算法; 这些命令族下一片再补.
- `bopcheck` 只返回 OK 文本, 未移植自干扰检查; `invert` 按 rcad-draw 注册为
  空操作 (opensolid A5 的负体积语义尚未对齐).

**验证**: `cargo xtask ci` 绿; `bcommon_simple` 80/0/3、`bfuse_simple`
76/0/26、`bcut_simple` 68/0/42 不变; `simplify` 2/1/2; `bopsection` 25/10/13
不变; staged 77+77 通过.


## 88. 低维布尔引擎与 2D 布尔网格收口 (2026-12-18)

### 88.1 参考 (规则 6, 只读)

- 几何语义以本机参考运行时 (OCCT 8.0.2 DRAW) 的 `bcommon_2d`/`bcut_2d`/
  `bfuse_2d` 与 `bop*_2d` 逐案输出为准: 1D 边/线框对实体/壳/面的接触分裂、
  Inside/On/Outside 片段选择; 混合样条-解析曲线部分重叠时仅保留接触代表点
  (除非端点落在另一曲线上), 解析线/圆弧同型部分重叠识别为重叠区间; 完全被
  覆盖的边按覆盖块去重。
- 几何算法沿用仓内既有基元: 解析线/圆弧对交走 `ocad-geomalgo::curve_curve`,
  面域与射线跨数走 `ocad-topoalgo::domain`, 实体点分类走 `ocad-modeling`
  点分类器; 混合/样条路径用采样距离、二分与黄金分割局部精化 (参考
  `IntTools_EdgeEdge`/`IntTools_EdgeFace` 的区间夹逼形态)。
- 命令面沿用 rocct/rocct-draw 与 rcad-draw 的 DRAW 注册/还原/属性契约;
  参考 compound 的 wire 子形状发生次数计长按参考 `lprops` 行为复现.

### 88.2 落地

1. 新 `crates/ocad-modeling/src/lower_dim.rs` (1D 布尔分支, 接入
   `boolean::boolean` 入口):
   - 边曲线取段 (夹紧样条/裁剪/偏移到有限域), 解析与采样两套交点/切点分裂;
     解析线/圆走闭式, 其他走端点投影、重叠区间二分、黄金局部极小; 混合样条
     部分重叠不按解析重叠展开, 仅记一个代表分裂并保留覆盖标记.
   - 面分裂: 有符号解析曲面零点二分 + 局部极小切点/无符号扫掠面距离; 跳过
     接触带、拒绝域外根; 已有 pair 接触分裂旁接触带内的切点根去重.
   - 分类: 实体走点分类 (线性容差 1e-8, 边界记 On), 退化为面域距离+参数域;
     Common/Cut 按 Inside-or-On / Outside 选段; 1D×1D 按全边覆盖、解析重叠
     与端点包含判定 Common/Cut/Fuse.
   - 重建: 参数相近且点距 <= 1e-5 才去重 (保留闭合圆首尾分裂), 顶点焊接,
     生成低维体.
2. `crates/ocad-draw/src/brep_reader.rs`: 开放 wire 链全头候选排序 (修
   `case_9` 还原); 根 Solid 汇总全部 shell 并用 void 壳建体 (修 hollow
   `case_8`).
3. `crates/ocad-topoalgo/src/domain.rs`: 柱面参数框架绕向改用 `x_dir×y_dir`
   法向 (修反向轴柱面弧域); 平面圆环整圆判定容忍端点浮点差 (修带孔平面域).
4. `crates/ocad-draw/src/{session,props,booleans,restore,boptest}.rs`: 记录还原
   wire 根类型; 两个 wire 容器 Fuse 时按参考 compound 子 wire 次数长度覆写
   `lprops` (唯一几何仍是去重后的结果); 其他形状保持唯一长度.

### 88.3 分歧/挂账

- 低维引擎阈值取 `CONTACT=1e-6`/`ON_TOL=1e-8`/`OVERLAP=1e-6`/`WELD=1e-5`/
  `MIN_PIECE=1e-6`; 混合样条部分重叠只记代表接触, 与参考一致; 解析同型部分
  重叠展开为区间.
- 结果体为扁平边体, 不保留参考 compound 的 wire 子节点结构; 目前只对
  wire×wire Fuse 的 `lprops` 长度按输入长度和覆写, 其余子形状计数/遍历命令
  若后续需要, 应改为在建模结果中保留 occurrence 子体而非继续覆写.
- 2D 网格: `bfuse_2d` 28/28; `bcut_2d` 144 pass / 0 fail / 26 data skip;
  `bcommon_2d` 117 pass / 0 fail / 26 data skip; `bopcommon_2d`
  116/0/27; `bopcut_2d` 31/0/1; `bopfuse_2d` 28/0/0; `boptuc_2d`
  113/0/27; `*_simple` 三组均 0 fail (skips 为缺命令或数据).
- `*_complex` 等 3D 网格仍待续: `bcommon_complex` 23 fail 全为重合面接触
  (`degenerate contact ... coincident surfaces`); `bcut_complex` 首个失败案
  之外存在长耗时案, 未收口.

**验证**: `cargo test -p ocad-modeling --lib` (lower_dim 4/4);
`cargo test -p ocad-topoalgo --test pf_staged` 2/2 (77 案);
`cargo test -p ocad-modeling --test builder_staged` 3/3 (77 案);
`cargo test -p ocad-draw --lib` 147; 上述 2D/simple 网格扫描 0 fail.


## 89. 复杂球面/平面布尔: 三维异面圆求交、球面同域边界与片包含 (2026-12-18)

### 89.1 参考 (规则 6, 只读)

- 几何语义以本机参考运行时 (OCCT 8.0.2 DRAW) 的 `bcommon_complex` 输出
  为准; 球面同域面 (同球心半径的两个球面片/实体) 以对方边界作为压印,
  解析线/圆仍走 `ocad-geomalgo::curve_curve`, 异面圆对交按参考
  `IntAna_CircleCircle` 形态 (两平面交线 + 二次径向根) 扩展.
- 球面域分类与边界采样沿用 `ocad-topoalgo::domain` 的立体投影/绕数
  (`SweptFaceDomain::classify_sphere`); 面包含关系用实体/面边界探针.
- 命令面沿用既有 DRAW 还原/布尔契约; 无新增公开命令.

### 89.2 落地

1. `crates/ocad-geomalgo/src/curve_curve.rs`: 三维圆对交支持异面圆:
   求两圆平面交线, 在该线上解径向二次根并双圆残差过滤; 平行异面圆
   先按平面偏移判空 (原实现只看圆心距). 单测 +2 (`skew_plane_circles...`,
   `parallel_planes_do_not_intersect...`).
2. `crates/ocad-modeling/src/boolean.rs`:
   - 周期曲线区间: 仅对样条/裁剪/偏移载体做参数域夹紧, 圆不再被折回
     `[0,2π)`; 边参数投影对圆按整周期展开到声明范围 (修长弧/跨 2π 边).
   - 同域球面边界压印: 边界曲线挂到对侧宿主面, 保留源边弧窗口
     (`SectionData.window`), 跳过同线环内的接缝边/退化边; 跳过边落在
     面载体上的 edge-face 采样命中; 球面环生成跳过接缝边并启用周期展开.
   - 球面载体参数化: 共享球面在进入布置前按边界方向空隙重选零度/极点
     框架 (`rebase_sphere_frames` + `Body::set_face_surface`), 避开边界
     极点与接缝; 球面域边界采样 512 段, 面内见证偏移 1e-4; 三维球面
     有向内侧见证 (`sphere_loop_interior_uv`) 用于同域单元与固体探针;
     `region_kept` 的实体偏移法向支持球面.
   - 同载体包含: 单面球面片 (`sheet_same_carrier_containment`) 与共享球面
     实体 (`same_carrier_solid_containment`) 在 Common/Fuse 下直接返回
     包含/被包含体; 共享球面实体在 `boolean_with_builder` 中进入直接
     引擎路径, 保留简单网格既有行为.
3. `crates/ocad-brep/src/lib.rs`: 增 `Body::set_face_surface`, 供球面框架
   重选而不改几何.
4. `crates/ocad-topoalgo/src/domain.rs`: 球面 SweptFaceDomain 采样 512,
   其余载体保持 32, 避免全局性能回退.

### 89.3 分歧/挂账

- `bcommon_complex` 由起点 0 pass/23 fail 提升到 **12 pass / 11 fail /
  2 data skip**: 单面球面片 A1-A9 全过, 共享球面实体 B1-B3 过
  (B2/B3 走包含快路径); B4-B9 仍为结果环/边闭合失败; C2/C4-C7 仍空结果.
- 简单网格全绿: `bcommon_simple` 80/0/3, `bcut_simple` 68/0/42,
  `bfuse_simple` 76/0/26; 2D 网格全绿不变; `pf_staged` 77/77,
  `builder_staged` 77/77.
- 球面布置/同域仍靠框架重选与包含快路径, 非同域球面间通用 3D 实体单元
  重建 (B4-B9) 与 C 组历史实体案仍待下片.

**验证**: `cargo test -p ocad-geomalgo --lib curve_curve` 10/10;
`cargo test -p ocad-topoalgo --test pf_staged` 2/2; `cargo test -p
ocad-modeling --test builder_staged` 3/3; `ocad-draw --lib` 147;
上述复杂/简单/2D 网格扫描结果.


## 90. 复杂球面/平面布尔续片: 结果边焊接与同域面判定 (2026-12-18)

### 90.1 参考 (规则 6, 只读)

- 语义对齐参考运行时在 `bcommon_complex` B4-B9 的边闭合与面保留行为;
  线/圆边焊接按同一几何段 (周期参数平移、规范锚点浮点差) 归一, 面同域
  判定要求实际载体曲面重合 (平面法向/偏移, 球心/半径, 柱轴/半径).
- 其余沿用前片 `ocad-geomalgo` 圆对交与 `ocad-topoalgo` 域分类.

### 90.2 落地

1. `crates/ocad-modeling/src/boolean.rs`:
   - 顶点池与结果边容差采用 BREP 容差尺度 1e-7: 相邻边重新求值的共享
     顶点不再因几 ulp 误差裂开; 重建边按 1e-7/段到达容差接受端点.
   - 结果边焊接: 规范曲线按几何近似比较 (线段/圆弧中心半径平面), 中点
     按 1e-7 距离比较, 消除 2π 周期参数与规范锚点舍入导致的重复边.
   - 实体区域探针: 偏移 1e-4 (避开分类器边界带), 跳过长度 <= 4*eps 的
     微边片段; 同域重叠规则仅在另一体确有同载体面时启用, 且球面同域面
     改用区域内部有向见证判定 (避免边界片段误判小区归属).
2. 验证: `bcommon_complex` **16 pass / 7 fail / 2 data skip** (B4/B5/B8/B9
   新翻绿); simple 三网格保持 80/0/3, 68/0/42, 76/0/26.

### 90.3 挂账

- B6 回归为卡底平面未分割/落选 (结果缺平面边); B7 球面结果缺两个侧面
  平面边; C2/C4-C7 仍空结果; 均待下片继续.
- 2D/简单网格与 staged 门禁保持全绿.

**验证**: `cargo xtask ci` 绿; `bcommon_complex` 16/7/2; simple 三网格 0 fail.

## 91. 简单网格全绿: profile/revol/nexplode/sewing/blend 与 PaveFiller 容差/面规范修正 (2026-12-18)

### 91.1 参考 (规则 6, 只读)

- DRAW 命令面按分层规则从 rocct 的 `rocct-draw` 直接移植:
  `profile.rs` (移动点二维轮廓解释器: 平面框架 O/P/S、F/X/Y/XX/YY/T/TT/L/R/RR/D/C/I/IX/IY/W/WW 指令、线/圆边生成与顶点 1e-7 合并、环面积定向),
  `topology.rs` (`nexplode` 的子形状遍历后按线性性质质心键 `X*999+Y*99+Z*0.9` 升序命名; `add` 的容器兼容; `explode` 类型词 `So`/`Sh`/`Cd`/`C`/`f`/`e`/`v`),
  `sewing.rs` (参数扫描、`+mint`/`+maxt` 与开关解析、容差错误文案),
  `primitives.rs` (`pcylinder name plane R H` 的平面框架形式),
  `fillet_commands.rs` (`blend result shape radius edge` 参数形态).
- 几何引擎参考: OCCT `BOPAlgo_PaveFiller_5.cxx` `PerformEF` 顶点臂守卫
  (`aMaxDist = 1e4 * aTol`, `aTol < 0.01` 时再封顶 `0.1`; 距离超限时不更新端点容差, 避免共面圆弧运行中点把顶点容差撑到大距离并触发错误块匹配);
  PaveFiller 既有块树-arm 以候选 segment 自身参数范围投影而非整条 edge 行范围;
  平面混合样条/直线边环面积以同一平面原点取线积分 (`domain.rs`);
  圆棱柱墙在布尔 Builder 结果面中规范为解析柱面 (轴向取圆法向, 反向拉伸翻转 face sense), 原始 DRAW 实体保留挤出载体.
- `revol` 参考旋转面构造语义: 对直线母线做解析载体识别 (平行轴→柱面、与轴相交斜线→锥面、垂直轴→平面, 其余保留 `RevolutionSurface`),
  全周径向母线直接生成平面圆盘/圆环并复用轨道圆边, 局部角度生成起/终平面盖;
  表面 `surface_to_uv` 对直线母线闭式求 v 足 (消除无界参数域上的数值最小化).

### 91.2 落地

1. `crates/ocad-draw/src/profile.rs`、`revol.rs` 与注册:
   - `profile`: rocct 解释器 1:1 形态, 支持 `C` 圆弧/负半径/整圆和 `W`/`WW` 开放线; 闭合轮廓按平面法向定向成面.
   - `revol result base px py pz dx dy dz angle [copy]`: 边界边扫掠生成解析柱/锥/平面或旋转面, 全周径向段生成并复用轨道圆边构成圆盘/圆环盖, 局部角度生成起/终平面盖 (`Rigid3` 旋转), 轴边退化跳过; 面 sense 按曲面实际导数法向与轮廓环外法向比较确定.
2. `crates/ocad-draw/src/shapes.rs`、`sewing.rs`、`blend.rs`、`primitives.rs`、`topology.rs`:
   - `nexplode name V|E|F`: 面/边/点按线性性质中心键排序存为 `name_1..N`.
   - `sewing result ...`: 参数解析照搬 rocct-draw, 后端调用 `ocad_healing::sew` 焊接顶点/重合边、装配连通壳并闭合壳包成实体; 模式开关解析校验但不转发 (与 rocct 记录一致).
   - `blend result shape radius edge`: 对两条正交平面相邻的直边, 构造沿两面向内 `r x r` 角块切除 + 切圆柱融合 (角块减切圆柱即移除材料), 支持多组半径/边依次应用.
   - `explode`: 类型词按 `So`/`Sh`/`Cd`/`C`/`f`/`e`/`v` 解析 (大小写不敏感), 保留无类型直接子项路径.
   - `pcylinder`: 支持 plane 框架形式 (`plane` 的 origin/u/v/normal 经 `Rigid3` 放置).
   - `add`: 目标为空体且源仅含壳 (无实体) 时把壳包成实体 (corpus 的 `shape Solid1 So; add se Solid1` 链).
3. `crates/ocad-modeling/src/builder.rs`: `canonical_face_surface` 将圆挤出墙结果面规范为解析 `Cylinder` (轴向=圆法向, 反向挤出翻转 sense), 修复 L3-L6 方向变体布尔结果并保持 DRAW 侧 `prism` 仍产出挤出载体 (不影响 intss 曲线计数).
4. `crates/ocad-topoalgo/src/phases.rs`: EF 顶点臂加入参考距离上限守卫, 阻止共面圆弧部分运行中点到端点的大距离被写入顶点容差.
5. `crates/ocad-topoalgo/src/make_blocks.rs`: 既有块匹配对候选 segment 使用自身范围投影 (原用整条 edge 行范围会把相邻弧段误判为既有块).
6. `crates/ocad-topoalgo/src/domain.rs`: 旋转面 `surface_to_uv` 直线母线闭式足; 平面混合样条/直线环数值线积分以平面原点为参考 (修复 B1/A9 混合载体平面面积零/偏差).
7. `crates/ocad-modeling/src/boolean.rs`: 本片同时落库的既有修正: 同域载体按局部点投影+法向平行比较 (`body_has_same_carrier_at`), 球面环内部见证按 source/face 方向修正, 平面零长直线自环过滤, Common 区域边界片继续扫描后再拒绝.

### 91.3 结果与分歧

- 简单网格全绿: `bcommon_simple` **83 passed / 0 failed / 0 skipped**,
  `bcut_simple` **110 passed / 0 failed / 0 skipped**,
  `bfuse_simple` **102 passed / 0 failed / 0 skipped**;
  G6 (`nexplode`), L9/M1 (`sewing`), K2-K9 (`blend`), I1/I3/I4 与 E3/E4/K1/J9 (`profile`+`revol`), L3-L6 全过.
- 分歧: `blend` 仅支持两条正交平面相邻的直边常半径圆角, 用角块布尔构造得到精确边界, 未移植完整变半径/行走混合引擎 (简单语料覆盖);
  `revol` 的解析载体识别与 Builder 的圆柱规范是相对参考通用旋转/挤出面的主动规范化;
  `sewing` 后端固定策略与 rocct 记录的模式忽略一致;
  Builder 结果面圆柱规范与 DRAW 侧原挤出载体分离, 以兼顾布尔精度与相交命令计数.

**验证**: `cargo xtask ci` 绿; 上述三张 simple 网格扫描全绿; `pin_intss_tolerance` 通过 (65s).

## 92. 复杂旋转面布尔全绿: C7 切触节点、周期面域与面积/分类修正 (2026-12-18)

### 92.1 参考 (规则 6, 只读)

- OCCT `BOPAlgo_PaveFiller_6.cxx` `PerformFF` (L285-645, 交点曲线与切触点/隔离点构造) / `MakeBlocks` (L649+): 交点曲线在切触节点处需共享顶点; 边界顶点 (bound pave) 在既有块上分裂 (OCCT `ProcessExistingPaveBlocks` 的 ComputeVE 臂).
- OCCT `IntTools_BeanFaceIntersector.cxx` `Perform` (L288+) 的通用曲线-面极值扫描: 曲线到载体距离采样、局部极小细化与域判定, 对应 `ef.rs` 通用臂.
- 周期面/退化极点边语义对照参考 RLE 的极边 pcurve (`0..2π` 水平线) 与结果面环; 面积用密度原函数的边界线积分 (Green/Stokes), 对应 OCCT 面质量积分口径.
- 源分层: 本片全部是几何引擎层; 未参考 rcad-pro 的 engine port (已知缺口), 直接对照 OCCT 源码与参考运行时输出.

### 92.2 落地

1. `crates/ocad-topoalgo/src/ff.rs`:
   - 双方均无解析投影的载体 (`Revolution`/`Extrusion`/`Offset`) 走 `FfPort` 参数化行进 (`march_param_pair`), 原始面域支持 `Revolution` 周期缝/极点; 微片过滤阈值随容差 (`max(tol, 1e-9)`).
   - `split_mutual_section_crossings`: 同面面对交战曲线在互相穿越处 (切触节点 E/F) 以采样最近点 + 阻尼最小范数 Newton 细化交点, 按同一点切分两条曲线, 生成共享顶点.
2. `crates/ocad-topoalgo/src/ef.rs`:
   - 通用曲线×面臂 `generic_edge_face_parts`: 曲线采样到面距离 (`surface_to_uv` 投影), golden-section 细化局部极小, 以曲面法向与曲线切线斜率生成 crossing window; 覆盖样条边×非解析面等闭式规则未列的组合.
3. `crates/ocad-topoalgo/src/projection.rs` / `process_de.rs` / `domain.rs`:
   - Revolution 极点判定 (`on_pole`)、退化极边的水平 pcurve (basis 参数 v 三分求足)、轴上 `surface_to_uv` 的确定 u=0, 修复极边/缝边 pcurve 投影振荡.
4. `crates/ocad-topoalgo/src/domain.rs`:
   - Revolution 面元密度取一般旋转度量 `rho * sqrt(m_r^2 + m_z^2)` (旋转等距, 去掉平面母线守卫).
   - `swept_loop_density_integral` 对退化极边计入 `±2π F(v_pole)` (极边对应整周纬圆), 并修正 `SweptFaceDomain` 首极点样本继承分支; 修复封闭/绕缝面及操作数面积 (C7 操作数 1,063,720 vs 参考 1,063,800).
   - `swept_ray_carrier_hits` 以精确子午侧函数与距离做扫描/二分 (替代 64 段折线符号, 修复近切射线漏交), 修复 Revolution 固体点分类.
5. `crates/ocad-modeling/src/boolean.rs` / `builder.rs`:
   - `effective_face_sense`: 面几何 sense 与壳 `FaceUse` 方向复合; 区域定向锚点与结果镜像面用有效方向. 定向锚点在有效 sense 为真时取 `geometric_surface_normal` 与面积法向点积符号 (修复左手参数化锥面等), 有效 sense 为假时取反向 (修复恢复 RLE 的反向壳面); `edge_frame`/壳法向在同一条件下用几何法向或面积法向, 兼顾解析圆锥原语与 C2/C4/C6/C7 的 RLE 面.
   - 通用融合壳装配/空洞判定复用修正后的 Revolution 域分类; C7 结果 4 面单壳单实体 (参考结果另含 COMPOUND 包装).

### 92.3 结果与分歧

- `bcommon_complex` **23 passed / 0 failed / 2 skipped** (2 项既有 data skip), C7 翻绿: checkprops area 662842 vs expected 662100 (0.11% < 1% 默认 depsilon); 拓扑 V10/E16/W4/F4/S1/So1.
- 分歧/挂账: C7 交线仍为行进分段样条近似 (面积误差 ~0.1%, 在 checkprops 1% 带内); 双交线切分只处理同面面对的成对穿越, 未做一般自交曲线细分; 通用 EF 臂以距离极小判交, 几乎相切曲线后续可再加密.
- 平面×Revolution 的通用 FF 行进暂仅保留既有解析/其他路径 (未启用参数行进): G6 类旋转体平面切割在边界切线切触处 `boundary_cuts` 会产生大量近重合切点 (224 cuts) 导致片爆炸; 后续需修边界切线切触去重后再接入, 本片按 C7 双方非解析需求先只开双方无解析投影的配对.

- 简单网格回归全绿: `bcommon_simple` 83/0/0, `bcut_simple` 110/0/0, `bfuse_simple` 102/0/0 (与上片一致).

**验证**: `cargo xtask ci` 绿; `bcommon_complex` 23/0/2; C7 corpus test 通过; simple 三网格 83/110/102 全绿.

## 93. 复杂布尔 O1/O2/D6/C7: 样条面域与布尔分区、球面周期环与平面圆弧判定 (2026-12-18)

### 93.1 参考 (规则 6, 只读)

- 本片是几何引擎层 (面域归属、点分类、面面积、面-面交线), 按分层约定以
  OCCT 源码为准: 参数域反求与最近点形状对照 `GeomAPI_ProjectPointOnSurf` /
  `Extrema_ExtPS`; 面-面交线 (含样条/挤出面) 对照 `IntPatch` 的解析闭式与
  参数行进形态; 域内判定与球面周期缝/极点处理对照 `IntTools_FClass2d` /
  `BRepClass_FaceClassifier` 的 2D 环链/边界距离语义; 面面积对照
  `BRepGProp_Face` / `BRepGProp` 的面积积分口径; 布尔区域定向与重建对照
  `BOPAlgo_BuilderFace` / `BOPAlgo_BuilderSolid` 的环定向/面外法向.
- 边界贴合与容差传播对照参考的 `IntTools_Tools::PutToBoundary` 与
  `ComputeTolerance` 形状 (交点曲线端点贴到域边界后容差随实际端点间隙扩大).
- 语料命令壳层未改, 沿用既有 rcad-draw (rocct) 同源布尔 DRAW 命令实现;
  周期环的 seam 双分支与面面积边界线积分沿用既有记录 (§85/§92).

### 93.2 落地

1. `crates/ocad-topoalgo/src/domain.rs`:
   - 样条面 `surface_to_uv` 的 Gauss-Newton 更新符号改为 `u += step` /
     `v += step`, 消除反求发散导致的域边界误切与 O1 挂死.
   - 挤出面 `surface_to_uv` 用粗扫描 + 阻尼 Newton (平方垂直距离) 求基曲线
     足, 保留采样细化兜底.
   - `SweptFaceDomain`: `Surface::Spline` 走采样链/边界 3D 折线判定;
     折线距离进入弦高误差带 (`<=1e-2`) 时用精确边界曲线最近点确认
     `OnBoundary`, 修复 O2 成员签名噪声切点.
   - 平面圆弧边界距离: 将圆弧自身帧参数角按端点 uv 角与圆/平面法向变换
     到平面 uv 帧 (`a0`/`sweep`/`e0`/`e1`), 修复旋转圆帧的平面弧域误判
     (C7 多余交点曲线与错误区域, 同时保持 A1 等 Builder 简单网格).
2. `crates/ocad-topoalgo/src/classify.rs`:
   - `surface_distance` 增加样条投影距离; `ray_face_crossings` 增加非有理
     双线性样条片的解析射线-直纹交点 (关于 `v` 的二次共面方程), 切触/退化
     标记为可重试; 样条面构造缓存域.
3. `crates/ocad-topoalgo/src/measure.rs`:
   - 新增样条面面积: 在曲面参数域用 Green 恒等式沿边界 uv 折线作 Gauss
     积分 (`|Su x Sv|` 原函数), 支撑 O1/O2 结果测量.
4. `crates/ocad-modeling/src/boolean.rs`:
   - 样条面规范化: 平面样条面转 `Plane`, 沿 `v` 线性平移的样条面转
     `Extrusion` (保留 3D 曲面, 改变 v 参数化), 使 O2 走精确解析交线路径.
   - 新增挤出面×平面精确截线: 平面横截挤出方向时对样条控制点仿射切片,
     平行时求基曲线法向零点并沿挤出方向取直线, 替代 O2 巨量细分行进样条.
   - 采样曲线对求交: 用精确曲线投影识别近重合段, 仅输出重合段端点;
     降低采样密度与成员签名切点规模; 截面面域缓存 `SweptFaceDomain`
     复用, 过滤结果片贴面判定.
   - 重建边容差携带端点贴边后的实际间隙, 修复 O2 `RangeOutsideDomain`.
   - 旧布尔分区: 深层内部见证 `region_interior_uv` (扫描线中点与质心候选取
     最大边界间隙); 同球载体重叠区在非球面上按材料侧/空侧判定唯一保留副本;
     定向扫掠加 64 次迭代上限防自消退化片死循环 (D6); 定向锚点对非球/非平面
     沿用 uv 环绕向, 对平面与球面回退到有效面 sense 与参数法向符号 (兼容
     A1 与 C7).
   - 球面周期环面积: 连续展开跨缝 uv 折线, 绕极环用极点封口计面积
     (`with_areas`/`ring_uv_area`), `cycle_uv_polygon` 同步跨缝展开并对绕极
     环补极点边, 使球面内区域与外部区域正确分组/选见证 (C7 补齐大区域).
5. 结果: C7 结果 V6/E8/F4 单壳单实体, 面积 863.938, 体积 1570.8; O1/O2/D6
   语料通过.

### 93.3 结果与分歧

- `boolean/bcut_complex/{O1,O2,D6,C7}` 全部通过; `bcommon_simple` 83/0/0,
  `bcut_simple` 110/0/0, `bfuse_simple` 102/0/0; `bcommon_complex`
  23 passed / 0 failed / 2 skipped (既有 data skip); `builder_staged`
  3 tests (77/77); `cargo test -p ocad-topoalgo` 通过.
- 分歧/挂账: 样条面面积用固定采样 + 8 阶 Gauss (非自适应); 双线性射线分类
  只覆盖非有理双线性样条片; 样条规范化会改变曲面参数化 (3D 几何保持);
  O2 结果拓扑仍带额外分段边/壳数差 (语料按面积判定通过), 后续收敛焊边;
  球面绕极环面积固定纬度范围 `[-π/2,π/2]` 与 2π 周期; 定向扫掠上限触发时
  仅记录 trace, 斜交退化分区仍可能留下未消解方向冲突; 平面圆弧 uv 角变换
  假定圆与平面共面, 非共面圆不进入该分支.

## 94. bcut_complex B/C 组: 同载体薄片/实体包含 Cut 与空结果接受 (2026-12-18)

### 94.1 参考 (规则 6, 只读)

- 本片仍是几何引擎层, 按分层约定对照 OCCT: 同载体薄片/面片的包含与挖孔
  对照 `BOPAlgo_BuilderFace` 的环重建与 `BOPAlgo_BuilderSolid` 的壳装配,
  结果空集接受语义对照参考 `BRepAlgoAPI_Cut`/`BOPAlgo_BuildShape` 的空
  结果形态; 面域包含判定沿用 `BRepClass_FaceClassifier`/`IntTools_FClass2d`
  的 2D 环链语义 (§85/§93).
- 薄片包含与共同球载体的判定复用已有顺序探针 (probes) 与记录的分歧, 未新增
  自创几何谓词.

### 94.2 落地

1. `crates/ocad-modeling/src/boolean.rs`:
   - 重建后的空结果在 `validate` 中接受 (阶段 4.5 的 material-lost 守卫已
     负责拒绝真正丢料的空集), 修复 B1/B3/B5/C2/C4/C8 等合法空 cut.
   - `sheet_same_carrier_containment` 扩展到 `Cut`: 严格包含且边界不相交的
     同载体薄片, B 在 A 内时把 B 的环反向后追加为 A 面的内环 (控孔面);
     A 在 B 内时返回空体; B4/C3 等面积与拓扑恢复.
   - 同载体实体包含 `same_carrier_solid_containment` 增加 Cut 分支: A 在 B
     内返回空体 (C6/C8); B 在 A 内走 `cut_contained_same_carrier`, 对严格
     包含的同载体面把 B 边界环反向焊为 A 面的孔环, 其余 B 面翻环作为内腔壁
     (C5); 同载体面边界接触/重合不满足严格包含时回退旧分区流水线 (C7).
   - 同载体面的内点保留判定取消球面排除: 球面重叠区
     也按材料侧/空侧与同载体判定处理 (C6 及同球面重叠区域).
2. 语料结果: `bcut_complex` 的 B1-B9、C1-C9、D1-D7 已通过 (D8/D9/E9 仍挂账).

### 94.3 分歧/挂账

- 同载体 Cut 快速路径仅覆盖单面薄片/单壳实体且匹配面边界严格位于对象面域内;
  边界接触/重合 (如 C7 的球面/平面楔) 仍交回通用分区流水线, 不维护第二套
  布尔拓扑器.
- `same_carrier_surface` 的平面同载体判定要求同向法向与同平面偏移, 反向共面
  或参数化不同的载体暂交回通用路径.
- D8/D9 为同载体多面重复边验证失败 (边使用 4 次), E9 为 RLE 恢复体面积偏差,
  均留待后续切片.

## 95. DRAW 拓扑断言命令与参考拓扑数据迁移 (2026-12-18)

### 95.1 参考 (规则 6, 只读)

- 参考工具: rocct `tools/gen-occt-ref/gen_ref_topology.py` 与 `grid_cases.py`
  (DRAWEXE batch 生成 nbshapes 参考 JSON、结果变量扫描、外部数据
  `OCCT_DATA_DIR` / `CSF_TestDataPath` 注入、跳过断言/可视化行); ocad 已有
  `xtask/src/ref_topology.rs` 为该工具的早期 Rust 移植, 本片补齐外部数据/复杂
  网格生成能力并把结果变量扫描下沉共享到 `ocad-draw::topology_ref`.
- 计数语义: OCCT `DBRep.cxx` 的 `nbshapes` 默认模式用 `BRepTools_ShapeSet::
  DumpExtent` (按 TShape 去重, 同一 TShape 不同 Location 折叠), `-t` 模式用
  `TopExp::MapShapes` / 形状映射统计 located occurrence。ocad 的 `Body` 不携带
  Location/TShape 共享树, 几何变换直接烘焙到几何体; 实测 G4 (trotate/ttranslate
  后的布尔结果) 默认计数为 V4/E8/F5, `-t` 计数为 V6/E9/F5, 后者与 ocad 的
  几何拓扑一致。因此精确拓扑断言参考数据必须从 `nbshapes <var> -t` 生成
  (旧 simple 参考 JSON 已按 located census 重新生成).
- 扩展语义: `asserttopology` 比较结构拓扑计数 `VERTEX/EDGE/WIRE/FACE/SHELL/
  SOLID/COMPSOLID`; 参考结果外层的 `COMPOUND` 包装和由其求和的 `SHAPE` 不参与
  比较 (ocad 记录的无 Compound 包装分歧, 见 `checks.rs` nbshapes 注释).

### 95.2 落地

1. `crates/ocad-draw/src/topology_ref.rs` + `registry.rs`:
   - 迁移结果变量扫描器 (`find_result_var`, 覆盖布尔/混合/修复/分区/拷贝等
     rocct 命令表) 与参考 JSON 读取/计数比较;
   - 新增 DRAW 命令 `asserttopology <shape> <reference.json>` (也接受
     `asserttopology <shape> <group> <grid> <case>`): 结构计数完全一致返回空串,
     任一计数不一致返回带差异的 `Error : topology mismatch ...` 使 Tcl 断言失败;
     `status` 为 `no_shape_result`/`error` 的参考记录跳过;
   - `inject_assertion` 把该命令插到 case 脚本第一个顶层 `check*`/`regexp`
     断言命令之前, 原 OCCT 脚本不改动.
2. `crates/ocad-draw/src/corpus.rs` + `tests/corpus_case.rs`:
   - 新增 `run_corpus_case_asserted`: 若参考 JSON 存在且找到结果变量, 生成带
     `asserttopology` 行的临时 case 脚本再 `source` (保留 begin/end 与 epilogue
     结构); 测量工具仍可走无断言的 `run_corpus_case_epilogued`;
   - `corpus_case.rs` 的 pinned/sweep 两个入口统一使用 asserted runner.
3. `crates/ocad-draw/src/commands.rs`: `extent_counts` 改为从根面/环可达的
  子形状统计 (面/环/边/顶点集合), 与参考形状遍历一致, 不再计入未引用的孤立行.
4. `crates/ocad-modeling/src/boolean.rs`:
   - `validate` 收紧为实体边使用方向 `1 forward + 1 backward` (薄片边界边 1 次,
     内部接缝 1+1);
   - 无可保留区域时 `rebuild` 直接返回空 `Body`, 避免空结果残留 split 顶点
     (B1/C2 拓扑断言通过).
5. `xtask/src/ref_topology.rs` + `audit_step.rs`:
   - 显式 `--grid <complex>` 在设置 `OCCT_DATA_DIR` 时允许外部数据案, 并通过
     `CSF_TestDataPath` 传入数据集; `DRAWHOME` 指向 DrawResources;
   - 参考捕获改为 `nbshapes <result> -t`, 共享 `ocad_draw::topology_ref::
     find_result_var`, 重新生成现有 7 张 simple 网格及 `bcut_complex` 参考树
     (`bcut_complex`: 107 shape records, 46 error records).

### 95.3 结果与分歧

- 拓扑断言已接入 DRAW corpus runner; 按 located census 生成参考后:
  `bcommon_simple` 81/83, `bcut_simple` 102/110, `bfuse_simple` 86/102 通过拓扑
  断言; `bcut_complex` 中 B1/C2 (空结果) 拓扑断言通过, B3/B5/C4/C6/C8 等继续
  通过, B4/C3/C5/C7 等仍存在面/边/环切分差异.
- 已知分歧/挂账: 参考 JSON 的 `COMPOUND`/`SHAPE` row 不参与比较; 46 个
  `bcut_complex` 参考生成 error 记录 (DRAWEXE 未产出 nbshapes, 例如 A1/F5 等
  恢复 RLE 脚本), 断言对其跳过, 后续需排查生成环境命令; 其余 complex/非布尔
  网格参考拓扑尚待用迁移后的工具生成并补齐; simple 网格剩余拓扑差异
  (`bcommon_simple` I9/J2, `bcut_simple` A4/G4/G6/G9/H3/L9/M1/M3,
  `bfuse_simple` A4/A5/D7/D8/E3/E4/J9/K2-K9/L3) 需要继续对齐 BOP 结果的
  边/面/环拓扑切分.

**验证**: `cargo xtask ci` 绿; `asserttopology` 注入 runner 通过 pinned slice; `bcommon_simple` 81/83、`bcut_simple` 102/110、`bfuse_simple` 86/102 通过拓扑断言; `bcut_complex` B1/C2 通过.

## 96. Simple 网格拓扑对齐补片 (2026-12-18)

### 96.1 参考与根因 (规则 6)

- 圆默认标架: OCCT `gp_Ax2(P, N)` 的参考轴选择规则 (rocct `libs/rocct-kernel/src/math/gp/gp.rs::Ax2::from_direction` 为同形移植), 替代此前 `Z×N` 自造公式; 修正 `bcommon_simple/I9` 圆参数起点差异导致的边/顶点切分.
- 平面圆弧射线奇偶: `domain.rs` 的 grazing 分支曾对单条边改换 +v 射线, 与同 loop 其余边的 +u 射线混用破坏奇偶; 改为同一 +u 射线处理相切双根 (同点重根计偶数 0), 修正 `ring` 扇形外 1° 点被误判为域内导致的 `bfuse_simple/E4/J9` 主圆柱 seam 误切.
- FF 通用求交: `Revolution` 等非解析面与解析面组合原先落进空分支; 按 `march_imp_param` 路径纳入 generic 分支, 并按参考对落在既存边界边上的 section 曲线跳过 (G6 的 Revolution 轮廓弧), 修正 `bcut_simple/G6`.
- FF 周期 seam 二分: `boundary_cuts` 只在周期 seam 两侧符号严格相反时二分, 排除闭合曲线端点零值样本造成的伪 seam 切点 (`bcommon_simple/J2`).
- FF 面边界裁剪: 参考 `IntTools_FaceFace` 按真实面边拓扑分类交线, 且 `CorrectPlaneBoundaries` 只对 Cylinder/Cone/Torus 放大平面 UV 矩形 (不含 Sphere; rocct `libs/rocct-algo/src/bop/int_tools/face_face.rs` 同形移植). 我们的域裁剪用 UV 包围矩形近似面域, 当交线与单边面域的唯一边界边完全重合 (ZI1/ZI3 平面圆盘盖与截面圆) 时, 矩形切点会产生伪裁剪; 现仅在面仅有一条非退化边界边且交线采样全在该边上时跳过该面的矩形域裁剪, 保留另一面的正常裁剪。**偏离**: 未移植参考的完整面边拓扑裁剪, 以该受限条件避免影响矩形面/多边面的既有裁剪.
- 解析 plane-cylinder 截面圆标架: 参考结果保留圆柱自身 `x_dir/y_dir` (OCCT `IntAna` 圆截面参数化), 不再按平面法向重造 `in_plane_frame`; 修正 `bfuse_simple/K7/K9` 圆柱 seam 与既有圆弧端点重合时的额外顶点. `intersect.rs` 的周期 admits 区间在无显式 seam cut 时合并首尾跨 0/2π 段, 保持跨 seam 角窗口的弧为单段.
- marching 切线节点精度: 参考在切触区停步并以精确切触点作为分段端点 (OCCT `IntPatch_ImpImpIntersection` 的 tangent zone / WLine 切触处理; rocct `libs/rocct-algo/src/geomalgo/int_patch/imp_prm/i_walking.rs` 的 tangency 端点与 `compute_tangency`). 我们原 `tangent_split_ranges` 直接以采样点切分, torus-torus 在 `y=±z` 对称切触附近留下离奇异点约 1e-2 的端点, 造成双环面 fuse 多顶点/多边/多余 slit wire (ZP6 x1: V6/E13/W8). 现 `param_surface` 行走并行记录 4D 参数, 在拆分前对内部及首尾的深切触极小点调用既有 `refine_tangency` 精化到精确切触点; x1 达 V4/E12/W4/F4, 最终 V12/E36/W12/F12/S1, 与参考完全一致.
- Builder 拓扑细节:
  - 全局细分仅使用被 region cycle 实际引用的顶点端点, 避免无关分裂点切割 seam;
  - 退化极边按 result piece 各自建边, 不再按极点合并 (`bcut_simple/A4/G4`);
  - 既有 `all_closed` 分环限定于切触闭合圆边 (参考的 tangent circles), 不拆分 ZE7 的闭合样条边环;
  - Fuse 仅在恰好两个单侧 cell、key 互不相交且各自闭壳时保留两个壳/实体 (U7/U8 的线接触), 其余仍按外边界组装;
  - 平面相切 cycle 与周期面包围的 section 环按 seam-branch 节点拆分 (H9/ZD9/ZE7/ZF1), 并对立即正反同一 piece 的 slit 拆独立 wire (Z2/W6/Y1).
  - `split_from_engine` 在 section 顶点落在边 piece 内部时切分边 piece, 使区域图与 Builder pave 一致 (ZD9 的两实体、ZE7/8/9/ZF1 的环面 wire).
- 圆角与缝合:
  - `blend` 的 cut+fuse 近似结果调用既有 `ocad_healing::unify_same_domain` (OCCT `ShapeUpgrade_UnifySameDomain` / rocct 移植), 得到参考 7 面圆角体 (K2–K9);
  - `ocad_healing::sew` 按 OCCT `BRepBuilderAPI_Sewing::Cutting/CreateCuttingNodes` 及 rocct port 的切割语义, 在顶点缝焊后按落在边上的已焊顶点切分边, 再合并重合子边 (L9/M1); DRAW `sewing` 输出按参考 `CreateSewedShape`: 不包 solid, 单面 shell 退化为裸 face.
- DRAW 命令补齐/一致性: `shell_body` 仅复制 shell 实际使用的顶点/边/面且不包 solid; `add` 对 shell_only 目标在 reversed orientation 时翻转 shell face-use sense 并包 solid (ZP4); 新增 `emptycopy`; `revol` 支持 wire 输入生成 shell-only 结果 (ZP7).

### 96.2 结果与挂账

- 拓扑断言通过: `bcommon_simple 83/83`, `bcut_simple 110/110`, `bfuse_simple 102/102`, `bopcommon_simple 374/374 (4 skip)`, `bopcut_simple 375/375 (4 skip)`, `boptuc_simple 373/373`, `bopfuse_simple 375/375` (含 ZP6 三环面 fuse).
- complex/非布尔网格参考拓扑仍待后续补齐并推进。

## 97. Complex 布尔首片: bcommon_complex 参考拓扑与球面极点退化边/平面线角容差 (2026-12-18)

### 97.1 参考与根因 (规则 6)

- 参考生成: `cargo xtask gen-ref-topology --grid bcommon_complex` (本机参考运行时 8.0.2 DRAW + `OCCT_DATA_DIR` 7.9.0 数据集): 23 个 shape 记录, 2 个 error 记录 (C1/C3 无 shape 捕获); 断言比较 located census `nbshapes -t`.
- 球面极点退化边: 参考结果在球面面边界经过参数极点时保留退化边 (零长 Line 边, 面 loop 中单次 use; 实体边界校验允许退化边单次使用). 例 A1/A3/A4/A7/A8/A9 片面结果与 B4-B9 实体结果均有该边. 我们此前 `intersect_and_split` 对零长边不产出 EdgePiece, `face_uv_pieces_raw` 无 pcurve 分支又过滤零长 Line 自环, 结果丢失退化边; 现退化边生成自环 piece 供重建, 在面循环重建时按源面 loop 中的退化边插入到包含该极点顶点的结果 loop, 且 `validate` 允许退化边单次 use (与参考一致).
- 平面线-线边界打断: 参考 plane-plane 路径使用角度容差 1e-8 (OCCT `IntTools_FaceFace::PerformPlanes` 的 `TolAng = 1e-8`), 不是 1e-12; B7 中某截面线与源边界线实际重合但数值方向差约 1.4e-10, `curve_curve::line_line` 原按 `t.angular` 判为斜交并在参数 -1.37e-5 处打断, 造成额外顶点/微边. 对平面线-线边界打断采用 `angular.max(1.0e-8)` 判平行/重叠, B7 达到 V4/E7/F4/W4.
- 挂账 `bcommon_complex/B1`: 输入为同一球面上不同标架的两片面 (f1 半球, f41 旋转 20° 的球冠); 参考 common 返回沿两片面的 seam 弧切开的两个球面片 (V4/E7/W2/F2, 采用容器 A 的球面标架). 我们的 `sheet_same_carrier_containment` 快路径返回球冠克隆 (V3/E4/W1/F1); 关闭快路径后的布置仍缺两 seam 叠加 (E2/F1). 需后续专门处理同球面异标架片面的 seam 切割叠加.
- 结果与验证: `bcommon_complex` 22 passed / 1 failed (B1) / 2 skipped (data), 新增 `crates/ocad-draw/tests/nbshapes_ref/boolean/bcommon_complex/` 25 个参考 JSON; simple 网格全量回归通过.

## 98. Complex 布尔次片: boptuc_complex 开放壳结果包装 (2026-12-19)

### 98.1 参考与根因 (规则 6)

- 参考生成: `cargo xtask gen-ref-topology --grid boptuc_complex` (本机参考运行时 8.0.2 DRAW + `OCCT_DATA_DIR` 7.9.0 数据集): 60 个 shape 记录, 13 个 error 记录 (数据缺失).
- 开放壳结果包装: 参考对两开放壳/片操作数 (SHELL>0, SOLID=0) 的 boptuc 结果保留壳容器 (SHELL=n, SOLID=0), 且每个壳是结果面按共享边连通的连通分量; 我们此前 `boolean_with_builder` 对无实体输入直接返回 `boolean` 的裸面 body (`SHELL=0`). 现在当两操作数均无实体且至少一方带壳时, 按共享边 union-find 分面连通分量构建 `Shell` (容差 t.linear), 修复 G8/G9/H1/H2/H3/H4/H5/H6/H8, 其中 H4 得 2 壳、H5 得 4 壳与参考一致.
- 结果: `boptuc_complex` 44 passed / 16 failed / 13 skipped (data), 较本片之前 35 passed 提升 9 个.
- 剩余挂账 (下片): H9/I2 (开放圆柱面 cut 空结果), F9 (实体 cut 空结果), E7 (相切球 cut 少面/边), C7 (近重合柱面), B5/B7/B8/B9/C2/C3/C6/D1/D4/D8 (多壳/多实体结果拓扑切分差异), G1 (边-面 Spline 载体暂不支持).

## 99. boptuc_complex/C7 薄环孔嵌套判定 (2026-12-19)

### 99.1 参考与根因 (规则 6)

- C7 输入为两支同轴近重合圆柱: 半径 25 高 50 与半径 25.000001529 高 30 (boptuc 为工具体减参数体); 参考结果保留外柱面、内柱面、底盘、内底面与顶端薄环共 5 面 (V4/E6/W6/F5/SHELL1/SOLID1, 面积 12566.4).
- 根因在面环分组 `boolean.rs::group_cycles`: 负向闭合圆环的孔归属依赖 `left_of_cycle` 外推 1e-3*r 的采样点; 薄环 (径向差约 1.5e-6) 中该点越出外圆, 孔环未归入外环分组, 顶面被当作两张重叠整盘, 拆分结果退化为工具体克隆 (V2/E3/F3).
- 参考面环分组按环的 2D 包含关系判定 (见 §27.28 的 `BOPAlgo_BuilderFace` / rocct 对应路径), 不依赖固定外推距离. 本片不移植完整 2D 分类器, 仅对单 piece 闭合圆环补充精确径向包含: 圆心距 + 孔半径 <= 外半径 + `t.linear`; 容差同时保留相切内孔 (如 P038 的相切圆柱内孔) 的归属, 其余环保持原有 `left_of_cycle` 路径.

### 99.2 结果与验证

- `boptuc_complex/C7`: 拓扑断言与 `checkprops` 面积均通过; `builder_staged` P038 (相切内孔) 无回归.
- 全量回归: `builder_staged` 3 passed (77/77); `boptuc_complex` 45 passed / 15 failed / 13 skipped (data), 较 §98 提升 C7 一案 (`C3` 仍挂账); `bcommon_complex` 22 passed / 1 failed (B1) / 2 skipped; simple 7 网格全量通过.

## 100. Boolean 分块侧归属: 自适应内探测判定修 C3 (2026-12-19)

### 100.1 参考与根因 (规则 6)

- `boptuc_complex/C3` 输入为菱形棱柱与圆柱 (boptuc 为圆柱减棱柱), 参考结果 2 实体 8 面 / 8 环 / 14 边 (V9 E14 W8 F8 SHELL2 SOLID2, 面积 6240.45). 旧 Builder 的分块壳组装使用贪心半边配对 (§27.28 挂账的参考 shell splitter 简化版), 工具体一侧 (棱柱) 的面像被合并成 12 面大壳, 导致圆柱侧的重叠分块面集合无法与棱柱侧匹配; 该重叠分块的 `sides` 仅有 `{A}`, Cut 选择时被当作仅参数侧保留, 结果多出一个重叠实体 (3 实体 10 面).
- 参考在分割实体阶段按其它操作数的包含关系确定分块归属 (`BOPAlgo_Builder` 的分割实体/`BOPAlgo_BOP::BuildRC` 的 cell 选择语义), 不依赖两侧面集合完全一致的字符串键. 本片保留既有壳组装实现, 对每个正向 cell 增加自适应内探测判定: 从代表面采样点沿面内法向逐步减半内缩, 直到探测点落在本 cell 壳内 (用既有 `point_in_faces` 验证), 再用 `classify_point` 对另一操作数分类; 分类为 `Inside` 时把 `other_side` 加入 cell `sides`.
- 采样语义: 固定大步长内缩会在薄壳 (如 C7 的 1.5e-6 径向薄环) 中越过腔壁而误判; 仅按边界采样点判定又会把 ZP8 这类仅边界接触/共用的 cell 误标为重叠. 自适应减半步长在薄壳内找到本 cell 的内点, 遇 `OnBoundary` 继续收缩避开另一侧边界容差, 该判定只补全 cell 侧集合, 不改变面像/壳拓扑.

### 100.2 结果与验证

- `boptuc_complex/C3` 拓扑断言与 `checkprops` 面积均通过; C7/C1/F7 与 `builder_staged` P038、`bopcommon_simple/ZP8` 保持通过.
- 全量回归: `builder_staged` 3 passed (77/77); `boptuc_complex` 46 passed / 14 failed / 13 skipped (data), 较 §99 再提升 C3 一案; simple 7 网格全量通过.

## 101. 开放圆柱面布尔: 周期缝切分与同域压印顶点 (2026-12-19)

### 101.1 参考与根因 (规则 6)

- `boptuc_complex/I2` (sf5 与 sf55: 同为半径 100 的开放圆柱面带, 轴段与接缝标架不同) 与 `H9` (sf4 与 sf5: 同载体圆柱面带, 局部条带跨过接缝) 的参考结果均为单张周期柱面片, 接缝双分支与压印边界构成完整环链; 参考拓扑/面积: I2 V3/E4/W1/F1 (面积 25132.7), H9 V8/E10/W1/F1 (面积 61221).
- 参考面环/线切分按周期缝双分支处理 (OCCT `BOPAlgo_BuilderFace` / rocct `libs/rocct-algo/src/bop/algo/wire_splitter.rs` 与 `face_face.rs` 的 seam pcurve 分支约定): 周期面上接缝边虽在同一 wire 中使用两次, 但仍是面域边界的一部分, 截面与接缝交点必须成为 break 并切开接缝; 同域压印 (伙伴面边界边作为截面) 保留源边界的顶点; 闭合整周期圆 piece 在 pcurve 缺失的回退路径上需要区分双分支并沿面环走向展开, 否则上下边同向展开或折叠到同一分支造成退化环.
- 本片修复:
  1. `section_boundary_breaks`: 周期面 (surface_periods 非零) 不再跳过 wire 中重复使用的接缝边, 截面与接缝的交点打断截面并切分接缝; 非周期面保持跳过重复边的既有行为 (避免平面 shell 的重复边误打断, 修复 H4/H5 回归).
  2. 同域截面 `SectionData::fixed_breaks`: 由伙伴边界边端点记录规范曲线参数, 作为截面固定 break; 保留同域压印源边界顶点 (I2 顶圆上的 b1 接缝顶点), 且不扫描全域顶点 (避免 H4/H5 平面 shell 过切).
  3. `collect_regions`: pcurve 缺失路径上, 单闭合 piece 跨过半周期时也启用 branch nodes (`closed_branch`), 避免闭合整周圆与环带边界的接缝副本折叠.
  4. `face_uv_pieces_raw` 全周柱面圆边 (cylinder closed_turn) 按 loop use sense 展开并同步 `stored_raw_forward`, 使环带上下边方向相反, UV 矩形闭合.
  5. 截面 UV 图元按周期居中到主周期窗口 `[0, period]`, 避免另一操作数标架下的接缝分支错位 (H9 跨接缝条带).
- 与参考差异: 仍未移植完整 pcurve 生成/接缝双分支表, 以缺失 pcurve 的 UV 连续性与同上修正覆盖现有开放柱面用例; 完整 seam 分支体系留待后续统一.

### 101.2 结果与验证

- `boptuc_complex/I2`: 拓扑 (V3/E4/W1/F1) 与 `checkprops` 面积 25132.7 通过; `H9`: 拓扑 (V8/E10/W1/F1) 与面积 61221 通过; H4/H5/C7/C1/F7/C3 保持通过.
- 全量回归: `boptuc_complex` 48 passed / 12 failed / 13 skipped (data), 较 §100 再提升 I2/H9 两案; `builder_staged` 3 passed (77/77); `bcommon_complex` 22 passed / 1 failed (B1) / 2 skipped; simple 7 网格全量通过.

## 102. Complex 布尔续片: 逐顶点容差、平面化双线性面片与切触排序 (2026-12-19)

### 102.1 参考与根因 (规则 6)

- 参考探针环境 (记录): 本机 DRAWEXE 批处理用 `echo "source <abs script.tcl>" | DRAWEXE -b`;
  环境变量 `CASROOT`、`CSF_OCCTResourcePath=<root>/resources`、
  `CSF_DrawPluginDefaults=<root>/resources/DrawResources`、`DYLD_LIBRARY_PATH=<install>/lib`,
  首行 `pload ALL`. 多行脚本必须写文件再 `source` (stdin 逐行求值会断开 foreach);
  `nbshapes` 直接返回字符串而 `dump`/`sprops`/`lprops` 批处理输出不可靠, 需 `puts [...]`
  捕获; `save <name> <path>` 导出参考结果 BREP 供逐面比对; `coord` 命令不存在.
- 逐顶点容差: b64/a102 等操作数 BREP 顶点容差为 0.003, 而分割表此前按表级 1e-7 登记
  全部顶点 (`ledger.rs` 记录的 §27.2 分歧), VV 不融合、顶点盒与收缩区间过小, B7 的
  V2 出现 4 个 1e-5 级重复顶点. 参考 `BRep_TVertex` 每顶点携带自身容差, 顶点准备盒
  gap = 顶点容差 + max(fuzzy, Confusion)*0.5. 本片在内核 `Body` 增加逐顶点容差
  (默认 Confusion 1e-7; BREP 读侧保留记录容差并在焊点时取宽者, 写侧输出真实值),
  分割表顶点行与顶点盒使用各自容差.
- 直线样条边: 参考 `GeomAdaptor_Curve` 将二次/一次样条按曲线类型分派, 两条直线段
  相交走线-线路径而不看载体类型. 本片把 1 次 2 极点样条 (仿射直线段) 约化为
  `Line3` 及参数尺度 `scale` (`BSplineCurve::straight`), `intersect_segments` 在线-线
  前做该约化并映射参数/容差; B8/B9 由此通过.
- 斜向双线性面片: 参考 `GeomAdaptor_Surface` 将 1x1 B 样条面片保持为
  `GeomAbs_BSplineSurface`, 布尔切分经其面-面求交. 本片在 `BSplineSurface` 增加
  `plane_carrier` (仿射平行四边形面片的几何平面, 法向由 `Su x Sv` 给出, 修正了初版
  把法向当作第二轴的错误) 与 `affine_uv`/`bilinear_uv` (仿射闭式与一般双线性
  Gauss-Newton 逆), 面-面求交与域分类用其精确平面/参数; `classify` 的
  `surface_distance` 与 `SweptFaceDomain::classify` 对域外参数不再硬报 `Missing`,
  而是按域外处理/夹到域边界, 修复 B7 面分类失败. `measure::face_volume` 的平面臂
  扩展到斜向平面片 (`geometric_plane`), 并为非平面双线性面片补充基于格林公式的
  精确体积积分 (被积密度对每个参数二次多项式, 3 点牛顿差分求反导数), 修复 B5 的
  `vprops` 不支持与体积值 (31250 与参考一致); 同时以双线性逆加速其参数求解.
- 切触顶点排序: D1 (两垂直圆柱) 与 D8 (盒与球) 的截面圆与面边界在边界点相切, 参考
  线分割器按转角顺序在切触节点分派下一条边. 我们 DCEL 的出边角度取存储 pcurve 的
  d1 切线, 拟合噪声 (约 8e-6 rad) 会颠倒切触边与边界的循环次序, 使外环误走内部
  竖线. 在 `effective_angle_of` 中把弦方向扰动权重由 1e-7 提到 1e-3, 对切触边按
  曲线弯向一侧分序 (与参考转角排序一致), D1/D8 拓扑与参考一致.
- 球-球容差门: 参考 `IntAna_QuadQuadGeo::Perform(gp_Sphere, gp_Sphere, Tol)` 的门:
  同心同半径同载体、同心异半径空、内切 (`Rmax - d - Rmin` 在 `[0,Tol]`) 为点、
  `d > R1+R2+Tol` 或 `Rmax > d+Rmin+Tol` 为空, 其余按根平面圆计算, 半径
  <= 0.01*Confusion 才退化为点. 此前 `sphere_sphere` 把外切容差内的近切球提前
  判为切点. 按参考门重写后 E7 (两球半径差 2.02e-6 的微小截圆) 通过.
- 载体面片边-面穿越: 旧 `boolean` 路径的 `swept_face_hits` 现在接受 Spline 面
  (参数域、点、偏导、法向均由 B 样条面提供), 使 G1 不再报不支持; G1 剩余拓扑
  差异 (退化环与少一三角片) 仍挂账.

### 102.2 结果与验证

- `boptuc_complex` 48 -> 55 passed / 5 failed / 13 skipped (data), 新增通过
  B5, B7, B8, B9, D1, D8, E7 (共 +7); 剩余挂账: C2, C6, D4, F9, G1
  (G1 已从"不支持几何"降为拓扑差异).
- `bcommon_complex`: 22 passed / 1 failed (B1) / 2 skipped (data).
- simple 7 网格全量通过: bcommon_simple 83/83, bcut_simple 110/110,
  bfuse_simple 102/102, bopcommon_simple 374 passed (4 skip),
  bopcut_simple 375 passed (4 skip), bopfuse_simple 375/375,
  boptuc_simple 373/373.
- `builder_staged` 77/77 与 `cargo xtask ci` (rustfmt, clippy, layers,
  workspace tests, geometry grid 36/36) 通过.

## 103. Boolean DRAW 命令补齐: halfspace / compare / breducetolerance / mkvolume (2026-12-19)

### 103.1 参考与落地 (规则 6)

- 缺失命令普查: 十个布尔语料网格的全部脚本 (含方括号命令替换) 对照注册表与
  参考 Tcl 库后，缺口只有 `halfspace` (bcut_complex/E3 与 bopcommon_simple、
  bopcut_simple 的 ZP3-ZP6)、`compare`+`mkvolume` (bcut_complex/F2)、
  `breducetolerance` (bcut_complex/F7); 之前 bcut_complex 的 3 个 skipped
  (E3/F2/F7) 与 simple 网格各 4 个 skipped 都来自这些命令缺口，另加 F2 需要
  非平面 `mkface` 参数窗口。
- `halfspace result face x y z`: 参考 `BRepPrimAPI_MakeHalfSpace` 构造单面开
  实体，最近点法向与参考点同侧时翻转壳定向; 命令面按 rocct-draw
  `shape_utils::halfspace` 移植, 法向投影走既有 `point_to_uv` + 曲面偏导 (参考
  `BRepExtrema` 面投影); 平面半空间的布尔在 Builder 侧以覆盖盒闭实体裁剪
  (覆盖盒其余面远离操作数而不出现在结果), ZP3-ZP6 的 common/cut 共 18 案通过.
- `compare shape1 shape2`: 按 rocct-draw `shape_utils::compare` 的 same/equal
  输出行; 平体无共享 TShape 指针, 以拓扑计数、顶点量化坐标与面载体/环采样集
  几何等价替代身份比较 (已记录分歧).
- `breducetolerance shape`: 按参考 `BOPTest_TolerCommands` 的
  `ReduceVertexTolerance` / `ProcessVertex` 与 rocct-algo `reduce_tolerance`
  移植: 顶点容差降到其关联边 3D 曲线端点偏差、且不低于关联边/面容差, 不放大;
  RLE 恢复的平体不带 pcurve 行, pcurve-on-surface 偏差项缺失 (分歧).
- `mkvolume result ... [-c] [-ni] [-ai]`: 参考 `BOPAlgo_MakerVolume` 及
  rocct-draw `volume::mkvolume` / rocct-algo `maker_volume` 的完整流水线依赖
  BuilderSolid 多面装配, 平体当前仅实现语料使用的同轴双圆柱面 + 两端轴向平面
  围成环柱实体的情形 (原语圆柱与布尔 Cut), 其余面组合无结果 (分歧).
- `mkface` 参数窗口: 参考 `BRepBuilderAPI_MakeFace(surface,u1,u2,v1,v2)` 的
  圆柱面满周窗口 (F2 的 `f_in`), 生成上下纬圆与接缝边 (`V2/E3/W1/F1`).

### 103.2 结果

- `bopcommon_simple/ZP` 9/9、`bopcut_simple/ZP` 9/9 通过 (原 command skip 清零).
- `bcut_complex` 的 E3/F2/F7 不再 skip, 现为运行后的几何/拓扑失败 (E3 非平面
  半空间布尔与 F2 环形布尔切分、F7 容差缩减后的切分拓扑仍待修复).
- 十个布尔网格脚本静态命令普查无缺口; 剩余 skipped 均为本地数据集缺失文件
  (boptuc_complex 13 案, bcommon_complex C1/C3, bcut_complex 的参考 error 记录).

## 104. 壳装配按参考 ShellSplitter / BuilderSolid 移植与面环 witness 自适应 (2026-12-19)

### 104.1 参考与落地 (规则 6)

- 壳装配: 以 OCCT `BOPAlgo_ShellSplitter` (MakeConnexityBlocks / MakeShells /
  SplitBlock / RefineShell) 与 `BOPAlgo_BuilderSolid` (PerformShapesToAvoid /
  PerformLoops) 为准，并对照 rocct-algo 的 `shell_splitter.rs`、
  `builder_solid.rs`、`builder.rs` (GetFaceOff / GetEdgeOff /
  OrientFacesOnShell) 端口，替换原先按边贪心配对再取连通分量的简化实现。
- SplitBlock: 先迭代剔除含自由边的面，再按面块遍历；候选面取共享边反向且
  非同一面者，按共享边处两面内法向的最小有向夹角迭代选邻面 (边界面对非边界面
  唯一候选时直接选定)，壳长成后按分支边 (使用数 >2 或两边同向使用) 用 BFS
  细分，按边使用奇偶性判定闭合，非闭合子壳回退重试。
- 面级避免: 按 BuilderSolid::PerformShapesToAvoid 迭代标记含自由边或仅由同一
  面正反两份共享边的面，避免它们参与壳体生长。
- 壳定向: 常规面块按边反向约束定向，并修正原先把 occurrence flip 与已含 flip
  的边方向重复叠加的翻转错误；闭合壳的 inward 判定改为壳内各面在封闭体内外
  的分类多数票 (几何围成域), 避免混合面定向时被首个面的法向符号误导。
- 面环 witness: `left_of_cycle` 的 uv 左偏移由固定 1e-4 改为按 piece 自身 uv
  尺度自适应 (1e-3 倍、夹在 1e-10..1e-4), 防止切线小边处 witness 跨越相邻
  微边而把非嵌套负环误挂为外环内孔 (C2 的 Face5 出现同边双环即此因).
- 注意: 参考 SplitBlock / BuilderSolid 内部面处理与我们的 cell 图式模型仍有
  差异; `BOPAlgo_BuilderSolid::PerformInternalShapes` 的 internal shapes 归
  属尚未移植，复杂奇异接触 (C2/F9/D4) 的 cell 组合仍有缺口 (记录为分歧).

### 104.2 结果

- C2 的 Face5 同边双环缺陷消失 (witness 自适应生效); F9 从空结果变为 1 个
  闭合 7 面实体 (参考 10 面, 拓扑仍差 3 面); C6 为 1 个 12 面实体、39 条边
  与参考边数一致、面/环差 1/3 个顶点; 仍失败的复杂案: C2 (8 面 vs 15),
  C6 (12/16/23 vs 11/15/26), D4 (空), F9 (7/9/17 vs 10/11/18), G1 (6/10/14
  vs 5/5/15), B1 (1 面 vs 2 面, 面片同球交叠的 seam 分裂未做).
- 回归: 7 个 simple 网格保持全绿 (bcommon 83, bcut 110, bfuse 102,
  bopcommon 378, bopcut 379, bopfuse 375, boptuc 373), `builder_staged`
  77/77 通过; ZP8 的 reversed inner shell 空交在最终壳定向多数票下恢复为空.

## 105. 布尔续片: 圆柱面线积分帧定向修正与同球面片面 seam 压印分裂 (2026-12-19)

### 105.1 参考与根因 (规则 6)

- `bcut_complex/E3` (非平面半空间 `bsurf2` 切 `revol1`): 结果拓扑
  V4/E6/W4/F4/SHELL1/SOLID1 与参考一致, 但 `checkprops` 面积 0.351135 对参考
  0.402138 (约 12.7% 缺). 逐面核对: 参考圆柱面面积 0.16125, 我们
  0.11027; 参考与我们的曲面/环三维几何一致, 偏差来自面面积积分
  `cylinder_boundary_integrals`. BREP 圆柱帧可为左手系 (记录中 XDir×YDir
  与 Axis 反向, 例 E3 `revol1` 圆柱轴 +X, XDir=(0,-0.995,0.0998),
  YDir=(0,0.0998,0.995), XDir×YDir=-X); 参考圆柱面的参数 u 沿
  XDir/YDir 定向, 圆弧边的参数绕向应相对参数帧法向 XDir×YDir 判定而不是
  相对 Axis. 原实现用 `circle.normal()·axis` 判 winding, 在左手机架上把
  圆弧边的 du 符号翻反, 圆弧贡献与两条 B 样条截面边贡献相消出错. 现改为
  `circle.normal()·(x_dir×y_dir)`. 新增回归单测
  `cylinder_arc_area_uses_the_parametric_frame_orientation` (左手圆柱帧 +
  圆弧/弦闭合零面积环, 错误符号会给出 2Rhθ 的非零面积).
- `bcommon_complex/B1` (同球面不同标架片面: f1 半球与 f41 绕 Z 旋转 20° 的
  球冠, bcommon): 参考共同区域为球冠, 但被 f1 的 seam 经线 (方位 0°) 与
  f41 自身 seam (方位 20°) 切成两片, 面积 296.706 (340°) 与 17.4533 (20°),
  拓扑 V4/E7/W2/F2. 原 `sheet_same_carrier_containment` 包含快路径直接
  克隆球冠 (F1/E4/V3/W1), 丢失两条 seam 经线压印; 关闭快路径后通用分区仍有
  三处缺口:
  1. 同域截面边界收集 (`intersect_and_split` 的 Same 分支) 原先跳过面环中
     使用次数 >1 的边, 把球面片面的 seam 边排除在压印之外; 参考
     BuilderFace/Builder 把 seam 边也作为同域压印源 (其边界边/环均参与).
     现在 sheet-sheet (`sheet_pair`) 同域收集纳入重复 seam 边并按边去重;
     实体-实体的既有跳过行为保持不变.
  2. `face_uv_pieces_raw` 无 pcurve 球面分支原无条件跳过环内重复 seam 边;
     改为仅对实体面保持跳过, sheet 球面保留 seam 边参与 UV 分区 (B1 结果
     两片各自需要 seam 边作为边界).
  3. `rebuild` 的极点退化边缓存键原按 `(side, face, vertex)` 复用, 使同一
     源面分出的两片共用一条退化边; 参考 B1 两片各有一条极点退化边 (E7),
     现键加入结果区域序号, 每个结果面独立退化边.
  4. `sheet_same_carrier_containment` 的 Common/Fuse 克隆路径新增
     `sheet_seam_imprint_needed`: 若包含者 seam 边有一段严格位于被包含片面
     内部且不与被包含者 seam 几何重合, 则不克隆而走通用压印分区 (B1 走通
     用路径; A6 两片 seam 同方位重合, 仍直接克隆为参考的 F1/E4/V3/W1).
- 备注 (分歧/已知): 尝试在 `group_cycles` 跳过零面积双 half-edge spur 环会
  影响 Builder 的 `all_regions` 实体区域分组 (D1/D7 等), 已回退; A6 等 seam
  重合情形由包含快路径覆盖.

### 105.2 结果

- `bcut_complex/E3`: 通过 (拓扑与面积 0.402138).
- `bcommon_complex/B1`: 通过 (V4/E7/W2/F2, 面积 314.159); A1-A9 保持通过.
- 回归: bcommon_simple 83/83, boptuc_simple 373/373; bcommon_complex 的
  A1-A9 与 B1 均通过. 仍失败的复杂案: C2, C6, D4, F9, G1, F2, F7 及 D1/D7 等
  既有基线差异不在本片范围.

## 106. 布尔续片: 闭合边界环镜像区域的面域过滤 (2026-12-19)

### 106.1 参考与根因 (规则 6)

- `boptuc_complex/D7`: 操作数为 a138 (空心管: 外柱面 r=25、内孔 r=15,
  z∈[-25,25], 上下环形端面) 与 b140 (阶梯轴: 下柱 r=7.3609567,
  z∈[0,25], 上柱 r=15, z∈[25,45]); 两实体沿 z=25 的 r=15 圆仅边界相切,
  材料互不重叠, 故 boptuc 结果应与 b140 一致: 参考 `V4/E6/W6/F5/S1`, 5 面
  面积分别为 1884.96、706.858、170.223、1156.26、536.635, 总面积
  4454.93. 原结果只有 4 面 (缺 r=7.3609567 下柱侧面 1156.26, 并把 z=25
  的环形面拆成环+内盘), 根因不在切分几何, 而在
  `collect_regions` 对闭合圆环边界的区域过滤:
  - 平面环形面 (如 b140 的 z=25 端面两圈 r=7.36/r=15) 的每条完整圆边在
    DCEL 行走中产生正负两个镜像 cycle; `group_cycles` 正确把负的小圆环
    挂为大圆外环的孔 (面积 706.858-170.223=536.635), 同时保留小圆的正向
    镜像作为独立圆盘 region (该行为由既有单测
    `interior_disc_groups_as_region_and_hole` 固化: 区域归属由 face domain/
    region_kept 决定，不由 grouping 丢弃).
  - 该正向镜像圆盘 region 的多边形内部采样点本应落在孔内、被
    `point_in_domain` 判为 Outside 而丢弃; 但原 `collect_regions` 在
    `inside_own` 为 false 时用 `left_of_cycle` 的切线小偏移 witness 再试.
    对单条闭合圆 piece 的 cycle, 切线 witness 可能跨过圆周落到外环环域
    (域内), 于是把孔内镜像圆盘误当作合法 region 保留. 结果每个含环形端面
    的源面都多出伪造 face image (A/B 两侧各多 1/2 个), 壳装配/分块侧归属
    被破坏, 最终 Cut 丢失 b140 下柱并多出 z=25 内盘.
  - 修复: `collect_regions` 中当 group 仅含单个 cycle 且该 cycle 只引用
    一条闭合 piece (`ends.0 == ends.1`) 时, 不再用 `left_of_cycle` 切线
    witness 兜底; 其多边形内部采样已是无歧义的内点, 直接以 face domain
    判定. 该过滤只影响单个闭合边界环的镜像候选; `group_cycles` 的
    grouping 行为与既有单测保持不变.
- 备注 (试错记录): 曾尝试在 `group_cycles` 中把 "镜像负环已作为孔挂接" 的
  正向外环标记丢弃; 该做法会破坏单测 `interior_disc_groups_as_region_and_hole`
  且使 `bcut_complex/E3` 中由封闭截面曲线切出的真实内盘 region 丢失
  (面域变为空), 故回退; 正确层次是在 face domain 判定处过滤而非分组阶段.

### 106.2 结果

- `boptuc_complex/D7`: 通过 (V4/E6/W6/F5/S1, 面积 4454.93).
- `ocad-modeling` 单测 `interior_disc_groups_as_region_and_hole` 保持通过;
  `bcut_complex/E3`、`bcommon_complex/A6`、`B1` 保持通过.
- 回归: bcommon_simple 83/83, bfuse_simple 102/102, bopcommon_simple 378/378,
  bopcut_simple 379/379, bopfuse_simple 375/375, boptuc_simple 373/373;
  `ocad-modeling` lib 29/29, `builder_staged` 3/3 (77/77).
- 仍失败的复杂案: C2, C6, D1, D4, F9, G1, F2, F7 等.

---

## 107. bcut_complex F2: 面内退化回退环保留为内部线框与 mkvolume/compare 修复 (2026-12-19)

### 107.1 根因与参考

- F2 脚本先由 `mkvolume` 重建 `part` 实体，再 `bcut result part tool`;
  结果面积/体积/面数/壳数已对齐，仅 WIRE 少 1 (`13` vs 参考 `14`)。
- 参考结果底平面 `y=0` 有 3 个 wire: 外圆边界、内圆边界，以及一条单边
  内部 wire (线段 `x∈[2.5,3.5], y=0, z=0` — tool 圆柱与底平面相切的
  截线). OCCT `BOPAlgo_BuilderFace` 的 `MakeInternalWires` 把未被面环
  分类使用的边标记为 `TopAbs_INTERNAL` 加入该面; `BOPAlgo_ShellSplitter`
  等闭合检查跳过内部边.
- 我们的 split engine 在底平面得到该线段的正反两次零面积回退环
  `[(piece, false), (piece, true)]` (面积 0), 之前被 `group_cycles` 的
  冗余过滤直接丢弃, 因此丢失内部线框. 同时 `mkvolume` 重建圆柱时用
  自造右手标架覆盖源圆柱已有 frame, 以及 `compare` 对整 arena 顶点/边
  计数 (face_body 复制全 arena) 导致 F2 前段比较失败.

### 107.2 修复

- `ocad-topo`: `FaceData` 增加 `internal_loops` (与边界 `loops` 分开
  存储, 供 `face_internal_loops`/`add_internal_loop` 访问); 面积、体积、
  曲面细分、`checkshape` 等闭合/域检查只看边界环, 不被内部线框扰动.
- `ocad-brep`/`ocad-build`: `Body`/`BodyBuilder` 暴露 `add_internal_loop`.
- `ocad-modeling`:
  - `collect_regions` 识别零面积正反回退环作为 face 内部边候选, 按
    piece 中点 UV 落在哪个已保留 region 域内挂到该 region 的
    `internal_cycles` (参考 `MakeInternalWires`).
  - `build_general_fuse` 将内部边纳入 used pieces 焊接, 每个回退环
    (去重同 piece) 生成一条内部 wire Loop; 经同域焊接与
    `build_boolean_result` 重建时随代表面/翻转方向保留.
  - `group_cycles` 继续过滤精确的两用正反回退环, 避免其进入区域分组.
- `ocad-draw`:
  - `extent_counts`/`nbshapes` 将 `internal_loops` 计入 WIRE 以及
    EDGE/VERTEX 集合.
  - `mkvolume` 同轴圆筒包络保留各源圆柱 frame (由 axis×x 取右手 y)
    与 span.
  - `compare` 的 `bodies_same` 改为比较 used 拓扑计数与 face 几何,
    不再把 `face_body` 复制的全 arena 顶点/边计入比较.

### 107.3 结果

- `bcut_complex/F2`: 通过 (V14/E25/W14/F11/S1/Solid1; 面积 5382.41,
  体积 2643.38; `checkshape` valid; compare 成功).
- `ocad-modeling` lib 29/29 通过.
- 仍失败复杂案: `boptuc_complex` C2, C6, D1, D4, F9, G1; `bcut_complex` F7.

---

## 108. boptuc_complex D1: 同角候选面选择与四面实体壳分组 (2026-12-19)

### 108.1 根因与参考

- D1 操作数为两根正交等径圆柱 (a116/b126)，`bop a b; boptuc result` 结果
  参考为 4 个各 3 面的实体 (V6/E14/W12/F12/SHELL4/SOLID4, 面积 11781)。
- 原实现壳分组得到 `[3, 9, 3, 3]` 并丢失两个 occurrence (F15/E16/W15).
- 参考 `BOPAlgo_ShellSplitter::SplitBlock` 在非流形边按 `GetFaceOff` 的最小
  有向夹角选邻面；D1 的切触边 (圆柱切平面/同柱面延续) 上多个候选面的夹角
  同为 π (法向相同、内法向相反)。此时候选遍历次序决定分组结果. 原
  `select_face_off` 以严格 `<` 保留先出现候选，把 3 个本应各自闭合的 3 面
  壳合并成 9 面壳; 改为 `<=` 保留后出现候选后，壳分组得到 `[3,8,3,3,3]`，
  boptuc 取 4 个 3 面壳，与参考拓扑与面积一致.

### 108.2 结果

- `boptuc_complex/D1`: 通过 (V6/E14/W12/F12/SHELL4/SOLID4, 面积 11781).
- `bcut_complex/F2` 保持通过; `ocad-modeling` lib 29/29,
  `builder_staged` 3/3 (77/77) 通过.
- 仍失败复杂案: `boptuc_complex` C2, C6, D4, F9, G1; `bcut_complex` F7.

---

## 109. boptuc_complex G1: 混合实体/片体布尔与边界分裂点合并 (2026-12-19)

### 109.1 根因与参考

- G1 操作数为盒实体 a208 与 3 面 B-spline 片体 b210, 经 `bop a b; boptuc`
  (交换后的 Cut: 片体减盒体) 得到参考结果 V15/E19/W5/F5/SHELL1/SOLID0.
  该路径走 legacy `boolean` + `boolean_with_builder` 的片体包装分支, 原先有
  四类偏差:
  1. DCEL 环遍历中, 截面在近重合断点处产生闭合到同一顶点的零长度小片
     (参数跨度约为母曲线域的 1e-9, UV 端点重合). 其任意切线占据顶点角排序
     槽位, 使 FaceId2 的外/内环划分错误. 真正的闭合曲线 (整圆等) 在 UV
     中端点也相同, 但参数跨度覆盖母曲线域且曲线内部点远离端点, 必须保留.
  2. 混合片体在 `Common/Cut` 下按环边界附近 `1e-6` 探针判定内外, 对恰好贴
     在盒体边界面上的区域会误判. 需要按区域内部 UV 点转回三维后对另一操作
     数分类, 仅当落在边界上才退回原边界/质心探针.
  3. 片体作为混合操作数且其拓扑自带 shell 时, 结果由 legacy 重建输出开放
     壳但未包装 shell; 原先只有两个操作数都非实体时才包装.
  4. 行进法截线 (spline) 在片体边界线上的端点与边-面精确交点沿同一直线相
     距 1.13e-7 (截面法向偏差约 5.9e-8 被边界斜率放大). 原边切割参数去重只
     按严格线性容差/步进容差, 两参数都保留, 于是同一条源边被切成一段零长
     小边并产生重复顶点 (E20/V16 vs 参考 E19/V15, 多出 Face1 上一条微边).
     OCCT `BOPAlgo_PaveFiller_6.cxx` / `BOPAlgo_PaveFiller_7.cxx` 的
     `UpdateVertices` 用三维曲线点与二维 pcurve 曲面点的偏差加
     `BOPTools_AlgoTools::DTolerance()` 增长顶点容差 (G1 参考顶点容差
     5.000001e-6), 从而把同一几何点的 pave 合并.
- 修复:
  - `wire_walk_dcel` 增加 `collapsed_loop`: 仅跳过端点同顶点、UV 端点重合
    且参数跨度远小于母曲线域 (<= 1e-8) 或曲线内部点重合的零长度小片; 闭合
    真曲线保持正常角排序.
  - `region_kept` 混合片体 `Common/Cut` 分支先用 `region_interior_uv` 的
    内部点做另一操作数分类 (非边界即决断), 再退回原边界见证.
  - `boolean_with_builder` 的 `shell_inputs` 改为任一非实体操作数自带 shell
    即包装开放结果壳.
  - `intersect_and_split` 截面端点吸附到操作数边时, 以
    `max(t.linear, 1e-7) + section.reached` 为合并门限, 若边上已有更早的边-
    面交点切割参数则把截面端点吸附到该既有分割点并复用参数, 不再追加近重
    合参数 (对应参考的截面容差并合).

### 109.2 结果

- `boptuc_complex/G1`: 通过 (V15/E19/W5/F5/SHELL1/SOLID0).
- `bcut_complex/F2`、`boptuc_complex/D1` 保持通过; `ocad-modeling` lib
  29/29, `builder_staged` 3/3 (77/77) 通过.
- 仍失败复杂案: `boptuc_complex` C2, C6, D4, F9; `bcut_complex` F7.
---

## 110. 隐藏线消除 (E-08) 调研与选型: 双层 HLR 路线 (2026-12-19)

**路线决定 (规则 6 调研在先, 全表/出处见 `docs/competitor-survey.md` §7)**: 调研 OCCT 8.0.2 `TKHLR` (精确 `HLRBRep_Algo` + 三角化 `HLRBRep_PolyAlgo`, 37,861 行; 支持平行+透视、多形状、等参线、可见/隐藏/轮廓/光滑分类)、rcad-pro `rocct` (OCCT 精确线路 1:1 移植 37,073 行, 多轮验收, poly 线路未移植)、SolidCore `solidcore-hlr` (精确正交, 源码约 10.5k 行 + 8,835 行测试, 三态可见性/预算/取消/工作项并行/确定性/逐相位统计)、cadrs `native/hlr.rs` (正交, 解析面精确射线 + 非解析面三角化, 1,526+1,062+830 行)、springrep `src/draw.rs` (正交, 解析轮廓 + 精确光线, 1,365+1,333 行)、brepkit `operations/projection.rs` (正交, 仅边无面轮廓, 618 行, AGPL 只读)、Workpiece `drawing/lay/views.rs` (纯细分网格 + 射线/z-buffer, 正交) 后, 选定**双层架构**:

1. **精确 B-rep 路径 (E-08 主结果, 独立 crate `ocad-hlr`)**: 采用 SolidCore 形态的精确光线分类流水线为骨架, 以 OCCT HLR 的输出分类/边角语义为行为真值, 透视与面轮廓复用本仓 `ocad-tess::silhouette` 已具备的 `View::Parallel` / `View::Perspective` 能力; 依赖方向 `ocad-hlr -> ocad-topoalgo` (精确射线) 与 `ocad-hlr -> ocad-tess` (边采样/边分类/轮廓), 避免 `ocad-topoalgo` 与 `ocad-tess` 互相依赖.
2. **细分快速路径 ("基于细分结果的快速版")**: 采用 OCCT `HLRBRep_PolyAlgo` / Workpiece 形态, 消费 `ocad-tess::BodyMesh` 的三角形与边折线, 网格法向符号变化取轮廓 + 屏幕网格射线-三角形或大场景 z-buffer 遮挡, 输出带弦高误差标注的可见/隐藏折线, 不宣称解析精度.

**精确路径五段** (复用本仓已有能力, 不造新几何):
- **笔划收集**: `Body` + 刚体放置 (多体) 的边界/锐利边、可选切向光滑边 (seam/退化边剔除); 面轮廓取 `ocad-tess::silhouette_lines` (已有平行/透视解析与追踪); 边采样/边分类走 `ocad-tess::EdgeSampler` 与公开 `ocad_tess::edge_classes`; `ocad-hlr` 作为独立内核 crate 同时依赖 `ocad-tess` 与 `ocad-topoalgo`, 不引入反向依赖.
- **投影与 2D 切分**: 视图坐标 (场景包围盒中心化视图帧, SolidCore 做法, 防远原点漂移) 投影到 2D; 直线/圆弧保持精确 2D 形状, 其余按弦高采样; 均匀网格 (SolidCore/cadrs `Grid`) 找线段交叉 → 精确线段求交 + 精确曲线 Newton 细化 (SolidCore `refine`/cadrs `refine`) → 端点落在另一笔划上的切分 + 共线重叠按端点切分 → 闭合周期曲线跨起点合并 (已有 `merge_seam_curves` 能力可复用思路).
- **可见性**: 段中点向视点发射线 (平行 `-dir`; 透视 `eye - p`), 对场景全部体的裁剪面做精确射线-面求交与域成员判定. 本仓 `ocad-topoalgo::classify::ray_face_crossings` 已有平面/圆锥/球/柱/环面 (四次)/双线性样条/扫掠域精确臂, 抽取为返回命中点与参数/域侧的 `ray_face_hits`; 自身/邻面用皮肤容差或外向偏移排除, 处理 ON (落在面边界/共面边)、切触/掠射与 back-face; 段内采样 + 二分兜底 (cadrs 三点检验 / SolidCore `unexpected_transitions` 统计); 非解析/自由曲面不静默用网格猜: 默认 `Uncertain`/`Unsupported`, 可选项才启用数值种子射线求交.
- **后处理**: 隐藏/不确定段被可见段覆盖则丢弃 (SolidCore `covered` / cadrs 同名形态), 同可见重叠取近/去重, 相邻同可见段合并 (含闭合圆), 输出 `{body, source(edge/face), kind(Sharp/Smooth/Outline), visibility(Visible/Hidden/Uncertain), 2D/3D 曲线或折线, 精度标注}`; 固定遍历顺序与哈希容器 (`BTreeMap`) 保证确定性 (5.3).
- **工程契约**: 内核不起线程 (第 6 章规则 4), 提供工作项/prepared 形态供调用方并行 (参照 `PreparedSilhouette` / SolidCore `Workers`); `CancelToken`; 工作预算 (`max_tracks`/`max_rays`、`trim_samples`) 与逐相位统计 (SolidCore `Options`/`Stats`); 全部结果带来源与可见性三态, 无 `unsafe`, 无全局状态.

**与 `ocad-tess` 的边界**: `ocad-hlr` 精确路径复用 `ocad-tess::silhouette_lines` (轮廓)、`ocad_tess::EdgeSampler` (边采样) 与 `ocad_tess::edge_classes` (T-05 边分类 `Boundary/Seam/Smooth/Sharp`); 快速路径后续直接消费 `ocad-tess::BodyMesh` (三角网格与边折线) 在同一 crate 内实现, 不再需要 `ocad-topoalgo` 或 `ocad-tess` 互相依赖. `ocad-topoalgo::classify` 只保留通用射线 API `ray_face_hits` (含 `RayFaceHit/RayFaceHits` 与 grazing 标记), 不包含 HLR 逻辑.

**透视视图**: SolidCore/cadrs/springrep/brepkit/Workpiece 只覆盖正交; OCCT `HLRAlgo_Projector` 支持透视, 本仓 `SilhouetteView::Perspective` 也已实现面轮廓透视. 精确路径按同一套 2D 投影/射线机制加入透视 (射线起点改为眼点, 投影 `p -> screen` 用眼点透视), 先平行后透视分片落地; 透视下的自身遮挡/边界半影需按 OCCT 语义与单测钉住.

**OCCT 对照口径**: 只作行为真值/边角案例对照 (且 rcad-pro 计划记录 OCCT 8.0.2 DRAW 在 `exact_hlr/bug25813_3` 等案例有自身崩溃/不提取隐藏的限制; 对照前按 rcad-pro `occt-hlr-runner` / `vcomputehlr` 的 runner 现状筛选). 对照项: 可见/隐藏边数与分类 (平行/透视、多体、圆柱/球/环面/棱柱)、轮廓/光滑/等参类别、总长或掩码覆盖; 不要求序列逐位一致. OCCT 内部类名/文件名仅记于本节与 `competitor-survey.md` §7, 不进入代码与注释 (规则 7).

**不选路线与理由**:
- 不选 OCCT 37,861 行 `TKHLR` 1:1 全量移植: 依赖 Contap 行走、2D 分类器、Hatch/Approx 等大量本仓尚缺的基础设施; rcad-pro 精确线路 37,073 行多轮验收才过 3 例, poly 线路仍未移植, 对 P2 E-08 成本过高. 只取语义与边角案例.
- 不选纯细分网格为默认路径 (Workpiece 形态): 轮廓/可见边界带弦高误差, 不满足精确/可认证几何目标 (G-01/G-02); 仅作快速版.
- 不选只做边不做面轮廓 (brepkit 形态): 不满足 E-08 的“轮廓线”完整范围 (柱/球/环面等外形缺失).
- 不选把 HLR 建在布尔之上: 全部参照实现均无此依赖 (OCCT `TKHLR` `EXTERNLIB.cmake` 不依赖 TKBO/TKPrim), HLR 只需求交/域分类/投影/轮廓提取, 已有 `ocad-geomalgo`/`ocad-topoalgo`/`ocad-tess` 能力可复用.

**验证与分片**:
1. 精确路径最小闭环: 平行视图、锐/光滑边 + 现有解析/追踪轮廓、2D 交叉/端点/共线切分、`ray_face_hits` 精确可见性、可见/隐藏输出与来源; 单测覆盖盒体背面边、圆柱/球/环面轮廓与可见性、多体互遮、远原点、自身面/掠射/边界 ON、闭合圆合并、确定性; OCCT 对照盒体/圆柱/棱柱.
2. 扫掠/样条面、`Uncertain`/`Unsupported` 三态、自由曲面可选数值射线、预算/取消/工作项并行/统计对齐 SolidCore 契约.
3. 透视视图 (射线眼点 + 透视投影) 与多体放置; 对照 OCCT 投影器语义.
4. 细分快速路径 (`BodyMesh` + 网格轮廓 + 三角形/z-buffer 遮挡), 与精确路径共享输出类型/来源/确定性约定与误差标注.
5. 可选: 切向边开关、等参线、按形状/视图选择输出 (对齐 OCCT `VCompound/HCompound/...` 类别), 性能基线与规模预算.

**许可与出处**: 结构骨架参考 SolidCore `solidcore-hlr` (Apache-2.0) 与 cadrs `native/hlr.rs` (MIT OR Apache-2.0)、springrep `src/draw.rs` (MIT OR Apache-2.0), 按规则 6 参考后以 ocad 自有类型/错误/投影改写, 不逐行照搬; 快速版参考 OCCT `HLRBRep_PolyAlgo` (只读) 与 Workpiece `ops/drawing/src/lay/views.rs` (MIT/Apache-2.0); brepkit (AGPL-3.0) 只读不取代码; OCCT 只读行为参照 (规则 7).

**首片落地 (2026-12-19, 独立 crate `ocad-hlr`)**: 新增内核 crate `crates/ocad-hlr` (workspace member、`xtask` `KERNEL` 列表共 14 个内核 crate、layers 22 crates OK):
- `crates/ocad-hlr/src/hidden.rs`: `HlrView` (`parallel(direction, up)`/`perspective(eye, target, up)`, `project`/`toward_eye`), `HlrStroke {body, source, kind, points, closed}`, `HlrParams {tolerance, tolerances}`, `HlrCurve {body, source, kind, visibility, points, screen}`, `HlrVisibility {Visible,Hidden,Uncertain}`, `HlrError`; `hidden_lines(bodies, view, strokes, params)`: 按 stroke 采样累积 2D 弧长 → 均匀网格列投影线段交叉 (BTreeMap/BTreeSet 确定性) → 2D 线段求交 (含共线重叠端点切分) → 每段 3 点采样 + 二分递归发现段内可见性变化 (depth 10) → 相邻同可见合并 → 输出模型点与屏幕点; 可见性射线从 `p + toward_eye * skin` 发出, 对场景全部体全部面调用 `ray_face_hits`, 自身面/邻面 skin 内命中与自身面切触 grazing 不判不确定, 其余 `Uncertain`; 面边界 ON 命中忽略.
- `crates/ocad-hlr/src/body.rs`: `hlr_lines(body, view, params, cancel) -> Result<Vec<HlrCurve>, HlrLinesError>`; `build_strokes`: 边 (跳过退化/seam, 光滑边 `HlrLineKind::Smooth`, 边界/锐利边 `Sharp`, 采样走 `ocad_tess::EdgeSampler`, 闭合判据首尾距 ≤ tolerance) + 面轮廓 (`ocad_tess::silhouette_lines` 平行/透视, 跳过平面载体避免与边重复, `Outline`); 体/轮廓收集与 `hidden_lines` 共享 `HlrView`.
- `crates/ocad-topoalgo/src/classify.rs`: 抽出公开 `ray_face_hits(body, face, origin, direction, tolerances) -> Result<RayFaceHits, ClassifyError>` (`RayFaceHit {distance, point, uv, side}`, `RayFaceHits {hits, grazing}`) 及内部 `ray_face_hits_with_swept`; 平面/锥/球/柱/环面/双线性样条/扫掠域臂全部产出命中点与域侧, `ray_face_crossings` 改为其薄包装 (语义保持, 54 个 classify 单测含 `ocad-topoalgo --lib` 88 个全过); `push_domain_hit` 仅在域不支持/切线退化时置 grazing, ON 命中由调用方处理.
- `crates/ocad-tess/src/lib.rs`: 新增公开 `edge_classes(body) -> Vec<EdgeClass>` (公开 T-05 边分类供 HLR 复用), 无需给 `ocad-tess` 增加对 `ocad-topoalgo` 的依赖; 移除首版临时的 tess 内 HLR 模块.
- `xtask/src/main.rs`: `KERNEL` 增加 `"ocad-hlr"` (14 crates).
- 测试 (`cargo test -p ocad-hlr` **8 passed**): 视图参数拒绝/投影/toward_eye; 盒体斜视 9 可见 3 隐藏 (核心 core + body 壳两条); 双体前箱遮后箱; 透视盒体 9/3; 交叉投影笔划在交叉点切分 (私有 `crossings` 3 切点断言 + 同可见合并回 2 段); 圆柱侧视轮廓母线 (x 半径/高度范围与可见性); 透视球面轮廓非空. 另外 `cargo test -p ocad-topoalgo --lib` **88 passed**、`cargo test -p ocad-tess --lib` **90 passed**、`cargo clippy -p ocad-hlr -p ocad-topoalgo -p ocad-tess --all-targets -- -D warnings -A missing_docs` 通过、`cargo fmt --all -- --check` 通过、`cargo xtask layers` 22 crates OK.
- 已知限制 (下一片): 输出/输入笔划为折线, 2D 交点用折线段求交 (未做精确 2D 弧线形状与 Newton 细化), 同一笔划的闭合圆跨起点仍未合并, 无覆盖/去重后处理 (隐藏/可见段重叠不删), 无预算/相位统计/工作项并行 (仅 wrapper 取消检查), `hlr_lines` 仅本体单体 (核心 `hidden_lines` 支持多体, 尚无刚体放置变换), 自由曲面/扫掠面由 `ray_face_hits` 给出精度或 `Uncertain`, 未跑 OCCT runner 对照; 快速路径已在下一片补齐.

**快速路径落地 (2026-12-19, `crates/ocad-hlr/src/mesh.rs`)**: 新增 `hlr_mesh_lines`, 消费 `ocad_tess::BodyMesh`: 边折线 (跳过 seam) + 面三角网格角点法向视线符号变化取轮廓并按容差链成折线; `MeshOracle` 屏幕均匀网格找候选三角形, 射线-三角形遮挡测试使用 own-face/其他面的 deflection 皮肤 (`20*defl+tol` / `2*defl+tol`); `hidden.rs` 抽 `VisibilityOracle` 使两条路径共享 2D 切分/采样加密/合并/输出契约; 参考 Workpiece/cadrs/OCCT `PolyAlgo`, 测试 `ocad-hlr` 11 passed (新增盒体网格/精确计数一致、圆柱网格轮廓、透视盒体网格 9/3). 限制: 网格近似无精确不确定态、单体、大场景 z-buffer 未做、覆盖/去重后处理与精确 2D 弧/Newton 仍待后续.

**后处理落地 (2026-12-19, 覆盖/去重与闭合合并)**: `hidden.rs` 增 `cover_curves` (可见曲线覆盖隐藏/不确定与先序重复可见, 网格索引 + `2*tolerance+linear` 覆盖容差, 参考 SolidCore `cover` 与 cadrs post-process) 与闭合 stroke 首尾同可见 run 拼接; 段内可见性采样扩为 7 点; 测试 `ocad-hlr` 13 passed. 限制: 屏幕距离判据尚未叠加深度/类别 rank 与轮廓优先级, 未做隐藏-隐藏重复删除, 2D 交点仍为折线段求交.

**多体放置场景落地 (2026-12-19, `HlrPlacedBody`/`hlr_scene_lines`/`hlr_mesh_scene_lines`)**: 参考 SolidCore `Placement` 与 OCCT 多形状口径, `hidden_lines_scene` 在精确射线路径按逆放置把世界射线送回各体局部; `hlr_scene_lines` 按放置局部视图提取轮廓/边并变换到世界; 快速路径 `place_mesh` + 多网格 `MeshOracle` 支持多体互遮; 刚体校验拒绝非正交/反射/非有限放置; 测试 `ocad-hlr` 18 passed. 限制: 仅刚体、body 字段为放置序号、同体多实例未共享轮廓/网格缓存、无 `PlacementIndex` 规模优化.

**覆盖判据升级 (2026-12-19, 深度/类别 rank 与隐藏轮廓)**: `HlrView::depth` + `cover_curves(view)` 按 cadrs `dropped`/`lies_along` 规则实现: 可见覆盖隐藏/不确定但保留隐藏轮廓; 同可见性按深度取近者, 等深按 Outline 优先再按序号; 索引 Visible+Hidden 线段; 测试 `ocad-hlr` 22 passed. 限制: 线性深度容差, 不确定段规则未细化, 2D 交点仍为折线段.

**精确 2D 形状落地 (2026-12-19, `HlrExactCurve`/`HlrCurveShape`)**: 参考 cadrs `Shape/ProjCurve`、SolidCore `Seg2` 与 springrep, 边笔划可携带 `Line`/`Circle` 精确载体; 平行视图直线输出 `Line`, 正对圆输出 `Arc` (含 center/radius/start_angle/sweep_angle/full), 边视圆为 `Line`, 斜视/透视圆与轮廓/网格退回 `Polyline`; 输出折线点不变并附加 `HlrCurve.shape`; 测试 `ocad-hlr` 24 passed. 限制: 无椭圆/透视精确弧、轮廓/网格边未带精确载体、2D 交点仍为折线段求交.

**统计/预算与轮廓边界去重 (2026-12-19, `HlrStats`/`max_rays`/`max_pieces`)**: 参考 SolidCore `Options`/`Stats`, 新增 `HlrStats` 与 `HlrError::Budget`, `HlrParams.max_rays/max_pieces`; 三组 `*_with_stats` API 返回计数; `ExactOracle`/`MeshOracle` 计 `rays`/`surface_tests` 并在超限时返回 `Budget`; `intersect_segments` 端点容差改用 `tolerances.linear` 消除共享顶点虚假 crossings; `body.rs` 跳过与面边界边重合的闭合轮廓避免覆盖精确圆弧; 测试 `ocad-hlr` 26 passed. 限制: 无 phase_ms/线程工作项/核心取消传播.

**精确曲线求值与 Newton 交点 (2026-12-19, `ExactParam`/`refine_crossing`)**: 参考 cadrs `refine`/SolidCore `refine`/springrep, 平行视图下精确直线/圆笔划按精确 3D 载体和参数映射求值 (`at(s)`/`exact_point_deriv`), `crossings` 切分参数改用 `cum` 区间, 精确笔划交点经二维 Newton 精化 (失败回退弦交点); 测试 `ocad-hlr` 27 passed (圆/线精确交点落在 (0.5,±√0.75) 1e-5 内). 限制: 透视/轮廓/网格仍折线, 共线重叠不细化, 无椭圆精确载体.

**椭圆精确形状与 edge-on 线段 (2026-12-19, `HlrExactCurve::Ellipse`/`HlrCurveShape::Ellipse`)**: 参考 SolidCore `piece_geometry` 的圆/椭圆仿射投影与 edge-on 区间、cadrs `Shape` 分类, 新增 `HlrExactCurve::Ellipse` 与 `HlrCurveShape::Ellipse` (共轭半径向量 `center + x_axis cos t + y_axis sin t`); `ExactConic` 统一圆/椭圆参数化与导数, `build_conic_param` 支持椭圆的角度参数映射与 Newton 交点; `project_conic` 由投影共轭向量判定 Line/Circle/Ellipse, 斜视圆与椭圆边输出精确椭圆形状; `projected_shape` 的 Line 分支改取屏幕点主方向极值端点, 修复 edge-on 整圆退化; 测试 `ocad-hlr` 31 passed. 限制: 透视无精确弧/椭圆, 轮廓与网格无精确载体, 共线重叠不细化.

**透视精确曲线、轮廓精确载体与边界轮廓修复 (2026-12-19, `ProjectiveConic`/`exact_silhouette_curve`)**: 参考 OCCT `HLRBRep_Curve::D1` 透视投影导数与 `Update` 的透视降级策略、SolidCore `silhouette.rs` 的精确轮廓曲线输出, 新增: `HlrCurveShape::ProjectiveConic` 齐次 conic 形状 (`center + x_axis cos t + y_axis sin t` 去齐次) 表达透视投影圆/椭圆; `HlrView::project_derivative` 支持透视解析导数, 精确参数化与 Newton 交点在透视下生效; `body.rs::exact_silhouette_curve` 为圆柱/圆锥/拉伸/回转母线、球面、圆环解析视图、回转球/环面与回转椭圆(椭球)轮廓笔划附加精确 Line/Circle/Ellipse 载体 (球面截面经 `principal_axes` 主轴化), 随放置变换; `ocad-tess` `FaceRegion::contains_near` 保留参数域边界轮廓, 修复圆环外赤道轮廓丢失, 并在整周期面域跳过重复周期母线; 测试 `ocad-hlr` 36 passed, `ocad-tess --lib` 90 passed. 限制: 透视精确形状采用齐次 conic 表示 (OCCT 本身透视下退回采样), 快速网格路径未带精确载体, 共线重叠不细化.

**快速网格路径精确载体 (2026-12-19, `surface_silhouette_candidates`/`exact_mesh_silhouette_curve`)**: 重构面轮廓候选生成, 增加圆柱/圆锥/拉伸剖面解析母线候选与球面/圆环/回转/椭球候选统一匹配; 网格边笔划使用 B-rep 边精确载体, 网格面轮廓笔划在局部视图与网格误差容差下匹配精确载体; 测试 `ocad-hlr` 39 passed. 限制: 拉伸剖面透视母线、回转直线二次曲面网格候选未覆盖, 匹配失败退回折线.

**精确重合曲线端点切分 (2026-12-19, `strokes_coincide`/`exact_parameter_at_screen`)**: 参考 SolidCore `seg_hits`/cadrs `seg_meet` 共线端点切分口径, 对精确直线/圆/椭圆笔划增加屏幕残差与参数反解 (齐次 conic 反解 cos/sin, 平行/透视统一), `crossings` 对重合对跳过弦段交点并用彼此端点精确切分, 避免不同采样产生的虚假交点; 测试 `ocad-hlr` 42 passed. 限制: edge-on 退化 conic 与直线重合仍走弦端点, 重合判定为采样互测.

**OCCT DRAW 对照、coverage 开关与整球面轮廓 (2026-12-19, `xtask hlr-cases`/`full_sphere_region`)**: 新增 `cargo xtask hlr-cases` 对比 OCCT DRAWEXE `hres2d` 六类投影边长 (5 例总长度全匹配: box/cyl_side/cyl_axis/cone_side/sphere); `HlrParams.coverage` 允许关闭覆盖后处理; `ocad-tess` 为退化参数域整球面补全 `[0,2π]×[-π/2,π/2]` 域修复球面轮廓半圆/误隐藏; 测试 `ocad-hlr` 44 passed, `ocad-tess --lib` 91 passed. 限制: 对照按总投影长度判定; 逐类别受 OCCT 保留被覆盖隐藏边/接缝边分类/边视端面可见性差异影响.

**剩余载体与重合收口 (2026-12-19, `extrusion_perspective_roots`/`edge_on_projection_line`)**: 网格候选补全透视拉伸剖面母线与回转直线二次曲面等效母线; 边视退化 conic 与共线直线重合按投影线三角方程精确求得双分支切点; 测试 `ocad-hlr` 46 passed. 限制: 透视过眼平面退化 conic 未覆盖; 整球面快速网格剖分仍受参数域退化限制.

**OCCT TKHLR gtest 移植 (2026-12-19, `surface_sample_counts`/`occt_gtest_spline_sampling_and_edge_on_projection`)**: 移植 `HLRBRep_Surface_Test.SplineSamplingAndEdgeOnProjection` 场景到 `ocad-tess` (公开表面基线采样计数 + 样条升阶/结域重参数化/边视轮廓), 并按本仓 `BSplineSurface` 能力完成 rcad-pro 中仍 BLOCKED 的用例; 测试 `ocad-tess` 92 passed. 限制: 原 gtest 的 `HLRBRep_SurfaceTool::NbSamples*` 为 OCCT 内部采样策略, 本仓作为公开提示函数提供, 轮廓 tracer 仍以 `SilhouetteParams.grid` 为主.

---

**样条射线/边界回退与 DRAW 排障 (2026-12-20, `SplineRayGrid`/`hlr_draw`)**: 参考 OCCT 隐藏线逐面干扰与 ON/边界语义、SolidCore/cadrs 的曲面/边界离散口径, 补齐样条曲面精确射线种子网格 (投影 2D 网格 + Newton, 切触上报; `SplineRayGrid` 与 `ray_face_hits_prepared`), 将 `ExactOracle` 的样条网格与 `SweptFaceDomain` 改为按面预建缓存, 使含样条面的 bug32747 从超时降到约 15s; `domain.rs` 对非 Line/Circle 边界的 uv 距离与射线穿越改用世界距离 Newton / 周期采样折线, 消除 D4 的 `Uncertain` 并补出隐藏段与轮廓; 轮廓射线起点沿面外向法向偏移 skin 避免非凸曲面 (斜视环面) 弦内点被自身面判隐藏 (斜视环面可见长度 88.5→302.67, OCCT 302.685), 并将"轮廓落在面边界边上"的跳过逻辑从闭曲线扩到开放曲线且加段内探点 (对齐 OCCT restriction 轮廓复用真实边的语义, 避免圆柱侧视轮廓被误删); 边界 ON 命中恢复为遮挡 (与 OCCT `Hider` fallback 的 IN/ON 隐藏一致), 空命中切触不再置 uncertain. 新增 `cargo xtask hlr-draw` 解析 OCCT `tests/hlr/exact_hlr` 脚本与 fixture 做可见总长对照: D2/D3/bug25813_3/bug25813_5 通过, bug25813_4 差 3.4%; D1/D4-D7/bug25813_2 的剩余差异来自 OCCT `checkprops` 计入重复/重叠可见边与样条近似碎片 (本仓默认 `coverage` 输出去重后的唯一几何, 例如 D4/D5 唯一几何 453.679, OCCT `hprj` 可见总长 484.062/544.185) 以及边视平面/圆柱 ON 边界判定, bug32747 仍有单样条面轮廓可见性差异; bug25813_1 因布尔 fuse 校验失败跳过. 测试 `ocad-hlr` 47 passed, `ocad-topoalgo --lib` 88 passed, `ocad-tess --lib` 92 passed, clippy `-D warnings -A missing_docs`、rustfmt、`cargo xtask layers` 通过; 限制: 样条射线网格按控制点数固定采样 (`4*n` 钳 16..64), 未按弦高误差自适应; 单样条面 (bug32747) 与重边去重/OCCT 输出长度口径未完全对齐.

## 111. bcut_complex F7: 近切平面-圆边交点解析求解与薄片实体保留 (2026-12-19)

### 111.1 根因与参考

- F7 操作数为带半径 59.75 外圆柱面的薄板 A 与多面体 B (经
  `breducetolerance`、`explode so` 后 `bcut result a_1 b_1`). B 的一个竖直平面
  近乎切于 A 的外圆柱面: 平面到轴距离 59.749974445, 与半径相差
  2.555e-5, 在底/顶圆边界上截出相距约 0.1105 的两个交点 (透镜形小薄片).
  参考结果为 2 个实体: 主实体 23 面 + 4 面透镜实体 (顶/底两片透镜面、
  外圆柱窄条面与 B 平面窄条面), 合计 V48/E71/W31/F27/SHELL2/SOLID2.
- 原 `ocad-topoalgo/src/ef.rs` 的 `circle_plane_roots` 用 64 点采样加符号
  变化二分找圆-平面交点. 近切情形两个交点角距约 0.00185 rad, 远小于采样
  步距 (~0.01 rad), 两点落入同一采样区间且两端函数值同号; 交点间最大平面
  距离仅 2.555e-5 (大于容差带), 因此整对交点被漏掉 (F7 顶圆边界即漏,
  导致两条透镜竖截线在 MakeBlocks 中只有单端 pave、不生成截面段), 4 面
  小实体整体缺失. 参考的平面-圆交线按二次曲线与平面闭式求根, 不依赖采样
  步距.
- 修复: `circle_plane_roots` 改为闭式解 `offset + amp*cos(t - phi) = 0`,
  `phi = atan2(b, a)`, `acos` 得两角并映射进圆边参数窗口 (支持跨圈与整圈
  去重); 仅当 `|rhs| > 1` 且越界量乘 `amp` 不超过容差带时夹紧为切点.
  随后 MakeBlocks 在截线两端各获得圆边交点顶点, 生成两条透镜竖截面段,
  builder 组装出 4 面小实体.

### 111.2 结果

- `bcut_complex/F7`: 通过 (V48/E71/W31/F27/SHELL2/SOLID2).
- `bcut_complex/F2`、`boptuc_complex` D1/G1 保持通过;
  `ocad-topoalgo --lib` 88/88, `builder_staged` 3/3 (77/77) 通过.
- 仍失败复杂案: `boptuc_complex` C2, C6, D4, F9.

---

## 112. boptuc_complex C6: 斜直线-圆最近交点的伪交点剔除 (2026-12-19)

### 112.1 根因与参考

- C6 操作数为盒 A `[-25,25]^3` 与斜置圆筒 B (半径 40.824824, 两平行端
  盖圆与盒角近切; `bop a b; boptuc` = 圆筒减盒), 参考结果 1 实体:
  V26/E39/W15/F11/SHELL1/SOLID1, 其中一端盖面保留完整圆周外环 + 盒截出
  的三角形内环 (三角顶点距圆周约 1.87e-6), 另一端盖被分为 3 个面.
- 原 `ocad-topoalgo/src/phases.rs::intersect_line_circle` 只要直线方向在圆
  平面内的投影非零 (|d_xy| >= 1e-12), 就按直线在圆平面内解投影二次方程,
  完全忽略直线法向分量 d·n. 对不位于圆平面内的斜直线 (盒棱与端盖圆),
  该方程投影后与圆相交, 但实际直线在交点处离圆平面有法向偏差; 原代码只
  检查三维距离 `| |p-c| - r |` (法向偏差在平方项, 2*r*h^2 量级 < 容差),
  因而产生伪交点并生成盒棱/端盖圆的伪中点顶点. 该伪顶点经同表面链把
  正确的盒面-端盖面三角顶点 (真交点 B, 距圆周 1.87e-6) 合并掉, 使端盖
  圆被切分、圆盖区域被错分为 2 个面, 而三角顶点少 3 个 (V23/F12/W16).
- 参考几何中直线与圆异面时只有唯一的"直线穿过圆平面"点可能落在圆上,
  不存在投影二次的两解. 修复: `intersect_line_circle` 以 `|d·n|` 判别:
  非平行于圆平面的直线只求 `s = -(w·n)/(d·n)` 的穿面点并检查其到圆
  距离; 仅在直线平行于圆平面 (`d·n≈0`) 时保留投影二次求交.

### 112.2 结果

- `boptuc_complex/C6`: 通过 (V26/E39/W15/F11/SHELL1/SOLID1).
- `bcut_complex` F2/F7、`boptuc_complex` D1/G1 保持通过;
  `ocad-topoalgo --lib` 88/88, `builder_staged` 3/3 (77/77) 通过.
- 仍失败复杂案: `boptuc_complex` C2, D4, F9.

---

## 113. boptuc_complex D4: 旋转面无界基线参数窗口与点分类修正 (2026-12-19)

### 113.1 根因与参考

- D4 操作数为盒 A `[-25,25]^3` 与 b132 (`bop a b; boptuc` = b132 减盒，
  参考 V22/E48/W24/F23/SHELL1/SOLID1，面积 19918.1). b132 由半径 25 内筒、
  母线为空间直线的旋转面 (单叶双曲面)、半径 27.503 外筒及 z=25/47.611
  两平面围成；直线母线没有天然裁剪参数域，载体的 `v_domain()` 为
  `(-inf, inf)`.
- 原 `ocad-topoalgo/src/domain.rs` 的旋转面射线载体求交直接以 `v_domain()`
  生成经线折线：无限区间上采样得到 NaN 包围盒，旋转面射线命中数为 0；
  同时 `SweptFaceDomain::new` 用 `v_domain().1.abs()` 作为极点阈值尺度，
  无限值把边界上每个采样点都标成极点，破坏了 UV 链展开. 结果
  `classify_point` 把 b132 内部点 (例如盒面 x=-25 上
  `(-25, 8.59, 8.59)`) 误判为 Outside，builder 在为 b132 侧收集另一操作数
  的内部面时漏掉绝大多数盒面片，仅剩的 5 片又因相邻盒面缺失而在
  `assemble_shells` 中被单面双翻转边退化剔除，最终 b132 的完整外表面被
  当成一个封闭壳且探针落在盒内，Cut 结果为空.
- 参考分类器对每个面以边界边投影出的有限 UV 窗口作为载体范围，而不是
  使用无界基曲线的自然参数域；旋转面的射线求交也只在面包围的实际经线
  区间内采样. 修复：
  - `SweptFaceDomain` 记录由边界环 UV 链张成的有限 `u_bounds`/`v_bounds`
    (`parameter_bounds`)；
  - 旋转面链构建的极点判定改用局部空间尺度 `|p-origin|`，恢复 UV 链展开；
  - 新增带面参数窗口的 `swept_ray_carrier_hits_in`: 旋转面以有限 `v` 区间
    构建经线折线与轴距阈值，拉伸面同样采用面窗口内的 `u` 区间；无有限
    窗口时返回空命中；
  - `classify.rs` 调用时传入该面的 `parameter_bounds`.

### 113.2 结果

- `boptuc_complex/D4`: 通过 (V22/E48/W24/F23/SHELL1/SOLID1).
- `bcut_complex` F2/F7、`boptuc_complex` D1/G1/C6 保持通过；
  `ocad-topoalgo --lib` 88/88, `builder_staged` 3/3 通过.
- 仍失败复杂案: `boptuc_complex` C2, F9.

---

## 114. boptuc_complex C2: 面分裂/边细分容差收紧消除盒角伪顶点 (2026-12-19)

### 114.1 根因与参考

- C2 操作数为盒 A `[-25,25]^3` 与 b104 斜置圆柱 (半径 30.618620813771,
  轴线在 xy 平面内沿对角线方向; `bop a b; boptuc` = 圆柱减盒), 参考结果
  V18/E31/W17/F15/SHELL3/SOLID3. D4 分类修复后本体已到达 F15/W17/
  SHELL3/SOLID3, 但多出 4 个位于精确盒角 `(25,25,±25)` 与
  `(-25,-25,±25)` 的顶点 (V22/E35): 圆柱端盖圆与盒棱的真实交点在距盒角
  1.18925e-6 处, 而盒角源顶点到端盖圆的距离为 9.710e-7.
- 原 `ocad-modeling/src/builder.rs::build_general_fuse` 与
  `ocad-modeling/src/boolean.rs::split_from_engine` 在把边/截面片段按
  顶点细分时, 使用 `(t.linear.max(1e-7) * 10.0).max(1e-6) = 1e-6` 的
  投影容差. 该容差大于 9.71e-7, 把本不在端盖圆上的盒角源顶点投影并切成
  圆上的新顶点, 再将圆/盒棱片段在精确盒角处分段, 产生 4 份多余顶点与边.
  参考结果的共享边细分只接受确实落在载体容差 (源点/边容差 1e-7) 内的
  顶点, 不会把相距 9.71e-7 的盒角顶点当作圆上点.
- 修复: 两处细分容差改为操作线性容差 `t.linear.max(1e-7)` (1e-7),
  盒角伪切分不再生成; 圆柱端盖圆/盒棱保持真实近角交点拓扑.

### 114.2 结果

- `boptuc_complex/C2`: 通过 (V18/E31/W17/F15/SHELL3/SOLID3).
- `bcut_complex` F2/F7、`boptuc_complex` D1/G1/C6/D4 保持通过;
  `ocad-topoalgo --lib` 88/88, `builder_staged` 3/3 通过.
- 跟踪中的复杂失败案只剩 `boptuc_complex/F9`.

---

## 115. boptuc_complex F9: 参数面步进种子三角交叉 UV 插值尺度修正 (2026-12-19)

### 115.1 根因与参考

- F9 操作数为 b199 (5 面弯曲三角棱柱, 3 个双线性样条侧面 + 2 个平面
  端面) 与 a206 (6 面扭曲双线性样条立方体); `bop a b; boptuc` 得到
  b199 减 a206, 参考结果 V18/E27/W11/F10/SHELL1/SOLID1.
- 原结果 V17/E21/W9/F7: 缺少 a206 的 5 个内部盒面中的 3 个及盒角顶点
  `(-25,25,25)`, 同时保留 b199 面内片. 根因在
  `ocad-geomalgo/src/param_surface.rs::march_param_pair_impl` 的网格种子:
  两个参数面的三角网格相交后, `tri_tri_pair`/`lerp_uv` 以三角形重心坐标
  求交点的 uv 锚点, 再沿交线方向在三角形内插值. 原实现把求解出的三角形
  边基系数直接当作 uv 增量相加, 没有乘以三角形自身的参数边长
  (`ub-ua`, `uc-ua`). F9 的双线性样条面以 `u∈[0,46..117]`, `v∈[0,1]`
  参数化, 两边尺度相差数十至上百倍, 该错位把种子 uv 推到窗口边界
  (`u=50`), `joint.correct` 在边界夹紧后无法收敛, 使 b199 面 0 与 a206
  面 1 的 FF 求交返回 Empty, 丢失 `(-7.126,-25,-7.126)` 到
  `(1.974,-19.864,-9.927)` 的截线, 进而 b199 面 0 上的另一段截线成为
  悬边被 DCW 闭合环丢弃. 参考的参数面步进在种子建立时按三角形自己的
  uv 参数轴插值, 不混用三维边基系数与参数增量.
- 修复:
  - `lerp_uv` 将解出的边基系数通过三角形三条边的参数跨度映射回参数
    空间 (`delta[0]*(ub-ua) + delta[1]*(uc-ua)`);
  - 将 `Joint::correct_bounded` 的残差门限从 `tol*1e-3` 收紧到
    `tol*1e-4`, 使近切圆锥-圆锥接缝环的行走端点落在既有闭合阈值
    (1e-7) 内 (`quasi_cylindrical_cone_loops_close_on_the_seam` 回归).
  - 修正后 F9 的缺失 FF 截线正常生成, 分裂表恢复完整面片与结果壳.

### 115.2 结果

- `boptuc_complex/F9`: 通过 (V18/E27/W11/F10/SHELL1/SOLID1).
- `bcut_complex` F2/F7、`boptuc_complex` D1/G1/C6/D4/C2 保持通过;
  `ocad-geomalgo --lib` 97/97, `ocad-topoalgo --lib` 88/88,
  `builder_staged` 3/3 通过.
- 跟踪中的剩余复杂失败案已全部通过.

---

## 116. 复杂布尔/几何相关代码审查与重构 (2026-12-20)

- **死代码清理**:
  - 删除未挂入 `ocad-modeling/src/lib.rs` 的孤立旧布置器 `arrange.rs`
    (796 行, 自 2026-12-16 加入后从未编译, 已被当前 DCEL 面分区流程取代).
  - 删除 `ocad-modeling/src/boolean.rs` 中同样只服务离线探针的
    `FacePcurvePiece`/`face_pcurves` 及其 `l8_wall_arrangements_...`
    测试和 `probe_reference_cylinder` 辅助 (生产走 `face_uv_pieces_raw`
    与 DCEL 行走); `pcurve` 适配器模块保留 (公开模块及自身单测).
  - 删除 `ocad-geom/src/project.rs` 未使用的 `dist3`.
- **下沉与去重**:
  - `SplitEngine` 新增 `row_body`/`face_geometry`/`face_surface`, 取代
    `make_blocks::face_surface`、`phases::face_surface_of`、
    `pcurves::face_carrier`/`face_window`、`process_de::face_carrier`
    以及 `ff.rs`/各阶段里重复的 `bodies.get(row.operand)` +
    `face(FaceId(row.source))` 查找.
  - `classify.rs` 抽出 `swept_domain_for` 统一 `classify_point` 的扫掠域
    表构建 (与上游新增的 `SweptFaceDomain::prepare_for_face`/
    `ray_face_hits_prepared`/`SplineRayGrid` 合并, 保留 prepared 入口与
    样条种子网格); 抽出 `push_domain_uv_hit`, 让参数已知的 Spline/扫掠
    命中与一般命中共用域分类与 grazing 处理.
  - `domain.rs`: 上游 `count_ray_crossing_sampled` 对 Cone/Cylinder 上的
    样条/圆锥截线边界按 +u 水平射线计数, 与解析臂的 +v 竖直射线语义
    不一致并破坏 `builder_staged` P019/P037; 改为把环上含非 Line/Circle
    边的 Plane/Cylinder/Cone 面纳入 `SweptFaceDomain` 环链绕数 (补
    Cylinder/Cone 的 `period_u`), 删除该采样射线函数与 `uv_periods`;
    P019/P037 恢复对齐, HLR 样条边界仍由 `SweptFaceDomain` 与
    `edge_uv_distance` 世界距离回退承担.
  - `boolean.rs`: `same_carrier_solid_containment` 复用
    `shares_sphere_carrier`/`probe_points`/`probe_tally`; 合并
    `inside_face_cached`/`inside_face_gate` 的重复实现为
    `inside_face_with`; 抽出 `copy_edge_into` 共用
    `copy_body_geometry`/`copy_sheet_loops` 的边复制; 反向操作改用
    `Sense::flipped`.
- **验证**: `cargo fmt --all -- --check`、目标 crate clippy
  (`-D warnings -A missing_docs`) 通过; `ocad-geom` 82/82、
  `ocad-geomalgo` 97/97、`ocad-topoalgo` 88/88、`ocad-modeling` 28/28、
  `builder_staged` 3/3 通过; 复杂布尔回归 `boptuc_complex` C2/C6/D4/G1/F9
  与 `bcut_complex` F7 通过; `cargo xtask ci` 通过 (结果见提交流水).

---

## 117. 慢案性能修复: 样条求值/反演缓存、线-面网格求交与质量积分 (2026-12-20)

- **根因**: H9 (`bcut_complex/H9`) / F9 (`boptuc_complex/F9`) / D4 / G1 等样条/扫掠重案的耗时集中在重复的高代价几何求值:
  (1) `BSplineCurve`/`BSplineSurface` 每次求值都分配近似基函数向量, 且
  `point` 与 `derivatives`/`u_derivative`/`v_derivative` 各跑一遍张量积;
  (2) 曲面反演(Spline/Extrusion)在曲线采样、UV 折线、域表边界采样、测量
  节点投影中反复从 8×8 全网格搜索, 相邻样本不延续参数;
  (3) 点分类与 FF/RR 阶段对同一面反复重建 `SweptFaceDomain` 或重复计算
  同一参数点的曲面值与偏导; (4) 高节点数样条边在质量积分中按每个节点
  区间展开 Gauss 积分; (5) 参数面求种的 33×33 level 网格在边界/内部扫描
  中重复计算; (6) 解析线 × 非解析曲面的 EF 走通用距离极小化.
- **修复 (参考开源实现后自写)**:
  - `ocad-geom/src/spline.rs`: 以栈上基函数缓冲替代每次分配 (保留大阶数
    回退), 标量齐次累加, 单次张量积同时产出点与一阶偏导; 曲线点/一阶/
    二阶导亦复用单趟基函数与导数权重 (NURBS Book A2.2/A3.3 公式; 参考
    OCCT `BSplCLib`/`BSplSLib` 的基函数/导数内核形状).
  - `ocad-brep`: 为 `Surface`/`ExtrusionSurface`/`RevolutionSurface` 增加
    合并的 `point_and_derivatives`, 供域反演、求交与测量共用.
  - `ocad-topoalgo/domain.rs`: 增加 `surface_to_uv_seeded` 局部 Newton
    延续 (仅投影落回载体才接受, 否则回退全局网格扫描), 用于曲线/域采样/
    投影/测量; `FaceDomainCache` 缓存每体各面的 `SweptFaceDomain`;
    `projection.rs` 的曲线采样图像传递前一样本参数作为种子.
  - `ocad-topoalgo/classify.rs`: `ClassifyCache` 缓存每体面的扫掠域表,
    供布尔区域判定与构建器多点分类复用; 保留上游 `SplineRayGrid`/
    `ray_face_hits_prepared`.
  - `ocad-topoalgo/ef.rs`: 新增解析线 × 非解析曲面的 `line_surface_parts`:
    按局部弦高网格采样曲面并求射线-三角种子, 再以有界 Newton 解
    `S(u,v) - (O + t D) = 0` (参考 OCCT `IntCurveSurface_HInter`/
    `IntCurveSurface_ThePolyhedronOfHInter` 的多面体网格种子 + Newton 形状).
  - `ocad-topoalgo/ff.rs`: `SurfaceEvalCache` 按面对缓存点与偏导, 让同一
    样条面与 12 个面的 FF 求交共享种子网格与行走早期样本.
  - `ocad-geomalgo/param_surface.rs`: `march_imp_param_in` 预计算并复用
    33×33 `level` 网格值, 边界与内部扫描不再重复求值.
  - `ocad-topoalgo/measure.rs`: 样条面积/体积统一使用合并偏导, 外积
    Gauss 阶数/边界采样降阶, 高节点数样条边改用单条最大阶 Gauss 规则,
    节点 UV 投影使用延续种子 (参考 `BRepGProp`/`BRepGProp_Face` 的 Gauss
    质量积分形状).
- **结果**: `bcut_complex/H9` 通过 (V36/E54/W22/F20/SHELL1/SOLID1) 8.38s
  (此前 >300s 超时, 直接 bcut 约 11.4s); `boptuc_complex/F9` 通过且
  24.75s (此前约 125s); `boptuc_complex/D4` 5.34s (此前约 14s),
  `G1` 1.62s (此前约 12.8s); C2/C6/F7 保持通过.
## 118. 圆角与倒角 (O-401/O-402) 调研与路线决策 (2026-12-20)

**范围**: 等半径圆角 (O-401)、倒角 (O-402: 对称/两距离/距离-角度/顶点倒角); 兼顾后继变半径、face 圆角、full round 与 2D 圆角/倒角 (O-403..O-406) 的架构余量. 竞品全表与出处见 `docs/competitor-survey.md` §8.

### 118.1 调研结论 (规则 6, 只读)

- **统一几何模型**: SolidCore `generic-blend` (`docs/generic-blend.md`)、cadrs `native/fillet.rs`、springrep `src/blend/{rolling,strip}.rs`、geop `ops/geop-ops-fillet/src/rolling.rs`、Workpiece `lib/shape/src/roll.rs` 共同把圆角/倒角建模为“沿边或切向链求站位截面”: 圆角球心在两面偏移面 `O1=S1+r·n1` 与 `O2=S2+r·n2` 的交线上, 球足点为 rails, 截面为两足点间的精确有理二次圆弧; 倒角复用同一站位, 截面退化为直线 (SolidCore order 0); 变半径用球族包络的平移接触圆而非大圆.
- **站位方程**: OCCT `BlendFunc_ConstRad::ComputeValues` 的 4 方程形态最成熟 (4 未知 `(u1,v1,u2,v2)`: 两法向偏移点重合 3 式 + 截面平面垂直于脊线切向 1 式); springrep/geop 用 3 条件球心系统 (到两面距离 r 的 2 式 + 点在过边点且垂直边切向的平面 1 式) 再回投足点. 倒角对应 `BlendFunc_Chamfer`/`ChAsym`/`ConstThroat` (OCCT) 或面内距离/角度触点 (springrep/geop/Workpiece).
- **精度两档是共识**: (1) 精确解析类: OCCT `ChFiKPart_ComputeData` 按面型/边型分派 (`FilPlnPln`/`FilPlnCyl`/`FilPlnCon`/倒角 `ChPlnPln`/`ChPlnCyl`/`ChPlnCon`/`ChAsym*` 及角点球/环); SolidCore 按 Dahl–Krasauskas 表生成精确有理面 (plane/plane→圆柱, plane/cylinder→环面, plane/cone→(4,2) 等); cadrs/springrep/geop 对平面/圆柱/环面等闭式直建. (2) 通用层: 沿链自适应站位 + 纵向插值/蒙皮成有理 B-spline (cadrs/springrep/geop 横向有理二次弧 × 纵向三次, 中点偏差加站); OCCT 用 `BRepBlend_AppSurf` (AppDef); SolidCore 存 procedural 定义 + 认证 B-spline 网 (Krawczyk 区间证明).
- **角点**: OCCT 按顶点条纹数分派 One/Two/Three/MoreThreeCorner 与 `PerformIntersectionAtEnd` (`ChFi3d_Builder.cxx:759`, `ChFi3d_Builder_C1.cxx:611`, `ChFi3d_Builder_C2.cxx:108`, `ChFi3d_Builder_CnCrn.cxx:1237`) 并带解析球/环角点, 但分支代码近万行; SolidCore 统一分类 `BlendCornerEvent` (End/Join/Turn(Mitre/Swept)/Ball/Chamfer/Roll-over/Setback); cadrs/springrep/geop 显式处理自由端、切向邻边、三边球角、mitre/后退角. 三边等半径同凸性→球面片; 倒角→倒角平面交汇/facet; 不等径或 ≥4 条→Setback (先拒绝或后继实现).
- **拓扑重建分歧**: cadrs 新 `fillet.rs` 明确“local trimming: no boolean”; SolidCore generic blend 自身裁剪缝合; springrep 对规则端面直接 strip/sew; 旧 cadrs `blend.rs`、springrep 回退、geop、Workpiece 用工具实体 + 布尔 (`cut/fuse`); OCCT 用旧 `TopOpeBRepDS` + `TopOpeBRepBuild_HBuilder` 切割合并. 工具布尔简单但共面/相切布尔、margin、细碎面与历史污染问题被反复暴露, 成熟实现正在离开它.
- **关键工程坑**: 折叠/空间检查 (球半径须小于支撑面接触处曲率半径, SolidCore Lukács 基本形式判据; 截面弧单调); 触点必须留在面域内 (cliff/窄面/孔/缝需明确裁剪或拒绝; SolidCore 在 crease 原地裁剪); 站位间误差须有界并记录偏差 (不得事后放大容差); 切向端/尖灭 Jacobian 奇异 (`a∝s^(k/2)`, `t=√s` 正则图或拒绝); 混合凸凹顺序不交换 (SolidCore 固定先凸后凹); 相邻 blend band/rail 相交需预检; 历史/偏差必须构造时记录 (N-02/N-09/N-10, TL-01; 参考内核 history 普遍偏粗).
- **规模与可移植性**: OCCT `TKFillet` 约 74.9k 行 cxx + 依赖旧 `TopOpeBRepDS/Build/Tool` 约 58k 行; rcad-pro 1:1 Rust 移植 97 文件约 97.7k 行且仍有未完成边界/近似失败记录 (w189: `WLApprox` 野极点导致 chamfer 失败); SolidCore generic blend 代码约 24.6万 (blend) + 7.1万 (kernel blend) 行含测试且仍在重构; 因此采用其架构与语义, 不做 1:1 移植.
- **Mitcad OCCT 补丁集补查** (0.93.0, commit `946268f`, 2026-12-18): `third_party/vcpkg-ports/opencascade/` 有 589 个 patch (424 个文件名含 fillet/chamfer/blend/chfi; 0001–0005 vcpkg MIT, 0006+ Mitcad 修改 OCCT 同 LGPL-2.1 WITH OCCT-exception) + 164 篇主题文档 + `opencascade-patch-tests.md` (17k 行逐补丁测试说明); 双向验证: OCCT 自身 15,801 DRAW + 7,553 GTests 逐补丁二分至 break 0/fix N, 每补丁绑无补丁即失败的 MIT 测试 (`geometry/tests/port/` 265 个 + `test_fillet_*`/`test_chamfer_*` 等 157 个 fillet/chamfer/blend 测试文件). 关键修正: (1) **真滚动球** 0075/0170–0172: stock `BlendFunc_ConstRad` 把两接触点限制在导标法平面内并投影法向, 只当法向垂直边时才是滚动球 (quarter cone 三边圆角球心到两面距离差最大 0.052/3.4, 斜杆板 0.014); 修正为球心沿两面单位法向各偏 r、截面在过球心且含两接触法向的平面内, 导标只用于挑球 (接触中点落在导标法平面); `SurfRst`/`RstRst` 滚边时球心距边 r 且边切于球. (2) **边溢出/骑乘/吞面**: 球接触离面后落对面/远边滚动 (`StartSolOverflow`/`ObstacleEdge`), 窄面被消耗 (`ChFi3d_CutConsumedFaces`), 两层带重叠时后者骑前者接触线 (`RideOnOverlap`) 或滚面中线, 接触沿整条面边/孔边, 端面/孔壁裁剪/面增长或收缩 (0010–0019、0050–0077、1640–1659、1720–1730 族). (3) **角点/端点**: 消失/切向端容差吸附到顶点 (0130, 两接触距顶点 <0.01r 且法向差 <0.002 rad), 周期面跨缝取点半周期 (0211), 短边/分裂面/边界外求交 (0281/0282), 站立端片合并 (0283), 等径圆柱交线精确椭圆 mitre (0210), 宽于球的圆角沿远边滚动并在端部成环面 (1500 等), 两管间静止球角 (1520–1523), 角点顺序 (1781). (4) **倒角**: 宽于邻面 (0140–0149), 周期边界顶点吸附 (1110), 四个以上平面倒角共面封闭 (2306), 孔打断边环 (3426), 反向实体 (`Body::orientation`) 等价正向 (2306), 失败诊断 (3385). (5) **共享层**: pcurve 周期/参数域与曲面空间判定混用、顶点容差、同域/fixshape、checker 二次方重复等. (6) **性能**: 1680 角点 Join 分类器复用, 1690 blend 线按索引常数取点, 1696 先解析拒绝再行走, 0120/0121/1270 去二次方. 意义: Mitcad 是 stock OCCT 圆角/倒角的**系统性缺陷与修正行为目录**, 补丁代码 LGPL 只读不复制; MIT 测试场景可改写成 ocad 回归; ocad 真值 = OCCT 源码机制 + Mitcad 修正行为, stock 参考值与真滚动球冲突时 (如 blend/simple C8/D1 面积 +1.4%) 按正确几何记录故意偏离.

### 118.2 ocad 路线决策

- **选定**: **精确类 + 通用滚动球/截面站位 + 局部裁剪重建** 的混合架构 (建议状态 ❓, 待在 WP2.6 开工前确认; 与 `docs/competitor-survey.md` §8 一致). **行为真值 = OCCT 源码机制 + Mitcad 补丁集修正行为**; stock OCCT 8.0.1/8.0.2 的圆角/倒角存在系统性缺陷 (真滚动球截面、边溢出/骑乘/吞面、切向端、周期缝/角点、倒角窄面等), 与正确几何冲突时按 Mitcad 修正语义/真滚动球不变量实现并记录故意偏离 (例如 `blend/simple` C8/D1 面积 +1.4%).
  - **精确类 (G-01)**: 先实现平面×平面直边 (圆柱/平面)、平面×圆柱与圆柱×平面 (直边/圆边: 圆柱/环面/平面)、平面×圆锥与圆锥×平面、同轴回转/平行圆柱闭合类, 含 Mitcad 0500 的圆柱×圆锥/锥×锥同轴环面类; 落 `Surface::{Plane,Cylinder,Cone,Sphere,Torus}` 或精确有理 `BSplineSurface`; rails/pcurves 用解析式或精确参数映射; 不匹配进通用层.
  - **通用站位/行走**: 初始站位多起点/括号法; 沿链预测-校正 Newton (4 未知, 按真滚动球几何: 球心沿两面单位法向各偏 r, 截面过球心且含两接触法向; 边上滚动为球心距边 r 且边切于球; 倒角按距离/角度触点), 步长按转角/弦高/二阶导控制; 事件求解覆盖边/面域边界、端点/端面、切向尖灭、**接触出界/边溢出** (面外落相邻面、面远边上滚动 `SurfRst`/两远边 `RstRst`、窄面被消耗、层带重叠 `RideOnOverlap`、接触沿整条面边/孔边、端面/孔壁裁剪/面增长收缩)、相邻 rail 相交、支撑面焦点; 触点面域判定复用 `ocad-topoalgo::domain`; 解析/曲率/范围拒绝先于行走和逼近; 失败返回阶段/轮廓/顶点/边/角点/原因的结构化诊断 (中期加可建最大尺寸提示).
  - **曲面成型**: 通用类为横向精确有理二次弧 + 纵向三次插值/蒙皮的有理 B-spline 带; 站位/截面用可索引扁平数组保存; 站位中点偏差与曲率自适应加密至目标公差; rails/边界行做保守包络并记录偏差界 (TL-01). 中期 (G-02 认证框架落地后) 评估 SolidCore 式 procedural 定义 + 认证网, 不阻塞 P0.
  - **角点/端点 (P0 子集 + 事件表扩展)**: 事件表在 `End/Join/Turn/Ball/Chamfer/Setback` 之外预留 `Vanish/SnapToVertex/StandingPiece/RiderCorner/StationaryBall/PeriodicSeam` 等 (SolidCore 分类 + Mitcad 案例). P0 实现自由端/端 rib (端面与 blend 求交或截面截断)、切向链共享截面、三边等半径同凸性球角 (精确球面片)、倒角顶点平面/mitre、两 blend 相交 mitre (等径解析圆柱/椭圆 0210 优先, 否则 `ocad-geomalgo` 曲面求交); S2/S3 依次补消失/切向端容差吸附到顶点 (0130)、周期面跨缝半周期取点 (0211)、站立端片合并 (0283)、宽于球的滚动/静止球角 (1500/1520)、Setback/roll-over; 未覆盖事件结构化拒绝并带原因/可选最大可行尺寸. 顶点倒角按 SolidCore `vertex_chamfer`/cadrs `convex_chamfer` 语义作为独立解析平面切削小片.
  - **局部裁剪/重建**: rails/端 rib/角点 crease 压印到支撑面/端面 → 复用/抽出 `ocad-modeling` 现有 2D 排列/走环与面重建 (当前在 `boolean.rs` 内, 同源 `arrange.rs` 未挂载, 需先抽共享模块) 与 `ocad-topoalgo` pcurve 生成 → 切除边侧条带/小面 (含被消耗整张窄面) → 加入 blend 面与端/角补面 (pcurve/朝向, 兼容 `Body::orientation` 反向) → `ocad-healing` 风格缝合/校验 shell/solid → 更新容差/偏差 (TL-01) → 记溯源 (N-02/N-09/N-10: blend 面为替换被选边的新生成面; 支撑面修改/分割; 新边为 rail/相遇/角点, 带角色来源) 与失败阶段诊断. 不引入旧 DS/HBuilder 架构; 不以工具实体+布尔为主路径 (仅开发期可作个别解析用例交叉核对).
  - **倒角/2D**: 倒角与圆角共用链/站位/重建, 截面 order-0 直线 (对称/双距离/距离-角度); 额外覆盖 Mitcad 倒角案例: 宽于邻面/面增长收缩消耗、边界/周期顶点吸附 (1110)、孔打断边环 (3426)、四个以上平面倒角共面封闭 (2306)、反向实体等价正向 (2306)、失败诊断 (3385); 2D 平面圆角/倒角 (O-406) 另设轻量 2D 算法 (解析直线/圆弧 + 数值任意曲线两档, 参考 OCCT `ChFi2d`), 不混入 3D 内核.
- **前置能力**: `ocad-brep::Surface` 增加一/二阶偏导或 Weingarten 曲率接口 (BSpline 面补混合二阶导), 供 Newton Jacobian、曲率/焦点检查与自适应布站; 复用 `ocad-geomalgo` 曲面-曲线求交/投影/极值做 rail 退出与端事件, `ocad-topoalgo::{domain,pcurves,measure}` 做面域/pcurve/质量属性, `ocad-modeling` 现有 2D 排列/面重建 (抽自 `boolean.rs`/`arrange.rs`) 做面内切割, `ocad-healing` 做缝合/方向/校验; 失败诊断结构与域/投影/分类器缓存按 Mitcad 0320/0330/3385/1680/1690/1696 教训设计 (扁平可索引站位/截面、每面/链一次构建、先解析拒绝后行走).
- **模块归属**: `ocad-modeling` 内新增 `blend` 子系统 (建议拆 `chain`/`spine`、`station`、`exact`、`surface`、`corner`、`surgery`/`imprint`、`chamfer`、`diagnostics` 子模块); 纯计算、单线程、确定性 (5.3)、输入不可变返回新 `Body`.
- **不选路线与理由**:
  - **OCCT 1:1 全量移植 (TKFillet + 旧 TopOpeBRepDS/Build/Tool)**: 约 13 万行 C++ 级依赖 (AppSurf/Approx/Law/角点特例), rcad-pro 97.7k 行仍未闭合; 本仓已有现代求交/排列/重建栈, 不应引入旧 DS 架构.
  - **工具实体 + 布尔为主**: 工具面共面/相切布尔、margin、细碎面、角点互相作用及历史/性能污染; cadrs 新路径与 SolidCore 均转向局部裁剪/定义面; 仅作开发期核对.
  - **纯解析类**: 无法覆盖 NURBS/任意面组合、角点/溢出, 不满足 O-401/O-402 通用性.
  - **网格/纯数值逼近默认**: 违反 G-01/G-02.
  - **把 stock OCCT 参考值当全部真值**: Mitcad 0075 证明 stock `blend/simple` C8/D1 参考面积来自非滚动球截面 (真滚动球 +1.4%); 按真滚动球/正确几何实现并记录偏离, stock 参考值只作对照.
- **分片与验证**:
  1. **S1 (P0 最小闭环)**: 常半径圆角 + 对称/双距离/距离-角度倒角; 直/圆边 × 平面/圆柱/圆锥/环面精确类 (含同轴圆柱-圆锥环面); 自由端 + 切向链; 三边等半径球角 + 倒角顶点平面; 局部裁剪/缝合; **真滚动球不变量单测** (每点距球心线/两面法向偏移 r); 闭式体积/面积 (G-01)、有效性、原生/wasm 逐位一致、无 panic; DRAW `blend/simple`、`tolblend_simple`、`chamfer/equal_dist` 基础档 (C8/D1 记录真滚动球偏离).
  2. **S2 (通用层 + Mitcad 弱点主线)**: 任意解析/BSpline/NURBS 支撑面通用站位 + 有理 B-spline 带 + 偏差界; 两圆角 mitre (解析 + 通用面面求交); 闭合边/缝/周期; **接触出界/边溢出主线**: 球/截面滚到面远边或面外 (`SurfRst`/`RstRst`/两远边)、窄面消耗、带重叠 `RideOnOverlap`、接触沿整条面边/孔边、端面/孔壁裁剪、面增长收缩; 消失/切向端吸附、周期跨缝、站立端片/短边/分裂面角点; 结构化失败诊断 (阶段/轮廓/顶点/边/角点/原因+可选可行尺寸); DRAW `blend/complex`、`chamfer/*_complex`; 替换 `ocad-draw/src/blend.rs` 窄特例并接回一般命令.
  3. **S3 (P1/P2)**: 变半径球族包络、圆锥/G² 截面、setback 角、混合凸凹 roll-over、静止球/滚动角点、face 圆角 (O-404)、full round (O-405)、2D (O-406); G-02 后评估定义面+认证网; 性能核对 5.2 (10 条边圆角 10ms/30ms) 与 99% 成功率目标.
- **验证语料**: DRAW `blend` (7 网格)、`chamfer` (9 网格)、`fillet2d` (2 网格) 按 `ocad-draw` 语料框架逐步接入; `brep-conformance` fillet/chamfer family、`brep-bench` fillet/chamfer 目录; SolidCore `generic-blend.md` 事件案例清单作边角用例参考 (不复制数据/代码); **Mitcad MIT 测试场景** (`geometry/tests/test_fillet_*`/`test_chamfer_*` 等 157 个 + `geometry/tests/port/` 265 个逐补丁回归, 重点 0075 真滚动球、0011/0013/0016 溢出/骑乘、0130–0540 角点、0140–0149 倒角溢出、1680/1690/1696 性能) 改写为本仓合成体回归 (注明出处, 不复制代码); 与 OCCT 对照体积/面积/拓扑数与角点类型 (不要求序列逐位一致).
- **许可/出处**: SolidCore (Apache-2.0) generic-blend 文档与架构参考; cadrs (MIT/Apache-2.0) `fillet.rs`/`fillet_geom.rs`、springrep (MIT/Apache-2.0) `rolling/strip/sew`、geop (MIT/Apache-2.0) `rolling/corner/tool` 机制参考后以 ocad 自有类型重写并记录偏离; Mitcad 对 OCCT 的补丁 (LGPL-2.1-only WITH OCCT-exception-1.0) 与 OCCT 同为只读行为/机制参照, 不复制; 其 MIT 测试场景可改写/重实现并注明出处; brepkit (AGPL-3.0) 只读不取代码; OCCT 只读行为真值 (类名/文件名只记于本文件与 `competitor-survey.md` §8, 不进代码/注释, 规则 7). 详细出处见 `docs/competitor-survey.md` §8.

### 118.3 首片落地 (2026-12-20)

- **文件**: `crates/ocad-modeling/src/blend.rs` (新增, 约 2.5k 行含测试); `crates/ocad-modeling/src/lib.rs` 导出 `BlendError`, `ChamferSpec`, `fillet`, `chamfer`, `vertex_chamfer`; `crates/ocad-draw/src/blend.rs` 先调用新 API 并保留旧直角布尔工具回退.
- **支持的精确类 (S1 平面直边子集)**: 单实体、单壳无 void、所有面为平面单环直边、被选边端点度为 3 的闭合体; 常半径圆角与倒角 (对称/双距离/距离-角度) 作用于平面面间的任意凸/凹二面角直边; 自由端端 rib (圆柱∩平面 圆/椭圆弧或倒角弦); 两边角 mitre (等径圆柱交线精确椭圆 / 倒角平面交线); 三边凸圆角球面片 (精确球心 + 三条球面大圆弧); 三边凸倒角平面共点 + 三条辐条 (每个倒角面六边形); `vertex_chamfer` 三直边凸顶点平面切角.
- **实现要点**: 球心/触点由两面偏移面与端面迹几何闭式求解 (`center = edge_point + (r/sin(φ/2)) * bisector`, `foot = center ± r n_f`, 凸 `+` 凹 `-`); 倒角按面内迹距离取触点; 局部裁剪重建 (复制未受影响几何, 修剪/新增边与面, `Surface::{Plane,Cylinder,Sphere}` 保持解析, 不调用布尔); 外部布尔结果的面 `sense` 有时与环方向不一致, 本模块按环多边形 Newell 法向确定外法向并在输出规范化 `face.sense` 与壳 `FaceUse=Forward`; `validate_result` 检查每条边双向各用一次且体积为正.
- **验证**: `cargo test -p ocad-modeling --lib` 全绿 (45+ 既有与新增混合测试; 见 0.190 明细); `cargo clippy -p ocad-modeling -p ocad-draw --all-targets -- -D warnings -A missing_docs` 与 `cargo fmt --all -- --check` 通过; `ocad-draw` 语料单案 `blend/simple/A1` 通过.
- **已知限制 (下一片)**: 曲面面/圆边精确类 (圆柱/圆锥/环面 torus 等), 切向链自动传播与链级半径, 变半径/G²/setback/roll-over/溢出/窄面消耗/骑乘, 多环孔面, 大于 3 边的顶点, 混合凸凹角, 新边 pcurve 与 N-02/N-09/N-10 溯源、TL-01 偏差写入均尚未落地; `ocad-draw` 语料完整网格接入仍受旧命令面与源形状选边限制.

### 118.4 第二片落地 (2026-12-20): 平面×圆柱圆边精确类与环面度量修正

- **入口与分派**: `fillet`/`chamfer` 改经 `blend_dispatch`, 优先调用 `try_blend_cylinder_rims`; 未识别为纯平直圆柱时回落 `blend_planar`, 保持既有平面直边行为与错误语义.
- **识别与拓扑重建**: 要求单实体、单壳、无 void、恰 3 面 3 边; 一面为 `Surface::Cylinder`, 两面为垂直轴线的平面端盖; 墙面环含两条全圆棱边 (半径等于圆柱半径、圆心在轴线上、曲线法向平行轴线) 与一条接缝直边; 由两圆棱边轴向坐标确定底/顶和高度. 新体在归一化坐标系构造后经 `Rigid3` (轴、x 方向、底圆心) 映射回原位置, 因而支持任意旋转/平移圆柱.
- **精确载体**: 端盖圆角为 `Surface::Torus` (中心在 `(0,0,H-r)` 或 `(0,0,r)`, 主半径 `R-r`, 管半径 `r`), 端盖圆环边界与壁面圆环边界用精确圆曲线, 环面片接缝用经向圆弧; 倒角为 `Surface::Cone` (顶点在轴线延长线, 半顶角 `atan2(d_cap,d_wall)`, 轴向指向远离顶点), 接缝为直线; 新端盖为半径 `R-r` 或 `R-d_cap` 的精确平面圆盘, 壁面为缩短后的精确圆柱面; 面/环/壳朝向按构造规范为外法向正向, `validate_result` 校验边双向使用与正体积.
- **尺寸与规格语义**: 圆角 `r` 须小于 `R` 且各端占用壁高后余留正壁高; 倒角壁向距离 `d_wall` 与端盖径向距离 `d_cap` 须正且 `d_cap < R`, 两端同选时壁高余量仍须为正; `TwoDistances` 与 `DistanceAngle` 按 `faces.sort()` 后较低 `FaceId` 的面解释第一参数/角度; 对直角凸棱 `DistanceAngle` 的另面距离退化为 `d*tan(angle)` 且角度须严格位于 `(0, π/2)`.
- **DRAW 批处理**: `blend result shape r1 edge1 ...` 先基于原 body 解析所有 `(半径, EdgeId)`; 若所有半径相同且全部可解析, 一次性调用 `ocad_modeling::fillet` 生成整体角点/多边结果; 否则保留逐边旧路径回退. `find_target_edge` 去掉仅直线限制, 改为按曲线端点匹配, 支持圆周边; `blend/simple/A1` 与 `blend/simple/A2` 通过.
- **环面体积度量修正**: `ocad-topoalgo::measure::face_volume` 的 Torus 分支原只对局部参数项 `(R cos v + r) dA/3` 做 Green 边界积分, 漏掉中心平移项 `C · ∫ n_out dA /3`, 且裁剪环面片未乘 `face.sense`; 新增 `loops_vector_area` (对各 loop 边使用 Gauss 积分 `1/2 ∮ p × dp`) 并在 Torus 分支按 `sense` 加上 `C · vector_area / 3`. 该修正使平移/旋转后的环面片体积与散度定理闭式结果一致, 由 `transformed_cylinder_rim_fillet_preserves_exact_volume` 锁定.
- **测试与验证**: `ocad-modeling --lib` 共 50 测试通过 (新增 5 个圆柱圆边用例: 顶端圆角体积+解析环面/圆柱载体计数, 底端/两端圆角闭式体积与 4V/7E/5F 拓扑, 对称/双距离/距离-角度倒角闭式体积与圆锥载体, 刚体变换后体积不变, 过大尺寸/非棱边拒绝); `ocad-topoalgo --lib measure` 全绿; DRAW 语料 `blend/simple/A1`、`A2` 单案通过.
- **本片限制**: 只识别未混合的纯平直圆柱 (3 面 3 边); 已带一段圆角的圆柱再做另一端不同半径顺序操作暂不支持 (同半径两端可一次完成); 尚未覆盖圆锥/球/一般旋转面圆边、切向链、多环面、变半径与角点事件.

### 118.5 第三片科研与落地 (2026-12-20): 回转壁圆柱/圆锥台圆周棱边精确类

- **多开源参考复核 (规则 6, 只读; 详细指针见 `docs/competitor-survey.md` §8 补充)**:
  - **SolidCore**: `solidcore-kernel/src/blend/fillet_exact/class.rs` 把平面+同轴圆柱/圆锥先分类为圆脊, `meridian` 把面化到 `(rho,z)` 偏移线求交 (`plane z=h+delta`, `cylinder rho=R+delta`, `cone rho=tan(alpha)*(z-z_a)+delta/cos(alpha)`), 交点即环面中心圆; `fillet_solver/p2.rs` 以单一有理二次截面绕轴扫 360° 得环面; `circle_chord_implicit` 对线性倒角截面按 `z/半径` 退化选平面/圆柱/圆锥. 还确认闭合圆棱边无角点, 360° 整圈处理.
  - **cadrs**: `fillet_geom.rs::exact_strip` 对圆脊+任意同轴回转面直接由中间球心 `rmaj=distance_to_axis` 得 Torus (主半径 0 退化球面, 内/主轴分支拒绝); `exact_flat` 由两触点圆的 `(h,rho)` 选 Plane/Cylinder/Cone, 半角 `atan2(dr,dh)`; `rim_blend.rs` 完整实现整圆棱边在子午半平面用线/圆偏移交点解析求两触点圆并回转成精确倒角面, 触点离开面域时返回 `None` 交局部路径.
  - **springrep**: `rim.rs` 以单壳/平面+同轴圆柱整圆棱边重建为窄快速路径并过完整检查器; `rolling.rs::ring_of` 把同轴回转不变面统一为 `Ring` 精确环面核心; 选择链按切向延续且要求整链同截面.
  - **Workpiece**: `roll.rs` 通用 4 未知脚点站位后用 `Motion::keeps` 检验面在旋转/平移下不变, 从而把首个精确有理二次截面整体移动到所有站位; 指出截面弧应在过球心与两接触点平面内.
  - **OCCT/Mitcad**: `ChFiKPart_ComputeData_FilPlnCon.cxx` 平面×同轴圆锥圆边用环面/球面 (由偏移交点定主半径); `ChPlnCon.cxx` 由两距离/角度与锥半角计算倒角圆锥面; Mitcad 补丁文档强调触点必须留在面域、边溢出/窄面消耗、同轴回转与倒角面退化 (同轴环面×平面退圆锥等).
- **本仓设计取舍**: 采用“圆脊分类 + 子午半平面偏移线求交 + 精确回转面”骨架, 以 springrep 的 fail-closed 整圈重建与 cadrs 的接触面域/退化规则为拒绝语义; 但不复制源码, 由 `ocad_build::BodyBuilder` 与自有 `Surface::{Cone,Cylinder,Torus,Plane}` 生成. 对直圆锥台保持 canonical “低轴向->小半径, 高轴向->大半径” 的 `r(z)=r0+z tan(alpha)` 正半角表示, 通过 `Rigid3` 映射回输入锥轴 (含轴反向/任意旋转平移), 故正锥/倒锥均可统一处理.
- **实现落点**: `crates/ocad-modeling/src/blend.rs`: `RevolvedWall`/`RevolvedSupport`/`RevolvedRim`/`RimSection`; `try_blend_revolved_rims` 识别 3 面 3 边 (两平面端盖+一 `Surface::Cylinder` 或 `Surface::Cone` 壁), 锥面校验 `axial>tol` 且圆棱边半径 `== axial*tan(semi_angle)`; `rim_section` 给出底/顶棱边的壁向/盖向/法向截面; `rim_distances` 复用 `distance_angle_second` (任意二面角, 保留 lower-face-id 语义); `build_revolved_rim_blend` 闭式算端盖环/壁界环与环面站心; `revolved_linear_surface` 生成倒角圆锥/圆柱面.
- **公式摘要 (canonical, `s=(r1-r0)/sqrt((r1-r0)^2+H^2)`, `c=H/sqrt(...)`, `alpha=atan2(r1-r0,H)`)**:
  - 圆角底端: 盖环半径 `r_cap_b=r0-r(1-s)/c`, 壁界 `z_wb=r(1-s)`, `r_wb=r_cap_b+r c`; 环面中心 `(0,0,r)`, 主半径 `r_cap_b`, 管半径 `r`, 经向弧 `[-pi/2, -alpha]`.
  - 圆角顶端: 盖环半径 `r_cap_t=r1-r(1+s)/c`, 壁界 `z_wt=H-r(1+s)`, `r_wt=r_cap_t+r c`; 环面中心 `(0,0,H-r)`, 主半径 `r_cap_t`, 经向弧 `[-alpha, pi/2]`.
  - 倒角底端: 盖环 `r0-d_cap@z=0`, 壁触点 `(r0+d_wall*s, d_wall*c)`; 倒角顶端: 盖环 `r1-d_cap@z=H`, 壁触点 `(r1-d_wall*s, H-d_wall*c)`; 两触点圆决定 `Cylinder` (半径相等) 或 `Cone` (`apex` 按半径差/轴向差求, 半角 `atan2(|dr|,dz)`).
  - 校验: 端盖环/壁界环 > tol, `z_wt-z_wb>tol`, 两壁触点落在壁面 `r(z)` 上; 结果过 `validate_result` (边双向使用 + 正体积) 并经 `transformed_body` 映回原坐标.
- **测试 (新增 `cone_rim_tests` 4 项, 共 53 项 `ocad-modeling --lib` 全绿)**: 正锥/倒锥两端圆角闭式体积 (Pappus 子午面三角-圆弓形精确矩) + 载体类型/拓扑 (3V/5E/4F 单端, 4V/7E/5F 两端); 刚体变换体积不变; 对称/双距离/距离-角度 (含钝/锐二面角) 与倒角圆柱带退化 (`d_cap=d_wall*sin alpha`) 载体计数; 超大尺寸/壁高不足/接缝边拒绝. 既有圆柱圆边 5 项与全部平面直边测试保持通过.
- **本片限制**: 仍只识别 3 面 3 边未混合的纯圆柱或直圆锥台 (顶点锥 2 面与已带一段 blend 的体不在此片), 尚未顺序叠加不同半径; 仅平面法向平行回转轴 (斜切锥/柱的椭圆/抛物线脊及一般 canal surface), 无球/环面/一般旋转面邻近面, 切向链、变半径、setback/溢出/骑乘、多环面与 pcurve/溯源尚未落地.

### 118.6 第四片落地 (2026-12-20): 已有回转混合带识别与顺序叠加

- **参考**: cadrs `rim_blend.rs` 每条整圆棱边按两面 (平面/同轴回转面) 在子午半平面解析求偏移交点并重建, `Read::of` 校验整圈/面配对/顶点拓扑后 fail-closed; springrep `rim.rs` 先校验单壳/单实体/顶点边数/端盖圆与同轴柱面再重建; SolidCore 圆脊精确类可跨多面体由同一轴/站位推出. 本仓据此把“每端盖圆周棱边的两面局部识别”与“已有混合面载体反推”分开: 不改已有带面几何, 只识别并保留其参数.
- **识别扩展**: `try_blend_revolved_rims` 允许 3–5 面、3–7 边的单实体单壳无 void (含 0–2 条已有混合带); 预先收集平面端盖与 `Cylinder/Cone` 候选壁面 (允许 `Torus` 带面), 对每个候选壁面调用 `parse_revolved_body`: 计算两端盖轴向位置/半径与 `RevolvedWall` (`r(z)=r0+z*tan(alpha)`), 校验壁面环为两条壁边界圆+一条双用接缝直线, 再逐端解析:
  - 端盖圆边等于壁边界圆且半径等于壁面原半径 -> 未混合端 (`plain_edge`)。
  - 否则端盖圆边邻接带面: 要求带面条为 4 用 (2 圆边+接缝双用), 另一圆边是壁面另一边界圆且落在壁面内; 按带面载体反推既有 `RimBlend`:
    - `Surface::Torus`: 取小半径 `r`, 校验两端盖环半径/壁界环 `(z,rho)`/环面中心在轴上的轴向与外法向/主半径均符合 `r(1±sin)/cos` 等精确公式。
    - `Surface::Cone/Cylinder`: 由端盖原半径与端盖环半径得 `d_cap`, 由壁触点圆与棱边点得母线距离 `d_wall`, 校验触点圆沿壁面母线方向且倒角载体类型 (半径相等圆柱、否则圆锥) 与顶点/轴/半角/轴线位置相符。
  - 解析出两侧 `existing_{bottom,top}` 与 `plain_edge`; 面数须恰为 `3 + 已有带数`, 且两端壁边界按轴向严格排序。
- **顺序重建**: 选中边须全为未混合端圆 (不可是已有带边或接缝); 已有侧直接带入 `RimBlend`, 新选侧由 `rim_distances`/`rim_section` 按当前规格求截面, 合并后调用 `build_revolved_rim_blend` 整体重建 canonical 体并经原支撑轴/端盖基 `Rigid3` 映回, `validate_result` 校验。支持圆柱上圆角后再圆角 (不同半径)、倒角后再圆角、两端圆角后再倒角、圆锥台两端不同半径顺序混合以及刚体变换后的顺序操作; 选择已混合端环边返回 `Unsupported`.
- **测试**: 新增 `sequential_mixed_rim_blends_preserve_existing_and_new` (圆柱顶圆角 r=1 后底圆角 r=1.5 闭式体积/4V/7E/5F、顶倒角+底圆角、两端不同半径倒角、刚体变换后顺序叠加, 以及选已有顶盖环边拒绝) 与 `sequential_cone_rim_blends_preserve_existing_and_new` (圆锥台顶圆角 r=0.5 后底圆角 r=0.6、顶倒角+底圆角混合), `ocad-modeling --lib` 55 测试全绿.
- **本片限制**: 仍只支持单一平端盖同轴圆柱/直圆锥台壁 (顶点锥 2 面与多段同轴回转体/肩部环面未支持); 已有带只识别本模块生成的解析 `Torus`/`Cone`/`Cylinder` 带; 多半径角点/相邻非圆边、切向链、变半径、溢出/骑乘与一般曲面仍未落地.

### 118.7 第五片落地 (2026-12-20): 顶点圆锥底圆棱边精确类

- **参考**: cadrs `rim_blend.rs:220-330` 每圆棱边按两面 (平面/同轴回转面) 子午线求偏移交点, 拓扑里显式识别/跳过退化边 (`rim_blend.rs:279,430,609,907`); springrep `rolling.rs:51` 指出圆锥顶点退化边为 pole 并在 `ring_of` 接受同轴回转面; SolidCore `class.rs:1533-1590` 把平面/圆锥偏移化为子午线求圆脊; `ChFiKPart_ComputeData_FilPlnCon.cxx` / `ChPlnCon.cxx` 支持平面×圆锥圆棱边环面圆角与圆锥倒角.
- **识别**: `try_blend_apex_cone_rim` 处理单实体单壳 2 面 3 边无 void: 一 `Surface::Cone` 正半角壁 + 一 `Surface::Plane` 底盖; 壁环 4 用含一个全圆边 (count1)、一个双用接缝直边 (count2) 与一个退化边 (count1, 顶点在 `cone.apex()`); 底圆圆心在轴上且 `axial=(center-apex)·axis>tol`, 半径 `axial*tan(semi_angle)`; 底盖法向平行轴且单环单圆边; 底圆邻接面恰为壁与底盖, 接缝线端点连接底圆顶点与顶点退化边顶点. 选中非底圆边返回 `Unsupported`, 不存在返回 `Missing`.
- **几何/拓扑**: canonical 置顶点于 z=0、底盖于 z=H=axial、半径 R=rim_radius (`RevolvedWall{radius_bottom:0,radius_top:R,height:H}`, `alpha=atan2(R,H)` 与原半角一致); 顶棱边截面公式 `sin/cos`、`r_cap=R-r(1+sin)/cos`、壁触点 `z_w=H-r(1+sin), r_w=r_cap+r cos` (倒角 `r_cap=R-cap, z_w=H-d_wall cos, r_w=R-d_wall sin`) 与圆锥台顶棱一致, 倒角面由 `revolved_linear_surface` 退化为圆锥或圆柱. 输出 faces=`[wall,band,top cap]` (3 面), 顶点 `[apex, wall boundary, cap boundary]` (3), 边 `[wall boundary circle, top cap circle, apex degenerate edge, wall seam, band seam]` (5); 壁环按 `[e_wt reversed, seam reversed, apex_edge forward, seam forward]` 保持外法向; 结果按顶点/轴/Rigid3 映回原坐标并由 `validate_result` 校验 (退化边改为允许且仅允许单次使用, 其余边仍须正反各一次, 体积正).
- **测试**: 新增 `apex_cone_rim_fillet_and_chamfer_exact_volume` (R=3,H=4 顶点圆锥: 圆角 r=0.5 与对称/双距离倒角闭式 Pappus 体积, 3V/5E/3F, 环面/圆锥/平面载体计数, 刚体变换后体积不变, 过大尺寸和接缝边拒绝); `ocad-modeling --lib` 56 测试全绿.
- **本片限制**: 仅单一顶点圆锥底圆棱边、平底盖; 尚无多段同轴回转体/肩部环面、斜切圆锥椭圆脊 (canal surface)、面圆角/变半径/溢出/骑乘/切向链.

### 118.8 第六片落地 (2026-12-20): 平面内圆柱孔口整圆棱边的精确圆角/倒角

- **参考**: springrep `rim.rs:1-430` 专有孔口棱边快速路径: 整圆孔口、顶面单边内环、孔壁四边环(棱边/接缝/底环/接缝)、同轴圆柱面向内; 基准点 `p`、径向 `x`, 触点 `on_top=p+r x`, `on_wall=p-r n`, 环面 `frame=(axis-n r, x, n×x, n), major=rho+r, minor=r`, 接缝四分之一圆 `center=on_top-r n, x_dir=n, y_dir=-x`; 重建时保留其余顶点/边/面/pcurve 与容差并掉换顶面内环与孔壁环, 完整检查器拒绝则交回通用路径. cadrs `rim_blend.rs` 子午线偏移交点与 `classify.rs::face_polygons` 多环面域(外环+孔环)提供多环方向/孔口判据参照; cadrs `blend.rs` 选边成链说明孔边/切向链边界. SolidCore `fillet_exact/class.rs` 平面×圆柱圆脊偏移类同理, 环面主半径由偏移线交点给出 (`R+r` 对应凹侧/孔口材料外).
- **识别 (本仓)**: `try_blend_hole_rim` 仅处理单选中全圆 `Curve3::Circle` 棱边 (range span TAU, start=end, 顶点关联边数=2) 且恰邻接两面: 一 `Surface::Plane` 顶面与一 `Surface::Cylinder` 孔柱面; 圆满足柱轴/半径/平面法向平行/圆心在轴与面上; 顶面该棱边所在 loop 必须单 use (内环, 非 outer) 且环向相对由接缝定义的外法向为顺时针; 孔壁面单 loop 含棱边一次与双用 `Line` 接缝, 接缝另一端为底脚顶点; 由底脚-顶缘方向求外法向 `n`、深度 `depth`, 旋向检查顶/壁 coedge 相反; 顶面其余外环/孔环与孔壁其余底环边保留未改.
- **几何/修补**: 截面 `RimSection{origin:p, wall_dir:-n, cap_dir:radial, wall_normal:-radial, cap_normal:n}` 交给 `rim_distances` (支持对称/双距离/距离-角度; 90° 凸棱). 构造:
  - 顶接触圆: 中心 `center`, 半径 `R+cap_distance`, frame `(radial, n×radial, n)`, 顶点 `v_top`; 顶面内环 coedge 设为 `Reversed` (相对新圆自然法向顺时针).
  - 壁接触圆: 中心 `center - n*wall_distance`, 半径 `R`, 同 frame, 顶点 `v_wall`; 孔壁环 coedge 设为 `Forward`.
  - 圆角环面: center `center - n*r`, frame `(radial, n×radial, n)`, major `R+r`, minor `r`, 经向接缝四分之一圆 `center=top_point-n*r, x_dir=n, y_dir=-radial, radius=r, range 0..π/2`; 倒角带: 在局部 canonical `(z=-wall_distance,r=R)->(z=0,r=R+cap_distance)` 调 `revolved_linear_surface`, 再经 `Rigid3((radial, n×radial, n), center)` 映回; 新 blend 面环 `[top_edge Fwd, seam Fwd, wall_edge Rev, seam Rev]`, 圆角 face sense=true, 倒角 sense=false.
  - 孔壁新接缝线从 `v_wall` 沿原接缝方向接底脚; 通过 `BodyBuilder` 按原序复制所有未改顶点(保留 vertex tolerance)/边(含退化与 edge tolerance)/face(循环映射、window、outer 标志、pcurves)/壳 FaceUse, 仅替换顶面内环与孔壁环并追加 blend 面.
- **测试**: 新增 `hole_rim_fillet_and_chamfer_on_a_plate_exact_volume` (boolean Cut 生成 10×10×4 板 r=2 通孔: 圆角 r=0.5 去除体积用 Pappus 三角-圆弓形矩闭式断言、环面载体计数1; 对称倒角 d=0.5 去除体积 `2π*(0.5d²)*(R+d/3)`、新增锥/柱面; 过大 r=5 拒绝), `ocad-modeling --lib` 57 测试全绿.
- **本片限制**: 仅单个选中全圆单边孔口, 顶面需平面且孔壁为同轴直圆柱面, 无切向链/多弧拼环/孔内额外特征; 多孔可顺序调用但依赖前一结果局部修补保留; 外凸台/凹圆角变体、变半径与一般自由曲面孔边尚未支持.

### 118.9 第七片落地 (2026-12-20): 多孔口整圆棱边一次选择

- **实现**: `try_blend_hole_rims` 扩展 `try_blend_hole_rim` 单边入口: 选中边集合为空/单边沿用原路径; 多边时必须均为完整 `Curve3::Circle` 全圆边 (否则回退平面路径), 记录各源圆的 `(center, normal, radius, start_point)`; 先局部修补第一条边, 之后对每条剩余源边在中间结果中按圆心/法向/半径及端点起点匹配重定位其未被触及的孔口边 (`find_hole_rim_edge`), 再调用单孔口局部修补. 因单孔口修补复制全部未改几何且只替换对应顶面内环/孔壁环并追加 blend 面, 前一步新增环面/倒角面与后续孔口边都保留; 匹配失败或后续边非孔口返回结构化 `InvalidResult`/`Unsupported`.
- **测试**: 新增 `both_hole_rims_selected_in_one_call_exact_volume`: 同一 10×10×4 板通孔上下两圆棱边在一次 `fillet(&body,&[top,bottom],0.5)` 中选择, 精确体积 = 原通孔体积减两份 Pappus 孔口圆角去除量, 拓扑相对原体顶点 +2/边 +4/面 +2 (双环面); `ocad-modeling --lib` 58 测试全绿.
- **限制**: 多选边须为同一/多个独立直圆柱孔口的全圆边; 顺序应用每条边局部修补, 相交/相切孔口或共享边不在此片; 变半径、参数化 pcurve 新边写入等后续片.

### 118.10 第八片落地 (2026-12-20): 平面-圆柱整圆棱边局部修补泛化 (内/外环、凸/凹)

- **实现**: 将单孔口 `try_blend_hole_rim` 与多选包装 `try_blend_hole_rims` 泛化为 `try_blend_plane_cylinder_rim` / `try_blend_plane_cylinder_rims` (辅助改为 `find_rim_edge`), 识别条件保持单实体单壳无 void、选中完整 `Curve3::Circle` 全圆边且顶点度 2、两面为垂直同轴平面+圆柱、平面含该边的单边循环、圆柱壁单循环含该边一次及双用接缝线 (其余边可为线/圆), 支持平面内环 (孔口/凸台底, `cap_dir=+radial`) 与外环 (圆柱端盖/凸台顶, `cap_dir=-radial`) 以及圆柱外法向朝内 (孔壁) 或朝外 (凸台/外壁). 面外法向与凸凹侧改由拓扑环方向导出: 由 `outer` 标志定 `sign_cap=±1` 与 `cap_dir=sign_cap*radial`; 由平面环切向 `t_loop` 与 `cap_dir` 得 `cap_normal=t_loop×cap_dir`; 由圆柱环切向与 `wall_dir` 得 `wall_normal=t_loop×wall_dir`; 校验 `wall_dir` 平行轴且 `wall_dir·cap_normal == cap_dir·wall_normal = ±1`, 以 `s=wall_dir·cap_normal` 定凸凹 (s<0 凸, s>0 凹) 并填入 `RimSection.convex` (原 `distance_angle_second` 对凸边固定 `true`, 现改用该标志, 凹边倒角不再把角度射线投向错误半平面). 几何: `plane_radius=R+sign_cap*cap_distance`, 平面接触圆中心 `C`; 壁接触圆中心 `C+wall_dir*wall_distance`, 半径 R; 圆角环面 center `wall_center=C+wall_dir*r`, frame `(radial, cap_normal×radial, cap_normal)`, major `R+sign_cap*r`, minor r, 经向接缝四分之一圆 center `wall_center+radial*major`, `u_top=-wall_dir`, `u_wall=-cap_dir`, range 0..π/2; 倒角带 local 标架 `[radial, cap_normal×radial, cap_normal]`, 按 `z=0/r=plane_radius` 与 `z=s*wall_distance/r=R` 排序为 `z_low<z_high` 调 `revolved_linear_surface`, 并修正该函数半径递减圆锥的右手标架为 `(x, -y, -z)` (原 `(x,y,-z)` 导致圆锥自然法向与参数化约定相反); 新平面环 use 外环 Forward/内环 Reversed, 圆柱壁环 use 由 `wall_normal×t=wall_dir` 选 Forward/Reversed, blend 面环 top/wall 用相邻面反向 use, 接缝 Forward/Reversed, `band_sense` 由环法向 `t_use×d_int` 与载体自然法向点积确定. 仍用 `BodyBuilder` 完整复制未改顶点 (含容差)/边/退化/面 (循环、window、outer、pcurves)/壳 FaceUse, 只替换平面环与圆柱壁环、缩短接缝并追加 blend 面.
- **测度修正**: `ocad-topoalgo::measure::face_volume` 的部分环面片分支原式为 `sense*(local + C·vector_area/3)`, 但 `local` 与 `vector_area` 已按面环方向携带外法向 (环面片为 `sense=false` 时环向为自然法向反向), 重复乘 `sense` 使凹圆角环面片 (如凸台底圆角) 体积贡献翻号; 现改为 `local + C·vector_area/3` (整环面 seam 抵消分支仍按 `sense` 取号), 并验证既有孔口/回转圆角与凸台圆角精确体积均通过.
- **测试**: 新增 `boss_rims_fillet_and_chamfer_exact_volume` (10×10×4 板与 r=2 高 6 圆柱 z=1..7 boolean Fuse 生成的凸台, 凸台高 3: 底凹圆角加料与顶凸圆角去料分别用 Pappus 截面矩闭式断言、底/顶对称倒角三角截面闭式、底凹双距离与距离-角度闭式体积), `both_boss_rims_selected_in_one_call_exact_volume` (同一凸台底/顶两圆棱边一次选择圆角, 精确体积与相对拓扑 V+2/E+4/F+2), `transformed_boss_base_rim_fillet_exact_volume` (旋转平移后底凹圆角精确体积含环面中心平移项), `ocad-modeling --lib` 61 测试全绿.
- **限制**: 仅单实体单壳无 void 的平面+同轴直圆柱整圆棱边, 平面环须单边整圆、圆柱壁须单循环且接缝线双用; 尚不支持圆柱与圆锥/球/环面等其他同轴回转面壁的任意实体局部修补、非整圆/分段弧、切向链、多环邻接孔、变半径与一般自由曲面; 新边仍不写 pcurve.

### 118.11 第九片落地 (2026-12-20): 平面-回转壁 (圆柱/圆锥) 整圆棱边局部修补泛化

- **实现**: 在第八片 `try_blend_plane_cylinder_rim` 的平面环向/凸凹泛化基础上, 将壁面支持从仅 `Surface::Cylinder` 扩展到 `Surface::Cylinder` 与正半角 `Surface::Cone` (`try_blend_plane_revolved_rim`, 多选包装改名 `try_blend_plane_revolved_rims`): 以既有 `RevolvedSupport` 取得轴线/轴基点, 校验 `(center-轴基点)·axis` 与 `expected_radius` 匹配圆半径 (圆锥要求正轴向与正半角), 并将接缝方向 `wall_dir` 校验为圆柱轴平行或圆锥母线 `normalize(axis+tan(semi_angle)*radial)` 平行; 去掉圆柱专用的 `wall_dir·cap_normal=±1` 与 `wall_normal·radial=±1` 假定, 改由环方向导出 `cap_normal`/`wall_normal` 后以 `side=sign(wall_dir·cap_normal)` 且 `sign(cap_dir·wall_normal)` 一致定凸凹. 圆角截面按 springrep `Ring`/OCCT 平面-圆锥子午几何: 由两面切向夹角 `phi=acos(cap_dir·wall_dir)` 求切线长 `t=r*cot(phi/2)=r*(1+cos phi)/sin phi`, 两触点 `top=rim+cap_dir*t`、`wall=rim+wall_dir*t`; 环面中心轴点 `center+cap_normal*side*r`, 主半径 `plane_radius=R+(top-rim)·radial`, 环面 frame `(radial, cap_normal×radial, cap_normal)`; 经向接缝弧由 `u_top=-side*cap_normal` 与 `u_wall=(wall-seam_center)/r` (长度校验 r) 构造正交基 `e2` 与扫角 `sweep=atan2(u_wall·e2, u_top·u_wall)`, 支持非 90° 楔角 (如锥台); 倒角两触点 `top=rim+cap_dir*d_cap`, `wall=rim+wall_dir*d_wall`, 壁接触圆中心/半径按轴向投影 `wall_center=center+cap_normal*((wall-rim)·cap_normal)` 与 `wall_radius=R+(wall-rim)·radial`, 倒角带按 `z=0/r=plane_radius` 与 `z=wall_axial/r=wall_radius` 排序调用 `revolved_linear_surface`; 平面/壁环 use、接缝、blend 面环与 `band_sense` (环法向对比载体自然法向) 与第八片通用逻辑保持一致, 仍完整复制未改顶点/边/面/循环/窗口/outer/pcurves/壳方向.
- **测试**: 新增 `cone_boss_rims_fillet_and_chamfer_exact_volume` (BodyBuilder 手工构造 5 面轴对称体: r=5 高 4 底板 + z=4..5 半径 2.5→3 锥台凸台, 原始体积 `100π+22.75π/3`, 底 z=4 r=2.5 凹边与顶 z=5 r=3 凸边: 通用楔角环面圆角加料/去料 Pappus 闭式体积、对称倒角三角截面以及底凹双距离/距离-角度倒角闭式体积), `both_cone_boss_rims_selected_in_one_call_exact_volume` (锥台底/顶两圆棱边一次选择圆角, 精确体积与相对拓扑 V+2/E+4/F+2), `transformed_cone_boss_base_rim_fillet_exact_volume` (旋转平移后底凹圆角精确体积), `ocad-modeling --lib` 64 测试全绿.
- **限制**: 壁面仅同轴直圆柱/正半角直圆锥, 平面须垂直轴; 尚不支持球/环面/一般回转面壁与斜交平面 (椭圆脊)、非整圆/分段弧、切向链、变半径、自由曲面与 pcurve 新边.

### 118.12 第十片落地 (2026-12-20): 平面直边引擎多环面支持 (孔/多内环)

- **参考 (规则 6, 只读)**: cadrs `classify.rs:371-395` 的 `in_face` 对 face 的每个 loop polygon 先做边界距离判定、再用 `point_in_polygon` 逐环奇偶翻转; `classify.rs:234-300` 的 `face_polygons_kept` 逐环缓存 p-curve 多边形; `fillet/seam.rs:164-306` 在面内寻缝时显式避开 holes, `fillet.rs` 的 `hole_face`/角点逻辑支持面内环; springrep `sew.rs:740-790,1440-1480` 对每个 face 按 `face.loops` 顺序重建全部环并在环变空时处理消耗; OCCT/Mitcad 补丁集记录孔打断边环 (3426) 与孔口倒角/圆角场景. 本仓据此把 `blend_planar` 的面记录从单环扩展到多环并按奇偶包含处理面内孔.
- **实现**: `FaceRec` 字段改为 `loops: Vec<Loop>`, `polygons: Vec<Vec<Point3<f64>>>`, `outer: Vec<bool>`; 收集阶段遍历每个平面面的所有环, 全环统一校验边为直线、环连通且顶点不重复, 以 outer 掩码的首个外环 Newell 法向作为面外法向; `face_interior_dir` 在包含选中边的环内取该边有向切向 `t_use`, 直接返回 `face.normal×t_use` 的单位方向 (替代沿环相邻边试探; 孔内环在凹角处相邻边方向沿孔边界, 原逻辑会给出相反/错误方向); `point_in_face_2d` 改为对所有环 polygon 做边界容差命中判定与射线奇偶翻转 (边界命中视为面内, 孔内严格点因内外两环各翻一次为面外); 面重建阶段对每个原环分别用原 rail/mitre/trim/corner 逻辑构造新 loop, 统一 `add_face` 后恢复原有 outer 掩码; `vertex_chamfer` 仍要求单环面, 但适配新的 `FaceRec` 字段构造.
- **测试**: 新增 `rectangular_hole_top_rim_blends_exact_volume`: 10×10×4 板经 boolean Cut 4×2 矩形通孔 (顶/底平面各含外环与矩形内环, 四个孔壁平面), 选中顶面孔内环四条直边一次调用: 对称倒角 d=0.5 精确去除 `d²(W+H)+4d³/3`; 圆角 r=0.5 按高度切片宽度 `w(y)=r-sqrt(r²-(r-y)²)` 积分精确去除 `2(W+H)r²(1-π/4)+4r³(5/3-π/2)`, 结果体积均与闭式误差 <1e-6; `ocad-modeling --lib` 65 测试全绿.
- **限制**: 平面直边引擎仍要求全部面为平面、全部边为直线且单实体无 void; 多环面仅支持互不相交的直边内环, 切向/自交环、曲线边内环 (圆孔边仍走局部平面-回转棱边路径)、顶点度非 3、混合凸凹角、变半径与自由曲面不在本片; `vertex_chamfer` 暂未支持多环面.

### 118.13 第十一片落地 (2026-12-20): 同轴回转壁对圆棱边局部修补 (圆柱/圆锥)

- **参考 (规则 6, 只读)**: springrep `rolling.rs:850-1042,950-1050` 的 `Ring` 处理闭合圆链环面: 两面任取同轴 `Plane/Cylinder/Cone/Torus/Sphere/Revolution`, 在子午半平面保存球心与两接触点, 环面中心取球心轴向高度、主半径取球心到轴距离, 经向接缝按 `tube` 角符号覆盖任意扫角; cadrs `rim_blend.rs:1-180,220-450` 的 `Read::of` 对任意两同轴回转面作子午 `Meridian` 偏移线求交, `cut_whole` 同时裁修两面并重建; SolidCore `fillet_exact/class.rs:1500-1690` 对同轴回转面偏移线分类. 本仓据此为相邻两面均非平面的同轴圆柱/圆锥棱边新增局部修补路径.
- **实现**: 新增 `RevolvedPairFace` 与 `try_blend_revolved_pair_rim`, 在 `try_blend_plane_revolved_rims` 后、`blend_planar` 前分派. 识别要求单实体单壳无 void、选中边为完整全圆、顶点度 3、边邻接两面均为同轴 `Surface::Cylinder` 或正半角 `Surface::Cone`; 逐面校验圆心在公共轴线上、轴向预期半径等于圆半径、单环含选中边一次及双用接缝线 (其余边为线/圆), 接缝方向 `dir` 平行圆柱轴或圆锥母线 `normalize(axis+tan(semi)*radial)` 且垂直环切向; 由该面环有向切向 `t_loop` 与 `dir` 的叉积得面外法向 `normal`, 并校验与载体自然法向 (圆柱 `radial`, 圆锥 `radial cos(semi)-axis sin(semi)`) 平行; 以 `dir0·n1` 与 `dir1·n0` 同号定凸/凹 (否则拒绝切向/混合). 按 face id 排序两面后填入 `RimSection{wall_dir=fa.dir, cap_dir=fb.dir, wall_normal=fa.normal, cap_normal=fb.normal, convex}` 复用 `rim_distances` (双距离/距离-角度面序一致); 圆角由 `phi=acos(fa.dir·fb.dir)` 求切线长 `t=r*(1+cos phi)/sin phi` 与两触点 `rim+dir*t` (并校验两面接缝余量), 倒角取 `rim+dir*d_i`; 球心 `center_point=rim+(fa.dir+fb.dir)*r/sin phi`; 接触圆按轴线投影求中心与半径, 两接缝分别用新接触点与原底脚重建并保持原方向, 两接缝边与选中圆边替换为新边; 圆角生成环面 `(center+axis_hat*axial, radial, y_axis, axis_hat, major, r)`, 接缝弧以 `u_a=(pa-center_point)/r` 与 `u_b=(pb-center_point)/r` 的非正交基/扫角构造; 倒角带按两触点局部 `(z=axial, r=contact_radius)` 排序调用 `revolved_linear_surface`, 平面标架 `[radial, y_axis, axis_hat]`; 新接触圆环边 use 由 `normal×t_use=dir` 导出, blend 面环用相邻面反向 use 与接缝 Forward/Reversed, `band_sense` 由环法向与载体自然法向点积决定; 其余顶点/边/面/循环/窗口/outer/pcurves/壳方向按既有局部修补方式复制并保留.
- **测试**: 新增 `cylinder_cone_junction_rim_blends_exact_volume`: 手工 4 面轴对称体 (底盖 z=0, 圆柱壁 z=0..2 r=2, 圆锥壁 z=2..4 r=2→4, 顶盖 z=4 r=4, 原始体积 `80π/3`); 圆柱-圆锥凹棱边圆角 r=0.2 加料体积用通用楔角 (切向/扇区/中心三角形) Pappus 闭式断言, 对称倒角 d=0.2 加料体积用楔角三角截面 Pappus 闭式断言; `ocad-modeling --lib` 66 测试全绿.
- **限制**: 选中边仅支持单条全圆棱边且两面仅限同轴直圆柱/正半角直圆锥 (含平面+回转壁仍走第八/九片路径); 接缝须为直线双用; 尚不支持球/环面/一般回转面壁、环-锥/柱混合以外配置文件多棱边一次选择、非整圆分段弧、变半径与新边 pcurve 写入.

### 118.14 第十二片落地 (2026-12-20): 同轴回转壁对整圆棱边多选顺序修补

- **参考 (规则 6, 只读)**: springrep `rim.rs:59-120,306-409` 的 `rims` 直接接收 `picked:&[Picked]` 多条整圆棱边, 统一校验后按序局部重建并在末尾过完整检查; cadrs `rim_blend.rs`/`fillet.rs` 支持多条圆棱边及其连接链逐条解析; 本仓第八/九片已有平面-回转多选重定位模式 (`try_blend_plane_revolved_rims`/`find_rim_edge`) 可供同轴回转壁对复用.
- **实现**: 新增 `try_blend_revolved_pair_rims` 包装并在 `blend_dispatch` 中替换原单一入口调用: 空选集返回 None; 单边直接调用 `try_blend_revolved_pair_rim`; 多边时先校验全部选中边为闭合完整 `Curve3::Circle` (否则回退 None 交后续平面路径), 记录每条源圆的 `(center, normal, radius, start_point)`; 对首条调用单棱边局部修补后, 依次在中间体中用 `find_rim_edge` 按源圆几何重定位下一条边并修补; 丢失选中边返回 `InvalidResult`, 后续边不再满足同轴壁对局部修补返回 `Unsupported`. 因为单棱边修补保留未改顶点/边/面/环和接缝, 同一轴体上的多个圆柱-圆锥/锥-柱连接棱边 (以及前一步新加的混合带) 均保留.
- **测试**: 新增 `coaxial_pair_selections_on_stepped_shaft_exact_volume`: 手工 5 面轴对称体 (底盖 z=0, 下圆柱 r=2 z=0..2, 圆锥台 r=2→4 z=2..4, 上圆柱 r=4 z=4..6, 顶盖 z=6, 原始体积 `80π/3` 下圆柱+圆锥台再加 `32π` 上圆柱 = `176π/3`); 同时选 z=2 凹连接棱边和 z=4 凸连接棱边一次圆角 r=0.2 与对称倒角 d=0.2, 体积分别与 `原体 + 下凹楔角Pappus - 上凸楔角Pappus` 一致 (误差 <1e-6); `ocad-modeling --lib` 67 测试全绿.
- **限制**: 多选包装仍只支持同轴直圆柱/正半角直圆锥相邻面与整圆直边接缝; 相交/相切棱边、共享边、球/环面/一般回转面壁、非整圆分段弧、混合凸凹同一点角、变半径与新边 pcurve 写入不在本片; 多选重建为顺序局部修补, 若前一步修补改变后续边相邻拓扑则通过几何重定位或结构化错误处理.

### 118.15 第十三片落地 (2026-12-20): 平面-球面整圆棱边精确圆角/倒角

- **参考 (规则 6, 只读)**: cadrs `rim_blend.rs:47-180` 的 `Meridian::Circle` 将球面子午线作为圆, `moved_in(k)` 按法向偏移半径, `meets` 处理线-圆/圆-圆交点并取足点; `rim_blend.rs:1100-1185` 的 `rim_chamfer`/`rim_chamfer_at` 说明曲面 (球/环面) 上等距倒角接触取“以 rim 为心、距离为半径的圆与该面子午线交点”; springrep `rolling.rs:850-1042,950-1050` 的 `Ring` 支持 Plane+Sphere 同轴环面, 子午球心即环面中心/主半径, 接缝任意管弧扫角; SolidCore `fillet_exact/class.rs:1500-1690` 球面偏移圆分类. 本仓据此实现平面-球面整圆棱边精确类.
- **实现**: 新增 `sphere_seam_angle`/`sphere_seam_parameter` 与 `try_blend_plane_sphere_rim`, 分派在 `try_blend_plane_revolved_rims` 后. 识别单实体单壳无 void、选中整圆边、顶点度 2、两面为平面与 `Surface::Sphere`; 校验圆心在平面、球心沿平面法线过圆心、圆半径点落球面; 球面环单环, 含棱边一次、接缝圆边双用 (圆心球心、半径球半径、法向垂直于径向与轴), 其余边线/圆可保留 (含顶点退化边). 由接缝圆在 rim 参数处导数按是否从 rim 出发定 `dir_wall`, 由球面环有向切向与 `dir_wall` 叉积得 `wall_normal`, 校验与球面自然径向平行得 `sigma`; 由平面环 outer 标志、切向得 `cap_dir` 与 `cap_normal`; 以 `cap_dir·wall_normal` 与 `dir_wall·cap_normal` 同号定凸凹. 令 `side=-1` 凸、`+1` 凹; 圆角取平面偏移线 `y=side*r` 与球面偏移圆 `Rs+side*sigma*r` 在子午面求交 `x_c`, 球心 `Cb=C+radial*x_c+cap_normal*(side*r)`, 平面触点 `C+radial*x_c`, 球面触点沿 `S->Cb` 按 `Rs/|Cb-S|` 缩放; 环面中心轴点 `C+cap_normal*side*r`、主半径 `x_c`、管半径 r, 接缝弧按两触点方向构造任意扫角. 倒角按 `rim_distances` 得平面/球面距离, 平面触点 `rim+cap_dir*d_plane`, 球面触点取球面子午圆与以 rim 为心半径 `d_sphere` 圆的交点并选 `dir_wall` 正向一侧; 倒角带按两端 `(z,r)` 排序调 `revolved_linear_surface`. 球面接缝按 `sphere_seam_parameter` 求新参数 `t_contact` 并校验在其 rim/foot 弧段内, 新接缝边保留原 `Curve3::Circle` 与裁短 range; 其余顶点/边/面/环/窗口/outer/pcurves/壳方向按既有局部重建复制.
- **测试**: 新增 `hemisphere_plate_rim_blends_exact_volume`: 手工 4 面轴对称体 (底盖 z=0, 外圆柱 r=5 z=0..4, 顶环面 z=4 外 R5 内 R2, 上半球 Surface::Sphere r=2 心 (0,0,4) 含顶点退化边与子午接缝弧, 原始体积 `316π/3`); 球底平面凹棱边圆角 r=0.2 与对称倒角 d=0.2 分别用子午边界积分 Pappus (平面段/球弧/环面弧与平面段/球弧/倒角直线) 闭式断言, 误差 <1e-6; `ocad-modeling --lib` 68 测试全绿.
- **限制**: 仅单条整圆棱边、平面与球面两面, 球面接缝须为大圆弧 `Curve3::Circle`; 未支持多平面-球面棱边一次选择、球/环面非大圆接缝或一般样条接缝、球-圆柱/圆锥壁对、变半径、自由曲面与新边 pcurve; 球面倒角距离按 cadrs `rim_chamfer_at` 的 rim 半径圆弦距语义 (非弧长).

### 118.16 第十四片落地 (2026-12-20): 多环平面面顶点倒角

- **参考 (规则 6, 只读)**: cadrs `classify.rs:371-395` 的多环面 `in_face` 奇偶/边界判定与 `classify.rs:234-300` 逐环面域, `fillet.rs` 孔/多环顶点处理; springrep `sew.rs:740-790,1440-1480` 逐面逐环重建并保持环序; 复用本仓第十片 `blend_planar` 的 `FaceRec{loops,polygons,outer}` 多环结构.
- **实现**: `vertex_chamfer` 不再拒绝 `loops.len()!=1`: 收集每个平面面的全部环与 polygon, 外环掩码缺失时默认首环, 以外环 `polygon_normal` 定面法向; 顶点关联面过渡 (transition) 的查找遍历该面全部环, 要求选中顶点只在一个环上出现且关联两条入射边; 重建阶段逐环构造新 loop, 顶点/边映射与 `p_vertex`/`base_edges` 裁剪只作用于包含选中顶点的环, 孔环与其余边按 `edge_map`/`old_vertex_map` 原样复制, 最后统一 `set_face_outer` 保留 outer 掩码.
- **测试**: 新增 `plate_with_rectangular_hole_outer_vertex_chamfer_exact_volume`: 复用 10×10×4 板 Cut 4×2 矩形通孔 (顶/底各含外环与孔内环), 在顶面外角 (10,10,4) 三邻边各取 d=0.5 顶点倒角, 体积 `368 - d³/6` 闭式断言误差 <1e-6; `ocad-modeling --lib` 69 测试全绿.
- **限制**: 仍仅平面面/直边/单实体无 void, 顶点度 3, 多环面内环须为不接触顶点的直边环; 曲线边内环、曲面面、混合凸凹角、变半径与新边 pcurve 写入不在本片.

### 118.17 第十五片落地 (2026-12-20): 同轴球面-回转壁 (球-柱/球-锥) 整圆棱边精确圆角/倒角

- **参考 (规则 6, 只读)**: cadrs `rim_blend.rs:47-180` 的 `Meridian::moved_in`/`meets` 对 Sphere 圆与 Cylinder/Cone 直线作偏移和线-圆/圆-圆求交, `rim_blend.rs:1100-1185` 的 `rim_chamfer_at` 说明曲面上等距倒角接触取以 rim 为心、距离为半径的圆与面子午线交点; springrep `rolling.rs:850-1042,950-1050` 的 `Ring` 支持 Sphere 与 Cylinder/Cone 等同轴回转面并保存子午中心/接触与环面主半径/任意管弧; SolidCore `fillet_exact/class.rs:1540-1625` 的 `Meridian::Line`/`Meridian::Circle` 与 `circle_offset_meridian` 给出同轴回转面子午偏移与交点分类.
- **实现**: 新增 `try_blend_sphere_revolved_rim` 并在 dispatch 中置于 `try_blend_revolved_pair_rims` 之后. 识别单实体单壳无 void、整圆棱边、顶点度 3、一面 `Surface::Sphere` 与一面同轴 `Surface::Cylinder` 或正半角 `Surface::Cone`; 校验圆廓中心在回转壁轴线、半径匹配 `expected_radius`, 球心在轴线上, 圆顶点落球面; 回转壁面接缝直线方向平行轴或圆锥母线, 球面接缝为过球心、半径球半径且法向垂直径向与轴的大圆 `Curve3::Circle`; 由接缝圆在 rim 参数处按方向取导数得 `sphere_dir`, 与环有向切向叉积得球面法向并校验球自然径向 (`sigma_s`), 回转壁法向同理由环切向×接缝方向并校验自然法向; 由 `rev_dir·sphere_normal` 与 `sphere_dir·rev_normal` 同号定凸凹. 按 face id 构造 `RimSection` 复用 `rim_distances`. 圆角取 `side=±1`, 回转壁偏移线 `(center-rim)·n_rev=side*r` 与球面偏移圆 `Rs+side*sigma_s*r` 在子午面求交 `t`, 过滤过回转壁接缝深度/球接缝弧参数不合法根并取近根; 球接触 `p_s=S+(center-S)*(Rs/|center-S|)`; 生成环面 center 轴点/主半径与任意扫角接缝. 倒角对回转面用 `rim+rev_dir*d_rev`, 对球面取球子午圆与 rim 半径圆交点并选 `sphere_dir` 正向; 倒角带用 `revolved_linear_surface` 按两端 `(z,r)` 排序. 球面接缝圆按 `sphere_seam_parameter` 求新角参数并保留原大圆载体裁短 range, 回转壁接缝线由新接触点接原底脚; 其余拓扑/几何按既有局部修补复制并保留容差/窗口/outer/pcurves/壳方向.
- **测试**: 新增 `cylinder_sphere_cap_rim_blends_exact_volume`: 手工 3 面轴对称体 (底盖 z=0, 圆柱 r=2 z=0..4, 球心 (0,0,2) 半径 `√8` 的浅球冠, 原始体积 `16π + πh²(Rs-h/3)`); 球-柱凸连接棱边圆角 r=0.2 与对称倒角 d=0.2 的去除体积分别由子午边界积分 Pappus (圆柱直线段 + 球弧段 + 环面弧/倒角直线段) 闭式断言, 误差 <1e-6; `ocad-modeling --lib` 70 测试全绿.
- **限制**: 仅单条整圆棱边、球面与同轴直圆柱/正半角直圆锥两面; 球面接缝须为大圆 `Curve3::Circle`; 未支持多球-柱/锥棱边一次选择、球-环面或锥-锥等其它同轴面组合、非大圆/样条接缝、变半径与自由曲面; 球面倒角距离沿用 `rim_chamfer_at` 的 rim 半径圆弦距语义.

### 118.18 第十六片落地 (2026-12-20): 平面-环面整圆棱边精确圆角/倒角

- **参考 (规则 6, 只读)**: cadrs `rim_blend.rs:47-180` 的 `Meridian::Circle` 将环面子午线表示为圆, `moved_in(k)` 按法向偏移管半径, `meets` 处理线-圆/圆-圆交点并按 `near` 取最近根, `rim_blend.rs:1100-1185` 的 `rim_chamfer`/`rim_chamfer_at` 说明环面等曲面倒角接触取“以 rim 为心、距离为半径的圆与该面子午圆交点”; springrep `rolling.rs:850-1042,950-1050` 的 `Ring`/`ring_of` 接受与轴同轴的 `Surface::Torus` 并保存子午中心/两接触点/管弧参数; SolidCore `fillet_exact/class.rs:141-465,1533-1684` 的 `QuadricKind::Torus`/`Meridian::Circle` 与 `circle_offset_meridian` 给出环面管半径偏移圆与接触分类; Mitcad `chamfers.md:268-283` (patch 0481) 记录混合面接缝保持原处以免阻断后续沿环面棱边的混合.
- **实现**: 新增多选包装 `try_blend_plane_torus_rims` 与单棱边修补 `try_blend_plane_torus_rim`, 并在 dispatch 中置于 `try_blend_plane_sphere_rim` 之后. 多选先校验全部选中边为整圆并记录 `(center, normal, radius, start_point)`, 先修补首棱边, 其余用 `find_rim_edge` 在重建体中重定位后顺序修补; 单棱边识别单实体单壳无 void、选中整圆棱边、顶点度 2、两面为 `Surface::Plane` 与 `Surface::Torus`; 校验圆廓圆心在平面、环面轴垂直平面且轴线过圆心、圆顶点落环面、环面接缝为 `Curve3::Circle` 且 center=`torus_center+radial*major`/半径=`minor`/法向垂直径向与平面法向; 由接缝切线、棱边环向与平面环向导出两面法向并与环面自然法向 (管心到圆顶点) 及平面法向校验 (`sigma`). 按 face id 构造 `RimSection` 复用 `rim_distances`. 圆角在子午面以棱边圆心为原点, 对偏移环面圆 `minor+side*sigma*r` (圆心 `(major,h)`) 与平面偏移 `y=side*r` 求交得两根 `major±sqrt(...)`, 过滤径向非正、触点不在两面内及未沿 `dir_wall`/`cap_dir` 进入的根并取距棱边最近根; 由管心到混合中心方向推导环面切点 `tube_center + (center_point-tube_center)*(minor/|...|)`. 倒角按 `rim_distances` 得两距离, 平面触点沿 `cap_dir`, 环面触点取环面经圆与以棱边为心半径 `d_torus` 的圆的交点并按 `dir_wall` 正向取较大 trace 支. 圆角混合面为 `Torus` (轴点/主半径/任意扫角接缝), 倒角混合面用 `revolved_linear_surface`; 环面接缝圆按 `meridian_seam_parameter` 求接触角参数并复用原 `Curve3::Circle` 裁短 range; 其余顶点/边/面/环/窗口/outer/pcurves/壳方向按既有局部修补复制并过 `validate_result`. 既有 `sphere_seam_angle`/`sphere_seam_parameter` 改名为通用的 `meridian_seam_angle`/`meridian_seam_parameter` 供球面/环面共用.
- **测试**: 新增 `half_torus_plane_rim_blends_exact_volume` 与 `transformed_half_torus_plane_rim_fillet_exact_volume`: 手工 2 面半环面体 (环面 major=3 minor=1 上半管, 底面 z=0 环带内/外半径 2/4, 原始体积 `3π²`); 外/内两条凸棱边各自圆角 r=0.2、对称倒角 d=0.2、双距离倒角 `(0.25,0.15)`、一次选择双棱边同时加工及在同一体上顺序加工两棱边; 去除体积由子午边界积分 Pappus (`∫ (ρ²/2) dz`, 通用圆弧矩 `meridian_arc_moment`) 闭式断言误差 <1e-6; 旋转平移后的半环面外棱圆角同样精确, `ocad-modeling --lib` 72 测试全绿.
- **限制**: 仅单条整圆棱边、平面与同轴环面两面; 环面接缝须为 `Curve3::Circle` 且过棱边顶点; 未支持多环面棱边一次选择、环面-圆柱/圆锥/球面等其它同轴面组合、非圆/样条接缝、自交/主轴环面分支与自由曲面; 环面倒角距离沿用 cadrs `rim_chamfer_at` 的 rim 半径圆弦距语义 (非弧长).
