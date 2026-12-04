# 新选区第二阶段：当前候选

## 2026-10-30 当前文件核查

来源为本轮直接读取完成标记、核验 JSON、运行记录与重算 SHA-256；不是新增用户确认。本次未执行配准或推进科研阶段。下文 2026-10-27 的“尚未正式运行”等描述保留其当时时间范围，当前状态以本节为准。

- `20261027_124802` 同批次 step10、11、20、21、30、31、40 目录均在。step11/21 记录为 `passed`；step31 为 `passed_point_catalog_verification_not_manual_correspondence_or_browser_validation`。三者均仅属技术核验，不证明物理对应。
- step30 已逐字节导入归档六对点，来源为 `copied_from_archived_user_selection`；step40 运行记录绑定该 step30 和同批次 step20，已完成初值及 GICP。原“仅完成临时试验、正式导入和新 GICP 尚未运行”的当前状态已过时。
- 重算 step10、20、30 的产物清单分别为 15/15、20/20、27/27 项哈希匹配。最新 [step40 运行](../../../outputs/cave_geometry/by_step/step40_run_manual_pose_diagnosis/20261027_162822_58158a72/)产物清单 17/17、运行记录输入 18/18 项存在且哈希匹配，包括两份原色整图 PCD、矩阵和完整 FAST 地图位置比较图。核查未重做全点原色比较或独立位姿检核。
- GICP 记录：18 mm 门限下，精侧 2,419 个固定代表点中 1,957 个有对应（80.90%），内点 RMSE 6.38 mm；重配六点残差由初值 10.45 mm 增至 GICP 的 24.67 mm。均为内部拟合诊断，不能解释为绝对精度。
- 当前交付仍为下文登记的 `20261027_162822_58158a72`；早期 `20261027_124802` 的源别显示色版本仅保留历史来源。朝向已有历史用户核实，位置优劣仍待定；无可靠位姿真值、最终粗点替换或第三阶段自动基线。本次未从运行文件推断用户已逐步验收。

## 2026-10-27 研究与修订记录

2026-10-27 用户从完整石壁视角确认：左右重配后的人工初值与其 GICP 结果均朝向正确；**哪个位置更接近真实仍未知**。六点左右重配是求解假设，不等于逐点实物对应已核实。

当前正式求解入口为 [step40_run_manual_pose_diagnosis.py](../../../scripts/studies/cave_geometry/step40_run_manual_pose_diagnosis.py)。它以 FAST P1…P6 对精扫 P6/P3/P2/P5/P4/P1 求无尺度刚体初值，再用冻结的 9 mm 代表点、18 mm 门限运行 GICP，保存两个候选、三视图、剖面、数值与**两份完整 FAST 地图＋完整精扫叠加 PCD**。输出目录必须新建。此次仅整理脚本与既有结果，未重跑求解或第三阶段。

现有两份整体点云：[重配初值](../../../outputs/cave_geometry/orientation_correction/20261026_reselected_full_map_a01/reassigned_initial__full_FAST_map_overlay_colored.pcd)、[重配 GICP](../../../outputs/cave_geometry/orientation_correction/20261026_reselected_full_map_a01/reassigned_gicp__full_FAST_map_overlay_colored.pcd)。各含 FAST 1,052,715 点和 INSPIRE 3,254,949 点，方向为已转米 INSPIRE → FAST 原地图。[矩阵与 9 mm 拟合](../../../outputs/cave_geometry/orientation_correction/20261026_reselected_lr_hypothesis_a02/matrices_and_fit.json)、[GICP 记录](../../../outputs/cave_geometry/orientation_correction/20261026_reselected_lr_hypothesis_a02/gicp_diagnostic.json)、[整图清单](../../../outputs/cave_geometry/orientation_correction/20261026_reselected_full_map_a01/export_manifest.json)保留既有运行来源。

[整图逐点核验](../../../outputs/cave_geometry/orientation_correction/20261026_reselected_full_map_a01/whole_cloud_pcds.json)、[双向与稠密内部指标](../../../outputs/cave_geometry/orientation_correction/20261026_reselected_full_map_a01/revised_stage2_metrics.json)和[两候选差异](../../../outputs/cave_geometry/orientation_correction/20261026_reselected_full_map_a01/candidate_difference.json)从已删除的独立修订目录按原哈希迁入整图目录。两候选相差 3.55°，固定精扫参考点位置相差 21.7 mm。GICP 的内部近邻拟合更好，重配六点残差更大；均不能决定真实位置。

[清理记录](../../../outputs/cave_geometry/cleanup/20261027_stage2_script_consolidation_a01/cleanup.json)列出被删除的旧求解与冗余修订目录；旧错误朝向的[导出目录清单](../../../outputs/cave_geometry/cleanup/20261027_stage2_script_consolidation_a01/obsolete_manual_exports.json)也已清理。更早的原始剖面诊断仍按其时间范围保留。未进行精扫替换、独立位置检核或第三阶段自动基线。当前需核实的是这两份整体点云及位置仍未知的结论。

2026-10-27 后续依赖修复：原工作点集已被用户删除，现从保留输入生成[新工作点集及核验](reselected_worksets_20261026.md#2026-10-27-当前工作点集恢复)。`step40` 现在要求显式指定该目录，并已通过仅检查数据绑定的 `--check`；本次未生成新的人工初值、GICP 结果或整体 PCD。上文两份候选仍对应其原运行，不因数据链修复而改变科学结论。

用户要求保留两侧原始 RGB，并将比较图明确为变换前后的位置比较；随后纠正 FAST 侧应采用**完整全局地图**，不是 4,490 点工作选区。现用代码已改从原始 FAST 母地图作图。[修正版比较图](../../../outputs/cave_geometry/by_step/step40_run_manual_pose_diagnosis/20261027_162822_58158a72/initial_position_comparison.png)及[绘图范围与抽显记录](../../../outputs/cave_geometry/by_step/step40_run_manual_pose_diagnosis/20261027_162822_58158a72/initial_position_comparison.json)使用 FAST 全图 1,052,715 点、INSPIRE 全图 3,254,949 点；总览各固定抽显 50,000 点，范围框按完整输入计算；初值后的局部放大窗从全局 FAST 地图筛取范围内点，按记录数量抽显。左／中列共用尺度，分别显示原生数值位置与施加人工初值后的位置；右列仅放大后者。新运行的两套矩阵与上一版逐元素一致，清单哈希通过，两份整体 PCD 仍为原色；本次改动只更正比较图的 FAST 绘图范围，没有修改求解输入或宣称新的位置真值。已失效的中间版本交付记录不再列出。
