# 新选区第二阶段：朝向修正候选

2026-10-27 用户已从整体点云确认本页两个修正候选的**朝向均正确**，但无法判断哪一个位置更接近真实。当前实验状态与仅保留整体点云的交付入口见[修订结果](reselected_stage2_revision_20261027.md)；本页保留候选形成时的数值与图片依据。局部 PCD 已按[清理记录](../../../outputs/cave_geometry/cleanup/20261027_stage2_obsolete_pcd_a01/cleanup.json)退役。

2026-10-26。用户确认两侧是同一佛像相近位置的剖面，且旧两份 PCD 从同一朝墙视角看均脸朝墙内。本次只尝试第二阶段朝向修正，未启动第三阶段。

## 结果和复查

原六点均为边框。按原“左对左、右对右”拟合时，精扫与 FAST 的局部深度轴同向，剖面中部起伏却相反。将左右对应**仅作为假设**重配（FAST P1…P6 ← 精扫 P6、P3、P2、P5、P4、P1），等权、无缩放、行列式 +1 的刚体初值把精扫 `u/n` 两轴转为相反方向、`v` 保持同向；不是矩阵镜像或法向任意翻转。原六点 RMSE 9.80 mm；新假设六点 RMSE 10.45 mm，但它与**原**六点对应的 RMSE 为 105.87 mm。因此必须复核左右关系。

[同框四条剖面](../../../outputs/cave_geometry/orientation_correction/20261026_reselected_lr_hypothesis_a02/same_frame_sections.png)显示：旧初值在 `v=0/45/90 mm` 中部相对两侧为负起伏，FAST 为正；重配初值和以它启动的 GICP 均变为正。这里是相近剖面和工作区域内部几何诊断，不证明逐点是同一表面。[三视图](../../../outputs/cave_geometry/orientation_correction/20261026_reselected_lr_hypothesis_a02/three_views.png)可核查完整空间关系。固定 9 mm 点集的精扫→FAST 18 mm 内比例：旧初值 0.329、重配初值 0.733、重配 GICP 0.809；这些不是独立精度。GICP 后假设六点 RMSE 增至 24.67 mm，不能只因表面距离更近就采用其矩阵。

用户指出仅看局部配准选区无法判断正反，要求看整体。已补导出[重配初值＋完整 FAST 地图 PCD](../../../outputs/cave_geometry/orientation_correction/20261026_reselected_full_map_a01/reassigned_initial__full_FAST_map_overlay_colored.pcd)和[重配 GICP＋完整 FAST 地图 PCD](../../../outputs/cave_geometry/orientation_correction/20261026_reselected_full_map_a01/reassigned_gicp__full_FAST_map_overlay_colored.pcd)。每份含 FAST 全图 1,052,715 点（橙色）与完整精扫 3,254,949 点（青色），均为 FAST 地图米制坐标。用户已用整体石壁确认两份朝向；FAST 鼻部细节不作为约束。局部 PCD 随后删除，仅剖面数值和图片保留诊断。

当前判断：已得到剖面起伏方向一致的**候选**，物理正面与重配点对尚未经用户核实；两套新矩阵均未采用为可靠位姿，未做粗点替换。照片显示佛像面向观者，但缺少照片到 FAST 坐标的外参，不能独立确定墙外的轴符号。数据仅有现有两次非独立扫描，暂无独立真值。

复查数值与矩阵：[拟合和刚体验证](../../../outputs/cave_geometry/orientation_correction/20261026_reselected_lr_hypothesis_a02/matrices_and_fit.json)、[有符号起伏统计](../../../outputs/cave_geometry/orientation_correction/20261026_reselected_lr_hypothesis_a02/signed_relief.json)、[GICP 参数与状态](../../../outputs/cave_geometry/orientation_correction/20261026_reselected_lr_hypothesis_a02/gicp_diagnostic.json)、[历史 PCD 清单](../../../outputs/cave_geometry/orientation_correction/20261026_reselected_lr_hypothesis_a02/pcd_exports.json)、[运行/输入哈希/源码状态](../../../outputs/cave_geometry/orientation_correction/20261026_reselected_lr_hypothesis_a02/run.json)。输入哈希前后一致；原导出曾通过点数、FAST 母地图原始行与抽样变换坐标核验（float32 量化误差约 1.2e-7 m）。首次 a01 导出误将 FAST 母地图原始行写为区内序号；a02 修正重跑。两次局部 PCD 后均已退役，数值和失败记录保留。

完整地图补导出的[清单与输入追溯](../../../outputs/cave_geometry/orientation_correction/20261026_reselected_full_map_a01/export_manifest.json)经回读核验：每份 4,307,664 点，FAST 全图原始行/坐标及精扫抽样变换坐标一致，哈希与输入复核通过；只逐点叠加，没有替换粗点或重新配准。整图可检验相对墙面的朝向，但候选位姿仍是由局部数据拟合后外推到完整精扫，不因整图导出而获得独立精度验证。
