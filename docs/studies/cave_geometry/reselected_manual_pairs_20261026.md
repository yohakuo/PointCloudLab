# 新选区人工点对接收与旧结果清理

日期：2026-10-26。用户提交新二维选点 JSON，并明确要求保存到项目、删除上次选错的数据及错误实验结果，然后告知下一步。本次只接收、核验、清理；未运行新人工初值或 GICP。

## 新点对

- [用户 JSON 原样副本](../../../data/annotations/cave_lower_right/manual_pairs/20261026_reselected_v1/cave_manual_pairs_1793018490630.json)、[来源和 SHA-256](../../../data/annotations/cave_lower_right/manual_pairs/20261026_reselected_v1/receipt.json)、[技术核验](../../../data/annotations/cave_lower_right/manual_pairs/20261026_reselected_v1/technical_validation.json)；桌面原件未改。
- 绑定 `20261026_reselected_2d_v2` 点目录与冻结配置，6 对完整，4 对 medium、2 对 low；无人工提供的变换。原始输入和预处理产物哈希、两侧原始行及坐标、FAST 母地图行一致。点集在数值上不共线。
- 仅作算术诊断的等权刚体拟合点对 RMSE 约 9.80 mm，最大成对距离不一致约 20.23 mm；这不证明对应正确、定位精度或 GICP 可行。未保存或发布任何新变换矩阵。
- 点对说明多次使用“边框”；用户随后明确回答指两侧均实测的佛龛/造像实物边缘，并要求继续第二阶段。记录此对象层级的用户判断；不将它升级为逐点对应正确或配准成功。人工裁剪边界仍不能用作物理对应。

## 旧数据和错误实验结果清理

按用户本轮明确要求，删除旧 5 对点的项目归档、旧 GICP 诊断及其核验、旧 PCD 导出及其核验，共 5 个目录。精确绝对路径、删除前文件数和字节数见[清理记录](../../../data/annotations/cave_lower_right/manual_pairs/20261026_reselected_v1/superseded_cleanup.json)。旧结果已不可打开或用于 PPT；原始 FAST/INSPIRE、用户新框选的 4,490 点和新点对仍在；新配置工作点集及旧二维页面/配置草案此后由用户删除。当前新二维选点页仍在。

## 下一步

用户已明确“边框”为两侧实测实物结构，授权继续第二阶段。原顺序六点诊断曾被用户指出朝向错误，其脚本与输出已退役；现用左右重配结果及位置判断见[第二阶段记录](reselected_stage2_revision_20261027.md)，当前研究状态以[研究档案](../../research_brief.md)为准。
