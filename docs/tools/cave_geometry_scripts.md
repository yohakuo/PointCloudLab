# 洞窟几何脚本清单

更新：2026-11-01。研究进度见[研究档案](../research_brief.md)，命令和输入约束见[运行指南](run_guide.md)。下列序号表示现有流程依赖，不是重跑指令。专项复核和[综合分析](../studies/cave_geometry/report_synthesis_20261101.md)已交付，用户已取消逐步核实等待。当前[采样唯一性修订](../research_plan.md#2026-11-01-稳健粗初值的方法修订文件已同步尚未实现或试跑)仅完成文件同步，现有入口尚不实现该能力；实现后再登记新步骤，不提前列出不存在的脚本。

**当前依赖核查：**`step10–31` 不再导入 P1 预览或旧选点页面脚本；通用记录函数和当前二维页面模板分别在 `src/pointcloud_registration/cave_workflow_common.py`、`src/pointcloud_registration/cave_manual_picker_page.py`。用户选区与数据包的同哈希副本归档在 `data/annotations/cave_lower_right/reselected_input_20261026/`，`step10` 缺少旧预览 PNG 时可从原始地图绘制中性参考图。`step20/21` 不再要求旧候选输入，`step21` 从原始地图和用户选区重算当前[工作点集](../../outputs/cave_geometry/by_step/step20_prepare_worksets/20261027_112020_d4a97c13)的成员。旧二维页面目录已清理，归档点对、接收凭据、技术核验和冻结配置仍在；新第 30 步可导入这些点对，第 40 步从新第 30 步目录读取。正式 step10–40 输出已补全，现存交付见[第二阶段文件核查](../studies/cave_geometry/reselected_stage2_revision_20261027.md#2026-10-30-当前文件核查)。

新运行用 `--new-run` 将输出按相同的脚本名归入 `outputs/cave_geometry/by_step/`，也可显式指定全新 `--output-dir`；旧目录与现用步骤的对应关系见[历史输出索引](../../outputs/cave_geometry/by_step/INDEX.md)。

## 当前新选区流程

在现用脚本名下手工重建各步输出时，使用[运行指南中的 step10–40 手工复跑命令](run_guide.md)；第 30 步把旧页面提交的六对点按原哈希导入新目录，第 40 步从该目录读取，来源仍标记为旧页面提交。

已有用户导出的选区 JSON 和对应重选数据包时，从第 10 步开始；每个 `verify` 只检查技术一致性，不确认实物对应。每步使用独立新输出目录，不覆盖已保存的结果。

| 顺序 | 目的 | 脚本 | 前提或产物 |
| --- | --- | --- | --- |
| 10 | 应用用户选区 | `step10_apply_region_selection.py` | 需要用户选区 JSON 与对应数据包；导出 FAST 候选及原始行 |
| 11 | 核验选区 | `step11_verify_region_selection.py` | 核对候选成员、原始字段和输入绑定 |
| 20 | 准备工作点集 | `step20_prepare_worksets.py` | 需要已核实的目标区域及配置草案；准备粗细工作副本、代表点、法向和协方差 |
| 21 | 核验工作点集 | `step21_verify_worksets.py` | 核对单位、原始行、属性及邻域 |
| 30 | 生成二维人工选点页 | `step30_prepare_manual_points_2d.py` | 需要用户采用该版配置；可用 `--import-pairs` 逐字节导入并核验旧页面提交点对，保存真实来源 |
| 31 | 核验点目录 | `step31_verify_point_catalog.py` | 核对页面点的来源及冻结范围；不判断人工点对是否正确 |
| 40 | 人工初值与 GICP 诊断 | `step40_run_manual_pose_diagnosis.py` | 必填已核验的 `--workset-dir` 与含导入点对的 `--picker-run`；`--check` 只核验绑定，实际运行使用左右重配假设并输出两份整体叠加 PCD |
| 50 | 三次自动配准基线 | `step50_run_automatic_baseline.py` | 冻结配置、工作点集与 step21 技术核验；不读取人工点对或位姿，三种子共用特征，保存失败与超时 |
| 51 | 自动基线技术核验与交付材料 | `step51_verify_automatic_baseline.py` | 全部自动求解结束后读取 step50；人工矩阵仅在此作诊断，不作真值或求解输入 |
| 52 | 法向来源与一致性核查 | `step52_inspect_normal_lineage.py` | 绑定既有 step50 与人工候选，核查原生/求解/导出法向；真实数据只诊断，合成数据验证符号行为，不求解新位姿 |
| 53 | 四种全局法向符号基线 | `step53_run_normal_sign_baseline.py` | 原冻结配置与核查目录绑定；四分支×三种子，仅改变法向符号，保留全部失败 |
| 54 | 四分支技术核验与报告 | `step54_verify_normal_sign_baseline.py` | 核验全部派生数组和非符号配置，全部求解结束后才读人工矩阵作事后诊断 |
| 55 | 单因素失败诊断 | `step55_run_failure_diagnosis.py` | 绑定step53，可按 `--cases` 分别检查严格互配、两个特征半径、预算及两个检查门限；保存全部尝试和原生日志 |
| 56 | 单因素报告与核验 | `step56_report_failure_diagnosis.py` | 检查全部粗细化指标、种子稳定性、抽样/特征支持与裁剪邻域；求解结束后才比较人工候选 |
| 57 | 特征尺度与邻域上下文复核 | `step57_review_feature_scale.py` | 只读step53/55既有27/45/72 mm结果，重现特征及匹配、保存逐点支持和观测裁剪附近/内部分组，不求解位姿或读取人工候选 |
| 58 | 局部法向与几何歧义复核 | `step58_review_local_geometry.py` | 绑定step52/57/55，关联局部标记与支持分组；两人工候选仅在求解后诊断，无新增求解 |

当前没有与第 40 步输出格式匹配的独立 `41` 核验脚本。现有整体 PCD 的逐点核验记录见[第二阶段修订结果](../studies/cave_geometry/reselected_stage2_revision_20261027.md)；它不提供独立位姿真值。

## 独立评估与共享依赖

| 类别 | 路径 | 使用边界 |
| --- | --- | --- |
| 跨源质量评分（CorAl MVP） | `scripts/studies/cave_geometry/evaluate_coral_mvp.py`、`src/pointcloud_registration/coral_quality.py` | 独立零侵入配准质量评估实验，输出至 `outputs/cave_geometry/by_step/evaluate_coral_mvp/<run_id>/` |
| 基础原语与工作流共享模块 | `src/pointcloud_registration/{units,transforms,io_utils,cave_pcd_export,cave_workflow_common}.py` | 提供单位换算、刚体校验、二进制点云读写、哈希绑定、输出目录解析与源码快照 |
| 阶段 1–2 下沉模块与前端资源 | `src/pointcloud_registration/{cave_relocation,cave_preexperiment,cave_configuration,cave_worksets,cave_manual_picker_page,cave_manual_catalog,cave_manual_initialization,cave_pose_comparison,cave_manual_diagnosis}.py`、`scripts/studies/cave_geometry/assets/` | `step10–step40` 均为薄壳 CLI，核心逻辑集中在对应共享模块；前端 2D 选点页仅保留 3 份现用 `.js` |
| 阶段 3 自动基线与诊断模块 | `src/pointcloud_registration/{cave_automatic_baseline,cave_automatic_report,cave_normal_audit,cave_normal_branches,cave_failure_diagnosis,cave_feature_scale_review,cave_local_geometry_review}.py` | `step50–step58` 薄壳 CLI 对应的共享实现 |
