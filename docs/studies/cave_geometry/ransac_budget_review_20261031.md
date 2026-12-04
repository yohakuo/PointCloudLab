# RANSAC 采样预算：既有10万／100万次对照复核

2026-10-31。来源：本轮用户明确要求先检查完成状态；文件核验确认比较已在[既有面板](failure_diagnosis_20261031.md)完成。本轮只生成新报告和复核，不重新求解，不覆盖历史结果；科学解释是AI判断，不是用户对位置或精度的确认。

## 输入范围与唯一改变因素

基线：[step53/20261031_112724_27f33656](../../../outputs/cave_geometry/by_step/step53_run_normal_sign_baseline/20261031_112724_27f33656/)。对照：[step55/20261031_215331_8821fc0c/budget1m](../../../outputs/cave_geometry/by_step/step55_run_failure_diagnosis/20261031_215331_8821fc0c/budget1m/)。本任务只比较这24次结果，step55其余60次不构成本任务的预算对照。

人工选定FAST候选区及完整INSPIRE精扫的固定9 mm代表点，FAST 2,170点、INSPIRE 2,419点；原生INSPIRE毫米仅转米，变换为已转米INSPIRE→FAST原地图，刚体无缩放、无镜像。这里“全云近邻”指固定求解点集，不是完整南壁。没有执行最终替换或完整地图搜索。

四符号分支pp/pm/mp/mm表示(FAST, INSPIRE)的(+,+)/(+,−)/(−,+)/(−,−)，每分支42/43/44、单线程。**每个符号分支内唯一改变是RANSAC `max_iteration` 100000→1000000**。四分支是预登记分层，不以人工位姿筛选分支。

复核确认点集、点序、法向和GICP协方差使用同一prepared目录，FPFH与完整实际匹配数组逐元素相同；每分支实际2,419对，原互配不足时单向回退保持不变。18 mm法向邻域、45 mm FPFH、四次采样、13.5 mm粗距离门限、0.9边长比、0.999置信度，以及18 mm门限/100次上限/相对fitness和RMSE阈值均1e-6的GICP配置全部固定。四次抽样不保证四对不同点，未新增检查器。

自动求解代码仅读取prepared几何、配方、特征与匹配；原运行记录均为`manual_pairs_or_poses_read=false`。本专项核验函数也不读取人工资料。step56公共报告在求解结束后的独立诊断支路读取人工候选，不反向用于求解、筛选或初始化；人工候选不是真值。

## 实际命令及交付

历史10万次运行命令，来自step53/attempt.json：

```powershell
.venv/Scripts/python.exe scripts/studies/cave_geometry/step53_run_normal_sign_baseline.py --workset-dir outputs/cave_geometry/by_step/step20_prepare_worksets/20261027_124802 --frozen-config outputs/cave_geometry/by_step/step30_prepare_manual_points_2d/20261027_124802/frozen_configuration.json --workset-verification outputs/cave_geometry/by_step/step21_verify_worksets/20261027_124802/verification.json --audit-run outputs/cave_geometry/by_step/step52_inspect_normal_lineage/20261030_214017_a1200098 --authorization-text "继续，可以不用每步核实， 除非需要补充信息" --new-run
```

历史100万次包含在全部六案命令中，实际未带`--cases`，来自step55/attempt.json：

```powershell
.venv/Scripts/python.exe scripts/studies/cave_geometry/step55_run_failure_diagnosis.py --parent-run outputs/cave_geometry/by_step/step53_run_normal_sign_baseline/20261031_112724_27f33656 --authorization-text "根据上面的分析一个个排查，并给我对应的任务提示词" --new-run
```

现用step55支持`--cases budget1m`单案运行；本轮没有执行该命令，因为12次对照已经完成。本轮实际报告命令：

```powershell
.venv/Scripts/python.exe -B scripts/studies/cave_geometry/step56_report_failure_diagnosis.py --run outputs/cave_geometry/by_step/step55_run_failure_diagnosis/20261031_215331_8821fc0c --manual-run outputs/cave_geometry/by_step/step40_run_manual_pose_diagnosis/20261027_162822_58158a72 --new-run
```

新报告目录：[step56/20261031_222543_9c3c82f6](../../../outputs/cave_geometry/by_step/step56_report_failure_diagnosis/20261031_222543_9c3c82f6/)。复用step56报告入口，共享模块新增`budget_review`，没有修改求解函数。

- [全部24行结果](../../../outputs/cave_geometry/by_step/step56_report_failure_diagnosis/20261031_222543_9c3c82f6/budget_review.md)、[CSV](../../../outputs/cave_geometry/by_step/step56_report_failure_diagnosis/20261031_222543_9c3c82f6/budget_results.csv)：逐次预算、状态、验证次数、RANSAC/GICP耗时、双向覆盖和拟合RMSE。
- [全部矩阵、失败、命令与日志摘要](../../../outputs/cave_geometry/by_step/step56_report_failure_diagnosis/20261031_222543_9c3c82f6/budget_all_results.json)：24次粗/细化矩阵，缺失估计保持null；库失败时的原始单位矩阵仅为诊断字段。每次原始完整日志见其result_path同目录的worker.log，进程命令及退出状态见process.json。
- [输入身份、控制变量、全部粗细化稳定性与跨分支歧义](../../../outputs/cave_geometry/by_step/step56_report_failure_diagnosis/20261031_222543_9c3c82f6/budget_review.json)。
- [技术核验](../../../outputs/cave_geometry/by_step/step56_report_failure_diagnosis/20261031_222543_9c3c82f6/verification.json)、[源码与环境身份](../../../outputs/cave_geometry/by_step/step56_report_failure_diagnosis/20261031_222543_9c3c82f6/code_state.json)、[命令](../../../outputs/cave_geometry/by_step/step56_report_failure_diagnosis/20261031_222543_9c3c82f6/attempt.json)、[完成与耗时](../../../outputs/cave_geometry/by_step/step56_report_failure_diagnosis/20261031_222543_9c3c82f6/completion.json)。历史输入哈希和配置由step55/input_bindings.json追溯至step53、step20和原始输入，不改写旧身份。

## 观察事实

10万次12/12无可用粗位姿、GICP跳过；100万次12/12返回并细化。三种子结果不是独立复测。

| 分支 | 100万次验证次数（42/43/44） | 粗位姿最大旋转差／参考点差 | GICP最大旋转差／参考点差 |
|---|---|---|---|
| pp | 4/6/1 | 178.264° / 91.868 mm | 175.934° / 152.737 mm |
| pm | 10/10/11 | 19.722° / 25.487 mm | 1.900° / 1.061 mm |
| mp | 10/10/11 | 19.722° / 25.487 mm | 1.900° / 1.061 mm |
| mm | 4/6/1 | 178.264° / 91.868 mm | 175.934° / 152.737 mm |

同号pp/mm相同、异号pm/mp相同是本次保存结果的观察，不预先宣称所有数据和随机流均等价。跨分支细化最大旋转差175.934°。异号内部集中与全部分支仍多解应同时报告；固定精侧参考点为求解云均值，不能把其1.061 mm差异当作整个模型的绝对精度。平移向量差与参考点位移分别保留在JSON中。

pm/mp细化精→粗18 mm比例80.819%–80.943%，粗→精95.576%–95.714%，拟合RMSE 6.353–6.371 mm，均为参与求解的固定点集内部指标。

验证次数来自旧worker.log的`RANSAC exits after ... validations`，是昂贵全云验证计数，**不是迭代次数或四对独立有效点组数**。10万次旧日志没有保存该行，表中None表示未知，不记为0。两组API均未暴露实际迭代次数与停止分支；0.999是配置置信度，不是场景成功率。

10万次12次RANSAC合计3.954 s、含启动进程时间合计25.508 s，GICP未执行；100万次RANSAC合计42.379 s、GICP合计1.714 s、含启动进程时间合计78.683 s。两组均复用历史预处理/特征，不重复计成本；本次公共报告耗时15.867 s，包含对整个72次面板的检查，不能全部归入预算对照的计算成本。

## 解释假设

理想条件下，若每次从固定匹配集独立有放回抽样，真实内点比例为w，且“四次全内点”足以产生有效假设，则N次至少一次全内点概率为`1-(1-w^4)^N`，目标概率p所需`ceil(log(1-p)/log(1-w^4))`（0<w,p<1）。这只是数学简化；重复点、几何退化、检查器与多解都可能使全内点组仍不可用。没有真实内点率，不给本场景代入估计，也不把人工候选相容率当w。

现有证据支持预算会影响本配置的候选返回；异号细化较集中是进一步诊断线索，不是独立位置真值。低拟合残差、扰动稳定性和唯一定位分别判断。即使100万次失败也不能证明更大预算无效；本次全部返回也不能证明预算已足够或更大预算无价值。

## 技术核验与缺失信息

step56逐次检查原72次矩阵合法性、对应数及门限指标；新增预算核验逐项比较完整配置、FPFH和实际匹配，检查全部24次结果、无人工输入标记及预算/置信度，重算所有可用粗/细化位姿的双向完整距离统计。4项现有针对性测试通过。独立重算step53的119项、step55的484项及本次step56的63项产物哈希全部相符；报告验证205项绑定输入。源码HEAD为`1d98fbe8aa8f86e1bfcccd048d8f403a8f0e7634`加未提交修改，明确非干净版本；历史与本轮源码分别快照。

首次普通权限报告调用在创建`20261031_222524_edc4e50d`前遇到WinError 5，未生成运行目录、未启动求解；同一命令经执行权限复核成功生成上述新目录，失败不归入算法失败。

缺失真实内点率、原生实际抽样组、实际迭代数和停止分支、严格留出结构、独立复测及独立位置/精度真值。人工候选仅作事后诊断，不能补齐这些信息。整图位置、不同点/非退化检查器及超过100万预算均未在本任务中新做实验。
