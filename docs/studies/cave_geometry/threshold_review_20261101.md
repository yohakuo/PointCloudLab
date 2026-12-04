# 距离与边长检查门限专项复核

2026-11-01。来源：本轮用户明确要求先查完成状态、固定其他设置并分别测试门限。文件核验确认两案已在2026-10-31完成；本轮只复核并扩展step56报告函数，未改求解函数、未重跑或覆盖旧结果。解释为AI判断，不是用户确认位姿。

## 输入与唯一改变因素

基线：[step53/20261031_112724_27f33656](../../../outputs/cave_geometry/by_step/step53_run_normal_sign_baseline/20261031_112724_27f33656/)。对照：[step55/20261031_215331_8821fc0c](../../../outputs/cave_geometry/by_step/step55_run_failure_diagnosis/20261031_215331_8821fc0c/)的distance27、edge80。基线12次、每案12次，共36次，其余面板不作为门限对照。

输入为人工选定FAST候选区及完整INSPIRE精扫的固定9 mm代表点，FAST2170、INSPIRE2419；工作点集step20/20261027_124802。原始输入哈希由step55/input_bindings.json和step53绑定记录追溯。双向近邻分母分别2419/2170，是参与求解的代表点，不是完整南壁或独立留出。INSPIRE仅毫米转米，变换为已转米INSPIRE→FAST原地图，无缩放、无镜像，未知位姿null。

pp/pm/mp/mm为(FAST,INSPIRE)的(+,+)/(+,−)/(−,+)/(−,−)，每分支42/43/44、单线程、同点序。各分支内distance27只改距离13.5→27 mm且边长比0.9；edge80只改边长比0.9→0.8且距离13.5 mm。prepared目录绑定相同，XYZ、原始行、法向与GICP协方差不变；法向18 mm、FPFH45 mm/100点上限，特征及2419对实际匹配数组逐元素相同，原互配不足时单向回退不变。四次采样、10万预算上限、0.999置信度、检查器类型固定。GICP始终18 mm/100次上限/相对fitness及RMSE阈值1e-6，评价固定9/18/36 mm。两因素未叠加。

自动求解标记manual_pairs_or_poses_read均false；本专项函数不读取人工资料。公共step56在全部求解后单独读取人工候选作诊断，不反馈初始化、分支或参数选择，人工候选不是真值。

## 实际命令与交付

历史step53完整实际命令见[基线attempt.json](../../../outputs/cave_geometry/by_step/step53_run_normal_sign_baseline/20261031_112724_27f33656/attempt.json)。历史step55实际运行六案，没有带--cases，命令为：

```powershell
.venv/Scripts/python.exe scripts/studies/cave_geometry/step55_run_failure_diagnosis.py --parent-run outputs/cave_geometry/by_step/step53_run_normal_sign_baseline/20261031_112724_27f33656 --authorization-text "根据上面的分析一个个排查，并给我对应的任务提示词" --new-run
```

现用step55支持`--cases distance27 edge80`，因已完成而未执行。本轮实际执行：

```powershell
.venv/Scripts/python.exe -B scripts/studies/cave_geometry/step56_report_failure_diagnosis.py --run outputs/cave_geometry/by_step/step55_run_failure_diagnosis/20261031_215331_8821fc0c --manual-run outputs/cave_geometry/by_step/step40_run_manual_pose_diagnosis/20261027_162822_58158a72 --new-run
.venv/Scripts/python.exe -B -m unittest discover -s tests -p test_cave_failure_diagnosis.py
```

新目录：[step56/20261101_182626_8c11169b](../../../outputs/cave_geometry/by_step/step56_report_failure_diagnosis/20261101_182626_8c11169b/)。

- [全部36次主表](../../../outputs/cave_geometry/by_step/step56_report_failure_diagnosis/20261101_182626_8c11169b/threshold_review.md)、[CSV](../../../outputs/cave_geometry/by_step/step56_report_failure_diagnosis/20261101_182626_8c11169b/threshold_results.csv)：保留全部成功、失败、耗时和18 mm指标。
- [全量固定指标CSV](../../../outputs/cave_geometry/by_step/step56_report_failure_diagnosis/20261101_182626_8c11169b/threshold_fixed_metrics.csv)：14个可用候选×粗/细化×双向×3门限，共168行，包含分母、计数、比例、门限内RMSE及未截断分位数。无位姿者不编造指标，状态在36行主表。
- [全部矩阵与失败JSON](../../../outputs/cave_geometry/by_step/step56_report_failure_diagnosis/20261101_182626_8c11169b/threshold_all_results.json)：36次结果、实际子进程命令/退出状态、日志摘要、原日志路径与耗时；未知位姿null，原生单位矩阵仅留诊断字段。
- [控制变量/哈希/稳定性JSON](../../../outputs/cave_geometry/by_step/step56_report_failure_diagnosis/20261101_182626_8c11169b/threshold_review.json)：完整配置、prepared哈希、FPFH/匹配相等检查、全部粗细化种子对差异。
- 同目录attempt.json、code_state.json、git_status.txt、source_snapshot、verification.json、completion.json和artifact_manifest.json记录命令、非干净源码状态、环境、核验和耗时；历史绑定及源码未改。

## 观察事实

基线12次均失败；distance27仅pp/44与mm/44返回且二者相同，其他10次失败，每分支仅一个可用种子，不能判断三种子稳定性；edge80全部12次返回。全部种子的状态与数值见36行主表，不挑选最好结果。基线无位姿，不能计算比基线残差降低；RANSAC的27 mm内部fitness不能与13.5 mm直接比较。

distance27 pp/44精→粗9/18/36 mm覆盖经GICP从10.955/19.554/29.475%变为18.231/25.424/34.932%；粗→精从10.046/24.516/43.134%变为18.710/33.825/46.129%。这说明该候选内部拟合变化，不证明位置正确。

edge80 pm/42精→粗9/18/36 mm从59.653/80.074/91.856%变为72.592/80.860/89.996%；粗→精从49.401/87.373/99.217%变为73.594/95.576/99.447%。18 mm精→粗RMSE从8.124降至6.368 mm，但36 mm精→粗覆盖下降，不能概括为所有指标改善。全部种子及双向门限内RMSE在全量CSV中；门限内RMSE的内点集合随位姿改变。

edge80 pp/mm粗位姿种子间最大旋转差162.942°、参考点差94.818 mm，细化后179.200°/99.894 mm；pm/mp粗位姿14.862°/62.464 mm，细化后2.220°/0.991 mm。参考点是精侧求解云均值，其位移不是整个模型绝对精度。相同分支结果只属本次观察，不预设其他数据等价；三个种子不是独立复测。

历史RANSAC合计基线3.954 s、distance27 4.229 s、edge80 4.349 s；GICP分别未执行/0.633 s/1.762 s，共享预处理与特征未重算。本次公共报告23.751 s包含72次面板核验，不能全归为本专项求解成本。

## 解释假设

放宽检查可能使更多假设进入验证，支持门限影响候选返回；没有原生实际采样组，不能判断具体假设被何检查器拒绝或接受。原生四次抽样允许重复，不保证四对不同、非退化约束；本轮未增加检查器。异号候选较集中可作后续诊断线索，同号多解与部分36 mm覆盖下降需同时披露。不能据返回、内部拟合或接近人工确认真实位置，也不能认定原门限过严或越宽越好。

## 技术核验与缺失信息

逐项核对唯一配置差异、prepared身份、FPFH和全部实际匹配相等、无人工输入标记；逐次检查刚体矩阵及对应索引，独立重算全部可用粗/细化位姿的双向完整距离统计与9/18/36 mm指标。4项现有针对性测试通过。独立重算step53的119项、step55的484项、新step56的69项产物哈希全部相符，公共报告核对205项绑定输入。源码HEAD为1d98fbe8aa8f86e1bfcccd048d8f403a8f0e7634加未提交修改，未标为干净版本。

首次普通权限报告调用创建20261101_182557_762136c7时遇WinError 5，未生成目录、未启动复核或求解；同一命令经执行权限复核成功生成新目录。此为文件访问失败，不是算法失败，留此记录。

缺失真实逐点共同覆盖、独立位置/精度真值、严格留出、独立复测、实际采样组及迭代停止分支。人工候选不能补齐这些信息。整图位置核查、非退化检查器、上下文改变及最终替换未在本轮新做实验。
