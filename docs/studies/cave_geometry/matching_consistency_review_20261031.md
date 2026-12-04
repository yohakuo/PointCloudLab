# 特征匹配与几何自洽性：既有结果复核

2026-10-31。本轮用户明确要求先查完成状态，复核严格互配对照及原生采样边界；已确认任务在既有72次面板中完成，因此没有重跑 step55，也没有新加不同点或非退化检查器。下面是文件核验结果，不是用户对科学结论的确认。

## 输入范围与唯一变量

基线为[step53](../../../outputs/cave_geometry/by_step/step53_run_normal_sign_baseline/20261031_112724_27f33656/)，对照取[既有step55](../../../outputs/cave_geometry/by_step/step55_run_failure_diagnosis/20261031_215331_8821fc0c/)的 `strict_mutual` 子集，其余60次只随step56重验，不构成本任务的新对照。

人工选定 FAST 候选工作区与完整 INSPIRE 精扫的固定9 mm代表点：FAST 2,170点、INSPIRE 2,419点。评价和全云最近邻中的“全云”均指这些求解点集，不是完整南壁原始地图。变换为已转米 INSPIRE→FAST 原地图，无缩放、无镜像。人工选区是实验条件；自动求解不读人工点对或位姿。

四符号分支 pp/pm/mp/mm，种子42/43/44、单线程、点序、XYZ、法向及协方差、18 mm法向邻域、45 mm FPFH、13.5 mm粗门限、四次采样、边长比0.9、10万次预算、0.999置信度和18 mm GICP配置均固定。复核直接比较两侧FPFH数组及完整求解配方，相同；对照匹配逐项等于重新计算的严格互为最近邻。

唯一改变因素是匹配策略：原生互配不足时退回2,419个单向匹配，改为仅保留严格互配，禁止回退。同号119对、异号130对。历史 effective_recipe 中库回退说明未重写，实际行为由 case.json、strict_only、fallback=false、匹配数组及求解命令联合说明；不把文字配方视作严格分支仍会回退。

## 实际命令与产物

历史 step55 的真实命令（未带 `--cases`，因此运行了全部六案）：

```powershell
.venv/Scripts/python.exe scripts/studies/cave_geometry/step55_run_failure_diagnosis.py --parent-run outputs/cave_geometry/by_step/step53_run_normal_sign_baseline/20261031_112724_27f33656 --authorization-text "根据上面的分析一个个排查，并给我对应的任务提示词" --new-run
```

本轮实际只执行报告与技术复核：

```powershell
.venv/Scripts/python.exe -B scripts/studies/cave_geometry/step56_report_failure_diagnosis.py --run outputs/cave_geometry/by_step/step55_run_failure_diagnosis/20261031_215331_8821fc0c --manual-run outputs/cave_geometry/by_step/step40_run_manual_pose_diagnosis/20261027_162822_58158a72 --new-run
```

新报告目录：[20261031_221540_9ce45c02](../../../outputs/cave_geometry/by_step/step56_report_failure_diagnosis/20261031_221540_9ce45c02/)。由现用step56生成，新增核验逻辑在共享模块 `cave_failure_diagnosis.py`，没有修改求解函数或原历史记录。

- [本任务完整12行结果表](../../../outputs/cave_geometry/by_step/step56_report_failure_diagnosis/20261031_221540_9ce45c02/matching_review.md)：全部分支/种子的特征支持、空间近邻、双向18 mm覆盖及p50/p95。
- [24次基线/对照全部矩阵与完整分位数](../../../outputs/cave_geometry/by_step/step56_report_failure_diagnosis/20261031_221540_9ce45c02/matching_all_results.json)：粗、细化及空值全部保留。
- [逐次命令、耗时、RANSAC验证日志摘要及粗细化稳定性](../../../outputs/cave_geometry/by_step/step56_report_failure_diagnosis/20261031_221540_9ce45c02/matching_review.json)。原始完整日志在原step53/55各 `seed_*/worker.log`，完整求解命令在 `process.json`。
- [原生规则模拟](../../../outputs/cave_geometry/by_step/step56_report_failure_diagnosis/20261031_221540_9ce45c02/native_sampling_diagnostic.json)、[原四点必要条件模拟](../../../outputs/cave_geometry/by_step/step55_run_failure_diagnosis/20261031_215331_8821fc0c/matching_geometry.json)、[粗位姿特征支持](../../../outputs/cave_geometry/by_step/step56_report_failure_diagnosis/20261031_221540_9ce45c02/coarse_feature_support.json)。
- [技术核验](../../../outputs/cave_geometry/by_step/step56_report_failure_diagnosis/20261031_221540_9ce45c02/verification.json)、[源码/环境身份](../../../outputs/cave_geometry/by_step/step56_report_failure_diagnosis/20261031_221540_9ce45c02/code_state.json)、[本轮命令](../../../outputs/cave_geometry/by_step/step56_report_failure_diagnosis/20261031_221540_9ce45c02/attempt.json)、[耗时](../../../outputs/cave_geometry/by_step/step56_report_failure_diagnosis/20261031_221540_9ce45c02/completion.json)。输入哈希经旧运行 input_bindings.json追溯至step53及原始输入，未覆盖旧产物。

首次普通权限报告调用在新目录创建前遇到 WinError 5，未启动求解、未产生结果目录；同一只读复核命令经执行权限复核后成功。成功报告耗时16.054 s；原72次面板耗时315.053 s，不能把它全部归入严格互配12次。分次RANSAC/GICP与含进程启动耗时见JSON；此前预处理和特征成本属于复用历史计算。

## 观察事实

原单向回退基线12/12无粗位姿，GICP跳过，矩阵保持null。严格互配12/12返回粗位姿并进入GICP，但同号细化种子间最大旋转差175.535°、固定参考点位移104.455 mm；异号178.943°、68.686 mm。粗位姿对应最大旋转差167.821°/168.779°。参考点为固定INSPIRE求解点均值，平移向量差与参考点位移在JSON中分开记录，均不是绝对精度。

严格分支按种子42/43/44，粗位姿支持输入特征对数：pp/mm为3/2/5，pm/mp为3/3/4；相应全云空间最近邻为795/1422/883和1171/1001/1333。原生最终粗候选按全云fitness/RMSE选择，不是按输入特征对支持数选择。若按粗fitness看，本面板最高为pp/mm seed43：仅支持2/119对特征匹配，却返回1422对全云近邻。若按细化精→粗18 mm覆盖看，最高为pm/mp seed42（80.94%，粗→精95.76%），其粗位姿支持3/130对。这里说明排序口径，不指定真实位置优胜者。

RANSAC验证日志：pp/mm三种子分别进入3/9/12次昂贵全云验证；pm/mp为8/10/15次。验证次数不是迭代次数，也不是四对不同点通过的次数。日志未保存实际采样索引。

| 证据层次 | 已核验内容 | 不能推出 |
|---|---|---|
| 四对不同点的相容性 | 六条正边同时满足0.9比例必要条件；严格模拟pp/mm为0、pm/mp为1组/10万组 | 不证明非共线、非退化或正确位姿；0也不证明全部组合无解 |
| 原生规则的模拟必要条件 | 原生允许零边；相同模拟种子55001，严格pp/mm通过7组，全部含重复；pm/mp通过19组，其中18组含重复、1组四对不同 | NumPy模拟不复现原生随机流，也没执行完整刚体/距离检查 |
| 原生实际采样组 | 原生API/旧日志未保存，保持未知 | 不能断言某个最佳候选抽了哪些点、或全部不稳定性由重复抽样造成 |
| 全云最近邻数量 | 候选变换后，对固定完整求解云做空间最近邻统计 | 不是输入特征匹配内点数，也不是独立物理对应数 |

原单向匹配的同号/异号必要条件模拟分别0/1组；原生规则模拟也为0/1组，均只是有限模拟。没有穷举所有四点组合。

原生实现核验：[Open3D v0.19.0 Registration.cpp](https://github.com/isl-org/Open3D/blob/v0.19.0/cpp/open3d/pipelines/registration/Registration.cpp#L175)对每次抽样独立取匹配行，允许重复；单向匹配还可有不同源索引共享目标索引。严格互配的匹配表本身源/目标均唯一，但有放回采样仍会重复抽同一对。[边长检查器](https://github.com/isl-org/Open3D/blob/v0.19.0/cpp/open3d/pipelines/registration/CorrespondenceChecker.cpp#L16)不拒绝两侧同时为零的边。源码标签与运行环境均为0.19.0；未对本机二进制进行反编译或采样插桩。

## 技术核验

旧step56的53项产物、新step56的58项产物独立重算哈希均通过；新step56验证原step55的484项产物和205项绑定输入，逐次核查全部72次矩阵合法性、双向门限计数及RMSE。针对本任务另复核24次结果、严格匹配数组、FPFH相同、完整配置相同，并重算所有可用粗/细化位姿的双向完整分位数、比例与RMSE。4项现有针对性单元测试通过；严格互配seed42四分支三视图目视检查完成，未用展示种子代替全部结果。

源码状态为HEAD `1d98fbe8aa8f86e1bfcccd048d8f403a8f0e7634`加未提交修改，非干净版本。历史源码与本轮报告源码分别快照保存；没有改写旧运行源码身份。

## 解释假设与缺失信息

**解释假设（AI判断）：**严格筛选提高返回率，但剩余稀疏特征约束、重复采样风险和几何歧义可能影响可靠性。现有结果不能把三者的因果贡献分开，不能凭低残差或返回候选认定定位成功。

**缺失信息：**原生实际采样组、独立真值、严格留出结构和独立复测；均不能由模拟、多种子或人工候选补齐。人工矩阵只在求解后报告中作诊断，没有用于分支选择或初始化。本任务已复核完成；不同点/非退化检查器仍是尚未执行的新单因素实验，需独立登记配置、判断标准与产物，不能回填原基线。
