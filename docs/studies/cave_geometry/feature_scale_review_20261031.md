# 特征尺度与邻域上下文：专项复核

2026-10-31。来源：本轮用户明确要求固定点集、18 mm法向、匹配策略和求解设置，复核27/72 mm相对45 mm；文件核验确认既有step55已完成这两个案例。因此没有重跑求解，也没有增加上下文实验。本轮新增step57只读复核及逐点邻域分组，不将技术核验或AI解释写成用户科学确认。

## 输入与单因素边界

输入为人工限定的FAST候选原始4,490点及完整INSPIRE精扫，沿用冻结的9 mm代表点：FAST 2,170点、INSPIRE 2,419点。完整FAST原图1,052,715点仅用于邻域支持诊断，没有成为本次FPFH或配准目标。原始INSPIRE毫米已按原点转米；变换方向为已转米INSPIRE→FAST原地图，无缩放、无镜像；没有位姿的结果仍为null。

基线：[step53运行](../../../outputs/cave_geometry/by_step/step53_run_normal_sign_baseline/20261031_112724_27f33656/)。对照：[step55运行](../../../outputs/cave_geometry/by_step/step55_run_failure_diagnosis/20261031_215331_8821fc0c/)中的`radius27`、`radius72`。固定四个符号分支pp/pm/mp/mm、种子42/43/44、点序、线程数1、XYZ、原始行、法向及协方差、法向18 mm/max_nn30、FPFH max_nn100、匹配策略（原生互配不足时单向回退）、RANSAC四次抽样/13.5 mm/边长比0.9/10万次/置信度0.999及GICP 18 mm/100次设置。唯一自变量是FPFH半径；描述子和实际匹配对随之变化是下游结果，不是额外调参。没有与严格互配或提高预算案例混用。

三个半径的局部依赖上界`2r+18 mm`分别为72/108/162 mm，只适用于固定代表点图，不是原始输入端到端留出证明。有效配置和依赖边界已逐分支保存于[复核配置](../../../outputs/cave_geometry/by_step/step57_review_feature_scale/20261031_222613_57ad3ee4/effective_configurations.json)，原FPFH数组及实际匹配在各step53/55分支`shared_features.npz`，复核通过绑定哈希引用它们，没有改写。

## 实际命令与产物

历史真实step55命令没有`--cases`，运行了全部六案；本任务只取其中两个半径案例。不能将原72次全部归为本任务，或把下列命令改写为历史上已带`--cases radius27 radius72`：

```powershell
.venv/Scripts/python.exe scripts/studies/cave_geometry/step55_run_failure_diagnosis.py --parent-run outputs/cave_geometry/by_step/step53_run_normal_sign_baseline/20261031_112724_27f33656 --authorization-text "根据上面的分析一个个排查，并给我对应的任务提示词" --new-run
```

本轮实际执行：

```powershell
.venv/Scripts/python.exe -B scripts/studies/cave_geometry/step57_review_feature_scale.py --run outputs/cave_geometry/by_step/step55_run_failure_diagnosis/20261031_215331_8821fc0c --new-run
```

新产物统一位于[step57独立运行](../../../outputs/cave_geometry/by_step/step57_review_feature_scale/20261031_222613_57ad3ee4/)：

- [完整36行结果及分组表](../../../outputs/cave_geometry/by_step/step57_review_feature_scale/20261031_222613_57ad3ee4/report.md)、[CSV](../../../outputs/cave_geometry/by_step/step57_review_feature_scale/20261031_222613_57ad3ee4/results.csv)、[全部矩阵、完整双向距离分位数、分阶段耗时与逐次命令](../../../outputs/cave_geometry/by_step/step57_review_feature_scale/20261031_222613_57ad3ee4/all_results.json)。失败及跳过也保留。
- [邻域与分组统计](../../../outputs/cave_geometry/by_step/step57_review_feature_scale/20261031_222613_57ad3ee4/support_groups.json)、[逐点计数、分组掩码、原始行与最近被排除点距离](../../../outputs/cave_geometry/by_step/step57_review_feature_scale/20261031_222613_57ad3ee4/point_support_and_groups.npz)。
- [技术核验](../../../outputs/cave_geometry/by_step/step57_review_feature_scale/20261031_222613_57ad3ee4/verification.json)、[输入哈希](../../../outputs/cave_geometry/by_step/step57_review_feature_scale/20261031_222613_57ad3ee4/input_bindings.json)、[源码/环境状态](../../../outputs/cave_geometry/by_step/step57_review_feature_scale/20261031_222613_57ad3ee4/code_state.json)、[实际命令](../../../outputs/cave_geometry/by_step/step57_review_feature_scale/20261031_222613_57ad3ee4/attempt.json)、[耗时](../../../outputs/cave_geometry/by_step/step57_review_feature_scale/20261031_222613_57ad3ee4/completion.json)。源码为HEAD `1d98fbe8aa8f86e1bfcccd048d8f403a8f0e7634`加既有未提交修改，非干净版本；保存本轮源码快照。

成功复核耗时10.083 s，包含特征重现、哈希及邻域统计，未运行RANSAC/GICP。历史特征时间在各`shared_features.json`；逐次RANSAC/GICP及含进程启动耗时在新JSON中，复用的预处理不能算作零成本。原完整72次面板315.053 s不是两个半径的独占耗时。

失败记录：首次普通权限调用在创建目录前遇WinError 5，无结果目录；经执行权限复核后首次运行因旧step53采用`process_wall_seconds`而step55采用`wall_seconds`触发KeyError，[失败包](../../../outputs/cave_geometry/by_step/step57_review_feature_scale/20261031_222537_df0a7848/)完整保留。兼容两种历史字段后创建新目录成功，未覆盖失败或历史结果。一次临时输入读取检查因默认GBK解码失败，显式UTF-8后通过；pytest不可用，改用项目现有unittest执行4项测试通过，无安装依赖。

## 观察事实

| 半径 | 返回粗位姿/GICP | 成功返回的分支与种子 | 精→粗18 mm比例 | 粗→精18 mm比例 | 拟合RMSE |
|---|---:|---|---|---|---|
| 45 mm基线 | 0/12 | 无 | 无 | 无 | 无 |
| 27 mm | 6/12 | pp/mm seed43；pm/mp seed42、43 | 44.357%–64.655% | 49.631%–75.069% | 8.002–8.549 mm |
| 72 mm | 0/12 | 无 | 无 | 无 | 无 |

全部分支仍实际采用2,419对单向回退匹配；严格互配数依同号/异号分别为27 mm的119/114、45 mm的119/130、72 mm的123/130。这些是匹配统计，不是已确认物理对应。上述比例及RMSE是固定求解点上的内部拟合量，不能评价绝对精度；36次也不是独立复测。

裁剪分组使用可复查的实测定义：在半径内存在被裁剪排除的FAST原图点为“附近”，否则为“内部”。这不是到精确几何裁剪边界的距离；“内部”不表示未采样区域完整。先逐点核验原始裁剪与原图行一致，再比较相同原始密度的全图/裁剪邻居。

| 半径 | 附近/内部代表点数 | 原始裁剪与原图的含义 |
|---|---:|---|
| 27 mm | 671 / 1,499 | 671点半径内有实测邻居被裁剪排除 |
| 45 mm | 1,107 / 1,063 | 同上 |
| 72 mm | 1,613 / 557 | 同上 |
| 108 mm依赖上界 | 2,027 / 143 | 仅观察上界内原始支持损失，非实际FPFH依赖被截断证明 |
| 162 mm依赖上界 | 2,170 / 0 | 同上 |

统计同时保留18 mm法向尺度及各组未截断支持分位数、原始损失比例、细侧支持；不混用原图与代表点密度。27 mm时两侧实际hybrid邻域均未达100点上限；45 mm精/粗分别1,695/1,864点达上限，72 mm为2,397/2,170点。因此名义半径上界不等于每个特征实际用满该范围。Open3D实际支持和未截断原始计数分别保存，均含自身。

技术核验：689项绑定文件哈希复核通过；本轮47项产物另行重算哈希通过；12组（3半径×4分支）FPFH逐元素精确重现，匹配数组和匹配元数据重现；固定几何、协方差与单因素配置通过；18 mm实际邻域支持与保存法向估计计数一致。36次结果逐次检查刚体合法性、空值、对应索引、双向门限计数/RMSE，并重算全部可用粗/细化位姿的完整距离分位数及比例。4项既有针对性测试通过。

## 解释假设与缺失信息

**解释假设（AI判断）：**尺度会影响描述子与本次返回情况，但27 mm的少量返回尚未形成定位成功证据。原始裁剪确实排除了部分实测支持；其对现有FPFH的影响可能受代表点选择、100点上限及两级邻域传播共同影响，不能仅由原始损失计数确认因果。原始全图与代表点点数差还含降采样，不能称为裁剪效应。

**缺失信息：**半径对照不能排除上下文不一致；没有固定半径并仅扩展上下文的独立实验，没有可靠逐点共同覆盖、独立位姿真值、严格留出和独立重复采集。需要检验上下文时另立仅改变上下文的实验，不能同时改半径，也不能直接复用历史人工候选为真值。本轮没有读取人工位姿；历史求解后人工比较仅为[原面板的事后诊断](failure_diagnosis_20261031.md)，不参与自动求解、参数或分支选择。未做全图自动搜索和粗点替换。
