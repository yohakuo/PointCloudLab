# 配置与运行指南

## 当前方法修订状态（2026-11-01）

研究与任务文件已同步[稳健粗初值修订](../research_plan.md#2026-11-01-稳健粗初值的方法修订文件已同步尚未实现或试跑)。下一项是先实现并验证源/目标分别唯一的采样对照，见[执行提示词](cave_task_prompt_06_distinct_sampling.md)；当前尚无对应实现或正式命令，未启动真实实验。

现用step53/55仍是原生有放回RANSAC；`--cases strict_mutual`只修改匹配筛选，`--cases budget1m`只修改预算，均不能声称保证四对不同源/目标。新的去重能力须另建入口/派生配置，不能改写旧结果或为旧入口编造参数。比较起点复用已有budget1m目录，所有参数只在研究计划维护。后续命令待接口实现、帮助与输入检查通过后补充；本次不发布不可执行的占位命令。

下文为已经存在的入口与历史运行用法，不表示新采样方法已实现。

2026-10-31 当前状态补充：用户已取消逐步核实等待，仅缺少必要信息时询问。step55/56 的逐项排查已完成，当前结果见[第一轮诊断](../studies/cave_geometry/failure_diagnosis_20261031.md)（旧五份任务提示词索引已于 2026-12-02 瘦身清理，复核结果已全部归档）。下文旧“核实前不执行”的文字保留历史范围，不再作为本轮等待条件。

## 环境安装与统一测试（2026-12-02）

仓库通过根目录 [pyproject.toml](../../pyproject.toml) 管理 `src/pointcloud_registration/`，所有脚本与测试不再依赖 `sys.path.insert`：

```powershell
# 离线可编辑安装到现有 .venv
uv pip install --no-build-isolation --no-deps -e . --python .\.venv\Scripts\python.exe

# 全量 Python 单测（含全部 17 个现用脚本 --help 冒烟）
$env:OMP_NUM_THREADS="1"; $env:OPENBLAS_NUM_THREADS="1"; $env:MKL_NUM_THREADS="1"
.\.venv\Scripts\python.exe -m unittest discover -s tests -p "test_*.py" -v

# 2D 人工选点前端单测
node --test tests/test_manual_picker_2d.cjs tests/test_manual_picker_model.cjs
```

独立跨源 CorAl 质量评估 MVP 入口（输出至 `outputs/cave_geometry/by_step/evaluate_coral_mvp/<run_id>/`）：

```powershell
.\.venv\Scripts\python.exe -B .\scripts\studies\cave_geometry\evaluate_coral_mvp.py --help
```

## 逐项单因素排查：step55–56

本轮已实际执行完整面板72次，不需要为读结果重跑。第55步可用 `--cases` 指定一项或数项，按给定顺序运行；可选值 `strict_mutual radius27 radius72 budget1m distance27 edge80`。默认包含六项，每项沿用四分支×三种子，不把不同因素叠加。原GICP参数和原输入不变。

```powershell
.\.venv\Scripts\python.exe -B .\scripts\studies\cave_geometry\step55_run_failure_diagnosis.py `
  --parent-run .\outputs\cave_geometry\by_step\step53_run_normal_sign_baseline\20261031_112724_27f33656 `
  --authorization-text '根据上面的分析一个个排查，并给我对应的任务提示词' `
  --new-run
```

本轮目录为 `step55_run_failure_diagnosis/20261031_215331_8821fc0c`。只复核/生成报告时使用第56步，原生求解不会重跑：

```powershell
.\.venv\Scripts\python.exe -B .\scripts\studies\cave_geometry\step56_report_failure_diagnosis.py `
  --run .\outputs\cave_geometry\by_step\step55_run_failure_diagnosis\20261031_215331_8821fc0c `
  --manual-run .\outputs\cave_geometry\by_step\step40_run_manual_pose_diagnosis\20261027_162822_58158a72 `
  --new-run
```

当前报告目录为 `step56_report_failure_diagnosis/20261031_215934_6e7cab91`。所有报告新建独立目录，不覆盖旧文件；默认图固定展示seed42，全部种子的矩阵和指标另存JSON/CSV。

## 法向四分支：step53–54

第53步绑定原冻结配置、同一工作点集及已完成的法向核查，只新增显式符号分支；不修改原配置或旧目录。求解模块复用现有 RANSAC、GICP 与受限时子进程实现，不导入其他可执行脚本。

```powershell
.\.venv\Scripts\python.exe -B .\scripts\studies\cave_geometry\step53_run_normal_sign_baseline.py `
  --workset-dir .\outputs\cave_geometry\by_step\step20_prepare_worksets\20261027_124802 `
  --frozen-config .\outputs\cave_geometry\by_step\step30_prepare_manual_points_2d\20261027_124802\frozen_configuration.json `
  --workset-verification .\outputs\cave_geometry\by_step\step21_verify_worksets\20261027_124802\verification.json `
  --audit-run .\outputs\cave_geometry\by_step\step52_inspect_normal_lineage\20261030_214017_a1200098 `
  --authorization-text '继续，可以不用每步核实， 除非需要补充信息' `
  --new-run
```

每次另建目录。本轮正式结果已在 `step53_run_normal_sign_baseline/20261031_112724_27f33656`，不需要为查看结果重跑。第54步在全部求解结束后才读取人工矩阵作诊断：

```powershell
.\.venv\Scripts\python.exe -B .\scripts\studies\cave_geometry\step54_verify_normal_sign_baseline.py `
  --run .\outputs\cave_geometry\by_step\step53_run_normal_sign_baseline\20261031_112724_27f33656 `
  --manual-run .\outputs\cave_geometry\by_step\step40_run_manual_pose_diagnosis\20261027_162822_58158a72 `
  --new-run
```

当前报告目录为 `step54_verify_normal_sign_baseline/20261031_112902_12f43b2e`。矩阵空值表示没有自动估计，不能解释为单位变换或零误差。

更新：2026-12-02（仓库瘦身同步）。下列命令在 PointCloudLab 根目录的 PowerShell 中使用；阶段推进与判断依据见 [研究计划](../research_plan.md)，本页只维护共用运行命令。

**当前运行状态（2026-10-30）：**`20261027_124802` 批次已补齐 step10–40 正式输出，最新原色 PCD 与完整 FAST 地图比较图位于 `step40/20261027_162822_58158a72`。第三阶段原三次基线已执行，用户补充法向信息后已完成[法向流程第 1 步核查](../studies/cave_geometry/normal_lineage_audit_20261030.md)，当前等待该步核实；不因本页列出命令而自动授权重跑。

## 第三阶段法向核查：step52

`step52` 只核查法向输入身份、已存邻域、人工候选下的近邻法向及明确合成数据的符号行为。它不修改真实法向，不提取真实 FPFH，不求解新位姿。新目录按入口名保存，旧核查不覆盖；本轮当前交付见[核查记录](../studies/cave_geometry/normal_lineage_audit_20261030.md)。

```powershell
.\.venv\Scripts\python.exe -B .\scripts\studies\cave_geometry\step52_inspect_normal_lineage.py `
  --baseline-run .\outputs\cave_geometry\by_step\step50_run_automatic_baseline\20261030_210552_39061b59 `
  --manual-run .\outputs\cave_geometry\by_step\step40_run_manual_pose_diagnosis\20261027_162822_58158a72 `
  --authorization-text '按照上面的步骤一步步推进' `
  --new-run
```

合成验证仅证明实现行为；两侧法向近反向及局部检查标记不等于失败原因已被证实。本步核实前不执行真实符号分支。

## 第三阶段：step50–51 自动基线与核验

以下为本轮实际使用的入口用法。第 50 步仅读取冻结配置、工作点集和 step21 核验，不读取人工点对或人工位姿；单线程，三种子共用 FPFH 及实际特征匹配，各子进程限时 1,800 s。无可用粗位姿时跳过 GICP，未知变换保持空值。每次必须另建目录，不复用既有输出。

```powershell
$authorizationText = '这个结果看起来比较正常，现在开始下一阶段，进入自动配准基线'
.\.venv\Scripts\python.exe -B .\scripts\studies\cave_geometry\step50_run_automatic_baseline.py `
  --workset-dir .\outputs\cave_geometry\by_step\step20_prepare_worksets\20261027_124802 `
  --frozen-config .\outputs\cave_geometry\by_step\step30_prepare_manual_points_2d\20261027_124802\frozen_configuration.json `
  --workset-verification .\outputs\cave_geometry\by_step\step21_verify_worksets\20261027_124802\verification.json `
  --authorization-text $authorizationText `
  --check
```

真正执行时将 `--check` 改为 `--new-run`，或 `--output-dir '<by_step/step50_run_automatic_baseline 下尚不存在的独立目录>'`。本轮正式目录是 `20261030_210552_39061b59`，不是等待执行的计划。

三次求解结束后，第 51 步技术核验并生成本阶段结果表与三视图；人工结果只在此时用于诊断，不能反向用于自动初值。这个报告不启动第四阶段：

```powershell
.\.venv\Scripts\python.exe -B .\scripts\studies\cave_geometry\step51_verify_automatic_baseline.py `
  --run .\outputs\cave_geometry\by_step\step50_run_automatic_baseline\20261030_210552_39061b59 `
  --manual-diagnostic-run .\outputs\cave_geometry\by_step\step40_run_manual_pose_diagnosis\20261027_162822_58158a72 `
  --new-run
```

本轮核验与报告目录为 `by_step/step51_verify_automatic_baseline/20261030_210928_47ebeafa`。真实结果与判断边界只在[第三阶段记录](../studies/cave_geometry/automatic_baseline_20261030.md)维护。

## 新选区输出目录

现用 `stepXX_*.py` 入口在获授权执行且补齐必要输入后，可传 `--new-run` 自动新建 `outputs/cave_geometry/by_step/<脚本名去掉 .py>/<新时间戳_标识>`；也可继续用 `--output-dir '<尚不存在的目录>'` 显式指定路径，二者只能选一个。`step30` 的 `--check` 不创建输出，也不能同时传这两个选项。脚本保留拒绝覆盖的检查；路径规则不表示当前缺失的上游已恢复。

新增有序脚本的编号、输出目录与共用模块约定见[项目协作规则](../../AGENTS.md#新脚本与输出组织)；现有入口显式指定目录时也按该层级存放新结果。

[历史输出索引](../../outputs/cave_geometry/by_step/INDEX.md)按现用步骤列出旧运行目录、当时记录的脚本和状态。旧目录中的绝对路径、命令、源码快照及哈希保持原样，不能将索引映射理解为旧结果由改名后的脚本重跑生成。

## 新选区 step10–40 手工复跑命令

以下命令复用 2026-10-26 已归档的用户框选、目标核实、方法配置和六对点，逐步在现用脚本名下生成**新目录**。在项目根目录打开同一个 PowerShell 会话，先设置本轮目录名；每次复跑都重新执行本段，保留终端实际输出路径。`--output-dir` 指向尚不存在的目录，脚本会拒绝覆盖。每步查看结果并按[逐步核实约定](../../AGENTS.md#当前阶段与实验)确认后再继续；以下独立命令块不会自动推进下一步。

```powershell
Set-Location 'D:\Aproject\PointCloudLab'
$env:PYTHONUTF8 = '1'
$runTag = Get-Date -Format 'yyyyMMdd_HHmmss'
$byStep = Join-Path (Get-Location).Path 'outputs\cave_geometry\by_step'
$run10 = Join-Path $byStep "step10_apply_region_selection\$runTag"
$run11 = Join-Path $byStep "step11_verify_region_selection\$runTag"
$run20 = Join-Path $byStep "step20_prepare_worksets\$runTag"
$run21 = Join-Path $byStep "step21_verify_worksets\$runTag"
$run30 = Join-Path $byStep "step30_prepare_manual_points_2d\$runTag"
$run31 = Join-Path $byStep "step31_verify_point_catalog\$runTag"
$run40 = Join-Path $byStep "step40_run_manual_pose_diagnosis\$runTag"
```

### 第 10 步：应用已归档的用户框选

使用带原始参考图的 a03 数据包目录和它所对应的归档选区；产物是 FAST 候选及母地图原始行，暂不表示物理对应已核实。完成后检查 `$run10\completion.json`、`selection_map_review.png` 和 `new_candidate_unverified.pcd`。

```powershell
.\.venv\Scripts\python.exe -B .\scripts\studies\cave_geometry\step10_apply_region_selection.py `
  --selection .\data\annotations\cave_lower_right\reselected_input_20261026\user_selection_original.json `
  --packet-dir .\outputs\cave_geometry\coarse_relocation\20261026_reselect_a03_ui `
  --output-dir $run10
```

### 第 11 步：独立核验选区

确认 `$run11\verification.json` 的 `status` 为 `passed`；它核验原始行、字段和数据绑定，不判定目标实物。

```powershell
.\.venv\Scripts\python.exe -B .\scripts\studies\cave_geometry\step11_verify_region_selection.py `
  --run $run10 `
  --output-dir $run11
```

### 第 20 步：重建工作点集

现存目标核实 JSON 绑定用户已确认的选区和候选哈希。若第 10 步生成的候选哈希不同，本步会拒绝继续；应检查原因，不改写核实记录来绕过。查看 `$run20\report.md`、`new_worksets.png`、`configuration_proposal.json` 与 `completion.json`。

```powershell
.\.venv\Scripts\python.exe -B .\scripts\studies\cave_geometry\step20_prepare_worksets.py `
  --candidate-dir $run10 `
  --target-review .\data\annotations\cave_lower_right\target_review_20261026_v2.json `
  --recipe .\configs\methods\cave_preexperiment\configuration_v2.json `
  --output-dir $run20
```

### 第 21 步：独立核验工作点集

确认 `$run21\verification.json` 的 `status` 为 `passed`。该技术核验包括原始属性、毫米到米、点索引及法向邻域；不证明共同表面或位置正确。第一阶段的产物和不确定项按研究约定核实后，才继续第二阶段。

```powershell
.\.venv\Scripts\python.exe -B .\scripts\studies\cave_geometry\step21_verify_worksets.py `
  --run $run20 `
  --output-dir $run21
```

### 第 30 步：生成新的二维选点页

此处的授权文本记录本次用户明确要求复跑的原话；先执行不写文件的 `--check`，它只核对工作点集输入，导入核验发生在实际生成时。`--import-pairs` 会把[旧页面提交的六对点](../../data/annotations/cave_lower_right/manual_pairs/20261026_reselected_v1/cave_manual_pairs_1793018490630.json)逐字节复制到第 30 步目录，核对归档接收凭据、当时的技术核验、冻结配置，以及新点目录中的原始行、坐标和输入哈希。旧页面目录已清理，不能重新读取其目录文件；保留的归档记录是旧页面提交来源的证据。查看 `$run30\completion.json`、`configuration_acceptance.json`、`manual_picking.html`、`manual_pairs_imported.json` 和 `manual_pairs_provenance.json`。新页面没有重新选点；导入记录明确保留原页面来源。本次仍采用此前用户已确认的 9/18/45 mm 设置。

已有的 `by_step/step30_prepare_manual_points_2d/20261027_121522` 目录没有导入点对，不能作为第 40 步的 `--picker-run`。若此前已跑完第 20 步，可复用其已核验工作点集路径，只为第 30/31/40 步分别选新的未存在目录；不要覆盖该旧第 30 步目录。

```powershell
$authorizationText = '我想重新手工运行step10-40一遍，来补全新目录下的输出，能否在运行文档里给我列出运行命令'
.\.venv\Scripts\python.exe -B .\scripts\studies\cave_geometry\step30_prepare_manual_points_2d.py `
  --proposal $run20 `
  --authorization-text $authorizationText `
  --import-pairs .\data\annotations\cave_lower_right\manual_pairs\20261026_reselected_v1\cave_manual_pairs_1793018490630.json `
  --check
.\.venv\Scripts\python.exe -B .\scripts\studies\cave_geometry\step30_prepare_manual_points_2d.py `
  --proposal $run20 `
  --authorization-text $authorizationText `
  --import-pairs .\data\annotations\cave_lower_right\manual_pairs\20261026_reselected_v1\cave_manual_pairs_1793018490630.json `
  --output-dir $run30
```

### 第 31 步：独立核验新点目录

确认 `$run31\verification.json` 的状态为 `passed_point_catalog_verification_not_manual_correspondence_or_browser_validation`。本步核验点目录及导入文件哈希，不独立判断六对点的物理对应，也不保证页面真实浏览器交互。

```powershell
.\.venv\Scripts\python.exe -B .\scripts\studies\cave_geometry\step31_verify_point_catalog.py `
  --run $run30 `
  --output-dir $run31
```

### 第 40 步：人工初值与 GICP 诊断

第 40 步通过 `--picker-run $run30` 读取该目录内已核验的导入点对和冻结配置，并检查来源、点目录、原始行、坐标、准备文件哈希和配方。**点对仍来自旧页面提交，不能写成在新页面重新点击。**左右重配仍是待验证假设。若要使用新页面重新选出的点，应另行核验新提交，不能以导入清单替代。

先运行 `--check`；只有在第二阶段输入与上一阶段产物获核实后才执行真正求解。新目录中检查 `run.json`、`matrices_and_fit.json`、`gicp_diagnostic.json`、`pcd_exports.json` 和两份完整地图叠加 PCD。脚本不会启动第三阶段；拟合指标与叠加图都不是独立位置真值。

```powershell
.\.venv\Scripts\python.exe -B .\scripts\studies\cave_geometry\step40_run_manual_pose_diagnosis.py `
  --workset-dir $run20 `
  --picker-run $run30 `
  --check
.\.venv\Scripts\python.exe -B .\scripts\studies\cave_geometry\step40_run_manual_pose_diagnosis.py `
  --workset-dir $run20 `
  --picker-run $run30 `
  --output-dir $run40
```

若关闭了 PowerShell 会话，应从实际运行目录重新设置 `$runTag` 或直接把各 `$runXX` 赋为已生成目录的完整路径，不要生成新标签后指向不存在的上一步。失败目录保留 `failure.txt` 或 `verification.json` 中的错误信息，不在原目录重试；排查后用新目录记录下一次尝试。现用第 40 步没有配套的独立 `step41` 核验入口；本轮输出须核对其清单、输入哈希和整图内容，不能把旧整图的核验记录直接套用到新 PCD。

## 第二阶段人工选点材料

用户明确采用某份收尾方案并要求下一步后，记录其采用范围并生成原始点可追溯的人工选点页面。下例只用于检查当前新选区提案；实际生成仍须填写对应的用户授权原话与全新输出目录。

```powershell
$env:PYTHONUTF8 = '1'
.\.venv\Scripts\python.exe -B .\scripts\studies\cave_geometry\step30_prepare_manual_points_2d.py `
  --proposal .\outputs\cave_geometry\by_step\step20_prepare_worksets\20261027_112020_d4a97c13 `
  --authorization-text '<对应用户明确指令原话>' `
  --check
```

`--check` 重新核对提案、定义和输入身份，不写采用记录或输出。实际生成时去掉 `--check`，追加 `--new-run` 或 `--output-dir '<新的英文目录>'`。工具另存 `configuration_acceptance.json` 与 `frozen_configuration.json`，不覆盖提案及其生成时 review；原始输入未改。参数采用只限本次预实验，不证明配置最优或几何假设。旧区域的三维准备入口已随旧输入清理。

打开新目录中的 `manual_picking.html`，按页面说明依次记录约 4–6 对点、把握程度与位置说明，可撤销、保存/恢复草稿并导出 JSON。导出含输入/配置绑定、原始零基行、米制原生坐标、粗侧母地图行及计时；没有自动回传、初值求解或 GICP。精细侧复用已有预览的显示子集，不改变冻结的求解点集。点对文件需要返回当前聊天或给出本地文件路径，检查可靠性和退化后才执行本阶段求解。

目录数值核验另建结果目录：

```powershell
.\.venv\Scripts\python.exe -B .\scripts\studies\cave_geometry\step31_verify_point_catalog.py `
  --run '<人工选点目录>' `
  --output-dir '<新的核验目录>'
```

## 洞窟第二阶段：人工初值诊断

当前新区域的正式入口为 `step40_run_manual_pose_diagnosis.py`，采用已归档六对点的左右重配假设。现用接口必填 `--workset-dir` 和含导入点对的 `--picker-run`；具体命令见本页前部“新选区 step10–40 手工复跑命令”。运行前核对第 30 步目录与工作点集绑定、归档来源、六对点原始行和求解准备数据哈希。`--check` 不计算位姿或创建输出；真正运行时另用 `--new-run` 或新 `--output-dir`。旧二维页面目录已不在工作区，[归档 JSON](../../data/annotations/cave_lower_right/manual_pairs/20261026_reselected_v1/cave_manual_pairs_1793018490630.json)、[接收凭据](../../data/annotations/cave_lower_right/manual_pairs/20261026_reselected_v1/receipt.json)和[技术核验](../../data/annotations/cave_lower_right/manual_pairs/20261026_reselected_v1/technical_validation.json)仍可追溯其原始来源；导入不等于在新页面重选。左右重配也不表示六点逐点实物对应已经确认。

入口先核验原始文件、配置及 ROI 原始行映射；按 P6/P3/P2/P5/P4/P1 对 FAST P1…P6 等权求无尺度刚体初值，再用已有代表点与协方差运行 GICP。记录两个候选的矩阵、内部拟合、三视图、剖面、输入哈希及 Git 状态，只导出两份完整地图叠加 PCD。未知真实位置不由内部指标代替。

## 第二阶段 PCD 对照导出

当前正式入口直接保存两份[完整 FAST 地图＋完整精扫整体叠加](../studies/cave_geometry/reselected_stage2_revision_20261027.md)。点云只逐点叠加，不删除粗点或重建表面。

当前两份整体 PCD 的[全点属性核验](../../outputs/cave_geometry/orientation_correction/20261026_reselected_full_map_a01/whole_cloud_pcds.json)仍可复查。[本轮清理](../../outputs/cave_geometry/cleanup/20261027_stage2_script_consolidation_a01/cleanup.json)移除了旧求解和冗余修订的直接输出；不要覆盖已有运行目录，不将导出核验当成位姿验收。

## 选区与工作集核验入口（step10–21）

收到用户选区 JSON 后，运行 `scripts/studies/cave_geometry/step10_apply_region_selection.py --selection '<用户 JSON>' --packet-dir '<对应重选材料目录>' --output-dir '<新候选独立目录>'`，按原图三维棱柱导出原始字段 PCD 和母地图原始行；再运行 `scripts/studies/cave_geometry/step11_verify_region_selection.py --run '<新候选目录>' --output-dir '<新独立核验目录>'` 重算成员、原始字段和输入绑定。历史重选页面的源码快照已保存在 `outputs/cave_geometry/coarse_relocation/20261026_reselect_a03_ui/source_snapshot/`，旧重选页面修复/核验脚本已于 2026-12-02 瘦身清理；边界说明见 [重定位记录](../studies/cave_geometry/coarse_relocation_20261026.md)。

用户确认新对象区域后，运行 `scripts/studies/cave_geometry/step20_prepare_worksets.py --candidate-dir '<新候选目录>' --target-review '<用户目标核实 JSON>' --recipe '<方法草案 JSON>' --output-dir '<新点集草案目录>'`，生成粗侧全框选范围、精侧全原始扫描的工作副本、9 mm 代表、法向/协方差和待核实配置。用 `scripts/studies/cave_geometry/step21_verify_worksets.py --run '<新点集草案目录>' --output-dir '<新独立核验目录>'` 独立核对全部属性、单位、索引和邻域。草案不自动冻结或跨阶段求解；当前材料见[新选区第一阶段收尾](../studies/cave_geometry/reselected_worksets_20261026.md)。

## 保存与查找

运行时打印的目录是本次产物位置；保存有效参数、配置快照、日志、状态及必要上游信息。失败也保留记录，不用成功结果覆盖失败经过。

`data/`、`outputs/`、`archives/` 被 Git 忽略；仅保存代码或小型清单不能恢复大文件，需要另行备份。未提交代码不能只记提交号冒充精确版本。既有历史验证限制见 [迁移验证](../history/configuration_validation_20261023.md)。
