# 已完成事项

本页存简短的完成记录与产物链接，不替代实验报告，也不记录完整决定过程。

## 2026-12-02 仓库瘦身与结构重构

| 完成事项 | 产物与范围 |
| --- | --- |
| 按确认白名单清理 85 个淘汰文件并重构共享层与测试 | 清理旧方块/白板、标志物、ROS1 Bag、历史过渡脚本及 14 份阻塞测试；新增 [pyproject.toml](../../pyproject.toml) 完成 `.venv` 离线 editable 安装并消除全仓 `sys.path` 补丁；裁剪基础模块死代码并将 `step10–step40` 纯逻辑下沉至 `cave_relocation` / `cave_worksets` / `cave_manual_catalog` / `cave_manual_diagnosis`，补齐单测至 Python 63/63 + Node 14/14 一键全绿；更新 [README](../../README.md)、[脚本清单](../tools/cave_geometry_scripts.md) 与 [运行指南](../tools/run_guide.md)。`data/`、`outputs/`、`archives/` 与 `step52` 硬依赖文档零变动，未重跑真实实验或改写科研结论。 |

## 2026-11-01 综合归并

阶段二开题材料已整理：[人工初值＋GICP 方法与答辩说明](../studies/cave_geometry/stage2_manual_gicp_explanation_20261101.md)包含专业原理、问题贡献、前后指标、两分钟讲稿、PPT 组织与常见问答；本次核对既有 JSON 与实现，未重跑配准或确认定位精度。

| 完成事项 | 产物与范围 |
| --- | --- |
| 检索并归并其它进程的五份专项报告 | [综合分析](../studies/cave_geometry/report_synthesis_20261101.md)核对五份报告及288项报告产物哈希，明确共享实验、不重复计数，统一粗/细化、拟合、稳定与真实位置边界；未重跑求解，未确认独立定位精度。 |

## 2026-11-01

| 完成事项 | 产物与范围 |
| --- | --- |
| 按用户要求同步稳健粗初值方法修订文件 | [方法安排](../research_plan.md#2026-11-01-稳健粗初值的方法修订文件已同步尚未实现或试跑)、当前档案/待办、运行说明、脚本清单及[新执行提示词](../tools/cave_task_prompt_06_distinct_sampling.md)已对齐；旧复核任务与新采样对照分开。只更新文档，未修改求解代码、冻结配置或实验输出，采样能力未标为已实现。 |
| 局部法向、共同覆盖与几何歧义专项复核 | [报告](../studies/cave_geometry/local_geometry_review_20261101.md)及step58保留联合分组、两人工候选全部拟合/法向、12次预算候选粗细化位姿差；808项绑定哈希和4项测试通过。未重跑求解或确认实物覆盖、唯一性、绝对精度。 |

## 2026-11-01

| 完成事项 | 产物与范围 |
| --- | --- |
| 复核距离与边长门限专项 | [专项报告](../studies/cave_geometry/threshold_review_20261101.md)及新step56保存36次全部结果、固定9/18/36 mm双向粗细化指标、控制变量与稳定性；未重跑，筛选返回/内部拟合/位置正确分开，未宣称定位成功。 |

## 2026-10-31

| 完成事项 | 产物与范围 |
| --- | --- |
| 复核特征尺度与邻域上下文专项任务 | [专项报告](../studies/cave_geometry/feature_scale_review_20261031.md)及step57保存36次既有结果、FPFH精确重现、依赖边界、逐点支持和裁剪附近/内部分组；未重跑配准、未扩展上下文，未宣称定位成功。 |
| 复核RANSAC采样预算专项 | [专项报告](../studies/cave_geometry/ransac_budget_review_20261031.md)及新step56产物保存10万/100万共24次全部矩阵、预算/验证日志、耗时与粗细化稳定性；只复核、不重跑，不宣称唯一定位。 |
| 复核特征匹配与几何自洽性专项任务 | [专项报告](../studies/cave_geometry/matching_consistency_review_20261031.md)及新step56报告保存24次基线/对照全部矩阵、完整距离分位数、日志与采样证据边界；未重复求解，未宣称定位成功。 |
| 完成逐项失败诊断第一轮及五份任务提示词 | [72次单因素对照](../studies/cave_geometry/failure_diagnosis_20261031.md)及五份任务提示词索引（原 `docs/tools/cave_initialization_task_prompts.md`，2026-12-02 瘦身已清理）已交付；出现较集中自动候选，也发现返回率、多解及重复采样风险。未宣称唯一定位、绝对精度或五类原因全部排除。 |
| 按新增授权完成法向符号分支对照与技术核验 | [四分支×三种子结果](../studies/cave_geometry/normal_sign_baseline_20261031.md)保留12次失败、派生输入及全部日志。全局符号改善部分匹配一致性，但未取得可用粗位姿；没有自动定位成功或绝对精度结论。 |
| 更新自主推进约定 | 用户明确取消每步核实等待，已同步 AGENTS.md、研究计划、当前档案与待办。旧等待动作撤除，不将科学结果记为用户确认。 |

## 2026-10-30

| 完成事项 | 产物与范围 |
| --- | --- |
| 核查并补记 step10–40 正式输出已补全 | [文件核查](../studies/cave_geometry/reselected_stage2_revision_20261027.md#2026-10-30-当前文件核查)确认 2026-10-27 既有运行链及最新原色整图交付，修正“正式运行尚未执行”的过时状态。本次只核查已有文件，未重跑实验；技术完成不表示用户阶段验收或位置正确。 |
| 完成第三阶段三次自动基线尝试及技术核验 | 用户本轮核实第二阶段结果并明确要求推进；[第三阶段交付](../studies/cave_geometry/automatic_baseline_20261030.md)保留三次粗配准失败与 GICP 跳过的完整记录。没有自动位姿或可靠精度结论，当前等待本阶段用户核实。 |
| 完成法向修订流程第 1 步技术核查 | [法向来源与一致性核查](../studies/cave_geometry/normal_lineage_audit_20261030.md)交付来源、全部求解法向重构、局部图与跨云近邻统计、合成符号验证及两张检查图。当前等待用户核实；未修改真实法向、运行新特征或配准。 |
| 清理 docs 失效文档与引用 | 按用户本轮要求删除失去原脚本或原始产物的旧专题，移除失效命令、链接和交付记录；现用入口见[脚本清单](../tools/cave_geometry_scripts.md)。仅整理文档，未修改脚本、点云或实验输出。 |

## 2026-10-23

| 完成事项 | 产物与范围 |
| --- | --- |
| 整理洞窟数据条件和输出要求 | [当前档案](../research_brief.md)、[数据审计](../studies/cave_geometry/data_audit.md)；来源为项目问答，未运行真实分析 |
| 建立滚动科研安排 | [研究计划](../research_plan.md)；P1 尚未执行，没有 ROI/参考变换产物 |
| 分离数据/方法并分类迁移脚本 | [运行指南](../tools/run_guide.md)、[代码迁移验证](configuration_validation_20261023.md)；验证用临时合成数据，不能据此宣称实际配准成功 |
| 按逐项确认整合文档 | docs 根目录收敛到三个日常文件；操作资料与历史归类，修复导航与失效引用；未修改点云、标定或实验结果 |
| 确定共同区域建立方式并澄清候选来源与人工定位线索 | 本轮用户选择多视角预览后共同确认，见 [当前档案](../research_brief.md)；手工粗裁候选的来源、坐标和单位，以及大佛像、照片框选、右侧凹陷的指认和用户说明的精细扫描覆盖关系见 [数据审计](../studies/cave_geometry/data_audit.md)，尚未生成预览或确认 ROI |
| 生成 P1 局部观察材料并更新逐步核实规则 | [视图、候选结构表、用户可见性反馈及显示追溯](../studies/cave_geometry/p1_local_inspection_20261023.md)、[项目规则](../../AGENTS.md#当前阶段与实验)；用户已明确两侧可见性反馈，P1 共同覆盖未完成 |

## 2026-10-26

| 完成事项 | 产物与范围 |
| --- | --- |

后续任务完成后追加日期、产物和必要范围说明；不将暂缓、取消或仅讨论过的事项标为完成。

## 2026-10-27

| 完成事项 | 产物与范围 |
| --- | --- |
| 整理洞窟脚本并清理失效入口与孤立核验 | [脚本清单与保留理由](../tools/cave_geometry_scripts.md)、[更新后的运行指南](../tools/run_guide.md)；删除四个旧区域入口、两个无外部引用且已由后续版本取代的核验目录及 Python 缓存。文档引用的研究产物、当前修订实验与被审批拦下的早期朝向诊断目录未删。 |
| 按流程重命名现用洞窟入口并重排清单 | [当前顺序与条件分支](../tools/cave_geometry_scripts.md)、[命令引用](../tools/run_guide.md)；七个现用入口采用 `step10`—`step40` 前缀，旧格式核验入口标为 `legacy`。同步脚本导入、测试及研究入口；历史运行输出未改，未运行新实验。 |
| 对齐新输出路径并索引历史结果 | [输出目录规则](../tools/run_guide.md#新选区输出目录)、[33 个历史运行目录索引](../../outputs/cave_geometry/by_step/INDEX.md)；用户明确选择保留旧目录，通过索引对应现用步骤。七个 `step` 入口新增显式 `--new-run`，在同名步骤目录创建独立运行；旧 `--output-dir` 兼容。历史命令、路径、源码快照和哈希未改，也未运行新点云实验。 |
| 核对用户自行清理后的洞窟输出与文档 | [现存/已删目录索引](../../outputs/cave_geometry/by_step/INDEX.md)、[脚本现状](../tools/cave_geometry_scripts.md)、[研究状态](../research_brief.md)；原登记 33 个历史目录现存 16 个、已删 17 个。失效的洞窟研究产物链接已改为文字标记；仍有追溯作用的失败运行和旧诊断保留。本轮未删除点云产物或执行实验。 |
| 修复新选区当前数据链 | [重建工作点集](../../outputs/cave_geometry/by_step/step20_prepare_worksets/20261027_112020_d4a97c13)、[独立核验](../../outputs/cave_geometry/by_step/step21_verify_worksets/20261027_112048_9aa91414)、[现用命令](../tools/run_guide.md#洞窟第二阶段人工初值诊断)；step10/11 不再读旧差集及旧五点草稿，step40 显式绑定新工作目录，预检查已通过。旧运行未恢复，GICP 未运行，位姿未知状态未改变。 |
| 消除新选区步骤对历史脚本与输出的运行依赖 | [当前脚本清单](../tools/cave_geometry_scripts.md)、[选区输入归档](../../data/annotations/cave_lower_right/reselected_input_20261026/relocation_packet.json)、[六点冻结配置归档](../../data/annotations/cave_lower_right/manual_pairs/20261026_reselected_v1/frozen_configuration.json)；现用步骤独立加载共享代码，并从原图核验工作点集。旧目录未删、配准未重跑。 |
