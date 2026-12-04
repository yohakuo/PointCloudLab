# PointCloudLab 协作规范

跨源点云配准研究仓库（INSPIRE 2 毫米级精扫 → FAST-LIVO2 米制地图）。恢复研究先读 `docs/research_brief.md` 与 `docs/todo.md`，规划步骤再读 `docs/research_plan.md`。

## 保护红线

- **数据与主链只读保护**：禁止删改 `data/raw/`、`data/annotations/`、`archives/` 及历史实验结果 `outputs/`；禁止破坏最新石窟实验主链（`scripts/studies/cave_geometry/step10–step58`、`evaluate_coral_mvp.py` 及其 `outputs/cave_geometry/by_step/` 产物）；保留工作区既有改动，不清理、回滚或代为提交 Git。
- **单位与变换方向**：严格区分 INSPIRE 原生毫米（mm）与 FAST 地图米（m）；刚体变换方向固定为**已转米的 INSPIRE → FAST 地图**。未知变换保持 `null`/未知，严禁用单位矩阵占位。
- **科研证据边界**：
  - 分别报告算法跑通、筛选返回率、拟合残差、扰动稳定性与独立定位/精度；禁止把拟合残差、返回率或人工候选近似度直接宣称为定位成功或真值。
  - 拟合与独立检核几何分开记录；旧方块/白板结论与设备标称参数不迁移为洞窟实测结论。
  - 洞窟两侧均无独立复测，分段/重采样/多初值不替代独立复测；无采样或未知区域保持未知，不靠补洞或理想模型冒充实测支持。
- **协作与记录**：在既定任务范围内自主推进，缺少必要信息、涉及跨文件改造或存在口径冲突时再询问；澄清研究问题时一轮聚焦一个核心问题；不将 AI 建议或沉默记为用户确认。

## 当前目录地图

| 目录 | 职责与边界 |
| --- | --- |
| `data/` | 原始点云（`raw/`）、人工标注与重选输入包（`annotations/`）、历史处理副本（`processed/`）；Git 忽略，严禁覆写 |
| `configs/` | 数据集清单（`datasets/`）与洞窟预实验方法配方（`methods/cave_preexperiment/`） |
| `src/` | 可安装共享库 `pointcloud_registration`：基础原语、洞窟三阶段流水线（`cave_*`）与质量评估（`coral_quality`） |
| `scripts/` | 按研究组织的薄壳 CLI 入口（`studies/cave_geometry/step10–step58`、`evaluate_coral_mvp.py`）及前端资源（`assets/`） |
| `tests/` | Python 单测（含全量现用入口 `--help` 冒烟 `test_cave_cli_smoke.py`）与 2D 选点前端 Node 单测（`*.cjs`） |
| `docs/` | 当前状态入口（`research_brief.md`、`todo.md`、`research_plan.md`）、专题证据（`studies/`）、指南（`tools/`）与归档（`history/`） |
| `outputs/` | 实验与核验产物（主链按 `outputs/<study>/by_step/<script_stem>/<run_id>/` 隔离）；Git 忽略，严禁覆写历史目录 |

## 工程约定

- **步骤脚本命名**：同一流程的有序脚本用固定宽度序号 `stepXX_<action>.py`（如 `step10_`、`step20_`），有序子步骤统一追加小写字母（`step20a_`、`step20b_`），同号不混用；独立工具不强行编号。
- **薄壳与逻辑下沉**：脚本只做参数解析、调度调用与本步产物落盘；可复用计算、校验、记录与页面生成逻辑一律放入 `src/pointcloud_registration/`。
- **禁止脚本互导**：脚本之间严禁互相 `import`、动态加载或子进程复用实现；步骤间仅通过显式传参和带哈希校验的产物衔接。复用旧脚本逻辑前须先抽取到 `src/`。
- **输出隔离与追溯**：新入口输出统一落入 `outputs/<study>/by_step/<script_stem>/<run_id>/`，每次运行建新目录并拒绝覆写；运行记录保存输入身份/SHA-256、有效配置、代码状态、命令与失败记录。

## 标准验证命令

```powershell
# 1. 全量 Python 单测（63 项，含全部 17 个现用脚本 --help 冒烟）
$env:OMP_NUM_THREADS="1"; $env:OPENBLAS_NUM_THREADS="1"; $env:MKL_NUM_THREADS="1"
.\.venv\Scripts\python.exe -m unittest discover -s tests -p "test_*.py" -v

# 2. 快速入口与工作流契约检查（验证 --help 无需 PYTHONPATH、by_step 隔离与哈希绑定）
.\.venv\Scripts\python.exe -m unittest tests.test_cave_cli_smoke -v

# 3. 2D 人工选点前端单测（14 项）
node --test tests/test_manual_picker_2d.cjs tests/test_manual_picker_model.cjs
```

> 若修改 `pyproject.toml` 或新建虚拟环境，先离线可编辑安装：`uv pip install --no-build-isolation --no-deps -e . --python .\.venv\Scripts\python.exe`

## 项目按需技能（`.agents/skills/`）

- `safe-refactor-plan`：跨文件结构改造、模块抽取、目录/入口调整前启用（只读依赖审计 → 影响与验证方案 → 确认后按序执行）。
- `scientific-code-simplifier`：实验代码完成后做局部等价清理时启用（严守数值/随机种子/单位/JSON 契约等价，禁止过度抽象）。
