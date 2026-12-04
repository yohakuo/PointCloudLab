# PointCloudLab

跨源点云配准研究仓库（INSPIRE 2 毫米级精细扫描 → FAST-LIVO2 米制地图）。恢复研究先看 [当前档案](docs/research_brief.md) 与 [当前待办](docs/todo.md)，推进步骤见 [研究计划](docs/research_plan.md)，协作与证据边界见 [AGENTS.md](AGENTS.md)。

## 项目入口

| 入口 | 资料与路径 |
| --- | --- |
| 当前洞窟研究主链（`step10–step58`） | [脚本清单](docs/tools/cave_geometry_scripts.md)、[运行指南](docs/tools/run_guide.md)、[数据审计](docs/studies/cave_geometry/data_audit.md)；脚本位于 `scripts/studies/cave_geometry/` |
| 跨源质量评估（CorAl MVP） | [evaluate_coral_mvp.py](scripts/studies/cave_geometry/evaluate_coral_mvp.py)、[coral_quality.py](src/pointcloud_registration/coral_quality.py) |
| 共享库 `src/pointcloud_registration/` | 基础原语（`units` / `transforms` / `io_utils` / `cave_pcd_export` / `cave_workflow_common`）、洞窟三阶段流水线（`cave_*`）、质量评估（`coral_quality`） |
| 配置与数据 | 数据清单在 `configs/datasets/`，洞窟方法配方在 `configs/methods/cave_preexperiment/`；`data/`、`outputs/`、`archives/` 保持原位并受 Git 忽略 |
| 历史与记录 | [完成事项](docs/history/completed_tasks.md)、[迁移验证](docs/history/configuration_validation_20261023.md)、[历史输出索引](outputs/cave_geometry/by_step/INDEX.md) |

## 环境安装与一键测试

项目采用 `pyproject.toml` + `src/` 布局，脚本与测试无需 `sys.path` 补丁：

```powershell
# 离线可编辑安装到现有 .venv（无需新增第三方依赖）
uv pip install --no-build-isolation --no-deps -e . --python .\.venv\Scripts\python.exe

# 全量 Python 单测（含全部 17 个脚本 --help 冒烟）
$env:OMP_NUM_THREADS="1"; $env:OPENBLAS_NUM_THREADS="1"; $env:MKL_NUM_THREADS="1"
.\.venv\Scripts\python.exe -m unittest discover -s tests -p "test_*.py" -v

# 2D 人工选点前端单测
node --test tests/test_manual_picker_2d.cjs tests/test_manual_picker_model.cjs
```
