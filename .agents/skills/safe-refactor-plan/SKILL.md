---
name: safe-refactor-plan
description: >-
  Enforce a read-only dependency audit, explicit impact and verification plan,
  and user confirmation gate before executing cross-file refactors, module
  extractions from scripts into src/, file renames/moves, or CLI/interface
  changes in PointCloudLab while protecting raw data and the cave main chain.
---

# Safe Refactor Plan

跨文件结构改造必须严格按「只读审计 → 方案确认 → 按序执行 → 验证收尾」四阶段执行，未经用户确认不得修改任何工作区文件。

## 硬性保护边界

以下资产在改造中默认**只读禁动**（除非用户明确书面授权特定路径）：
- `data/raw/`、`data/annotations/`、`archives/` 与历史 `outputs/`；
- 最新石窟实验主链入口及产物契约：`scripts/studies/cave_geometry/step10–step58`、`evaluate_coral_mvp.py`、`outputs/cave_geometry/by_step/`；
- 工作区既有未提交改动与删除记录（不执行 `git checkout`/`reset`/`clean` 或顺手提交）。

## 执行流程

### 1. 只读依赖审计（严禁写入）
定位目标模块/脚本的全部上游与下游引用：
- Python 导入关系（`src/pointcloud_registration/`、`scripts/`、`tests/`），核查是否会引入脚本互导；
- CLI 参数、`source_snapshot` 源码列表、`configs/` 路径引用与 `assets/` 相对路径；
- 产物契约：输入/输出 JSON 字段、SHA-256 绑定逻辑、`by_step/<script_stem>/<run_id>/` 目录结构；
- `docs/tools/` 与 `README.md` 中的入口引用。

### 2. 输出改造方案并停下等待确认
向用户输出简明、可核查的方案清单：
1. **受影响文件列表**：按 `[NEW]` / `[MODIFY]` / `[DELETE]` 分组，写清每个文件的改动职责；
2. **保护核查**：明确确认未触碰原始数据、历史产物与石窟主链有效契约；
3. **执行顺序**：按依赖由底向上排序（`src/` 原语 → 业务模块 → `scripts/` 薄壳 → `tests/` → `docs/`）；
4. **验证命令**：列出改后将运行的精确测试与入口检查命令。

**在此停止，等待用户明确确认后再执行写操作。**

### 3. 按序执行
按已确认顺序小步修改，遵守：
- 公共逻辑下沉至 `src/pointcloud_registration/`，脚本保持薄壳且零互导；
- 不夹带与本次改造无关的格式重排或历史文件清理。

### 4. 验证与交付
修改完成后按需运行并如实汇报全部结果：
```powershell
$env:OMP_NUM_THREADS="1"; $env:OPENBLAS_NUM_THREADS="1"; $env:MKL_NUM_THREADS="1"
.\.venv\Scripts\python.exe -m unittest discover -s tests -p "test_*.py" -v
.\.venv\Scripts\python.exe -m unittest tests.test_cave_cli_smoke -v
node --test tests/test_manual_picker_2d.cjs tests/test_manual_picker_model.cjs
```
