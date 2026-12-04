---
name: scientific-code-simplifier
description: >-
  Perform local, behavior-preserving simplification and readability cleanup on
  recently written or modified scientific/experimental code in PointCloudLab
  while strictly preserving numerical results, RNG determinism, physical units,
  and JSON artifact contracts, without over-abstraction.
---

# Scientific Code Simplifier

在实验或算法代码跑通后，仅对本轮新增/修改的局部代码做等价清理，提升可读性与可维护性，不改变任何科研语义或实验产物。

## 适用范围与边界

- **只做局部清理**：聚焦本轮改动的函数或模块；若涉及跨文件移动、接口重命名或模块拆分，改用 `safe-refactor-plan`。
- **禁止过度抽象**：
  - 不为单次或两次使用的科学计算引入工厂类、策略基类、多层继承或通用管线框架；
  - 不把显式数学公式、单位换算或几何过滤压缩成晦涩单行表达式；
  - 保留扁平控制流与带物理含义的变量名（如 `radius_m`、`points_mm`、`T_fine_to_coarse`）。

## 必须守住的四项等价不变量

清理前后必须严格等价，任一项有变动风险即放弃该项改动：

1. **数值等价**：保持浮点精度（`float64`/`float32`）、关键运算顺序、距离/角度/邻域阈值、并列排序（tie-break）规则，以及空集/共线/非有限值/重复点的显式失败逻辑。
2. **随机性与确定性等价**：保持随机种子、RNG 调用顺序与消费次数、确定性行号/索引顺序及单线程 BLAS/OMP 假设。
3. **单位与几何契约等价**：严格守住 `INSPIRE(mm) → FAST(m)` 单位换算、刚体矩阵校验、法向旋转/符号语义，以及未知变换保持 `null`（绝不用单位矩阵兜底）。
4. **JSON 与产物契约等价**：保持输出 JSON 的键名、层级、类型、空值约定、SHA-256 绑定字段、拒覆写行为与 `by_step/<script_stem>/<run_id>/` 路径结构不变；严禁引入脚本互导。

## 执行步骤

1. **先跑基线**：修改前运行相关单测（必要时保存关键数值/JSON 摘要作对照）。
2. **小步等价清理**：消除死代码、重复样板、过深嵌套与临时调试残留；将局部可复用的纯辅助函数留在当前模块或已归属的 `src/pointcloud_registration/` 模块内。
3. **复核不变量**：逐项自查数值、种子、单位、JSON 契约及脚本薄壳边界。
4. **回归验证**：运行全量验证确认零回归：
```powershell
$env:OMP_NUM_THREADS="1"; $env:OPENBLAS_NUM_THREADS="1"; $env:MKL_NUM_THREADS="1"
.\.venv\Scripts\python.exe -m unittest discover -s tests -p "test_*.py" -v
.\.venv\Scripts\python.exe -m unittest tests.test_cave_cli_smoke -v
node --test tests/test_manual_picker_2d.cjs tests/test_manual_picker_model.cjs
```
