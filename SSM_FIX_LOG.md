# SSM 计算修复记录

## 2026-12-25 — Standalone spatial workspace projections

The affected functions were `find_intersection_points` in both
`scripts/spatial_4r_reliability_maps_proposed_method.py` and
`scripts/spatial_7r_FTW_estimation_ssm.py`, plus `find_ip_7th_joint` in the latter.
For consecutive feasible angles +179.99° and −179.99°, all three previously
returned 360° because raw extrema were snapped to ±π. The corrected projection
spans 0.02° in two pieces and excludes 0°. This could inflate nominal coverage
and affect downstream workspace reliability or FTW estimates.

The reference scripts now unwrap each feasible run independently, split
periodic bounds, and normalize shifted beta/alpha intervals even when both
ends fall outside the principal chart. Adjacent angular steps must be below π.
For the 7R J7 limits [16°, 193°], both copies of the example arc give the
same roll interval [−164.01°, 13.01°]. Importing either script skips the sweep.

The joint-space planners already use periodic projections. Their spatial
model loaders read parameters from the reference files without executing these
workspace functions. No planner rerun is indicated by this defect. Regenerate
any standalone maps or estimates produced by the affected routines before reuse.
No archived results were overwritten and no full workspace sweep was run.

Verification with `python -m unittest discover -s tests -p 'test_*ssm*projection.py'`
passed 13 tests, including five new reference-script regressions.

## 2026-12-19

## 影响范围

- 3R、4R、7R 规划器原先直接对归一化角度取最小值和最大值，跨越 ±π 的短弧可能覆盖中间不可恢复的角度。现在由 scripts/ssm_geometry.py 沿有序分支展开角度，再计算周期投影。相邻采样的实际角位移应小于 π。每个轴仍用两个数表示，lo > hi 表示 [lo, π] ∪ [−π, hi]，完整周期用 [−π, π]。读取 4R 报告中的 bounding_box 时也适用这个约定。
- scripts/planar3R_bbox_reliability_partition.py 和 scripts/spatial4R_two_stage_gcs_planner.py 根据周期区间分区。scripts/spatial7R_two_stage_gcs_planner.py 在 IRIS 局部分区内使用同样的归属判据。不同分支的可恢复关节集合先取并集，再查可靠性。投影只表示运动学候选，碰撞约束和路径可达性仍需由规划器检验。
- scripts/planar3R_two_point_ssm_views.py 用腕点可行半径和两次三角形求解生成初值。追踪时逐步修正末端误差，接近奇异点时缩小步长，检查闭合方向和秩。初值或追踪失败时继续有限次数搜索。分支去重使用周期线段距离，复用了从 scripts/spatial4R_model.py 提取的函数。完全伸直时返回单点，等长 3R 在目标半径等于杆长时显式构造三组抵消解。分区仍按正体积单元计分，孤立位形可作为目标样本。
- scripts/planar3R_reliability_maps_proposed_method.py 的 compute_beta_range 共用新版 3R 追踪，保留四项返回值。先合并跨界投影，求使 J1 投影覆盖整个人工限位的旋转区间，再与失效前可达区间相交。旧的独立追踪辅助函数已移除。空间规划器从原 4R、7R 参考脚本读取参数，独立运行这些参考脚本不在此次验证范围内。

## 数值复核

| 样例 | 修复前 | 修复后 |
| --- | --- | --- |
| 等长 3R，目标 (−2, 0) | J1 跨度约 6.280 rad | 约 2.636 rad，排除 J1 = 0 |
| 4R，初值 (3.13, 0.6, −0.8, 0.9)，目标取该位形正运动学 | J1 跨度约 6.273 rad | 约 0.974 rad，端点 2.7384 和 −2.5705 |
| 等长 3R，目标 (0.5, 0.5)、(1.5, 1.5) | 最大末端误差约 2.31 和 2.62 mm | 两例均小于 1e−10 m |
| 等长 3R，目标 (2.99, 0) | 抽查 8 个随机初值均失败 | seed=0 得到一条闭合分支 |
| 等长 3R，目标 (3, 0) | 零空间维度变化导致异常 | 一个伸直位形 |

对上述 3R 目标和 (1, 0) 检查合并分区，体积总和均为 (2π)³，误差在浮点舍入范围内。另对默认非等长杆和等长杆分别抽查最大伸长的 10%、50%、93%、99.9% 四个半径。

## 测试

在项目根目录用 PowerShell 运行

```powershell
$env:MPLBACKEND = 'Agg'
python -B -m unittest discover -s tests -p test_ssm_periodic_projection.py
python -B -m unittest discover -s tests
```

新增 8 项全部通过。Windows Python 3.10 全量测试由 192 项增加到 200 项，165 项通过、27 项跳过、7 项错误、1 项失败。前后同一批 8 项受 pydrake.geometry 缺失影响，涉及 test_graph_improvements、test_multibranch_reliability 和 test_rounding_history。WSL 默认 Python 也缺少 Drake，Docker Desktop Linux 引擎未运行。完整 GCS 求解尚未验证。

## 已有实验

本次保留原实验输出。使用旧 SSM 投影的可靠性分区、基于这些分区的路径代价和路径比较需要重新计算，尤其是分支穿过 ±π 的场景。3R 追踪和初值改变也可能影响未跨界的样本。仅保存碰撞几何且场景参数一致的 IRIS 缓存可复用。有限次分支搜索和离散采样仍可能漏掉分支或极窄的可行区间。

