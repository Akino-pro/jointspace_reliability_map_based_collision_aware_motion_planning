# 3R 连通性可靠性规划与跨设备实验交接

**2026-12-21 更新。先读本页，再读 [英文方法与论文笔记](PLANAR3R_CONNECTED_METHOD.md) 和 [SSM 修复日志](../SSM_FIX_LOG.md)。** 历史命令按各自批次保留，旧日志中的 800/1200 默认预算、旧概率和仅依赖包围盒的目标函数不适用于本批次。

## 3R ARCHIVE RESTORE | 2026-12-21

The current 3R working tree uses 13 ZIP archives for 1,472 frozen
files. Before replay on a new checkout, run
`python3 scripts/planar3r_archives.py --restore` from the project root.
It creates missing files and rejects conflicting local content. The
original raw paths are ignored by Git. Write new experiments to a new
directory. See results/planar3r/archives/README.md. All 1,843 original
files matched after restore. The 30-task offline, online and sweep
summaries were reproduced. Earlier storage audits describe past layouts.

## RESULTS DEDUPLICATION | 2026-12-21

On 2026-12-21, cleanup removed 43 duplicate nonempty logs and
replaced 280 identical JSON, NPZ and CSV copies with hard links.
All unique contents and data paths were verified. Local allocation
fell by 2,744,320 bytes (2.62 MiB). Git and cloud tools may store
linked paths separately. See docs/storage_audit/cleanup.csv for the
retained file and SHA-256 of each entry. In-place writes to a linked
file change every alias. Use a fresh output directory, or replace
the path atomically before editing it independently. Scripts, locks,
empty files and run-status records remain independent.

## 4R CORRIDOR SCREEN AND STORAGE AUDIT | 2026-12-21

See results/spatial4r/equal_corridor/README.md. Offline screening
uses two independent batches of 64 geometric paths per task. The
historical local rule flagged 4 of 5 exposed cases and none of the
other 5. This historical comparison is descriptive. Of unused
indices 5–9, only 6 and 7 passed the local and graph-size screens.
The earlier ten-task cohort remains unchanged. Offline builds of 6
and 7 took 179.3 and 107.1 s, with 133/160 and 171/279 safe design
samples covered.

Online. Primary pilot 6 recovered 14/12/24/24 for M1–M4 out of 40
each. M3/M4 lengths were 1.981/1.654 rad. Differently weighted
segments covered 44.2%/30.6% of those paths. Secondary case 7 recovered
10/20/11/18, M3/M4 lengths 0.911/0.868 rad and differing segments
76.4%/13.4%. M4 query sums were 40.95 and 31.06 s excluding setup.
Both cases had actual path exposure. M4 tied M3 once and won once,
but lost to M2 on 7. No general superiority claim. Minimum sampled
available memory was 40.66 GiB.

Storage. See docs/storage_audit/README.md. The initial audit preceded the cleanup above. A verified temporary archive reduced the 902
3R JSON files from 235.86 to 15.90 MiB. Raw paths remain required
by current tools. The design-only alternative overlaps this estimate.

## 4R DISTINCT WEIGHT COMPARISON | 2026-12-21

Use results/spatial4r/equal_distinct/README.md and distinct.csv for
the weight-screened 4R comparison. All three reliability weight vectors
must differ pairwise somewhere in the reachable graph (threshold 1e-9).
The shared constant 1.01 is fixed. Five original scenes were excluded
retrospectively and five new tasks passed before planning. The original
unfiltered data remain separate. All ten retained tasks have goal
obstructions. This is a conditional, exploratory comparison.

Offline for five replacements. Mean cover preparation 105.40 s, sampled
safe goals covered 595/828. Online for five replacements. M1–M4 recovered
79/96/113/119 of 200 each. M4 beat M3 once and tied four times. M4 mean
length was 1.059 rad, 20.0% above matched M1 and 27.8% above the high
budget M1 (0.829 rad). Two high-budget M1 bound gaps are undefined.
M4 summed queries averaged 271.49 s plus 6.40 s setup under parallel load
with stage-one reuse. Median lock response was 61.11 ms. The original
solver failed for M2–M4 on new task 3. All methods on this task were
rerun with candidate validation before selection, keeping the original
tolerance. Without that task M4 vs M3 is 3 wins, 6 ties, 0 losses.

Online ten-task results. M1–M4 recovered 156/210/233/248 of 400 each,
with mean lengths 0.921/1.122/1.198/1.131 rad. M4 won 10/10 vs M1,
6 wins and 4 ties vs M2, 3 wins and 7 ties vs M3. M4 averaged 22.8%
longer than M1. Five pairs of selected paths never traversed different
M3/M4 weights. See weight_effect.csv. The other five tasks gave 98/200
for M3 and 113/200 for M4. See exposed_descriptive.csv. This subset
depends on observed paths and is descriptive only. Do not infer reliable
superiority from it. For future tests, screen geometry using independent
preplanning route samples if more local distinctions are needed.

## 4R SIX NEW TASKS | 2026-12-21

See results/spatial4r/equal_holdout/README.md. Six new tasks were
frozen before planning, with three midpoint and three goal-obstruction
spheres. They share the prior corridor family. All six were retained.
Four seed pairs per method, 100/150 per stage, epsilon 0.01, equal
joint locks, IRIS-only recovery. No selection by observed recovery.

Offline. Mean cover build and screening 84.92 s excluding failed
attempts and separate validation. Safe goal samples 314/1341 to
1092/1341. Mean global/local coverage 1.39%/38.03%. Connected
prediction matched 288/288 numerical checks inside the covers.
Initial zero-hit expansion and insufficient seed margin are now handled.

Online. M1–M4 recovered 111/152/153/155 of 240 per method. M4 won
6/6 against M1 and won 2 with 4 ties against M3. M4 mean length
1.034 rad vs matched M1 0.833 (+24.0%) and high-budget M1 0.822
(+25.7%). Four M4 queries summed to 103.76 s on average, excluding
5.42 s setup. Median M4 lock response 66.61 ms. Four of 96 seed
queries failed on task 0 (two each M2 and M3), with all 24 final
plans valid. No observed feasible peer was cheaper under M4 by more
than 1e-6. This does not establish global optimality. M4 had zero
coverage failures and M3 had one. Task 2 gave identical weighted
graphs for M2–M4. M4's 85 failures comprised 70 numerical IK misses,
13 geometric exclusions and 2 with only colliding IK goals found.

Exploratory ten-task totals including the four development cases were
172/242/248/259 out of 400. M4 vs M3 was 5 wins, 4 ties and 1 loss.
Mean M4 length was 21.4% above matched M1. The new six show a clear
gain against M1 and very limited separation from M2/M3. Do not claim
stable superiority over M3. A useful next diagnostic is to measure
how often safe IK exists but the locked slice is disconnected on
independent geometry samples, keeping the full cohort visible.

## 4R M4 EPSILON SENSITIVITY | 2026-12-21

The equal-link 4R study held the expanded IRIS-NP maps fixed, with
no new offline generation. See results/spatial4r/equal_epsilon/README.md.
Only M4 epsilon changed. Each method selected by native cost across
four stage seed pairs at 100/150 per stage. On the four repeated tasks,
M1/M2/M3 recovered 61/90/95 of 160. M4 at 0.01/0.05/0.10/0.20 recovered
104/97/90/85, with mean lengths 1.266/1.233/1.098/1.101 rad. Shifted-grid
counts were 104/96/90/87 vs 96 for M3. The two grids share trajectories.
Mean sums of four M4 queries were 80.1/88.2/94.6/87.5 s, excluding
roughly 5.4 s shared setup. Parallel load differed across batches.
Keep 0.01 as the provisional default. M4 at 0.01 beat M3 on three of
four original-grid tasks and averaged 18.4% longer than matched M1.
The stronger 1000/1500 M1 control still gives a 53.5% overhead.
In 11 of 16 task-weight combinations a path found at another weight
was cheaper under the current weight. Re-scoring the same candidate
pool gave 99/98/98/91 recoveries. Thus search affects apparent weight
sensitivity. Freeze settings before testing fresh tasks. No claim of
stable superiority or optimal epsilon follows from this pilot.

## 4R STAGE SEED DIAGNOSTICS | 2026-12-21

Same four expanded equal-link 4R graphs, unchanged objectives and equal
lock probabilities. No new offline IRIS construction. See
results/spatial4r/equal_multistart/README.md and summary.csv.
Online. Cross stage seeds 0 and 1. Use the lowest native cost of the
four 100/150 solves for each method before recovery evaluation. M1–M4
recovered 61/90/95/104 of 160 each. M4 beat M3 on three of four tasks.
Mean M4 length was 1.266 rad vs 1.070 for M1 (+18.4%). A single 400/600
solve gave 58/97/91/111 with M4 at 1.774 vs 0.927 rad (+91.3%).
The summed M4 query time for four solves was 80.14 s vs 36.26 s for
400/600, excluding graph setup. Timings include unequal parallel load.
The multi-run M1 is relatively weak. Against the 1000/1500 M1 mean
of 0.825 rad, multi-run M4 is 53.5% longer. Avoid a general length
claim. Both stages affect outcomes. A cheaper M4 route can recover
less often. Repeated seed tests on four tasks do not establish stable
superiority. For future tests freeze a common solver protocol before
evaluating new tasks and track M1 solution quality separately.

## 4R SOLVER AND COVER DIAGNOSTICS | 2026-12-21

See results/spatial4r/equal_factor/README.md. Same four equal-link tasks.
Offline. One extra screened parent per task raised safe design goal
coverage from 866 to 897 of 952. Task 2 used a verified inset bridge
after seed loss. Keep this exploratory exception visible.
Online. Original graph, increasing both stage budgets from 100/150 to
1000/1500 raised M4 from 95 to 103 of 160. Mean length fell from 1.760
to 1.189 rad, still 46% above matched M1. Task 1 had a feasible M3 route
cheaper under M4 than the original M4 result. Task 2 saw lower cost and
lower recovery. Fixed paths gained 2 or 3 M4 recoveries after expansion.
Fresh 100/150 planning on expanded graphs yielded 64/89/104/107 for
M1–M4. M4 lost to M3 on three tasks and gained 14 on the fourth.
No stable advantage established.
Expanded high-budget planning completed on all four tasks. M1–M4
recovered 56, 89, 94 and 106 of 160. M4 versus M3 had 2 wins, 1 tie
and 1 loss (25/27/29/25 vs 26/27/24/17). M4 averaged 1.231 rad vs
0.825 for M1 (+49.3%), 32.82 s per prepared query plus 5.31 s setup.
Across the two graphs, two budgets and four tasks, 6 of 16 M4 outputs
had a lower-cost feasible peer route under M4 by more than 1e-6.
Two of those six also had higher sampled recovery. This locates a
pipeline selection issue without isolating its stage. The other four
show why reducing objective cost cannot guarantee higher recovery.
These are repeated conditions on four tasks. Keep the main method
unchanged and report both solver sensitivity and length overhead.
Keep recovery labels out
of selection. Separate all repeated measurements from independent tasks.

## 2026-12-21 | [Equal-link 4R and current paper scope](../results/spatial4r/equal_02/README.md)

Current paper scope. Test whether the unchanged M4 objective improves
IRIS-only recovery consistently over M1 length, M2 kinematic and M3 safe
IK with modest length overhead relative to M1. Use equal single-joint
lock probabilities. Report task-level wins, ties, losses and the length
distribution. No length threshold has been specified. Constrained recovery
maximization and candidate reranking are future work.

The current custom spatial 4R uses standard DH a=[1,1,1,1] m,
d=[0,0,0,1] m and alpha=[90,-60,-90,0] degrees. Use scripts.spatial4R_equal
and results/spatial4r/equal_02/README.md. Earlier ftwmax pilots represent
a separate robot. Ignore the interrupted equal_01 generation.

Offline. Mean cover preparation 73.52 s. Safe goal sample coverage rose
from 264/952 to 866/952. Of 73 coverage failures across all methods,
39 had a covered goal but no slice route, 30 lacked a covered goal and
4 were near the numerical start boundary. For future expansion prioritize
locked-slice connections and goal gaps using independent design samples.

Online. Four tasks, 16 nominal successes and 640 locks. M1–M4 recovered
56, 72, 84 and 95 of 160. M4 vs M3 had 2 wins, 1 tie and 1 loss. Mean
length rose 59% vs M1, median task increase 9%. Task 2 was an outlier.
Increasing solver budgets shortened M4 on that task from 4.17 to 1.64 rad
but reduced recovery from 33 to 26 of 40. Keep diagnostics separate.
Evidence is insufficient to claim consistent gains. Read the report before
freezing a formal cohort. Older sections below are historical.

## 2026-12-21 | [4R IRIS-only objective](../results/spatial4r/iris_only_04/README.md)

Earlier 4R objective. Maximize recovery after a single joint lock inside
the frozen IRIS union. Count every scheduled lock. Disable outside-cover
recovery. Earlier fallback-inclusive totals are historical. The legacy
flag is reserved for reproducing those prior studies. See
results/spatial4r/iris_only_04/README.md for the model and results.

Offline. Larger free volume alone does not imply better slice connectivity.
Nested expansion preserves feasible slice paths under exact geometry.
Neither full coverage nor a perfect map makes an unnormalized weighted
length objective equivalent to maximizing the mean recoverable joint
fraction along normalized arc length.

Online. Replayed 2,560 locks on 32 saved paths without fallback. On the
four newer tasks M4 scored 87/160 and 89/160, M3 scored 84 and 85, and
arc-connected selection scored 91 and 94. It matched the best of four
paths per task on both grids across all eight tasks, ties included.
The result is candidate-limited. Test nested budgets, candidate reuse
and independent tasks before claiming optimality.

## 2026-12-21 | [4R path scoring](../results/spatial4r/arc_pilot_03/README.md)

4R path scoring pilot complete. See results/spatial4r/arc_pilot_03/README.md.
Four previous tasks were replayed separately from four new variations.
This remains exploratory. No full 30-task comparison has started.

Offline. New covers averaged 99.48 s and covered 863/1047 sampled safe
goal configurations. Shared task geometry averaged 4.38 s.

Online. All 16 new plans passed. On two different lock grids, each with
160 trials per rule, M4 recovered 99/99, M3 114/112, and arc-connected
selection 109/108. Ranking the same pool by M4 cost gave 101/101 and
length-normalized cost gave 109/108. Report slice and direct separately.
The four-candidate selector averaged 26.42 s prepared vs 6.52 s for M4.
Do not promote this selector to the default. This earlier study included
direct fallback and is retained for comparison. All 59 focused tests passed.

## 2026-12-21 | [4R expansion](../results/spatial4r/np_pilot_02/README.md)

4R expansion follow-up complete. Read results/spatial4r/np_pilot_02/README.md
before the initial pilot below. Three related tasks and one separate
obstruction diagnostic remain exploratory. No formal batch has started.

Offline. Two additional IRIS-NP parents per task raised safe goal sample
coverage from 270/809 to 706/809 on tasks 0–2 and 45/248 to 192/248 on
task 3. Tasks 0–2 averaged 94.77 s for total cover preparation and 1.55%
global free-space coverage. Goal samples and global draws differ.

Online. Face refinement and common direct fallback are active. The same
640 original locks gained 33 slice successes with no final outcome changes.
After replanning all 16 paths passed. M4 prepared time fell from 12.39 to
5.61 s on tasks 0–2, or 9.43 s including setup. Final M1–M4 recoveries were
70/77/77/73 of 120. M4 fell from 83 to 73, mostly joint 3. Task 3 scored
13/25/27/23 of 40. Do not infer a stable ranking. Check the alignment of
weighted path cost with recoverability at common arc fractions before
scaling up. Minimum monitored available memory was 43.4 GiB.

## 2026-12-21 | [Spatial 4R pilot](../results/spatial4r/np_pilot_01/README.md)

4R IRIS-NP pilot complete. See results/spatial4r/np_pilot_01/README.md.
Keep three related midpoint tasks and the extra goal-obstruction diagnostic
separate. No formal 30-task 4R ablation has run. The old 4R defaults remain.

Offline. Local covers averaged 46.27 s generation on the three tasks,
0.99% sampled global free-space coverage and 41.09% local coverage. M4
agreed with slice recovery on 144/144 independent covered locks. This
shares the same limited cover. Boundary refinement corrected 18 mismatches
on saved online states across all four tasks. Replan before generalizing.

Online. All 16 final nominal plans passed after tightening nominal convex
restriction tolerances. M4 averaged 12.39 s prepared and 17.68 s including
setup on the first three tasks. Slice recoveries M1–M4 were 48, 74, 74,
83 of 120. M2 and M3 weights coincided. Adding validated direct segments
in separate replay gave 58, 80, 80, 83. The diagnostic gave 16, 25, 29,
16 of 40 with direct checks. Safe goals outside local coverage changed
the ranking. Use shared direct recovery, goal-aware expansion and boundary
refinement before scaling up. Maintain the live 12 GiB available reserve.

## 2026-12-21 | Formal 3R benchmark

[Report and reproduction](../results/planar3r/formal_d12_30/README.md) · [Offline](../results/planar3r/formal_d12_30/offline.csv) · [Online](../results/planar3r/formal_d12_30/online.csv)

Use the 30-task D12 study for current direct and offset comparisons. Each
task has a different start and goal. Geometry screening rejected 15 large
graphs and one unsafe cover before enrollment. Retain the older six cases
as a separate pilot including two passages. The new 3D solver disables
optional preprocessing and intermediate result retention. This can change
rounded paths. The 2D solver is unchanged.

The planned IRIS-NP D12 study is complete. Older requests for full
VCC+NP2 and VCC+ZO batches are optional historical proposals. Only pilots
were run for those alternatives. No formal backend ranking is claimed.
Use the screened results only for direct and offset layouts. Consult
results/planar3r/formal_d12_30/REPRODUCE.md for the current commands.

### Offline

Audited task-specific IRIS-NP construction averaged 21.72 s. Mean sampled
free-space coverage was 89.66%. On 5,760 independent covered locks, grid
agreement for M2, M3 and M4 was 87.55%, 88.19% and 93.72%. M4 recall was
86.48%. Both grid-negative M4 positives yielded validated paths. Of the
360 misses, 312 lacked connected slices and 48 lacked covered goals.

M4 precision against the grid was 99.91%. Joint 3 accounted for 220
of the 360 missed recoveries. Sampling cannot certify the entire cover.

### Online

120/120 nominal plans succeeded. A prepared M4 query averaged 8.64 s.
Allow 13.39 s for shared task geometry when the cache is empty, for a
mean of 22.03 s with a suitable cover or 43.75 s including cover generation.
Changing endpoints can invalidate both preparations. The offline audit's
standalone map timer and screening graph timer overlap this computation.

M1 to M4 recovered 442, 546, 563 and 635 of 900 locks each. M4 recovery
median was 11.57 ms and P95 was 117.25 ms including grid fallback. Gains
over M3 were concentrated in joints 2 and 3. Joint 1 fell from 171 to
144 of 300. Preserve task-level paired analysis when extending this work.

Prepared mean times for M1 length, M2 kinematic, M3 collision and M4
connected were 11.71, 9.27, 9.24 and 8.64 s. Mean lengths were 5.55,
6.86, 7.25 and 6.81 rad. M1 uses approximate rounding. Another method
found a shorter path in 7 tasks.

Final recovery rates were 49.11%, 60.67%, 62.56% and 70.56%. M4 beat M3
by 8.00 percentage points (20 wins, 3 ties, 7 losses, paired task bootstrap
95% interval +2.33 to +13.33 points) with 6.1% shorter mean paths. M4
had 604 slice successes and 31 rescues from 90 grid calls. Mean response
was 35.97 ms across all attempts. Of 265 failures, 203 were unreachable,
3 had only colliding goals and 59 had no route found. A search failure
does not prove infeasibility. See online_summary.json and joints.csv in
results/planar3r/formal_d12_30/ for paired and per-joint results.

Online M4 weight comparison on the same 30 tasks is complete. For epsilon
0.01, 0.10, 0.50 and 1.00, mean lengths were 6.81, 6.33, 5.78 and 5.52 rad
and final recoveries were 635, 607, 539 and 528 of 900. Keep 0.01 primary.
See results/planar3r/formal_d12_30/tradeoff.csv. All 210 nominal plans
passed across both batches, with 6,300 fault trials. Minimum sampled
available RAM was 39.28 GiB. The selected suite passed 101 tests.

## 后续场景选择（2026-12-20）

后续主对比优先选直达、偏置等计算量可控的场景。正式求解前先对各候选场景做几何预检，记录分区后可达节点数、有向边数及目标数。3R 当前 D12 同图协议建议以 1,000 节点、5,000 条有向边为初步筛选参考，超过任一项优先列入独立压力测试，不默认调度。该阈值是本轮经验值。先按几何规模固定主对比名单，归档排除原因，所有方法使用同一名单，避免按恢复成败挑选样本。4R、7R 分别从小图单例估计时间和内存，再确定各自预算。本轮已启动的六场仍按原协议完整报告。

D12 的两个窄通道分别有 8,418 和 15,006 条边，四个直达与偏置场景有 3,176～4,278 条边。相同模型、起终点和障碍物下，分区数随锁定角区间碎片化变化。障碍物数不能代替图规模预检。三维名义规划、共享几何准备、故障后二维在线恢复应分开计时。

## 什么时候交给 9950X3D 工作站运行

**2026-12-19 原 NP 正式批次已完成，30 组中 29 组可配对。2026-12-20 已完成 VCC 批量生成器和双场景预试，参数尚未冻结。** 下文“本机首轮”和“本机复核”指原设备（容器上限约 7.57 GiB）。9950X3D 是接手实验的 Linux 工作站，另有项目共用。派发前先核实实时负载，避免两台机器重复启动同一批次。

| 工作类型 | 建议安排 |
|---|---|
| 代码修改、单元测试、已有 JSON/CSV 分析、绘图和论文整理 | 在原设备完成即可。 |
| 原设备出现 OOM、图规模接近第 20 组（88 节点、2774 条有向边）、VCC 新覆盖规模未知 | 优先交给 9950X3D 做独立预试或诊断，记录峰值 RSS 和求解器状态。内存增加不能保证消除数值故障。 |
| 原 NP 的 30 组正式重跑、VCC 两场景预试、NP2 和 ZO 批量生成及正式对照 | 优先在 9950X3D 排期。三套正式对照留在同一设备，固定线程和协议。若资源紧张，等待空闲或在该设备续跑，不跨机拼接计时。 |

### 工作站配置与可用资源

| 项目 | 9950X3D 工作站 |
|---|---|
| 系统与 CPU | Ubuntu 22.04.5 LTS，x86_64，Linux 6.8.0-149-generic，AMD Ryzen 9 9950X3D，16 核 32 线程 |
| 内存与磁盘 | 系统可见内存 60 GiB，交换空间 2 GiB。项目所在 NVMe 分区 3.7 TiB |
| GPU | NVIDIA GeForce RTX 5090，驱动报告 32607 MiB 显存。当前 3R GCS / MOSEK 任务主要使用 CPU 和系统内存，无需预留 GPU |
| 运行环境 | 原生 Linux 独立虚拟环境，无 Docker 容器。Python 3.12.13，Drake 1.60.0，MOSEK 11.1.11。与下文原设备镜像版本不同 |
| 科学计算依赖 | NumPy 2.5.5，SciPy 1.18.1，NetworkX 3.7，Shapely 2.2.0，trimesh 5.1.1，Matplotlib 3.11.2 |
| 本机启动 | 在仓库根目录执行 `source ~/.venvs/planar3r-drake/activate-planar3r.sh`，沿用下文批次参数，跳过容器的 `cd /workspace`。激活脚本和许可证仅保留在工作站 |
| 并发设置 | 本项目一次一个实验进程，`PLANAR3R_MOSEK_THREADS=2`、`OPENBLAS_NUM_THREADS=1`、`MALLOC_ARENA_MAX=2`、`MPLBACKEND=Agg` |

**共享内存安排。** 2026-12-19 17:55 EST 快照显示约 39 GiB 可用内存、1.2 TiB 剩余磁盘。每次开跑前用 `free -h` 查看 available，用 `df -h .` 复查磁盘。建议给系统和另一项目至少保留 12 GiB 可用内存，另留运行波动余量。预计峰值放不下时推迟，峰值未知时先单场景监测。运行中若可用内存低于 12 GiB，停止本项目进程并保留已写入的记录，勿操作另一项目。此阈值是调度建议，基准脚本未内置自动停机。

**实测依据。** 代码 `5430327`，60 份冻结输入校验通过，MOSEK 许可及混合整数锥求解通过，指定测试 50/50 通过。原 NP 双开关单组 `circle_direct_01`（56 节点、1156 条有向边）用时 35.95 秒，进程峰值 RSS 3.34 GiB，两法名义成功，第二法命中缓存。纯切片为 19/30 与 6/30，含后备为 19/30 与 7/30。该峰值仅适用于本次验收，不能作为第 20 组、VCC 或整批上限。试跑目录保留在工作站，正式实验已从第一组另开目录完成。

## 历史任务清单（以文首 2026-12-21 的结论为准）

| 顺序 | 任务 | 完成条件 |
|---|---|---|
| 已完成 | 本机修复后 SSM、区间传播、旧 IRIS-NP 覆盖上的双方法首轮 30 组及 12 组复核 | [实验说明](../results/planar3r/ssm_fixed_connected_30/README.md)、[首轮](../results/planar3r/ssm_fixed_connected_30/summary.csv)、[复核](../results/planar3r/ssm_fixed_connected_30_replay/summary.csv)、[合并索引](../results/planar3r/ssm_fixed_connected_30/exploratory_comparison.csv) |
| 已完成 | 本机 VCC 接口预试 | 两后端在 circle_direct_01 和 rectangle_passage_01 均返回凸区域。尚未测正式覆盖率或据此规划 |
| 1 已完成 | 9950X3D 工作站核对代码、数据和许可，完成独立单组试跑 | 测试、许可实际求解、JSON 和缓存检查通过。资源记录见上表 |
| 2 已完成 | 使用原有 NPZ，30 组从第一组开始统一打开两个新开关 | 每个场景重新运行两法，保留失败。重点查第 20 组 rectangle_direct_05 及第 12 组 circle_passage_02。此步无需等待新 IRIS |
| 3 已预试 | 实现 VCC 批量生成器，再做两个代表场景的覆盖、连通性和资源预试 | 独立输出 NP2、ZO 检查点，先核对碰撞模型、数值安全和图规模，再冻结设置。详见下方 VCC 节 |
| 4 | 分别生成 30 组 VCC+NP2 和 30 组 VCC+ZO 的三维覆盖，使用同一机器、同一正式命令各跑一次 | 含旧 NP 参考共 3 套覆盖 × 30 场景 × 2 方法，最多 180 条名义轨迹、5400 次锁定。每套单独报告，不跨设备混算耗时 |
| 5 | 回传并检查 | 按末尾模板登记进度，交回清单、日志、协议、数据、检查点及失败复现信息。先完成 3R 再评估 4R/7R |

### 本机结果的使用范围

首轮只开 `--connectivity-map`。可靠性方法名义成功 26/30，最短路径 19/30，交集为 18 组。另有 11 组至少一边目标投影失败，余下 1 组两边 MOSEK 求解失败。对未配对的 12 组，两法同时增加 `--require-goal-sample` 复核，11 组恢复配对。复核第 8 组起显式设 MOSEK 线程数为 2。下表斜杠两侧按可靠性 GCS、最短路径 GCS 顺序列出，长度单位 rad。

| 数据 | 每法锁定次数 | 纯切片成功 | 加补充成功 | 平均长度 | 运动学 R | 连通性 R |
|---|---:|---:|---:|---:|---:|---:|
| 首轮 18 个配对 | 540 | 344 / 168 | 374 / 261 | 6.225 / 5.002 | .853 / .800 | .720 / .475 |
| 复核新增 11 个配对 | 330 | 211 / 92 | 227 / 173 | 6.177 / 4.987 | .852 / .796 | .721 / .462 |
| 探索性合计 29 个配对 | 870 | 555 / 260 | 601 / 434 | 6.207 / 4.997 | .852 / .799 | .720 / .470 |

合计纯切片 63.79% 对 29.89%，含补充 69.08% 对 49.89%。后者按场景 26 胜、3 平、0 负。该合计包含事后筛选和线程变化，论文正式主表待统一重跑。不要按成功次数择优挑选批次。旧实验中 297/900 对 321/900 来自不同协议，不宜归因于单一改动。

### 本机故障与下一步诊断

- circle_passage_02 首轮邻接 LP 返回 HiGHS Unknown。现有代码对未知状态改求最小非负统一松弛并复核约束，3 对最大违反量 1.92e-10，小于 1e-8。原始日志前段保留报错，续跑最终查看 retry_exit.txt。
- rectangle_direct_05 有 88 个节点、2774 条有向边。首轮两边第一阶段求解失败。复核 16 个目标全部通过样本筛选，容器曾出现 exit 137 且 memory.events 的 oom_kill 增加 1，容器上限约 7.57 GiB。降低线程后长度法成功，可靠性法仍 solver_failed。复核最终查看 limited_exit.txt。故障前存在可行路径，不能将可靠性法失败解释成无解，也不能断言内存是全部原因。
- 新设备先记录同一容差下两阶段 MOSEK 的 termination、rescode、solution_status、optimizer_time、候选数、图规模和内存。若仍失败，另开诊断批次检查模型尺度、冗余约束和数值停滞。主批次保留原记录，不临时改一侧的容差或预算。
- 仅在复现历史过程时才用 `--replay-failures` 指向首轮目录。正式批次从头对所有场景启用安全样本筛选。若发生事后修复，记录代码版本并另开输出，不将复核写回首轮。

## 要运行的正式批次

复用原 30 个已完成的 3R 场景和原名义起终点。关节失败概率为 (1/3, 1/3, 1/3)，代码传入关节可靠性 (2/3, 2/3, 2/3)。两种方法都运行原两阶段 GCS，使用同一可靠性分区图、目标集合、MOSEK 相对锥间隙容差 1e-4、每阶段 100 条候选路径 / 150 次采样上限。长度基线把边的长度权重设为 1。新批次通过锁定角可恢复区间直接划分各 IRIS 父区域，按具体关节集合赋分。每套覆盖内两种方法共享图和目标集合，跨覆盖无需相同。

故障条件为各自名义轨迹累计弧长的 1/11 到 10/11，每处分别锁定 J1、J2、J3。每种方法最多 900 次恢复试验。恢复优先用现有 IRIS 切片图进行最短路径 GCS。只有存在安全目标但切片图没有连接时才启用网格后备。后备固定锁定角和两个端点，按 121、301 网格依次搜索并验证路径，默认每次 0.5 秒 Linux 计时器预算（含网格搜索和验证）。原生扩展调用可能延迟 Python 信号处理，程序记录实际时间，超过预算的结果不会按成功计入。后备路径是验证过的可行折线，没有再进行额外 GCS 优化。不要把后备路径长度与最短恢复路径混称。正常恢复不会重建二维 IRIS。

配对几何（可靠性分区后的凸区域、边、目标凸包）只为每场景构建一次，复用到第二种方法，然后释放引用。这个缓存是进程内的。当前正式方案复用已存三维 IRIS，不会在线膨胀区域。更密的离线 IRIS 覆盖可事先准备为同名 NPZ，再用 --checkpoints 指向该目录，单独开一个对照输出。不要将旧正式试验里的失败路径作为某一种方法专属的加密种子。

## 迁移前检查

- 复制当前工作树，包括未提交的新脚本和原始 30 组结果，不要只拉最新 Git 提交就启动。下载或复制下面两个目录中的数据。场景元数据来自第一目录，检查点来自第二目录。
  - results/planar3r/obstacle_benchmark_gap1e4_lock10/ 中的 30 个完成场景 JSON。
  - results/planar3r/obstacle_benchmark/ 中对应的 30 个同名 NPZ。
- 运行脚本是 scripts/planar3R_equal_failure_benchmark.py。它还依赖 scripts/planar3R_recovery_coverage_audit.py 中的网格和碰撞验证、scripts/planar3R_obstacle_rerun.py 中的共同求解设置，以及更新后的 3R 规划入口。保留整个仓库目录结构。
- 使用 Linux Drake 环境。本机使用 config/Dockerfile.drake 对应的 Drake 镜像和 Python 3.12。Windows 上从 Docker Desktop 运行 Linux 容器。确认 pydrake、NumPy、SciPy、NetworkX、Shapely、trimesh 可用，以及容器可写 /workspace/results。
- 另一台机器需要自己的可用 MOSEK license，按授权要求挂载，设置 MOSEKLM_LICENSE_FILE。不要传许可证到 Git。记录机器 CPU、物理内存、Docker 内存/CPU 限制、Drake 和 MOSEK 版本。正式结果需要同机器两法配对。
- 先用 --limit 1 在独立目录试跑，确认两法成功写入 JSON，第二种方法的 geometry_cache_hit 为 true，输出中包含 slice_success 和 total_online_seconds。不要把试跑目录用于正式批次。

### 同步清单

复制当前工作树中 scripts/、gcs/、tests/、config/、docs/、SSM_FIX_LOG.md 及两个输入目录，保留项目根目录的 Python 模块和包结构。同步新增的 ssm_geometry.py、planar3R_ssm_interval_audit.py、planar3R_merge_audit.py、planar3R_vcc_probe.py、summarize_planar3R_connected.py、tests/test_planar3r_connected.py 和所有修改过的求解器文件。不要依赖旧 Git HEAD。历史复核需另带两个 ssm_fixed_connected_30* 目录和 results/planar3r/planar3r_ssm_interval_audit.csv。排除 licenses/、*.lic、虚拟环境、归档和机器私有配置。不要交换认证信息。可用 config/Dockerfile.drake 从仓库根目录构建 Linux 镜像。

[冻结输入校验清单](PLANAR3R_FROZEN_INPUTS.sha256) 包含 30 个 JSON 和 30 个 NPZ 的原始字节摘要。直接复制输入，避免工具自动转换 JSON 换行。若摘要不一致，先对比文件和来源。代码迭代后也要留下 Git diff 与未跟踪文件的副本。

本机在临时目录验证了下面的单组流程，四组测试共 50 项，circle_direct_01 两法均生成 30 条恢复记录，共用缓存且两份 CSV 均存在。样本筛选生效后的含补充结果为 19/30 对 7/30，仅作验收参考，不要求另一台机器逐值相同。

## 容器命令

在仓库已挂载成 /workspace、许可证已可用的 Linux 容器内执行：

下列命令采用统一的 2 线程作为建议起点。可在预试后一次性确定不同配置，整套正式对照中保持一致。镜像默认工作目录为 /workspace。使用专用 Bash 终端，先设置设备自己的 MOSEKLM_LICENSE_FILE。

```bash
set -euo pipefail
cd /workspace
sha256sum --quiet -c docs/PLANAR3R_FROZEN_INPUTS.sha256
export MPLBACKEND=Agg OPENBLAS_NUM_THREADS=1 MALLOC_ARENA_MAX=2 PLANAR3R_MOSEK_THREADS=2
src=results/planar3r/obstacle_benchmark_gap1e4_lock10
np=results/planar3r/obstacle_benchmark
base=results/planar3r/formal_connected_v1
mkdir -p "$base"
python3 -B - <<'PY'
import json, sys, importlib.metadata as md
from pathlib import Path
from scripts.planar3R_iris_regions import load_iris_checkpoint
from pydrake.planning import IrisFromCliqueCoverOptions, IrisNp2Options, IrisZoOptions
from pydrake.solvers import MosekSolver
print(sys.version, md.version("drake"))
s = MosekSolver()
assert s.available() and s.enabled() and s.AcquireLicense() is not None
root = Path("results/planar3r")
files = sorted((root/"obstacle_benchmark_gap1e4_lock10").glob("*_??.json"))
assert len(files) == 30
for file in files:
    d = json.loads(file.read_text())
    polys, meta = load_iris_checkpoint(root/"obstacle_benchmark"/(file.stem+".npz"))
    assert d["complete"] and file.stem == d["scene"] and d["goal"] == [1.5, 1.5]
    assert d["obstacles"] == meta["model"]["obstacles"] and polys
print("30 paired inputs verified")
PY
for t in test_ssm_periodic_projection test_planar3r_connected test_iris_regions test_two_stage_gcs; do
  python3 -B -m unittest discover -s tests -p "$t.py"
done

run_connected() {
  local checkpoints="$1" out="$2" rc
  shift 2
  mkdir -p "$out"
  if python3 -B -u -m scripts.planar3R_equal_failure_benchmark \
      --source "$src" --checkpoints "$checkpoints" --output "$out" \
      --connectivity-map --require-goal-sample --fallback-seconds 0.5 "$@" \
      2>&1 | tee -a "$out/run.log"; then
    rc=0
  else
    rc=$?
  fi
  echo "$rc" > "$out/exit_code.txt"
  if ((rc != 0)); then return "$rc"; fi
  python3 -B -m scripts.summarize_planar3R_obstacle_benchmark "$out" --write-csv | tee "$out/summary.txt"
  cp "$out/summary.csv" "$out/obstacle_summary.csv"
  python3 -B -m scripts.summarize_planar3R_connected "$out" | tee "$out/connected_summary.txt"
}
run_connected "$np" "$base/smoke_np" --limit 1
```

检查试跑后，在同一 Bash 会话中执行。下方两套 VCC 命令仅在对应目录有全部同名 NPZ 后执行。

```bash
run_connected "$np" "$base/np"
# run_connected "$base/checkpoints_np2" "$base/np2"
# run_connected "$base/checkpoints_zo" "$base/zo"
```

两个汇总器都写 summary.csv。上述顺序先另存 obstacle_summary.csv，最后保留连通性版本。逐场景 JSON 的 mean_path_reliability 来自原运动学地图，论文中的连通性均值用 summary.csv 的 connected_R。连通性汇总器依赖当前代码和原相对路径下的检查点，结果回传时一并保留。若切换脚本、输入或线程设置，使用新的输出根目录。protocol.json 未覆盖全部环境变量和文件内容。

用 Bash 执行以上命令。中断后以完全相同的参数和目录重跑，可以保留已写入的名义和恢复记录。运行期间不要对同一个目录启动第二个进程。日志中的 COMPLETE 表示该场景已跑完两种方法。不要在看到正式结果后改变默认预算再覆盖原输出。需做切片-only 对照时，同一批记录已经保存 slice_success，可直接统计，无需重跑。设 --fallback-seconds 0 的独立运行只用于验证或时间对照。

## 检查和分析

- 主指标：同场景两种方法都成功的名义轨迹上，按场景、关节编号和归一化弧长进度配对，统计切片-only 和加入后备后的恢复成功率。分别列出后备救回数、超时数和未找到路径数。分关节报告结果。等概率设定下三关节等权。
- 次指标：同一配对样本的名义路径关节空间长度和新地图上的弧长加权平均 R。名义失败另列原因，不作为可靠性效果的主要结果。
- 时间：分别报告共享几何准备时间、第一/第二阶段、切片恢复、后备和总在线恢复时间，至少给中位数、第 95 百分位和最大值。两法先后顺序固定，首法的 plan_wall_seconds 包含共享构图；对比求解请单独使用阶段耗时。第二法的缓存节省不能解释为长度目标本身更快。
- 内存：worker_peak_rss_kib_so_far 是 Linux 进程高水位，适合报告整批峰值；不是逐方法独立峰值。若要公平比较两法峰值，用隔离进程、同一图与设备限制单独测量。保存退出码、日志、summary.csv、summary.txt、protocol.json 与逐场景 JSON。
- 默认预算限制的是每次网格后备。两阶段的候选预算与旧批次一致，不能解释为固定 wall-clock 上限。当前旧概率重跑约 23 分钟，仅作同机器参考。新设备先测一组，再估全批时间。
- 历史基准：旧概率的纯切片恢复为 297/900 对 321/900；独立网格诊断补证后为 488/900 对 444/900。该诊断没有 0.5 秒在线预算，不能直接代替这次正式结果。逐次重建二维 IRIS 的旧批次已按用户要求停止，不需要恢复。


## 新设备离线覆盖对照：VCC + IRIS-NP2 vs. VCC + IRIS-ZO

**2026-12-20 筛选后 D12 四法重新规划完成。** [结果与计时](../results/planar3r/ablation_3r_d12_01/README.md) · [逐场统计](../results/planar3r/ablation_3r_d12_01/scenes.csv)。24 条名义路径、720 次恢复全部核验。M1～M4 最终分别成功 101、106、111、129 次，各 180 次。排除最后矩形窄通道的前五场为 84、89、96、108 次，各 150 次。M4 比 M3 成功率高 10 个百分点，平均路径长约 14.9%。同一起终点、六场试验，不足以外推。M1 在圆形偏置和矩形直达未取得四法最短路径，保留舍入质量限制。

M4 单次名义规划扣除几何准备后均值 486.8 秒、中位 152.1 秒，直达与偏置均值 131.2 秒。矩形窄通道 M4 用时 1,844.6 秒。总运行 3 小时 42 分 26 秒，主服务峰值 30.54 GiB，主机可用最低 15.92 GiB，无 OOM。下一轮按前述几何筛选原则，增加不同起终点的中小场景。

**2026-12-20 二维切片优化。** [配置和复验](../results/planar3r/np_seeding_replay_02/README.md) · [优化对比](../results/planar3r/np_seeding_replay_02/comparison.csv)。启用最近安全逆解直达验证、包含区域去重和带替代连接的冗余边裁剪。2,880 次切片成败、最终成败均与原回放一致，成功路径均通过独立验证。D12 平均在线恢复 91.9 → 28.6 ms，D24 为 249.0 → 64.7 ms。此优化只适用于非周期二维故障切片。

**2026-12-20 固定路径恢复回放已完成。** [复现与结论](../results/planar3r/np_seeding_replay_01/README.md) · [逐状态配对](../results/planar3r/np_seeding_replay_01/paired.csv) · [汇总](../results/planar3r/np_seeding_replay_01/summary.csv)。24 条名义路径 × 30 个锁定状态 × 四套恢复覆盖，共 2,880 次。A、筛选后 D12、D16、D24 均成功 470/720，逐个状态成败完全相同。纯切片成功 282、385、394、413 次，网格调用 254、151、142、123 次，平均在线耗时 26.8、91.9、144.1、249.0 毫秒。D24 替代 131 次网格救回，其中 J3 占 78 次。250 个失败中 160 个无逆解、24 个逆解全碰撞、66 个切片和网格都没找到路径。没有后备超时。两场并行，实验采样峰值 2.38 GiB。

保留 A 作为低延迟基线，先在相同锁定状态上检验 D12 的二维切片冗余区域与边裁剪。此轮只换恢复覆盖，没有验证新地图对名义路径选择的影响。

**2026-12-20 IRIS-NP 自适应选种离线对照。** [复现和安全记录](../results/planar3r/np_seeding_01/README.md) · [原始四组](../results/planar3r/np_seeding_01/summary.csv) · [安全筛选后](../results/planar3r/np_seeding_01/filtered_summary.csv) · [独立复测](../results/planar3r/np_seeding_01/repeat_summary.csv)。同六场、不同锁定样本，A 固定种子、B 自由空间、C 优先安全目标、D 优先锁定路径缺口再回退至 C。D24 原始两场有碰撞误收，按独立碰撞筛查剔除三个新增区域后复检通过。后续使用各场 filtered12.npz、filtered16.npz 或 filtered24.npz，避免直接加载原始 D24。复测 A、D12、D16、D24 召回分别 342、482、493、510 / 573，J3 从 114 增至 231 / 259，未观察到假阳性。D24 平均自由空间覆盖率 92.9%，最大图 38,524 边。D16 到 D24 新增的 17 个复测成功全部来自圆形窄通道。

本轮只运行离线检查与建图。优先固定上轮 24 条名义路径，比较 A 和筛选后 D 的切片、网格调用、最终成功和在线耗时，暂不在大图上直接启动全量 GCS。设计、评估、复测各 1,152 个锁定条件，均为同六场内的新抽样，不与上轮计数合并。

**2026-12-20 四方法同图消融预实验已完成。** [复现说明](../results/planar3r/ablation_3r_01/README.md) · [逐场数据](../results/planar3r/ablation_3r_01/scenes.csv) · [按关节统计](../results/planar3r/ablation_3r_01/joints.csv) · [独立离线检查](../results/planar3r/ablation_3r_01/independent_summary.json)。后续统一使用安全内缩、保留起点的 IRIS-NP。复用下方六场，未加桥。按 M1 长度、M2 运动学、M3 安全目标投影、M4 锁定切片连通排列，纯切片成功 54、55、72、101 次，含后备成功 103、118、129、120 次，各 180 次。24 条名义路径全部成功，四法图与候选目标哈希逐场一致。共用各地图分界和稀疏邻接，不能与下方旧图结果合并。

独立 1,152 个锁定条件，301/501 网格找到 553 条路径。M4 检出 339 条，漏判 214 条中 52 条无覆盖内安全目标，162 条端点覆盖但切片不连通。J3 占 145 条漏判。M3 最终成功最多，M4 后备调用最少，未证实 M4 全面占优。矩形窄通道 M1 路长 7.709 rad，M4 为 6.358 rad，正式 30 场前先核对候选舍入和终点选择。并行两场，主服务采样峰值 17.98 GiB，主机最低可用 27.60 GiB，无 OOM。

**2026-12-20 六个新场景的 IRIS-NP 验证。** [方法和复现](../results/planar3r/heldout_3r_01_start/README.md) · [逐场结果](../results/planar3r/heldout_3r_01_start/scenes.csv) · [加桥配对](../results/planar3r/heldout_3r_01_start/paired.csv)。[统一内缩组](../results/planar3r/heldout_3r_01/README.md)在两组偏置和矩形窄通道丢失起点，另外三场的连通性、运动学、长度法最终分别成功 64、44、42 次，各 90 次。求解前另设保留起点组，复用同一批原始区域，对包含起点的区域把各面内缩量限制在起点余量的一半以内。两组不可合并计数。

保留起点组 18 条名义路径均成功。按上述方法顺序，纯切片分别成功 104、54、42 次，含后备成功 130、113、99 次，各 180 次。连通性法在两组偏置均落后于运动学法。运动学法独立分区，比较包含图结构差异。四场共 360 对固定锁定状态，桥接使网格调用从 138 降为 113，减少的 25 次均为 J3，最终成败全部不变。下一步优先分析偏置场景的各关节失败与路径绕行，再用独立种子验证。此批为探索性结果，不能代替 VCC 正式对照。

两组并行，每组限 24 GiB、禁用本组 swap，系统可用内存最低约 20 GiB，系统 swap 一度用满，无实验 OOM。圆形窄通道连通性图 5,032 边，保留起点组两阶段共 684 秒，运动学图 658 边、4.64 秒。共享主机建议串行跑这类大图。

**2026-12-20 第 11 轮固定轨迹恢复对照。** [结果与命令](../results/planar3r/formal_connected_v1/vcc_pilot_11/README.md) · [逐次配对](../results/planar3r/formal_connected_v1/vcc_pilot_11/replay/paired.csv)。第 08 轮全部 240 个条件和第 10 轮窄通道 120 个条件各用两套覆盖重新恢复，360 对最终成败均一致。ZO 可靠性法在窄通道上，固定第 08 轮轨迹时两套均为 18/30，固定第 10 轮轨迹时均为 21/30。第 10 轮轨迹的 J3 前七处由网格救回转为纯切片成功。下一步建议在未参与调参的场景上检验名义路径选择与后备依赖，不将两场景结果外推到 30 组。

**2026-12-20 第 10 轮几何桥接。** [方法与复现](../results/planar3r/formal_connected_v1/vcc_pilot_10/README.md) · [第 08 / 10 轮对比](../results/planar3r/formal_connected_v1/vcc_pilot_10/bridge_comparison.csv)。保留第 08 轮全部父区域。圆形场景受第一连杆碰撞面阻隔，非周期图表下不桥接。窄通道每个后端加一个保守验证的关节空间盒。ZO 冻结连通数 3→8/43，新增均为 J3；NP2 仍为 8/43。两套桥接后均有 23 个条件在三维图上连通、锁定后断开。下一步可固定名义路径，仅在故障恢复阶段引入桥接，区分轨迹变化与切片收益。仍为预试。

**2026-12-20 锁定条件筛选与连通分量对照。** [第 08、09 轮复现与诊断](../results/planar3r/formal_connected_v1/vcc_pilot_09/README.md) · [汇总](../results/planar3r/formal_connected_v1/vcc_pilot_09/pilot_summary.csv)。第 08 轮用每场景 384 个独立锁定条件筛选，可靠性法 NP2、ZO 分别恢复 38/60、37/60。第 09 轮再要求全部父区域与名义起点连通，分别为 36/60、34/60，求解变慢。原 NP 同两场景为 42/60。窄通道 ZO 候选池已有多个分量，建议下一步从场景几何构造桥接区域，继续隔离冻结评估样本。暂未冻结正式参数。

**2026-12-20 目标引导与在线试跑。** [方案与复现步骤](../results/planar3r/formal_connected_v1/vcc_pilot_07/README.md) · [在线对比](../results/planar3r/formal_connected_v1/vcc_pilot_07/comparison.csv)。新增 scripts/planar3R_vcc_guided.py。第 06 轮的六区域 ZO 窄通道图达到 23358 条边。第 07 轮改用四区域和图规模筛选，窄通道 NP2 / ZO 分别为 818 / 696 条边。两场景共 8 条名义路径全部成功，240 次锁定记录完整，135 条已保存路径通过逐段复核。可靠性法含后备恢复分别为 38/60 和 35/60，原 NP 同场景为 42/60。窄通道 ZO 在 43 个冻结条件中只有 4 个覆盖了安全目标。下一步用独立设计样本评估锁定后的目标覆盖，避免用历史失败路径选种子。暂未启动 30 组 VCC 正式批次。

**2026-12-20 工作站预试。** [四轮设置、结果和复现命令](../results/planar3r/formal_connected_v1/vcc_pilot_04/README.md) · [离线指标](../results/planar3r/formal_connected_v1/vcc_pilot_04/audit/metrics.csv) · [锁定端点](../results/planar3r/formal_connected_v1/vcc_pilot_04/audit/lock_endpoints.csv)。原始 NP2 和 ZO 都发现碰撞误收。统一内缩 0.04 rad 后，四套新区域抽检未发现碰撞，但矩形窄通道 43 个有安全目标的冻结锁定条件中仅连通 0 / 2 个，原 NP 为 27 个。ZO 分区图达 10834 条有向边。下一步先改善目标覆盖和锁定切片连通性，再评估图规模。禁止把预试数据当作正式恢复率。

原 NP 的 rectangle_passage_01 也存在碰撞误收。独立复核原正式批次保存的 59 条名义路径和 1059 条成功恢复路径，全部通过保守递归分段检查。保留原数据，区域整体安全性仍未得到证明。

现有 scripts/planar3R_vcc_probe.py 只做兼容性检查，不写 NPZ。Drake 入口在 pydrake.planning。以下命令复现本机试验，不与正式在线计时并行。

```bash
for scene in circle_direct_01 rectangle_passage_01; do
  for backend in np2 zo; do
    python3 -B -m scripts.planar3R_vcc_probe "$scene" "$backend" 2>&1 | tee "$base/probe_${scene}_${backend}.log"
  done
done
```

预试设置为 seed 31000、单线程、35 个可见性采样点、单轮 VCC 和单轮膨胀、边检查步长 0.02、配置空间裕度 0.02。每个场景用 500 个共同位形抽查解析与 Drake 碰撞判定。本机四次各返回一个区域，圆形场景 NP2 有最近碰撞子问题求解警告。正式覆盖预算尚未确定。批量程序要保存后端、随机种子、停止条件、实际停止原因、求解警告、用时和内存，使用独立随机样本检验每套区域并排查误收的碰撞点。区域数相同不能说明无碰撞覆盖相同。检查固定起点、目标样本覆盖和起点分量，避免只比较总体积。

目的：在允许较高离线开销的前提下，测试使用哪种凸区域膨胀后端，能够用相近的区域预算得到更好的锁定切片连通性，并控制后续 GCS 的时间和峰值内存。VCC 指 Drake 的 IrisInConfigurationSpaceFromCliqueCover。两种后端分别使用 IrisNp2Options 和 IrisZoOptions。此项仅完成预试，正式批次为可选扩展，当前等失败概率脚本已支持读取外部检查点，批量入口为 scripts/planar3R_vcc_batch.py。

1. 先在一个圆形和一个双矩形窄通道场景做预试。用 Drake 的实际场景碰撞模型构造 VCC CollisionChecker，沿用机器人几何、障碍物尺寸与姿态、关节角图表、连杆碰撞裕量和自碰撞设置。把生成的三维凸多面体通过现有 save_iris_checkpoint 写成同名 NPZ，保留场景匹配所需的 model 元数据。两种后端各自保存到独立目录。
2. 主比较固定 VCC 的随机种子、采样与可见性检测设置、覆盖停止阈值、轮数或区域数量预算，以及两后端可对齐的安全裕量和统计验证设置。记录实际区域数量和停止原因，不把覆盖阈值当作已经达到的覆盖率。如需严格隔离单区域膨胀效果，可额外固定相同的 clique 或初始椭球分别调用两个后端；完整 VCC 的后续采样可能因前面生成的区域不同而分叉。
3. 保留原种子 + IRIS-NP 的检查点作为参考。若要区分改进来自 VCC 选区还是膨胀后端，可再加 VCC + IRIS-NP 对照。冻住参数后，用同一套 30 个场景、相同的关节失败概率 1/3、两阶段求解设置和锁定进度，使用 --checkpoints 分别指向两套或多套 NPZ。每套使用独立 --output。后备预算和触发条件保持一致，分别报纯切片和加入后备后的结果。
4. 首先离线测覆盖：记录 IRIS 生成时间、区域数、每区约束面数、总面数、检查点体积，并用共同的独立样本估计无碰撞覆盖和区域碰撞抽检结果。再记录可靠性求交后的区域数和图边数。建议用同一批冻结的故障位形、锁定角和安全目标先单独测切片连通率，隔离覆盖差异；完整实验再从各方法新轨迹取配对故障样本。
5. 在线比较同机器上的两阶段求解时间、切片恢复时间、后备触发率和额外时间、恢复成功率。时间报告中位数、P95 和最大值。各 VCC 后端在独立进程中测峰值 RSS，区分离线生成和在线求解，并记录容器资源上限。用实际的在线结果判断少面数、少区域是否抵消了更多区域重叠带来的图边开销。

参考：Drake https://drake.mit.edu/doxygen_cxx/group__planning__iris.html
论文：https://arxiv.org/abs/2410.12649


## 接手速查：代码、数据和验证

### 较早的实验与输入来源

| 目录 | 用途 |
| --- | --- |
| results/planar3r/obstacle_benchmark/ | 保留 30 份原始三维 IRIS NPZ，供等概率实验复跑。初版逐组结果和日志已移至 archive/planar3r_superseded_20261218/obstacle_benchmark/。 |
| results/planar3r/obstacle_benchmark_gap1e4_lock10/ | 旧概率、统一 MOSEK 容差、每路径 30 次锁定的完整批次。新实验从这里读取场景和起终点，重新求名义路径。 |
| results/planar3r/recovery_coverage_audit/ | 对上面 610 次切片失败的独立网格复查。314 个路径见证用于解释覆盖问题，不参加等概率正式统计。 |
| archive/planar3r_superseded_20261218/equal_failure_smoke/ | 等概率入口本机单组验收。两法都规划成功，切片恢复 10/30 与 11/30，后备分别尝试 12 和 10 次，本场景无新增成功。长度基线命中共享几何缓存。 |
| archive/planar3r_superseded_20261218/obstacle_benchmark_fresh_locked_iris/ | 已人工停止的在线重算二维 IRIS 尝试。可能有未完成场景，不能作为 30 组结果。 |

### 从输入到结果的入口

新增的连通性实现位于 `planar3R_ssm_interval_audit.py`，包含 `recovery_intervals`、`propagate` 和 `connected_regions`。它从 `planar3R_merge_audit.py` 导入 `overlaps` 做 LP 投影。旧脚本 main 的 0.25° 扫描不参与当前正式流程。运行审计模块本身会写固定路径的历史验证 CSV，正式跑批无需先执行审计。

| 模块 | 查这里可以回答什么 |
| --- | --- |
| scripts/planar3R_equal_failure_benchmark.py | 正式批次、统一概率、配对预算、续跑、故障注入、计时和限时后备。 |
| scripts/planar3R_gcs_planner.py 与 scripts/planar3R_bbox_reliability_partition.py | 目标 SSM、每个分支的关节角范围、联合可恢复关节集合与 R。代码里的 r 是关节可靠性，失败概率 p=1-r。R 是几何地图上的条件可靠性值，不直接等于实测恢复率。 |
| scripts/planar3R_drake_iris.py 与 scripts/planar3R_iris_regions.py | 场景模型、现有 IRIS-NP 种子膨胀、检查点、与 R 分区求交、区域邻接。更换离线覆盖见前面的 VCC 对照节。 |
| scripts/planar3R_two_stage_gcs_planner.py、scripts/goal_set_baselines.py | 同一图上先求目标凸包候选，投影到连续目标 SSM，再对固定终点重规划。length_only 只将长度权重改为 1。两法最后可以选到不同的关节位形。 |
| scripts/planar3R_post_failure_planner.py 与 scripts/planar3R_collision.py | 固定故障关节、求锁定逆解、剔除碰撞目标、切片判连通、在可达安全目标中以长度为目标求解并验证。 |
| scripts/planar3R_recovery_coverage_audit.py | 网格后备的保守规则。把格内关节变化的最大连杆位移加为碰撞裕量，验证整个小格。未找到网格路径不构成不可达证明。 |
| scripts/summarize_planar3R_obstacle_benchmark.py | 汇总完成组、配对恢复率、长度、平均 R、切片成功、后备救回和在线耗时。 |

### 验收和常见陷阱

- 路径和检查点以仓库根目录为当前工作目录。新实验应从上述两个输入目录读到 30 对同名文件，等概率完整批次预期 30 个完成标记、60 条名义记录。每条名义成功轨迹恰好有 30 个不同的 (failed_joint, progress_fraction)；名义失败时没有对应的成功轨迹可以注入故障。各方法的恢复率分母须说明是共同名义成功样本，还是全部计划条件。
- 试跑在本机容器使用 Python 3.12.3，Drake Python 包版本为 0.0.20260601。优先用仓库 Dockerfile 的固定 Drake 镜像。容器需在 /workspace 看见同一套输入文件和可写的结果目录。许可证文件由设备持有者另行配置，.gitignore 会忽略 *.lic。若在 Windows 用 Docker Desktop，请把整个仓库路径作为一个挂载参数（含空格时加引号），并在容器内用 Bash 执行命令。用只读许可证挂载时，仍须确保许可允许在该设备使用，并通过 MosekSolver.available()、enabled() 和一组实际求解验证。只有 Python 导入成功不足以验证许可证。
- 若换用自制 VCC 检查点，NPZ 须由 save_iris_checkpoint 保存，model 里的 link_lengths、obstacles 和 link_radius 必须与对应场景一致。矩形角度为弧度，size 是两边完整尺寸，碰撞检测约定必须与原实现一致。现有名义任务默认用 [-pi, pi] 关节图表，周期边关闭。若加周期边，应开新实验，不能混入需复现的当前口径。
- 对同场景检查 region_count、edge_count、hull_targets_sha256 一致。graph_task_sha256 还包含代价权重，因此两法该哈希可以不同。geometry_cache_hit 通常是第一法 false、第二法 true；如果从只有一个方法结果的中断目录恢复，新的进程没有上一轮的内存缓存。
- 恢复状态速查：unreachable 是锁定后无运动学目标逆解；all_goals_in_collision 是目标逆解都碰撞；no_path_in_iris_coverage 是有安全目标但现有切片没有连接；solver_failed 是连接建立后求解器未返回可用解；path_validation_failed 是求解结果未通过验证。fallback_status 另外区分成功、预算超时和预算内无路径。保留这些类别，避免把求解器停滞、覆盖缺口和真实任务不可达混算。
- 辅助读图：output/ssm_reliability/ 下有总框架、SSM 分区和求交细节图；论文草稿在 overleaf paper/main.tex。3R 工作流见 docs/IRIS_WORKFLOW.md 和 docs/POST_FAILURE_WORKFLOW.md。把本交接方案移植到 4R/7R 时，任务约束与切片维度不同，3R 的二维网格后备不能直接照搬。7R 的已知内存诊断见 docs/SPATIAL7R_WORKFLOW.md。

建议接手当天先完成一组验收，再开完整批次。完整运行后检查退出码为 0、汇总为 30 个完成场景，再比较方法；若中断，先保留日志并用同一协议续跑。




## 跨设备进度登记

新设备已完成独立单组验收和原 NP 正式批次。每次暂停或交回时在此按日期新增一行，保留旧行。用独立批次目录，避免同步时两台设备写同一 JSON。进度以 complete 为准，个别名义失败可同时有 complete=true。

| 日期 / 设备 | 协议与阶段 | 完成 / 配对 | 异常 | 下一项 | 结果路径 |
|---|---|---|---|---|---|
| 2026-12-19 本机 | 原 NP，连通性首轮 | 30/18 | 11 组投影、1 组求解 | 已复核 | results/planar3r/ssm_fixed_connected_30 |
| 2026-12-19 本机 | 原 NP，筛选复核 | 12/11 | 第 20 组仍单侧失败 | 统一协议重跑 | results/planar3r/ssm_fixed_connected_30_replay |
| 2026-12-19 / Ryzen 9950X3D | Native Linux smoke, NP, both flags, MOSEK 2 threads | 1/1 | 50 tests passed, license solve passed, peak RSS 3.34 GiB, 35.95 s | Check available memory before formal runs | results/planar3r/formal_connected_v1/smoke_np |
| 2026-12-19 / Ryzen 9950X3D | 固定两开关，原 NP | 30/29 | 第 20 组可靠性法第一阶段 solver_failed | VCC 生成器与两场景预试 | results/planar3r/formal_connected_v1/np |
| 2026-12-20 / Ryzen 9950X3D | VCC 两场景离线预试 | 2 场景 × 2 后端 | 原始区域误收，内缩后切片连通性低 | 暂不冻结，先检查目标分量和图规模 | results/planar3r/formal_connected_v1/vcc_pilot_01 至 04 |
| 2026-12-20 / Ryzen 9950X3D | 目标引导、图规模筛选和在线试跑 | NP2 和 ZO 各 2/2 配对 | 窄通道锁定目标覆盖不足 | 独立锁定角目标覆盖筛选 | results/planar3r/formal_connected_v1/vcc_pilot_07 |
| 2026-12-20 / Ryzen 9950X3D | 08 独立锁定条件评分、09 全连通对照 | 16 条名义路径、480 次锁定 | 09 目标覆盖下降，ZO 耗时增加 | 评估跨分量桥接候选 | results/planar3r/formal_connected_v1/vcc_pilot_08、09 |
| 2026-12-20 / Ryzen 9950X3D | 10 几何桥接 | 8 条名义路径、240 次锁定 | 窄通道 ZO 可靠性法含后备 18→21/30，求解时间增加 | 固定名义路径的恢复对照 | results/planar3r/formal_connected_v1/vcc_pilot_10 |
| 2026-12-20 / Ryzen 9950X3D | 11 固定路径交叉复跑 | 360 对、720 次恢复 | 最终成败无变化，7 次免用后备 | 在新场景复核 | results/planar3r/formal_connected_v1/vcc_pilot_11 |

### Original NP formal run on 9950X3D

2026-12-19 21:28:45–22:03:41 EST, code 3493787, exit 0. All 60 nominal records and 1,770 lock trials verified. In the 29 paired scenes, reliability vs length recovered 566 vs 248 of 870 by slicing and 606 vs 441 with fallback (27 wins, 1 tie, 1 loss). Mean lengths were 6.243 vs 4.986 rad. Across all scheduled conditions the counts were 606 vs 453 of 900. See [paired metrics](../results/planar3r/formal_connected_v1/np/summary.csv) and [verification](../results/planar3r/formal_connected_v1/np/verification.txt).

Scene 12 passed after adjacency retries. In scene 20 the reliability relaxation returned kSolverSpecificError, rescode 0, solution_status 0, optimizer time 113.66 s and zero rounded paths. The length planner succeeded. Preserve this failure and isolate any diagnostic rerun. Worker peak RSS was 8.46 GiB, sampled service peak 9.22 GiB and minimum available system RAM 36.45 GiB. No cgroup OOM or limit events. The run used a single benchmark process with two MOSEK threads and a separate memory monitor. The 24 GiB cap and 12 GiB reserve applied to this run only.

同时记录机器、日期及时区、Git 版本和未提交补丁与新增文件、输入及 NPZ 校验值、命令、线程、镜像、许可证可用性、CPU 与容器内存限制、开始结束时间、峰值内存、最后完整场景、下一个场景、故障原因及续跑命令。每次同步回传协议和原始 JSON，不能只传均值。保留原始失败记录和复核的关联。完成三套后，分别列每套可配对数，再给三套共同成功场景的横向比较，避免分母变化被误读为收益。
