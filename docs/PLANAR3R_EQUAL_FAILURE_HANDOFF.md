# 3R 等关节失败概率实验交接

## 要运行的正式批次

复用原 30 个已完成的 3R 场景和原名义起终点。关节失败概率为 (1/3, 1/3, 1/3)，代码传入关节可靠性 (2/3, 2/3, 2/3)。两种方法都运行原两阶段 GCS，使用同一可靠性分区图、目标集合、MOSEK 相对锥间隙容差 1e-4、每阶段 100 条候选路径 / 150 次采样上限。长度基线把边的长度权重设为 1。新概率会改变 R 数值以及等 R 区域合并，因此以本轮两种方法共享的图为配对约束，不要求与旧概率的加权图哈希相同。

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

## 容器命令

在仓库已挂载成 /workspace、许可证已可用的 Linux 容器内执行：

```sh
cd /workspace
python3 -c 'from pydrake.solvers import MosekSolver; s=MosekSolver(); print(s.available(), s.enabled())'

python3 -u -m scripts.planar3R_equal_failure_benchmark \
  --source results/planar3r/obstacle_benchmark_gap1e4_lock10 \
  --checkpoints results/planar3r/obstacle_benchmark \
  --output results/planar3r/equal_failure_smoke_other_pc --limit 1

out=results/planar3r/obstacle_benchmark_equal_failure
mkdir -p "$out"
set -o pipefail
python3 -u -m scripts.planar3R_equal_failure_benchmark \
  --source results/planar3r/obstacle_benchmark_gap1e4_lock10 \
  --checkpoints results/planar3r/obstacle_benchmark \
  --output "$out" 2>&1 | tee -a "$out/run.log"
status=$?
printf '%s\n' "$status" > "$out/exit_code.txt"
python3 -m scripts.summarize_planar3R_obstacle_benchmark "$out" --write-csv | tee "$out/summary.txt"
```

用 Bash 执行以上命令。中断后以完全相同的参数和目录重跑，可以保留已写入的名义和恢复记录。运行期间不要对同一个目录启动第二个进程。日志中的 COMPLETE 表示该场景已跑完两种方法。不要在看到正式结果后改变默认预算再覆盖原输出。需做切片-only 对照时，同一批记录已经保存 slice_success，可直接统计，无需重跑。设 --fallback-seconds 0 的独立运行只用于验证或时间对照。

## 检查和分析

- 主指标：同场景两种方法都成功的名义轨迹上，按场景、关节编号和归一化弧长进度配对，统计切片-only 和加入后备后的恢复成功率。分别列出后备救回数、超时数和未找到路径数。分关节报告结果。等概率设定下三关节等权。
- 次指标：同一配对样本的名义路径关节空间长度和新地图上的弧长加权平均 R。名义失败另列原因，不作为可靠性效果的主要结果。
- 时间：分别报告共享几何准备时间、第一/第二阶段、切片恢复、后备和总在线恢复时间，至少给中位数、第 95 百分位和最大值。两法先后顺序固定，首法的 plan_wall_seconds 包含共享构图；对比求解请单独使用阶段耗时。第二法的缓存节省不能解释为长度目标本身更快。
- 内存：worker_peak_rss_kib_so_far 是 Linux 进程高水位，适合报告整批峰值；不是逐方法独立峰值。若要公平比较两法峰值，用隔离进程、同一图与设备限制单独测量。保存退出码、日志、summary.csv、summary.txt、protocol.json 与逐场景 JSON。
- 默认预算限制的是每次网格后备。两阶段的候选预算与旧批次一致，不能解释为固定 wall-clock 上限。当前旧概率重跑约 23 分钟，仅作同机器参考。新设备先测一组，再估全批时间。
- 历史基准：旧概率的纯切片恢复为 297/900 对 321/900；独立网格诊断补证后为 488/900 对 444/900。该诊断没有 0.5 秒在线预算，不能直接代替这次正式结果。逐次重建二维 IRIS 的旧批次已按用户要求停止，不需要恢复。


## 附加对照：VCC + IRIS-NP2 vs. VCC + IRIS-ZO

目的：在允许较高离线开销的前提下，测试使用哪种凸区域膨胀后端，能够用相近的区域预算得到更好的锁定切片连通性，并控制后续 GCS 的时间和峰值内存。VCC 指 Drake 的 IrisInConfigurationSpaceFromCliqueCover。两种后端分别使用 IrisNp2Options 和 IrisZoOptions。此项是待跑实验，当前等失败概率脚本已支持读取外部检查点，仓库尚无批量 VCC 检查点生成入口。

1. 先在一个圆形和一个双矩形窄通道场景做预试。用 Drake 的实际场景碰撞模型构造 VCC CollisionChecker，沿用机器人几何、障碍物尺寸与姿态、关节角图表、连杆碰撞裕量和自碰撞设置。把生成的三维凸多面体通过现有 save_iris_checkpoint 写成同名 NPZ，保留场景匹配所需的 model 元数据。两种后端各自保存到独立目录。
2. 主比较固定 VCC 的随机种子、采样与可见性检测设置、覆盖停止阈值、轮数或区域数量预算，以及两后端可对齐的安全裕量和统计验证设置。记录实际区域数量和停止原因，不把覆盖阈值当作已经达到的覆盖率。如需严格隔离单区域膨胀效果，可额外固定相同的 clique 或初始椭球分别调用两个后端；完整 VCC 的后续采样可能因前面生成的区域不同而分叉。
3. 保留原种子 + IRIS-NP 的检查点作为参考。若要区分改进来自 VCC 选区还是膨胀后端，可再加 VCC + IRIS-NP 对照。冻住参数后，用同一套 30 个场景、相同的关节失败概率 1/3、两阶段求解设置和锁定进度，使用 --checkpoints 分别指向两套或多套 NPZ。每套使用独立 --output。后备预算和触发条件保持一致，分别报纯切片和加入后备后的结果。
4. 首先离线测覆盖：记录 IRIS 生成时间、区域数、每区约束面数、总面数、检查点体积，并用共同的独立样本估计无碰撞覆盖和区域碰撞抽检结果。再记录可靠性求交后的区域数和图边数。建议用同一批冻结的故障位形、锁定角和安全目标先单独测切片连通率，隔离覆盖差异；完整实验再从各方法新轨迹取配对故障样本。
5. 在线比较同机器上的两阶段求解时间、切片恢复时间、后备触发率和额外时间、恢复成功率。时间报告中位数、P95 和最大值。各 VCC 后端在独立进程中测峰值 RSS，区分离线生成和在线求解，并记录容器资源上限。用实际的在线结果判断少面数、少区域是否抵消了更多区域重叠带来的图边开销。

参考：Drake https://drake.mit.edu/doxygen_cxx/group__planning__iris.html
论文：https://arxiv.org/abs/2410.12649


## 接手速查：代码、数据和验证

### 先认清三套结果

| 目录 | 用途 |
| --- | --- |
| results/planar3r/obstacle_benchmark/ | 保留 30 份原始三维 IRIS NPZ，供等概率实验复跑。初版逐组结果和日志已移至 archive/planar3r_superseded_20261218/obstacle_benchmark/。 |
| results/planar3r/obstacle_benchmark_gap1e4_lock10/ | 旧概率、统一 MOSEK 容差、每路径 30 次锁定的完整批次。新实验从这里读取场景和起终点，重新求名义路径。 |
| results/planar3r/recovery_coverage_audit/ | 对上面 610 次切片失败的独立网格复查。314 个路径见证用于解释覆盖问题，不参加等概率正式统计。 |
| archive/planar3r_superseded_20261218/equal_failure_smoke/ | 等概率入口本机单组验收。两法都规划成功，切片恢复 10/30 与 11/30，后备分别尝试 12 和 10 次，本场景无新增成功。长度基线命中共享几何缓存。 |
| archive/planar3r_superseded_20261218/obstacle_benchmark_fresh_locked_iris/ | 已人工停止的在线重算二维 IRIS 尝试。可能有未完成场景，不能作为 30 组结果。 |

### 从输入到结果的入口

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


