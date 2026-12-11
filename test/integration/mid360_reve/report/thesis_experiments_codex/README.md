# 硕士论文第三章与第六章实验

| 组别 | 核心结果 |
| --- | --- |
| 1 · 激光几何退化 | 4,599 帧。联合组隧道口、去程的 ρ 中位数为 0.664、0.260，去程单位匹配轴向约束下降 63.42%，弱轴与隧道轴夹角中位数 9.16°。 |
| 2 · REVE 测速与时延 | 三轴 RMSE 为 25.834、36.273、33.030 mm/s，三维 RMSE 为 55.445 mm/s。4 ms 扫描网格最小值为 −114 ms，工程配置 −112 ms 单独计算，因果匹配率均为 100.00%。 |
| 3 · 室内定位一致性 | 200534 和 165214 相对纯 LIO 的位置 RMSE 为 7.48、9.51 mm，P95 为 15.33、18.78 mm。 |
| 4 · 隧道抗退化定位 | 纯 LIO / 联合 IESKF 闭合差 90.688 / 2.225 m，漂移率 53.220% / 1.306%。联合 IESKF 平均 38.91 ms，P95 为 56.44 ms。 |
| 5 · 消融 | 纯 LIO、历史 Pre-ICP、协方差半缩放、退化轴投影、序贯更新、默认联合组闭合差依次为 90.688、44.700†、0.170、0.129、21.192、2.225 m。延迟补偿使两组室内中位 NIS 分别从 2.50 降至 0.91、从 4.99 降至 1.10。 |
| 6 · 回环与 REP-105 | 同一次回放由前端 0.693 m 降至全局 0.173 m，85 个关键帧、6 次回环，优化平均 48.15 ms、最大 62.57 ms。回环窗口全局帧跳变量最大 480.57 mm，局部帧位置增量最大 20.66 mm。 |
| 7 · EGO 与四向 ToF | 关闭 / 开启射线清除占据体素中位数 3277.5 / 2068.0。合成扫距的四向限速最大偏差均为 0.000 m/s，内置保护近障 / 断流归零用时 10.069 / 201.355 ms。 |

† Pre-ICP 的原始记录和闭合差窗口缺失。174302 只有历史报告。实验 4 的闭合差按首末静止窗口均值计算，实验 6 使用另一轮回放，同轮对照前端首末帧与全局 home 闭合差。实验 5 单次回放的最小闭合差出现在退化轴投影组。实验 7 的 ToF 测距来自合成输入，隧道激光、IMU 和雷达输入来自实测录包。

实验 1–2 对应第 3.1.3、3.2.2 和 3.3 节，实验 3–7 对应第 6.2.1–6.2.4 和 6.3 节。图表使用论文样式。点云和占据体素散点密集图的 SVG/PDF 包含栅格点层，坐标轴、图例与路径保留矢量。

## 复现

需 ROS Noetic、已编译的 FAST-LIO、EGO、px4ctrl、ToF 限幅节点，以及本机录包、已有实验归档和 Cairo 后端。从 MyWorks 根目录执行。实验运行使用独立的 ROS master 与仿真时间。计时回放串行执行，FAST-LIO 原生计时 CSV 使用同一个本地输出路径。分析命令读取对应的归档目录，重复复现会覆盖同名输出。

```bash
source devel/setup.bash
d=test/integration/mid360_reve/report/thesis_experiments_codex
e="$d/exp07_planning_tof_control"
bags="$PWD/src/FAST_LIO_GLOBAL/rosbags"
tunnel="$bags/mid360_reve_tunnel_20261201_213601.bag"
air="$bags/mid360_reve_25deg_indoor_calib_air_20261130_200534.bag"
ground="$bags/mid360_reve_indoor_20261201_165214.bag"
export MPLBACKEND=Agg OPENBLAS_NUM_THREADS=1

# 实验 1–3。使用室内录包里的纯 LIO 里程计作为基线。
bash "$d/run_replay.sh" air_joint 11502 "$air" frame:=radar_reve
bash "$d/run_replay.sh" ground_joint 11503 "$ground"
for i in 1 2 3; do python3 "$d/analyze_01_03.py" "$i"; done

# 实验 4–5。序贯组复用既有归档。
bash "$d/run_replay.sh" timing_pure 11504 "$tunnel" radar_en:=false timing:=true
bash "$d/run_replay.sh" timing_joint 11505 "$tunnel" timing:=true
bash "$d/run_replay.sh" covariance_half 11509 "$tunnel" covariance_scale:=0.5
bash "$d/run_replay.sh" projection 11510 "$tunnel" degen_ratio_hi:=0.35
bash "$d/run_replay.sh" air_no_delay 11511 "$air" frame:=radar_reve delay_comp:=false
bash "$d/run_replay.sh" ground_no_delay 11512 "$ground" delay_comp:=false
python3 "$d/analyze_04_06.py" 4
python3 "$d/pointcloud_plan.py"
python3 "$d/analyze_04_06.py" 5

# 实验 6。
bash "$d/run_replay.sh" joint_loop 11501 "$tunnel" backend:=true timing:=true
python3 "$d/analyze_04_06.py" 6

# 实验 7。run_ray.sh 可加第四个参数 true 打开 RViz。
bash "$e/build_ray_overlay.sh"
bash "$e/run_ray.sh" ray_on 11513 true
bash "$e/run_ray.sh" ray_off 11514 false
bash "$e/run_sweep.sh"
# 仅重绘图 6.16 并更新扫距指标时，可在加载下方 ROS 环境后运行 python3 "$d/analyze_07.py" --sweep
bash "$e/run_control.sh"
if [ -f .build_deps/mavros-root/setup-local.bash ]; then
    source .build_deps/mavros-root/setup-local.bash
fi
python3 "$d/analyze_07.py"
```

原始运行记录在工作区 logs/thesis-experiments。实验 4–5 的轴向速度参考使用既有 logs/mid360-reve/20261201_213601/input_timing.npz，序贯组来自同目录 joint-study/tunnel-post-recheck。实验 4 的 PCD 与俯视图由已有 RViz 点样本生成。实验 7 的 ToF 输入使用合成测距。关键话题为 /grid_map/occupancy、/planning/bspline、/position_cmd、/tof/{front,rear,left,right} 和 /offline_control/{debug,attitude_target}。

## 图表与数据文件

### 实验 1 · 激光平移几何退化

[摘要](exp01_degeneracy/SUMMARY.md) · [指标 JSON](exp01_degeneracy/metrics.json) · [原始数据 NPZ](exp01_degeneracy/raw_data.npz)

- 01_tunnel_translation_geometry · [PNG](exp01_degeneracy/figures/01_tunnel_translation_geometry.png) · [PDF](exp01_degeneracy/figures/01_tunnel_translation_geometry.pdf) · [SVG](exp01_degeneracy/figures/01_tunnel_translation_geometry.svg)
- 02_scene_degeneracy_distribution · [PNG](exp01_degeneracy/figures/02_scene_degeneracy_distribution.png) · [PDF](exp01_degeneracy/figures/02_scene_degeneracy_distribution.pdf) · [SVG](exp01_degeneracy/figures/02_scene_degeneracy_distribution.svg)

### 实验 2 · REVE 测速与时延

[摘要](exp02_reve_accuracy/SUMMARY.md) · [指标 JSON](exp02_reve_accuracy/metrics.json) · [原始数据 NPZ](exp02_reve_accuracy/raw_data.npz)

- 01_reve_vs_ref_velocity · [PNG](exp02_reve_accuracy/figures/01_reve_vs_ref_velocity.png) · [PDF](exp02_reve_accuracy/figures/01_reve_vs_ref_velocity.pdf) · [SVG](exp02_reve_accuracy/figures/01_reve_vs_ref_velocity.svg)
- 02_time_offset_scan · [PNG](exp02_reve_accuracy/figures/02_time_offset_scan.png) · [PDF](exp02_reve_accuracy/figures/02_time_offset_scan.pdf) · [SVG](exp02_reve_accuracy/figures/02_time_offset_scan.svg)

### 实验 3 · 室内定位一致性

[摘要](exp03_indoor_consistency/SUMMARY.md) · [指标 JSON](exp03_indoor_consistency/metrics.json) · [原始数据 NPZ](exp03_indoor_consistency/raw_data.npz)

- 01_indoor_traj_and_err · [PNG](exp03_indoor_consistency/figures/01_indoor_traj_and_err.png) · [PDF](exp03_indoor_consistency/figures/01_indoor_traj_and_err.pdf) · [SVG](exp03_indoor_consistency/figures/01_indoor_traj_and_err.svg)
- 02_indoor_att_and_cov · [PNG](exp03_indoor_consistency/figures/02_indoor_att_and_cov.png) · [PDF](exp03_indoor_consistency/figures/02_indoor_att_and_cov.pdf) · [SVG](exp03_indoor_consistency/figures/02_indoor_att_and_cov.svg)

### 实验 4 · 长直隧道抗退化定位

[摘要](exp04_tunnel_localization/SUMMARY.md) · [指标 JSON](exp04_tunnel_localization/metrics.json) · [原始数据 NPZ](exp04_tunnel_localization/raw_data.npz)

- 01_tunnel_traj_comparison · [PNG](exp04_tunnel_localization/figures/01_tunnel_traj_comparison.png) · [PDF](exp04_tunnel_localization/figures/01_tunnel_traj_comparison.pdf) · [SVG](exp04_tunnel_localization/figures/01_tunnel_traj_comparison.svg)
- 02_tunnel_axial_vel_disp · [PNG](exp04_tunnel_localization/figures/02_tunnel_axial_vel_disp.png) · [PDF](exp04_tunnel_localization/figures/02_tunnel_axial_vel_disp.pdf) · [SVG](exp04_tunnel_localization/figures/02_tunnel_axial_vel_disp.svg)
- 03_tunnel_chi2_dist · [PNG](exp04_tunnel_localization/figures/03_tunnel_chi2_dist.png) · [PDF](exp04_tunnel_localization/figures/03_tunnel_chi2_dist.pdf) · [SVG](exp04_tunnel_localization/figures/03_tunnel_chi2_dist.svg)
- 04_tunnel_pointcloud_plan · [PNG](exp04_tunnel_localization/figures/04_tunnel_pointcloud_plan.png) · [PDF](exp04_tunnel_localization/figures/04_tunnel_pointcloud_plan.pdf) · [SVG](exp04_tunnel_localization/figures/04_tunnel_pointcloud_plan.svg)

### 实验 5 · 模块消融

[摘要](exp05_ablation/SUMMARY.md) · [指标 JSON](exp05_ablation/metrics.json) · [原始数据 NPZ](exp05_ablation/raw_data.npz)

- 01_ablation_loop_error · [PNG](exp05_ablation/figures/01_ablation_loop_error.png) · [PDF](exp05_ablation/figures/01_ablation_loop_error.pdf) · [SVG](exp05_ablation/figures/01_ablation_loop_error.svg)
- 02_delay_comp_nis_cdf · [PNG](exp05_ablation/figures/02_delay_comp_nis_cdf.png) · [PDF](exp05_ablation/figures/02_delay_comp_nis_cdf.pdf) · [SVG](exp05_ablation/figures/02_delay_comp_nis_cdf.svg)

### 实验 6 · 回环与 REP-105

[摘要](exp06_loop_rep105/SUMMARY.md) · [指标 JSON](exp06_loop_rep105/metrics.json) · [原始数据 NPZ](exp06_loop_rep105/raw_data.npz)

- 01_loop_closure_traj · [PNG](exp06_loop_rep105/figures/01_loop_closure_traj.png) · [PDF](exp06_loop_rep105/figures/01_loop_closure_traj.pdf) · [SVG](exp06_loop_rep105/figures/01_loop_closure_traj.svg)
- 02_rep105_continuity · [PNG](exp06_loop_rep105/figures/02_rep105_continuity.png) · [PDF](exp06_loop_rep105/figures/02_rep105_continuity.pdf) · [SVG](exp06_loop_rep105/figures/02_rep105_continuity.svg)

### 实验 7 · 局部规划与四向 ToF 安全控制

[摘要](exp07_planning_tof_control/SUMMARY.md) · [指标 JSON](exp07_planning_tof_control/metrics.json) · [原始数据 NPZ](exp07_planning_tof_control/raw_data.npz)

- 01_ray_clearing_comparison · [PNG](exp07_planning_tof_control/figures/01_ray_clearing_comparison.png) · [PDF](exp07_planning_tof_control/figures/01_ray_clearing_comparison.pdf) · [SVG](exp07_planning_tof_control/figures/01_ray_clearing_comparison.svg)
- 02_tof_distance_speed_limit · [PNG](exp07_planning_tof_control/figures/02_tof_distance_speed_limit.png) · [PDF](exp07_planning_tof_control/figures/02_tof_distance_speed_limit.pdf) · [SVG](exp07_planning_tof_control/figures/02_tof_distance_speed_limit.svg)
- 03_control_pipeline_sync · [PNG](exp07_planning_tof_control/figures/03_control_pipeline_sync.png) · [PDF](exp07_planning_tof_control/figures/03_control_pipeline_sync.pdf) · [SVG](exp07_planning_tof_control/figures/03_control_pipeline_sync.svg)
