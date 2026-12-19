# 硕士论文修订补充数据包（直接插入 Word 使用）

本目录仅保留针对评审 4 项重大缺陷（缺陷 1、3、4、5）**需要补充进论文的正文插图（600 DPI PNG + SVG + PDF）与三线表数据**，原有已排好版的论文插图均无需替换。

## 目录与论文插入位置对照

1. **`01_defect1_tunnel_gt_140m/`** → 对应 **重大缺陷 1（插入 `6.2.4` 与 `6.2.6`）**
   - 140 m 实飞每 5 m 悬停共 29 个卷尺真值标记点误差（纯 LIO RMSE `81.555 m` → 本文 `4.267 m`，统一 140 m 漂移率 `2255.17%` → `3.64%`，回环后 `0.093 m` / `0.066%`）
   - 必插图：`02_marker_along_track_error.{png,svg,pdf}`
   - 可选插图：`05_tunnel_pointcloud_map.*`、`01_loop_closure_traj.*`、`02_rep105_continuity.*`
   - 数据表：`SUMMARY.md`、`loop_SUMMARY.md`、`marker_errors.csv`

2. **`02_defect3_tof_braking/`** → 对应 **重大缺陷 3（新增 `6.3.2` 小节 + 呼应 `5.3.2`）**
   - STM32 串口实测延迟（`30.84 Hz` / 消息陈旧度 `16.03 ms` / 限速处理 `11.73 ms`）+ `px4ctrl` 多初速 SIL 闭环制动验证（最终净空 `0.351–0.353 m >= 0.35 m`，须如实标注为硬件实测延迟 + SIL 闭环仿真）
   - 必插图：`01_braking_process_4panel.{png,svg,pdf}`、`02_multi_speed_braking_summary.{png,svg,pdf}`
   - 数据表：`SUMMARY.md`、`metrics.json`

3. **`03_defect4_gating_ablation/`** → 对应 **重大缺陷 4（插入 `6.2.5` 末尾）**
   - 关闭鲁棒恢复（657 帧锁死 / 2754 m）、关闭增益隔离（陀螺零偏暴涨 4.9 倍）、关闭杆臂补偿（掉头 P95 NIS +56.8%）、连续 `+0.8 m/s` 偏差注入鲁棒边界
   - 必插图：`01_defect4_ablation_dotplot.{png,svg,pdf}`（与原图 6.10 同款极简点图）
   - 数据表：`SUMMARY.md`、`metrics.json`

4. **`04_defect5_ray_clearing/`** → 对应 **重大缺陷 5（插入 `6.3.3` 原 6.3.2 末尾）**
   - 折返射线清除 6 项质量指标（真实壁面保留 `82.7%`、虚假占据清除 `79.5%`、规划成功率 `100%`、求解 `<10 ms`、轨迹缩短 `15.6%`、最小壁面安全间距 `0.15 → 1.21 m`）
   - 必插图：`03_ray_clearing_metrics_dotplot.{png,svg,pdf}`
   - 数据表：`SUMMARY.md`、`metrics.json`
