# 实验 4 · 长直隧道抗退化定位

| 组 | 闭合差 (m) | 相对漂移 (%) | 去程偏差 (m/s) | 返程偏差 (m/s) | 通过率 (%) / 拒绝 / NIS 中位 | 单帧平均 / P95 (ms) |
| --- | --- | --- | --- | --- | --- | --- |
| FAST-LIO2 | 90.688 | 53.220 | -0.766 | +1.064 | — | 30.96 / 57.27 |
| 联合 IESKF | 2.225 | 1.306 | +0.008 | +0.066 | 96.43 / 46 / 3.77 | 38.91 / 56.44 |

闭合差取 8–13 s 和 152–153.1 s 静止均值，漂移率用标称 170.4 m。去程、返程分别取 40–75 s、85–125 s，以经外参和杆臂校正的有效 REVE 轴向速度为参考，符号沿行进方向。计时为机载主循环处理耗时，100 ms 为 10 Hz 帧预算。NIS 密度图显示 0–25 区间，仍以全部非负观测归一。 联合组拒绝帧中，物理速度门限触发 20 帧。两组最长单帧耗时分别为 112.07 和 105.12 ms。

配准点云的 [纯激光 PCD](pure_registered.pcd)、[联合 IESKF PCD](joint_registered.pcd) 与 [俯视图](figures/04_tunnel_pointcloud_plan.svg) 沿用已有 RViz 显示采样。原始视角见 [纯激光](../../../figures/tunnel_white_rviz_no_radar.svg) 与 [联合 IESKF 前端](../../../figures/tunnel_white_rviz_pre_loop.svg)，绘图回放与耗时回放各自有独立记录。

复现：上级 `run_replay.sh` 分别用 `radar_en:=false timing:=true` 与 `timing:=true`，目录名 `timing_pure`、`timing_joint`，再运行 `analyze_04_06.py 4`。
