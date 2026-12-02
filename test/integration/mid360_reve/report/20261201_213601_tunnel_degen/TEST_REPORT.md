# Mid-360 + REVE 隧道几何退化场景融合评测报告（`20261201_213601_tunnel_degen`）

- **原始数据包**：`src/FAST_LIO_GLOBAL/rosbags/mid360_reve_tunnel_20261201_213601.bag`（`572.2 MB`，总时长 `156.3 s`）
- **采集场景与方式**：隧道口地面静止初始化（`0–17 s`，Mid-360 俯仰倾角 `25.10°`、横滚 `-0.05°`）→ 拎起沿隧道直行深入约 `80.5 m`（前段入口结构丰富，中后段 `t ≈ 40–128 s` 为典型长直隧道几何退化环境）→ 隧道深处原地掉头折返（`t ≈ 80 s`）→ 返回隧道口并放回地面起点重合位置（`t ≈ 151–153 s`）。
- **核心算法配置**（`src/FAST_LIO_GLOBAL/config/mid360.yaml`）：
  - `radar/delay_comp_en = true`（200 Hz IMU 中点法延迟补偿，`time_offset = -0.112 s`，`time_tol = 0.25 s`）
  - **Schmidt-Kalman 偏置/重力隔离更新**：毫米波速度观测仅更新位置、姿态与速度，冻结 `bg/ba/grav` 与外参状态（严格 Joseph 形式协方差更新），避免退化段拉锯污染加速度计零偏。
  - **多径物理速度门控 + Huber 自洽防死锁恢复**（`max_speed = 3.5 m/s`，`robust_recovery_en = true`，`chi2_thr = 16.0`）：硬拦截金属隧道壁多径尖峰，同时对连续自洽的真实雷达速度执行 Huber 协方差自适应膨胀以打破退化段卡方锁死。

---

## 1. 数据完整性与同步质量检查

| 传感器话题 | 消息数 | 频率 / 周期 | 完整性检查 |
| --- | ---: | ---: | --- |
| `/livox/lidar` | `1535` | `10.00 Hz`（`dt = 0.1000 s`） | 零乱序，单帧最少 `19296` 点 |
| `/livox/imu` | `30696` | `200.00 Hz` | 零乱序，零 NaN |
| `/reve/velocity`（`mmwave_radar`） | `1558` | `10.0 Hz` | `100%` 协方差正定；有效运动帧 `1288` 帧（静止零速 `270` 帧） |
| `/ti_mmwave/radar_scan_pcl` | `1561` | `10.0 Hz` | 中位 `45` 点/帧 |

---

## 2. 核心定量对比结果

| 评价指标 | 原版 FAST-LIO2（基线） | 本文算法（FAST-LIO2 + REVE） | 对比与说明 |
| --- | ---: | ---: | --- |
| 有效对齐帧数 / 里程计总时长 | `1531` 帧 / `153.0 s` | `1531` 帧 / `153.0 s` | 完全一致 |
| 估计轨迹总里程 | `201.19 m` | **`169.60 m`** | 去程 `82.54 m` / 返程 `87.06 m`，往返对称 |
| 隧道最远到达距离 | 虚假漂移至 `92.13 m`（`t=145.6 s`） | **`80.54 m`**（`t=79.8 s`） | 重力水平距离 `80.53 m`，高程 `-1.21 m` |
| 全程最大估计速率 | `3.71 m/s`（返程严重滑移） | **`1.68 m/s`**（紧贴真实步行 `~1.5 m/s`） | 彻底消除退化坍缩与滑移 |
| **出洞抵达起点开环误差**（`t=147–150 s`） | `90.68 m` | **`0.436 m`**（占总里程 `0.26%`） | 重力高程误差仅 **`-1.3 cm`**，降低 **99.52%** |
| **落地静止最终闭环误差**（`t=152–153 s`） | **`90.684 m`**（占总里程 `45.07%`） | **`0.076 m`**（占总里程 **`0.045%`**） | 末 1.2 s 均值 `0.078 m`，降低 **99.92%** |
| 末 3 秒均值闭环误差（含放回动作） | `90.684 m`（XY `82.18 m`，\|Z\| `38.34 m`） | **`0.270 m`**（占总里程 `0.16%`） | 降低 **99.70%** |
| 去返程隧道内部高程一致性（`5–75 m`） | 严重发散失真 | **均值 `0.028 m`（`2.8 cm`）** | 最大 `0.094 m`，精准还原 `~1.5°` 隧道坡度 |
| 去返程隧道内部横向一致性（`5–75 m`） | 严重漂移 | 均值 `0.227 m`（最大 `0.463 m`） | 符合人工往返两侧步行宽度 |
| 与 REVE 3D 速度 RMSE（剔除 `>2.3 m/s` 多径尖峰，`1253` 帧） | `1033.2 mm/s` | **`184.8 mm/s`** | 含全部 37 帧多径尖峰时为 `1224.1 → 686.8 mm/s` |
| REVE 卡方门限通过率 | — | **`94.86%`**（`1217 / 1283`） | 含 `5` 帧 Huber 自洽恢复；剔除 `37` 帧多径尖峰后有效通过率 **`97.67%`** |
| 多径尖峰拦截（`chi2 > 1000`） | — | **`37 / 37`（`100%` 拦截）** | `chi2` 峰值达 `16809.9`，含 `20` 帧触发 `>3.5 m/s` 硬门控 |

---

## 3. 实验图表索引（PDF / SVG 矢量图 + 600 DPI PNG）

所有图表均由无损原始数据 `data/raw_data.npz` 与 `data/metrics_summary.json` 直接生成，支持 `--lang zh`（默认）/ `--lang en` 切换：

1. **[01_tunnel_trajectory_closure.png](figures/01_tunnel_trajectory_closure.png)**（[PDF](figures/01_tunnel_trajectory_closure.pdf) / [SVG](figures/01_tunnel_trajectory_closure.svg)）
   - 重力水平面轨迹对比与起点闭环放大（`Δp = 7.8 cm`）、沿隧道高程剖面对比（去返程高程重合度 `2.8 cm`）、距起点三维距离时序对比（原版退化坍缩并滑移至 `90.7 m`，本文呈对称三角波精准闭环）。
2. **[02_tunnel_speed_degeneracy.png](figures/02_tunnel_speed_degeneracy.png)**（[PDF](figures/02_tunnel_speed_degeneracy.pdf) / [SVG](figures/02_tunnel_speed_degeneracy.svg)）
   - 机体系（FLU）三轴速度与三维合速率对比，清晰展示隧道退化区（`40–128 s`）原版 FAST-LIO2 去程速度坍缩至 `0.31 m/s`、返程飙升至 `3.71 m/s`，而本文算法在存在真实金属多径尖峰（红色 `×`）的情况下全程稳定跟踪 `~1.5 m/s` 真实步行速度。
3. **[03_velocity_alignment_imu.png](figures/03_velocity_alignment_imu.png)**（[PDF](figures/03_velocity_alignment_imu.pdf) / [SVG](figures/03_velocity_alignment_imu.svg)）
   - IMU 坐标系三轴速度对齐与融合前后三维速度差模长（`RMSE = 0.94 m/s`，退化峰值差达 `2.5+ m/s`）。
4. **[04_chi2_multipath_gating.png](figures/04_chi2_multipath_gating.png)**（[PDF](figures/04_chi2_multipath_gating.pdf) / [SVG](figures/04_chi2_multipath_gating.svg)）
   - 对数纵轴下的 NIS 卡方门限时序（完整展示 `94.9%` 通过帧、`5` 帧 Huber 恢复帧与 `37` 帧 `10^3–1.7×10^4` 级金属多径尖峰拦截），以及通过帧 NIS 经验分布与理论 $\chi^2(3)$ 概率密度对比（实测中位数 `3.59`）。
5. **[05_attitude_and_covariance.png](figures/05_attitude_and_covariance.png)**（[PDF](figures/05_attitude_and_covariance.pdf) / [SVG](figures/05_attitude_and_covariance.svg)）
   - 融合前后姿态角偏差（原版在隧道深处产生最大 `7.94°` 偏航与 `5.80°` 横滚漂移）及位置/姿态后验不确定度（`1σ`）演化对比。

---

## 4. 复现命令

```bash
# 重新生成中文硕士论文规范图表（PDF + SVG + 600 DPI PNG）
python3 test/integration/mid360_reve/scripts/plot_tunnel_degen_figures.py \
  --data-dir test/integration/mid360_reve/report/20261201_213601_tunnel_degen/data \
  --out-dir  test/integration/mid360_reve/report/20261201_213601_tunnel_degen/figures \
  --lang zh

# 如需英文投稿版图表，切换 --lang en 即可
```
