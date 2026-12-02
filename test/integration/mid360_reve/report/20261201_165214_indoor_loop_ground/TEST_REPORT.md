# Mid-360 + IWR6843AOP 毫米波雷达速度融合离线测试报告（含 IMU 延迟补偿消融）

- **测试日期**：2026-12-02
- **测试工程**：`MyWorks`（`FAST_LIO_GLOBAL` + `ti_mmwave_rospkg` + `radar_ego_velocity_estimator`）
- **配置文件**：[`src/FAST_LIO_GLOBAL/config/mid360.yaml`](../../../../../src/FAST_LIO_GLOBAL/config/mid360.yaml)
- **测试数据包**：[`src/FAST_LIO_GLOBAL/rosbags/mid360_reve_indoor_20261201_165214.bag`](../../../../../src/FAST_LIO_GLOBAL/rosbags/mid360_reve_indoor_20261201_165214.bag)

---

## 1. 测试目的与采集概况

本次测试在室内非退化环境下，从地面标记点静止初始化（`~14 s`）→ 拎起执行较高动态（峰值速度 `0.96 m/s`）的 `28.5 m` 往返运动 → 放回同一地面标记点静止收尾（`~13 s`），用于验证：
1. 统一新坐标系命名（`mid360_lidar`、`mid360_imu`、`mmwave_radar`、`planning_map`、`base_link`）后的全链路采集与离线回放；
2. **基于 200 Hz IMU 反向传播的延迟雷达观测补偿**（`radar/delay_comp_en: true`）在高动态加减速工况下对卡方门限通过率与速度融合一致性的改善效果。

---

## 2. 测试数据包完整性校验

测试包 `mid360_reve_indoor_20261201_165214.bag` 总时长 `80.8 s`（有效里程计 `77.6 s`），体积 `290.8 MB`：

| 话题 | 类型 | 消息数 | 完整性检查结果 |
| --- | --- | ---: | --- |
| `/livox/lidar` | `livox_ros_driver2/CustomMsg` | 780 | 0 乱序，每帧最少 `19872` 点，平均帧长 `0.1000 s`（`frame_id: mid360_lidar`） |
| `/livox/imu` | `sensor_msgs/Imu` | 15605 | 0 乱序，0 `NaN/Inf`，`200.0 Hz` 完整覆盖（水平静置实测俯仰 `25.18°`、横滚 `0.38°`） |
| `/reve/velocity` | `geometry_msgs/TwistWithCovarianceStamped` | 805 | `frame_id` 全为 `mmwave_radar`，协方差 100% 正定；静止零速 `344` 帧，有效运动 `461` 帧 |
| `/ti_mmwave/radar_scan_pcl` | `sensor_msgs/PointCloud2` | 805 | 原始 3D 多普勒点云完整 |
| `/Odometry` | `nav_msgs/Odometry` | 777 | 纯 FAST-LIO2（`radar_en=false`）基线参考（`camera_init → mid360_imu`） |

---

## 3. 融合前 vs 融合后定量数据对比（`delay_comp_en=true`）

### 3.1 状态估计对比（全部 `777` 帧）

| 类别 | 指标 | 原版 FAST-LIO2 (`radar_en=false`) | 本文算法 (`radar_en=true`) | 差异 / 改善 |
| --- | --- | --- | --- | --- |
| **位置** | 全程总路程 | `28.5700 m` | `28.4830 m` | `-87.1 mm`（`0.30%`） |
| | 融合前后逐轴 RMSE `[X, Y, Z]` | — | — | `[10.13, 7.73, 6.79] mm` |
| | 融合前后 3D 位置差 RMSE / Max | — | — | `14.44 / 41.88 mm` |
| **姿态** | 融合前后欧拉角 RMSE `[Roll, Pitch, Yaw]` | — | — | `[0.134°, 0.101°, 0.147°]` |
| | 融合前后欧拉角最大差 `[Roll, Pitch, Yaw]` | — | — | `[0.507°, 0.407°, 0.686°]` |
| **速度** | 帧间速度变化率 $\text{RMS}(\|\Delta\mathbf{v}/\Delta t\|)$ | `0.5654 m/s²` | **`0.5574 m/s²`** | 更平滑（`-1.4%`，且无相位滞后拖尾） |
| | 与 REVE 多普勒速度 3D RMSE | `66.8 mm/s` | **`64.3 mm/s`** | **残差降低 `-2.5 mm/s`** |
| | 融合前后 3D 速度差 RMSE | — | — | `18.28 mm/s` |
| **不确定度** | 姿态后验 $1\sigma$ `[Roll, Pitch, Yaw]`（运动段均值） | `[0.1800°, 0.1806°, 0.1583°]` | **`[0.1721°, 0.1740°, 0.1549°]`** | **收紧 `2.1% ~ 4.4%`** |

### 3.2 IMU 延迟补偿消融实验（`delay_comp_en: false vs true`）

| 指标 | 无延迟补偿 (`delay_comp_en=false`) | **IMU 延迟补偿 (`delay_comp_en=true`)** | 改善效果 |
| --- | ---: | ---: | --- |
| **卡方通过率（`chi2_thr=16.0`）** | `88.50%` (`408 / 461`) | **`99.57%` (`459 / 461`)** | **误拒帧 `53 → 2`** |
| **通过帧 NIS 中位数 / 均值** | `4.63` / `5.61` | **`1.06` / `1.56`** | 消除 `112~180 ms` 滞后假残差 |
| **与 REVE 3D 速度 RMSE** | `65.9 mm/s` | **`64.3 mm/s`** | 降低 `1.6 mm/s` |
| **融合前后 3D 速度差 RMSE** | `20.48 mm/s` | **`18.28 mm/s`** | 降低 `10.7%` |
| **最大偏航角偏差** | `0.911°` | **`0.686°`** | 收紧 `24.7%` |

---

## 4. 论文级测试曲线与消融对比图

> **绘图规范与导出格式**：以下插图均由全局中文工科硕士论文绘图配置 [`../../scripts/thesis_plot_style.py`](../../scripts/thesis_plot_style.py)、[`../../scripts/plot_mid360_reve_figures.py`](../../scripts/plot_mid360_reve_figures.py) 及 [`../../scripts/plot_delay_comp_ablation.py`](../../scripts/plot_delay_comp_ablation.py) 基于原始无损数据（[`data/raw_data.npz`](data/raw_data.npz) 与 [`data/no_comp/raw_data.npz`](data/no_comp/raw_data.npz)）生成，同目录同步提供 **PDF 矢量图、SVG 矢量图与 600 DPI PNG 高清位图**。

### 4.1 IMU 三轴速度对齐与三维速度差
![IMU-Frame 3-Axis Velocity Alignment](01_velocity_alignment.png)

### 4.2 平面轨迹与三维位置差对比
![Trajectory and Position Difference](02_trajectory_comparison.png)

### 4.3 姿态偏差与后验不确定度收紧对比
![Attitude Difference and Covariance](03_attitude_and_covariance.png)

### 4.4 卡方检验（NIS）时序与理论分布对比
![Chi2 Gating and Distribution](04_chi2_and_metrics.png)

### 4.5 机体中心 FLU 坐标系三轴速度对比
![Vehicle-Center Body FLU Velocity](05_body_frame_velocity.png)

### 4.6 IMU 延迟观测补偿消融对比（无补偿 vs IMU 反向传播补偿）
左图对比 `delay_comp_en=false`（`88.5%` 通过，53 帧因加减速滞后被误拒）与 `delay_comp_en=true`（`99.6%` 通过，仅 2 帧拒绝）的 NIS 时序；右图对比两者 NIS 累积分布函数（CDF）与理论 $\chi^2(3)$ CDF。

![IMU Delay Compensation Ablation](06_delay_comp_ablation.png)
