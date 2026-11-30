# Mid-360 + IWR6843AOP 毫米波雷达速度融合离线测试报告

- **测试日期**：2026-11-30
- **测试工程**：`MyWorks`（`FAST_LIO_GLOBAL` + `ti_mmwave_rospkg` + `radar_ego_velocity_estimator`）
- **配置文件**：[`src/FAST_LIO_GLOBAL/config/mid360.yaml`](../../../../src/FAST_LIO_GLOBAL/config/mid360.yaml)
- **测试数据包**：[`src/FAST_LIO_GLOBAL/rosbag/mid360_reve_25deg_indoor_calib_20261130_174302.bag`](../../../../src/FAST_LIO_GLOBAL/rosbag/mid360_reve_25deg_indoor_calib_20261130_174302.bag)

---

## 1. 测试目的与硬件配置

本次测试用于验证在 **Mid-360（180° 偏航反装 + 前倾 25°）** 与 **TI IWR6843AOP（新 25° 支架）** 刚性安装条件下：
1. 传感器时间同步、外参标定及数据包完整性；
2. 开启毫米波雷达多普勒自速度融合（`radar/radar_en: true`）后，与纯激光惯性里程计（`radar/radar_en: false`）在非退化环境下的轨迹一致性、速度平滑性、协方差收紧效果及 $\chi^2$ 卡方抗野值表现。

### 1.1 传感器坐标关系（以机体 FLU：`+X 前 / +Y 左 / +Z 上` 为基准）

| 传感器 / 坐标系 | 机体系位置 `(X, Y, Z)` (mm) | 安装姿态 | 自身轴向 |
| --- | --- | --- | --- |
| **机体几何中心** (`vehicle_center`) | `(0, 0, 0)` | 水平基准 `0°` | `+X 前、+Y 左、+Z 上` |
| **Mid-360 内置 IMU** (`body`) | `(-8.75, -23.29, +42.26)` | 偏航 `180°` 反装 + 前倾 `25.0°`（水平实测 `25.05°`，横滚 `-0.28°`） | `+X 朝尾斜上 25°、+Y 朝右、+Z 朝前斜上 25°` |
| **Mid-360 激光点云** (`livox_frame`) | 相对内置 IMU `(-11.0, -23.29, +44.12)` | 与内置 IMU 同向（`R = I`） | 与内置 IMU 同向 |
| **毫米波雷达** (`radar_reve`) | `(+125, -11, -20)` | 零偏航 + 实测下倾 `27.3°`（25° 支架，比 Mid-360 多低头 `2.3°`） | `+X 朝右、+Y 朝前斜下 27.3°、+Z 朝前斜上 27.3°` |

### 1.2 本次测试使用的关键配置参数（`mid360.yaml`）

```yaml
body_kinematics:
    imu_position: [-0.00875224, -0.02329, 0.04225897]
    imu_rpy_deg: [0.0, -25.0, 180.0]

radar:
    radar_topic: "/reve/velocity"
    frame_id: "radar_reve"
    covariance_scale: 1.0
    chi2_thr: 16.0
    time_tol: 0.18
    time_offset: -0.112
    extrinsic_T: [ -0.14753248, -0.01229000, 0.00010035 ]
    extrinsic_R: [  0.02402808, -0.99886818, -0.04104892,
                    0.99876461,  0.02577158, -0.04248612,
                    0.04349593, -0.03997735,  0.99825343 ]
```

> **说明**：实测 REVE 速度相对激光/IMU 存在约 `112 ms` 传输与解算滞后（`time_offset: -0.112`），因此将 `time_tol` 从默认的 `0.05 s` 调整为 `0.18 s`，确保在线与回放模式下因果匹配率由 `0%` 提升至 `100%`。

---

## 2. 测试数据包完整性校验

测试包 `alignment_flat_20261130_174302.bag` 总时长 `70.3 s`（有效里程计 `67.8 s`），体积 `254.3 MB`，包含平放地面静止初始化 + 25.7 m 室内往返行走与转向。

| 话题 | 类型 | 消息数 | 完整性检查结果 |
| --- | --- | ---: | --- |
| `/livox/lidar` | `livox_ros_driver2/CustomMsg` | 682 | 0 乱序，每帧最少 `19776` 点，平均帧长 `0.0997 s` |
| `/livox/imu` | `sensor_msgs/Imu` | 13667 | 0 乱序，0 `NaN/Inf`，~200 Hz 完整覆盖 |
| `/reve/velocity` | `geometry_msgs/TwistWithCovarianceStamped` | 704 | `frame_id` 全为 `radar_reve`，协方差 100% 正定；静止零速 `266` 帧，有效运动 `438` 帧 |
| `/ti_mmwave/radar_scan_pcl` | `sensor_msgs/PointCloud2` | 704 | 原始 3D 多普勒点云完整（可用于离线重跑 REVE） |
| `/Odometry` | `nav_msgs/Odometry` | 679 | 纯 FAST-LIO（`radar_en=false`）基线参考 |

---

## 3. 融合前 vs 融合后定量数据对比

离线在独立 ROS Master 上以 `use_sim_time=true` 回放 `/livox/lidar`、`/livox/imu`、`/reve/velocity`，对比 `radar_en=false`（基线）与 `radar_en=true`（融合）全部 `679` 帧输出：

### 3.1 状态估计对比

| 类别 | 指标 | 融合前 (`radar_en=false`) | 融合后 (`radar_en=true`) | 差异 / 改善 |
| --- | --- | --- | --- | --- |
| **位置** | 全程总路程 | `25.6666 m` | `25.6555 m` | `-11.1 mm`（`0.04%`） |
| | 终点坐标 `[X, Y, Z]` (m) | `[0.5028, -0.2496, 0.5133]` | `[0.5332, -0.2402, 0.4902]` | 终点模长差 `+2.4 mm` |
| | 融合前后逐轴 RMSE `[X, Y, Z]` | — | — | `[7.52, 5.83, 6.06] mm` |
| | 融合前后 3D 位置差（中位 / RMSE / P95 / Max） | — | — | `8.31 / 11.28 / 20.80 / 46.57 mm` |
| | 起始静止段（0–5 s）位置标准差 `[X, Y, Z]` | `[5.96, 19.65, 4.09] mm` | `[5.96, 19.65, 4.09] mm` | 无静止扰动 |
| **姿态** | 融合前后欧拉角 RMSE `[Roll, Pitch, Yaw]` | — | — | `[0.098°, 0.100°, 0.183°]` |
| | 融合前后欧拉角最大差 `[Roll, Pitch, Yaw]` | — | — | `[0.524°, 0.504°, 1.353°]` |
| **速度** | 峰值合速度 | `0.8540 m/s` | `0.8298 m/s` | `-24.2 mm/s` |
| | 帧间速度平滑度 $\text{RMS}(\|\Delta\mathbf{v}/\Delta t\|)$ | `0.5246 m/s²` | **`0.4834 m/s²`** | **更平滑（-7.9%）** |
| | 与 REVE 多普勒速度 3D RMSE | `57.6 mm/s` | **`54.3 mm/s`** | **残差降低 `-3.3 mm/s`** |
| | 与 REVE 逐轴 RMSE `[Vx, Vy, Vz]` (IMU 系) | `[30.5, 35.0, 34.0] mm/s` | **`[26.8, 33.4, 33.3] mm/s`** | 前向主轴残差收紧 `12.1%` |
| | 融合前后 3D 速度差（中位 / RMSE / P95 / Max） | — | — | `15.26 / 20.81 / 40.08 / 84.64 mm/s` |

### 3.2 滤波器后验不确定度（运动段均值 $1\sigma = \sqrt{\text{diag}(\mathbf{P})}$）

| 状态分量 | 融合前 (`radar_en=false`) | 融合后 (`radar_en=true`) | 变化 |
| --- | --- | --- | --- |
| **位置 $1\sigma$ `[X, Y, Z]`** | `[1.028, 1.185, 1.217] mm` | **`[1.011, 1.177, 1.198] mm`** | 收紧 `0.7% ~ 1.7%` |
| **姿态 $1\sigma$ `[Roll, Pitch, Yaw]`** | `[0.1828°, 0.1698°, 0.1580°]` | **`[0.1696°, 0.1574°, 0.1498°]`** | **收紧 `5.2% ~ 7.3%`** |

### 3.3 雷达卡方门限（`chi2_thr = 16.0`）统计

- **参与检验运动帧**：`431` 帧，**接受 `424` 帧（`98.38%`）**，**拒绝 `7` 帧（`1.62%`）**；
- **接受帧 $\chi^2$ 分布**：中位数 **`2.50`**（理论 $\chi^2_3$ 为 `2.37`），均值 **`3.56`**（理论为 `3.00`），P90 = `8.66`，Max = `15.77`；
- **拒绝的 7 帧**：集中在起落/急转瞬态（`t = 16.05s, 16.11s, 16.23s, 17.44s, 23.52s, 34.12s, 65.41s`，$\chi^2 \in [18.5, 31.1]$），均被门限正常拦截。

---

## 4. 测试曲线与对比图

### 4.1 三轴速度对齐与融合残差曲线
展示 IMU 坐标系下融合前 FAST-LIO、融合后 FAST-LIO 与校准后的 REVE 速度三轴时序对比，以及三维速度差 $\|\mathbf{v}_{\text{fused}}-\mathbf{v}_{\text{base}}\|$。

![IMU-Frame 3-Axis Velocity Alignment](01_velocity_alignment.png)

### 4.2 平面轨迹与三维位置差对比
左图为 `camera_init` 坐标系下融合前后的 X-Y 平面轨迹重合度；右图为全程 68 秒内融合前后的逐轴及 3D 位置差。

![Trajectory and Position Difference](02_trajectory_comparison.png)

### 4.3 姿态差与后验协方差收紧曲线
展示融合前后的 Roll/Pitch/Yaw 偏差，以及位置与姿态后验标准差（$1\sigma$）随时间的变化趋势。

![Attitude Difference and Covariance](03_attitude_and_covariance.png)

### 4.4 卡方检验（$\chi^2$）时序与理论分布对比
左图展示全程 431 帧雷达观测的 $\chi^2$ 时序与门限截断；右图对比接受帧实测分布与 3 自由度理论 $\chi^2_3$ 概率密度曲线，验证噪声定标（`covariance_scale: 1.0`）一致性。

![Chi2 Gating and Distribution](04_chi2_and_metrics.png)

### 4.5 机体中心 FLU 坐标系（前/左/上）三轴速度对比
按 `body_kinematics` 参数（`imu_position: [-0.00875224, -0.02329, 0.04225897]`、`imu_rpy_deg: [0, -25, 180]`）将融合前后及 REVE 速度统一转换到机体几何中心 FLU 系：
- `15.5~16.5 s` 竖直拎起瞬间：峰值 `[Vx, Vy, Vz] = [-0.071, +0.072, +0.822] m/s`（纯 `+Vz` 向上，`Vx ≈ 0`）；
- `20~23 s` 水平直行段：均值 `[Vx, Vy, Vz] = [+0.608, -0.017, -0.010] m/s`（纯 `+Vx` 向前，`Vy/Vz ≈ 0`），直观验证了 `body_kinematics` 与雷达外参双重正确。

![Vehicle-Center Body FLU Velocity](05_body_frame_velocity.png)

---

## 5. 结论与下一步建议

1. **当前阶段结论（通过）**：
   - 新 25° 支架外参（`extrinsic_R`、`extrinsic_T`）、时间同步补偿（`time_offset: -0.112`、`time_tol: 0.18`）及噪声定标（`covariance_scale: 1.0`）已全部验证通过；
   - 在非退化室内环境下，雷达融合接受率达 `98.4%`，无任何发散或抖动，速度平滑度提升 `7.9%`，姿态后验不确定度收紧约 `5~7%`。
2. **下一步（退化场景专项验证）**：
   - 本次测试处于特征丰富的室内环境（激光自身位置标准差已达 `~1 mm`），尚未触发激光轴向退化；
   - 下一阶段需在**长直白墙走廊或真实管廊**录制往返/定距退化 bag，对比 `radar_en=false` 与 `radar_en=true` 的轴向距离误差和点云重影，并视管廊金属多径情况微调 `covariance_scale`（如 `0.2~0.5`）与 `chi2_thr`（如 `9.0~12.0`）。
