# Mid-360 + IWR6843AOP 毫米波雷达速度融合离线测试报告

- **测试日期**：2026-11-30
- **测试工程**：`MyWorks`（`FAST_LIO_GLOBAL` + `ti_mmwave_rospkg` + `radar_ego_velocity_estimator`）
- **配置文件**：[`src/FAST_LIO_GLOBAL/config/mid360.yaml`](../../../../../src/FAST_LIO_GLOBAL/config/mid360.yaml)
- **测试数据包**：[`src/FAST_LIO_GLOBAL/rosbags/mid360_reve_25deg_indoor_calib_air_20261130_200534.bag`](../../../../../src/FAST_LIO_GLOBAL/rosbags/mid360_reve_25deg_indoor_calib_air_20261130_200534.bag)

---

## 1. 测试目的与硬件配置

本次测试用于验证在 **Mid-360（180° 偏航反装 + 前倾 25°）** 与 **TI IWR6843AOP（25° 支架）** 刚性安装条件下（空中手持初始化 + 室内往返运动）：
1. 传感器时间同步、外参标定及数据包完整性；
2. 开启毫米波雷达多普勒自速度融合（`radar/radar_en: true`）后，与纯激光惯性里程计（`radar/radar_en: false`）在非退化环境下的轨迹一致性、速度平滑性、协方差收紧效果及 $\chi^2$ 卡方抗野值表现。

### 1.1 传感器坐标关系（以机体 FLU：`+X 前 / +Y 左 / +Z 上` 为基准）

| 传感器 / 坐标系 | 机体系位置 `(X, Y, Z)` (mm) | 安装姿态 | 自身轴向 |
| --- | --- | --- | --- |
| **机体几何中心** (`vehicle_center`) | `(0, 0, 0)` | 水平基准 `0°` | `+X 前、+Y 左、+Z 上` |
| **Mid-360 内置 IMU** (`body`) | `(-8.75, -23.29, +42.26)` | 偏航 `180°` 反装 + 前倾 `25.0°`（本包初始手持静止实测俯仰 `25.76°`、横滚 `2.49°`） | `+X 朝尾斜上 25°、+Y 朝右、+Z 朝前斜上 25°` |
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

> **说明**：在本新数据包上网格搜索 REVE 最优时差为 `-0.114 s`（对应 3D 速度对齐 RMSE `55.43 mm/s`），与当前 `mid360.yaml` 中的 `time_offset: -0.112`（RMSE `55.44 mm/s`）仅差 `2 ms`，时差与外参标定保持高度稳定。

---

## 2. 测试数据包完整性校验

测试包 `mid360_reve_25deg_indoor_calib_air_20261130_200534.bag` 总时长 `79.2 s`（有效里程计 `75.9 s`），体积 `284.5 MB`，包含空中手持静止初始化（~13.5 s）+ `24.8 m` 室内 4 段往返行走与转向。

| 话题 | 类型 | 消息数 | 完整性检查结果 |
| --- | --- | ---: | --- |
| `/livox/lidar` | `livox_ros_driver2/CustomMsg` | 763 | 0 乱序，每帧最少 `19296` 点，平均帧长 `0.1000 s` |
| `/livox/imu` | `sensor_msgs/Imu` | 15275 | 0 乱序，0 `NaN/Inf`，`200.0 Hz` 完整覆盖 |
| `/reve/velocity` | `geometry_msgs/TwistWithCovarianceStamped` | 790 | `frame_id` 全为 `radar_reve`，协方差 100% 正定；静止零速 `271` 帧，有效运动 `519` 帧 |
| `/ti_mmwave/radar_scan_pcl` | `sensor_msgs/PointCloud2` | 790 | 原始 3D 多普勒点云完整（可用于离线重跑 REVE） |
| `/Odometry` | `nav_msgs/Odometry` | 760 | 纯 FAST-LIO（`radar_en=false`）基线参考 |

---

## 3. 融合前 vs 融合后定量数据对比

离线在独立 ROS Master 上以 `use_sim_time=true` 及与 `record_alignment.launch` 一致的建图参数（`feature_extract_enable=false`、`point_filter_num=3`、`max_iteration=3`、`filter_size_surf=0.5`、`filter_size_map=0.5`、`cube_side_length=1000`）回放 `/livox/lidar`、`/livox/imu`、`/reve/velocity`，对比 `radar_en=false`（基线）与 `radar_en=true`（融合）全部 `760` 帧输出：

### 3.1 状态估计对比

| 类别 | 指标 | 融合前 (`radar_en=false`) | 融合后 (`radar_en=true`) | 差异 / 改善 |
| --- | --- | --- | --- | --- |
| **位置** | 全程总路程 | `24.7963 m` | `24.7737 m` | `-22.6 mm`（`0.09%`） |
| | 终点坐标 `[X, Y, Z]` (m) | `[0.4538, -0.1326, -0.2531]` | `[0.4574, -0.1372, -0.2533]` | 终点模长差 `+4.3 mm` |
| | 融合前后逐轴 RMSE `[X, Y, Z]` | — | — | `[6.32, 3.93, 3.74] mm` |
| | 融合前后 3D 位置差（中位 / RMSE / P95 / Max） | — | — | `5.32 / 8.33 / 16.39 / 27.38 mm` |
| | 起始静止段（0–5 s）位置标准差 `[X, Y, Z]` | `[5.72, 4.53, 2.64] mm` | `[5.72, 4.53, 2.64] mm` | 无静止扰动 |
| **姿态** | 融合前后欧拉角 RMSE `[Roll, Pitch, Yaw]` | — | — | `[0.083°, 0.076°, 0.120°]` |
| | 融合前后欧拉角最大差 `[Roll, Pitch, Yaw]` | — | — | `[0.461°, 0.401°, 0.707°]` |
| **速度** | 峰值合速度 | `0.6843 m/s` | `0.6910 m/s` | `+6.6 mm/s` |
| | 帧间速度平滑度 $\text{RMS}(\|\Delta\mathbf{v}/\Delta t\|)$ | `0.4075 m/s²` | **`0.3724 m/s²`** | **更平滑（-8.6%）** |
| | 与 REVE 多普勒速度 3D RMSE | `55.4 mm/s` | **`53.4 mm/s`** | **残差降低 `-2.0 mm/s`** |
| | 与 REVE 逐轴 RMSE `[Vx, Vy, Vz]` (IMU 系) | `[25.8, 36.3, 33.0] mm/s` | **`[24.5, 34.7, 32.3] mm/s`** | 三轴残差全面收紧（X 轴 `-5.2%`） |
| | 融合前后 3D 速度差（中位 / RMSE / P95 / Max） | — | — | `12.68 / 18.30 / 35.94 / 65.61 mm/s` |

### 3.2 滤波器后验不确定度（运动段均值 $1\sigma = \sqrt{\text{diag}(\mathbf{P})}$）

| 状态分量 | 融合前 (`radar_en=false`) | 融合后 (`radar_en=true`) | 变化 |
| --- | --- | --- | --- |
| **位置 $1\sigma$ `[X, Y, Z]`** | `[1.031, 1.119, 1.132] mm` | **`[1.020, 1.107, 1.124] mm`** | 收紧 `0.7% ~ 1.1%` |
| **姿态 $1\sigma$ `[Roll, Pitch, Yaw]`** | `[0.1799°, 0.1634°, 0.1495°]` | **`[0.1674°, 0.1536°, 0.1414°]`** | **收紧 `5.4% ~ 6.9%`** |

### 3.3 雷达卡方门限（`chi2_thr = 16.0`）与 IMU 延迟补偿消融统计

| 指标 | 无延迟补偿 (`delay_comp_en=false`) | **IMU 延迟补偿 (`delay_comp_en=true`)** |
| --- | ---: | ---: |
| **参与检验 / 通过帧数** | `517` 帧 / `511` 帧（`98.84%`） | **`513` 帧 / `513` 帧（`100.00%`）** |
| **拒绝帧数** | `6` 帧（`1.16%`） | **`0` 帧（`0.00%`）** |
| **通过帧 NIS 中位数 / 均值 / P90 / Max** | `2.55` / `3.32` / `6.75` / `12.72` | **`0.93` / `1.23` / `2.55` / `11.49`** |
| **融合前后 3D 速度差 RMSE** | `18.30 mm/s` | **`17.60 mm/s`** |
| **位置后验 $1\sigma$ `[X, Y, Z]`** | `[1.020, 1.107, 1.124] mm` | **`[1.015, 1.092, 1.114] mm`** |

---

## 4. 测试曲线与对比图

> **绘图规范与导出格式**：以下插图均由全局硕士论文绘图配置 [`../../scripts/thesis_plot_style.py`](../../scripts/thesis_plot_style.py) 与 [`../../scripts/plot_mid360_reve_figures.py`](../../scripts/plot_mid360_reve_figures.py) 基于原始无损数据（[`data/raw_data.npz`](data/raw_data.npz)）生成，同目录同步提供 **PDF 矢量图、SVG 矢量图与 600 DPI PNG 高清位图**，并支持 `--lang zh`（默认）/ `--lang en` 切换。

### 4.1 三轴速度对齐与融合残差曲线
展示 IMU 坐标系下融合前 FAST-LIO、融合后 FAST-LIO 与校准后的 REVE 速度三轴时序对比，以及三维速度差 $\|\mathbf{v}_{\text{fused}}-\mathbf{v}_{\text{base}}\|$。

![IMU-Frame 3-Axis Velocity Alignment](01_velocity_alignment.png)

### 4.2 平面轨迹与三维位置差对比
左图为 `camera_init` 坐标系下融合前后的 X-Y 平面轨迹重合度；右图为全程 75.9 秒内融合前后的逐轴及 3D 位置差。

![Trajectory and Position Difference](02_trajectory_comparison.png)

### 4.3 姿态差与后验协方差收紧曲线
展示融合前后的 Roll/Pitch/Yaw 偏差，以及位置与姿态后验标准差（$1\sigma$）随时间的变化趋势。

![Attitude Difference and Covariance](03_attitude_and_covariance.png)

### 4.4 卡方检验（$\chi^2$）时序与理论分布对比
左图展示全程 517 帧雷达观测的 $\chi^2$ 时序与门限截断；右图对比接受帧实测分布与 3 自由度理论 $\chi^2_3$ 概率密度曲线，验证噪声定标（`covariance_scale: 1.0`）一致性。

![Chi2 Gating and Distribution](04_chi2_and_metrics.png)

### 4.5 机体中心 FLU 坐标系（前/左/上）三轴速度对比
按 `body_kinematics` 参数（`imu_position: [-0.00875224, -0.02329, 0.04225897]`、`imu_rpy_deg: [0, -25, 180]`）将融合前后及 REVE 速度统一转换到机体几何中心 FLU 系：
- `1~13 s` 空中手持静止初始化段：均值 `[Vx, Vy, Vz] = [+0.001, +0.000, -0.001] m/s`，标准差 `[10.5, 7.2, 5.1] mm/s`，无地面拎起瞬态尖峰；
- `29~39 s` 水平直行段：均值 `[Vx, Vy, Vz] = [+0.540, +0.013, +0.031] m/s`；`68~73 s` 末段直行：均值 `[+0.592, -0.013, +0.047] m/s`（主运动集中于机体前向 `+Vx`，侧向 `Vy` 与垂向 `Vz` 接近零），直观验证了 `body_kinematics` 与雷达外参双重正确。

![Vehicle-Center Body FLU Velocity](05_body_frame_velocity.png)

### 4.6 IMU 延迟观测补偿消融对比（无补偿 vs IMU 反向传播补偿）
对比 `delay_comp_en=false`（`98.8%` 通过）与 `delay_comp_en=true`（`100.0%` 通过，0 误拒）的 NIS 时序与累积分布函数（CDF）。

![IMU Delay Compensation Ablation](06_delay_comp_ablation.png)

---

## 5. 结论与下一步建议

1. **当前阶段结论（通过）**：
   - 更换为空中手持初始化新数据包（`mid360_reve_25deg_indoor_calib_air_20261130_200534.bag`）后，既有 25° 支架外参（`extrinsic_R`、`extrinsic_T`）、时间同步补偿（`time_offset: -0.112`、`time_tol: 0.18`）与噪声定标（`covariance_scale: 1.0`）无需修改即直接通过验证；
   - 在非退化室内环境下，雷达融合接受率达 **`98.84%`**（`511/517`），3D 速度对齐 RMSE **`53.4 mm/s`**，速度平滑度提升 **`8.6%`**，融合前后 3D 位置差 RMSE 仅 **`8.33 mm`**，姿态后验不确定度收紧约 **`5.4% ~ 6.9%`**。
2. **下一步（退化场景专项验证）**：
   - 本次测试仍处于特征丰富的室内环境（激光自身位置标准差已达 `~1 mm`），尚未触发激光轴向退化；
   - 下一阶段需在**长直白墙走廊或真实管廊**录制往返/定距退化 bag，对比 `radar_en=false` 与 `radar_en=true` 的轴向距离误差和点云重影，并视管廊金属多径情况微调 `covariance_scale`（如 `0.2~0.5`）与 `chi2_thr`（如 `9.0~12.0`）。
