# FAST_LIO_GLOBAL 离线测试数据包说明

本目录用于存放 Mid-360 + TI IWR6843AOP（REVE）同步采集的 rosbag，用于离线外参/时差标定、雷达速度融合验证及管廊抗退化调参。

## 命名规范

`<传感器组合>_<雷达支架倾角>_<场景与用途>_<YYYYMMDD_HHMMSS>.bag`

例如：
- `mid360_reve_25deg_indoor_calib_air_20261130_200534.bag`（室内空中手持初始化标定与基准验证）
- `mid360_reve_25deg_tunnel_degen_<时间>.bag`（后续管廊退化测试建议命名）

---

## 数据包清单

### 1. `mid360_reve_25deg_indoor_calib_air_20261130_200534.bag`
- **大小 / 时长**：`284.5 MB` / `79.2 s`（有效里程计 `75.9 s`，总行程 `24.8 m`）
- **采集场景与动作**：普通室内（非退化场景），空中手持静止初始化 ~13.5 s → 4 段水平往返行走与转弯 → 返回终点附近
- **硬件安装状态**：
  - **Mid-360**：相对机体 FLU 偏航反装 `180°` + 前倾 `25.0°`（本包手持静态初始实测俯仰 `25.76°`，横滚 `2.49°`）
  - **IWR6843AOP**：25° 支架（实测波束相对水平面下倾 `27.3°`，比 Mid-360 多低头 `2.3°`）
- **录制话题**（全部来自 `MyWorks` 工作区节点）：

| 话题 | 类型 | 消息数 | 说明 |
| --- | --- | ---: | --- |
| `/livox/lidar` | `livox_ros_driver2/CustomMsg` | 763 | Mid-360 原始点云（`10.0 Hz`，≥19296 点/帧） |
| `/livox/imu` | `sensor_msgs/Imu` | 15275 | Mid-360 内置 IMU（`200.0 Hz`） |
| `/reve/velocity` | `geometry_msgs/TwistWithCovarianceStamped` | 790 | REVE 雷达系三轴速度与正定协方差（有效运动 519 帧） |
| `/ti_mmwave/radar_scan_pcl` | `sensor_msgs/PointCloud2` | 790 | IWR6843AOP 原始 3D 多普勒点云（供离线重跑 REVE） |
| `/Odometry` | `nav_msgs/Odometry` | 760 | 纯 FAST-LIO（`radar_en=false`）基线参考里程计 |

- **配套配置与测试报告**：
  - 对应标定参数已写入 [`../config/mid360.yaml`](../config/mid360.yaml)（`time_offset: -0.112`，`time_tol: 0.18`）
  - 详细图文测试报告见 [`../../../test/integration/mid360_reve/report/20261130_200534_indoor_calib_air/TEST_REPORT.md`](../../../test/integration/mid360_reve/report/20261130_200534_indoor_calib_air/TEST_REPORT.md)（3D 速度对齐 RMSE `53.4 mm/s`，融合接受率 `98.84%`）

---

## 离线回放与录制命令

### 1. 离线回放验证融合（只播放传感器输入话题，避免与旧 `/Odometry` 冲突）
```bash
# 建议先设置 use_sim_time
rosparam set use_sim_time true

# 终端 1：加载配置及核心建图参数，启动 fastlio_mapping_global（按需设置 radar/radar_en true 或 false）
cd /home/orangepi/MyWorks && source devel/setup.bash
rosparam load src/FAST_LIO_GLOBAL/config/mid360.yaml
rosparam set feature_extract_enable false
rosparam set point_filter_num 3
rosparam set max_iteration 3
rosparam set filter_size_surf 0.5
rosparam set filter_size_map 0.5
rosparam set cube_side_length 1000
rosparam set pcd_save/pcd_save_en false
rosparam set radar/radar_en true
rosrun fast_lio_global fastlio_mapping_global

# 终端 2：回放数据包
rosbag play --clock src/FAST_LIO_GLOBAL/rosbags/mid360_reve_25deg_indoor_calib_air_20261130_200534.bag \
  --topics /livox/lidar /livox/imu /reve/velocity
```

### 2. 后续录制新数据包（如管廊退化测试）
```bash
# 若机载后台自动启动了系统版驱动，必须连同父级 roslaunch 一起停止（否则 fast_lio 会 respawn 重启抢占 laserMapping）
sudo pkill -INT -f "roslaunch livox_ros_driver2|roslaunch fast_lio" && sleep 2

cd /home/orangepi/MyWorks && source devel/setup.bash && \
roslaunch --sigint-timeout 45 test/integration/mid360_reve/record_alignment.launch \
  bag_path:="$PWD/src/FAST_LIO_GLOBAL/rosbags/mid360_reve_25deg_tunnel_degen_$(date +%Y%m%d_%H%M%S).bag"
```
