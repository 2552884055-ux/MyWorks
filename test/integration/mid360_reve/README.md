# Mid-360 与 REVE 同步采集

[返回测试索引](../../README.md)

此测试同时启动 Mid-360 激光和内置 IMU、IWR6843AOP 驱动、REVE、纯 FAST-LIO 以及 rosbag 录制。里程计来自雷达融合关闭的 FAST-LIO，用于离线检查外参和时差。

前置条件为已编译的 MyWorks 工作区、已连接且网络配置匹配的 Mid-360，以及可访问 TI 驱动配置中两个串口的 IWR6843AOP。当前 Mid-360 配置要求主机网口地址为 `192.168.1.50`，设备地址为 `192.168.1.144`。启动前关闭占用同一设备的驱动。

```bash
cd /home/orangepi/MyWorks && source devel/setup.bash && mkdir -p logs/reve && \
roslaunch --sigint-timeout 45 test/integration/mid360_reve/record_alignment.launch \
  bag_path:="$PWD/logs/reve/alignment_$(date +%Y%m%d_%H%M%S).bag"
```

默认关闭图形窗口。可追加 `plot:=true` 打开 REVE 速度图，或用 `radar_rviz:=true` 显示毫米波点云。

装在同一刚性支架上的设备先静止约 10 秒，再做前后、左右往返和加减速，最后转动。按 Ctrl+C 后等待 rosbag 完成写盘。采集结果在 `logs/reve/`。

| 录制话题 | 内容 |
| --- | --- |
| `/livox/lidar` | Mid-360 激光点云及点内时间 |
| `/livox/imu` | Mid-360 内置 IMU |
| `/ti_mmwave/radar_scan_pcl` | 毫米波检测点云 |
| `/reve/velocity` | REVE 速度和协方差 |
| `/Odometry` | 纯 FAST-LIO 里程计 |

通过标准是 bag 正常收尾，`rosbag info` 显示五个话题都有消息，采集覆盖静止与运动段。时间偏差和外参需要用录制结果离线验证。

## 在开发板上查看建图

`replay_rviz.launch` 的 **Current Scan** 和 **Registered Map** 使用独立显示话题
`/visualization/cloud_registered`，默认每 10 个点显示 1 个，发布频率上限为 3 Hz。
勾选 **Registered Map** 可累积展示，**Fixed Frame** 使用 `planning_map`。
如果仍有卡顿，可把显示步长调到 20，频率上限调到 2 Hz，并将图层内的 **Decay Time** 调到 30 秒。

```bash
source devel/setup.bash
roslaunch test/integration/mid360_reve/replay_rviz.launch \
  bag_path:="$PWD/src/FAST_LIO_GLOBAL/rosbags/mid360_reve_tunnel_20261201_213601.bag" \
  radar_frame:=mmwave_radar rate:=1.0 viz_cloud_stride:=20 viz_cloud_hz:=2.0
```

显示参数作用于 RViz 用的点云。建图和回环使用原来的点云输入，离线回放不打开 RViz 时可用
`rviz:=false`，此时默认也关闭轻量显示话题。

## EGO-Planner 全局闭环与绝对航点回放

在已编译的 ROS Noetic 工作区中使用隧道包，默认开启联合融合、回环后端和航点桥接。

```bash
source devel/setup.bash
roslaunch test/integration/mid360_reve/replay_ego_rviz.launch \
  bag_path:="$PWD/src/FAST_LIO_GLOBAL/rosbags/mid360_reve_tunnel_20261201_213601.bag" \
  radar_frame:=mmwave_radar
```

`map → planning_map → base_link` 是导航 TF 链。后端在 `map → planning_map` 上更新回环修正，EGO 使用 `/body_odometry` 和 `/planning/cloud_registered` 进行局部规划。RViz 的固定坐标系默认为 `planning_map`，选择 `map` 可以查看全局修正。后端的 `/loop_backend/global_pose` 和 `/loop_backend/path` 可用于全局显示。

| 接口 | 用法 |
| --- | --- |
| `/navigation/goal`，`geometry_msgs/PoseStamped` | 下发 `map` 系 XYZ 绝对航点，单位米 |
| `/navigation/route`，`nav_msgs/Path` | 下发 `map` 系多段航点，可用于转弯走廊等路线 |
| `/navigation/return_home`，`std_srvs/Trigger` | 返航至启动时记录的静止 home 关键帧上方 |
| `/navigation/return_goal`，`geometry_msgs/PoseStamped` | 返航至指定落点上方，落点须位于 home 关键帧的 0.5 m 内 |
| `/planning/local_goal`，`geometry_msgs/PoseStamped` | 桥接重投影后的本地 XYZ，回环后按目标位移阈值触发重规划 |
| `/navigation/landing_ready`，`geometry_msgs/PoseStamped` | home 点云匹配有效且悬停达到位置与速度门限后发布的本地落点 |

PoseStamped 航点需要有效四元数，只指定位置时可使用 `orientation.w=1`。EGO 按轨迹方向控制航向。

现场使用 `mid360_live.launch` 时默认开启 REVE 融合、回环后端和航点桥。REVE 需在同一 ROS Master 发布 `/reve/velocity`。默认全局原点取本次启动的 `planning_map` 原点。已测量的场地坐标可通过 `map_origin_xyz_yaw:='[x, y, z, yaw]'` 配置，姿态参数单位为弧度。绝对坐标精度取决于场地标定与后端重访约束。

PX4Ctrl 的 `run_with_fastlio.launch` 接受 `precision_land_enabled:=true`，使用 `/body_odometry` 并在已解锁、OFFBOARD、RC 命令档和新鲜近地目标有效时接管垂直下降。下降的水平定点来自桥接后的 `planning_map` 落点。实飞验收需另测，离线轨迹回放和合成悬停测试可覆盖导航与落点交接条件。

## EGO 与 PX4Ctrl 内置 ToF 离线控制联调

此入口使用 rosbag 提供真实的激光、IMU 和 REVE 数据，运行定位、EGO 和 PX4Ctrl。软件测试节点提供飞控状态、RC 和 IMU 反馈。默认在进入 OFFBOARD 后向 EGO 下发当前机头方向前方 3 m 的目标，合成前向 ToF 在首条轨迹指令后维持 1.5 m 三秒，再切换到 0.25 m。姿态与推力指令发布到隔离的 `/offline_control/attitude_target`。

需要 ROS Noetic、已编译的工作区、PX4Ctrl 和 `mavros_msgs` 的 Python 接口，以及本地 rosbag。从 MyWorks 根目录启动。

```bash
source devel/setup.bash
if [ -f .build_deps/mavros-root/setup-local.bash ]; then
  source .build_deps/mavros-root/setup-local.bash
fi
export ROS_MASTER_URI=http://127.0.0.1:11446 ROS_IP=127.0.0.1
roslaunch -p 11446 test/integration/mid360_reve/replay_ego_control.launch rviz:=false
```

| 话题 | 用途 |
| --- | --- |
| `/body_odometry`、`/planning/bspline`、`/position_cmd` | 核对定位、EGO 样条和跟踪目标，控制坐标系为 `planning_map` |
| `/offline_control/tof/front`、`rear`、`left`、`right` | 合成的四路测距 |
| `/offline_control/tof_phase` | 标记合成前方畅通、合成前方受阻或录包测距 |
| `/offline_control/debug` | 查看控制器限幅后的目标速度和加速度 |
| `/offline_control/attitude_target` | 查看隔离的姿态与推力输出 |

通过标准为 EGO 发布样条及跟踪目标，PX4Ctrl 进入 `CMD_CTRL` 后持续发布有限值的姿态与推力，前方受阻时抑制朝前的目标速度与加速度。使用 `tof_enabled:=false` 可在同一数据包和合成场景下进行对照。使用带 `/tof/front` 等四路话题的同步 bag 时，传 `synthetic_tof:=false bag_path:=/绝对路径/数据.bag`。使用 RViz 手动下发目标时可传 `auto_goal:=false`。此测试测量的是控制输出，机体运动由录包提供。
