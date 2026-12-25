# 实飞目录 (`flight/`)

存放后续**实机飞行**相关的启动配置、测试脚本与记录，与 `sim/`（仿真）、`test/`（离线测试与论文实验）完全分离。

## 目录结构

| 路径 | 用途 |
| --- | --- |
| `fastlio_ego_live.launch` | 实飞主启动文件：Mid-360 驱动 + 原生 FAST-LIO2 + `body_kinematics` + EGO-Planner（默认关闭毫米波雷达、回环后端与 ToF） |
| `scripts/` | 后续实飞测试、航点任务、检查脚本 |

## 实飞启动方式

### 1. 一键启动（实飞推荐：含 MAVROS + `px4ctrl`）

```bash
source /opt/ros/noetic/setup.bash
source /home/ym/Desktop/lhy/MyWorks/devel/setup.bash
roslaunch /home/ym/Desktop/lhy/MyWorks/flight/fastlio_ego_live.launch \
  start_px4:=true fcu_url:=/dev/ttyACM0:921600
```

（把 `/dev/ttyACM0:921600` 换成实际 PX4 串口/波特率；未接飞控做定位测试时去掉 `start_px4:=true` 即可。）

常用参数：
- `start_driver:=true|false`：是否同时启动 Mid-360 驱动（默认 `true`）
- `start_px4:=false|true`：是否同时启动 MAVROS + `px4ctrl`（默认 `false`，已自动关闭重复 EGO 与 ToF 并使用 `/body_odometry`）
- `obstacles_inflation:=0.25`：障碍物膨胀半径，按实机含桨半径 + 余量调整
- `max_vel:=1.0` / `max_acc:=1.0`：首次实飞默认限速 `1.0 m/s`，稳定后可按需提高（如 `2.0`）
- `ground_height:=-0.15`：相对于起飞时 `planning_map` 原点（机体中心）的地面高度
- `rviz:=false`：实机机载端默认关闭 RViz；地面站可视化时可设 `rviz:=true`

## 实飞前必查清单

1. **静置初始化**：上电启动后保持机体静止 2–3 秒，等 IMU 初始化与 `body_kinematics.py` 重力对齐完成，确认 `/body_odometry` 位置稳定在 `(0, 0, 0)` 附近。
2. **手推方向校验**：不起桨，手拿飞机分别向**前 (+X)、左 (+Y)、上 (+Z)** 移动，确认 `/body_odometry` 数值变化与 FLU 约定完全一致。
3. **保留遥控接管**：先用遥控/定点模式起飞悬停，确认定位稳定无漂移后再切 `OFFBOARD` 执行 EGO 目标点。
