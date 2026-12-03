# Mid-360 + REVE（FAST-LIO2 + 毫米波雷达联合 IESKF + 后端回环对接 EGO-Planner）完整工作记忆交接文档

> 更新时间：2026-12-02 20:10  
> 工作空间：`/home/orangepi/MyWorks`（Git 分支：`main`，最近一次已推送提交：`bf78189`；当前本地有 Codex 联合 IESKF 改动及默认配置更新尚未提交）

---

## 1. 全局工作习惯与硬性规范

1. **编译命令**：统一使用 **`-j8`** 只编本包：
   ```bash
   source /opt/ros/noetic/setup.bash && catkin_make --pkg fast_lio_global -j8
   ```
   （`laserMapping.cpp` 单文件含大量 PCL/Eigen/IKFoM 模板，重编一次约 2.5 分钟；阈值类参数尽量做成 ROS 参数避免反复重编。）
2. **上传代码规则**：当用户说“上传代码”时，默认执行 `git add -A` → 编写简洁清晰的**中文** commit message 执行 `git commit` → `git push origin main` → 汇报提交哈希与提交说明。
3. **中文工科硕士毕业论文实验绘图规范**（优先复用 `test/integration/mid360_reve/scripts/thesis_plot_style.py`）：
   - 默认中文（`--lang zh`），支持 `--lang en` 切换；`FAST-LIO2`、`REVE`、`RMSE`、`ATE`、`RPE`、`NIS` 保留英文。
   - 中文字体使用**大陆国标简体宋体**（`~/.local/share/fonts/NotoSerifCJKsc-Regular.otf`，严禁误用 `Noto Serif CJK JP`）；英文数字 Times New Roman / `Liberation Serif`，数学字体 `stix`，`axes.unicode_minus = False`。
   - 纯白背景、闭合细黑四边盒、朝内刻度、浅灰细虚线网格；配色：**原版 FAST-LIO2 `#1B3B6F` 深蓝实线，本文算法 `#D94E28` 橙红虚线，参考/理论 `#1A1A1A` 黑实线**；无 `suptitle`，A4 宽 `148 mm`，紧凑 `7.0 pt` 图例。
   - 同时输出 **PDF（Cairo 矢量）+ SVG + 600 DPI PNG**；保留无损 `raw_data.npz`，严禁平滑/删改原始实验数据。

---

## 2. 当前前端定位状态（已验证定版，可直接使用）

### 2.1 核心算法状态（`src/FAST_LIO_GLOBAL/`）
- **联合 IESKF 全紧耦合（Codex 实现，已逐行审查并实测通过）**：
  - `include/IKFoM_toolkit/esekfom/esekfom.hpp`：在 `update_iterated_dyn_share_modified()` 中增加可选回调 `correct(x_, corrected_covariance, dx_)`，每次 IESKF 迭代采用分块消元（Schur 补）在同一点联合求解激光点面残差与雷达速度残差，收敛退出时复用原版 `SO3/S2` 切空间协方差搬移。
  - `src/laserMapping.cpp`：包含 200 Hz IMU 延迟速度补偿（`delay_comp_en: true`）、物理速度硬上限（`max_speed: 3.5`）、温和超限自洽满权重恢复（`16 < chi2 <= 100 && radar_consistent_count >= 2` 时当帧满权重不放大 `R`）、极端死锁兜底（Huber 上限 `2.0x`）、Schmidt-Kalman 偏置/重力隔离（外参行 `6..11` 与 `bg/ba/grav` 行 `15..22` 置零）。
  - `src/IMU_Processing.hpp`：公开 `get_acc_scale()`（Mid-360 IMU 加速度单位为 `g`）。
- **配置文件默认已切为联合 IESKF**：
  - `src/FAST_LIO_GLOBAL/config/mid360.yaml`：`joint_update_en: true`、`covariance_scale: 1.0`、`chi2_thr: 16.0`、`delay_comp_en: true`、`robust_recovery_en: true`、`max_speed: 3.5`（用户实机飞行速度上限 **`2.0 m/s`**，`3.5 m/s` 留足 `1.5 m/s` 余量，**无需改动**）、`degen_ratio_hi: 0.0`、`time_tol: 0.25`、`time_offset: -0.112`、`frame_id: "mmwave_radar"`。
  - `test/integration/mid360_reve/replay_rviz.launch` 与 `replay_ego_rviz.launch`：均已默认 `radar_en:=true`、`radar_joint_update_en:=true`。
  - **注意**：`mid360.yaml` 中 `radar/radar_en` 默认仍为 `false`。`mid360_live.launch` 默认开启 REVE 融合和回环后端，需在同一 ROS Master 另行启动 REVE 发布 `/reve/velocity`。

### 2.2 隧道包 `213601` 实测结果对比（全链路高负载，`170.4 m` 往返）
| 版本 | 起终点 3D 闭环差 | 去程速度偏（`40–75 s`） | 返程速度偏（`85–125 s`） | 卡方通过率 | Huber 降权 / 中位 $\chi^2$ |
| :--- | :---: | :---: | :---: | :---: | :---: |
| 原版纯 FAST-LIO2 | `90.68 m`（`45.1%`） | `-0.58 m/s` | `+1.01 m/s` | — | — |
| 序贯更新（修改 1） | `3.55 m`（`2.07%`） | `+0.002 m/s` | `+0.085 m/s` | `96.28%` | `72` / `4.42` |
| **联合 IESKF（当前默认）** | **`2.22 m`（`1.30%`，降 `97.55%`）** | **`+0.007 m/s`** | **`+0.058 m/s`** | **`96.50%`（`1242/1287`）** | **`0` / `3.61`** |

- 另注：原归档 `report/20261201_213601_tunnel_degen/` 中旧版轻负载那次 `0.076 m`（出洞 `0.44 m`）经逐帧核查系偶然正负抵消（掉头起步 `79–86 s` 被旧版误拒 7 帧导致欠走 `-0.75 m`，抵消了后段 `+1.2 m` 过冲后踩进 `ikd-Tree` 近邻吸附）；当前联合 IESKF 全程不欠走，`2.22 m`（`1.30%`）已是单颗毫米波雷达纯前端开环的真实物理极限（原始干净 REVE 自身往返积分差已有 `2.01 m`）。

### 2.3 已归档室内数据集
- `200534`（室内空中）：`100.00%`（`513/513`），相对原版 3D RMSE `8.72 mm`，中位 $\chi^2 = 0.89$。
- `165214`（室内高动态 `0.96 m/s`）：`99.57%`（`459/461`，无补偿仅 `88.50%`），相对原版 3D RMSE `11.62 mm`，中位 $\chi^2 = 1.09$。
- **待顺手补跑**：用 `joint_update_en=true` 对 `200534` 与 `165214` 跑一次快速回归确认零退化。

---

## 3. 已验证排除的弯路（勿重复尝试）

1. **不要将 `radar/covariance_scale` 降至 `0.5`**：会放大 $\chi^2$ 引发高频超限，闭环恶化至 `28.6 m` → 保持 `1.0`。
2. **不要将雷达更新放到激光 IESKF 之前（`pre-ICP`）**：退化激光会覆盖刚更新的速度导致发散（`44.7 m`）→ 已由联合 IESKF 彻底替代。
3. **不要开启 `h_share_model` 的轴向 `h_x` 特征值投影（`degen_ratio_hi > 0`）**：削弱返程 `ikd-Tree` 约束反而使误差从 `3.55 m` 恶化至 `6.37 m` → 保持 `degen_ratio_hi: 0.0`。

---

## 4. 下一步明确任务（交由 Codex 推进）

### 用户核心需求
- 后续实机接入 **EGO-Planner**（飞行速度上限 **`2.0 m/s`**），并且明确需要 **长距离精确绝对航点 + 返航精准降落**（即需要消除 `1.3%` 随距离累积的全局轴向漂移，如 170 m 往返的 `~2.2 m` 或更长距离的累计漂移）。

### 推荐架构与实现要点（严格 REP-105 两层坐标系隔离）
1. **绝对禁止把会跳变的回环位姿直接喂给 EGO-Planner / 飞控**：
   - **前端（`odom` / 当前 `planning_map` → `base_link`）**：保持现有 **联合 IESKF** 输出，永远连续平滑、零跳变，直接供飞控和 EGO-Planner 做局部避障与轨迹跟踪；
   - **后端（`map → odom/planning_map`）**：新增轻量后端回环与位姿图模块（例如关键帧管理 + 欧氏距离/ScanContext 回环候选检索 + 局部点云 ICP/GICP 精配准 + GTSAM 或轻量 6-DoF Pose Graph 优化），仅发布 **`map → planning_map`（或 `map → odom`）** TF 变换，把回环修正量（如 `~2.2 m`）吸收在这一层（可加平滑滤波过渡）；
   - **全局航点与返航目标**：外部下发 `map` 系的绝对航点 / 返航降落点 `goal_in_map`，由桥接节点通过实时 `T_{odom<-map}` 变换到连续的 `odom/planning_map` 系下再发给 EGO-Planner 执行。
2. **EGO-Planner 折返防“假墙”检查**：
   - 检查 `ego_planner`（`run_with_fastlio.launch` 及 `grid_map` 参数）在长距离折返重访旧区域时是否启用了局部滑动窗口与射线清除（raycasting），防止因 `1–2%` 累计漂移导致去程旧隧道口障碍物错位残留在返程路中间。
3. **实测验证目标**：
   - 在隧道包 `mid360_reve_tunnel_20261201_213601.bag` 上验证：前端 `odom` 连续零跳变（`~2.2 m`），回到隧道口时后端成功触发回环、将 `map` 系起终点全局闭环差从 **`2.22 m` 收敛至 `< 0.15 m`**（接近人工 `~9 cm` 摆放差），并验证与 `replay_ego_rviz.launch` 联调正常。
   - 同时确认 `joint_update_en=true` 在室内包 `200534` / `165214` 回归零退化。

### 本轮实现与验收

- `loop_backend.py` 增加关键帧、位置候选、点面 ICP、重力对齐四自由度位姿图以及 `map → planning_map` TF。`global_goal_bridge.py` 将全局 XYZ 航点、分段路线及 home 落点实时转换到 EGO 的局部坐标系。
- EGO 的点云栅格使用滚动窗口与射线清除。PX4Ctrl 可选接入局部落点，按既有下降状态机执行返航末段。171 m 航点、62 m 栅格滚动、清障与模拟飞控交接已通过。
- 隧道最终回放局部闭合差 2.19 m，在线全局闭合差 22.5 cm，最终图优化同帧闭合差 16.7 cm。15 cm 指标尚未达到。两个室内包前端时间戳逐帧对齐，位置 RMSE 为 8.97 mm 和 9.51 mm。详见 [本地联调报告](logs/rep105/REPORT.md)。
