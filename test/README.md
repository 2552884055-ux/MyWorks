# MyWorks 测试与论文实验总索引

所有工程测试与硕士论文实验统一放在 `test/` 下。**不删除任何原始数据**，按用途分为“论文实验归档”和“工程模块测试”两大类，命令默认从项目根目录 `/home/orangepi/MyWorks` 执行。

## 一、硕士论文实验归档（改论文直接看这里）

| 目录 | 定位与内容 | 说明入口 |
| --- | --- | --- |
| **`thesis_supplement/`** ⭐ | **改 Word 必看精简补充包**：仅含针对评审 4 项重大缺陷（缺陷 1/3/4/5）的最终高清图（PNG/SVG/PDF）与三线表 | [补充包说明](thesis_supplement/README.md) |
| **`thesis_140m_deterministic/`** ⭐ | **140 m 实飞 100% 确定性全套消融**：单线程同步读包（~5.5x 满速，0.000 m 差异），含 8 组消融 29 点沿程 RMSE 汇总表与极简点图 | [确定性消融汇总](thesis_140m_deterministic/SUMMARY.md) |
| **`thesis_experiments/`** | **按论文小节一一对应的全量归档**（`3.1.3` + `6.2.1`~`6.3.5` 共 12 个子目录，保留完整中间回放 `.bag` 以便追溯复现） | [12 小节目录索引](thesis_experiments/README.md) |

## 二、工程模块测试与联调

| 我想验证 | 需要什么 | 启动与通过标准 |
| --- | --- | --- |
| STM32 串口、四路 ToF 测距、实时挡板显示与近障制动 | ToF 采集板和 ROS Noetic | [ToF 台架测试](tof/README.md) · [制动验证报告](tof/braking_verification/SUMMARY.md) |
| IWR6843AOP 点云、REVE 三轴速度和实时图 | IWR6843AOP 和 ROS Noetic | [REVE 实时测速台架测试](reve/README.md) |
| Mid-360、REVE 和纯 FAST-LIO 一键录包 / RViz 回放 | Mid-360、IWR6843AOP 和 ROS Noetic | [Mid-360 与 REVE 同步采集](integration/mid360_reve/README.md) |
| **100% 确定性离线满速回放**（不丢帧、0 差异复现） | 已编译 `fast_lio_global`、任意 `.bag` | [replay_deterministic.launch](integration/mid360_reve/replay_deterministic.launch) |
| EGO 轨迹进入 PX4Ctrl 并触发内置 ToF 限幅 | ROS Noetic、已编译的 PX4Ctrl、同步 rosbag | [离线控制联调](integration/mid360_reve/README.md#ego-与-px4ctrl-内置-tof-离线控制联调) |
| 激光平移约束强度与退化方向 | ROS Noetic、已编译的 FAST-LIO、隧道与室内 rosbag | [几何退化量化报告](integration/mid360_reve/report/geometry_degeneracy/TEST_REPORT.md) |
| 历史七组实验归档 | ROS Noetic、已有历史归档 | [Codex 实验总索引](integration/mid360_reve/report/thesis_experiments_codex/README.md) |

## 后续测试怎么归档

- 单个模块的测试放到 `test/<模块名>/`，例如后续可用 `fast_lio/`、`reve/`。跨模块联调放到 `test/integration/<链路名>/`。有测试后再创建目录。
- 每个目录用 `README.md` 说明测试目的、前置条件、启动命令、关键话题和通过标准。需要实机、仿真或 bag 回放时，写清楚输入来源。
- 启动文件和可复现的脚本放在对应模块下，文件名写明用途。运行日志、曲线截图和大体积 bag 放到 `logs/` 或数据目录，在测试说明里记录路径。
- 在每个测试 launch 文件顶部用 XML 注释写出可直接复制的启动命令。
