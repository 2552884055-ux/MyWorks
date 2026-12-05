# MyWorks 测试索引

所有工程测试统一放在这里。先按要验证的模块找目录，再看该目录的 README，命令默认从项目根目录执行。

| 我想验证 | 需要什么 | 启动与通过标准 |
| --- | --- | --- |
| STM32 串口、四路 ToF 测距、速度限幅和两张实时图 | ToF 采集板和 ROS Noetic，可选桌面显示 | [ToF 台架测试](tof/README.md) |
| IWR6843AOP 点云、REVE 三轴速度和实时图 | IWR6843AOP 和 ROS Noetic，可选桌面显示 | [REVE 实时测速台架测试](reve/README.md) |
| Mid-360、REVE 和纯 FAST-LIO 一键录包 | Mid-360、IWR6843AOP 和 ROS Noetic | [Mid-360 与 REVE 同步采集](integration/mid360_reve/README.md) |
| EGO 轨迹进入 PX4Ctrl 并触发内置 ToF 限幅 | ROS Noetic、已编译的 PX4Ctrl、同步 rosbag | [离线控制联调](integration/mid360_reve/README.md#ego-与-px4ctrl-内置-tof-离线控制联调) |
| 激光平移约束强度与退化方向 | ROS Noetic、已编译的 FAST-LIO、隧道与室内 rosbag | [几何退化量化报告](integration/mid360_reve/report/geometry_degeneracy/TEST_REPORT.md) |
| 论文第三章与第六章七组实验 | ROS Noetic、已编译项目、实测录包与已有归档 | [Codex 实验总索引](integration/mid360_reve/report/thesis_experiments_codex/README.md) · [Antigravity 实验归档](integration/mid360_reve/report/thesis_experiments_antigravity/) |

## 后续测试怎么归档

- 单个模块的测试放到 `test/<模块名>/`，例如后续可用 `fast_lio/`、`reve/`。跨模块联调放到 `test/integration/<链路名>/`。有测试后再创建目录。
- 每个目录用 `README.md` 说明测试目的、前置条件、启动命令、关键话题和通过标准。需要实机、仿真或 bag 回放时，写清楚输入来源。
- 启动文件和可复现的脚本放在对应模块下，文件名写明用途。运行日志、曲线截图和大体积 bag 放到 `logs/` 或数据目录，在测试说明里记录路径。
- 在每个测试 launch 文件顶部用 XML 注释写出可直接复制的启动命令。
