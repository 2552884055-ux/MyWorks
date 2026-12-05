# 实验 4：长直隧道抗退化定位对比实验（对应论文 6.2.2）

在 170.4 m 往返长直隧道实采包 `213601` 上对比原版纯 FAST-LIO2 与最新版联合 IESKF，并统计 `laserMapping` 逐帧处理耗时。

## 核心指标表（可直接填入论文三线表）

| 方案 | 累计路程 (m) | 3D 闭环误差 (m) | 相对漂移率 | 去程速度偏 (40–75 s, m/s) | 返程速度偏 (85–125 s, m/s) | 卡方通过率 / 拦截帧 | 中位 $\chi^2$ | 单帧均值 / P95 耗时 (ms) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| 原版纯 FAST-LIO2 | 201.19 | 90.70 | 45.08% | -0.751 | -1.080 | — | — | 34.10 / 58.03 |
| **本文联合 IESKF** | **170.46** | **2.20** | **1.29%** | **+0.018** | **-0.085** | **95.42%** (59 帧) | **2.92** | **36.59 / 51.29** |

- 相对原版纯 FAST-LIO2，本文联合 IESKF 将 3D 闭环误差降低 **97.58%**；
- 单帧平均处理耗时 `36.59 ms`（P95 `51.29 ms`），远低于 10 Hz 周期 `100 ms`，满足机载实时性要求。

## 复现命令
```bash
python3 test/integration/mid360_reve/scripts/run_slam_replay.py --bag src/FAST_LIO_GLOBAL/rosbags/mid360_reve_tunnel_20261201_213601.bag --out-dir <out>/exp04_tunnel_base --radar-en false --runtime-log
python3 test/integration/mid360_reve/scripts/run_slam_replay.py --bag src/FAST_LIO_GLOBAL/rosbags/mid360_reve_tunnel_20261201_213601.bag --out-dir <out>/exp04_tunnel_joint --radar-en true --joint-en true --runtime-log --loop-backend
```
