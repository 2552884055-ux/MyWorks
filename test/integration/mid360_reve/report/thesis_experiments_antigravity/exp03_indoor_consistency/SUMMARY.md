# 实验 3：室内正常与高动态环境定位一致性实验（对应论文 6.2.1）

对比原版纯 FAST-LIO2 与最新版默认联合 IESKF（`radar_en=true, joint_update_en=true`）在室内特征丰富场景下的定位一致性，验证引入毫米波雷达联合更新不会破坏正常环境精度。

## 核心指标表（可直接填入论文三线表）

| 数据集 | 匹配帧数 | 3D 位置 RMSE / 中位 / P95 (mm) | 欧拉角 3D RMSE (°) | 总路程相对偏差 | 卡方通过率 | 中位 NIS | 位置 / 姿态 $1\sigma$ 变化率 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| 200534 室内空中 | 760 | 9.72 / 4.85 / 20.91 | 0.189 | +0.031% | 100.00% (519/519) | 0.62 | -0.48% / -4.56% |
| 165214 室内高动态 | 777 | 9.51 / 6.43 / 18.78 | 0.174 | -0.303% | 100.00% (461/461) | 0.77 | -0.13% / -3.32% |

## 复现命令
```bash
python3 test/integration/mid360_reve/scripts/run_slam_replay.py --bag src/FAST_LIO_GLOBAL/rosbags/mid360_reve_25deg_indoor_calib_air_20261130_200534.bag --out-dir <out>/exp03_200534_joint --radar-en true --joint-en true --radar-frame radar_reve
python3 test/integration/mid360_reve/scripts/run_slam_replay.py --bag src/FAST_LIO_GLOBAL/rosbags/mid360_reve_indoor_20261201_165214.bag --out-dir <out>/exp03_165214_joint --radar-en true --joint-en true --radar-frame mmwave_radar
```
