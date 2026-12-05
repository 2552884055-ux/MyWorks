# 实验 6：后端回环闭环精度与 REP-105 里程计连续性验证（对应论文 6.2.4）

在 170.4 m 隧道往返包 `213601` 上同时运行联合 IESKF 前端与 `loop_backend.py` 后端，验证全局闭环收敛精度与局部里程计无跳变特性。

## 核心指标表（可直接填入论文三线表）

| 指标项 | 实测值 |
| :--- | :---: |
| 回环前前端开环 3D 闭环差 | 2.197 m |
| 回环后在线全局 3D 闭环差 | **0.231 m (23.1 cm)** |
| 后端位姿图最终同帧 3D 闭环差 | **0.231 m (23.1 cm)** |
| 关键帧数 / 触发回环次数 | 79 / 2 次 |
| 单次位姿图优化均值 / 最大耗时 | 3.46 ms / 3.59 ms |
| 回环触发瞬间 `map→body` 修正跳变量 | 1.943 m (`t = 152.30 s`) |
| 同一时刻 `camera_init→body` 最大帧间位置 / 速度增量 | **7.9 mm / 21.4 mm/s** |

## 复现命令
```bash
python3 test/integration/mid360_reve/scripts/run_slam_replay.py --bag src/FAST_LIO_GLOBAL/rosbags/mid360_reve_tunnel_20261201_213601.bag --out-dir <out>/exp04_tunnel_joint --radar-en true --joint-en true --loop-backend
python3 test/integration/mid360_reve/scripts/analyze_exp06.py --run-dir <out>/exp04_tunnel_joint --lang zh
```
