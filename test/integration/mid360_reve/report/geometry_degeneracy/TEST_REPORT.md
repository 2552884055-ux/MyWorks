# Mid-360 激光几何退化程度量化

## 实验设计

使用隧道往返包 `213601`、室内地面初始化包 `165214` 和室内手持初始化包 `200534`。三组均运行当前联合 IESKF。另对同一个隧道包关闭 REVE，作为对点面匹配随估计轨迹变化的对照。回放仅使用原始激光、IMU 和 REVE 观测。

离线诊断程序从每帧最后一次有效点面线性化提取平移雅可比，取激光退化投影及雷达联合更新前的值。独立编译诊断程序，沿用相同的匹配、滤波、点云地图参数。全部统计使用逐帧值，没有对数据做平滑。

## 指标

令 \(N\) 为有效点面匹配数，\(\mathbf n_i\) 为匹配平面在 FAST-LIO 局部世界坐标系中的单位法向。激光平移几何矩阵为

\[
\mathbf H_t=\mathbf J_t^\mathsf{T}\mathbf J_t
=\sum_{i=1}^N \mathbf n_i\mathbf n_i^\mathsf{T}.
\]

- **最弱方向的相对约束** \(\rho=\lambda_{\min}/\lambda_{\mathrm{mid}}\)。数值越小，最弱方向相对次弱方向的约束越弱。文中按源码预留的 `0.35` 和 `0.15` 统计低约束帧比例。这两个值在本次回放中作为分析参考线，当前配置中的激光轴向投影保持关闭。
- **单位匹配约束强度** \(\lambda_i/N\)。三个值之和约为 1，用来观察各方向的几何约束分配，减少匹配点数量差异对比较的影响。
- **最弱方向**取最小特征值对应的单位特征向量 \(\mathbf u_{\min}\)。隧道轴向 \(\mathbf a\) 由融合估计的去程 40–75 s 三维位置拟合直线获得。比较 \(\arccos|\mathbf a^\mathsf{T}\mathbf u_{\min}|\) 和轴向单位匹配约束 \(\mathbf a^\mathsf{T}\mathbf H_t\mathbf a/N\)。夹角越小，最弱方向越接近隧道轴。此轴向是估计轨迹的参考方向。
- 分析以首帧激光头时间为 0 s，每行时间对应扫描结束。隧道口取 5–15 s、直线去程取 40–75 s、直线返程取 85–125 s。两组室内使用全段。特征值统计要求至少 20 个有效点面匹配，CSV 和 NPZ 保留诊断程序记录的全部扫描。

## 结果

| 场景 | 帧数 | ρ 中位数［Q1，Q3］ | ρ < 0.35 | ρ ≤ 0.15 | 最弱方向夹角中位数 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 隧道口（融合） | 100 | 0.664［0.643，0.710］ | 0.0% | 0.0% | 84.8° |
| 隧道去程（融合） | 350 | 0.260［0.229，0.297］ | 92.6% | 0.0% | 9.2° |
| 隧道返程（融合） | 399 | 0.638［0.538，0.746］ | 0.5% | 0.0% | 12.9° |
| 室内地面（融合） | 777 | 0.777［0.649，0.872］ | 3.2% | 0.0% | — |
| 室内手持（融合） | 760 | 0.847［0.673，0.917］ | 3.0% | 0.0% | — |
| 隧道去程（纯激光） | 350 | 0.292［0.235，0.375］ | 67.4% | 0.9% | 11.9° |
| 隧道返程（纯激光） | 399 | 0.143［0.088，0.196］ | 89.5% | 55.6% | 8.7° |

隧道去程的融合组有 92.6% 的帧低于 0.35，最弱方向与隧道轴的夹角中位数为 9.2°。相对于隧道口，去程轴向单位匹配约束从 0.243 降到 0.089，下降约 63.4%。两组室内回放低于 0.35 的帧占比均约为 3%，说明低约束在本次实验中主要集中于特定隧道区间。

同一个隧道包的返程中，纯激光组 ρ 中位数为 0.143，有 55.6% 的帧不高于 0.15，最弱方向与隧道轴的夹角中位数为 8.7°。联合组返程的 ρ 中位数为 0.638。两组矩阵均由各自轨迹与局部地图上的激光匹配产生，因此差异反映的是各自匹配状态下的几何约束。雷达速度信息、滤波先验和姿态耦合均未计入这个三维平移矩阵。

输入帧数和有效诊断帧数分别为隧道 1535 / 1531（两组一致）、室内地面 780 / 777、室内手持 763 / 760。全程导出的有效诊断帧为 4599 帧次。


## 图与数据

- 隧道逐帧特征值、最弱比值及弱轴夹角 [PNG](figures/01_tunnel_translation_geometry.png) · [PDF](figures/01_tunnel_translation_geometry.pdf) · [SVG](figures/01_tunnel_translation_geometry.svg)
- 隧道分段与室内场景的比值累积分布 [PNG](figures/02_scene_degeneracy_distribution.png) · [PDF](figures/02_scene_degeneracy_distribution.pdf) · [SVG](figures/02_scene_degeneracy_distribution.svg)
- [分段汇总 CSV](data/summary.csv) · [指标及帧数 JSON](data/metrics.json) · [全量原始诊断及派生数据 NPZ](data/raw_data.npz)
- 逐帧 CSV [隧道融合](data/tunnel_joint_per_frame.csv) · [隧道纯激光](data/tunnel_lidar_per_frame.csv) · [室内地面](data/indoor_ground_per_frame.csv) · [室内手持](data/indoor_air_per_frame.csv)

各 CSV 包含扫描时间、匹配数、对称矩阵上三角六项、位置估计、三个特征值、两个特征值比、最弱特征向量及隧道轴向指标。室内无隧道轴，相关列为 NaN。NPZ 的 `*_probe` 数组对应探针原始输出，列顺序为 `stamp_s,matches,h_xx,h_xy,h_xz,h_yy,h_yz,h_zz,p_x_m,p_y_m,p_z_m`，其余同名数组按 `columns` 索引。

## 复现

在项目根目录使用 ROS Noetic、已编译的 FAST-LIO 和三个本机录包。构建脚本从现有 catkin 编译设置生成独立诊断程序。回放在 1.5 倍速完成，传入其他速率时可用 `metrics.json` 对照已处理扫描数。确认播放结束且输出的时间戳严格递增，矩阵半正定，矩阵迹与有效匹配数相符。

```bash
source devel/setup.bash
out="$PWD/logs/geometric-degeneracy"
bags="$PWD/src/FAST_LIO_GLOBAL/rosbags"
python3 test/integration/mid360_reve/scripts/build_geometry_probe.py --output "$out/probe"

replay_geometry() {
  local run_id="$1" bag_name="$2" radar_frame="$3" radar_enabled="$4"
  ROS_MASTER_URI=http://127.0.0.1:11460 ROS_IP=127.0.0.1 \
    roslaunch -p 11460 test/integration/mid360_reve/replay_geometry.launch \
      probe:="$out/probe/fastlio_geometry_probe" csv:="$out/$run_id.csv" \
      bag_path:="$bags/$bag_name" radar_frame:="$radar_frame" radar_en:="$radar_enabled" rate:=1.5
}
replay_geometry tunnel_joint mid360_reve_tunnel_20261201_213601.bag mmwave_radar true
replay_geometry tunnel_lidar mid360_reve_tunnel_20261201_213601.bag mmwave_radar false
replay_geometry indoor_ground mid360_reve_indoor_20261201_165214.bag mmwave_radar true
replay_geometry indoor_air mid360_reve_25deg_indoor_calib_air_20261130_200534.bag radar_reve true

python3 test/integration/mid360_reve/scripts/analyze_geometry.py \
  --raw-dir "$out" --bag-dir "$bags" \
  --out-dir test/integration/mid360_reve/report/geometry_degeneracy
```
