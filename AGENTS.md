# MyWorks 项目上下文与协作规范（Codex 自动加载）

## 1. 当前主线任务记忆
本仓库当前正在推进 **Mid-360 激光雷达 + REVE 毫米波雷达联合 IESKF 紧耦合定位（`FAST_LIO_GLOBAL`）**，下一步重点是**接入 EGO-Planner 并实现“长距离精确绝对航点 / 返航精准降落”所需的后端回环与 REP-105 两层坐标系隔离（`map → odom/planning_map → base_link`）**。  
**开始工作前，请先阅读完整交接文档**：`CODEX_HANDOFF.md`（包含已验证通过的联合 IESKF 实测数据、飞行上限 `2.0 m/s` 约束、已排除的踩坑方案、REP-105 后端回环架构与 EGO-Planner 折返防假墙要求）。

## 2. 编译与环境约定
- 仅重编本包且使用 8 核并行：`source /opt/ros/noetic/setup.bash && catkin_make --pkg fast_lio_global -j8`
- 离线回放 `fastlio_mapping_global` 必须加载 `record_alignment.launch` 对应的 7 个核心参数（`feature_extract_enable=false`, `point_filter_num=3`, `max_iteration=3`, `filter_size_surf=0.5`, `filter_size_map=0.5`, `cube_side_length=1000`, `pcd_save/pcd_save_en=false`, `use_sim_time=true`）。

## 3. 上传代码约定
当用户说“上传代码”时，默认执行：检查 `git status` → `git add -A` → 编写简洁清晰的中文 commit message 并 `git commit` → `git push origin main` → 汇报提交哈希与提交说明。

## 4. 学术论文实验绘图规范（中文工科硕士毕业论文风格）
所有实验绘图默认复用 `test/integration/mid360_reve/scripts/thesis_plot_style.py`：
- 默认中文（`--lang zh`），支持 `--lang en`；保留 `FAST-LIO2`、`REVE`、`RMSE`、`ATE`、`RPE`、`NIS` 英文。
- 大陆国标简体宋体（已安装 `~/.local/share/fonts/NotoSerifCJKsc-Regular.otf`，严禁误用 `Noto Serif CJK JP`）+ Times New Roman/`Liberation Serif` + `stix` 数学字体，`axes.unicode_minus = False`。
- 纯白背景、闭合细黑框、朝内刻度、浅灰细虚线网格；原版 FAST-LIO2 `#1B3B6F` 深蓝实线、本文算法 `#D94E28` 橙红虚线、参考/理论 `#1A1A1A` 黑实线；无 `suptitle`，A4 宽 `148 mm`，紧凑 `7.0 pt` 图例。
- 同时导出 Cairo 矢量 PDF + SVG + 600 DPI PNG；保留无损 `raw_data.npz`，严禁平滑或删改原始实验数据。

## 5. 图片输出位置与格式
- 用户要求生成的图片统一保存到项目根目录的 `test/` 下，优先放在对应测试目录的 `figures/` 子目录。
- 每张图片都需提供 SVG。可矢量绘制的图直接导出矢量 SVG。RViz 等栅格渲染图使用嵌入原图的 SVG，并说明其内容为栅格。
