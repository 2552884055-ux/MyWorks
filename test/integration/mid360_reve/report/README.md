# Mid-360 + REVE 离线测试报告索引

每次采集的新数据包按 `<YYYYMMDD_HHMMSS>_<场景>` 单独存放于子目录，互不覆盖。

| 目录 | 采集方式与场景 | 有效帧数 / 路程 | REVE 3D 速度 RMSE | 卡方通过率 | 3D 位置差 RMSE | 报告链接 |
| --- | --- | --- | ---: | ---: | ---: | --- |
| `20261130_174302_indoor_calib_ground` | 室内正常环境，平放地面初始化后拎起往返 | `679` 帧 / `25.7 m` | `54.3 mm/s` | `98.38%` (`424/431`) | `11.28 mm` | [TEST_REPORT.md](20261130_174302_indoor_calib_ground/TEST_REPORT.md) |
| `20261130_200534_indoor_calib_air` | 室内正常环境，空中手持初始化往返 | `760` 帧 / `24.8 m` | `53.4 mm/s` | `98.84%` (`511/517`) | `8.33 mm` | [TEST_REPORT.md](20261130_200534_indoor_calib_air/TEST_REPORT.md) |
