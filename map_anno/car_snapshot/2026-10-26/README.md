# 车端快照 2026-10-26

改动车前从实车 `~/racecar` **原样拉下来的参考副本**，不是部署源。

- 实车入口：`10.126.126.4`（HTTP `8088`，SSH `2224`）；板上 `hostname -I` 显示 `10.42.0.241`，那个地址从 PC 不通。
- 部署仍走 `pc/deploy.ps1`（`car/` → `~/racecar`）；`src/racecar/{config,launch}` 只在车上维护，所以这份快照是它们唯一的版本记录。

## 文件

| 文件 | 说明 |
| --- | --- |
| `config/nav_ThetaStar.yaml` | 当天改动前的 Nav2 / AMCL 参数（含出厂自带的重复 `sigma_hit`，后来在车上删掉） |
| `launch/Run_car.launch.py` | 接 `tuning.json` 之前：驱动增益硬编码 1300 |
| `launch/Run_nav_amcl_standalone.launch.py` | AMCL + nobond 导航启动入口 |
| `launch/navigation_launch_nobond.py` | 两处 `bond_timeout: 0.0` |
| `nav.sh` | 车端导航总入口（`scan_delay` / `relay` / `Run_car` / nav2） |
| `nav_one.sh` | **不要用**：增益 1300 + Cartographer/`odom_rf2o` 对不上（见 TODO P2-3） |
| `predeploy/` | 部署前的车端 `racecar_web.py` / `racecar_ui.html` / `nav.sh` / `deploy_check.sh` 备份，仅用于 diff |

## 用法

改车前先把车上的现文件拉下来（`pscp`）再和这里 `diff`；或者直接看 `pc\deploy.ps1` 的预览清单
（只列本地要传什么，不读车上文件）。

快照不含凭据；`map_anno/car.json`、`pc/cars.json` 仍是 gitignore。
