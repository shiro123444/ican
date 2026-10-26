# TODO —— 无人车待办

> 最后更新：2026-10-26
> 当前阻塞：**车端离线**（`10.42.0.241` ping/ssh 超时），所有标了「车端」的项都要等能上电。
> 详细背景：
> - 车端配置清单：[`map_anno/当前进度_2026-10-26.md` 第 7 节](map_anno/当前进度_2026-10-26.md)
> - 参数预设设计：[`map_anno/当前进度_2026-10-26.md` 第 8 节](map_anno/当前进度_2026-10-26.md)
> - 跑车流程：[`map_anno/跑车流程.md`](map_anno/跑车流程.md)
>
> 图例：**P0** 不做就跑不了 · **P1** 安全/定位，发目标前必须过 · **P2** 功能完善 · **P3** 技术债/可选

---

## P0 · 车一上电就做

- [ ] **P0-1 确认车端在线并记录现状**
  ```bash
  ping 10.42.0.241
  # 能连上后先只读，不要动车
  ps aux | grep -E "racecar_driver|scan_delay|relay|nav2|amcl" | grep -v grep
  ```
  记录：驱动增益、当前 `nav_ThetaStar.yaml` 的 md5、`/tmp` 下还有哪些文件。

- [ ] **P0-2 把车端真文件拉回仓库（现在只活在车上）**
  目标目录：`map_anno/car_snapshot/2026-10-26/`
  ```
  src/racecar/config/nav_ThetaStar.yaml
  src/racecar/config/tuning.json            （如果没有就说明还没接预设）
  src/racecar/launch/Run_car.launch.py
  src/racecar/launch/Run_nav_amcl_standalone.launch.py
  src/racecar/launch/navigation_launch_nobond.py
  nav.sh
  ```
  目的：这些文件不在仓库里，掉一次线就丢一次；拉回来后后续改动才有 diff 可看。

- [ ] **P0-3 用真文件替换 `car/presets/tuned_nav.yaml` 的底稿**
  当前 `tuned_nav.yaml` 是按 10-24 快照 + 文档修正“重建”的，**不一定等于车上真文件**。
  保留 13 个开关的 tuned 值，其余按车上真文件对齐；改完重跑：
  ```bash
  python map_anno/test_preset_apply.py     # 必须 42 项全过
  ```

- [ ] **P0-4 部署预设与 web 改动**
  ```powershell
  pc\deploy.ps1            # 先看清单
  pc\deploy.ps1 -Go -Check # 真传 + 车上自检
  ```
  判据：`deploy_check.sh` 里「参数预设」段能列出 2 档，`/api/presets` 返回 `available=true`。

- [ ] **P0-5 让驱动增益接 `tuning.json`**
  ```bash
  python3 ~/racecar/preset_apply.py fix-launch
  grep -n "tuning.json\|_steering_scale" src/racecar/launch/Run_car.launch.py
  ```
  判据：`preset_apply.py list` 里 `Run_car.launch.py 读 tuning.json` 不再是 false。

- [ ] **P0-6 把线速度改回 0.60（否则车推不动）**
  两种做法，效果一样：
  - web：设置·状态 → 参数预设 → 选「自定义预设」→ 应用并重启；
  - 或手工改 `nav_ThetaStar.yaml` 的 5 处（见第 7.1 节）。
  判据：
  ```bash
  ros2 param get /controller_server FollowPath.desired_linear_vel   # 0.6
  ros2 param get /velocity_smoother max_velocity                    # [0.6, 0.0, 1.1]
  ```

- [ ] **P0-7 核对上一轮已经改到车上的项**
  ```bash
  grep -n "navigation_steering_scale" src/racecar/launch/Run_car.launch.py   # 280 或 _steering_scale
  grep -n "bond_timeout" src/racecar/launch/navigation_launch_nobond.py      # 两处 0.0
  grep -nE "nobond|waypoint_cycle" src/racecar/launch/Run_nav_amcl_standalone.launch.py
  grep -nE "inflation_radius|use_collision_detection|sigma_hit" src/racecar/config/nav_ThetaStar.yaml
  ```
  期望：增益 280、`bond_timeout 0.0`、指向 nobond、无 `waypoint_cycle`、膨胀 0.35 ×2、碰撞预测 true、`sigma_hit` 只剩 1 行。

---

## P1 · 定位与安全（发导航目标前必须全过）

- [ ] **P1-1 `scan_delay` 降到 0.15**
  `nav.sh` 会从 `tuning.json` 读，两档默认都是 0.15。
  ```bash
  ps aux | grep "[s]can_delay"
  ros2 topic hz /scan_delayed
  ```
  判据：AMCL 30 s 内不刷 `Failed to transform laser scan`；有就退到 **0.25**，不要回到 0.5。

- [ ] **P1-2 AMCL 静止漂移 < 0.05 m / 30 s**
  车不动，看 `/amcl_pose`。
  **不达标就不许发目标**（现状 0.19 m/分钟）。

- [ ] **P1-3 端到端验舵机增益**
  前方留 1.5 m，手放急停：
  ```bash
  timeout 1 ros2 topic pub -r 20 /car_cmd_vel geometry_msgs/msg/Twist \
    "{linear: {x: 0.6}, angular: {z: 0.5}}"
  ```
  判据：IMU `wz` ≈ `+0.5 ± 0.15`；反向 `-0.5` 同理。

- [ ] **P1-4 点一次 1 m 目标**
  看三件事：`/cmd_vel.angular.z` 是不是小量、IMU 是否平滑、有没有 `Failed to make progress`。

- [ ] **P1-5 真正禁用恢复行为（现在还开着）**
  `nav_ThetaStar.yaml` 的 `behavior_plugins` 仍是 `spin / backup / drive_on_heading / wait`，
  默认 BT 会调用它们。二选一：
  - 用出厂自带的 `behavior_trees/navigate_to_pose_no_replanning.xml`（无恢复、无倒车）；
  - 或从 `behavior_plugins` 里拿掉 `spin` / `backup`。
  判据：日志里不再出现 `Running Spin` / `Running BackUp`。

- [ ] **P1-6 确认链路唯一**
  ```bash
  ros2 action info /navigate_to_pose          # Action servers: 1
  ros2 topic info /cmd_vel                    # Subscription count: 1（只有 relay）
  ```
  跑 `go.py` 时不要同时让 `nav.sh` 的 relay 在跑（两个发布者会重复发指令）。

---

## P2 · 参数预设与 Web（代码已完成，等车上验）

- [ ] **P2-1 预设冒烟测试**
  - 列表：2 档，active 为空；
  - `差异`：13 处，和文档 8.2 一致；
  - `应用`：状态变「待重启」；
  - `应用所选并重启`：45 s 后 `ros2 param get` 与档位一致；
  - `新建`（从当前 / 从出厂复制）→ `改名` → `删除`；
  - SSH 手改一行 yaml → UI 显示「已手动改过」；
  - `回滚上次备份`：md5 回到备份。

- [ ] **P2-2 决定是否换用出厂 `navigation_no_smoother.launch.py`**
  它已经带 `bond_timeout: 0.0`，并把 smoother 输出直接 remap 到 `/car_cmd_vel`
  （**不需要 relay**），还省掉 `smoother_server`。
  换的话要重测：`/cmd_vel` 没人订阅、`/car_cmd_vel` 有发布者、45 s 就绪。
  不换就保持现在的 `nobond + relay`。

- [ ] **P2-3 `nav_one.sh` 这条链路仍是坏的/不一致**
  - `Run_car_one.launch.py` 仍用默认增益 1300；
  - Cartographer 发 `/odom_cartographer`，而 `nav_Smac.yaml` 里写的是 `/odom_rf2o`。
  要么修好，要么在 README/流程里明确「不要用 nav_one.sh」。

- [ ] **P2-4 地图与场地再确认**
  地图在起点能对上（`map_localizer score 0.02 / good 0.76`），但车开出去后 AMCL 位姿不可信。
  如果 P1 都过了仍漂：重建成图 → 重标航点 → 重跑 `route_smooth.py` + `test_ackermann.py`。

---

## P3 · 巡线 / `go.py` 重新标定

- [ ] **P3-1 `car_params.json` 按新增益重算**
  驱动从 1300 → 280 后，旧标定全部失效：
  `steer_cmd_max`（0.77 → ≈1.47）、`curvature_per_cmd`、`max_curvature`、`min_radius_m` 都要重算。
  当前工作区那套（`v 0.52` / 前视 `1.0–1.2` / `steer_gain 0.6` / 死区 12°）离线回归 **FAIL（0.99 m 贴墙）**；
  HEAD 那套是 **OK（0.04 m）**。先决定保留哪套，再按实车微调。

- [ ] **P3-2 `go.py` / `waypoint_follower` 速度不能低于 0.60**
  现在默认 `--vmax 0.20 / --vcruise 0.12` 都在死区里，车不会动。
  改完必须重跑 `test_ackermann.py --route smooth` 和 `test_follower.py`。

- [ ] **P3-3 `test_follower.py` 扫参边界 3 组不过**
  只有 `Rmin 0.70 + 前视 0.60` 偏 0.30 m（脚本因此返回 1）。
  决定：是放宽判据、还是把这三组从默认扫参里去掉（避免 CI 永远红）。

- [ ] **P3-4 `get.py` 采点 / `go.py` 全程**
  前置：P1 全过、P3-1/2 完成、`out_test.csv` 与场地一致。

---

## P4 · 技术债 / 可选

- [ ] **P4-1 `README.md` 的 `car/` 边界说明已更新（顶层扁平 + `term_assets/`、`presets/` 两个例外）**
  已完成，保留在此仅作记录；若再加子目录，记得同步 `deploy.ps1`。
- [ ] **P4-2 车端快照目录入库**
  `map_anno/car_snapshot/` 进 git（P0-2 的产物），以后改车前先 diff。
- [ ] **P4-3 推到 `tea`**
  目前 `main` 比 `tea/main` 领先 2；等车端验过 P0/P1 再 push。
- [ ] **P4-4 `scan_delay.py` 去重**
  车上可能同时存在 `~/racecar/scan_delay.py` 和 `src/racecar/scripts/scan_delay.py`。
  `nav.sh` 优先用前者；确认只有一个在跑，避免两个 `/scan_delayed` 发布者。

---

## 已完成（本轮，2026-10-26）

- [x] 转向符号实测：`+ω` = 左转，`steer_sign=+1`
- [x] 舵机真实增益 ≈260 PWM/(rad/s)，驱动改为 280
- [x] 速度死区实测：<0.60 m/s 推不动
- [x] `scan_delay 0.5 s` 的代价写清楚（位姿滞后）
- [x] `sigma_hit` 重复键定位（出厂自带 bug）
- [x] 文档加更正框（`进度交接.md` / `当前进度_2026-10-25.md` / `跑车流程.md`）
- [x] 车端待办清单（第 7 节）
- [x] 参数预设：出厂/自定义多档、改名、快捷切换、回滚、web 接口与 UI
- [x] `preset_apply.py` + 42 项本地回归
- [x] `nav.sh` 自动恢复 fastdds、起 `scan_delay`/`relay`/底盘/nav2
- [x] `fix-launch` 让驱动增益从 `tuning.json` 读取
- [x] 出厂基线表（对照出厂源码）
