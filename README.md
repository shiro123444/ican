# racecar —— iCAN 智能驾驶挑战赛 · 无人车工作区

进迭时空 K1（RISC-V64 / Bianbu / ROS 2 Humble）阿克曼小车。本仓包含**车端 Web 控制台**、**赛道地图标注与路线工具**、**传感器/底盘探针**、**比赛方案与学习文档**。

> 一句话边界：`car/` 是车端 `~/racecar/` 的镜像（**顶层扁平**；只有 `term_assets/` 和 `presets/` 两个例外，`deploy.ps1` 会单独建目录）；`pc/` 是电脑上跑的工具；`map_anno/` 是自包含的标注 + 跑车工作区。
>
> **待办清单见 [`TODO.md`](TODO.md)**（P0 车一上电就做 → P1 定位/安全 → P2 预设/Web → P3 巡线标定）。

## 快捷启动

仓库根目录执行 `python -m rcc install`（Linux 可用 `python3`），确认 `~/.local/bin` 在 PATH 后，从任意目录运行 `rcc web --open` 打开本地比赛控制台。直接输入 `rcc` 进入菜单。

```text
rcc doctor                检查环境、默认端口和车辆连接
rcc race --dry-run        核对已部署方案
rcc race --speed safe     准备就绪后现场确认发车
rcc action list           查看车端动作库
rcc stop                  请求紧急停车，务必确认实车已停
rcc shutdown              停车、现场确认后请求车载系统关机
rcc reboot                停车、现场确认后请求车载系统重启
```

详见 [rcc 使用说明](docs/rcc.md) 和 [正式比赛操作手册](docs/正式比赛操作手册.md)。

## 目录

```
racecar/
├─ TODO.md       待办清单（按优先级）
├─ car/          车端镜像 → 部署后 = /home/bianbu/racecar（顶层 60+ 个文件）
│   ├─ racecar_web.py / racecar_ui.html / favicon.ico / web_start.sh / web_stop.sh
│   ├─ replayd.py / blackboxd.py / motion_math.py / replay_*.sh / blackbox_*.sh
│   ├─ deploy_check.sh / verify_*.sh / wrapup.sh / state_check.sh
│   ├─ *_probe.py / scan_*.py / adc_*.py / servo_*.py / *_test.py
│   ├─ presets/    参数预设（出厂 / 自定义多档；deploy.ps1 单独复制）
│   └─ yolo_traffic_light_node.py
├─ pc/           电脑端工具
│   ├─ deploy.py / deploy.sh / deploy.ps1          一键部署 car/ → 车（跨平台 + Windows）
│   ├─ local_console.py / console.sh / 启动控制台.cmd  本地控制台服务 → 127.0.0.1:8090
│   ├─ racecar_find.py                                局域网自动找车
│   ├─ forward.py / forward_*.sh / forward_*.ps1 / lan_relay.py   8088 端口中继
│   ├─ notify.py / notify.sh / notify_pc.ps1          桌面提醒
│   ├─ lichtblick.sh / 打开Lichtblick.cmd             浏览器版 RViz
│   └─ patch_go_multi_lap.py
├─ map_anno/     地图标注 + 跑车工具（含 car_ssh.py 跨平台传输与 start_anno.sh / car_doctor.sh）
├─ docs/         项目文档 + stm32/（厂商课件的英译）
├─ tools/        一次性维护脚本（库去重 / docx 转文本 / 补墙）
└─ xquant/       YOLO 模型量化（标定集另行传递，不入库）
```

## 五分钟上手

### macOS / Linux（使用系统自带 OpenSSH，无需装 PuTTY）

```bash
git clone <仓库地址> racecar
cd racecar

# 1) 配车端连接（本机私有，不会进仓库；默认直接使用系统 ssh/scp，无需改 plink/pscp）
cp map_anno/car.example.json map_anno/car.json
# 编辑 map_anno/car.json，填写车端 host、port 和 password，或用 identity_file 指定 SSH 私钥

# 2) 自检：配置 / OpenSSH / 22 端口 / SSH 登录 / 远端目录
./map_anno/car_doctor.sh             # 或 python3 map_anno/car_doctor.py

# 3) 打开标注工具
./map_anno/start_anno.sh             # → http://127.0.0.1:8099

# 4) 本地控制台（可选：连多台车 / 自动发现）
./pc/console.sh                      # → http://127.0.0.1:8090

# 5) 部署到车（默认只预览，--go 才真传）
./pc/deploy.sh
./pc/deploy.sh --go --check
```

### Windows

```powershell
git clone <仓库地址> racecar
cd racecar

# 1) 配车端连接（本机私有，不会进仓库）
copy map_anno\car.example.json map_anno\car.json
#    在 car.json 中填写车端 host、port 和 password，使用 OpenSSH 密钥时可填写 identity_file
#    如使用 PuTTY，改里面的 plink / pscp 两行（无 PuTTY 也可走 Windows OpenSSH）

# 2) 自检：配置 / SSH / 22 端口 / SSH 登录 / 远端目录
python map_anno\car_doctor.py        # 或双击 map_anno\car_doctor.cmd

# 3) 打开标注工具
map_anno\启动标注.cmd                # → http://127.0.0.1:8099

# 4) 本地控制台（可选：连多台车 / 自动发现）
pc\启动控制台.cmd                    # → http://127.0.0.1:8090
#    车端版直接浏览器打开 http://<车IP>:8088，功能一致

# 5) 部署到车（默认只预览，-Go 才真传）
pc\deploy.ps1
pc\deploy.ps1 -Go -Check
```

连车后的完整跑车步骤见 **`map_anno/跑车流程.md`**；换人接手先看 **`map_anno/进度交接.md`**。

## 常用命令

| 想干什么 | macOS / Linux | Windows |
|---|---|---|
| 车端连接自检 | `./map_anno/car_doctor.sh` | `python map_anno\car_doctor.py` |
| 本地标注 / 地图管理 | `./map_anno/start_anno.sh` → `127.0.0.1:8099` | `map_anno\启动标注.cmd` → `127.0.0.1:8099` |
| 本地控制台（多车） | `./pc/console.sh` → `127.0.0.1:8090` | `pc\启动控制台.cmd` → `127.0.0.1:8090` |
| [局域网传输：共享录制目录、自动拉取、AI 接口](docs/局域网传输.md) | 启动本地控制台后打开 `127.0.0.1:8090/transfer` | 同左 |
| 部署 car/ 到车 | `./pc/deploy.sh --go` | `pc\deploy.ps1 -Go` |
| 局域网找车 | `python3 pc/racecar_find.py --watch` | `python pc\racecar_find.py --watch` |
| 8088 控制台端口中继 | `./pc/forward_start.sh`（停：`./pc/forward_stop.sh`） | `powershell -File pc\forward_start.ps1` |
| 路线体检 | `cd map_anno && python3 check_route.py test_map_run` | `cd map_anno; python check_route.py test_map_run` |
| 导出航点 CSV | `cd map_anno && python3 export_csv.py test_map_run` | `cd map_anno; python export_csv.py test_map_run` |
| 车上跑一轮全流程 | `cd map_anno && python3 run_task1.py --all` | `cd map_anno; python run_task1.py --all` |
| 急停 | `cd map_anno && python3 run_task1.py --stop` | `cd map_anno; python run_task1.py --stop` |

## 文档索引

| 文档 | 内容 |
|---|---|
| `docs/web控制台使用说明.md` | 车端 Web 控制台（新页面结构、本地版、接口、部署与自检） |
| `docs/上位机-STM32协议对照表.md` | ROS ↔ STM32 串口帧、校验、速度映射（逐字节） |
| `docs/iCAN挑战赛_任务方案.md` | 规则拆解 + 三任务方案 + 代码级坑清单 |
| `docs/无人车出厂源码学习手册.md` | 厂商源码结构、建图/导航/感知链路 |
| `docs/K1性能调优速查.md` | 板子层面的 CPU / 内存 / 温度 / 串口调优 |
| `docs/红绿灯识别调参速查.md` | YOLO 训推、HSV 调参、`/road_perception` 约定 |
| `docs/资料包内容地图.md` | 厂商资料包里有什么、该看哪个 |
| `docs/stm32/` | 厂商 STM32 实验课件：`zh/` 中文原件、`en/` 英译（见 `docs/README.md`） |
| `map_anno/使用说明.md` | 标注工具用法、目录、地图清单 |
| `map_anno/跑车流程.md` | 连车后的完整操作步骤与判定标准 |
| `map_anno/进度交接.md` | 当前的定位/循迹方案与踩过的坑 |
| `xquant/README.md` | ONNX → INT8 量化流程 |

## 协作约定

1. **`car/` 顶层必须扁平**：里面所有文件部署后都在 `~/racecar/` 同一层，脚本之间是裸文件名互相调用。
   唯一例外是 `term_assets/`（终端静态资源）和 `presets/`（参数预设），`deploy.ps1` 会单独建目录复制。
   再加子目录必须同时改 `deploy.ps1`，否则上线即崩。
2. **按图分工**：`map_anno/maps/*.anno.json` 是逐行 JSON，两人同标一张图会冲突。改之前先 `git pull`。
3. **日志/截图不入库**：`*.log`、`*.pid`、`_selftest/*.png`、`map_anno/out/` 的预览都已忽略；需要证据就把关键几行贴进 md。
4. **`map_anno/car.json` 不入库**：模板是 `car.example.json`。它是本机私有配置（密码 + 本机 PuTTY 路径）。
5. **不要提交 `xquant/data/Calib/`**：118 张标定图约 6.4MB，用 `prepare_calib.ps1` 重跑生成。

## 已知限制

- 车端推拉支持 **OpenSSH（macOS / Linux / Windows 内置 `ssh`/`scp`）与 PuTTY（Windows `plink`/`pscp`）**，通过 `map_anno/car_ssh.py` 按平台自动选择。
- `map_anno/serve.py` 只绑 `127.0.0.1`，不对外网开放。
- **本地控制台**（`pc/local_console.py`）直连车端需要新版 `car/racecar_web.py`（CORS + `/api/ping`）；旧版车端仍可直接用浏览器开 `http://<车IP>:8088`，但本地版会提示先部署。
- `map_anno/selftest.mjs` 需要本机 Chrome + Node，已支持自动查找 macOS / Linux / Windows 的 Chrome，仅用于 UI 自测。
