# racecar —— iCAN 智能驾驶挑战赛 · 无人车工作区

进迭时空 K1（RISC-V64 / Bianbu / ROS 2 Humble）阿克曼小车。本仓包含**车端 Web 控制台**、**赛道地图标注与路线工具**、**传感器/底盘探针**、**比赛方案与学习文档**。

> 一句话边界：`car/` 是车端 `~/racecar/` 的镜像（**顶层扁平**；只有 `term_assets/` 和 `presets/` 两个例外，`deploy.ps1` 会单独建目录）；`pc/` 是电脑上跑的工具；`map_anno/` 是自包含的标注 + 跑车工作区。
>
> **待办清单见 [`TODO.md`](TODO.md)**（P0 车一上电就做 → P1 定位/安全 → P2 预设/Web → P3 巡线标定）。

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
│   ├─ deploy.ps1          一键部署 car/ → 车
│   ├─ local_console.py    本地控制台服务（多车 + 自动发现 + 连接测试）
│   ├─ 启动控制台.cmd      双击启动本地控制台 → 127.0.0.1:8090
│   ├─ racecar_find.py     局域网自动找车
│   ├─ forward_start.ps1 / forward_stop.ps1 / lan_relay.py   8088 端口中继
│   └─ notify_pc.ps1 / patch_go_multi_lap.py
├─ map_anno/     地图标注 + 跑车工具（自包含，命令都在这个目录下敲）
├─ docs/         项目文档 + stm32/（厂商课件的英译）
├─ tools/        一次性维护脚本（库去重 / docx 转文本 / 补墙）
└─ xquant/       YOLO 模型量化（标定集另行传递，不入库）
```

## 五分钟上手

```powershell
git clone <仓库地址> racecar
cd racecar

# 1) 配车端连接（本机私有，不会进仓库）
copy map_anno\car.example.json map_anno\car.json
#    改里面的 plink / pscp 两行，指到你机器上的 PuTTY

# 2) 自检：配置 / plink / 22 端口 / SSH 登录 / 远端目录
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

| 想干什么 | 命令 |
|---|---|
| 车端连接自检 | `python map_anno\car_doctor.py` |
| 本地标注 / 地图管理 | `map_anno\启动标注.cmd` → `127.0.0.1:8099` |
| 本地控制台（多车） | `pc\启动控制台.cmd` → `127.0.0.1:8090` |
| 部署 car/ 到车 | `pc\deploy.ps1 -Go` |
| 局域网找车 | `python pc\racecar_find.py --watch` |
| 8088 控制台端口中继 | `powershell -File pc\forward_start.ps1` |
| 路线体检 | `cd map_anno; python check_route.py test_map_run` |
| 导出航点 CSV | `cd map_anno; python export_csv.py test_map_run` |
| 车上跑一轮全流程 | `cd map_anno; python run_task1.py --all` |
| 急停 | `cd map_anno; python run_task1.py --stop` |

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

- 车端推拉依赖 **PuTTY（plink / pscp）**，目前是 Windows 优先；Linux/macOS 队友可以装 PuTTY，或把 `serve.py` 的调用改成 `ssh`/`scp`。
- `map_anno/serve.py` 只绑 `127.0.0.1`，不对外网开放。
- **本地控制台**（`pc/local_console.py`）直连车端需要新版 `car/racecar_web.py`（CORS + `/api/ping`）；旧版车端仍可直接用浏览器开 `http://<车IP>:8088`，但本地版会提示先部署。
- `map_anno/selftest.mjs` 需要本机 Chrome + Node，仅用于 UI 自测，不影响标注。
