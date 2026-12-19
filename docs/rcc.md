# rcc 快捷启动

电脑端使用 Python 3.10+，正式比赛 Web 还需要 NumPy、SciPy。在仓库根目录运行 `python -m rcc install`，或在 Windows 运行 `.\rcc.cmd install`、Linux 运行 `sh rcc.sh install`。命令会在用户的 `~/.local/bin` 放入指向本仓库的启动脚本。若显示 `on_path: false`，把该目录加入用户 PATH。移除用 `rcc uninstall`，移动仓库前先卸载。

启动脚本优先用仓库 `.venv`，否则用 PATH 上的 `python`（Windows）或 `python3`（Linux）。免安装时在根目录执行 `python -m rcc help`。交互终端直接输入 `rcc` 打开菜单。`rcc help web`、`rcc action --help` 等显示各命令的用法。

```powershell
rcc web --open                   # 本机 8098，正式比赛
rcc web console                  # 本机 8090，原控制台
rcc web map                      # 本机 8099，独立标注
rcc web --field "D:\比赛 1\field.yaml" --shift-xy -0.1 0.25 --port 8198 --dry-run
rcc web console -- --cars "D:\比赛 1\cars.json"
```

服务在前台运行，Ctrl+C 结束本次启动的进程。相同端口上已有对应服务时，命令返回 `already_running`，有新地图或透传参数时会提示冲突。`--open` 在服务就绪后打开浏览器。`--` 仅用于向 `web console` 传递 `--ui`、`--favicon`、`--cars`、`--transfer-port`、`--transfer-config`。相对路径以调用目录为准。

## 选车与比赛

默认从本机 `map_anno/car.json` 读取 `host`，使用车端 Web 端口 8088。`car.json` 里的 `port` 用于 SSH。`--car 主机:端口` 可覆盖本次 CLI 的连接目标。浏览器里另选的车辆不会自动同步给命令行。首次使用先用 `rcc status` 核对车辆和版本。

```powershell
rcc doctor
rcc --car 192.168.1.20:8088 status --json
rcc car status
rcc car logs --key car
rcc race --dry-run
rcc race --speed safe
rcc race status
rcc stop
```

`status` 和 `doctor` 检查三个本地默认端口和目标车辆。未连接车辆时仍可运行本地 Web。`race` 使用车端已部署的版本，需事先在 8098 完成规划、仿真和部署。车辆摆回起点，确认场地和独立急停后，在发起准备的原终端输入 `YES`，按回车发车。`--speed fast` 使用冲刺档。未收到发车响应时先检查状态，避免重复发车。软件停车请求无法证明实车停止，失联或车辆仍在移动时用硬件急停。详见[正式比赛操作手册](正式比赛操作手册.md)。

## 参数配置

全局参数可置于命令前后。优先级为命令行、`--config`、`--profile`、默认值。`--json` 以每行一个 JSON 对象输出结果，`--verbose` 将调试信息写到标准错误。`--dry-run` 预览操作，涉及车端状态时仍可能读取车辆信息。

可在仓库根目录创建 `rcc.local.json`（已忽略），例如：

```json
{"car1": {"car": "192.168.1.20:8088", "commands": {"web": {"port": 8198}}},
 "car2": {"car": "192.168.1.21:8088"}}
```

`rcc --profile car1 car status` 将使用第一辆车。`commands.web` 中的端口只对 `web` 生效。同一预设包含多种命令时，按命令名分别填写 `commands`。单次任务选项写在任务文件的 `options` 中，键为去掉 `--` 的长参数名。以下 `site.json` 对应 `rcc web --config site.json --open`：

```json
{"options": {"field": "场地 1/field.yaml", "shift-xy": [-0.12, 0.35], "port": 8198}}
```

配置里只放当前命令接受的选项。命令名与位置参数由终端提供。配置不需要 SSH 密码。

## 编排动作

`rcc action list` 查看可引用的录制，`rcc action preview 名称` 查看单条动作。将以下内容保存为 `demo.json`：

```json
{"version": 1, "name": "完整演示", "steps": [
  {"action": "起步"}, {"wait": 1.5}, {"action": "绕桩", "repeat": 2}
]}
```

运行 `rcc action compose demo.json --out 完整演示.json`。它读取车端已保存的动作，按车端格式生成新文件。省略 `--out` 或指定 `--dry-run` 可直接查看结果。编排只引用已有录制，跳过各段开头的停顿，保留内部停顿，`wait` 仅放在动作之间（单位秒）。单步最多重复 50 次，展开后最多 500 段、总计 120 秒。生成文件不会自动写入车端或执行。

## 增加命令

在 `rcc/commands/` 新增独立 Python 文件，公开 `register(subparsers)`。入口自动发现该目录下非下划线开头的模块。例如 `hello.py`：

```python
def register(subparsers):
    p = subparsers.add_parser('hello', help='打印名称')
    p.add_argument('name')
    p.set_defaults(handler=run)

def run(ctx, args):
    ctx.emit({'name': args.name})
    return 0
```

新命令自行处理 `ctx.dry_run`，操作车辆前检查目标与现场确认要求。`ctx.client` 按需建立车端连接；同一次调用保持相同的驾驶端标识。根目录运行 `python -m unittest discover -s tests -p "test_rcc*.py"` 执行本地测试。
