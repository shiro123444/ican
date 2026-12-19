# RCC 动作库命令

`rcc action` 对应车端 `racecar_web.py` 的录制/动作库接口（文件位于车端
`recordings/*.json`）。所有命令通过 `rcc --car HOST[:PORT]` 指定车端；
`--dry-run`、`--json`、`--verbose` 是全局参数，不在这里重复注册。

```text
rcc action list
rcc action show NAME [--raw]
rcc action record [NAME] [--stop] [--wait] [--poll-interval SEC] [--timeout SEC]
rcc action save NAME --file FILE.json [--notes TEXT]
rcc action preview NAME [区间/倍率/抖动参数]
rcc action check NAME [区间/倍率/抖动参数]
rcc action run NAME [区间/倍率/抖动参数] [--on-block pause|abort|auto] [--beat SEC]
rcc action status [--record]
rcc action pause | resume | stop
rcc action import FILE.json [--name NAME] [--notes TEXT] [--out FILE]
rcc action export NAME [--out FILE|-] [--no-raw]
rcc action compose PLAN.json [--out FILE]     # 由 rcc/compose.py 注册
```

## 区间、倍率与抖动参数

`preview` / `check` / `run` 共用：

| 参数 | 含义 |
|---|---|
| `--from N` / `--to N` | 1 起段号，含首尾；局部运行默认跳过第一段前停顿 |
| `--scale X` | 时间倍率 0.25–2.0，只缩放动作时长和停顿，不改 PWM |
| `--drop-jitter` | 回放时跳过短动作（<0.12s）和短停顿（<0.20s），默认开 |
| `--keep-jitter` / `--no-drop-jitter` | 同一份动作表保留全部抖动执行 |
| `--jitter on|off` | 等价写法 |
| `--include-gap` | 局部运行时也执行第一段前的停顿 |

例如：

```bash
rcc action check demo --from 2 --to 5 --scale 0.5 --keep-jitter
rcc action preview demo --from 2 --to 5 --scale 0.5
rcc --dry-run action run demo --from 1 --to 3 --scale 0.8 --drop-jitter
```

## 各命令行为

- **list**：`GET /api/recordings`，输出数量与列表。
- **show**：`GET /api/recording?name=`，本地校验/规范化动作表并给出摘要；
  默认隐藏可能很大的 `raw`，需要时加 `--raw`。旧格式只有 `raw` 时会重建动作表。
- **record**：默认 `POST /api/record/start` 后立即返回（之后可用
  `record --stop` 停止并保存）；`--wait` 会轮询 `/api/record/status`，结束后
  `POST /api/record/stop` 落盘，Ctrl+C 也只会尝试停止一次并返回 130。
- **save**：读取本地 JSON（录制文档、动作数组或旧格式），校验/规范化后调用
  `POST /api/recording/save?name=` 覆盖**车端已存在**的录制；未给 `--notes`
  时尽量沿用原录制/文件备注。车端没有“新建录制” HTTP 接口，新建需先录制。
- **preview**：读取录制后调用 `POST /api/replay/plan`（body 为动作表），
  只计算时间线、时长和警告，不发车、不改文件。
- **check**：`GET /api/replay/preflight`，含动作表、时长上限、硬件、激光、
  障碍、冲突进程等检查；不通过时仍输出报告并返回 1。
- **status**：`GET /api/replay/status`；`--record` 附带 `/api/record/status`。
- **pause / resume / stop**：分别 `POST /api/replay/{pause,resume,stop}`。
  `resume` 会让车重新运动，真实执行前必须交互确认；`--dry-run` 只打印计划。
- **import**：读取本地 JSON 并规范化为现代 v1 文档；`--out` 写出转换结果；
  同时给 `--name` 时按 `save` 写入车端已有录制；否则只输出摘要（都不给时
  附带完整规范化文档）。
- **export**：`GET /api/recording?name=` 后写出缩进 JSON（默认 `<name>.json`，
  保留 `raw`；`--no-raw` 可省略；`--out -` 通过 emit 输出文档）。
  `--dry-run` 只报告目标路径不写文件。

## 真实回放的固定安全流程（`run`）

1. 先调 `GET /api/replay/preflight`，**失败立即拒绝**；不提供跳过预检的参数。
2. 展示段号、预计时长、倍率、抖动、遇障策略与警告，调用 `ctx.confirm()`
   强制在交互终端确认（取消则不会启动）。
3. **只发送一次** `POST /api/replay/start`；网络错误或失败绝不自动重发。
4. 运行期间轮询 `/api/replay/status` 并按约 1s 间隔 `POST /api/replay/beat`
   维持心跳；停止时输出最终状态，完成返回 0，异常中止返回 1。
5. 监控期间 Ctrl+C：只尝试一次 `POST /api/replay/stop`，输出停止结果并返回 130；
   监控出错时也会尝试一次停止，然后抛出错误。
6. `--dry-run` 只执行预检并报告将要启动的参数，不确认、不启动。

## 旧格式与导入导出

`rcc/actions.py` 本地实现与 `car/teleop_record.py` 一致的分段/校验/时间线算法，
支持以下输入：

- 现代录制文档：`{"version":1,"blocks":[...],"raw":[...]}`（`show/save/import/export`）；
- 纯动作数组 `[{speed, steer, dur, gap}, ...]` 或 `{"blocks":[...]}`；
- 旧字段别名：动作段里的 `lin/ang`（原始 PWM/舵角）、`duration/t`、`pause`；
- 仅有 `raw` 的旧录制：RLE `[[dt, speed, steer], ...]`，自动按 0 阈值重建动作表；
- 仅有 `samples` 的旧采样：`[[t, speed, steer], ...]`，以及 `lin/ang` 原始
  PWM/舵角格式；会转换成时长并重建动作表，并标记 `legacy_converted`。

## 测试

`tests/test_rcc_action.py` 全部使用 FakeClient/FakeCtx 模拟车端，不访问网络、
不连接实车：

```bash
python -m unittest tests.test_rcc_action -v
```
