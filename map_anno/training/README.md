# 任务一离线训练

本目录保存 2026 年 10 月 31 日的场地图和两条待测路线。在仓库根目录运行，使用安装了 NumPy、SciPy 的 Python 环境。下列命令只读地图，写本地报告，不连接车辆。

```sh
python3 map_anno/task1_training.py --report /tmp/task1-baseline.json
python3 map_anno/task1_training.py --candidate --report /tmp/task1-candidate.json
python3 map_anno/task1_tracking.py --csv /tmp/task1-tracking.csv
python3 -m unittest discover -s map_anno -p test_task1_training.py
```

## 读报告

- 默认路线用 `knots_txy`。首列是递增样条参数，后两列是地图坐标，单位米。候选路线用 `candidate_offsets_m` 逐项记录节点序号、横坐标增量和纵坐标增量。地图、锥桶、斑马线和停车框保持不变。
- 两条路线的**建模起点不同**。候选起点从 (0.310, 0.976) 调到 (0.435, 1.003)，并调整窄道两侧的进出弯。实际发车须在发车线后。若按现场线位无法摆到该起姿，需要重新生成入段并复测。两条路线长度不能直接用于比较比赛用时。
- `task1_training.py` 校验地图摘要、关卡顺序、车身包络、曲率和加减速。报告里的 `model_motion_s` 仅估算移动耗时，不含等灯、斑马线静止或定位时间。实车黄框、灯架底脚及白条位置必须另测。
- `task1_tracking.py` 调用已有阿克曼仿真。每条路线测 32 组，前视距离 0.60 和 0.75 米，初始横偏 ±2.5 厘米，角偏 ±2°，转向增益 ±5%，指令延迟 0.10 和 0.16 秒。两条路线共用同组噪声种子及原有判定阈值。跟踪仿真连续行驶，不包含中途停车、灯色识别和实车网络时延。车身采样间距和栅格量化会影响最小余量。

2026 年 12 月 18 日复算时，默认路线 12 组通过，20 组未达到中心余量要求。候选路线 32 组通过，最大横向误差 7.5 厘米，最小车身采样余量 8 厘米。该结果用于挑选下一轮实测路线。遥控分段记录、倒车修正和离线通过数均不计作自主完赛。
