# best.onnx → INT8 量化工程包（xquant）

> 目标：把车端在用的 **fp32** 红绿灯模型（`RedandGreen/best.onnx`，28.5MB）量化成 INT8，
> 在 K1 NPU 上降低延迟/内存占用。
> 原理与判据见 `../K1性能调优速查.md` §4；官方原文见
> `2.进迭时空MUSE Pi PRO相关资料\07_Advanced_development\7.1_Model_Quantization.md`。

---

## ⚠️ 三条硬性前提

1. **量化必须在 x86 电脑上做**，车端（RISC-V）只负责推理。
2. 标定图的预处理参数**必须与车端一致**：`/255`、**RGB**（车端 `detect.py` 是先 letterbox 再 BGR→RGB）。
3. 量化会改变模型精度，**必须 A/B 验证**（本车 `detect.py` 会打印推理耗时，正好用来对比）。

---

## 目录结构

```
xquant/
├── best.onnx                 ← 需要你把车端的模型拷进来（见步骤 1）
├── best_xquant_config.json    ← 量化配置（已写好）
├── prepare_calib.ps1          ← 生成标定集（已跑过，可重跑）
├── data/
│   ├── calib_list.txt         ← 118 行，红绿交错
│   └── Calib/                 ← 118 张标定图（来自训练集）
└── quant_out/                 ← 量化产物会生成在这里
```

---

## 步骤 1：把模型拷进来

从资料里复制（或从车上拉）：

```powershell
# 资料包路径换成你自己机器上的（或先设 $env:RACE_REF）
$ref = $env:RACE_REF   # 例：D:\BaiduNetdiskDownload\进迭时空无人车（2026）学习资料
Copy-Item "$ref\4.出厂源码\程序源码\车端程序\racecar\RedandGreen\best.onnx" .\best.onnx
```

> `data/Calib/`（118 张标定图）**不入库**，用 `prepare_calib.ps1 -Source <训练集路径>` 随时重新生成；`data/calib_list.txt` 保留在仓库里当清单。

核对：文件大小应为 **28,509,863 字节**（fp32）。

## 步骤 2：安装 xquant

```bash
# 在线
pip install xquant --index-url https://git.spacemit.com/api/v4/projects/33/packages/pypi/simple

# 或离线 whl（官方发布）
pip install xquant-1.2.1-py3-none-any.whl

pip show xquant     # 验证
```

## 步骤 3：执行量化

在 **本目录**（xquant 工程根目录）下执行：

```bash
python3 -m xquant --config best_xquant_config.json
```

产出（在 `quant_out/` 里）：

- `best.q.onnx` —— 量化后的模型
- `best.q_report.md` —— 量化报告

> 如果标定图报找不到，按 `prepare_calib.ps1` 末尾提示把 `data/calib_list.txt` 改成绝对路径。

## 步骤 4：看报告

| 指标 | 判据 | 说明 |
|------|------|------|
| **SNR** | 建议 **> 0.1** | 低于 0.1 说明该节点量化误差大 |
| **Cosine** | 建议 **≥ 0.99** | 明显低于 1.0 说明该节点失真 |
| MSE | 越小越好 | 参考 |

按 SNR/Cosine 排序，找出最差的几个节点 —— 它们就是误差来源。

---

## 策略 A / B：要不要"截断"？

这是唯一需要你决策的地方。

### 策略 A（**推荐先试**）：不截断，整图量化

`best_xquant_config.json` 里就是 `"truncate_var_names": []`，**不用改**。

- ✅ 输入输出与 fp32 **完全一致**：仍是 `images` → `output [1,25200,7]`
- ✅ 车端**零改动**：`detect.py --model best.q.onnx` 或节点 `-p model_path:=best.q.onnx` 即可
- ⚠️ 坐标解码（Sigmoid/Mul/Add + 后处理）部分也被量化，可能带来精度损失 → 看报告

### 策略 B（精度优先）：在后处理前截断

官方 7.1 文档给的是 **YOLOv8** 的节点名（`/model.22/Reshape_output_0` …）。
本车是 **YOLOv5**，已实测其对应节点名为：

```json
"truncate_var_names": [
  "/model.24/Reshape_output_0",
  "/model.24/Reshape_1_output_0",
  "/model.24/Reshape_2_output_0"
]
```

> 依据：这三个 Reshape 是 P3/P4/P5 三层**原始卷积头输出**，
> 其后才是 `Transpose → Sigmoid → Mul/Add（anchor+stride 解码）→ Concat_3 → output`。
> 截断在这里就等价于"不量化后处理"。

- ✅ 解码部分保持浮点，精度通常更好
- ❌ **模型输出会变**：不再是 `[1,25200,7]`，而是 3 个原始特征图
  → **`detect.py` 和 `yolo_traffic_light_node.py` 都会失效**
  → 必须自己实现解码 + NMS（改动量大）

**结论**：先用策略 A；只有在报告显示后处理节点误差确实很大、且 A 的车端表现明显下降时，才考虑 B。

---

## 步骤 5：部署回车上并验证

```bash
# 1) 拷到车端（与 fp32 版本并存，方便回滚）
scp quant_out/best.q.onnx bianbu@<车IP>:~/racecar/RedandGreen/

# 2) 用 YOLO 预览脚本对比（脚本会打印 "YOLO: xx.x ms"）
ssh bianbu@<车IP>
cd ~/racecar/RedandGreen
python3 detect.py --model best.onnx     --http   # fp32 基线，记下 ms
python3 detect.py --model best.q.onnx   --http   # INT8，对比 ms 和识别结果

# 3) 或用车端 ROS 节点
python3 ~/racecar/src/racecar/scripts/yolo_traffic_light_node.py --ros-args \
  -p model_path:=$HOME/racecar/RedandGreen/best.q.onnx
ros2 topic echo /road_perception
```

**验收标准（建议）**：

- 在同样的场景下，`best.q.onnx` 与 `best.onnx` 的 `RED/GREEN` 判断**一致率 ≥ 99%**；
- 推理耗时明显下降（`detect.py` 打印的 ms，或节点 debug 日志里的 `yolo=xx.xms`）；
- 若不一致，回滚用 `best.onnx`（**别删 fp32 版本**）。

---

## 常见问题

| 问题 | 处理 |
|------|------|
| 报配置字段名不对 | 官方两篇文档拼写不一致：7.1 写 `input_parametres`（疑似笔误），4.4 写 `input_parameters`。若报错就互换试试 |
| 标定图找不到 | 把 `data/calib_list.txt` 改成绝对路径（见 `prepare_calib.ps1` 末尾提示） |
| 报告里 SNR 普遍偏低 | 标定集太小或分布不一致；本车只有 147 张数据集，建议**实地再采一些**（不同光照/距离）做标定 |
| 量化后红绿颠倒 | 与量化无关，是 `names` 顺序问题 → 见 `../红绿灯识别调参速查.md` §1 |
| 量化后在车端跑不动/更慢 | 确认车端 `python3-spacemit-ort` 已装且 provider 是 `SpaceMITExecutionProvider`；INT8 在 NPU 才有效 |
| 想量化成别的输入尺寸 | `img_size` 改了必须**重新导出 ONNX**（量化不能改输入尺寸） |

---

## 附：本车模型的实测信息（供核对）

| 项目 | 值 |
|------|-----|
| 模型 | YOLOv5s，2 类 |
| 输入 | `images`，`[1, 3, 640, 640]` |
| 输出 | `output`，`[1, 25200, 7]`（7 = 4 框 + 1 obj + 2 类） |
| 类别 | 索引 0 = `green`，索引 1 = `red`（ONNX 元数据 `{0:'green', 1:'red'}`） |
| 训练 | `traffic_light_fp32` 那次，150 epoch，mAP@0.5 = 0.995 |
| 后处理（车端） | letterbox(114) → RGB → /255 → NCHW；obj_conf 与 obj_conf×class_conf 双阈值 → 类别感知 NMS → RED 优先 |
