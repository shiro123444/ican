# docs — 项目文档

## STM32 实验课件（英译）

`stm32/` 是厂商 STM32 课件的英译版，覆盖本车下位机的关键部分：串口、独立看门狗、舵机、电机（电调）。

- 每课两份：`*-lesson.md` 是教师教案（教案），`*-lab.md` 是学生实验文档（实验文档/实验原理）。
- **代码、寄存器名、帧格式（`AA … 55`）、校验和、PWM 中值 1500、±500 / ±30 等数值全部原样保留**，只翻散文和注释。
- 原文是从 `.docx` 抽出的纯文本，**图片没有带过来**；需要看图请查厂商资料包里的同名 docx。
- 原中文文本保留在 `stm32/_zh/`，只在本机，不入库。

| 课次 | 主题 | 教案 | 实验文档 |
|---|---|---|---|
| 38 | 串口通信原理、串口发送数据 | [exp38-uart-tx-lesson.md](stm32/exp38-uart-tx-lesson.md) | [exp38-uart-tx-principles.md](stm32/exp38-uart-tx-principles.md) |
| 40 | 独立看门狗（IWDG）原理 | [exp40-iwdg-lesson.md](stm32/exp40-iwdg-lesson.md) | [exp40-iwdg-lab.md](stm32/exp40-iwdg-lab.md) |
| 41 | 串口接收 ROS 上位机数据 | [exp41-uart-rx-from-ros-lesson.md](stm32/exp41-uart-rx-from-ros-lesson.md) | [exp41-uart-rx-from-ros-lab.md](stm32/exp41-uart-rx-from-ros-lab.md) |
| 42 | 舵机控制 | [exp42-servo-lesson.md](stm32/exp42-servo-lesson.md) | [exp42-servo-lab.md](stm32/exp42-servo-lab.md) |
| 43 | 电机控制（无刷 + 电调） | [exp43-motor-lesson.md](stm32/exp43-motor-lesson.md) | [exp43-motor-lab.md](stm32/exp43-motor-lab.md) |
| 44 | 加入看门狗代码 | [exp44-iwdg-code-lesson.md](stm32/exp44-iwdg-code-lesson.md) | [exp44-iwdg-code-lab.md](stm32/exp44-iwdg-code-lab.md) |

> 课次编号有两套：目录名用「实验三十八/四十/四十一…」，而实验文档正文的标题是「实验五十八/六十/六十一…」。两者是同一批课件，按目录名的编号索引即可。
> 实验 39（看门狗之前的定时器/中断课）不在本次抽取的 6 课里。

## 与上级协议的关系

`stm32/exp41-*.md` 里的接收代码正是 `上位机-STM32协议对照表.md` 描述的那一帧：

```
AA | ESC_PWM_L | ESC_PWM_H | STEER_L | STEER_H | CHECKSUM | 55
```

`CHECKSUM = (ESC_L + ESC_H + STEER_L + STEER_H) & 0xFF`。对照表里第 4、5 帧样例就是用它验算的。

## 其它文档

| 文档 | 内容 |
|---|---|
| `web控制台使用说明.md` | 车端 Web 控制台（8088）的文件清单、7 个页签、接口、部署 |
| `上位机-STM32协议对照表.md` | ROS ↔ STM32 串口帧逐字节对照、速度→PWM 映射、踩过的坑 |
| `iCAN挑战赛_任务方案.md` | 规则拆解 + 三任务方案 + 代码级坑清单 |
| `无人车出厂源码学习手册.md` | 厂商源码结构、建图/导航/感知链路 |
| `K1性能调优速查.md` | K1 / MUSE Pi Pro 平台调优 |
| `红绿灯识别调参速查.md` | YOLO 训推、HSV 调参、`/road_perception` 约定 |
| `资料包内容地图.md` | 厂商资料包里有什么、该看哪个 |
