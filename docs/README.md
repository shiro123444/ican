# docs — 项目文档

## STM32 实验课件

`stm32/` 是厂商 STM32 课件，覆盖本车下位机的关键部分：串口、独立看门狗、舵机、电机（电调）。

- `stm32/zh/` —— **厂商中文原件**，文件名保持原样（`实验三十八 串口通信原理讲解，串口发送数据演示__教案.txt`）。
- `stm32/en/` —— 英文译本，文件名统一成 `expNN-topic-{lesson|lab}.md`，方便检索和对外分享。
- 每课两份：`*-lesson` 是教师教案（教案），`*-lab` 是学生实验文档（实验文档 / 实验原理）。
- **代码、寄存器名、帧格式（`AA … 55`）、校验和、PWM 中值 1500、±500 / ±30 等数值全部原样保留**，只翻散文和注释。
- 原文是从 `.docx` 抽出的纯文本，**图片没有带过来**；需要看图请查厂商资料包里的同名 docx。

| 课次 | 主题 | 中文原件 | 英译（教案 / 实验） |
|---|---|---|---|
| 35 | 开发板简介（PCB / STM32 / 下位机板子） | `zh/实验三十五 开发板简介__教案.txt` / `__实验文档.txt` | — |
| 36 | Keil5 + CubeMX 开发软件安装 | `zh/实验三十六 Keil5+cubemax开发软件安装__教案.txt` / `__实验文档.txt` | — |
| 37 | STM32 工程创建、HAL 库、GPIO、LED 硬件设计 | `zh/实验三十七 …__教案.txt` / `__实验文档.txt` | — |
| 38 | 串口通信原理、串口发送数据 | `zh/实验三十八 …__教案.txt` / `__实验原理.txt` | [lesson](stm32/en/exp38-uart-tx-lesson.md) / [principles](stm32/en/exp38-uart-tx-principles.md) |
| 39 | PWM 原理讲解、呼吸灯演示 | `zh/实验三十九  PWM原理讲解，呼吸灯演示__教案.txt` / `__实验文档.txt` | — |
| 40 | 独立看门狗（IWDG）原理 | `zh/实验四十 …__教案.txt` / `__实验文档.txt` | [lesson](stm32/en/exp40-iwdg-lesson.md) / [lab](stm32/en/exp40-iwdg-lab.md) |
| 41 | 串口接收 ROS 上位机数据 | `zh/实验四十一 …__教案.txt` / `__实验文档.txt` | [lesson](stm32/en/exp41-uart-rx-from-ros-lesson.md) / [lab](stm32/en/exp41-uart-rx-from-ros-lab.md) |
| 42 | 舵机控制 | `zh/实验四十二 …__教案.txt` / `__实验文档.txt` | [lesson](stm32/en/exp42-servo-lesson.md) / [lab](stm32/en/exp42-servo-lab.md) |
| 43 | 电机控制（无刷 + 电调） | `zh/实验四十三 …__教案.txt` / `__实验文档.txt` | [lesson](stm32/en/exp43-motor-lesson.md) / [lab](stm32/en/exp43-motor-lab.md) |
| 44 | 加入看门狗代码 | `zh/实验四十四 …__教案.txt` / `__实验文档.txt` | [lesson](stm32/en/exp44-iwdg-code-lesson.md) / [lab](stm32/en/exp44-iwdg-code-lab.md) |

> 课次编号有两套：目录名用「实验三十八/四十/四十一…」，而实验文档正文的标题是「实验五十八/六十/六十一…」。两者是同一批课件，按目录名的编号索引即可。
> 中文原件已覆盖 `4-运动控制系统课程` 全部 10 课（35~44）；英译只做了 6 课（38、40~44），35~37、39 只有中文原文。

## 与上级协议的关系

`stm32/exp41-*.md` 里的接收代码正是 `上位机-STM32协议对照表.md` 描述的那一帧：

```
AA | ESC_PWM_L | ESC_PWM_H | STEER_L | STEER_H | CHECKSUM | 55
```

`CHECKSUM = (ESC_L + ESC_H + STEER_L + STEER_H) & 0xFF`。对照表里第 4、5 帧样例就是用它验算的。

## 其它文档

| 文档 | 内容 |
|---|---|
| `正式比赛操作手册.md` | 任务一：8098 建图规划、8088 遥控与发车、部署、监控和实车验收 |
| `web控制台使用说明.md` | 车端 Web 控制台（8088）的文件清单、页签、接口、部署；含动作库（故事板/时间轴/检查器）与遥控录制/回放、剔除抖动开关 |
| `上位机-STM32协议对照表.md` | ROS ↔ STM32 串口帧逐字节对照、速度→PWM 映射、踩过的坑 |
| `iCAN挑战赛_任务方案.md` | 规则拆解 + 三任务方案 + 代码级坑清单 |
| `无人车出厂源码学习手册.md` | 厂商源码结构、建图/导航/感知链路 |
| `K1性能调优速查.md` | K1 / MUSE Pi Pro 平台调优 |
| `红绿灯识别调参速查.md` | YOLO 训推、HSV 调参、`/road_perception` 约定 |
| `资料包内容地图.md` | 厂商资料包里有什么、该看哪个 |
| `course/README.md` | 厂商课程文字资料（操作教程、实验一~三十五、课程总纲、`新车必看`逐字稿及操作教程视频 ASR）；目录按原资料包镜像 |
| `操作教程视频-ASR汇总.md` | 对文档缺口视频（充电讲解、系统烧录、部署备份）的 MiMo ASR 转写与步骤汇总 |
| `vendor/muse_teacher_menu_v2_1/` | 企业发的 MUSE 五项菜单 v2.1 校准 demo：电调停止位/舵机直行中值校准、倒车遥控修正、安装与回滚脚本；说明见同目录 `MUSE_五项菜单说明.md` |
| `厂商导航教程-单点导航复现.md` | 出厂 `nav_one + get.py + RViz 点目标` 教程：资料索引、与现状的差异、AMCL 存活门与复现计划 |
| `厂商导航实验-原文摘录.md` | 实验三十一/三十二/二十七 docx 文字摘录 + `新车必看` 导航段逐字稿 |
