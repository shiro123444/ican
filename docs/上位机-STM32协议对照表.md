# 上位机 ↔ STM32 串口协议对照表

> 目的：把「ROS 侧发的速度」和「STM32 侧驱动的 PWM」逐字节对齐，两端代码放在一起对照。
> 上位机源码：`4.出厂源码\程序源码\车端程序\racecar\src\racecar_driver\`
> 下位机资料：`3.实验案例\4-运动控制系统课程\`（实验三十八 / 四十 / 四十一 / 四十二 / 四十三 / 四十四）
> 关联：《无人车出厂源码学习手册》§2.4–2.8、附录 D

---

## 1. 链路全景

```
┌──────────────────────── 上位机：RISC-V / ROS 2 ────────────────────────┐
│                                                                       │
│  Nav2 controller_server ──► /cmd_vel ──► go.py（红绿灯阀门）           │
│                                              │                        │
│                                              ▼                        │
│                                       /car_cmd_vel  ┐                 │
│                                       /teleop_cmd_vel ┤               │
│                                                       ▼               │
│                              racecar_driver_node（换算 + 起步补偿）     │
│                                                       │               │
│                        send_cmd(motor_pwm, servo_pwm) │ 7 字节 @50Hz   │
└───────────────────────────────────────────────────────┼───────────────┘
                                                        ▼
                                    /dev/car  (38400 8N1)
                                                        │
┌───────────────────────────────────────────────────────┼───────────────┐
│                           下位机：STM32（USART1 中断） │               │
│   HAL_UART_RxCpltCallback 状态机解析 ──► EXC_PWM / Steer_PWM           │
│                        │                      │                       │
│                        ▼                      ▼                       │
│           TIM2_CH1（电机/电调）      TIM2_CH2（舵机/转向）             │
│                        │                      │                       │
│                  电调 ─► 无刷电机        舵机 ─► 前轮转向             │
│                                                                       │
│   PC13：每收到一帧有效数据翻转一次（指示灯）                            │
│   IWDG：~0.82s 内未喂狗则复位                                          │
└───────────────────────────────────────────────────────────────────────┘
```

方向说明：

- **上位机 → 下位机**：7 字节定长帧，50Hz 持续下发（这是控制通路）。
- **下位机 → 上位机**：同一帧原样回传 7 字节（`HAL_UART_Transmit_IT`）。**上位机驱动只写不读**，回传仅用于调试/环回验证。

---

## 2. 串口参数

| 项目 | 值 | 来源 |
|------|-----|------|
| 设备 | `/dev/car` | udev 规则（`99-racecar.rules`，USB 口 `2-1.3:1.0`） |
| 波特率 | `38400` | `art_racecar_init(speed, dev)`，参数 `baud_rate=38400` |
| 数据格式 | **8N1**（8 位数据、无校验、1 停止位） | `art_racecar_driver.cpp`：`~PARENB`、`~CSTOPB`、`CS8` |
| 流控 | 无（`~CRTSCTS`） | 同上 |
| 工作模式 | raw（`~(ICANON\|ECHO\|ECHOE\|ISIG)`、`~OPOST`） | 同上 |
| 发送周期 | 50 Hz（`output_rate=50.0`） | `racecar_driver_node.cpp` |

> ⚠️ STM32 侧的 CubeMX 教案里没写明波特率，**必须与上位机一致设为 38400**，否则全是乱码。

---

## 3. 帧格式（7 字节，固定长度）

```
字节:   [0]    [1]      [2]       [3]       [4]       [5]      [6]
名称:  帧头  电机低    电机高     舵机低    舵机高    校验和    帧尾
值:    0xAA  M&0xFF  (M>>8)&0xFF S&0xFF  (S>>8)&0xFF  CHK      0x55
              └──── 小端 uint16 ────┘ └──── 小端 uint16 ────┘
```

| 字节 | 含义 | 公式（上位机） | 解析（下位机） |
|------|------|----------------|----------------|
| [0] | 帧头 | 固定 `0xAA` | 状态机起点：`if (ReBuff[0] == 0xAA)` |
| [1] | 电机 PWM 低字节 | `motor_pwm & 0xFF` | `ESC_PWM = ReBuff[1] + ReBuff[2]*256` |
| [2] | 电机 PWM 高字节 | `(motor_pwm >> 8) & 0xFF` | 同上 |
| [3] | 舵机 PWM 低字节 | `servo_pwm & 0xFF` | `Steer_PWM = ReBuff[3] + ReBuff[4]*256` |
| [4] | 舵机 PWM 高字节 | `(servo_pwm >> 8) & 0xFF` | 同上 |
| [5] | 校验和 | `(b[1]+b[2]+b[3]+b[4]) & 0xFF` | `check == ReBuff[5]` |
| [6] | 帧尾 | 固定 `0x55` | `if (ReBuff[6] == 0x55)` |

### 3.1 校验和

两端一致：**第 1~4 字节求和，取低 8 位（自然按 256 取模）**。

```cpp
// 上位机 art_racecar_driver.cpp
unsigned int sum = 0;
for (int i = 1; i <= 4; ++i) sum += cmd[i];
cmd[5] = sum & 0xFF;
``````c
// 下位机（uint8_t 溢出天然等价于 mod 256）
uint8_t check = 0;
check = ReBuff[1] + ReBuff[2] + ReBuff[3] + ReBuff[4];
if (check == ReBuff[5]) { ... }
```

> 注意：不要用带进位的方式实现，两端的 `& 0xFF` / `uint8_t` 才是同一个语义。

---

## 4. 数值语义（最容易搞混的地方）

### 4.1 两个 PWM 的物理含义

| 通道 | 器件 | 脉宽范围 | 中值 | 语义 |
|------|------|----------|------|------|
| 电机 PWM | 电调（ESC）+ 无刷电机 | `1000 ~ 2000` µs | `1500` | `1500` 停；**> 1500 前进，< 1500 倒车** |
| 舵机 PWM | 转向舵机（180°） | `500 ~ 2500` µs | `1500` | 0.5ms~2.5ms ↔ 0°~180°，周期 20ms |

- 电机是**脉宽 µs**，不是占空比百分比。
- 舵机 `0.5ms~2.5ms` 对应 `500~2500`。

### 4.2 三层「语义域」不要混淆

同一个话题类型 `geometry_msgs/Twist`，在不同层含义完全不同：

| 层 | `linear.x` 含义 | `angular.z` 含义 |
|----|-----------------|------------------|
| Nav2 / `cmd_vel` | 线速度 m/s（约 ±0.5） | 角速度 rad/s |
| `go.py` 转发 → `/car_cmd_vel` | 同上（原样转发） | 同上 |
| **`racecar_driver` 导航回调** | → 电机 PWM：`1500 + x*100` | → 舵机 PWM：`1500 + z*1300` |
| **`racecar_driver` 遥控回调** | → 电机 PWM：**直接等于 x** | → 舵机 PWM：`2500 - z*2000/180`（z 为 0~180 度） |
| `/teleop_cmd_vel`（遥控语义） | 直接是 PWM（如 1541） | 直接是舵机角度（如 90） |

换算源码：

```cpp
// 导航回调（订阅 /car_cmd_vel）
motor_pwm = neutral_motor_pwm  + twist->linear.x  * navigation_speed_scale;   // 1500 + x*100
servo_pwm = neutral_servo_pwm  + twist->angular.z * navigation_steering_scale;// 1500 + z*1300

// 遥控回调（订阅 /teleop_cmd_vel）
motor_pwm = twist->linear.x;                                   // 直接是 PWM
servo_pwm = 2500.0 - twist->angular.z * 2000.0 / 180.0;        // 角度 → PWM
```

关键换算点：

| 输入 | 输出 |
|------|------|
| 遥控 `angular.z = 90`（度） | `servo_pwm = 1500`（回正）✅ |
| 遥控 `angular.z = 0` | `servo_pwm = 2500` |
| 遥控 `angular.z = 180` | `servo_pwm = 500` |
| 导航 `linear.x = 0.4` | `motor_pwm = 1540` |
| 导航 `angular.z = 0.1` | `servo_pwm = 1630` |

> ⚠️ **舵机换算是反向的**（角度越大 PWM 越小），说明舵机安装方向/角度定义与「PWM 越大越右」相反。
> 改前轮方向、换舵机、调中值时，必须同时考虑这一点。

---

## 5. 逐帧实例（可直接拿去串口调试）

| # | 场景 | 电机 PWM | 舵机 PWM | 帧（十六进制） |
|---|------|----------|----------|----------------|
| 1 | 遥控：直行中速 | 1541 | 1500 | `AA 05 06 DC 05 EC 55` |
| 2 | 导航：0.4 m/s 直行 | 1540 | 1500 | `AA 04 06 DC 05 EB 55` |
| 3 | 停车（中值） | 1500 | 1500 | `AA DC 05 DC 05 C2 55` |
| 4 | 教案示例（仅演示协议） | 257 | 257 | `AA 01 01 01 01 04 55` |
| 5 | 教案示例（仅演示协议） | 2049 | 514 | `AA 01 08 02 02 0D 55` |

验算第 1 帧：

```
电机 1541 = 0x0605 → 低 0x05，高 0x06
舵机 1500 = 0x05DC → 低 0xDC，高 0x05
校验 = 0x05 + 0x06 + 0xDC + 0x05 = 236 = 0xEC
帧   = AA 05 06 DC 05 EC 55
```

验算停车帧（第 3 行）：

```
1500 = 0x05DC → 低 0xDC，高 0x05
校验 = 0xDC + 0x05 + 0xDC + 0x05 = 450 → 450 & 0xFF = 194 = 0xC2
帧   = AA DC 05 DC 05 C2 55
```

> 注意第 3 行校验和（两个 0xDC 相加）会超过 255，**必须按低 8 位取模**，这是最容易算错的一帧。

以上 5 帧均已用脚本按公式逐字节验算；第 4、5 帧与教案给出的样例完全一致（说明算法理解正确）。

> 第 5 帧验算：`0x01+0x08+0x02+0x02 = 0x0D` ✅（与教案一致）。
> 第 4 帧验算：`0x01+0x01+0x01+0x01 = 0x04` ✅（与教案一致）。

---

## 6. 上位机侧代码结构

| 文件 | 职责 |
|------|------|
| `racecar_driver/include/racecar_driver.h` | 对外接口：`art_racecar_init()`、`send_cmd()` |
| `racecar_driver/src/art_racecar_driver.cpp` | **串口层**：打开/配置 `/dev/car`、组包、`write()` 7 字节 |
| `racecar_driver/src/racecar_driver_node.cpp` | **业务层**：订阅两个 Twist、换算 PWM、限幅、起步补偿、超时停车、50Hz 下发 |
| `racecar_driver/src/racecar_driver_node_one.cpp` | 单点导航变体（仅起步补偿默认值不同） |

### 6.1 组包函数

```cpp
unsigned char send_cmd(uint16_t motor_pwm, uint16_t servo_pwm) {
  unsigned char cmd[7] = {0};
  cmd[0] = 0xAA;
  cmd[1] = motor_pwm & 0xFF;         // 电机低
  cmd[2] = (motor_pwm >> 8) & 0xFF;  // 电机高
  cmd[3] = servo_pwm & 0xFF;         // 舵机低
  cmd[4] = (servo_pwm >> 8) & 0xFF;  // 舵机高
  unsigned int sum = 0;
  for (int i = 1; i <= 4; ++i) sum += cmd[i];
  cmd[5] = sum & 0xFF;
  cmd[6] = 0x55;
  return write(serial_fd, cmd, 7) == 7 ? 0 : 1;
}
```

### 6.2 两个驱动变体的差异

| 参数 | `racecar_driver_node` | `racecar_driver_node_one` |
|------|----------------------|---------------------------|
| `neutral_motor_pwm` | 1500 | 1500 |
| `startup_boost_pwm` | **1555** | **1565** |
| `startup_trigger_max_pwm` | **1546** | **1556** |
| `startup_boost_duration` | 0.25 s | 0.25 s |
| `startup_rearm_duration` | 0.30 s | 0.30 s |
| `command_timeout` | 0.50 s | 0.50 s |
| `output_rate` | 50 Hz | 50 Hz |

### 6.3 起步补偿 / 超时保护（**上位机侧**的行为，下位机不参与）

| 机制 | 条件 | 行为 |
|------|------|------|
| 起步补偿 | 前进方向 + 已武装（停车 ≥ 0.30s）+ 目标 PWM ≤ 1546 | 先输出 `max(目标, 1555)` 持续 0.25s，再回落到目标值 |
| 倒车 | 任意 | **不做**补偿 |
| 停车优先 | 目标在中值 ±1 内 | 立即取消补偿脉冲，直接发中值 |
| 超时停车 | > 0.50s 未收到新指令 | 电机/舵机回中值，打印「速度指令超时，底盘自动停车」 |
| 退出 | 节点析构 | 补发一次中值停车 + 舵机回中 |
| 限幅 | — | 电机 `[1000,2000]`，舵机 `[500,2500]` |

---

## 7. 下位机侧代码结构

来源：实验四十一《串口接收 ROS 上位机数据代码讲解》实验文档。

### 7.1 全局变量

```c
uint8_t  ReBuff[10];      // 接收缓冲区
uint16_t ESC_PWM   = 1500; // 电机（电调）PWM
uint16_t Steer_PWM = 1500; // 舵机 PWM
uint8_t  receiving = 0;    // 0=等帧头，1=收数据
```

### 7.2 接收状态机（USART1 中断回调，逐字节）

```c
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    if (receiving)
    {
      uint8_t check = 0;
      check = ReBuff[1] + ReBuff[2] + ReBuff[3] + ReBuff[4];   // 校验和
      if (check == ReBuff[5])
      {
        ESC_PWM   = ReBuff[1] + ReBuff[2] * 256;               // 电机（小端）
        Steer_PWM = ReBuff[3] + ReBuff[4] * 256;               // 舵机（小端）

        if (ReBuff[6] == 0x55)                                 // 帧尾
        {
          if (operationMode == 0)                              // 模式闸门
          {
            __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, ESC_PWM);    // 电机
            __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, Steer_PWM);  // 舵机
          }
          HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);               // 指示灯翻转
          HAL_UART_Transmit_IT(&huart1, (uint8_t *)&ReBuff, 7); // 原样回传
          receiving = 0;
          HAL_UART_Receive_IT(&huart1, (uint8_t *)&ReBuff, 1);  // 重新等帧头
        }
        else { receiving = 0; HAL_UART_Receive_IT(&huart1, (uint8_t *)&ReBuff, 1); }
      }
      else   { receiving = 0; HAL_UART_Receive_IT(&huart1, (uint8_t *)&ReBuff, 1); }
    }
    else
    {
      if (ReBuff[0] == 0xAA)   // 收到帧头才开始收
      {
        receiving = 1;
        HAL_UART_Receive_IT(&huart1, (uint8_t *)&ReBuff + 1, 6);   // 一次收 6 字节
      }
      else
      {
        HAL_UART_Receive_IT(&huart1, (uint8_t *)&ReBuff, 1);       // 继续找帧头
      }
    }
  }
}
```

初始化（`main` 里）：

```c
HAL_UART_Receive_IT(&huart1, (uint8_t *)&ReBuff, 1);
```

状态机流程：

```
等帧头 ──收到 0xAA──► 收 6 字节 ──► 校验和? ──否──► 复位，重新等帧头
                                      │是
                                      ▼
                                   帧尾 0x55? ──否──► 复位，重新等帧头
                                      │是
                                      ▼
                              operationMode==0 ? ──是──► 更新 TIM2_CH1/CH2
                                      │
                                      ▼
                              翻转 PC13 + 回传 7 字节 + 复位状态机
```

### 7.3 外设与工程名（CubeMX）

| 外设 | 用途 | 出现于 |
|------|------|--------|
| `USART1` | 与上位机通信（接收中断） | 实验三十八 / 四十一 |
| `TIM2_CH1` | 电机 PWM（电调） | 实验四十一 / 四十三（工程 `PWM_ESC`） |
| `TIM2_CH2` | 舵机 PWM（转向） | 实验四十一 / 四十二（工程 `PWM_SERVO`） |
| `TIM3` | 定时喂狗（配合 IWDG） | 实验四十四（工程 `END`） |
| `PC13` | 指示灯，有效帧翻转 | 全部 |
| `IWDG` | 独立看门狗 | 实验四十 / 四十四（工程 `IWDG_LED`） |
| `USART_car` | 实验四十一 的工程名 | — |

### 7.4 独立看门狗（IWDG）

| 项目 | 值 |
|------|-----|
| 时钟源 | 内部 LSI，约 40 kHz（实际 30~60 kHz，估算用 40 kHz） |
| 预分频 | 4 |
| 重装载值 | 4095 |
| 复位时间 | ≈ **0.82 s** |
| 喂狗 | `HAL_IWDG_Refresh(&hiwdg);` |
| 教案验证方式 | 100ms 延时 → 灯常亮（正常）；1000ms 延时 → 灯因复位闪烁 |

```c
HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
HAL_Delay(1000);
HAL_IWDG_Refresh(&hiwdg);      // 必须 < 0.82s 喂一次
```

> 这是「上位机 `command_timeout=0.5s` 自动停车」在**硬件层**的对应保护：
> 上位机负责「多久没指令就停车」，下位机负责「自己跑飞了就复位」。

---

## 8. 两端逐项对照

| 环节 | 上位机（ROS 2 / RISC-V） | 下位机（STM32） |
|------|--------------------------|-----------------|
| 串口 | `/dev/car`，38400 8N1 raw | `USART1` 中断，逐字节 |
| 帧头 | 组包写 `0xAA` | 校验 `ReBuff[0] == 0xAA` |
| 帧尾 | 组包写 `0x55` | 校验 `ReBuff[6] == 0x55` |
| 校验 | `(b1+b2+b3+b4)&0xFF` | `check == ReBuff[5]` |
| 电机值 | `motor_pwm`（小端 2B） | `ESC_PWM = b1 + b2*256` |
| 舵机值 | `servo_pwm`（小端 2B） | `Steer_PWM = b3 + b4*256` |
| 输出 | — | `TIM2_CH1` = 电机，`TIM2_CH2` = 舵机 |
| 频率 | 50 Hz 定时下发 | 收到即更新（无固定周期） |
| 失效保护 | 0.5s 无指令 → 回中值 | IWDG 0.82s 未喂狗 → 复位 |
| 起步补偿 | 有（1555 脉冲 0.25s） | 无 |
| 指示灯 | 无 | PC13 每有效帧翻转 |
| 回传 | **不读取** | 原样回传 7 字节 |

---

## 9. 调试方法

### 9.1 下位机单机调试（不接上位机）

1. 用 USB-TTL / STLINK 虚拟串口接 STM32 的 USART1，打开串口调试助手，**38400 8N1**。
2. 发送 `AA 01 01 01 01 04 55` → 观察 **PC13 灯翻转**、收到 7 字节回传。
3. 发送 `AA DC 05 DC 05 C2 55` → 电机 PWM=1500、舵机 PWM=1500（应停在中间）。
4. 把车架起来再试，注意安全。

### 9.2 上位机手动发速度（遥控语义）

```bash
# 终端 1：起底盘 + 传感器
ros2 launch racecar Run_car.launch.py

# 终端 2：直行中速（linear.x 直接是 PWM，angular.z 是度数）
ros2 topic pub /teleop_cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 1541.0}, angular: {z: 90.0}}" -r 10
```

### 9.3 上位机手动发速度（导航语义）

```bash
ros2 topic pub /car_cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.4}, angular: {z: 0.0}}" -r 10
```

### 9.4 观察

```bash
# 驱动日志（每秒节流打印：输出 PWM / 目标 PWM / 是否起步补偿中）
ros2 topic echo /car_cmd_vel
# 或直接看节点日志里的「底盘输出：电机PWM=..., 舵机PWM=...」

# 默认没有回传话题；如需验证环回，需自行在下位机侧改为下发不同字节，或加串口抓包
```

### 9.5 用串口助手直接发动上位机的包

按第 5 节表格构造帧即可，密钥是**校验和必须等于 1~4 字节之和的低 8 位**。

---

## 10. 坑与注意事项

| # | 现象 / 风险 | 说明 |
|---|-------------|------|
| 1 | 舵机方向反 | `servo_pwm = 2500 - ang*2000/180`，角度越大 PWM 越小。换舵机/调中值必须考虑 |
| 2 | 教案注释与代码不一致 | 实验四十一代码用 `GPIOC, GPIO_PIN_13`，注释却写「LED PB1」。**以代码为准** |
| 3 | 波特率不匹配 | STM32 教案未写明波特率，必须与上位机同为 38400，否则乱码 |
| 4 | 上位机不读回传 | 回传仅调试用。若同时用串口助手接同一端口，会和驱动抢占 `/dev/car` |
| 5 | 校验和实现不一致 | 两端都要「自然模 256」，别用带进位/带符号的写法 |
| 6 | 电调 arm | 驱动启动即发中值 1500；若上电时 PWM 不在中值附近，电调可能不 arm（自检声） |
| 7 | 缺字节会错位 | 帧无长度字段，靠「帧头 + 固定 6 字节 + 帧尾 + 校验和」恢复；下位机在帧尾/校验失败时复位状态机 |
| 8 | 起步补偿只在两条 | `1555`/`1546`（标准）与 `1565`/`1556`（单点导航变体），选错会让起步打滑或顿挫 |
| 9 | 50Hz 不能停 | 上位机 0.5s 不发即回中停车；调试时用 `-r 10` 持续发 |
| 10 | `operationMode` 闸门 | 下位机有 `operationMode == 0` 条件，非 0 时不会更新 PWM（教学用模式开关） |

---

## 11. 对应实验索引

| 实验 | 名称 | 与本表的关系 |
|------|------|--------------|
| 三十八 | 串口通信原理讲解，串口发送数据演示 | 2 字节简化帧（`AA .. 55`）控制 LED，理解中断收发 |
| 四十 | 独立看门狗（IWDG）讲解 | 失效保护原理 |
| 四十一 | **串口接收 ROS 上位机数据代码讲解** | **本表第 3、7 节代码出处** |
| 四十二 | 舵机控制代码实现与解析 | 舵机 0.5~2.5ms ↔ 角度 |
| 四十三 | 电机控制代码实现和讲解 | 无刷电机 + 电调 PWM |
| 四十四 | 添加独立看门狗（IWDG）代码 | TIM3 定时喂狗 + 实车测试 |
