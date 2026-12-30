# STM32\_CAN\_DVCS\_Project

基于STM32和CAN总线的分布式车载控制系统
##项目概述
这是一个基于STM32F103C8T6​和CAN总线的分布式车载控制系统，由三个独立的 ECU（电子控制单元）通过 CAN 总线​ 互联，实现传感器数据采集、电机精确控制和人机交互等功能。系统采用模块化设计，每个 ECU 职责单一、协同工作，主要用于初学者学习（目前大部分已完成，但作者目前没有时间完善细节，预计28年末更新。代码结构已完善，可以自己拉取查看）

![MCU](https://img.shields.io/badge/MCU-STM32F103C8-blue)
![IDE](https://img.shields.io/badge/IDE-Keil%20MDK%205-orange)
![Language](https://img.shields.io/badge/Language-C-brightgreen)
![Bus](https://img.shields.io/badge/Bus-CAN%20500%20kbit%2Fs-important)
![Firmware](https://img.shields.io/badge/Firmware-v1.0.0-informational)

三个 STM32F103C8 节点通过 500 kbit/s CAN 总线互联：**ECU1** 负责人机交互与调度，**ECU2** 完成电机速度闭环，**ECU3** 采集姿态、距离与电压。工程覆盖节点心跳监控、远程调速、故障上报、看门狗与安全保护，适合作为车载网络 / 多节点通信的学习与验证平台。

## 目录

- [项目简介](#项目简介)
- [系统架构](#系统架构)
- [节点职责](#节点职责)
- [CAN 通信协议](#can-通信协议)
- [目录结构](#目录结构)
- [硬件资源分配](#硬件资源分配)
- [快速开始](#快速开始)
- [运行与操作](#运行与操作)
- [调试](#调试)
- [已知限制](#已知限制)
- [许可证](#许可证)

## 项目简介

| 项目 | 说明 |
| --- | --- |
| MCU | STM32F103C8（Cortex-M3，72 MHz，64 KB Flash / 20 KB RAM） |
| 固件版本 | `1.0.0`（上电通过 USART1 打印） |
| 总线 | CAN 标准帧，500 kbit/s，8 字节定长报文，结构体 `#pragma pack(1)` 对齐 |
| 外设库 | STM32F10x 标准外设库 V3.5.0（已内置于 `Firmware/Library`） |
| 开发环境 | Keil MDK 5（ARMCC） |

**核心特性**

- 三节点 CAN 网络：心跳保活、在线检测、广播/定向系统命令
- ECU1 双 OLED 图形菜单，面板上完成调速、监控、通信自测与参数配置
- ECU2 速度环 PID + 编码器反馈 + 过流/过温/堵转/超速/欠压保护与故障恢复
- ECU3 姿态解算、超声波测距、电池电压采样，带滤波、异常检测与自动校准
- 全节点独立看门狗（IWDG，约 6.5 s），统一 `printf` 串口日志

## 系统架构

```mermaid
flowchart LR
    BUS{{"CAN 总线 · 500 kbit/s"}}

    ECU1["ECU1 车身控制 · 0x01<br/>双 OLED / 4 按键 / 3 LED<br/>菜单状态机 · 心跳监控"]
    ECU2["ECU2 电机驱动 · 0x02<br/>TIM1 PWM 10 kHz / 编码器<br/>速度 PID · 保护逻辑"]
    ECU3["ECU3 传感器单元 · 0x03<br/>MPU6050 / 超声波 / ADC<br/>滤波 · 校准 · 异常检测"]

    ECU1 <--> BUS
    ECU2 <--> BUS
    ECU3 <--> BUS
```

ECU1 扮演"上位机"角色：下发速度指令与系统命令，汇总 ECU2 / ECU3 的状态、传感器数据与错误报告。主要数据流：

| 方向 | 报文 | 说明 |
| --- | --- | --- |
| ECU1 → ECU2 | `0x101` SpeedCmd | 远程调速（100 ms 周期） |
| ECU2 → ECU1 | `0x102` MotorStatus | 实际转速 / 电流 / 状态 |
| ECU3 → ECU1 | `0x103` + `0x106` | 距离姿态数据 + 电池电压 |
| 全节点 → 广播 | `0x100` Heartbeat | 1 s 一次，3 周期丢失即判失联 |
| 故障节点 → ECU1 | `0x105` ErrorReport | 故障事件上报 |

## 节点职责

| 节点 | 工程目录 | 核心功能 |
| --- | --- | --- |
| ECU1 车身控制 | [`Firmware/ECU1_Body_Control`](Firmware/ECU1_Body_Control) | 双 OLED 菜单界面；4 键操作；模式：电机控制 / 传感器显示 / 系统监控 / CAN 测试 / 参数设置；节点心跳在线检测（超时 3 s 上报错误）；换向前先减速（2 s 超时保护）；IWDG |
| ECU2 电机驱动 | [`Firmware/ECU2_Motor_Driver`](Firmware/ECU2_Motor_Driver) | TIM1_CH1 输出 10 kHz PWM；TIM3 正交编码器测速；速度环 PID（死区 + 低通滤波）；过流/过温/堵转/超速/欠压保护；故障急停与自动恢复；IWDG |
| ECU3 传感器单元 | [`Firmware/ECU3_Sensor_Unit`](Firmware/ECU3_Sensor_Unit) | MPU6050 姿态解算与校准；超声波测距（TIM4 输入捕获）；电压采样（10 次均值 + 滤波）；数据低通滤波（α=0.7）、异常检测与自动校准；IWDG |

## CAN 通信协议

报文与结构体定义见 [`MyCAN.h`](Firmware/Common/MyCAN.h)，节点参数见 [`System_Config.h`](Firmware/Common/System_Config.h)。

### 报文一览

| 报文 ID | 名称 | 发送方 → 接收方 | 周期 | 载荷 |
| --- | --- | --- | --- | --- |
| `0x100` | 心跳 Heartbeat | 所有节点 → 广播 | 1 s（可配置） | `node_id, status, error_code, reserved, uptime(u32, s)` |
| `0x101` | 速度指令 SpeedCmd | ECU1 → ECU2 | 100 ms（远程模式） | `target_speed(i16, RPM), direction, acceleration, reserved[4]` |
| `0x102` | 电机状态 MotorStatus | ECU2 → ECU1 | 100 ms | `actual_speed(i16, RPM), current(u16, mA), temperature, status, reserved(u16)` |
| `0x103` | 传感器数据 SensorData | ECU3 → ECU1 | 100 ms | `distance(u16, mm), pitch/roll/yaw(i16, 0.1°)` |
| `0x104` | 系统控制 SystemCtrl | 任意节点 → 指定节点 | 事件触发 | `command, target_node, argument, reserved[5]` |
| `0x105` | 错误报告 ErrorReport | 故障节点 → ECU1 | 事件触发 | `node_id, error_type, error_code(u16), timestamp(u32, ms)` |
| `0x106` | 传感器电压 SensorVoltage | ECU3 → ECU1 | 100 ms | `voltage(u16, mV), reserved[6]` |

- **在线判定**：连续 3 个心跳周期（默认 3 s）未收到某节点心跳即判为失联。
- **系统命令**：`1=START, 2=STOP, 3=RESET, 4=CALIBRATE, 5=DIAGNOSTIC, 6=SELF_TEST, 7=MANUAL, 8=AUTO`；`target_node=0` 表示广播。
- **速度映射**：ECU1 界面以 0–100 % 显示，下发 `target_speed = 百分比 × 10`（0–1000 RPM）。

### 错误码（位掩码）

| 位 | 宏 | 含义 | 适用节点 |
| --- | --- | --- | --- |
| `0x01` | `ERROR_CAN_COMM` | CAN 通信故障 | 通用 |
| `0x02` | `ERROR_VOLTAGE_LOW` | 电压过低 | 通用 |
| `0x04` | `ERROR_MPU6050_FAIL` | MPU6050 故障 | ECU3 |
| `0x08` | `ERROR_ULTRASONIC_FAIL` | 超声波故障 | ECU3 |
| `0x10` | `ERROR_MOTOR_FAULT` | 电机故障 | ECU2 |
| `0x20` | `ERROR_SENSOR_FUSION` | 融合 / 编码器异常 | ECU3 / ECU2 |
| `0x40` | `ERROR_OVERCURRENT` | 过流 | ECU2 |
| `0x80` | `ERROR_WATCHDOG` | 看门狗复位 | 通用 |

## 目录结构

```text
.
├── Firmware/
│   ├── Common/                 # 三节点共用驱动与协议
│   │   ├── MyCAN.c/h           # CAN 初始化、收发、报文封装、接收环形缓冲（8 帧）
│   │   ├── Serial.c/h          # USART1 调试串口与 printf 重定向
│   │   ├── Timer.c/h           # TIM2 1 ms 时基
│   │   ├── Delay.c/h           # 微秒/毫秒延时、HAL_GetTick()（基于 Tick_ms）
│   │   └── System_Config.h     # 节点 ID、波特率、心跳周期、错误码、系统命令
│   ├── ECU1_Body_Control/      # 车身控制节点
│   │   ├── User/               # main.c、ecu1_main.h、中断与配置文件
│   │   │   └── Hardware/       # LED、Key、OLED、OLED2、OLED_Data
│   │   ├── Project/            # Keil 工程（Project.uvprojx）
│   │   └── Output/             # 编译产物（Objects / Listings）
│   ├── ECU2_Motor_Driver/      # 电机驱动节点
│   │   ├── User/               # main.c、ecu2_main.h、中断与配置文件
│   │   │   ├── Hardware/       # Motor、PWM、Encoder、LED、OLED
│   │   │   └── System/         # PID_Control
│   │   ├── Project/
│   │   └── Output/
│   ├── ECU3_Sensor_Unit/       # 传感器节点
│   │   ├── User/               # main.c、ecu3_main.h、中断与配置文件
│   │   │   └── Hardware/       # MPU6050、MyI2C、Ultrasonic、Voltage、LED
│   │   ├── Project/
│   │   └── Output/
│   ├── Library/                # STM32F10x 标准外设库 V3.5.0
│   └── Start/                  # 启动文件、core_cm3、system_stm32f10x
├── Hardware/                   # 规划中：原理图 / PCB 资料
├── Docs/                       # 规划中：设计文档
├── Tests/                      # 规划中：测试用例
└── Tools/                      # 串口助手 V1.1、SerialPlot 0.12.0
```

> `Hardware/`、`Docs/`、`Tests/` 为规划目录，当前尚未提交内容（Git 不跟踪空目录）。

## 硬件资源分配

| 节点 | 外设 | 引脚 |
| --- | --- | --- |
| 全部 | CAN1 | `PA11` RX / `PA12` TX |
| 全部 | 调试串口 USART1 | `PA9` TX / `PA10` RX（115200 8N1） |
| ECU1 | LED1–LED3 | `PA1` / `PA2` / `PA3`（低电平点亮） |
| ECU1 | 按键 KEY1–KEY4 | `PB11` / `PB1` / `PB13` / `PB15`（上拉，按下为低） |
| ECU1 | OLED1（软 I2C） | `PB8` SCL / `PB9` SDA |
| ECU1 | OLED2（软 I2C） | `PA6` SCL / `PA5` SDA |
| ECU2 | 电机 PWM（TIM1_CH1） | `PA8`，10 kHz（ARR=7199, PSC=0） |
| ECU2 | 电机方向 IN1 / IN2 | `PB0` / `PB1` |
| ECU2 | 编码器（TIM3_CH1/CH2） | `PA6` / `PA7` |
| ECU2 | 状态指示灯 | `PC13` |
| ECU3 | MPU6050（软 I2C） | `PB10` SCL / `PB11` SDA |
| ECU3 | 超声波 TRIG / ECHO | `PB8` / `PB9`（TIM4 输入捕获） |
| ECU3 | 电池电压 ADC1_IN1 | `PA1` |
| ECU3 | LED1–LED3 | `PB12` / `PB13` / `PB14` |

**编译**（三个工程需分别编译、分别烧录对应板卡）

1. 打开对应节点的工程：`Firmware/ECUx_*/Project/Project.uvprojx`
2. 确认预定义宏与节点一致（工程中已固化，**不要跨节点复用**）：

   | 工程 | C/C++ Define |
   | --- | --- |
   | ECU1 | `STM32F10X_MD, USE_STDPERIPH_DRIVER, ECU1` |
   | ECU2 | `STM32F10X_MD, USE_STDPERIPH_DRIVER, ECU2` |
   | ECU3 | `STM32F10X_MD, USE_STDPERIPH_DRIVER, ECU3` |

   宏决定 `NODE_ID` / `NODE_NAME` / 波特率 / 心跳周期（见 [`System_Config.h`](Firmware/Common/System_Config.h)）。
3. `Build` 生成 `Output/Project.hex` 并下载到对应板卡。
4. 需要清理编译中间文件时，执行各工程目录下的 `keilkill.bat`。

**接线**

- 三块板 CAN_H / CAN_L 并联、共地，总线**两端各接 120 Ω 终端电阻**。
- 各板 USART1 接 USB-TTL，用于观察日志。

## 运行与操作

1. 上电后各节点通过串口打印版本信息，并以 LED 做启动自检。
2. ECU1 进入就绪态（`SYSTEM_READY`，LED1 常亮），OLED 显示主菜单：

   | 菜单 | 功能 |
   | --- | --- |
   | 1. Motor Ctrl | KEY1/KEY2 调速（10 % 步进），KEY3 换向，KEY4 返回；实时显示 ECU2 回传转速 |
   | 2. Sensor View | 显示 ECU3 的距离、俯仰 / 横滚 / 航向角 |
   | 3. System Mon | 三节点在线状态、电机转速 / 电流 / 状态位 |
   | 4. CAN Test | 周期发送 `0x123` 测试帧并显示收到的 ID 与数据 |
   | 5. Settings | CAN 波特率、心跳周期设置 |

3. 主菜单键位：KEY1 上移、KEY2 下移、KEY3 确认、KEY4 返回。
4. LED 指示：空闲时 LED1 每 1 s 翻转（慢闪）；就绪后 LED1 常亮；错误态三灯每 100 ms 翻转（快闪）。

## 调试

- 三个节点统一使用 USART1、115200 8N1 输出日志，`printf` 已重定向到串口。
- [`Tools/串口助手 V1.1.exe`](Tools/串口助手%20V1.1.exe) 用于串口收发与查看。
- [`Tools/SerialPlot`](Tools/SerialPlot) 可将串口数值绘制成波形（第三方工具，遵循其自带 LICENSE）。

## 已知限制

- `Motor_GetCurrent()` 为占位实现（运行时固定返回 100 mA），电流采样电路未接入，过流保护实际不生效；NTC 温度换算函数（`NTC_Temperature_Calc`）已实现但未接到 ADC。
- `HAL_GetTick()` 为工程内自定义实现（[`Delay.c`](Firmware/Common/Delay.c)），由 TIM2 1 ms 中断累加 `Tick_ms`，与 ST HAL 库无关。
- 三个工程各自维护一份 `stm32f10x_it.c` / `stm32f10x_conf.h`，公共代码集中在 `Firmware/Common`。
- 仓库暂未提供原理图、设计文档与自动化测试。
- `Output/` 含历史编译产物，提交前建议执行 `keilkill.bat` 清理（或改用 `.gitignore` 忽略）。

