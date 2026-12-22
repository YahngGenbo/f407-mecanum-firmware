<div align="center">

# 🚗 STM32F407 四轮麦克纳姆轮底盘固件

**STM32F407VGT6 · FreeRTOS · 四路编码器电机 · X 型麦轮 · 速度环 + 航向环闭环**

![MCU](https://img.shields.io/badge/MCU-STM32F407VGT6-03234B?logo=stmicroelectronics&logoColor=white)
![RTOS](https://img.shields.io/badge/RTOS-FreeRTOS-2C3E50)
![Build](https://img.shields.io/badge/Build-CMake%20%2B%20Ninja-064F8C?logo=cmake&logoColor=white)
![Status](https://img.shields.io/badge/Status-Compiled%20%C2%B7%20Not%20Yet%20On%20Board-yellow)
![Interface](https://img.shields.io/badge/Control-UART%20%7C%20CAN-1abc9c)

</div>

---

## 📌 项目简介

基于 **STM32F407VGT6**（立创·梁山派天空星核心板）的四路编码器电机 X 型麦克纳姆轮底盘固件。工程由 CubeMX 生成，FreeRTOS 调度，实现速度环与 IMU 航向环双闭环控制，支持 UART / CAN 上位机指令。

> ⚠️ **当前状态**：完整初始化、控制与通信代码已编译通过（Debug，ARM GCC 13.3.1，Flash 51.8 KB / RAM 40 KB），**尚未做实板验证**。

## ✨ 特性

- 🎯 **1 kHz 速度环**：编码器差分测速 + 四轮独立 PI + 前馈 + 积分限幅
- 🧭 **100 Hz 航向环**：IMU 陀螺积分 yaw，PI 修正角速度指令，限幅 ±2.5 rad/s
- 🛞 **X 型麦轮逆解**：匀速时等比缩放到单轮上限，保持速度方向
- 📈 **指令整形**：加速度与加加速度限制（S 曲线效果），抑制起步冲击
- 🛡️ **安全保护**：通信 200 ms 超时停车、ESTOP 锁存、ISEN 过流检测、独立看门狗
- 🔌 **多接口**：USART3（DMA + IDLE）、CAN1 500 kbps、SPI1、I2C1

---

## 🔧 硬件

| 模块 | 说明 |
|---|---|
| MCU | STM32F407VGT6，8 MHz 晶振 → 168 MHz |
| 电机驱动 | 4 × AT8236（IN1/IN2 双输入 + 独立 PWM） |
| 电机 | 4 × 带 AB 增量编码器直流电机（默认 13 PPR × 4 倍频 × 30 减速 = 1560 计数/圈） |
| IMU | MPU6050 / MPU6500 兼容，I2C1，7 位地址 0x68 |
| 通信 | USART3（DMA + IDLE）、CAN1 500 kbps、SPI1、I2C1 |

### 引脚分配

| 轮 | IN1 | IN2 | PWM 定时器 | 编码器 | ISEN |
|---|---|---|---|---|---|
| LF | PA3 | PA2 | TIM5 CH4/CH3 | TIM2（PA0/PA1） | PC1 |
| RF | PC9 | PC8 | TIM8 CH4/CH3 | TIM4（PB6/PB7） | PC2 |
| LB | PB15 | PB14 | TIM12 CH2/CH1 | TIM1（PE9/PE11） | PC3 |
| RB | PC6 | PC7 | TIM8 CH1/CH2 | TIM3（PB4/PB5） | PC0 |

| 接口 | 引脚 |
|---|---|
| USART3 | PB10 TX / PB11 RX，115200 8N1，DMA1 Stream1 RX（Circular）+ Stream3 TX |
| CAN1 | PD0 RX / PD1 TX，500 kbps（PSC=6，BS1=11，BS2=2，SJW=1） |
| SPI1 | PA5 SCK / PA6 MISO / PA7 MOSI / PA4 软件 CS（Mode 0，328 kHz） |
| I2C1 | PB8 SCL / PB9 SDA，400 kHz |
| IMU_INT | PE0 EXTI0 上升沿 |
| 心跳 LED | PC13（500 ms 翻转） |

### 定时器与中断

| 功能 | 配置 |
|---|---|
| PWM | 20 kHz：TIM5/TIM12 ARR=4199（84 MHz），TIM8 ARR=8399（168 MHz） |
| 编码器 | TIM1/TIM2/TIM3/TIM4，Encoder Mode TI1&TI2，Filter 6，16 位 |
| 控制时基 | TIM6 1 kHz（PSC=83，ARR=999），抢占优先级 6 |
| ADC | ADC1 IN10~IN13（PC0~PC3），TIM8 TRGO 触发，DMA2 Stream4 Circular |
| IWDG | 64 分频 / 重装 1500，约 3 s，主循环喂狗 |

---

## 🧠 控制结构

```
TIM6 1 kHz 中断
  ├─ 编码器差分测速（10 ms 窗口 + 低通）
  ├─ 指令加减速 / 加加速度限制
  ├─ 航向环 100 Hz（IMU yaw PI → wz 修正，±2.5 rad/s）
  ├─ X 型麦轮逆解
  ├─ 四轮速度 PI + 前馈（占空比 ±1.0）
  └─ TIMx CCR 输出
```

- **测速**：1 kHz 采样编码器计数，10 ms 窗口计算速度并低通滤波
- **驱动**：sign-magnitude，`duty ≥ 0` 时 IN1 输出 PWM、IN2 为低；`duty < 0` 反之
- **安全**：通信超时 200 ms 自动停止、ESTOP 锁存、ISEN 过流计数、断使能/故障时占空比清零并清积分
- **参数**：主要集中在 `Core/Inc/app_config.h`（轮径、编码器计数、运动学 Lx+Ly、编码器极性、PID、限幅、采样电阻、保护阈值）

> 当前硬件相关数值为通用默认值，实车使用前必须标定。

---

## 📡 通信协议

### UART 帧格式

```text
┌──────┬──────┬─────┬─────┬─────┬────────────┬───────────┐
│ 0xAA │ 0x55 │ LEN │ SEQ │ CMD │  PAYLOAD   │ CRC16 (LE)│
└──────┴──────┴─────┴─────┴─────┴────────────┴───────────┘
```

- `LEN`：payload 字节数（≤ 48）
- CRC16：CCITT-FALSE（poly 0x1021，init 0xFFFF），覆盖 `LEN SEQ CMD PAYLOAD`

### 指令（上位机 → MCU）

| CMD | 名称 | LEN | PAYLOAD |
|---|---|---|---|
| `0x01` | SET_VELOCITY | 8 | int16 vx [mm/s], int16 vy [mm/s], int16 wz [mrad/s], u8 mode（0=直通ω，1=航向保持）, u8 flags |
| `0x02` | ENABLE | 1 | u8 en（1=闭环使能，0=关闭） |
| `0x03` | ESTOP | 0 | 立即停车并锁存 |
| `0x04` | CLEAR_FAULT | 0 | 清除 ESTOP / 过流 / 通信故障 |
| `0x07` | SET_YAW_MODE | 3 | u8 hold, int16 yaw_target [0.01°] |

### 回传（MCU → 上位机）

| CMD | 名称 | 频率 | PAYLOAD |
|---|---|---|---|
| `0x81` | STATE | 100 Hz | u8 state, u16 faults, int16 vx_cmd, vy_cmd, wz_cmd, vx_meas, vy_meas, wz_meas [mm/s, mrad/s], int16 w[4] [mm/s], int16 yaw [0.01°], u8 duty[4] [%] |

### CAN

标准数据帧 ID 对应 UART 指令：

| CAN ID | 功能 |
|---|---|
| `0x100` | SET_VELOCITY |
| `0x101` | ENABLE |
| `0x102` | ESTOP |
| `0x103` | CLEAR_FAULT |
| `0x104` | SET_YAW_MODE |

payload 布局同上。

---

## 📂 目录结构

```text
Core/Inc, Core/Src   CubeMX 生成代码 + 应用层
  ├─ app.c / app.h   控制、IMU、协议
  └─ app_config.h    可调参数
Drivers/             STM32F4 HAL 驱动
Middlewares/         FreeRTOS
cmake/, CMakeLists.txt
STM32F407VGT6.ioc    CubeMX 配置
```

## 🛠️ 构建

环境：**ARM GCC 13.3.1**、**CMake ≥ 3.22**、**Ninja**。

```bash
cmake --preset Debug
cmake --build --preset Debug

# 或 Release
cmake --preset Release
cmake --build --preset Release
```

也可用 **STM32CubeMX** 打开 `STM32F407VGT6.ioc`，或用 **CLion** 打开工程目录直接构建。

## 🚀 使用步骤

1. 不接电机上电，用调试器确认时钟 168 MHz、PWM 20 kHz、I2C 能读到 IMU
2. 校准编码器极性、轮径、Lx+Ly、ISEN 采样电阻及 PID 参数
3. 上位机发送 `ENABLE` 后再发 `SET_VELOCITY`
4. 航向保持模式下 `SET_VELOCITY` 的 `mode=1`，或先发 `SET_YAW_MODE` 设定目标角

## 📝 待完善

- [ ] 实板验证 PWM、编码器方向、CAN 收发器和 IMU 型号/地址
- [ ] 按实际底盘标定 `app_config.h` 中的机械与电流参数
- [ ] 里程计
- [ ] CAN 状态回传
- [ ] 参数掉电保存
