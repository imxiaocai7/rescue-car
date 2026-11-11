# RescueBot CubeMX 硬件配置

本工程基于 STM32F407VET6，配置入口为 `RescueBot.ioc`，使用 STM32CubeMX 6.16.0、STM32Cube FW_F4 V1.28.3，Keil MDK-ARM 工程位于 `MDK-ARM`。

## 引脚约定

| 功能 | 引脚 | 外设 | 标签 |
| --- | --- | --- | --- |
| 左编码器 A/B | PE9 / PE11 | TIM1_CH1 / TIM1_CH2 | ENC_L_A / ENC_L_B |
| 右编码器 A/B | PB6 / PB7 | TIM4_CH1 / TIM4_CH2 | ENC_R_A / ENC_R_B |
| L298N ENA/ENB | PC6 / PC7 | TIM3_CH1 / TIM3_CH2 | MOTOR_L_PWM / MOTOR_R_PWM |
| L298N IN1/IN2 | PB11 / PB12 | GPIO 推挽输出 | MOTOR_L_IN1 / MOTOR_L_IN2 |
| L298N IN3/IN4 | PB13 / PB14 | GPIO 推挽输出 | MOTOR_R_IN1 / MOTOR_R_IN2 |
| USB FS D-/D+ | PA11 / PA12 | USB_OTG_FS | USB_DM / USB_DP |

方向引脚按约定 PB11、PB12、PB13、PB14 配置。编码器 VCC 接 3.3 V，编码器、STM32 与驱动信号共地。用 PWM 时移除 L298N ENA、ENB 使能跳帽。编码器输入为 No Pull；若编码器为开集电极输出，需确认电路已有上拉至 3.3 V。

## 时钟与定时器

板载 HSE 晶振为 8 MHz，PLL 参数 M=8、N=336、P=2、Q=7；SYSCLK=168 MHz，USB FS=48 MHz。APB1=42 MHz，TIM3/TIM4 时钟=84 MHz，TIM1 时钟=168 MHz。

TIM1 和 TIM4 使用 Encoder Mode TI1 and TI2（x4），PSC=0、ARR=65535、输入滤波=6。TIM3 使用 PWM mode 1、高电平有效，PSC=0、ARR=8399、初始 Pulse=0，PWM 频率为 10 kHz。主函数启动两路编码器计数和两路 PWM；方向输出初始为低。

## PC USB CDC 控制协议

电脑连接开发板板载 Mini-USB 后，PA11/PA12 上的 USB FS CDC 会枚举为虚拟 COM 端口。串口终端选择该 COM 口并以文本方式收发；USB CDC 的波特率设置通常不影响传输。PA9/PA10 的 USART1 接 ISP_COM/J6，并非此处的板载 USB 数据通路。

发送以 CR 或 LF 结束的 ASCII 命令：

```text
M,<left_permille>,<right_permille>\r\n
Q\r\n
```

`M` 设置左右轮开环 PWM 占空比，范围 -1000 至 +1000。例如 `M,500,500` 表示左右轮正向 50%，`M,0,0` 停车，负数表示反向。有效命令返回 `A,OK`；越界返回 `E,RANGE`；格式错误返回 `E,CMD`。1 秒未收到新的有效 `M` 命令时，两路 PWM 自动清零。上位机需定期重发命令保持电机运行。

固件每 100 ms 自动发送一行：

```text
T,<tick_ms>,<left_rpm_x100>,<right_rpm_x100>,<left_total_count>,<right_total_count>,<left_permille>,<right_permille>
```

`rpm_x100` 是 RPM 的百分之一（例如 `1234` 表示 12.34 rpm）；累计计数为有符号编码器计数。`Q` 请求立即发送遥测。轮速换算使用 MG513P30_12V 的估算值：13 脉冲/电机轴转、30:1 减速比、四倍频，即 1560 counts/输出轴转；应在实物上转动整圈校准。串口 `M` 命令仍是开环 PWM 控制。

## ESP32-S3 遥控串口

ESP32-S3 使用 USART2（115200 bit/s、8N1）与 STM32 文本协议通信。交叉连接：ESP32 GPIO17/TX → STM32 PA3/USART2_RX；ESP32 GPIO18/RX ← STM32 PA2/USART2_TX；两板 GND 相连。UART 为 3.3 V 逻辑，不连接两板的 5 V。ESP32 以 `M,<left>,<right>\r\n` 控制电机，并读取每 100 ms 一行的 `T,...` 遥测。遥控端松开按键或 Wi-Fi 控制请求中断后会发送停车命令；STM32 仍保留 1 秒手动命令看门狗。

## 上电自动动作

上电/reset 后先停车等待 10 秒，然后按顺序执行：中速直行 1 秒、右转 90°、低速直行 1 秒、左转 90°、满速直行 1 秒，最后停车。中/低/满速初值分别为 900/800/1000‰，原地转弯 PWM 初值为 800‰；直行 PI 不会把运行侧降到 700‰ 以下，以避免低于电机起转阈值。

直行阶段每 100 ms 读取左右编码器速度差，使用简单 PI 调节降低较快一侧的 PWM，减小直行偏航。该控制仅平衡左右轮速，不能补偿轮胎打滑或地面不平。

90° 转弯使用编码器计数。参数为轮径 70 mm、左右轮距 150 mm、1560 counts/轮转，计算目标约 836 counts/每侧。轮径、轮距或实际编码器分辨率变化时，应修改 `Core/Src/freertos.c` 顶部相应常量并实车校准。任一转向 5 秒未到目标计数则停车并发送 `E,AUTO_TURN_TIMEOUT`。串口发出有效 `M` 命令会取消尚未完成的自动动作并切换到手动模式；手动模式仍有 1 秒命令看门狗。

## 生成与编译记录（2026-11-02）

- CubeMX 已配置 USB Device CDC FS、USB OTG FS Device Only 和 PA11/PA12。
- 已配置 8 MHz HSE、168 MHz SYSCLK、48 MHz USB。
- 已接入 USB CDC 命令接收、周期遥测、编码器计数换算、L298N 方向和 PWM 控制。
- 已接入上电自动动作状态机、左右轮速 PI 平衡、编码器计数转向及转向超时停车。
- Keil ARM Compiler 5.06 update 7 编译通过：0 Error(s)，0 Warning(s)。自动动作的转角、直线度和 PWM 速度仍需架空/实车校准。
