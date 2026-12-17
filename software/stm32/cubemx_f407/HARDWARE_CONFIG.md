# RescueBot CubeMX 硬件配置

本工程基于 STM32F407VET6，配置入口为 `RescueBot.ioc`，使用 STM32CubeMX 6.16.0、STM32Cube FW_F4 V1.28.3，Keil MDK-ARM 工程位于 `MDK-ARM`。

## 引脚约定

| 功能 | 引脚 | 外设 | 标签 |
| --- | --- | --- | --- |
| 右编码器 A/B | PE9 / PE11 | TIM1_CH1 / TIM1_CH2 | ENC_R_A / ENC_R_B |
| 左编码器 A/B | PB6 / PB7 | TIM4_CH1 / TIM4_CH2 | ENC_L_A / ENC_L_B |
| 左轮使能 PWM | PB5 (J3.17) | TIM3_CH2 | MOTOR_L_PWM |
| 右轮使能 PWM | PC6 (J3.39) | TIM3_CH1 | MOTOR_R_PWM |
| 左轮方向 IN1/IN2（左轮所在驱动通道） | PD7 (J3.19) / PD6 (J3.20) | GPIO 推挽输出 | MOTOR_L_IN1 / MOTOR_L_IN2 |
| 右轮方向 IN1/IN2（右轮所在驱动通道） | PB11 (J2.45) / PB12 (J2.46) | GPIO 推挽输出 | MOTOR_R_IN1 / MOTOR_R_IN2 |
| 前向 TinyF UART TX/RX | PC10 / PC11 | USART3_TX / USART3_RX | TOF_UART_TX / TOF_UART_RX |
| 侧向 TinyF UART TX/RX | PA0 / PA1 | UART4_TX / UART4_RX | TOF2_UART_TX / TOF2_UART_RX |
| BMI088 SCL/SDA | PB8 / PB9 | I2C1_SCL / I2C1_SDA | BMI088_I2C_SCL / BMI088_I2C_SDA |
| USB FS D-/D+ | PA11 / PA12 | USB_OTG_FS | USB_DM / USB_DP |

左轮使用 PB5 使能、PD7 和 PD6 设定方向。旧左轮使能 PC7 和方向脚 PE13/PE14、PB13/PB14 均不再用于电机驱动。编码器 VCC 接 3.3 V，编码器、STM32 与驱动信号共地。用 PWM 时移除 L298N ENA、ENB 使能跳帽。编码器输入为 No Pull；若编码器为开集电极输出，需确认电路已有上拉至 3.3 V。

## 时钟与定时器

板载 HSE 晶振为 8 MHz，PLL 参数 M=8、N=336、P=2、Q=7；SYSCLK=168 MHz，USB FS=48 MHz。APB1=42 MHz，TIM3/TIM4 时钟=84 MHz，TIM1 时钟=168 MHz。

TIM1 和 TIM4 使用 Encoder Mode TI1 and TI2（x4），PSC=0、ARR=65535、输入滤波=6。TIM3 使用 PWM mode 1、高电平有效，PSC=0、ARR=8399、初始 Pulse=0，PWM 频率为 10 kHz。主函数启动两路编码器计数和两路 PWM；方向输出初始为低。

## PC USB CDC 控制协议

电脑连接开发板板载 Mini-USB 后，PA11/PA12 上的 USB FS CDC 会枚举为虚拟 COM 端口。串口终端选择该 COM 口并以文本方式收发；USB CDC 的波特率设置通常不影响传输。PA9/PA10 的 USART1 接 ISP_COM/J6，并非此处的板载 USB 数据通路。

发送以 CR 或 LF 结束的 ASCII 命令：

```text
C,<throttle_permille>,<steering_permille>\r\n
Q\r\n
```

`C` 是统一底盘控制接口，前进量和转向量范围为 -1000 至 +1000。前进为正，左转为正。例如 `C,500,0` 表示以 50% 前进，`C,0,500` 表示原地左转，`C,0,0` 停车。F407 在内部完成左右轮混控、轮子极性修正和 PWM 输出。有效命令返回 `A,OK`；越界返回 `E,RANGE`；格式错误返回 `E,CMD`。固件仍保留 `M,<left>,<right>` 作为逐轮调试命令。1 秒未收到有效运动命令时，两路 PWM 自动清零。上位机应定期重发 `C` 命令保持行驶。

固件每 100 ms 自动发送一行：

```text
T,<tick_ms>,<left_rpm_x100>,<right_rpm_x100>,<left_total_count>,<right_total_count>,<left_permille>,<right_permille>,TOF=<front_mm>mm,CONF=<front_confidence>,TOF2=<side_mm>mm,CONF2=<side_confidence>,...,ATT=<valid>/<roll_cdeg>/<pitch_cdeg>/<yaw_cdeg>,LOC=<valid>/<x_mm>/<y_mm>/<yaw_cdeg>
```

`rpm_x100` 是 RPM 的百分之一（例如 `1234` 表示 12.34 rpm）；累计计数为有符号编码器计数。两个 TOF 距离单位均为 mm；没有新数据或数据超过 500 ms 时各自上报 `-1`。前向传感器置信度范围依照实测接受 0～100（手册范围 0～62，但实测输出过 100），不同批次置信度尺度仍应向厂商确认。USB CDC 遥测分别附带 D1/BAD1 与 D2/BAD2，显示 USART3 与 UART4 的接收字节数、换行数、有效/无效帧数、UART 错误/溢出计数和最近无效行的十六进制字节。ESP32 的 USART2 遥测也携带两个距离和置信度。`Q` 请求立即发送遥测。轮速换算使用 MG513P30_12V 的估算值：13 脉冲/电机轴转、30:1 减速比、四倍频，即 1560 counts/输出轴转；应在实物上转动整圈校准。串口 `M` 命令仍是开环 PWM 控制。

BMI088 使用 I2C1（100 kHz），SCL=PB8、SDA=PB9。USB CDC 遥测末尾的 `BMI=1/1` 表示加速度计和陀螺仪芯片 ID 均识别，`ACC=x/y/z`、`GYR=x/y/z` 是两组传感器的有符号原始寄存器计数，`BE=accel_errors/gyro_errors` 是累计读取错误数。代码会扫描加速度计地址 0x18/0x19、陀螺仪地址 0x68/0x69，并在启动时唤醒加速度计。BMI088 的 PS 需选择 I2C；SDO1/SDO2 地址选择脚应固定到 GND 或 3.3 V，除非模块板已提供跳线/电阻默认配置。I2C SDA/SCL 需有上拉至 3.3 V。

## 3 m × 3 m 场地轮式里程计

每次上电将车体中心设为 (150, 150) mm，车头朝 +Y，右侧为 +X，航向 0°。两轮编码器的平均位移按航向投影到平面。BMI088 四元数 EKF 提供航向；IMU 数据超过 100 ms 未更新时，改用左右轮差速估计转角。IMU 恢复后沿当前航向接续。TinyF 保留测距显示，断线不会中断定位。

标定初值为轮径 70 mm、轮距 150 mm、1560 counts/轮转。左右轮向前转动时计数都应增加，可在 freertos.c 分别调整 ENCODER_LEFT_FORWARD_SIGN 和 ENCODER_RIGHT_FORWARD_SIGN。坐标不会限制在场地边界，越界和漂移可以从遥测观察。LOC 字段依次为有效位、X/Y（mm）、相对航向（0.01°），不再附带测距匹配误差。

## ESP32-S3 遥控串口

ESP32-S3 使用 USART2（115200 bit/s、8N1）与 STM32 文本协议通信。交叉连接：ESP32 GPIO17/TX → STM32 PA3/USART2_RX；ESP32 GPIO18/RX ← STM32 PA2/USART2_TX；两板 GND 相连。UART 为 3.3 V 逻辑，不连接两板的 5 V。ESP32 与其他上位机统一发送 `C,<throttle>,<steering>\r\n`，由 F407 完成轮速混控、方向极性和 PWM 输出。F407 每 100 ms 回传 `T,...` 遥测。遥控松开按键或 Wi-Fi 控制中断时发送 `C,0,0`；STM32 保留 1 秒命令看门狗。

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

## 舵机 PWM 与串口通道

| 串口通道 | 舵机 | 信号引脚 | 定时器 |
|---|---|---|---|
| 1 | 主云台 | PE5 | TIM9_CH1 |
| 2 | 左夹爪 | PC8 | TIM8_CH3 |
| 3 | 右夹爪 | PC9 | TIM8_CH4 |
| 4 | 子云台俯仰 | PE6 | TIM9_CH2 |

四个通道上电和复位时默认持续输出低电平。串口发送 `S,4,90` 可设置子俯仰为 90°，发送 `S,4,-1` 可恢复持续低电平。命令对其他通道的用法相同。
