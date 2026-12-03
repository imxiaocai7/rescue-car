# STM32F407 CubeMX 主控工程

此目录是 RescueBot 当前使用的 STM32F407VET6 CubeMX HAL 工程，包含电机 PWM、左右编码器、USB CDC 控制与遥测，以及 ESP32-S3 使用的 USART2 遥控接口。复位后电机保持停止，只响应有效的手动命令。CubeMX 配置文件为 `RescueBot.ioc`，Keil 工程为 `MDK-ARM/RescueBot.uvprojx`。

ESP32-S3 遥控串口为 USART2、115200 bit/s、8N1：PA2/USART2_TX 接 ESP32 GPIO18/RX，PA3/USART2_RX 接 GPIO17/TX，共地并使用 3.3 V UART 电平。完整引脚表和串口协议见 [`HARDWARE_CONFIG.md`](HARDWARE_CONFIG.md)。

该工程与上级目录中的 PlatformIO communication-only STM32 工程用途不同：本工程包含当前 F407 电机控制应用；`software/stm32/` 根目录工程用于通信验收和可复用协议/控制内核。

编译使用 Keil MDK-ARM，打开 `MDK-ARM/RescueBot.uvprojx` 并构建 `RescueBot` target。Keil 对象文件、日志和用户界面状态不纳入版本控制。
