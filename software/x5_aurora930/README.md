# RDK X5 救援小车

2026-12-14 的实车里程碑保存在标签 `x5-grab-zone-20261214`。车队当时确认跑通了自主抓取和送入安全区。当前分支在该版本基础上继续调试，尚未重新验证整套实车流程。

## 当前调试版

在 Web 控制台选择本目录的 `grab_task_user.cpp`。任务文件保留操作者当前调试动作，运行后会按文件中的顺序驱动底盘和夹爪。

- `move_point(dis, rad)` 的参数是厘米和度，右转为正。转向按编码器剩余角度调整短脉冲时长，直行使用编码器位置和轮速闭环。任务文件中可直接调整反打时间、起步 PWM、PWM 上限和轮速调节系数。
- 任务文件支持简单子函数、数值参数和返回值。控制台显示正在执行的原文件行号，语法错误也会尽量给出原文件位置。
- `search_zone()` 保留原有中心点用法。带分区和深度的形式为 `search_zone(id, color, x1, y1, x2, y2, rank, depth_mm)`。红蓝候选一起排名，任务可通过返回的颜色自行筛选。无法测到有效深度时输出 `-1`。完全落在同帧物块候选框里的安全区四边形会被丢弃。
- 画面连续 3 秒收不到完整帧时，浏览器会重建图传连接。原始安全区调试框可在常规视频上叠加显示。
- 底盘区可刷新地瓜派串口列表，并手动重连 F407。手动遥控左右转固定 70% PWM，前后跟随滑条。
- 夹爪面板可设置子俯仰角度或单独脱力。「全部舵机脱力」覆盖云台、左右夹爪和子俯仰四个通道，需要本提交配套的 F407 固件。
- `delay(ms)` 接受非负有限毫秒数，无 5000 毫秒上限。

## 在原 X5 环境启动

接好 Aurora 930 和 F407，确认串口设备名。先停掉占用相机或串口的旧实例。在本目录执行以下命令。

~~~bash
sha256sum -c SHA256SUMS
OPENBLAS_NUM_THREADS=1 X5_BPU=1 ~/x5_vision_20261102/.venv-vision-cpu-20261102/bin/python web_console.py --bridge ./libaurora930_bridge.so --model decoded_float.onnx --serial /dev/ttyACM0 --bind 127.0.0.1 --port 8765
~~~

电脑端运行 `ssh -L 8765:127.0.0.1:8765 sunrise@板端IP` 后打开 http://127.0.0.1:8765/ 。确认相机和串口均在线。只启动控制台不会自动运行任务。

## 文件和依赖

- own_bpu/items.bin 和 field.bin 分别用于物资及场地推理。对应 ONNX 为 decoded_float.onnx 和 field_rgbd_finetuned_v2.onnx。X5_BPU=0 可切换 CPU。
- task_depth_calibration.json 对应本机标定。更换相机后重新核对。动态库是 Linux aarch64 版本。
- 新板还需配备 X5 系统运行库、hbm_runtime、Deptrum Aurora 900 SDK 1.1.19 及 Python 依赖。用 ldd 检查两个相机桥接库能否找到 SDK。厂商 SDK、虚拟环境、录像和日志未打包。
- 本目录包含 X5 端和电脑任务脚本。实车使用的 F407 固件没有单独归档。仓库其他目录的历史固件不代表车上版本。
