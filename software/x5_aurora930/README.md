# RDK X5 实车版 · 自主抓取并送入安全区

**2026-12-14｜x5-grab-zone-20261214｜现场已跑通自主抓取、自主送入安全区。**

实测结论来自车队现场反馈。本次归档从 X5 的 ~/x5_aurora_cpu_20261203 取回运行文件，从电脑端取回控制台使用的任务文件。归档时做了文件校验和任务语法检查，未重新驱动车辆。

## 任务边界

在 Web 控制台选择本目录的 grab_task_user.cpp。文件开头“默认只对准目标”的旧注释已过时。任务通过 search_item 对准并接近物块，闭爪后通过 search_zone 寻找安全区，转向并推进。当前按排名 0 选择候选，没有按阵营筛选。进入送达阶段后会持续循环，未实现到区自动松爪、停车或返回。实车测试时需有人看护并准备手动停止。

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
- 本标签记录 X5 端和电脑任务脚本，不包含本次实车使用的 F407 固件快照。仓库其他目录的历史固件不代表车上版本。
