# Aurora 930 视觉抓取组合版备份

此目录来自原电脑源码、2026-12-03 推理部署包和对话中记录的板端改动。2026-12-09 整理时旧 X5 地址不可达，未从板端取回文件做逐字节比对，当前目录是可交接的重建版本。SHA256SUMS 校验的是本目录文件。围栏叠图采用 RGB 候选边，抓取排名不依赖围栏或深度。

## 文件与迁移

| 文件 | 用途 |
| --- | --- |
| `web_console.py`、`web_console.html` | 相机预览、WASD、任务文件选择、故障与遥测 |
| `grab_task.py`、`auto_grab.py` | 任务语法、抓取状态机、串口与取流适配 |
| `field_wall_edges.py` | RGB 围栏候选叠图 |
| `run_aurora930_cpu.py`、`vision_cpu.py`、`decoded_float.onnx` | 匹配的推理脚本和 320×320 FP32 模型，来自 2026-12-03 部署包 |
| `aurora930_bridge.cc` | 项目自编的 Aurora 930 SDK 桥接源码 |
| `grab_task_user.cpp` | 原 Windows 工作区最后保存的任务原件；通过网页选取本地副本即可恢复。该稿以脉冲方式持续对准，只应在现场核对后运行 |

**任务原件的已知问题**：循环没有检查 `search_item()` 的布尔结果，目标丢失时还会用 `x=-1` 计算转向，也没有对准退出条件。联调前在 VS Code 中加上目标丢失停车及对准退出。保存后重新启动任务，网页中已运行的任务使用启动时的代码快照。

### 模型、SDK 和 Python 环境

- ONNX 已随本目录提供。SHA‑256 为 `850f38aa6871236b1883976b294c1dbd6667bfa8c9a3ddf422b6e6f8a478b305`，匹配 `vision_cpu.py` 的加载校验，板端原部署路径为 `~/x5_aurora_cpu_20261203/decoded_float.onnx`。
- 现有板端相机桥位于 `~/x5_vision_20261102/aurora930/20261111T133211Z/libaurora930_bridge.so`。同一台车继续用现有桥。新板优先迁移同架构且匹配的 Deptrum ARM64 SDK 和桥接库，或用仓库中的 `aurora930_bridge.cc` 对供应商提供的 SDK 重新构建。第三方 SDK、二进制桥和它的当前板端哈希未取得。旧板可用 `sha256sum <bridge路径>` 记录哈希，用 `ldd <bridge路径>` 核对依赖库，并保留 SDK 发行包及其运行库。
- 已有 Python 在 `~/x5_vision_20261102/.venv-vision-cpu-20261102/bin/python`。新建环境可用 Python 3.10 的 `python3 -m venv` 和本目录 `requirements-x5.txt`，其中版本来自此前板端记录。新板用 `python -c "import cv2, numpy, onnxruntime, serial"` 验证导入。如 OpenCV wheel 不可用，沿用板卡已验证的系统 OpenCV 与兼容 NumPy 版本。
- 原电脑训练集位于 `dataset/rescue/aurora_cpu_split_v1_20261203/`。原图和标注只用于训练、复核和再导出，运行控制台不读取该目录，需另与训练负责人同步。

在新板上使用独立目录，确保旧服务与新服务不并行占用相机或串口。在本目录执行 `sha256sum -c SHA256SUMS`，然后按[交接文档](../../docs/X5_VISION_GRAB_HANDOFF.md)的启动命令运行，`--model` 指向本目录的 ONNX。已有板端服务优先保留，备份后再切换。

## 目标生产端

组合版直接在 `web_console.py` 的相机线程调用模型，把排序后的列表写入进程内的 `task_frame`，**没有写目标 JSON 文件**。每处理并发布一帧更新一次，历史观察约 7–8 FPS；`search_item` 取下一帧，输出相对坐标 0–1。可以先用 /api/status 看有无目标，再运行只调用 `search_item`、不调用电机或夹爪的任务确认任务侧读取，底盘输出应保持零。

GitHub 上的独立包 `software/x5_control/` 走另一条链路。它需要上游写入 `--target-file` 指定的文件，现没有自动生产端，也没有默认路径。JSON 包含递增的 `sequence`、X5 Unix 秒 `timestamp`，以及 `target`（含稳定的 `id`、向右为正的 `center_error`，范围 −1 至 1、框底边比例 `bottom`，范围 0–1）。目标不存在时传 `null`。上游以每处理一帧一次的节奏原子替换文件，超过 0.4 秒的数据会被独立包拒绝。参见[独立控制包说明](../x5_control/README.md)。
