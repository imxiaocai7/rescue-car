# 本次推送说明

可以直接发给队友：

> 我把 Aurora 930 视觉抓取的组合版备份、VS Code 的 `.cpp` 任务原件、匹配的 ONNX，以及依赖迁移和实车验收说明补到了 `codex/x5-f407-control` 分支。组合版在 `software/x5_aurora930/`，独立控制包仍在 `software/x5_control/`。
>
> 你手边那台地瓜派上的实际运行文件在 `/home/sunrise/x5_aurora_cpu_20261203/`，包括 `web_console.py`、`web_console.html`、`grab_task.py`、`auto_grab.py`、`field_wall_edges.py`、`run_aurora930_cpu.py`、`vision_cpu.py` 和 `decoded_float.onnx`。相机 bridge 在 `/home/sunrise/x5_vision_20261102/aurora930/20261111T133211Z/libaurora930_bridge.so`，控制台日志在部署目录的 `web_console.log`。
>
> GitHub 上的组合版是按本机文件和已知板端改动重建的。你可以先保留现有部署，按交接文档对板端原件跑 `sha256sum`，再核对目前烧录的 F407 版本。现有车辆使用 X5 直连 F407 USB 的 `M/S/T` 控制链路，组合版直接消费进程内识别结果。独立控制包才需要额外的目标 JSON 生产端。
>
> [交接文档和验收清单](X5_VISION_GRAB_HANDOFF.md) · [组合版文件及依赖说明](../software/x5_aurora930/README.md)
