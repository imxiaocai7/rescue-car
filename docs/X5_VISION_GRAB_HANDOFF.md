# RescueBot 视觉抓取交接

更新日期：2026-12-09（北京时间）。这份文档用于换电脑后继续联调同一台 RDK X5 和小车。

## 先区分 GitHub 和车上运行的版本

| 位置 | 当前用途 |
| --- | --- |
| [GitHub 仓库](https://github.com/imxiaocai7/rescue-car) | 远端 `main` 最近核对为 `f520788`，F407 CubeMX 固件目录最近一次修改为 [`9767623`](https://github.com/imxiaocai7/rescue-car/commit/9767623) |
| [`codex/x5-f407-control`](https://github.com/imxiaocai7/rescue-car/tree/codex/x5-f407-control) | [`290dfc1`](https://github.com/imxiaocai7/rescue-car/commit/290dfc1) 的独立控制包在 `software/x5_control/`，自动抓取入口读外部目标 JSON |
| RDK X5 的 `~/x5_aurora_cpu_20261203/` | 车上正在联调的组合版，含相机、识别、Web 控制台和 C++ 风格任务执行器 |
| 原 Windows 电脑 | VS Code 任务文件位于 `C:/Users/imxiaocai/Desktop/gc/software/x5/grab_task_user.cpp`。用户修改过的任务文件需另行复制 |

这次 GitHub 提交只补交接文档。组合版脚本、本地任务文件、相机 SDK、模型和数据集仍需从当前设备迁移。**换电脑联调同一台 X5 时，无需把 GitHub 上的独立控制包覆盖到车上。**

## 换电脑后如何接上车

1. 地瓜派和电脑连同一个可互访的网络。最近能用的板端地址是 `10.13.7.134`，账户是 `sunrise`。若地址变化，在板端用 `hostname -I` 查询。首次连接新地址时，从板端用 `ssh-keygen -lf /etc/ssh/ssh_host_ed25519_key.pub` 核对主机指纹。认证信息向队友获取。
2. 在电脑的一个终端保持 SSH 转发运行：

   ```bash
   ssh -N -o ExitOnForwardFailure=yes -L 127.0.0.1:8765:127.0.0.1:8765 sunrise@10.13.7.134
   ```

3. 打开 [控制台](http://127.0.0.1:8765/) 或 [状态接口](http://127.0.0.1:8765/api/status)。如果 SSH 已通但页面打不开，先检查地瓜派是否已经启动服务：

   ```bash
   ss -ltn 'sport = :8765'
   ```

   没有监听时，在地瓜派终端启动：

   ```bash
   cd ~/x5_aurora_cpu_20261203
   PY=~/x5_vision_20261102/.venv-vision-cpu-20261102/bin/python
   BRIDGE=~/x5_vision_20261102/aurora930/20261111T133211Z/libaurora930_bridge.so
   nohup "$PY" web_console.py --bridge "$BRIDGE" --model decoded_float.onnx \
     --serial /dev/ttyACM0 --max-pwm 1000 --bind 127.0.0.1 --port 8765 \
     > web_console.log 2>&1 &
   ```

4. 在 VS Code 编辑并保存本地 `.cpp` 文件。网页选择文件后可点「检查语法」或「运行代码任务」。支持文件句柄的浏览器会在每次运行时读取最新版，其他浏览器在编辑后可能要重新选择。已启动的任务会执行启动时读取的版本。

如果需要在新电脑备份组合版源码，可在新电脑当前目录运行以下命令。模型和相机 bridge 若要迁移到另一台 X5，再分别复制并核对运行环境。

```bash
scp 'sunrise@10.13.7.134:~/x5_aurora_cpu_20261203/*.py' .
scp sunrise@10.13.7.134:~/x5_aurora_cpu_20261203/web_console.html .
```

## 板端版本与接口

- `web_console.py` 和 `web_console.html` 提供实时识别画面、WASD、急停、任务提交、遥测及故障原因。`grab_task.py` 执行受限 C++ 语法。`auto_grab.py` 提供 F407 串口和相机采集接口。`field_wall_edges.py` 是组合版网页后端的依赖。
- Aurora 930 通过 USB 接 X5，ONNX 当前由 CPU 推理。最近实测相机和 F407 在线，识别约 7–8 FPS。
- F407 通过 USB CDC 接 X5，通常枚举为 `/dev/ttyACM0`。车上控制台目前使用 `M,左轮,右轮`，停车 `M,0,0`，夹爪用 `S`，遥测用 `T`。前进映射已在车上翻转过，当前代码为 `left = throttle + steering`、`right = throttle - steering`。
- 一次上电初期 `M,0,0` 返回过 `E,CMD`，稍后零输出探测中 `M,0,0` 和 `C,0,0` 都收到确认。仅凭一次错误应答无法判断烧录的固件版本。
- 任务的左右编码器反馈符号目前在 X5 侧设为 `(+1, -1)`，RPM 和位移计数共用。轮速闭环仍在 X5 侧，F407 的 `M` 接口接收 PWM 而非目标 RPM。

## 任务写法

| 调用 | 约定 |
| --- | --- |
| `search_item(id, color, x, y, 0)` | 每次读新帧。第五个参数是排名，0 最近、1 第二近。返回的 `id` 是当前排名，目标一直最近时一直为 0。找不到返回 `false`，`id=-1`。`x,y` 是 0–1 的框中心坐标，左上为原点。当前远近按框位置和面积估算 |
| `motor(left, right)` | 左右轮目标 RPM，向前为正。启动或换向首个指令为 400‰ PWM，后续按轮速反馈调节。目标再小也可能触发该起步输出 |
| `move_point(cm, degrees)` | 正位移前进，正角度右转。先转再走，用编码器闭环。标称采用轮径 70 mm、轮距 150 mm、1560 计数/圈 |
| `gripper(0)` / `gripper(1)` | 打开 / 闭合 |
| `delay(ms)` | 延时，运行中的轮速控制会继续更新 |

颜色编号为 `ORANGE=0`、`BLUE=1`、`GREEN=2`、`BLACK=3`。任务支持 `void task()`、数值变量、`if`、`while`、`break` 和 `Item` 数组等语法。

### 当前保护与下一轮验证

- 单帧等待不再报超时。等不到新帧时先停车，任务继续等待。整段任务的 60 秒上限已从板端脚本移除，`while (1)` 可持续运行。网页停止按钮、急停和硬件故障仍能终止。
- 换向先停车，等两轮降到 5 RPM 以内。持续同向驱动后，连续三帧反馈反向才报故障，报错包含轮侧、目标和实测 RPM。
- 已跑通网页提交、任务执行、读取识别帧和返回任务状态。最近的 40% 起步设置完成了部署和在线状态核对，尚未确认带载起步、稳定对准、实际转角和闭爪抓取。先验证 40% 起步和左右方向，再用实测夹爪位置标定推进距离。
- 相机或 F407 离线时，先读 `/api/status` 的具体错误和板端 `web_console.log`。如果 USB 已枚举但 Web 后端启动时握手失败，待板端就绪后再重启控制台。
- 地瓜派浏览器曾因系统手动代理 `127.0.0.1:10808` 无进程监听而拒绝连接。关闭该代理后，终端直连百度和 GitHub 均返回 HTTP 200。旧热点曾出现 ping 通但 SSH 请求未到达板端，换至当前网络后可连。
