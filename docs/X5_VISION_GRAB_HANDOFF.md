# RescueBot 视觉抓取交接

更新日期：2026-12-09（北京时间）。这份文档用于换电脑后继续联调同一台 RDK X5 和小车。

## 先区分 GitHub 和车上运行的版本

| 位置 | 当前用途 |
| --- | --- |
| [GitHub 仓库](https://github.com/imxiaocai7/rescue-car) | 远端 `main` 最近核对为 `f520788`，F407 CubeMX 固件目录最近一次修改为 [`9767623`](https://github.com/imxiaocai7/rescue-car/commit/9767623) |
| [`codex/x5-f407-control`](https://github.com/imxiaocai7/rescue-car/tree/codex/x5-f407-control) | [`290dfc1`](https://github.com/imxiaocai7/rescue-car/commit/290dfc1) 的独立控制包在 `software/x5_control/`，自动抓取入口读外部目标 JSON |
| RDK X5 的 `~/x5_aurora_cpu_20261203/` | 车上正在联调的组合版，含相机、识别、Web 控制台和 C++ 风格任务执行器 |
| 原 Windows 电脑 | VS Code 任务文件位于 `C:/Users/imxiaocai/Desktop/gc/software/x5/grab_task_user.cpp`。用户修改过的任务文件需另行复制 |

GitHub 现已提供[组合版备份、任务原件和匹配的 ONNX](../software/x5_aurora930/README.md)。组合版按本机备份和已知板端改动重建，尚未与车上原件逐字节核对。**同一台 X5 优先保留现有部署，换电脑只需重新连 SSH 隧道。**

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

### 队友在地瓜派上找原件

| 内容 | 地瓜派上的原部署位置 |
| --- | --- |
| 控制台、任务运行器、串口适配、围栏辅助、推理脚本和模型 | `/home/sunrise/x5_aurora_cpu_20261203/` 下的 `web_console.py`、`web_console.html`、`grab_task.py`、`auto_grab.py`、`field_wall_edges.py`、`run_aurora930_cpu.py`、`vision_cpu.py`、`decoded_float.onnx` |
| 控制台日志 | `/home/sunrise/x5_aurora_cpu_20261203/web_console.log` |
| 原型自动抓取运行记录 | `/home/sunrise/x5_aurora_cpu_20261203/runs/auto_grab_console/` |
| Aurora 桥接库 | `/home/sunrise/x5_vision_20261102/aurora930/20261111T133211Z/libaurora930_bridge.so` |
| Python 环境 | `/home/sunrise/x5_vision_20261102/.venv-vision-cpu-20261102/` |

上板后可直接核对文件，并把输出和原件备份给团队：

```bash
cd /home/sunrise/x5_aurora_cpu_20261203
sha256sum web_console.py web_console.html grab_task.py auto_grab.py field_wall_edges.py run_aurora930_cpu.py vision_cpu.py decoded_float.onnx
sha256sum /home/sunrise/x5_vision_20261102/aurora930/20261111T133211Z/libaurora930_bridge.so
/home/sunrise/x5_vision_20261102/.venv-vision-cpu-20261102/bin/python -m pip show numpy opencv-python onnxruntime pyserial
```

VS Code 的 `.cpp` 任务原件保存在原电脑和本分支备份中。网页只提交代码内容供当次运行，地瓜派没有这个用户任务源码的固定保存路径。

## 板端版本与接口

- `web_console.py` 和 `web_console.html` 提供实时识别画面、WASD、急停、任务提交、遥测及故障原因。`grab_task.py` 执行受限 C++ 语法。`auto_grab.py` 提供 F407 串口和相机采集接口。`field_wall_edges.py` 是组合版网页后端的依赖。
- Aurora 930 通过 USB 接 X5，ONNX 当前由 CPU 推理。最近实测相机和 F407 在线，识别约 7–8 FPS。
- F407 通过 USB CDC 接 X5，通常枚举为 `/dev/ttyACM0`。车上控制台目前使用 `M,左轮,右轮`，停车 `M,0,0`，夹爪用 `S`，遥测用 `T`。前进映射已在车上翻转过，当前代码为 `left = throttle + steering`、`right = throttle - steering`。
- GitHub 的 `9767623` 是 F407 源码提交，**车上实际烧录提交尚未确认**。请以队友的烧录记录或固件版本标记核对。当前联调链路是 X5 直连 F407 USB CDC，未经过 ESP32。ESP32 是否同时接在 USART2 未核实，验收时只启用一个控制源。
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

## 实车验收顺序

| 步骤 | 操作和预期 | 停止条件 |
| --- | --- | --- |
| 1. 架空与零输出 | 架空驱动轮，打开控制台。相机、串口上线，静止时轮速和输出为零。先只执行一次目标读取任务 | 无遥测、零速异常或程序取不到帧 |
| 2. 左右轮与方向 | 用短脉冲分别核对前进时双轮向前，后退时双轮向后，左转时左轮后转、右轮前转，右转相反。对照遥测及任务采用的极性 | 实际方向错误、某轮不动、编码器计数异常或左右轮持续不同步 |
| 3. 停止路径 | 短按方向后松手，确认输出归零。另起一次短动作后按急停，确认任务终止、两轮归零 | 松手或急停后仍有输出，立即断开底盘动力 |
| 4. 夹爪 | 停车状态单独打开和闭合，核对左右夹爪动作与物块间隙 | 卡滞、过行程或动作反向 |
| 5. 视觉对准 | 清空测试区域，从单个物块开始。确认画面标出目标，先验证架空或短程的转向方向。移走物块时确认任务停车 | 物块消失后仍驱动、明显过冲、连续反向反馈 |
| 6. 推进与闭爪 | 先测短距离 `move_point` 并量实际位移，再测小角度转向。按物块与夹爪的位置标定推进距离，最后只做一次完整闭爪抓取 | 实测位移与指令偏差过大、碰撞、夹爪卡滞或故障停止 |

每一步记录时间、任务版本或哈希、操作、左右轮 RPM 和计数、是否通过以及故障原文。控制台进程日志在 `web_console.log`。原型自动脚本的运行目录另有状态和事件记录，网页代码任务也可在操作前后保存 `/api/status` 的响应。

## 标定记录

| 项目 | 当前值与依据 | 车上确认状态 |
| --- | --- | --- |
| 代码任务起步 | 400‰ PWM，起步或换向后首条指令，由本次联调调整 | 已部署，带载起步待测 |
| 左右编码器反馈 | 左 `+1`、右 `−1`，X5 同时用于轮速和位移计数 | 已部署，正反向全程需按验收表复核 |
| 轮径、轮距、编码器 | 70 mm、150 mm、1560 计数/转，来自固件标称参数 | 待实测修正 |
| 夹爪舵机 | 左通道 2，右通道 3。打开左 0° / 右 180°，闭合两侧 90°，来自脚本设置 | 待检查机械限位和实物夹持 |
| 自动推进距离 | 由任务的 `move_point` 或原型的 `push_ticks` 设置 | 尚无通用实测值 |
