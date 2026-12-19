# RDK X5 本地视觉与底盘调试台

网页服务运行在地瓜派上并只监听 `127.0.0.1`。电脑通过 SSH 本地端口转发访问，摄像头 JPEG 帧、识别框和遥测状态会实时显示。控制台复用 Aurora 930 CPU 推理和 F407 USB CDC 链路。

## 板端启动

将 `web_console.py`、`web_console.html`、`auto_grab.py` 放入 `~/x5_aurora_cpu_20261203/`。模型、`vision_cpu.py`、`run_aurora930_cpu.py` 与相机 bridge 已在此前的部署目录中。地瓜派上执行：

```bash
cd ~/x5_aurora_cpu_20261203
PY=~/x5_vision_20261102/.venv-vision-cpu-20261102/bin/python
BRIDGE=~/x5_vision_20261102/aurora930/20261111T133211Z/libaurora930_bridge.so
nohup "$PY" web_console.py --bridge "$BRIDGE" --model decoded_float.onnx \
  --serial /dev/ttyACM0 --max-pwm 1000 \
  --bind 127.0.0.1 --port 8765 > web_console.log 2>&1 &
```

查看启动情况：

```bash
tail -f ~/x5_aurora_cpu_20261203/web_console.log
```

退出日志跟随按 `Ctrl+C`，不要结束正在运行的服务。关闭服务时，先用 `pgrep -af web_console.py` 找到本服务 PID，再对该 PID 发送 `kill -TERM`。

## 电脑访问

在电脑 PowerShell 中保持此命令运行：

```powershell
ssh -N -L 8765:127.0.0.1:8765 sunrise@<地瓜派当前IP>
```

然后浏览器打开 `http://127.0.0.1:8765`。若板端 IP 仍为 `172.20.10.2`，就将占位符替换成它。避免将网页服务改成 `0.0.0.0` 暴露到局域网。

## 页面操作

- 方向按钮或键盘方向键、W/A/S/D 需按住才行驶；松开、切走页面、失去焦点都会发送停车指令。键盘控制仅在手动模式生效，焦点位于文本/数字输入框时不会抢键。
- 手动轮输出限制可调范围为 700–1000‰（70%–100%）。底盘控制使用 F407 `C,throttle,steering` 接口：正油门前进、正转向左转；F407 内部负责差速混控与轮极性修正。
- “急停”会发送底盘零速度；夹爪打开和闭合分别发送左右舵机命令。
- 自动脚本按钮会切换当前相机和串口资源，并开始实际底盘自动动作，默认速度低于控制台手动上限。推行计数需按场地和轮编码器标定，不要凭空猜值。
- 自动阶段、识别类别/置信度、轮速、编码器与前向测距显示在网页上。自动脚本停止或退出后，控制台会重新打开相机和串口。
- 故障横幅会显示自动脚本/底盘返回的具体停止原因。出现编码器停滞故障时，底盘会锁定手动驱动；排除原因后点击“停车并清除故障”解除锁定。

网页服务或 SSH 隧道中断时，不要依赖浏览器“急停”；由车载 F407 的控制超时机制停车。重新连接后先确认串口在线、视频正常，再操作底盘。
