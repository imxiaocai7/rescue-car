# 将现有视觉工作迁移到 RDK X5

2026-11-03进展：已完成X5上的可见CPU实时识别和89图回归，操作入口及实测结果见 [板端CPU部署记录](BOARD_VISION_CPU.md)。下面保留最初传输包的准备步骤；该旧包本身不含后续补充的CPU运行程序。

2026-11-02。当前迁移包是源码和模型准备包，不是已验收的板端应用。先进行采图和静态图推理验证，再接实时识别。比赛运行目标为 OpenMV H7 Plus USB直连X5，无需ESP32或电脑参与推理。

## 1. 先确认实际系统

在X5终端执行并保存输出：

```bash
uname -m
cat /etc/os-release
cat /etc/version 2>/dev/null
python3 --version
whoami
hostname -I
df -h /
```

预期CPU架构是aarch64。后续采图命令要求Python至少3.10。商家所说的ROS系统不足以确定版本；先提供以上输出，不必先重刷系统或安装ROS。下面Ubuntu apt命令只在确认系统匹配后使用。

## 2. 复制传输包

电脑已准备 `x5_vision_transfer_20261102.zip`。它包含：

- `software/pc/view_openmv_usb.py`及其本地依赖、`software/openmv/usb_preview.py`：USB采图入口。
- `models/best.pt`：原训练权重，供后续CPU对照或再导出使用。
- `models/decoded_float.onnx`：普通FP32对照模型，尚无随包板端推理入口。
- `models/x5_raw_float.onnx`：X5工具链编译候选，**不是BPU运行模型**。
- `model_evidence/`：导出契约、浮点一致性报告和类别表。
- `SHA256SUMS`：包内逐文件校验；没有复制Windows虚拟环境或本地二进制依赖。

可以用U盘把ZIP放到X5用户主目录，也可以在Windows PowerShell通过SSH传输。将占位用户名/IP换成 `whoami` 和板端IP；不要假设默认密码：

```powershell
scp "C:\Users\imxiaocai\Desktop\gc\runs\rescue\x5_transfer_20261102\x5_vision_transfer_20261102.zip" 用户名@X5的IP:~/
```

在X5上创建新目录解压，若目录已存在请改用新名字，不覆盖已有部署：

```bash
mkdir "$HOME/x5_vision_20261102"
python3 -m zipfile -e "$HOME/x5_vision_transfer_20261102.zip" "$HOME/x5_vision_20261102"
cd "$HOME/x5_vision_20261102"
sha256sum -c SHA256SUMS
```

## 3. 先让 OpenMV 在 X5 上采图

确认Ubuntu系统、Python≥3.10之后，先安装发行版提供的基础采图依赖，使用独立环境引用它们；此步骤暂不安装Torch/Ultralytics，也不运行模型。

```bash
sudo apt update
sudo apt install python3-venv python3-opencv python3-numpy python3-serial
python3 -m venv --system-site-packages .venv-capture
source .venv-capture/bin/activate
python -c "import cv2,numpy,serial; print(cv2.__version__,numpy.__version__,serial.__version__)"
python software/pc/view_openmv_usb.py --list
```

把OpenMV用USB数据线连接到X5 USB Host，关闭占用它的OpenMV IDE。OpenMV采用USBDBG协议，不是普通UVC摄像头，不能套用 `/dev/video0`。根据 `--list` 的设备描述选择实际端口；以下 `/dev/ttyACM0` 只是示例：

```bash
python software/pc/view_openmv_usb.py --port /dev/ttyACM0 --probe
python software/pc/view_openmv_usb.py --port /dev/ttyACM0 --start-preview \
  --headless --duration 30 --save-dir captures --save-every 30 \
  --notes "X5 first USB capture; not calibrated"
```

`--probe`仅查询固件。`--start-preview`会停止当前OpenMV运行脚本并在RAM执行采图脚本，不写入main.py或刷固件。确认可以临时切换当前相机任务后再执行。程序退出时停止这个临时脚本，冷启动自启方式需另行设计。

如遇串口Permission denied，先查看 `ls -l /dev/ttyACM0` 和 `id`；如果设备所属组确为dialout，可执行 `sudo usermod -aG dialout "$USER"`，注销后重新登录。不要用sudo运行整个视觉程序，也不要把设备权限改成777。

通过条件：probe返回预期OpenMV信息；采图保存原图和summary.json；图像颜色/尺寸正常，无未处理断连。`--headless`适合SSH无显示环境，图像及日志保存在captures的新场次目录中。Windows上的既往采图成功不等于Linux采图已通过。

## 4. 再迁移模型推理

当前权重无需仅因换X5而重训。普通ONNX及X5六输出ONNX已在电脑89张旧验证图上完成浮点对齐；尚未有BPU量化、ARM运行或独立新场景验收。

先在X5上使用普通ONNX做静态图CPU对照，是可选的排错路径；需根据实际Python/ARM64环境选择ONNX Runtime包并准备固定预后处理入口。现有USB viewer的 `--model` 是Ultralytics路径，不能直接载入X5 `.bin`，也不能把它的默认矩形填充当作导出回归条件。

正式BPU路线：

```text
现有 x5_raw_float.onnx
  → x86 Linux主机上的匹配X5工具链检查
  → 训练/开发场次校准与量化编译
  → X5 .bin
  → X5静态图推理与浮点对比
  → OpenMV实时图像输入
```

工具链在电脑/Linux主机侧运行，板端只安装匹配的运行库。当前官方OE1.2.8页面对应X5系统3.5.0；只有系统盘点符合后才能采用这组版本。不能直接复制Windows `.venv-train`，也不能把`.pt`或`.onnx`改名为`.bin`。

项目模型契约：输入320×320，居中letterbox填充114，5类中仅0–3有训练数据；置信度0.35、类别感知NMS IoU0.70、最多300框。六输出为分类logits/直接LTRB，需与编译后真实输出名、shape和量化参数绑定。电脑对照用RGB/NCHW/float32÷255；X5 NV12输入及归一化应按编译契约适配，不能重复归一化或省略现有NMS。

迁移完成至少需要保存：板端环境版本、静态图结果/差异、连续采图识别日志、帧率和时延、断流处理结果。本包不含自动启动服务、校准数据、BPU `.bin`或已经完成的板端检测程序；这些需要实际系统信息后继续实现。

官方参考（2026-11-02核对）：
- [X5工具链1.2.8与系统版本](https://developer.d-robotics.cc/rdk_x_doc/en/Advanced_development/toolchain_development/rdk_x5/oe_toolchain_v1_2_8)
- [固定提交的YOLO转换说明](https://github.com/D-Robotics/rdk_model_zoo/blob/7a97c1780b0cfa131ff0007d662e255e5e41c12e/samples/vision/ultralytics_yolo/conversion/README_cn.md)
