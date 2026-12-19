# X5 可见视觉识别：已完成的板端 CPU 部署

日期：2026-11-03。OpenMV H7 Plus → X5 的采图及ONNX CPU识别已实机运行，用户确认桌面可见识别框基本正常。当前不使用ESP32或电脑执行推理，没有连接运动控制。BPU模型量化、编译与推理尚未完成。

## 环境与入口

实机是aarch64、Ubuntu22.04.5、RDK版本3.0.0、Python3.10.12。工作目录：`/home/sunrise/x5_vision_20261102`。

原用户环境的NumPy2.2.6与旧版hobot_dnn扩展存在ABI冲突。独立环境 `.venv-vision-cpu-20261102` 内安装NumPy1.26.4后，OpenCV4.10.0、ONNX Runtime1.23.2、pyserial3.5及hobot_dnn.pyeasy_dnn导入均成功。原用户环境NumPy没有被替换；BPU扩展导入成功不等于BPU模型已运行。

已部署：

- [vision_cpu.py](vision_cpu.py)：校验模型哈希和输入输出契约；320方形letterbox、RGB/NCHW/float32÷255；类别感知NMS0.70，置信度0.35，最多300框。
- [run_vision_cpu.py](run_vision_cpu.py)：旧验证图回归或OpenMV实时识别，记录时延、检测和运行结论；实时模式默认打开桌面窗口。
- [openmv_desktop_preview.py](openmv_desktop_preview.py)：等待指定序列号OpenMV连接并打开可见取景窗口，不自动保存场景图。
- [start_vision_cpu.sh](start_vision_cpu.sh)：板端固定路径启动器，flock防止重复启动；每次新建运行目录，默认不保存场景图。
- [X5-Rescue-Vision.desktop](X5-Rescue-Vision.desktop)：已复制到X5桌面，名称为“X5救援视觉（CPU）”。启动器可执行权限已设置；桌面不支持通过gio设置trusted属性，若首次双击出现桌面执行确认，按桌面提示操作。启动脚本已实际运行并确认窗口可见。

识别窗口按Q/Esc或关闭窗口可结束。默认最长运行1800秒；结束后停止RAM采图脚本，不改写OpenMV main.py或固件。相机采用指定设备序列号335B34573233对应的USBDBG接口，不是UVC摄像头。

## 复现命令（X5终端）

正常使用桌面入口，或运行：

```bash
cd /home/sunrise/x5_vision_20261102
./start_vision_cpu.sh
```

用户已确认画面对准物资后，保存一轮少量截图可运行：

```bash
./start_vision_cpu.sh --duration 35 --record --save-interval 5
```

若已有识别窗口先按Q退出，再启动新一轮。除非用户明确要求无人值守诊断，OpenMV操作必须显示在X5桌面。不要在用户未检查取景时启动图像记录。`--record`保存无框PNG原图及带框JPEG；`detections.jsonl`内保留对应图名、检测和时间。源图仍未人工标注，不自动加入训练集。

旧89图回归：

```bash
.venv-vision-cpu-20261102/bin/python software/x5/run_vision_cpu.py \
  --model models/decoded_float.onnx \
  --regression cpu_stage_20261103/regression/golden.json \
  --output runs/cpu_regression_new_run
```

输出目录须为新目录，程序拒绝覆盖已有证据。回归模式只处理已有文件，不操作相机。

## 实际验证结果

| 检查 | 结果 |
|---|---|
| 新CPU逻辑单元测试 | 5项通过；X5目录共86项测试通过 |
| ARM板端相对电脑参考的旧验证图回归 | 89/89通过；最大框坐标差0.00003052px，分数差0.000000298 |
| 桌面可见实时识别 | 60.06秒、376帧、6.2602FPS、29组原图/标注图，错误和清理错误均为空 |
| CPU预处理+推理+后处理 | 中位数124.06ms，P95为124.40ms；不含相机曝光、USB等待和全部GUI开销 |
| 用户要求的额外截图轮次 | 35.18秒、221帧、7组截图，无运行/清理错误 |
| 场景确认 | 用户明确回复“已连接并对准物资”“看得到，识别框基本正常” |

地瓜派桌面 `识别截图_20261103` 文件夹内有7张本轮识别截图、7张对应原图及1张先前60秒测试中的“四类同框示例”。机器原始证据位于 `runs/live_cpu_visible_20261103`、`runs/recognition_snapshots_20261103`、`runs/cpu_regression_20261103`。同一份证据已复制到电脑的 `runs/rescue_eval/x5_board_20261103`。

本次开始的纯预览曾在2515帧后USB断开；内核记录设备描述符错误和重复枚举。相机重新枚举后，两轮60秒/35秒识别测试通过，但这不能代替长时间USB稳定性验收。后续固定线缆和供电后复测，不以“重连成功”掩盖之前失败。前一天朝向天空的图片仍只作为采图链路记录。

收尾时恢复的持续可见预览也在约130.21秒、735帧后因USB断开退出，清理写入报I/O错误；端口随后重新枚举。最终检查没有活动的CPU识别进程，当前窗口已停止。桌面截图和已通过的两轮短测结果不受影响；后续继续前先排查USB连接，不能报告为长时间稳定运行。

回归仅证明迁移结果保留既有模型行为；不是独立场景精度。四类桌面示例和人工观感不代表比赛准确率；预留对手机器人类别没有训练样本。CPU当前约6.26FPS，未达到前期计划的10Hz视觉目标。下一阶段需要核对3.0.0实际运行库兼容性，选择匹配工具链进行BPU部署和精度/性能复验。

版本与证据哈希见 [board_vision_evidence_20261103.json](board_vision_evidence_20261103.json)。记录不含登录密码；未安装SSH密钥或改动系统/固件版本。
