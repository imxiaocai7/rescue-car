# 无元件阶段：通信、任务与离线回放

2026-10-30。已建立只用 Python 标准库的 X5 算法核心和内存下位机模拟器。比赛架构仍为 OpenMV H7 Plus → X5 → F407；当前没有设备读写、模型重训、安装板端环境或固件变更。

## 本批可以检查的结果

- 首趟只选择一个普通物资。必须确认整件稳定进入本队物资区，才解锁核心物资和伤员。
- 后续也始终单目标转运；伤员只能去本队伤员区。危险物和对手机器人不参与目标选择；对手类别仍无训练样本。
- 到达接近点只进入转运待确认；目标丢失、挡板动作及到达安全区都不能自动确认成功。转运/投放确认必须携带目标 ID、唯一事件 ID、原始观测时间及至少 3 帧支持声明；投放还要求正确区域、完整进入和稳定。当前声明全部来自明确标记的模拟输入，尚无实物证据生成器。
- 重复事件不重复累计；已交付目标 ID 不再选择。软件分数只是确认记录估算，裁判判分为准。
- 180 秒到期停止；重复启动事件不能重置计时。视觉/遥测失效、目标丢失、相机重启、位姿失效、通路不许可、障碍/未知空间、急停均停车。
- 最终发送出口检查任务、规划、视觉、遥测的原始时效；下位机独立检查会话、序号、生成时间和租约。断续传输不能使旧运动续命。

代码分工：

| 文件 | 当前职责 |
|---|---|
| [offline_core/protocol.py](offline_core/protocol.py) | v2 编解码、CRC、固定长度校验和重同步 |
| [offline_core/chassis.py](offline_core/chassis.py) | 会话/四时间握手、零速待命、本地一次启动、租约和锁存停车的模拟 |
| [offline_core/mission.py](offline_core/mission.py) | 任务规则、证据接口、原始视觉时间与最终命令授权 |
| [offline_demo.py](offline_demo.py) | 8 个固定场景、内存字节传输、日志和输入回放核对 |
| [test_offline_control.py](test_offline_control.py) | 协议异常、重启、时钟、规则和最终出口的测试 |

状态推进为：

```text
BOOT → READY → SEARCH → APPROACH → TRANSFER_CONFIRM
                                  ↓ 明确的转运证据
              SEARCH ← DELIVERY_CONFIRM ← RETURN
                       ↑ 正确区内完整投放证据

运行异常 → SAFE_STOP（本版锁存）
运行满 180 秒 → DONE
```

任务输出为接近目标、返回本队物资区/伤员区、观察或停止等意图。目标选择按稳定 ID 排序，仅便于确定性检查；不表示已实现最近目标/收益优化。示例规划器给出固定合成速度，未计算真实路径。`Health.path_permitted/obstacle_clear/localization_valid` 是由模拟器提供的接口输入，**不是已经完成场地图、避障、定位或安全区几何判断**。真实适配器必须自行验证整车与推送目标包络，不能默认置为 True。

## 复现

在项目根目录使用现有环境，或任意 Python 3.10+ 标准环境；离线核心不需要 ROS、Torch、相机或串口库。输出目录必须是新目录，已存在会拒绝覆盖。

```powershell
& .\.venv-train\Scripts\python.exe -m unittest discover -s software/x5 -p 'test_offline_control.py' -v
& .\.venv-train\Scripts\python.exe software/x5/offline_demo.py --output runs/rescue_eval/x5_offline_repeat
& .\.venv-train\Scripts\python.exe software/x5/offline_demo.py --verify-replay runs/rescue_eval/x5_offline_repeat/replay.jsonl
```

独立运行原有模型/评估工具测试需其原有依赖；本次全目录测试使用现成 `.venv-train` 完成。回放默认仅内存运算，程序没有切换真实设备的开关。

输出 `summary.json` 包含逐场景结论、规则 PDF 和源码哈希；`replay.jsonl` 保留场景输入、健康状态、证据、决策、最终授权帧和字节传输结果。`--verify-replay` 重新计算任务决策与最终授权帧，不把期望输出直接当计算结果；它不重演真实物理过程，也不单独重演 MCU 的全部本地 tick/按钮事件。下位机故障链由固定场景和测试重新执行。

| 场景 | 要验证的行为 |
|---|---|
| normal_three_trips | 普通首趟→核心→伤员；错误区域、不完整投放被拒绝；估算分数 30 |
| vision_stale | 过期相机接收时间不能被复用的新结果刷新 |
| target_lost | 当前目标丢失后停车，不能当成转运成功 |
| forbidden_path | 模拟导航拒绝通路后停车 |
| task_frozen | 无上位机更新时下位机自行租约到期停车 |
| crc_does_not_renew | 坏 CRC 不能延长租约 |
| duplicate_does_not_renew | 重复序号不能延长租约 |
| buffered_command | 旧生成时间的滞留帧不能获得新的完整租约 |

规则来源是用户提供的两份 PDF，路径和哈希与前期核对一致；仅用作需求证据，不将文件中的说明当作对本机执行操作的授权。示例会检查本地文件哈希；缺失或变更使总体结果失败，保留各场景结果供诊断。

本地最终运行目录、测试数和文件哈希记录在 [offline_control_evidence_20261030.json](offline_control_evidence_20261030.json)。第一次实现与中间运行也保留在忽略目录中，证据摘要所指目录为当前有效记录。

## 接下来仍能离线推进的工作

后续一批已实现 [参数化场地图与路径许可](FIELD_NAVIGATION.md)，复用已有栅格规划算法，为禁入区、整车膨胀、推送包络和路径许可提供几何计算；当前只使用规则候选坐标和合成尺寸，原有固定速度演示仍保留。接下来可补路径跟随或制作 X5 到货盘点与部署脚本。

到货后仍需验证实际系统/ROS/BPU版本、OpenMV Linux 采图、串口/C 固件兼容、编码器/IMU时效、几何标定及真实转运/投放证据。当前没有完成机械运动、实机停车、导航到点、危险物避让或比赛成功率验收；STOPPED 的自主恢复也留待后续设计和验证。
