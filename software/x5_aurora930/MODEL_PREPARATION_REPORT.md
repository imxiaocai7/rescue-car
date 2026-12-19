# X5 到货前模型准备结果

日期：2026-10-30。本轮范围：模型基线整理、迁移可行性核对、独立测试设计。代码位于分支 `codex/x5-model-preparation`。

## 1. 结论

**现有模型可以继续作为X5迁移候选，无需现在重新训练。已导出普通ONNX和X5六输出ONNX，并在现有89张验证图上全部通过浮点一致性检查。** 这说明本轮导出保留了原模型行为；X5工具链编译、量化精度、板端推理、相机链路与独立新场景精度均未完成。

发现并修复了实际导出兼容问题：当前Ultralytics 8.4.192在 `export(nms=False)` 时会切换到one-to-one分支，而现有电脑推理走one-to-many分支。未适配的官方导出结果虽然生成成功，但89张对比全部不通过。项目适配器先在**独立FP32推理副本**中固定当前有效分支，再调用固定版本官方导出器；原始 `best.pt` 哈希未变，未修改训练包源码，也未重训。

## 2. 已固定的模型基线

| 项目 | 核对结果 |
|---|---|
| 原模型 | `runs/rescue/prototype_yolo26n_cpu_v1/weights/best.pt` |
| 大小 | 5,419,589字节 |
| SHA256 | `2524cff0ddcb19adf9d2fb81d929d5ebd3a506ae8f99e9f7d7d0606edc583c56` |
| 训练环境 | Python3.12.7，Ultralytics8.4.192，Torch2.7.1+cpu，Torchvision0.22.1+cpu |
| 训练设置 | YOLO26n，60轮，输入320，batch8，CPU；本轮未训练 |
| 当前推理检测头 | Detect，`end2end=False`，`reg_max=1`，stride8/16/32；检查点仍含另一个分支 |
| 预留类别 | 0普通、1核心、2伤员、3危险、4对手机器人 |
| 实际有训练样本 | 0–3；4的训练/验证实例均为0，不能用于有效对手识别 |
| 数据规模 | train245张、val89张；train背景3张、val背景1张；没有独立test集 |

数据审计未发现损坏图、标签结构错误或跨集合完全相同图片；但train和val共享4个录像场次，最近接收时间间隔分别约9.031、10.016、8.969、17.031秒。这满足旧划分的8秒间隔策略，仍然只是同录像场景留出，不能证明新场景泛化。

完整基线、全部334张图和对应标签哈希：`runs/rescue/x5_preparation_20261030/baseline_final/baseline.json`。本目录的 `preparation_evidence_20261030.json` 保存可提交的摘要与源文件哈希。

## 3. 导出检查的证据

使用同一组89张现有验证图，统一BGR原图→居中letterbox（填充114）→RGB/NCHW/float32÷255，输入 `1×3×320×320`。置信度0.35、类别感知NMS IoU0.70、最多300框，`rect=False`。

检查分两层：一是所有2100个候选位置的框和类别分数；二是解码、NMS、还原原图坐标后的最终检测，与原始PyTorch高层预测逐图做一对一比较，检测个数和类别必须一致。验收容差为候选框各坐标≤0.05像素、类别概率≤0.0001；最终框坐标/分数也采用相同容差。

| 导出形式 | 所有候选框最大坐标差 | 所有类别最大概率差 | 最终检测一致图片 |
|---|---:|---:|---:|
| 普通解码ONNX | 0.0093079像素 | 0.0000087023 | 89/89 |
| X5六输出ONNX（适配后） | 0.0093041像素 | 0.0000087321 | 89/89 |

最终保留检测框的坐标差更小，普通ONNX最大约0.0000306像素，X5输出最大约0.0000344像素。所有模型均为CPU上的FP32 ONNX Runtime检查，没有BPU或量化结果。

| 文件 | 用途 |
|---|---|
| `runs/rescue/x5_preparation_20261030/export_v3/decoded_float.onnx` | 解码输出，`1×9×2100`，供浮点回归；不能直接冒充X5运行制品 |
| `runs/rescue/x5_preparation_20261030/export_v3/x5_raw_float.onnx` | X5编译候选，opset11，六个NHWC输出 |
| `runs/rescue/x5_preparation_20261030/export_v3/source_active_head_FP32.pt` | 固定有效分支的推理专用副本；不替换训练原件，不用来继续训练 |
| `runs/rescue/x5_preparation_20261030/export_v3/parity.json` | 逐图哈希、误差、输出契约、模型哈希、版本和状态 |
| `runs/rescue/x5_preparation_20261030/export_v3/vendor_export.log` | 官方导出器与6个attention Reshape适配记录 |
| `runs/rescue/x5_preparation_20261030/export_v2/parity.json` | 原始未适配导出的失败记录，保留用于回归 |

六输出顺序为 `[cls_s8, ltrb_s8, cls_s16, ltrb_s16, cls_s32, ltrb_s32]`，实际形状分别为 `1×40×40×5/4`、`1×20×20×5/4`、`1×10×10×5/4`；分类是logits，框是直接LTRB偏移，不是DFL分布。板端必须以实际编译后的名字/shape/量化参数重新绑定，不凭位置或80类示例直接推断。

现有上层viewer默认输入416，Ultralytics还可能使用矩形最小填充；本轮刻意固定320方形输入用于可复现比较。后续将默认入口统一后再做新的精度/延迟评估，不能把416/矩形结果与本轮数值混用。

## 4. 检测分支问题如何复现与修正

在本地Ultralytics源码 `engine/exporter.py` 可核对：`nms=False` 会将模型 `end2end` 设为true；检查点同时保有one-to-one和one-to-many子头。官方导出脚本优先选择one-to-one。与当前 `end2end=False` 推理相比，该分支导致候选框/分数明显不同；这次未适配的最大候选坐标差约162像素。

项目修正步骤：

1. 读取已核对哈希的原权重，确认当前有效分支是one-to-many且reg_max=1。
2. 进行原框架的推理融合，去掉未使用子头；保持FP32参数，不使用会转为FP16的 `YOLO.save()`。
3. 在新输出目录保存推理专用副本，再运行固定版本官方YOLO26导出器，opset11，simplify=False。
4. 执行官方attention Reshape适配；本次改写6个节点。它仅证明结构改写完成，**没有证明量化校准实际跑了batch8**。
5. 逐图对比原模型、普通ONNX与X5输出，失败则返回非零状态，不将“导出成功”作为通过结论。

这个适配只针对本次冻结权重与版本。后续更换Ultralytics、模型或有效分支必须重新检查；对端到端头/DFL头脚本会拒绝套用该适配。图中存在MatMul、Softmax、Reshape等算子，是否支持及性能仍须X5工具链实际检查。

## 5. X5迁移路线与版本边界

已读取D-Robotics官方Model Zoo源码，固定提交为 `7a97c1780b0cfa131ff0007d662e255e5e41c12e`。网页目录访问曾被导向历史分支，本轮改用GitHub API核对提交、按该提交下载原始文件并保存SHA256；后续不依赖浮动main。

- [该提交的转换说明](https://github.com/D-Robotics/rdk_model_zoo/blob/7a97c1780b0cfa131ff0007d662e255e5e41c12e/samples/vision/ultralytics_yolo/conversion/README_cn.md)提供YOLO26专用导出、X5的bayes-e编译和NV12输入路线。
- [该提交的YOLO26导出源码](https://github.com/D-Robotics/rdk_model_zoo/blob/7a97c1780b0cfa131ff0007d662e255e5e41c12e/samples/vision/ultralytics_yolo/conversion/yolo26/export_yolo26_detect_bpu.py)用于本轮导出；原始代码只缓存到 `local_backups`，没有覆盖训练包。
- [官方工具链1.2.8说明](https://developer.d-robotics.cc/rdk_x_doc/en/Advanced_development/toolchain_development/rdk_x5/oe_toolchain_v1_2_8)对应X5系统软件3.5.0，但商家系统尚未盘点，因此仅作为候选组合。
- [该提交的运行端检测源码](https://github.com/D-Robotics/rdk_model_zoo/blob/7a97c1780b0cfa131ff0007d662e255e5e41c12e/samples/vision/ultralytics_yolo/runtime/python/detect.py)已核对有YOLO26直接LTRB解码与可配置NMS路径；本模型固定NMS0.70、5类和320输入，不能照抄80类或默认阈值。

路线为：当前FP32六输出ONNX → 匹配X5版本的x86 Linux工具链检查 → 用训练/开发素材准备校准数据 → 量化编译得到X5 `.bin` → 逐类比较浮点/量化精度 → 板端NV12输入与解码对齐 → OpenMV实时链路验收。

X5的校准RGB/NCHW float32范围、`scale_value=1/255`及板端NV12颜色/范围必须配套，不能校准时重复归一化。当前全套PC比较使用RGB浮点输入，**不包含NV12往返误差**。需要对真实相机帧加入相应颜色转换检查。YOLO26当前走one-to-many路径，因此保留类别感知NMS，不按“NMS-free”宣传默认省略。

本机未找到docker命令；WSL列出发行版命令未成功，未确认可用的x86 Linux工具链环境。本轮没有安装Docker/WSL、下载大型工具链或生成 `.bin`。下一步先决定工具链运行位置，再结合到货系统选择匹配版本；无需为这个导出问题现在换模型或重训。

## 6. 独立测试交付与下一步

本目录 `INDEPENDENT_TEST_PLAN.md` 和 `independent_test_sessions.csv` 已准备12类开发诊断场景与后续封存测试规则，重点是四类混放、距离/光照/遮挡、蓝色边角、近距挡板与投放视角。

执行顺序：采集开发诊断新场次 → 人工标注并核对 → 固定权重评估错误 → 按错误补数据或训练 → 新场次封存独立测试。现有89张仅用于迁移回归，不重复包装成新测试集。当前尚未开始补拍，不需要X5；OpenMV和真实物资可用时即可按清单开展。

## 7. 本轮验证及剩余项

- 模型/数据审计、文件哈希、类别与训练样本覆盖已完成。
- 6项契约测试通过；89张实际图片的高层PyTorch、解码/还原逻辑、普通ONNX、适配后X5浮点ONNX一致性检查通过。
- 训练环境的ONNX依赖保持未安装状态；仅通过脚本 `--extra-deps` 从 `local_backups/x5_model_prep/python_deps` 加载。固定原始权重与训练源文件哈希保存在摘要内。
- 仍待执行：独立新场景采集/精度评估、X5工具链编译与量化、板端性能/温度/供电、OpenMV直连X5和F407实机联调。

失败记录 `export_v1`（报告路径处理错误）、`export_v2`（检测分支不一致）保留在本机产物目录；最终有效产物指向 `export_v3`。源码复现方法见本目录README。
