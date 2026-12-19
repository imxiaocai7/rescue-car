# 新场景审核与固定模型评估

日期：2026-10-30。流程：新录像 → 按真实接收时间抽帧 → 原图人工完整标注 → 核对来源与标签 → 固定模型诊断。实现位于 `field_evaluation.py`。

## 本轮已经验证什么

当前没有新增拍摄素材，串口枚举未发现设备；本轮没有打开相机或采集画面。已用既有89张验证图进行 **legacy_regression**：TP88、FP1、FN0，复现了蓝色场地边角的危险目标误报。它只用于验收报告程序，不作为新场景精度。

本机报告：`runs/rescue_eval/x5_field_workflow_20261030/legacy_regression_final/index.html`，机器结果为同目录 `summary.json` 和 `diagnostics.jsonl`。错误预览为 `errors/error_0076.png`，原图保留。

工具固定使用原型权重哈希、320方形letterbox、`rect=False`、置信度0.35、NMS IoU0.70、真值匹配IoU0.50、CPU。它统计固定阈值TP/FP/FN、逐类P/R、场景/距离/光照/遮挡分组、类别混淆、危险目标与可收集类别重叠误报，以及背景误报图片数。

**这不是mAP评估。** 缺真值类别的Recall为null；对手机器人明确为未训练；抽帧数据不提供连续观察时长，因此不会用录像标称FPS或抽帧间隔计算“每分钟误报”。本工具也不判定整车可自主运行。

## 1. 准备人工审核材料

先按 [4组优先补拍说明](NEXT_CAPTURE_GUIDE.md)完成一个真实采集场次。以下路径使用示意场次ID，运行前替换为实际目录，输出目录必须尚不存在：

```powershell
& .\.venv-train\Scripts\python.exe software/x5/field_evaluation.py prepare-review --session dataset/camera_raw/field_diagnostic_v1/实际场次ID --scene D05 --purpose development_diagnostic --interval 2 --output dataset/rescue/field_d05_review_v1
```

读取现有采图器产生的 `camera.avi`、`video_frames.jsonl` 和 `session.json`；按接收单调时间抽帧，不使用AVI标称15FPS换算。抽帧前后验证源文件哈希，录像必须先正常结束。生成：

```text
field_d05_review_v1/
  collection.json          原场次身份、用途、源文件哈希与元数据
  frames/                  抽出的PNG及接收时间索引
  review_decisions.json    每张图pending，没有预测与自动真值
  index.html               不带模型预测的原图审核页
```

用途可选 `development_diagnostic`、`sealed_test` 或 `legacy_regression`。若选前两者，训练/验证原场次会直接被拒绝；只有明确选择回归模式才可重用旧数据。

## 2. 完整人工标注

逐张查看原图，填写 `review_decisions.json`。框使用原图像素 `box_xyxy=[x1,y1,x2,y2]`，类别编号仍为0–4，框必须完整在图内。多个目标要全部标注；不要使用当前模型预测作为未经复核的真值。

```json
{
  "status": "accepted",
  "annotations": [{"class_id": 0, "box_xyxy": [20, 30, 60, 80]}],
  "distance_group": "middle",
  "lighting": "room_light",
  "occlusion": "none",
  "review": {
    "visual_checked": true,
    "edge_checked": true,
    "contains_hand": false,
    "verified_background": false,
    "annotations_complete": true,
    "ground_truth_source": "manual",
    "reviewer": "实际审核人"
  }
}
```

以上只示意需修改的字段，不能用它替换整个原记录；保留场次、文件路径、哈希、时间和 `evaluation_purpose`。真实空场要同时设置 `status=background`、`annotations=[]`、`verified_background=true` 和完整审核声明。未审核的空列表仍是pending。无法确定真值的图记为rejected并说明原因，不能当作背景；保留困难样本和拒绝原因供复核。

通过场景导出入口调用现有人工审核导出器，生成YOLO标签和来源清单：

```powershell
& .\.venv-train\Scripts\python.exe software/x5/field_evaluation.py export-review --decisions dataset/rescue/field_d05_review_v1/review_decisions.json --purpose development_diagnostic --output dataset/rescue/field_d05_labeled_v1
```

该步骤不会训练模型，全部pending或缺少完整人工审核声明时会拒绝导出。场景、用途与完整人工审核声明随来源记录保留；`field_provenance.json`保存审核记录哈希。新数据README明确为场景数据，不沿用旧导出器中的历史数据集说明。

## 3. 运行固定模型诊断

```powershell
& .\.venv-train\Scripts\python.exe software/x5/field_evaluation.py evaluate --dataset dataset/rescue/field_d05_labeled_v1 --split unassigned --purpose development_diagnostic --output runs/rescue_eval/field_d05_diagnostic_v1
```

工具先核对：模型哈希、人工审核、原图哈希、标签和来源清单一致、框坐标及类别有效；检查集合内完全重复像素，再与冻结基线比较场次ID、文件哈希及解码像素哈希。旧数据被改名、无损换编码后像素相同也不能充作新测试。

这些检查仅针对已知冻结基线，不能识别所有近重复、未申报的二次拍摄或人工篡改来源；用途登记和按整场封存仍需正确执行。开发诊断场次不得直接改名为sealed_test；评估时声明用途不一致会被拒绝。后续训练、量化校准不得读取封存测试集。

产物：`summary.json`（汇总和分组）、`diagnostics.jsonl`（逐图输入哈希/真值/预测/匹配）、`index.html`（逐类表和错误图）、`errors/*.png`（青色真值/紫色预测）。重复运行需用新目录，不覆盖旧结果。

危险专项不仅统计“唯一错分”：即使同一危险目标也被正确检出，只要其上还出现可收集类别预测，仍列入风险计数。重复预测只算一个TP，其余为FP；同一个预测不能匹配两个目标。

## 4. 本轮软件验收

新增17项测试，加上既有6项导出契约测试，共23项通过。覆盖重复检测、漏检、错分、危险重叠风险、缺类null值、旧场次/相同像素拒绝、标签不一致、原图被改、空标注与真实背景区分、用途不一致、接收时间抽帧、pending人工审核以及人工标注导出往返。

实际模型端到端报告流程已用旧89张图跑通。新的独立测试仍需实际补拍和人工标注；X5部署/量化及F407联调不属于本轮结果。
