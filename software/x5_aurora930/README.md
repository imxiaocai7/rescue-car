# X5 上位机：到货前软件准备

本目录包含开发机上的模型准备、独立测试工具，以及通信与任务的离线核心。比赛运行仍按OpenMV H7 Plus → X5 → F407设计；当前工具不会打开串口、连接相机或向设备发送运动命令。

- [本轮结果与迁移结论](MODEL_PREPARATION_REPORT.md)
- [独立测试补拍清单](INDEPENDENT_TEST_PLAN.md)
- [场次登记模板](independent_test_sessions.csv)
- [可提交的验证摘要](preparation_evidence_20261030.json)
- [下一轮先拍的4组素材](NEXT_CAPTURE_GUIDE.md)
- [新场景人工审核与评估工具](FIELD_EVALUATION.md)
- [无元件阶段：通信、任务与离线回放](OFFLINE_CONTROL.md)
- [X5—F407 协议 v2 离线草案](PROTOCOL_V2_DRAFT.md)
- [参数化场地图与路径许可](FIELD_NAVIGATION.md)
- [迁移到X5：传输、USB采图与模型部署顺序](X5_VISION_MIGRATION.md)
- [已完成的X5 CPU视觉部署与桌面使用](BOARD_VISION_CPU.md)

## 已完成的结果

原模型为 `prototype_yolo26n_cpu_v1`。普通ONNX及X5六输出ONNX在现有89张验证图上均通过FP32一致性检查；修正了Ultralytics导出时切换检测分支的问题。X5工具链编译、量化、板端执行和独立场景测试仍未完成，不能把本目录当作已部署的上位机程序。

当前有效本机产物：

```text
runs/rescue/x5_preparation_20261030/
  baseline_final/baseline.json       模型、数据审计与文件哈希
  export_v2/parity.json              未适配导出的失败记录
  export_v3/decoded_float.onnx       普通浮点回归模型
  export_v3/x5_raw_float.onnx        X5编译候选，尚非BPU运行制品
  export_v3/parity.json              89张逐图对比和版本/契约
  export_v3/vendor_export.log        固定版本官方导出器记录
```

权重/数据/ONNX依照仓库原有规则保留在本机，不纳入Git。只克隆代码无法运行回归，须另外取得同一权重及 `prototype_split_v1` 数据集；脚本会核对原型权重SHA256，不自动下载权重。

## 在项目根目录复现

以下PowerShell命令使用已经存在的 `.venv-train`。它的基础依赖以本目录证据摘要和原训练环境记录为准，不将Windows环境复制到X5。

先验证或取得固定提交的8个官方源码/说明文件，下载后校验哈希，不执行未校验文件：

```powershell
& .\.venv-train\Scripts\python.exe software/x5/fetch_reviewed_sources.py
```

在独立目录安装本轮测试过的ONNX依赖，使用 `--no-deps` 保持训练环境的Torch/NumPy不变：

```powershell
& .\.venv-train\Scripts\python.exe -m pip install --target local_backups/x5_model_prep/python_deps --no-deps --only-binary=:all: -r software/x5/requirements-export-host.txt
```

如果该目录已准备好，可直接使用，不重复安装。所有运行目录必须是新目录；下例使用新名字避免覆盖已验收记录：

```powershell
& .\.venv-train\Scripts\python.exe software/x5/model_preparation.py snapshot --output runs/rescue/x5_preparation_recheck/baseline
& .\.venv-train\Scripts\python.exe software/x5/model_preparation.py export-check --extra-deps local_backups/x5_model_prep/python_deps --output runs/rescue/x5_preparation_recheck/export
& .\.venv-train\Scripts\python.exe -m unittest discover -s software/x5 -p 'test_*.py' -v
```

导出过程只在新的输出目录创建原始权重副本与FP32推理副本，不覆盖 `best.pt`。项目适配器目前只支持本次基线的one-to-many直接LTRB结构；换权重/框架后需要重新审核。若复现原始官方路径的检测分支问题，在新输出目录对 `export-check` 增加 `--vendor-default-head`；出现不一致会返回非零状态并留下 `parity.json`，不要用于部署。

## 到板后的衔接

先按根目录X5计划盘点系统、ROS/TROS与BPU运行库。选择匹配工具链后，在x86 Linux主机进行算子检查、量化校准与编译；校准用训练/开发素材，独立测试素材保持封存。板端载入生成的X5 `.bin`，重新核对输入颜色/NV12、输出量化参数、5类/320尺寸、NMS0.70、逐类精度与全链路延迟。

工具链不能从本文ONNX的CPU回归成功中推定兼容；板卡尚未到货，因此本轮没有系统版本、BPU帧率或整车成功率结论。
