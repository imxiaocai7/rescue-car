"""Host-only model inventory and ONNX parity checks; never opens robot devices."""

from __future__ import annotations

import argparse
from collections import Counter, defaultdict
from contextlib import redirect_stderr, redirect_stdout
import copy
from datetime import datetime, timezone
import hashlib
import importlib.metadata
import json
import os
from pathlib import Path
import runpy
import shutil
import sys
import traceback

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_WEIGHTS = ROOT / "runs/rescue/prototype_yolo26n_cpu_v1/weights/best.pt"
DEFAULT_DATASET = ROOT / "dataset/rescue/prototype_split_v1"
SOURCE_COMMIT = "7a97c1780b0cfa131ff0007d662e255e5e41c12e"
EXPECTED_WEIGHTS_SHA256 = "2524cff0ddcb19adf9d2fb81d929d5ebd3a506ae8f99e9f7d7d0606edc583c56"


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def write_json(path: Path, value) -> None:
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")


def versions() -> dict:
    packages = {}
    for name in ("ultralytics", "torch", "torchvision", "numpy", "opencv-python", "onnx", "onnxruntime"):
        try:
            packages[name] = importlib.metadata.version(name)
        except importlib.metadata.PackageNotFoundError:
            packages[name] = None
    return {"python": sys.version, "executable": sys.executable, "packages": packages}


def snapshot(args) -> None:
    import cv2
    from ultralytics import YOLO

    sys.path.insert(0, str(ROOT / "software/pc"))
    from vision_workflow import audit_dataset, load_class_registry

    registry = load_class_registry(ROOT / "software/pc/rescue_classes.json")
    model = YOLO(str(args.weights.resolve()))
    head = model.model.model[-1]
    names = [model.names[index] for index in range(len(model.names))]
    audit = audit_dataset(args.dataset, registry)
    if names != [item["name"] for item in registry] or audit["errors"]:
        raise ValueError("class registry mismatch or invalid dataset; see audit before freezing")
    files = []
    dimensions = Counter()
    for split in ("train", "val", "test"):
        for image in sorted((args.dataset / "images" / split).rglob("*")):
            if image.suffix.lower() not in {".png", ".jpg", ".jpeg"}:
                continue
            relative = image.relative_to(args.dataset / "images" / split)
            label = args.dataset / "labels" / split / relative.with_suffix(".txt")
            decoded = cv2.imdecode(__import__("numpy").frombuffer(image.read_bytes(), dtype="uint8"), 1)
            height, width = decoded.shape[:2]
            dimensions[f"{width}x{height}"] += 1
            files.append({"image": image.relative_to(args.dataset).as_posix(), "image_sha256": sha256(image),
                          "label": label.relative_to(args.dataset).as_posix(), "label_sha256": sha256(label)})
    manifests = json.loads((args.dataset / "split_manifest.json").read_text(encoding="utf-8"))
    sessions = defaultdict(lambda: defaultdict(list))
    for item in manifests:
        if item.get("split") in {"train", "val"}:
            sessions[item["session_group"]][item["split"]].append(item["received_monotonic_ns"])
    overlap = []
    for session, values in sorted(sessions.items()):
        if values["train"] and values["val"]:
            gap = min(abs(a - b) for a in values["train"] for b in values["val"]) / 1e9
            overlap.append({"session": session, "minimum_receive_gap_seconds": gap})
    if sha256(args.weights) != EXPECTED_WEIGHTS_SHA256:
        raise ValueError("weights differ from the approved prototype baseline; do not silently replace it")
    source_files = [args.weights, args.weights.parent.parent / "args.yaml",
                    args.weights.parent.parent / "run_metadata.json", args.weights.parent.parent / "environment.txt",
                    args.dataset / "data.yaml", args.dataset / "split_policy.json", args.dataset / "split_manifest.json",
                    ROOT / "software/pc/rescue_classes.json",
                    ROOT / "runs/rescue_eval/prototype_yolo26n_cpu_v1/evaluation_summary.json"]
    result = {
        "schema_version": 1, "created_utc": datetime.now(timezone.utc).isoformat(),
        "scope": "host inventory; not board deployment or independent field accuracy",
        "environment": versions(), "model": {
            "weights": args.weights.relative_to(ROOT).as_posix(), "sha256": sha256(args.weights),
            "bytes": args.weights.stat().st_size, "names": names, "head_type": type(head).__name__,
            "end2end": bool(head.end2end), "has_one2one_head": getattr(head, "one2one_cv2", None) is not None,
            "reg_max": int(head.reg_max), "stride": head.stride.tolist(), "task": model.task,
            "trained_class_ids": [i for i in range(len(names)) if audit["splits"]["train"]["instances_by_class"][str(i)] > 0],
            "untrained_class_ids": [names.index(name) for name in audit["classes_missing_from_train"]],
            "untrained_class_names": audit["classes_missing_from_train"]},
        "dataset": {"audit": audit, "image_dimensions": dict(dimensions), "files": files,
                    "shared_train_val_sessions": overlap,
                    "independent_test_present": bool(audit.get("splits", {}).get("test", {}).get("images", 0))},
        "sources": [{"path": p.relative_to(ROOT).as_posix(), "sha256": sha256(p)} for p in source_files],
        "inference_contract": {"imgsz": 320, "batch": 1, "rect": False, "conf": 0.35, "iou": 0.7,
            "max_det": 300, "input": "BGR uint8 image -> centered square letterbox (114), RGB NCHW float32 /255",
            "note": "Explicit square geometry for parity. Legacy viewer defaults to imgsz=416/rect=True; do not conflate these."},
        "hardware": {"x5_connected": False, "camera_connected": False, "motion_connected": False},
    }
    write_json(args.output / "baseline.json", result)
    print(json.dumps({"baseline": str(args.output / "baseline.json"), "model": result["model"],
                      "splits": audit["splits"], "shared_sessions": overlap}, ensure_ascii=False, indent=2))


def decode_bpu(outputs, class_count: int, input_size: int):
    """Decode reviewed YOLO26 NHWC raw logits/direct LTRB into xywh+scores."""
    import numpy as np

    if len(outputs) != 6:
        raise ValueError("expected six alternating NHWC class/LTRB outputs")
    boxes, scores = [], []
    for index, stride in enumerate((8, 16, 32)):
        cls, ltrb = outputs[2 * index:2 * index + 2]
        size = input_size // stride
        if cls.shape != (1, size, size, class_count) or ltrb.shape != (1, size, size, 4):
            raise ValueError(f"unexpected output contract at stride {stride}: {cls.shape}, {ltrb.shape}")
        y, x = np.meshgrid(np.arange(size), np.arange(size), indexing="ij")
        anchors = np.stack((x + 0.5, y + 0.5), axis=-1).reshape(1, -1, 2)
        distance = ltrb.reshape(1, -1, 4)
        low, high = anchors - distance[..., :2], anchors + distance[..., 2:]
        boxes.append(np.concatenate(((low + high) / 2, high - low), axis=-1) * stride)
        logits = cls.reshape(1, -1, class_count)
        scores.append(1 / (1 + np.exp(-np.clip(logits, -80, 80))))
    return np.concatenate((np.concatenate(boxes, axis=1), np.concatenate(scores, axis=1)), axis=2).transpose(0, 2, 1)


def detections(raw, input_shape, original_shape, conf=0.35, iou=0.7):
    import torch
    from ultralytics.utils import ops
    from ultralytics.utils.nms import non_max_suppression

    output = non_max_suppression(torch.from_numpy(raw.copy()), conf_thres=conf, iou_thres=iou, max_det=300,
                                 nc=raw.shape[1] - 4, end2end=False)[0]
    if len(output):
        output[:, :4] = ops.scale_boxes(input_shape, output[:, :4], original_shape)
    return output.cpu().numpy()


def compare_detections(reference, candidate, pixel_tolerance=0.05, score_tolerance=0.0001):
    """Compare unordered detections one-to-one, including false additions and omissions."""
    import numpy as np

    if len(reference) != len(candidate):
        return {"passed": False, "reason": "different detection count", "reference": len(reference), "candidate": len(candidate)}
    unused = set(range(len(candidate)))
    max_pixel, max_score = 0.0, 0.0
    for detection in reference:
        choices = [i for i in unused if int(candidate[i, 5]) == int(detection[5])]
        if not choices:
            return {"passed": False, "reason": "class or multiplicity differs"}
        chosen = min(choices, key=lambda i: float(np.max(np.abs(candidate[i, :4] - detection[:4]))))
        unused.remove(chosen)
        max_pixel = max(max_pixel, float(np.max(np.abs(candidate[chosen, :4] - detection[:4]))))
        max_score = max(max_score, float(abs(candidate[chosen, 4] - detection[4])))
    return {"passed": max_pixel <= pixel_tolerance and max_score <= score_tolerance,
            "max_box_coordinate_delta_px": max_pixel, "max_score_delta": max_score, "count": len(reference)}


def export_check(args) -> bool:
    import cv2
    import numpy as np
    import onnx
    import onnxruntime as ort
    import torch
    from ultralytics import YOLO
    from ultralytics.data.augment import LetterBox

    torch.set_num_threads(4)
    weights_hash = sha256(args.weights)
    if weights_hash != EXPECTED_WEIGHTS_SHA256:
        raise ValueError("source weight hash differs from frozen baseline")
    source_info = json.loads((Path(__file__).parent / "vendor_sources.json").read_text(encoding="utf-8"))
    if source_info["commit"] != SOURCE_COMMIT:
        raise ValueError("vendor revision differs from reviewed revision")
    vendor = ROOT / "local_backups/x5_model_prep" / SOURCE_COMMIT
    for item in source_info["downloaded"]:
        if sha256(vendor / item["path"]) != item["sha256"]:
            raise ValueError(f"vendor file changed: {item['path']}")
    shutil.copy2(args.weights, args.output / "source.pt")
    native = YOLO(str(args.weights.resolve()))
    original_end2end = bool(native.model.end2end)
    if original_end2end or int(native.model.model[-1].reg_max) != 1:
        raise ValueError("this reviewed adapter supports the frozen one-to-many, direct-LTRB prototype only")
    native.model.fuse(verbose=False)
    reference_model = copy.deepcopy(native.model).float().eval()
    # Ultralytics 8.4.192 sets end2end=True when export(nms=False) is requested.
    # Freeze the active branch in a separate FP32 inference-only checkpoint first.
    # Do not use YOLO.save(): that API converts checkpoint parameters to FP16.
    export_weights = args.output / "source.pt"
    if not args.vendor_default_head:
        export_weights = args.output / "source_active_head_FP32.pt"
        checkpoint = dict(native.ckpt)
        checkpoint.update({"model": copy.deepcopy(reference_model), "ema": None,
                           "x5_preparation": {"inference_only": True, "source_sha256": weights_hash,
                                               "active_end2end": original_end2end}})
        torch.save(checkpoint, export_weights)

    class DecodedModel(torch.nn.Module):
        def __init__(self, model):
            super().__init__()
            self.model = model

        def forward(self, value):
            result = self.model(value)
            return result[0] if isinstance(result, tuple) else result

    sample = torch.zeros(1, 3, args.imgsz, args.imgsz)
    standard_path = args.output / "decoded_float.onnx"
    with torch.no_grad(), (args.output / "export.log").open("w", encoding="utf-8") as log, redirect_stdout(log), redirect_stderr(log):
        torch.onnx.export(DecodedModel(copy.deepcopy(reference_model)), sample, str(standard_path), opset_version=11,
                          input_names=["images"], output_names=["predictions"], do_constant_folding=True, dynamo=False)
    onnx.checker.check_model(onnx.load(str(standard_path)))
    sys.path.insert(0, str(vendor))
    sys.path.insert(0, str(vendor / "yolo26"))
    exporter = runpy.run_path(str(vendor / "yolo26/export_yolo26_detect_bpu.py"))
    bpu_path = args.output / "x5_raw_float.onnx"
    bpu_export_error = None
    with (args.output / "vendor_export.log").open("w", encoding="utf-8") as log, redirect_stdout(log), redirect_stderr(log):
        from ultralytics.nn.modules import Detect
        saved_forward = Detect.forward
        try:
            exporter["export_bpu_onnx"](str(export_weights.resolve()), str(bpu_path.resolve()),
                                        imgsz=args.imgsz, opset=11, simplify=False)
        except Exception as exc:
            bpu_export_error = str(exc)
            traceback.print_exc()
        finally:
            Detect.forward = saved_forward
    # A failed batch-flex step can leave a valid precursor graph. Keep it explicitly unaccepted.
    precursor = export_weights.with_suffix(".onnx")
    if not bpu_path.exists() and precursor.exists():
        shutil.copy2(precursor, args.output / "x5_raw_precursor_UNACCEPTED.onnx")
    paths = {"decoded": standard_path}
    if bpu_path.exists():
        paths["x5_raw"] = bpu_path
    elif (args.output / "x5_raw_precursor_UNACCEPTED.onnx").exists():
        paths["x5_precursor_unaccepted"] = args.output / "x5_raw_precursor_UNACCEPTED.onnx"
    sessions, contracts = {}, {}
    options = ort.SessionOptions()
    options.intra_op_num_threads = 4
    for name, path in paths.items():
        graph = onnx.load(str(path))
        onnx.checker.check_model(graph)
        sessions[name] = ort.InferenceSession(str(path), sess_options=options, providers=["CPUExecutionProvider"])
        contracts[name] = {"path": path.relative_to(ROOT).as_posix(), "sha256": sha256(path),
            "opset": [(entry.domain, entry.version) for entry in graph.opset_import],
            "operators": dict(Counter(node.op_type for node in graph.graph.node)),
            "inputs": [{"name": x.name, "shape": x.shape, "type": x.type} for x in sessions[name].get_inputs()],
            "outputs": [{"name": x.name, "shape": x.shape, "type": x.type} for x in sessions[name].get_outputs()]}
    rows = []
    transform = LetterBox(new_shape=(args.imgsz, args.imgsz), auto=False, scale_fill=False, scaleup=True, stride=32)
    images = sorted((args.dataset / "images/val").glob("*.png"))
    if not images:
        raise ValueError("no validation images to compare")
    for image_path in images:
        image = cv2.imdecode(np.frombuffer(image_path.read_bytes(), dtype=np.uint8), 1)
        rgb = transform(image=image)[..., ::-1].transpose(2, 0, 1)
        array = np.ascontiguousarray(rgb, dtype=np.float32)[None] / 255.0
        with torch.no_grad():
            reference_raw = DecodedModel(reference_model)(torch.from_numpy(array)).cpu().numpy()
        native_result = native.predict(source=image, imgsz=args.imgsz, conf=0.35, iou=0.7, rect=False,
                                       max_det=300, device="cpu", verbose=False)[0].boxes.data.cpu().numpy()
        decoded_reference = detections(reference_raw, (args.imgsz, args.imgsz), image.shape[:2])
        row = {"image": image_path.name, "image_sha256": sha256(image_path),
               "pytorch_decoder_vs_native": compare_detections(native_result, decoded_reference), "backends": {}}
        for name, session in sessions.items():
            output = session.run(None, {session.get_inputs()[0].name: array})
            candidate = output[0] if name == "decoded" else decode_bpu(output, len(native.names), args.imgsz)
            boxes_delta = float(np.max(np.abs(candidate[:, :4] - reference_raw[:, :4])))
            scores_delta = float(np.max(np.abs(candidate[:, 4:] - reference_raw[:, 4:])))
            compared = compare_detections(native_result, detections(candidate, (args.imgsz, args.imgsz), image.shape[:2]))
            compared.update({"max_all_anchor_box_delta_px": boxes_delta, "max_all_anchor_score_delta": scores_delta})
            compared["passed"] = compared["passed"] and boxes_delta <= 0.05 and scores_delta <= 0.0001
            row["backends"][name] = compared
        rows.append(row)
    summary = {"schema_version": 1, "scope": "FP32 CPU export parity on existing validation images, not independent accuracy or BPU execution",
        "environment": versions(), "imgsz": args.imgsz, "conf": 0.35, "iou": 0.7, "rect": False,
        "source_weights_sha256": weights_hash, "source_weights_unchanged": sha256(args.weights) == weights_hash,
        "active_head_preserved": not args.vendor_default_head, "native_end2end": original_end2end,
        "export_checkpoint": export_weights.relative_to(ROOT).as_posix(), "export_checkpoint_sha256": sha256(export_weights),
        "vendor_commit": SOURCE_COMMIT, "vendor_sources": source_info["downloaded"],
        "vendor_export_error": bpu_export_error, "vendor_simplify": False,
        "contracts": contracts, "images": len(rows),
        "native_decoder_mismatches": sum(not row["pytorch_decoder_vs_native"]["passed"] for row in rows),
        "backend_summary": {name: {"passed_images": sum(row["backends"][name]["passed"] for row in rows),
            "max_box_delta_px": max(row["backends"][name]["max_all_anchor_box_delta_px"] for row in rows),
            "max_score_delta": max(row["backends"][name]["max_all_anchor_score_delta"] for row in rows)} for name in sessions},
        "rows": rows, "x5_compiler_check": "NOT_RUN", "quantization": "NOT_RUN", "board_execution": "NOT_RUN"}
    summary["fp32_parity_passed"] = summary["native_decoder_mismatches"] == 0 and all(
        entry["passed_images"] == len(rows) for entry in summary["backend_summary"].values())
    summary["x5_onnx_candidate_passed"] = summary["fp32_parity_passed"] and bpu_export_error is None and "x5_raw" in paths
    write_json(args.output / "parity.json", summary)
    print(json.dumps({key: value for key, value in summary.items() if key not in {"rows", "contracts", "vendor_sources"}}, indent=2))
    return summary["x5_onnx_candidate_passed"]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("snapshot", "export-check"))
    parser.add_argument("--weights", type=Path, default=DEFAULT_WEIGHTS)
    parser.add_argument("--dataset", type=Path, default=DEFAULT_DATASET)
    parser.add_argument("--output", type=Path, required=True, help="new directory; existing output is rejected")
    parser.add_argument("--extra-deps", type=Path, help="isolated host-only ONNX dependency directory")
    parser.add_argument("--imgsz", type=int, default=320)
    parser.add_argument("--vendor-default-head", action="store_true", help="reproduce the unadapted vendor export for diagnosis")
    args = parser.parse_args()
    if args.imgsz <= 0 or args.imgsz % 32:
        parser.error("imgsz must be a positive multiple of 32")
    if not args.weights.is_file() or not args.dataset.is_dir():
        parser.error("local weights and dataset must exist; no automatic downloads")
    args.weights = args.weights.resolve()
    args.dataset = args.dataset.resolve()
    args.output = args.output.resolve()
    if args.extra_deps:
        sys.path.insert(0, str(args.extra_deps.resolve()))
    os.environ["YOLO_AUTOINSTALL"] = "False"
    args.output.mkdir(parents=True, exist_ok=False)
    if args.action == "snapshot":
        snapshot(args)
        return 0
    return 0 if export_check(args) else 1


if __name__ == "__main__":
    raise SystemExit(main())
