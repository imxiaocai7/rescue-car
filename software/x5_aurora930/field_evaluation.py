"""Prepare manual review and evaluate fixed-weight field images without devices."""

from __future__ import annotations

import argparse
from collections import Counter
from datetime import datetime, timezone
import hashlib
import html
import json
import math
import os
from pathlib import Path
import re
import sys
import time

import cv2
import numpy as np

from model_preparation import DEFAULT_WEIGHTS, EXPECTED_WEIGHTS_SHA256, ROOT, sha256, write_json

sys.path.insert(0, str(ROOT / "software/pc"))
from camera_video import extract_frames
from vision_workflow import _validate_label_file, load_class_registry

PURPOSES = ("development_diagnostic", "sealed_test", "legacy_regression")
BASELINE = ROOT / "dataset/rescue/prototype_split_v1"


def read_image(path: Path):
    image = cv2.imdecode(np.frombuffer(path.read_bytes(), dtype=np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError(f"cannot decode image: {path}")
    return image


def pixel_hash(image) -> str:
    digest = hashlib.sha256(str(image.shape).encode("ascii"))
    digest.update(image.tobytes())
    return digest.hexdigest()


def overlap(a, b) -> float:
    area = max(0.0, min(a[2], b[2]) - max(a[0], b[0])) * max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - area
    return area / union if union > 0 else 0.0


def match_frame(annotations, predictions, class_count=5, minimum_iou=0.5):
    """Confidence-ordered, class-aware one-to-one matches plus spatial confusions."""
    matched_truth, matched_prediction = set(), set()
    matches = []
    for pi in sorted(range(len(predictions)), key=lambda i: predictions[i]["confidence"], reverse=True):
        prediction = predictions[pi]
        candidates = [(overlap(truth["box_xyxy"], prediction["box_xyxy"]), ti)
                      for ti, truth in enumerate(annotations)
                      if ti not in matched_truth and truth["class_id"] == prediction["class_id"]]
        if candidates and max(candidates)[0] >= minimum_iou:
            score, ti = max(candidates)
            matched_truth.add(ti)
            matched_prediction.add(pi)
            matches.append({"truth_index": ti, "prediction_index": pi, "iou": score})
    counts = [{"tp": 0, "fp": 0, "fn": 0, "gt": 0, "predicted": 0} for _ in range(class_count)]
    for ti, truth in enumerate(annotations):
        entry = counts[truth["class_id"]]
        entry["gt"] += 1
        entry["tp" if ti in matched_truth else "fn"] += 1
    for pi, prediction in enumerate(predictions):
        entry = counts[prediction["class_id"]]
        entry["predicted"] += 1
        if pi not in matched_prediction:
            entry["fp"] += 1
    remaining_truth = set(range(len(annotations))) - matched_truth
    remaining_predictions = set(range(len(predictions))) - matched_prediction
    # Auxiliary confusion counts never replace class-aware TP/FP/FN.
    confusions = []
    pairs = sorted(((overlap(annotations[ti]["box_xyxy"], predictions[pi]["box_xyxy"]), ti, pi)
                    for ti in remaining_truth for pi in remaining_predictions), reverse=True)
    for score, ti, pi in pairs:
        if score >= minimum_iou and ti in remaining_truth and pi in remaining_predictions:
            confusions.append({"truth_class": annotations[ti]["class_id"],
                               "predicted_class": predictions[pi]["class_id"], "iou": score})
            remaining_truth.remove(ti)
            remaining_predictions.remove(pi)
    dangerous = [ti for ti, truth in enumerate(annotations) if truth["class_id"] == 3 and any(
        p["class_id"] in (0, 1, 2) and overlap(truth["box_xyxy"], p["box_xyxy"]) >= minimum_iou
        for p in predictions)]
    return {"tp": len(matches), "fp": len(predictions) - len(matches),
            "fn": len(annotations) - len(matches), "per_class": counts, "matches": matches,
            "class_confusions": confusions, "danger_targets_with_collectible_prediction": dangerous}


def summarize(rows, class_names):
    result = {"images": len(rows), "tp": 0, "fp": 0, "fn": 0, "error_images": 0,
              "background_images": 0, "background_images_with_predictions": 0,
              "danger_targets_with_collectible_prediction": 0, "class_confusions": {}, "per_class": {}}
    confusion = Counter()
    for cid, name in enumerate(class_names):
        count = {key: sum(row["assessment"]["per_class"][cid][key] for row in rows)
                 for key in ("tp", "fp", "fn", "gt", "predicted")}
        count["precision"] = count["tp"] / (count["tp"] + count["fp"]) if count["tp"] + count["fp"] else None
        count["recall"] = count["tp"] / count["gt"] if count["gt"] else None
        count["coverage"] = "has_ground_truth" if count["gt"] else "NO_GROUND_TRUTH"
        count["trained"] = cid != 4  # Frozen model baseline has no opponent training samples.
        result["per_class"][name] = count
    for row in rows:
        assessment = row["assessment"]
        for key in ("tp", "fp", "fn"):
            result[key] += assessment[key]
        result["error_images"] += bool(assessment["fp"] or assessment["fn"])
        result["background_images"] += not row["annotations"]
        result["background_images_with_predictions"] += not row["annotations"] and bool(row["predictions"])
        result["danger_targets_with_collectible_prediction"] += len(assessment["danger_targets_with_collectible_prediction"])
        for item in assessment["class_confusions"]:
            confusion[f"{class_names[item['truth_class']]} -> {class_names[item['predicted_class']]}"] += 1
    result["class_confusions"] = dict(confusion)
    # Sampled stills do not provide continuous observed video time.
    result["false_positives_per_minute"] = None
    result["time_rate_note"] = "not calculated from sampled stills or nominal video FPS"
    return result


def baseline_fingerprints():
    rows = json.loads((BASELINE / "split_manifest.json").read_text(encoding="utf-8"))
    sessions = {row["session_group"] for row in rows if row["split"] in ("train", "val")}
    byte_hashes, pixel_hashes = set(), set()
    for split in ("train", "val"):
        for path in (BASELINE / "images" / split).glob("*.png"):
            byte_hashes.add(sha256(path))
            pixel_hashes.add(pixel_hash(read_image(path)))
    return {"sessions": sessions, "byte_hashes": byte_hashes, "pixel_hashes": pixel_hashes}


def check_independence(rows, known, purpose):
    findings = []
    for row in rows:
        reasons = []
        if row["session_group"] in known["sessions"]:
            reasons.append("training/validation source session reused")
        if row["image_sha256"] in known["byte_hashes"]:
            reasons.append("training/validation image bytes reused")
        if row["pixel_sha256"] in known["pixel_hashes"]:
            reasons.append("training/validation decoded pixels reused")
        if reasons:
            findings.append({"file": row["file"], "reasons": reasons})
    if findings and purpose != "legacy_regression":
        raise ValueError(f"new-field evaluation rejected: {len(findings)} images reuse known sources; use legacy_regression for debugging")
    return {"overlapping_images": len(findings), "findings": findings,
            "independent_from_known_baseline": not findings and purpose != "legacy_regression",
            "scope": "declared session IDs plus exact byte/pixel reuse checks; not proof against undisclosed recapture or near-duplicates"}


def reviewed_rows(dataset: Path, split: str, purpose: str, class_count: int):
    manifest = json.loads((dataset / "split_manifest.json").read_text(encoding="utf-8"))
    prepared, seen, seen_pixels = [], set(), set()
    for source in manifest:
        if source.get("split") != split:
            continue
        name = source["file"]
        if Path(name).name != name or name in seen:
            raise ValueError("duplicate filename or unsupported nested image path")
        seen.add(name)
        image_path = dataset / "images" / split / name
        label_path = dataset / "labels" / split / Path(name).with_suffix(".txt").name
        image = read_image(image_path)
        height, width = image.shape[:2]
        digest = sha256(image_path)
        if digest != source["source_sha256"]:
            raise ValueError(f"image hash changed: {name}")
        pixels = pixel_hash(image)
        if pixels in seen_pixels:
            raise ValueError(f"duplicate decoded image within evaluation: {name}")
        seen_pixels.add(pixels)
        annotations = source["annotations"]
        review = source.get("review", {})
        if source.get("status") not in ("accepted", "background") or review.get("visual_checked") is not True or review.get("contains_hand") is not False:
            raise ValueError(f"manual review incomplete: {name}")
        if annotations and review.get("edge_checked") is not True:
            raise ValueError(f"box edge review incomplete: {name}")
        if not annotations and (source.get("status") != "background" or review.get("verified_background") is not True):
            raise ValueError(f"empty annotations do not prove background: {name}")
        if purpose != "legacy_regression" and (
            source.get("evaluation_purpose") != purpose or review.get("annotations_complete") is not True
            or review.get("ground_truth_source") != "manual" or not review.get("reviewer")):
            raise ValueError(f"purpose or complete manual ground-truth declaration missing: {name}")
        if not isinstance(source.get("session_group"), str) or not source["session_group"]:
            raise ValueError(f"missing source session: {name}")
        for field in ("scene_id", "distance_group", "lighting", "occlusion"):
            if field in source and not isinstance(source[field], str):
                raise ValueError(f"group metadata must be a string: {field} in {name}")
        errors, _ = _validate_label_file(label_path, class_count, relative_name=name)
        if errors:
            raise ValueError("; ".join(errors))
        labels = []
        for line in label_path.read_text(encoding="utf-8-sig").splitlines():
            if not line.strip():
                continue
            c, x, y, w, h = map(float, line.split())
            labels.append({"class_id": int(c), "box_xyxy": [(x - w / 2) * width, (y - h / 2) * height,
                                                           (x + w / 2) * width, (y + h / 2) * height]})
        if len(labels) != len(annotations):
            raise ValueError(f"manifest and label count disagree: {name}")
        for annotation, label in zip(annotations, labels):
            box = annotation["box_xyxy"]
            if type(annotation["class_id"]) is not int or not 0 <= annotation["class_id"] < class_count:
                raise ValueError(f"invalid class: {name}")
            if len(box) != 4 or not all(math.isfinite(x) for x in box) or not (0 <= box[0] < box[2] <= width and 0 <= box[1] < box[3] <= height):
                raise ValueError(f"invalid truth box: {name}")
            if annotation["class_id"] != label["class_id"] or max(abs(a - b) for a, b in zip(box, label["box_xyxy"])) > 0.01:
                raise ValueError(f"manifest and YOLO labels disagree: {name}")
        prepared.append({**source, "image_path": image_path, "image_sha256": digest,
                         "label_sha256": sha256(label_path), "pixel_sha256": pixels})
    if not prepared:
        raise ValueError("no fully reviewed images in selected split")
    return prepared


def prepare_review(args):
    metadata = json.loads((args.session / "session.json").read_text(encoding="utf-8"))
    session = metadata.get("session_id") or args.session.name
    if not re.fullmatch(r"[A-Za-z0-9_-]+", session):
        raise ValueError("source session must have a stable safe ID")
    if session in baseline_fingerprints()["sessions"] and args.purpose != "legacy_regression":
        raise ValueError("this recording was used by the baseline; it cannot be a new field session")
    # Seal source identity before preparing any annotations or predictions.
    source_hashes = {name: sha256(args.session / name) for name in ("session.json", "camera.avi", "video_frames.jsonl")}
    args.output.mkdir(parents=True, exist_ok=False)
    frames = args.output / "frames"
    extract_frames(args.session, frames, args.interval)
    if any(sha256(args.session / name) != digest for name, digest in source_hashes.items()):
        raise ValueError("recording changed during extraction; finish recording before review preparation")
    entries = [json.loads(line) for line in (frames / "frames.jsonl").read_text(encoding="utf-8").splitlines()]
    rows, cards = [], []
    for ordinal, entry in enumerate(entries):
        path = frames / entry["file"]
        image = read_image(path)
        rows.append({**entry, "source_file": str(path.resolve()), "source_sha256": sha256(path),
                     "session_group": session, "scene_id": args.scene, "evaluation_purpose": args.purpose,
                     "ordinal": ordinal, "group": args.scene,
                     "distance_group": "unknown", "lighting": "unknown", "occlusion": "unknown",
                     "status": "pending", "annotations": [], "review": {
                         "visual_checked": False, "edge_checked": False, "contains_hand": None,
                         "verified_background": False, "annotations_complete": False,
                         "ground_truth_source": "manual", "reviewer": ""}})
        cards.append(f'<figure><img loading="lazy" src="frames/{html.escape(path.name, quote=True)}">'
                     f'<figcaption>{html.escape(path.name)} · {image.shape[1]}×{image.shape[0]} · pending</figcaption></figure>')
    write_json(args.output / "review_decisions.json", rows)
    write_json(args.output / "collection.json", {"schema_version": 1, "purpose": args.purpose, "scene_id": args.scene,
        "source_session": str(args.session), "source_hashes": source_hashes, "images": len(rows),
        "labels": "pending manual review", "source_metadata": metadata, "camera_exposure_timestamp": "unavailable"})
    (args.output / "index.html").write_text('<!doctype html><meta charset="utf-8"><title>人工标注前原图</title>'
        '<style>body{font:16px sans-serif;margin:24px;background:#eee}main{display:flex;flex-wrap:wrap}'
        'figure{margin:8px;background:white;padding:8px}img{width:320px;max-width:100%}</style>'
        '<h1>原图审核：尚未标注</h1><p>不展示模型预测。全部目标需人工完整标注；空列表不代表背景。</p><main>'
        + ''.join(cards) + '</main>', encoding="utf-8")
    print(json.dumps({"review_directory": str(args.output), "images": len(rows), "labels": "pending"}, ensure_ascii=False))


def export_review(args):
    from export_reviewed_dataset import export_dataset

    decisions = json.loads(args.decisions.read_text(encoding="utf-8"))
    selected = [row for row in decisions if row.get("status") in ("accepted", "background")]
    if not selected or any(row.get("evaluation_purpose") != args.purpose
        or row.get("review", {}).get("annotations_complete") is not True
        or row.get("review", {}).get("ground_truth_source") != "manual"
        or not row.get("review", {}).get("reviewer") for row in selected):
        raise ValueError("complete manual ground-truth declarations and matching purpose are required before export")
    report = export_dataset(args.decisions, args.output)
    # Keep the original exporter manifest and provide the evaluation schema name.
    manifest = json.loads((args.output / "manifest.json").read_text(encoding="utf-8"))
    write_json(args.output / "split_manifest.json", manifest)
    write_json(args.output / "field_provenance.json", {"schema_version": 1, "purpose": args.purpose,
        "review_decisions": str(args.decisions), "review_decisions_sha256": sha256(args.decisions),
        "images": len(selected), "training_performed": False, "model_evaluation_performed": False})
    # The legacy exporter has a historical, dataset-specific README. Replace only
    # the README it has just generated in this new output, leaving old data intact.
    (args.output / "README.md").write_text(
        f"# 人工审核后的场景数据\n\n用途：{args.purpose}。已审核图片：{len(selected)}。\n\n"
        "原图和来源记录保留；标签由人工审核记录导出。此步骤没有训练模型或计算识别成绩。\n"
        "用途、审核记录哈希和来源见field_provenance.json及split_manifest.json。\n"
        "不得把开发诊断数据直接改作封存测试。\n", encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False))


def render_error(image, annotations, predictions, class_names):
    canvas = image.copy()
    for label, items, color in (("GT", annotations, (255, 255, 0)), ("P", predictions, (255, 0, 255))):
        for item in items:
            x1, y1, x2, y2 = (round(value) for value in item["box_xyxy"])
            cv2.rectangle(canvas, (x1, y1), (min(x2, canvas.shape[1] - 1), min(y2, canvas.shape[0] - 1)), color, 1)
            text = f"{label}:{class_names[item['class_id']]}"
            if label == "P":
                text += f" {item['confidence']:.2f}"
            text_width = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.32, 1)[0][0]
            text_x = max(0, min(x1, canvas.shape[1] - text_width - 1))
            cv2.putText(canvas, text, (text_x, max(12, y1 - 3)), cv2.FONT_HERSHEY_SIMPLEX, 0.32, color, 1)
    return canvas


def evaluate(args):
    classes = load_class_registry()
    names = [entry["name"] for entry in classes]
    if sha256(args.weights) != EXPECTED_WEIGHTS_SHA256:
        raise ValueError("use the frozen model; a new model requires a new evaluation baseline")
    prepared = reviewed_rows(args.dataset, args.split, args.purpose, len(names))
    independence = check_independence(prepared, baseline_fingerprints(), args.purpose)
    if args.output.exists():
        raise FileExistsError(args.output)
    os.environ["YOLO_AUTOINSTALL"] = "False"
    import torch
    from ultralytics import YOLO
    torch.set_num_threads(4)
    model = YOLO(str(args.weights))
    if [model.names[i] for i in range(len(model.names))] != names:
        raise ValueError("model class registry mismatch")
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output / "errors").mkdir()
    rows, cards = [], []
    for index, source in enumerate(prepared):
        label = args.dataset / "labels" / args.split / Path(source["file"]).with_suffix(".txt").name
        if sha256(source["image_path"]) != source["image_sha256"] or sha256(label) != source["label_sha256"]:
            raise ValueError("input changed while evaluating; freeze images and labels first")
        image = read_image(source["image_path"])
        start = time.perf_counter()
        result = model.predict(source=image, imgsz=320, rect=False, conf=0.35, iou=0.70,
                               max_det=300, device="cpu", verbose=False)[0]
        elapsed = (time.perf_counter() - start) * 1000
        predictions = [{"class_id": int(values[5]), "confidence": float(values[4]), "box_xyxy": list(map(float, values[:4]))}
                       for values in result.boxes.data.cpu().tolist()]
        assessment = match_frame(source["annotations"], predictions)
        row = {"file": source["file"], "session_group": source["session_group"], "scene_id": source.get("scene_id", "legacy_unknown"),
               "image_sha256": source["image_sha256"], "label_sha256": source["label_sha256"],
               "annotations": source["annotations"], "predictions": predictions, "assessment": assessment,
               "local_predict_ms": elapsed,
               "groups": {key: source.get(key, "unknown") for key in ("distance_group", "lighting", "occlusion")}}
        rows.append(row)
        if assessment["fp"] or assessment["fn"]:
            preview = f"error_{index:04d}.png"
            image_out = render_error(image, source["annotations"], predictions, names)
            ok, encoded = cv2.imencode(".png", image_out)
            if not ok:
                raise ValueError("cannot encode error preview")
            (args.output / "errors" / preview).write_bytes(encoded.tobytes())
            cards.append(f'<figure><img loading="lazy" src="errors/{preview}"><figcaption>{html.escape(source["file"])}'
                         f' · FP={assessment["fp"]} FN={assessment["fn"]}</figcaption></figure>')
    if sha256(args.weights) != EXPECTED_WEIGHTS_SHA256:
        raise ValueError("model changed while evaluating")
    summary = summarize(rows, names)
    grouped = {}
    for dimension in ("scene_id", "distance_group", "lighting", "occlusion"):
        groups = sorted({row["scene_id"] if dimension == "scene_id" else row["groups"][dimension] for row in rows})
        grouped[dimension] = {str(group): summarize([row for row in rows if (
            row["scene_id"] if dimension == "scene_id" else row["groups"][dimension]) == group], names) for group in groups}
    summary.update({"schema_version": 1, "created_utc": datetime.now(timezone.utc).isoformat(),
        "purpose": args.purpose, "dataset": str(args.dataset), "split": args.split,
        "weights_sha256": sha256(args.weights), "independence": independence, "by_group": grouped,
        "contract": {"imgsz": 320, "rect": False, "conf": 0.35, "nms_iou": 0.70, "matching_iou": 0.50,
                     "max_det": 300, "device": "cpu"},
        "mAP": "NOT_COMPUTED: fixed-threshold diagnostic; no claim of AP",
        "ready_for_robot": False,
        "scope": "legacy regression only" if args.purpose == "legacy_regression" else "new manually reviewed still-image diagnostic",
        "timing_scope": "host predict calls including first-call setup; no camera/transfer/decode; not a board benchmark"})
    write_json(args.output / "summary.json", summary)
    with (args.output / "diagnostics.jsonl").open("x", encoding="utf-8") as stream:
        for row in rows:
            stream.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + "\n")
    heading = "旧数据回归" if args.purpose == "legacy_regression" else "新场景固定阈值诊断"
    table = ''.join(f'<tr><td>{html.escape(name)}</td><td>{entry["gt"]}</td><td>{entry["tp"]}</td>'
                    f'<td>{entry["fp"]}</td><td>{entry["fn"]}</td><td>{entry["precision"]}</td><td>{entry["recall"]}</td></tr>'
                    for name, entry in summary["per_class"].items())
    (args.output / "index.html").write_text('<!doctype html><meta charset="utf-8"><title>固定模型评估</title>'
        '<style>body{font:16px sans-serif;margin:24px}td,th{padding:8px;border:1px solid #bbb}'
        'table{border-collapse:collapse}main{display:flex;flex-wrap:wrap}figure{max-width:640px}img{max-width:100%}</style>'
        f'<h1>{heading}</h1><p>图片{len(rows)} · TP {summary["tp"]} · FP {summary["fp"]} · FN {summary["fn"]}。'
        '未计算mAP或视频每分钟误报。对手机器人未训练；缺真值类别不评估召回率。</p>'
        '<table><tr><th>类别</th><th>GT</th><th>TP</th><th>FP</th><th>FN</th><th>Precision</th><th>Recall</th></tr>'
        + table + '</table><h2>错误原图对照：青色真值、紫色预测</h2><main>' + ''.join(cards) + '</main>', encoding="utf-8")
    print(json.dumps({key: summary[key] for key in ("purpose", "images", "tp", "fp", "fn", "error_images", "per_class")}, ensure_ascii=False, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    review = commands.add_parser("prepare-review", help="extract a camera recording into prediction-free manual review")
    review.add_argument("--session", type=Path, required=True)
    review.add_argument("--scene", required=True)
    review.add_argument("--interval", type=float, default=2.0)
    export = commands.add_parser("export-review", help="export complete manual labels with field-specific provenance")
    export.add_argument("--decisions", type=Path, required=True)
    run = commands.add_parser("evaluate", help="evaluate complete manually reviewed labels")
    run.add_argument("--dataset", type=Path, required=True)
    run.add_argument("--split", choices=("train", "val", "test", "unassigned"), default="unassigned")
    run.add_argument("--weights", type=Path, default=DEFAULT_WEIGHTS)
    for command in (review, export, run):
        command.add_argument("--purpose", choices=PURPOSES, required=True)
        command.add_argument("--output", type=Path, required=True, help="new directory")
    args = parser.parse_args()
    args.output = args.output.resolve()
    if args.command == "prepare-review":
        if not math.isfinite(args.interval) or args.interval <= 0 or not re.fullmatch(r"[A-Za-z0-9_-]+", args.scene):
            parser.error("positive interval and safe scene ID required")
        args.session = args.session.resolve()
        prepare_review(args)
    elif args.command == "export-review":
        args.decisions = args.decisions.resolve()
        export_review(args)
    else:
        args.dataset = args.dataset.resolve()
        args.weights = args.weights.resolve()
        evaluate(args)


if __name__ == "__main__":
    main()
