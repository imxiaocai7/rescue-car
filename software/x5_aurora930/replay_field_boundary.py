"""Run the field wall detector on RGB photographs or an Aurora Scope RGB-D session."""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from field_boundary_rgbd import FieldHistory, detect_field, draw_field, wall_bottom_segments
from run_field_rgbd_pose import read_image, scope_pair
from field_rgbd_pose import Calibration, calibrated_transform


def compare_lines(reference, predicted, image_scale):
    """Match visible segments by shared x span and vertical pixel error."""
    candidates = []
    targets = []
    covered_span, labeled_span = 0., 0.
    for ref_index, edge in enumerate(reference):
        target = np.asarray(edge, dtype=float) * image_scale
        target = target[np.argsort(target[:, 0])]
        width = target[1, 0] - target[0, 0]
        if width <= 0:
            continue
        targets.append(target)
        samples = np.linspace(target[0, 0], target[1, 0], 101)
        target_y = np.interp(samples, target[:, 0], target[:, 1])
        covered = np.zeros(len(samples), dtype=bool)
        for pred_index, pixels in enumerate(predicted):
            line = np.asarray(pixels, dtype=float)
            line = line[np.argsort(line[:, 0])]
            valid = (samples >= line[0, 0]) & (samples <= line[1, 0])
            covered |= valid & (abs(np.interp(samples, line[:, 0], line[:, 1]) - target_y) <= 6)
            left = max(target[0, 0], line[0, 0])
            right = min(target[1, 0], line[1, 0])
            fraction = (right - left) / width
            if fraction < .5:
                continue
            x = np.linspace(left, right, 21)
            error = abs(np.interp(x, target[:, 0], target[:, 1]) -
                        np.interp(x, line[:, 0], line[:, 1])).mean()
            if error <= 6:
                candidates.append((error, -fraction, ref_index, pred_index))
        labeled_span += width
        covered_span += width * covered.mean()
    matches = []
    used_refs, used_predictions = set(), set()
    for error, neg_fraction, ref_index, pred_index in sorted(candidates):
        if ref_index in used_refs or pred_index in used_predictions:
            continue
        used_refs.add(ref_index)
        used_predictions.add(pred_index)
        matches.append({"reference": ref_index, "prediction": pred_index,
                        "mean_error_px": round(float(error), 2),
                        "visible_overlap": round(float(-neg_fraction), 3)})
    unmatched = []
    for index, pixels in enumerate(predicted):
        if index in used_predictions:
            continue
        line = np.asarray(pixels, dtype=float)
        line = line[np.argsort(line[:, 0])]
        x = np.linspace(line[0, 0], line[1, 0], 51)
        y = np.interp(x, line[:, 0], line[:, 1])
        on_reference = np.zeros(len(x), dtype=bool)
        for target in targets:
            on_reference |= ((x >= target[0, 0]) & (x <= target[1, 0]) &
                             (abs(y - np.interp(x, target[:, 0], target[:, 1])) <= 6))
        fraction = float(on_reference.mean())
        unmatched.append({"prediction": index, "on_reference_fraction": round(fraction, 3),
                          "kind": "fragment_on_reference" if fraction >= .70 else "needs_review"})
    return {"reference_count": len(reference), "matched": len(matches),
            "missed": len(reference) - len(matches),
            "unmatched_predictions": len(unmatched), "matches": matches, "unmatched": unmatched,
            "labeled_span_px": round(float(labeled_span), 1),
            "covered_span_px": round(float(covered_span), 1)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--rgb", nargs="+", type=Path)
    source.add_argument("--review-set", type=Path, help="RGB sample manifest with optional line references")
    source.add_argument("--scope-session", type=Path)
    parser.add_argument("--frame", nargs="+", type=int)
    parser.add_argument("--calibration", type=Path)
    parser.add_argument("--stationary", action="store_true")
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    calibration = None
    samples = None
    if args.scope_session:
        if not args.frame or not args.calibration:
            parser.error("Scope replay requires --frame and --calibration")
        cfg = json.loads(args.calibration.read_text(encoding="utf-8"))
        transform = cfg["depth_to_rgb"]
        calibration = (Calibration.from_dict(cfg["depth"]), Calibration.from_dict(cfg["rgb"]),
                       *calibrated_transform(transform["rotation"], transform["translation_m"]))
        frames = [scope_pair(args.scope_session, index) for index in args.frame]
    elif args.review_set:
        samples = json.loads(args.review_set.read_text(encoding="utf-8-sig"))["samples"]
        repo = Path(__file__).resolve().parents[2]
        frames = [(repo / sample["image"], None) for sample in samples]
    else:
        frames = [(path, None) for path in args.rgb]
    history = FieldHistory() if args.stationary else None
    args.output.mkdir(parents=True, exist_ok=True)
    reviews = []
    for index, (rgb_path, depth_path) in enumerate(frames):
        image = read_image(rgb_path, cv2.IMREAD_COLOR)
        original_height, original_width = image.shape[:2]
        depth = read_image(depth_path, cv2.IMREAD_UNCHANGED) if depth_path else None
        if depth is None and image.shape[1] > 640:
            image = cv2.resize(image, (640, round(image.shape[0] * 640 / image.shape[1])),
                               interpolation=cv2.INTER_AREA)
        result = detect_field(image, depth, calibration)
        if samples is not None:
            scale = [image.shape[1] / original_width, image.shape[0] / original_height]
            sample = samples[index]
            review = {"id": sample["id"], "scene_group": sample["scene_group"]}
            candidates = result["rgb_candidates"]
            if "upper_reference" in sample:
                review["upper"] = compare_lines(sample["upper_reference"],
                                                [edge["pixels"] for edge in candidates], scale)
            if "lower_reference" in sample:
                review["lower"] = compare_lines(sample["lower_reference"],
                                                [part for edge in candidates
                                                 for part in wall_bottom_segments(edge)], scale)
            result["review"] = review
            reviews.append(review)
        if history:
            history.update(result)
        output = args.output / f"{index:03d}_{rgb_path.stem}"
        output.with_suffix(".json").write_text(
            json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
        ok, encoded = cv2.imencode(".jpg", draw_field(image, result))
        if not ok:
            raise ValueError(f"cannot encode overlay for {rgb_path}")
        output.with_suffix(".jpg").write_bytes(encoded.tobytes())
        print(f"{rgb_path.name}: depth={result['depth_status']}; "
              f"walls={len(result['walls'])}; RGB candidates={len(result['rgb_candidates'])}")
    if samples is not None:
        totals = {}
        for part in ("upper", "lower"):
            fields = ("reference_count", "matched", "missed", "unmatched_predictions")
            totals[part] = {key: sum(item[part][key] for item in reviews if part in item) for key in fields}
            labeled = sum(item[part]["labeled_span_px"] for item in reviews if part in item)
            covered = sum(item[part]["covered_span_px"] for item in reviews if part in item)
            totals[part]["coverage_pct"] = round(100 * covered / labeled, 1) if labeled else None
            print(f"{part}: {totals[part]}")
        (args.output / "review_summary.json").write_text(
            json.dumps({"totals": totals, "frames": reviews}, ensure_ascii=False, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
