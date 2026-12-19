"""Replay the live wall-position estimator on a recorded RGB-D session."""

import argparse
from collections import Counter
import json
from pathlib import Path

import cv2
import numpy as np

from field_rgbd_pose import Calibration
from field_rgbd_runtime import FieldRGBDDetector
from live_field_pose import LiveFieldPose


def replay(session, output, model, geometry_cache=None):
    output.mkdir(parents=True, exist_ok=True)
    calibration = Calibration.from_dict(json.loads(
        (session / "calibration.json").read_text(encoding="utf-8"))["rgb"])
    split = json.loads((model.parent / "split.json").read_text(encoding="utf-8"))
    validation = {Path(name).name for name in split["val"]}
    cache = geometry_cache or output / "geometry.jsonl"
    if geometry_cache is not None and not cache.is_file():
        raise FileNotFoundError(cache)
    if not cache.exists():
        detector = FieldRGBDDetector(model)
        temporary = cache.with_suffix(".tmp")
        with temporary.open("w", encoding="utf-8") as stream:
            for path in sorted((session / "rgb").glob("*.png")):
                image = cv2.imread(str(path))
                depth = cv2.imread(str(session / "depth_aligned" / path.name), cv2.IMREAD_UNCHANGED)
                if image is None or depth is None or depth.dtype != np.uint16:
                    raise ValueError(f"Missing or invalid synchronized pair: {path.name}")
                stream.write(json.dumps({"frame": path.name, "geometry": detector.detect(image, depth)}) + "\n")
        temporary.replace(cache)
    groups = {"all": Counter(), "validation": Counter()}
    tracker = LiveFieldPose()
    with cache.open(encoding="utf-8") as stream, (output / "poses.jsonl").open("w", encoding="utf-8") as report:
        for row in map(json.loads, stream):
            name = row["frame"]
            depth = cv2.imread(str(session / "depth_aligned" / name), cv2.IMREAD_UNCHANGED)
            walls = tracker.measure_walls(depth, calibration, row["geometry"])
            tracked = tracker.update_from_walls(walls)
            standalone = LiveFieldPose().update_from_walls(walls)
            row.update(walls=walls, tracked=tracked, standalone=standalone)
            report.write(json.dumps(row, ensure_ascii=False) + "\n")
            for group, counts in groups.items():
                if group == "validation" and name not in validation:
                    continue
                counts["frames"] += 1
                counts["frames_with_wall_bands"] += bool(row["geometry"]["wall_top"] and row["geometry"]["wall_bottom"])
                counts["frames_with_measured_walls"] += bool(walls)
                counts["frames_with_multiple_walls"] += len(walls) >= 2
                for key, pose in (("tracked", tracked), ("standalone", standalone)):
                    counts[f"{key}_{pose.get('status', 'unavailable')}"] += 1
    summary = {group: dict(counts) for group, counts in groups.items()}
    (output / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session", type=Path, required=True)
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--geometry-cache", type=Path)
    args = parser.parse_args()
    replay(args.session, args.output, args.model, args.geometry_cache)
