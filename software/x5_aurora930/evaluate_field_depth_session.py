"""Measure wall-distance and pose repeatability in a stationary Scope recording."""

import argparse
from collections import Counter
import json
import math
from pathlib import Path

import cv2
import numpy as np

from field_depth_localization import (
    associate_walls_with_prior, load_depth_calibration, localize_depth_frame,
)
from field_rgbd_pose import NORMALS, PoseUnavailable
from run_field_rgbd_pose import read_image, scope_pair


def unavailable(frame, status, reason):
    return {**frame, "status": status, "reason": str(reason)}


def analyze_frame(session, index, calibration, settings):
    frame = {"frame": index, "paired": False}
    try:
        _, depth_path = scope_pair(session, index)
    except (OSError, ValueError) as error:
        return unavailable(frame, "missing_pair", error)
    frame.update(paired=True, timestamp_ms=int(depth_path.stem.rsplit("_", 1)[1]))
    try:
        depth = read_image(depth_path, cv2.IMREAD_UNCHANGED)
        result = localize_depth_frame(depth, calibration, **settings)
    except PoseUnavailable as error:
        return unavailable(frame, "unavailable", error)
    except (ValueError, OSError, cv2.error) as error:
        return unavailable(frame, "invalid_frame", error)

    pose = result["field_pose"]
    distances = {}
    if pose["status"] in ("full", "partial"):
        measured = {wall["id"]: wall["distance_m"] for wall in result["walls"]}
        distances = {side: measured[index] for side, index in pose["assignments"].items()}
    return {**frame, **result, "status": pose["status"], "reason": pose.get("reason"),
            "accepted_wall_distance_m": distances}


def wrap_angle(angle):
    return (angle + 180) % 360 - 180


def summarize(values, frame_numbers, *, truth=None, angle_anchor=None):
    is_angle = angle_anchor is not None
    samples = [(i, value) for i, value in enumerate(values) if value is not None]
    result = {"valid_frames": len(samples), "valid_fraction": len(samples) / len(values)}
    if not samples:
        return result

    def difference(a, b):
        return wrap_angle(a - b) if is_angle else a - b

    data = np.array([value for _, value in samples])
    if is_angle:
        data = angle_anchor + wrap_angle(data - angle_anchor)
    median = float(np.median(data))
    result["median"] = wrap_angle(median) if is_angle else median
    result["p95_abs_deviation_from_median"] = float(np.percentile(abs(data - median), 95))
    steps = [(abs(difference(b, a)), i) for i, (a, b) in enumerate(zip(values, values[1:]))
             if a is not None and b is not None]
    if steps:
        step, index = max(steps, key=lambda item: item[0])
        result["max_adjacent_step"] = {"value": step, "from_frame": frame_numbers[index],
                                       "to_frame": frame_numbers[index + 1]}
    if truth is not None:
        errors = difference(data, truth)
        worst = int(np.argmax(abs(errors)))
        result["truth"] = truth
        result["error"] = {"median_signed": float(np.median(errors)),
                           "p95_absolute": float(np.percentile(abs(errors), 95)),
                           "max_absolute": float(abs(errors[worst])),
                           "worst_frame": frame_numbers[samples[worst][0]]}
    return result


def build_summary(frames, size, truth, prior):
    frame_numbers = [row["frame"] for row in frames]
    counts = Counter(row["status"] for row in frames)
    reasons = Counter(row["reason"] for row in frames if row.get("reason"))
    ambiguous = Counter(side for row in frames
                        for side in row.get("association", {}).get("ambiguous_sides", []))
    axes, walls = {}, {}
    for i, axis in enumerate(("x", "y")):
        measured = [row.get("field_pose", {}).get("camera_xy_m", (None, None))[i] for row in frames]
        values = [value * 1000 if value is not None else None for value in measured]
        axes[axis] = summarize(values, frame_numbers, truth=None if truth is None else truth[i] * 1000)
    yaw = [row.get("field_pose", {}).get("yaw_deg_ccw_from_field_x") for row in frames]
    axes["yaw"] = summarize(yaw, frame_numbers, truth=None if truth is None else truth[2],
                            angle_anchor=prior[2])
    for side, normal in NORMALS.items():
        values = [row.get("accepted_wall_distance_m", {}).get(side) for row in frames]
        axis = 0 if normal[0] else 1
        expected = None if truth is None else 1000 * (
            truth[axis] if normal[axis] > 0 else size[axis] - truth[axis])
        walls[side] = summarize([value * 1000 if value is not None else None for value in values],
                                frame_numbers, truth=expected)
    return {"requested_frames": len(frames), "paired_frames": sum(row["paired"] for row in frames),
            "full_pose_fraction": counts["full"] / len(frames), "status_counts": dict(counts),
            "reason_counts": dict(reasons), "ambiguous_side_counts": dict(ambiguous),
            "pose_axes_mm_and_deg": axes, "wall_distances_mm": walls}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scope-session", type=Path, required=True, help="one fixed-camera session")
    parser.add_argument("--frames", nargs=2, type=int, required=True, metavar=("FIRST", "LAST"),
                        help="inclusive frame-number range")
    parser.add_argument("--calibration", type=Path, required=True)
    parser.add_argument("--camera-height-mm", type=float, required=True)
    parser.add_argument("--wall-height-mm", type=float, required=True)
    parser.add_argument("--inner-size-mm", nargs=2, type=float, default=(3000, 3000), metavar=("X", "Y"))
    parser.add_argument("--prior", nargs=3, type=float, required=True, metavar=("X_M", "Y_M", "YAW_DEG"),
                        help="known approximate pose, used for wall association")
    parser.add_argument("--truth", nargs=3, type=float, metavar=("X_M", "Y_M", "YAW_DEG"),
                        help="independently measured pose, used only for error statistics")
    parser.add_argument("--floor-roi", nargs=4, type=int, metavar=("X0", "Y0", "X1", "Y1"))
    parser.add_argument("--output", type=Path, required=True, help="new JSON report file")
    args = parser.parse_args()
    start, end = args.frames
    size = [value / 1000 for value in args.inner_size_mm]
    height = args.camera_height_mm / 1000
    wall_height = args.wall_height_mm / 1000
    if not 0 <= start <= end:
        parser.error("--frames must be an ascending nonnegative range")
    if not (math.isfinite(height) and 0 < wall_height < .100 and height > wall_height):
        parser.error("require measured wall height below 100 mm and camera above the wall")
    if not (args.scope_session / "Rgb").is_dir() or not (args.scope_session / "Depth").is_dir():
        parser.error("--scope-session must contain the Rgb and Depth directories")
    try:
        calibration = load_depth_calibration(args.calibration)
        associate_walls_with_prior([], args.prior, size_m=size)
        if args.truth is not None and (not all(math.isfinite(value) for value in args.truth) or
                                       not all(0 <= pos <= bound for pos, bound in zip(args.truth[:2], size))):
            raise ValueError("truth must be finite and inside the mapped field")
    except (ValueError, KeyError, TypeError, OSError, cv2.error) as error:
        parser.error(str(error))
    if args.output.exists():
        parser.error("--output already exists")

    settings = dict(camera_height_m=height, wall_height_m=wall_height, size_m=size,
                    floor_roi=args.floor_roi, prior=args.prior)
    cv2.setNumThreads(2)
    frames = [analyze_frame(args.scope_session, i, calibration, settings) for i in range(start, end + 1)]
    summary = build_summary(frames, size, args.truth, args.prior)
    report = {"session": str(args.scope_session), "calibration": str(args.calibration),
              "settings": settings, "truth_xy_yaw": args.truth, "summary": summary, "frames": frames}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(report, stream, ensure_ascii=False, indent=2)
        stream.write("\n")
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0 if any(summary["pose_axes_mm_and_deg"][axis]["valid_frames"] for axis in ("x", "y")) else 1


if __name__ == "__main__":
    raise SystemExit(main())
