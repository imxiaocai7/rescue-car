"""Replay a depth frame to measure wall distances and optional field pose."""

import argparse
import json
import math
from pathlib import Path

import cv2

from field_depth_localization import load_depth_calibration, localize_depth_frame
from field_rgbd_pose import NORMALS
from run_field_rgbd_pose import read_image, scope_pair


def side_assignment(value):
    side, separator, index = value.partition("=")
    if not separator or side not in NORMALS or not index.isdecimal():
        raise argparse.ArgumentTypeError("expected x_min=ID, x_max=ID, y_min=ID or y_max=ID")
    return side, int(index)


def draw_overlay(image, walls, assignments):
    overlay = image.copy()
    height, width = image.shape[:2]
    side_names = {wall_id: side for side, wall_id in assignments.items()}
    for wall in walls:
        if wall["pixels"] is None:
            continue
        a, b = map(tuple, wall["pixels"])
        visible, a, b = cv2.clipLine((0, 0, width, height), a, b)
        if not visible:
            continue
        label = f"#{wall['id']} {wall['distance_m']:.3f} m"
        if wall["id"] in side_names:
            label += f" {side_names[wall['id']]}"
        x = min(a[0], b[0], max(0, width - 155))
        y = max(16, min(a[1], b[1]) - 7)
        cv2.line(overlay, a, b, (35, 220, 255), 2, cv2.LINE_AA)
        cv2.putText(overlay, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX,
                    .48, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(overlay, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX,
                    .48, (35, 220, 255), 1, cv2.LINE_AA)
    return overlay


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--scope-session", type=Path)
    source.add_argument("--depth", type=Path, help="original uint16 depth PNG, Z in mm")
    parser.add_argument("--frame", type=int)
    parser.add_argument("--rgb", type=Path, help="optional synchronized RGB for the overlay with --depth")
    parser.add_argument("--calibration", type=Path, required=True)
    parser.add_argument("--camera-height-mm", type=float, default=300,
                        help="measured RGB optical centre height; default for the bench sample")
    parser.add_argument("--wall-height-mm", type=float, default=15,
                        help="measured wall height; 60 is the bench sample, not a rule dimension")
    parser.add_argument("--inner-size-mm", type=float, nargs=2, default=(3000, 3000),
                        metavar=("X", "Y"), help="distances between opposite inside wall faces")
    parser.add_argument("--floor-roi", nargs=4, type=int, metavar=("X0", "Y0", "X1", "Y1"))
    association = parser.add_mutually_exclusive_group()
    association.add_argument("--wall", type=side_assignment, action="append", default=[],
                             metavar="SIDE=ID", help="identify an observed wall using its ID in the overlay")
    association.add_argument("--prior", type=float, nargs=3, metavar=("X_M", "Y_M", "YAW_DEG"),
                             help="trusted approximate camera pose for offline wall association")
    parser.add_argument("--prior-distance-gate-mm", type=float, default=120)
    parser.add_argument("--prior-heading-gate-deg", type=float, default=12)
    parser.add_argument("--output", type=Path, required=True, help="new result directory")
    args = parser.parse_args()
    if args.scope_session and (args.frame is None or args.frame < 0 or args.rgb):
        parser.error("--scope-session supplies both images and requires one nonnegative --frame")
    if args.depth and args.frame is not None:
        parser.error("--frame is only used with --scope-session")
    assignments = dict(args.wall)
    if len(assignments) != len(args.wall) or len(set(assignments.values())) != len(assignments):
        parser.error("assign each map side and detected wall ID at most once")
    size = [dimension / 1000 for dimension in args.inner_size_mm]
    if any(not math.isfinite(dimension) or dimension <= 0 for dimension in size):
        parser.error("--inner-size-mm requires two positive finite lengths")
    if (not math.isfinite(args.camera_height_mm) or not 0 < args.wall_height_mm < 100 or
            args.camera_height_mm <= args.wall_height_mm):
        parser.error("require a measured wall height below 100 mm and camera above the wall")
    try:
        args.output.mkdir(parents=True, exist_ok=False)
    except OSError as error:
        parser.error(f"cannot create result directory: {error}")

    unavailable = {"status": "unavailable", "valid": False, "camera_xy_m": [None, None],
                   "yaw_deg_ccw_from_field_x": None, "assignments": assignments}
    result = {"inner_size_m": size, "wall_height_mm": args.wall_height_mm, "walls": [],
              "field_pose": unavailable}
    try:
        calibration = load_depth_calibration(args.calibration)
        rgb_cal = calibration[1]
        rgb_path, depth_path = (scope_pair(args.scope_session, args.frame) if args.scope_session
                                else (args.rgb, args.depth))
        depth = read_image(depth_path, cv2.IMREAD_UNCHANGED)
        rgb = read_image(rgb_path, cv2.IMREAD_COLOR) if rgb_path else None
        if rgb is not None and rgb.shape[:2] != (rgb_cal.height, rgb_cal.width):
            raise ValueError("RGB dimensions do not match calibration")
        result.update(depth_source=str(depth_path), rgb_source=str(rgb_path) if rgb_path else None)
        result.update(localize_depth_frame(
            depth, calibration, camera_height_m=args.camera_height_mm / 1000,
            wall_height_m=args.wall_height_mm / 1000, size_m=size, floor_roi=args.floor_roi,
            assignments=assignments, prior=args.prior, distance_gate_m=args.prior_distance_gate_mm / 1000,
            heading_gate_deg=args.prior_heading_gate_deg))
        assignments = result["field_pose"]["assignments"]
        if rgb is not None:
            ok, image = cv2.imencode(".jpg", draw_overlay(rgb, result["walls"], assignments))
            if not ok:
                raise ValueError("could not encode wall overlay")
            (args.output / "overlay.jpg").write_bytes(image.tobytes())
    except (ValueError, KeyError, TypeError, OSError, cv2.error) as error:
        result["field_pose"] = {**unavailable, "reason": str(error)}
    (args.output / "depth_localization.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 1 if result["field_pose"]["status"] == "unavailable" or not result["walls"] else 0


if __name__ == "__main__":
    raise SystemExit(main())
