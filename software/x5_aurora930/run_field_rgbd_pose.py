"""Replay one synchronized Aurora RGB/Depth pair for 3 m field localization."""

import argparse
from pathlib import Path
import json
import re
import sys

import cv2
import numpy as np

from field_rgbd_pose import Calibration, NORMALS, PoseUnavailable, estimate_pose


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def scope_pair(session, index):
    matches = list((session / "Rgb").glob(f"Rgb_{index}_*.jpg"))
    if len(matches) != 1:
        raise ValueError("expected one Scope RGB frame with the requested index")
    match = re.fullmatch(r"Rgb_\d+_(\d+)\.jpg", matches[0].name)
    if not match:
        raise ValueError("unexpected Scope frame name")
    depth = session / "Depth" / f"Depth_{index}_{match[1]}.png"
    if not depth.is_file():
        raise ValueError("no original Depth PNG with the same frame index and timestamp")
    return matches[0], depth


def read_image(path, mode):
    image = cv2.imdecode(np.fromfile(path, dtype=np.uint8), mode)
    if image is None:
        raise ValueError(f"cannot decode {path}")
    return image


def label_overlay(img, edges):
    view = img.copy()
    for edge, color in zip(edges, ((0, 255, 255), (80, 230, 50))):
        p1, p2 = (tuple(map(int, point)) for point in edge["pixels"])
        cv2.line(view, p1, p2, color, 2)
        cv2.putText(view, edge["side"], p1, cv2.FONT_HERSHEY_SIMPLEX, .5, color, 2)
    return view


def select_edges(rgb, sides, levels):
    window = "RGB field pose - click fence edges"
    points = []

    def mouse(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and len(points) < 4:
            points.append([x, y])
        elif event == cv2.EVENT_RBUTTONDOWN and points:
            points.pop()

    def edges_from_points():
        return [dict(side=sides[i], level=levels[i], pixels=points[2*i:2*i+2])
                for i in range(len(points)//2)]

    cv2.namedWindow(window, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(window, mouse)
    try:
        while True:
            view = label_overlay(rgb, edges_from_points())
            for x, y in points:
                cv2.circle(view, (x, y), 4, (255, 255, 255), -1)
            text = "Enter: solve / right click: undo / Esc: cancel"
            if len(points) < 4:
                edge = len(points)//2
                text = f"Click {sides[edge]} inner face {levels[edge]} endpoint {len(points)%2+1}"
            cv2.rectangle(view, (0, 0), (view.shape[1]-1, 25), (0, 0, 0), -1)
            cv2.putText(view, text, (7, 18), cv2.FONT_HERSHEY_SIMPLEX, .49, (255, 255, 255), 1)
            cv2.imshow(window, view)
            key = cv2.waitKey(30) & 255
            if key in (10, 13) and len(points) == 4:
                return edges_from_points()
            if key == 27 or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                raise PoseUnavailable("selection cancelled")
    finally:
        cv2.destroyWindow(window)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    frame = parser.add_mutually_exclusive_group(required=True)
    frame.add_argument("--scope-session", type=Path)
    frame.add_argument("--rgb", type=Path)
    parser.add_argument("--frame", type=int)
    parser.add_argument("--depth", type=Path)
    parser.add_argument("--calibration", type=Path, required=True)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--edges", type=Path, help="JSON array of two annotated fence edges")
    source.add_argument("--select", nargs=2, choices=NORMALS, metavar=("SIDE_A", "SIDE_B"))
    parser.add_argument("--levels", choices=("bottom", "top"), nargs=2, default=("bottom", "bottom"))
    parser.add_argument("--floor-roi", nargs=4, type=int, metavar=("X0", "Y0", "X1", "Y1"))
    parser.add_argument("--camera-height-m", type=float, default=.300)
    parser.add_argument("--field-size-m", type=float, default=3.0)
    parser.add_argument("--fence-height-m", type=float, default=.015)
    parser.add_argument("--output", type=Path, required=True, help="new result directory")
    args = parser.parse_args()
    if args.scope_session is not None:
        if args.frame is None or args.frame < 0 or args.depth is not None:
            parser.error("--scope-session requires --frame and supplies both images")
    elif args.depth is None or args.frame is not None:
        parser.error("--rgb requires --depth from the same exposure")
    args.output.mkdir(parents=True, exist_ok=False)

    result = {"valid": False}
    try:
        rgb_path, depth_path = scope_pair(args.scope_session, args.frame) if args.scope_session else (args.rgb, args.depth)
        config = read_json(args.calibration)
        rgb_cal = Calibration.from_dict(config["rgb"])
        depth_cal = Calibration.from_dict(config["depth"])
        extrinsic = config["depth_to_rgb"]
        rgb = read_image(rgb_path, cv2.IMREAD_COLOR)
        depth = read_image(depth_path, cv2.IMREAD_UNCHANGED)
        if rgb.shape[:2] != (rgb_cal.height, rgb_cal.width):
            raise ValueError("RGB dimensions do not match calibration")
        edges = read_json(args.edges) if args.edges else select_edges(rgb, args.select, args.levels)
        (args.output/"edges.json").write_text(json.dumps(edges, indent=2), encoding="utf8")
        overlay = label_overlay(rgb, edges)
        encoded, image = cv2.imencode(".jpg", overlay)
        if encoded:
            (args.output/"selected_edges.jpg").write_bytes(image.tobytes())
        result.update(estimate_pose(depth, depth_cal, rgb_cal, edges,
                                    field_size_m=args.field_size_m, fence_height_m=args.fence_height_m,
                                    camera_height_m=args.camera_height_m, floor_roi=args.floor_roi,
                                    depth_to_rgb_rotation=extrinsic["rotation"],
                                    depth_to_rgb_translation_m=extrinsic["translation_m"]))
        result.update(rgb_source=str(rgb_path), depth_source=str(depth_path))
    except (ValueError, TypeError, KeyError, OSError, cv2.error) as error:
        result["reason"] = str(error)
    (args.output/"pose.json").write_text(json.dumps(result, indent=2), encoding="utf8")
    print(json.dumps(result, indent=2))
    return 0 if result["valid"] else 1


if __name__ == "__main__":
    sys.exit(main())
