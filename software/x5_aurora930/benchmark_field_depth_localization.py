"""Run repeatable, offline depth localization scenarios with known geometry."""

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path

import cv2
import numpy as np

from field_depth_localization import associate_walls_with_prior, observe_depth_walls, solve_field_constraints
from field_rgbd_pose import Calibration, NORMALS, PoseUnavailable


INTRINSICS = dict(width=640, height=400, fx=414, fy=414, cx=320, cy=200)


@dataclass(frozen=True)
class Scene:
    name: str
    camera_xyz: tuple
    yaw_deg: float
    pitch_deg: float
    height_m: float
    expected_sides: tuple = ()
    size_m: tuple = (3., 3.)
    boxes: tuple = ()
    missing: float = .03
    noise_mm: float = 1.5
    no_depth: bool = False
    prior_yaw_offset: float = 5.
    ambiguous_sides: tuple = ()


def calibration():
    camera = Calibration.from_dict(INTRINSICS)
    angle = math.radians(2)
    c, s = math.cos(angle), math.sin(angle)
    return camera, camera, np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]), np.array([.028, .004, .002])


def scenes():
    # Explicitly declare the wall IDs the scene is designed to expose.
    return (
        Scene("corner_1_low_wall", (.64, 2.35, .17), 135, 10, .040, ("x_min", "y_max")),
        Scene("corner_2_high_wall", (2.35, 2.40, .18), 45, 12, .085, ("x_max", "y_max")),
        Scene("corner_3_noisy_depth", (.67, .59, .17), -135, 14, .060,
              ("x_min", "y_min"), missing=.25, noise_mm=6),
        Scene("corner_4_measured_inner_size", (2.31, .57, .17), -45, 10, .075,
              ("x_max", "y_min"), size_m=(2.95, 2.98)),
        Scene("near_one_wall", (2.45, 1.50, .19), -8, 12, .060, ("x_max",)),
        Scene("near_15mm_wall", (2.40, 1.50, .219), 0, 10, .015, ("x_max",),
              missing=.08, noise_mm=2),
        Scene("oblique_one_wall", (2.03, 1.55, .18), 28, 9, .060, ("x_max",)),
        Scene("far_low_wall", (.63, 1.52, .18), 0, 2, .040, ("x_max",), missing=.12, noise_mm=4),
        Scene("wall_partly_occluded", (1.67, 1.53, .17), 0, 10, .060, ("x_max",),
              boxes=(((2.05, 1.42, 0), (2.19, 1.64, .14)),)),
        Scene("outer_wall_and_close_divider", (1.67, 1.53, .17), 0, 10, .060, ("x_max",),
              boxes=(((2.92, 1.08, 0), (2.94, 1.65, .060)),),
              ambiguous_sides=("x_max",)),
        Scene("inconsistent_prior_heading", (2.45, 1.50, .19), -8, 12, .060, ("x_max",),
              prior_yaw_offset=35),
        Scene("only_inside_divider", (1.67, 1.53, .17), 0, 10, .060,
              boxes=(((2.30, 1.0, 0), (2.32, 2.0, .060)),)),
        Scene("ordinary_floor_no_walls", (1.50, 1.50, .17), 0, 9, .060),
        Scene("empty_depth", (2.36, .57, .17), -45, 10, .075, no_depth=True),
        Scene("pitch_outside_limit", (2.36, .57, .17), -45, 33, .075, ("x_max", "y_min")),
    )


def intersection(numerator, denominator):
    return np.divide(numerator, denominator, out=np.full_like(denominator, np.inf),
                     where=abs(denominator) > 1e-8)


def render_depth(scene, camera, rotation, translation, seed):
    """Trace optical Z for the ground, exterior faces and opaque boxes."""
    yaw, pitch = np.radians([scene.yaw_deg, scene.pitch_deg])
    c, s = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    world_from_rgb = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ np.array(
        [[0, -sp, cp], [-1, 0, 0], [0, -cp, -sp]])
    origin = np.asarray(scene.camera_xyz) + world_from_rgb @ translation
    y, x = np.indices((camera.height, camera.width))
    rays = camera.rays(np.column_stack((x.ravel(), y.ravel()))) @ (world_from_rgb @ rotation).T
    rays = rays.reshape(camera.height, camera.width, 3)
    floor = intersection(-origin[2], rays[:, :, 2])
    depth = np.where(floor > 0, floor, np.inf)
    for side in scene.expected_sides:
        axis = 0 if side.startswith("x") else 1
        wall = scene.size_m[axis] if side.endswith("max") else 0.
        distance = intersection(wall - origin[axis], rays[:, :, axis])
        hit = origin + np.where(np.isfinite(distance), distance, 0)[..., None] * rays
        visible = ((distance > 0) & (hit[:, :, 2] >= 0) & (hit[:, :, 2] <= scene.height_m) &
                   (hit[:, :, 1 - axis] >= 0) & (hit[:, :, 1 - axis] <= scene.size_m[1 - axis]))
        depth = np.minimum(depth, np.where(visible, distance, np.inf))
    for lower, upper in scene.boxes:
        hit = box_depth(origin, rays, np.asarray(lower), np.asarray(upper))
        depth = np.minimum(depth, hit)
    if scene.no_depth:
        return np.zeros_like(depth, dtype=np.uint16)
    rng = np.random.default_rng(seed)
    depth += rng.normal(0, scene.noise_mm / 1000, depth.shape)
    valid = (depth >= .150) & (depth <= 3.) & (rng.random(depth.shape) >= scene.missing)
    return np.rint(np.where(valid, depth, 0) * 1000).astype(np.uint16)


def box_depth(origin, rays, lower, upper):
    parallel = abs(rays) < 1e-8
    miss = np.any(parallel & ((origin < lower) | (origin > upper)), axis=2)
    safe = np.where(parallel, 1, rays)
    a, b = (lower - origin) / safe, (upper - origin) / safe
    near = np.max(np.where(parallel, -np.inf, np.minimum(a, b)), axis=2)
    far = np.min(np.where(parallel, np.inf, np.maximum(a, b)), axis=2)
    return np.where(~miss & (near > 0) & (far >= near), near, np.inf)


def oracle_assignments(scene, walls):
    """Known pose labels candidates for scoring only, outside the localization code."""
    yaw = math.radians(scene.yaw_deg)
    c, s = math.cos(yaw), math.sin(yaw)
    world_from_local = np.array([[c, -s], [s, c]])
    selected = {}
    for side in scene.expected_sides:
        normal = NORMALS[side]
        axis = 0 if normal[0] else 1
        truth = (scene.camera_xyz[axis] if normal[axis] > 0
                 else scene.size_m[axis] - scene.camera_xyz[axis])
        matches = [wall for wall in walls
                   if abs(wall["distance_m"] - truth) < .15 and
                   (world_from_local @ wall["inward_normal_forward_left"]) @ normal > .96]
        if matches:
            selected[side] = max(matches, key=lambda wall: wall["span_m"])["id"]
    return selected


def run_scenario(scene, seed, calib):
    depth = render_depth(scene, calib[0], *calib[2:], seed)
    try:
        walls = observe_depth_walls(depth, calib, camera_height_m=scene.camera_xyz[2],
                                    wall_height_m=scene.height_m)["walls"]
    except PoseUnavailable as error:
        walls = []
        unavailable = str(error)
    else:
        unavailable = None
    assignments = oracle_assignments(scene, walls)
    pose = solve_field_constraints(walls, assignments, size_m=scene.size_m)
    sign = 1 if seed % 2 else -1
    prior = (scene.camera_xyz[0] + sign * .03, scene.camera_xyz[1] - sign * .04,
             scene.yaw_deg + sign * scene.prior_yaw_offset)
    prior_assignments, association = associate_walls_with_prior(walls, prior, size_m=scene.size_m)
    prior_pose = solve_field_constraints(walls, prior_assignments, size_m=scene.size_m)
    expected_status = expected_prior_status(scene)
    expected_sides = (() if expected_status in ("unassigned", "unavailable")
                      else tuple(side for side in scene.expected_sides if side not in scene.ambiguous_sides))
    passed = (prior_pose["status"] == expected_status and set(prior_assignments) == set(expected_sides)
              and set(scene.ambiguous_sides) == set(association["ambiguous_sides"]))
    prior_errors = pose_errors(scene, prior_pose)
    if passed and prior_assignments:
        axis_error = [abs(value) for value in prior_errors["axis_error_mm"] if value is not None]
        passed = max(axis_error) <= 50 and abs(prior_errors["yaw_error_deg"]) <= 3
    return {
        "name": scene.name, "seed": seed, "wall_height_mm": round(1000 * scene.height_m),
        "expected_sides": scene.expected_sides,
        "truth_xy_m": scene.camera_xyz[:2], "truth_yaw_deg": scene.yaw_deg,
        "wall_distances_m": [round(wall["distance_m"], 4) for wall in walls],
        "pose": pose, **pose_errors(scene, pose),
        "prior_case": {"pose": prior_pose, "association": association, **prior_errors,
                       "expected_status": expected_status, "passed": passed},
        "unavailable_reason": unavailable,
    }


def pose_errors(scene, pose):
    dxdy = [None if value is None else round(1000 * (value - truth), 2)
            for value, truth in zip(pose["camera_xy_m"], scene.camera_xyz[:2])]
    yaw = pose["yaw_deg_ccw_from_field_x"]
    return {
        "axis_error_mm": dxdy,
        "yaw_error_deg": None if yaw is None else round((yaw - scene.yaw_deg + 180) % 360 - 180, 3),
    }


def expected_prior_status(scene):
    if scene.no_depth or abs(scene.pitch_deg) > 30 or (not scene.expected_sides and not scene.boxes):
        return "unavailable"
    visible_axes = {side[0] for side in scene.expected_sides if side not in scene.ambiguous_sides}
    if not visible_axes or abs(scene.prior_yaw_offset) > 12:
        return "unassigned"
    return "full" if len(visible_axes) == 2 else "partial"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True, help="JSON report")
    parser.add_argument("--repeats", type=int, default=5)
    parser.add_argument("--seed", type=int, default=93000)
    args = parser.parse_args()
    if args.repeats < 1 or args.seed < 0:
        parser.error("require positive repeats and a nonnegative seed")
    cv2.setNumThreads(2)
    calib = calibration()
    cases = scenes()
    stride = max(100, args.repeats)
    results = [run_scenario(scene, args.seed + i * stride + repeat, calib)
               for i, scene in enumerate(cases) for repeat in range(args.repeats)]
    args.output.parent.mkdir(parents=True, exist_ok=True)
    failed = [frame for frame in results if not frame["prior_case"]["passed"]]
    matched = [frame["prior_case"] for frame in results if frame["prior_case"]["pose"]["assignments"]]
    xy_errors = [abs(value) for frame in matched for value in frame["axis_error_mm"] if value is not None]
    yaw_errors = [abs(frame["yaw_error_deg"]) for frame in matched if frame["yaw_error_deg"] is not None]
    summary = {"frames": len(results), "passed": len(results) - len(failed),
               "abs_axis_p95_mm": float(np.percentile(xy_errors, 95)) if xy_errors else None,
               "abs_yaw_p95_deg": float(np.percentile(yaw_errors, 95)) if yaw_errors else None}
    args.output.write_text(json.dumps({"repeats": args.repeats, "seed": args.seed, "summary": summary,
                                      "frames": results}, indent=2), encoding="utf-8")
    for i, scene in enumerate(cases):
        frames = results[i * args.repeats:(i + 1) * args.repeats]
        counts = {key: sum(frame["prior_case"]["pose"]["status"] == key for frame in frames)
                  for key in ("full", "partial", "unassigned", "unavailable")}
        passed = sum(frame["prior_case"]["passed"] for frame in frames)
        print(f"{scene.name}: {counts} [{passed}/{len(frames)} as expected]")
    print(summary)
    return bool(failed)


if __name__ == "__main__":
    raise SystemExit(main())
