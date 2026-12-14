"""Estimate camera wall constraints from actual depth observations."""

import json
import math

import cv2
import numpy as np

from field_boundary_rgbd import axis_frame, metric_segments
from field_rgbd_pose import Calibration, NORMALS, PoseUnavailable, calibrated_transform, fit_floor_plane


def load_depth_calibration(path):
    config = json.loads(path.read_text(encoding="utf-8-sig"))
    transform = config["depth_to_rgb"]
    return (Calibration.from_dict(config["depth"]), Calibration.from_dict(config["rgb"]),
            *calibrated_transform(transform["rotation"], transform["translation_m"]))


def observe_depth_walls(depth, calibration, *, camera_height_m, wall_height_m, floor_roi=None):
    """Fit walls in a camera-centred ground frame with axes forward and left."""
    depth_cal, rgb_cal, rotation, translation = calibration
    if not (0 < wall_height_m < .100 and wall_height_m < camera_height_m):
        raise ValueError("require 0 < wall height < 100 mm and camera above the wall")
    up, floor = fit_floor_plane(depth, depth_cal, rotation, translation, camera_height_m, floor_roi)
    pitch = math.degrees(math.asin(float(np.clip(-up[2], -1, 1))))
    if abs(pitch) > 30:
        raise PoseUnavailable("camera pitch outside the bench limit of +/-30 degrees")
    right_forward = axis_frame(up)
    axes = np.column_stack((right_forward[:, 1], -right_forward[:, 0]))

    # A 15 mm fence projects to only a few pixels at long range. Keep full
    # resolution in that mode so thin faces retain enough metric support.
    step = 1 if wall_height_m <= .020 else 2
    y, x = np.mgrid[:depth_cal.height:step, :depth_cal.width:step]
    z = depth[y, x].astype(float) / 1000
    good = (z >= .15) & (z <= 3.)
    rays = depth_cal.rays(np.column_stack((x[good], y[good])))
    points = (rays * z[good, None]) @ rotation.T + translation
    points = points[points[:, 2] > .10]
    offset = floor["measured_rgb_height_m"]
    seeds = metric_segments(points, up, offset, axes, wall_height_m)
    horizontal = points @ axes
    heights = points @ up + offset

    walls = []
    for seed in seeds:
        measured = refine_wall(seed, horizontal, heights, wall_height_m)
        if measured is None:
            continue
        segment, inward, distance, support, residual, face_height, upper_return = measured
        # Draw along the wall at a height sampled from its measured face.
        optical = segment @ axes.T + (face_height - offset) * up
        pixels = None
        if np.min(optical[:, 2]) > .10:
            uv, _ = cv2.projectPoints(optical, np.zeros(3), np.zeros(3),
                                      rgb_cal.matrix, rgb_cal.distortion)
            pixels = np.rint(uv.reshape(2, 2)).astype(int).tolist()
        walls.append({
            "id": len(walls), "distance_m": float(distance),
            "inward_normal_forward_left": inward.tolist(),
            "segment_forward_left_m": segment.tolist(),
            "span_m": float(np.linalg.norm(segment[1] - segment[0])),
            "depth_support": support, "residual_p50_mm": float(1000 * residual),
            "face_return_p90_mm": float(1000 * upper_return),
            "pixels": pixels,
        })
    return {"floor": floor, "pitch_down_deg": pitch, "walls": walls}


def refine_wall(seed, horizontal, heights, wall_height_m):
    """Refit a candidate from foreground points and reject taller coplanar faces."""
    length = np.linalg.norm(seed[1] - seed[0])
    tangent = (seed[1] - seed[0]) / length
    normal = np.array([-tangent[1], tangent[0]])
    relative = horizontal - seed[0]
    along = np.einsum("ij,j->i", relative, tangent)
    across = np.einsum("ij,j->i", relative, normal)
    near = (along >= 0) & (along <= length) & (abs(across) <= .020)
    low_height = max(.004, min(.012, .25 * wall_height_m))
    band = near & (heights >= low_height) & (heights <= wall_height_m + .015)
    if band.sum() < 24:
        return None
    cloud = horizontal[band]
    center = cloud.mean(axis=0)
    _, _, directions = np.linalg.svd(cloud - center, full_matrices=False)
    tangent = directions[0]
    inward = np.array([-tangent[1], tangent[0]])
    if inward @ center > 0:
        inward = -inward
    distance = -float(inward @ center)
    residual = np.median(abs(np.einsum("ij,j->i", cloud - center, inward)))
    if distance <= .025 or residual > .012:
        return None
    # Height is a measured bench parameter. A tall surface with a low strip
    # in the same plane should not become an outer-wall observation.
    upper_margin = min(.030, max(.010, .5 * wall_height_m))
    tall = near & (heights > wall_height_m + upper_margin) & (heights < wall_height_m + .18)
    tall_bins = np.unique(np.floor(along[tall] / .05))
    if len(tall_bins) >= max(3, math.ceil(length / .10)) and tall.sum() >= 12:
        return None
    coordinates = np.einsum("ij,j->i", cloud - center, tangent)
    extent = np.percentile(coordinates, [2, 98])
    if np.ptp(extent) < .20:
        return None
    segment = center + extent[:, None] * tangent
    median, upper = np.percentile(heights[band], [50, 90])
    return segment, inward, distance, int(band.sum()), residual, median, upper


def fits_measured_plane(reference, fragment):
    """Check short fragments where they were actually measured."""
    inward = np.asarray(reference["inward_normal_forward_left"])
    other = np.asarray(fragment["inward_normal_forward_left"])
    if inward @ other < math.cos(math.radians(2)):
        return False
    points = np.asarray(fragment["segment_forward_left_m"])
    return abs(points @ inward + reference["distance_m"]).max() <= .018


def associate_walls_with_prior(walls, prior, *, size_m=(3., 3.),
                               distance_gate_m=.12, heading_gate_deg=12.):
    """Associate only unique walls compatible with an externally known approximate pose."""
    size = np.asarray(size_m, dtype=float)
    prior = np.asarray(prior, dtype=float)
    if (size.shape != (2,) or not np.isfinite(size).all() or (size <= 0).any() or
            prior.shape != (3,) or not np.isfinite(prior).all() or
            (prior[:2] < 0).any() or (prior[:2] > size).any()):
        raise ValueError("prior pose must be finite and inside the mapped field")
    if not (math.isfinite(distance_gate_m) and distance_gate_m > 0 and 0 < heading_gate_deg < 45):
        raise ValueError("require a positive distance gate and a heading gate below 45 degrees")

    heading = math.radians(prior[2])
    c, s = math.cos(heading), math.sin(heading)
    field_from_local = np.array([[c, -s], [s, c]])
    assignments, candidates, ambiguous, shared = {}, {}, [], {}
    by_id = {wall["id"]: wall for wall in walls}
    for side, normal in NORMALS.items():
        axis = 0 if normal[0] else 1
        expected = prior[axis] if normal[axis] > 0 else size[axis] - prior[axis]
        matches = []
        for wall in walls:
            distance_error = wall["distance_m"] - expected
            if abs(distance_error) > distance_gate_m:
                continue
            measured_normal = field_from_local @ wall["inward_normal_forward_left"]
            heading_error = math.degrees(math.acos(float(np.clip(measured_normal @ normal, -1, 1))))
            if heading_error > heading_gate_deg:
                continue
            segment = np.asarray(wall["segment_forward_left_m"]) @ field_from_local.T + prior[:2]
            a, b = sorted(segment[:, 1 - axis])
            overlap = min(b, size[1 - axis]) - max(a, 0)
            if overlap < .5 * (b - a):
                continue
            matches.append({"wall_id": wall["id"], "distance_residual_m": float(distance_error),
                            "heading_residual_deg": heading_error})
        candidates[side] = matches
        if not matches:
            continue
        observed = [by_id[match["wall_id"]] for match in matches]
        representative = max(observed, key=lambda wall: wall["span_m"])
        if len(observed) > 1 and (representative["span_m"] < .40 or not all(
                fits_measured_plane(representative, wall) for wall in observed if wall is not representative)):
            ambiguous.append(side)
            continue
        assignments[side] = representative["id"]
        if len(observed) > 1:
            shared[side] = [wall["id"] for wall in observed]
    return assignments, {"prior_xy_yaw": prior.tolist(), "ambiguous_sides": ambiguous,
                         "candidates_by_side": candidates, "same_plane_fragments_by_side": shared}


def solve_field_constraints(walls, assignments, *, size_m=(3., 3.)):
    """Use explicitly identified observations; leave unobservable coordinates null."""
    size = np.asarray(size_m, dtype=float)
    if size.shape != (2,) or not np.isfinite(size).all() or (size <= 0).any():
        raise ValueError("field inner width and length must be positive")
    if set(assignments) - NORMALS.keys() or len(set(assignments.values())) != len(assignments):
        raise ValueError("assign each known side to a different wall ID")
    result = {"status": "unassigned", "valid": False, "camera_xy_m": [None, None],
              "yaw_deg_ccw_from_field_x": None, "assignments": assignments}
    def rejected(reason):
        return {**result, "status": "unavailable", "reason": reason}

    if not walls:
        return rejected("no supported depth wall was measured")
    if not assignments:
        return result

    by_id = {wall["id"]: wall for wall in walls}
    coordinates = [[], []]
    headings = []
    for side, wall_id in assignments.items():
        if wall_id not in by_id:
            return rejected(f"assigned wall ID {wall_id} is unavailable")
        wall = by_id[wall_id]
        normal = NORMALS[side]
        axis = 0 if normal[0] else 1
        distance = wall["distance_m"]
        if not 0 < distance < size[axis]:
            return rejected(f"wall distance inconsistent with mapped {side} boundary")
        coordinate = distance if normal[axis] > 0 else size[axis] - distance
        coordinates[axis].append(float(coordinate))
        local = wall["inward_normal_forward_left"]
        headings.append(math.atan2(normal[1], normal[0]) - math.atan2(local[1], local[0]))

    directions = np.exp(1j * np.asarray(headings))
    yaw = np.angle(directions.sum())
    if np.max(abs(np.angle(directions * np.exp(-1j * yaw)))) > math.radians(5):
        return rejected("assigned wall directions disagree")
    if any(len(axis) > 1 and np.ptp(axis) > .08 for axis in coordinates):
        return rejected("opposite wall distances disagree with the field inner size")
    full = all(coordinates)
    xy = [float(np.mean(axis)) if axis else None for axis in coordinates]
    if full:
        c, s = math.cos(yaw), math.sin(yaw)
        basis = np.array([[c, -s], [s, c]])
        for side, wall_id in assignments.items():
            along_axis = 1 if side.startswith("x") else 0
            segment = np.asarray(by_id[wall_id]["segment_forward_left_m"]) @ basis.T + xy
            along = segment[:, along_axis]
            if min(along) < -.10 or max(along) > size[along_axis] + .10:
                return rejected(f"measured {side} segment is outside its field boundary")
    return {**result, "status": "full" if full else "partial", "valid": full,
            "camera_xy_m": xy,
            "yaw_deg_ccw_from_field_x": math.degrees(yaw)}


def localize_depth_frame(depth, calibration, *, camera_height_m, wall_height_m,
                         size_m, floor_roi=None, assignments=None, prior=None,
                         distance_gate_m=.12, heading_gate_deg=12.):
    """Run per-frame estimation for both single-frame and stationary replay."""
    result = observe_depth_walls(depth, calibration, camera_height_m=camera_height_m,
                                 wall_height_m=wall_height_m, floor_roi=floor_roi)
    if prior is not None:
        assignments, report = associate_walls_with_prior(
            result["walls"], prior, size_m=size_m, distance_gate_m=distance_gate_m,
            heading_gate_deg=heading_gate_deg)
        result["association"] = report
    pose = solve_field_constraints(result["walls"], assignments or {}, size_m=size_m)
    if prior is not None and pose["status"] == "unassigned":
        pose["reason"] = "no unique walls matched the prior gates"
    result["field_pose"] = pose
    return result
