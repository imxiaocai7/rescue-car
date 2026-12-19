"""Find a visible wall-foot corner in a calibrated RGB-D bench frame."""

import argparse
import json
from itertools import combinations
from pathlib import Path

import cv2
import numpy as np

from field_boundary_rgbd import axis_frame
from field_depth_localization import load_depth_calibration, observe_depth_walls
from field_rgbd_pose import fit_floor_plane
from run_field_rgbd_pose import read_image


def project_points(points, cal):
    return cv2.projectPoints(points, np.zeros(3), np.zeros(3),
                             cal.matrix, cal.distortion)[0].reshape(-1, 2)


def visible_edge_runs(lab, curve):
    """Follow local directed edges along a projected wall boundary."""
    if len(curve) < 2:
        return []
    tangent = np.gradient(curve, axis=0)
    norm = np.linalg.norm(tangent, axis=1)
    if norm.min() < 1e-5:
        return []
    normal = np.column_stack((-tangent[:, 1], tangent[:, 0])) / norm[:, None]
    shifts = np.arange(-4, 5)
    points = curve[:, None, :] + normal[:, None, :] * shifts[None, :, None]
    sides = [np.rint(points + side * 2 * normal[:, None]).astype(int) for side in (-1, 1)]
    h, w = lab.shape[:2]
    valid = np.ones(points.shape[:2], dtype=bool)
    samples = []
    for pixels in sides:
        x, y = np.moveaxis(pixels, -1, 0)
        valid &= (x >= 0) & (x < w) & (y >= 0) & (y < h)
        samples.append(lab[y.clip(0, h - 1), x.clip(0, w - 1)])
    contrast = np.linalg.norm(samples[0] - samples[1], axis=2)
    score = np.where(valid, contrast - .9 * abs(shifts), -np.inf)
    choice = score.argmax(axis=1)
    best = score[np.arange(len(choice)), choice]
    supported = np.flatnonzero(best >= 12)
    if not len(supported):
        return []
    change = abs(np.diff(choice[supported]))
    breaks = np.flatnonzero((np.diff(supported) > 2) | (change > 3))
    sections = []
    for run in np.split(supported, breaks + 1):
        if len(run) < 5 or np.linalg.norm(curve[run[-1]] - curve[run[0]]) < 18:
            continue
        sections.append(np.rint(points[run, choice[run]]).astype(int).tolist())
    return sections


def wall_boundary_evidence(lab, wall, axes, up, floor_height, cal, top_height):
    a, b = np.asarray(wall["segment_forward_left_m"])
    ground = np.linspace(a, b, 100) @ axes.T - floor_height * up
    def boundary(height):
        points = ground + height * up
        if (points[:, 2] < .15).any():
            return []
        curve = project_points(points, cal)
        return visible_edge_runs(lab, curve)

    results = {"bottom": boundary(0.)}
    if top_height is None:
        returned_height = wall["face_return_p90_mm"] / 1000
        low, high = max(.008, returned_height - .004), min(.100, returned_height + .032)
        preferred_height = returned_height + .012
        # A lower edge alone can be a stripe or a step. Without a corner,
        # require visible evidence of the foot before reporting a wall face.
        if not results["bottom"]:
            return {}, None
    else:
        low, high = max(.008, top_height - .016), min(.100, top_height + .016)
        preferred_height = top_height
    # Camera perspective amplifies a few millimetres of height error for the
    # close wall. Estimate each top independently within the corner's band.
    best = (-np.inf, None, [])
    floor_pixels = project_points(ground, cal) if (ground[:, 2] >= .15).all() else None
    for height in np.arange(low, high, .002):
        if floor_pixels is not None and np.median(np.linalg.norm(
                project_points(ground + height * up, cal) - floor_pixels, axis=1)) < 4:
            continue
        parts = boundary(height)
        span = sum(np.linalg.norm(np.subtract(part[-1], part[0])) for part in parts)
        score = span - 600 * abs(height - preferred_height)
        if parts and score > best[0]:
            best = (score, float(height), parts)
    if top_height is None and not best[2]:
        return {}, None
    results["top"] = best[2]
    return results, best[1]


def image_corner_evidence(response, ground, up, cal, projected_foot, reference_height):
    """Refine the projection locally, and look for the visible upper junction."""
    def peak(point, radius):
        x, y = np.rint(point).astype(int)
        x0, y0 = max(0, x - radius), max(0, y - radius)
        patch = response[y0:y + radius + 1, x0:x + radius + 1]
        if x < 0 or y < 0 or not patch.size:
            return 0., point
        dy, dx = np.unravel_index(np.argmax(patch), patch.shape)
        return float(patch[dy, dx]), np.array([x0 + dx, y0 + dy])

    score, foot = peak(projected_foot, 4)
    if score < .005:
        return {}
    heights = np.arange(.008, .100, .001)
    feet_ray = cal.rays([foot])[0]
    floor_foot = feet_ray * ((ground @ up) / (feet_ray @ up))
    probes = project_points(floor_foot + heights[:, None] * up, cal)
    options = [(val, pixel, i) for i, uv in enumerate(probes)
               if np.linalg.norm(uv - foot) >= 6
               for val, pixel in [peak(uv, 2)]]
    output = {"rgb_foot_uv": foot.tolist(), "rgb_foot_response": score}
    if not options:
        return output
    strength, top, _ = max(options, key=lambda option: option[0])
    if strength < .008 or np.linalg.norm(top - foot) < 7:
        return output
    ray = cal.rays([top])[0]
    _, height = np.linalg.lstsq(np.column_stack((ray, -up)), floor_foot, rcond=None)[0]
    if not .005 < height < .100:
        return output
    output.update(rgb_top_uv=top.tolist(), corner_height_estimate_mm=float(height * 1000),
                  reference_height_consistent=bool(abs(height - reference_height) <= .015))
    return output


def ground_corners(walls):
    for first, second in combinations(walls, 2):
        a, b = [np.asarray(w["segment_forward_left_m"]) for w in (first, second)]
        na, nb = [np.asarray(w["inward_normal_forward_left"]) for w in (first, second)]
        if abs(na @ nb) > np.sin(np.deg2rad(10)):
            continue
        xy = np.linalg.solve([na, nb], [-first["distance_m"], -second["distance_m"]])
        extension = max(min(np.linalg.norm(xy - q) for q in points) for points in (a, b))
        if extension <= .65:
            yield first, second, xy, float(extension)


def behind_enclosing_corner(wall, enclosure):
    points = np.asarray(wall["segment_forward_left_m"])
    for first, second, corner, _ in enclosure:
        for outer in (first, second):
            normal = np.asarray(outer["inward_normal_forward_left"])
            if np.max(points @ normal + outer["distance_m"]) >= -.035:
                continue
            tangent = np.array([-normal[1], normal[0]])
            span = np.vstack((outer["segment_forward_left_m"], corner)) @ tangent
            along = points @ tangent
            if along.min() >= span.min() - .05 and along.max() <= span.max() + .05:
                return True
    return False


def find_corners(rgb, depth, calibration, camera_height, search_height, reference_height):
    depth_cal, rgb_cal, rotation, translation = calibration
    if rgb.shape[:2] != (rgb_cal.height, rgb_cal.width):
        raise ValueError("RGB dimensions do not match calibration")
    up, floor = fit_floor_plane(depth, depth_cal, rotation, translation, camera_height)
    rf = axis_frame(up)
    axes = np.column_stack((rf[:, 1], -rf[:, 0]))
    result = observe_depth_walls(depth, calibration, camera_height_m=camera_height,
                                 wall_height_m=search_height)
    result["search_height_mm"] = float(search_height * 1000)
    result["reference_height_mm"] = float(reference_height * 1000)
    result["rejected_wall_ids"] = []
    if search_height < .030 and result["walls"]:
        # A low strip behind a larger enclosing corner is not part of the
        # interior field, even when that strip matches the nominal height.
        context = observe_depth_walls(depth, calibration, camera_height_m=camera_height,
                                      wall_height_m=.082)
        enclosure = list(ground_corners([w for w in context["walls"] if w["face_return_p90_mm"] >= 35]))
        keep = []
        for wall in result["walls"]:
            if behind_enclosing_corner(wall, enclosure):
                result["rejected_wall_ids"].append(wall["id"])
            else:
                keep.append(wall)
        result["walls"] = keep
    response = cv2.cornerMinEigenVal(cv2.cvtColor(rgb, cv2.COLOR_BGR2GRAY), 5, 3)
    candidates = []
    rejected_candidates = []
    for first, second, xy, extension in ground_corners(result["walls"]):
        ground = axes @ xy - floor["measured_rgb_height_m"] * up
        points = np.array([ground, ground + reference_height * up])
        if np.min(points[:, 2]) <= .15:
            continue
        uv = project_points(points, rgb_cal)
        if ((uv[0] >= 0) & (uv[0] < [rgb_cal.width, rgb_cal.height])).all():
            candidate = dict(walls=[first["id"], second["id"]], foot_uv=uv[0].tolist(),
                             reference_top_uv=uv[1].tolist(), extension_m=float(extension),
                             **image_corner_evidence(response, ground, up, rgb_cal,
                                                     uv[0], reference_height))
            # A shallow wall can produce plausible depth fragments on unrelated
            # seams. Only accept its corner when RGB supports both endpoints and
            # the measured RGB edge height agrees with the requested scale.
            if search_height < .030:
                if "rgb_foot_uv" not in candidate or "rgb_top_uv" not in candidate:
                    candidate["rejection_reason"] = "missing_rgb_endpoint_support"
                    rejected_candidates.append(candidate)
                    continue
                if not candidate.get("reference_height_consistent", False):
                    candidate["rejection_reason"] = "rgb_height_outside_reference_tolerance"
                    rejected_candidates.append(candidate)
                    continue
            candidates.append(candidate)
    result["corners"] = candidates
    result["rejected_corner_candidates"] = rejected_candidates
    result["status"] = "unique_corner" if len(candidates) == 1 else "ambiguous_or_missing"
    result["height_verified"] = False
    corner = candidates[0] if len(candidates) == 1 else {}
    lab = cv2.cvtColor(rgb, cv2.COLOR_BGR2LAB).astype(np.float32)
    for wall in result["walls"]:
        corner_support = wall["id"] in corner.get("walls", ())
        estimate = corner.get("corner_height_estimate_mm") if corner_support else None
        edges, top_height = wall_boundary_evidence(
            lab, wall, axes, up, floor["measured_rgb_height_m"], rgb_cal,
            None if estimate is None else estimate / 1000)
        wall["visible_boundaries"] = edges
        wall["boundary_status"] = "depth_only"
        if any(edges.values()):
            wall["boundary_status"] = "corner_supported" if corner_support else "single_wall_candidate"
        wall["top_search_height_mm"] = None if top_height is None else top_height * 1000
    if not candidates and any(w["boundary_status"] == "single_wall_candidate" for w in result["walls"]):
        result["status"] = "single_wall_candidate"
    return result


def write_preview(rgb, result, destination):
    candidates = result["corners"]
    for wall in result["walls"]:
        for side, parts in wall.get("visible_boundaries", {}).items():
            color = (45, 255, 55) if side == "top" else (255, 220, 10)
            if wall["boundary_status"] == "single_wall_candidate":
                color = (0, 190, 255)
            for part in parts:
                cv2.polylines(rgb, [np.asarray(part, dtype=np.int32)], False, color, 2, cv2.LINE_AA)
    if len(candidates) == 1:
        corner = candidates[0]
        for key, color in (("rgb_foot_uv", (255, 220, 10)), ("reference_top_uv", (0, 170, 255)),
                           ("rgb_top_uv", (45, 255, 55))):
            if key not in corner:
                continue
            point = tuple(np.rint(candidates[0][key]).astype(int))
            cv2.drawMarker(rgb, point, color, cv2.MARKER_CROSS, 13, 2)
    for candidate in result.get("rejected_corner_candidates", []):
        for key in ("foot_uv", "reference_top_uv"):
            if key not in candidate:
                continue
            point = tuple(np.rint(candidate[key]).astype(int))
            color = (0, 0, 255) if key == "foot_uv" else (0, 170, 255)
            cv2.drawMarker(rgb, point, color, cv2.MARKER_TILTED_CROSS, 15, 2)
    if result.get("height_verified"):
        status_text, color = "HEIGHT VERIFIED", (45, 255, 55)
    elif result.get("status") == "unique_corner":
        status_text, color = "GEOMETRIC CORNER - HEIGHT UNVERIFIED", (0, 190, 255)
    elif result.get("status") == "single_wall_candidate":
        status_text, color = "SINGLE WALL CANDIDATE - NOT A VERIFIED CORNER", (0, 190, 255)
    else:
        status_text, color = "NO VERIFIED CORNER", (0, 0, 255)
    cv2.putText(rgb, status_text, (12, 25), cv2.FONT_HERSHEY_SIMPLEX,
                .55, color, 2, cv2.LINE_AA)
    ok, data = cv2.imencode(".jpg", rgb)
    if ok:
        destination.write_bytes(data.tobytes())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--rgb", type=Path)
    source.add_argument("--session", type=Path, help="directory with frames.jsonl and raw RGB-D files")
    parser.add_argument("--depth", type=Path)
    parser.add_argument("--calibration", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--camera-height-mm", type=float, required=True)
    parser.add_argument("--search-height-mm", type=float, default=82,
                        help="face search scale, not a wall height measurement")
    parser.add_argument("--reference-height-mm", type=float, default=15)
    args = parser.parse_args()
    calib = load_depth_calibration(args.calibration)
    parameters = (args.camera_height_mm / 1000, args.search_height_mm / 1000,
                  args.reference_height_mm / 1000)
    args.output.mkdir(parents=True, exist_ok=True)
    if args.session is None:
        if args.depth is None:
            parser.error("--rgb requires --depth")
        rgb = read_image(args.rgb, cv2.IMREAD_COLOR)
        depth = read_image(args.depth, cv2.IMREAD_UNCHANGED)
        result = find_corners(rgb, depth, calib, *parameters)
        (args.output / "corner.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
        write_preview(rgb, result, args.output / "corner.jpg")
        return 0 if result["status"] in ("unique_corner", "single_wall_candidate") else 1

    if args.depth is not None:
        parser.error("--session supplies both images")
    cv2.setNumThreads(2)
    rows = []
    for line in (args.session / "frames.jsonl").read_text(encoding="utf-8-sig").splitlines():
        if not line.strip():
            continue
        entry = json.loads(line)
        try:
            for key in ("index", "timestamp"):
                if entry["rgb_device_" + key] != entry["depth_device_" + key]:
                    raise ValueError(f"RGB/Depth device {key} mismatch")
            rgb = read_image(args.session / entry["rgb"], cv2.IMREAD_COLOR)
            depth = read_image(args.session / entry["depth"], cv2.IMREAD_UNCHANGED)
            result = find_corners(rgb, depth, calib, *parameters)
        except (KeyError, OSError, ValueError, cv2.error) as error:
            result = {"status": "unavailable", "reason": str(error), "walls": [], "corners": []}
        rows.append({"pair": entry.get("pair"), **result})
    summary = {}
    for row in rows:
        summary[row["status"]] = summary.get(row["status"], 0) + 1
    (args.output / "session_corners.json").write_text(
        json.dumps({"statuses": summary, "frames": rows}, indent=2), encoding="utf-8")
    print(json.dumps(summary))
    return 0 if any(summary.get(s) for s in ("unique_corner", "single_wall_candidate")) else 1


if __name__ == "__main__":
    raise SystemExit(main())
