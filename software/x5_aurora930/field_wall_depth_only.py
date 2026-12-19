"""Depth-only low perimeter-wall recognition from one synchronized RGB-D pair.

RGB is used only to render the measured 3D result. It never proposes a wall.
Candidates must be supported by an upright plane in the depth point cloud.
"""

from itertools import combinations
import math

import cv2
import numpy as np


def _cloud(depth_mm, depth_cal, rotation, translation, stride=1):
    v, u = np.mgrid[0:depth_cal.height:stride, 0:depth_cal.width:stride]
    z = depth_mm[v, u].astype(np.float64) / 1000.0
    good = (z >= .15) & (z <= 3.0)
    uv = np.column_stack((u[good], v[good]))
    rays = depth_cal.rays(uv)
    points = (rays * z[good, None]) @ rotation.T + translation
    return points, uv


def _floor_plane(depth_mm, depth_cal, rotation, translation):
    """RANSAC a broad ground plane from the lower depth image, without assumed height."""
    stride = 3
    v, u = np.mgrid[round(depth_cal.height * .38):depth_cal.height:stride,
                    0:depth_cal.width:stride]
    z = depth_mm[v, u].astype(np.float64) / 1000.0
    good = (z >= .15) & (z <= 3.0)
    if int(good.sum()) < 100:
        raise ValueError("地面深度点不足，拒绝输出围墙")
    rays = depth_cal.rays(np.column_stack((u[good], v[good])))
    points = (rays * z[good, None]) @ rotation.T + translation
    rng = np.random.default_rng(93015)
    search = points[rng.choice(len(points), min(5000, len(points)), replace=False)]
    best, best_count = None, 0
    for _ in range(240):
        a, b, c = search[rng.choice(len(search), 3, replace=False)]
        normal = np.cross(b - a, c - a)
        length = np.linalg.norm(normal)
        if length < 1e-5:
            continue
        normal /= length
        offset = -float(normal @ a)
        if offset < 0:
            normal, offset = -normal, -offset
        # Optical y points down; the ground's upward normal therefore has y < 0.
        if normal[1] > -.35 or abs(normal[2]) > .85 or not .08 < offset < 1.2:
            continue
        count = int(np.count_nonzero(np.abs(search @ normal + offset) <= .008))
        if count > best_count:
            best, best_count = (normal, offset), count
    if best is None or best_count < max(100, round(.18 * len(search))):
        raise ValueError("无法可靠拟合地面，拒绝输出围墙")

    normal, offset = best
    inliers = points[np.abs(points @ normal + offset) <= .010]
    if len(inliers) < 100:
        raise ValueError("地面平面支撑不足，拒绝输出围墙")
    center = inliers.mean(axis=0)
    _, _, basis = np.linalg.svd(inliers - center, full_matrices=False)
    up = basis[-1]
    if up[1] > 0:
        up = -up
    floor_offset = -float(up @ center)
    if floor_offset <= 0:
        raise ValueError("地面法向或相机位于地面下方，拒绝输出围墙")
    residual = np.abs(inliers @ up + floor_offset)
    p90 = float(np.percentile(residual, 90))
    if p90 > .012:
        raise ValueError("地面拟合误差超过 12 mm，拒绝输出围墙")
    pitch = math.degrees(math.asin(float(np.clip(-up[2], -1, 1))))
    if abs(pitch) > 30:
        raise ValueError("地面法线对应俯仰超过 ±30°，拒绝输出围墙")
    return up, floor_offset, {
        "support": int(len(inliers)), "residual_p90_mm": round(p90 * 1000, 2),
        "camera_height_from_plane_mm": round(floor_offset * 1000, 1),
        "pitch_down_deg": round(pitch, 2),
    }


def _vertical_plane(points, heights, up, rng, nominal_height_m, tolerance_m):
    """Find a vertical 3D face plane with continuous support across its length."""
    if len(points) < 40:
        return None
    candidate = rng.choice(len(points), min(9000, len(points)), replace=False)
    sample = points[candidate]
    sample_heights = heights[candidate]
    best = None
    best_score = 0.0
    for _ in range(280):
        ia, ib = rng.choice(len(sample), 2, replace=False)
        baseline = sample[ib] - sample[ia]
        baseline -= up * float(baseline @ up)
        length = np.linalg.norm(baseline)
        if length < .16:
            continue
        tangent = baseline / length
        normal = np.cross(tangent, up)
        normal /= np.linalg.norm(normal)
        residual = np.abs((sample - sample[ia]) @ normal)
        inliers = residual <= .009
        count = int(inliers.sum())
        if count < 28:
            continue
        h = sample_heights[inliers]
        low, top = np.percentile(h, [10, 90])
        if low < -.006 or top < max(.008, .55 * nominal_height_m) or top > nominal_height_m + tolerance_m:
            continue
        if top - low < max(.008, .60 * nominal_height_m):
            continue

        along = (sample[inliers] - sample[ia]) @ tangent
        span = float(np.percentile(along, 98) - np.percentile(along, 2))
        if span < .20:
            continue
        # Require lower and upper face returns in multiple separated length bins.
        lo, hi = np.percentile(along, [2, 98])
        bin_ids = np.clip(((along - lo) / max(hi - lo, 1e-6) * 5).astype(int), 0, 4)
        supported = 0
        for bin_id in range(5):
            use = bin_ids == bin_id
            if (use.sum() >= 4 and np.percentile(h[use], 90) >= max(.008, .55 * nominal_height_m) and
                    np.percentile(h[use], 90) - np.percentile(h[use], 10) >= .006):
                supported += 1
        if supported < 4:
            continue
        score = count * min(1.0, span / .50) * min(1.0, (top - low) / .010)
        if score > best_score:
            best_score = score
            best = (sample[ia].copy(), normal.copy())
    if best is None:
        return None

    anchor, seed_normal = best
    residual = np.abs((points - anchor) @ seed_normal)
    inliers = residual <= .010
    if int(inliers.sum()) < 36:
        return None
    face = points[inliers]
    face_h = heights[inliers]
    center = face.mean(axis=0)
    flat = face - center
    flat -= (flat @ up)[:, None] * up
    _, _, vectors = np.linalg.svd(flat, full_matrices=False)
    tangent = vectors[0]
    tangent -= up * float(tangent @ up)
    tangent /= np.linalg.norm(tangent)
    normal = np.cross(tangent, up)
    normal /= np.linalg.norm(normal)
    if normal @ seed_normal < 0:
        normal = -normal
    residual = np.abs((face - center) @ normal)
    inliers = residual <= .010
    face, face_h = face[inliers], face_h[inliers]
    if len(face) < 36:
        return None
    center = face.mean(axis=0)
    flat = face - center
    flat -= (flat @ up)[:, None] * up
    _, _, vectors = np.linalg.svd(flat, full_matrices=False)
    tangent = vectors[0]
    tangent -= up * float(tangent @ up)
    tangent /= np.linalg.norm(tangent)
    if tangent @ (sample[1] - sample[0]) < 0:
        tangent = -tangent
    along = (face - center) @ tangent
    ends = center + np.percentile(along, [2, 98])[:, None] * tangent
    lo, median, top = np.percentile(face_h, [10, 50, 90])
    span = float(np.linalg.norm(ends[1] - ends[0]))
    if (span < .20 or lo < -.006 or top < max(.008, .55 * nominal_height_m) or
            top > nominal_height_m + tolerance_m or
            top - lo < max(.008, .60 * nominal_height_m)):
        return None
    # The drawn lower edge must be the ground intersection, not the face centroid.
    ground_center = center - float(np.mean(face_h)) * up
    along = (face - center) @ tangent
    ends = ground_center + np.percentile(along, [2, 98])[:, None] * tangent
    return {
        "segment_3d_m": ends, "normal_3d": normal, "tangent_3d": tangent,
        "support": int(len(face)), "span_m": span,
        "face_p10_mm": float(lo * 1000), "face_median_mm": float(median * 1000),
        "face_p90_mm": float(top * 1000),
        "plane_residual_p50_mm": float(np.median(residual[inliers]) * 1000),
    }


def _project(points, camera):
    pixels, _ = cv2.projectPoints(np.asarray(points, dtype=np.float64).reshape(-1, 3),
                                  np.zeros(3), np.zeros(3), camera.matrix,
                                  camera.distortion)
    return pixels.reshape(-1, 2)


def detect_depth_walls(rgb, depth_mm, calibration, *, nominal_height_mm=15,
                       tolerance_mm=15):
    """Return wall candidates only when synchronized metric depth supports them."""
    depth_cal, rgb_cal, rotation, translation = calibration
    if rgb.shape[:2] != (rgb_cal.height, rgb_cal.width):
        raise ValueError("RGB 尺寸与当前标定不一致")
    if depth_mm.dtype != np.uint16 or depth_mm.shape != (depth_cal.height, depth_cal.width):
        raise ValueError("深度必须是标定分辨率的 uint16 毫米数据")
    if not (0 < nominal_height_mm < 100 and 0 < tolerance_mm <= 15):
        raise ValueError("围墙名义高度或容差超出限制")
    rotation = np.asarray(rotation, dtype=np.float64)
    translation = np.asarray(translation, dtype=np.float64)
    if (rotation.shape != (3, 3) or translation.shape != (3,) or
            not np.isfinite(rotation).all() or not np.isfinite(translation).all()):
        raise ValueError("缺少有效的深度到 RGB 外参")

    up, floor_offset, floor = _floor_plane(depth_mm, depth_cal, rotation, translation)
    points, _ = _cloud(depth_mm, depth_cal, rotation, translation)
    heights = points @ up + floor_offset
    wall_limit = (nominal_height_mm + tolerance_mm) / 1000.0
    # Near-floor points seed the upright-face fit. Ground-only image lines cannot seed it.
    eligible = (heights >= .002) & (heights <= wall_limit)
    candidates, candidate_heights = points[eligible], heights[eligible]
    if len(candidates) < 40:
        return {"status": "no_depth_wall", "reason": "near-floor depth support too small",
                "walls": [], "corners": [], "floor": floor, "depth_supported": False}

    rng = np.random.default_rng(15015)
    walls, remaining = [], np.ones(len(candidates), dtype=bool)
    for _ in range(4):
        fit = _vertical_plane(candidates[remaining], candidate_heights[remaining], up, rng,
                              nominal_height_mm / 1000.0, tolerance_mm / 1000.0)
        if fit is None:
            break
        fit["id"] = len(walls)
        walls.append(fit)
        segment = fit["segment_3d_m"]
        tangent, normal = fit["tangent_3d"], fit["normal_3d"]
        center = segment.mean(axis=0)
        distance = np.abs((candidates - center) @ normal)
        along = (candidates - center) @ tangent
        half_span = fit["span_m"] * .60
        remaining &= ~((distance <= .012) & (np.abs(along) <= half_span))
        if int(remaining.sum()) < 40:
            break

    # Consolidate duplicate plane fits; require near-perpendicular planes for a corner.
    unique = []
    for wall in walls:
        if any(abs(float(wall["normal_3d"] @ other["normal_3d"])) > .995 and
               abs(float(wall["normal_3d"] @ wall["segment_3d_m"].mean(axis=0) -
                         other["normal_3d"] @ other["segment_3d_m"].mean(axis=0))) < .025
               for other in unique):
            continue
        unique.append(wall)

    for wall in unique:
        endpoints = wall["segment_3d_m"]
        wall["bottom_pixels"] = np.rint(_project(endpoints, rgb_cal)).astype(int).tolist()
        tops = endpoints + wall["face_p90_mm"] / 1000.0 * up
        wall["top_pixels"] = np.rint(_project(tops, rgb_cal)).astype(int).tolist()

    corners = []
    for first, second in combinations(unique, 2):
        n1, n2 = first["normal_3d"], second["normal_3d"]
        if abs(float(n1 @ n2)) > math.sin(math.radians(10)):
            continue
        p1, p2 = first["segment_3d_m"].mean(axis=0), second["segment_3d_m"].mean(axis=0)
        # Intersect fitted face planes with the fitted ground plane.
        matrix = np.stack((n1, n2, up))
        try:
            point = np.linalg.solve(matrix, np.array((n1 @ p1, n2 @ p2, -floor_offset)))
        except np.linalg.LinAlgError:
            continue
        extension = max(
            0.0,
            abs(float((point - p1) @ first["tangent_3d"])) - first["span_m"] / 2,
            abs(float((point - p2) @ second["tangent_3d"])) - second["span_m"] / 2,
        )
        if extension > .45 or np.linalg.norm(point) > 4.4:
            continue
        corners.append({"walls": [first["id"], second["id"]],
                        "ground_point_rgb_m": point.tolist(),
                        "extension_m": float(extension),
                        "foot_uv": _project(point[None, :], rgb_cal)[0].tolist(),
                        "top_uv": _project((point + nominal_height_mm / 1000 * up)[None, :],
                                           rgb_cal)[0].tolist()})
    status = ("unique_corner" if len(corners) == 1 else
              "ambiguous_corner" if corners else "single_wall" if unique else "no_depth_wall")
    # Only publish/draw a wall pair that closes to one measured ground corner.
    accepted_ids = set(corners[0]["walls"]) if len(corners) == 1 else set()
    accepted = [wall for wall in unique if wall["id"] in accepted_ids]
    reason = None if accepted else ("multiple possible corners" if corners else
                                    "no perpendicular wall corner confirmed")
    return {"status": status, "walls": accepted, "wall_candidates": len(unique),
            "corners": corners if accepted else [], "reason": reason, "floor": floor,
            "depth_supported": bool(accepted), "nominal_height_mm": nominal_height_mm,
            "tolerance_mm": tolerance_mm, "source": "synchronized_depth_upright_planes"}


def draw_depth_walls(rgb, result):
    canvas = rgb.copy()
    for wall in result.get("walls", []):
        cv2.line(canvas, tuple(wall["top_pixels"][0]), tuple(wall["top_pixels"][1]),
                 (40, 240, 70), 2, cv2.LINE_AA)
        cv2.line(canvas, tuple(wall["bottom_pixels"][0]), tuple(wall["bottom_pixels"][1]),
                 (255, 205, 10), 2, cv2.LINE_AA)
    count = len(result.get("walls", []))
    label = f"DEPTH 3D WALLS: {count} | {result.get('status', 'unavailable').upper()}"
    color = (50, 235, 80) if count else (0, 0, 255)
    cv2.putText(canvas, label, (8, canvas.shape[0] - 9), cv2.FONT_HERSHEY_SIMPLEX,
                .43, color, 2, cv2.LINE_AA)
    return canvas
