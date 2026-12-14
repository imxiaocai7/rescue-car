"""Estimate RGB camera pose from depth floor and two identified RGB fence edges."""

from dataclasses import dataclass
import math

import cv2
import numpy as np


class PoseUnavailable(ValueError):
    """The observation cannot support a field pose."""


@dataclass(frozen=True)
class Calibration:
    width: int
    height: int
    matrix: np.ndarray
    distortion: np.ndarray

    @classmethod
    def from_dict(cls, values):
        width, height = int(values["width"]), int(values["height"])
        if any(values[key] is None for key in ("fx", "fy", "cx", "cy")):
            raise ValueError("camera intrinsics are unfilled; provide calibrated fx, fy, cx and cy")
        fx, fy, cx, cy = (float(values[key]) for key in ("fx", "fy", "cx", "cy"))
        k = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], dtype=np.float64)
        distortion = np.asarray(values.get("distortion", []), dtype=np.float64).reshape(-1)
        if (min(width, height) < 16 or not np.isfinite(k).all() or min(fx, fy) <= 0
                or not 0 <= cx < width or not 0 <= cy < height
                or distortion.size not in (0, 4, 5, 8, 12, 14) or not np.isfinite(distortion).all()):
            raise ValueError("invalid camera intrinsics")
        return cls(width, height, k, distortion)

    def rays(self, points):
        normalized = cv2.undistortPoints(
            np.asarray(points, dtype=np.float64).reshape(-1, 1, 2), self.matrix, self.distortion
        ).reshape(-1, 2)
        return np.column_stack((normalized, np.ones(len(normalized))))


# Inward field normals, using the field map's lower-left origin and +x right, +y up.
NORMALS = dict(x_min=(1, 0), x_max=(-1, 0), y_min=(0, 1), y_max=(0, -1))


def fit_floor_plane(depth_mm, calibration, rotation, translation, height_m, roi=None):
    """Fit an upward-facing plane in RGB optical coordinates."""
    if depth_mm.dtype != np.uint16 or depth_mm.shape != (calibration.height, calibration.width):
        raise ValueError("Depth must be a calibrated-resolution uint16 array in mm")
    bounds = (0, round(calibration.height * .36), calibration.width, calibration.height)
    x0, y0, x1, y1 = bounds if roi is None else map(int, roi)
    if not (0 <= x0 < x1 <= calibration.width and 0 <= y0 < y1 <= calibration.height):
        raise ValueError("invalid depth floor ROI")
    v, u = np.mgrid[y0:y1:4, x0:x1:4]
    z = depth_mm[v, u].ravel().astype(np.float64) / 1000
    good = (z >= .15) & (z <= 3.0)
    if np.count_nonzero(good) < 80:
        raise PoseUnavailable("too few valid depth pixels in floor ROI")
    rays = calibration.rays(np.column_stack((u.ravel()[good], v.ravel()[good])))
    points = rays * z[good, None]
    points = points @ rotation.T + translation

    rng = np.random.default_rng(930)
    search = points[rng.choice(len(points), min(len(points), 1800), replace=False)]
    best_count = 0
    best = None
    for _ in range(240):
        a, b, c = search[rng.choice(len(search), 3, replace=False)]
        normal = np.cross(b-a, c-a)
        length = np.linalg.norm(normal)
        if length < .001:
            continue
        normal /= length
        if normal[1] > 0:
            normal = -normal
        height = -float(normal @ a)
        if normal[1] > -.30 or abs(height-height_m) > .055:
            continue
        inliers = np.count_nonzero(np.abs(np.einsum("ij,j->i", search, normal) + height) < .012)
        if inliers > best_count:
            best_count = inliers
            best = normal, height
    if best is None:
        raise PoseUnavailable("floor plane consistent with camera height not found")

    normal, height = best
    for _ in range(2):
        distances = points @ normal + height
        support = points[np.abs(distances) < .012]
        if len(support) < max(80, math.ceil(len(points) * .28)):
            raise PoseUnavailable("floor plane has insufficient support")
        centered = support - support.mean(axis=0)
        _, singular, basis = np.linalg.svd(centered, full_matrices=False)
        normal = basis[-1]
        if normal[1] > 0:
            normal = -normal
        height = -float(normal @ support.mean(axis=0))
    if normal[1] > -.30 or abs(height-height_m) > .045:
        raise PoseUnavailable("measured floor orientation or height out of bounds")
    if singular[1] / math.sqrt(len(support)) < .055:
        raise PoseUnavailable("floor support is too narrow to estimate orientation")
    return normal, {
        "measured_rgb_height_m": height,
        "inliers": len(support),
        "candidate_count": len(points),
        "residual_p50_mm": float(np.median(np.abs(support @ normal + height)) * 1000),
    }


def calibrated_transform(rotation, translation_m):
    if rotation is None or translation_m is None:
        raise ValueError("supply explicit optical-frame calibration, even if aligned")
    rotation = np.asarray(rotation, dtype=np.float64)
    translation = np.asarray(translation_m, dtype=np.float64)
    if (rotation.shape != (3, 3) or translation.shape != (3,)
            or not np.isfinite(rotation).all() or not np.isfinite(translation).all()
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-3)
            or not math.isclose(np.linalg.det(rotation), 1, abs_tol=1e-3)):
        raise ValueError("invalid depth-to-RGB rigid transform")
    return rotation, translation


def estimate_pose(depth_mm, depth_cal, rgb_cal, edges, *, field_size_m=3.0,
                  fence_height_m=.015, camera_height_m=.300, floor_roi=None,
                  depth_to_rgb_rotation=None, depth_to_rgb_translation_m=None):
    """Report the RGB optical center and orientation in field coordinates.

    Depth represents optical-axis Z. Edges are image segments whose labeled
    exterior fence faces meet at a known field corner. See the CLI's input schema.
    """
    if depth_mm.dtype != np.uint16 or depth_mm.shape != (depth_cal.height, depth_cal.width):
        raise ValueError("Depth must be a calibrated-resolution uint16 array in mm")
    if (not all(math.isfinite(v) for v in (field_size_m, fence_height_m, camera_height_m))
            or not 0 < fence_height_m < camera_height_m < field_size_m):
        raise ValueError("invalid field dimensions or camera height")
    if len(edges) != 2 or any(edge.get("side") not in NORMALS for edge in edges):
        raise ValueError("select two identified outer fence sides")
    field_normals = np.array([NORMALS[edge["side"]] for edge in edges])
    if field_normals[0] @ field_normals[1]:
        raise PoseUnavailable("one edge from each field axis is required")
    rotation, translation = calibrated_transform(depth_to_rgb_rotation, depth_to_rgb_translation_m)

    up, floor = fit_floor_plane(depth_mm, depth_cal, rotation, translation, camera_height_m, floor_roi)
    forward = np.array([0, 0, 1.]) - up * up[2]
    forward /= np.linalg.norm(forward)
    left = np.cross(up, forward)
    local_basis = np.stack((forward, left, up))
    distances, angles, details = [], [], []
    for edge, field_normal in zip(edges, field_normals):
        if edge["level"] not in ("bottom", "top"):
            raise ValueError("each edge level must be bottom or top")
        height = fence_height_m if edge["level"] == "top" else 0.0
        pixels = np.asarray(edge["pixels"], dtype=np.float64)
        if (pixels.shape != (2, 2) or not np.isfinite(pixels).all()
                or np.any(pixels < 0) or np.any(pixels >= [rgb_cal.width, rgb_cal.height])):
            raise ValueError("RGB endpoints must be inside the image")
        if np.linalg.norm(pixels[1]-pixels[0]) < 20:
            raise PoseUnavailable("fence segment too short in the RGB image")
        rays = rgb_cal.rays(pixels)
        denominator = rays @ up
        if np.any(denominator >= -.035):
            raise PoseUnavailable("fence segment is too close to the floor horizon")
        points = rays * ((height-camera_height_m)/denominator)[:, None]
        xy = points @ local_basis[:2].T
        if np.any(np.linalg.norm(xy, axis=1) > field_size_m * math.sqrt(2) + .10):
            raise PoseUnavailable("projected fence segment has implausible range")
        delta = xy[1]-xy[0]
        length = np.linalg.norm(delta)
        if length < .18:
            raise PoseUnavailable("projected fence segment is too short")
        inward = np.array([-delta[1], delta[0]]) / length
        offset = float(inward @ xy.mean(axis=0))
        if offset > 0:
            inward = -inward
        distance = abs(offset)
        if not .025 < distance < field_size_m:
            raise PoseUnavailable("camera is outside the usable interior for this side")
        angles.append(math.atan2(field_normal[1], field_normal[0]) - math.atan2(inward[1], inward[0]))
        distances.append(distance - (field_size_m if edge["side"].endswith("max") else 0))
        details.append(dict(side=edge["side"], edge_level=edge["level"],
                            field_wall_distance_m=distance, segment_length_m=float(length)))

    direction = np.exp(1j*np.array(angles))
    disagreement = abs(np.angle(direction[0] / direction[1]))
    if disagreement > math.radians(9):
        raise PoseUnavailable("two fence edges disagree on camera bearing")
    heading = float(np.angle(direction.sum()))
    c, s = math.cos(heading), math.sin(heading)
    world_from_rgb = np.array([[c,-s,0], [s,c,0], [0,0,1]]) @ local_basis
    xy = np.linalg.solve(field_normals, distances)
    return {
        "valid": True,
        "camera_xyz_m": [*xy.tolist(), camera_height_m],
        "yaw_deg_ccw_from_field_x": math.degrees(heading),
        "pitch_down_deg": math.degrees(math.asin(float(-up[2]))),
        "rotation_field_from_rgb": world_from_rgb.tolist(),
        "edge_heading_disagreement_deg": math.degrees(disagreement),
        "floor": floor,
        "edges": details,
    }
