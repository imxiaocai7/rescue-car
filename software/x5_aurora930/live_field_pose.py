"""Initialize the field frame once and track it from measured depth walls."""

from itertools import combinations

import numpy as np

from field_depth_localization import (
    associate_walls_with_prior, fits_measured_plane, solve_field_constraints,
)
from field_rgbd_pose import NORMALS


FIELD_SIZE_M = (3., 3.)


class LiveFieldPose:
    def __init__(self):
        self.prior = None
        self.heading = 90.

    @staticmethod
    def assign_from_heading(walls, heading, gate_deg=30):
        """Use the initial forward direction to name walls without a position prior."""
        yaw = np.deg2rad(heading)
        c, s = np.cos(yaw), np.sin(yaw)
        rotation = np.array([[c, -s], [s, c]])
        matches = {side: [] for side in NORMALS}
        for wall in walls:
            if not 0 < wall["distance_m"] < max(FIELD_SIZE_M):
                continue
            normal = rotation @ wall["inward_normal_forward_left"]
            side = max(NORMALS, key=lambda name: normal @ NORMALS[name])
            if normal @ NORMALS[side] >= np.cos(np.deg2rad(gate_deg)):
                matches[side].append(wall)
        assignments = {}
        for side, candidates in matches.items():
            if candidates:
                strongest = max(candidates, key=lambda wall: wall["span_m"])
                if all(other is strongest or fits_measured_plane(strongest, other)
                       for other in candidates):
                    assignments[side] = strongest["id"]
        return assignments

    @staticmethod
    def measure_walls(depth, rgb_cal, geometry):
        height, width = depth.shape
        walls = []
        for a, b in geometry["wall_top"]:
            a, b = sorted((a, b))
            if b[0] - a[0] < 20:
                continue
            for c, d in geometry["wall_bottom"]:
                c, d = sorted((c, d))
                left, right = max(0, a[0], c[0]), min(width - 1, b[0], d[0])
                if right - left < 20:
                    continue
                x = np.arange(left, right + 1, 2)
                top = np.interp(x, [a[0], b[0]], [a[1], b[1]])
                bottom = np.interp(x, [c[0], d[0]], [c[1], d[1]])
                span = bottom - top
                y = np.rint(top + np.array([.30, .50, .70])[:, None] * span).astype(int)
                x = np.broadcast_to(x, y.shape)
                good = (y >= 0) & (y < height) & (span >= 3) & (span <= 100)
                x, y = x[good], y[good]
                z = depth[y, x] * .001
                good = np.isfinite(z) & (z >= .15) & (z <= 4.4)
                if good.sum() < 30:
                    continue
                points = rgb_cal.rays(np.column_stack((x[good], y[good]))) * z[good, None]
                # With a level camera, optical Z is forward and optical -X is left.
                points = points[:, [2, 0]] * [1, -1]
                rng = np.random.default_rng(930)
                best = np.zeros(len(points), dtype=bool)
                for i, j in rng.integers(len(points), size=(96, 2)):
                    tangent = points[j] - points[i]
                    length = np.linalg.norm(tangent)
                    if length < .15:
                        continue
                    normal = np.array([-tangent[1], tangent[0]]) / length
                    inliers = np.abs((points - points[i]) @ normal) <= .025
                    if inliers.sum() > best.sum():
                        best = inliers
                if best.sum() < max(25, .55 * len(points)):
                    continue
                face = points[best]
                center = face.mean(axis=0)
                _, _, axes = np.linalg.svd(face - center, full_matrices=False)
                tangent, normal = axes
                along = (face - center) @ tangent
                lo, hi = np.percentile(along, [5, 95])
                if hi - lo < .20:
                    continue
                if center @ normal > 0:
                    normal = -normal
                distance = -float(center @ normal)
                if not any(abs(normal @ w["inward_normal_forward_left"]) > .99
                           and abs(distance - w["distance_m"]) < .06 for w in walls):
                    support_x = x[good][best]
                    edge_x = [int(support_x.min()), int(support_x.max())]
                    outline = [[u, round(np.interp(u, [a[0], b[0]], [a[1], b[1]]))]
                               for u in edge_x]
                    outline += [[u, round(np.interp(u, [c[0], d[0]], [c[1], d[1]]))]
                                for u in reversed(edge_x)]
                    angle = float(np.degrees(np.arctan2(tangent[1], tangent[0])))
                    walls.append({"id": len(walls), "distance_m": distance,
                                  "angle_deg_from_forward": (angle + 90) % 180 - 90,
                                  "outline_px": outline,
                                  "inward_normal_forward_left": normal.tolist(),
                                  "segment_forward_left_m": [list(center + lo*tangent),
                                                             list(center + hi*tangent)],
                                  "span_m": float(hi - lo)})
        return walls

    def solve_observation(self, walls):
        by_id = {wall["id"]: wall for wall in walls}
        prior_matches = {}
        if self.prior is not None:
            prior_matches, _ = associate_walls_with_prior(
                walls, [*self.prior[:2], self.heading], size_m=FIELD_SIZE_M,
                distance_gate_m=.35, heading_gate_deg=25)
        # An old position can miss walls after occlusion or travel along
        # a single visible wall. Recover using the tracked heading.
        heading_matches = self.assign_from_heading(
            walls, self.heading, gate_deg=30 if self.prior is None else 16)
        assignments = {**heading_matches, **prior_matches}
        pose = solve_field_constraints(walls, prior_matches, size_m=FIELD_SIZE_M)
        if pose["valid"]:
            return pose

        options = []
        for pair in combinations(assignments.items(), 2):
            candidate = solve_field_constraints(walls, dict(pair), size_m=FIELD_SIZE_M)
            if candidate["valid"]:
                options.append(candidate)
        if len(options) == 1:
            return options[0]
        if len(options) > 1:
            positions = np.array([option["camera_xy_m"] for option in options])
            if np.ptp(positions, axis=0).max() <= .08:
                return max(options, key=lambda option: sum(
                    by_id[i]["span_m"] for i in option["assignments"].values()))

        # If two wall directions disagree, retain only a uniquely supported axis.
        available = prior_matches or heading_matches
        if len(available) == 1:
            return solve_field_constraints(walls, available, size_m=FIELD_SIZE_M)
        if available and all(side[0] == next(iter(available))[0] for side in available):
            return solve_field_constraints(walls, available, size_m=FIELD_SIZE_M)
        return {"status": "unassigned", "valid": False, "camera_xy_m": [None, None],
                "yaw_deg_ccw_from_field_x": None, "assignments": {},
                "reason": "墙号或墙面方向有歧义"}

    def update_from_walls(self, walls):
        if not walls:
            return {"valid": False, "reason": "模型墙沿内没有可靠的墙面深度"}
        pose = self.solve_observation(walls)
        x, y = pose["camera_xy_m"]
        heading = pose["yaw_deg_ccw_from_field_x"]
        if pose["valid"]:
            self.heading = heading
            self.prior = [x, y, heading]
        elif pose["status"] == "partial":
            self.heading = heading
            if self.prior is not None:
                self.prior = [self.prior[0] if x is None else x,
                              self.prior[1] if y is None else y, heading]
            pose["reason"] = "仅测得一个方向的墙距"
        else:
            pose.setdefault("reason", "未能从初始朝向确认墙号")
        pose["camera_xy_m"] = [None if value is None else value - size / 2
                               for value, size in zip((x, y), FIELD_SIZE_M)]
        return pose

    def update(self, depth, rgb_cal, geometry):
        if depth is None or not geometry or not geometry.get("wall_top") or not geometry.get("wall_bottom"):
            return {"valid": False, "reason": "等待模型识别围墙上下沿及同步深度"}
        return self.update_from_walls(self.measure_walls(depth, rgb_cal, geometry))
