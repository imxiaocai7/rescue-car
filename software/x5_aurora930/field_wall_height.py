"""Validate RGB fence edges using measured RGB-D geometry."""

import math

import cv2
import numpy as np

from field_rgbd_pose import PoseUnavailable, fit_floor_plane


class WallHeightCheck:
    """Frame-local RGB projection and ground plane for nominal 15 mm fence checks."""

    def __init__(self, depth, depth_cal, rgb_cal, rotation, translation, *,
                 camera_height_m=.300, max_pitch_deg=30):
        self.rgb_cal = rgb_cal
        self.up, self.floor = fit_floor_plane(depth, depth_cal, rotation, translation, camera_height_m)
        self.offset = self.floor["measured_rgb_height_m"]
        self.pitch_deg = math.degrees(math.asin(float(np.clip(-self.up[2], -1, 1))))
        if abs(self.pitch_deg) > max_pitch_deg:
            raise PoseUnavailable(f"pitch {self.pitch_deg:.1f} deg outside +/-{max_pitch_deg:g} deg")
        y, x = np.mgrid[:depth_cal.height:2, :depth_cal.width:2]
        z = depth[y, x].astype(np.float64) / 1000
        good = (z >= .15) & (z <= 3.)
        rays = depth_cal.rays(np.column_stack((x[good], y[good])))
        points = (rays * z[good, None]) @ rotation.T + translation
        points = points[points[:, 2] > .10]
        uv, _ = cv2.projectPoints(points, np.zeros(3), np.zeros(3), rgb_cal.matrix, rgb_cal.distortion)
        uv = uv.reshape(-1, 2)
        inside = ((uv >= 0) & (uv < [rgb_cal.width, rgb_cal.height])).all(axis=1)
        self.uv = uv[inside]
        self.points = points[inside]

    def check_pair(self, upper_xy, lower_xy, *, fence_height_m=.015, tolerance_m=.015):
        if (not math.isfinite(fence_height_m) or not math.isfinite(tolerance_m) or
                not 0 < fence_height_m < 3 or not 0 < tolerance_m <= min(.015, fence_height_m)):
            raise ValueError("require a positive fence height and tolerance no greater than 15 mm or the fence height")
        upper, lower = (np.asarray(edge, dtype=np.float64) for edge in (upper_xy, lower_xy))
        start, end = max(upper[0,0],lower[0,0]), min(upper[1,0],lower[1,0])
        if end-start < 36:
            return None
        u, v = self.uv.T
        top_y = np.interp(u, upper[:,0], upper[:,1])
        bottom_y = np.interp(u, lower[:,0], lower[:,1])
        inset = (bottom_y-top_y) * .12
        inside = (u > start+4) & (u < end-4) & (v > top_y+inset) & (v < bottom_y-inset)
        cloud = self.points[inside]
        if len(cloud) < 24:
            return None

        # Fit a vertical plane from measured depth across the visible white strip.
        # Its height is not constrained during fitting.
        rng = np.random.default_rng(402)
        subset = cloud[rng.choice(len(cloud), min(len(cloud),850), replace=False)]
        best = np.zeros(len(subset),dtype=bool)
        for _ in range(72):
            a, b = subset[rng.choice(len(subset),2,replace=False)]
            normal = np.cross(self.up,b-a)
            norm = np.linalg.norm(normal)
            if norm < .14:
                continue
            normal /= norm
            residual = np.einsum("ij,j->i", subset-a, normal)
            hits = np.abs(residual) <= .020
            if hits.sum() > best.sum():
                best = hits
        if best.sum() < max(24,len(subset)*.56):
            return None
        face = subset[best]
        center = face.mean(axis=0)
        flat = face-center
        flat -= np.einsum("ij,j->i",flat,self.up)[:,None]*self.up
        _, _, basis = np.linalg.svd(flat,full_matrices=False)
        axis = basis[0]
        if np.percentile(flat @ axis,95)-np.percentile(flat @ axis,5) < .14:
            return None
        normal = np.cross(self.up,axis)
        normal /= np.linalg.norm(normal)
        observed = face @ self.up + self.offset
        if np.mean((observed >= -tolerance_m) & (observed <= fence_height_m+tolerance_m)) < .82:
            return None
        min_vertical_extent = max(.003, min(.016, .30 * fence_height_m))
        if np.percentile(observed,90)-np.percentile(observed,10) < min_vertical_extent:
            return None

        # Plane and height checks alone can extrapolate from one small patch.
        # Verify support across the span that will actually be drawn.
        face_heights = cloud @ self.up + self.offset
        on_face = (np.abs((cloud - center) @ normal) <= .020) & (
            (face_heights >= -tolerance_m) &
            (face_heights <= fence_height_m + tolerance_m)
        )
        bin_count = 5
        fractions = (u[inside][on_face] - (start + 4)) / (end - start - 8)
        bins = np.minimum((fractions * bin_count).astype(int), bin_count - 1)
        supported = np.bincount(bins, minlength=bin_count) >= 3
        if not (supported[0] and supported[-1] and np.count_nonzero(supported) >= 4):
            return None

        # Read the height at the RGB lines by intersecting their rays with the
        # measured wall plane, rather than projecting onto an assumed height.
        measured = []
        for pixels, expected in ((upper,fence_height_m),(lower,0.)):
            x = np.linspace(start+3,end-3,15)
            ar = self.rgb_cal.rays(np.column_stack((x,np.interp(x,pixels[:,0],pixels[:,1]))))
            denominator = ar @ normal
            if np.any(np.abs(denominator)<.05):
                return None
            scale = (center @ normal)/denominator
            if np.any((scale<.10) | (scale>3.25)):
                return None
            heights = (ar*scale[:,None]) @ self.up + self.offset
            if np.mean(np.abs(heights-expected)<=tolerance_m) < .8:
                return None
            measured.append(float(np.median(heights)*1000))
        return dict(top_height_mm=round(measured[0],1),bottom_height_mm=round(measured[1],1),
                    depth_inliers=int(best.sum()),depth_supported_bins=int(np.count_nonzero(supported)),
                    height_verified=True)
