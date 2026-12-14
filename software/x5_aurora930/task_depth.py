"""Read synchronized raw Aurora RGB-D pairs and project depth into RGB."""

import ctypes as ct
import json
import time

import cv2
import numpy as np

from field_rgbd_pose import Calibration, calibrated_transform
from run_aurora930_cpu import AuroraFrame, decode_frame


class TaskDepthCamera:
    def __init__(self, bridge_path, calibration_path):
        config = json.loads(calibration_path.read_text(encoding="utf-8"))
        depth = Calibration.from_dict(config["depth"])
        self.rgb = Calibration.from_dict(config["rgb"])
        self.depth = depth
        transform = config["depth_to_rgb"]
        self.rotation, self.translation = calibrated_transform(
            transform["rotation"], transform["translation_m"])
        self.wall_calibration = (depth, self.rgb, self.rotation, self.translation)
        self.shape = (depth.height, depth.width)
        y, x = np.indices(self.shape)
        self.rays = depth.rays(np.column_stack((x.ravel(), y.ravel())))
        self.bridge = ct.CDLL(str(bridge_path.resolve()))
        self.bridge.aurora930_open.restype = ct.c_void_p
        self.bridge.aurora930_close.argtypes = [ct.c_void_p]
        self.bridge.aurora930_read_pair.argtypes = [
            ct.c_void_p, ct.POINTER(AuroraFrame), ct.POINTER(AuroraFrame), ct.c_uint32]
        self.handle = self.bridge.aurora930_open()
        if not self.handle:
            raise RuntimeError("Aurora RGB-D open failed")

    def close(self):
        self.bridge.aurora930_close(self.handle)

    def read(self, last_frame, *, project_depth=True):
        rgb, depth = AuroraFrame(), AuroraFrame()
        if self.bridge.aurora930_read_pair(self.handle, ct.byref(rgb), ct.byref(depth), 500):
            if time.monotonic() - last_frame > 2:
                raise RuntimeError("Aurora RGB-D frame timeout")
            raise TimeoutError("waiting for paired frames")
        if rgb.index != depth.index or rgb.timestamp != depth.timestamp:
            raise TimeoutError("discarded RGB-D frames with different device index or timestamp")
        self.device_frame = (rgb.index, rgb.timestamp)
        image = decode_frame(rgb)
        aligned = None
        raw_depth = None
        if (depth.height, depth.width) == self.shape and depth.size == 2 * self.rays.shape[0]:
            if image.shape[:2] == (self.rgb.height, self.rgb.width):
                raw = np.frombuffer(ct.string_at(depth.data, depth.size), dtype="<u2")
                raw_depth = raw.reshape(self.shape).copy()
                if project_depth:
                    aligned = self.project(raw)
        return image, aligned, time.monotonic(), raw_depth

    def project(self, raw):
        if not hasattr(self, "_native"):
            from pathlib import Path
            self._native = None
            if np.size(self.rgb.distortion) == 5:
                try:
                    func = ct.CDLL(str(Path(__file__).with_name("depth_fast.so"))).project_depth
                    func.argtypes = [ct.c_int]*3 + [ct.c_void_p]*6
                    func.restype = None
                    self._params = [np.ascontiguousarray(a, dtype=np.float64) for a in
                                    (self.rays @ self.rotation.T, self.translation,
                                     self.rgb.matrix, self.rgb.distortion)]
                    self._native = func
                except (OSError, AttributeError):
                    pass
        if self._native and raw.size == len(self.rays) and raw.dtype == np.uint16:
            raw = np.ascontiguousarray(raw)
            aligned = np.full((self.rgb.height, self.rgb.width), np.inf, dtype=np.float32)
            self._native(raw.size, self.rgb.width, self.rgb.height, raw.ctypes.data,
                         *(a.ctypes.data for a in self._params), aligned.ctypes.data)
            return aligned
        return self.project_reference(raw)

    def project_reference(self, raw):
        valid = raw > 0
        points = self.rays[valid] * (raw[valid, None] * .001)
        points = points @ self.rotation.T + self.translation
        points = points[points[:, 2] > 0]
        aligned = np.full((self.rgb.height, self.rgb.width), np.inf, dtype=np.float32)
        if len(points):
            pixels, _ = cv2.projectPoints(points, np.zeros(3), np.zeros(3),
                                          self.rgb.matrix, self.rgb.distortion)
            x, y = np.rint(pixels.reshape(-1, 2)).astype(np.int32).T
            valid = (x >= 0) & (x < self.rgb.width) & (y >= 0) & (y < self.rgb.height)
            np.minimum.at(aligned, (y[valid], x[valid]), points[valid, 2] * 1000)
        return aligned


def center_depth_mm(aligned, box):
    if aligned is None:
        return -1
    x0, y0, x1, y1 = box
    x, y = round((x0 + x1) / 2), round((y0 + y1) / 2)
    height, width = aligned.shape
    if not (0 <= x < width and 0 <= y < height):
        return -1
    patch = aligned[max(0, y - 2):y + 3, max(0, x - 2):x + 3]
    valid = patch[np.isfinite(patch)]
    return round(float(np.median(valid))) if len(valid) >= 3 else -1
