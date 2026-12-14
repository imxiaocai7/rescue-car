import ctypes as ct
from pathlib import Path
try:
    _fit = ct.CDLL(str(Path(__file__).with_name("fit_fast.so"))).fit_segment
    _fit.argtypes = [ct.c_int, ct.c_void_p, ct.c_void_p, ct.c_void_p]
    _fit.restype = None
except (AttributeError, OSError):
    _fit = None
import cv2
import numpy as np
import onnxruntime as ort

SIZE = (320, 192)


class WallBandDetector:
    def __init__(self, model_path):
        options = ort.SessionOptions()
        options.intra_op_num_threads = 2
        options.inter_op_num_threads = 1
        self.session = ort.InferenceSession(str(model_path), sess_options=options,
                                            providers=["CPUExecutionProvider"])

    def detect(self, image_bgr):
        height, width = image_bgr.shape[:2]
        rgb = cv2.resize(image_bgr, SIZE, interpolation=cv2.INTER_AREA)[:, :, ::-1]
        tensor = np.ascontiguousarray(rgb.transpose(2, 0, 1)[None], dtype=np.float32) / 255.0
        probability = self.session.run(["probability"], {"rgb": tensor})[0][0, 0]
        return fit_lines(probability, width, height)


def fit_lines(prob, width, height):
    """Use the center of each confident column and fit one or two straight sections."""
    strength = prob.max(axis=0)
    x = np.flatnonzero(strength >= 0.42)
    if len(x) < 24:
        return []
    y0 = prob[:, x].argmax(axis=0)
    rows = np.arange(prob.shape[0])[:, None]
    weights = prob[:, x] * (np.abs(rows - y0) <= 5)
    y = (rows * weights).sum(axis=0) / weights.sum(axis=0)

    if _fit:
        xd = np.ascontiguousarray(x, dtype=np.float64)
        yd = np.ascontiguousarray(y, dtype=np.float64)
        result = (ct.c_double * 3)()
        xp, yp = xd.ctypes.data, yd.ctypes.data

    def fit(start, end):
        if _fit:
            _fit(end-start, xp+8*start, yp+8*start, ct.addressof(result))
            return tuple(result)
        xs, ys = x[start:end], y[start:end]
        slope, offset = np.polyfit(xs, ys, 1)
        for _ in range(2):
            residual = np.abs(ys - (slope * xs + offset))
            keep = residual <= max(2.0, float(np.median(residual)) * 2.5)
            if keep.sum() >= 10:
                slope, offset = np.polyfit(xs[keep], ys[keep], 1)
        error = np.minimum(np.abs(ys - (slope * xs + offset)), 10).sum()
        return slope, offset, float(error)

    left, right = float(x[0]), float(x[-1])
    if left <= 4:
        left = 0
    if right >= SIZE[0] - 5:
        right = SIZE[0] - 1
    single = fit(0, len(x))
    sections = [(single, left, right)]
    best = single[2]
    for split in range(24, len(x) - 23, 2):
        a, b = fit(0, split), fit(split, len(x))
        slope_delta = a[0] - b[0]
        if abs(slope_delta) < 0.065:
            continue
        corner = (b[1] - a[1]) / slope_delta
        if abs(corner - (x[split - 1] + x[split]) / 2) > 18 or not left + 18 < corner < right - 18:
            continue
        score = a[2] + b[2] + len(x) * 0.45
        if score < best:
            best = score
            sections = [(a, left, corner), (b, corner, right)]

    lines = []
    for (slope, offset, _), start, end in sections:
        a = (round(start * (width - 1) / (SIZE[0] - 1)), round((slope * start + offset) * height / SIZE[1]))
        b = (round(end * (width - 1) / (SIZE[0] - 1)), round((slope * end + offset) * height / SIZE[1]))
        visible, p1, p2 = cv2.clipLine((0, 0, width, height), a, b)
        if visible:
            lines.append((p1, p2))
    return lines

