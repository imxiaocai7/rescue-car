import cv2
import numpy as np
import onnxruntime as ort
from wall_band_runtime import fit_lines
from zone_quad_cv import purple_strength, quad_from_hull, refine_zone_quad

SIZE = (320, 192)
LABELS = ("wall_top", "wall_bottom", "red_zone", "blue_zone")
COLORS = ((90, 245, 80), (30, 210, 255), (65, 60, 255), (255, 155, 70))


class FieldRGBDDetector:
    def __init__(self, model_path):
        options = ort.SessionOptions()
        options.intra_op_num_threads = 2
        options.inter_op_num_threads = 1
        self.session = ort.InferenceSession(str(model_path), sess_options=options,
                                            providers=["CPUExecutionProvider"])

    def predict_masks(self, image, aligned_depth):
        height, width = image.shape[:2]
        if aligned_depth.shape != (height, width):
            raise ValueError("Depth must be aligned to the RGB image")
        color = cv2.resize(image, SIZE, interpolation=cv2.INTER_AREA)[:, :, ::-1]
        depth = cv2.resize(aligned_depth, SIZE, interpolation=cv2.INTER_NEAREST)
        depth = np.where(np.isfinite(depth) & (depth > 0), np.minimum(depth, 5000), 0)
        tensor = np.empty((1, 4, SIZE[1], SIZE[0]), dtype=np.float32)
        tensor[0, :3] = color.transpose(2, 0, 1).astype(np.float32) / 255
        tensor[0, 3] = depth / 5000
        return self.session.run(["probability"], {"rgbd": tensor})[0][0]

    def detect(self, image, aligned_depth, *, refine_zones=False):
        height, width = image.shape[:2]
        maps = self.predict_masks(image, aligned_depth)
        lab = cv2.cvtColor(image, cv2.COLOR_BGR2LAB).astype(np.float32) if refine_zones else None
        purple = purple_strength(image) if refine_zones else None
        result = {}
        for i, (label, mask) in enumerate(zip(LABELS, maps)):
            if i < 2:
                result[label] = fit_lines(mask, width, height)
            else:
                seed = fit_quad(mask, width, height, allow_hull_seed=refine_zones)
                result[label] = refine_zone_quad(lab, seed, purple=purple)[0] if seed and lab is not None else seed
        return result


def draw_field_rgbd(image, geometry):
    for label, color in zip(LABELS, COLORS):
        points = geometry.get(label, [])
        if not points:
            continue
        if label.endswith("_zone"):
            cv2.polylines(image, [np.asarray(points, dtype=np.int32)], True, color, 2, cv2.LINE_AA)
        else:
            for start, end in points:
                cv2.line(image, start, end, color, 2, cv2.LINE_AA)


def fit_quad(probability, width, height, *, allow_hull_seed=False):
    contours, _ = cv2.findContours((probability >= 0.5).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return []
    contour = max(contours, key=cv2.contourArea)
    if cv2.contourArea(contour) < 24:
        return []
    hull = cv2.convexHull(contour)
    perimeter = cv2.arcLength(hull, True)
    for fraction in (0.006, 0.01, 0.016, 0.025, 0.035, 0.05):
        vertices = cv2.approxPolyDP(hull, perimeter * fraction, True).reshape(-1, 2)
        if len(vertices) == 4:
            break
        if len(vertices) < 4:
            break
    else:
        vertices = None
    if vertices is None or len(vertices) != 4:
        vertices = quad_from_hull(hull) if allow_hull_seed else None
    if vertices is None:
        return []
    return np.rint(vertices * [(width-1)/(SIZE[0]-1), (height-1)/(SIZE[1]-1)]).astype(int).tolist()


