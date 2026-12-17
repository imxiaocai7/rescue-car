from pathlib import Path
import cv2
import numpy as np
import onnxruntime as ort
from wall_band_runtime import fit_lines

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


        import os
        import hashlib
        self.backend = 'CPU'
        if os.getenv('X5_BPU','1') == '1' and hashlib.sha256(Path(model_path).read_bytes()).hexdigest() == '49637d17cde9dd68cf31113a9a031bd5fcb838c0cc0d5a3835ff4ab4ecb54749':
            try:
                from own_bpu.bpu_session import Session
                binary = Path(__file__).parent / 'own_bpu' / 'field.bin'
                if hashlib.sha256(binary.read_bytes()).hexdigest() != 'd873d2a32869b45e3220d507c5a3852716a7e6578da67a98191beec9d4435a11':
                    raise ValueError('Model checksum mismatch')
                self.session = Session(binary)
                self.backend = 'BPU'
            except Exception as exc:
                print('CPU fallback for field:',exc,flush=True)

    def detect(self, image, aligned_depth, *, include_raw_zones=False):
        height, width = image.shape[:2]
        if aligned_depth.shape != (height, width):
            raise ValueError("Depth must be aligned to the RGB image")
        color = cv2.resize(image, SIZE, interpolation=cv2.INTER_AREA)[:, :, ::-1]
        depth = cv2.resize(aligned_depth, SIZE, interpolation=cv2.INTER_NEAREST)
        depth = np.where(np.isfinite(depth) & (depth > 0), np.minimum(depth, 5000), 0)
        tensor = np.empty((1, 4, SIZE[1], SIZE[0]), dtype=np.float32)
        tensor[0, :3] = color.transpose(2, 0, 1).astype(np.float32) / 255
        tensor[0, 3] = depth / 5000
        maps = self.session.run(["probability"], {"rgbd": tensor})[0][0]
        geometry = {label: fitter(mask, width, height) for label, fitter, mask in
                zip(LABELS, (fit_lines, fit_lines, fit_quad, fit_quad), maps)}

        if include_raw_zones:
            return geometry, raw_zone_boxes(maps, width, height)
        return geometry


def raw_zone_boxes(maps, width, height):
    """Box the largest thresholded component before geometric filtering."""
    boxes = {}
    for label, probability in zip(LABELS[2:], maps[2:]):
        mask = (probability >= 0.5).astype(np.uint8)
        count, _, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        if count <= 1:
            continue
        x, y, w, h, _ = stats[1 + np.argmax(stats[1:, cv2.CC_STAT_AREA])]
        sx, sy = width / mask.shape[1], height / mask.shape[0]
        boxes[label] = (int(x * sx), int(y * sy),
                        min(width - 1, int(np.ceil((x + w) * sx)) - 1),
                        min(height - 1, int(np.ceil((y + h) * sy)) - 1))
    return boxes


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


def fit_quad(probability, width, height):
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
            return []
    else:
        return []
    return np.rint(vertices * [(width-1)/(SIZE[0]-1), (height-1)/(SIZE[1]-1)]).astype(int).tolist()


