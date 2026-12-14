"""Frozen rescue ONNX inference using CPUExecutionProvider, without Torch."""

import hashlib
from pathlib import Path
import time

import cv2
import numpy as np

MODEL_SHA256 = '850f38aa6871236b1883976b294c1dbd6667bfa8c9a3ddf422b6e6f8a478b305'
NAMES = ('ordinary_material', 'core_material', 'casualty', 'danger_object', 'opponent_robot')
SIZE, CONF, IOU, MAX_DET = 320, .35, .70, 300


def preprocess(image):
    if image is None or image.dtype != np.uint8 or image.ndim != 3 or image.shape[2] != 3 or min(image.shape[:2]) == 0:
        raise ValueError('expected nonempty uint8 BGR image')
    h, w = image.shape[:2]
    gain = min(SIZE / h, SIZE / w)
    rw, rh = round(w * gain), round(h * gain)
    left, top = round((SIZE - rw) / 2 - .1), round((SIZE - rh) / 2 - .1)
    resized = cv2.resize(image, (rw, rh), interpolation=cv2.INTER_LINEAR) if (rw, rh) != (w, h) else image
    padded = cv2.copyMakeBorder(resized, top, SIZE - rh - top, left, SIZE - rw - left,
                                cv2.BORDER_CONSTANT, value=(114, 114, 114))
    return np.ascontiguousarray(padded[..., ::-1].transpose(2, 0, 1)[None], dtype=np.float32) / 255.0


def postprocess(raw, original_shape, iou=IOU):
    if raw.shape != (1, 9, 2100) or not np.isfinite(raw).all():
        raise ValueError('decoded model output must be finite [1,9,2100]')
    candidates = raw[0].T
    classes = candidates[:, 4:].argmax(axis=1)
    scores = candidates[np.arange(len(candidates)), classes + 4]
    selected = np.flatnonzero(scores > CONF)
    if not len(selected):
        return np.empty((0, 6), dtype=np.float32)
    xywh = candidates[selected, :4]
    if (xywh[:, 2:] < 0).any():
        raise ValueError('negative candidate width/height')
    boxes = np.concatenate((xywh[:, :2] - xywh[:, 2:] / 2,
                            xywh[:, :2] + xywh[:, 2:] / 2), axis=1)
    scores, classes = scores[selected], classes[selected]
    order = np.argsort(-scores, kind='stable')
    keep = []
    while len(order) and len(keep) < MAX_DET:
        current = order[0]
        keep.append(current)
        rest = order[1:]
        low = np.maximum(boxes[current, :2], boxes[rest, :2])
        high = np.minimum(boxes[current, 2:], boxes[rest, 2:])
        intersection = np.maximum(high - low, 0).prod(axis=1)
        area = np.maximum(boxes[:, 2:] - boxes[:, :2], 0).prod(axis=1)
        overlap = intersection / (area[current] + area[rest] - intersection + 1e-7)
        order = rest[(classes[rest] != classes[current]) | (overlap <= iou)]
    result = np.concatenate((boxes[keep], scores[keep, None], classes[keep, None]), axis=1).astype(np.float32)
    h, w = original_shape[:2]
    gain = min(SIZE / h, SIZE / w)
    px, py = round((SIZE - w * gain) / 2 - .1), round((SIZE - h * gain) / 2 - .1)
    result[:, [0, 2]] = np.clip((result[:, [0, 2]] - px) / gain, 0, w)
    result[:, [1, 3]] = np.clip((result[:, [1, 3]] - py) / gain, 0, h)
    return result


class Detector:
    def __init__(self, model_path, threads=4):
        import onnxruntime as ort
        self.path = Path(model_path)
        self.sha256 = hashlib.sha256(self.path.read_bytes()).hexdigest()
        if self.sha256 != MODEL_SHA256:
            raise ValueError('model differs from audited decoded_float.onnx')
        if type(threads) is not int or not 1 <= threads <= 8:
            raise ValueError('threads must be 1..8')
        options = ort.SessionOptions()
        options.intra_op_num_threads = threads
        options.inter_op_num_threads = 1
        self.session = ort.InferenceSession(str(self.path), sess_options=options,
                                            providers=['CPUExecutionProvider'])
        inputs, outputs = self.session.get_inputs(), self.session.get_outputs()
        if (len(inputs) != 1 or inputs[0].shape != [1, 3, 320, 320] or inputs[0].type != 'tensor(float)'
                or len(outputs) != 1 or outputs[0].shape != [1, 9, 2100]):
            raise ValueError('ONNX input/output contract mismatch')
        self.input_name = inputs[0].name
        self.metadata = {'backend': 'onnxruntime_cpu', 'onnxruntime': ort.__version__,
                         'numpy': np.__version__, 'opencv': cv2.__version__, 'threads': threads,
                         'model_sha256': self.sha256, 'input_size': SIZE, 'conf': CONF, 'nms_iou': IOU,
                         'names': NAMES, 'untrained_class_ids': [4], 'bpu_used': False}


        import os
        import hashlib as checksum
        self.backend = 'CPU'
        if os.getenv('X5_BPU','1') == '1' and checksum.sha256(Path(model_path).read_bytes()).hexdigest() == '850f38aa6871236b1883976b294c1dbd6667bfa8c9a3ddf422b6e6f8a478b305':
            try:
                from own_bpu.bpu_session import Session
                binary = Path(__file__).parent / 'own_bpu' / 'items.bin'
                if checksum.sha256(binary.read_bytes()).hexdigest() != 'ad8bc978c4a4409ce0c0c73ef70c2ea5ec3cab0733b7d6092039f2b1e799a4e5':
                    raise ValueError('Model checksum mismatch')
                self.session = Session(binary)
                self.backend = 'BPU'
            except Exception as exc:
                print('CPU fallback for items:',exc,flush=True)

        self.metadata.update(backend=self.backend,bpu_used=self.backend=='BPU',
                             nms_iou=.45 if self.backend=='BPU' else IOU)

    def infer(self, image):
        t0 = time.perf_counter()
        tensor = preprocess(image)
        t1 = time.perf_counter()
        raw = self.session.run(None, {self.input_name: tensor})[0]
        t2 = time.perf_counter()
        detections = postprocess(raw, image.shape, self.metadata['nms_iou'])
        t3 = time.perf_counter()
        return detections, {'preprocess_ms': (t1-t0)*1000, 'inference_ms': (t2-t1)*1000,
                            'postprocess_ms': (t3-t2)*1000, 'total_ms': (t3-t0)*1000}


def annotate(image, detections):
    shown = image.copy()
    for x0, y0, x1, y1, score, kind in detections:
        kind = int(kind)
        color = ((40, 190, 40), (50, 50, 50), (0, 140, 255), (255, 180, 50), (160, 50, 200))[kind]
        cv2.rectangle(shown, (round(float(x0)), round(float(y0))), (round(float(x1)), round(float(y1))), color, 2)
        text = f'{NAMES[kind]} {score:.2f}' + (' UNTRAINED' if kind == 4 else '')
        cv2.putText(shown, text, (max(0, round(float(x0))), max(12, round(float(y0))-4)),
                    cv2.FONT_HERSHEY_SIMPLEX, .35, color, 1, cv2.LINE_AA)
    return shown
