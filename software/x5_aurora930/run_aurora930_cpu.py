"""Capture Aurora 930 RGB frames on X5 and run the existing ONNX detector."""

import argparse
import ctypes as ct
import json
from pathlib import Path
import time

import cv2
import numpy as np

from vision_cpu import Detector, NAMES, annotate


class AuroraFrame(ct.Structure):
    _fields_ = [('data', ct.POINTER(ct.c_uint8)), ('size', ct.c_int),
                ('width', ct.c_int), ('height', ct.c_int), ('index', ct.c_int),
                ('format', ct.c_int), ('timestamp', ct.c_uint64)]


def decode_frame(frame):
    width, height = frame.width, frame.height
    if (width, height) != (640, 400) or not frame.data:
        raise ValueError(f'unexpected RGB frame {width}x{height} format={frame.format}')
    pixels = width * height
    if frame.format == 7 and frame.size == pixels * 3 // 2:  # NV12 mode selected by the bridge
        packed = np.ctypeslib.as_array(frame.data, (frame.size,)).reshape(height * 3 // 2, width)
        return cv2.cvtColor(packed, cv2.COLOR_YUV2BGR_NV12)
    raise ValueError(f'unexpected RGB frame format={frame.format} size={frame.size}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bridge', required=True, type=Path)
    parser.add_argument('--model', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path, help='new run directory')
    parser.add_argument('--duration', type=float, default=30)
    parser.add_argument('--threads', type=int, default=4)
    parser.add_argument('--show', action='store_true', help='open preview on the X5 desktop')
    parser.add_argument('--save-sample', action='store_true', help='save the first frame with the most distinct trained classes')
    args = parser.parse_args()
    if not np.isfinite(args.duration) or args.duration <= 0:
        parser.error('duration must be positive and finite')

    args.output.mkdir(parents=True, exist_ok=False)
    detector = Detector(args.model, args.threads)
    bridge = ct.CDLL(str(args.bridge.resolve()))
    bridge.aurora930_open.argtypes = []
    bridge.aurora930_open.restype = ct.c_void_p
    bridge.aurora930_read.argtypes = [ct.c_void_p, ct.POINTER(AuroraFrame), ct.c_uint32]
    bridge.aurora930_read.restype = ct.c_int
    bridge.aurora930_close.argtypes = [ct.c_void_p]
    bridge.aurora930_close.restype = None
    handle = bridge.aurora930_open()
    if not handle:
        raise RuntimeError('Aurora 930 open failed; see SDK diagnostic above')

    window = 'X5 Aurora 930 - rescue vision (Q to stop)'
    window_created = False
    timings = []
    counts = [0] * len(NAMES)
    best_classes = -1
    sample = None
    error = None
    started = last_frame = time.monotonic()
    try:
        if args.show:
            cv2.namedWindow(window, cv2.WINDOW_NORMAL)
            window_created = True
            cv2.resizeWindow(window, 960, 600)
        with (args.output / 'detections.jsonl').open('x', encoding='utf-8') as log:
            while time.monotonic() - started < args.duration:
                frame = AuroraFrame()
                status = bridge.aurora930_read(handle, ct.byref(frame), 500)
                received = time.monotonic()
                if status == 0:
                    last_frame = received
                    image = decode_frame(frame)
                    detections, timing = detector.infer(image)
                    timings.append(timing['total_ms'])
                    classes = {int(row[5]) for row in detections if int(row[5]) < 4}
                    for row in detections:
                        counts[int(row[5])] += 1
                    item = {'frame': frame.index, 'sdk_timestamp_raw': frame.timestamp,
                            'received_monotonic_s': received, 'format': frame.format,
                            'detections': detections.tolist(), **timing}
                    log.write(json.dumps(item) + '\n')
                    log.flush()
                    if args.save_sample and len(classes) > best_classes:
                        best_classes = len(classes)
                        sample = (image, detections)
                    if len(timings) == 1 or len(timings) % 30 == 0:
                        print(json.dumps({'frames': len(timings), 'classes': [NAMES[i] for i in sorted(classes)],
                                          'rgb_format': frame.format, **timing}), flush=True)
                    if window_created:
                        cv2.imshow(window, annotate(image, detections))
                elif received - last_frame > 8:
                    raise TimeoutError(f'No RGB frames for 8 seconds (SDK status {status})')
                if window_created:
                    key = cv2.waitKey(1) & 0xFF
                    if key in (27, ord('q'), ord('Q')) or (timings and cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1):
                        break
    except (OSError, RuntimeError, ValueError, cv2.error) as failure:
        error = str(failure)
    except KeyboardInterrupt:
        error = 'interrupted'
    finally:
        elapsed = time.monotonic() - started
        bridge.aurora930_close(handle)
        if window_created:
            cv2.destroyAllWindows()

    if sample is not None:
        image, detections = sample
        if not cv2.imwrite(str(args.output / 'sample_rgb.png'), image) or not cv2.imwrite(
                str(args.output / 'sample_detected.jpg'), annotate(image, detections)):
            error = error or 'could not save sample'
    summary = {'source': 'Aurora 930 RGB via Deptrum ARM64 SDK', 'frames': len(timings),
               'elapsed_s': elapsed, 'processed_fps': len(timings) / elapsed,
               'classes': dict(zip(NAMES, counts)), 'error': error,
               'pipeline_ms_p50': float(np.median(timings)) if timings else None,
               **detector.metadata}
    (args.output / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n', encoding='utf-8')
    print(json.dumps(summary), flush=True)
    return 0 if timings and error is None else 1


if __name__ == '__main__':
    raise SystemExit(main())
