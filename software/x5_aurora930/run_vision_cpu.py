"""Static regression or OpenMV -> X5 CPU detection, with raw timing evidence."""

import argparse
import json
from pathlib import Path
import sys
import time

import cv2
import numpy as np

from vision_cpu import Detector, annotate

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'pc'))
from openmv_usb import OpenMVUSB


def write_json(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')


def compare(reference, actual):
    reference, actual = np.asarray(reference).reshape(-1, 6), np.asarray(actual).reshape(-1, 6)
    if len(reference) != len(actual):
        return {'passed': False, 'reason': 'count', 'reference_count': len(reference), 'actual_count': len(actual)}
    unused = set(range(len(actual)))
    max_box = max_score = 0.0
    for row in reference:
        candidates = [i for i in unused if int(actual[i, 5]) == int(row[5])]
        if not candidates:
            return {'passed': False, 'reason': 'class'}
        best = min(candidates, key=lambda i: float(np.abs(actual[i, :4] - row[:4]).max()))
        unused.remove(best)
        max_box = max(max_box, float(np.abs(actual[best, :4] - row[:4]).max()))
        max_score = max(max_score, float(abs(actual[best, 4] - row[4])))
    return {'passed': max_box <= .05 and max_score <= .0001, 'max_box_delta_px': max_box,
            'max_score_delta': max_score, 'count': len(actual)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', type=Path, required=True)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--regression', type=Path, help='golden JSON, image paths relative to it')
    source.add_argument('--port', help='explicit OpenMV USBDBG device path')
    parser.add_argument('--output', type=Path, required=True, help='new run directory')
    parser.add_argument('--duration', type=float, default=30)
    parser.add_argument('--threads', type=int, default=4)
    parser.add_argument('--save-interval', type=float, default=2)
    parser.add_argument('--headless', action='store_true', help='explicit unattended diagnostics only')
    parser.add_argument('--record', action='store_true', help='save scene images after operator has checked framing')
    args = parser.parse_args()
    if not np.isfinite(args.duration) or args.duration <= 0 or not np.isfinite(args.save_interval) or args.save_interval <= 0:
        parser.error('duration and save interval must be positive finite values')
    args.output.mkdir(parents=True, exist_ok=False)
    detector = Detector(args.model, args.threads)
    write_json(args.output/'runtime.json', detector.metadata)
    if args.regression:
        golden = json.loads(args.regression.read_text(encoding='utf-8'))
        if golden['model_sha256'] != detector.sha256 or not golden['images']:
            raise ValueError('wrong or empty regression contract')
        rows = []
        import hashlib
        for item in golden['images']:
            path = args.regression.parent/item['image']
            payload = path.read_bytes()
            if hashlib.sha256(payload).hexdigest() != item['sha256']:
                raise ValueError('regression image changed')
            image = cv2.imdecode(np.frombuffer(payload, np.uint8), cv2.IMREAD_COLOR)
            detections, timing = detector.infer(image)
            rows.append({'image': item['image'], **compare(item['detections'], detections), **timing})
        summary = {**detector.metadata, 'scope': 'old_validation_regression_not_independent_accuracy',
                   'images': len(rows), 'passed': all(r['passed'] for r in rows), 'rows': rows}
        write_json(args.output/'summary.json', summary)
        print(json.dumps({k:v for k,v in summary.items() if k!='rows'}), flush=True)
        return 0 if summary['passed'] else 1
    import serial
    count, saved, failure = 0, 0, None
    ram_started, cleanup = False, []
    per_class = [0]*5
    times = []
    started = None
    window = 'X5 OpenMV rescue vision - CPU (Q to stop)'
    window_created = False
    try:
        if not args.headless:
            cv2.namedWindow(window, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(window, 960, 720)
            waiting = np.zeros((240, 320, 3), np.uint8)
            cv2.putText(waiting, 'Initializing OpenMV...', (12, 120), cv2.FONT_HERSHEY_SIMPLEX, .5, (240, 240, 240), 1)
            cv2.imshow(window, waiting)
            cv2.waitKey(1)
            window_created = True
        with serial.Serial(args.port, 921600, timeout=.1, write_timeout=2) as port:
            camera = OpenMVUSB(port)
            write_json(args.output/'camera.json', camera.info())
            try:
                camera.stop_script()
                time.sleep(.1)
                camera.read_log()
                script = Path(__file__).resolve().parents[1]/'openmv/usb_preview.py'
                ram_started = True
                camera.execute(script.read_text(encoding='utf-8'))
                camera.enable_framebuffer(True)
                warmup = time.monotonic()
                startup_log = ''
                while 'RESCUE_USB_READY' not in startup_log:
                    camera.read_frame()
                    startup_log += camera.read_log()
                    if window_created:
                        cv2.waitKey(1)
                    if time.monotonic()-warmup > 12:
                        raise TimeoutError('OpenMV warmup not ready')
                    time.sleep(.02)
                (args.output/'camera_startup.log').write_text(startup_log, encoding='utf-8')
                started = last_frame = time.monotonic()
                last_saved = -float('inf')
                with (args.output/'detections.jsonl').open('w', encoding='utf-8') as log:
                    while time.monotonic()-started < args.duration:
                        before = time.monotonic()
                        frame = camera.read_frame()
                        received = time.monotonic()
                        if frame is None:
                            if received-last_frame > 10:
                                raise TimeoutError('camera stream missing for 10 seconds')
                            time.sleep(.005)
                            continue
                        last_frame = received
                        detections, timing = detector.infer(frame.image)
                        done = time.monotonic()
                        count += 1
                        times.append(timing['total_ms'])
                        for row in detections:
                            per_class[int(row[5])] += 1
                        item = {'sequence': count, 'camera_exposure_monotonic_ns': None,
                                'host_received_monotonic_ns': int(received*1e9), 'completed_monotonic_ns': int(done*1e9),
                                'usb_read_ms': (received-before)*1000, 'detections': detections.tolist(), **timing}
                        if args.record and received-last_saved >= args.save_interval:
                            raw_name, drawn_name = f'raw_{count:06d}.png', f'detected_{count:06d}.jpg'
                            if not cv2.imwrite(str(args.output/raw_name), frame.image) or not cv2.imwrite(str(args.output/drawn_name), annotate(frame.image, detections)):
                                raise OSError('cannot save evidence image')
                            item.update(raw_image=raw_name, annotated_image=drawn_name)
                            last_saved = received
                            saved += 1
                        log.write(json.dumps(item)+'\n')
                        if window_created:
                            cv2.imshow(window, annotate(frame.image, detections))
                            key = cv2.waitKey(1) & 0xFF
                            if key in (27, ord('q'), ord('Q')) or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                                break
                        if count == 1 or count % 30 == 0:
                            log.flush()
                            print(json.dumps({'frames': count, 'detections': len(detections), **timing}), flush=True)
            finally:
                for operation in (lambda: camera.enable_framebuffer(False), camera.stop_script):
                    try:
                        operation()
                    except OSError as error:
                        cleanup.append(str(error))
    except (OSError, RuntimeError, ValueError, cv2.error) as error:
        failure = str(error)
    except KeyboardInterrupt:
        failure = 'interrupted'
    finally:
        if window_created:
            cv2.destroyAllWindows()
    elapsed = time.monotonic()-started if started is not None else None
    summary = {**detector.metadata, 'scope': 'live_camera_cpu_smoke_test_not_accuracy_or_bpu_acceptance',
               'frames': count, 'saved_pairs': saved, 'elapsed_s': elapsed,
               'mean_processed_fps': count/elapsed if elapsed else None,
               'detections_by_class_including_repeated_frames': per_class,
               'pipeline_ms_p50': float(np.percentile(times,50)) if times else None,
               'pipeline_ms_p95': float(np.percentile(times,95)) if times else None,
               'error': failure, 'cleanup_errors': cleanup, 'ram_script_started': ram_started,
               'visible_window_requested': not args.headless, 'scene_recording_requested': args.record,
               'passed': count>0 and failure is None and not cleanup,
               'note': 'Host times are not sensor exposure time. No motion output. No persistent OpenMV script writes.'}
    write_json(args.output/'summary.json', summary)
    print(json.dumps(summary), flush=True)
    return 0 if summary['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
