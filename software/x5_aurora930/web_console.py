"""Local-only web console for Aurora 930 and F407 on the RDK X5."""

from __future__ import annotations

import argparse
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
from serial.tools import list_ports
import signal
import shutil
import subprocess
import sys
import threading
import time
import traceback

import cv2
import numpy as np

from auto_grab import (F407Link, SafetyError, annotate_state, camera_frame, proximity_score,
                       open_camera, select_initial_target, target_candidates)
from vision_cpu import Detector, NAMES
from field_rgbd_runtime import FieldRGBDDetector
from live_field_pose import LiveFieldPose
from zone_geometry import draw_zones, verified_zones
from grab_task import TaskAPI, TaskProgram, compile_task
from task_depth import TaskDepthCamera, center_depth_mm
from rgbd_recording import RGBDRecording


STAGE_NAMES = {
    "WAITING": "等待物块",
    "ALIGN": "PID 对准",
    "APPROACH": "缓慢接近",
    "PUSH": "推行物块",
    "CLOSE": "闭合夹爪",
    "RETURN": "倒放回程",
    "STANDBY": "待机",
    "DISARMED_PREVIEW": "预览模式",
    "STOPPED": "已停止",
    "ERROR": "故障停止",
    "DONE": "已完成",
}


def exclude_zones_inside_items(geometry, item_boxes):
    """Remove safety-zone candidates fully contained in a same-frame item box."""
    geometry = dict(geometry)
    for label in ("red_zone", "blue_zone"):
        polygon = geometry.get(label)
        if polygon and any(
            all(x0 <= x <= x1 and y0 <= y <= y1 for x, y in polygon)
            for x0, y0, x1, y1 in item_boxes
        ):
            geometry[label] = []
    return geometry


def draw_raw_zone_boxes(image, boxes):
    for label, color, title in (("red_zone", (45, 55, 255), "RED RAW"),
                                ("blue_zone", (255, 160, 40), "BLUE RAW")):
        if label in boxes:
            x0, y0, x1, y1 = boxes[label]
            cv2.rectangle(image, (x0, y0), (x1, y1), color, 1)
            cv2.putText(image, title, (x0, max(16, y0-5)),
                        cv2.FONT_HERSHEY_SIMPLEX, .50, color, 1, cv2.LINE_AA)


class RobotConsole:
    def __init__(self, bridge: Path, model: Path, serial_port: str,
                 baud: int, max_pwm: int,
                 min_confidence: float, output_root: Path):
        self.bridge_path = bridge.resolve()
        self.wall_detector = FieldRGBDDetector(Path(__file__).with_name("field_rgbd_finetuned_v2.onnx"))
        self.rgbd_calibration = Path("task_depth_calibration.json")
        self.recording = RGBDRecording(Path("runs/recordings"))
        self.model_path = model.resolve()
        self.serial_port = serial_port
        self.baud = baud
        self.max_pwm = max_pwm
        self.min_confidence = min_confidence
        self.output_root = output_root
        self.detector = Detector(self.model_path, threads=4)
        self.lock = threading.RLock()
        self.camera_stop = threading.Event()
        self.camera_thread: threading.Thread | None = None
        self.link: F407Link | None = None
        self.auto_process: subprocess.Popen | None = None
        self.auto_dir: Path | None = None
        self.auto_log = None
        self.mode = "manual"
        self.task_cancel = None
        self.task_frame = (0, [])
        self.latest_jpeg: bytes | None = None
        self.latest_raw_jpeg = None
        self.latest_zone_debug_jpeg = None
        self.status = {
            "mode": "manual", "stage": "手动控制", "camera": "starting",
            "items_backend": self.detector.backend, "field_backend": self.wall_detector.backend, "serial": "checking", "fps": 0.0, "target": None,
            "telemetry": None, "motor": {"left": 0, "right": 0},
            "error": None, "camera_error": None, "serial_error": None,
            "fault": None, "task_logs": [],
            "updated_unix": time.time(),
        }
        self._open_manual_link()
        self._start_camera()
        self.monitor_stop = threading.Event()
        self.monitor_thread = threading.Thread(target=self._monitor_auto,
                                              name="auto-status-monitor", daemon=True)
        self.monitor_thread.start()

    def _open_manual_link(self) -> None:
        link = None
        error = None
        try:
            link = F407Link(self.serial_port, self.baud, self.max_pwm)
            link.wait_telemetry(timeout=1.5)
            time.sleep(0.22)
            link.poll()
            try:
                link.stop()
            except SafetyError as exc:
                if not str(exc).endswith(": E,CMD"):
                    raise
                print(f"Initial stop: {exc}; retrying once", flush=True)
                time.sleep(0.3)
                link.poll()
                link._send_line("M,0,0")
        except Exception as failure:  # expose hardware absence in the console
            error = str(failure)
            print(f"F407 serial initialization failed: {error}", flush=True)
            if link is not None:
                try:
                    link.serial.close()
                except Exception:
                    pass
            link = None
        with self.lock:
            self.link = link
            self.status["serial"] = "online" if link else "offline"
            self.status["serial_error"] = error
            self.status["error"] = error
            self.status["updated_unix"] = time.time()

    def serial_devices(self) -> dict:
        # Prefer persistent USB IDs, with a tty path as fallback.
        aliases = {str(path.resolve()): str(path)
                   for path in sorted(Path("/dev/serial/by-id").glob("*"))}
        devices = {}
        for port in list_ports.comports():
            path = aliases.get(str(Path(port.device).resolve()), port.device)
            devices[path] = {
                "path": path,
                "device": port.device,
                "description": port.description or port.device,
            }
        with self.lock:
            active = self.serial_port
        return {"ports": sorted(devices.values(), key=lambda port: port["device"]),
                "selected": aliases.get(str(Path(active).resolve()), active)}

    def _close_manual_link(self) -> None:
        if self.link is not None:
            link, self.link = self.link, None
            link.serial.close()
        self.status.update(serial="offline", telemetry=None, motion_warning=None)

    def reconnect_serial(self, port) -> dict:
        if port not in {entry["path"] for entry in self.serial_devices()["ports"]}:
            raise ValueError("串口已不存在，请刷新列表后重选")
        with self.lock:
            if self.mode != "manual" or self.task_cancel is not None or self.auto_process is not None:
                raise RuntimeError("先结束运行中的任务，再重连串口")
            if self.link is not None:
                try:
                    self.link.stop()
                except (OSError, SafetyError):
                    if Path(self.serial_port).resolve() != Path(port).resolve():
                        raise RuntimeError("当前串口未确认停车，无法切换到另一设备")
                self._close_manual_link()
            self.serial_port = port
            self._open_manual_link()
            if self.link is None:
                raise RuntimeError(self.status["serial_error"] or "未收到 F407 应答")
            self.status["motor"] = {"left": 0, "right": 0}
            return {"ok": True, "port": port}

    def _start_camera(self) -> None:
        self.camera_stop.clear()
        self.camera_thread = threading.Thread(target=self._camera_loop,
                                              name="aurora-camera", daemon=True)
        self.camera_thread.start()

    def _stop_camera(self) -> None:
        self.camera_stop.set()
        thread = self.camera_thread
        if thread and thread.is_alive():
            thread.join(timeout=3.0)
        self.camera_thread = None

    def _camera_loop(self) -> None:
        # Keep the geometry work below the camera frame rate.
        wall_candidates, zone_points, zone_depths = {}, {}, {}
        wall_error = None
        next_wall_scan = 0.0
        visible_walls = []
        next_recording_preview = 0.0
        from collections import deque
        stamps = deque(maxlen=20)
        while not self.camera_stop.is_set():
            from concurrent.futures import ThreadPoolExecutor
            worker = ThreadPoolExecutor(max_workers=1)
            pending = None
            wall_time = 0.
            raw_zones = {}
            def scan(frame, depth, calibration, item_boxes):
                geometry, raw_zones = self.wall_detector.detect(frame, depth, include_raw_zones=True)
                geometry = exclude_zones_inside_items(geometry, item_boxes)
                points = verified_zones(frame, geometry)
                depths = {}
                for label, corners in points.items():
                    values = []
                    for x, y in corners[:2]:
                        mm = center_depth_mm(depth, (x, y, x, y))
                        if mm > 0:
                            values.append(mm)
                    depths[label] = round(float(np.median(values))) if values else -1
                return (geometry, points, depths, LiveFieldPose.measure_walls(depth, calibration, geometry),
                        raw_zones)
            bridge = handle = rgbd = None
            try:
                rgbd = TaskDepthCamera(Path("libaurora930_rgbd_bridge.so"), Path("task_depth_calibration.json"))
                last_frame = time.monotonic()
                with self.lock:
                    self.status["camera"] = "online"
                    self.status["camera_error"] = None
                while not self.camera_stop.is_set():
                    try:
                        start_read = time.monotonic()
                        recording = self.recording.active
                        image, aligned_depth, last_frame, raw_depth = rgbd.read(
                            last_frame, project_depth=not recording)
                        self.recording.append(image, raw_depth, rgbd.device_frame)
                    except TimeoutError:
                        continue
                    if aligned_depth is not None and not hasattr(rgbd, "_checked"):
                        ref = rgbd.project_reference(raw_depth.ravel())
                        diff = np.count_nonzero(aligned_depth != ref)
                        print("projection check", diff, flush=True)
                        if diff > 25:
                            rgbd._native = None
                            aligned_depth = ref
                        rgbd._checked = True
                    if rgbd and recording:
                        now = time.monotonic()
                        if now >= next_recording_preview:
                            next_recording_preview = now + 0.2
                            ok, preview = cv2.imencode(".jpg", image)
                            with self.lock:
                                if ok:
                                    self.latest_jpeg = self.latest_raw_jpeg = preview.tobytes()
                                self.latest_zone_debug_jpeg = None
                                self.status.update(camera="online", fps=0.0, target=None,
                                                   field_rgbd_geometry=None, zone_points={}, zone_depth_mm={}, field_rgbd_error=None,
                                                   visible_walls=[],
                                                   updated_unix=time.time())
                                if self.link:
                                    self.link.poll()
                        if pending is not None:
                            pending.cancel()
                            pending = None
                        stamps.clear()
                        wall_time = 0.
                        next_wall_scan = 0.0
                        continue
                    after_read = time.monotonic()
                    detections, timing = self.detector.infer(image)
                    h, w = image.shape[:2]
                    candidates = target_candidates(detections, w, h, self.min_confidence)
                    target = select_initial_target(candidates, w, h)
                    if target is not None:
                        target_data = {"class": NAMES[target.class_id],
                                       "confidence": target.score,
                                       "box": target.box.tolist(), "depth_mm": center_depth_mm(aligned_depth, target.box)}
                    else:
                        target_data = None
                    raw_ok, raw_jpeg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 92])
                    rendered = annotate_state(image, detections, "MANUAL", target, True)
                    now = time.monotonic()
                    if pending is not None and pending.done():
                        try:
                            wall_candidates, zone_points, zone_depths, visible_walls, raw_zones = pending.result()
                            wall_time = submitted
                            wall_error = None
                        except Exception as failure:
                            wall_error = str(failure)
                            wall_time = 0.
                        pending = None
                    if now - wall_time > .85:
                        wall_candidates, zone_points, zone_depths, visible_walls = {}, {}, {}, []
                        raw_zones = {}
                    if pending is None and now >= next_wall_scan and aligned_depth is not None:
                        submitted = after_read
                        item_boxes = [tuple(item.box) for item in candidates]
                        pending = worker.submit(scan, image.copy(), aligned_depth, rgbd.rgb, item_boxes)
                        next_wall_scan = now + .25
                    draw_zones(rendered, wall_candidates, zone_points)
                    for index, wall in enumerate(visible_walls, 1):
                        outline = np.asarray(wall["outline_px"], dtype=np.int32)
                        cv2.polylines(rendered, [outline], True, (85, 235, 145), 2, cv2.LINE_AA)
                        x, y = map(int, outline[0])
                        label = f'{index}  {wall["distance_m"]:.2f} m'
                        cv2.putText(rendered, label, (x, max(14, y - 4)),
                                    cv2.FONT_HERSHEY_SIMPLEX, .45, (85, 235, 145), 1, cv2.LINE_AA)
                    ok, encoded = cv2.imencode(
                        ".jpg", rendered, [cv2.IMWRITE_JPEG_QUALITY, 72])
                    debug_frame = None
                    if ok and raw_zones:
                        # Base layers are already drawn on rendered.
                        draw_raw_zone_boxes(rendered, raw_zones)
                        debug_ok, debug_jpeg = cv2.imencode(
                            ".jpg", rendered, [cv2.IMWRITE_JPEG_QUALITY, 72])
                        if debug_ok:
                            debug_frame = debug_jpeg.tobytes()
                    if ok:
                        with self.lock:
                            if self.mode == "manual":
                                stamps.append(time.monotonic())
                                self.latest_jpeg = encoded.tobytes()
                                self.latest_zone_debug_jpeg = debug_frame
                                self.latest_raw_jpeg = raw_jpeg.tobytes() if raw_ok else None
                                colors = (2, 1, 0, 3)
                                ranked = sorted(candidates, key=lambda item:
                                                proximity_score(item.box, w, h), reverse=True)
                                self.task_frame = (self.task_frame[0] + 1, [
                                    (colors[item.class_id],
                                     float((item.box[0] + item.box[2]) / (2 * w)),
                                     float((item.box[1] + item.box[3]) / (2 * h)),
                                     center_depth_mm(aligned_depth, item.box))
                                    for item in ranked[:100]
                                ])
                                self.status.update({
                                    "mode": "manual",
                                    "camera": "online", "fps": (len(stamps)-1)/max(.001,stamps[-1]-stamps[0]), "read_ms": (after_read-start_read)*1000,"infer_ms": timing["total_ms"],"frame_time": stamps[-1], "wall_age_ms": round((now-wall_time)*1000) if wall_time else None,
                                    "target": target_data,
                                    "image_width": w, "image_height": h,
                                    "field_rgbd_geometry": wall_candidates, "zone_points": zone_points, "zone_depth_mm": zone_depths,
                                    "field_rgbd_error": wall_error,
                                    "visible_walls": visible_walls,
                                    "updated_unix": time.time(),
                                })
                                if self.status.get("fault"):
                                    self.status["stage"] = "故障停止"
                                if self.link:
                                    try:
                                        self.link.poll()
                                    except OSError as failure:
                                        self.status["serial"] = "offline"
                                        self.status["serial_error"] = str(failure)
                                        self.status["telemetry"] = None
                                        # Let the running task handle its own I/O failure.
                                        if self.task_cancel is None:
                                            self._close_manual_link()
                                        continue
                                    try:
                                        self.link.check_motion_feedback()
                                    except SafetyError as failure:
                                        self.status["motion_warning"] = str(failure)
                                    else:
                                        self.status["motion_warning"] = None
                                    self.status["serial"] = "online"
                                    self.status["motor"] = {
                                        "left": self.link.current_raw[0],
                                        "right": self.link.current_raw[1],
                                    }
                                    self.status["telemetry"] = self._telemetry_dict(self.link)
                                else:
                                    self.status["serial"] = "offline"
            except Exception as failure:
                with self.lock:
                    if self.mode == "manual":
                        self.latest_zone_debug_jpeg = None
                        self.status["zone_points"] = {}
                        self.status["zone_depth_mm"] = {}
                        self.status["camera"] = "retrying"
                        self.status["camera_error"] = str(failure)
                        self.status["updated_unix"] = time.time()
                self.camera_stop.wait(1.5)
            finally:
                worker.shutdown(wait=True)
                if rgbd is not None:
                    rgbd.close()
                if bridge is not None and handle:
                    bridge.aurora930_close(handle)

    @staticmethod
    def _telemetry_dict(link: F407Link) -> dict | None:
        item = link.latest
        if item is None:
            return None
        return {
            "left_rpm": item.left_rpm_x100 / 100.0,
            "right_rpm": item.right_rpm_x100 / 100.0,
            "left_count": item.left_count,
            "right_count": item.right_count,
            "front_mm": item.front_mm,
            "left_pwm": item.left_cmd,
            "right_pwm": item.right_cmd,
        }

    def _read_auto_status(self) -> dict | None:
        with self.lock:
            directory = self.auto_dir
        if directory is None:
            return None
        path = directory / "status.json"
        try:
            return json.loads(path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            return None

    def _monitor_auto(self) -> None:
        while not self.monitor_stop.wait(0.25):
            with self.lock:
                proc = self.auto_process
                mode = self.mode
            if proc is not None and proc.poll() is not None and mode == "auto":
                auto_status = self._read_auto_status() or {}
                raw_stage = auto_status.get("stage")
                if proc.returncode != 0 or raw_stage == "ERROR":
                    reason = self._auto_fault(auto_status) if raw_stage == "ERROR" else (
                        f"自动脚本异常退出，状态码 {proc.returncode}。"
                        f"日志：{self.auto_log.name if self.auto_log else '未创建'}")
                    self._finish_auto(proc, fault_reason=reason)
                else:
                    self._finish_auto(proc, stopped=raw_stage == "STOPPED")
                continue
            if mode == "auto":
                auto_status = self._read_auto_status()
                if auto_status:
                    stage = auto_status.get("stage", "AUTO")
                    raw_telemetry = auto_status.get("telemetry") or {}
                    telemetry = None
                    if raw_telemetry:
                        telemetry = {
                            "left_rpm": raw_telemetry.get("left_rpm_x100", 0) / 100.0,
                            "right_rpm": raw_telemetry.get("right_rpm_x100", 0) / 100.0,
                            "left_count": raw_telemetry.get("left_count"),
                            "right_count": raw_telemetry.get("right_count"),
                            "front_mm": raw_telemetry.get("front_mm"),
                        }
                    with self.lock:
                        if self.mode != "auto" or self.auto_process is not proc:
                            continue
                        self.status.update({
                            "mode": "auto", "stage": STAGE_NAMES.get(stage, stage),
                            "camera": "online", "serial": "owned by auto script",
                            "fps": auto_status.get("fps", self.status.get("fps", 0.0)),
                            "target": auto_status.get("target"),
                            "motor": auto_status.get("motor") or {"left": 0, "right": 0},
                            "telemetry": telemetry,
                            "auto": auto_status, "error": auto_status.get("error"),
                            "fault": self._auto_fault(auto_status) if stage == "ERROR" else None,
                            "updated_unix": time.time(),
                        })

    @staticmethod
    def _auto_fault(status: dict) -> str:
        reason = status.get("error") or "自动脚本未记录具体原因"
        phase = status.get("fault_stage")
        return f"{STAGE_NAMES.get(phase, phase)}阶段：{reason}" if phase else reason

    def _release_manual(self) -> None:
        self._stop_camera()
        with self.lock:
            link = self.link
            self.link = None
        if link is not None:
            try:
                link.stop()
            finally:
                link.serial.close()

    def start_auto(self, push_ticks: int) -> dict:
        if not 1 <= push_ticks <= 300:
            raise ValueError("推行计数需为 1–300")
        with self.lock:
            if self.mode != "manual" or self.auto_process is not None or self.task_cancel is not None:
                raise RuntimeError("当前不在手动模式")
            if self.status.get("fault"):
                self.reset_fault()
            if self.recording.active:
                raise RuntimeError("请先停止 RGB-D 录制")
            self.mode = "starting_auto"
            self.status.update({"mode": "auto", "stage": "正在切换相机和串口",
                                "fault": None, "error": None})
        self._release_manual()
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        run_dir = self.output_root / stamp
        run_dir.parent.mkdir(parents=True, exist_ok=True)
        command = [
            sys.executable, str(Path(__file__).with_name("auto_grab.py")),
            "--bridge", str(self.bridge_path), "--model", str(self.model_path),
            "--serial", self.serial_port, "--baud", str(self.baud),
            "--push-ticks", str(push_ticks),
            "--max-pwm", str(self.max_pwm),
            "--forward-pwm", str(min(700, self.max_pwm)),
            "--turn-pwm", str(self.max_pwm),
            "--min-turn-pwm", str(min(700, self.max_pwm)),
            "--align-turn-scale", "0.5",
            "--output", str(run_dir),
        ]
        self.auto_log = (run_dir.parent / f"{stamp}.log").open("w", encoding="utf-8")
        try:
            proc = subprocess.Popen(command, cwd=str(Path(__file__).parent),
                                    stdin=subprocess.DEVNULL, stdout=self.auto_log,
                                    stderr=subprocess.STDOUT, start_new_session=True)
        except Exception:
            self.auto_log.close()
            self.auto_log = None
            with self.lock:
                self.mode = "manual"
            self._open_manual_link()
            self._start_camera()
            raise
        with self.lock:
            self.auto_process = proc
            self.auto_dir = run_dir
            self.mode = "auto"
            self.status.update({"mode": "auto", "stage": "启动中", "error": None,
                                "fault": None})
        return {"ok": True, "stage": "启动中"}

    def _finish_auto(self, proc: subprocess.Popen, fault_reason: str | None = None,
                     stopped: bool = False) -> None:
        with self.lock:
            if self.auto_process is not proc:
                return
            self.auto_process = None
            self.mode = "manual"
            if fault_reason:
                stage = "故障停止，已返回手动模式"
            elif stopped:
                stage = "自动脚本已停止，已返回手动模式"
            else:
                stage = "自动脚本完成，已返回手动模式"
            self.status.update({"mode": "manual", "stage": stage,
                                "error": fault_reason, "fault": fault_reason,
                                "updated_unix": time.time()})
            self.auto_dir = None
            log = self.auto_log
            self.auto_log = None
        if log:
            log.close()
        self._open_manual_link()
        self._start_camera()

    def stop_auto(self) -> dict:
        with self.lock:
            proc = self.auto_process
            if proc is None:
                return {"ok": True, "message": "自动脚本未运行"}
            self.mode = "stopping_auto"
        try:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=4.0)
        except subprocess.TimeoutExpired:
            proc.terminate()
            try:
                proc.wait(timeout=1.5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=1.0)
        self._finish_auto(proc, stopped=True)
        return {"ok": True, "message": "自动脚本已停止"}

    def manual_drive(self, throttle: int, steering: int, new_press: bool = False) -> dict:
        if abs(throttle) > 1000 or abs(steering) > 1000:
            raise ValueError("油门和转向输入范围为 ±1000‰")
        with self.lock:
            if self.mode != "manual" or self.task_cancel is not None:
                raise RuntimeError("自动运行中，先停止自动脚本")
            if self.status.get("fault"):
                if not new_press:
                    raise RuntimeError(str(self.status["fault"]))
                self.reset_fault()
            if self.link is None:
                raise RuntimeError("F407 串口未连接")
            self.link.drive(throttle, steering, force=True)
            self.status["motor"] = {"left": self.link.current_raw[0],
                                     "right": self.link.current_raw[1]}
            self.status["updated_unix"] = time.time()
        return {"ok": True, "throttle": throttle, "steering": steering}

    def stop(self, manual_only: bool = False) -> dict:
        with self.lock:
            if manual_only and (self.mode != "manual" or self.task_cancel is not None):
                return {"ok": True}
            if self.task_cancel is not None:
                self.task_cancel.set()
            is_auto = self.auto_process is not None
            if not is_auto and self.link is not None:
                self.link.stop()
                self.status["motor"] = {"left": 0, "right": 0}
                self.status["updated_unix"] = time.time()
        if is_auto:
            return self.stop_auto()
        return {"ok": True, "message": "已停车"}

    def reset_fault(self) -> dict:
        with self.lock:
            if self.mode != "manual" or self.task_cancel is not None:
                raise RuntimeError("自动脚本运行中不能清除故障")
            if self.link is None:
                raise RuntimeError("F407 串口未连接，无法确认停车与清除故障")
            self.link.stop()
            self.status.update({"fault": None, "error": None, "stage": "手动控制",
                                "motor": {"left": 0, "right": 0},
                                "updated_unix": time.time()})
        return {"ok": True, "message": "已停车并清除故障锁定"}

    def set_gimbal_tilt(self, action, angle=None) -> dict:
        if action not in ("set", "release"):
            raise ValueError("子俯仰指令无效")
        if action == "set" and (type(angle) is not int or not 0 <= angle <= 180):
            raise ValueError("子俯仰角度须为 0–180° 的整数")
        with self.lock:
            if self.mode != "manual" or self.task_cancel is not None or self.auto_process is not None:
                raise RuntimeError("请先停止当前任务")
            if self.link is None:
                raise RuntimeError("F407 串口未连接")
            if action == "release":
                self.link.release_servo(4)
            else:
                self.link.set_servo(4, angle)
        return {"ok": True}

    def release_all_servos(self) -> dict:
        with self.lock:
            if self.mode != "manual" or self.task_cancel is not None or self.auto_process is not None:
                raise RuntimeError("请先停止当前任务，再释放舵机")
            if self.link is None:
                raise RuntimeError("F407 串口未连接")
            confirmed = []
            failures = []
            for channel, name in ((1, "云台"), (2, "左夹爪"), (3, "右夹爪"), (4, "子俯仰")):
                try:
                    self.link.release_servo(channel)
                except (OSError, SafetyError) as error:
                    failures.append(f"{name}：{error}")
                else:
                    confirmed.append(name)
            return {"ok": not failures, "confirmed": confirmed, "failures": failures}

    def gripper(self, action: str) -> dict:
        with self.lock:
            if self.mode != "manual" or self.link is None or self.task_cancel is not None:
                raise RuntimeError("仅手动模式且 F407 串口在线时可控制夹爪")
            if action == "open":
                self.link.set_servo(2, 0)
                self.link.set_servo(3, 180)
            elif action == "close":
                self.link.set_servo(2, 90)
                self.link.set_servo(3, 90)
            else:
                raise ValueError("action must be open or close")
        return {"ok": True, "action": action}

    def send_task_wheels(self, left, right):
        # Installed M transport mixes left = throttle + steering, right = throttle - steering.
        self.link.drive((left + right) / 2, (left - right) / 2, force=True)

    def append_task_log(self, line):
        with self.lock:
            logs = self.status.setdefault("task_logs", [])
            logs.append(str(line))
            del logs[:-5]

    def start_task(self, source):
        program = compile_task(source)
        with self.lock:
            if self.recording.active:
                raise RuntimeError("请先停止 RGB-D 录制")
            if self.mode != "manual" or self.task_cancel is not None:
                raise RuntimeError("已有控制任务运行")
            if self.link is None:
                raise RuntimeError("请先连接 F407")
            if self.status.get("fault"):
                self.reset_fault()
            self.link.stop()
            self.task_cancel = cancel = threading.Event()
            self.status.update(stage="代码任务运行中", task_result=None, task_logs=[], task_line=None)
            threading.Thread(target=self._run_task, args=(program, cancel), daemon=True).start()
        return {"ok": True}

    def _run_task(self, program, cancel):
        fault = None
        result = "任务完成"
        def publish_line(line):
            with self.lock:
                self.status["task_line"] = line

        try:
            TaskProgram(program, TaskAPI(self, cancel), on_line=publish_line).run()
        except InterruptedError:
            result = "任务已停止"
        except Exception as failure:
            fault = str(failure) or type(failure).__name__
        finally:
            with self.lock:
                try:
                    self.link.stop()
                except Exception as failure:
                    fault = f"{fault or result}，停车指令失败：{failure}"
                self.task_cancel = None
                if fault:
                    result = f"任务故障：{fault}"
                    self.status["fault"] = fault
                self.status.update(stage="故障停止" if fault else "手动控制",
                                   task_result=result, task_line=None)

    def snapshot(self) -> dict:
        with self.lock:
            result = dict(self.status)
            result["recording_rgbd"] = self.recording.active
            result["task_logs"] = list(self.status.get("task_logs", []))
            result["motor"] = dict(self.status.get("motor") or {"left": 0, "right": 0})
            result["serial_port"] = self.serial_port
            if self.link is not None and result["serial"] == "online":
                if Path(self.serial_port).exists():
                    result["telemetry"] = self._telemetry_dict(self.link)
                else:
                    result.update(serial="offline", telemetry=None)
            if self.mode in ("auto", "starting_auto", "stopping_auto"):
                result["mode"] = "auto"
            if self.task_cancel is not None:
                result["mode"] = "auto"
                result["task_running"] = True
            if self.mode not in ("auto", "starting_auto"):
                errors = [self.status.get("fault"), self.status.get("motion_warning"), self.status.get("camera_error"),
                          self.status.get("serial_error")]
                result["error"] = "；".join(item for item in errors if item) or None
            result["updated_unix"] = time.time()
            return result

    def video_frame(self, raw=False, zone_debug=False) -> bytes | None:
        with self.lock:
            mode = self.mode
            if zone_debug and mode == "manual" and self.latest_zone_debug_jpeg is not None:
                return self.latest_zone_debug_jpeg
            if raw:
                return self.latest_raw_jpeg if mode == "manual" else None
            current = self.latest_jpeg
            directory = self.auto_dir
        if mode == "auto" and directory is not None:
            try:
                return (directory / "latest.jpg").read_bytes()
            except OSError:
                pass
        return current

    def close(self) -> None:
        self.stop()
        self.monitor_stop.set()
        self._stop_camera()
        with self.lock:
            link = self.link
            self.link = None
        if link:
            link.serial.close()


class ConsoleServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def make_handler(manager: RobotConsole, html_path: Path):
    class Handler(BaseHTTPRequestHandler):
        server_version = "RDKConsole/1.0"

        def log_message(self, fmt, *args):
            print(f"[web] {self.address_string()} {fmt % args}", flush=True)

        def _json(self, value: dict, status: int = 200):
            body = json.dumps(value, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _body_json(self) -> dict:
            length = int(self.headers.get("Content-Length", "0"))
            if length > 24576:
                raise ValueError("请求过大")
            if length == 0:
                return {}
            value = json.loads(self.rfile.read(length).decode("utf-8"))
            if not isinstance(value, dict):
                raise ValueError("请求体必须是 JSON 对象")
            return value

        def do_GET(self):
            if self.path == "/":
                body = html_path.read_bytes()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif self.path == "/api/serial/ports":
                self._json(manager.serial_devices())
            elif self.path == "/api/status":
                self._json(manager.snapshot())
            elif self.path.startswith("/recording/"):
                try:
                    path = manager.recording.download_path(self.path.removeprefix("/recording/"))
                    source = path.open("rb")
                except FileNotFoundError:
                    self._json({"error": "录像文件不存在"}, 404)
                    return
                with source:
                    self.send_response(200)
                    self.send_header("Content-Type", "application/zip")
                    self.send_header("Content-Disposition", f'attachment; filename="{path.name}"')
                    self.send_header("Content-Length", str(path.stat().st_size))
                    self.end_headers()
                    shutil.copyfileobj(source, self.wfile)
            elif self.path in ("/video.mjpg", "/video_raw.mjpg", "/video_zone_debug.mjpg"):
                self.send_response(200)
                self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
                self.send_header("Pragma", "no-cache")
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                previous = None
                try:
                    while True:
                        frame = manager.video_frame(raw=self.path == "/video_raw.mjpg",
                                                    zone_debug=self.path == "/video_zone_debug.mjpg")
                        if frame and frame is not previous:
                            previous = frame
                            self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n")
                            self.wfile.write(f"Content-Length: {len(frame)}\r\n\r\n".encode())
                            self.wfile.write(frame + b"\r\n")
                            self.wfile.flush()
                        time.sleep(0.012)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return
            else:
                self._json({"error": "not found"}, 404)

        def do_POST(self):
            try:
                body = self._body_json()
                if self.path == "/api/recording/start":
                    status = manager.snapshot()
                    if not manager.rgbd_calibration or status["camera"] != "online" or manager.mode != "manual":
                        raise ValueError("请先启用 RGB-D 相机并保持控制台采集")
                    with manager.lock:
                        if manager.task_cancel is not None or manager.mode != "manual":
                            raise ValueError("请先结束自动任务")
                        manager.recording.start(manager.rgbd_calibration)
                    result = {"ok": True}
                elif self.path == "/api/recording/stop":
                    result = manager.recording.stop()
                elif self.path == "/api/serial/connect":
                    result = manager.reconnect_serial(body.get("port"))
                elif self.path == "/api/control":
                    result = manager.manual_drive(int(body.get("throttle", 0)),
                                                   int(body.get("steering", 0)),
                                                   body.get("new_press") is True)
                elif self.path == "/api/stop":
                    result = manager.stop()
                elif self.path == "/api/manual/stop":
                    result = manager.stop(manual_only=True)
                elif self.path == "/api/fault/reset":
                    result = manager.reset_fault()
                elif self.path == "/api/servos/gimbal-tilt":
                    result = manager.set_gimbal_tilt(body.get("action"), body.get("angle"))
                elif self.path == "/api/servos/release":
                    result = manager.release_all_servos()
                elif self.path == "/api/gripper":
                    result = manager.gripper(str(body.get("action", "")))
                elif self.path == "/api/auto/start":
                    result = manager.start_auto(int(body.get("push_ticks", 0)))
                elif self.path == "/api/task/check":
                    compile_task(body.get("code"))
                    result = {"ok": True}
                elif self.path == "/api/task/start":
                    result = manager.start_task(body.get("code"))
                elif self.path == "/api/auto/stop":
                    result = manager.stop_auto()
                else:
                    self._json({"error": "not found"}, 404)
                    return
                self._json(result)
            except (ValueError, RuntimeError, json.JSONDecodeError) as failure:
                self._json({"error": str(failure)}, 400)
            except Exception as failure:
                self._json({"error": str(failure)}, 500)

    return Handler


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bridge", type=Path, required=True)
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--serial", default="/dev/ttyACM0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--max-pwm", type=int, default=1000)
    parser.add_argument("--min-confidence", type=float, default=0.45)
    parser.add_argument("--bind", default="127.0.0.1",
                        help="keep localhost-only and access through an SSH tunnel")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--output-root", type=Path, default=Path("runs/auto_grab_console"))
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if not 1 <= args.max_pwm <= 1000:
        raise SystemExit("--max-pwm must be 1..1000 permille wheel output")
    manager = RobotConsole(args.bridge, args.model, args.serial, args.baud,
                           args.max_pwm, args.min_confidence, args.output_root)
    server = ConsoleServer((args.bind, args.port), make_handler(
        manager, Path(__file__).with_name("web_console.html")))
    print(f"RDK console at http://{args.bind}:{args.port} (SSH tunnel required)", flush=True)
    try:
        server.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        server.server_close()
        manager.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
