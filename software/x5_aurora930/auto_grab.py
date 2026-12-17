"""Aurora 930 one-object approach, claw-close and reverse-route prototype.

Hardware motion is enabled by default as requested. Pass --dry-run for preview
only; --push-ticks is mandatory before any hardware motion can start.
"""

from __future__ import annotations

import argparse
import ctypes as ct
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import re
import time

import cv2
import numpy as np

from run_aurora930_cpu import AuroraFrame, decode_frame
from vision_cpu import Detector, NAMES, annotate


@dataclass
class Target:
    box: np.ndarray
    score: float
    class_id: int


@dataclass
class Telemetry:
    tick_ms: int
    left_rpm_x100: int
    right_rpm_x100: int
    left_count: int
    right_count: int
    left_cmd: int
    right_cmd: int
    front_mm: int | None


@dataclass
class MotionSegment:
    throttle: int
    steering: int
    duration_s: float


class SafetyError(RuntimeError):
    pass


def box_area(box: np.ndarray) -> float:
    return max(0.0, float(box[2] - box[0])) * max(0.0, float(box[3] - box[1]))


def proximity_score(box: np.ndarray, width: int, height: int) -> float:
    """Approximate nearness from RGB only: lower image contact point and larger box."""
    area_fraction = box_area(box) / float(width * height)
    bottom_fraction = float(box[3]) / height
    return 0.72 * bottom_fraction + 0.28 * math.sqrt(min(1.0, area_fraction))


def target_candidates(detections: np.ndarray, width: int, height: int,
                      min_confidence: float) -> list[Target]:
    result = []
    for x0, y0, x1, y1, score, class_id in detections:
        class_id = int(class_id)
        if class_id >= 4 or float(score) < min_confidence:
            continue
        box = np.array([x0, y0, x1, y1], dtype=np.float32)
        if box_area(box) < width * height * 0.001:
            continue
        result.append(Target(box, float(score), class_id))
    return result


def select_initial_target(candidates: list[Target], width: int, height: int) -> Target | None:
    if not candidates:
        return None
    return max(candidates, key=lambda item: proximity_score(item.box, width, height))


def track_target(previous: Target, candidates: list[Target], width: int,
                 height: int) -> Target | None:
    """Keep the locked box; do not silently switch to a different object."""
    if not candidates:
        return None
    old = previous.box
    old_cx = (float(old[0]) + float(old[2])) / 2
    old_cy = (float(old[1]) + float(old[3])) / 2
    old_scale = math.sqrt(max(box_area(old), 1.0))
    ranked = []
    for item in candidates:
        box = item.box
        cx = (float(box[0]) + float(box[2])) / 2
        cy = (float(box[1]) + float(box[3])) / 2
        distance = math.hypot((cx - old_cx) / width, (cy - old_cy) / height)
        scale_change = abs(math.log(max(math.sqrt(box_area(box)), 1.0) / old_scale))
        ranked.append((distance + 0.12 * scale_change, item))
    distance, match = min(ranked, key=lambda pair: pair[0])
    return match if distance <= 0.32 else None


class PID:
    def __init__(self, kp: float, ki: float, kd: float, limit: float):
        self.kp, self.ki, self.kd, self.limit = kp, ki, kd, limit
        self.integral = 0.0
        self.previous_error: float | None = None
        self.previous_time: float | None = None

    def reset(self) -> None:
        self.integral = 0.0
        self.previous_error = self.previous_time = None

    def update(self, error: float, now: float) -> float:
        dt = 0.0 if self.previous_time is None else min(0.5, max(0.0, now - self.previous_time))
        if dt > 0:
            self.integral = float(np.clip(self.integral + error * dt, -1.0, 1.0))
        derivative = 0.0 if dt == 0 or self.previous_error is None else (error - self.previous_error) / dt
        output = self.kp * error + self.ki * self.integral + self.kd * derivative
        self.previous_error, self.previous_time = error, now
        return float(np.clip(output, -self.limit, self.limit))


class F407Link:
    """USB CDC link using the F407 chassis M/S/T text protocol."""

    TELEMETRY_FRONT = re.compile(r"(?:^|,)TOF=(-?\d+)mm")

    def __init__(self, device: str, baud: int,
                 max_pwm: int, ack_timeout: float = 0.35):
        import serial

        self.serial = serial.Serial(device, baudrate=baud, timeout=0.02,
                                    write_timeout=0.2)
        self.max_pwm = max_pwm
        self.ack_timeout = ack_timeout
        self.rx = bytearray()
        self.replies: list[str] = []
        self.latest: Telemetry | None = None
        self.current_raw = (0, 0)
        self.current_control = (0, 0)
        self.last_tx = 0.0
        self.segment_started = time.monotonic()
        self.history: list[MotionSegment] = []
        self.feedback_counts: list[int] | None = None
        self.feedback_since = [time.monotonic(), time.monotonic()]

    def close(self) -> None:
        try:
            self.stop()
        finally:
            self.serial.close()

    def _read_lines(self) -> list[str]:
        data = self.serial.read(4096)
        if data:
            self.rx.extend(data)
        lines = []
        while b"\n" in self.rx:
            raw, _, rest = self.rx.partition(b"\n")
            self.rx = bytearray(rest)
            line = raw.decode("ascii", errors="replace").strip("\r\x00 ")
            if not line:
                continue
            lines.append(line)
            if line.startswith("T,"):
                self._parse_telemetry(line)
            else:
                self.replies.append(line)
        return lines

    def _parse_telemetry(self, line: str) -> None:
        fields = line.split(",")
        if len(fields) < 8:
            return
        try:
            tick_ms = int(fields[1])
            left_rpm_x100, right_rpm_x100 = int(fields[2]), int(fields[3])
            left_count, right_count = int(fields[4]), int(fields[5])
            left_cmd, right_cmd = int(fields[6]), int(fields[7])
        except ValueError:
            return
        match = self.TELEMETRY_FRONT.search(line)
        front_mm = int(match.group(1)) if match else None
        self.latest = Telemetry(tick_ms, left_rpm_x100, right_rpm_x100,
                                left_count, right_count,
                                left_cmd, right_cmd, front_mm)

    def poll(self) -> None:
        self._read_lines()

    def wait_telemetry(self, timeout: float = 1.0) -> Telemetry:
        deadline = time.monotonic() + timeout
        while self.latest is None and time.monotonic() < deadline:
            self.poll()
        if self.latest is None:
            raise SafetyError("F407 telemetry T,... was not received")
        return self.latest

    def _send_line(self, command: str) -> None:
        self.replies.clear()
        self.serial.write(command.encode("ascii") + b"\r\n")
        self.serial.flush()
        self.last_tx = time.monotonic()
        deadline = self.last_tx + self.ack_timeout
        while time.monotonic() < deadline:
            self.poll()
            for line in self.replies:
                if line == "A,OK":
                    return
                if line.startswith("E,"):
                    raise SafetyError(f"F407 rejected {command!r}: {line}")
        raise SafetyError(f"F407 did not acknowledge {command!r}")

    def drive(self, throttle: float, steering: float, force: bool = False) -> None:
        """Send mixed M,<left>,<right>; positive throttle is forward, steering left."""
        throttle = int(round(float(np.clip(throttle, -1000, 1000))))
        steering = int(round(float(np.clip(steering, -1000, 1000))))
        left = throttle + steering
        right = throttle - steering
        peak = max(abs(left), abs(right))
        if peak > self.max_pwm:
            scale = self.max_pwm / peak
            throttle = int(throttle * scale)
            steering = int(steering * scale)
            left = throttle + steering
            right = throttle - steering
        control = (throttle, steering)
        now = time.monotonic()
        if control == self.current_control and not force and now - self.last_tx < 0.25:
            self.poll()
            return
        changed = control != self.current_control
        if changed:
            self._record_segment(now)
        self._send_line(f"M,{left},{right}")
        self.current_raw = (left, right)
        self.current_control = control
        if changed:
            self.segment_started = time.monotonic()
            self.feedback_counts = ([self.latest.left_count, self.latest.right_count]
                                    if self.latest is not None else None)
            self.feedback_since = [self.segment_started, self.segment_started]

    def stop(self) -> None:
        if not getattr(self, "serial", None) or not self.serial.is_open:
            return
        if self.current_raw == (0, 0) and time.monotonic() - self.last_tx < 0.25:
            self.poll()
            return
        if self.current_raw != (0, 0):
            self._record_segment(time.monotonic())
        self._send_line("M,0,0")
        self.current_raw = (0, 0)
        self.current_control = (0, 0)
        self.segment_started = time.monotonic()
        self.feedback_counts = None

    def check_motion_feedback(self, timeout_s: float = 0.8) -> None:
        if self.current_raw == (0, 0) or self.latest is None:
            return
        now = time.monotonic()
        counts = [self.latest.left_count, self.latest.right_count]
        commands = list(self.current_raw)
        if self.feedback_counts is None:
            self.feedback_counts = counts
            self.feedback_since = [now, now]
            return
        for index, side in enumerate(("left", "right")):
            if counts[index] != self.feedback_counts[index]:
                self.feedback_counts[index] = counts[index]
                self.feedback_since[index] = now
            elif commands[index] != 0 and now - self.feedback_since[index] > timeout_s:
                raise SafetyError(f"{side} wheel encoder did not change under motor command")

    def _record_segment(self, now: float) -> None:
        duration = now - self.segment_started
        throttle, steering = self.current_control
        if (throttle, steering) != (0, 0) and duration >= 0.04:
            if (self.history and self.history[-1].throttle == throttle and
                    self.history[-1].steering == steering):
                self.history[-1].duration_s += duration
            else:
                self.history.append(MotionSegment(throttle, steering, duration))

    def release_servo(self, channel: int) -> None:
        if channel not in (1, 2, 3, 4):
            raise ValueError("invalid F407 servo channel")
        self._send_line(f"S,{channel},-1")

    def set_servo(self, channel: int, angle: int) -> None:
        if channel not in (1, 2, 3, 4) or not 0 <= angle <= 180:
            raise ValueError("invalid F407 servo channel or angle")
        self._send_line(f"S,{channel},{angle}")

    def close_claws(self) -> None:
        # F407 firmware: S2=left claw (PC8), S3=right claw (PC9).
        self.set_servo(2, 90)
        self.set_servo(3, 90)

    def playback_reverse(self, max_duration: float) -> None:
        """Replay recorded chassis commands in reverse order and direction."""
        segments = list(reversed(self.history))
        self.history.clear()
        overall_deadline = time.monotonic() + max_duration
        for segment in segments:
            remaining = segment.duration_s
            deadline = min(overall_deadline, time.monotonic() + max(1.0, remaining * 2.5 + 0.5))
            reverse = (-segment.throttle, -segment.steering)
            self.drive(*reverse, force=True)
            while remaining > 0:
                now = time.monotonic()
                if now > deadline or now > overall_deadline:
                    self.stop()
                    raise SafetyError("reverse playback segment exceeded timeout")
                chunk = min(0.18, remaining)
                time.sleep(chunk)
                self.poll()
                self.check_motion_feedback()
                remaining -= time.monotonic() - now
                if time.monotonic() - self.last_tx >= 0.25 and remaining > 0:
                    self.drive(*reverse, force=True)
            self.stop()
        self.stop()


def open_camera(bridge_path: Path):
    bridge = ct.CDLL(str(bridge_path.resolve()))
    bridge.aurora930_open.argtypes = []
    bridge.aurora930_open.restype = ct.c_void_p
    bridge.aurora930_read.argtypes = [ct.c_void_p, ct.POINTER(AuroraFrame), ct.c_uint32]
    bridge.aurora930_read.restype = ct.c_int
    bridge.aurora930_close.argtypes = [ct.c_void_p]
    bridge.aurora930_close.restype = None
    handle = bridge.aurora930_open()
    if not handle:
        raise RuntimeError("Aurora 930 open failed")
    return bridge, handle


def camera_frame(bridge, handle, last_frame_time: float) -> tuple[np.ndarray, float]:
    frame = AuroraFrame()
    status = bridge.aurora930_read(handle, ct.byref(frame), 500)
    now = time.monotonic()
    if status != 0:
        if now - last_frame_time > 2.0:
            raise SafetyError(f"camera frame timeout; SDK status={status}")
        raise TimeoutError("waiting for next Aurora RGB frame")
    return decode_frame(frame), now


def annotate_state(image: np.ndarray, detections: np.ndarray, state: str,
                   target: Target | None, dry_run: bool) -> np.ndarray:
    shown = annotate(image, detections)
    if target is not None:
        x0, y0, x1, y1 = map(lambda value: int(round(float(value))), target.box)
        cv2.rectangle(shown, (x0, y0), (x1, y1), (0, 255, 255), 3)
        cv2.putText(shown, "LOCKED TARGET", (x0, max(15, y0 - 14)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2, cv2.LINE_AA)
    cv2.putText(shown, f"{state} {'DISARMED' if dry_run else 'ARMED'}",
                (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2, cv2.LINE_AA)
    return shown


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bridge", type=Path, required=True)
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--serial", default="/dev/ttyACM0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--push-ticks", type=int,
                        help="required unless --dry-run; maximum forward encoder ticks while pushing")
    parser.add_argument("--min-confidence", type=float, default=0.45)
    parser.add_argument("--max-pwm", type=int, default=1000,
                        help="maximum mixed wheel output in permille (1..1000)")
    parser.add_argument("--forward-pwm", type=int, default=700,
                        help="forward throttle in permille")
    parser.add_argument("--turn-pwm", type=int, default=1000,
                        help="turn axis limit in permille")
    parser.add_argument("--min-turn-pwm", type=int, default=700,
                        help="minimum active turn command in permille")
    parser.add_argument("--align-turn-scale", type=float, default=0.1,
                        help="scale factor for ALIGN-stage turning output")
    parser.add_argument("--bottom-fraction", type=float, default=0.92)
    parser.add_argument("--center-deadband", type=float, default=0.055)
    parser.add_argument("--align-timeout", type=float, default=10.0)
    parser.add_argument("--approach-timeout", type=float, default=30.0)
    parser.add_argument("--push-timeout", type=float, default=12.0)
    parser.add_argument("--reverse-timeout", type=float, default=60.0)
    parser.add_argument("--kp", type=float, default=220.0)
    parser.add_argument("--ki", type=float, default=0.0)
    parser.add_argument("--kd", type=float, default=10.0)
    parser.add_argument("--threads", type=int, default=4)
    parser.add_argument("--output", type=Path, default=None)
    parser.add_argument("--show", action="store_true")
    parser.add_argument("--dry-run", action="store_true",
                        help="camera-only preview; hardware control is enabled by default")
    args = parser.parse_args()
    args.arm = not args.dry_run
    return args


def write_json_atomic(path: Path, value: dict) -> None:
    temp = path.with_name(path.name + ".tmp")
    temp.write_text(json.dumps(value, ensure_ascii=False), encoding="utf-8")
    temp.replace(path)


def write_jpeg_atomic(path: Path, image: np.ndarray, quality: int = 72) -> None:
    ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, quality])
    if not ok:
        return
    temp = path.with_name(path.name + ".tmp")
    temp.write_bytes(encoded.tobytes())
    temp.replace(path)


def validate_args(args) -> None:
    for name in ("max_pwm", "forward_pwm", "turn_pwm", "min_turn_pwm"):
        value = getattr(args, name)
        if not 1 <= value <= 1000:
            raise ValueError(f"--{name.replace('_', '-')} must be in 1..1000")
    if (args.forward_pwm > args.max_pwm or args.turn_pwm > args.max_pwm or
            args.min_turn_pwm > args.turn_pwm):
        raise ValueError("forward/turn PWM cannot exceed --max-pwm")
    if not 0.0 < args.align_turn_scale <= 1.0:
        raise ValueError("--align-turn-scale must be in (0, 1]")
    if args.arm and args.push_ticks is None:
        raise ValueError("--push-ticks is required unless --dry-run; calibrate it first")
    if args.push_ticks is not None and not 1 <= args.push_ticks <= 300:
        raise ValueError("--push-ticks must be 1..300 for this prototype")
    if not 0.5 <= args.bottom_fraction <= 0.99:
        raise ValueError("--bottom-fraction must be 0.50..0.99")
    if not 0.01 <= args.center_deadband <= 0.25:
        raise ValueError("--center-deadband must be 0.01..0.25")
    if args.align_timeout <= 0 or args.approach_timeout <= 0 or args.push_timeout <= 0:
        raise ValueError("phase timeouts must be positive")
    if not 0.05 <= args.min_confidence <= 0.99:
        raise ValueError("--min-confidence must be 0.05..0.99")


def main() -> int:
    args = parse_args()
    validate_args(args)
    output = args.output or Path("runs/auto_grab") / time.strftime("%Y%m%d_%H%M%S")
    output.mkdir(parents=True, exist_ok=False)
    status_path = output / "status.json"
    detector = Detector(args.model, args.threads)
    bridge = handle = None
    link = None
    window = "Aurora 930 auto grab"
    state = "WAITING"
    locked: Target | None = None
    lost_frames = 0
    aligned_frames = 0
    phase_started: float | None = None
    push_counts_start: tuple[int, int] | None = None
    latest_frame_time = time.monotonic()
    pid = PID(args.kp, args.ki, args.kd, args.turn_pwm)
    completed = False
    frame_number = 0
    latest_fps = 0.0
    status_error: str | None = None

    def publish_status(error_text: str | None = None) -> None:
        target_data = None
        if locked is not None:
            target_data = {"class": NAMES[locked.class_id], "confidence": locked.score,
                           "box": locked.box.tolist()}
        telemetry = None
        motor = {"left": 0, "right": 0}
        if link is not None:
            motor = {"left": link.current_raw[0], "right": link.current_raw[1]}
            if link.latest is not None:
                telemetry = {"tick_ms": link.latest.tick_ms,
                             "left_rpm_x100": link.latest.left_rpm_x100,
                             "right_rpm_x100": link.latest.right_rpm_x100,
                             "left_count": link.latest.left_count,
                             "right_count": link.latest.right_count,
                             "front_mm": link.latest.front_mm}
        write_json_atomic(status_path, {"stage": state, "frame": frame_number,
                                        "fps": latest_fps,
                                        "target": target_data, "motor": motor,
                                        "telemetry": telemetry,
                                        "error": error_text if error_text is not None else status_error,
                                        "updated_unix": time.time()})

    publish_status()

    try:
        if args.arm:
            print("ARMED: motor control is enabled; send Ctrl-C to stop.", flush=True)
            link = F407Link(args.serial, args.baud, args.max_pwm)
            link.wait_telemetry()
            link.stop()  # safe initial state and command-ACK check; motors stay at zero
        bridge, handle = open_camera(args.bridge)
        if args.show:
            cv2.namedWindow(window, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(window, 960, 600)

        with (output / "events.jsonl").open("x", encoding="utf-8") as log:
            while True:
                try:
                    image, latest_frame_time = camera_frame(bridge, handle, latest_frame_time)
                except TimeoutError:
                    if link:
                        link.stop()
                    publish_status("waiting for camera frame")
                    continue
                frame_number += 1
                height, width = image.shape[:2]
                detections, timing = detector.infer(image)
                latest_fps = 1000.0 / max(timing["total_ms"], 1.0)
                candidates = target_candidates(detections, width, height, args.min_confidence)
                if link:
                    link.poll()
                    link.check_motion_feedback()

                if state == "WAITING":
                    if link:
                        link.stop()
                    if not completed:
                        locked = select_initial_target(candidates, width, height)
                        if locked is not None:
                            event = {"event": "target_locked", "frame": frame_number,
                                     "class": NAMES[locked.class_id], "confidence": locked.score,
                                     "box": locked.box.tolist(),
                                     "nearness_heuristic": proximity_score(locked.box, width, height)}
                            print(json.dumps(event), flush=True)
                            log.write(json.dumps(event) + "\n")
                            if args.arm:
                                state = "ALIGN"
                                pid.reset()
                                lost_frames = aligned_frames = 0
                                phase_started = time.monotonic()
                            else:
                                state = "DISARMED_PREVIEW"

                elif state == "DISARMED_PREVIEW":
                    # A preview selection is not an implicit authorization to move.
                    if candidates:
                        locked = track_target(locked, candidates, width, height) or locked
                    else:
                        locked = None
                        state = "WAITING"

                elif state in ("ALIGN", "APPROACH"):
                    if (state == "ALIGN" and phase_started is not None and
                            time.monotonic() - phase_started > args.align_timeout):
                        raise SafetyError("alignment timeout")
                    if (state == "APPROACH" and phase_started is not None and
                            time.monotonic() - phase_started > args.approach_timeout):
                        raise SafetyError("approach timeout")
                    match = track_target(locked, candidates, width, height) if locked else None
                    if match is None:
                        lost_frames += 1
                        link.stop()
                        if lost_frames >= 3:
                            raise SafetyError("locked target lost before push; stopped without switching targets")
                    else:
                        lost_frames = 0
                        locked = match
                        cx = (float(match.box[0]) + float(match.box[2])) / 2
                        error = (cx - width / 2) / (width / 2)
                        bottom = float(match.box[3]) / height
                        steer = pid.update(error, time.monotonic())
                        if state == "ALIGN":
                            if abs(error) <= args.center_deadband:
                                aligned_frames += 1
                                link.stop()
                                if aligned_frames >= 3:
                                    state = "APPROACH"
                                    pid.reset()
                                    phase_started = time.monotonic()
                            else:
                                aligned_frames = 0
                                turn = (max(float(args.min_turn_pwm), abs(steer)) *
                                        args.align_turn_scale * (1 if error > 0 else -1))
                                turn = float(np.clip(turn, -args.turn_pwm, args.turn_pwm))
                                # F407 C-interface steering is positive-left; image-right is negative.
                                link.drive(0, -turn)
                        else:
                            if bottom >= args.bottom_fraction:
                                if abs(error) <= args.center_deadband * 1.6:
                                    aligned_frames += 1
                                    link.stop()
                                    if aligned_frames >= 2:
                                        state = "PUSH"
                                        phase_started = time.monotonic()
                                        counts = link.latest
                                        if counts is None:
                                            raise SafetyError("missing F407 encoder counts at push start")
                                        push_counts_start = (counts.left_count, counts.right_count)
                                        lost_frames = 0
                                else:
                                    # Near the lower edge: stop translation and center by pivoting.
                                    aligned_frames = 0
                                    turn = max(float(args.min_turn_pwm), abs(steer)) * (1 if error > 0 else -1)
                                    turn = float(np.clip(turn, -args.turn_pwm, args.turn_pwm))
                                    link.drive(0, -turn)
                            else:
                                aligned_frames = 0
                                # Positive image error means the target is right of center.
                                link.drive(args.forward_pwm, -steer)

                elif state == "PUSH":
                    if phase_started is None or push_counts_start is None or link.latest is None:
                        raise SafetyError("push state lacks timing or encoder baseline")
                    if time.monotonic() - phase_started > args.push_timeout:
                        raise SafetyError("push timeout; claw remains open")
                    progress = (abs(link.latest.left_count - push_counts_start[0]) +
                                abs(link.latest.right_count - push_counts_start[1])) / 2
                    match = track_target(locked, candidates, width, height) if locked else None
                    if match is None:
                        lost_frames += 1
                    else:
                        locked, lost_frames = match, 0
                    if lost_frames >= 4 and progress >= min(20, args.push_ticks):
                        link.stop()
                        state = "CLOSE"
                    elif progress >= args.push_ticks:
                        link.stop()
                        if lost_frames >= 4:
                            state = "CLOSE"
                        else:
                            raise SafetyError("target still visible after push limit; claw remains open")
                    else:
                        link.drive(args.forward_pwm, 0)

                elif state == "CLOSE":
                    link.stop()
                    link.close_claws()
                    state = "RETURN"
                    print(json.dumps({"event": "claws_closed", "left_channel": 2,
                                      "right_channel": 3, "angle_deg": 90}), flush=True)
                    log.write(json.dumps({"event": "claws_closed", "angle_deg": 90}) + "\n")
                    publish_status()
                    link.playback_reverse(args.reverse_timeout)
                    completed = True
                    state = "STANDBY"
                    print(json.dumps({"event": "grab_cycle_complete", "state": state,
                                      "motion_segments": len(link.history)}), flush=True)

                elif state == "STANDBY":
                    # One cycle per run; keep observing, but never auto-start again.
                    if link:
                        link.stop()

                rendered = annotate_state(image, detections, state, locked, not args.arm)
                entry = {"frame": frame_number, "state": state,
                         "detections": detections.tolist(), **timing}
                if locked is not None:
                    entry["locked_box"] = locked.box.tolist()
                    entry["locked_class"] = NAMES[locked.class_id]
                if link and link.latest:
                    entry["tof_front_mm"] = link.latest.front_mm
                    entry["encoder_left"] = link.latest.left_count
                    entry["encoder_right"] = link.latest.right_count
                publish_status()
                write_jpeg_atomic(output / "latest.jpg", rendered)
                log.write(json.dumps(entry) + "\n")
                log.flush()
                if args.show:
                    cv2.imshow(window, rendered)
                    key = cv2.waitKey(1) & 0xFF
                    if key in (27, ord("q"), ord("Q")):
                        break
    except KeyboardInterrupt:
        state = "STOPPED"
        status_error = "interrupted"
        print("Interrupted; stopping motors.", flush=True)
        publish_status()
    except Exception as failure:
        state = "ERROR"
        status_error = str(failure)
        publish_status()
        raise
    finally:
        if link:
            try:
                link.stop()
            except Exception as error:  # noqa: BLE001 - preserve best-effort stop in finally
                print(f"STOP COMMAND FAILED: {error}", flush=True)
            link.serial.close()
        publish_status()
        if bridge is not None and handle:
            bridge.aurora930_close(handle)
        if args.show:
            cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
