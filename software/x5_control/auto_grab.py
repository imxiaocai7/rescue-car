"""Run one grab cycle from an externally supplied target observation."""

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import time

from f407_link import F407Link, SafetyError, clip


@dataclass(frozen=True)
class Observation:
    sequence: int
    timestamp: float
    target_id: str | None
    center_error: float | None
    bottom: float | None


def read_observation(path: Path) -> Observation | None:
    try:
        raw = json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return None
    if not isinstance(raw, dict):
        raise SafetyError("target observation must be a JSON object")
    sequence, timestamp = raw.get("sequence"), raw.get("timestamp")
    if type(sequence) is not int or sequence < 0 or type(timestamp) not in (float, int):
        raise SafetyError("invalid observation sequence or timestamp")
    age = time.time() - timestamp
    if not math.isfinite(age) or age < -0.1:
        raise SafetyError("invalid observation timestamp")
    if age > 0.4:
        return None
    target = raw.get("target")
    if target is None:
        return Observation(sequence, timestamp, None, None, None)
    if not isinstance(target, dict) or not isinstance(target.get("id"), str) or not target["id"]:
        raise SafetyError("target requires a stable id")
    error, bottom = target.get("center_error"), target.get("bottom")
    if (type(error) not in (float, int) or not -1 <= error <= 1 or
            type(bottom) not in (float, int) or not 0 <= bottom <= 1):
        raise SafetyError("invalid target center_error or bottom")
    return Observation(sequence, timestamp, target["id"], error, bottom)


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
            self.integral = float(clip(self.integral + error * dt, -1.0, 1.0))
        derivative = 0.0 if dt == 0 or self.previous_error is None else (error - self.previous_error) / dt
        output = self.kp * error + self.ki * self.integral + self.kd * derivative
        self.previous_error, self.previous_time = error, now
        return float(clip(output, -self.limit, self.limit))


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--serial", default="/dev/ttyACM0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--push-ticks", type=int,
                        help="required unless --dry-run; maximum forward encoder ticks while pushing")
    parser.add_argument("--max-pwm", type=int, default=1000,
                        help="maximum mixed wheel output in permille (1..1000)")
    parser.add_argument("--forward-pwm", type=int, default=700,
                        help="forward throttle in permille")
    parser.add_argument("--turn-pwm", type=int, default=1000,
                        help="turn axis limit in permille")
    parser.add_argument("--min-turn-pwm", type=int, default=700,
                        help="minimum active turn command in permille")
    parser.add_argument("--align-turn-scale", type=float, default=0.5,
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
    parser.add_argument("--target-file", type=Path, required=True)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--dry-run", action="store_true",
                        help="observe input without opening serial; hardware control is enabled by default")
    args = parser.parse_args()
    args.arm = not args.dry_run
    return args


def write_json_atomic(path: Path, value: dict) -> None:
    temp = path.with_name(path.name + ".tmp")
    temp.write_text(json.dumps(value, ensure_ascii=False), encoding="utf-8")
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


def main() -> int:
    args = parse_args()
    validate_args(args)
    output = args.output or Path("runs/auto_grab") / time.strftime("%Y%m%d_%H%M%S")
    output.mkdir(parents=True, exist_ok=False)
    status_path = output / "status.json"
    link = None
    state = "WAITING"
    locked: str | None = None
    last_sequence = -1
    last_observation_at = time.monotonic()
    lost_frames = 0
    aligned_frames = 0
    phase_started: float | None = None
    push_counts_start: tuple[int, int] | None = None
    pid = PID(args.kp, args.ki, args.kd, args.turn_pwm)
    completed = False
    frame_number = 0
    status_error: str | None = None
    fault_stage: str | None = None

    def publish_status(error_text: str | None = None) -> None:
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
                                        "target_id": locked, "motor": motor,
                                        "telemetry": telemetry,
                                        "error": error_text if error_text is not None else status_error,
                                        "fault_stage": fault_stage,
                                        "updated_unix": time.time()})

    publish_status()

    try:
        if args.arm:
            print("ARMED: motor control is enabled; send Ctrl-C to stop.", flush=True)
            link = F407Link(args.serial, args.baud, args.max_pwm)
            link.wait_telemetry()
            link.stop()  # safe initial state and command-ACK check; motors stay at zero
        with (output / "events.jsonl").open("x", encoding="utf-8") as log:
            while True:
                if state not in ("CLOSE", "STANDBY"):
                    observation = read_observation(args.target_file)
                    if observation is None:
                        if state not in ("WAITING", "DISARMED_PREVIEW"):
                            raise SafetyError("target observation timed out")
                        time.sleep(0.03)
                        continue
                    if observation.sequence < last_sequence:
                        raise SafetyError("target observation sequence moved backwards")
                    if observation.sequence == last_sequence:
                        if state in ("ALIGN", "APPROACH", "PUSH") and time.monotonic() - last_observation_at > 0.4:
                            raise SafetyError("target observation timed out")
                        time.sleep(0.03)
                        continue
                    last_sequence = observation.sequence
                    last_observation_at = time.monotonic()
                    frame_number += 1
                else:
                    time.sleep(0.03)
                if link:
                    link.poll()
                    link.check_motion_feedback()

                if state == "WAITING":
                    if link:
                        link.stop()
                    if not completed:
                        locked = observation.target_id
                        if locked is not None:
                            log.write(json.dumps({"event": "target_locked", "target_id": locked}) + "\n")
                            if args.arm:
                                state = "ALIGN"
                                pid.reset()
                                lost_frames = aligned_frames = 0
                                phase_started = time.monotonic()
                            else:
                                state = "DISARMED_PREVIEW"

                elif state == "DISARMED_PREVIEW":
                    locked = observation.target_id
                    if locked is None:
                        state = "WAITING"

                elif state in ("ALIGN", "APPROACH"):
                    if (state == "ALIGN" and phase_started is not None and
                            time.monotonic() - phase_started > args.align_timeout):
                        raise SafetyError("alignment timeout")
                    if (state == "APPROACH" and phase_started is not None and
                            time.monotonic() - phase_started > args.approach_timeout):
                        raise SafetyError("approach timeout")
                    match = observation if observation.target_id == locked else None
                    if match is None:
                        lost_frames += 1
                        link.stop()
                        if lost_frames >= 3:
                            raise SafetyError("locked target lost before push; stopped without switching targets")
                    else:
                        lost_frames = 0
                        error = match.center_error
                        bottom = match.bottom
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
                                turn = float(clip(turn, -args.turn_pwm, args.turn_pwm))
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
                                    turn = float(clip(turn, -args.turn_pwm, args.turn_pwm))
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
                    match = observation if observation.target_id == locked else None
                    if match is None:
                        lost_frames += 1
                    else:
                        lost_frames = 0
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

                publish_status()
    except KeyboardInterrupt:
        state = "STOPPED"
        status_error = "interrupted"
        print("Interrupted; stopping motors.", flush=True)
        publish_status()
    except Exception as failure:
        fault_stage = state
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
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
