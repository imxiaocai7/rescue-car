"""F407 chassis and claw commands over USB CDC."""

from dataclasses import dataclass
import re
import time


def clip(value: float, low: float, high: float) -> float:
    return min(high, max(low, value))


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


class F407Link:
    """USB CDC link using the F407 chassis C/S/T text protocol."""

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
        """Send C,<throttle>,<steering>; positive throttle is forward, steering left."""
        throttle = int(round(float(clip(throttle, -1000, 1000))))
        steering = int(round(float(clip(steering, -1000, 1000))))
        left = -throttle + steering
        right = -throttle - steering
        peak = max(abs(left), abs(right))
        if peak > self.max_pwm:
            scale = self.max_pwm / peak
            throttle = int(throttle * scale)
            steering = int(steering * scale)
            left = -throttle + steering
            right = -throttle - steering
        control = (throttle, steering)
        now = time.monotonic()
        if control == self.current_control and not force and now - self.last_tx < 0.25:
            self.poll()
            return
        changed = control != self.current_control
        if changed:
            self._record_segment(now)
        self._send_line(f"C,{throttle},{steering}")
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
        self._send_line("C,0,0")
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

    def set_servo(self, channel: int, angle: int) -> None:
        if channel not in (1, 2, 3) or not 0 <= angle <= 180:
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
