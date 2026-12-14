"""Record a 15-second open-loop clockwise PWM ramp over F407 USB CDC."""

import argparse
import csv
from datetime import datetime, timezone
from pathlib import Path
import signal
import time


FIELDS = ("utc", "elapsed_s", "event", "command_left", "command_right",
          "mcu_tick_ms", "left_rpm_x100", "right_rpm_x100", "left_count",
          "right_count", "left_pwm", "right_pwm", "detail")


def run(port, log, direction):
    started = time.monotonic()
    latest = None
    last_sample = None
    command = (0, 0)
    buffer = bytearray()

    def record(event, values=(), detail=""):
        log.writerow([datetime.now(timezone.utc).isoformat(), round(time.monotonic() - started, 4),
                      event, *command, *(values or ("",) * 7), detail])

    def read_one():
        nonlocal latest, last_sample
        buffer.extend(port.read_until(b"\n", size=512))
        if b"\n" not in buffer:
            if len(buffer) > 512:
                raise RuntimeError("F407 telemetry line too long")
            return None
        raw, _, remaining = buffer.partition(b"\n")
        buffer[:] = remaining
        line = raw.decode("ascii", errors="replace").strip("\r\x00 ")
        if line.startswith("T,"):
            try:
                values = tuple(map(int, line.split(",")[1:8]))
            except ValueError:
                return None
            if len(values) == 7:
                if latest and values[0] < latest[0]:
                    raise RuntimeError("F407 tick went backwards during capture")
                if latest is None or values[0] != latest[0]:
                    latest, last_sample = values, time.monotonic()
                    record("telemetry", values)
        return line

    def send(pwm, event):
        nonlocal command
        command = (direction * pwm, -direction * pwm)
        record(event)
        port.write(f"M,{command[0]},{command[1]}\r\n".encode("ascii"))
        limit = time.monotonic() + 0.35
        while time.monotonic() < limit:
            reply = read_one()
            if reply == "A,OK":
                return
            if reply and reply.startswith("E,"):
                raise RuntimeError(f"{command}: {reply}")
        raise RuntimeError(f"{command}: no F407 ACK")

    try:
        warmup = time.monotonic() + 0.4
        while time.monotonic() < warmup:
            read_one()
        for attempt in range(3):
            try:
                send(0, "stop")
                break
            except RuntimeError as exc:
                record("zero_retry", detail=str(exc))
                if attempt == 2:
                    raise
                time.sleep(0.15)
        until = time.monotonic() + 1
        while time.monotonic() < until:
            read_one()
        if latest is None or time.monotonic() - last_sample > 0.4:
            raise RuntimeError("No fresh F407 telemetry")
        if max(abs(latest[1]), abs(latest[2])) > 200 or latest[5:] != (0, 0):
            raise RuntimeError("Expected both wheels stopped before ramp")
        origin = time.monotonic()
        next_step = origin
        while True:
            now = time.monotonic()
            if now - last_sample > 0.4:
                raise RuntimeError("F407 telemetry lost")
            if now < next_step:
                read_one()
                continue
            pwm = min(1000, int((now - origin) * 1000 / 15))
            send(pwm, "ramp")
            if pwm == 1000:
                break
            next_step = min(origin + 15, now + 0.05)
    except BaseException as exc:
        record("error", detail=str(exc) or type(exc).__name__)
        raise
    finally:
        # Write zero immediately even if the previous exchange failed.
        try:
            send(0, "stop")
        except BaseException as exc:
            port.write(b"M,0,0\r\n")
            record("stop_unconfirmed", detail=str(exc))
            raise
        until = time.monotonic() + 0.6
        while time.monotonic() < until:
            read_one()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--serial", default="/dev/ttyACM0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--reverse", action="store_true", help="invert both outputs")
    args = parser.parse_args()
    import serial

    def stop_signal(_number, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop_signal)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", encoding="utf-8", newline="", buffering=1) as stream:
        writer = csv.writer(stream)
        writer.writerow(FIELDS)
        with serial.Serial(args.serial, baudrate=args.baud, timeout=0.015,
                           write_timeout=0.2, exclusive=True) as port:
            run(port, writer, -1 if args.reverse else 1)
    print(f"Saved {args.output}", flush=True)


if __name__ == "__main__":
    main()
