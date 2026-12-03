"""Local-only web console for F407 on the RDK X5."""

from __future__ import annotations

import argparse
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

from f407_link import F407Link, SafetyError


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


class RobotConsole:
    def __init__(self, target_file: Path | None, serial_port: str,
                 baud: int, max_pwm: int,
                 output_root: Path):
        self.serial_port = serial_port
        self.baud = baud
        self.max_pwm = max_pwm
        self.target_file = target_file.resolve() if target_file else None
        self.output_root = output_root.resolve()
        self.lock = threading.RLock()
        self.link: F407Link | None = None
        self.auto_process: subprocess.Popen | None = None
        self.auto_dir: Path | None = None
        self.auto_log = None
        self.mode = "manual"
        self.status = {
            "mode": "manual", "stage": "手动控制",
            "serial": "checking",
            "telemetry": None, "motor": {"left": 0, "right": 0},
            "error": None, "serial_error": None,
            "fault": None,
            "updated_unix": time.time(),
        }
        self._open_manual_link()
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
            link.stop()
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
            if mode == "manual":
                self._poll_manual()
                continue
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
                            "serial": "owned by auto script",
                            "target_id": auto_status.get("target_id"),
                            "motor": auto_status.get("motor") or {"left": 0, "right": 0},
                            "telemetry": telemetry,
                            "auto": auto_status, "error": auto_status.get("error"),
                            "fault": self._auto_fault(auto_status) if stage == "ERROR" else None,
                            "updated_unix": time.time(),
                        })

    def _poll_manual(self) -> None:
        with self.lock:
            link = self.link
            if self.mode != "manual" or link is None:
                return
            try:
                link.poll()
                link.check_motion_feedback()
            except Exception as failure:
                self.status.update(fault=str(failure), stage="故障停止")
                try:
                    link.stop()
                except Exception as stop_error:
                    self.status.update(serial="offline", serial_error=str(stop_error))
                    link.serial.close()
                    self.link = None
            if self.link is not None:
                self.status["motor"] = dict(zip(("left", "right"), link.current_raw))

    @staticmethod
    def _auto_fault(status: dict) -> str:
        reason = status.get("error") or "自动脚本未记录具体原因"
        phase = status.get("fault_stage")
        return f"{STAGE_NAMES.get(phase, phase)}阶段：{reason}" if phase else reason

    def _release_manual(self) -> None:
        with self.lock:
            link = self.link
            self.link = None
        if link is not None:
            try:
                link.stop()
            finally:
                link.serial.close()

    def start_auto(self, push_ticks: int) -> dict:
        if self.target_file is None:
            raise RuntimeError("未配置 --target-file，无法启动自动抓取")
        if not 1 <= push_ticks <= 300:
            raise ValueError("推行计数需为 1–300")
        with self.lock:
            if self.mode != "manual" or self.auto_process is not None:
                raise RuntimeError("当前不在手动模式")
            if self.status.get("fault"):
                raise RuntimeError("请先清除故障再启动自动抓取")
            self.mode = "starting_auto"
            self.status.update({"mode": "auto", "stage": "正在切换串口",
                                "fault": None, "error": None})
            if self.link is None:
                self.mode = "manual"
                self.status.update(mode="manual", stage="手动控制")
                raise RuntimeError("F407 串口未连接")
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
            run_dir = self.output_root / stamp
            command = [
                sys.executable, str(Path(__file__).with_name("auto_grab.py")),
                "--target-file", str(self.target_file),
                "--serial", self.serial_port, "--baud", str(self.baud),
                "--push-ticks", str(push_ticks),
                "--max-pwm", str(self.max_pwm),
                "--forward-pwm", str(min(700, self.max_pwm)),
                "--turn-pwm", str(self.max_pwm),
                "--min-turn-pwm", str(min(700, self.max_pwm)),
                "--align-turn-scale", "0.5",
                "--output", str(run_dir),
            ]
            try:
                run_dir.parent.mkdir(parents=True, exist_ok=True)
                self._release_manual()
                self.auto_log = (run_dir.parent / f"{stamp}.log").open("w", encoding="utf-8")
                proc = subprocess.Popen(command, cwd=str(Path(__file__).parent),
                                        stdin=subprocess.DEVNULL, stdout=self.auto_log,
                                        stderr=subprocess.STDOUT, start_new_session=True)
            except Exception as failure:
                if self.auto_log:
                    self.auto_log.close()
                    self.auto_log = None
                self.mode = "manual"
                self.status.update(mode="manual", stage="故障停止",
                                   fault=f"自动脚本启动失败：{failure}")
                if self.link is None:
                    self._open_manual_link()
                raise
            self.auto_process = proc
            self.auto_dir = run_dir
            self.mode = "auto"
            self.status.update(mode="auto", stage="启动中", error=None,
                               fault=None, target_id=None)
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

    def manual_drive(self, throttle: int, steering: int) -> dict:
        if abs(throttle) > 1000 or abs(steering) > 1000:
            raise ValueError("油门和转向输入范围为 ±1000‰")
        with self.lock:
            if self.mode != "manual":
                raise RuntimeError("自动运行中，先停止自动脚本")
            if self.status.get("fault"):
                raise RuntimeError(f"故障锁定：{self.status['fault']}；先清除故障后才能移动")
            if self.link is None:
                raise RuntimeError("F407 串口未连接")
            self.link.drive(throttle, steering)
            self.status["motor"] = {"left": self.link.current_raw[0],
                                     "right": self.link.current_raw[1]}
            self.status["updated_unix"] = time.time()
        return {"ok": True, "throttle": throttle, "steering": steering}

    def stop(self, manual_only: bool = False) -> dict:
        with self.lock:
            if manual_only and self.mode != "manual":
                return {"ok": True}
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
            if self.mode != "manual":
                raise RuntimeError("自动脚本运行中不能清除故障")
            if self.link is None:
                raise RuntimeError("F407 串口未连接，无法确认停车与清除故障")
            self.link.stop()
            self.status.update({"fault": None, "error": None, "stage": "手动控制",
                                "motor": {"left": 0, "right": 0},
                                "updated_unix": time.time()})
        return {"ok": True, "message": "已停车并清除故障锁定"}

    def gripper(self, action: str) -> dict:
        with self.lock:
            if self.mode != "manual" or self.link is None:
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

    def snapshot(self) -> dict:
        with self.lock:
            result = dict(self.status)
            result["motor"] = dict(self.status.get("motor") or {"left": 0, "right": 0})
            if self.link is not None:
                result["serial"] = "online"
                result["telemetry"] = self._telemetry_dict(self.link)
            if self.mode in ("auto", "starting_auto", "stopping_auto"):
                result["mode"] = "auto"
            if self.mode not in ("auto", "starting_auto"):
                errors = [self.status.get("fault"), self.status.get("serial_error")]
                result["error"] = "；".join(item for item in errors if item) or None
            result["auto_configured"] = self.target_file is not None
            result["updated_unix"] = time.time()
            return result

    def close(self) -> None:
        self.stop()
        self.monitor_stop.set()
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
            if length > 4096:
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
            elif self.path == "/api/status":
                self._json(manager.snapshot())
            else:
                self._json({"error": "not found"}, 404)

        def do_POST(self):
            try:
                if self.headers.get_content_type() != "application/json":
                    raise ValueError("请求必须使用 application/json")
                body = self._body_json()
                if self.path == "/api/control":
                    result = manager.manual_drive(int(body.get("throttle", 0)),
                                                   int(body.get("steering", 0)))
                elif self.path == "/api/stop":
                    result = manager.stop()
                elif self.path == "/api/manual/stop":
                    result = manager.stop(manual_only=True)
                elif self.path == "/api/fault/reset":
                    result = manager.reset_fault()
                elif self.path == "/api/gripper":
                    result = manager.gripper(str(body.get("action", "")))
                elif self.path == "/api/auto/start":
                    result = manager.start_auto(int(body.get("push_ticks", 0)))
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
    parser.add_argument("--serial", default="/dev/ttyACM0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--max-pwm", type=int, default=1000)
    parser.add_argument("--target-file", type=Path, help="optional input for automatic grab")
    parser.add_argument("--bind", default="127.0.0.1",
                        help="keep localhost-only and access through an SSH tunnel")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--output-root", type=Path, default=Path("runs/auto_grab_console"))
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if not 1 <= args.max_pwm <= 1000:
        raise SystemExit("--max-pwm must be 1..1000 permille wheel output")
    manager = RobotConsole(args.target_file, args.serial, args.baud,
                           args.max_pwm, args.output_root)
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
