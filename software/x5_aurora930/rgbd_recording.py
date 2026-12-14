"""Archive synchronized RGB and metric depth without overlays."""

from datetime import datetime
import json
import threading
from zipfile import ZipFile

import cv2


class RGBDRecording:
    def __init__(self, directory):
        self.directory = directory
        self.lock = threading.Lock()
        self.archive = None
        self.sequence = None
        self.path = None
        self.count = 0
        self.error = None

    @property
    def active(self):
        with self.lock:
            return self.archive is not None

    def start(self, calibration):
        with self.lock:
            if self.archive is not None:
                raise ValueError("已有录像正在进行")
            self.directory.mkdir(parents=True, exist_ok=True)
            self.path = self.directory / datetime.now().strftime("rgbd_%Y%m%d_%H%M%S_%f.zip")
            self.sequence = self.path.with_suffix("")
            (self.sequence / "rgb").mkdir(parents=True)
            (self.sequence / "depth").mkdir()
            self.count = 0
            self.error = None
            metadata = {
                "depth_unit": "mm", "depth_encoding": "uint16 PNG",
                "depth_aligned_to_rgb": False, "invalid_depth": 0,
                "pairing": "rgb/ and depth/ share the same PNG filename",
            }
            (self.sequence / "calibration.json").write_bytes(calibration.read_bytes())
            (self.sequence / "format.json").write_text(json.dumps(metadata), encoding="utf-8")
            with ZipFile(self.path, "x") as archive:
                for name in ("calibration.json", "format.json"):
                    archive.write(self.sequence / name, name)
            self.archive = ZipFile(self.path, "a")

    def append(self, image, depth, device_frame):
        with self.lock:
            if self.archive is None or depth is None:
                return
            try:
                rgb_ok, rgb = cv2.imencode(".png", image, [cv2.IMWRITE_PNG_COMPRESSION, 1])
                depth_ok, encoded_depth = cv2.imencode(".png", depth, [cv2.IMWRITE_PNG_COMPRESSION, 1])
                if not rgb_ok or not depth_ok:
                    raise ValueError("RGB-D PNG 编码失败")
                stem = f"{self.count:06d}_{device_frame[0]}_{device_frame[1]}"
                rgb_name = f"rgb/{stem}.png"
                depth_name = f"depth/{stem}.png"
                rgb = rgb.tobytes()
                encoded_depth = encoded_depth.tobytes()
                (self.sequence / rgb_name).write_bytes(rgb)
                (self.sequence / depth_name).write_bytes(encoded_depth)
                self.archive.writestr(rgb_name, rgb)
                self.archive.writestr(depth_name, encoded_depth)
                self.count += 1
            except (OSError, ValueError, cv2.error) as failure:
                self.error = str(failure)
                self.archive.close()
                self.archive = None

    def stop(self):
        with self.lock:
            if self.archive is not None:
                self.archive.close()
                self.archive = None
            if self.error:
                raise ValueError(f"录像中断：{self.error}")
            if not self.count:
                raise ValueError("没有录到有效 RGB-D 帧")
            return {"name": self.path.name, "pairs": self.count}

    def download_path(self, name):
        with self.lock:
            if self.archive is None and self.path and self.path.name == name and self.count:
                return self.path
        raise FileNotFoundError(name)
