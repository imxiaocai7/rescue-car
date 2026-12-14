"""Save paired raw depth and decoded RGB from one Aurora SDK frame bundle."""

import argparse
import ctypes as ct
import json
from pathlib import Path
import time

import cv2
import numpy as np
from run_aurora930_cpu import AuroraFrame, decode_frame


def capture(bridge_path, out):
    lib = ct.CDLL(str(bridge_path.resolve()))
    lib.aurora930_open.restype = ct.c_void_p
    lib.aurora930_close.argtypes = [ct.c_void_p]
    lib.aurora930_read_pair.argtypes = [ct.c_void_p, ct.POINTER(AuroraFrame),
                                      ct.POINTER(AuroraFrame), ct.c_uint32]
    lib.aurora930_calibration.argtypes = [ct.c_void_p, ct.POINTER(ct.c_float)]
    out.mkdir(parents=True, exist_ok=False)
    handle = lib.aurora930_open()
    if not handle:
        raise RuntimeError("Aurora RGB-D open failed")
    try:
        cal = (ct.c_float * 54)()
        result = lib.aurora930_calibration(handle, cal)
        metadata = {"depth_aligned_to_rgb": False, "depth_encoding": "uint16",
                    "depth_unit_m": 0.001, "pairing": "same SDK GetFrames bundle",
                    "timestamp_unit": "SDK device timestamp, raw"}
        if result == 0:
            for name, offset in (("depth_ir", 0), ("rgb", 21)):
                metadata[name] = dict(zip(
                    ("width", "height", "fx", "fy", "cx", "cy", "distortion_type"),
                    cal[offset:offset + 7]))
                metadata[name]["distortion_coefficients"] = cal[offset + 7:offset + 21]
            metadata["depth_to_rgb"] = {
                "rotation_row_major": cal[42:51], "translation_mm": cal[51:54]}
        else:
            metadata["calibration_error"] = result
        (out / "calibration.json").write_text(json.dumps(metadata, indent=2, allow_nan=False))
        begin = None
        opened_at = time.monotonic()
        pairs = 0
        previous = None
        with (out / "frames.jsonl").open("w", buffering=1) as manifest:
            while begin is None or time.monotonic() - begin < 10:
                rgb, depth = AuroraFrame(), AuroraFrame()
                if lib.aurora930_read_pair(handle, ct.byref(rgb), ct.byref(depth), 500) != 0:
                    if begin is None and time.monotonic() - opened_at > 8:
                        raise RuntimeError("no complete RGB-D SDK bundle received")
                    continue
                key = (rgb.index, rgb.timestamp, depth.index, depth.timestamp)
                if key == previous:
                    continue
                previous = key
                if depth.size != depth.width * depth.height * 2:
                    raise RuntimeError(f"unexpected raw depth size {depth.size}")
                raw = np.frombuffer(ct.string_at(depth.data, depth.size), dtype="<u2")
                raw = raw.reshape(depth.height, depth.width)
                begin = time.monotonic() if begin is None else begin
                stem = f"{pairs:05d}_{rgb.timestamp}_{depth.timestamp}"
                rgb_name, depth_name = f"{stem}_rgb.png", f"{stem}_depth.png"
                if not (cv2.imwrite(str(out / rgb_name), decode_frame(rgb)) and
                        cv2.imwrite(str(out / depth_name), raw)):
                    raise RuntimeError("image write failed")
                manifest.write(json.dumps({
                    "pair": pairs, "rgb": rgb_name, "depth": depth_name,
                    "rgb_device_index": rgb.index, "depth_device_index": depth.index,
                    "rgb_device_timestamp": rgb.timestamp, "depth_device_timestamp": depth.timestamp,
                    "rgb_size": [rgb.width, rgb.height], "depth_size": [depth.width, depth.height],
                    "depth_nonzero": int(np.count_nonzero(raw))}) + "\n")
                pairs += 1
        print(f"Saved {pairs} pairs in {out}")
    finally:
        lib.aurora930_close(handle)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bridge", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    capture(args.bridge, args.output)
