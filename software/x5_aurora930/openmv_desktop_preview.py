"""Visible framing preview; wait for one explicitly identified OpenMV, no recording."""

import argparse
from pathlib import Path
import sys
import time

import cv2
import numpy as np
from serial.tools import list_ports

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'pc'))
import view_openmv_usb


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--serial-number', required=True)
    parser.add_argument('--duration', type=int, default=1800)
    args = parser.parse_args()
    if args.duration <= 0:
        parser.error('duration must be positive')
    window = view_openmv_usb.WINDOW
    cv2.namedWindow(window, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(window, 960, 720)
    waiting = np.zeros((240, 320, 3), np.uint8)
    cv2.putText(waiting, 'Connect OpenMV to X5 USB', (12, 95), cv2.FONT_HERSHEY_SIMPLEX, .5, (255, 255, 255), 1)
    cv2.putText(waiting, 'Framing preview - NO RECORDING', (12, 130), cv2.FONT_HERSHEY_SIMPLEX, .45, (80, 230, 80), 1)
    cv2.putText(waiting, 'Q / Esc closes this window', (12, 170), cv2.FONT_HERSHEY_SIMPLEX, .45, (220, 220, 220), 1)
    print('VISIBLE_PREVIEW_WAITING_FOR_CAMERA', flush=True)
    start = time.monotonic()
    try:
        while time.monotonic() - start < args.duration:
            cv2.imshow(window, waiting)
            if cv2.waitKey(100) & 0xFF in (27, ord('q'), ord('Q')) or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                return 0
            matches = [p for p in list_ports.comports()
                       if p.vid == 0x37C5 and p.pid == 0x124A and p.serial_number == args.serial_number]
            if len(matches) == 1:
                print('VISIBLE_PREVIEW_CAMERA_CONNECTED ' + matches[0].device, flush=True)
                sys.argv = [sys.argv[0], '--port', matches[0].device, '--start-preview', '--duration', str(args.duration)]
                return view_openmv_usb.main()
        return 0
    finally:
        cv2.destroyAllWindows()


if __name__ == '__main__':
    raise SystemExit(main())
