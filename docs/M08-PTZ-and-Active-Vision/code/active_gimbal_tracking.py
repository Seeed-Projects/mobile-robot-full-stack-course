#!/usr/bin/env python3
"""Two-axis gimbal active target tracking for the WHEELTEC C06 controller.

Default operation is preview-only.  Add --actuate --port /dev/ttyTHS1 only after
the C06 OLED shows ``Mode: Usart`` and the correct physical UART has been verified.
"""

from __future__ import annotations

import argparse
import os
import struct
import sys
import termios
import time
from pathlib import Path
from dataclasses import dataclass

import cv2
import numpy as np
import onnxruntime as ort


@dataclass
class PID:
    kp: float
    ki: float = 0.0
    kd: float = 0.0
    integral_limit: float = 80.0
    integral: float = 0.0
    previous_error: float | None = None

    def step(self, error: float, dt: float) -> float:
        self.integral = float(np.clip(self.integral + error * dt,
                                      -self.integral_limit, self.integral_limit))
        derivative = 0.0 if self.previous_error is None or dt <= 0 else (error - self.previous_error) / dt
        self.previous_error = error
        return self.kp * error + self.ki * self.integral + self.kd * derivative

    def reset(self) -> None:
        self.integral = 0.0
        self.previous_error = None


class C06Serial:
    """C06 USART protocol: FF FE pan tilt 00 00 00 00 00 XOR."""

    def __init__(self, port: str):
        self.fd = os.open(port, os.O_WRONLY | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(self.fd)
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0
        attrs[4] = termios.B115200
        attrs[5] = termios.B115200
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)

    def send(self, pan: int, tilt: int) -> None:
        # C06's packet fields are bytes.  Keep values inside wire representation.
        pan, tilt = int(np.clip(pan, 0, 255)), int(np.clip(tilt, 0, 180))
        # The installed servos are swapped relative to the C06 channel labels.
        payload = bytes((tilt, pan, 0, 0, 0, 0, 0))
        checksum = 0
        for value in payload:
            checksum ^= value
        os.write(self.fd, bytes((0xFF, 0xFE)) + payload + bytes((checksum,)))

    def close(self) -> None:
        os.close(self.fd)


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--camera', type=int, default=10, help='V4L2 color camera index (default: 10 on this Jetson)')
    p.add_argument('--width', type=int, default=640)
    p.add_argument('--height', type=int, default=480)
    p.add_argument('--window-width', type=int, default=0, help='optional resizable preview window width')
    p.add_argument('--window-height', type=int, default=0, help='optional resizable preview window height')
    p.add_argument('--port', help='C06 UART, e.g. /dev/ttyTHS1 or /dev/ttyACM0')
    p.add_argument('--actuate', action='store_true', help='enable physical C06 commands (off by default)')
    p.add_argument('--pan', type=float, default=40.0, help='initial physical horizontal target')
    p.add_argument('--tilt', type=float, default=120.0, help='initial physical vertical target')
    p.add_argument('--pan-min', type=float, default=15.0)
    p.add_argument('--pan-max', type=float, default=171.0,
                   help='C06 arm channel limits physical pan to 171 degrees')
    p.add_argument('--tilt-min', type=float, default=9.0)
    p.add_argument('--tilt-max', type=float, default=171.0)
    p.add_argument('--kp', type=float, default=0.12, help='P gain in servo-degrees/second/pixel')
    p.add_argument('--error-scale', type=float, default=120.0, help='pixel error for nonlinear proportional scaling')
    p.add_argument('--ki', type=float, default=0.0)
    p.add_argument('--kd', type=float, default=0.0)
    p.add_argument('--deadband', type=float, default=35.0, help='pixel deadband')
    p.add_argument('--ema', type=float, default=0.5, help='target EMA factor (0..1)')
    p.add_argument('--control-period', type=float, default=0.20, help='seconds between control updates')
    p.add_argument('--max-speed', type=float, default=15.0, help='maximum servo command speed in degrees/second')
    p.add_argument('--invert-pan', action='store_true')
    p.add_argument('--invert-tilt', action='store_true')
    p.add_argument('--confidence', type=float, default=0.35, help='YOLO banana confidence threshold')
    return p.parse_args()


class BananaDetector:
    def __init__(self, confidence: float):
        models = Path(__file__).resolve().parent / 'models'
        self.net = ort.InferenceSession(str(models / 'yolo26n.onnx'), providers=['CPUExecutionProvider'])
        self.input_name = self.net.get_inputs()[0].name
        self.confidence = confidence

    def detect(self, frame: np.ndarray) -> tuple[float, float, float, float, float, float] | None:
        h, w = frame.shape[:2]
        scale = min(640 / w, 640 / h)
        nw, nh = round(w * scale), round(h * scale)
        left, top = (640 - nw) // 2, (640 - nh) // 2
        padded = np.full((640, 640, 3), 114, dtype=np.uint8)
        padded[top:top + nh, left:left + nw] = cv2.resize(frame, (nw, nh))
        blob = cv2.dnn.blobFromImage(padded, 1 / 255.0, (640, 640), swapRB=True)
        candidates = []
        output = self.net.run(None, {self.input_name: blob})[0]
        if output.ndim != 3 or output.shape[-1] != 6:
            raise RuntimeError(f'Unsupported YOLO26 output shape: {output.shape}')
        for x1, y1, x2, y2, confidence, class_id in output[0]:
            if int(class_id) == 46 and confidence >= self.confidence:  # COCO: banana
                x1, x2 = (x1 - left) / scale, (x2 - left) / scale
                y1, y2 = (y1 - top) / scale, (y2 - top) / scale
                candidates.append((float(confidence), float((x1+x2)/2), float((y1+y2)/2),
                                   float(x2-x1), float(y2-y1)))
        if not candidates:
            return None
        confidence, x, y, bw, bh = max(candidates)
        return x, y, bw, bh, confidence, float(len(candidates))


def main() -> int:
    a = parse_args()
    if a.actuate and not a.port:
        raise SystemExit('--actuate requires --port; preview mode never opens a serial port.')
    if not (0 < a.ema <= 1 and 9 <= a.pan_min <= a.pan <= a.pan_max <= 171 and 9 <= a.tilt_min <= a.tilt <= a.tilt_max <= 171 and a.control_period > 0 and a.max_speed > 0 and a.error_scale > 0 and ((a.window_width == 0 and a.window_height == 0) or (a.window_width > 0 and a.window_height > 0))):
        raise SystemExit('invalid EMA or mechanical limits')

    detector = BananaDetector(a.confidence)
    cap = cv2.VideoCapture(a.camera, cv2.CAP_V4L2)
    # Best effort: reduce stale V4L2 frames when the camera backend supports it.
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, a.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, a.height)
    if not cap.isOpened():
        raise SystemExit(f'cannot open /dev/video{a.camera}')
    controller = C06Serial(a.port) if a.actuate else None
    window_name = 'C06 active tracking (q to quit)'
    if a.window_width and a.window_height:
        cv2.namedWindow(window_name, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
        cv2.resizeWindow(window_name, a.window_width, a.window_height)
    pan, tilt = a.pan, a.tilt
    pid_x, pid_y = PID(a.kp, a.ki, a.kd), PID(a.kp, a.ki, a.kd)
    filtered: tuple[float, float] | None = None
    last_control = time.monotonic()
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                print('camera frame read failed', file=sys.stderr)
                continue
            target = detector.detect(frame)
            now = time.monotonic()
            h, w = frame.shape[:2]
            if target:
                x, y, bw, bh, confidence, _ = target
                if filtered is None:
                    filtered = (x, y)
                else:
                    filtered = (a.ema * x + (1 - a.ema) * filtered[0],
                                a.ema * y + (1 - a.ema) * filtered[1])
                ex, ey = filtered[0] - w / 2, filtered[1] - h / 2
                # Deadband prevents jitter around the image center.
                ex = 0.0 if abs(ex) < a.deadband else ex
                ey = 0.0 if abs(ey) < a.deadband else ey
                # On this mount increasing pan turns left; increasing tilt turns down.
                sx = 1.0 if a.invert_pan else -1.0
                sy = -1.0 if a.invert_tilt else 1.0
                elapsed = now - last_control
                if elapsed >= a.control_period:
                    # A delayed frame must not accumulate a large catch-up movement.
                    dt = min(elapsed, a.control_period)
                    # Quadratic near the center, linear beyond error-scale; then speed-limited.
                    shaped_x = ex * min(abs(ex) / a.error_scale, 1.0)
                    shaped_y = ey * min(abs(ey) / a.error_scale, 1.0)
                    vx = float(np.clip(pid_x.step(shaped_x, dt), -a.max_speed, a.max_speed)) if ex else 0.0
                    vy = float(np.clip(pid_y.step(shaped_y, dt), -a.max_speed, a.max_speed)) if ey else 0.0
                    if not ex: pid_x.reset()
                    if not ey: pid_y.reset()
                    pan = float(np.clip(pan + sx * vx * dt, a.pan_min, a.pan_max))
                    tilt = float(np.clip(tilt + sy * vy * dt, a.tilt_min, a.tilt_max))
                    if controller and (ex or ey):
                        controller.send(round(pan), round(tilt))
                    last_control = now
                left, top = int(x - bw / 2), int(y - bh / 2)
                right, bottom = int(x + bw / 2), int(y + bh / 2)
                cv2.rectangle(frame, (left, top), (right, bottom), (0, 255, 0), 2)
                cv2.putText(frame, f'banana {confidence:.0%}', (max(0, left), max(20, top - 8)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                cv2.putText(frame, f'error=({ex:+.0f},{ey:+.0f}) pan={pan:.0f} tilt={tilt:.0f}', (15, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
            else:
                pid_x.reset(); pid_y.reset(); filtered = None
                last_control = now
                cv2.putText(frame, 'target lost: gimbal held', (15, 30), cv2.FONT_HERSHEY_SIMPLEX,
                            0.65, (0, 180, 255), 2)
            cv2.line(frame, (w // 2 - 14, h // 2), (w // 2 + 14, h // 2), (255, 255, 0), 1)
            cv2.line(frame, (w // 2, h // 2 - 14), (w // 2, h // 2 + 14), (255, 255, 0), 1)
            cv2.putText(frame, 'ACTUATING' if controller else 'PREVIEW ONLY', (15, h - 15),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255) if controller else (255, 255, 0), 2)
            cv2.imshow(window_name, frame)
            if cv2.waitKey(1) & 0xFF in (ord('q'), 27):
                break
    finally:
        cap.release(); cv2.destroyAllWindows()
        if controller:
            controller.close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
