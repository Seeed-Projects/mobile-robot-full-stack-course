#!/usr/bin/env python3
"""Read-only Unix Socket RGB-D client for M7 Gemini 2 frames.sock + 3D deprojection."""

from __future__ import annotations

import io
import json
import math
import os
import socket
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Tuple

import cv2
import numpy as np


def find_frames_sockets() -> list[Path]:
    runtime = Path(os.getenv("XDG_RUNTIME_DIR") or f"/run/user/{os.getuid()}")
    env = os.getenv("M7_RGBD_SOCKET")
    candidates: list[Path] = [Path(env)] if env else []
    candidates.extend(sorted(runtime.glob("m7-model-*/frames.sock")))
    return list(dict.fromkeys(p for p in candidates if p.is_socket()))


@dataclass
class RGBDFrame:
    rgb_bgr: np.ndarray                 # (H_rgb, W_rgb, 3) uint8 BGR
    depth_m: Optional[np.ndarray]       # (H_z, W_z) float32 meters, aligned to color optical frame
    k: Optional[np.ndarray]             # (3, 3) float64 intrinsics for (W_z, H_z)
    d: Optional[np.ndarray]             # (8,) float64 distortion coeffs
    stamp_ns: int
    received_mono: float
    socket_path: str
    is_full_fov: bool
    has_depth: bool


class GeminiRGBDReader:
    """Background reader for Gemini 2 via M7 frames.sock OR direct pyorbbecsdk (30 FPS)."""

    def __init__(self, poll_hz: float = 15.0, source: str = "auto") -> None:
        self.poll_hz = max(1.0, min(30.0, float(poll_hz)))
        self.requested_source = source  # "auto" | "sdk" | "socket"
        self.active_source: str = source
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

        self._latest: Optional[RGBDFrame] = None
        self._last_error: Optional[str] = "尚未启动"
        self._rgb_jpg_cache: Optional[Tuple[int, bytes]] = None
        self._depth_jpg_cache: Optional[Tuple[int, bytes]] = None
        self._frame_count: int = 0

        # Optional user-tunable fine calibration offset in mount_plane (meters)
        self.world_offset_xyz = np.array([0.0, 0.0, 0.0], dtype=float)

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        if self.requested_source == "sdk":
            self.active_source = "sdk"
            target = self._loop_sdk
        elif self.requested_source == "socket":
            self.active_source = "socket"
            target = self._loop_socket
        else:
            # auto: prefer direct SDK if frames.sock is not present, else socket
            if find_frames_sockets():
                self.active_source = "socket"
                target = self._loop_socket
            else:
                self.active_source = "sdk"
                target = self._loop_sdk
        self._thread = threading.Thread(target=target, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=2.5)

    def _read_once(self) -> RGBDFrame:
        socks = find_frames_sockets()
        if not socks:
            raise RuntimeError("未找到 /run/user/*/m7-model-*/frames.sock")

        last_err = "读取 frames.sock 失败"
        for sp in socks:
            try:
                with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s:
                    s.settimeout(0.55)
                    s.connect(str(sp))
                    with s.makefile("rb") as f:
                        data = f.read(8 * 1024 * 1024)
            except OSError as exc:
                last_err = str(exc)
                continue
            if not data:
                last_err = "空帧"
                continue
            with np.load(io.BytesIO(data), allow_pickle=False) as a:
                if "full_fit" not in a and "image" not in a:
                    last_err = "帧缺少图像"
                    continue
                meta = json.loads(str(a["metadata"]))
                stamp_ns = int(meta["unix_ns"])
                if "full_fit" in a:
                    rgb_bgr = np.array(a["full_fit"], copy=True)
                    is_full_fov = True
                else:
                    rgb_bgr = np.array(a["image"], copy=True)
                    is_full_fov = False

                has_depth = ("z" in a) and ("k" in a)
                if has_depth and "depth_ns" in a and abs(stamp_ns - int(a["depth_ns"])) > 50_000_000:
                    has_depth = False

                return RGBDFrame(
                    rgb_bgr=rgb_bgr,
                    depth_m=np.array(a["z"], dtype=np.float32, copy=True) if has_depth else None,
                    k=np.array(a["k"], dtype=np.float64, copy=True) if has_depth else None,
                    d=(np.array(a["d"], dtype=np.float64, copy=True) if "d" in a else np.zeros(8, dtype=np.float64)) if has_depth else None,
                    stamp_ns=stamp_ns,
                    received_mono=time.monotonic(),
                    socket_path=str(sp),
                    is_full_fov=is_full_fov,
                    has_depth=has_depth,
                )
        raise RuntimeError(last_err)

    def _loop_socket(self) -> None:
        period = 1.0 / self.poll_hz
        while not self._stop.is_set():
            t0 = time.monotonic()
            try:
                frame = self._read_once()
                with self._lock:
                    self._latest = frame
                    self._last_error = None
                    self._frame_count += 1
            except Exception as exc:
                with self._lock:
                    self._last_error = str(exc)
            dt = time.monotonic() - t0
            if dt < period:
                time.sleep(period - dt)

    def _loop_sdk(self) -> None:
        """Direct pyorbbecsdk pipeline with automatic USB reconnect/retry."""
        import pyorbbecsdk as ob

        while not self._stop.is_set():
            pipe = None
            try:
                ctx = ob.Context()
                devices = ctx.query_devices()
                idx = None
                for i in range(devices.get_count()):
                    if (devices.get_device_vid_by_index(i), devices.get_device_pid_by_index(i)) == (0x2BC5, 0x0670):
                        idx = i
                        break
                if idx is None:
                    with self._lock:
                        self._last_error = "等待 Gemini 2 (2bc5:0670) USB 就绪..."
                    time.sleep(1.0)
                    continue

                pipe = ob.Pipeline(devices.get_device_by_index(idx))
                color_prof = pipe.get_stream_profile_list(ob.OBSensorType.COLOR_SENSOR).get_video_stream_profile(
                    640, 480, ob.OBFormat.MJPG, 30
                )
                depth_prof = pipe.get_stream_profile_list(ob.OBSensorType.DEPTH_SENSOR).get_video_stream_profile(
                    640, 400, ob.OBFormat.Y16, 30
                )
                cfg = ob.Config()
                cfg.enable_stream(color_prof)
                cfg.enable_stream(depth_prof)

                intr, dist = color_prof.get_intrinsic(), color_prof.get_distortion()
                k = np.array([[intr.fx, 0.0, intr.cx], [0.0, intr.fy, intr.cy], [0.0, 0.0, 1.0]], dtype=np.float64)
                model = ob.OBCameraDistortionModel
                if dist.model == model.NONE:
                    d = np.zeros(8, dtype=np.float64)
                elif dist.model in (model.BROWN_CONRADY, model.BROWN_CONRADY_K6):
                    d = np.array([dist.k1, dist.k2, dist.p1, dist.p2, dist.k3, dist.k4, dist.k5, dist.k6], dtype=np.float64)
                else:
                    d = np.zeros(8, dtype=np.float64)

                align = ob.AlignFilter(ob.OBStreamType.COLOR_STREAM)
                pipe.enable_frame_sync()
                pipe.start(cfg)

                last_keep = 0.0
                min_period = 1.0 / max(1.0, self.poll_hz)
                while not self._stop.is_set():
                    frames = pipe.wait_for_frames(500)
                    if frames is None:
                        continue
                    now_m = time.monotonic()
                    if now_m - last_keep < min_period:
                        continue
                    last_keep = now_m
                    res = align.process(frames)
                    if res is None:
                        continue
                    pair = res.as_frame_set()
                    c = pair.get_color_frame()
                    z = pair.get_depth_frame()
                    if c is None or z is None:
                        continue
                    if abs(c.get_timestamp_us() - z.get_timestamp_us()) > 40000:
                        continue
                    img = cv2.imdecode(np.frombuffer(c.get_data(), np.uint8), cv2.IMREAD_COLOR)
                    raw = np.frombuffer(z.get_data(), np.uint16).reshape(z.get_height(), z.get_width())
                    if img is None or img.shape[:2] != raw.shape:
                        continue
                    depth_m = raw.astype(np.float32) * (z.get_depth_scale() * 0.001)
                    frame = RGBDFrame(
                        rgb_bgr=img,
                        depth_m=depth_m,
                        k=k,
                        d=d,
                        stamp_ns=int(c.get_timestamp_us()) * 1000,
                        received_mono=time.monotonic(),
                        socket_path="pyorbbecsdk://gemini2",
                        is_full_fov=True,
                        has_depth=True,
                    )
                    with self._lock:
                        self._latest = frame
                        self._last_error = None
                        self._frame_count += 1
            except Exception as exc:
                with self._lock:
                    self._last_error = f"SDK 重试中: {exc}"
                time.sleep(1.0)
            finally:
                if pipe is not None:
                    try:
                        pipe.stop()
                    except Exception:
                        pass

    def get_latest(self) -> Optional[RGBDFrame]:
        with self._lock:
            return self._latest

    def get_status(self) -> dict:
        with self._lock:
            fr = self._latest
            err = self._last_error
            cnt = self._frame_count
            off = self.world_offset_xyz.tolist()
        if fr is None:
            return {
                "online": False,
                "error": err,
                "frames": cnt,
                "world_offset_xyz": off,
            }
        age_s = max(0.0, time.monotonic() - fr.received_mono)
        if fr.has_depth and fr.depth_m is not None:
            valid = np.isfinite(fr.depth_m) & (fr.depth_m > 0.05)
            valid_pct = round(float(valid.mean()) * 100.0, 1)
            d_shape = list(fr.depth_m.shape[:2])
        else:
            valid_pct = 0.0
            d_shape = [0, 0]
        return {
            "online": age_s < 2.0,
            "has_depth": fr.has_depth,
            "age_ms": round(age_s * 1000.0, 1),
            "socket": fr.socket_path,
            "rgb_shape": list(fr.rgb_bgr.shape[:2]),
            "depth_shape": d_shape,
            "valid_depth_pct": valid_pct,
            "is_full_fov": fr.is_full_fov,
            "frames": cnt,
            "error": (err if age_s >= 2.0 else (None if fr.has_depth else "仅RGB无深度，请重启 m7 相机服务")),
            "world_offset_xyz": [round(v, 4) for v in off],
        }

    def get_rgb_jpeg(self, quality: int = 58) -> Optional[bytes]:
        fr = self.get_latest()
        if fr is None:
            return None
        with self._lock:
            if self._rgb_jpg_cache and self._rgb_jpg_cache[0] == fr.stamp_ns:
                return self._rgb_jpg_cache[1]
        img = fr.rgb_bgr
        # Resize 640x480 preview to 400x300 for ultra-smooth low-bandwidth MJPEG
        if img.shape[1] > 420:
            img = cv2.resize(img, (400, 300), interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
        if not ok:
            return None
        jpg = buf.tobytes()
        with self._lock:
            self._rgb_jpg_cache = (fr.stamp_ns, jpg)
        return jpg

    def get_depth_jpeg(self, min_m: float = 0.15, max_m: float = 1.20, quality: int = 50) -> Optional[bytes]:
        fr = self.get_latest()
        if fr is None or not fr.has_depth or fr.depth_m is None:
            return None
        with self._lock:
            if self._depth_jpg_cache and self._depth_jpg_cache[0] == fr.stamp_ns:
                return self._depth_jpg_cache[1]
        z = fr.depth_m
        valid = np.isfinite(z) & (z > 0.05)
        norm = np.clip((z - min_m) / max(max_m - min_m, 1e-3), 0.0, 1.0)
        vis = cv2.applyColorMap((240 - 220 * norm).astype(np.uint8), cv2.COLORMAP_TURBO)
        vis[~valid] = (14, 18, 24)
        vis = cv2.resize(vis, (400, 300), interpolation=cv2.INTER_NEAREST)
        ok, buf = cv2.imencode(".jpg", vis, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
        if not ok:
            return None
        jpg = buf.tobytes()
        with self._lock:
            self._depth_jpg_cache = (fr.stamp_ns, jpg)
        return jpg

    def deproject_normalized_pixel(
        self,
        u_norm: float,
        v_norm: float,
        patch_radius: int = 2,
    ) -> Tuple[np.ndarray, float, Tuple[int, int]]:
        """Map normalized image click (u_norm, v_norm in [0,1]) to 3D point in camera_color_optical_frame."""
        fr = self.get_latest()
        if fr is None:
            raise RuntimeError("尚未收到 Gemini 2 RGB-D 帧，请检查 M7 相机服务。")
        if not fr.has_depth or fr.depth_m is None or fr.k is None:
            raise RuntimeError("当前仅收到 RGB 图像，缺少对齐深度（请重启 j501-m7-gemini-rgb.service 和 j501-m7-web.service）。")
        if time.monotonic() - fr.received_mono > 2.0:
            raise RuntimeError("Gemini 2 帧已过期（超过 2 秒未更新）。")

        u_n = max(0.0, min(1.0, float(u_norm)))
        v_n = max(0.0, min(1.0, float(v_norm)))

        h_z, w_z = fr.depth_m.shape[:2]
        if fr.is_full_fov:
            u_px = u_n * (w_z - 1)
            v_px = v_n * (h_z - 1)
        else:
            # 16:9 center crop of 640x480 -> y in [60, 420)
            crop_h = w_z * 9.0 / 16.0
            y0 = (h_z - crop_h) / 2.0
            u_px = u_n * (w_z - 1)
            v_px = y0 + v_n * (crop_h - 1)

        ui = int(round(u_px))
        vi = int(round(v_px))
        y1, y2 = max(0, vi - patch_radius), min(h_z, vi + patch_radius + 1)
        x1, x2 = max(0, ui - patch_radius), min(w_z, ui + patch_radius + 1)
        patch = fr.depth_m[y1:y2, x1:x2]
        valid = patch[np.isfinite(patch) & (patch > 0.08) & (patch < 6.0)]
        if valid.size == 0:
            raise RuntimeError(f"像素 ({ui}, {vi}) 附近无有效深度（过近、反光或遮挡），请点旁边一点。")

        depth_m = float(np.median(valid))
        xy = cv2.undistortPoints(np.array([[[u_px, v_px]]], dtype=np.float64), fr.k, fr.d).ravel()
        p_cam = np.array([float(xy[0]) * depth_m, float(xy[1]) * depth_m, depth_m], dtype=float)
        return p_cam, depth_m, (ui, vi)
