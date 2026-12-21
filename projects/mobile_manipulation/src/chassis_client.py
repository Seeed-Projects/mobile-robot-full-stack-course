#!/usr/bin/env python3
"""Safe HTTP client for the J501 DM-H65 chassis server on http://127.0.0.1:8765."""

from __future__ import annotations

import json
import math
import threading
import time
from typing import Optional, Tuple
from urllib.error import HTTPError
from urllib.request import ProxyHandler, Request, build_opener

HTTP = build_opener(ProxyHandler({}))

MAX_LINEAR_M_S = 0.10      # Conservative safe speed (matches gamepad linear_limit_m_s)
MAX_ANGULAR_RAD_S = 0.25   # Conservative safe turn speed
MAX_STEP_DIST_M = 1.00     # Hard cap per single straight move


def wrap_pi(rad: float) -> float:
    while rad > math.pi:
        rad -= 2.0 * math.pi
    while rad < -math.pi:
        rad += 2.0 * math.pi
    return rad


class ChassisClient:
    """Controls the J501 chassis through its official 8765 HTTP API with lease + odometry feedback."""

    def __init__(self, base_url: str = "http://127.0.0.1:8765", sim: bool = False) -> None:
        self.base_url = base_url.rstrip("/")
        self.sim = sim
        self._lock = threading.RLock()
        self._cancel = threading.Event()
        self._token: Optional[str] = None
        self._hb_stop = threading.Event()
        self._hb_thread: Optional[threading.Thread] = None
        self.is_moving = False
        self.status_message = "Chassis idle"

        # Sim odometry state
        self._sim_x = 0.0
        self._sim_y = 0.0
        self._sim_yaw = 0.0

    def _call(self, route: str, body: Optional[dict] = None, token: Optional[str] = None, timeout: float = 1.2) -> dict:
        headers = {"Content-Type": "application/json"}
        if route == "drive/command" and body and "encoder_stream" in body:
            headers["X-Wheel-Encoder-Stream"] = str(body["encoder_stream"])
        if token:
            headers["X-Control-Token"] = token
        payload = None
        if body is not None:
            merged = {**body, **({"token": token} if token else {})}
            payload = json.dumps(merged, allow_nan=False).encode("utf-8")
        req = Request(f"{self.base_url}/api/{route.lstrip('/')}", data=payload, headers=headers)
        try:
            with HTTP.open(req, timeout=timeout) as resp:
                data = json.loads(resp.read(100000).decode("utf-8"))
                if not isinstance(data, dict) or data.get("ok") is False:
                    raise RuntimeError(data.get("error", "底盘 SDK 返回失败") if isinstance(data, dict) else "底盘返回格式异常")
                return data
        except HTTPError as exc:
            try:
                reason = json.loads(exc.read(2000).decode("utf-8")).get("error", f"HTTP {exc.code}")
            except Exception:
                reason = f"HTTP {exc.code}"
            raise RuntimeError(f"底盘服务拒绝 ({exc.code}): {reason}") from exc

    def get_raw_state(self) -> dict:
        if self.sim:
            return {
                "service_online": True,
                "can_state": "up",
                "drive": {"enabled": True, "emergency_stop": False, "linear_m_s": 0.0, "angular_rad_s": 0.0},
                "control": {"owned": self._token is not None, "owner": "so101_sim" if self._token else None},
                "wheel_odometry": {
                    "fresh": True,
                    "stream": "sim",
                    "x": self._sim_x,
                    "y": self._sim_y,
                    "yaw": self._sim_yaw,
                },
            }
        return self._call("state")

    def get_status(self) -> dict:
        try:
            s = self.get_raw_state()
            drv = s.get("drive", {})
            odom = s.get("wheel_odometry", {})
            ctrl = s.get("control", {})
            estop = bool(drv.get("emergency_stop", True))
            can_up = s.get("can_state") == "up"
            ready = bool(s.get("service_online")) and can_up and (not estop)
            return {
                "online": True,
                "ready": ready,
                "can_state": s.get("can_state"),
                "emergency_stop": estop,
                "control_owned": bool(ctrl.get("owned")),
                "control_owner": ctrl.get("owner"),
                "is_moving": self.is_moving,
                "odom_fresh": bool(odom.get("fresh")),
                "odom": {
                    "x": round(float(odom.get("x", 0.0)), 4),
                    "y": round(float(odom.get("y", 0.0)), 4),
                    "yaw_deg": round(math.degrees(float(odom.get("yaw", 0.0))), 1),
                },
                "status": self.status_message,
            }
        except Exception as exc:
            return {
                "online": False,
                "ready": False,
                "emergency_stop": True,
                "is_moving": False,
                "error": str(exc),
                "status": f"底盘离线: {exc}",
            }

    def _heartbeat_loop(self) -> None:
        while not self._hb_stop.is_set():
            tok = self._token
            if tok and not self.sim:
                try:
                    self._call("control/heartbeat", {}, token=tok)
                except Exception:
                    pass
            self._hb_stop.wait(0.8)

    def acquire(self) -> str:
        with self._lock:
            st = self.get_raw_state()
            if st.get("can_state") != "up":
                raise RuntimeError("底盘 can0 总线未就绪。")
            if self.sim:
                self._token = "sim-token"
                return self._token
            if self._token is None:
                res = self._call("control/acquire", {"owner": "so101_mobile_grasp"})
                tok = res.get("token")
                if not tok:
                    raise RuntimeError("未能获取底盘控制租约（请先在 8765 页面点击「释放控制」）。")
                self._token = str(tok)
                self._hb_stop.clear()
                self._hb_thread = threading.Thread(target=self._heartbeat_loop, daemon=True)
                self._hb_thread.start()
            # A lease does not authorize clearing a latched emergency stop.
            try:
                if self.get_raw_state().get("drive", {}).get("emergency_stop", True):
                    raise RuntimeError("底盘急停已锁定。请在现场核对设备状态并手动复位。")
            except Exception:
                self.release()
                raise
            return self._token

    def release(self) -> None:
        with self._lock:
            self._hb_stop.set()
            tok = self._token
            self._token = None
            if tok and not self.sim:
                try:
                    self._call("drive/stop", {}, token=tok)
                except Exception:
                    pass
                try:
                    self._call("control/release", {}, token=tok)
                except Exception:
                    pass

    def stop(self) -> None:
        self._cancel.set()
        tok = self._token
        if not self.sim:
            try:
                self._call("drive/stop", {}, token=tok)
            except Exception:
                pass
        self.status_message = "底盘已停车"

    def emergency_stop(self) -> None:
        self._cancel.set()
        if not self.sim:
            try:
                self._call("drive/emergency-stop", {})
            except Exception:
                pass
        self.status_message = "底盘已触发急停"

    def _read_odom(self) -> Tuple[float, float, float, str]:
        s = self.get_raw_state()
        if s.get("drive", {}).get("emergency_stop", True):
            raise RuntimeError("运动中检测到软件急停触发，已中止。")
        odom = s.get("wheel_odometry", {})
        if not odom.get("fresh"):
            raise RuntimeError("轮式里程计数据过期，已安全停车。")
        return float(odom["x"]), float(odom["y"]), float(odom["yaw"]), str(odom.get("stream", ""))

    def turn_angle(self, delta_yaw_rad: float, max_speed: float = MAX_ANGULAR_RAD_S) -> float:
        """Closed-loop turn by delta_yaw_rad (+left / CCW, -right / CW) using wheel odometry."""
        delta = wrap_pi(float(delta_yaw_rad))
        if abs(delta) < math.radians(3.0):
            return 0.0
        speed = min(MAX_ANGULAR_RAD_S, max(0.08, float(max_speed)))
        sign = 1.0 if delta > 0 else -1.0
        target_abs = abs(delta)

        self._cancel.clear()
        self.is_moving = True
        self.status_message = f"底盘转向 {math.degrees(delta):+.1f}°..."
        try:
            tok = self.acquire()
            _, _, yaw0, stream = self._read_odom()
            if self.sim:
                time.sleep(min(1.2, target_abs / speed))
                self._sim_yaw = wrap_pi(self._sim_yaw + delta)
                return delta

            deadline = time.monotonic() + max(4.0, target_abs / speed * 3.0 + 3.0)
            last_progress = time.monotonic()
            best = 0.0
            turned = 0.0
            prev_yaw = yaw0
            while not self._cancel.is_set():
                _, _, cur_yaw, cur_stream = self._read_odom()
                if cur_stream != stream:
                    raise RuntimeError("里程计流中断，已安全停车。")
                step_d = wrap_pi(cur_yaw - prev_yaw)
                prev_yaw = cur_yaw
                turned += step_d
                reached = turned * sign
                remaining = target_abs - reached
                if remaining <= math.radians(2.0):
                    break
                now = time.monotonic()
                if now >= deadline or (now - last_progress) > 3.0:
                    raise RuntimeError("底盘转向超时或未检测到轮速变化。")
                if reached > best + 0.01:
                    best, last_progress = reached, now
                w = min(speed, max(0.08, remaining * 1.4))
                self._call("drive/command", {"linear": 0.0, "angular": sign * w, "encoder_stream": stream}, token=tok)
                time.sleep(0.05)

            self._call("drive/stop", {}, token=tok)
            time.sleep(0.35)
            return turned
        finally:
            self.is_moving = False
            if not self.sim and self._token:
                try:
                    self._call("drive/stop", {}, token=self._token)
                except Exception:
                    pass

    def move_distance(self, dist_m: float, max_speed: float = MAX_LINEAR_M_S) -> float:
        """Closed-loop straight move (+forward, -backward) using wheel odometry."""
        dist = max(-MAX_STEP_DIST_M, min(MAX_STEP_DIST_M, float(dist_m)))
        if abs(dist) < 0.015:
            return 0.0
        speed = min(MAX_LINEAR_M_S, max(0.04, float(max_speed)))
        sign = 1.0 if dist > 0 else -1.0
        target_abs = abs(dist)

        self._cancel.clear()
        self.is_moving = True
        self.status_message = f"底盘直行 {dist*100:+.1f} cm..."
        try:
            tok = self.acquire()
            x0, y0, yaw0, stream = self._read_odom()
            if self.sim:
                time.sleep(min(1.5, target_abs / speed))
                self._sim_x += dist * math.cos(self._sim_yaw)
                self._sim_y += dist * math.sin(self._sim_yaw)
                return dist

            deadline = time.monotonic() + max(5.0, target_abs / speed * 3.0 + 3.0)
            last_progress = time.monotonic()
            best = 0.0
            hx, hy = math.cos(yaw0), math.sin(yaw0)
            moved = 0.0
            while not self._cancel.is_set():
                cx, cy, _, cur_stream = self._read_odom()
                if cur_stream != stream:
                    raise RuntimeError("里程计流中断，已安全停车。")
                moved = (cx - x0) * hx + (cy - y0) * hy
                reached = moved * sign
                remaining = target_abs - reached
                if remaining <= 0.012:
                    break
                now = time.monotonic()
                if now >= deadline or (now - last_progress) > 3.0:
                    raise RuntimeError("底盘直行超时或未检测到轮速变化。")
                if reached > best + 0.005:
                    best, last_progress = reached, now
                v = min(speed, max(0.04, remaining * 1.2))
                self._call("drive/command", {"linear": sign * v, "angular": 0.0, "encoder_stream": stream}, token=tok)
                time.sleep(0.05)

            self._call("drive/stop", {}, token=tok)
            time.sleep(0.35)
            return moved
        finally:
            self.is_moving = False
            if not self.sim and self._token:
                try:
                    self._call("drive/stop", {}, token=self._token)
                except Exception:
                    pass
