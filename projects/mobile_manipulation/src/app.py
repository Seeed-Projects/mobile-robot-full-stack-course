#!/usr/bin/env python3
"""Dual SO-ARM101 + Gemini 2 (20mm) XYZ IK & Real-Time Web URDF Server + CLI."""

from __future__ import annotations

import argparse
import gzip
import json
import math
import mimetypes
import os
import signal
import sys
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from camera_rgbd import GeminiRGBDReader
from chassis_client import ChassisClient, wrap_pi
from robot_controller import DEFAULT_GRASP_Y_OFFSET_BY_ARM, DEFAULT_GRASP_Z_OFFSET_BY_ARM, DEFAULT_SPEED_RAD_S, MAX_SPEED_RAD_S, DualSO101Manager
from yolo_grasp import YOLO3DOBBDetector

APP_DIR = Path(__file__).resolve().parents[1]
DEFAULT_URDF = APP_DIR / "models" / "dual_so101_gemini2_20mm.urdf"
DEFAULT_LEFT_CALIB = APP_DIR / "config/left.json"
DEFAULT_RIGHT_CALIB = APP_DIR / "config/right.json"


class ReusableThreadingHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


def run_mobile_grasp_xyz(
    mgr: DualSO101Manager,
    cam: GeminiRGBDReader,
    chassis: ChassisClient,
    x: float,
    y: float,
    z: float,
    frame: str = "mount_plane",
    arm: str = "left",
    speed: float = DEFAULT_SPEED_RAD_S,
    open_pct: float = 85.0,
    close_pct: float = 14.0,
    wrist_roll_rad: float | None = None,
) -> dict:
    """Drive chassis to bring any clicked/entered 3D point into reach, re-measure close-up depth, then grasp."""
    ctrl = mgr.get_arm(arm)
    src_f = frame if (frame and frame != "arm_base") else ctrl.kin.arm_base_link
    p_w = ctrl.kin.transform_point((x, y, z), src_f, "mount_plane")
    wx, wy, wz = float(p_w[0]), float(p_w[1]), float(p_w[2])

    # Already within comfortable reach -> grasp directly without moving chassis
    ik0 = mgr.preview_xyz(wx, wy, wz, frame="mount_plane", arm=arm, wrist_roll_rad=wrist_roll_rad)
    if ik0.success and wx <= 0.25:
        return mgr.grasp_at_xyz(
            wx, wy, wz,
            frame="mount_plane",
            speed_rad_s=speed,
            open_pct=open_pct,
            close_pct=close_pct,
            wrist_roll_rad=wrist_roll_rad,
            arm=arm,
        )

    # Check chassis online
    cst = chassis.get_status()
    if not cst.get("online"):
        return {"success": False, "message": f"底盘服务 8765 离线: {cst.get('error')}"}

    # Keep target centered in front of Gemini 2 camera (y=0.025m in mount_plane), never clipped at FOV edge
    ideal_x = 0.19
    ideal_y = 0.025
    dx_goal = wx - ideal_x
    dy_goal = wy - ideal_y
    dist_goal = math.hypot(dx_goal, dy_goal)

    if dist_goal > 2.0:
        return {"success": False, "message": f"目标距离过远 ({dist_goal:.2f} m > 2.0 m 安全上限)，请先手动靠近。"}

    try:
        chassis.acquire()
        x0, y0, yaw0, _ = chassis._read_odom()

        # 2-step turn-drive-align (turn toward stop point -> drive forward -> turn back straight)
        alpha = math.atan2(dy_goal, dx_goal) if dist_goal > 0.04 else 0.0
        if abs(alpha) > math.radians(4.0):
            chassis.turn_angle(alpha)
        if dist_goal > 0.025:
            # Break long moves (> 0.8 m) into safe <= 0.8 m segments
            rem = dist_goal
            while rem > 0.025:
                step = min(0.80, rem)
                chassis.move_distance(step)
                rem -= step
        if abs(alpha) > math.radians(4.0):
            chassis.turn_angle(-alpha)

        # Read exact actual odometry delta and transform clicked point into new mount_plane!
        x1, y1, yaw1, _ = chassis._read_odom()
        dx_b = (x1 - x0) * math.cos(yaw0) + (y1 - y0) * math.sin(yaw0)
        dy_b = -(x1 - x0) * math.sin(yaw0) + (y1 - y0) * math.cos(yaw0)
        dyaw = wrap_pi(yaw1 - yaw0)
        rx, ry = wx - dx_b, wy - dy_b
        wx_new = rx * math.cos(dyaw) + ry * math.sin(dyaw)
        wy_new = -rx * math.sin(dyaw) + ry * math.cos(dyaw)
        wz_new = wz
    except Exception as exc:
        chassis.stop()
        return {"success": False, "message": f"底盘移动中止: {exc}"}
    finally:
        chassis.release()

    # Wait briefly for chassis & Gemini 2 to settle, then re-measure close-up depth!
    time.sleep(0.45)
    remeasured_note = ""
    fr = cam.get_latest()
    if fr is not None and fr.has_depth and fr.depth_m is not None and fr.k is not None:
        try:
            import cv2
            import numpy as np
            p_cam_pred = ctrl.kin.transform_point(
                (wx_new, wy_new, wz_new), "mount_plane", "camera_color_optical_frame"
            )
            if float(p_cam_pred[2]) > 0.08:
                proj, _ = cv2.projectPoints(
                    p_cam_pred.reshape(1, 1, 3).astype(np.float64),
                    np.zeros((3, 1), dtype=np.float64),
                    np.zeros((3, 1), dtype=np.float64),
                    fr.k,
                    fr.d if fr.d is not None else np.zeros(8, dtype=np.float64),
                )
                u_px, v_px = float(proj[0, 0, 0]), float(proj[0, 0, 1])
                h_z, w_z = fr.depth_m.shape[:2]
                if 0 <= u_px < w_z and 0 <= v_px < h_z:
                    u_norm = u_px / max(w_z - 1, 1)
                    v_norm = v_px / max(h_z - 1, 1)
                    p_cam_fresh, fresh_d, _ = cam.deproject_normalized_pixel(u_norm, v_norm, patch_radius=3)
                    p_w_fresh = mgr.kin_left.transform_point(
                        (float(p_cam_fresh[0]), float(p_cam_fresh[1]), float(p_cam_fresh[2])),
                        "camera_color_optical_frame",
                        "mount_plane",
                    ) + cam.world_offset_xyz
                    diff_m = math.dist((wx_new, wy_new, wz_new), tuple(float(v) for v in p_w_fresh))
                    if diff_m <= 0.15:
                        wx_new, wy_new, wz_new = float(p_w_fresh[0]), float(p_w_fresh[1]), float(p_w_fresh[2])
                        arm = "left" if u_norm <= 0.5 else "right"
                        remeasured_note = f" [到位重测深度 {fresh_d*1000:.0f}mm]"
        except Exception:
            pass

    res = mgr.grasp_at_xyz(
        wx_new, wy_new, wz_new,
        frame="mount_plane",
        speed_rad_s=speed,
        open_pct=open_pct,
        close_pct=close_pct,
        wrist_roll_rad=wrist_roll_rad,
        arm=arm,
    )
    res["target_xyz_world"] = [round(wx_new, 4), round(wy_new, 4), round(wz_new, 4)]
    if remeasured_note and res.get("message"):
        res["message"] = res["message"] + remeasured_note
    return res


def run_mobile_grasp(
    mgr: DualSO101Manager,
    cam: GeminiRGBDReader,
    yolo: YOLO3DOBBDetector,
    chassis: ChassisClient,
    det_id: int | None = None,
    target_class: str | None = None,
    speed: float = DEFAULT_SPEED_RAD_S,
    max_approach_steps: int = 3,
) -> dict:
    """Closed-loop mobile manipulation: chassis visual approach -> single-arm SO-101 grasp."""
    desired_cls = target_class.strip().lower() if target_class else None
    cur_det = None
    if det_id is not None:
        cur_det = next((d for d in yolo.get_last_detections() if d["id"] == det_id), None)
        if cur_det is None:
            return {"success": False, "message": "所选目标已失效，请重新识别。"}
        if desired_cls is None:
            desired_cls = cur_det["class_name"].lower()

    def pick_target(dets: list[dict]) -> dict | None:
        pool = [d for d in dets if desired_cls is None or d["class_name"].lower() == desired_cls]
        if not pool:
            return None
        # Prefer reachable target first, else closest forward distance
        reach = [d for d in pool if d.get("reachable")]
        if reach:
            return max(reach, key=lambda x: x["confidence"])
        return min(pool, key=lambda x: x["depth_m"])

    try:
        for step in range(max_approach_steps + 1):
            if cur_det is None:
                res = yolo.detect(cam, mgr)
                cur_det = pick_target(res.get("detections", []))
            if cur_det is None:
                return {"success": False, "message": f"未检测到目标{f' ({desired_cls})' if desired_cls else ''}，已停止靠近。"}

            wx, wy, wz = cur_det["world_xyz"]
            arm = cur_det["assigned_arm"]

            # Already reachable by the assigned arm -> proceed directly to SO-101 grasp!
            if cur_det.get("reachable") and wx <= 0.25:
                break

            if step >= max_approach_steps:
                return {
                    "success": False,
                    "message": f"底盘靠近 {max_approach_steps} 次后目标仍超出 {arm} 臂可达范围 (当前世界坐标 [{wx:.3f}, {wy:.3f}, {wz:.3f}])。",
                }

            # Check chassis online before moving
            cst = chassis.get_status()
            if not cst.get("online"):
                return {"success": False, "message": f"底盘服务 8765 离线: {cst.get('error')}"}

            # Keep object centered in front of Gemini 2 camera during approach (y ≈ 0.025m in mount_plane)
            ideal_x = 0.19
            ideal_y = 0.025
            dx = wx - ideal_x
            dy = wy - ideal_y

            # 1) Turn to keep target centered in camera FOV if |yaw_err| > 4 deg
            if wx > 0.15:
                yaw_err = math.atan2(dy, max(wx, 0.18))
                if abs(yaw_err) > math.radians(4.0):
                    chassis.turn_angle(yaw_err)
                    time.sleep(0.4)
                    # Re-detect after turning so forward distance is exact
                    cur_det = None
                    continue

            # 2) Move straight forward (capped at 0.60 m per iteration for safety)
            if abs(dx) > 0.025:
                step_d = max(-0.25, min(0.60, dx))
                chassis.move_distance(step_d)
                time.sleep(0.5)
            cur_det = None
    except Exception as exc:
        chassis.stop()
        return {"success": False, "message": f"底盘靠近中止: {exc}"}
    finally:
        chassis.release()

    # Final verification & SO-101 grasp sequence
    if cur_det is None:
        res = yolo.detect(cam, mgr)
        cur_det = pick_target(res.get("detections", []))
    if cur_det is None or not cur_det.get("reachable"):
        return {"success": False, "message": "底盘已到位，但最终重新识别时目标不可达。"}

    wx, wy, wz = cur_det["world_xyz"]
    gr = mgr.grasp_at_xyz(
        wx, wy, wz,
        frame="mount_plane",
        speed_rad_s=speed,
        open_pct=float(cur_det["open_pct"]),
        close_pct=float(cur_det["close_pct"]),
        wrist_roll_rad=float(cur_det["wrist_roll_rad"]),
        arm=cur_det["assigned_arm"],
    )
    gr["assigned_arm"] = cur_det["assigned_arm"]
    gr["class_name"] = cur_det["class_name"]
    return gr


def make_handler(
    mgr: DualSO101Manager,
    cam: GeminiRGBDReader,
    yolo: YOLO3DOBBDetector,
    chassis: ChassisClient,
    shutdown_event: threading.Event,
):
    scene_spec = mgr.kin_left.get_scene_spec()
    scene_spec["safe_limits_deg_by_arm"] = {
        "left": mgr.kin_left.get_scene_spec()["safe_limits_deg"],
        "right": mgr.kin_right.get_scene_spec()["safe_limits_deg"],
    }
    scene_spec_bytes = json.dumps(scene_spec).encode("utf-8")
    web_dir = APP_DIR / "web"
    model_dir = APP_DIR / "models"

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, fmt: str, *args) -> None:
            return

        def _send_json(self, obj: dict, status: int = 200) -> None:
            body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _send_file(self, path: Path, cache_static: bool = False) -> None:
            if not path.exists() or not path.is_file():
                self.send_error(HTTPStatus.NOT_FOUND)
                return
            ctype, _ = mimetypes.guess_type(str(path))
            if path.suffix.lower() == ".js":
                ctype = "application/javascript; charset=utf-8"
            elif path.suffix.lower() == ".stl":
                ctype = "application/octet-stream"
            elif not ctype:
                ctype = "application/octet-stream"
            data = path.read_bytes()
            use_gzip = "gzip" in self.headers.get("Accept-Encoding", "") and len(data) > 2048
            if use_gzip:
                data = gzip.compress(data, compresslevel=5)
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", ctype)
            if use_gzip:
                self.send_header("Content-Encoding", "gzip")
            if cache_static:
                self.send_header("Cache-Control", "public, max-age=604800, immutable")
            else:
                self.send_header("Cache-Control", "no-cache")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def _read_json(self) -> dict:
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length) if length > 0 else b"{}"
            return json.loads(raw.decode("utf-8"))

        def do_GET(self) -> None:
            path = self.path.split("?", 1)[0]
            if path == "/" or path == "/index.html":
                self._send_file(web_dir / "index.html")
                return
            if path.startswith("/vendor/"):
                rel = Path(path[len("/vendor/"):]).name
                self._send_file(web_dir / "vendor" / rel, cache_static=True)
                return
            if path.startswith("/model/"):
                rel = path[len("/model/"):].lstrip("/")
                target = (model_dir / rel).resolve()
                if (model_dir.resolve() not in target.parents
                        or target.suffix.lower() not in {".stl", ".urdf"}):
                    self.send_error(HTTPStatus.FORBIDDEN)
                    return
                self._send_file(target, cache_static=True)
                return
            if path == "/api/scene":
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(scene_spec_bytes)))
                self.end_headers()
                self.wfile.write(scene_spec_bytes)
                return
            if path == "/api/tf":
                self._send_json(mgr.kin_left.get_static_tf_summary())
                return
            if path == "/api/chassis/status":
                self._send_json(chassis.get_status())
                return
            if path == "/api/camera/status":
                self._send_json(cam.get_status())
                return
            if path in ("/api/camera/rgb.mjpg", "/api/camera/depth.mjpg"):
                is_rgb = path.endswith("rgb.mjpg")
                interval = 1.0 / (12.0 if is_rgb else 8.0)
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
                self.send_header("Connection", "close")
                self.end_headers()
                last_stamp = -1
                try:
                    while not shutdown_event.is_set():
                        t0 = time.monotonic()
                        fr = cam.get_latest()
                        if fr is not None and fr.stamp_ns != last_stamp:
                            jpg = cam.get_rgb_jpeg() if is_rgb else cam.get_depth_jpeg()
                            if jpg:
                                last_stamp = fr.stamp_ns
                                hdr = (
                                    b"--frame\r\n"
                                    b"Content-Type: image/jpeg\r\n"
                                    + f"Content-Length: {len(jpg)}\r\n\r\n".encode("ascii")
                                )
                                self.wfile.write(hdr + jpg + b"\r\n")
                                self.wfile.flush()
                        dt = time.monotonic() - t0
                        if dt < interval:
                            time.sleep(interval - dt)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return
                return
            if path == "/api/camera/rgb.jpg":
                jpg = cam.get_rgb_jpeg()
                if jpg is None:
                    self.send_error(HTTPStatus.SERVICE_UNAVAILABLE, "No RGB frame")
                    return
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(jpg)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(jpg)
                return
            if path == "/api/camera/depth.jpg":
                jpg = cam.get_depth_jpeg()
                if jpg is None:
                    self.send_error(HTTPStatus.SERVICE_UNAVAILABLE, "No Depth frame")
                    return
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(jpg)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(jpg)
                return
            if path == "/api/yolo/status":
                self._send_json(yolo.get_status())
                return
            if path == "/api/yolo/detect" and mgr.sim:
                self._send_json({"detections": [], "message": "Offline simulation: no camera"})
                return
            if path == "/api/yolo/detect":
                try:
                    self._send_json(yolo.detect(cam, mgr))
                except Exception as exc:
                    self._send_json({"success": False, "detections": [], "message": f"YOLO 识别失败: {exc}"}, 500)
                return
            if path == "/api/yolo/rgb.mjpg":
                interval = 1.0 / 3.5  # ~3.5 FPS lightweight live YOLO overlay (zero IK / zero arm-lock)
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
                self.send_header("Connection", "close")
                self.end_headers()
                try:
                    while not shutdown_event.is_set():
                        t0 = time.monotonic()
                        arm_busy = mgr.arms["left"].is_moving or mgr.arms["right"].is_moving
                        try:
                            # Never contend with 50 Hz servo loop while an arm is moving!
                            jpg = cam.get_rgb_jpeg() if arm_busy else yolo.render_live_preview(cam)
                        except Exception:
                            jpg = cam.get_rgb_jpeg()
                        if jpg:
                            hdr = (
                                b"--frame\r\n"
                                b"Content-Type: image/jpeg\r\n"
                                + f"Content-Length: {len(jpg)}\r\n\r\n".encode("ascii")
                            )
                            self.wfile.write(hdr + jpg + b"\r\n")
                            self.wfile.flush()
                        dt = time.monotonic() - t0
                        if dt < interval:
                            time.sleep(interval - dt)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return
                return
            if path == "/api/yolo/rgb.jpg":
                jpg = yolo.get_overlay_jpeg() or cam.get_rgb_jpeg()
                if jpg is None:
                    self.send_error(HTTPStatus.SERVICE_UNAVAILABLE, "No YOLO overlay frame")
                    return
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(jpg)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(jpg)
                return
            if path == "/api/state":
                self._send_json(mgr.get_state())
                return
            if path == "/api/stream":
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-cache")
                self.send_header("Connection", "keep-alive")
                self.end_headers()
                try:
                    while not shutdown_event.is_set():
                        payload = f"data: {json.dumps(mgr.get_state())}\n\n".encode("utf-8")
                        self.wfile.write(payload)
                        self.wfile.flush()
                        time.sleep(0.09)  # ~11 Hz Wi-Fi-friendly stream
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return
            self.send_error(HTTPStatus.NOT_FOUND)

        def do_POST(self) -> None:
            origin = self.headers.get("Origin")
            if origin and origin != "http://" + self.headers.get("Host", ""):
                self.send_error(HTTPStatus.FORBIDDEN)
                return
            path = self.path.split("?", 1)[0]
            try:
                body = self._read_json()
            except Exception as exc:
                self._send_json({"ok": False, "success": False, "message": f"Invalid JSON: {exc}"}, 400)
                return

            arm = str(body.get("arm", "left")).lower()

            if path == "/api/camera/offset":
                dx = float(body.get("dx", 0.0))
                dy = float(body.get("dy", 0.0))
                dz = float(body.get("dz", 0.0))
                cam.world_offset_xyz[:] = [dx, dy, dz]
                self._send_json({"ok": True, "world_offset_xyz": [dx, dy, dz], "message": f"外参微调已更新: ({dx:.3f}, {dy:.3f}, {dz:.3f}) m"})
                return

            if path == "/api/camera/pick_pixel":
                u_norm = float(body["u_norm"])
                v_norm = float(body["v_norm"])
                try:
                    p_cam, depth_m, (ui, vi) = cam.deproject_normalized_pixel(u_norm, v_norm)
                except Exception as exc:
                    self._send_json({"success": False, "message": str(exc)})
                    return

                # TF: camera_color_optical_frame -> mount_plane (+ optional fine offset) -> left/right bases
                p_world = mgr.kin_left.transform_point(
                    (float(p_cam[0]), float(p_cam[1]), float(p_cam[2])),
                    "camera_color_optical_frame",
                    "mount_plane",
                ) + cam.world_offset_xyz
                wx, wy, wz = float(p_world[0]), float(p_world[1]), float(p_world[2])

                p_left = mgr.kin_left.transform_point((wx, wy, wz), "mount_plane", "left_base_link")
                p_right = mgr.kin_right.transform_point((wx, wy, wz), "mount_plane", "right_base_link")

                ik_left = mgr.preview_xyz(wx, wy, wz, frame="mount_plane", arm="left")
                ik_right = mgr.preview_xyz(wx, wy, wz, frame="mount_plane", arm="right")

                # Strict single-arm boundary at camera vertical centerline:
                # u_norm <= 0.5 (center & left) -> left arm; u_norm > 0.5 (right) -> right arm
                assigned_arm = "left" if u_norm <= 0.5 else "right"
                assigned_ik = ik_left if assigned_arm == "left" else ik_right
                assigned_reachable = assigned_ik.success
                side_cn = "中心线及左侧 → 左臂" if assigned_arm == "left" else "中心线右侧 → 右臂"
                msg = (
                    f"像素({ui},{vi}) 深度 {depth_m*1000:.0f}mm | {side_cn} "
                    f"({'可达 ' + str(round(assigned_ik.pos_error_m*1000, 1)) + 'mm' if assigned_reachable else '不可达'})"
                )
                self._send_json(
                    {
                        "success": True,
                        "reachable": assigned_reachable,
                        "recommended_arm": assigned_arm,
                        "assigned_arm": assigned_arm,
                        "side_rule": "left_or_center" if u_norm <= 0.5 else "right",
                        "pixel": [ui, vi],
                        "depth_m": round(depth_m, 4),
                        "camera_xyz": [round(float(v), 4) for v in p_cam],
                        "world_xyz": [round(wx, 4), round(wy, 4), round(wz, 4)],
                        "left_base_xyz": [round(float(v), 4) for v in p_left],
                        "right_base_xyz": [round(float(v), 4) for v in p_right],
                        "ik_left": {"success": ik_left.success, "err_mm": round(ik_left.pos_error_m * 1000.0, 2)},
                        "ik_right": {"success": ik_right.success, "err_mm": round(ik_right.pos_error_m * 1000.0, 2)},
                        "message": msg,
                    }
                )
                return

            if path == "/api/chassis/stop":
                chassis.stop()
                self._send_json({"ok": True, "message": "底盘已停车"})
                return

            if path == "/api/chassis/jog":
                dist_m = float(body.get("dist_m", 0.0))
                turn_deg = float(body.get("turn_deg", 0.0))
                try:
                    chassis.acquire()
                    if abs(turn_deg) > 0.1:
                        actual_rad = chassis.turn_angle(math.radians(turn_deg))
                        msg = f"底盘已转向 {math.degrees(actual_rad):+.1f}°"
                    elif abs(dist_m) > 0.001:
                        actual_m = chassis.move_distance(dist_m)
                        msg = f"底盘已移动 {actual_m*100:+.1f} cm"
                    else:
                        msg = "位移为 0"
                    self._send_json({"ok": True, "message": msg, "chassis": chassis.get_status()})
                except Exception as exc:
                    chassis.stop()
                    self._send_json({"ok": False, "message": str(exc), "chassis": chassis.get_status()})
                finally:
                    chassis.release()
                return

            if path == "/api/mobile_grasp_xyz":
                x, y, z = float(body["x"]), float(body["y"]), float(body["z"])
                frame = body.get("frame", "mount_plane")
                speed = float(body.get("speed", DEFAULT_SPEED_RAD_S))
                open_pct = float(body.get("open_pct", 85.0))
                close_pct = float(body.get("close_pct", 14.0))
                wr = body.get("wrist_roll_rad")
                res = run_mobile_grasp_xyz(
                    mgr, cam, chassis,
                    x, y, z,
                    frame=frame,
                    arm=arm,
                    speed=speed,
                    open_pct=open_pct,
                    close_pct=close_pct,
                    wrist_roll_rad=float(wr) if wr is not None else None,
                )
                self._send_json(res)
                return

            if path == "/api/mobile_grasp":
                det_id = body.get("det_id")
                target_class = body.get("target_class")
                speed = float(body.get("speed", DEFAULT_SPEED_RAD_S))
                res = run_mobile_grasp(
                    mgr, cam, yolo, chassis,
                    det_id=int(det_id) if det_id is not None else None,
                    target_class=target_class,
                    speed=speed,
                )
                self._send_json(res)
                return

            if path == "/api/yolo/grasp":
                det_id = int(body.get("det_id", 0))
                speed = float(body.get("speed", DEFAULT_SPEED_RAD_S))
                grasp_x_offset = float(body.get("grasp_x_offset", -0.04))
                dets = yolo.get_last_detections()
                match = next((d for d in dets if d["id"] == det_id), None)
                if match is None:
                    self._send_json({"success": False, "message": f"未找到目标 #{det_id}，请重新点击 YOLO 识别"})
                    return
                default_y = DEFAULT_GRASP_Y_OFFSET_BY_ARM.get(match["assigned_arm"], 0.01)
                grasp_y_offset = float(body.get("grasp_y_offset", default_y))
                default_z = DEFAULT_GRASP_Z_OFFSET_BY_ARM.get(match["assigned_arm"], 0.02)
                grasp_z_offset = float(body.get("grasp_z_offset", default_z))
                wx, wy, wz = match["world_xyz"]
                res = mgr.grasp_at_xyz(
                    wx, wy, wz,
                    frame="mount_plane",
                    speed_rad_s=speed,
                    open_pct=float(match["open_pct"]),
                    close_pct=float(match["close_pct"]),
                    wrist_roll_rad=float(match["wrist_roll_rad"]),
                    grasp_x_offset=grasp_x_offset,
                    grasp_y_offset=grasp_y_offset,
                    grasp_z_offset=grasp_z_offset,
                    arm=match["assigned_arm"],
                )
                res["assigned_arm"] = match["assigned_arm"]
                res["class_name"] = match["class_name"]
                self._send_json(res)
                return

            if path == "/api/grasp_xyz":
                x, y, z = float(body["x"]), float(body["y"]), float(body["z"])
                speed = float(body.get("speed", DEFAULT_SPEED_RAD_S))
                frame = body.get("frame", "mount_plane")
                approach_z = float(body.get("approach_z", 0.06))
                lift_z = float(body.get("lift_z", 0.08))
                open_pct = float(body.get("open_pct", 85.0))
                close_pct = float(body.get("close_pct", 18.0))
                grasp_x_offset = float(body.get("grasp_x_offset", -0.04))
                default_y = DEFAULT_GRASP_Y_OFFSET_BY_ARM.get(arm, 0.01)
                grasp_y_offset = float(body.get("grasp_y_offset", default_y))
                default_z = DEFAULT_GRASP_Z_OFFSET_BY_ARM.get(arm, 0.02)
                grasp_z_offset = float(body.get("grasp_z_offset", default_z))
                wrist_roll_rad = body.get("wrist_roll_rad")
                res = mgr.grasp_at_xyz(
                    x, y, z,
                    frame=frame,
                    speed_rad_s=speed,
                    approach_z=approach_z,
                    lift_z=lift_z,
                    open_pct=open_pct,
                    close_pct=close_pct,
                    wrist_roll_rad=float(wrist_roll_rad) if wrist_roll_rad is not None else None,
                    grasp_x_offset=grasp_x_offset,
                    grasp_y_offset=grasp_y_offset,
                    grasp_z_offset=grasp_z_offset,
                    arm=arm,
                )
                self._send_json(res)
                return

            if path == "/api/preview_xyz":
                x, y, z = float(body["x"]), float(body["y"]), float(body["z"])
                frame = body.get("frame")
                wr = body.get("wrist_roll_rad")
                res = mgr.preview_xyz(x, y, z, frame=frame, arm=arm, wrist_roll_rad=float(wr) if wr is not None else None)
                self._send_json(
                    {
                        "success": res.success,
                        "arm": arm,
                        "pos_error_mm": round(res.pos_error_m * 1000.0, 2),
                        "achieved_xyz": [round(v, 4) for v in res.achieved_xyz],
                        "target_xyz_world": [round(v, 4) for v in res.target_xyz_world],
                        "frame": res.frame,
                        "message": res.message,
                    }
                )
                return

            if path == "/api/move_xyz":
                x, y, z = float(body["x"]), float(body["y"]), float(body["z"])
                speed = float(body.get("speed", DEFAULT_SPEED_RAD_S))
                gripper = body.get("gripper_pct")
                frame = body.get("frame")
                wr = body.get("wrist_roll_rad")
                x_off = float(body.get("grasp_x_offset", -0.04))
                y_off = float(body.get("grasp_y_offset", DEFAULT_GRASP_Y_OFFSET_BY_ARM.get(arm, 0.01)))
                z_off = float(body.get("grasp_z_offset", DEFAULT_GRASP_Z_OFFSET_BY_ARM.get(arm, 0.02)))
                if abs(x_off) > 1e-6 or abs(y_off) > 1e-6 or abs(z_off) > 1e-6:
                    # Apply X (+fwd/-back) / Y (+left) / Z (+up) offset in mount_plane
                    src_f = frame if (frame and frame != "arm_base") else mgr.get_arm(arm).kin.arm_base_link
                    pw = mgr.get_arm(arm).kin.transform_point((x, y, z), src_f, "mount_plane")
                    x, y, z = float(pw[0]) + x_off, float(pw[1]) + y_off, float(pw[2]) + z_off
                    frame = "mount_plane"
                res = mgr.move_to_xyz(
                    x, y, z,
                    gripper_pct=gripper,
                    speed_rad_s=speed,
                    frame=frame,
                    wrist_roll_rad=float(wr) if wr is not None else None,
                    arm=arm,
                )
                self._send_json(
                    {
                        "success": res.success,
                        "arm": arm,
                        "pos_error_mm": round(res.pos_error_m * 1000.0, 2),
                        "achieved_xyz": [round(v, 4) for v in res.achieved_xyz],
                        "target_xyz_world": [round(v, 4) for v in res.target_xyz_world],
                        "frame": res.frame,
                        "message": f"{res.message} (含Z补偿 +{z_off*100:.1f}cm, 世界Z={res.target_xyz_world[2]:.3f}m)" if abs(z_off) > 1e-6 else res.message,
                    }
                )
                return

            if path == "/api/gripper":
                pct = float(body["gripper_pct"])
                speed = float(body.get("speed", DEFAULT_SPEED_RAD_S))
                ok = mgr.set_gripper(pct, speed_rad_s=speed, arm=arm)
                self._send_json({"ok": ok, "message": f"[{arm}] 夹爪已移动到 {pct:.0f}%" if ok else "夹爪移动中止"})
                return

            if path == "/api/prepark":
                speed = float(body.get("speed", DEFAULT_SPEED_RAD_S))
                ok = mgr.move_to_pre_park(speed_rad_s=speed, arm=arm)
                self._send_json({"ok": ok, "message": f"[{arm}] 已到达安全展开位" if ok else "移动中止"})
                return

            if path == "/api/park":
                target_arm = str(body.get("arm", "both")).lower()
                ok = mgr.park(disable_torque_after=True, arm=target_arm)
                self._send_json({"ok": ok, "message": f"[{target_arm}] 已安全归位并关闭力矩" if ok else "归位中止"})
                return

            if path == "/api/stop":
                target_arm = str(body.get("arm", "both")).lower()
                chassis.stop()
                mgr.stop_motion(arm=target_arm)
                self._send_json({"ok": True, "message": f"[{target_arm}+底盘] 已急停（保持当前位姿）"})
                return

            if path == "/api/torque_off":
                target_arm = str(body.get("arm", "both")).lower()
                mgr.disable_torque(arm=target_arm)
                self._send_json({"ok": True, "message": f"[{target_arm}] 力矩已关闭，可手动掰动并实时观察 URDF"})
                return

            self.send_error(HTTPStatus.NOT_FOUND)

    return Handler


def run_cli(mgr: DualSO101Manager, shutdown_cb) -> None:
    active_arm = "left"
    print(
        "\n================ 双臂 SO-ARM101 + Gemini 2 控制台 ================\n"
        "默认控制左臂，输入 `use left` 或 `use right` 切换目标臂：\n"
        "  0.22 0.00 0.16          -> 当前选中臂底座坐标系移动到 (x, y, z)\n"
        "  left 0.22 0 0.16        -> 指定左臂底座坐标移动\n"
        "  right 0.22 0 0.16       -> 指定右臂底座坐标移动\n"
        "  world 0.15 0.18 0.16    -> 双臂安装面 mount_plane 坐标移动当前臂\n"
        "  cam -0.15 -0.14 0.16    -> Gemini 2 光学系坐标移动当前臂\n"
        "  grip 50                 -> 设置当前臂夹爪百分比 (0-100)\n"
        "  prepark [left|right|both] -> 安全展开位\n"
        "  park [left|right|both]  -> 安全归位并关闭力矩\n"
        "  off [left|right|both]   -> 立即关闭力矩 (手动示教同步 URDF)\n"
        "  pos                     -> 打印双臂当前末端 XYZ 和关节角\n"
        "  quit                    -> 双臂安全归位并退出\n"
        "==================================================================\n",
        flush=True,
    )
    while True:
        try:
            line = input(f"xyz({active_arm})> ").strip()
        except (EOFError, KeyboardInterrupt):
            shutdown_cb()
            return
        if not line:
            continue
        parts = line.split()
        cmd = parts[0].lower()
        if cmd in ("q", "quit", "exit"):
            shutdown_cb()
            return
        if cmd == "use" and len(parts) == 2 and parts[1].lower() in ("left", "right"):
            active_arm = parts[1].lower()
            print(f"当前控制臂切换为: {active_arm}")
            continue
        if cmd == "pos":
            st = mgr.get_state()["arms"]
            for side in ("left", "right"):
                a = st[side]
                print(
                    f"[{side:5s}] conn={a['connected']} torque={a['torque_enabled']} "
                    f"base_xyz={a['ee_xyz']} world_xyz={a['ee_xyz_world']} deg={a['joints_deg']}"
                )
            continue
        if cmd == "prepark":
            target = parts[1].lower() if len(parts) > 1 else active_arm
            mgr.move_to_pre_park(arm=target)
            continue
        if cmd == "park":
            target = parts[1].lower() if len(parts) > 1 else "both"
            mgr.park(disable_torque_after=True, arm=target)
            print(f"[{target}] 已安全归位并关闭力矩。")
            continue
        if cmd == "off":
            target = parts[1].lower() if len(parts) > 1 else "both"
            mgr.disable_torque(arm=target)
            print(f"[{target}] 力矩已关闭。")
            continue
        if cmd in ("grip", "gripper") and len(parts) == 2:
            mgr.set_gripper(float(parts[1]), arm=active_arm)
            continue
        if cmd in ("left", "right") and len(parts) == 4:
            x, y, z = map(float, parts[1:4])
            res = mgr.move_to_xyz(x, y, z, arm=cmd)
            print(f"[Move {cmd}] {res.message} | achieved={tuple(round(v, 4) for v in res.achieved_xyz)}")
            continue
        if cmd in ("world", "cam") and len(parts) == 4:
            x, y, z = map(float, parts[1:4])
            frame = "mount_plane" if cmd == "world" else "camera_color_optical_frame"
            res = mgr.move_to_xyz(x, y, z, frame=frame, arm=active_arm)
            print(f"[Move {active_arm} {frame}] {res.message} | achieved={tuple(round(v, 4) for v in res.achieved_xyz)}")
            continue
        if len(parts) == 3:
            try:
                x, y, z = map(float, parts)
            except ValueError:
                print("请输入 3 个数字，例如: 0.22 0.00 0.16")
                continue
            res = mgr.move_to_xyz(x, y, z, arm=active_arm)
            print(f"[Move {active_arm}] {res.message} | achieved={tuple(round(v, 4) for v in res.achieved_xyz)}")
            continue
        print("未识别指令，请输入 `x y z`、`use left/right`、`pos`、`park` 或 `quit`。")


def main() -> None:
    parser = argparse.ArgumentParser(description="Dual SO-ARM101 + Gemini 2 XYZ IK & Real-Time URDF Controller")
    parser.add_argument("--left-port", default="/dev/ttyACM0", help="Left arm serial port (default: /dev/ttyACM0)")
    parser.add_argument("--left-calibration", default=str(DEFAULT_LEFT_CALIB), help="Left arm LeRobot calibration JSON")
    parser.add_argument("--right-port", default="/dev/ttyACM1", help="Right arm serial port (default: /dev/ttyACM1)")
    parser.add_argument("--right-calibration", default=str(DEFAULT_RIGHT_CALIB), help="Right arm LeRobot calibration JSON")
    parser.add_argument("--urdf", default=str(DEFAULT_URDF), help="Path to dual_so101_gemini2_20mm.urdf")
    parser.add_argument("--host", default="127.0.0.1", help="Web server host (default: loopback)")
    parser.add_argument("--web-port", type=int, default=8791, help="Web server port (default: 8791)")
    parser.add_argument("--speed", type=float, default=DEFAULT_SPEED_RAD_S, help=f"Default joint speed rad/s (max {MAX_SPEED_RAD_S})")
    parser.add_argument("--camera-source", choices=["auto", "sdk", "socket"], default="auto", help="Camera source: auto / sdk (direct pyorbbecsdk) / socket (M7 frames.sock)")
    parser.add_argument("--yolo-model", default="yolo26n-seg.pt", help="YOLO-Seg or YOLO-OBB model (default: yolo26n-seg.pt, fallback yolo11n-seg.pt)")
    parser.add_argument("--auto-grasp", action="store_true", help="Run YOLO detection immediately on startup and grasp the detected target")
    parser.add_argument("--mobile-grasp", action="store_true", help="Auto-approach target with chassis (8765) then grasp with SO-101 on startup")
    parser.add_argument("--chassis-url", default="http://127.0.0.1:8765", help="J501 chassis HTTP API base URL")
    parser.add_argument("--target-class", default=None, help="Optional class filter for --auto-grasp / --mobile-grasp (e.g. bottle, cup, mouse)")
    parser.add_argument("--auto-grasp-retries", type=int, default=5, help="Number of detection attempts for --auto-grasp (default: 5)")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--hardware", action="store_true", help="Enable real devices and control")
    mode.add_argument("--sim", action="store_true", help="Run in offline simulation mode without hardware")
    parser.add_argument("--no-cli", action="store_true", help="Disable interactive terminal prompt (web-only)")
    args = parser.parse_args()
    args.sim = not args.hardware
    if args.sim and (args.auto_grasp or args.mobile_grasp):
        parser.error("Use scripts/replay.py for offline grasping.")
    if args.hardware:
        for filename in (args.left_calibration, args.right_calibration):
            if not Path(filename).expanduser().is_file():
                parser.error(f"Missing LeRobot calibration: {filename}")
        if args.left_port == args.right_port:
            parser.error("Each arm needs a separate serial port.")

    mgr = DualSO101Manager(
        urdf_path=args.urdf,
        left_port=args.left_port,
        left_calib=args.left_calibration,
        right_port=args.right_port,
        right_calib=args.right_calibration,
        sim=args.sim,
        default_speed_rad_s=args.speed,
    )

    cam = GeminiRGBDReader(poll_hz=15.0, source=args.camera_source)
    if args.hardware:
        cam.start()
    yolo = YOLO3DOBBDetector(model_name=args.yolo_model)
    chassis = ChassisClient(base_url=args.chassis_url, sim=args.sim)

    shutdown_called = threading.Event()
    server = ReusableThreadingHTTPServer((args.host, args.web_port), make_handler(mgr, cam, yolo, chassis, shutdown_called))

    def safe_shutdown() -> None:
        if shutdown_called.is_set():
            return
        shutdown_called.set()
        print("\n[Shutdown] 正在停车、双臂安全归位并关闭力矩...", flush=True)
        try:
            chassis.release()
            cam.stop()
            mgr.close()
        finally:
            try:
                server.server_close()
            except Exception:
                pass
            print("[Shutdown] 已安全退出。", flush=True)
            sys.stdout.flush()
            sys.stderr.flush()
            os._exit(0)

    def handle_signal(signum, _frame) -> None:
        if shutdown_called.is_set():
            print("\n[Shutdown] 强制退出。", flush=True)
            os._exit(1)
        mgr.stop_motion(arm="both")
        raise KeyboardInterrupt()

    signal.signal(signal.SIGINT, handle_signal)
    signal.signal(signal.SIGTERM, handle_signal)

    try:
        mgr.connect()
        st = mgr.get_state()["arms"]
        print(f"[SO101-Left ] connected={st['left']['connected']} port={args.left_port} EE_base={st['left']['ee_xyz']} m")
        print(f"[SO101-Right] connected={st['right']['connected']} port={args.right_port} EE_base={st['right']['ee_xyz']} m")
        print(f"[Web URDF] http://{args.host}:{args.web_port}/", flush=True)
        server_thread = threading.Thread(target=server.serve_forever, daemon=True)
        server_thread.start()

        if args.mobile_grasp:
            def _bg_mobile() -> None:
                print("[Mobile-Grasp] 等待 Gemini 2 深度帧就绪...", flush=True)
                deadline = time.monotonic() + 15.0
                while time.monotonic() < deadline and not shutdown_called.is_set():
                    fr = cam.get_latest()
                    if fr is not None and fr.has_depth:
                        break
                    time.sleep(0.15)
                res = run_mobile_grasp(mgr, cam, yolo, chassis, target_class=args.target_class, speed=args.speed)
                print(f"[Mobile-Grasp] 结果: {res.get('message')}", flush=True)
            threading.Thread(target=_bg_mobile, daemon=True).start()
        elif args.auto_grasp:
            def run_auto_grasp() -> None:
                print("[Auto-Grasp] 等待 Gemini 2 深度帧就绪...", flush=True)
                deadline = time.monotonic() + 15.0
                while time.monotonic() < deadline and not shutdown_called.is_set():
                    fr = cam.get_latest()
                    if fr is not None and fr.has_depth:
                        break
                    time.sleep(0.15)
                target_cls = args.target_class.strip().lower() if args.target_class else None
                chosen = None
                for attempt in range(1, max(1, args.auto_grasp_retries) + 1):
                    if shutdown_called.is_set():
                        return
                    try:
                        res = yolo.detect(cam, mgr)
                    except Exception as exc:
                        print(f"[Auto-Grasp] 第 {attempt} 次 YOLO 识别失败: {exc}", flush=True)
                        time.sleep(1.0)
                        continue
                    dets = res.get("detections", [])
                    cands = [
                        d for d in dets
                        if d.get("reachable")
                        and (target_cls is None or d["class_name"].lower() == target_cls)
                        and mgr.connected.get(d["assigned_arm"], False)
                    ]
                    if cands:
                        # Prefer highest confidence reachable target
                        chosen = max(cands, key=lambda x: x["confidence"])
                        break
                    print(
                        f"[Auto-Grasp] 第 {attempt}/{args.auto_grasp_retries} 次: "
                        f"检测到 {len(dets)} 个物体，但暂无满足条件且在单臂可达范围内的目标，1 秒后重试...",
                        flush=True,
                    )
                    time.sleep(1.0)

                if chosen is None:
                    print("[Auto-Grasp] 未找到可抓取目标，已保持网页和命令行服务运行。", flush=True)
                    return

                wx, wy, wz = chosen["world_xyz"]
                print(
                    f"[Auto-Grasp] 锁定目标 #{chosen['id']} {chosen['class_name']} ({chosen['confidence']:.0%}) | "
                    f"分配臂={chosen['assigned_arm']} | 世界坐标=({wx:.3f}, {wy:.3f}, {wz:.3f}) | "
                    f"宽度={chosen['width_mm']}mm | 5号关节={chosen['wrist_roll_deg']}° | "
                    f"夹爪={chosen['open_pct']}%->{chosen['close_pct']}%",
                    flush=True,
                )
                gr = mgr.grasp_at_xyz(
                    wx, wy, wz,
                    frame="mount_plane",
                    speed_rad_s=args.speed,
                    open_pct=float(chosen["open_pct"]),
                    close_pct=float(chosen["close_pct"]),
                    wrist_roll_rad=float(chosen["wrist_roll_rad"]),
                    arm=chosen["assigned_arm"],
                )
                print(f"[Auto-Grasp] 结果: {gr.get('message')}", flush=True)

            threading.Thread(target=run_auto_grasp, daemon=True).start()

        if args.no_cli:
            while not shutdown_called.is_set():
                time.sleep(0.2)
        else:
            run_cli(mgr, safe_shutdown)
    except KeyboardInterrupt:
        pass
    finally:
        safe_shutdown()


if __name__ == "__main__":
    main()
