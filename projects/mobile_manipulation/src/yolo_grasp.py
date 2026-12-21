#!/usr/bin/env python3
"""YOLO-Seg / YOLO-OBB + 3D Depth OBB Grasp Estimator for Dual SO-101 + Gemini 2."""

from __future__ import annotations

import math
import threading
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

from camera_rgbd import GeminiRGBDReader
from robot_controller import DualSO101Manager

SO101_MAX_JAW_MM = 72.0


def wrap_half_pi(rad: float) -> float:
    """Wrap angle to [-pi/2, +pi/2] for symmetric 2-finger parallel gripper."""
    while rad > math.pi / 2.0:
        rad -= math.pi
    while rad < -math.pi / 2.0:
        rad += math.pi
    return rad


def compute_wrist_roll_for_short_edge(
    short_vec_img_uv: np.ndarray,
    T_world_cam: np.ndarray,
    arm_kin,
    wx: float,
    wy: float,
    wz: float,
    grasp_yaw_world_rad: Optional[float] = None,
) -> float:
    """Compute exact joint-5 (wrist_roll) angle so gripper jaws close along the object's short edge."""
    # Solve nominal IK at wrist_roll = 0 (with vertical-downward preference)
    ik0 = arm_kin.solve_ik((wx, wy, wz), frame="mount_plane", wrist_roll_rad=0.0)
    q0 = dict(ik0.q_rad)
    q0["wrist_roll"] = 0.0
    tfs = arm_kin.fk_world(q0)
    T_g0 = tfs[f"{arm_kin.arm_prefix}gripper_link"]

    # Gripper pointing direction in mount_plane (-Z of gripper_link)
    v_fwd = -T_g0[:3, 2]
    if grasp_yaw_world_rad is not None and float(v_fwd[2]) < -0.75:
        # Top-down / nearly vertical grasp: align jaws directly to the 3D OBB short edge in horizontal XY!
        d_world = np.array([math.cos(grasp_yaw_world_rad), math.sin(grasp_yaw_world_rad), 0.0], dtype=float)
    else:
        norm = float(np.linalg.norm(short_vec_img_uv))
        if norm < 1e-6:
            return 0.0
        du, dv = float(short_vec_img_uv[0]) / norm, float(short_vec_img_uv[1]) / norm
        d_cam = np.array([du, dv, 0.0], dtype=float)
        d_world = T_world_cam[:3, :3] @ d_cam

    # In SO-101 URDF: gripper_link +X is jaw closing axis at roll=0, +Y is jaw closing axis at roll=+90deg
    x0 = T_g0[:3, 0]
    y0 = T_g0[:3, 1]
    c = float(np.dot(d_world, x0))
    s = float(np.dot(d_world, y0))
    if abs(c) < 1e-6 and abs(s) < 1e-6:
        return 0.0
    roll_rad = wrap_half_pi(math.atan2(s, c))
    lo, hi = arm_kin.safe_limits["wrist_roll"]
    return float(np.clip(roll_rad, lo, hi))


class YOLO3DOBBDetector:
    """Runs YOLO-Seg (or custom YOLO-OBB) on Gemini 2 frames.sock and computes 3D OBB + grasp params."""

    def __init__(
        self,
        model_name: str = "yolo26n-seg.pt",
        models_dir: str | Path = Path(__file__).resolve().parents[1] / "models",
        conf_thres: float = 0.40,
    ) -> None:
        self.requested_model = model_name
        self.models_dir = Path(models_dir)
        self.models_dir.mkdir(parents=True, exist_ok=True)
        self.conf_thres = float(conf_thres)

        self._lock = threading.Lock()
        self._model = None
        self._active_model_name: Optional[str] = None
        self._device: str = "cpu"
        self._load_error: Optional[str] = None
        self._last_overlay_jpg: Optional[bytes] = None
        self._last_detections: List[dict] = []
        self._last_infer_ms: float = 0.0

    def ensure_loaded(self) -> None:
        with self._lock:
            if self._model is not None:
                return
            import torch
            from ultralytics import YOLO

            self._device = "cuda:0" if torch.cuda.is_available() else "cpu"
            candidates = [self.requested_model]
            if self.requested_model != "yolo11n-seg.pt":
                candidates.append("yolo11n-seg.pt")

            last_err = None
            for cand in candidates:
                p = Path(cand)
                target = str(p if p.is_absolute() or p.exists() else (self.models_dir / cand))
                try:
                    m = YOLO(target)
                    self._model = m
                    self._active_model_name = Path(target).name
                    self._load_error = None
                    return
                except Exception as exc:
                    last_err = f"{cand}: {exc}"
            self._load_error = f"无法加载 YOLO 模型 ({last_err})"
            raise RuntimeError(self._load_error)

    def get_status(self) -> dict:
        with self._lock:
            return {
                "loaded": self._model is not None,
                "model": self._active_model_name or self.requested_model,
                "device": self._device,
                "last_infer_ms": round(self._last_infer_ms, 1),
                "num_detections": len(self._last_detections),
                "error": self._load_error,
            }

    def get_overlay_jpeg(self) -> Optional[bytes]:
        with self._lock:
            return self._last_overlay_jpg

    def get_last_detections(self) -> List[dict]:
        with self._lock:
            return list(self._last_detections)

    def _compute_3d_obb(
        self,
        mask_bool: np.ndarray,
        depth_m: np.ndarray,
        k: np.ndarray,
        d: np.ndarray,
        T_world_cam: np.ndarray,
        world_offset: np.ndarray,
        u_norm: Optional[float] = None,
        v_norm: Optional[float] = None,
    ) -> Optional[dict]:
        """Deproject center-neighborhood depth for 3D grasp point + masked point cloud for 3D OBB."""
        valid_mask = mask_bool & np.isfinite(depth_m) & (depth_m > 0.08) & (depth_m < 2.2)
        ys, xs = np.nonzero(valid_mask)
        if xs.size < 25:
            return None

        zs = depth_m[ys, xs].astype(np.float64)
        med_z = float(np.median(zs))
        # Reject background leakage at mask boundary (keep points within ±8 cm of median depth)
        inlier = np.abs(zs - med_z) <= 0.08
        if int(inlier.sum()) < 20:
            inlier = np.abs(zs - med_z) <= 0.15
        ys, xs, zs = ys[inlier], xs[inlier], zs[inlier]
        if xs.size < 15:
            return None

        # Uniform subsample for real-time speed (< 2 ms)
        if xs.size > 2000:
            idx = np.linspace(0, xs.size - 1, 2000, dtype=int)
            ys, xs, zs = ys[idx], xs[idx], zs[idx]

        pts_uv = np.stack([xs.astype(np.float64), ys.astype(np.float64)], axis=-1).reshape(-1, 1, 2)
        norm_xy = cv2.undistortPoints(pts_uv, k, d).reshape(-1, 2)
        p_cam = np.column_stack([norm_xy[:, 0] * zs, norm_xy[:, 1] * zs, zs])

        R = T_world_cam[:3, :3]
        t = T_world_cam[:3, 3]
        p_world = (p_cam @ R.T) + t + world_offset

        # 2D rotated OBB in mount_plane XY (mm) for grasp width & short-edge orientation
        xy_mm = (p_world[:, :2] * 1000.0).astype(np.float32)
        rect = cv2.minAreaRect(xy_mm)
        (cx_mm, cy_mm), (rw_mm, rh_mm), rect_angle_deg = rect

        # Determine short edge (grasp width) and its unit vector (grasp jaw closing axis)
        box_pts = cv2.boxPoints(rect)  # 4 corners in XY mm
        e0 = box_pts[1] - box_pts[0]
        e1 = box_pts[2] - box_pts[1]
        len0 = float(np.linalg.norm(e0))
        len1 = float(np.linalg.norm(e1))
        if len0 <= len1:
            short_vec, width_mm, length_mm = e0, len0, len1
        else:
            short_vec, width_mm, length_mm = e1, len1, len0

        grasp_yaw_rad = wrap_half_pi(math.atan2(float(short_vec[1]), float(short_vec[0])))
        z_lo = float(np.percentile(p_world[:, 2], 5))
        z_hi = float(np.percentile(p_world[:, 2], 95))
        height_mm = max(0.0, (z_hi - z_lo) * 1000.0)

        # Compute 3D target position using center-point neighborhood median depth (consistent with click-to-grasp)
        h_z, w_z = depth_m.shape[:2]
        if u_norm is not None and v_norm is not None:
            u_px = float(np.clip(u_norm, 0.0, 1.0)) * max(w_z - 1, 1)
            v_px = float(np.clip(v_norm, 0.0, 1.0)) * max(h_z - 1, 1)
        else:
            u_px = float(np.mean(xs))
            v_px = float(np.mean(ys))
        ui = int(round(u_px))
        vi = int(round(v_px))

        center_depth_m = None
        for rad in (2, 4, 7):
            y1, y2 = max(0, vi - rad), min(h_z, vi + rad + 1)
            x1, x2 = max(0, ui - rad), min(w_z, ui + rad + 1)
            patch_d = depth_m[y1:y2, x1:x2]
            patch_m = mask_bool[y1:y2, x1:x2]
            valid_in_mask = patch_d[patch_m & np.isfinite(patch_d) & (patch_d > 0.08) & (patch_d < 2.2)]
            if valid_in_mask.size >= 3:
                center_depth_m = float(np.median(valid_in_mask))
                break
            valid_any = patch_d[np.isfinite(patch_d) & (patch_d > 0.08) & (patch_d < 2.2)]
            if valid_any.size >= 3:
                center_depth_m = float(np.median(valid_any))
                break

        if center_depth_m is None:
            center_depth_m = med_z

        c_xy = cv2.undistortPoints(np.array([[[u_px, v_px]]], dtype=np.float64), k, d).ravel()
        p_cam_c = np.array([float(c_xy[0]) * center_depth_m, float(c_xy[1]) * center_depth_m, center_depth_m], dtype=float)
        p_world_c = (R @ p_cam_c) + t + world_offset

        # Adaptive gripper opening: wide pre-open, firm close (80% tighter than estimated width, >= 6% safe floor)
        open_pct = float(np.clip((width_mm + 22.0) / SO101_MAX_JAW_MM * 100.0, 40.0, 98.0))
        est_close_pct = float(np.clip(width_mm / SO101_MAX_JAW_MM * 100.0, 0.0, 100.0))
        close_pct = float(np.clip(est_close_pct * 0.20, 6.0, 40.0))
        if close_pct >= open_pct - 12.0:
            close_pct = max(6.0, open_pct - 20.0)

        # Upright vs flat classification
        is_upright = (height_mm > 55.0) and (height_mm > width_mm * 1.35)

        return {
            "world_xyz": [round(float(p_world_c[0]), 4), round(float(p_world_c[1]), 4), round(float(p_world_c[2]), 4)],
            "depth_m": round(center_depth_m, 4),
            "width_mm": round(width_mm, 1),
            "length_mm": round(length_mm, 1),
            "height_mm": round(height_mm, 1),
            "grasp_yaw_rad": round(grasp_yaw_rad, 4),
            "grasp_yaw_deg": round(math.degrees(grasp_yaw_rad), 1),
            "open_pct": round(open_pct, 1),
            "close_pct": round(close_pct, 1),
            "is_upright": is_upright,
            "fits_gripper": width_mm <= (SO101_MAX_JAW_MM - 2.0),
            "num_points": int(xs.size),
        }

    def detect(
        self,
        cam: GeminiRGBDReader,
        mgr: DualSO101Manager,
        conf: Optional[float] = None,
    ) -> dict:
        self.ensure_loaded()
        fr = cam.get_latest()
        if fr is None:
            raise RuntimeError("尚未收到 Gemini 2 RGB-D 帧")

        t0 = time.monotonic()
        with self._lock:
            results = self._model.predict(
                source=fr.rgb_bgr,
                conf=float(conf if conf is not None else self.conf_thres),
                device=self._device,
                verbose=False,
            )
            infer_ms = (time.monotonic() - t0) * 1000.0
            self._last_infer_ms = infer_ms

        res = results[0]
        names = res.names
        h_rgb, w_rgb = fr.rgb_bgr.shape[:2]
        h_z, w_z = fr.depth_m.shape[:2]
        T_world_cam = mgr.kin_left.get_tf("camera_color_optical_frame", "mount_plane")

        overlay = fr.rgb_bgr.copy()
        # Draw yellow dashed centerline at u = 50%
        cx_line = w_rgb // 2
        for y in range(0, h_rgb, 10):
            cv2.line(overlay, (cx_line, y), (cx_line, min(h_rgb, y + 5)), (21, 204, 250), 1, cv2.LINE_AA)

        detections: List[dict] = []
        has_masks = res.masks is not None and res.boxes is not None and len(res.boxes) > 0
        has_obb = getattr(res, "obb", None) is not None and len(res.obb) > 0

        if has_masks:
            masks_np = res.masks.data.cpu().numpy()
            boxes_xyxy = res.boxes.xyxy.cpu().numpy()
            confs = res.boxes.conf.cpu().numpy()
            clss = res.boxes.cls.cpu().numpy().astype(int)

            for i in range(len(clss)):
                m_small = (masks_np[i] > 0.5).astype(np.uint8)
                # Resize mask to depth resolution (640x480)
                m_depth = cv2.resize(m_small, (w_z, h_z), interpolation=cv2.INTER_NEAREST) > 0
                m_rgb = cv2.resize(m_small, (w_rgb, h_rgb), interpolation=cv2.INTER_NEAREST) > 0

                # 2D image OBB on RGB for visual display & center u_norm
                ys_r, xs_r = np.nonzero(m_rgb)
                if xs_r.size < 15:
                    continue
                u_norm = float(np.mean(xs_r)) / max(w_rgb - 1, 1)
                v_norm = float(np.mean(ys_r)) / max(h_rgb - 1, 1)

                obb3d = self._compute_3d_obb(
                    m_depth, fr.depth_m, fr.k, fr.d, T_world_cam, cam.world_offset_xyz,
                    u_norm=u_norm, v_norm=v_norm,
                )
                if obb3d is None:
                    continue

                # Strict single-arm centerline rule: center & left -> left arm; right -> right arm
                assigned_arm = "left" if u_norm <= 0.5 else "right"
                wx, wy, wz = obb3d["world_xyz"]
                arm_kin = mgr.kin_left if assigned_arm == "left" else mgr.kin_right

                # Compute 2D rotated OBB on RGB mask and extract its exact short-edge direction (du, dv)
                pts_2d = np.column_stack([xs_r, ys_r]).astype(np.float32)
                rect2d = cv2.minAreaRect(pts_2d)
                box2d = cv2.boxPoints(rect2d)
                e0_2d = box2d[1] - box2d[0]
                e1_2d = box2d[2] - box2d[1]
                if float(np.linalg.norm(e0_2d)) <= float(np.linalg.norm(e1_2d)):
                    short_2d = e0_2d
                else:
                    short_2d = e1_2d

                wrist_roll_rad = compute_wrist_roll_for_short_edge(
                    short_2d, T_world_cam, arm_kin, wx, wy, wz, grasp_yaw_world_rad=obb3d["grasp_yaw_rad"]
                )

                ik = mgr.preview_xyz(wx, wy, wz, frame="mount_plane", arm=assigned_arm, wrist_roll_rad=wrist_roll_rad)
                reachable = bool(ik.success)

                det = {
                    "id": len(detections),
                    "class_name": str(names[clss[i]]),
                    "confidence": round(float(confs[i]), 3),
                    "u_norm": round(u_norm, 4),
                    "v_norm": round(v_norm, 4),
                    "assigned_arm": assigned_arm,
                    "reachable": reachable,
                    "ik_err_mm": round(ik.pos_error_m * 1000.0, 2),
                    "wrist_roll_rad": round(wrist_roll_rad, 4),
                    "wrist_roll_deg": round(math.degrees(wrist_roll_rad), 1),
                    **obb3d,
                }
                detections.append(det)

                # Draw mask tint + 2D rotated OBB + bright green short-edge jaw-closing axis on overlay
                color = (40, 190, 255) if assigned_arm == "left" else (212, 182, 6)  # BGR: amber=left, cyan=right
                if not reachable:
                    color = (90, 90, 220)  # muted red when out of reach
                overlay[m_rgb] = (overlay[m_rgb] * 0.65 + np.array(color) * 0.35).astype(np.uint8)
                cv2.drawContours(overlay, [np.intp(box2d)], 0, color, 2, cv2.LINE_AA)

                cx_i, cy_i = int(round(u_norm * (w_rgb - 1))), int(round(v_norm * (h_rgb - 1)))
                s_norm = float(np.linalg.norm(short_2d))
                if s_norm > 1e-3:
                    su = short_2d / s_norm
                    half_len = max(12.0, min(s_norm * 0.55, 36.0))
                    p1 = (int(round(cx_i - su[0] * half_len)), int(round(cy_i - su[1] * half_len)))
                    p2 = (int(round(cx_i + su[0] * half_len)), int(round(cy_i + su[1] * half_len)))
                    cv2.line(overlay, p1, p2, (80, 255, 80), 2, cv2.LINE_AA)
                cv2.circle(overlay, (cx_i, cy_i), 3, (255, 255, 255), -1)
                tag = f"#{det['id']} {det['class_name']} {det['width_mm']:.0f}mm R{det['wrist_roll_deg']:+.0f} [{'L' if assigned_arm == 'left' else 'R'}]"
                cv2.putText(overlay, tag, (max(4, cx_i - 48), max(14, cy_i - 8)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.40, (0, 0, 0), 3, cv2.LINE_AA)
                cv2.putText(overlay, tag, (max(4, cx_i - 48), max(14, cy_i - 8)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.40, (255, 255, 255), 1, cv2.LINE_AA)

        elif has_obb:
            # Support custom YOLO-OBB .pt models seamlessly too!
            xyxyxyxy = res.obb.xyxyxyxy.cpu().numpy()
            confs = res.obb.conf.cpu().numpy()
            clss = res.obb.cls.cpu().numpy().astype(int)
            for i in range(len(clss)):
                poly_rgb = xyxyxyxy[i].astype(np.float32)
                poly_depth = poly_rgb.copy()
                poly_depth[:, 0] *= (w_z / float(w_rgb))
                poly_depth[:, 1] *= (h_z / float(h_rgb))
                m_depth = np.zeros((h_z, w_z), dtype=np.uint8)
                cv2.fillPoly(m_depth, [np.intp(poly_depth)], 1)
                u_norm = float(np.mean(poly_rgb[:, 0])) / max(w_rgb - 1, 1)
                v_norm = float(np.mean(poly_rgb[:, 1])) / max(h_rgb - 1, 1)
                obb3d = self._compute_3d_obb(
                    m_depth > 0, fr.depth_m, fr.k, fr.d, T_world_cam, cam.world_offset_xyz,
                    u_norm=u_norm, v_norm=v_norm,
                )
                if obb3d is None:
                    continue
                assigned_arm = "left" if u_norm <= 0.5 else "right"
                wx, wy, wz = obb3d["world_xyz"]
                arm_kin = mgr.kin_left if assigned_arm == "left" else mgr.kin_right
                e0_2d = poly_rgb[1] - poly_rgb[0]
                e1_2d = poly_rgb[2] - poly_rgb[1]
                short_2d = e0_2d if float(np.linalg.norm(e0_2d)) <= float(np.linalg.norm(e1_2d)) else e1_2d
                wrist_roll_rad = compute_wrist_roll_for_short_edge(short_2d, T_world_cam, arm_kin, wx, wy, wz)
                ik = mgr.preview_xyz(wx, wy, wz, frame="mount_plane", arm=assigned_arm, wrist_roll_rad=wrist_roll_rad)
                det = {
                    "id": len(detections),
                    "class_name": str(names[clss[i]]),
                    "confidence": round(float(confs[i]), 3),
                    "u_norm": round(u_norm, 4),
                    "v_norm": round(v_norm, 4),
                    "assigned_arm": assigned_arm,
                    "reachable": bool(ik.success),
                    "ik_err_mm": round(ik.pos_error_m * 1000.0, 2),
                    "wrist_roll_rad": round(wrist_roll_rad, 4),
                    "wrist_roll_deg": round(math.degrees(wrist_roll_rad), 1),
                    **obb3d,
                }
                detections.append(det)
                color = (40, 190, 255) if assigned_arm == "left" else (212, 182, 6)
                cv2.polylines(overlay, [np.intp(poly_rgb)], True, color, 2, cv2.LINE_AA)

        ov_out = cv2.resize(overlay, (400, 300), interpolation=cv2.INTER_AREA) if overlay.shape[1] > 420 else overlay
        ok, buf = cv2.imencode(".jpg", ov_out, [int(cv2.IMWRITE_JPEG_QUALITY), 62])
        with self._lock:
            self._last_detections = detections
            if ok:
                self._last_overlay_jpg = buf.tobytes()

        return {
            "success": True,
            "model": self._active_model_name,
            "device": self._device,
            "infer_ms": round(infer_ms, 1),
            "detections": detections,
            "message": f"{self._active_model_name} ({self._device}, {infer_ms:.0f}ms): 检测到 {len(detections)} 个带深度目标",
        }

    def render_live_preview(self, cam: GeminiRGBDReader) -> Optional[bytes]:
        """Lightweight GPU-only YOLO 2D overlay (ZERO IK, ZERO robot lock) for smooth live video."""
        fr = cam.get_latest()
        if fr is None:
            return None
        if self._model is None:
            return cam.get_rgb_jpeg()
        # Run inference on compact 400x300 preview for ultra-low CPU/GIL overhead
        img = cv2.resize(fr.rgb_bgr, (400, 300), interpolation=cv2.INTER_AREA) if fr.rgb_bgr.shape[1] > 420 else fr.rgb_bgr.copy()
        with self._lock:
            results = self._model.predict(
                source=img,
                conf=self.conf_thres,
                device=self._device,
                verbose=False,
            )
        res = results[0]
        names = res.names
        h, w = img.shape[:2]
        cx_line = w // 2
        for y in range(0, h, 10):
            cv2.line(img, (cx_line, y), (cx_line, min(h, y + 5)), (21, 204, 250), 1, cv2.LINE_AA)

        if res.boxes is not None and len(res.boxes) > 0:
            xyxy = res.boxes.xyxy.cpu().numpy()
            confs = res.boxes.conf.cpu().numpy()
            clss = res.boxes.cls.cpu().numpy().astype(int)
            for i in range(len(clss)):
                x1, y1, x2, y2 = [int(v) for v in xyxy[i]]
                cx = (x1 + x2) * 0.5
                is_left = (cx / max(w - 1, 1)) <= 0.5
                color = (40, 190, 255) if is_left else (212, 182, 6)
                cv2.rectangle(img, (x1, y1), (x2, y2), color, 2)
                tag = f"{names[clss[i]]} {confs[i]:.0%} [{'L' if is_left else 'R'}]"
                cv2.putText(img, tag, (max(2, x1), max(14, y1 - 5)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 0, 0), 3, cv2.LINE_AA)
                cv2.putText(img, tag, (max(2, x1), max(14, y1 - 5)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1, cv2.LINE_AA)
        ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 58])
        return buf.tobytes() if ok else None
