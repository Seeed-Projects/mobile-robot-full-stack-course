#!/usr/bin/env python3
"""Pure-NumPy URDF forward/inverse kinematics & multi-frame TF for Dual SO-ARM101 + Gemini 2."""

from __future__ import annotations

import json
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np

ARM_JOINTS = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
]
ALL_JOINTS = ARM_JOINTS + ["gripper"]
STS3215_MAX_RES = 4095.0


def rpy_to_rot(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """URDF fixed-axis XYZ (roll, pitch, yaw) -> 3x3 rotation matrix."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def axis_angle_to_rot(axis: np.ndarray, angle: float) -> np.ndarray:
    """Rodrigues rotation formula for unit axis and angle (rad)."""
    norm = float(np.linalg.norm(axis))
    if norm < 1e-12 or abs(angle) < 1e-15:
        return np.eye(3)
    ax = axis / norm
    x, y, z = ax
    c = math.cos(angle)
    s = math.sin(angle)
    C = 1.0 - c
    return np.array(
        [
            [c + x * x * C, x * y * C - z * s, x * z * C + y * s],
            [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
            [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
        ]
    )


def make_tf(xyz: Tuple[float, float, float], rpy: Tuple[float, float, float]) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = rpy_to_rot(*rpy)
    T[:3, 3] = xyz
    return T


def invert_tf(T: np.ndarray) -> np.ndarray:
    R = T[:3, :3]
    p = T[:3, 3]
    inv = np.eye(4)
    inv[:3, :3] = R.T
    inv[:3, 3] = -R.T @ p
    return inv


@dataclass
class JointSpec:
    name: str
    jtype: str
    parent: str
    child: str
    origin_xyz: Tuple[float, float, float]
    origin_rpy: Tuple[float, float, float]
    axis: Tuple[float, float, float]
    lower: float
    upper: float


@dataclass
class VisualMeshSpec:
    mesh_filename: str
    origin_xyz: Tuple[float, float, float]
    origin_rpy: Tuple[float, float, float]
    rgba: Tuple[float, float, float, float]


@dataclass
class IKResult:
    success: bool
    q_rad: Dict[str, float]
    achieved_xyz: Tuple[float, float, float]
    target_xyz: Tuple[float, float, float]
    target_xyz_world: Tuple[float, float, float]
    frame: str
    pos_error_m: float
    iterations: int
    message: str


class SO101Kinematics:
    """Exact URDF FK, TF tree, & damped-least-squares IK with calibrated joint bounds."""

    def __init__(
        self,
        urdf_path: str | Path,
        calibration_path: Optional[str | Path] = None,
        safety_margin_deg: float = 5.0,
        arm_prefix: Optional[str] = None,
    ) -> None:
        self.urdf_path = Path(urdf_path)
        self.calibration_path = Path(calibration_path) if calibration_path else None
        self.safety_margin_rad = math.radians(safety_margin_deg)

        self.joints: Dict[str, JointSpec] = {}
        self.children_by_parent: Dict[str, List[JointSpec]] = {}
        self.link_visuals: Dict[str, List[VisualMeshSpec]] = {}
        self.urdf_limits: Dict[str, Tuple[float, float]] = {}
        self.calibrated_limits: Dict[str, Tuple[float, float]] = {}
        self.safe_limits: Dict[str, Tuple[float, float]] = {}
        self.calibration_data: Dict[str, dict] = {}
        self.root_link: str = "base_link"

        self._parse_urdf()

        # Auto-detect prefix: "left_" for dual_so101_gemini2, "" for single so101
        if arm_prefix is None:
            self.arm_prefix = "left_" if "left_shoulder_pan" in self.joints else ""
        else:
            self.arm_prefix = arm_prefix

        self.arm_base_link = f"{self.arm_prefix}base_link"
        self.ee_link = f"{self.arm_prefix}gripper_frame_link"
        self._load_calibration()

        # Cache static transforms (all fixed joints in the URDF, e.g., mount_plane <-> left/right/camera)
        self._static_tf_world = self.fk_world({})

    def _u(self, logical_joint: str) -> str:
        return f"{self.arm_prefix}{logical_joint}"

    def _parse_urdf(self) -> None:
        tree = ET.parse(self.urdf_path)
        root = tree.getroot()

        # Global materials
        materials: Dict[str, Tuple[float, float, float, float]] = {}
        for mat in root.findall("material"):
            mname = mat.attrib.get("name", "")
            color = mat.find("color")
            if color is not None and "rgba" in color.attrib:
                vals = [float(v) for v in color.attrib["rgba"].split()]
                if len(vals) == 4:
                    materials[mname] = (vals[0], vals[1], vals[2], vals[3])

        all_links: List[str] = []
        for link in root.findall("link"):
            lname = link.attrib["name"]
            all_links.append(lname)
            visuals: List[VisualMeshSpec] = []
            for vis in link.findall("visual"):
                geom = vis.find("geometry")
                if geom is None:
                    continue
                mesh = geom.find("mesh")
                if mesh is None or "filename" not in mesh.attrib:
                    continue
                orig = vis.find("origin")
                xyz = tuple(float(v) for v in orig.attrib.get("xyz", "0 0 0").split()) if orig is not None else (0.0, 0.0, 0.0)
                rpy = tuple(float(v) for v in orig.attrib.get("rpy", "0 0 0").split()) if orig is not None else (0.0, 0.0, 0.0)
                rgba = (0.78, 0.78, 0.80, 1.0)
                mat = vis.find("material")
                if mat is not None:
                    color = mat.find("color")
                    if color is not None and "rgba" in color.attrib:
                        vals = [float(v) for v in color.attrib["rgba"].split()]
                        if len(vals) == 4:
                            rgba = (vals[0], vals[1], vals[2], vals[3])
                    elif mat.attrib.get("name") in materials:
                        rgba = materials[mat.attrib["name"]]
                visuals.append(
                    VisualMeshSpec(
                        mesh_filename=mesh.attrib["filename"],
                        origin_xyz=xyz,
                        origin_rpy=rpy,
                        rgba=rgba,
                    )
                )
            self.link_visuals[lname] = visuals

        child_links = set()
        for j in root.findall("joint"):
            name = j.attrib["name"]
            jtype = j.attrib["type"]
            parent = j.find("parent").attrib["link"]
            child = j.find("child").attrib["link"]
            child_links.add(child)
            orig = j.find("origin")
            xyz = tuple(float(v) for v in orig.attrib.get("xyz", "0 0 0").split()) if orig is not None else (0.0, 0.0, 0.0)
            rpy = tuple(float(v) for v in orig.attrib.get("rpy", "0 0 0").split()) if orig is not None else (0.0, 0.0, 0.0)
            ax = j.find("axis")
            axis = tuple(float(v) for v in ax.attrib.get("xyz", "0 0 1").split()) if ax is not None else (0.0, 0.0, 1.0)
            lim = j.find("limit")
            if lim is not None:
                lower = float(lim.attrib.get("lower", -math.pi))
                upper = float(lim.attrib.get("upper", math.pi))
            else:
                lower, upper = -math.pi, math.pi

            spec = JointSpec(
                name=name,
                jtype=jtype,
                parent=parent,
                child=child,
                origin_xyz=xyz,
                origin_rpy=rpy,
                axis=axis,
                lower=lower,
                upper=upper,
            )
            self.joints[name] = spec
            self.children_by_parent.setdefault(parent, []).append(spec)
            if jtype == "revolute":
                self.urdf_limits[name] = (lower, upper)

        roots = [l for l in all_links if l not in child_links]
        self.root_link = roots[0] if roots else "base_link"

    def _load_calibration(self) -> None:
        if self.calibration_path and self.calibration_path.exists():
            with open(self.calibration_path, "r", encoding="utf-8") as f:
                self.calibration_data = json.load(f)

        for jname in ALL_JOINTS:
            u_name = self._u(jname)
            u_lo, u_hi = self.urdf_limits.get(u_name, (-math.pi, math.pi))
            if jname in self.calibration_data and jname != "gripper":
                entry = self.calibration_data[jname]
                span_ticks = float(entry["range_max"] - entry["range_min"])
                half_deg = (span_ticks / 2.0) * (360.0 / STS3215_MAX_RES)
                c_lo = -math.radians(half_deg)
                c_hi = math.radians(half_deg)
                self.calibrated_limits[jname] = (c_lo, c_hi)
                lo = max(u_lo, c_lo) + self.safety_margin_rad
                hi = min(u_hi, c_hi) - self.safety_margin_rad
                if lo >= hi:
                    lo, hi = max(u_lo, c_lo), min(u_hi, c_hi)
                self.safe_limits[jname] = (lo, hi)
            else:
                self.calibrated_limits[jname] = (u_lo, u_hi)
                self.safe_limits[jname] = (u_lo, u_hi)

    def gripper_pct_to_rad(self, pct: float) -> float:
        pct_clamped = max(0.0, min(100.0, float(pct)))
        lo, hi = self.urdf_limits.get(self._u("gripper"), (-0.174533, 1.74533))
        return lo + (pct_clamped / 100.0) * (hi - lo)

    def gripper_rad_to_pct(self, rad: float) -> float:
        lo, hi = self.urdf_limits.get(self._u("gripper"), (-0.174533, 1.74533))
        if abs(hi - lo) < 1e-9:
            return 0.0
        return max(0.0, min(100.0, 100.0 * (rad - lo) / (hi - lo)))

    def clamp_arm_rad(self, q: Dict[str, float]) -> Dict[str, float]:
        out = dict(q)
        for jname in ARM_JOINTS:
            lo, hi = self.safe_limits[jname]
            out[jname] = max(lo, min(hi, float(out.get(jname, 0.0))))
        return out

    def _expand_q(self, q_rad: Dict[str, float]) -> Dict[str, float]:
        """Accept either logical names (shoulder_pan) or full URDF names (left_shoulder_pan)."""
        full = dict(q_rad)
        if self.arm_prefix:
            for j in ALL_JOINTS:
                if j in q_rad and self._u(j) not in full:
                    full[self._u(j)] = q_rad[j]
        return full

    def fk_world(self, q_rad: Dict[str, float]) -> Dict[str, np.ndarray]:
        """Return 4x4 transform in root_link (mount_plane) frame for every link."""
        q_full = self._expand_q(q_rad)
        transforms: Dict[str, np.ndarray] = {self.root_link: np.eye(4)}
        stack = [self.root_link]
        while stack:
            parent = stack.pop()
            T_parent = transforms[parent]
            for jspec in self.children_by_parent.get(parent, []):
                T_orig = make_tf(jspec.origin_xyz, jspec.origin_rpy)
                if jspec.jtype == "revolute":
                    angle = float(q_full.get(jspec.name, 0.0))
                    T_rot = np.eye(4)
                    T_rot[:3, :3] = axis_angle_to_rot(np.array(jspec.axis, dtype=float), angle)
                    T_child = T_parent @ T_orig @ T_rot
                else:
                    T_child = T_parent @ T_orig
                transforms[jspec.child] = T_child
                stack.append(jspec.child)
        return transforms

    def fk_arm(self, q_rad: Dict[str, float]) -> Dict[str, np.ndarray]:
        """Return 4x4 transforms of the active arm links expressed in arm_base_link."""
        q_full = self._expand_q(q_rad)
        transforms: Dict[str, np.ndarray] = {self.arm_base_link: np.eye(4)}
        stack = [self.arm_base_link]
        while stack:
            parent = stack.pop()
            T_parent = transforms[parent]
            for jspec in self.children_by_parent.get(parent, []):
                T_orig = make_tf(jspec.origin_xyz, jspec.origin_rpy)
                if jspec.jtype == "revolute":
                    angle = float(q_full.get(jspec.name, 0.0))
                    T_rot = np.eye(4)
                    T_rot[:3, :3] = axis_angle_to_rot(np.array(jspec.axis, dtype=float), angle)
                    T_child = T_parent @ T_orig @ T_rot
                else:
                    T_child = T_parent @ T_orig
                transforms[jspec.child] = T_child
                stack.append(jspec.child)
        return transforms

    def get_tf(self, src_frame: str, dst_frame: str, q_rad: Optional[Dict[str, float]] = None) -> np.ndarray:
        """Return 4x4 T_dst_src such that p_dst = T_dst_src @ [p_src, 1]."""
        tfs = self._static_tf_world if q_rad is None else self.fk_world(q_rad)
        if src_frame not in tfs:
            raise KeyError(f"Unknown frame: {src_frame}")
        if dst_frame not in tfs:
            raise KeyError(f"Unknown frame: {dst_frame}")
        return invert_tf(tfs[dst_frame]) @ tfs[src_frame]

    def transform_point(
        self,
        xyz: Tuple[float, float, float],
        src_frame: str,
        dst_frame: str,
        q_rad: Optional[Dict[str, float]] = None,
    ) -> np.ndarray:
        if src_frame == dst_frame:
            return np.array(xyz, dtype=float)
        T = self.get_tf(src_frame, dst_frame, q_rad=q_rad)
        return T[:3, :3] @ np.array(xyz, dtype=float) + T[:3, 3]

    def ee_position(self, q_rad: Dict[str, float], frame: Optional[str] = None) -> np.ndarray:
        """Return active arm EE position in `frame` (defaults to arm_base_link)."""
        dst = frame or self.arm_base_link
        if dst == self.arm_base_link:
            return self.fk_arm(q_rad)[self.ee_link][:3, 3].copy()
        p_arm = self.fk_arm(q_rad)[self.ee_link][:3, 3]
        return self.transform_point((float(p_arm[0]), float(p_arm[1]), float(p_arm[2])), self.arm_base_link, dst)

    def position_jacobian(self, q_rad: Dict[str, float]) -> Tuple[np.ndarray, np.ndarray]:
        """Return (ee_pos (3,), J_pos (3, 5)) in arm_base_link for ARM_JOINTS."""
        transforms = self.fk_arm(q_rad)
        p_ee = transforms[self.ee_link][:3, 3].copy()
        J = np.zeros((3, len(ARM_JOINTS)), dtype=float)
        for i, jname in enumerate(ARM_JOINTS):
            jspec = self.joints[self._u(jname)]
            T_joint = transforms[jspec.parent] @ make_tf(jspec.origin_xyz, jspec.origin_rpy)
            p_joint = T_joint[:3, 3]
            axis_world = T_joint[:3, :3] @ np.array(jspec.axis, dtype=float)
            J[:, i] = np.cross(axis_world, p_ee - p_joint)
        return p_ee, J

    def position_and_down_jacobian(self, q_rad: Dict[str, float]) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """Return (ee_pos (3,), J_pos (3,5), v_fwd (3,), J_fwd (3,5)) in arm_base_link."""
        transforms = self.fk_arm(q_rad)
        p_ee = transforms[self.ee_link][:3, 3].copy()
        T_grip = transforms[f"{self.arm_prefix}gripper_link"]
        # In SO-101 URDF, gripper points along -Z of gripper_link
        v_fwd = -T_grip[:3, 2].copy()
        J_pos = np.zeros((3, len(ARM_JOINTS)), dtype=float)
        J_fwd = np.zeros((3, len(ARM_JOINTS)), dtype=float)
        for i, jname in enumerate(ARM_JOINTS):
            jspec = self.joints[self._u(jname)]
            T_joint = transforms[jspec.parent] @ make_tf(jspec.origin_xyz, jspec.origin_rpy)
            p_joint = T_joint[:3, 3]
            axis_world = T_joint[:3, :3] @ np.array(jspec.axis, dtype=float)
            J_pos[:, i] = np.cross(axis_world, p_ee - p_joint)
            # wrist_roll rotates around v_fwd so cross(axis, v_fwd) == 0 naturally
            J_fwd[:, i] = np.cross(axis_world, v_fwd)
        return p_ee, J_pos, v_fwd, J_fwd

    def solve_ik(
        self,
        target_xyz: Tuple[float, float, float],
        q_init_rad: Optional[Dict[str, float]] = None,
        frame: Optional[str] = None,
        wrist_roll_rad: Optional[float] = None,
        prefer_vertical_down: bool = True,
        pos_tol_m: float = 0.002,
        accept_tol_m: float = 0.008,
        max_iters: int = 180,
        damping: float = 0.025,
    ) -> IKResult:
        """Solve 3D position IK with soft-priority vertical-downward gripper orientation."""
        src_frame = frame or self.arm_base_link
        target_arm = self.transform_point(target_xyz, src_frame, self.arm_base_link)
        target_world = self.transform_point(target_xyz, src_frame, self.root_link)

        base_init = self.clamp_arm_rad(q_init_rad or {j: 0.0 for j in ARM_JOINTS})
        q0_vec = np.array([base_init[j] for j in ARM_JOINTS], dtype=float)
        lo_vec = np.array([self.safe_limits[j][0] for j in ARM_JOINTS], dtype=float)
        hi_vec = np.array([self.safe_limits[j][1] for j in ARM_JOINTS], dtype=float)

        pan_guess = float(np.clip(-math.atan2(target_arm[1], max(target_arm[0], 1e-4)), lo_vec[0], hi_vec[0]))
        wrist_roll_pref = (
            float(np.clip(wrist_roll_rad, lo_vec[4], hi_vec[4]))
            if wrist_roll_rad is not None
            else float(q0_vec[4])
        )
        if wrist_roll_rad is not None:
            q0_vec[4] = wrist_roll_pref

        # Multi-start seeds: top-down vertical-grasp seeds + extended far-reach seeds
        seeds = [
            np.clip(np.array([pan_guess, -0.15, 0.40, 1.30, wrist_roll_pref]), lo_vec, hi_vec),
            np.clip(np.array([pan_guess, 0.25, 0.15, 1.15, wrist_roll_pref]), lo_vec, hi_vec),
            np.clip(np.array([pan_guess, 0.85, -0.85, 0.65, wrist_roll_pref]), lo_vec, hi_vec),
            np.clip(np.array([pan_guess, 1.05, -1.25, 0.30, wrist_roll_pref]), lo_vec, hi_vec),
            q0_vec.copy(),
        ]
        q_pref = np.array([pan_guess, -0.10, 0.40, 1.25, wrist_roll_pref], dtype=float)
        down_target = np.array([0.0, 0.0, -1.0], dtype=float)

        best_q = q0_vec.copy()
        best_err = float("inf")
        best_down_score = -2.0  # -v_fwd[2] in [-1, 1], +1.0 = perfectly vertical downward
        best_p_arm = self.ee_position(base_init, frame=self.arm_base_link)
        best_iters = 0

        for seed_idx, seed in enumerate(seeds):
            q = seed.copy()
            iters_used = 0
            for it in range(max_iters):
                iters_used = it + 1
                q_dict = {j: float(q[i]) for i, j in enumerate(ARM_JOINTS)}
                p_ee, J_pos, v_fwd, J_fwd = self.position_and_down_jacobian(q_dict)
                err_pos = target_arm - p_ee
                err_norm = float(np.linalg.norm(err_pos))
                down_err = down_target - v_fwd
                down_norm = float(np.linalg.norm(down_err))

                if err_norm < pos_tol_m and (not prefer_vertical_down or down_norm < 0.03):
                    break

                # Position-first damped least squares
                lam = damping + 0.08 * min(err_norm, 0.25)
                JJt = J_pos @ J_pos.T + (lam * lam) * np.eye(3)
                J_pinv = J_pos.T @ np.linalg.inv(JJt)
                dq_pos = J_pinv @ err_pos

                # Step 1: Pure position step (always prioritized!)
                dq = dq_pos.copy()
                max_step = float(np.max(np.abs(dq)))
                if max_step > 0.20:
                    dq *= 0.20 / max_step
                q_pos = np.clip(q + dq, lo_vec, hi_vec)
                if wrist_roll_rad is not None:
                    q_pos[4] = wrist_roll_pref

                # Step 2: Once position is converged (< 5 mm), slide in position nullspace toward vertical downward (-Z)
                # and ONLY accept the nullspace step if it keeps position error within tolerance!
                if prefer_vertical_down and err_norm < 0.005:
                    null_proj = np.eye(len(ARM_JOINTS)) - J_pinv @ J_pos
                    J_fwd_null = J_fwd @ null_proj
                    lam_o = 0.12
                    dq_ori = J_fwd_null.T @ np.linalg.inv(J_fwd_null @ J_fwd_null.T + (lam_o * lam_o) * np.eye(3)) @ down_err
                    dq_null = null_proj @ (0.25 * dq_ori)
                    max_n = float(np.max(np.abs(dq_null)))
                    if max_n > 0.12:
                        dq_null *= 0.12 / max_n
                    q_try = np.clip(q_pos + dq_null, lo_vec, hi_vec)
                    if wrist_roll_rad is not None:
                        q_try[4] = wrist_roll_pref
                    p_try = self.ee_position({j: float(q_try[i]) for i, j in enumerate(ARM_JOINTS)}, frame=self.arm_base_link)
                    if float(np.linalg.norm(target_arm - p_try)) <= max(err_norm + 0.0005, pos_tol_m):
                        q = q_try
                    else:
                        q = q_pos
                else:
                    q = q_pos

            q_dict = {j: float(q[i]) for i, j in enumerate(ARM_JOINTS)}
            p_final_arm, _, v_final, _ = self.position_and_down_jacobian(q_dict)
            final_err = float(np.linalg.norm(target_arm - p_final_arm))
            down_score = float(-v_final[2])  # 1.0 = perfectly straight down

            # Selection priority:
            # 1) Reachable (<= pos_tol_m) beats unreachable
            # 2) Among reachable solutions, prefer most vertically downward (highest down_score)!
            # 3) Among unreachable, prefer smaller position error
            better = False
            if final_err <= pos_tol_m and best_err > pos_tol_m:
                better = True
            elif final_err <= pos_tol_m and best_err <= pos_tol_m:
                if prefer_vertical_down:
                    if down_score > best_down_score + 0.005:
                        better = True
                    elif abs(down_score - best_down_score) <= 0.005 and np.linalg.norm(q - q0_vec) < np.linalg.norm(best_q - q0_vec):
                        better = True
                else:
                    if np.linalg.norm(q - q0_vec) < np.linalg.norm(best_q - q0_vec):
                        better = True
            elif best_err > pos_tol_m and final_err < best_err - 1e-4:
                better = True

            if better:
                best_err = final_err
                best_down_score = down_score
                best_q = q.copy()
                best_p_arm = p_final_arm.copy()
                best_iters = iters_used

            if best_err <= pos_tol_m and (not prefer_vertical_down or best_down_score > 0.998):
                break

        result_dict = {j: float(best_q[i]) for i, j in enumerate(ARM_JOINTS)}
        if q_init_rad and "gripper" in q_init_rad:
            result_dict["gripper"] = float(q_init_rad["gripper"])

        achieved_in_src = self.transform_point(
            (float(best_p_arm[0]), float(best_p_arm[1]), float(best_p_arm[2])),
            self.arm_base_link,
            src_frame,
        )
        success = best_err <= accept_tol_m
        msg = (
            f"Reachable in {src_frame} (error {best_err * 1000:.2f} mm)"
            if success
            else f"Target out of reach or blocked by calibrated limits (closest error {best_err * 1000:.1f} mm)"
        )
        return IKResult(
            success=success,
            q_rad=result_dict,
            achieved_xyz=(float(achieved_in_src[0]), float(achieved_in_src[1]), float(achieved_in_src[2])),
            target_xyz=(float(target_xyz[0]), float(target_xyz[1]), float(target_xyz[2])),
            target_xyz_world=(float(target_world[0]), float(target_world[1]), float(target_world[2])),
            frame=src_frame,
            pos_error_m=best_err,
            iterations=best_iters,
            message=msg,
        )

    def get_static_tf_summary(self) -> dict:
        """Return key static TF transforms for camera->arm calibration & grasping."""
        key_frames = [
            f for f in [
                self.root_link,
                "left_base_link",
                "right_base_link",
                "camera_link",
                "camera_depth_frame",
                "camera_color_frame",
                "camera_color_optical_frame",
            ]
            if f in self._static_tf_world
        ]
        world_tfs = {
            f: {
                "xyz": [round(float(v), 6) for v in self._static_tf_world[f][:3, 3]],
                "matrix_4x4": [[round(float(x), 6) for x in row] for row in self._static_tf_world[f]],
            }
            for f in key_frames
        }
        cam_to_arms = {}
        if "camera_color_optical_frame" in self._static_tf_world:
            for arm_base in ("left_base_link", "right_base_link"):
                if arm_base in self._static_tf_world:
                    T = self.get_tf("camera_color_optical_frame", arm_base)
                    cam_to_arms[f"camera_color_optical_frame_to_{arm_base}"] = [
                        [round(float(x), 6) for x in row] for row in T
                    ]
        return {
            "root_link": self.root_link,
            "active_arm_base": self.arm_base_link,
            "frames_in_world": world_tfs,
            "camera_to_arms": cam_to_arms,
        }

    def get_scene_spec(self) -> dict:
        """Export full URDF tree & visual meshes for the Three.js browser renderer."""
        links_out = {}
        for lname, visuals in self.link_visuals.items():
            links_out[lname] = [
                {
                    "mesh": v.mesh_filename,
                    "xyz": list(v.origin_xyz),
                    "rpy": list(v.origin_rpy),
                    "rgba": list(v.rgba),
                }
                for v in visuals
            ]
        joints_out = []
        for jspec in self.joints.values():
            joints_out.append(
                {
                    "name": jspec.name,
                    "type": jspec.jtype,
                    "parent": jspec.parent,
                    "child": jspec.child,
                    "xyz": list(jspec.origin_xyz),
                    "rpy": list(jspec.origin_rpy),
                    "axis": list(jspec.axis),
                    "lower": jspec.lower,
                    "upper": jspec.upper,
                }
            )
        limits_deg = {
            j: [round(math.degrees(self.safe_limits[j][0]), 2), round(math.degrees(self.safe_limits[j][1]), 2)]
            for j in ARM_JOINTS
        }
        available_frames = [
            f for f in [
                self.arm_base_link,
                self.root_link,
                "camera_color_optical_frame",
                "camera_depth_frame",
            ]
            if f in self._static_tf_world
        ]
        # Preserve unique order
        seen = set()
        frames_unique = [f for f in available_frames if not (f in seen or seen.add(f))]
        return {
            "root_link": self.root_link,
            "base_link": self.root_link,
            "arm_base_link": self.arm_base_link,
            "ee_link": self.ee_link,
            "arm_prefix": self.arm_prefix,
            "links": links_out,
            "joints": joints_out,
            "arm_joints": ARM_JOINTS,
            "safe_limits_deg": limits_deg,
            "available_frames": frames_unique,
            "highlight_frames": [
                f for f in [self.root_link, "left_base_link", "right_base_link", "camera_color_optical_frame"]
                if f in self._static_tf_world
            ],
        }
