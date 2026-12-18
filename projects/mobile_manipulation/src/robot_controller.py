#!/usr/bin/env python3
"""Safe real-time hardware & simulation controller for SO-ARM101."""

from __future__ import annotations

import json
import math
import threading
import time
from pathlib import Path
from typing import Dict, Optional, Tuple

import numpy as np

from kinematics import ALL_JOINTS, ARM_JOINTS, IKResult, SO101Kinematics

# Cleared intermediate pre-park pose (degrees) per SO-101 bringup safety rules
PRE_PARK_DEG: Dict[str, float] = {
    "shoulder_pan": 0.0,
    "shoulder_lift": -48.0,
    "elbow_flex": 48.0,
    "wrist_flex": 20.0,
    "wrist_roll": 0.0,
}

# Fixed natural folded resting pose (degrees, calibrated-degree universal across any SO-101 arm)
FIXED_REST_POSE_DEG: Dict[str, float] = {
    "shoulder_pan": 0.0,
    "shoulder_lift": -100.2,
    "elbow_flex": 95.7,
    "wrist_flex": 74.8,
    "wrist_roll": 0.0,
}
FIXED_REST_GRIPPER_PCT = 5.0

DEFAULT_GRASP_Y_OFFSET_BY_ARM: Dict[str, float] = {
    "left": 0.030,   # +3.0 cm (left)
    "right": -0.005, # -0.5 cm (right)
}

DEFAULT_GRASP_Z_OFFSET_BY_ARM: Dict[str, float] = {
    "left": -0.025,  # -2.5 cm
    "right": 0.02,   # +2.0 cm
}

# Recorded post-grasp drop-off poses (degrees) for left & right arms
DROP_POSE_DEG_BY_ARM: Dict[str, Dict[str, float]] = {
    "left": {
        "shoulder_pan": -39.12,
        "shoulder_lift": -69.76,
        "elbow_flex": -68.66,
        "wrist_flex": -85.85,
        "wrist_roll": -14.46,
    },
    "right": {
        "shoulder_pan": 28.44,
        "shoulder_lift": -66.81,
        "elbow_flex": -84.62,
        "wrist_flex": -77.63,
        "wrist_roll": -1.63,
    },
}
DROP_RELEASE_GRIPPER_PCT = 85.0

MAX_SPEED_RAD_S = 1.00
DEFAULT_SPEED_RAD_S = 0.50
CONTROL_HZ = 50.0
POLL_HZ = 25.0


class SO101Controller:
    """Thread-safe SO-101 controller with smooth cosine interpolation and safe parking."""

    def __init__(
        self,
        kinematics: SO101Kinematics,
        port: str = "/dev/ttyACM0",
        calibration_path: str | Path = Path(__file__).resolve().parents[1] / "config/left.json",
        sim: bool = False,
        default_speed_rad_s: float = DEFAULT_SPEED_RAD_S,
    ) -> None:
        self.kin = kinematics
        self.port = port
        self.calibration_path = Path(calibration_path).expanduser()
        self.sim = sim
        self.default_speed_rad_s = min(MAX_SPEED_RAD_S, max(0.10, float(default_speed_rad_s)))

        self._bus = None
        self._io_lock = threading.RLock()
        self._motion_lock = threading.Lock()
        self._stop_event = threading.Event()
        self._cancel_motion = threading.Event()
        self._poll_thread: Optional[threading.Thread] = None

        self.torque_enabled = False
        self.is_moving = False
        self.status_message = "Initializing..."
        self.last_error: Optional[str] = None
        self.last_target_xyz_world: Optional[Tuple[float, float, float]] = None

        # Current state (arm joints in rad, gripper in 0..100% + rad)
        self._q_rad: Dict[str, float] = {j: 0.0 for j in ALL_JOINTS}
        self._gripper_pct: float = 25.0
        self._q_rad["gripper"] = self.kin.gripper_pct_to_rad(self._gripper_pct)
        self._rest_pose_rad: Dict[str, float] = dict(self._q_rad)
        self._rest_gripper_pct: float = self._gripper_pct

    def _build_fixed_rest_pose_rad(self) -> Dict[str, float]:
        pose: Dict[str, float] = {}
        for j in ARM_JOINTS:
            rad = math.radians(FIXED_REST_POSE_DEG[j])
            lo, hi = self.kin.calibrated_limits.get(j, (-math.pi, math.pi))
            margin = math.radians(1.0)
            pose[j] = max(lo + margin, min(hi - margin, rad))
        pose["gripper"] = self.kin.gripper_pct_to_rad(FIXED_REST_GRIPPER_PCT)
        return pose

    def connect(self) -> None:
        self._rest_pose_rad = self._build_fixed_rest_pose_rad()
        self._rest_gripper_pct = FIXED_REST_GRIPPER_PCT
        if self.sim:
            # Start in a clean pre-park pose in simulation mode
            for j, deg in PRE_PARK_DEG.items():
                self._q_rad[j] = math.radians(deg)
            self._gripper_pct = 35.0
            self._q_rad["gripper"] = self.kin.gripper_pct_to_rad(self._gripper_pct)
            self.torque_enabled = True
            self.status_message = "Simulation mode ready"
            return

        if not self.calibration_path.exists():
            raise FileNotFoundError(f"Calibration file not found: {self.calibration_path}")

        from lerobot.motors import Motor, MotorCalibration, MotorNormMode
        from lerobot.motors.feetech import FeetechMotorsBus, OperatingMode

        with open(self.calibration_path, "r", encoding="utf-8") as f:
            raw_cal = json.load(f)

        calibration = {
            name: MotorCalibration(
                id=int(cfg["id"]),
                drive_mode=int(cfg["drive_mode"]),
                homing_offset=int(cfg["homing_offset"]),
                range_min=int(cfg["range_min"]),
                range_max=int(cfg["range_max"]),
            )
            for name, cfg in raw_cal.items()
        }

        motors = {
            "shoulder_pan": Motor(1, "sts3215", MotorNormMode.DEGREES),
            "shoulder_lift": Motor(2, "sts3215", MotorNormMode.DEGREES),
            "elbow_flex": Motor(3, "sts3215", MotorNormMode.DEGREES),
            "wrist_flex": Motor(4, "sts3215", MotorNormMode.DEGREES),
            "wrist_roll": Motor(5, "sts3215", MotorNormMode.DEGREES),
            "gripper": Motor(6, "sts3215", MotorNormMode.RANGE_0_100),
        }

        with self._io_lock:
            self._bus = FeetechMotorsBus(
                port=self.port,
                motors=motors,
                calibration=calibration,
            )
            self._bus.connect()
            # Keep torque OFF initially while configuring & recording natural rest_pose
            self._bus.disable_torque()
            self.torque_enabled = False

            for motor_name in motors:
                self._bus.write("Operating_Mode", motor_name, OperatingMode.POSITION.value)
                self._bus.write("P_Coefficient", motor_name, 16)
                self._bus.write("I_Coefficient", motor_name, 0)
                self._bus.write("D_Coefficient", motor_name, 32)
                if motor_name == "gripper":
                    self._bus.write("Max_Torque_Limit", motor_name, 500)
                    self._bus.write("Protection_Current", motor_name, 250)
                    self._bus.write("Overload_Torque", motor_name, 25)

            # Read current live pose (rest_pose stays fixed at FIXED_REST_POSE_DEG)
            self._read_hardware_state_locked()
            self.status_message = f"Connected to {self.port} (torque OFF; ready)"

        self._stop_event.clear()
        self._poll_thread = threading.Thread(target=self._poll_loop, daemon=True)
        self._poll_thread.start()

    def _read_hardware_state_locked(self) -> Dict[str, float]:
        assert self._bus is not None
        last_exc = None
        for _ in range(3):
            try:
                pos = self._bus.sync_read("Present_Position")
                for j in ARM_JOINTS:
                    self._q_rad[j] = math.radians(float(pos[j]))
                self._gripper_pct = float(pos["gripper"])
                self._q_rad["gripper"] = self.kin.gripper_pct_to_rad(self._gripper_pct)
                return dict(self._q_rad)
            except Exception as exc:
                last_exc = exc
                time.sleep(0.005)
        raise RuntimeError(f"Failed to read Present_Position: {last_exc}")

    def _write_hardware_goal_locked(self, q_rad: Dict[str, float], gripper_pct: float) -> None:
        assert self._bus is not None
        goal = {j: math.degrees(float(q_rad[j])) for j in ARM_JOINTS}
        goal["gripper"] = max(0.0, min(100.0, float(gripper_pct)))
        self._bus.sync_write("Goal_Position", goal)

    def _poll_loop(self) -> None:
        period = 1.0 / POLL_HZ
        while not self._stop_event.is_set():
            t0 = time.monotonic()
            if not self.is_moving and self._bus is not None:
                try:
                    with self._io_lock:
                        self._read_hardware_state_locked()
                except Exception as exc:
                    self.last_error = str(exc)
            dt = time.monotonic() - t0
            if dt < period:
                time.sleep(period - dt)

    def get_state(self) -> dict:
        with self._io_lock:
            q_rad = dict(self._q_rad)
            gripper_pct = float(self._gripper_pct)
        ee_arm = self.kin.ee_position(q_rad, frame=self.kin.arm_base_link)
        ee_world = self.kin.ee_position(q_rad, frame=self.kin.root_link)
        ee_cam = None
        if "camera_color_optical_frame" in self.kin._static_tf_world:
            c = self.kin.ee_position(q_rad, frame="camera_color_optical_frame")
            ee_cam = [round(float(c[0]), 4), round(float(c[1]), 4), round(float(c[2]), 4)]

        # Publish both logical names and full URDF joint names (left_* live, right_* at neutral 0)
        urdf_joints = {}
        for jname, jspec in self.kin.joints.items():
            if jspec.jtype == "revolute":
                urdf_joints[jname] = 0.0
        for j in ALL_JOINTS:
            u_name = f"{self.kin.arm_prefix}{j}"
            urdf_joints[u_name] = round(float(q_rad[j]), 5)

        return {
            "mode": "sim" if self.sim else "hardware",
            "port": self.port,
            "torque_enabled": self.torque_enabled,
            "is_moving": self.is_moving,
            "status": self.status_message,
            "last_error": self.last_error,
            "joints_rad": urdf_joints,
            "joints_deg": {j: round(math.degrees(float(q_rad[j])), 2) for j in ARM_JOINTS},
            "gripper_pct": round(gripper_pct, 1),
            "ee_xyz": [round(float(ee_arm[0]), 4), round(float(ee_arm[1]), 4), round(float(ee_arm[2]), 4)],
            "ee_xyz_world": [round(float(ee_world[0]), 4), round(float(ee_world[1]), 4), round(float(ee_world[2]), 4)],
            "ee_xyz_camera": ee_cam,
            "target_xyz_world": list(self.last_target_xyz_world) if self.last_target_xyz_world else None,
            "timestamp": time.time(),
        }

    def enable_torque(self) -> None:
        if self.sim:
            self.torque_enabled = True
            return
        with self._io_lock:
            if self._bus is None:
                return
            if not self.torque_enabled:
                # Sync Goal_Position to current Present_Position before enabling torque
                self._read_hardware_state_locked()
                self._write_hardware_goal_locked(self._q_rad, self._gripper_pct)
                self._bus.enable_torque()
                self.torque_enabled = True
                self.status_message = "Torque enabled (holding current pose)"

    def disable_torque(self) -> None:
        self.stop_motion()
        if self.sim:
            self.torque_enabled = False
            self.status_message = "Torque disabled (sim)"
            return
        with self._io_lock:
            if self._bus is not None:
                self._bus.disable_torque()
            self.torque_enabled = False
            self.status_message = "Torque disabled (free to move by hand)"

    def stop_motion(self) -> None:
        self._cancel_motion.set()

    def _move_joints_smooth(
        self,
        target_q_rad: Dict[str, float],
        target_gripper_pct: Optional[float] = None,
        speed_rad_s: Optional[float] = None,
        clamp_safe: bool = True,
    ) -> bool:
        """Cosine-interpolated joint trajectory with strict speed cap."""
        speed = min(MAX_SPEED_RAD_S, max(0.10, float(speed_rad_s or self.default_speed_rad_s)))
        goal_q = self.kin.clamp_arm_rad(target_q_rad) if clamp_safe else dict(target_q_rad)

        with self._io_lock:
            if not self.sim and self._bus is not None:
                self._read_hardware_state_locked()
            start_q = dict(self._q_rad)
            start_grip = float(self._gripper_pct)
            goal_grip = start_grip if target_gripper_pct is None else max(0.0, min(100.0, float(target_gripper_pct)))

        self.enable_torque()

        # Compute max joint delta (including gripper equivalent)
        deltas = [abs(goal_q[j] - start_q[j]) for j in ARM_JOINTS]
        max_delta_rad = max(deltas) if deltas else 0.0
        grip_delta_rad = abs(self.kin.gripper_pct_to_rad(goal_grip) - self.kin.gripper_pct_to_rad(start_grip))
        eff_delta = max(max_delta_rad, grip_delta_rad)

        if eff_delta < 1e-4:
            return True

        # Peak velocity of cosine profile 0.5*(1 - cos(pi*t/T)) is (pi/2)*(delta/T)
        # Ensure peak velocity <= speed
        duration = max(0.25, (math.pi / 2.0) * eff_delta / speed)
        steps = max(10, int(math.ceil(duration * CONTROL_HZ)))
        dt = duration / steps

        self._cancel_motion.clear()
        self.is_moving = True
        try:
            for k in range(1, steps + 1):
                if self._cancel_motion.is_set() or self._stop_event.is_set():
                    self.status_message = "Motion stopped (holding pose)"
                    return False
                t_step = time.monotonic()
                s = 0.5 * (1.0 - math.cos(math.pi * k / steps))
                q_cmd = {j: start_q[j] + s * (goal_q[j] - start_q[j]) for j in ARM_JOINTS}
                g_cmd = start_grip + s * (goal_grip - start_grip)
                q_cmd["gripper"] = self.kin.gripper_pct_to_rad(g_cmd)

                with self._io_lock:
                    if self.sim:
                        self._q_rad = dict(q_cmd)
                        self._gripper_pct = g_cmd
                    elif self._bus is not None:
                        self._write_hardware_goal_locked(q_cmd, g_cmd)
                        # Read actual position every 2nd tick (~25 Hz) so URDF reflects real motion
                        if k % 2 == 0 or k == steps:
                            try:
                                self._read_hardware_state_locked()
                            except Exception:
                                self._q_rad = dict(q_cmd)
                                self._gripper_pct = g_cmd
                        else:
                            self._q_rad = dict(q_cmd)
                            self._gripper_pct = g_cmd

                elapsed = time.monotonic() - t_step
                if elapsed < dt:
                    time.sleep(dt - elapsed)
            return True
        finally:
            self.is_moving = False

    def _is_folded(self, q_rad: Dict[str, float]) -> bool:
        return math.degrees(q_rad.get("shoulder_lift", 0.0)) < -65.0

    def move_to_pre_park(self, speed_rad_s: Optional[float] = None) -> bool:
        with self._motion_lock:
            self.status_message = "Moving to cleared pre-park pose..."
            target = {j: math.radians(deg) for j, deg in PRE_PARK_DEG.items()}
            # Keep shoulder_pan near rest_pose pan for safe unfolding
            target["shoulder_pan"] = self._rest_pose_rad.get("shoulder_pan", 0.0)
            ok = self._move_joints_smooth(target, speed_rad_s=speed_rad_s)
            if ok:
                ee = self.kin.ee_position(self._q_rad, frame=self.kin.root_link)
                self.last_target_xyz_world = (float(ee[0]), float(ee[1]), float(ee[2]))
                self.status_message = "At cleared pre-park pose"
            return ok

    def park(self, speed_rad_s: float = 0.45, disable_torque_after: bool = True) -> bool:
        """Safe two-stage park: cleared pre-park -> rest_pose -> torque OFF."""
        with self._motion_lock:
            self.last_error = None
            self.status_message = "Parking safely via pre-park pose..."
            with self._io_lock:
                if not self.sim and self._bus is not None:
                    try:
                        self._read_hardware_state_locked()
                    except Exception:
                        pass
                cur_q = dict(self._q_rad)

            # Stage 1: go to cleared pre-park if not already folded
            if not self._is_folded(cur_q):
                pre = {j: math.radians(deg) for j, deg in PRE_PARK_DEG.items()}
                pre["shoulder_pan"] = self._rest_pose_rad.get("shoulder_pan", 0.0)
                ok = self._move_joints_smooth(pre, speed_rad_s=min(speed_rad_s, 0.50))
                if not ok:
                    return False

            # Stage 2: fold smoothly down to recorded rest_pose (allow reaching rest_pose outside 5deg margin)
            ok = self._move_joints_smooth(
                self._rest_pose_rad,
                target_gripper_pct=self._rest_gripper_pct,
                speed_rad_s=min(speed_rad_s, 0.45),
                clamp_safe=False,
            )
            if disable_torque_after:
                self.disable_torque()
                self.status_message = "Parked safely (torque OFF)"
            else:
                self.status_message = "Parked at rest pose"
            return ok

    def preview_xyz(self, x: float, y: float, z: float, frame: Optional[str] = None, wrist_roll_rad: Optional[float] = None) -> IKResult:
        with self._io_lock:
            q_init = dict(self._q_rad)
        return self.kin.solve_ik((x, y, z), q_init_rad=q_init, frame=frame, wrist_roll_rad=wrist_roll_rad)

    def move_to_xyz(
        self,
        x: float,
        y: float,
        z: float,
        gripper_pct: Optional[float] = None,
        speed_rad_s: Optional[float] = None,
        frame: Optional[str] = None,
        wrist_roll_rad: Optional[float] = None,
    ) -> IKResult:
        src_frame = frame or self.kin.arm_base_link
        with self._motion_lock:
            self.last_error = None
            with self._io_lock:
                if not self.sim and self._bus is not None:
                    self._read_hardware_state_locked()
                cur_q = dict(self._q_rad)

            # If arm starts folded near rest_pose, unfold safely through pre-park first
            if self._is_folded(cur_q):
                self.status_message = "Unfolding safely via pre-park..."
                pre = {j: math.radians(deg) for j, deg in PRE_PARK_DEG.items()}
                pre["shoulder_pan"] = cur_q.get("shoulder_pan", 0.0)
                if not self._move_joints_smooth(pre, speed_rad_s=min(speed_rad_s or self.default_speed_rad_s, 0.50)):
                    p_now = self.kin.ee_position(cur_q, frame=src_frame)
                    p_w = self.kin.ee_position(cur_q, frame=self.kin.root_link)
                    return IKResult(False, cur_q, tuple(p_now), (x, y, z), tuple(p_w), src_frame, 999.0, 0, "Aborted during unfold")
                with self._io_lock:
                    cur_q = dict(self._q_rad)

            res = self.kin.solve_ik((x, y, z), q_init_rad=cur_q, frame=src_frame, wrist_roll_rad=wrist_roll_rad)
            self.last_target_xyz_world = res.target_xyz_world
            if not res.success:
                self.last_error = res.message
                self.status_message = res.message
                return res

            self.status_message = f"Moving to ({x:.3f}, {y:.3f}, {z:.3f}) [{src_frame}]..."
            ok = self._move_joints_smooth(res.q_rad, target_gripper_pct=gripper_pct, speed_rad_s=speed_rad_s)
            if ok:
                ee = self.kin.ee_position(self._q_rad, frame=src_frame)
                self.status_message = f"Reached ({ee[0]:.3f}, {ee[1]:.3f}, {ee[2]:.3f}) m [{src_frame}] (IK err {res.pos_error_m*1000:.1f} mm)"
            return res

    def set_gripper(self, gripper_pct: float, speed_rad_s: Optional[float] = None) -> bool:
        with self._motion_lock:
            with self._io_lock:
                cur_q = dict(self._q_rad)
            self.status_message = f"Setting gripper to {gripper_pct:.0f}%..."
            ok = self._move_joints_smooth(cur_q, target_gripper_pct=gripper_pct, speed_rad_s=speed_rad_s)
            if ok:
                self.status_message = f"Gripper at {self._gripper_pct:.0f}%"
            return ok

    def grasp_at_xyz(
        self,
        x: float,
        y: float,
        z: float,
        frame: Optional[str] = None,
        speed_rad_s: Optional[float] = None,
        approach_z: float = 0.06,
        lift_z: float = 0.08,
        open_pct: float = 85.0,
        close_pct: float = 18.0,
        wrist_roll_rad: Optional[float] = None,
        grasp_x_offset: float = -0.04,
        grasp_y_offset: float = 0.01,
        grasp_z_offset: float = 0.02,
    ) -> dict:
        """Safe 5-stage grasp: open gripper -> hover -> descend (+x/+y/+z offset) -> close -> lift."""
        src_frame = frame or self.kin.arm_base_link
        # Convert target to mount_plane (world: +X fwd, +Y left, +Z up) and apply fixed X/Y/Z compensation
        p_world = self.kin.transform_point((x, y, z), src_frame, self.kin.root_link)
        wx = float(p_world[0]) + float(grasp_x_offset)
        wy = float(p_world[1]) + float(grasp_y_offset)
        wz = float(p_world[2]) + float(grasp_z_offset)

        # Pre-check IK for hover, grasp, and lift before moving
        with self._io_lock:
            q0 = dict(self._q_rad)
        r_hover = self.kin.solve_ik((wx, wy, wz + approach_z), q_init_rad=q0, frame=self.kin.root_link, wrist_roll_rad=wrist_roll_rad)
        if not r_hover.success:
            return {"success": False, "message": f"悬停点不可达: {r_hover.message}"}
        r_grasp = self.kin.solve_ik((wx, wy, wz), q_init_rad=r_hover.q_rad, frame=self.kin.root_link, wrist_roll_rad=wrist_roll_rad)
        if not r_grasp.success:
            return {"success": False, "message": f"抓取点不可达: {r_grasp.message}"}
        r_lift = self.kin.solve_ik((wx, wy, wz + lift_z), q_init_rad=r_grasp.q_rad, frame=self.kin.root_link, wrist_roll_rad=wrist_roll_rad)
        if not r_lift.success:
            return {"success": False, "message": f"抬起点不可达: {r_lift.message}"}

        spd = min(MAX_SPEED_RAD_S, max(0.15, float(speed_rad_s or self.default_speed_rad_s)))
        descend_spd = min(spd, 0.35)

        # Stage 0: Open gripper FIRST before approaching the object
        self.status_message = f"正在预先张开夹爪至 {open_pct:.0f}%..."
        if not self.set_gripper(open_pct, speed_rad_s=0.70):
            return {"success": False, "message": "预张开夹爪阶段中止"}

        # Stage 1: Hover above target with gripper already open & wrist_roll aligned
        res1 = self.move_to_xyz(
            wx, wy, wz + approach_z, gripper_pct=open_pct, speed_rad_s=spd,
            frame=self.kin.root_link, wrist_roll_rad=wrist_roll_rad,
        )
        if not res1.success or self._cancel_motion.is_set():
            return {"success": False, "message": f"悬停阶段中止: {res1.message}"}

        # Stage 2: Slow vertical descent to target
        res2 = self.move_to_xyz(
            wx, wy, wz, gripper_pct=open_pct, speed_rad_s=descend_spd,
            frame=self.kin.root_link, wrist_roll_rad=wrist_roll_rad,
        )
        if not res2.success or self._cancel_motion.is_set():
            return {"success": False, "message": f"下探阶段中止: {res2.message}"}

        # Stage 3: Close gripper smoothly to adaptive width
        if not self.set_gripper(close_pct, speed_rad_s=0.60):
            return {"success": False, "message": "夹爪闭合阶段中止"}
        time.sleep(0.15)

        # Stage 4: Lift vertically
        res4 = self.move_to_xyz(
            wx, wy, wz + lift_z, gripper_pct=close_pct, speed_rad_s=descend_spd,
            frame=self.kin.root_link, wrist_roll_rad=wrist_roll_rad,
        )
        if not res4.success or self._cancel_motion.is_set():
            return {"success": False, "message": f"抬起阶段中止: {res4.message}"}

        # Stage 5: Carry object smoothly to this arm's recorded drop-off pose (keeping gripper closed)
        side = "left" if self.kin.arm_prefix.startswith("left") else "right"
        drop_deg = DROP_POSE_DEG_BY_ARM.get(side)
        if drop_deg is not None:
            drop_rad = {j: math.radians(drop_deg[j]) for j in ARM_JOINTS}
            self.status_message = f"[{side}] 正在移动到放置姿态..."
            with self._motion_lock:
                ok_drop = self._move_joints_smooth(
                    drop_rad,
                    target_gripper_pct=close_pct,
                    speed_rad_s=min(spd, 0.55),
                    clamp_safe=True,
                )
            if not ok_drop or self._cancel_motion.is_set():
                return {"success": False, "message": "移动到放置姿态阶段中止"}
            time.sleep(0.15)

            # Stage 6: Open gripper to release object
            self.status_message = f"[{side}] 到达放置姿态，张开夹爪放开..."
            if not self.set_gripper(DROP_RELEASE_GRIPPER_PCT, speed_rad_s=0.70):
                return {"success": False, "message": "放开夹爪阶段中止"}
            time.sleep(0.25)

            # Stage 7: Safely return via pre-park to fixed natural folded pose & disable torque
            self.status_message = f"[{side}] 放开完成，正在回归自然折叠姿态..."
            if not self.park(speed_rad_s=0.50, disable_torque_after=True):
                return {"success": False, "message": "回归折叠姿态阶段中止"}

        return {
            "success": True,
            "target_xyz_world": [round(wx, 4), round(wy, 4), round(wz, 4)],
            "grasp_error_mm": round(r_grasp.pos_error_m * 1000.0, 2),
            "message": f"抓取→放置→松爪→归位完成 (含偏移 X{grasp_x_offset*100:+.1f} Y{grasp_y_offset*100:+.1f} Z{grasp_z_offset*100:+.1f}cm, {side}臂已回归自然折叠位)",
        }

    def close(self) -> None:
        self._stop_event.set()
        if not self.sim and self._bus is not None:
            try:
                if self.torque_enabled:
                    # Clear stop event temporarily for smooth parking
                    self._stop_event.clear()
                    self.park(speed_rad_s=0.45, disable_torque_after=True)
                    self._stop_event.set()
                else:
                    with self._io_lock:
                        self._bus.disable_torque()
            except Exception as exc:
                self.last_error = f"Park error during close: {exc}"
            finally:
                with self._io_lock:
                    try:
                        self._bus.disconnect(disable_torque=True)
                    except Exception:
                        pass
                    self._bus = None


class DualSO101Manager:
    """Manages both Left (/dev/ttyACM0) and Right (/dev/ttyACM1) SO-101 arms in one scene."""

    def __init__(
        self,
        urdf_path: str | Path,
        left_port: str = "/dev/ttyACM0",
        left_calib: str | Path = Path(__file__).resolve().parents[1] / "config/left.json",
        right_port: Optional[str] = "/dev/ttyACM1",
        right_calib: str | Path = Path(__file__).resolve().parents[1] / "config/right.json",
        sim: bool = False,
        default_speed_rad_s: float = DEFAULT_SPEED_RAD_S,
    ) -> None:
        self.sim = sim
        self.kin_left = SO101Kinematics(urdf_path=urdf_path, calibration_path=Path(left_calib).expanduser(), arm_prefix="left_")
        self.kin_right = SO101Kinematics(urdf_path=urdf_path, calibration_path=Path(right_calib).expanduser(), arm_prefix="right_")
        self.kin = self.kin_left  # shared scene / static TF reference

        self.arms: Dict[str, SO101Controller] = {
            "left": SO101Controller(
                kinematics=self.kin_left,
                port=left_port,
                calibration_path=left_calib,
                sim=sim,
                default_speed_rad_s=default_speed_rad_s,
            ),
            "right": SO101Controller(
                kinematics=self.kin_right,
                port=right_port or "/dev/ttyACM1",
                calibration_path=right_calib,
                sim=sim or (right_port is None),
                default_speed_rad_s=default_speed_rad_s,
            ),
        }
        self.connected: Dict[str, bool] = {"left": False, "right": False}
        self.connect_errors: Dict[str, Optional[str]] = {"left": None, "right": None}

    def connect(self) -> None:
        for side, ctrl in self.arms.items():
            try:
                ctrl.connect()
                self.connected[side] = True
                self.connect_errors[side] = None
            except Exception as exc:
                self.connected[side] = False
                self.connect_errors[side] = str(exc)
                ctrl.status_message = f"{side} arm offline: {exc}"
        if not any(self.connected.values()):
            raise RuntimeError(f"Both arms failed to connect: {self.connect_errors}")

    def get_arm(self, side: str) -> SO101Controller:
        key = (side or "left").lower()
        if key not in self.arms:
            raise ValueError(f"Unknown arm '{side}'; expected 'left' or 'right'")
        return self.arms[key]

    def _resolve_frame(self, side: str, frame: Optional[str]) -> str:
        ctrl = self.get_arm(side)
        if not frame or frame == "arm_base":
            return ctrl.kin.arm_base_link
        return frame

    def get_state(self) -> dict:
        left_st = self.arms["left"].get_state()
        right_st = self.arms["right"].get_state()

        # Merge live joint angles from both arms into one URDF joint map
        merged_joints: Dict[str, float] = {}
        for j in ALL_JOINTS:
            merged_joints[f"left_{j}"] = left_st["joints_rad"].get(f"left_{j}", 0.0)
            merged_joints[f"right_{j}"] = right_st["joints_rad"].get(f"right_{j}", 0.0)

        left_st["connected"] = self.connected["left"]
        left_st["connect_error"] = self.connect_errors["left"]
        right_st["connected"] = self.connected["right"]
        right_st["connect_error"] = self.connect_errors["right"]

        return {
            "mode": "sim" if self.sim else "hardware",
            "joints_rad": merged_joints,
            "arms": {
                "left": left_st,
                "right": right_st,
            },
            # Backward-compatible top-level aliases (left arm)
            "port": left_st["port"],
            "torque_enabled": left_st["torque_enabled"] or right_st["torque_enabled"],
            "status": f"L: {left_st['status']} | R: {right_st['status']}",
            "timestamp": time.time(),
        }

    def preview_xyz(self, x: float, y: float, z: float, frame: Optional[str] = None, arm: str = "left", wrist_roll_rad: Optional[float] = None) -> IKResult:
        ctrl = self.get_arm(arm)
        return ctrl.preview_xyz(x, y, z, frame=self._resolve_frame(arm, frame), wrist_roll_rad=wrist_roll_rad)

    def move_to_xyz(
        self,
        x: float,
        y: float,
        z: float,
        gripper_pct: Optional[float] = None,
        speed_rad_s: Optional[float] = None,
        frame: Optional[str] = None,
        wrist_roll_rad: Optional[float] = None,
        arm: str = "left",
    ) -> IKResult:
        ctrl = self.get_arm(arm)
        return ctrl.move_to_xyz(
            x,
            y,
            z,
            gripper_pct=gripper_pct,
            speed_rad_s=speed_rad_s,
            frame=self._resolve_frame(arm, frame),
            wrist_roll_rad=wrist_roll_rad,
        )

    def set_gripper(self, gripper_pct: float, speed_rad_s: Optional[float] = None, arm: str = "left") -> bool:
        return self.get_arm(arm).set_gripper(gripper_pct, speed_rad_s=speed_rad_s)

    def grasp_at_xyz(
        self,
        x: float,
        y: float,
        z: float,
        frame: Optional[str] = None,
        speed_rad_s: Optional[float] = None,
        approach_z: float = 0.06,
        lift_z: float = 0.08,
        open_pct: float = 85.0,
        close_pct: float = 18.0,
        wrist_roll_rad: Optional[float] = None,
        grasp_x_offset: float = -0.04,
        grasp_y_offset: Optional[float] = None,
        grasp_z_offset: Optional[float] = None,
        arm: str = "left",
    ) -> dict:
        ctrl = self.get_arm(arm)
        y_off = DEFAULT_GRASP_Y_OFFSET_BY_ARM.get(arm.lower(), 0.01) if grasp_y_offset is None else float(grasp_y_offset)
        z_off = DEFAULT_GRASP_Z_OFFSET_BY_ARM.get(arm.lower(), 0.02) if grasp_z_offset is None else float(grasp_z_offset)
        return ctrl.grasp_at_xyz(
            x,
            y,
            z,
            frame=self._resolve_frame(arm, frame),
            speed_rad_s=speed_rad_s,
            approach_z=approach_z,
            lift_z=lift_z,
            open_pct=open_pct,
            close_pct=close_pct,
            wrist_roll_rad=wrist_roll_rad,
            grasp_x_offset=grasp_x_offset,
            grasp_y_offset=y_off,
            grasp_z_offset=z_off,
        )

    def move_to_pre_park(self, speed_rad_s: Optional[float] = None, arm: str = "left") -> bool:
        if arm == "both":
            results = []
            threads = []
            for side in ("left", "right"):
                if self.connected[side]:
                    t = threading.Thread(target=lambda s=side: results.append(self.arms[s].move_to_pre_park(speed_rad_s=speed_rad_s)))
                    t.start()
                    threads.append(t)
            for t in threads:
                t.join()
            return all(results) if results else False
        return self.get_arm(arm).move_to_pre_park(speed_rad_s=speed_rad_s)

    def park(self, speed_rad_s: float = 0.45, disable_torque_after: bool = True, arm: str = "both") -> bool:
        sides = ("left", "right") if arm == "both" else (arm,)
        results = []
        threads = []
        for side in sides:
            if side in self.arms and self.connected[side]:
                t = threading.Thread(
                    target=lambda s=side: results.append(
                        self.arms[s].park(speed_rad_s=speed_rad_s, disable_torque_after=disable_torque_after)
                    )
                )
                t.start()
                threads.append(t)
        for t in threads:
            t.join()
        return all(results) if results else False

    def stop_motion(self, arm: str = "both") -> None:
        sides = ("left", "right") if arm == "both" else (arm,)
        for side in sides:
            if side in self.arms:
                self.arms[side].stop_motion()

    def disable_torque(self, arm: str = "both") -> None:
        sides = ("left", "right") if arm == "both" else (arm,)
        for side in sides:
            if side in self.arms and self.connected[side]:
                self.arms[side].disable_torque()

    def close(self) -> None:
        threads = []
        for side, ctrl in self.arms.items():
            if self.connected[side]:
                t = threading.Thread(target=ctrl.close)
                t.start()
                threads.append(t)
        for t in threads:
            t.join()
