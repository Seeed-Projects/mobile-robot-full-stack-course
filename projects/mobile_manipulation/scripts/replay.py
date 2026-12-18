"""Replay synthetic detections through the real approach loop and URDF IK."""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from app import DEFAULT_URDF, run_mobile_grasp
from chassis_client import ChassisClient
from kinematics import SO101Kinematics


class RecordedDetections:
    """Inputs begin after RGB-D deprojection. No camera or weights are opened."""

    def __init__(self, frames):
        self.frames = iter(frames)
        self.models = {arm: SO101Kinematics(DEFAULT_URDF, arm_prefix=arm + "_")
                       for arm in ("left", "right")}
        self.steps = []

    def detect(self, cam, mgr):
        frame = next(self.frames, None)
        if frame is None:
            return {"detections": []}
        arm = "left" if frame["u_norm"] <= 0.5 else "right"
        xyz = frame["world_xyz"]
        ik = self.models[arm].solve_ik(xyz, frame="mount_plane", wrist_roll_rad=0.)
        self.steps.append({"xyz_m": xyz, "arm": arm, "reachable": bool(ik.success),
                           "error_mm": round(float(ik.pos_error_m) * 1000, 2)})
        return {"detections": [dict(frame, assigned_arm=arm, reachable=ik.success,
                                    depth_m=xyz[0], confidence=1., open_pct=85.,
                                    close_pct=25., wrist_roll_rad=0.)]}


class PreviewOnly:
    def grasp_at_xyz(self, x, y, z, **kwargs):
        # The loop reached the hand-off. Never send a grasp command.
        return {"success": True, "stage": "grasp_preview", "target_m": [x, y, z]}


def replay(frames):
    detector = RecordedDetections(frames)
    chassis = ChassisClient(sim=True)
    result = run_mobile_grasp(PreviewOnly(), None, detector, chassis, target_class="banana")
    return {"observations": detector.steps, "sim_x_m": round(chassis.get_raw_state()["wheel_odometry"]["x"], 3),
            "result": result}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sample", nargs="?", type=Path, default=ROOT / "examples/approach.json")
    report = replay(json.loads(parser.parse_args().sample.read_text()))
    print(json.dumps(report, indent=2, ensure_ascii=False))
    sys.exit(0 if report["result"]["success"] else 1)
