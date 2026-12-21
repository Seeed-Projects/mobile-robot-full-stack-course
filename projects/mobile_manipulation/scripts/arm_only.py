"""Lesson 9.1. Check a corrected left-gripper target without any device I/O."""
import argparse
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from kinematics import SO101Kinematics
from robot_controller import PRE_PARK_DEG


def preview(x, y, z):
    """Yield successive IK checks in mount_plane metres, stopping on failure."""
    if not all(math.isfinite(v) for v in (x, y, z)):
        raise ValueError("Coordinates must be finite")
    model = SO101Kinematics(ROOT / "models/dual_so101_gemini2_20mm.urdf",
                            arm_prefix="left_")
    seed = {joint: math.radians(deg) for joint, deg in PRE_PARK_DEG.items()}
    for stage, height in (("hover", z + 0.06), ("grasp", z), ("lift", z + 0.08)):
        xyz = (x, y, height)
        result = model.solve_ik(xyz, frame="mount_plane", q_init_rad=seed,
                                wrist_roll_rad=0.0)
        yield stage, xyz, result
        if not result.success:
            return
        seed = result.q_rad


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--xyz", type=float, nargs=3, metavar=("X", "Y", "Z"),
                        default=(0.18, 0.14, 0.05), help="mount_plane coordinates in metres")
    args = parser.parse_args()
    if not all(map(math.isfinite, args.xyz)):
        parser.error("Coordinates must be finite")
    for stage, xyz, result in preview(*args.xyz):
        status = "OK" if result.success else "UNREACHABLE"
        print(f"{stage:5}  ({xyz[0]:.3f}, {xyz[1]:.3f}, {xyz[2]:.3f}) m  "
              f"{status}  error={1000 * result.pos_error_m:.2f} mm")
        if not result.success:
            return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
