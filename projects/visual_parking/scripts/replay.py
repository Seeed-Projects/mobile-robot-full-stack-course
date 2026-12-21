"""Compute a preview from saved BEV corners and read a separate supervised run."""
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src/automatic_parking"))
from automatic_parking.partial_slot import reverse_preview


def preview(recorded):
    back = np.asarray(recorded["back_corners_px"])
    edge = back[1] - back[0]
    mouth = np.asarray(recorded["slot_corners_px"])[[0, 3]].mean(axis=0)
    normal = np.array([-edge[1], edge[0]])
    candidate = dict(recorded, corners_px=recorded["back_corners_px"],
                     mouth_side=1 if normal @ (mouth - back.mean(axis=0)) > 0 else -1)
    return reverse_preview(candidate, recorded["depth_assumed_m"], .49, .49,
                           measured_width_m=recorded["width_nominal_m"])


def main():
    recorded = json.loads((ROOT / "dashboard/replay/slot.json").read_text())["parking_preview"]
    plan = preview(recorded)
    print("A. Offline BEV preview (assumed depth, no commands)")
    for key in ("status", "width_nominal_m", "depth_assumed_m", "scene_clearance"):
        print(f"{key} = {plan[key]}")
    print("\nB. Separate supervised field run")
    log = json.loads((ROOT / "examples/supervised-stop.json").read_text())
    for e in log["events"]:
        print(e["time"], e["phase"], e["message"])
    print(f"result = {log['result']}, verified = {log['verified']}")


if __name__ == "__main__":
    if len(sys.argv) > 1:
        sys.exit("No arguments expected. This is an offline example.")
    main()
