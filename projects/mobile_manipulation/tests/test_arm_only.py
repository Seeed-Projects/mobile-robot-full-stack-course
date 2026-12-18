import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from arm_only import preview


def test_corrected_grasp_target():
    steps = list(preview(0.18, 0.14, 0.05))
    assert [stage for stage, _, _ in steps] == ["hover", "grasp", "lift"]
    assert [xyz[2] for _, xyz, _ in steps] == pytest.approx([0.11, 0.05, 0.13])
    assert all(result.success for _, _, result in steps)


def test_out_of_reach_stops_before_descent():
    steps = list(preview(0.90, 0.14, 0.05))
    assert len(steps) == 1
    stage, _, result = steps[0]
    assert stage == "hover" and not result.success


def test_invalid_input():
    with pytest.raises(ValueError, match="finite"):
        list(preview(float("nan"), 0.14, 0.05))
