import json
import sys
from pathlib import Path
from unittest.mock import patch

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from replay import ChassisClient, replay

SAMPLE = json.loads((ROOT / "examples/approach.json").read_text())


@pytest.fixture(autouse=True)
def offline(monkeypatch):
    monkeypatch.setattr("time.sleep", lambda _: None)
    monkeypatch.setattr("chassis_client.HTTP.open", lambda *args, **kwargs: pytest.fail("Network access"))


def test_approach_and_remeasure():
    report = replay(SAMPLE)
    assert [d["reachable"] for d in report["observations"]] == [False, True]
    assert report["sim_x_m"] == .33
    assert report["result"]["stage"] == "grasp_preview"


@pytest.mark.parametrize("frames", [[], SAMPLE[:1], [SAMPLE[0]] * 4])
def test_missing_or_still_unreachable(frames):
    assert not replay(frames)["result"]["success"]


def test_latched_estop_does_not_reset_or_move():
    client = ChassisClient()
    state = {"can_state": "up", "drive": {"emergency_stop": True}}
    with patch.object(client, "get_raw_state", return_value=state), \
            patch.object(client, "_call", return_value={"token": "test"}) as call:
        with pytest.raises(RuntimeError, match="急停"):
            client.acquire()
        assert client._token is None
        assert {c.args[0] for c in call.call_args_list} <= {
            "control/acquire", "control/heartbeat", "drive/stop", "control/release"}


def test_expired_selection_never_picks_another_object():
    from unittest.mock import Mock
    from app import run_mobile_grasp

    detector = Mock()
    detector.get_last_detections.return_value = [{"id": 2, "class_name": "banana"}]
    chassis, manager = Mock(), Mock()
    result = run_mobile_grasp(manager, None, detector, chassis, det_id=1)
    assert not result["success"]
    detector.detect.assert_not_called()
    assert not chassis.mock_calls and not manager.mock_calls


def test_stale_wheels_stop_approach():
    client = ChassisClient(sim=True)
    state = client.get_raw_state()
    state["wheel_odometry"]["fresh"] = False
    with patch.object(client, "get_raw_state", return_value=state), pytest.raises(RuntimeError, match="过期"):
        client.move_distance(.33)
    assert client.get_raw_state()["wheel_odometry"]["x"] == 0.
