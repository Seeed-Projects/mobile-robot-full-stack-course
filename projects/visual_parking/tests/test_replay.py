import json

from scripts.replay import ROOT, preview


def test_saved_preview_is_not_a_verified_maneuver():
    data = json.loads((ROOT / "dashboard/replay/slot.json").read_text())
    plan = preview(data["parking_preview"])
    assert plan["status"] == "ready"
    assert plan["scene_clearance"] == "unverified"
    assert plan["width_nominal_m"] == .647


def test_field_log_preserves_both_pauses_and_stop():
    data = json.loads((ROOT / "examples/supervised-stop.json").read_text())
    assert [e["phase"] for e in data["events"]][-4:] == ["paused", "reverse", "paused", "stopped"]
    assert data["verified"] is False
