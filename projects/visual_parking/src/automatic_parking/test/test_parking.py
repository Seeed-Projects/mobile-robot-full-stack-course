import math

import cv2
import numpy as np
import pytest

from automatic_parking.parking_math import (
    EvidenceGrid, Slot, detect_slots, parking_path, swept_state, wrap,
)
from automatic_parking.controller import Tracker, pose_is_inside
from automatic_parking.session import local_http, same_verified_session


def bay(closed=True):
    image = np.zeros((600, 600, 3), np.uint8)
    for x in (210, 340):
        cv2.line(image, (x, 70), (x, 255), (230, 230, 230), 6)
    if closed:
        cv2.line(image, (210, 70), (340, 70), (230, 230, 230), 6)
    return image


def test_detect_labeled_entrance():
    mask = np.full((600, 600), 255, np.uint8)
    slots = detect_slots(bay(), mask, 4, (0.55, 1.40), (0.65, 2.15))
    assert len(slots) == 1
    assert slots[0].width == pytest.approx(130/150, abs=0.06)
    assert slots[0].length == pytest.approx(185/150, abs=0.10)
    assert abs(slots[0].yaw) < 0.10


def test_unknown_mask_or_ambiguous_entrance():
    valid = np.full((600, 600), 255, np.uint8)
    assert detect_slots(bay(False), valid, 4, (0.55, 1.40), (0.65, 2.15)) == []
    assert detect_slots(bay(), np.zeros_like(valid), 4, (0.55, 1.40), (0.65, 2.15)) == []


def test_occupancy_requires_positive_ground_evidence():
    region = [(0.02, 0.02), (0.12, 0.02)]
    assert EvidenceGrid([(0.02, 0.02, 0)], .1, .035, .036, .65).classify(region) == "unknown"
    returns = [(0.02, 0.02, 0), (0.12, 0.02, 0)]
    assert EvidenceGrid(returns, .1, .035, .036, .65).classify(region) == "free"
    assert EvidenceGrid(returns+[(0.12, 0.02, .18)], .1, .035, .036, .65).classify(region) == "occupied"


def test_differential_path_can_reverse_into_bay():
    slot = Slot((0.3, 0), (1.55, 0), .88)
    route = parking_path(slot, (0., -.4, 0.), .49, .49, .06, .025)
    assert route[-1][3] == "reverse"
    assert route[-1][0] > route[-2][0]
    assert abs(wrap(route[-1][2] - math.pi)) < 0.001
    assert pose_is_inside(slot, route[-1][:3], .49, .49, .1)
    assert parking_path(Slot((0.3, 0), (1.55, 0), .4), (0, 0, 0), .49, .49, .06, .025) == []


def test_swept_body_detects_obstacle():
    route = parking_path(Slot((.3, 0), (1.55, 0), .88), (0, -.4, 0), .49, .49, .06, .025)
    assert swept_state(EvidenceGrid([], .055, .035, .036, .65), route, .49, .49, .06) == "unknown"
    grid = EvidenceGrid([(1.2, .14, .18)], .055, .035, .036, .65)
    assert swept_state(grid, route, .49, .49, .06) == "occupied"


def test_reverse_tracking_and_end_pose_confirmation():
    tracker = Tracker([(0, 0, math.pi, "start"), (1, 0, math.pi, "reverse")])
    linear, angular, stage = tracker.update((0, 0, math.pi))
    assert linear < 0 and abs(angular) < .01 and stage == "reverse"
    assert tracker.update((1, 0, math.pi)) == (0, 0, "reverse")
    assert tracker.update((1, 0, math.pi)) == (0, 0, "verify")
    assert not pose_is_inside(Slot((.3, 0), (1.55, 0), .88), (1, 0, 0), .49, .49, .11)


@pytest.mark.parametrize("url", ["http://192.168.0.2:8765", "https://127.0.0.1:8765",
                                "http://127.0.0.1:8765/api/state"])
def test_http_input_is_loopback_origin(url):
    with pytest.raises(ValueError):
        local_http(url)


def test_workbench_gate_blocks_unaccepted_missing_and_changed_session():
    cameras = {role: {"online": True, "age": 0.02, "serial": 4}
               for role in ("front_left", "front_right", "rear_left", "rear_right")}
    before = {"id": "session", "revision": 405, "accepted": True, "layout": {}, "cameras": cameras}
    assert same_verified_session(before, dict(before), .3)
    assert not same_verified_session(before, dict(before, accepted=False), .3)
    assert not same_verified_session(before, dict(before, revision=406), .3)
    assert not same_verified_session(before, dict(before, cameras={}), .3)
