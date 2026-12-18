import math

import pytest

from automatic_parking.parking_math import wrap
from automatic_parking.partial_slot import parse_parking_heading


@pytest.mark.parametrize('angle', [0.0034567890123456784, -0.0034567890123456784,
                                   3.4567890123456786e-06, -3.4567890123456786e-06,
                                   math.pi, -math.pi, 0.0])
def test_ground_plan_heading_round_trips(angle):
    relative_yaw = wrap(angle)
    assert parse_parking_heading('yaw:' + str(relative_yaw)) == relative_yaw


@pytest.mark.parametrize('choice', ['yaw:nan', 'yaw:inf', 'yaw:-inf', 'yaw:3.1416',
                                    'yaw:' + '0' * 40, 'yaw:--1', 'yaw:', 'forward'])
def test_reject_invalid_plan_heading(choice):
    with pytest.raises(ValueError):
        parse_parking_heading(choice)
