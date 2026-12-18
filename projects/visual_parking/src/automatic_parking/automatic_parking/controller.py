"""Pose-based differential-drive tracking for isolated replay."""
from math import atan2, cos, hypot, sin

from .parking_math import wrap


class Tracker:
    def __init__(self, route, position_tolerance=0.035, angle_tolerance=0.08):
        self.route = route
        self.pos_tol = position_tolerance
        self.yaw_tol = angle_tolerance
        # The trajectory is dense for collision checking. Track each phase end.
        self.targets = [p for i, p in enumerate(route[1:], 1)
                        if i+1 == len(route) or route[i+1][3] != p[3]]
        self.index = 0

    @staticmethod
    def limit(v, cap):
        return min(cap, max(-cap, v))

    def update(self, pose):
        if self.index >= len(self.targets):
            return (0.0, 0.0, "verify")
        x, y, yaw, stage = self.targets[self.index]
        dx, dy = x-pose[0], y-pose[1]
        distance = hypot(dx, dy)
        angle = wrap(yaw-pose[2])
        turn = stage in ("align", "approach_turn")
        if ((turn and abs(angle) <= self.yaw_tol) or
                (not turn and distance <= self.pos_tol)):
            self.index += 1
            return (0.0, 0.0, stage)
        if turn:
            return (0.0, self.limit(1.4*angle, 0.27), stage)
        reverse = stage == "reverse"
        tangent = atan2(dy, dx)
        heading_error = wrap(tangent + (3.141592653589793 if reverse else 0.0)-pose[2])
        angular = self.limit(1.5*heading_error, 0.22)
        if abs(heading_error) > 0.40:
            return (0.0, angular, stage)
        velocity = min(0.055 if reverse else 0.07, 0.65*distance)*max(0.0, cos(heading_error))
        return (-velocity if reverse else velocity, angular, stage)


def pose_is_inside(slot, pose, body_length, body_width, angle_tolerance):
    if abs(wrap(slot.yaw+3.141592653589793-pose[2])) > angle_tolerance:
        return False
    return footprint_is_inside(slot,pose,body_length,body_width)


def footprint_is_inside(slot, pose, body_length, body_width):
    from .parking_math import rectangular_samples
    c, s = cos(slot.yaw), sin(slot.yaw)
    for x, y in rectangular_samples(pose[:2], pose[2], body_length, body_width,
                                    max(body_length, body_width)):
        dx, dy = x-slot.entrance[0], y-slot.entrance[1]
        if not (0 <= dx*c+dy*s <= slot.length and abs(-dx*s+dy*c) <= slot.width/2):
            return False
    return True
