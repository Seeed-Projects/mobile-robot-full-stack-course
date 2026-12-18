"""Metric perception and conservative point-cloud clearance checks."""
from dataclasses import dataclass
from math import atan2, cos, hypot, pi, sin

import cv2
import numpy as np


@dataclass(frozen=True)
class Slot:
    entrance: tuple
    end: tuple
    width: float

    @property
    def yaw(self):
        return atan2(self.end[1] - self.entrance[1], self.end[0] - self.entrance[0])

    @property
    def length(self):
        return hypot(self.end[0] - self.entrance[0], self.end[1] - self.entrance[1])

    def at(self, longitudinal, lateral=0.0):
        c, s = cos(self.yaw), sin(self.yaw)
        return (self.entrance[0] + longitudinal*c - lateral*s,
                self.entrance[1] + longitudinal*s + lateral*c)

    @property
    def corners(self):
        return [self.at(a, b) for a, b in (
            (0, -self.width/2), (self.length, -self.width/2),
            (self.length, self.width/2), (0, self.width/2),
        )]


def detect_slots(image, mask, view_m, width_range, length_range, limit=6):
    """Fit two parallel, bright side markings with a visibly marked closed end.

    The closed end disambiguates which end is the entrance. The metric result
    is only used with a validated ground projection and valid-pixel mask.
    """
    if image.shape[:2] != mask.shape or mask.shape[0] != mask.shape[1]:
        raise ValueError("expected a square BEV with a matching mask")
    scale = mask.shape[0] / view_m
    center = mask.shape[0] / 2
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    white = np.uint8((gray > 155) & (mask != 0)) * 255
    edges = cv2.Canny(white, 45, 135)
    lines = cv2.HoughLinesP(edges, 1, pi/180, 27,
                           minLineLength=max(20, int(length_range[0]*scale*0.70)),
                           maxLineGap=max(6, int(scale*0.09)))
    if lines is None:
        return []
    segments = lines.reshape(-1, 2, 2).astype(float)
    lengths = np.linalg.norm(segments[:, 1] - segments[:, 0], axis=1)
    ranked = np.argsort(lengths)[-48:][::-1]
    padded = cv2.dilate(white, np.ones((5, 5), np.uint8))

    def closure(a, b):
        indices = np.rint(np.linspace(a, b, 40))[4:-4].astype(int)
        x = np.clip(indices[:, 0], 0, mask.shape[1] - 1)
        y = np.clip(indices[:, 1], 0, mask.shape[0] - 1)
        return float(np.count_nonzero(padded[y, x])) / len(x)

    def to_ground(p):
        return ((center - p[1])/scale, (center - p[0])/scale)

    found = []
    for ii, i in enumerate(ranked):
        a = segments[i]
        axis = (a[1] - a[0]) / lengths[i]
        across = np.array([-axis[1], axis[0]])
        for j in ranked[ii+1:]:
            b = segments[j]
            direction = (b[1] - b[0]) / lengths[j]
            if abs(float(direction @ axis)) < 0.985:
                continue
            along = (b - a[0]) @ axis
            across_endpoints = (b - a[0]) @ across
            offset = float(across_endpoints.mean())
            width = abs(offset) / scale
            if not width_range[0] <= width <= width_range[1]:
                continue
            if abs(across_endpoints[1] - across_endpoints[0]) > 0.09*scale:
                continue
            lo, hi = max(0, min(along)), min(lengths[i], max(along))
            if not length_range[0] <= (hi-lo)/scale <= length_range[1]:
                continue
            low = a[0] + lo*axis
            high = a[0] + hi*axis
            near = closure(low, low+offset*across)
            far = closure(high, high+offset*across)
            if max(near, far) < 0.65 or min(near, far) > 0.40:
                continue
            mouth, back = (high, low) if near > far else (low, high)
            slot = Slot(to_ground(mouth+offset*across/2), to_ground(back+offset*across/2), width)
            if any(hypot(slot.entrance[0]-s.entrance[0], slot.entrance[1]-s.entrance[1]) < 0.13
                   and hypot(slot.end[0]-s.end[0], slot.end[1]-s.end[1]) < 0.13 for s in found):
                continue
            found.append(slot)
            if len(found) >= limit:
                return found
    return found


def wrap(angle):
    return (angle + pi) % (2*pi) - pi


def rectangular_samples(center, yaw, length, width, step):
    x = np.linspace(-length/2, length/2, max(2, int(np.ceil(length/step))+1))
    y = np.linspace(-width/2, width/2, max(2, int(np.ceil(width/step))+1))
    local = np.stack(np.meshgrid(x, y), axis=-1).reshape(-1, 2)
    c, s = cos(yaw), sin(yaw)
    return local @ np.array([[c, s], [-s, c]]) + center


class EvidenceGrid:
    """A cell is free only when that cell has an actual ground return."""
    def __init__(self, xyz, cell, ground_tolerance, obstacle_low, obstacle_high):
        self.cell = cell
        self.free, self.obstacles = set(), set()
        cloud = np.asarray(xyz, dtype=float).reshape(-1, 3)
        cloud = cloud[np.isfinite(cloud).all(axis=1)]
        cells = np.floor(cloud[:, :2] / cell).astype(int)
        z = cloud[:, 2]
        self.free.update(map(tuple, cells[np.abs(z) <= ground_tolerance]))
        self.obstacles.update(map(tuple, cells[(z >= obstacle_low) & (z <= obstacle_high)]))

    def classify(self, region):
        cells = set(map(tuple, np.floor(np.asarray(region) / self.cell).astype(int)))
        if cells & self.obstacles:
            return "occupied"
        if cells and cells <= self.free:
            return "free"
        return "unknown"


def parking_path(slot, start, body_length, body_width, clearance, step):
    """Stop-turn-drive-turn-then-reverse trajectory for a differential base."""
    if min(body_length, body_width, clearance, step) <= 0:
        raise ValueError("vehicle geometry and clearance must be positive")
    if slot.width < body_width+2*clearance or slot.length < body_length+2*clearance:
        return []
    align = slot.at(-(body_length/2+clearance))
    terminal = slot.at(slot.length-body_length/2-clearance)
    facing = wrap(slot.yaw+pi)
    distance = hypot(align[0]-start[0], align[1]-start[1])
    travel = atan2(align[1]-start[1], align[0]-start[0]) if distance > step else start[2]
    route = [(start[0], start[1], start[2], "start")]

    def turn(target, stage):
        x, y, a, _ = route[-1]
        delta = wrap(target-a)
        # Distance swept by the farthest corner bounds angular sampling.
        radius = hypot(body_width/2+clearance, body_length/2+clearance)
        count = max(1, int(np.ceil(abs(delta)*radius/step)))
        for ratio in np.linspace(0, 1, count+1)[1:]:
            route.append((x, y, wrap(a+ratio*delta), stage))

    def drive(target, stage):
        x, y, a, _ = route[-1]
        count = max(1, int(np.ceil(hypot(target[0]-x, target[1]-y)/step)))
        for ratio in np.linspace(0, 1, count+1)[1:]:
            route.append((x+ratio*(target[0]-x), y+ratio*(target[1]-y), a, stage))

    turn(travel, "approach_turn")
    drive(align, "approach")
    turn(facing, "align")
    drive(terminal, "reverse")
    return route


def swept_state(grid, route, length, width, clearance):
    if not route:
        return "unknown"
    samples = np.concatenate([
        rectangular_samples((x, y), a, length+2*clearance, width+2*clearance, grid.cell/2)
        for x, y, a, _ in route
    ])
    return grid.classify(samples)
