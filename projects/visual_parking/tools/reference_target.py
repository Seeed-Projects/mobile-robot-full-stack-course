"""Persistent, display-only identity for the currently visible parking bay."""
from secrets import token_hex

import numpy as np

from ground_scene import PPM, local, world


HOLD_SECONDS = .8
MAX_CORNER_DELTA_PX = 15.


def to_ground(corners, pose, origin):
    u, v = origin
    return [world(((v-y)/PPM,(u-x)/PPM),pose) for x,y in corners]


def to_image(corners, pose, origin):
    u, v = origin
    return [[u-PPM*y,v-PPM*x] for x,y in (local(p,pose) for p in corners)]


def match_corners(previous, current):
    """Map stable displayed corner indices to indices in a fresh fit."""
    previous, current = np.asarray(previous), np.asarray(current)
    assignments = [tuple((offset + direction * i) % 4 for i in range(4))
                   for direction in (1,-1) for offset in range(4)]
    costs = [float(np.max(np.linalg.norm(previous-current[list(order)],axis=1))) for order in assignments]
    best = int(np.argmin(costs))
    return assignments[best] if costs[best] <= MAX_CORNER_DELTA_PX else None


class ReferenceTarget:
    def __init__(self):
        self.target = None
        self.last_frame = None

    def observe(self, frame, slot_corners):
        epoch, stamp = frame['ground_epoch'], frame['captured']
        seq = frame.get('source_seq')
        if self.last_frame and self.last_frame[0] == epoch:
            _, last_stamp, last_seq = self.last_frame
            if stamp <= last_stamp or (seq is not None and last_seq is not None and seq <= last_seq):
                return None
        self.last_frame = epoch, stamp, seq
        pose, origin = frame['ground_pose'], frame['body_origin_px']
        old = self.target
        if old and (old['epoch']!=epoch or not 0 < stamp-old['seen'] <= HOLD_SECONDS):
            old = self.target = None
        outline = frame.get('occluded_outline')
        actual = bool(slot_corners and pose is not None)
        corners = to_image(slot_corners,pose,origin) if actual else outline and outline['corners_px']
        if not corners:
            if not old:
                return None
            held = (to_image(old['ground_corners'],pose,origin)
                    if old['ground_corners'] and pose is not None else old['corners_px'])
            return dict(old,corners_px=held,state='held',slot_id=None,edge_map=None,seen_age_s=stamp-old['seen'])

        order = None
        expected = None
        if old:
            if pose is not None and old['ground_corners']:
                expected = to_image(old['ground_corners'],pose,origin)
                order = match_corners(expected,corners)
            elif stamp-old['seen'] <= .5:
                expected = old['corners_px']
                order = match_corners(expected,corners)
        if order is None:
            old = None
            order = (0,1,2,3)
        displayed = [corners[i] for i in order]
        if old and expected is not None:
            displayed = (.6*np.asarray(expected) + .4*np.asarray(displayed)).round(1).tolist()
        edges = [a if (a+1)%4==b else b for a,b in zip(order,order[1:]+order[:1])]
        self.target = dict(id=old['id'] if old else token_hex(8),epoch=epoch,seen=stamp,
                           corners_px=displayed,ground_corners=to_ground(displayed,pose,origin) if pose is not None else None,
                           state='observed' if actual else 'reference',slot_id=frame['ground_slot_id'] if actual else None,
                           edge_map=edges if actual else None,seen_age_s=0.)
        return self.target
