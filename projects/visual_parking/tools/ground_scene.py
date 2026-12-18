"""Ground-fixed parking targets and capture-time wheel poses (SDK monotonic clock)."""
from collections import OrderedDict, deque
import math
import secrets

from automatic_parking.parking_math import wrap

PPM = 150.
POSE_GAP_S = .25
MAX_FRAME_AGE = .90


def local(point, base):
    dx, dy = point[0] - base[0], point[1] - base[1]
    c, s = math.cos(base[2]), math.sin(base[2])
    return [c*dx+s*dy, -s*dx+c*dy]


def world(point, base):
    c, s = math.cos(base[2]), math.sin(base[2])
    return [base[0]+c*point[0]-s*point[1], base[1]+s*point[0]+c*point[1]]


def center(corners):
    return [sum(p[i] for p in corners)/len(corners) for i in (0,1)]


def camera_packet(headers, now):
    serials = tuple(int(v) for v in headers.get('X-Camera-Frames','').split(','))
    stamps = tuple(float(v) for v in headers.get('X-Camera-Stamps','').split(','))
    instance = headers.get('X-Bev-Instance')
    sequence = int(headers.get('X-Bev-Sequence',0))
    revision = int(headers.get('X-Bev-Revision',-1))
    if (not instance or sequence <= 0 or len(serials)!=4 or min(serials)<=0 or len(stamps)!=4
            or not all(math.isfinite(t) and -.02 <= now-t <= .35 for t in stamps)
            or max(stamps)-min(stamps)>.12):
        raise ValueError('四路采集帧缺失、超时或不同步')
    return instance, revision, sequence, serials, sum(stamps)/4


class GroundScene:
    """All methods are called under Data.lock."""
    def __init__(self):
        self.wheels = deque(maxlen=120)
        self.stream = None
        self.source = None
        self.reset()

    def reset(self):
        self.epoch = secrets.token_hex(10)
        self.anchor = None
        self.slots = OrderedDict()
        self.plans = OrderedDict()

    def source_changed(self, source):
        if source != self.source:
            self.reset()
            self.source = source

    def wheel(self, odom):
        if not odom.get('fresh') or not odom.get('stream'):
            return
        try:
            stamp, x, y, yaw = (float(odom[k]) for k in ('stamp','x','y','yaw'))
            stationary = float(odom['stationary_s']) >= .2
        except (KeyError, TypeError, ValueError):
            return
        if not all(map(math.isfinite,(stamp,x,y,yaw))):
            return
        if odom['stream'] != self.stream:
            self.reset()
            self.wheels.clear()
            self.stream = odom['stream']
        if not self.wheels or stamp>self.wheels[-1][0]:
            self.wheels.append((stamp,(x,y,yaw),stationary))

    def at(self, stamp):
        for i in range(len(self.wheels)-1, -1, -1):
            t, pose, still = self.wheels[i]
            if t>stamp:
                continue
            if t==stamp or (i==len(self.wheels)-1 and still and stamp-t<=.10):
                return pose
            if i+1==len(self.wheels):
                break
            t2, p2, _ = self.wheels[i+1]
            if t2-t>POSE_GAP_S:
                break
            f=(stamp-t)/(t2-t)
            return (pose[0]+f*(p2[0]-pose[0]),pose[1]+f*(p2[1]-pose[1]),
                    wrap(pose[2]+f*wrap(p2[2]-pose[2])))
        return None

    def relative(self, pose):
        if self.anchor is None or pose is None:
            return None
        return [*local(pose,self.anchor),wrap(pose[2]-self.anchor[2])]

    def observe(self, frame, pose, surveyed=False):
        if self.anchor is None and pose is not None:
            self.anchor = pose
        body = self.relative(pose)
        p = frame['straight_preview']
        origin = frame['body_origin_px']
        tape = frame['partial_tape'] or {}
        detected = p['observed_corner_indices'] if p else ()
        paired = detected==[0,1] and tape.get('paired_frames',0)>=2
        corner_seed = bool(surveyed and detected and tape.get('consistent_frames',0)>=3
                           and len(tape.get('observed_spans_px',()))>=2)
        observed = paired or corner_seed
        slot_id = None
        if body is not None and observed:
            corners = [world(((origin[1]-v)/PPM,(origin[0]-u)/PPM),body)
                       for u,v in p['slot_corners_px']]
            # Compare physical corners, independent of which observed point was labelled A.
            for identity, prior in reversed(self.slots.items()):
                if max(min(math.dist(a,b) for b in prior) for a in corners)<.055:
                    slot_id = identity
                    break
            if slot_id is None:
                slot_id = secrets.token_hex(8)
                self.slots[slot_id] = corners
                if len(self.slots)>64:
                    self.slots.popitem(last=False)
        frame.update(ground_epoch=self.epoch, ground_pose=body, pose_odom=pose,
                     wheel_stream=self.stream, ground_slot_id=slot_id,
                     observed_corners=corners if slot_id and paired else None,
                     corner_candidate=corner_seed and slot_id is not None)

    def choose(self, frame, edge_id):
        if type(edge_id) is not int or edge_id not in range(4):
            raise ValueError('请选择一条有效的车位边')
        sid=frame['ground_slot_id']
        if frame['ground_epoch']!=self.epoch or sid not in self.slots:
            raise ValueError('车位证据已失效，请重新选择')
        corners=self.slots[sid]
        for selected in self.plans.values():
            if selected['slot_id']==sid and selected['edge_id']==edge_id:
                return selected
        amid=center([corners[edge_id],corners[(edge_id+1)%4]])
        cx,cy=center(corners)
        pid=secrets.token_hex(16)
        selected=dict(plan_id=pid,slot_id=sid,edge_id=edge_id,corners=corners,
                      yaw=math.atan2(amid[1]-cy,amid[0]-cx),epoch=self.epoch)
        self.plans[pid]=selected
        if len(self.plans)>64:
            self.plans.popitem(last=False)
        return selected

    def project_tape(self, selected, frame):
        origin=frame['body_origin_px']
        pose=frame['ground_pose']
        def px(p):
            x,y=local(p,pose)
            return [origin[0]-PPM*y,origin[1]-PPM*x]
        corners=[px(point) for point in selected['corners']]
        if selected.get('corner_survey'):
            entry = selected['edge_id']
            a,b = corners[(entry+2)%4],corners[(entry+3)%4]
            mx,my = center([corners[entry],corners[(entry+1)%4]])
        else:
            a,b=corners[1:3]
            mx,my=center([corners[0],corners[3]])
        cx,cy=center([a,b])
        side=1 if (a[1]-b[1])*(mx-cx)+(b[0]-a[0])*(my-cy)>0 else -1
        return dict(frame.get('partial_tape') or {},corners_px=[a,b],mouth_side=side), wrap(selected['yaw']-pose[2])
