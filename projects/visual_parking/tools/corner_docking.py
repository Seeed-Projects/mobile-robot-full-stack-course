"""Surveyed-bay geometry and bounded, supervised final reverse."""
from collections import deque
from dataclasses import dataclass
import math
from statistics import median

from ground_scene import world

FRAME_AGE = .35
POSITION_TOLERANCE = .025
YAW_TOLERANCE = math.radians(2.5)
MAX_SPEED = .022
MIN_ARM = .065
FREEZE_REAR_GAP = .40
FIT_POSITION = .030
FIT_YAW = .075


def dot(a, b):
    return a[0]*b[0] + a[1]*b[1]


def delta(a, b):
    return a[0]-b[0], a[1]-b[1]


def angle(vector):
    return math.atan2(vector[1], vector[0])


def wrap(value):
    return math.remainder(value, math.tau)


@dataclass(frozen=True)
class Survey:
    revision: int
    width: float
    depth: float
    hull: tuple
    target: tuple
    position_error: float
    yaw_error: float
    position_drift: float
    yaw_drift: float
    braking: float
    blind_distance: float
    blind_duration: float

    @classmethod
    def from_profile(cls, profile, revision):
        setup = (profile or {}).get('corner_docking')
        if not setup or profile.get('revision') != revision:
            return None
        try:
            if setup['survey_verified'] is not True:
                return None
            width, depth, length, body_width, forward, left, position_error, braking = (
                profile[k] for k in ('bay_inner_width_m', 'bay_inner_length_m', 'body_length_m',
                                     'body_width_m', 'body_center_forward_m', 'body_center_left_m',
                                     'position_uncertainty_m', 'stopping_distance_m'))
            target = tuple(setup[k] for k in ('target_from_rear_m', 'target_left_m', 'target_yaw_rad'))
            yaw_error, position_drift, yaw_drift, distance, duration = (
                setup[k] for k in ('yaw_uncertainty_rad', 'odo_error_m_per_m',
                                   'odo_yaw_error_rad_per_m', 'blind_max_travel_m', 'blind_max_time_s'))
            values = (width, depth, length, body_width, forward, left, *target, position_error,
                      yaw_error, position_drift, yaw_drift, braking, distance, duration)
            if any(type(v) not in (int, float) or not math.isfinite(v) for v in values):
                return None
            if not (0 < length < depth and 0 < body_width < width and abs(forward)<length/2
                    and abs(left)<body_width/2 and 0 < position_error < POSITION_TOLERANCE
                    and 0 < yaw_error < YAW_TOLERANCE and position_drift > 0 and yaw_drift > 0
                    and 0 < braking < distance < depth and 0 < duration <= 30
                    and abs(target[2]) <= YAW_TOLERANCE):
                return None
        except (KeyError, TypeError):
            return None
        survey = cls(revision, width, depth, (length, body_width, forward, left), target,
                     position_error, yaw_error, position_drift, yaw_drift, braking, distance, duration)
        # Reject a survey whose requested footprint consumes the available margin.
        if min(survey.margins(target)) <= survey.padding(0):
            return None
        return survey

    def padding(self, travel):
        length, width, forward, left = self.hull
        radius = math.hypot(length/2+abs(forward), width/2+abs(left))
        return self.position_error + travel*self.position_drift + radius*(self.yaw_error + travel*self.yaw_drift)

    def margins(self, pose):
        length, width, forward, left = self.hull
        points = [world((forward+x*length/2, left+y*width/2), pose) for x in (-1,1) for y in (-1,1)]
        return (min(x for x,y in points), self.depth-max(x for x,y in points),
                self.width/2-max(y for x,y in points), self.width/2+min(y for x,y in points))


@dataclass(frozen=True)
class Bay:
    rear: tuple
    yaw: float

    def relative(self, pose):
        n = (math.cos(self.yaw), math.sin(self.yaw))
        u = (-n[1], n[0])
        displacement = delta(pose, self.rear)
        return dot(displacement,n), dot(displacement,u), wrap(pose[2]-self.yaw)

    def points(self, survey, entry, order):
        # Keep the detector's physical corner numbering regardless of winding.
        side = order*survey.width/2
        points = ((survey.depth,side),(survey.depth,-side),(0.,-side),(0.,side))
        return tuple(world(points[(i-entry)%4],(*self.rear,self.yaw)) for i in range(4))


def seed_bay(corners, entry):
    mouth = tuple((a+b)/2 for a,b in zip(corners[entry], corners[(entry+1)%4]))
    rear = tuple((a+b)/2 for a,b in zip(corners[(entry+2)%4], corners[(entry+3)%4]))
    yaw = angle(delta(mouth,rear))
    left = (-math.sin(yaw), math.cos(yaw))
    order = 1 if dot(delta(corners[entry],mouth),left)>0 else -1
    return Bay(rear,yaw), order


def fit_corner(observation, seed, order, entry, survey):
    """Fit an exact surveyed rectangle to fresh, physically measured L arms."""
    expected = seed.points(survey,entry,order)
    edges = {row['edge']: row['segments'] for row in observation.get('edges',())}
    fits = []
    for corner in observation.get('corners',()):
        i, point = corner['index'], corner['point']
        if not 0<=i<4 or math.dist(point, expected[i])>.085:
            continue
        directions = []
        for index, neighbour in (((i-1)%4, (i-1)%4), (i, (i+1)%4)):
            nominal = delta(expected[neighbour],expected[i])
            candidates = []
            for a,b in edges.get(index,()):
                near,far = sorted((a,b),key=lambda end: math.dist(end,point))
                arm = delta(far,near)
                rotation = wrap(angle(arm)-angle(nominal))
                if math.dist(near,point)<=.060 and math.hypot(*arm)>=MIN_ARM and abs(rotation)<=.14:
                    candidates.append((math.hypot(*arm),rotation))
            if candidates:
                directions.append(max(candidates)[1])
        if len(directions)!=2 or abs(directions[0]-directions[1])>.10:
            continue
        yaw = wrap(seed.yaw+sum(directions)/2)
        coordinates = seed.relative((*expected[i],seed.yaw))
        rear = world((-coordinates[0],-coordinates[1]), (*point,yaw))
        candidate = Bay(tuple(rear),yaw)
        if math.dist(candidate.rear,seed.rear)<=.085:
            fits.append(candidate)
    if not fits:
        return None
    if any(not agrees(a,b) for a in fits for b in fits):
        return None
    return median_bay(fits)


def fit_split_rear(observation, seed, order, entry, survey):
    """Recover two axes only when separated rear tape and a corroborating side agree."""
    corners=seed.points(survey,entry,order)
    edges={row['edge']:row['segments'] for row in observation.get('edges',())}
    back=(entry+2)%4
    n=(math.cos(seed.yaw),math.sin(seed.yaw))
    u=(-n[1],n[0])
    rear=[]
    for a,b in edges.get(back,()):
        length=math.dist(a,b)
        poses=[seed.relative((*p,seed.yaw)) for p in (a,b)]
        if length<.065 or max(abs(p[0]) for p in poses)>.033:
            continue
        lo,hi=sorted(p[1] for p in poses)
        direction=delta(b,a)
        if dot(direction,u)<0:
            direction=delta(a,b)
        rotation=wrap(angle(direction)-angle(u))
        if abs(rotation)<.087:
            rear.append((lo,hi,a,b,length,rotation))
    low=[p for p in rear if p[0]<-survey.width/2+.10 and p[1]<-.028]
    high=[p for p in rear if p[1]>survey.width/2-.10 and p[0]>.028]
    if not low or not high:
        return None
    a,b = max(low,key=lambda row:row[4]),max(high,key=lambda row:row[4])
    if a[4]+b[4]<.15 or abs(a[5]-b[5])>.065:
        return None
    rear_mid=tuple(sum(p[k] for p in (a[2],a[3],b[2],b[3]))/4 for k in (0,1))
    rear_angle=(a[5]+b[5])/2
    fits=[]
    for index in ((back-1)%4,(back+1)%4):
        side=seed.relative((*corners[index],seed.yaw))[1]
        for first,last in edges.get(index,()):
            if math.dist(first,last)<.085:
                continue
            start,end=sorted((first,last),key=lambda p:dot(delta(p,seed.rear),n))
            along,across,_=seed.relative((*start,seed.yaw))
            rotation=wrap(angle(delta(end,start))-seed.yaw)
            if not (-.03<=along<=.17 and abs(across-side)<=.028 and abs(rotation-rear_angle)<=.080):
                continue
            yaw=wrap(seed.yaw+(2*rear_angle+rotation)/3)
            normal=(math.cos(yaw),math.sin(yaw))
            lateral=(-normal[1],normal[0])
            bump=dot(delta(start,rear_mid),lateral)-side
            fitted=Bay(tuple(rear_mid[k]+bump*lateral[k] for k in (0,1)),yaw)
            if agrees(fitted,seed):
                fits.append(fitted)
    if fits and all(agrees(a,b) for a in fits for b in fits):
        return median_bay(fits)
    return None


def agrees(a,b):
    return math.dist(a.rear,b.rear)<=FIT_POSITION and abs(wrap(a.yaw-b.yaw))<=FIT_YAW


def median_bay(fits):
    base=fits[0].yaw
    return Bay(tuple(median(f.rear[i] for f in fits) for i in (0,1)),
               wrap(base+median(wrap(f.yaw-base) for f in fits)))


class CornerDock:
    """Same-bay consensus, fixed ground geometry and one wheel-only allowance."""

    def __init__(self, survey, corners, entry):
        self.survey = survey
        self.seed, self.order = seed_bay(corners,entry)
        self.entry = entry
        self.bay = None
        self.frozen = False
        self.pose_bay = None
        self.anchor = None
        self.samples = deque(maxlen=3)
        self.last_seen = None
        self.high_travel = 0.
        self.recovery = False
        self.wait_started = None
        self.terminal = False

    def observe(self, frame, task, now, stopped_since):
        if not frame:
            return 'no_camera'
        if (frame.get('ground_epoch')!=task['ground_epoch'] or frame.get('calibration_revision')!=self.survey.revision
                or frame.get('wheel_stream')!=task['stream']):
            return 'conflict'
        seq,stamp,serials = frame.get('seq'),frame.get('captured'),frame.get('camera_serials')
        if (type(seq) is not int or not isinstance(stamp,(float,int)) or not 0<=now-stamp<=FRAME_AGE
                or len(serials or ())!=4 or not all(type(i) is int for i in serials)
                or frame.get('ground_pose') is None or frame.get('pose_odom') is None):
            return 'no_camera'
        obs = (frame.get('observations') or {}).get(task['plan_id']) or {}
        evidence = obs.get('size_evidence') or {}
        other = frame.get('ground_slot_id') not in (None,task['ground_slot_id'])
        if evidence.get('conflict') or obs.get('conflicting_seed'):
            return 'conflict'
        if other and (frame.get('size_evidence') or {}).get('consistent') and not self.same_surveyed_bay(frame,obs):
            return 'conflict'
        if self.last_seen is not None:
            prev_seq,prev_stamp,prev_serials = self.last_seen
            if seq<prev_seq or stamp<prev_stamp or any(a<b for a,b in zip(serials,prev_serials)):
                return 'conflict'
            if seq==prev_seq or stamp==prev_stamp or not all(a>b for a,b in zip(serials,prev_serials)):
                return 'repeated'
        self.last_seen = seq,stamp,serials
        paired=(obs.get('seq'),obs.get('captured'),obs.get('epoch'),obs.get('plan_id'))
        if paired!=(seq,stamp,task['ground_epoch'],task['plan_id']):
            self.samples.clear()
            return 'no_corner'
        fit = fit_corner(obs,self.bay if self.frozen else self.seed,self.order,self.entry,self.survey)
        if self.frozen:
            if self.disagrees_with_tape(obs):
                return 'conflict'
            fit = fit or fit_split_rear(obs,self.bay,self.order,self.entry,self.survey)
        if self.recovery and (stopped_since is None or stamp<stopped_since):
            self.samples.clear()
            return 'no_corner'
        if not fit:
            if not self.frozen or (self.samples and stamp-self.samples[-1][0]>.45):
                self.samples.clear()
            return 'no_corner'
        if self.samples and (stamp-self.samples[-1][0]>.45
                             or any(math.dist(fit.rear,s[1].rear)>self.survey.position_error
                                    or abs(wrap(fit.yaw-s[1].yaw))>self.survey.yaw_error for s in self.samples)):
            self.samples.clear()
        # The original fixed rectangle may never walk with odometry or a moving line.
        if self.frozen and not agrees(fit,self.bay):
            return 'conflict'
        self.samples.append((stamp,fit,tuple(frame['pose_odom']),seq))
        if len(self.samples)<3 or any(not agrees(a[1],b[1]) for a in self.samples for b in self.samples):
            return 'corner'
        self.pose_bay=median_bay([s[1] for s in self.samples])
        if not self.frozen:
            self.bay=self.pose_bay
            pose=self.bay.relative(frame['ground_pose'])
            self.frozen=self.survey.margins(pose)[0]<=FREEZE_REAR_GAP
        self.anchor=(stamp,tuple(frame['pose_odom']),seq)
        self.high_travel=0.
        return 'confirmed'

    def same_surveyed_bay(self, frame, observation):
        # A second detector label can describe this physical frame. It
        # must agree with both the measured tape and the selected geometry.
        if self.bay is None or not self.frozen or observation.get('disjoint_seed'):
            return False
        produced=(observation.get('seq'),observation.get('captured'),observation.get('epoch'))
        if produced!=(frame.get('seq'),frame.get('captured'),frame.get('ground_epoch')):
            return False
        candidate=frame.get('observed_corners') or ()
        if len(candidate)!=4:
            return False
        expected=self.bay.points(self.survey,self.entry,self.order)
        if max(min(math.dist(a,b) for b in expected) for a in candidate)>.065:
            return False
        fit=fit_corner(observation,self.bay,self.order,self.entry,self.survey)
        return bool(fit and agrees(fit,self.bay) and not self.disagrees_with_tape(observation))

    def disagrees_with_tape(self, observation):
        corners = self.bay.points(self.survey,self.entry,self.order)
        for item in observation.get('edges',()):
            index = item['edge']
            origin = corners[index]
            axis = delta(corners[(index+1)%4],origin)
            length = math.hypot(*axis)
            n = (-axis[1]/length,axis[0]/length)
            for a,b in item['segments']:
                if math.dist(a,b)>=.10 and min(abs(dot(delta(p,origin),n)) for p in (a,b))>.045:
                    return True
        return False

    def budget(self, odom, now):
        stamp,anchor,_ = self.anchor
        self.high_travel=max(self.high_travel,math.dist(odom[:2],anchor[:2]))
        return self.survey.blind_distance-self.high_travel, self.survey.blind_duration-(now-stamp)

    def outcome(self, pose):
        survey=self.survey
        margins=survey.margins(pose)
        uncertainty=survey.padding(self.high_travel)
        position=math.dist(pose[:2],survey.target[:2])
        yaw=abs(wrap(pose[2]-survey.target[2]))
        return dict(verified=(min(margins)>uncertainty and position+survey.position_error
                    + self.high_travel*survey.position_drift<=POSITION_TOLERANCE
                    and yaw+survey.yaw_error+self.high_travel*survey.yaw_drift<=YAW_TOLERANCE),
                    margins_m=margins,padding_m=uncertainty,error_m=position,error_rad=yaw,
                    reference_seq=self.anchor[2],wheel_only_m=self.high_travel)
