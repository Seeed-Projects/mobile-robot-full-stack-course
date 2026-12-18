"""Onboard checks for a selected parking task. Coordinates are metres, angles radians."""
import json
import math
import time
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial import ConvexHull, QhullError
from automatic_parking.controller import pose_is_inside
from automatic_parking.parking_math import Slot, wrap
from automatic_parking.pose_plan import plan_relative_pose
from automatic_parking.ray_evidence import RayEvidenceGrid
from audit_local_alignment import audit_measurements

PROFILE = Path(__file__).resolve().parents[1] / 'config' / 'parking-field-survey.json'
CELL = .025
LIMIT = 3.
MAX_V = .045
MAX_W = .16


def transform(points, pose):
    x, y, yaw = pose[:3]
    c, s = math.cos(yaw), math.sin(yaw)
    return np.asarray(points) @ np.array(((c, s), (-s, c))) + (x, y)


def inverse(pose):
    x, y, yaw = pose[:3]
    c, s = math.cos(yaw), math.sin(yaw)
    return -c*x-s*y, s*x-c*y, -yaw


def compose(a, b):
    x, y = transform(b[:2], a)
    return float(x), float(y), wrap(a[2]+b[2])


def read_profile(path):
    record = json.loads(path.read_text(encoding='utf-8'))
    if not audit_measurements(record)['pair_passes_local_gate']:
        raise ValueError('BEV 与雷达独立验尺未通过')
    # Match the exact raw geometry used by the tracker and the installed TF.
    # Fitting a residual transform in a report does not apply it to an image.
    marks = record['fit'] + record['check']
    uv = np.array([r['bev_uv_px'] for r in marks])
    origin = np.array(record['body_origin_px'])
    ground = np.array([r['body_xy_m'] for r in marks])
    for observed in ((origin-uv)[:, ::-1]/150., np.array([r['lidar_xy_m'] for r in marks])):
        if np.linalg.norm(ground-observed, axis=1).max() > .020:
            raise ValueError('运行坐标对独立测点的误差超过 20 mm')
    # Plane coefficients in base_footprint, with a unit upward normal.
    plane = np.asarray(record['ground_plane_abcd'], dtype=float)
    if plane.shape != (4,) or not np.isfinite(plane).all() or abs(np.linalg.norm(plane[:3])-1)>.002 or plane[2]<.98:
        raise ValueError('缺少实测车体坐标地面平面')
    # Worst measured translation and rotation after a stop demand, at the speed
    # limits above. Cover forward, reverse, clockwise and anticlockwise.
    stops = {r['direction'] for r in record['brake_trials']}
    if not {'forward','reverse','left','right'} <= stops:
        raise ValueError('缺少四个方向的制动实测')
    for row in record['brake_trials']:
        direction = row['direction']
        if (float(row['tested_speed']) < (MAX_V if direction in ('forward','reverse') else MAX_W)
                or not all(math.isfinite(float(row[k])) and float(row[k])>=0
                           for k in ('tested_speed','travel_m','turn_rad'))
                or not row.get('evidence')):
            raise ValueError('制动实测速度或证据不足')
    ttl = float(record['max_observation_age_s'])
    error = float(record['tracking_error_bound_m'])
    if not (.05<=ttl<=.40 and 0<error<=.03) or not record.get('coverage_evidence') or not record.get('mount_evidence'):
        raise ValueError('缺少覆盖、安装姿态或跟踪误差验收')
    return dict(record=record, plane=plane, hull=ConvexHull(ground[:len(record['fit'])]).equations,
                ttl=ttl, error=error, stop_distance=max(float(r['travel_m']) for r in record['brake_trials']),
                stop_angle=max(float(r['turn_rad']) for r in record['brake_trials']))


class Clearance:
    """Per-scan body-frame raster. Every newly swept cell needs positive evidence."""
    def __init__(self, rays, hull, dims):
        self.cell = rays.cell
        self.half = int(math.ceil(LIMIT/self.cell))
        self.size = 2*self.half+1
        self.grid = np.zeros((self.size,self.size), dtype=np.uint8)  # unknown, clear, occupied
        self.dims = dims
        observed = [k for k in rays.ground & rays.low.keys() & rays.body.keys()
                    if len(rays.low[k] | rays.body[k]) >= 2]
        if observed:
            indices = np.array(observed)
            centers = (indices+.5)*self.cell
            # Only whole cells strictly inside the independently surveyed patch.
            inside = (centers@hull[:,:2].T + hull[:,2] <= -self.cell/math.sqrt(2)).all(axis=1)
            self.mark(indices[inside],1)
        self.mark(list(rays.occupied),2)
        # Only the interior already physically occupied by the body is exempt
        # from visibility. A measured obstacle always takes precedence.
        coords = (np.arange(self.size)-self.half+.5)*self.cell
        self.inside_body = ((np.abs(coords[:,None])+self.cell/2 <= dims[1]/2)
                            & (np.abs(coords[None,:])+self.cell/2 <= dims[0]/2))

    def mark(self, indices, value):
        a = np.asarray(indices,dtype=int).reshape(-1,2)+self.half
        a = a[((a>=0)&(a<self.size)).all(axis=1)]
        self.grid[a[:,1], a[:,0]] = value

    def classify(self, poses, margin):
        # Conservative rasterization: convex hull of successive oriented boxes,
        # plus an angular sampling allowance for a corner's circular arc.
        if not len(poses):
            return 'unknown'
        p=np.asarray([v[:3] for v in poses],dtype=float)
        if not np.isfinite(p).all():
            return 'unknown'
        padded = np.array(self.dims[:2])/2+margin+self.cell/math.sqrt(2)
        local=np.array([[-1,-1],[1,-1],[1,1],[-1,1]])*padded
        corners=np.array([transform(local,v) for v in p])
        pixels=np.floor(corners/self.cell).astype(np.int32)+self.half
        if (pixels<0).any() or (pixels>=self.size).any():
            return 'unknown'
        region=np.zeros_like(self.grid)
        cv2.fillConvexPoly(region,pixels[0],1)
        for a,b in zip(pixels,pixels[1:]):
            cv2.fillConvexPoly(region,cv2.convexHull(np.vstack((a,b))),1)
        swept=region.astype(bool)
        if np.any(swept & (self.grid==2)):
            return 'occupied'
        return 'unknown' if np.any(swept & ~self.inside_body & (self.grid!=1)) else 'clear'


def interpolate_route(poses):
    """Bound angular displacement between swept rectangles, including turns in place."""
    pts=[tuple(p[:3]) for p in poses]
    out=pts[:1]
    for a,b in zip(pts,pts[1:]):
        delta=wrap(b[2]-a[2])
        n=max(1,math.ceil(abs(delta)/.05))
        for k in range(1,n+1):
            f=k/n
            out.append((a[0]+(b[0]-a[0])*f,a[1]+(b[1]-a[1])*f,wrap(a[2]+f*delta)))
    return out


class AutonomousSafety:
    def __init__(self,data,profile_path=PROFILE):
        self.data=data
        self.profile=None
        self.profile_error='缺少车位区域独立验尺、覆盖和实测制动数据'
        self.cached=None
        self.terminal_samples={}
        if profile_path.exists():
            try:
                self.profile=read_profile(profile_path)
            except (KeyError,ValueError,TypeError,OSError,QhullError) as exc:
                self.profile_error='现场验收资料不可用：'+str(exc)

    def blockers(self):
        with self.data.lock:
            tf=self.data.mount_tf or {}
            rows=self.data.projected_clouds
            frame=self.data.frame or {}
            error=self.data.camera_error
            cloud_age=(time.monotonic()-rows[-1][0]+rows[-1][1]) if rows else math.inf
        reasons=[]
        if error or not frame or not 0 <= time.monotonic()-frame.get('captured',0) < .5:
            reasons.append('相机数据未同步或已过期')
        if not -.02 <= cloud_age <= .40:
            reasons.append('缺少新鲜雷达点云')
        if not tf.get('matches_profile') or tf.get('rotation_status')!='field_verified':
            reasons.append('雷达安装角度尚未实测确认')
        if not self.profile:
            reasons.append(self.profile_error)
        elif frame.get('calibration_revision')!=self.profile['record']['bev_revision']:
            reasons.append('相机标定版本已改变')
        return reasons

    def observation(self,task):
        reasons=self.blockers()
        if reasons:
            raise ValueError('，'.join(reasons))
        with self.data.lock:
            row=self.data.projected_clouds[-1]
            frame=self.data.frame
            profile=self.data.mount_profile
        survey=self.profile
        record=survey['record']
        if (profile!=record['lidar_mount'] or frame.get('ground_epoch')!=task['ground_epoch']
                or frame.get('wheel_stream')!=task['stream'] or task['bev_revision']!=record['bev_revision']
                or not np.allclose(task['origin_px'],record['body_origin_px'],atol=.11)):
            raise ValueError('车位、坐标系或标定与现场验收不一致')
        stamp=row[0]-row[1]
        now=time.monotonic()
        if not 0 <= now-stamp < survey['ttl'] or abs(frame['captured']-stamp)>.15 or row[4] is None:
            raise ValueError('相机与雷达时间未对齐')
        pose=self.data.cloud_pose(stamp)
        if not pose or pose[3]!=task['stream']:
            raise ValueError('雷达帧缺少同一里程计坐标')
        key=(row[2],stamp)
        if self.cached is None or self.cached[0]!=key:
            points=np.array(row[4],dtype=float,copy=True)
            if not len(points):
                raise ValueError('无有效点云')
            plane=survey['plane']
            points[:,2]=points@plane[:3]+plane[3]
            origin=np.asarray(row[6],dtype=float).copy()
            origin[2]=origin@plane[:3]+plane[3]
            rays=RayEvidenceGrid(points,origin,self.data.dimensions,cell=CELL,ground_band=.012)
            # Below surveyed floor is an obstruction or a drop; no free-space inference.
            rays.occupied.update(rays.cells(points[points[:,2]<-.012,:2]))
            self.cached=(key,Clearance(rays,survey['hull'],self.data.dimensions))
        return self.cached[1],compose(inverse(pose),task['start']),stamp

    def safety(self,task,local_pose,linear,angular):
        try:
            if not all(math.isfinite(x) for x in (linear,angular)) or abs(linear)>MAX_V or abs(angular)>MAX_W:
                raise ValueError('指令超过实测速度')
            grid,rel,stamp=self.observation(task)
            profile=self.profile
            delta=profile['stop_distance']+MAX_V*profile['ttl']
            radius=math.hypot(*np.array(task['dimensions'][:2])/2)
            margin=self.data.clearance+profile['error']+delta+radius*(profile['stop_angle']+MAX_W*profile['ttl'])
            # Immediate stopping envelope follows actual vehicle orientation.
            now_body=compose(rel,local_pose)
            state=grid.classify([now_body],margin)
            if state=='clear':
                route=[local_pose,*task['anchors'][task['index']:]]
                scene=[compose(rel,p) for p in interpolate_route(route)]
                state=grid.classify(scene,self.data.clearance+profile['error'])
            expiry=stamp+profile['ttl']
            if expiry<=time.monotonic():
                raise ValueError('障碍观测已过期')
            return {'state':state,'sensor_stamp':stamp,'valid_until':expiry,
                    'reason':{'clear':'路线可通行','unknown':'路线有未观测区域','occupied':'泊车路线出现障碍'}[state]}
        except (ValueError,IndexError,TypeError,KeyError,AttributeError,OverflowError):
            return {'state':'unknown','reason':'泊车感知或标定未通过'}

    def replan(self,task,local_pose):
        try:
            grid,rel,_=self.observation(task)
            margin=self.data.clearance+self.profile['error']
            def allowed(path):
                return grid.classify([compose(rel,p) for p in interpolate_route(path)],margin)=='clear'
            status,route,_=plan_relative_pose(task['slot'],local_pose,*task['dimensions'][:2],
                                              margin=margin,local_radius=LIMIT,route_allowed=allowed)
            if status=='ready':
                return [p for i,p in enumerate(route) if i==0 or i+1==len(route) or p[3]!=route[i+1][3]]
        except (ValueError,IndexError,TypeError,KeyError,OverflowError):
            pass
        return None

    def verify_terminal(self,task,local_pose):
        # Fresh independent observations of the actual tape. Wheel-only history
        # remains 'pending confirmation' when occlusion prevents this check.
        with self.data.lock:
            frame=self.data.frame or {}
            error=self.data.camera_error
        p=frame.get('straight_preview') or {}
        # A globally accepted BEV with verified pixels at both real corners can
        # confirm a supervised run without any LiDAR or braking certification.
        with self.data.lock:
            qa=self.data.qa or {}
            mask=self.data.metric_ref
        raw_corners=np.asarray(p.get('back_corners_px',[]),dtype=float)
        inside_mask=False
        if (qa.get('accepted') is True and qa.get('revision')==frame.get('calibration_revision')
                and mask is not None and raw_corners.shape==(2,2) and np.isfinite(raw_corners).all()):
            uv=np.rint(raw_corners).astype(int)
            inside_mask=bool(((uv>=0)&(uv<600)).all() and np.all(mask[uv[:,1],uv[:,0]])
                             and p.get('reference_applied') is not True)
        local_survey=(self.profile and task.get('bev_revision')==self.profile['record']['bev_revision'])
        ok=(not error and (inside_mask or local_survey) and task.get('ground_slot_id') is not None
            and frame.get('ground_slot_id')==task.get('ground_slot_id')
            and frame.get('ground_epoch')==task.get('ground_epoch')
            and frame.get('wheel_stream')==task.get('stream')
            and frame.get('calibration_revision')==task.get('bev_revision')
            and p.get('observed_corner_indices')==[0,1] and 0<=time.monotonic()-frame.get('captured',0)<.35)
        key=task['run_id']
        if key not in self.terminal_samples:
            self.terminal_samples={key:{}}
        samples=self.terminal_samples[key]
        if ok:
            u,v=p['current_pose']['center_px']
            corners=np.array([((v-y)/150,(u-x)/150) for x,y in p['slot_corners_px']])
            expected=transform(np.asarray(task['slot'].corners)-np.array(local_pose[:2]),(0,0,-local_pose[2]))
            distances=np.linalg.norm(expected[:,None,:]-corners[None,:,:],axis=2)
            local_valid=(local_survey and np.allclose((u,v),self.profile['record']['body_origin_px'],atol=.11)
                         and np.all(corners @ self.profile['hull'][:,:2].T + self.profile['hull'][:,2] <= 0))
            ok=((inside_mask or local_valid)
                and np.max(distances.min(axis=1))<=.02 and len(set(distances.argmin(axis=1)))==4)
            if ok:
                ordered=corners[distances.argmin(axis=1)]
                a,b,c,d=ordered
                seen=Slot(tuple((a+d)/2),tuple((b+c)/2),float(np.linalg.norm(a-d)))
                ok=pose_is_inside(seen,(0,0,0),task['dimensions'][0]+.04,task['dimensions'][1]+.04,.10)
        if not ok:
            samples.clear()
        else:
            samples[frame['seq']]=frame['captured']
            now=time.monotonic()
            for seq in list(samples):
                if now-samples[seq]>.7:
                    del samples[seq]
        return {'verified':len(samples)>=3,'reason':'双角与停稳姿态一致' if len(samples)>=3 else '终点缺少独立确认'}
