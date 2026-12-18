#!/usr/bin/env python3
"""Live inspection and operator-supervised parking server."""
import argparse
import base64
import gzip
import ipaddress
import json
import math
import os
import re
import signal
from selectors import DefaultSelector, EVENT_READ
import threading
import time
from collections import Counter, deque
from concurrent.futures import ThreadPoolExecutor
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit
from urllib.request import build_opener, HTTPRedirectHandler, ProxyHandler

# Small SVDs and Hough transforms share the device with the camera process.
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
import cv2
import numpy as np
import yaml

from automatic_parking.cloud_filter import filter_vehicle_cloud
from automatic_parking.partial_slot import PartialTracker, parse_parking_heading, reverse_preview
from automatic_parking.slot_occupancy import SCAN_COUNT, confirm_clusters, slot_clusters
from tape_reacquire import TapeReacquirer, stopped_search_window
from slot_occlusion import OccludedOutlineTrack, refresh_idle, search_idle
from reference_target import ReferenceTarget, match_corners, to_image
from bay_observation import (BAY_SIZE_MAX_AXIS_DIFFERENCE, BAY_SIZE_MAX_RATIO, BAY_SIZE_MIN_OVERLAP_M, BAY_SIZE_MIN_RATIO,
                             BayShapeTrack, ReverseGuide, freeze_bay, measure_candidate_size, observe_bay, observe_locked_bay,
                             verify_search_pair)
from corner_docking import Survey, YAW_TOLERANCE
from ground_scene import local as body_point
from ground_scene import GroundScene, MAX_FRAME_AGE, PPM, camera_packet
import parking_dec07
from parking_drive import BAY_SIZE_CONFLICT, ParkingDrive, bound_size_evidence, current_size_conflict
from parking_video import VIDEO_TIERS, encode_ground_views, video_tier
from inspection_math import calibration_status, floor_candidates
from parking_overlay import (MAX_CLOUD_AGE_S, MAX_OBSTACLE_Z_M, MAX_RECEIVE_SKEW_S, body_coordinates, candidate_floor_heights, demo_cloud,
                             overlay_points, pose_ground, project_body_cloud, scene_evidence)

ROOT = Path(__file__).resolve().parent.parent
MOUNT_PATH = Path(os.environ.get("LIDAR_MOUNT_FILE", ROOT / "config/lidar_mount.json"))
VISION_REFERENCE_PATH = ROOT / "config/vision_local_reference.json"
FILES = {"/": ("index.html", "text/html; charset=utf-8"),
         "/app.js": ("app.js", "text/javascript; charset=utf-8"),
         "/style.css": ("style.css", "text/css; charset=utf-8")}
OWNER_UNASSIGNED_BGR = np.array([20, 23, 29], dtype=np.uint8)
METRIC_VALID_BGR = np.array([147, 191, 91], dtype=np.uint8)
MEASURED_SLOT_WIDTH_M = .67
DEFAULT_PREVIEW_DEPTH_M = .67
PARKING_MODES = ('radar_assisted','vision_supervised','autonomous')


def measured_preview(tape, depth, length, width):
    return reverse_preview(tape, depth, length, width, measured_width_m=MEASURED_SLOT_WIDTH_M)


def vision_origin(preview, reference):
    """Use the fixed operator-measured origin within this rear view patch."""
    if (not reference or preview['source_revision']!=reference['bev_revision']
            or preview['observed_corner_indices']!=[0,1] or reference['reference_side']!='rear'):
        return None
    center = np.mean(preview['slot_corners_px'],axis=0)
    reference_center = np.asarray(reference['reference_center_px'])
    if center[1]<=300 or np.linalg.norm(center-reference_center)>reference['reference_max_distance_m']*150:
        return None
    return reference['body_origin_px']


class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None


class PlanUnavailable(ValueError):
    def __init__(self, status, detail):
        super().__init__(detail)
        self.status = status


class Data:
    def __init__(self, workbench_port, own_lan_addresses):
        self.lock = threading.RLock()
        self.changed = threading.Condition(self.lock)
        self.shutdown = threading.Event()
        self.reacquire = TapeReacquirer(self.shutdown, search=parking_dec07.search_tape,
                                       verify=parking_dec07.refresh_tape,
                                       prefer=parking_dec07.slot_search.prefer_global_slot,
                                       search_intervals=(.5,1.2), idle_search=search_idle, idle_verify=refresh_idle)
        self.origin = f"http://127.0.0.1:{workbench_port}"
        self.origins = (self.origin, *(f"http://{addr}:8090" for addr in own_lan_addresses),
                        "http://127.0.0.1:8090")
        self.proxy_probe_at = 0.0
        self.opener = build_opener(ProxyHandler({}), NoRedirect())
        self.frame = None
        self.ground = GroundScene()
        self.frame_archive = deque(maxlen=12)
        self.camera_sample = None
        self.video_frame = None
        self.video_pending = deque(maxlen=12)
        self.video_users = Counter()
        self.video_error = None
        self.video_mask = None
        self.video_origin = (300.,300.)
        self.plan_cache = {}
        self.selected_maps = {}
        self.shadow_guides = {}
        self.watch_plans = {}
        self.latest_choice = None
        self.geometry_profile = json.loads((ROOT/'config/parking_geometry.json').read_text())
        self.planning_lock = threading.Lock()
        self.qa = None
        self.cameras = {}
        self.coverage = None
        self.points = None
        self.projected_clouds = deque(maxlen=8)
        self.pose_status = None
        self.supervisor_status = None
        self.preflight_lock = threading.Lock()
        self.stationary_since = None
        self.evidence_cache = None
        config_file = ROOT / 'src/automatic_parking/config/jetson.yaml'
        params = yaml.safe_load(config_file.read_text())['/automatic_parking/parking_supervisor']['ros__parameters']
        self.dimensions = tuple(params['body_' + key + '_m'] for key in ('length', 'width', 'height'))
        profile=self.geometry_profile
        def measured(key, default):
            value=profile.get(key)
            if value is None:
                return default
            if not isinstance(value,(float,int)) or not math.isfinite(value):
                raise ValueError("泊车实测配置无效："+key)
            return float(value)
        self.bay_width=measured('bay_inner_width_m',MEASURED_SLOT_WIDTH_M)
        self.bay_depth=measured('bay_inner_length_m',DEFAULT_PREVIEW_DEPTH_M)
        self.hull=(measured('body_length_m',self.dimensions[0]),measured('body_width_m',self.dimensions[1]),
                   measured('body_center_forward_m',0.),measured('body_center_left_m',0.))
        if min(self.bay_depth,self.bay_width,*self.hull[:2])<=0:
            raise ValueError("泊车尺寸必须为正")
        # Enclose an offset physical hull about the axle for route and swept-body checks.
        self.dimensions=(self.hull[0]+2*abs(self.hull[2]),self.hull[1]+2*abs(self.hull[3]),self.dimensions[2])
        self.clearance = params['clearance_m']
        self.vision_reference = (json.loads(VISION_REFERENCE_PATH.read_text(encoding='utf-8'))
                                 if VISION_REFERENCE_PATH.is_file() else None)
        self.mount = None
        self.mount_tf = None
        self.mount_profile = None
        if MOUNT_PATH.exists():
            with MOUNT_PATH.open(encoding="utf-8") as profile:
                self.mount_profile = json.load(profile)
        self.camera_error = "等待工作台"
        self.lidar_error = None
        self.metric_ref = None
        self.subscribers = threading.BoundedSemaphore(8)

    def read(self, path, origin=None):
        with self.opener.open((origin or self.origin)+path, timeout=.85) as response:
            payload = response.read(3_000_001)
        if not payload or len(payload) > 3_000_000:
            raise ValueError("invalid workbench payload")
        return payload

    def read_camera(self):
        with self.lock:
            if not self.camera_sample or self.video_error:
                raise ValueError(self.video_error or '等待同步的相机数据')
            origin,jpeg,meta=self.camera_sample
            if origin!=self.origin or not 0<=time.monotonic()-meta[-1]<=.5:
                raise ValueError('相机帧已过期')
            return jpeg,meta

    def video_loop(self):
        # Capture and stamp decoded ground video independently of tape search and planning.
        while not self.shutdown.is_set():
            origin=self.origin
            try:
                with self.opener.open(origin+'/api/bev-stream?mode=edge_preview',timeout=2.) as source:
                    while not self.shutdown.is_set() and self.origin==origin:
                        marker=source.readline(256)
                        if not marker:
                            raise ValueError('工作台图像流中断')
                        if not marker.startswith(b'--frame'):
                            continue
                        headers={}
                        for _ in range(12):
                            line=source.readline(800)
                            if not line.strip():
                                break
                            name,_,value=line.decode('ascii').partition(':')
                            headers[name]=value.strip()
                        length=int(headers.get('Content-Length',0))
                        if not 0<length<=3_000_000:
                            raise ValueError('工作台图像长度无效')
                        jpeg=source.read(length)
                        if len(jpeg)!=length:
                            raise ValueError('实拍帧不完整')
                        now=time.monotonic()
                        meta=camera_packet(headers,now)
                        with self.changed:
                            if self.ground.source and self.ground.source[-1] != meta[0]:
                                self.camera_error = "相机采集源已变化，等待新画面"
                            if self.camera_sample and (
                                self.camera_sample[0]!=origin or self.camera_sample[2][:2]!=meta[:2]
                            ):
                                self.video_frame=None
                                self.video_pending.clear()
                            self.camera_sample=(origin,jpeg,meta)
                            self.video_error=None
                            self.video_pending.append((origin,jpeg,meta))
                            self.changed.notify_all()
            except (OSError,TypeError,ValueError,cv2.error) as exc:
                with self.changed:
                    self.video_error=str(exc)[:150]
                    self.video_frame=None
                    self.camera_sample=None
                    self.video_pending.clear()
                    self.changed.notify_all()
                self.shutdown.wait(.18)

    def wheel_loop(self):
        # This is the same SDK source used by the motor controller. A slow ROS
        # diagnostic callback must never delay or batch the pose history.
        while not self.shutdown.is_set():
            start=time.monotonic()
            try:
                with self.opener.open('http://127.0.0.1:8765/api/state',timeout=.22) as response:
                    state=json.loads(response.read(180000))
                if state.get('service_online') and not state.get('simulation'):
                    with self.changed:
                        self.ground.wheel(state.get('wheel_odometry') or {})
                        self.changed.notify_all()
            except (OSError,TypeError,ValueError):
                pass
            self.shutdown.wait(max(.01,.075-(time.monotonic()-start)))

    def compose_video(self):
        previous=None
        while not self.shutdown.is_set():
            with self.changed:
                def candidate():
                    mask=self.video_mask
                    source=self.ground.source
                    sample=self.camera_sample
                    if not self.video_users or not mask or self.video_error or not source or not sample:
                        return None
                    now=time.monotonic()
                    latest=self.ground.wheels[-1] if self.ground.wheels else None
                    wheel_fresh=latest is not None and 0<=now-latest[0]<=.35
                    fallback=None
                    for origin,image,info in reversed(self.video_pending):
                        instance,revision,seq,_,stamp=info
                        if (origin!=self.origin or mask[:2]!=(origin,revision)
                                or source[0]!=origin or source[2:]!=(revision,instance)
                                or sample[0]!=origin or sample[2][:2]!=(instance,revision)
                                or not 0<=now-stamp<=.35):
                            continue
                        if previous and previous[0]==self.ground.epoch and seq<=previous[1]:
                            break
                        pose=self.ground.at(stamp) if wheel_fresh else None
                        if pose is not None:
                            return image,seq,stamp,pose
                        if fallback is None:
                            fallback=(image,seq,stamp,None)
                    # Wheel polling runs every 75 ms. A recent sample just before
                    # exposure is worth a short wait for the interpolation bracket.
                    if fallback and wheel_fresh and now-latest[0]<.10 and fallback[2]>latest[0]:
                        return None
                    return fallback
                self.changed.wait_for(lambda: self.shutdown.is_set() or candidate(),timeout=.20)
                picked=candidate()
                if self.shutdown.is_set() or not picked:
                    continue
                image,seq,stamp,pose=picked
                if pose is not None and self.ground.anchor is None:
                    self.ground.anchor=pose
                epoch=self.ground.epoch
                source=self.ground.source
                previous=(epoch,seq)
                ground_pose=self.ground.relative(pose) if pose is not None else None
                latest=self.ground.wheels[-1] if pose is not None else None
                support=self.video_mask[2]
                origin_px=self.video_origin
                tiers=tuple(self.video_users)
            try:
                views=encode_ground_views(image,support,origin_px,self.dimensions,tiers)
                if not views:
                    continue
                with self.changed:
                    now=time.monotonic()
                    sample=self.camera_sample
                    origin,_,revision,instance=source
                    if (epoch==self.ground.epoch and source==self.ground.source and not self.video_error
                            and self.origin==origin and sample and sample[0]==origin
                            and sample[2][:2]==(instance,revision)
                            and self.video_mask and self.video_mask[:2]==(origin,revision)
                            and 0<=now-stamp<=.35):
                        live_pose=self.ground.relative(latest[1]) if latest and 0<=now-latest[0]<=.35 else None
                        meta=dict(epoch=epoch,seq=seq,pose=ground_pose if live_pose is not None else None,
                                  live_pose=live_pose,pose_live=live_pose is not None,
                                  body_origin_px=origin_px,captured=stamp)
                        self.video_frame=meta,views
                        self.changed.notify_all()
            except (TypeError,ValueError,cv2.error):
                continue
            self.shutdown.wait(.030)

    def locate_workbench(self):
        partial = None
        for origin in dict.fromkeys((self.origin, *self.origins)):
            try:
                status = json.loads(self.read("/api/status", origin))
            except (OSError, ValueError):
                continue
            if not isinstance(status,dict) or not isinstance(status.get("cameras"),dict) or "revision" not in status:
                continue
            cameras = status["cameras"]
            if len(cameras)==4 and all(x.get("online") is True for x in cameras.values()):
                self.origin = origin
                return status
            partial = (origin, status)
        if partial:
            self.origin, status = partial
            return status
        now = time.monotonic()
        if now-self.proxy_probe_at > 6:
            self.proxy_probe_at = now
            try:
                self.read("/surround.jpg", "http://127.0.0.1:8091")
            except (OSError, ValueError):
                pass
        raise ValueError("等待原环视工作台恢复取图")

    def perception_sample(self, origin, instance, revision, last_sources):
        """Select the newest unprocessed exposure with valid wheel interpolation."""
        with self.changed:
            def valid(sample, now):
                if not sample or sample[0]!=origin or self.origin!=origin or self.video_error:
                    return False
                _,_,meta=sample
                return (meta[:2]==(instance,revision) and 0<=now-meta[-1]<=.5
                        and (last_sources is None or all(a>b for a,b in zip(meta[3],last_sources))))

            def select(allow_unlocated=False):
                now=time.monotonic()
                latest=self.camera_sample
                if not valid(latest,now):
                    return None
                wheel=self.ground.wheels[-1] if self.ground.wheels else None
                if wheel is None or not 0<=now-wheel[0]<=.35:
                    return latest[1],latest[2],None,self.ground.epoch
                for sample in reversed(self.video_pending):
                    if valid(sample,now):
                        _,jpeg,meta=sample
                        pose=self.ground.at(meta[-1])
                        if pose is not None:
                            return jpeg,meta,pose,self.ground.epoch
                if allow_unlocated:
                    return latest[1],latest[2],None,self.ground.epoch
                return None

            picked=self.changed.wait_for(lambda: self.shutdown.is_set() or select(),timeout=.085)
            if not self.shutdown.is_set():
                return picked or select(allow_unlocated=True)
            return None

    def bev_loop(self):
        cv2.setNumThreads(2)
        last_status = 0
        support = None
        status = None
        seq = 0
        source_at_status = None
        fixed_origin = None
        origin_epoch = None
        shape_tracks = {}
        partial = PartialTracker()
        outline_search = ThreadPoolExecutor(max_workers=1,thread_name_prefix='parking-outline')
        occluded = OccludedOutlineTrack(outline_search)
        reference = ReferenceTarget()
        previous_tape = None
        last_sources = source_key = None
        while not self.shutdown.is_set():
            start = time.monotonic()
            active = bool(self.drive.task)
            try:
                if status is None or start-last_status >= 1.2:
                    new_status = self.locate_workbench()
                    if self.origin == "http://127.0.0.1:18090" and start-self.proxy_probe_at >= 2:
                        # The existing proxy owns this temporary workbench and releases it when idle.
                        self.proxy_probe_at = start
                        try:
                            self.read("/surround.jpg", "http://127.0.0.1:8091")
                        except (OSError, ValueError):
                            pass
                    if (status is None or source_at_status!=self.origin
                            or any(new_status.get(k) != status.get(k) for k in ("id", "revision"))):
                        rgb = self.read("/api/bev?mode=edge_owner")
                        owner = cv2.imdecode(np.frombuffer(rgb, np.uint8), cv2.IMREAD_COLOR)
                        if owner is None or owner.shape != (600,600,3):
                            raise ValueError("invalid preview owner raster")
                        support = ~np.all(owner == OWNER_UNASSIGNED_BGR, axis=2)
                        # Compact camera-support outline in the 600 px source raster.
                        contours, _ = cv2.findContours(np.uint8(~support), cv2.RETR_LIST,
                                                       cv2.CHAIN_APPROX_SIMPLE)
                        blind = [cv2.approxPolyDP(c, .65, True).reshape(-1,2).tolist()
                                 for c in contours if cv2.contourArea(c)>=2]
                        with self.lock:
                            self.video_mask=(self.origin,new_status['revision'],support,blind)
                        partial.reset()
                        previous_tape = None
                        coverage = self.read("/api/bev?mode=mask")
                        metric = cv2.imdecode(np.frombuffer(coverage,np.uint8), cv2.IMREAD_COLOR)
                        metric_support = (None if metric is None or metric.shape != owner.shape
                                          else np.all(metric == METRIC_VALID_BGR, axis=2))
                        with self.lock:
                            self.coverage, self.metric_ref = coverage, metric_support
                    status = new_status
                    source_at_status = self.origin
                    summary = calibration_status(status)
                    with self.lock:
                        self.qa = summary
                        self.cameras = {k: {field: v.get(field) for field in ("online", "fps", "age", "port", "device", "error")}
                                        for k,v in status.get("cameras", {}).items()}
                    last_status = start
                # The workbench starts camera capture on demand from its JPEG endpoint.
                _, (instance,revision,sequence,serials,captured) = self.read_camera()
                new_key = (self.origin,status["id"],revision,instance)
                if revision!=status["revision"]:
                    last_status=0
                    raise ValueError("相机标定已变更，等待新掩码")
                if new_key!=source_key:
                    with self.lock:
                        self.ground.source_changed(new_key)
                        self.frame_archive.clear()
                        self.plan_cache.clear()
                    source_key = new_key
                    partial.reset()
                    previous_tape=last_sources=None
                if last_sources and not all(s>old for s,old in zip(serials,last_sources)):
                    if any(s<old for s,old in zip(serials,last_sources)):
                        with self.lock:
                            self.ground.reset()
                            self.frame_archive.clear()
                            self.plan_cache.clear()
                        last_sources=None
                        raise ValueError("相机采集序列已重置")
                    with self.changed:
                        self.changed.wait_for(lambda: self.shutdown.is_set() or (
                            self.camera_sample and self.camera_sample[2][2]!=sequence
                        ),.10)
                    continue
                pose_start=time.monotonic()
                picked=self.perception_sample(self.origin,instance,revision,last_sources)
                if picked is None:
                    continue
                jpeg, (_,_,sequence,serials,captured), frame_pose, pose_epoch=picked
                received_at = time.monotonic()
                last_sources=serials
                camera_entries = status.get("cameras", {})
                if len(camera_entries) != 4 or not all(x.get("online") is True for x in camera_entries.values()):
                    raise ValueError("四路相机未全部在线")
                image = cv2.imdecode(np.frombuffer(jpeg,np.uint8), cv2.IMREAD_COLOR)
                if image is None or image.shape != (600,600,3):
                    raise ValueError("invalid BEV frame")
                decoded_at=time.monotonic()
                length, width, _ = self.dimensions
                with self.lock:
                    active_task=self.drive.task
                    frozen=active_task.get('locked_bay') if active_task else None
                    plan=self.ground.plans.get(active_task['plan_id']) if active_task and not frozen else None
                    recovery=(stopped_search_window(self.frame,plan,active_task,self.drive.phase,captured)
                              if not frozen else None)
                    idle_epoch = ((pose_epoch, self.ground.stream)
                                  if active_task is None and frame_pose is not None and self.ground.stream else None)
                def verify_pair(candidate):
                    return verify_search_pair(image, support, candidate, frame_pose, self.hull,
                                              self.bay_width, self.bay_depth)
                local=None
                if not frozen:
                    local=self.reacquire.current(image,support,previous_tape,source_key,sequence,captured,
                                                 length,self.bay_width,search_window=recovery,
                                                 expected_depth_m=self.bay_depth, idle_epoch=idle_epoch,
                                                 verify_pair=verify_pair)
                previous_tape = local
                tape = partial.update(local)
                default_preview = (reverse_preview(tape,self.bay_depth,length,width,
                    measured_width_m=self.bay_width,geometry_only=True) if tape else None)
                straight_preview = None
                if default_preview is not None:
                    default_preview["source_revision"] = status["revision"]
                    with self.lock:
                        if origin_epoch!=self.ground.epoch:
                            fixed_origin = vision_origin(default_preview,self.vision_reference)
                            origin_epoch = self.ground.epoch
                        origin = fixed_origin
                        self.video_origin=tuple(origin or [300.,300.])
                    straight_preview = reverse_preview(tape,self.bay_depth,length,width,
                                                       measured_width_m=self.bay_width,straight_margin_m=0.,
                                                       origin_px=origin,maneuver=True,geometry_only=True)
                    straight_preview["source_revision"] = status["revision"]
                    straight_preview["reference_applied"] = origin is not None
                tape_at=time.monotonic()
                smaller = cv2.resize(image, (360,360), interpolation=cv2.INTER_AREA)
                encoded_wifi, preview_wifi = cv2.imencode(".jpg", smaller, [cv2.IMWRITE_JPEG_QUALITY, 47])
                if not encoded_wifi:
                    raise ValueError("BEV JPEG encode failed")
                fit_start=time.monotonic()
                with self.changed:
                    if self.ground.epoch!=pose_epoch:
                        continue
                    seq += 1
                    new_frame = {
                        "seq": seq, "jpeg": jpeg, "jpeg_wifi": preview_wifi.tobytes(),
                        "partial_tape": tape, "body_dimensions_m": (length,width),
                        "parking_preview": default_preview, "straight_preview": straight_preview,
                        "calibration_revision": status["revision"],
                        "captured": captured, "source_seq": sequence, "camera_serials": serials,
                        "body_origin_px": straight_preview["current_pose"]["center_px"] if straight_preview else (fixed_origin or [300.,300.]),
                        "received": received_at, "time": time.time(),
                        "width": 600, "height": 600, "source": "edge_preview",
                    }
                    survey = Survey.from_profile(self.geometry_profile,revision)
                    self.ground.observe(new_frame,frame_pose,surveyed=survey is not None)
                    task=self.drive.task
                    keys={self.latest_choice,task.get('plan_id') if task else None}
                    keys.update(k for k,t in self.watch_plans.items() if start-t<2.)
                    plans=[self.ground.plans[k] for k in keys if k in self.ground.plans]
                new_frame['geometry_profile']=self.geometry_profile
                new_frame['reference_bay_size_m']=(self.bay_width,self.bay_depth)
                new_frame['observations']={}
                new_frame['metric_observations']={}
                new_frame['shadow_advice']={}
                new_frame['size_evidence']=None
                locked_bay = task.get('locked_bay') if task else None
                if locked_bay is not None:
                    if new_frame['ground_pose'] is not None:
                        obs=observe_locked_bay(image,support,locked_bay,new_frame,self.hull)
                        if obs is not None:
                            new_frame['observations'][locked_bay['plan_id']]=obs
                elif new_frame['ground_pose'] is not None:
                    sid=new_frame['ground_slot_id']
                    with self.lock:
                        candidate_outline=self.ground.slots.get(sid)
                    shape_tracks = {k:v for k,v in shape_tracks.items() if k in keys}
                    for plan in plans:
                        key = plan['plan_id']
                        if key not in shape_tracks:
                            shape_tracks[key] = BayShapeTrack()
                        obs=observe_bay(image,support,plan,new_frame,self.hull,shape_tracks[key])
                        new_frame['observations'][plan['plan_id']]=obs
                        locked=plan.get('size_lock')
                        if (task and sid==plan['slot_id'] and locked and not locked['revoked']
                                and obs.get('source')!='reacquired' and not obs.get('conflicting_seed')):
                            local_size=bound_size_evidence(new_frame,obs.get('size_evidence'),plan_id=key,slot_id=sid)
                            if local_size and new_frame['size_evidence'] is None:
                                new_frame['size_evidence']=dict(local_size,plan_id=None)
                        metric=self.metric_ref
                        endpoints=[pt for edge in obs['edges'] for span in edge['segments'] for pt in span]
                        trusted=bool(endpoints and metric is not None and self.qa and self.qa.get('accepted'))
                        if trusted:
                            u,v=new_frame['body_origin_px']
                            for point in endpoints:
                                x,y=body_point(point,new_frame['ground_pose'])
                                i,j=round(v-150*x),round(u-150*y)
                                if not (0<=i<600 and 0<=j<600 and metric[i,j]):
                                    trusted=False
                                    break
                        key=plan['plan_id']
                        new_frame['metric_observations'][key]=trusted
                        if key not in self.shadow_guides:
                            self.shadow_guides={k:g for k,g in self.shadow_guides.items() if k in keys}
                            initial=dict(new_frame,geometry_profile=self.geometry_profile,metric_accepted=bool(self.qa and self.qa.get('accepted')))
                            self.shadow_guides[key]=ReverseGuide(initial,key,plan['yaw']-new_frame['ground_pose'][2],plan['edge_id'])
                        advice=self.shadow_guides[key].evaluate(new_frame,new_frame['ground_pose'],time.monotonic())
                        advice['margins_m']=obs.get('margins_m')
                        new_frame['shadow_advice'][key]=advice
                    if new_frame['observed_corners'] and new_frame['size_evidence'] is None:
                        if task:
                            new_frame['size_evidence']=measure_candidate_size(image,support,new_frame,self.hull)
                        else:
                            size,tape=measure_candidate_size(image,support,new_frame,self.hull,include_tape=True,
                                                             outline=candidate_outline)
                            new_frame.update(size_evidence=size,candidate_tape=tape)
                outline = None
                if not task and not new_frame['ground_slot_id']:
                    outline = occluded.locate(image, support, self.bay_width, self.bay_depth,
                                              (source_key, pose_epoch), sequence, captured, tape=local)
                else:
                    occluded.reset()
                new_frame['occluded_outline'] = outline
                if task or occluded.conflicted:
                    reference.target = None
                if not task:
                    new_frame['reference_target'] = reference.observe(new_frame, candidate_outline if new_frame['ground_pose'] else None)
                with self.changed:
                    published=time.monotonic()
                    if (self.ground.epoch!=new_frame['ground_epoch'] or self.video_error or not self.camera_sample
                            or self.origin!=source_at_status or self.camera_sample[0]!=source_at_status
                            or self.camera_sample[2][:2]!=(instance,revision)):
                        continue
                    new_frame['perception_timing_ms']={
                        'capture_to_input':round((received_at-captured)*1000,2),
                        'selection':round((received_at-pose_start)*1000,2),
                        'decode':round((decoded_at-received_at)*1000,2),
                        'tape_preview':round((tape_at-decoded_at)*1000,2),
                        'thumbnail':round((fit_start-tape_at)*1000,2),
                        'fit_publish':round((published-fit_start)*1000,2),
                        'capture_to_publish':round((published-captured)*1000,2),
                    }
                    if 0<=published-captured<=MAX_FRAME_AGE:
                        for plan in self.ground.plans.values():
                            self.valid_size_lock(plan,new_frame)
                    self.frame=new_frame
                    self.frame_archive.append((self.frame,support,{}))
                    self.camera_error = None
                    self.changed.notify_all()
            except (OSError, ValueError, TypeError, KeyError, cv2.error) as exc:
                partial.reset()
                previous_tape = None
                with self.lock:
                    self.camera_error = str(exc)[:120]
            floor,period=(.010,.10) if active else (.035,.16 if occluded.search_job and not occluded.last else .21)
            self.shutdown.wait(max(floor,period-(time.monotonic()-start)))
        outline_search.shutdown(wait=False,cancel_futures=True)

    def sensor_loop(self):
        import rclpy
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import Path as RosPath
        from rclpy.node import Node
        from rclpy.signals import SignalHandlerOptions
        from rclpy.time import Time
        from tf2_ros import Buffer, TransformException, TransformListener
        from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import PointCloud2
        from sensor_msgs_py.point_cloud2 import read_points
        from std_msgs.msg import String
        from automatic_parking.common import publish_json

        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        node = Node("parking_lan_visualizer", enable_rosout=False, start_parameter_services=False)
        buffer = Buffer()
        listener = TransformListener(buffer,node)
        profile = self.mount_profile
        reference = tuple(profile["translation_m"][axis] for axis in "xyz") if profile else (.20,.15,.26)
        if profile:
            (sr,cr),(sp,cp),(sy,cy) = [(math.sin(profile["rotation_rpy_rad"][k]/2),
                                       math.cos(profile["rotation_rpy_rad"][k]/2))
                                      for k in ("roll","pitch","yaw")]
            expected_q = np.array([sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy,
                                   cr*cp*sy-sr*sp*cy,cr*cp*cy+sr*sp*sy])

        def live_transform(frame, stamp):
            if not profile or frame!=profile["child_frame"]:
                return None
            try:
                pose = buffer.lookup_transform(profile["parent_frame"],frame,Time.from_msg(stamp)).transform
            except TransformException:
                return None
            shift = [pose.translation.x,pose.translation.y,pose.translation.z]
            q = [pose.rotation.x,pose.rotation.y,pose.rotation.z,pose.rotation.w]
            agrees = (np.allclose(shift,reference,atol=.00001,rtol=0)
                      and abs(float(np.dot(q,expected_q))) > .999999)
            return {"parent":profile["parent_frame"],"child":frame,"translation_m":shift,
                    "quaternion_xyzw":q,"matches_profile":bool(agrees),
                    "rotation_status":profile["rotation_status"]}

        arrivals = deque(maxlen=30)
        history = deque(maxlen=6)
        processed = 0.0
        fitted_at = 0.0
        frame_id = None
        sequence = 0

        def cloud(msg):
            nonlocal processed, fitted_at, frame_id, sequence
            now = time.monotonic()
            arrivals.append(now)
            if now-processed < .18:
                return
            processed = now
            try:
                frame = msg.header.frame_id
                stamp = msg.header.stamp.sec + msg.header.stamp.nanosec/1e9
                if not frame or stamp <= 0:
                    raise ValueError("点云缺少坐标系或时间戳")
                cloud_age = node.get_clock().now().nanoseconds/1e9-stamp
                if frame_id != frame:
                    history.clear()
                    frame_id = frame
                    with self.lock:
                        self.mount = None
                fields = [x.name for x in msg.fields]
                names = ("x","y","z","intensity") if "intensity" in fields else ("x","y","z")
                records = read_points(msg, field_names=names, skip_nans=True)
                values = np.column_stack([records[k] for k in names])
                values = values[np.isfinite(values).all(axis=1)]
                if not len(values):
                    raise ValueError("点云为空")
                rate = (len(arrivals)-1)/max(.001,arrivals[-1]-arrivals[0]) if len(arrivals)>1 else None
                xyz = values[:,:3]
                norm = np.linalg.norm(xyz,axis=1)
                visible = (norm >= .10) & (norm <= 12.0)
                ground = xyz[(norm>.40) & (norm<3.5) & (xyz[:,2]<-.06)]
                history.append(ground[::max(1,len(ground)//2300)])
                if len(history)>=4 and now-fitted_at >= 2.8:
                    qa = floor_candidates(np.concatenate(history), reference)
                    qa["window_frames"] = len(history)
                    with self.lock:
                        self.mount = qa
                    fitted_at = now
                sequence += 1
                tf = live_transform(frame, msg.header.stamp)
                projected = safety_xyz = stats = origin = None
                if tf and tf['matches_profile'] and tf['parent'] == 'base_footprint':
                    body_xyz = body_coordinates(xyz, tf)
                    vehicle, isolated = filter_vehicle_cloud(body_xyz, self.dimensions)
                    display = ~(vehicle | isolated)
                    height_ok = body_xyz[:, 2] <= MAX_OBSTACLE_Z_M
                    projected = project_body_cloud(body_xyz[display & height_ok])
                    safety_xyz = body_xyz[~vehicle]
                    origin = tf['translation_m']
                    stats = {'vehicle': int(vehicle.sum()), 'isolated_near': int(isolated.sum()),
                             'above_projection': int((~height_ok).sum())}
                    visible &= display
                near = values[visible]
                if len(near)>2400:
                    near = near[np.linspace(0,len(near)-1,2400,dtype=int)]
                with self.lock:
                    self.mount_tf = tf
                    self.projected_clouds.append((now, cloud_age, sequence, projected, safety_xyz, stats, origin, stamp))
                    self.points = {"seq":sequence, "frame":frame, "received":now, "stamp_age_s":round(cloud_age,3),
                                   "hz":round(rate,1) if rate else None,"count":int(msg.width*msg.height),
                                   "points":np.round(near.astype(float),3).tolist(),"has_intensity":"intensity" in names}
                    self.lidar_error = None
            except (OSError, ValueError, TypeError, KeyError, AssertionError, np.linalg.LinAlgError) as exc:
                with self.lock:
                    self.lidar_error = str(exc)[:120]

        def receive_pose(msg):
            now = time.monotonic()
            pose = json.loads(msg.data)
            with self.lock:
                if not (pose.get('stationary') and pose.get('wheel_fresh')):
                    self.stationary_since = None
                elif self.stationary_since is None or now-self.pose_status[0] >= .50:
                    self.stationary_since = now
                self.pose_status = now, pose

        def receive_supervisor(msg):
            with self.lock:
                self.supervisor_status = time.monotonic(), json.loads(msg.data)

        path_pub = node.create_publisher(RosPath, '/automatic_parking/preview/path', 3)
        vision_path_pub = node.create_publisher(RosPath, '/automatic_parking/preview/vision_path', 3)
        scene_pub = node.create_publisher(String, '/automatic_parking/preview/scene', 3)

        def publish_preview():
            if not any(pub.get_subscription_count() for pub in (path_pub,vision_path_pub,scene_pub)):
                return
            frame, cloud, skew, preview = self.fusion_inputs(DEFAULT_PREVIEW_DEPTH_M)
            path = RosPath()
            path.header.stamp = node.get_clock().now().to_msg()
            path.header.frame_id = 'base_footprint'
            for step in preview['poses'] if preview else ():
                pose = PoseStamped(header=path.header)
                pose.pose.position.x, pose.pose.position.y = pose_ground(step['center_px'])
                angle = step['heading_rad'] / 2
                pose.pose.orientation.z, pose.pose.orientation.w = math.sin(angle), math.cos(angle)
                path.poses.append(pose)
            path_pub.publish(path)
            vision_frame = self.drive_frame()
            vision = (self.vision_preview(vision_frame,"auto") if vision_frame and
                      vision_path_pub.get_subscription_count() else None)
            vision_path = RosPath(header=path.header)
            if vision:
                u,v = vision['current_pose']['center_px']
                for step in vision['poses']:
                    pose = PoseStamped(header=vision_path.header)
                    x,y = step['center_px']
                    pose.pose.position.x, pose.pose.position.y = (v-y)/150,(u-x)/150
                    angle = step['heading_rad']/2
                    pose.pose.orientation.z, pose.pose.orientation.w = math.sin(angle),math.cos(angle)
                    vision_path.poses.append(pose)
            vision_path_pub.publish(vision_path)
            if scene_pub.get_subscription_count():
                publish_json(scene_pub,self.evidence(frame,cloud,skew,preview,DEFAULT_PREVIEW_DEPTH_M))

        node.create_subscription(PointCloud2, "/livox/lidar", cloud,
                                 QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
        node.create_subscription(String, '/automatic_parking/pose/status', receive_pose, 3)
        node.create_subscription(String, '/automatic_parking/state', receive_supervisor, 3)
        node.create_timer(.43, publish_preview)
        try:
            while not self.shutdown.is_set():
                rclpy.spin_once(node, timeout_sec=.25)
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()

    def route_preview(self,frame,depth):
        if not frame or not frame['partial_tape']:
            return None
        cache=frame.setdefault('_display_plans',{})
        if ('general',depth) not in cache:
            p=measured_preview(frame['partial_tape'],depth,*frame['body_dimensions_m'])
            p['source_revision']=frame['calibration_revision']
            cache['general',depth]=p
        return cache['general',depth]

    def fusion_inputs(self, depth, planned=True):
        """Use the closest fresh cloud receipt to the BEV receipt for stationary QA."""
        with self.lock:
            now = time.monotonic()
            frame = self.frame
            frame = frame if frame and not self.camera_error and now-frame['captured'] < MAX_FRAME_AGE else None
            clouds = [row for row in self.projected_clouds
                      if row[1] >= -.05 and now-row[0]+row[1] <= MAX_CLOUD_AGE_S]
        cloud = min(clouds, key=lambda row: abs(row[0]-frame['received'])) if clouds and frame else (
            clouds[-1] if clouds else None)
        skew = abs(cloud[0]-frame['received']) if frame and cloud else None
        preview = (self.route_preview(frame,depth) if planned else
                   frame['parking_preview'] if frame else None)
        return frame, cloud, skew, preview

    def evidence(self, frame, cloud, skew, preview, depth):
        if preview and cloud and cloud[4] is not None and skew is not None and skew <= MAX_RECEIVE_SKEW_S:
            key = (frame['seq'], cloud[2], depth)
            with self.lock:
                cached = self.evidence_cache
            if not cached or cached[0] != key:
                result = scene_evidence(preview, cloud[4], self.dimensions, self.clearance, cloud[6])
                with self.lock:
                    self.evidence_cache = key, result
            else:
                result = cached[1]
        else:
            result = {'slot': 'unknown', 'swept_path': 'unknown'}
        return {'diagnostic': result, 'occupancy': 'unknown', 'clearance': 'unknown',
                'projection_height_m': MAX_OBSTACLE_Z_M,
                'lidar_online': self.summary()['lidar']['online'],
                'alignment_verified': False, 'preview_only': True,
                'filter': cloud[5] if cloud else None, 'motion_authorized': False}

    def fusion_snapshot(self, depth, low_bandwidth):
        frame, cloud, skew, preview = self.fusion_inputs(depth)
        within_window = skew is not None and skew <= MAX_RECEIVE_SKEW_S
        with self.lock:
            background = frame or self.frame
            since = self.stationary_since
            still = bool(since is not None and self.pose_status and time.monotonic()-self.pose_status[0] < .50)
        still_pair = bool(frame and cloud and still and since <= min(frame['received'],cloud[0]))
        viz = None
        if cloud and cloud[3] is not None and (within_window or still_pair):
            corners = preview['slot_corners_px'] if preview else None
            viz = overlay_points(cloud[3],corners,(500,180,220,80) if low_bandwidth else (1250,420,550,150))
        jpeg = background['jpeg_wifi' if low_bandwidth else 'jpeg'] if background else None
        return {'source': 'live', 'frame_seq': frame['seq'] if frame else None,
                'image_seq': background['seq'] if background else None,
                'image_time': background['time'] if background else None,
                'image_live': frame is not None, 'stationary': still,
                'pairing': ('receipt' if within_window else 'stationary') if viz else None,
                'cloud_seq': cloud[2] if cloud else None, 'skew_ms': round(skew*1000) if skew is not None else None,
                'jpeg_b64': base64.b64encode(jpeg).decode('ascii') if jpeg else None,
                'parking_preview': preview if frame else background['parking_preview'] if background else None,
                'overlay': viz, 'vehicle_dimensions_m': self.dimensions,
                'tf_available': bool(cloud and cloud[3] is not None),
                **self.evidence(frame, cloud, skew, preview, depth)}

    def vision_snapshot(self, low_bandwidth, heading="auto"):
        with self.lock:
            frame = self.frame
            live = bool(frame and not self.camera_error and time.monotonic()-frame['captured']<MAX_FRAME_AGE)
        jpeg = frame['jpeg_wifi' if low_bandwidth else 'jpeg'] if frame else None
        return {'source':'live','mode':'vision_supervised','image_live':live,
                'image_seq':frame['seq'] if frame else None,'frame_seq':frame['seq'] if live else None,
                'image_time':frame['time'] if frame else None,
                'jpeg_b64':base64.b64encode(jpeg).decode('ascii') if jpeg else None,
                'parking_preview':self.vision_preview(frame,heading),
                'vehicle_dimensions_m':self.dimensions,'motion_authorized':False}

    def vision_preview(self,frame,heading):
        if not frame:
            return None
        base = frame['straight_preview']
        if not base:
            return base
        if heading=="pick":
            return dict(base,heading_choice="pick",goal_heading_rad=None,
                        status="select_heading",poses=[],segments=[],reverse_distance_m=None)
        cache=frame.setdefault('_display_plans',{})
        if heading in cache:
            return cache[heading]
        plan=reverse_preview(frame['partial_tape'],self.bay_depth,*frame['body_dimensions_m'],
                             measured_width_m=self.bay_width,straight_margin_m=0.,
                             origin_px=base['current_pose']['center_px'],maneuver=True,heading_choice=heading)
        out=dict(plan,source_revision=base['source_revision'],reference_applied=base['reference_applied'])
        if len(cache)<8:
            cache[heading]=out
        return out

    def healthy(self, frame):
        return bool(frame and not self.video_error and not self.camera_error and frame['ground_epoch']==self.ground.epoch
                    and 0 <= time.monotonic()-frame['captured'] <= MAX_FRAME_AGE)

    def cloud_pose(self, stamp_monotonic):
        with self.lock:
            pose=self.ground.at(stamp_monotonic)
            return (*pose,self.ground.stream) if pose else None

    def frame_image(self, epoch, seq, tier):
        with self.lock:
            for f,support,cache in reversed(self.frame_archive):
                if f['seq']==seq and f['ground_epoch']==epoch:
                    if tier in cache:
                        return cache[tier]
                    break
            else:
                return None
        views=encode_ground_views(f['jpeg'],support,f['body_origin_px'],self.dimensions,(tier,))
        with self.lock:
            cache.update(views)
            return cache.get(tier)

    def measured_size(self,frame,evidence,*,plan_id,slot_id):
        evidence=bound_size_evidence(frame,evidence,plan_id=plan_id,slot_id=slot_id)
        if (not evidence or evidence.get('size_basis')!='projected_inner_tape'
                or evidence.get('consistent') is not True or evidence.get('conflict') is not False):
            return None
        for axis,reference in (('width',self.bay_width),('depth',self.bay_depth)):
            measured=evidence.get(axis+'_m')
            overlap=evidence.get(axis+'_overlap_m')
            if (evidence.get(axis+'_state')!='measured' or evidence.get('expected_'+axis+'_m')!=reference
                    or type(measured) not in (int,float)
                    or not reference*BAY_SIZE_MIN_RATIO<=measured<=reference*BAY_SIZE_MAX_RATIO
                    or type(overlap) not in (int,float) or not math.isfinite(overlap)
                    or overlap<BAY_SIZE_MIN_OVERLAP_M):
                return None
        if (abs(abs(evidence['width_m']-evidence['depth_m'])-abs(self.bay_width-self.bay_depth))
                >BAY_SIZE_MAX_AXIS_DIFFERENCE*max(self.bay_width,self.bay_depth)):
            return None
        return evidence

    def valid_size_lock(self,plan,frame):
        locked=plan.get('size_lock')
        if (not locked or locked['revoked'] or locked['slot_id']!=plan['slot_id']
                or locked['plan_id']!=plan['plan_id'] or not frame or not frame.get('wheel_stream')
                or locked['wheel_stream']!=frame.get('wheel_stream')
                or locked['revision']!=frame.get('calibration_revision')
                or locked['epoch']!=frame.get('ground_epoch') or locked['entry_edge_id']!=plan['edge_id']):
            return None
        if current_size_conflict(frame,plan['plan_id'],plan['slot_id']):
            locked['revoked']=True
            return None
        return locked

    @staticmethod
    def visible_opening(frame):
        tape=frame.get('candidate_tape') or {}
        index=tape.get('opening_edge')
        if (type(index) is int and index in range(4) and 0<=time.monotonic()-frame['captured']<=.45
                and (tape.get('epoch'),tape.get('seq'),tape.get('captured'),tape.get('slot_id'))
                ==(frame['ground_epoch'],frame['seq'],frame['captured'],frame['ground_slot_id'])):
            return index
        return None

    def select_ground_edge(self, body):
        with self.lock:
            current=self.frame
            requested=body.get('slot_id')
            if not self.healthy(current) or not current.get('wheel_stream'):
                raise ValueError('当前车位不可确认，请等待双角实时图像')
            if current['ground_slot_id']!=requested:
                # A request may cross a frame publication that renamed the same
                # physical bay. Preserve the clicked edge in the archived order.
                slot=self.ground.slots.get(requested)
                visible=current.get('observed_corners')
                if (body.get('mode')!='vision_supervised' or not slot or not visible
                        or max(min(math.dist(a,b) for b in visible) for a in slot)>.045):
                    raise ValueError('当前车位不可确认，请等待双角实时图像')
                current=next((frame for frame,_,_ in reversed(self.frame_archive)
                              if frame['seq']==body.get('frame_seq') and frame['ground_slot_id']==requested
                              and frame['ground_epoch']==self.ground.epoch and frame['wheel_stream']==self.ground.stream
                              and 0<=time.monotonic()-frame['captured']<=.35),None)
                if current is None:
                    raise ValueError('选边画面已过期，请重新选择')
            sid=current['ground_slot_id']
            if 'reference_id' in body:
                ref=current.get('reference_target') or {}
                index=body.get('reference_edge')
                if (self.drive.task or not current.get('ground_pose') or not self.ground.wheels
                        or time.monotonic()-self.ground.wheels[-1][0]>.35
                        or ref.get('id')!=body['reference_id'] or ref.get('slot_id')!=sid or not ref.get('edge_map')
                        or type(index) is not int or index not in range(4) or ref['edge_map'][index]!=body.get('edge_id')):
                    raise ValueError('预选车位需要重新核对')
            evidence=current.get('size_evidence')
            size=self.measured_size(current,evidence,plan_id=None,slot_id=sid)
            size_conflict = bound_size_evidence(current,evidence,plan_id=None,slot_id=sid) and evidence.get('conflict') is True
            if size_conflict:
                raise ValueError('当前识别的方框宽度或深度超出登记车位范围')
            survey = Survey.from_profile(self.geometry_profile,current['calibration_revision'])
            corner_seed = survey is not None and current.get('corner_candidate')
            opening=self.visible_opening(current)
            pending_size=opening is not None and opening==body.get('edge_id')
            if not size and not corner_seed and not pending_size:
                raise ValueError('等待实测宽深，或等待已验尺车位的三组匹配边角')
            for frame, _, _ in reversed(self.frame_archive):
                if (frame['seq']==body.get('frame_seq') and frame['ground_epoch']==body.get('epoch')
                        and current['ground_epoch']==frame['ground_epoch']
                        and current['ground_slot_id']==frame['ground_slot_id']):
                    if 'reference_id' in body and (frame.get('reference_target') or {}).get('id')!=body['reference_id']:
                        raise ValueError('预选车位需要重新核对')
                    chosen=self.ground.choose(frame,body.get('edge_id'))
                    key=chosen['plan_id']
                    if current_size_conflict(current,key,sid):
                        raise ValueError(BAY_SIZE_CONFLICT)
                    if survey and (corner_seed or size):
                        chosen['corner_survey']=True
                    if size and not self.valid_size_lock(chosen,current):
                        chosen['size_lock']=dict(size,plan_id=key,entry_edge_id=chosen['edge_id'],revoked=False)
                        chosen.pop('pending_size',None)
                    elif pending_size and not chosen.get('size_lock') and not corner_seed:
                        chosen['pending_size']=True
                    self.latest_choice=key
                    basis=body.get('view_pose')
                    if not (isinstance(basis,list) and len(basis)==3 and all(isinstance(v,(float,int))
                            and math.isfinite(v) for v in basis)):
                        basis=frame['ground_pose']
                    if key not in self.selected_maps:
                        self.selected_maps={k:m for k,m in self.selected_maps.items() if k in self.ground.plans}
                        self.selected_maps[key]=dict(id=key,epoch=frame['ground_epoch'],seq=frame['seq'],
                            captured=frame['captured'],
                            pose=frame['ground_pose'],basis=basis,body_origin_px=frame['body_origin_px'],
                            blind=self.video_mask[3],dimensions=self.dimensions[:2],jpeg=base64.b64encode(frame['jpeg']).decode('ascii'))
                    return {name:value for name,value in chosen.items() if name!='size_lock'}
        raise ValueError('选边画面已过期，请重新选择')

    def select_reobserved(self, frame, observation, view_pose):
        sid = observation['candidate_slot_id']
        with self.lock:
            corners = self.ground.slots.get(sid)
            current=self.frame
            if not corners or frame is not current or frame.get('ground_slot_id') != sid:
                raise ValueError('车位观测已更新，请等候重算')
            plan_id=observation.get('plan_id')
            if ((frame.get('observations') or {}).get(plan_id) is not observation
                    or not self.measured_size(frame,observation.get('size_evidence'),plan_id=plan_id,slot_id=sid)):
                raise ValueError('重定位车位的实测宽度和深度尚未确认，不能生成新路线')
            mid = observation['entry_midpoint']
            choices = [(math.dist(mid, [(a[0]+b[0])/2, (a[1]+b[1])/2]), i)
                       for i, (a,b) in enumerate(zip(corners,corners[1:]+corners[:1]))]
            error, edge = min(choices)
            if error > .08:
                raise ValueError('入位朝向与实测边不一致，请重新选边')
            return self.select_ground_edge(dict(slot_id=sid, edge_id=edge, frame_seq=frame['seq'],
                                                epoch=frame['ground_epoch'], view_pose=view_pose))

    def resolve_supervised_plan(self, plan_id, heading='auto'):
        return self.resolve_plan(plan_id, heading, monday=True)

    def resolve_plan(self, plan_id, heading='auto', *, monday=False):
        if not isinstance(plan_id,str):
            raise PlanUnavailable('select_heading', '请先选择车位边')
        with self.lock:
            frame=self.frame
            plan=self.ground.plans.get(plan_id)
            if not plan:
                raise PlanUnavailable('selected_plan_unavailable', '原选边已失效，请重新选择车位边')
            if (not self.healthy(frame) or not frame['ground_pose']
                    or (not monday and frame['ground_slot_id']!=plan['slot_id'])
                    or not self.ground.wheels or time.monotonic()-self.ground.wheels[-1][0]>.35):
                raise PlanUnavailable('selected_observation_unavailable', '选边已保留，等待车位和车身位置同时得到确认')
            if monday:
                watching=time.monotonic()
                self.watch_plans={k:v for k,v in self.watch_plans.items() if watching-v<2.}
                if len(self.watch_plans)<4 or plan_id in self.watch_plans:
                    self.watch_plans[plan_id]=watching
            locked=self.valid_size_lock(plan,frame)
            observation=(frame.get('observations') or {}).get(plan_id) or {}
            evidence=observation.get('size_evidence')
            if not locked and (monday or plan.get('pending_size')):
                if current_size_conflict(frame,plan_id,plan['slot_id']):
                    raise PlanUnavailable('selected_size_conflict',BAY_SIZE_CONFLICT)
                size=None
                if (monday and observation.get('source')=='visual' and not observation.get('registration_issue')
                        and not observation.get('conflicting_seed')
                        and observation.get('candidate_slot_id') in (None,plan['slot_id'])):
                    size=self.measured_size(frame,evidence,plan_id=plan_id,slot_id=plan['slot_id'])
                if not size:
                    size=self.measured_size(frame,frame.get('size_evidence'),plan_id=None,slot_id=plan['slot_id'])
                if size and not (plan.get('size_lock') or {}).get('revoked'):
                    locked=dict(size,plan_id=plan_id,entry_edge_id=plan['edge_id'],revoked=False)
                    plan['size_lock']=locked
                    plan.pop('pending_size',None)
            if monday and not locked:
                if (plan.get('size_lock') or {}).get('revoked'):
                    raise PlanUnavailable('selected_size_conflict',BAY_SIZE_CONFLICT)
                measured=bound_size_evidence(frame,evidence,plan_id=plan_id,slot_id=plan['slot_id'])
                missing=[label for axis,label in (('width','宽'),('depth','深'))
                         if (measured or {}).get(axis+'_state')!='measured']
                detail='还需实测车位内沿的'+'和'.join(missing) if missing else '等待用同一次实测核对车位宽深'
                raise PlanUnavailable('selected_size_unverified',detail)
            surveyed = plan.get('corner_survey') and Survey.from_profile(self.geometry_profile,frame['calibration_revision'])
            if not locked and (not surveyed or (plan.get('size_lock') or {}).get('revoked')
                               or current_size_conflict(frame,plan_id,plan['slot_id'])):
                if plan.get('pending_size'):
                    detail='方向已选，等待补测被遮挡的车位边'
                else:
                    detail=BAY_SIZE_CONFLICT if (plan.get('size_lock') or {}).get('revoked') else '未验证选定车位的实测宽深，请重新选边'
                raise PlanUnavailable('selected_size_unverified',detail)
            origin=frame['body_origin_px']
            size = None
            bay = None
            if monday:
                bay=freeze_bay(plan,frame,locked)
                if not bay:
                    entry=plan['edge_id']
                    observed={edge['edge'] for edge in observation.get('edges',())
                              if sum(math.dist(a,b) for a,b in edge['segments'])>=.15}
                    missing=[label for offset,label in ((1,'右侧边'),(2,'后边'),(3,'左侧边'))
                             if (entry+offset)%4 not in observed]
                    if len(missing)==3:
                        detail='等待选定车位的左侧边、右侧边和后边实测'
                    else:
                        detail='等待测到车位的'+'、'.join(missing) if missing else '等待核对三条实测边的位置和夹角'
                    raise PlanUnavailable('selected_boundary_unavailable',detail)
                entry=bay['edge_id']
                a,b=bay['corners'][entry],bay['corners'][(entry+1)%4]
                c,d=bay['corners'][(entry+2)%4],bay['corners'][(entry+3)%4]
                yaw=math.atan2(a[1]+b[1]-c[1]-d[1],a[0]+b[0]-c[0]-d[0])
                bay.update(yaw=yaw,corner_survey=True)
                size=bay['inner_width_m'],bay['inner_depth_m']
            tape,yaw=self.ground.project_tape(bay if monday else plan,frame)
            if bay:
                def screen(point):
                    x,y=body_point(point,frame['ground_pose'])
                    return [origin[0]-PPM*y,origin[1]-PPM*x]
                spans=[[screen(a),screen(b)] for edge in bay['locked_edges'].values() for a,b in edge]
                # The rear corners used by the planner are intersections of
                # measured lines. They need not be independently visible.
                tape=dict(corners_px=tape['corners_px'],mouth_side=tape['mouth_side'],
                          observed_corner_indices=[],observed_spans_px=spans,quality='stable',
                          consistent_frames=1,track_id=plan_id,source='selected_inner_edges')
            geometry=tuple(map(tuple,bay['corners'])) if bay else None
            key=(monday,plan_id,tuple(frame['ground_pose']),tuple(origin),frame['seq'] if surveyed else None,size,geometry)
        with self.planning_lock:
            preview=self.plan_cache.get(key)
            if preview is None:
                if monday:
                    preview=parking_dec07.reverse_preview(tape,size[1],*frame['body_dimensions_m'],
                                                         measured_width_m=size[0],straight_margin_m=.01,
                                                         origin_px=origin,maneuver=True,heading_choice='yaw:'+str(yaw))
                    preview['algorithm_version']=parking_dec07.VERSION
                    segments=preview['segments']
                    if preview['status']=='ready':
                        start=tuple(([(0.,0.,0.,'start')]+segments)[-2][:3])
                        handoff=dict(locked_bay=bay,start_ground_pose=frame['ground_pose'],
                                     dimensions=frame['body_dimensions_m'])
                        if not ParkingDrive.locked_remaining_route(handoff,start,(0.,0.,0.),pad=.01):
                            preview.update(status='straight_footprint_conflict',poses=[],segments=[],reverse_distance_m=None)
                else:
                    preview=reverse_preview(tape,self.bay_depth,*frame['body_dimensions_m'],
                                            measured_width_m=self.bay_width,straight_margin_m=0.,
                                            origin_px=origin,maneuver=True,heading_choice='yaw:'+str(yaw),
                                            docking_goal=(surveyed.depth-surveyed.target[0],-surveyed.target[1]) if surveyed else None,
                                            center_heading_limit=YAW_TOLERANCE-surveyed.yaw_error if surveyed else .065)
                preview.update(source_revision=frame['calibration_revision'],
                               reference_applied=(frame.get('straight_preview') or {}).get('reference_applied',False),
                               corner_fitted=bool(surveyed and not monday), plan_id=plan_id,edge_id=plan['edge_id'],slot_id=plan['slot_id'])
                if len(self.plan_cache)>=32:
                    self.plan_cache.clear()
                self.plan_cache[key]=preview
        with self.lock:
            if (not self.healthy(frame) or not self.healthy(self.frame) or plan_id not in self.ground.plans
                    or (not monday and self.frame['ground_slot_id']!=plan['slot_id'])):
                raise PlanUnavailable('plan_observation_expired', '选边已保留，正在用新的车位观测重新计算路线')
            if (self.valid_size_lock(plan,self.frame) is not locked
                    or (surveyed and current_size_conflict(self.frame,plan_id,plan['slot_id']))):
                raise PlanUnavailable('selected_size_unverified',BAY_SIZE_CONFLICT)
        return dict(frame,straight_preview=preview,plan_id=plan_id,footprint=self.hull,
                    geometry_profile=self.geometry_profile,metric_accepted=bool((self.qa or {}).get('accepted')),
                    size_lock=locked, corner_plan=plan if surveyed and not monday else None,
                    selected_bay=bay)

    def ground_snapshot(self, plan_id, mode, known_map=None):
        frozen = self.drive.active_preview(plan_id) if plan_id else None
        try:
            resolver = self.resolve_supervised_plan if mode=='vision_supervised' else self.resolve_plan
            planned=resolver(plan_id) if plan_id and frozen is None else None
            route_issue=None
        except ValueError as error:
            planned=None
            route_issue=dict(status=getattr(error,'status','route_planning_error'),detail=str(error))
        with self.lock:
            f=planned or self.frame
            current_epoch=self.ground.epoch
            same=bool(f and f['ground_epoch']==current_epoch)
            live=self.healthy(f)
            latest=self.ground.wheels[-1] if self.ground.wheels else None
            wheel_fresh=bool(latest and time.monotonic()-latest[0]<=.35)
            pose_live=bool(same and f['ground_pose'] and wheel_fresh)
            slot_id=f['ground_slot_id'] if same else None
            selected=self.ground.plans.get(plan_id)
            selected_verified=bool(mode=='vision_supervised' and planned and planned.get('selected_bay'))
            ground={'epoch':current_epoch,'pose':f['ground_pose'] if same else None,
                    'body_origin_px':f['body_origin_px'] if same else None,'slot_id':slot_id,
                    'slot_corners':self.ground.slots.get(slot_id),'selected':selected,
                    'selection_invalid':bool(plan_id and not selected),
                    'pose_live':pose_live,'observed':bool((slot_id or selected_verified) and live and pose_live),
                    'selected_verified':selected_verified,
                    'live_pose':self.ground.relative(latest[1]) if wheel_fresh else None}
            snapshot=self.selected_maps.get(plan_id) if selected else None
            ground['latest_choice_id']=self.latest_choice if self.latest_choice in self.ground.plans else None
            ground['map_id']=snapshot['id'] if snapshot else None
            observation=f.get('observations',{}).get(plan_id) if live and pose_live else None
            if selected:
                self.watch_plans={k:t for k,t in self.watch_plans.items() if time.monotonic()-t<2}
                if len(self.watch_plans)<4 or plan_id in self.watch_plans:
                    self.watch_plans[plan_id]=time.monotonic()
            ground['observation']=observation
            current=self.frame
            current_size=None
            if (self.healthy(current) and current['ground_epoch']==current_epoch
                    and current['ground_pose'] and wheel_fresh):
                current_size=bound_size_evidence(current,current.get('size_evidence'),plan_id=None,
                                                 slot_id=current.get('ground_slot_id'))
            ground['candidate_size_evidence']=current_size
            ground['candidate_tape']=f.get('candidate_tape') if live and pose_live else None
            ground['occluded_outline']=f.get('occluded_outline') if live else None
            ground['reference_target']=f.get('reference_target') if live else None
            ground['size_evidence']=(observation or {}).get('size_evidence') if selected else current_size
            ground['can_select_size']=bool(current_size and current.get('wheel_stream') and self.measured_size(
                current,current_size,plan_id=None,slot_id=current.get('ground_slot_id')))
            ground['corner_candidate']=bool(self.healthy(current) and wheel_fresh and current.get('corner_candidate')
                                            and not (current_size or {}).get('conflict'))
            ground['expected_width_m']=self.bay_width
            ground['expected_depth_m']=self.bay_depth
            ground['shadow_advice']=f.get('shadow_advice',{}).get(plan_id) if observation else None
            ground['map']=snapshot if snapshot and known_map!=snapshot['id'] else None
            ground['vision_mode']=self.geometry_profile['mode']
            mask=self.video_mask
            source=self.ground.source
            if same and source and mask and mask[:2]==(source[0],source[2]):
                ground['blind_polygons_px']=mask[3]
            frame_age=max(0.,time.monotonic()-f['captured']) if same else None
            wall=time.time()
            return {'source':'live','mode':mode,'capture_stamp':f['captured'] if same else None,'server_wall_ms':wall*1000,'image_live':live,'image_seq':f['seq'] if same else None,
                    'frame_seq':f['seq'] if live else None,'image_time':f['time'] if same else None,
                    'source_seq':f.get('source_seq') if same else None,
                    'captured_wall_ms':(wall-frame_age)*1000 if same else None,
                    'frame_age_s':frame_age,
                    'route_issue':route_issue,
                    'parking_preview':(frozen if frozen is not None else planned['straight_preview'] if planned else
                                       self.vision_preview(f,'pick') if same and not plan_id else None),
                    'ground':ground,'vehicle_dimensions_m':self.dimensions,'motion_authorized':False}

    def reference_preview(self, scene, epoch, identity, edge, max_age=.45):
        ground=scene['ground']
        ref=ground.get('reference_target') or {}
        outline=ground.get('occluded_outline') or {}
        if (not scene['image_live'] or scene['frame_age_s']>max_age or epoch!=ground['epoch']
                or identity!=ref.get('id') or self.drive.task):
            return {'status':'reference_unavailable'}
        if (ref.get('state')=='observed' and ground['observed']
                and ground['slot_id']==ref.get('slot_id')):
            spans=[to_image(span,ground['pose'],ground['body_origin_px'])
                   for line in (ground['candidate_tape'] or {}).get('edges',()) for span in line['segments']]
            return self.preview_rectangle(ref['corners_px'],edge,ground['body_origin_px'],spans,identity)
        if ref.get('state')!='reference' or not outline.get('basis'):
            return {'status':'reference_unavailable'}
        order=match_corners(ref['corners_px'],outline['corners_px'])
        if order is None:
            return {'status':'reference_unavailable'}
        points=np.asarray(outline['corners_px'])[list(order)]
        return self.preview_rectangle(points,edge,ground['body_origin_px'],outline['spans_px'],identity)

    def preview_rectangle(self, points, edge, origin, spans, identity):
        points=np.asarray(points)
        a,b=points[(edge+2)%4],points[(edge+3)%4]
        entry=(points[edge]+points[(edge+1)%4])/2
        delta=entry-(a+b)/2
        dx,dy=b-a
        yaw=math.atan2(-delta[0],-delta[1])
        width=math.hypot(dx,dy)/PPM
        depth=float(np.linalg.norm(delta))/PPM
        tape=dict(corners_px=[a.tolist(),b.tolist()],mouth_side=1 if -dy*delta[0]+dx*delta[1]>0 else -1,
                  observed_spans_px=spans,observed_corner_indices=[],quality='reference',
                  consistent_frames=2,track_id=identity,source='display_only')
        with self.planning_lock:
            plan=parking_dec07.reverse_preview(tape,depth,*self.dimensions[:2],measured_width_m=width,
                                               straight_margin_m=.01,origin_px=origin,
                                               maneuver=True,heading_choice='yaw:'+str(yaw))
        plan.pop('segments',None)
        return dict(plan,mode='simulation_only',motion_authorized=False)

    def recent_reference_scene(self, scene, epoch, identity):
        ground=scene['ground']
        ref=ground.get('reference_target') or {}
        if ground['epoch']!=epoch or ref.get('id')!=identity or ref.get('state')!='held':
            return scene
        with self.lock:
            now=time.monotonic()
            for frame,_,_ in reversed(self.frame_archive):
                previous=frame.get('reference_target') or {}
                age=now-frame['captured']
                if age>.8:
                    break
                if (frame['ground_epoch']==epoch and previous.get('id')==identity
                        and previous.get('state') in ('reference','observed')):
                    prior_pose,current_pose=frame['ground_pose'],ground['pose']
                    if (prior_pose and current_pose and
                            (math.dist(prior_pose[:2],current_pose[:2])>.03
                             or abs(math.remainder(prior_pose[2]-current_pose[2],2*math.pi))>.06)):
                        return scene
                    return dict(scene,frame_age_s=age,image_seq=frame['seq'],
                                ground=dict(ground,pose=prior_pose,body_origin_px=frame['body_origin_px'],
                                            reference_target=previous,observed=bool(frame['ground_slot_id'] and prior_pose),
                                            slot_id=frame['ground_slot_id'],occluded_outline=frame.get('occluded_outline'),
                                            candidate_tape=frame.get('candidate_tape')))
        return scene

    def playback(self, scene, plan_id=None, reference_epoch=None, reference_id=None, edge=None):
        """Return a route and its own immutable BEV for display only."""
        ground=scene['ground']
        if self.drive.task:
            return {'status':'task_active'}
        if plan_id and not ground['selected']:
            return {'status':'selected_plan_unavailable'}
        if not scene['image_live']:
            return {'status':'preview_frame_expired'}
        snapshot=None
        if plan_id:
            plan=scene['parking_preview']
            kind='formal'
            if not plan:
                issue=scene.get('route_issue') or {}
                if issue.get('status') in ('selected_size_conflict','route_planning_error'):
                    return issue
                if scene['mode']!='vision_supervised':
                    return issue or {'status':'reference_unavailable'}
                kind='reference'
                selected=ground['selected']
                observation=ground.get('observation') or {}
                if observation.get('conflicting_seed') or observation.get('registration_issue')=='measured_size_mismatch':
                    return {'status':'selected_size_conflict'}
                pose=ground['pose']
                origin=ground['body_origin_px']
                local=observation.get('source')=='visual' and not observation.get('registration_issue')
                if ground['pose_live'] and (local or ground['slot_id']==selected['slot_id']):
                    points=to_image(selected['corners'],pose,origin)
                    spans=[to_image(span,pose,origin) for line in observation.get('edges',())
                           for span in line['segments']] if local else []
                else:
                    with self.lock:
                        snapshot=self.selected_maps.get(plan_id)
                    if (not snapshot or snapshot['epoch']!=ground['epoch'] or not ground['pose_live']
                            or not 0<=time.monotonic()-snapshot['captured']<=15
                            or math.dist(pose[:2],snapshot['pose'][:2])>.03
                            or abs(math.remainder(pose[2]-snapshot['pose'][2],2*math.pi))>.06):
                        return {'status':'preview_frame_expired'}
                    current_ref=ground.get('reference_target')
                    if current_ref and match_corners(to_image(selected['corners'],pose,origin),
                                                     current_ref['corners_px']) is None:
                        return {'status':'reference_unavailable'}
                    origin=snapshot['body_origin_px']
                    points=to_image(selected['corners'],snapshot['pose'],origin)
                    spans=[]
                plan=self.preview_rectangle(points,selected['edge_id'],origin,spans,plan_id)
        elif reference_id and scene['mode']=='vision_supervised' and edge in range(4):
            kind='reference'
            accepted=self.recent_reference_scene(scene,reference_epoch,reference_id)
            plan=self.reference_preview(accepted,reference_epoch,reference_id,edge,
                                        max_age=.8 if accepted is not scene else .45)
            scene=accepted
            ground=scene['ground']
        else:
            return {'status':'select_heading'}

        if plan['status']!='ready':
            return {'status':plan['status']}
        epoch=ground['epoch']
        seq=snapshot['seq'] if snapshot else scene['image_seq']
        jpeg=snapshot['jpeg'] if snapshot else self.frame_image(epoch,seq,'full')
        if not jpeg:
            return {'status':'preview_frame_expired'}
        return dict(status='ready',kind=kind,epoch=epoch,image_seq=seq,
                    body_origin_px=snapshot['body_origin_px'] if snapshot else ground['body_origin_px'],
                    blind=snapshot['blind'] if snapshot else ground.get('blind_polygons_px',[]),
                    jpeg=jpeg if snapshot else base64.b64encode(jpeg).decode('ascii'),
                    plan={k:v for k,v in plan.items() if k not in ('segments','plan_id')},
                    motion_authorized=False)

    def drive_frame(self,heading="auto"):
        with self.lock:
            f = self.frame
            f = f if self.healthy(f) else None
        if heading=="auto" or f is None:
            return f
        return dict(f,straight_preview=self.vision_preview(f,heading))

    def start_readiness(self, mode='radar_assisted', heading='auto', plan_id=None):
        active = self.drive.status()
        if active['task']:
            return {'can_start': False, 'mode': active['task']['mode'], 'blockers': [],
                    'drive': active, 'route_status': 'executing', 'route_detail': None,
                    'plan_id': active['task']['plan_id']}
        vision_mode = mode in ('vision_supervised','autonomous')
        route_status = route_detail = None
        if vision_mode:
            try:
                resolver = self.resolve_supervised_plan if mode=='vision_supervised' else self.resolve_plan
                frame=resolver(plan_id,heading) if plan_id else self.drive_frame('pick')
            except ValueError as exc:
                frame=None
                route_status=exc.status if isinstance(exc,PlanUnavailable) else 'route_planning_error'
                route_detail=str(exc)
            preview=frame['straight_preview'] if frame else None
        else:
            _,cloud,_,preview = self.fusion_inputs(DEFAULT_PREVIEW_DEPTH_M)
            lidar_online = self.summary()['lidar']['online']
        with self.lock:
            now = time.monotonic()
            supervisor = self.supervisor_status
            supervisor = supervisor[1] if supervisor and now-supervisor[0] < .85 else None
            qa = self.qa or {}
            mount = self.mount or {}
        blocked = []
        if vision_mode and not plan_id:
            blocked.append('select_physical_edge')
        if mode=='autonomous':
            blocked.extend(self.autonomy.blockers())
        if vision_mode and preview and preview['status']=='already_in_slot':
            blocked.append('projected_footprint_already_inside')
        elif not preview or preview['status'] != 'ready' or (len(preview['observed_corner_indices']) != 2
                and not (mode=='vision_supervised' and (frame.get('selected_bay') or preview.get('corner_fitted')))):
            blocked.append('straight_route_unverified' if vision_mode else 'slot_or_route_unverified')
        if not vision_mode and not qa.get('accepted'):
            blocked.append('metric_bev_unverified')
        if vision_mode:
            blocked.extend(self.drive.chassis_blockers())
        if not vision_mode:
            if not lidar_online:
                blocked.append('lidar_offline')
            elif cloud is None or not mount.get('mount_verified'):
                blocked.append('lidar_ground_unverified')
            blocked.append('clearance_unverified')
        if not vision_mode:
            if not supervisor:
                blocked.append('supervisor_unavailable')
            elif 'sdk_estop_active' in supervisor.get('blockers', ()):
                blocked.append('chassis_estop_active')
        drive = self.drive.status()
        if not vision_mode or not drive['available']:
            blocked.append('execution_unavailable')
        elif not drive['owned']:
            blocked.append('parking_control_required')
        elif drive['phase'] not in ('ready','complete','pending') and 'chassis_estop_active' not in blocked:
            blocked.append('parking_not_ready')
        return {'can_start': not blocked, 'mode':mode, 'blockers': blocked, 'drive':drive,
                'route_status': preview['status'] if preview else route_status, 'route_detail':route_detail,
                'plan_id':plan_id}

    def slot_preflight(self):
        """Sample fresh stationary scans after the request; never issue motion."""
        if not self.preflight_lock.acquire(blocking=False):
            return {'state':'unknown','reason':'busy','scans':0}
        try:
            started = time.monotonic()
            scans = []
            stamps = set()
            visual = None
            last_visual = 0.
            height_reference = 'nominal'
            last_stationary_interval = None
            pose_missing = False
            with self.lock:
                mount, tf = self.mount, self.mount_tf
            while time.monotonic()-started < 3.25 and len(scans)<SCAN_COUNT:
                frame,_,_,preview = self.fusion_inputs(DEFAULT_PREVIEW_DEPTH_M,planned=False)
                if frame and preview and preview['observed_corner_indices']==[0,1]:
                    corners = np.asarray(preview['slot_corners_px'])
                    if visual is None:
                        visual = (preview['track_id'], corners, frame['calibration_revision'])
                    elif (frame['calibration_revision']!=visual[2]
                          or np.linalg.norm(corners-visual[1],axis=1).max()>9):
                        return {'state':'unknown','reason':'slot_moved','scans':len(scans)}
                    last_visual = frame['received']
                if visual is None or time.monotonic()-last_visual>1.1:
                    self.shutdown.wait(.055)
                    continue
                with self.lock:
                    now = time.monotonic()
                    since = self.stationary_since
                    pose = self.pose_status
                    pose = pose[1] if pose and now-pose[0]<.50 else None
                    candidates = list(self.projected_clouds)
                if pose and pose.get('wheel_fresh') and pose.get('stationary') is False:
                    return {'state':'unknown','reason':'vehicle_not_stationary','scans':len(scans)}
                if not pose or not pose.get('wheel_fresh') or since is None:
                    scans.clear()
                    stamps.clear()
                    pose_missing = True
                    self.shutdown.wait(.055)
                    continue
                if last_stationary_interval!=since:
                    scans.clear()
                    stamps.clear()
                    last_stationary_interval = since
                pose_missing = False
                polygon = [pose_ground(point) for point in visual[1]]
                for row in candidates:
                    arrival, age, _, _, xyz, _, _, stamp = row
                    if (stamp in stamps or arrival<max(started,since) or xyz is None or len(xyz)<1000
                            or not -.05<=age or now-arrival+age>MAX_CLOUD_AGE_S):
                        continue
                    stamps.add(stamp)
                    points, height_reference = candidate_floor_heights(xyz[xyz[:,2]<=MAX_OBSTACLE_Z_M],mount,tf)
                    scans.append(slot_clusters(points,polygon,max_height=MAX_OBSTACLE_Z_M))
                    if len(scans)==SCAN_COUNT:
                        break
                if len(scans)<SCAN_COUNT:
                    self.shutdown.wait(.055)
            result = confirm_clusters(scans)
            if result['state']!='occupied_candidate':
                if visual is None or time.monotonic()-last_visual>1.1:
                    result.update(state='unknown',reason='visual_unavailable')
                elif pose_missing:
                    result.update(state='unknown',reason='pose_unavailable')
                elif len(scans)<SCAN_COUNT:
                    result['reason'] = 'insufficient_clouds'
            result.update(track_id=visual[0] if visual else None,height_reference=height_reference,alignment_verified=False,
                          clearance_verified=False,motion_authorized=False)
            return result
        finally:
            self.preflight_lock.release()

    def summary(self):
        with self.lock:
            now = time.monotonic()
            p = self.points
            cloud = {} if p is None else {k:v for k,v in p.items() if k not in ("points","received")}
            cloud["online"] = bool(p and now-p["received"]<1.5)
            cloud["error"] = self.lidar_error
            cloud["mount_tf"] = self.mount_tf if cloud["online"] else None
            f = self.frame
            error = self.camera_error or self.video_error
            missing = [f"{label}（{camera.get('port') or '未识别'}）：{camera.get('error') or '等待新帧'}"
                       for corner, label in zip(("front_left", "front_right", "rear_left", "rear_right"),
                                                ("左前", "右前", "左后", "右后"))
                       if (camera := self.cameras.get(corner)) and camera.get("online") is False]
            return {
                "bev": {"online":bool(f and not error and not missing and now-f["received"]<1.5), "seq":f["seq"] if f else None,
                        "error":"；".join(missing) if missing else error, "cameras":self.cameras, "workbench":self.origin},
                "lidar":cloud,
                "qa":self.qa,
                "floor":self.mount if cloud["online"] else None,
                "pose": self.pose_status[1] if self.pose_status and now-self.pose_status[0]<.8 else None,
                "vehicle_dimensions_m": self.dimensions,
            }


class PreviewServer(ThreadingHTTPServer):
    request_queue_size = 48
    daemon_threads = True

    def get_request(self):
        conn, addr = super().get_request()
        conn.settimeout(9)
        return conn, addr


class Handler(BaseHTTPRequestHandler):
    server_version = "ParkingInspection/1.0"

    def log_message(self,*_):
        pass

    def reply(self, code, body, media, headers=None):
        self.send_response(code)
        self.send_header("Content-Type", media)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options","nosniff")
        ancestor = f"http://{self.server.server_address[0]}:8765"
        self.send_header("Content-Security-Policy",f"default-src 'self'; img-src 'self' blob: data:; frame-ancestors {ancestor}")
        for key,value in (headers or {}).items():
            self.send_header(key,value)
        self.end_headers()
        self.wfile.write(body)

    def answer(self, value, code=200, headers=None):
        body = json.dumps(value,ensure_ascii=False,allow_nan=False,separators=(",",":")).encode()
        headers = {"Vary":"Accept-Encoding", **(headers or {})}
        if len(body)>4000 and "gzip" in self.headers.get("Accept-Encoding","").lower():
            body = gzip.compress(body, compresslevel=2, mtime=0)
            headers["Content-Encoding"] = "gzip"
        self.reply(code,body,"application/json; charset=utf-8",headers)

    def do_GET(self):
        route = urlsplit(self.path)
        data = self.server.data
        try:
            if route.path == '/' and not ipaddress.ip_address(self.client_address[0]).is_loopback:
                self.reply(302,b'','text/plain',{'Location':f'http://{self.server.server_address[0]}:8765/#parking'})
                return
            if route.path in FILES:
                name, mime = FILES[route.path]
                self.reply(200,(ROOT/"dashboard"/name).read_bytes(),mime)
                return
            if route.path == "/api/state":
                self.answer(data.summary())
                return
            if route.path == '/api/parking/history':
                run_id=parse_qs(route.query).get('id',[None])[0]
                result=data.drive.history(run_id)
                self.answer(result if result is not None else {'error':'没有这次泊车记录'},
                            200 if result is not None else 404)
                return
            if route.path == '/api/parking/readiness':
                params = parse_qs(route.query)
                mode = params.get('mode',['radar_assisted'])[0]
                heading = params.get('heading',['auto'])[0]
                try:
                    parse_parking_heading(heading,allow_pick=True)
                except ValueError as exc:
                    self.answer({'error':str(exc)},400)
                    return
                if mode not in PARKING_MODES:
                    self.answer({'error':'未知泊车模式'},400)
                    return
                self.answer(data.start_readiness(mode,heading,params.get("plan_id",[None])[0]))
                return
            if route.path == '/api/parking/live.mjpeg':
                self.video_stream()
                return
            if route.path == '/api/parking/frame.jpg':
                params=parse_qs(route.query)
                raw=params.get('seq',[''])[0]
                try:
                    tier=video_tier(params,self.server.low_bandwidth)
                except ValueError as exc:
                    self.answer({'error':str(exc)},400)
                    return
                body=(data.frame_image(params.get('epoch',[''])[0],int(raw),tier)
                      if re.fullmatch(r'[0-9]{1,16}',raw) else None)
                if body is None:
                    self.answer({'error':'该序号的实拍帧已过期'},404)
                else:
                    self.reply(200,body,'image/jpeg')
                return
            if route.path == "/api/fusion":
                query = parse_qs(route.query)
                scene = query.get('scene', ['live'])[0]
                mode = query.get('mode',['radar_assisted'])[0]
                if mode not in PARKING_MODES:
                    self.answer({'error':'未知泊车模式'},400)
                    return
                heading = query.get('heading',['auto'])[0]
                try:
                    parse_parking_heading(heading,allow_pick=True)
                except ValueError as exc:
                    self.answer({'error':str(exc)},400)
                    return
                if mode in ('vision_supervised','autonomous') and scene=='live' and query.get('meta')==['1']:
                    plan_id=query.get('plan_id',[None])[0]
                    playback=query.get('preview')==['1']
                    snapshot=data.ground_snapshot(plan_id,mode,plan_id if playback else query.get('map',[None])[0])
                    identity=query.get('reference_id',[None])[0]
                    edge=query.get('reference_edge',[''])[0]
                    if playback:
                        self.answer(data.playback(snapshot,plan_id,query.get('reference_epoch',[None])[0],
                                                  identity,int(edge) if edge in ('0','1','2','3') else None))
                        return
                    if mode=='vision_supervised' and identity and edge in ('0','1','2','3'):
                        snapshot['reference_preview']=data.reference_preview(
                            snapshot,query.get('reference_epoch',[None])[0],identity,int(edge))
                    self.answer(snapshot)
                    return
                if mode in ('vision_supervised','autonomous') and scene=='live':
                    self.answer(data.vision_snapshot(self.server.low_bandwidth,heading))
                    return
                if scene in ('inside', 'outside'):
                    preview = self.server.fusion_replay['parking_preview']
                    polygon = preview['slot_corners_px']
                    points, center = demo_cloud(polygon, box_inside=scene == 'inside')
                    viz = overlay_points(points, polygon, (500,180,220,80))
                    self.answer({**self.server.fusion_replay, 'source': 'demo', 'overlay': viz, 'box_center_px': center,
                                 'alignment_verified': False, 'occupancy': 'unknown'})
                    return
                try:
                    depth = float(query.get('depth', [str(DEFAULT_PREVIEW_DEPTH_M)])[0])
                    if scene != 'live' or not .62 <= depth <= 1.15:
                        raise ValueError('invalid preview')
                except ValueError:
                    self.answer({'error': '请选择实时、框内模拟或框外模拟，深度范围 0.62–1.15 m'},400)
                    return
                self.answer(data.fusion_snapshot(depth, self.server.low_bandwidth))
                return
            if route.path == "/api/report":
                self.answer(data.summary(),headers={"Content-Disposition":'attachment; filename="parking-inspection.json"'})
                return
            if route.path == "/stream.mjpeg":
                self.stream()
                return
            if route.path == "/api/coverage.png":
                with data.lock:
                    mask = data.coverage
                if mask:
                    self.reply(200,mask,"image/png")
                else:
                    self.answer({"error":"尚无覆盖证据"},503)
                return
            if route.path in ("/api/frame", "/api/points"):
                with data.lock:
                    current = data.frame if route.path == "/api/frame" else data.points
                    packet = current.copy() if current and time.monotonic()-current["received"]<1.5 else None
                if packet is None:
                    self.answer({"error":"等待实时数据"},503)
                    return
                query = parse_qs(route.query)
                requested = query.get("after", [""])[0]
                depth = DEFAULT_PREVIEW_DEPTH_M
                if route.path == "/api/frame":
                    try:
                        depth = float(query.get("depth", [str(DEFAULT_PREVIEW_DEPTH_M)])[0])
                        if not .62 <= depth <= 1.15:
                            raise ValueError("depth outside preview limits")
                    except ValueError:
                        self.answer({"error":"模拟深度应在 0.62–1.15 m"},400)
                        return
                if re.fullmatch(r"[0-9]{1,15}",requested) and int(requested)==packet["seq"]:
                    self.reply(204,b"","text/plain")
                    return
                packet.pop("received")
                packet.pop("_display_plans",None)
                if "jpeg" in packet:
                    geometry_only=query.get('geometry_only')==['1']
                    if not geometry_only:
                        packet['parking_preview']=data.route_preview(current,depth)
                    full_jpeg, small_jpeg = packet.pop("jpeg"), packet.pop("jpeg_wifi")
                    packet["jpeg_b64"] = base64.b64encode(small_jpeg if self.server.low_bandwidth else full_jpeg).decode("ascii")
                    packet["image_pixels"] = 360 if self.server.low_bandwidth else 600
                    tape = packet.pop("partial_tape")
                    packet.pop("straight_preview",None)
                    length,width = packet.pop("body_dimensions_m")
                    if not geometry_only and tape is not None and depth != DEFAULT_PREVIEW_DEPTH_M:
                        packet["parking_preview"] = measured_preview(tape,depth,length,width)
                        packet["parking_preview"]["source_revision"] = packet["calibration_revision"]
                elif self.server.low_bandwidth:
                    packet["points"] = packet["points"][::3]
                self.answer(packet)
                return
            self.answer({"error":"path not found"},404)
        except (BrokenPipeError,ConnectionResetError,TimeoutError):
            pass

    def do_POST(self):
        endpoint = urlsplit(self.path).path
        if not ipaddress.ip_address(self.client_address[0]).is_loopback:
            self.answer({'error':'请通过主 WebUI 操作泊车'},403)
            return
        origin = self.headers.get('Origin')
        if origin and origin != 'http://'+self.headers.get('Host',''):
            self.answer({'error':'跨站控制请求已拒绝'},403)
            return
        action = endpoint.removeprefix('/api/parking/control/') if endpoint.startswith('/api/parking/control/') else ''
        if action:
            if action not in ('acquire','attach','detach','heartbeat','estop','reset','release','jog','pause','resume','confirm_terminal'):
                self.answer({'error':'path not found'},404)
                return
            try:
                size = int(self.headers.get('Content-Length','0'))
                if not 0 < size <= 512 or self.headers.get_content_type() != 'application/json':
                    raise ValueError('无效控制请求')
                body = json.loads(self.rfile.read(size))
                if not isinstance(body,dict):
                    raise ValueError('无效控制请求')
                self.answer(self.server.data.drive.action(action,body))
            except (ValueError,OSError,KeyError,TypeError) as exc:
                self.answer({'error':str(exc)},409)
            return
        if endpoint not in ('/api/parking/start','/api/parking/preflight','/api/parking/select'):
            self.answer({'error':'path not found'},404)
            return
        try:
            size = int(self.headers.get('Content-Length','0'))
            if not 0 < size <= 512 or self.headers.get_content_type() != 'application/json':
                raise ValueError('invalid request')
            payload = json.loads(self.rfile.read(size))
            if not isinstance(payload,dict) or (endpoint=='/api/parking/start' and payload.get('confirm_clear') is not True):
                raise ValueError('confirmation missing')
            if endpoint=='/api/parking/select':
                try:
                    self.answer(self.server.data.select_ground_edge(payload))
                except (ValueError,KeyError,TypeError) as exc:
                    self.answer({'error':str(exc)},409)
                return
            mode = payload.get('mode','radar_assisted')
            if mode not in PARKING_MODES or (mode!='radar_assisted' and endpoint=='/api/parking/preflight'):
                raise ValueError('invalid mode')
        except (ValueError, TimeoutError):
            self.answer({'started':False,'error':'需要明确确认现场安全'},400)
            return
        if mode in ('vision_supervised','autonomous'):
            try:
                if not isinstance(payload.get('plan_id'),str):
                    raise PlanUnavailable('select_heading', '请先选择车位边')
                if mode=='autonomous':
                    blockers=self.server.data.autonomy.blockers()
                    if blockers:
                        self.answer({'started':False,'blockers':blockers,'error':'自主泊车条件未满足'},409)
                        return
                result = self.server.data.drive.action('start',payload)
                self.answer({**result,'started':True},202)
            except (ValueError,OSError,KeyError,TypeError) as exc:
                self.answer({'started':False,'error':str(exc)},409)
            return
        result = self.server.data.slot_preflight()
        if endpoint=='/api/parking/preflight':
            self.answer(result)
            return
        readiness = self.server.data.start_readiness()
        if result['state']=='occupied_candidate':
            readiness['blockers'].insert(0,'slot_occupancy_cluster')
        self.answer({**readiness,'preflight':result,'started':False},409)

    def video_stream(self):
        data=self.server.data
        if not data.subscribers.acquire(blocking=False):
            self.answer({'error':'实时视频连接已满'},503)
            return
        try:
            tier=video_tier(parse_qs(urlsplit(self.path).query),self.server.low_bandwidth)
            # The public proxy's normal live stream uses the historical wifi
            # alias. Still-image requests retain their explicit quality tiers.
            if tier=='wifi':
                tier='full'
        except ValueError as exc:
            data.subscribers.release()
            self.answer({'error':str(exc)},400)
            return
        with data.changed:
            data.video_users[tier]+=1
            data.changed.notify_all()
        try:
            self.send_response(200)
            self.send_header('Content-Type','multipart/x-mixed-replace; boundary=parking')
            self.send_header('Cache-Control','no-store')
            self.end_headers()
            previous=None
            while not data.shutdown.is_set():
                with data.changed:
                    def advanced():
                        video=data.video_frame
                        return (data.shutdown.is_set() or (video and tier in video[1] and
                                (video[0]['epoch'],video[0]['seq'])!=previous))
                    if not data.changed.wait_for(advanced,1.) or data.shutdown.is_set():
                        return
                    meta,views=data.video_frame
                    previous=(meta['epoch'],meta['seq'])
                    age=time.monotonic()-meta['captured']
                    source=data.ground.source
                    sample=data.camera_sample
                    if (meta['epoch']!=data.ground.epoch or data.video_error or not 0<=age<=.5
                            or not source or not sample or source[0]!=data.origin or sample[0]!=data.origin
                            or sample[2][:2]!=(source[-1],source[-2])):
                        continue
                meta=dict(meta,frame_age_s=age,captured_wall_ms=(time.time()-age)*1000,
                          quality=tier,video_pixels=VIDEO_TIERS[tier][0])
                meta.pop('captured')
                info=json.dumps(meta,separators=(',',':'),allow_nan=False)
                image=views[tier]
                header=(f"--parking\r\nContent-Type: image/jpeg\r\nContent-Length: {len(image)}\r\n"
                        f"X-Parking-Frame: {info}\r\n\r\n").encode('ascii')
                self.wfile.write(header+image+b'\r\n')
        except (BrokenPipeError,ConnectionResetError,TimeoutError):
            pass
        finally:
            with data.changed:
                data.video_users[tier]-=1
                if not data.video_users[tier]:
                    del data.video_users[tier]
                data.changed.notify_all()
            data.subscribers.release()

    def stream(self):
        data = self.server.data
        if not data.subscribers.acquire(False):
            self.answer({"error":"视频连接已满"},503)
            return
        try:
            self.connection.settimeout(3)
            self.send_response(200)
            self.send_header("Content-Type","multipart/x-mixed-replace; boundary=bev")
            self.send_header("Cache-Control","no-store")
            self.end_headers()
            previous = 0
            while not data.shutdown.is_set():
                with data.changed:
                    data.changed.wait_for(lambda: data.shutdown.is_set() or
                        (data.frame and data.frame["seq"] != previous),timeout=2)
                    frame = data.frame
                if frame is None or time.monotonic()-frame["received"]>1.5:
                    return
                if frame["seq"] == previous:
                    continue
                previous = frame["seq"]
                jpg = frame["jpeg_wifi" if self.server.low_bandwidth else "jpeg"]
                self.wfile.write(b"--bev\r\nContent-Type: image/jpeg\r\nContent-Length: "+
                                 str(len(jpg)).encode()+b"\r\n\r\n"+jpg+b"\r\n")
        finally:
            data.subscribers.release()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hardware", action="store_true", required=True, help="Connect to the installed chassis and camera services")
    parser.add_argument("--bind",required=True,action="append")
    parser.add_argument("--port",type=int,default=18092)
    parser.add_argument("--low-bandwidth-bind",action="append",default=[])
    parser.add_argument("--workbench-port",type=int,default=18090)
    args = parser.parse_args()
    addresses = tuple(dict.fromkeys(map(ipaddress.IPv4Address,args.bind)))
    tailnet = ipaddress.IPv4Network("100.64.0.0/10")
    if (any((not a.is_private and a not in tailnet) or a.is_unspecified for a in addresses) or not 1024<=args.port<=65535
            or not 1024<=args.workbench_port<=65535):
        parser.error("supply explicit private bind addresses and valid ports")
    data = Data(args.workbench_port,addresses)
    from parking_autonomy import AutonomousSafety
    data.autonomy = AutonomousSafety(data)
    data.drive = ParkingDrive(data.drive_frame,data.shutdown,ROOT/'log/parking-runs.json',
                              resolve_plan=data.resolve_plan, resolve_supervised_plan=data.resolve_supervised_plan,
                              select_reobserved=data.select_reobserved, safety=data.autonomy.safety,
                              replan=data.autonomy.replan, verify_terminal=data.autonomy.verify_terminal,
                              blockers=data.autonomy.blockers)
    replay = json.loads((ROOT/'dashboard/replay/slot.json').read_text(encoding='utf-8'))
    recorded = replay['parking_preview']
    back = np.asarray(recorded['back_corners_px'])
    edge = back[1]-back[0]
    mouth = np.asarray(recorded['slot_corners_px'])[[0,3]].mean(axis=0)
    tape = dict(recorded, corners_px=recorded['back_corners_px'],
                mouth_side=1 if np.array([-edge[1],edge[0]]) @ (mouth-back.mean(axis=0)) > 0 else -1)
    replay['parking_preview'] = measured_preview(tape,DEFAULT_PREVIEW_DEPTH_M,*data.dimensions[:2])
    replay['parking_preview']['source_revision'] = recorded['source_revision']
    replay['jpeg_b64'] = base64.b64encode((ROOT/'dashboard/replay/slot.jpg').read_bytes()).decode('ascii')
    servers = []
    selector = DefaultSelector()
    for addr in addresses:
        try:
            server = PreviewServer((str(addr),args.port),Handler)
        except OSError as exc:
            print(f"Unable to bind {addr}: {exc}",flush=True)
            continue
        server.data = data
        server.fusion_replay = replay
        server.low_bandwidth = str(addr) in args.low_bandwidth_bind
        server.timeout = .35
        servers.append(server)
        selector.register(server,EVENT_READ)
        print(f"Parking inspector listening at http://{addr}:{args.port}/",flush=True)
    if not servers:
        parser.error("none of the requested addresses are available")

    def stop(_signal,_frame):
        data.shutdown.set()

    for sig in (signal.SIGINT,signal.SIGTERM):
        signal.signal(sig,stop)
    workers = [threading.Thread(target=worker,daemon=True)
               for worker in (data.video_loop,data.compose_video,data.wheel_loop,data.reacquire.run,
                              data.bev_loop,data.sensor_loop,data.drive.run)]
    for worker in workers:
        worker.start()
    try:
        while not data.shutdown.is_set():
            for key,_ in selector.select(timeout=.30):
                key.fileobj.handle_request()
    finally:
        data.shutdown.set()
        with data.changed:
            data.changed.notify_all()
        selector.close()
        for server in servers:
            server.server_close()
        for worker in workers:
            worker.join(3)


if __name__ == "__main__":
    main()
