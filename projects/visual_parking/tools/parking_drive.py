"""Parking execution and terminal evidence through the local chassis SDK."""
from collections import deque
import base64
import json
import math
import secrets
from statistics import median
import threading
import time
from urllib.error import HTTPError
from urllib.request import Request, ProxyHandler, build_opener

from corner_docking import CornerDock, FRAME_AGE as CORNER_FRAME_AGE, MAX_SPEED as CORNER_MAX_SPEED
from corner_docking import Survey, YAW_TOLERANCE
from ground_scene import local as relative_point, world
from parking_dec07 import VERSION as MONDAY_ALGORITHM
from bay_observation import MIN_VISIBLE_SPAN_PX, PPM, ReverseGuide
from automatic_parking.controller import pose_is_inside
from automatic_parking.parking_math import Slot, wrap
from automatic_parking.partial_slot import parse_parking_heading, slot_at_heading
from automatic_parking.pose_plan import _line_touches_body, slot_overlaps_body


OPERATOR_TIMEOUT = 1.5
LEASE_IDLE_TIMEOUT = 60.0
VISUAL_RECOVERY_TIMEOUT = 2.0
MANUAL_FINISH_TIMEOUT = 120.
DRIVE_SPEED_KEYS = ('linear_m_s','angular_rad_s','target_linear_m_s','target_angular_rad_s')
REVERSE_WAIT_STOPS = frozenset(('visual_consensus','missing_visual','partial_visual','delayed_visual','reacquired',
                               'target_consensus'))
REVERSE_CHANGED_GEOMETRY = frozenset(('boundary_clearance','size_mismatch','position_disagreement','target_conflict'))
CENTERING_CAPTURE_MAX_S = .35
CENTERING_ENTRY_GAP_M = .24
CENTERING_MAX_LINEAR_M_S = .025
CENTERING_MAX_ANGULAR_RAD_S = .10
BAY_SIZE_CONFLICT = '实测车位尺寸不符，已停用原路线，请重新选边'


def bound_size_evidence(frame, evidence, *, plan_id, slot_id):
    """Only accept a measurement bound to this image, calibration and wheel stream."""
    if not isinstance(evidence,dict) or not slot_id:
        return None
    if (evidence.get('plan_id')!=plan_id or evidence.get('slot_id')!=slot_id
            or evidence.get('epoch')!=frame.get('ground_epoch')
            or evidence.get('revision')!=frame.get('calibration_revision')
            or evidence.get('wheel_stream')!=frame.get('wheel_stream')
            or evidence.get('seq')!=frame.get('seq')
            or evidence.get('captured')!=frame.get('captured')):
        return None
    return evidence


def current_size_conflict(frame, plan_id, slot_id):
    if not frame:
        return False
    candidate=bound_size_evidence(frame,frame.get('size_evidence'),plan_id=None,
                                  slot_id=frame.get('ground_slot_id'))
    observed=(frame.get('observations') or {}).get(plan_id) or {}
    selected=bound_size_evidence(frame,observed.get('size_evidence'),plan_id=plan_id,slot_id=slot_id)
    # A new global proposal cannot veto a different, already locked bay.
    return bool((candidate and candidate['slot_id']==slot_id and candidate.get('conflict') is True)
                or (selected and selected.get('conflict') is True))


class FeedbackUnavailable(ValueError):
    """Feedback loss may recover without cancelling the active task."""


def slot_from_bev(preview):
    u,v = preview['current_pose']['center_px']
    a,b,c,d = [((v-y)/150,(u-x)/150) for x,y in preview['slot_corners_px']]
    return Slot(tuple((x+y)/2 for x,y in zip(a,d)),tuple((x+y)/2 for x,y in zip(b,c)),
                preview['width_nominal_m'])


class ReverseVision:
    """Bounded correction against the same slot in the task's odometry frame."""
    def __init__(self, frame, slot):
        self.origin = frame['straight_preview']['current_pose']['center_px']
        self.revision = frame.get('calibration_revision')
        self.target_id = frame.get('ground_slot_id')
        self.epoch = frame.get('ground_epoch')
        self.slot = slot
        self.manual_heading = frame['straight_preview'].get('heading_choice','auto')!='auto'
        self.seq = frame.get('seq')
        self.history = deque(maxlen=24)
        self.samples = deque(maxlen=3)
        self.bias = (0.,0.)
        self.warning = None

    def update(self, frame, stamp, pose, now):
        self.history.append((stamp,pose))
        if not frame or frame.get('seq')==self.seq:
            return self.bias
        self.seq = frame['seq']
        p = frame['straight_preview']
        image_stamp = frame.get('captured',-math.inf)
        if (not p or len(p['observed_corner_indices'])!=2
                or frame.get('ground_slot_id')!=self.target_id or frame.get('ground_epoch')!=self.epoch
                or frame.get('calibration_revision')!=self.revision
                or p['current_pose']['center_px']!=self.origin or not 0<=now-image_stamp<=.65):
            return self.bias
        sample_stamp,(x,y,yaw) = min(self.history,key=lambda item:abs(item[0]-image_stamp))
        if abs(sample_stamp-image_stamp)>.16:
            return self.bias
        seen = slot_from_bev(p)
        if self.manual_heading:
            seen = slot_at_heading(seen,self.slot.yaw+math.pi-yaw)
        target = seen.at(seen.length/2)
        c,s = math.cos(yaw),math.sin(yaw)
        observed = (x+target[0]*c-target[1]*s,y+target[0]*s+target[1]*c)
        expected = self.slot.at(self.slot.length/2)
        dx,dy = observed[0]-expected[0],observed[1]-expected[1]
        facing = self.slot.yaw+math.pi
        angle = wrap(seen.yaw+yaw-self.slot.yaw)
        c,s = math.cos(facing),math.sin(facing)
        side,along = -dx*s+dy*c,dx*c+dy*s
        # Ignore an unrelated candidate or a flipped interpretation of the box.
        if math.hypot(dx,dy)>.16 or abs(angle)>.32:
            return self.bias
        if self.samples and (image_stamp-self.samples[-1][0]>.75
                             or abs(side-self.samples[-1][1])>.028
                             or abs(wrap(angle-self.samples[-1][2]))>.08
                             or abs(along-self.samples[-1][3])>.035):
            self.samples.clear()
        self.samples.append((image_stamp,side,angle,along))
        if len(self.samples)<3:
            return self.bias
        side,angle = median(x[1] for x in self.samples),median(x[2] for x in self.samples)
        along = median(x[3] for x in self.samples)
        if abs(side)>.065 or abs(angle)>.17 or abs(along)>.085:
            self.warning = (side*100,along*100,math.degrees(angle))
            return self.bias
        self.warning = None
        self.bias = (.65*self.bias[0]+.35*max(-.025,min(.025,side)),
                     .65*self.bias[1]+.35*max(-.05,min(.05,angle)))
        return self.bias


class ParkingDrive:
    def __init__(self, preview, shutdown, archive=None, *, resolve_plan=None, resolve_supervised_plan=None, select_reobserved=None, safety=None, replan=None, verify_terminal=None, blockers=None):
        self.preview = preview
        self.select_reobserved = select_reobserved
        self.resolve_plan = resolve_plan
        self.resolve_supervised_plan = resolve_supervised_plan
        self.safety = safety
        self.replan = replan
        self.verify_terminal = verify_terminal
        self.blockers = blockers
        self.shutdown = shutdown
        self.lock = threading.Lock()
        self.ping_lock = threading.Lock()
        self.ping_owner = None
        self.ping_at = 0.
        self.missed_run = None
        self.http = build_opener(ProxyHandler({}))
        self.owner = self.token = self.task = None
        self.borrowed = False
        self.last_ping = 0.
        self.next_renew = 0.
        self.manual_until = 0.
        self.manual_seq = 0
        self.manual_finish = None
        self.phase = 'idle'
        self.message = ''
        self.events = deque(maxlen=36)
        self.archive = archive
        self.runs = self.read_runs()
        self.run_record = None

    def read_runs(self):
        if self.archive:
            try:
                data=json.loads(self.archive.read_text())
                return data if isinstance(data,list) else []
            except (OSError,ValueError):
                pass
        return []

    def history(self, run_id=None):
        with self.lock:
            if run_id:
                return next((r for r in self.runs if r['id']==run_id),None)
            return [{k:r[k] for k in ('id','started','ended','result','message','heading','terminal') if k in r}
                    for r in self.runs]

    def save_run(self, phase, message):
        run,self.run_record=self.run_record,None
        if run is None:
            return
        run.update(ended=time.time(),result=phase,message=message)
        self.runs=[run,*self.runs[:7]]
        if self.archive:
            try:
                tmp=self.archive.with_suffix('.tmp')
                tmp.write_text(json.dumps(self.runs,ensure_ascii=False))
                tmp.replace(self.archive)
            except OSError:
                self.record(phase,'本次复盘暂存于内存，写盘失败')

    def sdk(self, path, body=None, stream=None):
        headers = {'Content-Type': 'application/json', 'X-Parking-Writer': '1'}
        if stream is not None:
            headers['X-Wheel-Encoder-Stream'] = stream
        data = json.dumps(body).encode() if body is not None else None
        with self.http.open(Request('http://127.0.0.1:8765/api/'+path, data, headers), timeout=.22) as reply:
            return json.load(reply)

    @staticmethod
    def feedback(state):
        w = state.get('wheel_odometry') or {}
        try:
            p = tuple(float(w[k]) for k in ('x','y','yaw'))
            age = time.monotonic()-float(w['stamp'])
        except (KeyError,TypeError,ValueError) as exc:
            raise FeedbackUnavailable('等待新的双轮编码器反馈') from exc
        if (not state['service_online'] or state['simulation'] or state['can_state'] != 'up'
                or state['control_mode'] != 'webui' or state['control']['disable_error']
                or not w.get('fresh') or not w.get('stream') or not all(map(math.isfinite,p))
                or not 0 <= age <= .30
                or not all(state['motors'][side]['online'] for side in ('left','right'))):
            raise FeedbackUnavailable('底盘或双轮反馈不可用')
        return w,p

    def chassis_blockers(self):
        try:
            state = self.sdk('state')
        except (OSError, ValueError):
            return ['chassis_state_unavailable']
        drive = state.get('drive')
        if not isinstance(drive, dict) or not isinstance(state.get('control'), dict):
            return ['chassis_state_unavailable']
        blockers = ['chassis_estop_active'] if drive['emergency_stop'] else []
        if state['control']['disable_error']:
            blockers.append('chassis_disable_unconfirmed')
        try:
            wheel, _ = self.feedback(state)
        except FeedbackUnavailable:
            blockers.append('wheel_feedback_unverified')
        else:
            if wheel['stationary_s'] < .35 or any(drive[key] for key in
                    ('linear_m_s','angular_rad_s','target_linear_m_s','target_angular_rad_s')):
                blockers.append('vehicle_not_stationary')
        return blockers

    def remember_terminal(self, phase, message, verified=False, reason=""):
        self.run_record["terminal"] = dict(run_id=self.run_record["id"],phase=phase,
                message=message,verified=verified,reason=reason,ended=time.time())

    def record(self, phase, message):
        event={'time':time.strftime('%H:%M:%S'),'phase':phase,'message':message}
        if self.run_record:
            event['run_id'] = self.run_record['id']
        self.events.append(event)
        if self.run_record is not None:
            self.run_record['events'].append(event)

    def status(self):
        with self.lock:
            return dict(available=True, owned=bool(self.token), phase=self.phase,
                        message=self.message, events=list(reversed(self.events)),
                        terminal=(self.runs[0].get('terminal') if self.runs and not self.task else None),
                        manual_finish=(dict(run_id=self.manual_finish['run_id'],
                                            can_confirm=self.manual_finish['jogged'] and not self.manual_until
                                            and time.monotonic()<self.manual_finish['until'])
                                       if self.manual_finish else None),
                        task=({**{k:self.task[k] for k in ('run_id','plan_id','mode','revision','ground_epoch','start_ground_pose')},
                               'start_pose':self.task['start'], 'index':self.task['index'],'total':len(self.task['anchors'])-1,
                               'anchors':self.task['anchors'],'preview':self.run_record['preview'],
                               'remaining_m':self.task.get('remaining_m'),
                               'manual_takeover_available':self.phase=='paused' and self.task['mode']=='vision_supervised',
                               'auto_visual_recovery':bool(self.task.get('reverse_auto_recovery')),
                               'vision_hold':bool(self.task.get('vision_hold')),'guidance':self.task.get('guidance'),'geometry_mode':self.task.get('geometry_mode'),
                               'trace':list(self.run_record['trace'])}
                              if self.task and self.run_record else None))

    @property
    def last_ping(self):
        with self.ping_lock:
            return self.ping_at if self.ping_owner == self.owner else 0.

    @last_ping.setter
    def last_ping(self, stamp):
        with self.ping_lock:
            self.ping_owner, self.ping_at = self.owner, stamp

    def operator_heartbeat(self, body):
        with self.ping_lock:
            owner = self.owner
            session = body.get('session')
            if (not owner or not isinstance(session, str) or not session.isascii()
                    or not secrets.compare_digest(session, owner)):
                raise ValueError('本页面没有泊车控制权')
            now = time.monotonic()
            task = self.task
            if (task and task['mode'] == 'vision_supervised' and self.ping_owner == owner
                    and now - self.ping_at > OPERATOR_TIMEOUT):
                self.missed_run = task['run_id']
            self.ping_owner, self.ping_at = owner, now
        return {'ok': True, 'phase': self.phase}

    def active_preview(self, plan_id):
        with self.lock:
            if self.task and self.task['plan_id'] == plan_id and self.run_record:
                return self.run_record['preview']
            return None

    def action(self, action, body):
        if action == 'heartbeat':
            return self.operator_heartbeat(body)
        with self.lock:
            if action == 'attach':
                token = body.get('token')
                if not isinstance(token,str) or not token or not token.isascii():
                    raise ValueError('请先在本网页接管控制')
                if self.token:
                    if not self.borrowed or not secrets.compare_digest(self.token,token):
                        raise ValueError('泊车控制权已被占用')
                    self.sdk('control/heartbeat',{'token':token})
                    self.operator_heartbeat({'session':self.owner})
                    if self.task:
                        self.task.pop('detached',None)
                    return {'session':self.owner}
                try:
                    reply = self.sdk('parking-writer/attach',{'token':token})
                except HTTPError as exc:
                    info = json.load(exc)
                    raise ValueError(info.get('error','无法切换到泊车控制')) from exc
                self.borrowed,self.token = True,token
                self.manual_seq = 0
                self.owner = secrets.token_urlsafe(24)
                self.last_ping = time.monotonic()
                self.phase = 'owned' if reply['estop'] else 'ready'
                self.message = '本网页已接管'
                return {'session':self.owner}
            if action == 'acquire':
                if self.token:
                    raise ValueError('泊车控制权已被占用')
                state = self.sdk('state')
                drive = state['drive']
                if drive['enabled'] or any(drive[k] for k in
                        ('linear_m_s','angular_rad_s','target_linear_m_s','target_angular_rad_s')):
                    raise ValueError('请等车辆停稳且驱动失能')
                try:
                    self.token = self.sdk('control/acquire', {'owner':'泊车看板'})['token']
                except HTTPError as exc:
                    if exc.code==409:
                        raise ValueError('底盘已由其他页面接管') from exc
                    raise
                self.manual_seq = 0
                self.owner = secrets.token_urlsafe(24)
                self.last_ping = time.monotonic()
                self.phase,self.message = 'owned','控制权已取得'
                return {'session':self.owner}
            if not self.owner or not secrets.compare_digest(str(body.get('session','')).encode(),self.owner.encode()):
                raise ValueError('本页面没有泊车控制权')
            if action in ('reset','start','resume'):
                # An explicit request proves the page is present. Verify the SDK lease in
                # the same transaction so a delayed, separate browser ping cannot block it.
                self.sdk('control/heartbeat',{'token':self.token})
                self.last_ping = time.monotonic()
            if action == 'jog' and time.monotonic()-self.last_ping > OPERATOR_TIMEOUT:
                raise ValueError('等待看板控制连接恢复')
            autonomous = self.task and self.task['mode']=='autonomous'
            if action=='pause' and body.get('manual_finish') is True:
                return self.take_manual_finish(body)
            if action == 'pause' and autonomous:
                return {'ok':True,'phase':self.phase}
            if action == 'detach' and autonomous:
                self.task['detached']=True
                return {'ok':True,'phase':self.phase}
            if action == 'confirm_terminal':
                self.confirm_terminal(body)
            elif action == 'resume':
                if (not self.task or autonomous or self.phase!='paused'
                        or (body.get('replan_only') is not True and body.get('confirm_clear') is not True)):
                    raise ValueError('请在现场重新确认后继续')
                if body.get('replan_only') is True:
                    if body.get('run_id') != self.task['run_id']:
                        raise ValueError('任务已变更，请刷新泊车状态')
                    return self.replan_paused(body)
                if self.task.get('route_obsolete'):
                    raise ValueError('旧路线已偏离，等待实测车位重新规划')
                if self.task.get('vision_hold'):
                    guidance = (self.locked_guidance(self.task,self.preview(),time.monotonic())
                                if self.task.get('locked_bay') else
                                self.task['guide'].evaluate(self.preview(), self.task['last_local'], time.monotonic()))
                    if guidance['stop']:
                        raise ValueError(guidance['stop'])
                # The operator explicitly confirmed the pause, including any missed
                # interval recorded before this request. A later loss must latch anew.
                with self.ping_lock:
                    if self.missed_run == self.task['run_id']:
                        self.missed_run = None
                self.task['resume_requested']=True
            elif action == 'pause' and self.task and not autonomous:
                self.hold(self.task,time.monotonic(),'操作员已暂停')
            elif action == 'detach':
                self.finish('stopped','已离开泊车控制',release=True,
                            emergency=bool(self.task or self.manual_until))
                if self.phase == 'fault':
                    raise ValueError(self.message)
            elif action in ('estop','release','pause'):
                if action=='pause' and not (self.task or self.manual_until):
                    return {'ok':True,'phase':self.phase}
                self.finish('stopped',{'estop':'操作员急停','release':'已释放控制权',
                                       'pause':'页面离开，任务停止'}[action],release=action=='release')
                if self.phase == 'fault':
                    raise ValueError(self.message)
            elif action == 'jog':
                self.jog(body)
            elif action == 'reset':
                if body.get('confirm_clear') is not True:
                    raise ValueError('请先勾选现场安全确认')
                if self.task or self.phase=='manual':
                    raise ValueError('执行中')
                state = self.sdk('state')
                w,_ = self.feedback(state)
                if w['stationary_s'] < .35 or state['drive']['enabled']:
                    raise ValueError('复位前请等车辆停稳')
                self.sdk('drive/reset-emergency',{'token':self.token})
                try:
                    self.sdk('drive/command',{'token':self.token,'linear':0.,'angular':0.},w['stream'])
                except OSError:
                    self.finish('fault','复位后零速验证失败')
                    raise
                self.phase,self.message = 'ready','急停已复位，零速验证通过'
            elif action == 'start':
                self.start(body)
                return {'ok':True,'phase':self.phase,'run_id':self.task['run_id']}
            return {'ok':True,'phase':self.phase}

    @staticmethod
    def original_target_visible(task, frame, advice):
        if not (task.get('route_obsolete') and frame and advice.get('source')=='visual'
                and task.get('ground_slot_id') and task['guide'].streak>=3
                and frame.get('ground_slot_id')==task['ground_slot_id']
                and frame.get('ground_epoch')==task['ground_epoch']
                and frame.get('calibration_revision')==task['bev_revision']):
            return False
        obs = frame.get('observations',{}).get(task['plan_id']) or {}
        return len(obs.get('edges',[]))>=3 and len(obs.get('corners',[]))>=2

    def replan_paused(self, body):
        task = self.task
        if task.get('locked_bay'):
            raise ValueError('请结束当前任务，在实时画面核对车位后重新预演')
        if not self.select_reobserved or not task.get('vision_hold'):
            raise ValueError('当前任务没有可重算的实测车位')
        frame = self.preview()
        state = self.sdk('state')
        wheels, pose = self.feedback(state)
        drive = state['drive']
        if (wheels['stream'] != task['stream'] or wheels['stationary_s'] < .35 or drive['emergency_stop']
                or any(drive[k] for k in ('linear_m_s','angular_rad_s','target_linear_m_s','target_angular_rad_s'))):
            raise ValueError('重算前请等待车辆停稳并核对底盘状态')
        guide = task['guide']
        advice = guide.evaluate(frame,self.local_pose(task,pose),time.monotonic())
        if self.original_target_visible(task,frame,advice):
            chosen = dict(plan_id=task['plan_id'],epoch=task['ground_epoch'])
        elif advice['can_replan']:
            chosen = self.select_reobserved(frame, guide.recent_candidate, body.get('view_pose'))
            if chosen['plan_id'] == task['plan_id']:
                raise ValueError('新路线仍引用旧车位，请重新选边')
        else:
            raise ValueError('等待同一车位连续三帧重新定位')
        resolver = (self.resolve_supervised_plan or self.resolve_plan) if task['mode']=='vision_supervised' else self.resolve_plan
        new_frame = resolver(chosen['plan_id'])
        preview = (new_frame or {}).get('straight_preview') or {}
        if preview.get('status') != 'ready':
            raise ValueError('已找到车位，当前姿态暂无可用路线，请重新选边')
        self.finish('ready','旧路线已结束，新路线待现场确认',emergency=False)
        if self.phase != 'ready':
            raise ValueError(self.message)
        return dict(ok=True,phase=self.phase,selection=chosen)

    def jog(self, body):
        speed,turn=(.02,.08) if self.manual_finish else (.04,.16)
        directions = {'forward':(speed,0.),'reverse':(-speed,0.),
                      'left':(0.,turn),'right':(0.,-turn),'stop':(0.,0.)}
        direction, seq = body.get('direction'), body.get('seq')
        if self.task or self.phase not in ('ready','manual','complete','pending'):
            raise ValueError('请先复位急停，手动驾驶与自动泊车互斥')
        if type(seq) is not int or not isinstance(direction,str) or direction not in directions:
            raise ValueError('无效手动指令')
        if seq<=self.manual_seq:
            return
        self.manual_seq = seq
        try:
            if direction=='stop':
                self.sdk('drive/stop',{'token':self.token})
                self.manual_until = 0.
                self.phase,self.message = 'ready','已松开手动控制'
                return
            if body.get('confirm_clear') is not True:
                raise ValueError('请先勾选现场安全确认')
            state = self.sdk('state')
            w,_ = self.feedback(state)
            if state['drive']['emergency_stop']:
                raise ValueError('底盘急停有效')
            if self.manual_finish and (w['stream']!=self.manual_finish['stream']
                                      or time.monotonic()>=self.manual_finish['until']):
                raise ValueError('现场点动已失效，请重新确认车辆状态')
            linear,angular = directions[direction]
            self.manual_until = time.monotonic()+.34
            self.sdk('drive/command',{'token':self.token,'linear':linear,'angular':angular},w['stream'])
            if self.manual_finish:
                self.manual_finish['jogged']=True
            self.phase,self.message = 'manual','低速手动控制'
        except (OSError, ValueError, KeyError, TypeError):
            self.finish('fault','手动控制停止，请检查底盘与编码器')
            raise

    def start(self, body):
        if self.task or self.phase not in ('ready','complete','pending') or body.get('confirm_clear') is not True:
            raise ValueError('请确认现场净空，且无任务在运行')
        heading = body.get('heading','auto')
        parse_parking_heading(heading)
        mode=body.get('mode','vision_supervised')
        plan_id=body.get('plan_id')
        if mode not in ('vision_supervised','autonomous') or not isinstance(plan_id,str) or not plan_id or not self.resolve_plan:
            raise ValueError('请重新选择车位和路线')
        resolver = (self.resolve_supervised_plan or self.resolve_plan) if mode=='vision_supervised' else self.resolve_plan
        frame = resolver(plan_id,heading)
        if not frame or frame.get('plan_id',plan_id)!=plan_id:
            raise ValueError('选定的车位或路线已失效')
        size_lock=frame.get('size_lock')
        if size_lock and size_lock['revoked']:
            raise ValueError(BAY_SIZE_CONFLICT)
        p = frame['straight_preview'] if frame else None
        corner_plan = frame.get('corner_plan') if mode=='vision_supervised' else None
        survey = Survey.from_profile(frame.get('geometry_profile'), frame['calibration_revision']) if corner_plan else None
        measured_bay=frame.get('selected_bay') if mode=='vision_supervised' else None
        if not p or p['status'] != 'ready' or (len(p['observed_corner_indices']) != 2 and not (survey or measured_bay)):
            raise ValueError('等待新鲜车位边角与可用路线')
        if corner_plan and survey is None:
            raise ValueError('车位实测配置或相机标定已失效')
        segments = p['segments']
        if not segments or segments[-1][3]!='reverse':
            raise ValueError('缺少倒车入位段')
        anchors = [(0.,0.,0.,'start')]+segments
        distance = sum(math.dist(a[:2],b[:2]) for a,b in zip(anchors,anchors[1:]))
        turning = sum(abs(wrap(b[2]-a[2])) for a,b in zip(anchors,anchors[1:]))
        s = self.sdk('state')
        w,pose = self.feedback(s)
        if s['drive']['emergency_stop'] or any(s['drive'][k] for k in ('linear_m_s','angular_rad_s','target_linear_m_s','target_angular_rad_s')) or w['stationary_s'] < .35:
            raise ValueError('请先复位急停并确认底盘静止')
        start_pose=frame.get('pose_odom')
        if (not start_pose or len(start_pose)!=3 or not all(map(math.isfinite,start_pose))
                or not 0<=time.monotonic()-frame.get('captured',-math.inf)<=.90
                or frame.get('wheel_stream')!=w['stream'] or math.dist(pose[:2],start_pose[:2])>.02
                or abs(wrap(pose[2]-start_pose[2]))>.035):
            raise ValueError('起始位置或采集时间已变更，请重新预览')
        slot = slot_from_bev(p)
        task = dict(start=tuple(start_pose), anchors=anchors, index=1, settling=False,
                         mode=mode,run_id=secrets.token_hex(8),plan_id=plan_id,revision=1,seq=0,
                         ground_slot_id=frame.get('ground_slot_id'),ground_epoch=frame.get('ground_epoch'),
                         start_ground_pose=frame.get('ground_pose'),
                         bev_revision=frame.get('calibration_revision'),origin_px=p['current_pose']['center_px'],
                         stream=w['stream'], slot=slot, vision=ReverseVision(frame,slot),
                         until=time.monotonic()+14+distance/.018+turning/.075+len(segments)*2,
                         dimensions=frame['body_dimensions_m'])
        if p.get('algorithm_version')==MONDAY_ALGORITHM:
            task['algorithm_version']=MONDAY_ALGORITHM
        if size_lock:
            task['size_lock']=size_lock
        if measured_bay:
            bay=measured_bay
            if (bay['seq'],bay['captured'])!=(frame['seq'],frame['captured']):
                raise ValueError('请等待实测左侧边、右侧边和后边齐全，再开始泊车')
            task['locked_bay']=bay
            profile=frame.get('geometry_profile') or {}
            finish_survey=Survey.from_profile(dict(profile,corner_docking=profile.get('supervised_finish')),
                                              bay['calibration_revision'])
            if finish_survey:
                surveyed=sorted((finish_survey.width,finish_survey.depth))
                measured=sorted((bay['inner_width_m'],bay['inner_depth_m']))
                if (tuple(frame.get('footprint',()))!=finish_survey.hull
                        or max(abs(a-b) for a,b in zip(surveyed,measured))>2*finish_survey.position_error):
                    finish_survey=None
            task.update(finish_survey=finish_survey,slot=self.locked_slot(task,(0.,0.,0.)))
            entry=bay['edge_id']
            a,b=bay['corners'][entry],bay['corners'][(entry+1)%4]
            side=(entry+1)%4
            va,vb=bay['corners'][side],bay['corners'][(side+1)%4]
            outward=va[0]-vb[0],va[1]-vb[1]
            left,right=side,(entry-1)%4
            if outward[0]*(b[1]-a[1])-outward[1]*(b[0]-a[0])<0:
                left,right=right,left
            task['measured_side_edges']=dict(left=left,right=right)
        if 'geometry_profile' in frame:
            task['guide']=ReverseGuide(frame,plan_id,p['goal_heading_rad'],p['edge_id'])
            task['geometry_mode']='closed_loop' if task['guide'].enabled and not task.get('algorithm_version') else 'shadow'
        if survey:
            task['corner_dock']=CornerDock(survey,corner_plan['corners'],corner_plan['edge_id'])
            task['geometry_mode']='surveyed_corner'
        if mode=='autonomous':
            if not self.safety or (self.blockers and self.blockers()):
                raise ValueError('等待自主泊车传感器及场地验收')
            local=self.local_pose(task,pose)
            initial = self.safety(task,local,0.,0.)
            if initial and initial.get('state')=='occupied' and self.replan:
                candidate=self.replan(task,local)
                if candidate:
                    self.use_detour(task,candidate,local)
                    initial=self.safety(task,local,0.,0.)
            if not self.permitted(initial,time.monotonic()):
                raise ValueError((initial or {}).get('reason') or '路线净空尚未确认')
            # A detour search can outlive the original evidence. Recheck odometry,
            # fresh images and standing wheels after planning, before transferring control.
            current=self.preview()
            checked=self.sdk('state')
            wheels,actual=self.feedback(checked)
            if (not current or wheels['stream']!=w['stream'] or wheels['stationary_s']<.35
                    or checked['drive']['emergency_stop'] or math.dist(actual[:2],start_pose[:2])>.02
                    or abs(wrap(actual[2]-start_pose[2]))>.035
                    or current.get('ground_slot_id')!=frame.get('ground_slot_id')
                    or current.get('ground_epoch')!=frame.get('ground_epoch')
                    or (size_lock and (size_lock['revoked']
                                        or current_size_conflict(current,plan_id,task['ground_slot_id'])))
                    or not self.permitted(initial,time.monotonic())):
                raise ValueError('规划后场景或车辆位置已变更')
            try:
                self.auto_request(task,'begin')
            except (OSError,ValueError):
                try:
                    self.auto_request(task,'end')
                except (OSError,ValueError):
                    pass
                self.finish('fault','车端任务接管未确认',release=True)
                raise
        self.manual_finish = None
        self.task = task
        segments=task['anchors'][1:]
        self.phase,self.message = segments[0][3],'执行近场泊车'
        image=frame.get('jpeg_wifi')
        self.run_record=dict(id=task['run_id'],plan_id=plan_id,mode=mode,start_pose=list(start_pose),
                             start_ground_pose=task['start_ground_pose'],ground_epoch=task['ground_epoch'],
                             stream=w['stream'],started=time.time(),heading=p.get('heading_choice','auto'),
                             preview=p,image=base64.b64encode(image).decode('ascii') if image else None,
                             trace=[],events=[])
        if task.get('algorithm_version'):
            self.run_record['algorithm_version']=task['algorithm_version']
        if task.get('locked_bay'):
            self.run_record['locked_bay']=task['locked_bay']
        if size_lock:
            self.run_record['selected_size_evidence']=dict(size_lock)
        if task['revision']>1:
            self.run_record['route_changes']=[dict(revision=task['revision'],anchors=task['anchors'])]
        self.evidence_bytes=0
        self.trace_next=0.
        self.trace_started=time.monotonic()
        self.record(self.phase,'泊车启动，入位车头 %.1f°，共 %d 段' %
                    (math.degrees(segments[-1][2]),len(segments)))

    def revoked_lease_stopped(self, error):
        if not self.borrowed or not isinstance(error, HTTPError) or error.code not in (401,403):
            return False
        try:
            state = self.sdk('state')
            drive = state['drive']
            return (drive['emergency_stop'] and not drive['enabled']
                    and not state['control']['disable_error'] and not any(drive[k] for k in
                        ('linear_m_s','angular_rad_s','target_linear_m_s','target_angular_rad_s')))
        except (OSError,ValueError,KeyError,TypeError):
            return False

    def finish(self, phase, message, release=False, emergency=True):
        task,self.task = self.task,None
        self.manual_until = 0.
        self.manual_finish = None
        if self.token and task and task['mode']=='autonomous':
            release = release or bool(task.get('detached'))
            try:
                self.auto_request(task,'end')
            except (OSError,ValueError):
                phase,message,emergency,release='fault','自主控制结束未确认，请检查车辆',True,True
        if self.token:
            try:
                if emergency or not (release and self.borrowed):
                    self.sdk('drive/emergency-stop' if emergency else 'drive/stop',
                             {'token':self.token})
                if emergency:
                    state=self.sdk('state')
                    if (state['control']['disable_error'] or state['drive']['enabled']
                            or not state['drive']['emergency_stop']):
                        phase,message='fault','底盘未确认停车失能，请使用现场急停'
            except (OSError,ValueError,KeyError,TypeError) as error:
                if self.revoked_lease_stopped(error):
                    phase,message = 'stopped','网页控制权已释放，车辆已停车'
                else:
                    phase,message = 'fault','停车未收到确认，请使用现场急停'
                release = True
            if release:
                try:
                    route = 'parking-writer/detach' if self.borrowed else 'control/release'
                    self.sdk(route,{'token':self.token})
                except OSError as error:
                    if self.revoked_lease_stopped(error):
                        phase,message = 'stopped','网页控制权已释放，车辆已停车'
                    else:
                        phase,message = 'fault','控制权释放未收到确认，请核对底盘'
                self.token = self.owner = None
                self.borrowed = False
        self.phase,self.message = phase,message
        self.record(phase,message)
        if self.run_record:
            if phase not in ('complete','pending') or not self.run_record.get('terminal'):
                reason='operator_takeover' if phase=='ready' and task and task.get('manual_takeover') else ''
                self.remember_terminal('fault' if phase=='fault' else 'stopped',message,reason=reason)
        self.save_run(phase,message)

    @staticmethod
    def permitted(proof,now):
        if not isinstance(proof,dict) or proof.get('state')!='clear':
            return False
        stamp,until=proof.get('sensor_stamp'),proof.get('valid_until')
        return (type(stamp) in (int,float) and type(until) in (int,float)
                and stamp<=now<until<=stamp+.4)

    def auto_request(self,t,action,**kwargs):
        t['seq']+=1
        return self.sdk('parking-writer/task',dict(token=self.token,run_id=t['run_id'],
                            plan_id=t['plan_id'],seq=t['seq'],action=action,**kwargs))

    @staticmethod
    def local_pose(t,pose):
        x0,y0,yaw0=t['start']
        dx,dy=pose[0]-x0,pose[1]-y0
        return (dx*math.cos(yaw0)+dy*math.sin(yaw0),
                -dx*math.sin(yaw0)+dy*math.cos(yaw0),wrap(pose[2]-yaw0))

    def confirm_terminal(self,body):
        run=self.runs[0] if self.runs else {}
        if (run.get('terminal') or {}).get('reason')=='operator_takeover':
            self.confirm_manual_finish(body,run)
            return
        if (self.task or body.get('confirm_inside') is not True or run.get('id')!=body.get('run_id')
                or (run.get('terminal') or {}).get('phase')!='pending'):
            raise ValueError('没有等待确认的本次入库记录')
        if run.get('corner_terminal') and body.get('confirm_four_corners') is not True:
            raise ValueError('请现场核对整个车身四角')
        state=self.sdk('state')
        wheel,pose=self.feedback(state)
        if (wheel['stream']!=run['stream'] or wheel['stationary_s']<.35
                or any(state['drive'][k] for k in ('linear_m_s','angular_rad_s','target_linear_m_s','target_angular_rad_s'))
                or math.dist(pose[:2],run['end_pose'][:2])>.015 or abs(wrap(pose[2]-run['end_pose'][2]))>.03):
            raise ValueError('车辆位置已变更，无法确认上次任务')
        self.run_record=self.runs.pop(0)
        self.phase,self.message='complete','倒车入库成功'
        self.remember_terminal('success',self.message,True,'operator_confirmed')
        self.record('complete',self.message)
        self.save_run('complete',self.message)

    @staticmethod
    def wheel_is_stopped(wheel,drive,minimum=.35):
        return wheel['stationary_s']>=minimum and not any(drive[key] for key in DRIVE_SPEED_KEYS)

    def take_manual_finish(self,body):
        task=self.task
        if (not task or task['mode']!='vision_supervised' or self.phase!='paused'
                or body.get('run_id')!=task['run_id'] or body.get('confirm_clear') is not True):
            raise ValueError('只能在已暂停的当前现场监护任务中接管')
        self.sdk('control/heartbeat',{'token':self.token})
        state=self.sdk('state')
        wheel,pose=self.feedback(state)
        if state['drive']['emergency_stop'] or wheel['stream']!=task['stream'] or not self.wheel_is_stopped(wheel,state['drive']):
            raise ValueError('接管前请核对底盘，等待原双轮反馈确认车身停稳')
        self.last_ping=time.monotonic()
        self.run_record['automatic_end_pose']=list(pose)
        task['manual_takeover']=True
        run_id=task['run_id']
        self.finish('ready','自动路线已结束，可在现场按住低速点动',emergency=False)
        if self.phase!='ready' or not self.token:
            raise ValueError(self.message)
        self.manual_finish=dict(run_id=run_id,owner=self.owner,stream=wheel['stream'],
                                pose=pose,jogged=False,until=time.monotonic()+MANUAL_FINISH_TIMEOUT)
        return dict(ok=True,phase=self.phase,manual_finish=True,run_id=run_id)

    def confirm_manual_finish(self,body,run):
        active=self.manual_finish
        if (self.task or self.manual_until or not active or not active['jogged']
                or active['owner']!=self.owner or time.monotonic()>=active['until']
                or body.get('run_id')!=active['run_id'] or run['id']!=active['run_id']
                or body.get('confirm_inside') is not True or body.get('confirm_four_corners') is not True):
            raise ValueError('请松开点动并现场确认本次车身四角均已入位')
        self.sdk('control/heartbeat',{'token':self.token})
        state=self.sdk('state')
        wheel,pose=self.feedback(state)
        if (wheel['stream']!=active['stream'] or state['drive']['emergency_stop']
                or not self.wheel_is_stopped(wheel,state['drive'])):
            raise ValueError('现场点动确认需要原双轮反馈及车辆停稳')
        begin=active['pose']
        if math.dist(begin[:2],pose[:2])<.005 and abs(wrap(pose[2]-begin[2]))<.01:
            raise ValueError('未检测到本次现场点动的实际位置变化')
        self.manual_finish=None
        self.run_record=self.runs.pop(0)
        self.run_record['end_pose']=list(pose)
        self.phase,self.message='complete','现场点动入位'
        self.remember_terminal('manual_complete',self.message,reason='operator_jog_confirmed')
        self.run_record['terminal'].update(operator_confirmed=True,four_corners_confirmed=True)
        self.record('manual_complete',self.message)
        self.save_run('manual_complete',self.message)

    def hold(self, task, now, reason, *, visual_retry=False):
        task.pop('finish_proof',None)
        task.pop('in_blind_finish',None)
        task.pop('finish_samples',None)
        if visual_retry and ('waiting_since' not in task or task.get('reverse_auto_recovery')):
            task['reverse_auto_recovery'] = True
        else:
            task.pop('reverse_auto_recovery',None)
        if 'waiting_since' not in task:
            task['pause_reason'] = reason
            task['waiting_since'] = now
            task['next_stop'] = now
            stage = 'recovering' if task['mode']=='autonomous' else 'paused'
            self.record(stage,reason+'，已停车')
        elif visual_retry and task.get('locked_bay'):
            task['pause_reason']=reason
        autonomous=task['mode']=='autonomous'
        self.phase='recovering' if autonomous else 'paused'
        if autonomous:
            self.message=reason+'，等待恢复'
        elif task.get('reverse_auto_recovery'):
            self.message=reason+'，重新确认后自动继续'
        elif task.get('vision_hold'):
            self.message=reason
        else:
            self.message=reason+'，停稳后请确认继续'
        if now>=task['next_stop']:
            task['next_stop']=now+.35
            try:
                if autonomous:
                    self.auto_request(task,'hold')
                else:
                    self.sdk('drive/stop',{'token':self.token})
            except OSError:
                # The SDK independently stops on stale velocity commands.
                pass

    def hold_wrong_bay_size(self,task,frame,now):
        locked=task.get('size_lock')
        if not locked or task.get('locked_bay'):
            return False
        conflict=(frame and 0<=now-frame.get('captured',-math.inf)<=.45
                  and current_size_conflict(frame,task['plan_id'],task['ground_slot_id']))
        if not (locked['revoked'] or conflict):
            return False
        locked['revoked']=True
        task.update(route_obsolete=True,vision_hold=True,pause_reason=BAY_SIZE_CONFLICT)
        guidance=task.get('guidance')
        if guidance:
            guidance.update(stop=BAY_SIZE_CONFLICT,stop_code='size_mismatch',can_replan=False,verified=False)
        self.hold(task,now,BAY_SIZE_CONFLICT)
        return True

    def route_blocked(self,t,local,now,reason,replan_allowed,stationary):
        self.auto_request(t,'hold')
        first='blocked_since' not in t
        if first:
            t['blocked_since']=now
            self.record('blocked',reason)
        self.phase,self.message='blocked',reason
        if now-t['blocked_since']>60.:
            raise ValueError('路径持续无法确认，已结束任务')
        if not replan_allowed or not stationary or not self.replan or now<t.get('next_plan',0):
            return
        t['next_plan']=now+1.
        candidate=self.replan(t,local)
        if not candidate:
            return
        self.use_detour(t,candidate,local)
        self.run_record.setdefault('route_changes',[]).append(dict(revision=t['revision'],anchors=candidate))
        self.record('replanned','已从停稳位置重新规划避障路线')

    @staticmethod
    def use_detour(t,candidate,local):
        if (len(candidate)<2 or candidate[-1][3]!='reverse' or math.dist(candidate[0][:2],local[:2])>.02
                or abs(wrap(candidate[0][2]-local[2]))>.035
                or not pose_is_inside(t['slot'],candidate[-1][:3],*t['dimensions'],angle_tolerance=.10)):
            raise ValueError('无有效的避障入库轨迹')
        t.update(anchors=candidate,index=1,settling=False,revision=t['revision']+1)
        t.pop('reverse_start',None)
        t.pop('reverse_observed_id',None)
        t.pop('reverse_physical_identity',None)
        t.pop('reverse_boundary_gap_seq',None)
        t['reverse_travel']=0.
        distance=sum(math.dist(a[:2],b[:2]) for a,b in zip(candidate,candidate[1:]))
        turning=sum(abs(wrap(b[2]-a[2])) for a,b in zip(candidate,candidate[1:]))
        # Bound the total run; allow the accepted detour enough time without extending forever.
        limit=t.setdefault('hard_deadline',t['until']+120.)
        t['until']=min(limit,max(t['until'],time.monotonic()+14+distance/.018+turning/.075+2*len(candidate)))

    def command_auto(self,t,local,linear,angular,wheel,now,stationary):
        proof=self.safety(t,local,linear,angular)
        if not self.permitted(proof,time.monotonic()):
            if not isinstance(proof,dict):
                proof={}
            self.route_blocked(t,local,now,proof.get('reason') or '等待近场净空证据',
                               proof.get('state')=='occupied',stationary)
            return
        if 'blocked_since' in t:
            if not stationary:
                self.auto_request(t,'hold')
                self.phase='blocked'
                return
            t.pop('blocked_since')
            self.record('clear','已停稳，路线净空已重新确认')
        permit=dict(proof,run_id=t['run_id'],plan_id=t['plan_id'],revision=t['revision'],
                    index=t['index'],seq=t['seq']+1,linear=linear,angular=angular)
        self.auto_request(t,'step',linear=linear,angular=angular,stream=wheel['stream'],permit=permit)

    @staticmethod
    def measured_corner_match(obs,proof,minimum):
        indices=set(proof.get('matched_corner_indices') or ())
        if len(indices)<minimum or proof.get('matched_corners')!=len(indices):
            return False
        points={corner['index']:corner['point'] for corner in obs.get('corners',())}
        if any(i not in points for i in indices):
            return False
        return max(math.dist(points[i],points[j]) for i in indices for j in indices)>=.20

    @staticmethod
    def single_corner_three_lines(obs,proof,protected):
        corners=obs.get('corners') or ()
        indices=proof.get('matched_corner_indices') or ()
        if (len(corners)!=1 or len(indices)!=1 or proof.get('matched_corners')!=1
                or corners[0]['index']!=indices[0] or not all(map(math.isfinite,corners[0]['point']))):
            return False
        tolerances=(('reference_overlap_min_m',.15,math.inf),('reference_line_translation_m',0.,.020),
                    ('reference_line_yaw_rad',0.,.040),('reference_line_residual_m',0.,.008))
        if not all(type(proof.get(key)) in (float,int) and math.isfinite(proof[key])
                   and low<=proof[key]<=high for key,low,high in tolerances):
            return False
        measured={edge['edge']:edge['segments'] for edge in obs.get('edges',()) if edge['edge'] in protected}
        return (measured.keys()==protected and all(
            math.isfinite(length:=sum(math.dist(a,b) for a,b in spans)) and length>=.15
            for spans in measured.values()))

    @staticmethod
    def same_bay_frame(task,frame,guidance,now):
        same=guidance.get('same_bay')
        captured=guidance.get('captured')
        observed=frame.get('ground_slot_id')
        locked=task['ground_slot_id']
        seq=guidance.get('seq')
        if (not same or not locked or not observed or observed==locked
                or frame.get('ground_epoch')!=task['ground_epoch']
                or frame.get('calibration_revision')!=task['bev_revision']
                or guidance.get('source')!='visual' or not guidance.get('recovery_room')
                or type(seq) is not int or not isinstance(captured,(int,float)) or not 0<=now-captured<=.35
                or (frame.get('seq'),frame.get('captured'))!=(seq,captured)):
            return False
        obs=(frame.get('observations') or {}).get(task['plan_id']) or {}
        delta=obs.get('delta')
        center_error=same.get('center_difference_m')
        yaw_error=same.get('yaw_difference_rad')
        return (same.get('plan_id')==task['plan_id'] and same.get('locked_slot_id')==locked
                and same.get('observed_slot_id')==observed and (same.get('seq'),same.get('captured'))==(seq,captured)
                and ParkingDrive.measured_corner_match(obs,same,3)
                and all(isinstance(same.get(key),(int,float)) and minimum<=same[key]<math.inf
                        for key,minimum in (('triangle_shortest_side_m',.20),('triangle_altitude_m',.12),
                                            ('triangle_area_m2',.012)))
                and set(same.get('protected_edges') or ())==set(range(4))-{task['guide'].entry}
                and isinstance(center_error,(int,float)) and 0.<=center_error<=.02
                and isinstance(yaw_error,(int,float)) and 0.<=yaw_error<=.035
                and obs.get('epoch')==task['ground_epoch'] and obs.get('plan_id')==task['plan_id']
                and (obs.get('seq'),obs.get('captured'))==(seq,captured)
                and obs.get('source')=='visual' and not obs.get('registration_issue')
                and not (obs.get('disjoint_seed') or obs.get('conflicting_seed'))
                and bool(delta) and len(delta)==3 and all(map(math.isfinite,delta))
                and math.hypot(*delta[:2])<=.05 and abs(delta[2])<=.085)

    @staticmethod
    def locked_u_observation(task,guide,frame,obs):
        detected=frame.get('ground_slot_id')
        locked=task.get('size_lock') or {}
        if (task.get('mode')!='vision_supervised' or task.get('reverse_start') is None
                or detected in (None,task['ground_slot_id']) or locked.get('revoked') is not False
                or locked.get('plan_id')!=task['plan_id'] or locked.get('slot_id')!=task['ground_slot_id']
                or locked.get('epoch')!=task['ground_epoch'] or locked.get('revision')!=task['bev_revision']
                or locked.get('wheel_stream')!=task['stream'] or locked.get('consistent') is not True):
            return False
        rear={(guide.entry+2)%4,(guide.entry+3)%4}
        if (obs.get('plan_id')!=task['plan_id'] or obs.get('epoch')!=task['ground_epoch']
                or (obs.get('seq'),obs.get('captured'))!=(frame.get('seq'),frame.get('captured'))
                or obs.get('source')!='visual' or obs.get('registration_issue')
                or obs.get('conflicting_seed') or obs.get('disjoint_seed')
                or not rear.issubset(obs.get('matched_seed_corners') or ())
                or not rear.issubset(c['index'] for c in obs.get('corners',()))):
            return False
        alternate=bound_size_evidence(frame,obs.get('global_size_evidence'),plan_id=None,slot_id=detected)
        current=bound_size_evidence(frame,frame.get('size_evidence'),plan_id=None,slot_id=detected)
        local=bound_size_evidence(frame,obs.get('size_evidence'),plan_id=task['plan_id'],slot_id=task['ground_slot_id'])
        if (not alternate or not local or (current and (current.get('consistent') or current.get('conflict')))
                or any(size.get('depth_state')!='unavailable' or size.get('width_state')!='measured'
                       or size.get('conflict') is not False
                       or type(size.get('width_m')) not in (int,float) or not math.isfinite(size['width_m'])
                       for size in (alternate,local))
                or abs(alternate['width_m']-local['width_m'])>.012):
            return False
        finite_edges={e['edge'] for e in obs['edges'] if sum(math.dist(a,b) for a,b in e['segments'])>=.18}
        return finite_edges==set(range(4))-{guide.entry} and len(obs['edges'])==3

    @staticmethod
    def locked_u_proof(task,guide,frame,obs,tracked):
        if not ParkingDrive.locked_u_observation(task,guide,frame,obs):
            return False
        rear={(guide.entry+2)%4,(guide.entry+3)%4}
        reference_seqs=tracked.get('reference_seqs') or ()
        lock_seq=task['size_lock'].get('seq')
        if (not ParkingDrive.measured_corner_match(obs,tracked,2)
                or set(tracked.get('matched_corner_indices') or ())!=rear
                or len(reference_seqs)!=3 or not all(type(seq) is int for seq in reference_seqs)
                or type(lock_seq) is not int or min(reference_seqs)<lock_seq
                or tracked.get('last_boundary_gap_seq')!=obs.get('last_boundary_gap_seq')):
            return False
        limits={'reference_line_translation_m':.040,'reference_line_lateral_m':.015,
                'reference_line_yaw_rad':.025,'reference_line_residual_m':.008,
                'reference_corner_residual_m':.012}
        overlap=tracked.get('reference_overlap_min_m')
        return (type(overlap) in (int,float) and .18<=overlap<math.inf
                and all(type(tracked.get(key)) in (int,float) and 0<=tracked[key]<=limit
                        for key,limit in limits.items()))

    @staticmethod
    def tracked_boundary_displacement_ok(guide,delta):
        if not delta or len(delta)!=3 or not all(map(math.isfinite,delta)):
            return False
        c,s=math.cos(guide.heading),math.sin(guide.heading)
        along=c*delta[0]+s*delta[1]
        lateral=-s*delta[0]+c*delta[1]
        return abs(along)<=.055 and abs(lateral)<=.025 and abs(delta[2])<=.065

    @staticmethod
    def tracked_bay_frame(task,guide,frame,guidance,obs,now):
        tracked=guidance.get('tracked_bay')
        seq,captured=guidance.get('seq'),guidance.get('captured')
        if (not tracked or not guidance.get('recovery_room') or type(seq) is not int
                or not isinstance(captured,(int,float)) or not 0<=now-captured<=.35
                or (obs.get('seq'),obs.get('captured'))!=(seq,captured)
                or (frame.get('seq'),frame.get('captured'))!=(seq,captured)
                or obs.get('epoch')!=task['ground_epoch'] or obs.get('plan_id')!=task['plan_id']
                or obs.get('source')!='visual' or obs.get('registration_issue') is not None
                or obs.get('conflicting_seed') or obs.get('disjoint_seed')):
            return False
        if not ParkingDrive.tracked_boundary_displacement_ok(guide,obs.get('delta')):
            return False
        corner_error=tracked.get('max_corner_difference_m')
        ref_seq=tracked.get('reference_seqs') or ()
        ref_capture=tracked.get('reference_captures') or ()
        matched_ref=set(tracked.get('matched_reference_seqs') or ())
        protected=set(range(4))-{guide.entry}
        kind=tracked.get('proof_kind')
        if kind=='locked_u':
            if not ParkingDrive.locked_u_proof(task,guide,frame,obs,tracked):
                return False
        elif kind=='three_lines':
            if (tracked.get('last_boundary_gap_seq')!=obs.get('last_boundary_gap_seq')
                    or not ParkingDrive.single_corner_three_lines(obs,tracked,protected)):
                return False
            if (frame.get('ground_slot_id') is not None
                    and (set(obs.get('matched_seed_protected_edges') or ())!=protected
                         or tracked['matched_corner_indices'][0] not in (obs.get('matched_seed_corners') or ()))):
                return False
        elif kind is not None or not ParkingDrive.measured_corner_match(obs,tracked,2):
            return False
        return (tracked.get('plan_id')==task['plan_id'] and tracked.get('locked_slot_id')==task['ground_slot_id']
                and tracked.get('observed_slot_id')==frame.get('ground_slot_id')
                and (tracked.get('seq'),tracked.get('captured'))==(seq,captured)
                and set(tracked.get('protected_edges') or ())==protected
                and len(ref_seq)==len(ref_capture)==3
                and all(type(n) is int for n in ref_seq) and ref_seq[0]<ref_seq[1]<ref_seq[2]<seq
                and len(matched_ref)>=2 and matched_ref.issubset(ref_seq)
                and all(isinstance(t,(int,float)) and math.isfinite(t) for t in ref_capture)
                and 0.<ref_capture[1]-ref_capture[0]<.65 and 0.<ref_capture[2]-ref_capture[1]<.65
                and ref_capture[2]<captured
                and isinstance(corner_error,(int,float)) and 0.<=corner_error<=(.055 if kind=='locked_u' else .015))

    @staticmethod
    def reverse_frame_matches(task,guide,frame,guidance,now):
        if (not frame or frame.get('ground_epoch')!=task['ground_epoch']
                or frame.get('calibration_revision')!=task['bev_revision']):
            return False
        observed_id=frame.get('ground_slot_id')
        obs=(frame.get('observations') or {}).get(task['plan_id']) or {}
        if obs.get('plan_id') not in (None,task['plan_id']):
            return False
        if observed_id==task['ground_slot_id']:
            return True
        return (ParkingDrive.same_bay_frame(task,frame,guidance,now)
                or ParkingDrive.tracked_bay_frame(task,guide,frame,guidance,obs,now))

    @staticmethod
    def nominal_rear_gap(task,pose):
        slot=task['slot']
        length,width=task['dimensions']
        angle=wrap(pose[2]-slot.yaw)
        extent=(length*abs(math.cos(angle))+width*abs(math.sin(angle)))/2
        dx,dy=pose[0]-slot.entrance[0],pose[1]-slot.entrance[1]
        return -(dx*math.cos(slot.yaw)+dy*math.sin(slot.yaw))-extent

    @staticmethod
    def protected_distances(guide,guidance):
        values=guidance.get('protection_margins_m') or []
        actual=guidance.get('observed_boundary_margins_m') or []
        protected={}
        for i in range(4):
            if i==guide.entry:
                continue
            if i<len(values) and values[i] is not None:
                protected[i]=min(values[i],actual[i]) if i<len(actual) and actual[i] is not None else values[i]
            else:
                protected[i]=None
        return protected

    @staticmethod
    def footprint_projection(length,width,low,high):
        """Largest footprint projection toward a measured line over a yaw interval."""
        projection=lambda angle: .5*(length*abs(math.cos(angle))+width*abs(math.sin(angle)))
        peak=math.atan2(width,length)
        if any(low<=angle<=high for angle in (-math.pi-peak,-math.pi+peak,-peak,peak,math.pi-peak,math.pi+peak)):
            return .5*math.hypot(length,width)
        return max(projection(low),projection(high))

    def centering_clearance(self,task,guide,frame,guidance,proof,drive,linear,angular,horizon):
        length,width=task['dimensions']
        profile=guide.profile
        offset=math.hypot(profile.get('body_center_forward_m') or 0.,profile.get('body_center_left_m') or 0.)
        radius=math.hypot(length,width)/2+offset
        speeds=(0.,linear,drive['linear_m_s'],drive['target_linear_m_s'])
        rates=(0.,angular,drive['angular_rad_s'],drive['target_angular_rad_s'])
        lo,hi=horizon*min(rates),horizon*max(rates)
        rotation=max(abs(lo),abs(hi))
        radial=horizon*max(map(abs,speeds))+radius*rotation
        obs=(frame.get('observations') or {}).get(task['plan_id']) or {}
        signed=obs.get('margins_m') or []
        observed=guidance.get('observed_boundary_margins_m') or []
        spans={edge['edge']:edge.get('segments') for edge in obs.get('edges',())}
        sides=proof.get('side_edges') or {}
        headings={sides.get('left'):math.pi/2,sides.get('right'):-math.pi/2,(guide.entry+2)%4:math.pi}
        clearances={}
        for edge,margin in self.protected_distances(guide,guidance).items():
            remaining=margin-radial
            line=spans.get(edge)
            if (line and edge in headings and edge<len(signed) and signed[edge] is not None and signed[edge]>0.
                    and isinstance(proof.get('axis_yaw_rad'),(int,float)) and frame.get('ground_pose')):
                a,b=line[0][0],line[-1][1]
                if math.dist(a,b)>=MIN_VISIBLE_SPAN_PX/PPM:
                    normal=math.atan2(b[1]-a[1],b[0]-a[0])+math.pi/2
                    expected=proof['axis_yaw_rad']+headings[edge]
                    normal=expected+math.remainder(normal-expected,math.pi)
                    angle=wrap(frame['ground_pose'][2]-normal)
                    low,high=angle+lo,angle+hi
                    cosines=[math.cos(low),math.cos(high)]
                    if low<=0<=high:
                        cosines.append(1.)
                    if low<=math.pi<=high or low<=-math.pi<=high:
                        cosines.append(-1.)
                    advance=horizon*max(0.,max(speeds)*max(cosines),min(speeds)*min(cosines))
                    increase=(self.footprint_projection(length,width,low,high)
                              -self.footprint_projection(length,width,angle,angle))
                    remaining=min(margin,signed[edge])-advance-increase-offset*rotation
                    if edge<len(observed) and observed[edge] is not None:
                        remaining=min(remaining,observed[edge]-radial)
            clearances[edge]=round(remaining-guide.pad,4)
        return clearances

    def clearance_limited_reverse(self,task,guide,frame,guidance,proof,drive,linear,angular,age):
        for speed_scale,turn_scale in ((1.,1.),(.65,1.),(.65,.60),(.65,.30),(.65,0.)):
            speed,turn=speed_scale*linear,turn_scale*angular
            clearances=self.centering_clearance(task,guide,frame,guidance,proof,drive,speed,turn,.35+age)
            guidance['reverse_swept_clearance_m']=clearances
            if min(clearances.values())>0.:
                return speed,turn
        return 0.,0.

    def centering_command(self,task,guide,frame,guidance,pose,drive,remaining,now):
        """Use fresh measured lane coordinates in a clearance-limited reverse step."""
        proof=guidance.get('centering')
        if (not proof or not self.reverse_frame_matches(task,guide,frame,guidance,now)
                or self.nominal_rear_gap(task,pose)>CENTERING_ENTRY_GAP_M):
            return None
        captured=proof.get('captured')
        error,yaw=proof.get('lateral_m'),proof.get('heading_error_rad')
        margins=(proof.get('left_margin_m'),proof.get('right_margin_m'),
                 *self.protected_distances(guide,guidance).values())
        if (proof.get('seq')!=guidance.get('seq') or captured!=guidance.get('captured')
                or not isinstance(captured,(int,float)) or not 0<=now-captured<=CENTERING_CAPTURE_MAX_S
                or not all(isinstance(v,(int,float)) and math.isfinite(v) for v in (error,yaw,*margins))):
            return None
        if abs(error)>.065 or abs(yaw)>.18:
            return 0.,0.
        # Positive lateral error is left of the bay centre. At negative speed,
        # positive yaw moves the car to the right, closing that error.
        heading=max(-.16,min(.16,math.atan2(error,.22)))
        angular=max(-CENTERING_MAX_ANGULAR_RAD_S,min(CENTERING_MAX_ANGULAR_RAD_S,2.1*(heading-yaw)))
        linear=-min(CENTERING_MAX_LINEAR_M_S,max(.012,.38*remaining))
        return self.clearance_limited_reverse(task,guide,frame,guidance,proof,drive,linear,angular,now-captured)

    @staticmethod
    def bounded_reverse_speed(task,frame,guidance,drive,remaining,now):
        proof=guidance.get('bounded_protection')
        if (not proof or guidance.get('stop_code')!='partial_visual'
                or not frame or frame.get('ground_slot_id')!=task['ground_slot_id']
                or frame.get('ground_epoch')!=task['ground_epoch']
                or frame.get('calibration_revision')!=task['bev_revision']
                or task.get('route_obsolete') or 'reverse_consensus_since' in task or 'waiting_since' in task
                or now-task.get('last_reverse_command',-math.inf)>.24
                or drive['linear_m_s']>=-.001 or drive['target_linear_m_s']>=-.001
                or max(abs(drive[k]) for k in ('angular_rad_s','target_angular_rad_s'))>.025
                or guidance.get('source')!='visual' or remaining<=.016
                or not now<proof['valid_until_mono'] or proof['remaining_margin_m']<=.004
                or proof['travel_m']+.10*max(.018,abs(drive['linear_m_s']),abs(drive['target_linear_m_s']))
                   >=proof['max_travel_m']):
            return None
        # Single, straight continuation at a lower speed. The original measured
        # boundary's time/distance budget is rechecked before every command.
        return -.018

    @staticmethod
    def protection_labels(task,guide,edges):
        sides=task.get('measured_side_edges',{})
        labels={(guide.entry+2)%4:'后边'}
        if sides:
            labels.update({sides['left']:'左侧边',sides['right']:'右侧边'})
        return '、'.join(labels.get(i,f'侧边 {i}') for i in edges)

    def locked_guidance(self, task, frame, now):
        """Evaluate one capture against the three protected edges frozen at start."""
        bay,guide=task['locked_bay'],task['guide']
        guidance=dict(source='wheel',stop='等待新鲜的实测胶带画面',stop_code='missing_visual',
                      can_replan=False,verified=False,recovery_room=False,recovery_frames=0)
        if not frame:
            return guidance
        if any(frame.get(k)!=bay[k] for k in ('ground_epoch','calibration_revision','wheel_stream')):
            guidance.update(stop='相机标定或定位坐标已变化，请重新预览路线',stop_code='locked_scope_changed')
            return guidance
        seq,captured=frame.get('seq'),frame.get('captured')
        obs=frame.get('observations',{}).get(task['plan_id']) or {}
        if (type(seq) is not int or not isinstance(captured,(int,float))
                or not 0<=now-captured<=CENTERING_CAPTURE_MAX_S):
            guidance.update(stop='实测画面已超时，等待新画面',stop_code='delayed_visual')
            return guidance
        if (obs.get('seq'),obs.get('captured'),obs.get('epoch'),obs.get('plan_id'))!=(
                seq,captured,bay['ground_epoch'],task['plan_id']):
            return guidance
        guidance.update(seq=seq,captured=captured,source=obs.get('source','wheel'),
                        frame_age_s=round(now-captured,3),
                        protection_margins_m=obs.get('protection_margins_m',[]),
                        observed_boundary_margins_m=obs.get('observed_boundary_margins_m',[]),
                        relative_pose=obs.get('relative_pose'),size_evidence=obs.get('size_evidence'),
                        blind_edges=obs.get('blind_edges',()),registration_issue=obs.get('registration_issue'))
        if (obs.get('relative_pose') or {}).get('side_edges'):
            task['measured_side_edges']=obs['relative_pose']['side_edges']
        margins=self.protected_distances(guide,guidance)
        missing=[edge for edge,margin in margins.items() if margin is None or not math.isfinite(margin)]
        guidance['missing_protected_edges']=missing
        if missing:
            guidance.update(stop=self.protection_labels(task,guide,missing)+'未测到有效净距',
                            stop_code='partial_visual')
            return guidance
        delta=obs.get('delta')
        if (obs.get('source')!='visual' or not delta or not all(map(math.isfinite,delta))
                or obs.get('registration_issue')):
            guidance.update(stop='三条实测边暂无法配准',stop_code='partial_visual')
        elif math.hypot(*delta[:2])>.05 or abs(delta[2])>.085:
            guidance.update(stop='车位与轮式位置偏差过大，请停稳后重新预览路线',
                            stop_code='position_disagreement')
        elif min(margins.values())<=guide.pad+.030*.35:
            close=[i for i,value in margins.items() if value<=guide.pad+.030*.35]
            guidance.update(stop=self.protection_labels(task,guide,close)+'净距不足以覆盖制动',
                            stop_code='boundary_clearance')
        else:
            guidance.update(stop=None,stop_code=None,delta=delta,recovery_room=True)
        return guidance

    @staticmethod
    def locked_slot(task, delta):
        bay=task['locked_bay']
        corners=bay['corners']
        center=tuple(sum(p[i] for p in corners)/4 for i in (0,1))
        correction=(*center,delta[2])
        def corrected(point):
            x,y=world((point[0]-center[0],point[1]-center[1]),correction)
            return relative_point((x+delta[0],y+delta[1]),task['start_ground_pose'])
        entry=bay['edge_id']
        def midpoint(edge):
            a,b=corners[edge],corners[(edge+1)%4]
            return tuple((x+y)/2 for x,y in zip(a,b))
        return Slot(tuple(corrected(midpoint(entry))),tuple(corrected(midpoint((entry+2)%4))),bay['inner_width_m'])

    @staticmethod
    def locked_remaining_route(task, pose, delta, *, pad=None):
        """A checked reverse segment to the corrected centre, without an in-place turn."""
        slot=ParkingDrive.locked_slot(task,delta)
        goal=slot.at(slot.length/2)
        distance=math.dist(pose[:2],goal)
        outward=wrap(slot.yaw+math.pi)
        heading=math.atan2(pose[1]-goal[1],pose[0]-goal[0])
        if distance<=.016:
            return (slot,(pose[0],pose[1],pose[2],'reverse')) if pose_is_inside(
                slot,pose,*task['dimensions'],angle_tolerance=.08) else None
        if (abs(wrap(heading-pose[2]))>.10 or abs(wrap(outward-heading))>.08
                or not pose_is_inside(slot,(*goal,heading),*task['dimensions'],angle_tolerance=.08)):
            return None
        a,b,c,d=slot.corners
        guard=task['guide'].pad if pad is None else pad
        length,width=(v+2*guard for v in task['dimensions'])
        steps=math.ceil(distance/.013)
        for i in range(steps+1):
            amount=i/steps
            point=tuple(start+(end-start)*amount for start,end in zip(pose,goal))
            if any(_line_touches_body(edge,(*point,yaw,'reverse'),length,width)
                   for edge in ((a,b),(b,c),(c,d)) for yaw in (pose[2],heading)):
                return None
        return slot,(*goal,heading,'reverse')

    @staticmethod
    def locked_scope_matches(live, bay):
        return bool(live and all(live.get(key)==bay[key] for key in (
            'ground_epoch','calibration_revision','wheel_stream')))

    @staticmethod
    def finish_margins(slot, pose, hull):
        length,width,forward,left=hull
        corners=[relative_point(world((forward+x*length/2,left+y*width/2),pose),
                                (*slot.entrance,slot.yaw)) for x in (-1,1) for y in (-1,1)]
        along,across=zip(*corners)
        return min(along),slot.length-max(along),slot.width/2-max(across),slot.width/2+min(across)

    def admit_blind_finish(self,task,guidance,pose,remaining,heading,drive):
        survey=task.get('finish_survey')
        if not survey or remaining<=0 or task.get('in_blind_finish'):
            return
        # Keep the full measured braking travel inside both the time and distance budget.
        budget=remaining+survey.braking
        speed=min(CORNER_MAX_SPEED,.018)
        if (budget>survey.blind_distance or budget/speed+.35>survey.blind_duration
                or abs(wrap(pose[2]-heading))>survey.yaw_error):
            return
        slot=self.locked_slot(task,guidance['delta'])
        end=(*world((-budget,0.),pose),pose[2])
        pad=survey.padding(budget)
        before=self.finish_margins(slot,pose,survey.hull)
        after=self.finish_margins(slot,end,survey.hull)
        goal=self.finish_margins(slot,(*world((-remaining,0.),pose),pose[2]),survey.hull)
        if (max(abs(drive[key]) for key in ('linear_m_s','target_linear_m_s'))>speed
                or max(abs(drive[key]) for key in ('angular_rad_s','target_angular_rad_s'))*.35>survey.yaw_error/2
                or min(*before[1:],*after[1:],*goal)<=pad
                or min(self.protected_distances(task['guide'],guidance).values())<=pad+survey.braking):
            return
        samples=task.setdefault('finish_samples',deque(maxlen=3))
        seq,captured,delta=(guidance[k] for k in ('seq','captured','delta'))
        if samples and (seq<=samples[-1][0] or captured<=samples[-1][1]):
            return
        if samples and (captured-samples[-1][1]>.45 or any(
                math.dist(delta[:2],previous[:2])>survey.position_error
                or abs(delta[2]-previous[2])>survey.yaw_error for _,_,previous in samples)):
            samples.clear()
        samples.append((seq,captured,delta))
        if len(samples)<3:
            return
        task['finish_proof']=dict(slot=slot,pose=pose,seq=guidance['seq'],delta=guidance['delta'],
                                  distance=budget,deadline=guidance['captured']+survey.blind_duration)

    def blind_finish_ok(self,task,frame,guidance,pose,now,*,stopped=False):
        proof=task.get('finish_proof')
        if not proof or 'waiting_since' in task or guidance['stop_code']!='partial_visual':
            return False
        missing=set(guidance.get('missing_protected_edges',()))
        if not missing or missing-set(guidance['blind_edges']):
            return False
        survey=task['finish_survey']
        along,lateral=relative_point(pose,proof['pose'])
        travel=math.dist(pose[:2],proof['pose'][:2])
        previous=proof.get('travel',0.)
        brake=0. if stopped else survey.braking
        if (along>survey.position_error or travel+survey.position_error<previous
                or travel+brake>=proof['distance'] or now>=proof['deadline']
                or abs(lateral)>survey.position_error or abs(wrap(pose[2]-proof['pose'][2]))>survey.yaw_error):
            return False
        pad=survey.padding(travel)
        end=(*world((-brake,0.),pose),pose[2])
        if min(*self.finish_margins(proof['slot'],pose,survey.hull)[1:],
               *self.finish_margins(proof['slot'],end,survey.hull)[1:])<=pad:
            return False
        # A remaining visible span must still agree with the certified physical bay.
        obs=frame['observations'][task['plan_id']]
        if guidance['registration_issue'] not in (None,'no_tape'):
            return False
        bay=task['locked_bay']
        center=tuple(sum(point[i] for point in bay['corners'])/4 for i in (0,1))
        dx,dy,yaw=proof['delta']
        for edge in obs['edges']:
            i=edge['edge']
            a,b=[world((p[0]-center[0],p[1]-center[1]),(center[0]+dx,center[1]+dy,yaw))
                 for p in (bay['corners'][i],bay['corners'][(i+1)%4])]
            ux,uy=(b[0]-a[0])/math.dist(a,b),(b[1]-a[1])/math.dist(a,b)
            if any(abs((p[0]-a[0])*uy-(p[1]-a[1])*ux)>pad
                   for span in edge['segments'] for p in span):
                return False
        proof['travel']=max(previous,travel)
        return True

    def finish_locked_bay(self,task,frame,guidance,wheel,drive,pose,now):
        self.sdk('drive/stop',{'token':self.token})
        self.phase,self.message='verify','正在确认停车位置'
        if not self.wheel_is_stopped(wheel,drive,.25):
            return
        survey=task.get('finish_survey')
        proof=task.get('finish_proof')
        verified=False
        reason='缺少标定后的四角净距证据，请现场核对车身'
        if survey:
            if guidance['stop'] is None:
                margins=self.finish_margins(self.locked_slot(task,guidance['delta']),pose,survey.hull)
                verified=bool(min(margins)>survey.padding(0.))
            elif proof and self.locked_scope_matches(frame,task['locked_bay']) and self.blind_finish_ok(
                    task,frame,guidance,pose,now,stopped=True):
                margins=self.finish_margins(proof['slot'],pose,survey.hull)
                verified=bool(min(margins)>survey.padding(proof['travel']))
            reason='四角扣除测量误差后均在车位内' if verified else '四角净距未能核实，请现场核对车身'
        self.run_record['end_pose']=[wheel[k] for k in ('x','y','yaw')]
        self.run_record['corner_terminal']=True
        message='倒车入库成功' if verified else '车辆已停稳，待确认入库'
        self.remember_terminal('success' if verified else 'pending',message,verified,reason)
        terminal=self.run_record['terminal']
        terminal['requires_four_corners']=not verified
        terminal['wheel_only_m']=float(proof.get('travel',0.)) if proof else 0.
        terminal['proof_seq']=proof['seq'] if proof else guidance.get('seq')
        self.finish('complete' if verified else 'pending',message,emergency=False)

    def locked_reverse(self, task, frame, guidance, wheel, drive, pose, now):
        waiting='waiting_since' in task
        if waiting and not (task.get('reverse_auto_recovery') or task.get('resume_requested')):
            self.hold(task,now,task['pause_reason'])
            return
        # Newer exposures are normal. Recheck the new snapshot instead of braking
        # just because it was published while the previous fit was being read.
        latest=self.preview()
        if latest is not frame:
            prior=frame or {}
            if (not self.locked_scope_matches(latest,task['locked_bay'])
                    or ((latest['seq'],latest['captured'])!=(prior.get('seq'),prior.get('captured')))):
                frame=latest
                now=time.monotonic()
                guidance.update(self.locked_guidance(task,frame,now))
        if task.get('locked_terminal'):
            self.finish_locked_bay(task,frame,guidance,wheel,drive,pose,now)
            return
        blind=self.blind_finish_ok(task,frame,guidance,pose,now)
        if guidance['stop'] and not blind:
            task.pop('locked_clear_frames',None)
            reason=guidance['stop']
            if task.get('in_blind_finish') and guidance['stop_code']=='partial_visual':
                reason='末段可验证的行程、净距或边线证据不足，已停车等待复核'
            elif set(guidance.get('missing_protected_edges',()))&set(guidance.get('blind_edges',())) and not task.get('finish_survey'):
                reason='末段进入相机盲区，缺少轮式收尾实测标定'
            self.hold(task,now,reason,visual_retry=True)
            return
        seq,captured=guidance['seq'],guidance['captured']
        if waiting or not task.get('locked_route'):
            if not self.wheel_is_stopped(wheel,drive,.25):
                task.pop('locked_clear_frames',None)
                self.hold(task,now,'等待车轮停稳后核对三条保护边',visual_retry=True)
                return
            stopped=max(wheel['stamp']-wheel['stationary_s'],task.get('waiting_since',now))
            frames=task.setdefault('locked_clear_frames',deque(maxlen=3))
            if frames and (frames[0][1]<stopped or captured-frames[-1][1]>.65):
                frames.clear()
            delta=guidance['delta']
            if captured>=stopped and (not frames or (seq>frames[-1][0] and captured>frames[-1][1])):
                if frames and (math.dist(frames[-1][2][:2],delta[:2])>.035
                               or abs(frames[-1][2][2]-delta[2])>.065):
                    frames.clear()
                frames.append((seq,captured,delta))
            guidance['recovery_frames']=len(frames)
            if len(frames)<3:
                self.hold(task,now,f'停稳后已核对 {len(frames)}/3 张新画面',visual_retry=True)
                return
            remaining=self.locked_remaining_route(task,pose,delta)
            if remaining is None:
                guidance.update(stop='当前姿态没有可用的直倒路线，请结束任务并重新预演',
                                stop_code='locked_route_unavailable')
                task.update(route_obsolete=True,pause_reason=guidance['stop'])
                self.hold(task,now,guidance['stop'])
                return
            slot,goal=remaining
            task['slot']=slot
            task['anchors'][task['index']-1]=(*pose,'start')
            task['anchors'][task['index']]=goal
            task['revision']=task.get('revision',1)+1
            if self.run_record is not None:
                self.run_record.setdefault('route_changes',[]).append(dict(
                    revision=task['revision'],anchors=list(task['anchors']),seq=seq))
            task['locked_route']=True
            task['until']+=now-task.pop('waiting_since',now)
            for key in ('reverse_auto_recovery','resume_requested','pause_reason','locked_clear_frames'):
                task.pop(key,None)
            self.record('reverse','三张停稳新画面已核对保护边，按重算的剩余路线继续')
        self.phase='reverse'
        self.message='按实测左侧、右侧和后边低速倒车'
        x0,y0,_,_=task['anchors'][task['index']-1]
        x1,y1,heading,_=task['anchors'][task['index']]
        c,s=math.cos(heading),math.sin(heading)
        remain=-(x1-pose[0])*c-(y1-pose[1])*s
        cross=-(pose[0]-x0)*s+(pose[1]-y0)*c
        err=wrap(heading-pose[2])
        task['remaining_m']=round(max(0.,remain),3)
        if abs(cross)>.035 or abs(err)>.18 or remain<-.04:
            reason='车身偏离剩余路线，请结束任务并重新预演'
            task.update(route_obsolete=True,pause_reason=reason)
            self.hold(task,now,reason)
            return
        if remain<=.016:
            # The same verified stage owns stopping and completion. Arrival does
            # not depend on whether a final sample happened to send nonzero speed.
            if self.run_record is not None:
                task['locked_terminal']=True
                self.finish_locked_bay(task,frame,guidance,wheel,drive,pose,now)
                return
            self.sdk('drive/stop',{'token':self.token})
            if self.wheel_is_stopped(wheel,drive,.22):
                task['index']+=1
            return
        previous=task.get('locked_command_frame')
        if previous and (seq<=previous[0] or captured<=previous[1]):
            return
        survey=task.get('finish_survey')
        speed=.018 if survey and remain<=survey.blind_distance else .025
        if blind:
            proof=task['finish_proof']
            progress,stamp=proof.setdefault('progress',(proof['travel'],now))
            if proof['travel']>=progress+.002:
                proof['progress']=proof['travel'],now
            elif now-stamp>1.5:
                self.hold(task,now,'末段双轮里程没有增加，已停车等待复核',visual_retry=True)
                return
            self.message='已验证盲区净距，按双轮反馈低速直倒收尾'
            if not task.get('in_blind_finish'):
                self.record('reverse',f"实测帧 {proof['seq']} 验证末段直倒，接续双轮反馈")
            task['in_blind_finish']=True
            linear,angular=-.018,0.
        else:
            if task.pop('in_blind_finish',None):
                task.pop('finish_proof',None)
            linear=-min(speed,max(.012,.38*remain))
            angular=max(-.10,min(.10,1.5*err+2.*cross))
            if guidance['stop'] is None:
                self.admit_blind_finish(task,guidance,pose,remain,heading,drive)
            linear,angular=self.clearance_limited_reverse(task,task['guide'],frame,guidance,
                                                           guidance.get('relative_pose') or {},drive,
                                                           linear,angular,now-captured)
        live=self.preview()
        sent=time.monotonic()
        if not self.locked_scope_matches(live,task['locked_bay']) or not 0<=sent-captured<=CENTERING_CAPTURE_MAX_S:
            self.hold(task,sent,'相机来源变化或保护边画面已过期',visual_retry=True)
            return
        if not 0<=sent-wheel['stamp']<=.30:
            self.hold(task,sent,'等待新的双轮编码器反馈')
            return
        if (live['seq'],live['captured'])!=(seq,captured):
            # Do not repeat a command from the older proof. A fresh consistent
            # exposure will be consumed on the next control tick without a stop.
            update=self.locked_guidance(task,live,sent)
            if update['stop'] and not self.blind_finish_ok(task,live,update,pose,sent):
                self.hold(task,sent,update['stop'],visual_retry=True)
            return
        if not linear:
            self.hold(task,now,'实测保护边净距不足以覆盖车身扫掠',visual_retry=True)
            return
        try:
            self.sdk('drive/command',{'token':self.token,'linear':linear,'angular':angular},wheel['stream'])
        except OSError:
            self.hold(task,now,'速度指令暂未收到确认')
            return
        task['locked_command_frame']=seq,captured
        if blind:
            guidance.update(source='bounded_wheels',stop=None,stop_code=None)

    def reverse_visual_ready(self,task,guide,frame,guidance,wheel,drive,pose,now):
        reason=guidance.get('stop')
        code=guidance.get('stop_code') or ('visual_consensus' if guidance.get('stabilizing') else None)
        observed=((frame.get('observations') or {}).get(task['plan_id']) or {}) if frame else {}
        boundary_conflict=(frame and frame.get('ground_epoch')==task['ground_epoch']
                           and frame.get('calibration_revision')==task['bev_revision']
                           and 0<=now-frame['captured']<=.35
                           and observed.get('epoch')==task['ground_epoch']
                           and (observed.get('seq'),observed.get('captured'))==(frame.get('seq'),frame['captured'])
                           and observed.get('conflicting_seed') is True)
        if boundary_conflict:
            reason='实测胶带与原车位冲突，请停稳后重新选位'
        if boundary_conflict or task.get('route_obsolete') or guidance.get('can_replan') or code in REVERSE_CHANGED_GEOMETRY:
            task.update(vision_hold=True,route_obsolete=True)
            if code=='boundary_clearance':
                close=sorted({i for margins in (guidance.get('protection_margins_m') or (),
                                                guidance.get('observed_boundary_margins_m') or ())
                              for i,margin in enumerate(margins) if i!=guide.entry and margin is not None
                              and margin<=guide.pad})
                if close:
                    reason=self.protection_labels(task,guide,close)+'实测净距已到停车阈值，请现场核对'
            self.hold(task,now,reason or '旧路线已偏离，等待实测车位重新规划')
            return False
        if reason and code not in REVERSE_WAIT_STOPS:
            task['vision_hold']=True
            self.hold(task,now,reason)
            return False
        observed_id=frame.get('ground_slot_id') if frame else None
        same_scene=bool(frame and frame.get('ground_epoch')==task['ground_epoch']
                        and frame.get('calibration_revision')==task['bev_revision']
                        and frame.get('wheel_stream',task['stream'])==task['stream'])
        matched=same_scene and self.reverse_frame_matches(task,guide,frame,guidance,now)
        side_edges=(guidance.get('relative_pose') or {}).get('side_edges')
        if matched and side_edges:
            task['measured_side_edges']=side_edges
        if frame:
            task['reverse_observed_id']=observed_id
        if matched and observed_id!=task['ground_slot_id'] and not task.get('reverse_physical_identity'):
            # Count the first physical reassociation at standstill. Later labels
            # can share these votes only with their own current geometry proof.
            task['reverse_physical_identity']=True
            task.setdefault('reverse_consensus_since',now)
        if (matched and (guidance.get('tracked_bay') or {}).get('proof_kind')=='locked_u'
                and not task.get('reverse_locked_u_confirmed')):
            task['reverse_locked_u_confirmed']=True
            task.setdefault('reverse_consensus_since',now)
        if same_scene:
            gap_seq=observed.get('last_boundary_gap_seq')
            if (type(gap_seq) is int and observed.get('epoch')==task['ground_epoch']
                    and observed.get('plan_id')==task['plan_id'] and type(frame.get('seq')) is int
                    and task.get('reverse_boundary_gap_seq',-1)<gap_seq<=frame['seq']):
                task['reverse_boundary_gap_seq']=gap_seq
                task.setdefault('reverse_consensus_since',now)
                task.pop('reverse_clear_frames',None)
        adequate=(guidance.get('source')=='visual' and guidance.get('recovery_room') and matched)
        if reason or not adequate or task.get('reverse_start') is None:
            task.setdefault('reverse_consensus_since',now)
        since=task.get('reverse_consensus_since')
        if since is None:
            return True
        frames=task.setdefault('reverse_clear_frames',deque(maxlen=3))
        seq,captured=guidance.get('seq'),guidance.get('captured')
        still=self.wheel_is_stopped(wheel,drive,.25)
        stopped_at=wheel['stamp']-wheel['stationary_s']
        frame_capture=frame.get('captured') if frame else None
        age_limit=.45 if observed_id==task['ground_slot_id'] else CENTERING_CAPTURE_MAX_S
        valid=bool(adequate and still and same_scene and type(seq) is int and isinstance(captured,(int,float))
                   and 0<=now-captured<=age_limit and captured>=max(since,stopped_at)
                   and seq>=task.get('reverse_boundary_gap_seq',-1))
        if (not still or (frame and not same_scene) or (frames and frames[0][1]<stopped_at)
                or (frames and isinstance(frame_capture,(int,float)) and frame_capture-frames[0][1]>=.65)):
            frames.clear()
        if valid and (not frames or (seq>frames[-1][0] and 0<captured-frames[-1][1]<.65)):
            frames.append((seq,captured))
        elif valid and (seq,captured)!=frames[-1]:
            frames.clear()
        elif (not valid and same_scene and isinstance(frame_capture,(int,float))
              and 0<=now-frame_capture<=age_limit and not adequate):
            # Two current rear corners and three mutually corroborated lines can
            # bridge a missed fit, but only fresh proven frames ever count as votes.
            if not (frames and task.get('reverse_locked_u_confirmed')
                    and guidance.get('recovery_room') and not guidance.get('tracked_bay')
                    and 0<=now-frame_capture<=CENTERING_CAPTURE_MAX_S
                    and self.tracked_boundary_displacement_ok(guide,observed.get('delta'))
                    and self.locked_u_observation(task,guide,frame,observed)):
                frames.clear()
        if valid and not reason and len(frames)==3 and guide.streak>=3:
            task.pop('reverse_consensus_since')
            task.pop('reverse_clear_frames')
            if observed_id!=task['ground_slot_id']:
                message=('三张停稳新画面已核对原车位保护边和后角，从当前姿态继续' if observed_id is None
                         else '三张停稳新画面确认是同一车位，从当前姿态继续')
                self.record('recovering',message)
            return True
        location='车位入口外' if self.nominal_rear_gap(task,pose)>0 else '倒车途中'
        missing=guidance.get('missing_protected_edges') or ()
        if not frame or code=='delayed_visual':
            detail='未收到新鲜画面'
        elif missing:
            detail=self.protection_labels(task,guide,missing)+'未测到有效净距'
        elif guidance.get('source')=='visual' and not guidance.get('recovery_room'):
            detail='已测保护边距不足以覆盖制动'
        elif guidance.get('source')!='visual' or not matched:
            detail='实测边角还不能确认原车位'
        else:
            detail=f'停稳后的有效画面 {len(frames)}/3 张'
        if now-since>=VISUAL_RECOVERY_TIMEOUT:
            task['vision_hold']=True
            locked=task.get('size_lock') or {}
            can_retry=locked.get('consistent') is True and locked.get('revoked') is False
            message=f'{location}已停车，{detail}'
            self.hold(task,now,message if can_retry else message+'，可停稳后现场接管',visual_retry=can_retry)
            return False
        self.message=f'{location}等待复核，{detail}'
        self.sdk('drive/stop',{'token':self.token})
        return False

    def corner_wait(self, task, now, reason):
        dock = task['corner_dock']
        if not dock.recovery:
            dock.samples.clear()
            dock.recovery = True
            dock.wait_started = now
        self.sdk('drive/stop',{'token':self.token})
        self.message = reason
        if now-dock.wait_started >= VISUAL_RECOVERY_TIMEOUT+2.:
            self.finish('stopped',reason+'，请重新定位车位')

    def corner_vision_gate(self, task, frame, wheel, drive, now):
        dock = task['corner_dock']
        still = self.wheel_is_stopped(wheel,drive)
        stopped_since = wheel['stamp']-wheel['stationary_s'] if still else None
        seen = dock.observe(frame,task,now,stopped_since)
        if seen=='conflict':
            self.finish('stopped','实测边线或数据源与原车位冲突，已停车')
            return
        if seen=='no_camera':
            self.corner_wait(task,now,'等待同一标定的实时四摄和双轮位姿')
            return
        if dock.bay is None or (dock.recovery and (seen!='confirmed' or not still)):
            self.corner_wait(task,now,'停稳核对同一车位的三个新边角观测')
            return
        if dock.recovery:
            dock.recovery = False
            self.record(self.phase,'停稳后重新确认原车位，自动续泊')
        return True

    def corner_reverse(self, task, frame, wheel, drive, local, now):
        dock = task['corner_dock']
        survey = dock.survey
        self.phase = 'reverse'
        if not self.corner_vision_gate(task,frame,wheel,drive,now):
            return
        odom = (wheel['x'],wheel['y'],wheel['yaw'])
        still = self.wheel_is_stopped(wheel,drive)
        start = task['start_ground_pose']
        pose = dock.pose_bay.relative((*world(local[:2],start),wrap(start[2]+local[2])))
        x,y,yaw = pose
        target_x,target_y,target_yaw = survey.target
        remaining = x-target_x
        task['remaining_m'] = round(max(0.,remaining),3)
        distance_left,time_left = dock.budget(odom,now)
        visible = now-dock.anchor[0]<=CORNER_FRAME_AGE
        extra = dict(stage='corner_visible' if visible else 'blind_odometry', reference_seq=dock.anchor[2],
                     reserve_m=round(distance_left,4), remaining_time_s=round(time_left,3),
                     corners=dock.pose_bay.points(survey,dock.entry,dock.order))
        if task['guidance'] is not None:
            task['guidance']['corner_docking'] = extra
        self.run_record['corner_docking'] = extra

        if remaining <= .007 or dock.terminal:
            dock.terminal = True
            self.sdk('drive/stop',{'token':self.token})
            self.message = '已到目标停点，核对双轮与车身四角'
            if not still:
                return
            proof=dock.outcome(pose)
            proof['verified'] = bool(proof['verified'] and distance_left>=0 and time_left>=0
                                     and task.get('corner_reverse_sent'))
            self.run_record['end_pose'] = list(odom)
            self.run_record['corner_terminal'] = proof
            verified = proof['verified']
            reason = '实测车位及双轮位姿已确认四角入框' if verified else '定位余量不足，待现场确认四角'
            self.remember_terminal('success' if verified else 'pending',reason,verified,reason)
            self.run_record['terminal']['requires_four_corners'] = not verified
            self.finish('complete' if verified else 'pending',reason,emergency=False)
            return

        if not visible and not dock.frozen:
            self.corner_wait(task,now,'靠近阶段缺少新边角，等待锁定实测车位')
            return
        if distance_left<=survey.braking+.002 or time_left<=.50:
            self.corner_wait(task,now,'已到实测轮里程或时间上限，等待重新看见原车位')
            return

        desired = math.atan2(y-target_y, remaining)
        pad = survey.padding(dock.high_travel + remaining/max(.90,math.cos(yaw)) + survey.braking)
        # For a fixed yaw and a straight translation the endpoints bound the entire sweep.
        end_y = y-remaining*math.tan(yaw)
        coast = (target_x-math.cos(yaw)*survey.braking,end_y-math.sin(yaw)*survey.braking,yaw)
        if abs(wrap(yaw-target_yaw))>YAW_TOLERANCE or abs(end_y-target_y)>.014:
            error = wrap(desired-yaw)
            # Re-aim while the full chassis and its rotation sweep are outside the mouth.
            length,width,forward,left = survey.hull
            radius = math.hypot(length/2+abs(forward),width/2+abs(left))
            if (not visible or x-radius<=survey.depth+pad+.015
                    or abs(wrap(desired-target_yaw))>YAW_TOLERANCE-survey.yaw_error or abs(error)>.16):
                self.corner_wait(task,now,'车身未对正，停稳等待可用角点复核')
                return
            angular = max(-.08,min(.08,1.8*error))
            linear = 0.
        else:
            here,after = survey.margins(pose),survey.margins(coast)
            if min(here[0],*here[2:],after[0],*after[2:])<=pad:
                self.corner_wait(task,now,'制动后车身扫过的区域没有足够净距')
                return
            if survey.margins((target_x,end_y,yaw))[1]<=pad:
                self.corner_wait(task,now,'最前端四角的净距不足，车辆已停车')
                return
            linear = -min(CORNER_MAX_SPEED,max(.008,remaining*.6), (distance_left-survey.braking)*2.)
            angular = 0.

        latest=self.preview()
        sent_at=time.monotonic()
        if (not latest or latest['ground_epoch']!=task['ground_epoch']
                or latest['calibration_revision']!=task['bev_revision'] or latest['wheel_stream']!=task['stream']
                or not 0<=sent_at-latest['captured']<=CORNER_FRAME_AGE
                or sent_at-self.last_ping>OPERATOR_TIMEOUT
                or not 0<=sent_at-wheel['stamp']<=.30):
            self.corner_wait(task,sent_at,'画面、轮反馈或页面心跳已超时')
            return
        if self.hold_wrong_bay_size(task,latest,sent_at):
            return
        if latest['seq']!=frame['seq']:
            latest_obs = (latest.get('observations') or {}).get(task['plan_id']) or {}
            latest_size = latest.get('size_evidence') or {}
            if (latest_obs.get('conflicting_seed') or (latest_obs.get('size_evidence') or {}).get('conflict')
                    or (dock.frozen and dock.disagrees_with_tape(latest_obs))):
                self.finish('stopped','收到相冲突的车位证据，已停车')
                return
            if (latest.get('ground_slot_id') not in (None,task['ground_slot_id']) and latest_size.get('consistent')
                    and not dock.same_surveyed_bay(latest,latest_obs)):
                self.finish('stopped','出现其他车位，已停车核对原框')
                return
        self.sdk('drive/command',{'token':self.token,'linear':linear,'angular':angular},wheel['stream'])
        if linear:
            task['corner_reverse_sent'] = True
        self.message = ('同一车位 · 低速直退至实测停点' if visible else '车位进入盲区 · 双轮反馈低速直退')

    def tick(self):
        now = time.monotonic()
        elapsed = now-self.last_ping
        autonomous = bool(self.task and self.task['mode']=='autonomous')
        monday = bool(self.task and self.task.get('algorithm_version')==MONDAY_ALGORITHM)
        if elapsed > LEASE_IDLE_TIMEOUT and not autonomous:
            self.finish('stopped','泊车页面连接已失效',release=True,
                        emergency=bool(self.task or self.manual_until))
            return
        if self.manual_finish and now>=self.manual_finish['until']:
            self.finish('ready','本次现场点动确认已超时',emergency=False)
            return
        t = self.task
        if t and now-t.get('waiting_since',now)>=LEASE_IDLE_TIMEOUT:
            reason=t.get('pause_reason','等待反馈')
            self.finish('fault',f'{reason}；暂停已满 60 秒，任务结束')
            return
        if elapsed > OPERATOR_TIMEOUT and self.manual_until:
            self.finish('stopped','手动续令中断，已停车',emergency=False)
        if now>=self.next_renew:
            try:
                self.sdk('control/heartbeat',{'token':self.token})
            except OSError as error:
                if t is not None and not (isinstance(error,HTTPError) and error.code in (401,403)):
                    self.hold(t,now,'正在重新连接底盘')
                else:
                    self.finish('fault','底盘授权失效，已请求停车',release=True)
                return
            self.next_renew = now+.65
        if self.manual_until and now>=self.manual_until:
            self.sdk('drive/stop',{'token':self.token})
            self.manual_until = 0.
            self.phase,self.message = 'ready','手动指令已超时，已请求停车'
        if t is None:
            return
        with self.ping_lock:
            missed = self.missed_run is not None and self.missed_run == t.get('run_id')
            self.missed_run = None
        if (elapsed > OPERATOR_TIMEOUT or missed) and not autonomous:
            if t.get('corner_dock'):
                self.finish('stopped','网页失联，已停止本次泊车',release=True)
                return
            t.pop('resume_requested',None)
            self.hold(t,now,'看板通信暂时中断')
            return
        try:
            state = self.sdk('state')
            if state['drive']['emergency_stop']:
                reason = state['drive'].get('encoder_stop_reason')
                if reason:
                    message = f"第 {t['index']} 段停车，{reason}。请核对轮反馈并现场复位"
                    if self.run_record is not None:
                        self.run_record.setdefault('first_fault', dict(
                            stage=self.phase, index=t['index'], reason=reason,
                            wheel=(state.get('wheel_odometry') or {}).get('last_incomplete_samples'),
                            at_mono=time.monotonic()))
                    raise ValueError(message)
                raise ValueError('底盘急停已锁定，请现场复位')
            w,(x,y,yaw) = self.feedback(state)
        except (OSError,FeedbackUnavailable):
            if t.get('corner_dock'):
                self.corner_wait(t,now,'等待同一个双轮编码器数据流恢复')
                return
            self.hold(t,now,'等待新的双轮编码器反馈')
            return
        if w['stream']!=t['stream']:
            raise ValueError('编码器坐标已重置，请重新规划')
        local = self.local_pose(t,(x,y,yaw))
        guide=t.get('guide')
        locked_reverse=bool(t.get('locked_bay') and t['index']<len(t['anchors'])
                            and t['anchors'][t['index']][3]=='reverse')
        guidance=observed_frame=observation_log=None
        if guide or t.get('size_lock'):
            observed_frame=self.preview()
        if t.get('locked_bay'):
            now=time.monotonic()
        if self.hold_wrong_bay_size(t,observed_frame,now):
            return
        if guide:
            if t.get('locked_bay'):
                guidance=self.locked_guidance(t,observed_frame,now)
            else:
                guidance=guide.evaluate(observed_frame,local,now)
            if not autonomous and not t.get('locked_bay'):
                guidance.update(centering_applied=False,bounded_reverse_applied=False)
                if observed_frame:
                    detected_slot=observed_frame.get('ground_slot_id')
                    if (detected_slot is not None and detected_slot!=t['ground_slot_id']
                            and guidance.get('stop_code') not in REVERSE_CHANGED_GEOMETRY):
                        if guidance.get('source')=='reacquired':
                            guidance.update(stop='实测边线已偏离原车位，已停止原路线',stop_code='target_conflict')
                        elif not self.reverse_frame_matches(t,guide,observed_frame,guidance,now):
                            guidance.update(stop='车位编号已变化，等待实测边线确认同一车位',stop_code='target_consensus')
                    selected=(observed_frame.get('observations') or {}).get(t['plan_id']) or {}
                    if (guidance.get('stop_code') not in REVERSE_CHANGED_GEOMETRY
                            and selected.get('registration_issue') in ('inconsistent_position','inconsistent_angles')
                            and 0<=now-selected.get('captured',-math.inf)<=.45):
                        # An inconsistent partial line is not evidence that a bay moved.
                        guidance.update(stop='本帧胶带几何尚未一致，已停车复核',stop_code='partial_visual',
                                        recovery_room=False,centering=None,bounded_protection=None)
            if t.get('vision_hold') and guidance.get('can_replan'):
                t['route_obsolete']=True
            if (not t.get('locked_bay') and t.get('vision_hold') and not t.get('reverse_auto_recovery')
                    and self.original_target_visible(t,observed_frame,guidance)):
                guidance=dict(guidance,can_replan=True,stop='原车位已重新确认，可从停稳位置重新规划')
            if t.get('route_obsolete') and not guidance['stop']:
                guidance=dict(guidance,stop='旧路线已偏离，等待实测车位重新规划')
            t['guidance']=guidance
            t['last_local']=local
            if self.run_record is not None and observed_frame:
                seq=observed_frame['seq']
                if t.get('last_observation_seq')!=seq:
                    t['last_observation_seq']=seq
                    evidence=observed_frame.get('observations',{}).get(t['plan_id'])
                    log=self.run_record.setdefault('observations',[])
                    observation_log=dict(t=round(now-self.trace_started,3),seq=seq,pose=list(local),
                                         ground_slot_id=observed_frame.get('ground_slot_id'),
                                         projected_scene_corners=observed_frame.get('observed_corners'),
                                         observation=evidence,guidance=dict(guidance),stage=self.phase)
                    if len(log)<1600 and self.evidence_bytes<1250000:
                        log.append(observation_log)
                        self.evidence_bytes+=len(json.dumps(observation_log,separators=(',',':')))
                    else:
                        tail=self.run_record.setdefault('observation_tail',[])
                        tail.append(observation_log)
                        if len(tail)>32:
                            del tail[0]
                    images=self.run_record.setdefault('keyframes',[])
                    if len(images)<30 and observed_frame.get('jpeg_wifi') and len(observed_frame['jpeg_wifi'])<23000 and (
                            not images or now-t.get('last_keyframe',0)>=4 or images[-1]['stage']!=self.phase):
                        images.append(dict(seq=seq,stage=self.phase,jpeg=base64.b64encode(observed_frame['jpeg_wifi']).decode('ascii')))
                        t['last_keyframe']=now
        vision_recovered=False
        if 'waiting_since' in t and not locked_reverse:
            if not autonomous and t.get('reverse_auto_recovery') and not t.get('resume_requested'):
                if not self.reverse_visual_ready(t,guide,observed_frame,guidance,w,state['drive'],local,now):
                    return
                vision_recovered=True
            elif not autonomous and (not t.get('resume_requested') or t.get('route_obsolete')):
                self.hold(t,now,t['pause_reason'])
                return
            drive = state['drive']
            if w['stationary_s']<.22 or any(drive[k] for k in
                    ('linear_m_s','angular_rad_s','target_linear_m_s','target_angular_rad_s')):
                self.hold(t,now,'连接已恢复，等待车轮停稳')
                return
            t.pop('resume_requested',None)
            t.pop('reverse_auto_recovery',None)
            t['until']+=now-t.pop('waiting_since')
            t.pop('pause_reason',None)
            t.pop('vision_hold',None)
            t.pop('reverse_consensus_since',None)
            t.pop('reverse_clear_frames',None)
            if (not vision_recovered and not autonomous and guide
                    and t['index']<len(t['anchors']) and t['anchors'][t['index']][3]=='reverse'):
                t['reverse_consensus_since']=now
            self.message='实测边线已重新确认原车位，自动续驶' if vision_recovered else '反馈已恢复，从当前姿态继续'
            self.record('recovering',self.message)
        if now>t['until'] and 'waiting_since' not in t:
            raise ValueError('里程计跟踪未在预计时间内完成')
        if self.run_record is not None and now>=self.trace_next and len(self.run_record['trace'])<1600:
            self.run_record['trace'].append([*(round(v,4) for v in local),round(now-self.trace_started,2)])
            self.trace_next=now+.28
        if locked_reverse:
            self.locked_reverse(t,observed_frame,guidance,w,state['drive'],local,now)
            if observation_log is not None:
                observation_log['guidance'].update(guidance)
            return
        anchors,index = t['anchors'],t['index']
        if t.get('corner_dock') and index<len(anchors):
            if anchors[index][3]=='reverse':
                self.corner_reverse(t,observed_frame,w,state['drive'],local,now)
                return
            if not self.corner_vision_gate(t,observed_frame,w,state['drive'],now):
                return
            if now-t['corner_dock'].anchor[0]>CORNER_FRAME_AGE:
                self.corner_wait(t,now,'对正前等待原车位的新边角')
                return
        escaping = index==1 and anchors[index][3].startswith('escape_')
        corners = t['slot'].corners
        if not escaping and any(_line_touches_body(edge,(*local,self.phase),*t['dimensions'])
                                for edge in zip(corners,corners[1:])):
            if not autonomous:
                if guide and index<len(anchors) and anchors[index][3]=='reverse':
                    t.update(vision_hold=True,route_obsolete=True)
                    self.hold(t,now,'根据当前路线估算，车身投影与保护边相交，请现场核对')
                    return
                raise ValueError('车辆触及车位边线，已停车，请重新选择路线')
            self.route_blocked(t,local,now,'车身触及车位边线',True,w['stationary_s']>=.22)
            return
        linear=angular=0.
        visual_command=bounded_speed=None
        if index==len(anchors):
            inside = pose_is_inside(t['slot'],local,*t['dimensions'],angle_tolerance=.10)
            still = (w['stationary_s']>=.22 and not any(state['drive'][k] for k in
                     ('linear_m_s','angular_rad_s','target_linear_m_s','target_angular_rad_s')))
            if not still:
                if autonomous:
                    self.auto_request(t,'hold')
                else:
                    self.sdk('drive/stop',{'token':self.token})
                return
            visual_inside=bool(guide and guidance['verified'] and
                abs(wrap(anchors[-1][2]+guidance['yaw_rad']-local[2]))<=.10)
            if not (inside or visual_inside) or not t.get('reverse_travel',0.)>0.005:
                raise ValueError('未确认车辆完成倒车入位，已停车')
            self.run_record['end_pose']=[x,y,yaw]
            if guide:
                evidence={'verified':visual_inside,'reason':'实测车体四边连续在框内' if visual_inside
                          else '待独立核验车体外沿与胶带内缘'}
            else:
                evidence=self.verify_terminal(t,local) if self.verify_terminal else {}
            verified = evidence.get('verified') is True
            if not verified:
                deadline=t.setdefault('verify_until',now+1.2)
                if now<deadline:
                    self.phase,self.message='verify','正在确认停车位置'
                    return
            message='倒车入库成功' if verified else '车辆已停稳，待确认入库'
            self.remember_terminal('success' if verified else 'pending',message,verified,
                                   evidence.get('reason') or 'terminal_evidence_unavailable')
            self.finish('complete' if verified else 'pending',message,emergency=False)
            return
        x0,y0,_,_ = anchors[index-1]
        x1,y1,heading,stage = anchors[index]
        if self.phase!=stage:
            self.record(stage,'进入第 %d 段，共 %d 段' % (index,len(anchors)-1))
        self.phase = stage
        err = wrap(heading-local[2])
        if t['settling']:
            if w['stationary_s']>=.22:
                if escaping and slot_overlaps_body(t['slot'],local,*t['dimensions']):
                    raise ValueError('起步挪车后车身尚未完全脱离车位线')
                t['index']+=1
                t['settling']=False
        elif stage in ('align','approach_turn'):
            if math.dist((x0,y0),local[:2])>.045:
                raise ValueError('原地转向时车身位移过大')
            if abs(err)<=.015:
                t['settling']=True
            else:
                angular = max(-.16,min(.16,2.*err))
        else:
            gear = -1 if stage.endswith('reverse') else 1
            c,s = math.cos(heading),math.sin(heading)
            dx,dy = local[0]-x0,local[1]-y0
            cross = -dx*s+dy*c
            progress = gear*(dx*c+dy*s)
            remaining = math.hypot(x1-x0,y1-y0)-progress
            side_bias,yaw_bias=(0.,0.)
            if stage=='reverse':
                if t.get('reverse_start') is not None:
                    xstamp,ystamp=t['reverse_start']
                    along=-(local[0]-xstamp)*c-(local[1]-ystamp)*s
                    t['reverse_travel']=max(t.get('reverse_travel',0.),along)
                vision=t['vision']
                previous_warning=vision.warning
                side_bias,yaw_bias=vision.update(observed_frame if guide else self.preview(),w['stamp'],local,time.monotonic())
                self.message=('轮式跟踪 · 视觉微调 %.1f cm / %.1f°' %
                              (side_bias*100,math.degrees(yaw_bias))
                              if side_bias or yaw_bias else '轮式跟踪 · 等待稳定双角')
                if vision.warning:
                    self.message='已忽略异常视觉 · 继续按轮式反馈跟踪'
                    if previous_warning is None:
                        self.record(stage,'忽略异常视觉：横向 %.1f cm，纵向 %.1f cm，航向 %.1f°' %
                                    vision.warning)

            if stage=='reverse':
                t['remaining_m']=round(max(0.,remaining),3)
                if guide and autonomous and guidance['stop']:
                    t['vision_hold']=True
                    self.hold(t,now,guidance['stop'])
                    return
                if guide and not autonomous:
                    bounded_speed=self.bounded_reverse_speed(t,observed_frame,guidance,state['drive'],remaining,now)
                    if not vision_recovered and bounded_speed is None and not self.reverse_visual_ready(
                            t,guide,observed_frame,guidance,w,state['drive'],local,now):
                        return
                if guide and guide.enabled and bounded_speed is None and not monday:
                    side_bias=guidance['side_m']-(guide.profile['body_center_left_m'] or 0.)
                    yaw_bias=guidance['yaw_rad']
                    remaining+=guide.profile['body_center_forward_m']-guidance['along_m']
                    self.message='末段视觉闭环' if guidance['source']=='visual' else '末段有限轮式推算'
                t['remaining_m']=round(max(0.,remaining),3)
            if abs(cross)>.035 or progress<-.025 or remaining<-.04 or abs(err)>.18:
                raise ValueError('车身偏离当前路线段')
            if remaining<=.016:
                t['settling']=True
            else:
                linear = gear*min(.030 if escaping else .045,max(.018,.55*remaining))
                if stage=="reverse":
                    linear=max(linear,-.030)
                angular = max(-.10,min(.10,1.5*(err+yaw_bias)-gear*2.*(cross-side_bias)))
                if stage=='reverse' and guide and not autonomous:
                    if bounded_speed is not None:
                        linear,angular=bounded_speed,0.
                    else:
                        if not monday:
                            visual_command=self.centering_command(t,guide,observed_frame,guidance,local,
                                                                  state['drive'],remaining,now)
                        if visual_command==(0.,0.):
                            t['vision_hold']=True
                            self.hold(t,now,'实测偏差或净距超出低速居中范围，请停稳后重新对正')
                            return
                        if visual_command is not None:
                            linear,angular=visual_command
                        elif (self.nominal_rear_gap(t,local)<=CENTERING_ENTRY_GAP_M
                              and guidance.get('protection_margins_m')
                              and all(m is not None for m in self.protected_distances(guide,guidance).values())):
                            # A missing centering hint cannot bypass the same
                            # measured line guards on the nominal reverse command.
                            linear,angular=self.clearance_limited_reverse(
                                t,guide,observed_frame,guidance,guidance.get('relative_pose') or {},state['drive'],
                                linear,angular,now-guidance['captured'])
                            if not (linear or angular):
                                t['vision_hold']=True
                                self.hold(t,now,'保护边实测净距不足以覆盖当前车身扫掠，请停稳核对')
                                return
        try:
            if (linear or angular) and (not autonomous or t.get('size_lock')):
                live=self.preview()
                if self.hold_wrong_bay_size(t,live,time.monotonic()):
                    return
            if not autonomous and (linear or angular):
                if (not live or live.get('ground_epoch')!=t['ground_epoch']
                        or live.get('calibration_revision')!=t['bev_revision']):
                    self.hold(t,now,'相机画面已中断或标定已改变')
                    return
                if stage=='reverse' and guide:
                    age_limit=CENTERING_CAPTURE_MAX_S if visual_command is not None else .45
                    sent_at=time.monotonic()
                    if (not self.reverse_frame_matches(t,guide,live,guidance,sent_at)
                            or (live.get('seq'),live.get('captured'))!=(guidance.get('seq'),guidance.get('captured'))
                            or not 0<=sent_at-guidance['captured']<=age_limit
                            or (bounded_speed is not None and sent_at>=guidance['bounded_protection']['valid_until_mono'])):
                        t.setdefault('reverse_consensus_since',sent_at)
                        self.sdk('drive/stop',{'token':self.token})
                        self.message='画面已更新或超时，已停车等待实测保护边'
                        return
            if autonomous and (linear or angular):
                self.command_auto(t,local,linear,angular,w,now,w['stationary_s']>=.22)
                if self.phase=='blocked':
                    return
            elif autonomous:
                self.auto_request(t,'hold')
            else:
                self.sdk('drive/command',{'token':self.token,'linear':linear,'angular':angular},w['stream'])
            if stage=='reverse' and linear<0:
                t.setdefault('reverse_start',tuple(local[:2]))
                t['last_reverse_command']=time.monotonic()
                if visual_command is not None or bounded_speed is not None:
                    guidance.update(centering_applied=visual_command is not None,
                                    bounded_reverse_applied=bounded_speed is not None,
                                    applied_linear_m_s=linear,applied_angular_rad_s=angular)
                    if observation_log is not None:
                        observation_log['guidance'].update(guidance)
                    self.message=('低速倒车居中' if visual_command is not None
                                  else '按刚实测的保护边距短距直行')
        except HTTPError as exc:
            if autonomous:
                raise ValueError('底盘拒绝自主指令，已请求停车') from exc
            self.hold(t,now,'速度指令暂未收到确认')
        except OSError:
            self.hold(t,now,'速度指令暂未收到确认')

    def run(self):
        try:
            while not self.shutdown.wait(.09):
                with self.lock:
                    if self.token:
                        try:
                            self.tick()
                        except (OSError, ValueError, KeyError, TypeError) as exc:
                            self.finish('fault',str(exc))
                            self.shutdown.wait(.10)
        finally:
            with self.lock:
                self.finish('stopped','看板退出',release=True)
