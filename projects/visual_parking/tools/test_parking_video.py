import cv2
import numpy as np
import pytest
from collections import Counter, deque
import threading
from types import SimpleNamespace

from parking_video import VIDEO_TIERS, encode_ground_views, video_tier


def test_default_tiers_and_independent_explicit_choices():
    assert video_tier({},True)=='normal'
    assert video_tier({},False)=='full'
    assert video_tier({'quality':['wifi']},True)=='wifi'
    assert video_tier({'quality':['low']},True)=='low'
    assert video_tier({'quality':['low']},False)=='low'
    for values in (['low','wifi'],['missing'],[]):
        with pytest.raises(ValueError):
            video_tier({'quality':values},True)


def test_same_ground_image_only_encodes_requested_tiers_once(monkeypatch):
    im=np.full((600,600,3),[12,145,245],dtype=np.uint8)
    mask=np.ones((600,600),bool)
    mask[:,0:100]=False
    jpeg=cv2.imencode('.jpg',im)[1].tobytes()
    counts=[]
    real=cv2.imencode
    def inspected(ext,view,opts):
        counts.append((view.shape[0],opts[1]))
        return real(ext,view,opts)
    monkeypatch.setattr(cv2,'imencode',inspected)
    p=encode_ground_views(jpeg,mask,[300,300],(.49,.49,.26),['wifi','low','wifi'])
    assert sorted(counts)==[(192,32),(256,40)]
    assert set(p)=={'wifi','low'}
    for tier,b in p.items():
        img=cv2.imdecode(np.frombuffer(b,np.uint8),cv2.IMREAD_COLOR)
        n=VIDEO_TIERS[tier][0]
        assert img.shape==(n,n,3)
        # JPEG chroma subsampling varies between codecs over the black chassis.
        assert img[n//2,n//2].max()<=8 and img[n//2,2].max()<=8
        assert int(img[n//4,n//2,2])-int(img[n//4,n//2,0])>180
    counts.clear()
    assert encode_ground_views(b'',None,None,None,[])=={} and not counts
    only=encode_ground_views(jpeg,mask,[300,300],(.49,.49,.26),['normal'])
    assert set(only)=={'normal'} and counts==[(320,45)]

def video_data(dashboard):
    data = dashboard.Data.__new__(dashboard.Data)
    data.watch_plans = {}
    data.shutdown = threading.Event()
    data.changed = threading.Condition()
    data.video_users = Counter({'normal': 1})
    data.video_error = None
    data.video_frame = None
    data.video_origin = (300., 300.)
    data.dimensions = (.49, .49, .26)
    data.origin = 'http://test'
    data.camera_sample = None
    data.video_pending = []
    data.video_mask = (data.origin, 407, np.ones((600,600), bool))
    data.ground = dashboard.GroundScene()
    data.ground.source_changed((data.origin, 'session', 407, 'active'))
    return data


def submit_frame(data, seq, stamp, jpeg=b'jpeg'):
    data.camera_sample = (data.origin, jpeg, ('active', 407, seq, (seq,)*4, stamp))
    data.video_pending.append(data.camera_sample)


def wheel_sample(data, stamp, x, stream='wheels'):
    data.ground.wheel(dict(fresh=True, stream=stream, stamp=stamp, x=x, y=0., yaw=0., stationary_s=0.))


@pytest.fixture
def sized_route(monkeypatch):
    import parking_dashboard as dashboard

    clock=[10.]
    monkeypatch.setattr(dashboard.time,'monotonic',lambda: clock[0])
    data=video_data(dashboard)
    data.lock=threading.RLock()
    data.camera_error=None
    data.frame_archive=deque(maxlen=12)
    data.video_mask=(*data.video_mask,[])
    data.selected_maps={}
    data.latest_choice=None
    data.planning_lock=threading.Lock()
    data.plan_cache={}
    data.bay_width=data.bay_depth=.67
    data.hull=(.49,.49,0.,0.)
    data.geometry_profile={'mode':'shadow'}
    data.qa=None
    support=np.ones((600,600),bool)
    calls=[]
    wheel_sample(data,clock[0],0.)

    def publish(width,depth,*,missing=(),slot='main',center=-.86):
        seq=len(data.frame_archive)+1
        captured=clock[0]
        nominal=[(center+.335,.335),(center+.335,-.335),
                 (center-.335,-.335),(center-.335,.335)]
        # Keep the proposed preview the same nominal .67m box in every case.
        # Only the current image changes, including which sides can be measured.
        actual=[(center+depth/2,width/2),(center+depth/2,-width/2),
                (center-depth/2,-width/2),(center-depth/2,width/2)]
        image=np.full((600,600,3),175,np.uint8)
        pixels=[(round(300-y*150),round(300-x*150)) for x,y in actual]
        for index in range(4):
            if index not in missing:
                cv2.line(image,pixels[index],pixels[(index+1)%4],(12,12,12),7)
        preview=dict(reference_applied=False,observed_corner_indices=[0,1],width_nominal_m=.67,
                     current_pose={'center_px':[300,300]},
                     slot_corners_px=[[300-y*150,300-x*150] for x,y in nominal])
        frame=dict(seq=seq,captured=captured,ground_slot_id=slot,ground_epoch=data.ground.epoch,
                   ground_pose=(0.,0.,0.),pose_odom=(0.,0.,0.),calibration_revision=407,
                   wheel_stream='wheels',body_origin_px=(300.,300.),geometry_profile=data.geometry_profile,
                   reference_bay_size_m=(.67,.67),observed_corners=nominal,jpeg=b'fixture',
                   body_dimensions_m=(.49,.49),observations={},straight_preview=preview,
                   partial_tape=dict(observed_corner_indices=[0,1],observed_spans_px=[],quality='stable',
                                     consistent_frames=3,track_id='fixture'))
        frame['size_evidence']=dashboard.measure_candidate_size(image,support,frame,data.hull)
        wheel_sample(data,captured,0.)
        with data.lock:
            data.ground.slots[slot]=nominal
            data.frame=frame
            data.frame_archive.append((frame,support,{}))
        return frame,image

    def sdk(path,body=None,stream=None):
        calls.append((path,body))
        if path=='state':
            return {'service_online':True,'simulation':False,'can_state':'up','control_mode':'webui',
                    'control':{'disable_error':None},
                    'drive':dict.fromkeys(('emergency_stop','enabled','linear_m_s','angular_rad_s',
                                           'target_linear_m_s','target_angular_rad_s'),0),
                    'motors':{side:{'online':True} for side in ('left','right')},
                    'wheel_odometry':dict(x=0.,y=0.,yaw=0.,fresh=True,stream='wheels',
                                          stamp=clock[0],stationary_s=.5)}
        return {}

    drive=dashboard.ParkingDrive(data.drive_frame,data.shutdown,resolve_plan=data.resolve_plan,
                                 select_reobserved=data.select_reobserved)
    drive.token=drive.owner='test'
    drive.phase='ready'
    drive.last_ping=clock[0]
    drive.sdk=sdk
    return data,drive,publish,clock,calls


def choose_size_route(data,frame,**overrides):
    body=dict(slot_id=frame['ground_slot_id'],epoch=frame['ground_epoch'],frame_seq=frame['seq'],edge_id=0)
    return data.select_ground_edge(dict(body,**overrides))


@pytest.mark.parametrize(('width','depth','missing'), [
    (.55,.55,()), (.80,.80,()), (.67,.55,()), (.67,.80,()), (.67,.67,(0,)),
])
def test_new_selection_and_start_require_real_width_and_depth(sized_route,width,depth,missing):
    data,drive,publish,_,calls=sized_route
    frame,_=publish(width,depth,missing=missing)
    assert not frame['size_evidence']['consistent']
    # This is the same proposed .67m plan a nominal-preview route used to accept.
    # A crafted request and a direct start with a cached legacy plan cannot authorize it.
    with pytest.raises(ValueError,match='实测|登记车位'):
        choose_size_route(data,frame,size_evidence={'consistent':True,'width_m':.67,'depth_m':.67})
    with data.lock:
        unverified=data.ground.choose(frame,0)
    with pytest.raises(ValueError,match='实测宽深'):
        drive.action('start',dict(session='test',plan_id=unverified['plan_id'],confirm_clear=True))
    assert drive.task is None
    assert not any(name=='drive/command' for name,_ in calls)


def test_validated_same_bay_starts_during_occlusion_but_mismatch_retires_it(sized_route):
    import parking_dashboard as dashboard

    data,drive,publish,clock,calls=sized_route
    clear,_=publish(.67,.65)
    assert clear['size_evidence']['consistent']
    selected=choose_size_route(data,clear)
    pid=selected['plan_id']
    clock[0]+=.1
    obscured,_=publish(.67,.65,missing=(0,))
    assert obscured['size_evidence']['depth_state']=='unavailable'
    assert data.resolve_plan(pid)['size_lock']['seq']==clear['seq']
    drive.action('start',dict(session='test',plan_id=pid,confirm_clear=True))
    assert drive.task['size_lock']['seq']==clear['seq']
    track=dashboard.BayShapeTrack()
    for _ in range(4):
        clock[0]+=.1
        obscured,image=publish(.67,.65,missing=(0,))
        obscured['observations'][pid]=dashboard.observe_bay(image,np.ones((600,600),bool),
                                                           data.ground.plans[pid],obscured,data.hull,track)
        drive.tick()
    assert any(name=='drive/command' and body['linear']<0 for name,body in calls)
    calls.clear()
    clock[0]+=.1
    wrong,_=publish(.67,.55)
    assert wrong['size_evidence']['conflict']
    drive.tick()
    assert drive.task['size_lock']['revoked'] and drive.task['route_obsolete']
    assert any(name=='drive/stop' for name,_ in calls)
    assert not any(name=='drive/command' for name,_ in calls)
    clock[0]+=.1
    publish(.67,.65,missing=(0,))
    with pytest.raises(ValueError,match='尺寸不符'):
        data.resolve_plan(pid)


def test_reobserved_slot_requires_both_independent_size_proofs(sized_route):
    import parking_dashboard as dashboard

    data,drive,publish,clock,calls=sized_route
    clear,_=publish(.67,.65)
    original=choose_size_route(data,clear)
    drive.action('start',dict(session='test',plan_id=original['plan_id'],confirm_clear=True))
    clock[0]+=.1
    target,image=publish(.67,.55,slot='other')
    mid=[-.525,0.]
    def current_observation():
        measured=dashboard.measure_candidate_size(image,np.ones((600,600),bool),target,data.hull)
        evidence=dict(measured,plan_id=original['plan_id'])
        observation=dict(plan_id=original['plan_id'],candidate_slot_id='other',entry_midpoint=mid,
                         size_evidence=evidence)
        target['observations'][original['plan_id']]=observation
        return observation

    task=drive.task
    guide=SimpleNamespace(evaluate=lambda *_:dict(source='reacquired',can_replan=True),recent_candidate=None)
    task.update(guide=guide,vision_hold=True)
    drive.hold(task,clock[0],'等待重定位')
    request=dict(session='test',run_id=task['run_id'],replan_only=True)
    guide.recent_candidate=current_observation()
    with pytest.raises(ValueError,match='实测宽度和深度'):
        drive.action('resume',request)
    assert data.latest_choice==original['plan_id'] and drive.task['plan_id']==original['plan_id']
    clock[0]+=.1
    target,image=publish(.67,.65,slot='other')
    observation=current_observation()
    with pytest.raises(ValueError,match='实测宽度和深度'):
        data.select_reobserved(target,dict(observation),None)
    guide.recent_candidate=observation
    chosen=drive.action('resume',request)['selection']
    assert chosen['plan_id']!=original['plan_id']
    assert drive.task is None
    assert not any(name=='drive/command' for name,_ in calls)


def test_perception_uses_newest_interpolated_exposure_and_skips_used_frames(monkeypatch):
    import parking_dashboard as dashboard

    data = video_data(dashboard)
    now=[10.]
    monkeypatch.setattr(dashboard.time,'monotonic',lambda: now[0])
    wheel_sample(data,9.91,0.)
    wheel_sample(data,9.97,.06)
    submit_frame(data,5,9.94)
    submit_frame(data,6,9.96)
    submit_frame(data,7,9.99)
    _,meta,pose,epoch=data.perception_sample(data.origin,'active',407,(5,)*4)
    assert meta[2]==6 and pose==pytest.approx((.05,0.,0.)) and epoch==data.ground.epoch

    now[0]=10.02
    wheel_sample(data,10.01,.10)
    _,meta,pose,_=data.perception_sample(data.origin,'active',407,(6,)*4)
    assert meta[2]==7 and pose==pytest.approx((.08,0.,0.))


def test_perception_frames_without_wheels_never_borrow_other_source_pose(monkeypatch):
    import parking_dashboard as dashboard

    data = video_data(dashboard)
    monkeypatch.setattr(dashboard.time,'monotonic',lambda: 10.)
    wheel_sample(data,9.,.8)
    submit_frame(data,8,9.95)
    _,meta,pose,_=data.perception_sample(data.origin,'active',407,(7,)*4)
    assert meta[2]==8 and pose is None
    assert data.perception_sample(data.origin,'replacement',407,(7,)*4) is None


@pytest.mark.parametrize('change', [None, 'instance', 'revision', 'origin', 'stale'])
def test_pose_stream_rechecks_source_after_encoding(monkeypatch, change):
    import parking_dashboard as dashboard

    data = video_data(dashboard)
    submit_frame(data, 6, 10.)
    wheel_sample(data, 10., 0.)
    now = [10.]
    monkeypatch.setattr(dashboard.time, 'monotonic', lambda: now[0])

    def encode(*_):
        origin, image, info = data.camera_sample
        if change == 'instance':
            data.camera_sample = (origin, image, ('replacement', *info[1:]))
        elif change == 'revision':
            data.camera_sample = (origin, image, (info[0], 408, *info[2:]))
        elif change == 'origin':
            data.origin = 'http://replacement'
        elif change == 'stale':
            now[0] += .36
        data.shutdown.set()
        return {'normal': b'encoded'}

    monkeypatch.setattr(dashboard, 'encode_ground_views', encode)
    data.compose_video()
    assert (data.video_frame is None) == (change is not None)
    if change is None:
        assert data.video_frame[0]['pose_live']


@pytest.mark.parametrize('stale_wheels', [False, True])
def test_camera_frames_continue_without_wheels_and_pose_recovers(monkeypatch, stale_wheels):
    import parking_dashboard as dashboard

    data = video_data(dashboard)
    if stale_wheels:
        wheel_sample(data, 9., .6, 'old-wheels')
        data.ground.anchor = (.6, 0., 0.)
    original_anchor = data.ground.anchor
    images = [cv2.imencode('.jpg', np.full((600,600,3), value, np.uint8))[1].tobytes()
              for value in (60, 120, 180)]
    submit_frame(data, 21, 9.90, images[0])
    monkeypatch.setattr(dashboard.time, 'monotonic', lambda: 10.)
    published = []

    def on_publish(_seconds):
        published.append(data.video_frame)
        if len(published) == 1:
            submit_frame(data, 22, 9.94, images[1])
        elif len(published) == 2:
            assert data.ground.anchor == original_anchor
            wheel_sample(data, 9.96, 1.)
            wheel_sample(data, 10., 1.08)
            submit_frame(data, 23, 9.98, images[2])
        else:
            data.shutdown.set()

    monkeypatch.setattr(data.shutdown, 'wait', on_publish)
    data.compose_video()
    assert [meta['seq'] for meta,_ in published] == [21,22,23]
    assert len({views['normal'] for _,views in published}) == 3
    for meta,_ in published[:2]:
        assert meta['pose_live'] is False and meta['pose'] is None and meta['live_pose'] is None
    recovered = published[2][0]
    assert recovered['pose_live'] is True
    assert data.ground.anchor == pytest.approx((1.04, 0., 0.))
    assert recovered['pose'] == pytest.approx((0., 0., 0.))
    assert recovered['live_pose'] == pytest.approx((.04, 0., 0.))


@pytest.mark.parametrize('wheel_arrives', [False, True])
def test_camera_briefly_waits_for_moving_wheel_bracket(monkeypatch, wheel_arrives):
    import parking_dashboard as dashboard

    data = video_data(dashboard)
    wheel_sample(data, 9.97, 0.)
    submit_frame(data, 6, 9.99)
    now = [10.]
    monkeypatch.setattr(dashboard.time, 'monotonic', lambda: now[0])

    def wait_for(predicate, timeout):
        assert not predicate()
        if wheel_arrives:
            now[0] = 10.03
            wheel_sample(data, 10.02, .05)
        else:
            now[0] = 10.10
        return predicate()

    def encode(*_):
        data.shutdown.set()
        return {'normal': b'encoded'}

    monkeypatch.setattr(data.changed, 'wait_for', wait_for)
    monkeypatch.setattr(dashboard, 'encode_ground_views', encode)
    data.compose_video()
    meta,_ = data.video_frame
    assert meta['pose_live'] is wheel_arrives
    if wheel_arrives:
        assert data.ground.anchor == pytest.approx((.02,0.,0.))
        assert meta['live_pose'] == pytest.approx((.03,0.,0.))
    else:
        assert data.ground.anchor is None and meta['pose'] is None and meta['live_pose'] is None


def test_monday_supervised_preview_and_execution_use_same_archived_route(sized_route):
    from parking_dec07 import VERSION, reverse_preview

    data, drive, publish, _, _ = sized_route
    from bay_observation import observe_bay

    frame, image = publish(.67, .65)
    selected = choose_size_route(data, frame)
    pid = selected['plan_id']
    drive.resolve_supervised_plan = data.resolve_supervised_plan
    with pytest.raises(ValueError, match='实测'):
        data.resolve_supervised_plan(pid)
    frame['observations'][pid] = observe_bay(
        image, np.ones(image.shape[:2], bool), data.ground.plans[pid], frame, data.hull)
    chosen = data.resolve_supervised_plan(pid)
    preview = chosen['straight_preview']
    bay = chosen['selected_bay']
    tape, yaw = data.ground.project_tape(bay, frame)
    expected = reverse_preview(tape, bay['inner_depth_m'], *frame['body_dimensions_m'],
                               measured_width_m=bay['inner_width_m'], straight_margin_m=.01,
                               origin_px=frame['body_origin_px'], maneuver=True, heading_choice='yaw:'+str(yaw))
    assert preview['status'] == 'ready'
    for key in ('poses', 'segments', 'reverse_distance_m', 'goal_heading_rad'):
        assert preview[key] == expected[key]
    assert preview['algorithm_version'] == VERSION
    assert 'algorithm_version' not in data.resolve_plan(pid)['straight_preview']

    drive.action('start', dict(session='test', plan_id=pid, confirm_clear=True))
    assert drive.task['anchors'][1:] == preview['segments']
    assert drive.run_record['algorithm_version'] == VERSION
