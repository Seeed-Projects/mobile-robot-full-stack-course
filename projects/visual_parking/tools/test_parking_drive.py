from types import SimpleNamespace
import math
import threading
from urllib.error import HTTPError

import pytest

import parking_drive
from parking_drive import ParkingDrive
from automatic_parking.parking_math import Slot


@pytest.fixture
def rig(monkeypatch):
    clock = SimpleNamespace(now=10.)
    monkeypatch.setattr(parking_drive.time,'monotonic',lambda:clock.now)
    slot=Slot((-.10,0),(-.77,0),.67)
    data={'width_nominal_m':.67,'observed_corner_indices':[0,1],
          'current_pose':{'center_px':[300,300]},
          'slot_corners_px':[[300-y*150,300-x*150] for x,y in slot.corners],
          'status':'ready','segments':[[-.435,0,0,'reverse']]}
    frame={'straight_preview':data,'body_dimensions_m':(.49,.49),'pose_odom':(0.,0.,0.),
           'wheel_stream':'original','captured':10.,'plan_id':'plan-a'}
    controller=ParkingDrive(lambda:frame,threading.Event(),resolve_plan=lambda key,heading:frame if key=='plan-a' else None)
    controller.token=controller.owner='test'
    controller.phase='ready'
    controller.last_ping=clock.now
    wheel=dict(x=0.,y=0.,yaw=0.,fresh=True,stream='original',stationary_s=.5)
    drive=dict.fromkeys(('emergency_stop','enabled','linear_m_s','angular_rad_s',
                         'target_linear_m_s','target_angular_rad_s'),0)
    requests=[]
    def sdk(path,body=None,stream=None):
        requests.append((path,body))
        if path=='state':
            return {'service_online':True,'simulation':False,'can_state':'up','control_mode':'webui',
                    'control':{'disable_error':None},'drive':drive,
                    'motors':{side:{'online':True} for side in ('left','right')},
                    'wheel_odometry':dict(wheel,stamp=clock.now)}
        return {}
    controller.sdk=sdk
    controller.action('start',{'session':'test','confirm_clear':True,'plan_id':'plan-a'})
    requests.clear()
    return controller,clock,wheel,drive,requests


def test_supervised_task_needs_explicit_resume_after_browser_or_encoder_drop(rig):
    controller,clock,wheel,_,requests=rig
    deadline=controller.task['until']
    clock.now+=3
    controller.tick()
    assert controller.phase=='paused'
    assert any(path=='drive/stop' for path,_ in requests)
    clock.now+=30
    controller.action('heartbeat',{'session':'test'})
    wheel['fresh']=False
    controller.tick()
    assert controller.phase=='paused' and controller.task
    assert not any(path=='drive/command' for path,_ in requests)
    clock.now+=.3
    wheel['fresh']=True
    controller.tick()
    assert controller.phase=='paused'
    controller.action('resume',{'session':'test','confirm_clear':True})
    controller.tick()
    assert controller.phase=='reverse' and controller.task['until']>deadline+30
    assert requests[-1][1]['linear']<0


def test_latched_emergency_and_new_encoder_stream_never_auto_resume(rig):
    controller,clock,wheel,drive,_=rig
    clock.now+=.1
    wheel['fresh']=False
    controller.tick()
    drive['emergency_stop']=True
    with pytest.raises(ValueError,match='急停'):
        controller.tick()
    drive['emergency_stop']=False
    wheel.update(fresh=True,stream='new')
    with pytest.raises(ValueError,match='重置'):
        controller.tick()


def test_supervised_overlap_requires_new_plan(rig):
    controller,_,wheel,_,requests=rig
    wheel['y']=.15
    with pytest.raises(ValueError,match='重新选择路线'):
        controller.tick()
    assert all(path!='drive/command' for path,_ in requests)


def test_completed_run_can_be_reopened_after_restart(rig,tmp_path):
    controller,clock,wheel,_,_=rig
    controller.archive=tmp_path/'runs.json'
    controller.verify_terminal=lambda *_:{'verified':True,'reason':'fresh_ground'}
    controller.tick()  # send the final reverse command before the encoder moves
    wheel['x']=-.435
    clock.now+=.3
    controller.tick()
    clock.now+=.3
    controller.tick()
    clock.now+=.3
    controller.tick()
    assert controller.phase=='complete'
    reopened=ParkingDrive(lambda:None,threading.Event(),controller.archive)
    entry=reopened.history()[0]
    run=reopened.history(entry['id'])
    assert run['result']=='complete'
    assert run['preview']['segments'][-1][-1]=='reverse'
    assert run['trace'][-1][0]==-.435
    assert run['events'][-1]['phase']=='complete'
    assert run['terminal']['message']=='倒车入库成功' and run['terminal']['verified']



def test_control_acquire_requires_no_code_or_encoder_feedback():
    controller=ParkingDrive(lambda:None,threading.Event())
    calls=[]
    def sdk(path,body=None):
        calls.append((path,body))
        if path=='state':
            return {'drive':dict.fromkeys(('enabled','linear_m_s','angular_rad_s',
                                          'target_linear_m_s','target_angular_rad_s'),0)}
        assert path=='control/acquire'
        return {'token':'sdk-test'}
    controller.sdk=sdk
    result=controller.action('acquire',{})
    assert result['session'] and controller.token=='sdk-test'
    assert [path for path,_ in calls]==['state','control/acquire']


def test_parking_borrows_and_returns_the_same_web_lease():
    controller=ParkingDrive(lambda:None,threading.Event())
    calls=[]
    def sdk(path,body=None):
        calls.append((path,body))
        return {'estop':False}
    controller.sdk=sdk

    result=controller.action('attach',{'token':'web-lease'})
    assert controller.phase=='ready'
    assert controller.action('attach',{'token':'web-lease'})==result
    with pytest.raises(ValueError):
        controller.action('attach',{'token':'other-browser'})
    controller.action('detach',result)
    assert controller.owner is None and controller.token is None
    assert calls==[(path,{'token':'web-lease'}) for path in
                   ('parking-writer/attach','control/heartbeat','parking-writer/detach')]


def test_visual_readiness_reads_the_execution_feedback(rig):
    controller, clock, wheel, drive, requests = rig
    drive['emergency_stop'] = True
    assert controller.chassis_blockers() == ['chassis_estop_active']
    drive['emergency_stop'] = False
    assert controller.chassis_blockers() == []
    wheel['fresh'] = False
    assert controller.chassis_blockers() == ['wheel_feedback_unverified']

def test_reset_validates_current_sdk_lease_even_if_last_page_ping_was_delayed(rig):
    controller,clock,_,drive,requests=rig
    controller.task=None
    controller.phase='owned'
    drive['emergency_stop']=True
    clock.now+=2
    controller.action('reset',{'session':'test','confirm_clear':True})
    assert controller.phase=='ready'
    assert [path for path,_ in requests]==[
        'control/heartbeat','state','drive/reset-emergency','drive/command']
    assert requests[-1][1]['linear']==requests[-1][1]['angular']==0


def test_old_parking_session_clears_after_global_lease_release(rig):
    controller,_,_,drive,_=rig
    controller.borrowed=True
    drive['emergency_stop']=True
    sdk=controller.sdk
    def expired(path,body=None,stream=None):
        if path!='state':
            raise HTTPError('http://127.0.0.1',403,'revoked',{},None)
        return sdk(path,body,stream)
    controller.sdk=expired
    controller.action('detach',{'session':'test'})
    assert controller.token is None and controller.task is None
    assert controller.phase=='stopped'


def test_missing_plan_rejected_without_motion(rig):
    c,_,_,_,requests=rig
    c.task=None
    c.phase='ready'
    with pytest.raises(ValueError):
        c.start({'confirm_clear':True,'plan_id':'obsolete'})
    assert not requests

def test_autonomous_task_continues_without_browser_but_not_without_permit(rig):
    c,clock,wheel,drive,calls=rig
    c.phase,c.task='ready',None
    c.safety=lambda *_:{'state':'clear','sensor_stamp':clock.now-.02,'valid_until':clock.now+.15}
    c.start({'mode':'autonomous','confirm_clear':True,'plan_id':'plan-a'})
    assert calls[-1][1]['action']=='begin'
    assert c.action('detach',{'session':'test'})['ok']
    c.last_ping=clock.now-70.  # browser disconnected; vehicle loop is still running
    c.tick()
    assert c.task
    command=calls[-1][1]
    assert command['action']=='step' and command['linear']<0
    assert command['permit']['run_id']==c.task['run_id']
    c.safety=lambda *_:{'state':'unknown','reason':'lidar_stale'}
    c.tick()
    assert calls[-1][1]['action']=='hold' and c.phase=='blocked'

def test_autonomous_start_without_calibration_rejects_before_sdk_transfer(rig):
    c,_,_,_,calls=rig
    c.phase,c.task='ready',None
    c.safety=lambda *_:{'state':'unknown','reason':'uncalibrated'}
    with pytest.raises(ValueError,match='uncalibrated'):
        c.start({'mode':'autonomous','confirm_clear':True,'plan_id':'plan-a'})
    assert c.task is None and all(path!='parking-writer/task' for path,_ in calls)

def test_odom_only_terminal_can_be_confirmed_only_for_current_stationary_run(rig):
    c,clock,wheel,_,_=rig
    c.tick()
    wheel['x']=-.435
    for _ in range(10):
        clock.now+=.25
        c.last_ping=clock.now
        c.tick()
    t=c.status()['terminal']
    assert t['phase']=='pending' and not t['verified']
    with pytest.raises(ValueError):
        c.action('confirm_terminal',{'session':'test','run_id':'old','confirm_inside':True})
    c.action('confirm_terminal',{'session':'test','run_id':t['run_id'],'confirm_inside':True})
    assert c.status()['terminal']['phase']=='success'

def test_supervised_missing_image_pauses_but_single_corner_can_track(rig):
    c,clock,_,_,calls=rig
    live=c.preview()
    c.preview=lambda:None
    c.tick()
    assert c.phase=='paused' and calls[-1][0]=='drive/stop'
    live['straight_preview']['observed_corner_indices']=[0]
    c.preview=lambda:live
    c.action('resume',{'session':'test','confirm_clear':True})
    c.tick()
    assert calls[-1][0]=='drive/command' and calls[-1][1]['linear']<0

def test_start_detours_only_with_clear_recheck(rig):
    c,_,_,_,calls=rig
    c.phase,c.task='ready',None
    c.safety=lambda t,*_:{'state':'occupied'} if t['revision']==1 else {'state':'clear','sensor_stamp':9.95,'valid_until':10.2}
    c.replan=lambda t,pose:[(*pose,'start'),(-.435,0.,0.,'reverse')]
    c.start({'mode':'autonomous','confirm_clear':True,'plan_id':'plan-a'})
    assert c.task['revision']==2 and calls[-1][1]['action']=='begin'


@pytest.mark.parametrize('monday',[False,True])
def test_selected_bay_limits_drive_and_holds_on_blind_budget(rig,monday):
    from bay_observation import ReverseGuide
    controller,clock,wheel,_,requests=rig
    frame=controller.preview()
    frame.update(ground_epoch='e',calibration_revision=407,ground_pose=[0.,0.,0.],
                 metric_accepted=True,metric_observations={'plan-a':True},
                 geometry_profile=dict(mode='closed_loop',revision=407,body_length_m=.49,body_width_m=.49,
                   bay_inner_length_m=.67,bay_inner_width_m=.67,body_center_forward_m=0.,
                   body_center_left_m=0.,position_uncertainty_m=.01,stopping_distance_m=.01))
    t=controller.task
    if monday:
        t['algorithm_version']=parking_drive.MONDAY_ALGORITHM
        controller.centering_command=lambda *args: pytest.fail('modern steering override ran')
    t['guide']=ReverseGuide(frame,'plan-a',0.,0)
    t['ground_epoch']='e';t['bev_revision']=407
    controller.evidence_bytes=0
    for i in range(1,4):
        clock.now+=.2
        frame.update(seq=i,captured=clock.now)
        frame['observations']={'plan-a':dict(epoch='e',seq=i,captured=clock.now,source='visual',
                 delta=[.02,0,0],margins_m=[-.1,.1,.3,.1],edges=[],corners=[])}
        controller.tick()
    cmds=[body for path,body in requests if path=='drive/command']
    assert cmds and cmds[-1]['linear']==pytest.approx(-.03)
    assert t['remaining_m']==pytest.approx(.435 if monday else .415)
    requests.clear()
    clock.now+=.2;wheel['x']=-.055
    frame.update(captured=clock.now,seq=4,observations={})
    controller.tick()
    assert controller.phase=='paused' and any(path=='drive/stop' for path,_ in requests)
    assert not any(path=='drive/command' for path,_ in requests)


def test_pause_preserves_trigger_and_no_motion_without_confirmation(rig):
    c,clock,_,drive,calls=rig
    reason='已见胶带，车位定位尚未一致'
    c.hold(c.task,clock.now,reason)
    clock.now+=.4
    c.tick()
    assert c.phase=='paused' and reason in c.message
    assert c.run_record['events'][-1]['phase']=='paused'
    assert all(path!='drive/command' for path,_ in calls)
    clock.now+=60
    drive['emergency_stop']=True
    c.action('heartbeat',{'session':'test'})
    c.tick()
    assert c.phase=='fault' and reason in c.message


def test_new_route_is_preview_only_and_blocked_resume_stays_stopped(rig):
    c,clock,wheel,_,calls=rig
    reason='旧路线已偏离'
    guide=SimpleNamespace(recent_candidate={},evaluate=lambda *args:dict(stop=reason,can_replan=True))
    c.task.update(vision_hold=True,guide=guide,last_local=[0,0,0])
    c.hold(c.task,clock.now,reason)
    req=dict(session='test',run_id=c.task['run_id'],replan_only=True)
    c.select_reobserved=lambda *args:dict(plan_id='fresh',epoch='e')
    c.resolve_plan=lambda key:dict(straight_preview=dict(status='ready'))
    with pytest.raises(ValueError,match='旧路线'):
        c.action('resume',dict(session='test',confirm_clear=True))
    wheel['stationary_s']=0.
    with pytest.raises(ValueError,match='停稳'):
        c.action('resume',req)
    wheel['stationary_s']=.5
    assert c.action('resume',req)['selection']['plan_id']=='fresh'
    assert c.task is None and c.phase=='ready'
    assert not any(path=='drive/command' for path,_ in calls)


@pytest.mark.parametrize('x,signal,immediate_hold', [
    (-.435, 'side_visible', False),
    (-.22, 'side_visible', False),
    (-.435, 'no_camera', False),
    (-.435, 'conflict', False),
    (-.435, 'too_close', True),
])
def test_terminal_without_complete_visual_protection_does_not_offer_confirmation(rig, x, signal, immediate_hold):
    from bay_observation import ReverseGuide

    c, clock, wheel, _, calls = rig
    frame = c.preview()
    frame.update(ground_epoch='e', calibration_revision=407, ground_pose=(0.,0.,0.),
                 geometry_profile={'mode':'shadow'})
    t = c.task
    g = ReverseGuide(frame, 'plan-a', 0., 0)
    t.update(guide=g, ground_epoch='e', bev_revision=407, reverse_start=(0.,0.))
    c.evidence_bytes = 0
    for i in range(1,4):
        clock.now += .1
        frame.update(seq=i, captured=clock.now)
        frame['observations']={'plan-a':dict(epoch='e',seq=i,captured=clock.now,source='visual',
            delta=[0,0,0],margins_m=[None,.05,.10,.05],edges=[],corners=[])}
        g.evaluate(frame,(x,0.,0.),clock.now)
    if signal == 'no_camera':
        c.preview=lambda:None
    else:
        clock.now+=.1
        frame.update(seq=4,captured=clock.now,observations={'plan-a':dict(
            epoch='e',seq=4,captured=clock.now,source='wheel' if signal=='conflict' else 'line',
            delta=[0,0,0],margins_m=[None,-.01 if signal=='too_close' else .05,None,None],
            edges=[{'edge':1}],registration_issue='inconsistent_position' if signal=='conflict' else None)})
    wheel['x']=x
    c.tick()
    assert c.phase==('paused' if immediate_hold else 'reverse')
    assert calls[-1][0]=='drive/stop'
    for _ in range(9):
        clock.now+=.25
        c.action('heartbeat',{'session':'test'})
        c.tick()
    assert c.phase=='paused' and c.task
    assert not any(path=='drive/command' for path,_ in calls)
    assert c.status()['terminal'] is None
    assert c.status()['task']['manual_takeover_available']


def test_stationary_reverse_entry_waits_for_three_independent_frames(rig):
    from bay_observation import ReverseGuide

    c, clock, _, _, calls = rig
    frame=c.preview()
    frame.update(ground_epoch='e',calibration_revision=407,ground_pose=(0.,0.,0.),
                 geometry_profile={'mode':'shadow'})
    c.task.update(ground_epoch='e',bev_revision=407,guide=ReverseGuide(frame,'plan-a',0.,0))
    c.evidence_bytes=0
    for i in range(1,4):
        clock.now+=.2
        frame.update(seq=i,captured=clock.now,observations={'plan-a':dict(
            epoch='e',seq=i,captured=clock.now,source='visual',delta=[0,0,0],
            margins_m=[None,.05,.10,.05],edges=[],corners=[])})
        calls.clear()
        c.tick()
        assert c.phase=='reverse'
        assert any(path=='drive/command' and body['linear']<0 for path,body in calls)==(i==3)
        if i==1:
            c.tick()
            assert calls[-1][0]=='drive/stop'


@pytest.mark.parametrize('room',[True,False])
def test_mid_reverse_consensus_wait_needs_visual_and_standstill(rig,room):
    c,clock,wheel,_,calls=rig
    task=c.task
    frame=c.preview()
    frame['seq']=12
    task['reverse_start']=(0.,0.)
    advice=dict(source='visual',stop='等待连续三帧一致的车位定位',stabilizing=True,can_replan=False,recovery_room=room)
    task['guide']=SimpleNamespace(evaluate=lambda *_:dict(advice),measured=False,enabled=False,streak=1)
    c.evidence_bytes=0
    c.tick()
    assert c.phase=='reverse' and calls[-1][0]=='drive/stop'
    wheel['stationary_s']=.12
    task['guide'].streak=3
    advice.update(stop=None,stabilizing=False)
    clock.now+=.2
    c.tick()
    assert calls[-1][0]=='drive/stop'
    wheel['stationary_s']=.32
    advice['source']='line'
    c.tick()
    assert calls[-1][0]=='drive/stop'
    advice['source']='visual'
    for seq in range(13,16):
        clock.now+=.1
        frame.update(seq=seq,captured=clock.now)
        advice.update(seq=seq,captured=clock.now)
        c.tick()
        assert any(path=='drive/command' for path,_ in calls)==(room and seq==15)
    if room:
        assert calls[-1][0]=='drive/command' and calls[-1][1]['linear']<0
    else:
        for _ in range(7):
            clock.now+=.25
            c.action('heartbeat',{'session':'test'})
            c.tick()
        assert c.phase=='paused' and calls[-1][0]=='drive/stop' and '保护边距' in c.message


def test_recovered_original_slot_can_preview_but_cannot_resume_old_route(rig):
    c,clock,wheel,_,calls=rig
    frame=c.preview()
    frame.update(ground_epoch='e',calibration_revision=407,ground_slot_id='bay',
                 observations={'plan-a':dict(edges=[1,2,3],corners=[2,3])})
    t=c.task
    t.update(route_obsolete=True,vision_hold=True,ground_epoch='e',bev_revision=407,
             ground_slot_id='bay',last_local=[0,0,0],guide=SimpleNamespace(streak=3,
                 evaluate=lambda *_:dict(source='visual',stop=None,can_replan=False)))
    c.hold(t,clock.now,'旧路线已偏离')
    req=dict(session='test',run_id=t['run_id'],replan_only=True)
    c.select_reobserved=lambda *_:pytest.fail('already on original slot')
    c.resolve_plan=lambda key:frame
    with pytest.raises(ValueError,match='旧路线'):
        c.action('resume',dict(session='test',confirm_clear=True))
    frame['ground_slot_id']='other'
    with pytest.raises(ValueError):
        c.action('resume',req)
    frame['ground_slot_id']='bay'
    assert c.action('resume',req)['selection']['plan_id']=='plan-a'
    assert c.task is None and not any(path=='drive/command' for path,_ in calls)


def reverse_advice_fixture(rig, *, stationary=False):
    c,clock,wheel,drive,calls=rig
    frame=c.preview()
    frame.update(ground_epoch='e',calibration_revision=407,ground_slot_id='bay',ground_pose=(0.,0.,0.))
    advice=dict(source='visual',stop=None,can_replan=False,recovery_room=True,verified=False,
                protection_margins_m=[.034,.31,.09,None],observed_boundary_margins_m=[.065,.31,.09,None])
    c.task.update(ground_epoch='e',bev_revision=407,ground_slot_id='bay',
                  guide=SimpleNamespace(evaluate=lambda *_:dict(advice),streak=3,enabled=False,entry=3,
                                        heading=0.,pad=.003,profile={}))
    if not stationary:
        c.task.update(reverse_start=(0.,0.),last_reverse_command=clock.now)
        wheel['stationary_s']=0.
        drive.update(linear_m_s=-.02,target_linear_m_s=-.02)
    return frame,advice


def expose(rig,frame,advice,seq,age=0.):
    _,clock,wheel,_,_=rig
    now=clock.now-age
    advice.update(seq=seq,captured=now)
    frame.update(seq=seq,captured=now,ground_pose=(wheel['x'],wheel['y'],wheel['yaw']),
                 observations={'plan-a':dict(seq=seq,captured=now,epoch='e',plan_id='plan-a',source='visual',
                    delta=[0.,0.,0.],margins_m=[.034,.31,.09,None],
                    corners=[dict(index=i,point=point) for i,point in enumerate(
                             [(-.1,.33),(-.77,.33),(-.77,-.33),(-.1,-.33)])],
                    edges=[dict(edge=0,segments=[[(-.1,.33),(-.77,.33)]]),
                           dict(edge=1,segments=[[(-.77,.33),(-.77,-.33)]]),
                           dict(edge=2,segments=[[(-.77,-.33),(-.1,-.33)]])])})


@pytest.mark.parametrize('breaks_history',['capture_gap','stream_changed','conflict',None])
def test_reverse_guide_retains_only_independent_unbroken_votes_across_stale_reads(rig,breaks_history):
    from bay_observation import ReverseGuide

    c,clock,_,_,_=rig
    frame,advice=reverse_advice_fixture(rig,stationary=True)
    frame['geometry_profile']={'mode':'shadow'}
    guide=ReverseGuide(frame,'plan-a',0.,3)
    for seq in range(1,4):
        clock.now+=.1
        expose(rig,frame,advice,seq)
        assert guide.evaluate(frame,(0.,0.,0.),clock.now)['track_streak']==seq
    saved=guide.capture
    for age in (.46,.49,.54):
        clock.now=saved+age
        result=guide.evaluate(frame,(0.,0.,0.),clock.now)
        assert result['stop'] and result['source']=='wheel' and result['seq'] is None
        assert not result['verified'] and not result['recovery_room'] and not result['centering']
        assert guide.streak==3 and guide.capture==saved
    if breaks_history=='stream_changed':
        frame['wheel_stream']='changed'
        assert guide.evaluate(frame,(0.,0.,0.),clock.now)['stop'] and guide.streak==0
        frame['wheel_stream']='original'
    elif breaks_history=='capture_gap':
        clock.now=saved+.75
    expose(rig,frame,advice,4,.07 if breaks_history=='capture_gap' else .23)
    if breaks_history=='conflict':
        frame['observations']['plan-a']['registration_issue']='inconsistent_angles'
        assert guide.evaluate(frame,(0.,0.,0.),clock.now)['stop'] and guide.streak==0
        clock.now+=.1
        expose(rig,frame,advice,5)
    result=guide.evaluate(frame,(0.,0.,0.),clock.now)
    assert result['track_streak']==(1 if breaks_history else 4)


@pytest.mark.parametrize('capture_gap',[False,True])
def test_stale_reverse_poll_stops_without_erasing_stopped_distinct_frame_votes(rig,capture_gap):
    from bay_observation import ReverseGuide

    c,clock,wheel,_,calls=rig
    frame,advice=reverse_advice_fixture(rig,stationary=True)
    frame['geometry_profile']={'mode':'shadow'}
    c.task['guide']=ReverseGuide(frame,'plan-a',0.,3)
    for seq in (1,2):
        clock.now+=.1
        wheel['stationary_s']=clock.now-9.5
        expose(rig,frame,advice,seq)
        c.tick()
        assert calls[-1][0]=='drive/stop'
    clock.now+=.54
    wheel['stationary_s']=clock.now-9.5
    c.tick()
    assert calls[-1][0]=='drive/stop'
    assert c.task['guidance']['source']=='wheel'
    assert len(c.task['reverse_clear_frames'])==2
    clock.now+=.35 if capture_gap else .02
    wheel['stationary_s']=clock.now-9.5
    expose(rig,frame,advice,3,.16)
    c.tick()
    if capture_gap:
        assert calls[-1][0]=='drive/stop' and len(c.task['reverse_clear_frames'])==1
    else:
        assert calls[-1][0]=='drive/command' and calls[-1][1]['linear']<0
    assert c.task['guidance']['captured']==frame['captured']


def test_real_boundary_capture_gap_requires_three_stopped_current_frames_even_with_fixed_reference(rig):
    c,clock,wheel,drive,calls=rig
    frame,advice=reverse_advice_fixture(rig)
    c.task['reverse_physical_identity']=True
    frame['ground_slot_id']=None
    expose(rig,frame,advice,42)
    prove_tracked_bay(frame,advice)
    c.tick()
    assert calls[-1][0]=='drive/command'
    clock.now+=.47
    expose(rig,frame,advice,43)
    prove_tracked_bay(frame,advice)
    frame['observations']['plan-a']['last_boundary_gap_seq']=43
    c.tick()
    assert calls[-1][0]=='drive/stop' and c.task['reverse_boundary_gap_seq']==43
    drive.update(linear_m_s=0.,target_linear_m_s=0.)
    stopped_at=clock.now
    for seq in range(44,48):
        clock.now+=.15
        wheel['stationary_s']=clock.now-stopped_at
        expose(rig,frame,advice,seq)
        prove_tracked_bay(frame,advice)
        frame['observations']['plan-a']['last_boundary_gap_seq']=43
        c.tick()
        assert calls[-1][0]==('drive/command' if seq==47 else 'drive/stop')


def test_metric_terminal_evidence_cannot_survive_stale_polling(rig):
    from bay_observation import ReverseGuide

    c,clock,_,_,_=rig
    frame,advice=reverse_advice_fixture(rig,stationary=True)
    frame.update(metric_accepted=True,metric_observations={'plan-a':True},geometry_profile=dict(
        mode='closed_loop',revision=407,body_length_m=.49,body_width_m=.49,bay_inner_length_m=.67,
        bay_inner_width_m=.67,position_uncertainty_m=.01,stopping_distance_m=.01,
        body_center_forward_m=0.,body_center_left_m=0.))
    guide=ReverseGuide(frame,'plan-a',0.,3)
    def inside(seq,age=0.):
        expose(rig,frame,advice,seq,age)
        frame['observations']['plan-a']['margins_m']=[.08]*4
        return guide.evaluate(frame,(0.,0.,0.),clock.now)
    for seq in (1,2,3):
        clock.now+=.1
        result=inside(seq)
    assert result['verified']
    clock.now+=.52
    result=guide.evaluate(frame,(0.,0.,0.),clock.now)
    assert result['stop'] and not result['verified']
    clock.now+=.02
    result=inside(4,.15)
    assert result['track_streak']==4 and not result['verified']


@pytest.mark.parametrize('direction',[-1,1])
def test_live_reverse_centers_both_directions_without_spending_longitudinal_travel_on_side(rig,direction):
    c,clock,wheel,drive,calls=rig
    frame,advice=reverse_advice_fixture(rig)
    # Wheel pose follows the nominal plan, but fresh tape shows a shifted bay.
    offset=.036*direction
    wheel['yaw']=.075*direction
    drive['angular_rad_s']=drive['target_angular_rad_s']=.06*direction
    history=[]
    for seq in range(1,101):
        clock.now+=.09
        c.action('heartbeat',{'session':'test'})
        expose(rig,frame,advice,seq,.09)
        near,far=(.028,.09) if direction>0 else (.09,.028)
        advice['protection_margins_m']=[near,.35,far,None]
        advice['observed_boundary_margins_m']=[.09,.35,.09,None]
        frame['observations']['plan-a']['margins_m']=advice['protection_margins_m']
        advice['centering']=dict(lateral_m=offset+wheel['y'],heading_error_rad=wheel['yaw'],
            axis_yaw_rad=0.,left_margin_m=near,right_margin_m=far,side_edges=dict(left=0,right=2),
            seq=seq,captured=advice['captured'])
        c.tick()
        assert calls[-1][0]=='drive/command' and c.task['guidance']['centering_applied']
        linear,angular=(calls[-1][1][k] for k in ('linear','angular'))
        history.append(angular)
        assert -.025<=linear<0 and abs(angular)<=.10
        assert min(c.task['guidance']['reverse_swept_clearance_m'].values())>0
        drive.update(linear_m_s=linear,angular_rad_s=angular,target_linear_m_s=linear,target_angular_rad_s=angular)
        wheel['yaw']+=.09*angular
        wheel['x']+=.09*linear*math.cos(wheel['yaw'])
        wheel['y']+=.09*linear*math.sin(wheel['yaw'])
    assert direction*history[0]>0 and direction*history[-1]<0
    assert abs(wheel['y']+offset)<.016


@pytest.mark.parametrize('fault',['wrong_slot','boundary','angle','estop','latency','wheel'])
def test_reverse_faults_override_actuation_even_with_apparent_centering(rig,fault):
    c,clock,wheel,drive,calls=rig
    frame,advice=reverse_advice_fixture(rig)
    expose(rig,frame,advice,1,.46 if fault=='latency' else 0.)
    advice['centering']=dict(lateral_m=.03,heading_error_rad=.20 if fault=='angle' else 0.,
                       left_margin_m=.035,right_margin_m=.09,seq=1,captured=advice['captured'])
    if fault=='wrong_slot':
        frame['ground_slot_id']='other'
        advice['source']='reacquired'
    elif fault=='boundary':
        advice.update(stop='固定车体外沿接近胶带，停车重新对正',stop_code='boundary_clearance')
    elif fault=='wheel':
        wheel['fresh']=False
    elif fault=='estop':
        drive['emergency_stop']=True
    if fault=='estop':
        with pytest.raises(ValueError,match='急停'):
            c.tick()
    else:
        c.tick()
        assert calls[-1][0]=='drive/stop'
    assert not any(path=='drive/command' for path,_ in calls)
    if fault=='wrong_slot':
        assert c.task['route_obsolete']


@pytest.mark.parametrize('already_moving,fresh',[(True,True),(True,False),(False,True)])
def test_bounded_hidden_side_only_extends_already_active_straight_reverse(rig,already_moving,fresh):
    c,clock,_,_,calls=rig
    frame,advice=reverse_advice_fixture(rig,stationary=not already_moving)
    expose(rig,frame,advice,1)
    advice.update(stop='保护边可见证据不足',stop_code='partial_visual',recovery_room=False,
                  bounded_protection=dict(remaining_margin_m=.024,travel_m=.005,max_travel_m=.015,
                                         valid_until_mono=clock.now+(.09 if fresh else -.01)))
    c.tick()
    if already_moving and fresh:
        assert calls[-1][0]=='drive/command'
        assert calls[-1][1]['linear']==pytest.approx(-.018) and calls[-1][1]['angular']==0.
        assert c.task['guidance']['bounded_reverse_applied']
        clock.now+=.1
        c.tick()
        assert calls[-1][0]=='drive/stop'
    else:
        assert calls[-1][0]=='drive/stop'
        assert not any(path=='drive/command' for path,_ in calls)


def test_nominal_reverse_without_centering_hint_still_checks_swept_margin(rig):
    c,_,_,drive,calls=rig
    frame,advice=reverse_advice_fixture(rig)
    expose(rig,frame,advice,1,.09)
    advice.update(protection_margins_m=[.018,.31,.09,None],observed_boundary_margins_m=[.020,.31,.09,None])
    drive['angular_rad_s']=drive['target_angular_rad_s']=.08
    c.tick()
    assert c.phase=='paused' and '车身扫掠' in c.message and calls[-1][0]=='drive/stop'
    assert min(c.task['guidance']['reverse_swept_clearance_m'].values())<0
    assert not any(path=='drive/command' for path,_ in calls)


def test_calibrated_autonomous_bounded_line_keeps_original_sdk_permit(rig):
    c,clock,_,_,calls=rig
    frame,advice=reverse_advice_fixture(rig)
    expose(rig,frame,advice,1)
    c.task['mode']='autonomous'
    c.task['guide'].enabled=True
    c.task['guide'].profile=dict(body_center_left_m=0.,body_center_forward_m=0.)
    advice.update(source='line',recovery_room=False,side_m=0.,along_m=0.,yaw_rad=0.)
    c.safety=lambda *_:{'state':'clear','sensor_stamp':clock.now-.01,'valid_until':clock.now+.10}
    c.tick()
    command=calls[-1][1]
    assert calls[-1][0]=='parking-writer/task' and command['action']=='step'
    assert command['linear']<0 and command['permit']['plan_id']==c.task['plan_id']


def prove_current_same_bay(frame,advice):
    advice['same_bay']=dict(plan_id='plan-a',locked_slot_id='bay',observed_slot_id=frame['ground_slot_id'],
                            seq=frame['seq'],captured=frame['captured'],matched_corners=3,matched_corner_indices=[1,2,3],
                            triangle_shortest_side_m=.60,triangle_altitude_m=.45,triangle_area_m2=.20,
                            protected_edges=[0,1,2],center_difference_m=.002,yaw_difference_rad=.003)


def test_changed_detector_id_needs_three_independent_stopped_same_bay_frames(rig):
    c,clock,wheel,drive,calls=rig
    frame,advice=reverse_advice_fixture(rig)
    frame['ground_slot_id']='same-bay-new-label'
    expose(rig,frame,advice,1085)
    prove_current_same_bay(frame,advice)
    c.tick()
    assert calls[-1][0]=='drive/stop' and not c.task.get('route_obsolete')
    drive.update(linear_m_s=0.,target_linear_m_s=0.)
    for step,seq in enumerate((1086,1087,1087,1088,1089),1):
        clock.now+=.1
        wheel['stationary_s']=step*.1
        if seq!=frame['seq']:
            expose(rig,frame,advice,seq)
            observation=frame['observations']['plan-a']
            observation['delta']=[.0307,.0006,-.0382]
            prove_current_same_bay(frame,advice)
        c.tick()
        assert calls[-1][0]==('drive/command' if seq==1089 else 'drive/stop')
    assert calls[-1][1]['linear']<0
    assert c.task['ground_slot_id']=='bay'
    assert c.task['reverse_observed_id']=='same-bay-new-label'
    assert '三张停稳新画面' in next(e['message'] for e in c.events if e['phase']=='recovering')
    # The new source ID must keep producing the same physical bay proof.
    clock.now+=.1
    expose(rig,frame,advice,1090)
    advice.pop('same_bay')
    c.tick()
    assert calls[-1][0]=='drive/stop'


@pytest.mark.parametrize('fault',['missing','other_id','unsafe_room','large_delta','stale','old_epoch',
                                  'two_corners','different_geometry','missing_edge','degenerate_triangle'])
def test_changed_detector_id_without_valid_same_bay_proof_stays_stopped(rig,fault):
    c,clock,_,_,calls=rig
    frame,advice=reverse_advice_fixture(rig,stationary=True)
    frame['ground_slot_id']='unverified-label'
    for seq in range(1,15):
        clock.now+=.19
        c.action('heartbeat',{'session':'test'})
        expose(rig,frame,advice,seq,.36 if fault=='stale' else 0.)
        prove_current_same_bay(frame,advice)
        if fault=='missing':
            advice.pop('same_bay')
        elif fault=='other_id':
            advice['same_bay']['observed_slot_id']='third-label'
        elif fault=='unsafe_room':
            advice['recovery_room']=False
        elif fault=='large_delta':
            frame['observations']['plan-a']['delta']=[0.,.08,0.]
        elif fault=='old_epoch':
            frame['observations']['plan-a']['epoch']='old'
        elif fault=='two_corners':
            advice['same_bay']['matched_corners']=2
        elif fault=='different_geometry':
            advice['same_bay']['center_difference_m']=.026
        elif fault=='missing_edge':
            advice['same_bay']['protected_edges']=[0,2]
        elif fault=='degenerate_triangle':
            advice['same_bay']['triangle_altitude_m']=.05
        c.tick()
    assert c.phase=='paused' and c.task
    assert not any(path=='drive/command' for path,_ in calls)


def prove_tracked_bay(frame,advice):
    advice['tracked_bay']=dict(plan_id='plan-a',locked_slot_id='bay',seq=frame['seq'],captured=frame['captured'],
        reference_seqs=[39,40,41],reference_captures=[9.4,9.6,9.8],matched_reference_seqs=[39,41],matched_corners=2,
        observed_slot_id=frame['ground_slot_id'],matched_corner_indices=[1,2],rear_corners=[1,2],
        protected_edges=[0,1,2],max_corner_difference_m=.0076)


def prove_one_corner_from_three_lines(frame,advice):
    prove_tracked_bay(frame,advice)
    advice['tracked_bay'].update(proof_kind='three_lines',matched_corners=1,matched_corner_indices=[1],
         reference_overlap_min_m=.20,reference_line_translation_m=.009,reference_line_yaw_rad=.018,
         reference_line_residual_m=.004)
    frame['observations']['plan-a']['corners']=[frame['observations']['plan-a']['corners'][1]]


@pytest.mark.parametrize('fault',[None,'no_lock','new_start','stale','only_one_corner','wrong_slot',
                                  'physical_conflict','wrong_width','width_unknown','fully_measured_alternate',
                                  'different_complete_global','one_side_shift','weak_reference',
                                  'insufficient_overlap','near_boundary'])
def test_verified_locked_u_alias_requires_three_fresh_stopped_exposures(rig,fault):
    controller,clock,wheel,_,calls=rig
    frame,advice=reverse_advice_fixture(rig,stationary=True)
    frame.update(ground_slot_id='partial-label',wheel_stream='original')
    task=controller.task
    task['reverse_start']=None if fault=='new_start' else (0.,0.)
    if fault!='no_lock':
        task['size_lock']=dict(plan_id='plan-a',slot_id='bay',epoch='e',revision=407,
                               wheel_stream='original',consistent=True,seq=39,revoked=False)
    for step in range(3):
        clock.now+=.12
        wheel['stationary_s']=clock.now-9.5
        expose(rig,frame,advice,42+step,.36 if fault=='stale' else 0.)
        prove_tracked_bay(frame,advice)
        proof=advice['tracked_bay']
        proof.update(proof_kind='locked_u',max_corner_difference_m=.039,
                     reference_overlap_min_m=.201,reference_line_translation_m=.034,
                     reference_line_lateral_m=.011,reference_line_yaw_rad=.007,
                     reference_line_residual_m=.006,reference_corner_residual_m=.009)
        obs=frame['observations']['plan-a']
        obs.update(corners=obs['corners'][1:3],matched_seed_corners=[1,2])
        size=dict(epoch='e',seq=frame['seq'],captured=frame['captured'],revision=407,
                  wheel_stream='original',width_m=.617,width_state='measured',
                  depth_state='unavailable',conflict=False)
        obs['size_evidence']=dict(size,plan_id='plan-a',slot_id='bay')
        obs['global_size_evidence']=alternate=dict(size,plan_id=None,slot_id='partial-label')
        if fault=='only_one_corner':
            obs['matched_seed_corners']=[1]
        elif fault=='wrong_slot':
            obs['disjoint_seed']=True
        elif fault=='physical_conflict':
            obs['conflicting_seed']=True
        elif fault=='wrong_width':
            alternate['width_m']=.571
        elif fault=='width_unknown':
            alternate.update(width_m=None,width_state='unavailable')
        elif fault=='fully_measured_alternate':
            alternate['depth_state']='measured'
        elif fault=='different_complete_global':
            frame['size_evidence']=dict(alternate,consistent=True)
        elif fault=='one_side_shift':
            proof['reference_line_residual_m']=.021
        elif fault=='weak_reference':
            proof['matched_reference_seqs']=[39]
        elif fault=='insufficient_overlap':
            proof['reference_overlap_min_m']=.17
        elif fault=='near_boundary':
            advice['recovery_room']=False
        controller.tick()
        if step==0 and not fault:
            controller.tick()
        if step<2 or fault:
            assert not any(path=='drive/command' for path,_ in calls)
    if not fault:
        assert calls[-1][0]=='drive/command' and calls[-1][1]['linear']<0
        assert controller.task['ground_slot_id']=='bay'


@pytest.mark.parametrize('fault',[None,'same_alternate','other_slot','unmatched_alternate_corner',
                                  'one_side_shift','insufficient_overlap','short_segment',
                                  'missing_side','old_reference','unseen_corner','extra_unmatched_corner',
                                  'stale','bad_rotation','bad_translation','new_conflict'])
def test_single_corner_requires_current_rigid_correspondence_on_each_protected_line(rig,fault):
    c,clock,wheel,_,calls=rig
    frame,advice=reverse_advice_fixture(rig,stationary=True)
    frame['ground_slot_id']='other-label' if fault in ('same_alternate','other_slot','unmatched_alternate_corner') else None
    for step in range(3):
        seq=42+step
        clock.now+=.12
        wheel['stationary_s']=clock.now-9.5
        expose(rig,frame,advice,seq,.36 if fault=='stale' else 0.)
        prove_one_corner_from_three_lines(frame,advice)
        proof=advice['tracked_bay']
        obs=frame['observations']['plan-a']
        if fault in ('same_alternate','unmatched_alternate_corner'):
            obs['matched_seed_protected_edges']=[0,1,2]
            obs['matched_seed_corners']=[1] if fault=='same_alternate' else [0]
        if fault=='one_side_shift':
            proof['reference_line_residual_m']=.0225
        elif fault=='insufficient_overlap':
            proof['reference_overlap_min_m']=.149
        elif fault=='short_segment':
            obs['edges'][0]['segments']=[[(-.1,.33),(-.22,.33)]]
        elif fault=='missing_side':
            obs['edges'].pop()
        elif fault=='old_reference':
            proof['matched_reference_seqs']=[39]
        elif fault=='unseen_corner':
            proof['matched_corner_indices']=[2]
        elif fault=='extra_unmatched_corner':
            obs['corners'].append(dict(index=3,point=(-.1,-.32)))
        elif fault=='bad_rotation':
            proof['reference_line_yaw_rad']=.041
        elif fault=='bad_translation':
            proof['reference_line_translation_m']=.021
        elif fault=='new_conflict':
            obs['disjoint_seed']=True
        proven=fault in (None,'same_alternate')
        assert c.reverse_frame_matches(c.task,c.task['guide'],frame,advice,clock.now)==proven
        c.tick()
        assert calls[-1][0]==('drive/command' if proven and step==2 else 'drive/stop')
    if not proven:
        assert not any(path=='drive/command' for path,_ in calls)


def test_entry_occlusion_recovers_locked_bay_on_three_protected_edges_and_rear_corners(rig):
    c,clock,wheel,drive,calls=rig
    frame,advice=reverse_advice_fixture(rig)
    guide=c.task['guide']
    # Rotate the task axis so the evidence cannot be accepted by a raw X/Y threshold.
    guide.heading=math.pi/2
    frame['ground_slot_id']=None
    for step in range(6):
        clock.now+=.12
        wheel['stationary_s']=step*.12
        expose(rig,frame,advice,42+step)
        frame['observations']['plan-a']['delta']=[-.0102,.0378,-.0062]
        prove_tracked_bay(frame,advice)
        c.tick()
        assert calls[-1][0]==('drive/command' if step==5 else 'drive/stop')
        drive.update(linear_m_s=0.,target_linear_m_s=0.)
    assert calls[-1][1]['linear']<0
    assert c.task['ground_slot_id']=='bay' and c.task['reverse_observed_id'] is None
    assert not c.task.get('route_obsolete')
    # The prior must never authorize a frame that has lost a protected boundary.
    clock.now+=.12
    expose(rig,frame,advice,48)
    prove_tracked_bay(frame,advice)
    advice['recovery_room']=False
    c.tick()
    assert calls[-1][0]=='drive/stop'


@pytest.mark.parametrize('fault',['no_reference','missing_matched_corner','missing_protection','lateral','longitudinal',
                                  'yaw','stale','corner_error','duplicate_reference','missing_matched_reference'])
def test_missing_global_id_does_not_broaden_geometry_or_freshness_gates(rig,fault):
    c,clock,_,_,calls=rig
    frame,advice=reverse_advice_fixture(rig,stationary=True)
    frame['ground_slot_id']=None
    for seq in range(42,56):
        clock.now+=.19
        c.action('heartbeat',{'session':'test'})
        expose(rig,frame,advice,seq,.38 if fault=='stale' else 0.)
        prove_tracked_bay(frame,advice)
        proof=advice['tracked_bay']
        if fault=='no_reference':
            advice.pop('tracked_bay')
        elif fault=='missing_matched_corner':
            frame['observations']['plan-a']['corners'].pop(1)
        elif fault=='missing_protection':
            proof['protected_edges']=[0,2]
        elif fault=='lateral':
            frame['observations']['plan-a']['delta']=[.003,.030,0.]
        elif fault=='longitudinal':
            frame['observations']['plan-a']['delta']=[.056,.009,0.]
        elif fault=='yaw':
            frame['observations']['plan-a']['delta']=[.003,.002,.07]
        elif fault=='corner_error':
            proof['max_corner_difference_m']=.017
        elif fault=='duplicate_reference':
            proof['reference_seqs']=[39,40,40]
        elif fault=='missing_matched_reference':
            proof['matched_reference_seqs']=[39]
        c.tick()
    assert c.phase=='paused' and c.task
    assert not any(path=='drive/command' for path,_ in calls)


def test_raw_labels_share_votes_only_when_current_geometry_proves_one_locked_bay(rig):
    c,clock,wheel,drive,calls=rig
    frame,advice=reverse_advice_fixture(rig)
    # The first association forces a stop. Subsequent evidence may arrive from
    # an alternate ID, the original ID, or no ID on independently exposed images.
    labels=('alias-one','bay','alias-two',None,'alias-three','alias-two','actual-other-bay')
    for step,label in enumerate(labels):
        clock.now+=.12
        frame['ground_slot_id']=label
        wheel['stationary_s']=step*.12
        expose(rig,frame,advice,42+step)
        advice.pop('same_bay',None)
        advice.pop('tracked_bay',None)
        if label=='alias-one':
            prove_current_same_bay(frame,advice)
        elif label not in ('bay','actual-other-bay'):
            prove_tracked_bay(frame,advice)
            observation=frame['observations']['plan-a']
            observation['corners']=[corner for corner in observation['corners'] if corner['index'] in (1,3)]
            advice['tracked_bay']['matched_corner_indices']=[1,3]
        c.tick()
        assert calls[-1][0]==('drive/command' if step==5 else 'drive/stop')
        drive.update(linear_m_s=0.,target_linear_m_s=0.)
    assert calls[-1][0]=='drive/stop' and not c.task.get('route_obsolete')


@pytest.mark.parametrize('fault,expected',[('missing_side','左侧边未测到有效净距'),
    ('tight_rear','后边实测净距已到停车阈值'),('identity','实测边角还不能确认原车位'),
    ('stationary','停稳后的有效画面 0/3 张')])
def test_reverse_pause_explains_the_actual_failed_check(rig,fault,expected):
    c,clock,wheel,_,calls=rig
    frame,advice=reverse_advice_fixture(rig)
    c.task['measured_side_edges']=dict(left=0,right=2)
    for seq in range(1,14):
        clock.now+=.2
        c.action('heartbeat',{'session':'test'})
        expose(rig,frame,advice,seq)
        if fault=='missing_side':
            advice.update(recovery_room=False,missing_protected_edges=[0],stop_code='partial_visual',stop='缺实测边距')
        elif fault=='tight_rear':
            advice.update(recovery_room=False,protection_margins_m=[.05,.001,.08,None],
                          stop_code='boundary_clearance',stop='边距不足')
        elif fault=='identity':
            frame['ground_slot_id']='another-id'
        else:
            advice.update(stop_code='visual_consensus',stop='等待三帧')
            wheel['stationary_s']=0.
        c.tick()
    assert c.phase=='paused' and expected in c.message
    assert not any(path=='drive/command' for path,_ in calls)


def test_manual_takeover_scoped_to_active_supervised_run_and_fresh_standstill(rig):
    c,clock,wheel,drive,calls=rig
    run=c.task['run_id']
    request=dict(session='test',run_id=run,manual_finish=True,confirm_clear=True)
    with pytest.raises(ValueError,match='已暂停'):
        c.action('pause',request)
    c.action('pause',dict(session='test'))
    for bad in (dict(session='other'),dict(run_id='old'),dict(confirm_clear=False)):
        with pytest.raises(ValueError):
            c.action('pause',dict(request,**bad))
    c.task['mode']='autonomous'
    with pytest.raises(ValueError,match='已暂停'):
        c.action('pause',request)
    c.task['mode']='vision_supervised'
    for invalid,restore in ((dict(fresh=False),dict(fresh=True)),(dict(stream='new'),dict(stream='original')),
                            (dict(stationary_s=.1),dict(stationary_s=.5))):
        wheel.update(invalid)
        with pytest.raises(ValueError):
            c.action('pause',request)
        wheel.update(restore)
    drive['emergency_stop']=True
    with pytest.raises(ValueError):
        c.action('pause',request)
    drive['emergency_stop']=False
    assert c.action('pause',request)==dict(ok=True,phase='ready',manual_finish=True,run_id=run)
    assert c.task is None and c.owner=='test' and calls[-1][0]=='drive/stop'
    assert c.runs[0]['terminal']['reason']=='operator_takeover' and not c.runs[0]['terminal']['verified']
    confirmation=dict(session='test',run_id=run,confirm_inside=True,confirm_four_corners=True)
    with pytest.raises(ValueError):
        c.action('confirm_terminal',confirmation)
    c.action('jog',dict(session='test',direction='reverse',seq=1,confirm_clear=True))
    assert calls[-1][0]=='drive/command' and calls[-1][1]['linear']==pytest.approx(-.02)
    with pytest.raises(ValueError):
        c.action('confirm_terminal',confirmation)
    clock.now+=.4
    c.tick()
    assert calls[-1][0]=='drive/stop' and c.status()['manual_finish']['can_confirm']
    with pytest.raises(ValueError,match='位置变化'):
        c.action('confirm_terminal',confirmation)
    wheel['x']=-.01
    for bad in (dict(run_id='old'),dict(confirm_four_corners=False)):
        with pytest.raises(ValueError):
            c.action('confirm_terminal',dict(confirmation,**bad))
    assert c.action('confirm_terminal',confirmation)['phase']=='complete'
    assert c.runs[0]['result']=='manual_complete' and c.runs[0]['end_pose']==[-.01,0.,0.]
    terminal=c.runs[0]['terminal']
    assert terminal['phase']=='manual_complete' and terminal['operator_confirmed'] and not terminal['verified']
