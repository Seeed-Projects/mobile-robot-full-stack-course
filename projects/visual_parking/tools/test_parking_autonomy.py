import math
import time
from types import SimpleNamespace
import threading

import numpy as np
from automatic_parking.parking_math import Slot
from automatic_parking.pose_plan import plan_relative_pose
from parking_autonomy import AutonomousSafety, Clearance, CELL, compose, inverse

DIMS = (.49, .49, .26)


def empty_grid():
    rays=SimpleNamespace(cell=CELL, ground=set(), occupied=set(), low={}, body={})
    hull=np.array([[1,0,-2.5],[-1,0,-2.5],[0,1,-2.5],[0,-1,-2.5]])
    return rays,hull


def test_ground_and_height_evidence_are_both_required():
    rays,hull=empty_grid()
    k=(24,0)
    rays.low[k]={1}; rays.body[k]={2}
    def cell():
        g=Clearance(rays,hull,DIMS)
        return g.grid[k[1]+g.half,k[0]+g.half]
    assert cell()==0
    rays.ground.add(k)
    assert cell()==1
    rays.occupied.add(k)
    assert cell()==2


def test_detour_around_a_new_obstacle_finishes_in_same_slot():
    rays,hull=empty_grid()
    g=Clearance(rays,hull,DIMS)
    g.grid[:]=1
    g.mark([(int(1.1//CELL),int(.5//CELL))],2)
    slot=Slot((0.,0.),(-.67,0.),.67)
    pose=(1.55,.85,-math.pi/2)
    status,direct,_=plan_relative_pose(slot,pose,.49,.49,margin=.06,local_radius=3)
    assert status=='ready' and g.classify(direct,.06)=='occupied'
    def allowed(path):
        return g.classify(path,.06)=='clear'
    status,route,_=plan_relative_pose(slot,pose,.49,.49,margin=.06,local_radius=3,route_allowed=allowed)
    assert status=='ready' and allowed(route) and route[-1][3]=='reverse'
    assert np.allclose(route[-1][:3],direct[-1][:3])
    g.grid[:]=0
    assert not allowed(route)


def test_no_field_profile_no_motion_and_stale_cloud_no_motion(tmp_path):
    d=SimpleNamespace(lock=threading.RLock(),frame=None,camera_error='offline',mount_tf=None,projected_clouds=[])
    safety=AutonomousSafety(d,tmp_path/'absent.json')
    assert len(safety.blockers())>=3
    assert safety.safety({},(0,0,0),.04,0)['state']=='unknown'
    assert safety.replan({},(0,0,0)) is None


def test_same_frame_transform_and_expiring_permit():
    rays,hull=empty_grid()
    grid=Clearance(rays,hull,DIMS)
    grid.grid[:]=1
    safety=AutonomousSafety.__new__(AutonomousSafety)
    safety.data=SimpleNamespace(clearance=.06)
    safety.profile={'ttl':.3,'error':.01,'stop_distance':.01,'stop_angle':.02}
    pose=(.8,.5,-.9)
    assert np.allclose(compose(inverse(pose),pose),(0,0,0))
    task={'anchors':[(0,0,0,'start'),(-.3,0,0,'reverse')],'index':1,'dimensions':DIMS}
    capture=time.monotonic()
    safety.observation=lambda task:(grid,(0,0,0),capture)
    assert safety.safety(task,(0,0,0),-.04,0)['state']=='clear'
    grid.mark([(-18,0)],2)
    assert safety.safety(task,(0,0,0),-.04,0)['state']=='occupied'
    safety.observation=lambda task:(grid,(0,0,0),time.monotonic()-2)
    assert safety.safety(task,(0,0,0),-.04,0)['state']=='unknown'


def test_supervised_result_uses_independent_real_corners_and_current_run(tmp_path):
    from automatic_parking.parking_math import Slot
    slot=Slot((.335,0.),(-.335,0.),.67)
    corners=[[300-150*y,300-150*x] for x,y in slot.corners]
    preview=dict(current_pose={'center_px':[300.,300.]},slot_corners_px=corners,
                 back_corners_px=corners[1:3],observed_corner_indices=[0,1])
    frame=dict(straight_preview=preview,ground_slot_id='slot',ground_epoch='a',wheel_stream='enc',
               calibration_revision=405,captured=time.monotonic(),seq=1)
    d=SimpleNamespace(frame=frame,lock=threading.RLock(),qa={'accepted':True,'revision':405},
                      metric_ref=np.ones((600,600),bool),camera_error=None)
    s=AutonomousSafety(d,tmp_path/'absent')
    t=dict(run_id='run',ground_slot_id='slot',ground_epoch='a',stream='enc',
           bev_revision=405,slot=slot,dimensions=DIMS)
    for seq in (1,1,2,2):
        frame['seq']=seq
        assert not s.verify_terminal(t,(0.,0.,0.))['verified']
    frame['seq']=3
    assert s.verify_terminal(t,(0.,0.,0.))['verified']
    frame['ground_slot_id']='different'
    assert not s.verify_terminal(t,(0.,0.,0.))['verified']
