import math

import cv2
import numpy as np
import pytest
from bay_observation import (BayShapeTrack, compare_protected_fits, inner_edge, measure_bay_size,
                             measure_candidate_size, obs_triangle, observe_bay, protected_spans_conflict,
                             register_bay, ReverseGuide)
from ground_scene import local

CORNERS=[[1.15,.33],[.49,.33],[.49,-.33],[1.15,-.33]]
PLAN=dict(plan_id='A',corners=CORNERS)


def scene(pose=(0,0,0),visible=(0,1,2,3),seq=1,plan=PLAN,*,track=None,detected_id=None,
          tape=CORNERS,epoch='e',hidden_corners=(),observed_corners=None):
    def pixel(pt):
        x,y=local(pt,pose)
        return round(300-150*y),round(300-150*x)
    image=np.full((600,600,3),180,np.uint8)
    for i in visible:
        cv2.line(image,pixel(tape[i]),pixel(tape[(i+1)%4]),(20,20,175 if i==2 else 20),4)
    mask=np.ones((600,600),bool)
    for i in hidden_corners:
        x,y=pixel(tape[i])
        mask[y-11:y+12,x-11:x+12]=False
    frame=dict(ground_pose=pose,body_origin_px=(300,300),ground_epoch=epoch,seq=seq,captured=seq*.2,
               calibration_revision=407,body_dimensions_m=(.49,.49))
    if track is not None:
        frame.update(geometry_profile={'mode':'shadow'},ground_slot_id=detected_id,
                     observed_corners=observed_corners)
    obs=observe_bay(image,mask,plan,frame,(.49,.49,0,0),track)
    frame.update(observations={'A':obs},metric_observations={'A':True})
    return frame,obs


@pytest.mark.parametrize('pose',[(0,0,0),(.13,.07,.5),(.25,-.06,-1.54),(.78,0,math.pi)])
def test_ground_edges_on_moving_camera(pose):
    _,o=scene(pose)
    assert o['source']=='visual' and len(o['corners'])==4
    assert all(math.dist(c['point'],CORNERS[c['index']])<.035 for c in o['corners'])


@pytest.mark.parametrize('width',(1,2))
def test_thin_cable_on_the_expected_axis_does_not_become_a_measured_edge(width):
    im=np.full((600,600,3),180,np.uint8)
    im[340:446,300:300+width]=15
    mask=np.ones(im.shape[:2],bool)
    a,b,center=np.array([[300.,340.],[300.,445.],[360.,400.]])
    assert inner_edge(im,mask,a,b,center) is None


@pytest.mark.parametrize('drift',(0,8))
def test_antialiased_pixel_fringe_does_not_make_a_cable_into_tape(drift):
    image=np.full((600,600,3),180,np.uint8)
    cv2.line(image,(300,340),(300+drift,445),(20,20,20),1,cv2.LINE_AA)
    a,b,center=np.array([[300.,340.],[300.+drift,445.],[360.,400.]])
    assert inner_edge(image,np.ones(image.shape[:2],bool),a,b,center) is None


def test_worn_tape_wins_over_a_darker_parallel_cable_and_a_crossing():
    im=np.full((600,600,3),180,np.uint8)
    im[340:446,299]=15
    im[340:446,305:309]=75
    im[385:408,307:309]=180
    im[410,285:330]=20
    mask=np.ones(im.shape[:2],bool)
    a,b,center=np.array([[300.,340.],[300.,445.],[360.,400.]])
    start,end,sections=inner_edge(im,mask,a,b,center)
    assert start[0]>305 and end[0]>305
    assert len(sections)>=2 and sum(math.dist(x,y) for x,y in sections)>72


@pytest.mark.parametrize('line_type',(cv2.LINE_8,cv2.LINE_AA))
def test_missing_side_cannot_be_replaced_by_a_single_pixel_cable(line_type):
    plan=dict(PLAN,edge_id=1,slot_id='locked')
    image=np.full((600,600,3),180,np.uint8)
    pixels=np.array([[round(300-150*y),round(300-150*x)] for x,y in CORNERS],dtype=np.int32)
    for edge in (0,2,3):
        cv2.line(image,pixels[edge],pixels[(edge+1)%4],(20,20,20),
                 4 if edge in (0,3) else 1,line_type)
    frame=dict(ground_pose=(0,0,0),ground_epoch='e',body_origin_px=(300,300),seq=5,captured=1.,
               ground_slot_id=None,calibration_revision=407,geometry_profile={'mode':'shadow'})
    result=observe_bay(image,np.ones(image.shape[:2],bool),plan,frame,(.49,.49,0,0),BayShapeTrack())
    assert {edge['edge'] for edge in result['edges']}=={0,3}
    assert result['protection_margins_m'][2] is None and 'tracked_bay' not in result


def test_partial_tape_stays_partial():
    _,o=scene(visible=[1])
    assert o['source']=='line' and len(o['edges'])==1 and not o['corners']
    _,o=scene(visible=[0,2])
    assert o['source']=='line' and not o['corners']
    _,o=scene(visible=[])
    assert o['source']=='wheel' and not o['edges']


def test_blind_bound_fresh_independent_frames_and_metric_gate():
    pose=(.82,0,math.pi)
    f,_=scene(pose)
    profile=dict(revision=407,mode='closed_loop',body_length_m=.49,body_width_m=.49,
                 bay_inner_width_m=.66,bay_inner_length_m=.66,body_center_forward_m=0.,
                 body_center_left_m=0.,position_uncertainty_m=.01,stopping_distance_m=.01)
    f.update(geometry_profile=profile,metric_accepted=True)
    g=ReverseGuide(f,'A',0.,0)
    for i in range(1,4):
        f,_=scene(pose,seq=i)
        cmd=g.evaluate(f,pose,i*.2)
        assert cmd['verified']==(i==3)
        assert g.evaluate(f,pose,i*.2)['verified']==(i==3)
    lost,_=scene(pose,visible=[],seq=4)
    assert g.evaluate(lost,pose,.8)['stop'] is None
    assert not g.evaluate(lost,pose,.8)['verified']
    assert g.evaluate(lost,(.88,0,math.pi),.9)['stop']
    assert g.evaluate(lost,pose,2.61)['stop']
    assert not g.evaluate(f,pose,3.)['verified']
    f.update(geometry_profile=profile,metric_accepted=False)
    assert not ReverseGuide(f,'A',0,0).enabled


def test_nominal_size_and_partial_spans_do_not_shift_the_bay_center():
    from bay_observation import register_edges
    target = np.asarray(CORNERS)
    center = target.mean(axis=0)
    yaw = -.09
    rotation = np.array([[math.cos(yaw),-math.sin(yaw)],[math.sin(yaw),math.cos(yaw)]])
    delta = np.array([-.021,.054])
    tape = (target-center) @ rotation.T * .89 + center + delta
    edges = []
    for i in range(4):
        start, end = tape[i], tape[(i+1)%4]
        p = lambda u: (start + u*(end-start)).tolist()
        edges.append(dict(edge=i, segments=[[p(.02),p(.16)],[p(.85),p(.99)]]))
    source, measured, issue = register_edges(CORNERS, edges)
    assert source == 'visual' and issue is None
    assert np.allclose(measured, [*delta, yaw])
    assert register_edges(CORNERS, edges, (.66,.66))[2] == 'measured_size_mismatch'
    edges[1]['segments'] = (np.asarray(edges[1]['segments']) + [.15, .15]).tolist()
    assert register_edges(CORNERS, edges)[0] == 'wheel'


@pytest.mark.parametrize('width,depth,missing,states,consistent,shape_conflict',(
    (.617,.597,None,('measured','measured'),True,False),
    (.670,.670,None,('measured','measured'),True,False),
    (.580,.710,None,('measured','measured'),False,True),
    (.490,.780,None,('conflict','conflict'),False,True),
    (.617,.597,1,('measured','unavailable'),False,False),
))
def test_bay_size_comes_from_two_pairs_of_finite_inner_edges(
        width,depth,missing,states,consistent,shape_conflict):
    plan=dict(PLAN,edge_id=1,slot_id='locked')
    center=np.asarray(CORNERS).mean(axis=0)
    tape=(np.asarray(CORNERS)-center)*[depth/.66,width/.66]+center
    spans=[dict(edge=i,segments=[[a,b]]) for i,(a,b) in enumerate(zip(tape,np.roll(tape,-1,axis=0)))
           if i!=missing]
    frame=dict(ground_epoch='epoch',calibration_revision=407,wheel_stream='wheel',seq=40,captured=9.2)
    actual=measure_bay_size(plan,spans,frame)
    assert (actual['width_state'],actual['depth_state'])==states
    assert actual['width_m']==pytest.approx(width)
    if missing is None:
        assert actual['depth_m']==pytest.approx(depth)
    else:
        assert actual['depth_m'] is None
    assert actual['consistent'] is consistent and actual['shape_conflict'] is shape_conflict
    assert actual['conflict'] is ('conflict' in states or shape_conflict)
    assert (actual['plan_id'],actual['slot_id'],actual['seq'],actual['wheel_stream'])==('A','locked',40,'wheel')


def test_opposite_tape_pieces_without_real_common_span_cannot_prove_width():
    a,b,c,d=CORNERS
    spans=[dict(edge=0,segments=[[a,[1.02,.33]]]),dict(edge=2,segments=[[c,[.64,-.33]]])]
    frame=dict(ground_epoch='e',calibration_revision=407,seq=40,captured=9.2)
    actual=measure_bay_size(dict(PLAN,edge_id=1),spans,frame)
    assert actual['width_state']=='unavailable' and actual['width_m'] is None
    assert actual['width_overlap_m']==0 and not actual['consistent']


def reacquired_scene(yaw=0., scale=(1.,1.)):
    target=np.asarray(CORNERS)
    center=target.mean(axis=0)
    c,s=math.cos(yaw),math.sin(yaw)
    shifted=((target-center)*scale) @ np.array([[c,s],[-s,c]])+center+[.18,.05]
    # Draw only the shifted bay. Change the detector's starting corner and winding.
    im=np.full((600,600,3),180,np.uint8)
    entry=shifted[[2,3]].mean(axis=0)
    pose=(*(entry+.32*np.array([s,-c])),yaw-math.pi/2)
    body=np.array([local(point,pose) for point in shifted])
    uv=np.column_stack((300-150*body[:,1],300-150*body[:,0])).round().astype(np.int32)
    cv2.polylines(im,[uv],True,(20,20,20),4)
    f=dict(ground_pose=pose,ground_epoch='e',body_origin_px=(300,300),seq=1,captured=.2,
           observed_corners=np.roll(shifted[::-1],1,axis=0).tolist(),ground_slot_id='new',
           calibration_revision=407,geometry_profile={})
    plan=dict(PLAN,edge_id=2,slot_id='old')
    mask=np.ones(im.shape[:2],bool)
    obs=observe_bay(im,mask,plan,f,(.49,.49,0,0))
    return im,mask,plan,f,obs,shifted


def test_reacquire_checks_new_frame_pixels_and_preserves_entry():
    im,mask,plan,f,obs,shifted=reacquired_scene()
    assert obs['source']=='reacquired'
    assert np.allclose(obs['entry_midpoint'],(shifted[2]+shifted[3])/2,atol=.01)
    assert np.allclose(obs['candidate_corners'],shifted,atol=.03)
    assert obs['candidate_entry_edge']==2
    assert obs['delta'][:2]==pytest.approx([.18,.05],abs=.02)
    candidate_size=measure_candidate_size(im,mask,f,(.49,.49,0,0))
    assert candidate_size['consistent'] and candidate_size['plan_id'] is None and candidate_size['slot_id']=='new'
    assert obs['size_evidence']['consistent'] and (obs['size_evidence']['plan_id'],obs['size_evidence']['slot_id'])==('A','new')
    assert not measure_candidate_size(im,np.zeros_like(mask),f,(.49,.49,0,0))['consistent']
    guide=ReverseGuide(f,'A',0.,2)
    for i in range(1,4):
        f.update(seq=i,captured=i*.2,observations={'A':dict(obs,seq=i,captured=i*.2)})
        cmd=guide.evaluate(f,(0,0,0),i*.2)
        assert cmd['stop'] and cmd['can_replan']==(i==3)
        assert guide.evaluate(f,(0,0,0),i*.2)['can_replan']==(i==3)
    assert not guide.evaluate(f,(0,0,0),2.)['can_replan']
    assert observe_bay(im,np.zeros_like(mask),plan,f,(.49,.49,0,0))['source']=='wheel'
    f['observed_corners']=(shifted+.8).tolist()
    assert observe_bay(im,mask,plan,f,(.49,.49,0,0))['source']!='reacquired'


@pytest.mark.parametrize('yaw,scale,expected', ((.29,(1.,1.),True),(.36,(1.,1.),False),
                                                (.283,(1.32,.77),False),(0.,(1.09,.91),False)))
def test_reacquire_compares_shape_after_rigid_alignment(yaw,scale,expected):
    _,_,_,frame,observation,shifted=reacquired_scene(yaw,scale)
    assert (observation['source']=='reacquired') is expected
    if expected:
        # This rigid rotation alone exceeds the previous corner-residual bound.
        old_residual=shifted-np.asarray(CORNERS)-[.18,.05]
        assert np.max(np.linalg.norm(old_residual,axis=1))>.20*.66
        guide=ReverseGuide(frame,'A',frame['ground_pose'][2],2)
        assert observation['delta'][2]==pytest.approx(yaw,abs=.02)
        for seq in (1,2,3):
            capture=seq*.2
            frame.update(seq=seq,captured=capture,observations={
                'A':dict(observation,seq=seq,captured=capture)})
            result=guide.evaluate(frame,frame['ground_pose'],capture)
            assert result['stop'] and result['can_replan']==(seq==3)


@pytest.mark.parametrize('change', ('inconsistent_geometry','earlier_exposure','two_edges',
                                    'other_plan','too_far_apart','near_protection'))
def test_reacquire_requires_three_recent_same_boundary_measurements(change):
    _,_,_,frame,observation,_=reacquired_scene()
    guide=ReverseGuide(frame,'A',0.,2)
    for seq,capture in ((1,.2),(2,.4)):
        frame.update(seq=seq,captured=capture,observations={'A':dict(observation,seq=seq,captured=capture)})
        assert not guide.evaluate(frame,(0,0,0),capture)['can_replan']
    observation=dict(observation,seq=3,captured=.6)
    frame.update(seq=3,captured=.6,observations={'A':observation})
    if change=='inconsistent_geometry':
        shift=np.array([.021,0.])
        observation['corners']=[dict(c,point=(c['point']+shift).tolist()) for c in observation['corners']]
        observation['edges']=[dict(e,segments=(e['segments']+shift).tolist()) for e in observation['edges']]
    elif change=='earlier_exposure':
        observation['captured']=.4
    elif change=='two_edges':
        observation['edges']=observation['edges'][:2]
    elif change=='other_plan':
        observation['plan_id']='different'
    elif change=='too_far_apart':
        frame['captured']=observation['captured']=.87
    elif change=='near_protection':
        observation['observed_boundary_margins_m']=[.004,None,None,None]
    command=guide.evaluate(frame,(0,0,0),frame['captured'])
    assert command['stop'] and not command['can_replan']


@pytest.mark.parametrize('shift',(.043,.058))
def test_changed_slot_id_can_share_current_measured_boundary(shift):
    target=np.asarray(CORNERS)
    plan=dict(PLAN,edge_id=1,slot_id='locked')
    fitted=target+[.028,.002]
    im=np.full((600,600,3),180,np.uint8)
    uv=np.column_stack((300-150*fitted[:,1],300-150*fitted[:,0])).round().astype(np.int32)
    cv2.polylines(im,[uv],True,(20,20,20),4)
    mask=np.ones(im.shape[:2],bool)
    frame=dict(ground_pose=(0,0,0),ground_epoch='e',body_origin_px=(300,300),seq=5,captured=1.,
               observed_corners=np.roll((target+[shift,0.])[::-1],1,axis=0).tolist(),
               ground_slot_id='current',calibration_revision=407,geometry_profile={})
    measured=observe_bay(im,mask,plan,frame,(.49,.49,0,0))
    assert measured['source']=='visual'
    proof=measured['same_bay']
    assert proof['plan_id']=='A' and proof['locked_slot_id']=='locked' and proof['observed_slot_id']=='current'
    assert proof['seq']==5 and proof['captured']==1.
    assert proof['matched_corners']==4 and tuple(proof['protected_edges'])==(0,2,3)
    assert proof['center_difference_m'] < .01
    frame['observations']={'A':measured}
    guide=ReverseGuide(frame,'A',0.,1)
    assert guide.evaluate(frame,(0,0,0),1.1)['same_bay']==proof
    assert guide.evaluate(frame,(0,0,0),1.46)['same_bay'] is None
    frame['observed_corners']=(target+[0.,.66]).tolist()
    assert 'same_bay' not in observe_bay(im,mask,plan,frame,(.49,.49,0,0))


def test_changed_slot_id_cannot_certify_an_inferred_missing_corner():
    target=np.asarray(CORNERS)
    plan=dict(PLAN,edge_id=1,slot_id='locked')
    im=np.full((600,600,3),180,np.uint8)
    uv=np.column_stack((300-150*target[:,1],300-150*target[:,0])).round().astype(np.int32)
    cv2.polylines(im,[uv],True,(20,20,20),4)
    mask=np.ones(im.shape[:2],bool)
    x,y=uv[1]
    mask[y-11:y+12,x-11:x+12]=False
    frame=dict(ground_pose=(0,0,0),ground_epoch='e',body_origin_px=(300,300),seq=5,captured=1.,
               observed_corners=(target+[.035,0.]).tolist(),ground_slot_id='current',
               calibration_revision=407,geometry_profile={})
    measured=observe_bay(im,mask,plan,frame,(.49,.49,0,0))
    assert measured['source']=='visual' and len(measured['corners'])==3
    proof=measured['same_bay']
    assert proof['matched_corners']==3 and proof['matched_corner_indices']==[0,2,3]
    assert proof['triangle_altitude_m']>=.12
    assert proof['triangle_shortest_side_m']>=.20
    assert proof['triangle_area_m2']>=.012


def test_triangle_rejects_collinearity_and_reversed_handedness():
    points={0:(0.,0.),1:(.5,0.),2:(.5,.5)}
    collinear=dict(points)
    collinear[2]=(1.,.01)
    reversed_triangle=dict(points)
    reversed_triangle[2]=(.5,-.5)
    assert obs_triangle(points,collinear,(0,1,2)) is None
    assert obs_triangle(points,reversed_triangle,(0,1,2)) is None


def test_four_measured_corners_use_observed_depth_for_absolute_identity_check():
    plan=dict(PLAN,edge_id=1)
    tape=np.asarray(CORNERS).copy()
    tape[[0,3],0]-=.066
    def measured(points):
        edges=[dict(edge=i,segments=[[a.tolist(),points[(i+1)%4].tolist()]])
               for i,a in enumerate(points)]
        corners=[dict(index=i,point=p.tolist()) for i,p in enumerate(points)]
        source,delta,_=register_bay(plan,edges,corners=corners)
        assert source=='visual' and math.hypot(*delta[:2])<.05
        return dict(edges=edges,corners=corners,delta=delta)
    locked,candidate=measured(tape),measured(tape+[.002,.001])
    got=compare_protected_fits(plan,locked,candidate,None)
    assert got[0]['matched_corners']==4 and got[0]['center_difference_m']<.01
    locked['corners'].pop()
    assert compare_protected_fits(plan,locked,candidate,None) is None


@pytest.mark.parametrize('layout,agrees,conflicts', (
    ('same_tape',True,False),('disjoint_bay',False,False),
    ('conflicting_line',False,True),('short_unmatched_side',False,False),
))
def test_three_long_measured_boundaries_survive_different_corner_visibility(layout,agrees,conflicts):
    plan=dict(PLAN,edge_id=1)
    target=np.asarray(CORNERS)
    def measured(points,indices):
        edges=[dict(edge=i,segments=[[points[i].tolist(),points[(i+1)%4].tolist()]])
               for i in (0,2,3)]
        corners=[dict(index=i,point=points[i].tolist()) for i in indices]
        return dict(edges=edges,corners=corners,delta=(0.,0.,0.))
    shift={'same_tape':(.003,.003),'disjoint_bay':(.75,0.),
           'conflicting_line':(0.,.032),'short_unmatched_side':(0.,0.)}[layout]
    locked,candidate=measured(target,(0,3)),measured(target+shift,(2,3))
    if layout=='short_unmatched_side':
        candidate['edges'][0]['segments'][0][1]=(target[0]+.2*(target[1]-target[0])).tolist()
    comparison=compare_protected_fits(plan,locked,candidate,None)
    assert bool(comparison)==agrees
    assert protected_spans_conflict(plan,locked,candidate)==conflicts
    if agrees:
        details,triangle=comparison
        assert details['matched_corner_indices']==[3]
        assert details['matched_seed_protected_edges']==(0,2,3)
        assert triangle is None


def test_three_covered_entry_corners_can_fix_reference_across_global_aliases():
    plan=dict(PLAN,edge_id=1,slot_id='locked')
    track=BayShapeTrack()
    prior=(np.asarray(CORNERS)+[.035,0.]).tolist()
    for i in (1,2,3):
        _,obs=scene(seq=i,plan=plan,track=track,detected_id='locked',
                    hidden_corners=(1,),observed_corners=prior)
        assert obs['same_bay']['matched_corner_indices']==[0,2,3]
    for i,detected in ((4,'alias-one'),(5,None),(6,'alias-two')):
        _,obs=scene(seq=i,plan=plan,track=track,detected_id=detected,
                    hidden_corners=(1,3),observed_corners=prior if detected else None)
        assert 'same_bay' not in obs
        proof=obs['tracked_bay']
        assert proof['reference_seqs']==[1,2,3]
        assert proof['matched_corner_indices']==[0,2]
        assert proof['observed_slot_id']==detected
    _,obs=scene(seq=7,plan=plan,track=track,detected_id='adjacent',
                hidden_corners=(1,3),observed_corners=(np.asarray(CORNERS)+[0.,.66]).tolist())
    assert 'same_bay' not in obs and 'tracked_bay' not in obs


def test_covered_entry_keeps_current_proof_for_fixed_protected_boundaries():
    plan=dict(PLAN,edge_id=1,slot_id='locked')
    track=BayShapeTrack()
    for i in (1,2,3):
        frame,observation=scene(seq=i,plan=plan,track=track,detected_id='locked')
        assert len(observation['corners'])==4
    guide=ReverseGuide(frame,'A',math.pi,1)
    for i in (4,5,6,7,8):
        # Small actual movement changes the pixels of the same world tape.
        pose=(.005*(i-3),0.,0.)
        frame,observation=scene(pose=pose,visible=(0,2,3),seq=i,plan=plan,track=track)
        proof=observation['tracked_bay']
        assert proof['reference_seqs']==[1,2,3]
        assert proof['seq']==i and proof['captured']==frame['captured']
        assert proof['rear_corners']==[0,3] and proof['protected_edges']==(0,2,3)
        assert proof['max_corner_difference_m']<.015
        assert observation['protection_margins_m'][1] is None
        assert guide.evaluate(frame,pose,i*.2)['tracked_bay']==proof
    assert guide.evaluate(frame,pose,2.1)['tracked_bay'] is None


def test_one_actual_rear_corner_and_fixed_three_lines_measure_pose_without_inferred_corner():
    plan=dict(PLAN,edge_id=1,slot_id='locked')
    track=BayShapeTrack()
    for seq in (1,2,3):
        scene(seq=seq,plan=plan,track=track,detected_id='locked')
    _,current=scene(seq=4,plan=plan,track=track,visible=(0,2,3),hidden_corners=(3,))
    assert [c['index'] for c in current['corners']]==[0]
    proof=current['tracked_bay']
    assert proof['proof_kind']=='three_lines'
    assert proof['matched_corner_indices']==[0] and proof['matched_corners']==1
    assert proof['reference_overlap_min_m']>=.15
    assert proof['reference_line_translation_m']<=.020
    assert proof['reference_line_yaw_rad']<=.040
    assert proof['reference_line_residual_m']<=.008
    assert current['protection_margins_m'][1] is None
    _,wrong=scene(seq=5,plan=plan,track=track,visible=(0,2,3),hidden_corners=(3,),
                  tape=np.asarray(CORNERS)+[.035,0.])
    assert 'tracked_bay' not in wrong


def test_fixed_three_lines_cannot_use_a_short_or_disjoint_span():
    from bay_observation import fixed_protection_pose
    points=np.asarray(CORNERS)
    edges=[dict(edge=i,segments=[[points[i].tolist(),points[(i+1)%4].tolist()]]) for i in (0,2,3)]
    ref=dict(edges=edges,corners=[dict(index=0,point=points[0].tolist())])
    assert fixed_protection_pose(ref,ref,(0,2,3),{0})
    short=dict(ref,edges=[*edges[:2],dict(edge=3,segments=[[[1.15,-.33],[1.15,-.23]]])])
    assert not fixed_protection_pose(ref,short,(0,2,3),{0})
    disjoint=dict(ref,edges=[*edges[:2],dict(edge=3,segments=[[[1.15,.40],[1.15,1.0]]])])
    assert not fixed_protection_pose(ref,disjoint,(0,2,3),{0})
    for displacement in (-.045,.045):
        moved_side=(np.asarray(edges[0]['segments'])+[0.,displacement]).tolist()
        shifted=dict(ref,edges=[dict(edge=0,segments=moved_side),*edges[1:]])
        assert not fixed_protection_pose(ref,shifted,(0,2,3),{0})



def test_far_global_proposal_invalidates_reference_for_the_following_unknown_id():
    plan=dict(PLAN,edge_id=1,slot_id='locked')
    track=BayShapeTrack()
    for seq in (1,2,3):
        scene(seq=seq,plan=plan,track=track,detected_id='locked')
    _,other=scene(seq=4,plan=plan,track=track,detected_id='adjacent',
                  observed_corners=(np.asarray(CORNERS)+[0.,.83]).tolist())
    assert other['disjoint_seed'] and 'tracked_bay' not in other
    _,missing_global=scene(seq=5,plan=plan,visible=(0,2,3),track=track)
    assert 'tracked_bay' not in missing_global


def test_capture_gap_preserves_fixed_geometry_but_reports_new_vote_generation():
    plan=dict(PLAN,edge_id=1,slot_id='locked')
    track=BayShapeTrack()
    for seq in (1,2,3):
        scene(seq=seq,plan=plan,track=track,detected_id='locked')
    _,bad=scene(visible=(0,2,3),seq=7,plan=plan,track=track,tape=np.asarray(CORNERS)+[.035,0.])
    assert bad['last_boundary_gap_seq']==7
    assert 'tracked_bay' not in bad
    _,current=scene(visible=(0,2,3),seq=8,plan=plan,track=track)
    proof=current['tracked_bay']
    assert proof['seq']==8 and proof['last_boundary_gap_seq']==7
    assert proof['reference_seqs']==[1,2,3]


@pytest.mark.parametrize('fault',[None,'no_size_lock','one_side_45mm','adjacent_box','entry_visible','new_epoch'])
def test_partial_alternate_uses_two_real_rear_corners_and_bounded_fixed_line_match(fault):
    plan=dict(PLAN,edge_id=3,slot_id='locked')
    track=BayShapeTrack()
    for seq in (1,2,3):
        _,reference=scene(seq=seq,plan=plan,track=track,detected_id='locked')
        if seq==1 and fault!='no_size_lock':
            assert reference['size_evidence']['consistent']
            plan['size_lock']=dict(reference['size_evidence'],revoked=False)
    shifted=np.asarray(CORNERS)+[-.026,-.004]
    measured=shifted.copy()
    if fault=='one_side_45mm':
        measured[:2,1]+=.045
    hint=shifted+[0.,.83] if fault=='adjacent_box' else shifted
    _,observation=scene(visible=(0,1,2,3) if fault=='entry_visible' else (0,1,2),seq=4,plan=plan,
                        track=track,detected_id='alternate',epoch='new' if fault=='new_epoch' else 'e',
                        tape=measured,observed_corners=hint.tolist())
    proof=observation.get('tracked_bay') or {}
    if fault is None:
        assert proof['proof_kind']=='locked_u'
        assert proof['matched_corner_indices']==[1,2]
        assert proof['matched_reference_seqs']==[1,2,3]
        assert .020<proof['reference_line_translation_m']<=.040
        assert not observation['global_size_evidence']['consistent']
        assert observation['protection_margins_m'][3] is None
    else:
        assert proof.get('proof_kind')!='locked_u'
        if fault=='adjacent_box':
            assert observation['disjoint_seed']
        if fault=='one_side_45mm':
            assert not proof


@pytest.mark.parametrize('reason',('insufficient_reference','missing_protection','shifted_boundary','gap_before_full_anchor','new_epoch'))
def test_covered_entry_proof_requires_continuous_actual_boundaries(reason):
    plan=dict(PLAN,edge_id=1,slot_id='locked')
    track=BayShapeTrack()
    refs=(1,2) if reason in ('insufficient_reference','gap_before_full_anchor') else (1,2,3)
    for i in refs:
        scene(seq=i,plan=plan,track=track,detected_id='locked')
    seq=7 if reason=='gap_before_full_anchor' else 4
    visible=(0,3) if reason=='missing_protection' else (0,2,3)
    tape=np.asarray(CORNERS)+[.031,0.] if reason=='shifted_boundary' else CORNERS
    epoch='new' if reason=='new_epoch' else 'e'
    _,observation=scene(visible=visible,seq=seq,plan=plan,track=track,tape=tape,epoch=epoch)
    assert 'tracked_bay' not in observation


def test_short_entrance_does_not_override_three_protected_edges():
    plan = dict(PLAN, edge_id=2)
    target = np.asarray(CORNERS)
    shift = np.array([.045, -.010])
    ends = target + shift
    edges = [dict(edge=i, segments=[[a.tolist(), ends[(i+1) % 4].tolist()]])
             for i, a in enumerate(ends)]
    # An oblique remnant near one end of the entrance does not line up with
    # the rectangular prediction. The other three sides constrain the pose.
    edges[2]['segments'] = [[[.535, -.33], [.553, -.23]]]
    assert register_bay(plan, edges)[0] == 'wheel'
    source, delta, issue = register_bay(plan, edges, allow_partial_entry=True)
    assert source == 'visual' and issue is None
    assert delta == pytest.approx([*shift, 0.])
    assert register_bay(plan, edges, (.66, .66), allow_partial_entry=True)[0] == 'wheel'
    assert register_bay(plan, edges[:3], allow_partial_entry=True)[0] == 'wheel'

    edges[2]['segments'] = [[[.535, -.33], [.620, .22]]]
    assert register_bay(plan, edges, allow_partial_entry=True)[0] == 'wheel'


def test_visible_opposite_side_does_not_jump_when_occluded_below_nominal_fraction():
    plan = dict(PLAN, edge_id=3)
    target = np.asarray(CORNERS)
    inset = target.mean(axis=0)
    tape = (target - inset) * .90 + inset + [.012, -.008]
    for fraction in (.50, .31, .29, .23, .18):
        edges = []
        for i in (0, 1, 2):
            a, b = tape[i], tape[(i+1)%4]
            span = fraction if i == 0 else .90
            edges.append(dict(edge=i, segments=[[a.tolist(), (a+span*(b-a)).tolist()]]))
        source, delta, issue = register_bay(plan, edges)
        assert source == 'visual' and issue is None
        assert delta[0] == pytest.approx(.012, abs=.034)
        assert delta[1] == pytest.approx(-.008, abs=.001)
    # Moving one of the sides much farther inward remains contradictory.
    edges[0]['segments'][0] = (np.asarray(edges[0]['segments'][0])+[0., -.13]).tolist()
    assert register_bay(plan, edges)[0] == 'wheel'


def test_shape_survives_hidden_entrance_only_with_continuous_evidence():
    from bay_observation import BayShapeTrack
    target=np.array(CORNERS)
    tape=(target-target.mean(axis=0))*.90+target.mean(axis=0)+[.008,-.045]
    plan=dict(PLAN,edge_id=0)
    track=BayShapeTrack()
    def observe(seq,visible,epoch='e',revision=407):
        frame=dict(ground_epoch=epoch,calibration_revision=revision,captured=.1*seq)
        track.prepare(plan,frame)
        edges=[dict(edge=i,segments=[[tape[i].tolist(),tape[(i+1)%4].tolist()]]) for i in visible]
        corners=[dict(index=i,point=tape[i].tolist()) for i in visible if (i-1)%4 in visible]
        source,delta,issue=register_bay(plan,edges,corners=corners,allow_partial_entry=True)
        obs=dict(seq=seq,captured=frame['captured'],source=source,delta=delta,corners=corners,edges=edges)
        track.refine(plan,obs)
        track.remember(plan,obs)
        return obs
    for seq in (1,2,3):
        assert observe(seq,range(4))['source']=='visual'
    partial=observe(4,(1,2,3))
    assert partial['size_from_track'] and partial['delta'][:2]==pytest.approx([.008,-.045])
    line=observe(5,(1,))
    assert line['source']=='line' and not line.get('size_from_track')
    assert not observe(6,(1,2,3)).get('size_from_track')
    for seq in (7,8,9):
        observe(seq,range(4))
    assert not observe(10,(1,2,3),revision=408).get('size_from_track')


def test_boundary_agreement_rejects_shifted_and_disjoint_visible_tape():
    from bay_observation import same_visible_boundary
    _,obs=scene()
    import copy
    assert same_visible_boundary(obs,obs)
    other=copy.deepcopy(obs)
    other['corners'][2]['point'][0]+=.035
    assert not same_visible_boundary(obs,other)
    other=copy.deepcopy(obs)
    for edge in other['edges']:
        edge['segments']=(np.array(edge['segments'])+[1.,1.]).tolist()
    assert not same_visible_boundary(obs,other)


def test_second_search_can_veto_motion_and_cannot_supply_terminal_evidence():
    from bay_observation import protected_by_both
    frame,obs=scene((.82,0,math.pi))
    profile=dict(revision=407,mode='closed_loop',body_length_m=.49,body_width_m=.49,
                 bay_inner_width_m=.66,bay_inner_length_m=.66,body_center_forward_m=0.,
                 body_center_left_m=0.,position_uncertainty_m=.01,stopping_distance_m=.01)
    frame.update(geometry_profile=profile,metric_accepted=True)
    guide=ReverseGuide(frame,'A',0.,0)
    initial=list(obs['margins_m'])
    for seq in range(1,5):
        obs.update(seq=seq,captured=seq*.1)
        protected_by_both(obs,{'margins_m':[None,-.002,None,None]})
        advice=guide.evaluate(frame,(0.,0.,0.),seq*.1)
        assert advice['stop'] and not advice['verified']
    assert obs['margins_m']==initial


def test_delayed_full_observation_requires_three_new_frames_and_same_reference():
    frame,_=scene()
    frame.update(ground_pose=(0,0,0),geometry_profile={'mode':'shadow'})
    guide=ReverseGuide(frame,'A',0.,2)
    def evaluate(seq,now):
        frame['seq']=seq
        observation=frame['observations']['A']
        observation.update(seq=seq,captured=seq*.2,epoch='e',source='visual',delta=[0,0,0],
                           margins_m=[.09,.04,-.64,.08],protection_margins_m=[.09,.04,None,.08],
                           observed_boundary_margins_m=[.09,.04,None,.08])
        return guide.evaluate(frame,(0,0,0),now)
    for seq in (1,2,3):
        result=evaluate(seq,seq*.2)
    assert result['stop'] is None
    wait=evaluate(3,1.08)
    assert wait['source']=='wheel' and wait['stabilizing'] and not wait['verified']
    assert wait['frame_age_s']==.48
    for seq in (7,8,9):
        result=evaluate(seq,seq*.2+.04)
        assert guide.streak==seq-6
        if seq==9:
            assert result['stop'] is None
    frame['ground_epoch']='changed'
    assert not evaluate(9,2.3)['stabilizing']
    frame['ground_epoch']='e'
    frame['observations']['A']['protection_margins_m'][1]=-.001
    stop=guide.evaluate(frame,(0,0,0),2.3)
    assert stop['stop'] and not stop['stabilizing']
    assert not evaluate(9,3.3)['stabilizing']


def test_disjoint_tape_span_does_not_inherit_infinite_line_collision():
    # The physical bay is completely ahead of the hull. The side line would
    # cross the hull if extended through its visible entrance corner.
    pose=(0.,.45,0.)
    _,obs=scene(pose)
    assert obs['source']=='visual' and len(obs['corners'])==4
    assert obs['margins_m'][0]<0
    assert obs['observed_boundary_margins_m'][0]>.20
    assert obs['protection_margins_m'][0]>.20

    # With one visible line and no corner, its distance to the actually
    # seen paint is known, but the distance to hidden parts is unknown.
    _,partial=scene(pose,visible=(0,))
    assert not partial['corners'] and partial['source']=='line'
    assert partial['observed_boundary_margins_m'][0]>.20
    assert partial['protection_margins_m'][0] is None


def test_actual_finite_tape_contact_stops_even_if_position_is_partial():
    pose=(.72,.15,0.)
    frame,obs=scene(pose,visible=(0,))
    frame.update(geometry_profile={'mode':'shadow'})
    guide=ReverseGuide(frame,'A',0.,1)
    assert obs['source']=='line'
    assert obs['observed_boundary_margins_m'][0]==0.
    advice=guide.evaluate(frame,pose,.2)
    assert advice['stop_code']=='boundary_clearance'
    assert advice['stop'] and not advice['recovery_room']


def test_two_edge_position_recovery_does_not_certify_third_protected_side():
    pose=(.82,0.,math.pi)
    frame,_=scene(pose)
    frame.update(geometry_profile={'mode':'shadow'})
    guide=ReverseGuide(frame,'A',0.,1)
    for seq in range(1,4):
        frame,_=scene(pose,seq=seq)
        advice=guide.evaluate(frame,pose,seq*.2)
    assert advice['stop'] is None and advice['recovery_room']
    assert advice['last_clear_capture']==pytest.approx(.6)

    # Both perpendicular spans still constrain pose, but the other side is
    # absent. The newest pose estimate must not renew the clearance clock.
    for seq in range(4,8):
        frame,obs=scene(pose,visible=(0,3),seq=seq)
        advice=guide.evaluate(frame,pose,seq*.2)
        assert obs['source']=='visual'
        assert advice['seq']==seq and advice['track_streak']>=3
        assert advice['stop_code']=='partial_visual'
        assert advice['missing_protected_edges']==[2]
        assert advice['protection_margins_m'][2] is None
        assert not advice['recovery_room']
        assert advice['last_clear_capture']==pytest.approx(.6)


def test_second_search_cannot_fill_a_missing_positive_protection_fit():
    from bay_observation import protected_by_both
    pose=(.82,0.,math.pi)
    frame,obs=scene(pose,visible=(0,3))
    frame.update(geometry_profile={'mode':'shadow'})
    guide=ReverseGuide(frame,'A',0.,1)
    protected_by_both(obs,{'protection_margins_m':[.08]*4,
                           'observed_boundary_margins_m':[.08]*4})
    assert obs['protection_margins_m'][2] is None
    advice=guide.evaluate(frame,pose,.2)
    assert advice['missing_protected_edges']==[2] and not advice['recovery_room']


def test_close_segment_in_second_search_vetoes_recovery():
    from bay_observation import protected_by_both
    pose=(.82,0.,math.pi)
    frame,obs=scene(pose)
    frame.update(geometry_profile={'mode':'shadow'})
    guide=ReverseGuide(frame,'A',0.,1)
    for seq in range(1,4):
        frame,obs=scene(pose,seq=seq)
        protected_by_both(obs,{'protection_margins_m':[None]*4,
                               'observed_boundary_margins_m':[None,None,.004,None]})
        advice=guide.evaluate(frame,pose,seq*.2)
    assert advice['protection_margins_m'][2]>.0105
    assert advice['observed_boundary_margins_m'][2]==.004
    assert not advice['recovery_room']


def test_relative_pose_from_measured_sides_has_correct_vehicle_sign():
    from bay_observation import relative_slot_pose
    plan=dict(PLAN,edge_id=3)
    edges=[dict(edge=i,segments=[[CORNERS[i],CORNERS[(i+1)%4]]]) for i in range(4)]
    pose=(.81,.03,.07)
    all_sides=relative_slot_pose(plan,edges,pose)
    assert all_sides['lateral_m']==pytest.approx(.03)
    assert all_sides['along_m']==pytest.approx(-.01)
    assert all_sides['heading_error_rad']==pytest.approx(.07)
    assert all_sides['side_edges']=={'left':0,'right':2}
    # Never infer the hidden opposite side from nominal width or depth.
    single_side=relative_slot_pose(plan,edges[:2],pose)
    assert single_side['lateral_m'] is None and single_side['along_m'] is None
    assert single_side['heading_error_rad']==pytest.approx(.07)
    sides=relative_slot_pose(plan,[edges[0],edges[2]],pose)
    assert sides['lateral_m']==pytest.approx(.03) and sides['along_m'] is None


def test_centering_rejects_short_or_disagreeing_line_geometry():
    from bay_observation import relative_slot_pose
    plan=dict(PLAN,edge_id=3)
    edges=[dict(edge=i,segments=[[CORNERS[i],CORNERS[(i+1)%4]]]) for i in range(4)]
    edges[2]=dict(edge=2,segments=[[[.49,-.33],[1.15,-.25]]])
    assert relative_slot_pose(plan,edges,(.81,0,0)) is None
    edges[2]=dict(edge=2,segments=[[[.49,-.33],[.55,-.33]]])
    pose=relative_slot_pose(plan,edges,(.81,0,0))
    assert 2 not in pose['observed_edges'] and pose['lateral_m'] is None


def test_centering_requires_independent_frames_and_clears_on_edge_loss():
    plan=dict(PLAN,edge_id=3)
    pose=(.81,.035,.06)
    frame,_=scene(pose,plan=plan)
    frame.update(geometry_profile={'mode':'shadow'})
    guide=ReverseGuide(frame,'A',0.,3)
    # Protection consensus establishes first, then independent side fits.
    for seq in range(1,4):
        frame,_=scene(pose,seq=seq,plan=plan)
        advice=guide.evaluate(frame,pose,seq*.2)
        assert (advice['centering'] is not None)==(seq==3)
        assert guide.evaluate(frame,pose,seq*.2)['centering']==advice['centering']
    assert advice['centering']['lateral_m']>0
    assert advice['centering']['heading_error_rad']>0
    frame,_=scene(pose,visible=(0,1,3),seq=4,plan=plan)
    advice=guide.evaluate(frame,pose,.8)
    assert advice['centering'] is None


@pytest.mark.parametrize('event',('bounded','time','distance','near'))
def test_missing_side_has_only_bounded_recent_protection(event):
    pose=(.82,0.,math.pi)
    frame,_=scene(pose)
    frame.update(geometry_profile={'mode':'shadow'})
    guide=ReverseGuide(frame,'A',0.,1)
    for seq in range(1,6):
        frame,_=scene(pose,seq=seq)
        guide.evaluate(frame,pose,seq*.2)
    movement=.020 if event=='distance' else .006
    current=(pose[0]+movement,pose[1],pose[2])
    frame,obs=scene(current,visible=(0,3),seq=6)
    now=1.5 if event=='time' else frame['captured']+.001
    if event=='near':
        obs['observed_boundary_margins_m'][0]=.004
    advice=guide.evaluate(frame,current,now)
    assert advice['stop_code']=='partial_visual'
    assert advice['protection_margins_m'][2] is None and not advice['recovery_room']
    if event=='bounded':
        bound=advice['bounded_protection']
        assert bound['edge']==2 and bound['travel_m']==pytest.approx(.006)
        assert bound['remaining_margin_m']<.09
        assert bound['valid_until_mono']==pytest.approx(1.45)
        assert advice['centering'] is None
    else:
        assert advice['bounded_protection'] is None
