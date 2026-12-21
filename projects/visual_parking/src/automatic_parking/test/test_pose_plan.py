import math

import cv2
import numpy as np

from automatic_parking.parking_math import Slot, wrap
from automatic_parking.partial_slot import PartialTracker, reverse_preview
from automatic_parking.pose_plan import plan_relative_pose, plan_straight_reverse
from automatic_parking.slot_search import prefer_global_slot, refresh_corner_evidence, search_tape_slots


def tape_scene(turns=0):
    im=np.full((600,600,3),172,np.uint8)
    mask=np.ones((600,600),np.uint8)
    cap=((253,239),(346,237))
    cv2.line(im,*cap,(25,25,25),2)
    cv2.line(im,cap[0],(252,262),(25,25,25),2)
    cv2.line(im,cap[1],(348,263),(25,25,25),2)
    cv2.fillConvexPoly(mask,np.int32([[277,233],[321,229],[356,286],[242,295]]),0)
    # Keep both measured corners visible while taking the center of the cap away.
    mask[237:258,247:264]=1
    mask[232:261,335:351]=1
    im[mask==0]=21
    return np.ascontiguousarray(np.rot90(im,turns)),np.ascontiguousarray(np.rot90(mask,turns))


def test_global_detection_does_not_need_target_in_front():
    im=np.full((600,600,3),172,np.uint8)
    mask=np.ones((600,600),np.uint8)
    cv2.rectangle(im,(385,345),(485,445),(25,25,25),3)
    im=np.ascontiguousarray(np.rot90(im))
    target=search_tape_slots(im,mask,expected_width_m=.67)
    assert target is not None and target["size_evidence"]["consistent"] is True
    points=np.asarray(target["size_evidence"]["corners_px"])
    for corner in [(345,214),(445,214),(445,114),(345,114)]:
        assert np.min(np.linalg.norm(points-corner,axis=1))<5
    size=refresh_corner_evidence(im,mask,target,expected_width_m=.67)["size_evidence"]
    assert size["consistent"] is True
    assert refresh_corner_evidence(np.full_like(im,175),mask,target) is None


def test_partial_three_pixel_u_does_not_certify_a_bay():
    im,mask=tape_scene(1)
    assert search_tape_slots(im,mask,expected_width_m=.67) is None


def test_measured_square_preserves_visible_corner_under_occlusion():
    image=np.full((600,600,3),175,np.uint8)
    mask=np.ones((600,600),np.uint8)
    right=(350,205)
    cv2.line(image,right,(250,205),(22,22,22),3)
    cv2.line(image,right,(350,238),(22,22,22),3)
    cv2.line(image,(250,205),(250,238),(22,22,22),3)
    paired=search_tape_slots(image,mask,expected_width_m=.67)
    assert paired["observed_corner_indices"]==[0,1]

    occluded=image.copy()
    occluded[189:247,239:308]=175
    acquired=search_tape_slots(occluded,mask,expected_width_m=.67)
    assert acquired["observed_corner_indices"]==[1]
    tracked=refresh_corner_evidence(occluded,mask,paired,expected_width_m=.67)
    assert tracked["observed_corner_indices"]==[1]
    assert np.linalg.norm(np.asarray(tracked["corners_px"][1])-right) < 5
    tracker=PartialTracker()
    assert tracker.update(paired) is None
    tracked=tracker.update(tracked)
    preview=reverse_preview(tracked,.67,.49,.49,measured_width_m=.67)
    assert preview["observed_corner_indices"]==[1]
    assert preview["width_from_bev_m"] is None
    assert preview["width_nominal_m"]==preview["depth_assumed_m"]==.67
    corners=np.asarray(preview["slot_corners_px"])
    np.testing.assert_allclose(np.linalg.norm(corners-np.roll(corners,1,axis=0),axis=1),100.5,atol=.12)
    assert np.min(np.linalg.norm(corners-tracked["corners_px"][1],axis=1)) < .12
    assert refresh_corner_evidence(np.full_like(image,175),mask,tracked,expected_width_m=.67) is None


def test_reappearing_two_measured_corners_correct_shifted_single_corner_track():
    partial={"corners_px":[[232,208],[333,211]],"observed_corner_indices":[1]}
    visible={"corners_px":[[252,207],[349,210]],"observed_corner_indices":[0,1]}
    unrelated={"corners_px":[[143,270],[246,269]],"observed_corner_indices":[0,1]}
    assert prefer_global_slot(partial,visible) is visible
    assert prefer_global_slot(partial,unrelated) is partial
    assert prefer_global_slot(visible,partial) is visible


def test_relative_pose_and_gears_are_feasible():
    slot=Slot((-.40,0),(.45,0),.64)
    status,route,stage=plan_relative_pose(slot,(0.,0.,0.),.49,.49)
    assert status=="ready" and route[0]==(0.,0.,0.,"start")
    assert route[-1][3]=="reverse" and abs(wrap(route[-1][2]+math.pi))<.01
    assert any(phase=="align" for _,_,_,phase in route)
    for prev,current in zip(route,route[1:]):
        dx,dy=current[0]-prev[0],current[1]-prev[1]
        yaw=prev[2]
        if math.hypot(dx,dy)>1e-5:
            assert abs(dx*math.sin(yaw)-dy*math.cos(yaw))<1e-6
            signed=dx*math.cos(yaw)+dy*math.sin(yaw)
            assert signed<0 if "reverse" in current[3] else signed>0
        else:
            assert math.isclose(dx,0) and math.isclose(dy,0)
    assert stage[0]<-.8


def test_block_when_current_footprint_intersects_inferred_side():
    slot=Slot((-.36,.31),(.45,.31),.61)
    status,path,_=plan_relative_pose(slot,(0.,0.,0.),.49,.49)
    assert status=="current_pose_intersects_slot_boundary"
    assert not path


def test_vision_supervised_reverses_without_turn_when_aligned():
    slot=Slot((0,0),(-.67,0),.67)
    status,route,_=plan_straight_reverse(slot,(.4,0,0),.49,.49,.06)
    assert status=='ready'
    assert route[0]==(.4,0,0,'start')
    assert all(b[0]<a[0] and b[1]==b[2]==0 and b[3]=='reverse' for a,b in zip(route,route[1:]))
    assert math.isclose(route[-1][0],-.335)
    assert plan_straight_reverse(slot,(.4,.08,0),.49,.49,.06)[0]=='straight_footprint_conflict'


def test_vision_supervised_aligns_in_place_then_reverses():
    slot=Slot((0,0),(-.67,0),.67)
    status,route,_=plan_straight_reverse(slot,(.4,0,.15),.49,.49,0)
    assert status=='ready'
    turns=[p for p in route if p[3]=='align']
    assert turns and all(p[:2]==(.4,0) for p in turns)
    assert abs(turns[-1][2])<1e-9
    reverse=[p for p in route if p[3]=='reverse']
    assert all(b[0]<a[0] for a,b in zip([turns[-1]]+reverse,reverse))
    assert math.isclose(reverse[-1][0],-.335)
    assert plan_straight_reverse(slot,(.175,.08,-.65),.49,.49,0)[0]=='straight_align_conflict'
    assert plan_straight_reverse(slot,(.4,0,math.pi),.49,.49,0)[0]=='straight_target_not_behind'


def test_vision_uses_outline_only_and_detects_already_parked():
    slot=Slot((0,0),(-.67,0),.67)
    assert plan_straight_reverse(slot,(.4,.055,0),.49,.49,0)[0]=='ready'
    assert plan_straight_reverse(slot,(.4,.10,0),.49,.49,0)[0]=='straight_footprint_conflict'
    status,route,_=plan_straight_reverse(slot,(-.335,0,.15),.49,.49,0)
    assert status=='already_in_slot' and not route


def test_local_bev_origin_keeps_box_on_black_tape_and_checks_radius():
    tape={'corners_px':[[244,380],[344,380]],'observed_corner_indices':[0,1],
          'observed_spans_px':[],'mouth_side':-1,'track_id':1,'consistent_frames':3,'quality':1.}
    view=reverse_preview(tape,.67,.49,.49,measured_width_m=.67,straight_margin_m=0,
                         origin_px=[294,329.75],vision_radius_m=1.)
    assert view['status']=='already_in_slot' and view['current_pose']['center_px']==[294,329.8]
    assert all(abs(p[1]-380)<.12 for p in view['slot_corners_px'][1:3])
    far=dict(tape,corners_px=[[244,482],[344,482]])
    assert reverse_preview(far,.67,.49,.49,straight_margin_m=0,vision_radius_m=1.)['status']=='vision_region_outside'
    view=reverse_preview(tape,.67,.49,.49,measured_width_m=.67,straight_margin_m=0,
                         origin_px=[294,340],vision_radius_m=.50)
    assert view['status']=='already_in_slot'


def test_local_maneuver_plans_from_different_initial_headings():
    from automatic_parking.controller import pose_is_inside

    slot=Slot((.15,0),(.82,0),.67)
    for degrees in range(-180,180,30):
        start=(0.,0.,math.radians(degrees))
        status,route,_=plan_relative_pose(slot,start,.49,.49,margin=.01,local_radius=1.)
        assert status=='ready', degrees
        assert route[0][:2]==start[:2]
        assert route[-1][3]=='reverse'
        assert pose_is_inside(slot,route[-1][:3],.49,.49,.02)
    status,route,_=plan_relative_pose(slot,(0.,0.,0.),.49,.49,margin=.01,local_radius=.4)
    assert status=='vision_region_outside' and not route


def test_vision_reverse_preview_falls_back_for_slot_in_front():
    tape={'corners_px':[[250,177],[350,177]],'observed_corner_indices':[0,1],
          'observed_spans_px':[],'mouth_side':1,'track_id':1,'consistent_frames':3,'quality':1.}
    p=reverse_preview(tape,.67,.49,.49,measured_width_m=.67,straight_margin_m=0,
                      vision_radius_m=1.,maneuver=True)
    assert p['status']=='ready'
    assert p['segments'][-1][3]=='reverse'
    assert any(s[3] in ('align','approach_turn') for s in p['segments'])
    assert any(s[3] in ('approach_reverse','approach_forward','pull_out_reverse','pull_out_forward')
               for s in p['segments'])


def test_vision_overlap_with_painted_line_plans_escape_then_parks():
    from automatic_parking.controller import pose_is_inside
    from automatic_parking.pose_plan import slot_overlaps_body

    slot=Slot((.13,.23),(.80,.23),.67)
    start=(0.,0.,0.)
    assert slot_overlaps_body(slot,start,.49,.49)
    status,route,_=plan_relative_pose(slot,start,.49,.49,margin=.01,local_radius=1.)
    assert status=='ready'
    n=next(i for i,p in enumerate(route[1:],1) if not p[3].startswith('escape_'))
    assert route[1][3]=='escape_reverse'
    assert not slot_overlaps_body(slot,route[n-1][:3],.49,.49)
    assert route[-1][3]=='reverse'
    assert pose_is_inside(slot,route[-1][:3],.49,.49,.02)
    status,route,_=plan_relative_pose(slot,start,.49,.49,margin=.01,local_radius=.40)
    assert status=='vision_region_outside' and not route


def test_dashboard_maneuver_does_not_apply_an_unset_radius():
    tape={'corners_px':[[250,151],[350,151]],'observed_corner_indices':[0,1],
          'observed_spans_px':[],'mouth_side':1,'track_id':1,'consistent_frames':3,'quality':1.}
    p=reverse_preview(tape,.67,.49,.49,measured_width_m=.67,straight_margin_m=0,
                      vision_radius_m=1.,maneuver=True)
    assert p['status']=='vision_region_outside'
    p=reverse_preview(tape,.67,.49,.49,measured_width_m=.67,straight_margin_m=0,maneuver=True)
    assert p['status']=='ready' and p['segments'][-1][3]=='reverse'


def test_visual_maneuver_has_no_fixed_total_distance_gate():
    slot=Slot((2.15,0.),(2.82,0.),.67)
    status,route,_=plan_relative_pose(slot,(0.,0.,0.),.49,.49,
                                     margin=.01,local_radius=math.inf)
    assert status=='ready'
    assert sum(math.dist(a[:2],b[:2]) for a,b in zip(route,route[1:]))>2.4
    assert route[-1][3]=='reverse'


def test_selected_parking_heading_reuses_same_box():
    from automatic_parking.partial_slot import PARKING_HEADINGS, slot_at_heading

    slot=Slot((.15,0),(.82,0),.67)
    for key in ('up','down','left','right'):
        selected=slot_at_heading(slot,PARKING_HEADINGS[key])
        align=wrap(selected.yaw+math.pi)
        assert abs(wrap(align-PARKING_HEADINGS[key]))<1e-9
        assert all(min(math.dist(a,b) for b in slot.corners)<1e-9 for a in selected.corners)
    tape={'corners_px':[[250,177],[350,177]],'observed_corner_indices':[0,1],
          'observed_spans_px':[],'mouth_side':1,'track_id':1,'consistent_frames':3,'quality':1.}
    p=reverse_preview(tape,.67,.49,.49,measured_width_m=.67,straight_margin_m=0,
                      maneuver=True,heading_choice='left')
    assert p['status']=='ready' and p['heading_choice']=='left'
    assert abs(wrap(p['segments'][-1][2]-math.pi/2))<.02


def test_picked_diagonal_edge_preserves_heading_and_bounds():
    import pytest
    from automatic_parking.partial_slot import parse_parking_heading, slot_at_heading

    angle=.63
    slot=Slot((0,0),(.67*math.cos(angle),.67*math.sin(angle)),.67)
    wanted=angle+math.pi/2
    heading=parse_parking_heading(f'yaw:{wanted:.6f}')
    selected=slot_at_heading(slot,heading)
    assert abs(wrap(selected.yaw+math.pi-wanted))<1e-8
    assert parse_parking_heading('pick',allow_pick=True) is None
    for bad in ('pick','yaw:nan','yaw:4','invalid'):
        with pytest.raises(ValueError):
            parse_parking_heading(bad)


def test_turning_pocket_around_closed_end_retains_painted_borders_and_scene_limits():
    from automatic_parking.controller import pose_is_inside
    from automatic_parking.pose_plan import _line_touches_body

    # Rounded from a real 67 cm bay with the chosen opening beyond its closed end.
    # The car initially has room to drive forward, but too little room to pivot.
    target = Slot((-.993, .158), (-.323, .169), .67)
    start = (0., 0., 0.)
    opt = dict(margin=.01, local_radius=math.inf)
    status, route, _ = plan_relative_pose(target, start, .49, .49, **opt)
    assert status == 'ready'
    assert route[1][3] == 'pull_out_forward'
    assert route[-1][3] == 'reverse' and pose_is_inside(target, route[-1][:3], .49, .49, .02)
    edges = list(zip(target.corners, target.corners[1:]))
    # Check the whole interpolated manoeuvre at 2 mm / 0.005 rad resolution.
    for p, q in zip(route,route[1:]):
        yaw = wrap(q[2]-p[2])
        n = max(1, math.ceil(math.dist(p[:2], q[:2])/.002), math.ceil(abs(yaw)/.005))
        for j in range(n+1):
            t = j/n
            pose=(p[0]+t*(q[0]-p[0]), p[1]+t*(q[1]-p[1]), p[2]+t*yaw, q[3])
            assert not any(_line_touches_body(edge, pose, .49, .49) for edge in edges)
    # The same car/bay cannot be labelled feasible if its turning pocket is blocked.
    def forbid_forward_pocket(path):
        return all(p[0] <= .03 for p in path)
    status, route, _ = plan_relative_pose(target,start,.49,.49,**opt,route_allowed=forbid_forward_pocket)
    assert status == 'no_slot_geometry_path' and not route
    status, route, _ = plan_relative_pose(target,start,.49,.49,margin=.01,local_radius=.8)
    assert status == 'vision_region_outside' and not route


def test_supervised_maneuver_aims_at_center_without_exceeding_entry_angle():
    from automatic_parking.controller import pose_is_inside

    slot = Slot((0, 0), (-.67, 0), .67)
    start = (.312, .037, 0.)
    status, route, _ = plan_straight_reverse(slot, start, .49, .49, 0., center_goal=True)
    assert status == 'ready'
    assert math.dist(route[-1][:2], slot.at(slot.length/2)) < .0001
    assert pose_is_inside(slot, route[-1][:3], .49, .49, .065)
    status, _, _ = plan_straight_reverse(slot, (-.12, .065, 0.), .49, .49, 0., center_goal=True)
    assert status == 'straight_off_center'


def test_partly_entered_car_retries_from_forward_pullout_on_centered_path():
    slot = Slot((-.315, -.014), (-.983, .034), .67)
    start = (-.43, .042, -.10)
    status, route, _ = plan_relative_pose(slot, start, .49, .49, margin=.01,
                                         local_radius=math.inf, center_approach=True)
    assert status == 'ready'
    assert route[1][3] == 'pull_out_forward'
    assert math.dist(route[-1][:2], slot.at(slot.length/2)) < .0001
    assert route[-1][3] == 'reverse'
    status, route, _ = plan_relative_pose(slot, start, .49, .49, margin=.01,
                                         local_radius=math.inf, center_approach=True,
                                         route_allowed=lambda route: False)
    assert status == 'no_slot_geometry_path' and not route
