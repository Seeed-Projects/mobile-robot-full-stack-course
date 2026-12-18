import math

import pytest
from ground_scene import GroundScene, camera_packet, local, wrap
from automatic_parking.partial_slot import PartialTracker, reverse_preview


CORNERS=[[.5,-.335],[1.17,-.335],[1.17,.335],[.5,.335]]

def at_pose(pose,corners=CORNERS):
    body=[local(point,pose) for point in corners]
    pix=[[300-150*y,300-150*x] for x,y in body]
    p={'observed_corner_indices':[0,1],'slot_corners_px':pix}
    tape={'corners_px':pix[1:3],'observed_corner_indices':[0,1],'quality':1.,
          'track_id':1,'consistent_frames':3,'paired_frames':3,'observed_spans_px':[]}
    return dict(straight_preview=p,partial_tape=tape,body_origin_px=[300.,300.])


def test_selected_edge_survives_turn_translation_and_pixel_reordering():
    g=GroundScene()
    g.source_changed(('one',405))
    start=at_pose((0.,0.,0.))
    g.observe(start,(0,0,0))
    plan=g.choose(start,1)
    latest=(.30,0.,math.pi/2)
    end=at_pose(latest)
    g.observe(end,latest)
    assert end['ground_slot_id']==plan['slot_id']
    assert plan['corners']==g.slots[plan['slot_id']]
    tape,yaw=g.project_tape(plan,end)
    p=reverse_preview(tape,.67,.49,.49,measured_width_m=.67,straight_margin_m=0.,
                      maneuver=True,heading_choice='yaw:'+str(yaw))
    assert abs(wrap(p['goal_heading_rad']+latest[2]-plan['yaw']))<1e-4
    for measured in p['slot_corners_px']:
        assert min(math.dist(measured,t) for t in end['straight_preview']['slot_corners_px'])<.2
    reordered=at_pose(latest,CORNERS[::-1])
    g.observe(reordered,latest)
    assert reordered['ground_slot_id']==plan['slot_id']
    assert g.choose(reordered,1)['plan_id']==plan['plan_id']


def test_occlusion_different_slot_and_sensor_epoch():
    g=GroundScene()
    g.source_changed(('camera',405))
    f=at_pose((0,0,0));g.observe(f,(0,0,0))
    p=g.choose(f,2)
    lost=at_pose((0,0,0));lost['straight_preview']=None
    g.observe(lost,(0,0,0))
    assert lost['ground_slot_id'] is None and g.plans[p['plan_id']]==p
    other=at_pose((0,0,0),[[x+.67,y] for x,y in CORNERS])
    g.observe(other,(0,0,0))
    assert other['ground_slot_id']!=p['slot_id']
    g.source_changed(('camera',406))
    assert p['plan_id'] not in g.plans and g.epoch!=f['ground_epoch']
    with pytest.raises(ValueError):g.choose(f,2)


def test_wheel_stream_and_wrapped_interpolation():
    def sample(t,x,yaw,stream='one'):
        return dict(fresh=True,stamp=t,x=x,y=0,yaw=yaw,stationary_s=0.,stream=stream)
    g=GroundScene()
    g.wheel(sample(10.,0,math.radians(179)))
    g.wheel(sample(10.2,.20,math.radians(-179)))
    assert g.at(10.1)[0]==pytest.approx(.1)
    assert abs(abs(g.at(10.1)[2])-math.pi)<1e-8
    assert g.at(10.3) is None
    old=g.epoch
    g.wheel(sample(10.5,.20,0,'two'))
    assert old!=g.epoch and not g.at(10.1)


def test_capture_time_and_required_four_sources():
    hdr={'X-Bev-Instance':'a','X-Bev-Sequence':'2','X-Bev-Revision':'405',
         'X-Camera-Frames':'11,21,18,33','X-Camera-Stamps':'10.00,10.03,10.01,10.04'}
    assert camera_packet(hdr,10.085)[-1]==pytest.approx(10.02)
    for change,now in [({'X-Camera-Frames':'0,21,18,33'},10.09),
                       ({'X-Camera-Stamps':'10,10,10.16,10'},10.17),({},10.50)]:
        with pytest.raises(ValueError):camera_packet(dict(hdr,**change),now)


def test_tape_normal_flip_starts_new_track():
    g=PartialTracker()
    tape={'corners_px':[[250,450],[350,450]],'mouth_side':1}
    assert g.update(tape) is None
    initial=g.update(tape)
    other=dict(tape,mouth_side=-1)
    assert g.update(other) is None
    assert g.update(other)['track_id']!=initial['track_id']
