import pytest

from reference_target import ReferenceTarget, to_ground, to_image


OUTLINE = [[350,250],[348,350],[248,348],[250,248]]
ORIGIN = (300.,300.)


def frame(stamp, *, epoch='camera', pose=None, outline=None, slot=None):
    return dict(ground_epoch=epoch,captured=stamp,ground_pose=pose,body_origin_px=ORIGIN,
                ground_slot_id=slot,occluded_outline=dict(corners_px=outline) if outline else None)


def test_occluded_reference_follows_confirmed_slot_when_the_same_box_reappears():
    target = ReferenceTarget()
    seen = target.observe(frame(1.,outline=OUTLINE),None)
    assert seen['state']=='reference' and seen['edge_map'] is None
    held = target.observe(frame(1.4),None)
    assert held['id']==seen['id'] and held['state']=='held' and held['slot_id'] is None
    pose = (0.1,0.2,1.)
    reordered = OUTLINE[2:]+OUTLINE[:2]
    fresh = target.observe(frame(1.48,pose=pose,slot='measured'),to_ground(reordered,pose,ORIGIN))
    assert fresh['id']==seen['id'] and fresh['edge_map']==[2,3,0,1]
    assert fresh['slot_id']=='measured' and fresh['state']=='observed'


@pytest.mark.parametrize('stamp,epoch,move',[(1.81,'camera',0),(1.2,'other',0),(1.2,'camera',45)])
def test_ambiguous_or_discontinuous_outline_never_inherits_existing_identity(stamp,epoch,move):
    target = ReferenceTarget()
    first = target.observe(frame(1.,outline=OUTLINE),None)
    new = target.observe(frame(stamp,epoch=epoch,outline=[[x+move,y] for x,y in OUTLINE]),None)
    assert new['id']!=first['id']


def test_current_pose_reprojects_known_world_target_during_short_loss():
    target = ReferenceTarget()
    pose = (0.,0.,0.)
    world = to_ground(OUTLINE,pose,ORIGIN)
    first = target.observe(frame(1.,pose=pose,slot='bay'),world)
    moved = (0.1,0.,.1)
    held = target.observe(frame(1.21,pose=moved),None)
    assert held['id']==first['id'] and held['corners_px']==to_image(world,moved,ORIGIN)
    assert held['state']=='held' and held['edge_map'] is None
    assert target.observe(frame(1.9,pose=moved),None) is None


def test_duplicate_and_out_of_order_inputs_cannot_refresh_reference():
    target = ReferenceTarget()
    first = target.observe(dict(frame(10., outline=OUTLINE), source_seq=40), None)
    assert target.observe(dict(frame(10.4, outline=OUTLINE), source_seq=40), None) is None
    assert target.observe(dict(frame(10.3, outline=OUTLINE), source_seq=39), None) is None
    held = target.observe(dict(frame(10.5), source_seq=41), None)
    assert held['id'] == first['id']
    assert held['seen_age_s'] == .5
    assert target.observe(dict(frame(10.81), source_seq=42), None) is None
