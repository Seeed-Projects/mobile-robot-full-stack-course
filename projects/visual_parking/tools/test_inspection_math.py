import math

import cv2
import numpy as np

from inspection_math import calibration_status, floor_candidates, floor_plane, line_segments, replay_survey
from audit_local_alignment import audit_measurements
from parking_overlay import overlay_points
from automatic_parking.ray_evidence import RayEvidenceGrid


def test_replay_leaves_side_out():
    centers = {"front": (1., 0.), "rear": (-1., 0.), "left": (0., 1.), "right": (0., -1.)}
    a = .08
    r = np.array([[math.cos(a),math.sin(a)],[-math.sin(a),math.cos(a)]])
    checks = {}
    for side,center in centers.items():
        world = np.array([(x,y) for x in (0,.14,.27) for y in (0,.17,.23)]) + center
        source = ((world - [.02,-.03]) @ r.T)/.98
        checks[side] = {"independent":True,"survey_confirmed":True,
                        "expected":world.tolist(),"projected":{"cam":source.tolist()}}
    replay = replay_survey(checks)
    assert len(replay["sides"]) == 4 and not replay["used_for_projection"]
    assert all(s["replay_p95_mm"] == 0 and s["raw_p95_mm"] > 15 for s in replay["sides"])
    checks["front"]["independent"] = False
    assert replay_survey(checks) is None


def test_floor_known_height():
    rng=np.random.default_rng(4)
    x,y=rng.uniform(-2,2,size=(2,2100))
    z = -.265+.018*x+rng.normal(0,.004,size=len(x))
    plane = floor_plane(np.column_stack((x,y,z)))
    assert plane["usable"] and plane["agrees_with_reference_height"]
    assert abs(plane["height_z_m"]-.265) < .008 and not plane["mount_verified"]
    assert not floor_plane([])["usable"]


def test_floor_reports_height_constrained_candidate_separately():
    rng=np.random.default_rng(23)
    flat=rng.uniform(-1.5,1.5,(3600,2))
    high=np.column_stack((flat,rng.normal(-.10,.002,len(flat))))
    floor=np.column_stack((flat[:1500],rng.normal(-.28,.002,1500)))
    result=floor_candidates(np.vstack((high,floor)),(.245,.165,.28))
    assert abs(result['height_z_m']-.10)<.015
    candidate=result['mount_height_candidate']
    assert abs(candidate['height_z_m']-.28)<.015 and not candidate['mount_verified']


def test_live_edge_detector_excludes_unsupported_pixels():
    image=np.zeros((300,300,3),np.uint8)
    cv2.line(image,(60,40),(60,220),(250,250,250),5)
    valid=np.ones((300,300),dtype=bool)
    assert max(line[4] for line in line_segments(image,valid))>=130
    assert line_segments(image,~valid)==[]


def test_status_reports_gating():
    data=calibration_status({"accepted":False,"revision":405,"unobserved":50.46})
    assert data["accepted"] is False and data["unobserved_pct"]==50.46
    assert [s["side"] for s in data["sides"]]==["front","right","rear","left"]


def test_height_cutoff_only_uses_points_at_or_below_one_metre():
    projected=np.array([[300,300,1.01],[300,300,1.],[300,300,.25]])
    corners=[[250,250],[350,250],[350,350],[250,350]]
    result=overlay_points(projected,corners,(10,10,10,10))
    assert result['counts']['raised']==2
    assert all(point[2]<=1 for point in result['dots'])


def test_rays_can_clear_a_cell_without_a_ground_hit_but_not_behind_a_hit():
    origin=(.245,.165,.28)
    dims=(.49,.49,.26)
    floor_near=(.75,.165,.018)
    floor_far=(1.1,.165,.020)
    target=[(.60,.165)]
    points=[floor_near,floor_far,(.60,.165,1.01)]
    grid=RayEvidenceGrid(points,origin,dims)
    result=grid.evaluate(target)
    assert result['state']=='free' and result['ground_hits']==0
    assert grid.evaluate([(1.4,.165)])['state']=='unknown'
    assert grid.evaluate([(0,0),*target],dims,(0,0,0))['already_under_vehicle']==1
    assert RayEvidenceGrid([floor_near],origin,dims).evaluate(target)['state']=='unknown'
    assert RayEvidenceGrid([*points,(.60,.165,.10)],origin,dims).evaluate(target)['state']=='occupied'


def test_local_alignment_requires_held_out_points_and_real_pair_for_pair_pass():
    known=np.array([[.3,-.4],[1.1,-.4],[1.1,.4],[.3,.4],[.55,0],[.8,.16]])
    rows=[]
    for k,(x,y) in enumerate(known):
        a,b=(x-.04)/1.08,(y+.03)/1.08
        rows.append({'id':str(k),'body_xy_m':[x,y],'bev_uv_px':[300-b*150,300-a*150]})
    record={'bev_revision':405,'fit':rows[:4],'check':rows[4:]}
    result=audit_measurements(record)
    assert result['bev']['passes_local_gate'] and result['lidar'] is None
    assert not result['pair_passes_local_gate'] and not result['motion_authorized']
    for row,(x,y) in zip(rows,known):row['lidar_xy_m']=[x-.02,y+.015]
    assert audit_measurements(record)['pair_passes_local_gate']
    rows[-1]['lidar_xy_m'][0]+=.042
    report=audit_measurements(record)
    assert not report['pair_passes_local_gate'] and report['lidar']['held_out_max_m']>.04
