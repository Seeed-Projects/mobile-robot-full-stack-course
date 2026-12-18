import threading
import time

import cv2
import numpy as np

from automatic_parking.partial_slot import PartialTracker
from bay_observation import measure_bay_size, measure_candidate_size, verify_search_pair
from parking_dec07 import slot_search
from slot_occlusion import (OccludedOutlineTrack, fit_occluded_outline, remeasure_occluded_outline,
                            search_idle, short_outline, visible_u)
from tape_reacquire import TapeReacquirer


def scene(left=248, complete=True):
    im=np.full((600,600,3),175,np.uint8)
    right=left+100
    bottom=305 if complete else 238
    sides=[((left,205),(right,205)),((left,205),(left,bottom)),((right,205),(right,bottom))]
    if complete:
        sides.append(((left,bottom),(right,bottom)))
    for a,b in sides:
        cv2.line(im,a,b,(22,22,22),3)
    return im


def wait_for(check):
    until=time.monotonic()+2
    while not check():
        assert time.monotonic()<until
        time.sleep(.005)


def test_full_search_is_a_hint_and_stable_track_stays_on_current_frame():
    mask=np.ones((600,600),np.uint8)
    im=scene()
    stopped=threading.Event()
    worker=TapeReacquirer(stopped)
    thread=threading.Thread(target=worker.run,daemon=True)
    thread.start()
    try:
        assert worker.current(im,mask,None,'a',1,10,.49,.67) is None
        wait_for(lambda: worker.hint is not None)
        proposal=worker.current(im,mask,None,'a',2,10.2,.49,.67)
        assert proposal['observed_corner_indices']==[0,1]
        assert proposal['size_evidence']['consistent'] is True
        track=PartialTracker()
        assert track.update(proposal) is None
        newer=worker.current(im,mask,proposal,'a',3,10.4,.49,.67)
        assert newer['size_evidence']['consistent'] is True
        assert track.update(newer)['paired_frames']==2
        assert worker.job is None and worker.active is None
        assert worker.current(scene(380),mask,newer,'a',4,10.6,.49,.67) is None
        assert track.update(None) is None
        wait_for(lambda:worker.hint is not None)
        found=worker.current(scene(380),mask,None,'a',5,10.8,.49,.67)
        assert found['observed_corner_indices']==[0,1]
        assert found['size_evidence']['consistent'] is True
        assert track.update(found) is None
        assert track.update(worker.current(scene(380),mask,found,'a',6,11,.49,.67))['track_id']==2
    finally:
        stopped.set()
        with worker.changed:worker.changed.notify_all()
        thread.join(1)


def test_a_slow_old_result_can_never_confirm_a_vanished_slot_or_new_source():
    started=threading.Event();release=threading.Event();stopped=threading.Event()
    sentinel={'corners_px':[[250,205],[350,205]],'mouth_side':1,'observed_corner_indices':[0,1]}
    def slow(*args,**kwargs):
        started.set();release.wait(1)
        return sentinel
    worker=TapeReacquirer(stopped,search=slow)
    thread=threading.Thread(target=worker.run,daemon=True);thread.start()
    mask=np.ones((600,600),np.uint8);blank=np.full((600,600,3),174,np.uint8)
    try:
        assert worker.current(scene(),mask,None,'a',1,20,.49,.67) is None
        assert started.wait(.5)
        assert worker.current(blank,mask,None,'a',2,20.15,.49,.67) is None
        release.set();wait_for(lambda:worker.hint is not None)
        assert worker.current(blank,mask,None,'a',3,20.3,.49,.67) is None
        worker.hint=('a',1,20,sentinel)
        assert worker.current(scene(),mask,None,'b',4,20.4,.49,.67) is None
        worker.hint=('b',1,16,sentinel)
        assert worker.current(scene(),mask,None,'b',5,20.5,.49,.67) is None
    finally:
        stopped.set();release.set()
        with worker.changed:worker.changed.notify_all()
        thread.join(1)


def test_visible_u_revalidates_shared_corners_without_carrying_full_dimensions():
    mask=np.ones((600,600),np.uint8)
    from automatic_parking.slot_search import refresh_corner_evidence, search_tape_slots
    image=scene(complete=False)
    incomplete=search_tape_slots(image,mask,expected_width_m=.67)
    assert incomplete["observed_corner_indices"]==[0,1]
    assert incomplete.get("size_evidence") is None

    # Force the top cap so the same original two corners are still directly visible.
    prior=dict(incomplete,size_evidence={"consistent":True,
        "corners_px":[[248,205],[348,205],[348,305],[248,305]]})
    refreshed=refresh_corner_evidence(image,mask,prior,expected_width_m=.67)
    assert refreshed["observed_corner_indices"]==[0,1]
    assert refreshed.get("size_evidence") is None


def test_idle_search_replaces_perpendicular_one_corner_after_two_exposures():
    one = dict(corners_px=[[248,205],[248,305]], mouth_side=-1, observed_corner_indices=[0])
    pair = dict(corners_px=[[248,205],[348,205]], mouth_side=1, observed_corner_indices=[0,1])
    image = scene()
    support = np.ones(image.shape[:2], dtype=bool)
    worker = TapeReacquirer(threading.Event(), verify=lambda image, mask, seed, **kw: seed,
                            prefer=slot_search.prefer_global_slot)
    assert worker.prefer(one, pair) is one
    def probe(seed):
        return verify_search_pair(image, support, seed, (0., 0., 0.), (.49, .49, 0., 0.), .67, .67)
    options = dict(idle_epoch='epoch', verify_pair=probe)
    worker.hint = ('camera', 1, 10., pair)
    assert worker.current(image,support,one,'camera',2,10.2,.49,.67,**options) is one
    assert worker.current(image,support,one,'camera',2,10.2,.49,.67,**options) is one
    assert worker.current(image,support,one,'camera',3,10.4,.49,.67,**options) is pair

    worker.hint = ('camera', 3, 10.4, pair)
    assert worker.current(image,support,one,'camera',4,10.6,.49,.67,**options) is one
    assert worker.current(image,support,one,'new_camera',5,10.8,.49,.67,**options) is one
    assert worker.pending_pair is None


def test_idle_search_can_start_with_a_fresh_pair_and_no_prior():
    pair = dict(corners_px=[[248,205],[348,205]], mouth_side=1, observed_corner_indices=[0,1])
    worker = TapeReacquirer(threading.Event(), verify=lambda image, mask, seed, **kw: seed)
    worker.hint = ('camera',1,10.,pair)
    image = scene()
    support = np.ones(image.shape[:2], dtype=bool)
    assert worker.current(image,support,None,'camera',2,10.2,.49,.67,expected_depth_m=.67,
                          idle_epoch='epoch',verify_pair=lambda candidate: None) is pair


def test_idle_probe_needs_measured_companion_boundary_and_detects_partial_opening():
    image = scene()
    support = np.ones(image.shape[:2], dtype=bool)
    pair = dict(corners_px=[[248,205],[348,205]], mouth_side=1, observed_corner_indices=[0,1])
    def probe():
        return verify_search_pair(image, support, pair, (0., 0., 0.), (.49, .49, 0., 0.), .67, .67)
    assert probe()
    support[275:] = False
    assert probe()
    # Turn the left rail into a short stroke, so the missing side supplies no width.
    image[226:,240:256] = 175
    assert probe() is None


def test_short_entry_fragment_is_drawn_without_counting_as_measured_depth(monkeypatch):
    outline = [(0.,0.),(.62,0.),(.62,.62),(0.,.62)]
    edges = [dict(edge=i,segments=[(outline[i],outline[i+1])]) for i in range(3)]
    edges.append(dict(edge=3,segments=[((0.,.10),(0.,.20))]))
    corners = [dict(index=i,point=outline[i]) for i in (1,2)]
    frame = dict(ground_pose=(0.,0.,0.), body_origin_px=(300.,300.), ground_slot_id='bay',
                 ground_epoch='epoch', calibration_revision=407, seq=1, captured=10.)
    def measure(image, support, plan, frame, dimensions, **options):
        return dict(edges=edges, corners=corners, size_evidence=measure_bay_size(plan,edges,frame),
                    seq=frame['seq'],captured=frame['captured'],epoch=frame['ground_epoch'])
    monkeypatch.setattr('bay_observation._measure_bay',measure)
    size, tape = measure_candidate_size(None,None,frame,(.49,.49,0.,0.),include_tape=True,outline=outline)
    assert tape['opening_edge'] == 3
    assert any(e['edge'] == 3 for e in tape['edges'])
    assert size['width_state'] == 'measured'
    assert size['depth_state'] == 'unavailable'
    assert size['consistent'] is False


def test_visible_u_reprojects_the_same_measured_tape_after_camera_rotation():
    image = scene()
    image[303:309,246:350] = 175
    support = np.ones(image.shape[:2], dtype=bool)
    front = visible_u(image,support,0,.49,.67,.67)
    side = visible_u(np.rot90(image,3),support,1,.49,.67,.67)
    assert front and side
    assert front['observed_corner_indices'] == side['observed_corner_indices'] == [0,1]
    rotated = np.asarray([(599-y,x) for x,y in front['corners_px']])
    assert np.allclose(rotated,side['corners_px'],atol=.01)


def test_idle_search_withholds_conflicting_supported_rectangles(monkeypatch):
    candidates = {
        0: dict(corners_px=[[240,205],[340,205]],mouth_side=1,quality=.9),
        1: dict(corners_px=[[240,205],[240,305]],mouth_side=-1,quality=.8),
    }
    monkeypatch.setattr('slot_occlusion.visible_u',lambda image, support, turns, *args: candidates.get(turns))
    image = scene()
    support = np.ones(image.shape[:2], dtype=bool)
    def search():
        return search_idle(image,support,body_length_m=.49,expected_width_m=.67,expected_depth_m=.67)
    assert search() is candidates[0]
    candidates[1]['corners_px'] = [[70,205],[70,305]]
    assert search() is None


def test_reference_outline_requires_distinct_frames_and_current_source():
    outline=dict(anchors_px=[[350,255],[348,354]], corners_px=[[350,255],[348,354],[248,352],[250,253]])
    track=OccludedOutlineTrack()
    assert track.update(outline,'camera',1,10.) is None
    assert track.update(outline,'camera',1,10.) is None
    assert track.update(outline,'camera',2,10.2) is outline
    assert track.update(outline,'replacement',3,10.4) is None
    assert track.update(None,'replacement',4,10.6) is None
    assert track.update(outline,'replacement',5,10.8) is None


def test_one_mark_near_blind_area_cannot_produce_a_reference_rectangle():
    image = np.full((600,600,3),175,np.uint8)
    support = np.ones(image.shape[:2],dtype=bool)
    support[257:351,248:350] = False
    cv2.line(image,(334,254),(353,254),(22,35,130),3)
    cv2.line(image,(353,254),(353,269),(22,22,22),3)
    assert fit_occluded_outline(image,support,.67,.67) is None
    stale = dict(corners_px=[[353,254],[353,354],[253,354],[253,254]],anchors_px=[[353,254],[353,354]],
                 spans_px=[[[334,254],[353,254]],[[353,254],[353,269]],[[333,354],[354,354]]])
    assert remeasure_occluded_outline(image,support,stale) is None


def short_tape_bay(colors=((24, 24, 24), (24, 24, 24))):
    image = np.full((600, 600, 3), 175, np.uint8)
    support = np.ones(image.shape[:2], dtype=np.uint8)
    support[246:330, 246:355] = 0
    support[330:358, 268:333] = 0
    for x, direction, color in zip((250, 350), (1, -1), colors):
        cv2.line(image, (x, 350), (x + 17 * direction, 350), color, 4)
        cv2.line(image, (x, 350), (x, 331), color, 4)
    return image, support


def test_short_fragments_fit_each_heading_without_a_color_prior():
    for colors in (((24, 24, 24), (24, 24, 24)),
                   ((20, 26, 220), (215, 68, 28)),
                   ((247, 247, 247), (30, 235, 248))):
        image, support = short_tape_bay(colors)
        for angle in range(0, 360, 15):
            transform = cv2.getRotationMatrix2D((300., 300.), angle, 1.)
            rotated = cv2.warpAffine(image, transform, (600, 600), borderValue=(175, 175, 175))
            coverage = cv2.warpAffine(support, transform, (600, 600), flags=cv2.INTER_NEAREST, borderValue=1)
            outline = fit_occluded_outline(rotated, coverage, .67, .67)
            assert outline, (colors, angle)
            expected = np.array([300., 300., 1.]) @ transform.T
            assert np.linalg.norm(np.mean(outline['corners_px'], axis=0) - expected) < 6., (colors, angle)


def test_disconnected_dark_marks_and_missing_tape_do_not_create_a_reference():
    image, support = short_tape_bay()
    assert fit_occluded_outline(image, np.ones_like(support), .67, .67) is None
    image[:] = 175
    cv2.line(image, (235, 350), (364, 350), (24, 24, 24), 4)
    assert fit_occluded_outline(image, support, .67, .67) is None


def test_neighboring_bays_of_equal_support_are_ambiguous():
    image, support = short_tape_bay()

    def shift(raster, dx, border):
        matrix = np.float32([[1, 0, dx], [0, 1, 0]])
        return cv2.warpAffine(raster, matrix, (600, 600), flags=cv2.INTER_NEAREST, borderValue=border)

    two_bays = np.minimum(shift(image, -60, (175, 175, 175)), shift(image, 60, (175, 175, 175)))
    two_masks = np.minimum(shift(support, -60, 1), shift(support, 60, 1))
    assert short_outline(two_bays, two_masks, .67, .67) == (None, True)
    assert short_outline(image, support, .51, .51) == (None, False)


def test_current_pair_builds_a_reference_and_a_conflict_clears_it(monkeypatch):
    image, support = short_tape_bay()
    pair = dict(corners_px=[[250,350],[350,350]], mouth_side=-1, observed_corner_indices=[0,1],
                observed_spans_px=[[[250,350],[267,350]], [[350,350],[350,331]]])
    tracker = OccludedOutlineTrack()
    assert tracker.locate(image, support, .67, .67, 'camera', 9, 10., pair) is None
    assert tracker.locate(image, support, .67, .67, 'camera', 8, 10.05, pair) is None
    result = tracker.locate(image, support, .67, .67, 'camera', 10, 10.1, pair)
    # Both short Ls are remeasured from the current exposure, not copied from the seed.
    assert np.allclose(result['anchors_px'], pair['corners_px'], atol=2)
    assert len(result['spans_px']) == 4
    for segment in result['spans_px']:
        for x,y in segment:
            assert support[round(y),round(x)] and image[round(y),round(x),0] < 100
    # A second candidate must also be supported by visible pixels to conflict.
    image[:,395:510] = image[:,245:360]
    support[:,395:510] = support[:,245:360]
    other = dict(pair, corners_px=[[400,350],[500,350]])
    monkeypatch.setattr('slot_occlusion.refresh_tape', lambda *args, **kwargs: other)
    pair['reference_alternatives'] = [other]
    assert tracker.locate(image, support, .67, .67, 'camera', 11, 10.2, pair) is None
    assert tracker.conflicted
