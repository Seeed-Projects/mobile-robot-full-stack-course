import cv2
import numpy as np

from automatic_parking.partial_slot import PartialTracker, identify_front_tape, reverse_preview


def scene(shift=0,broken=True,no_right=False,tape_thickness=3):
    # OpenCV LINE_8 thickness 3 gives a five-pixel stripe on a straight band.
    im=np.full((600,600,3),162,np.uint8)
    for v in range(177,295,18):
        cv2.line(im,(185,v),(414,v+15),(153,153,153),1)
    corners=np.array([[251+shift,225],[345+shift,222]],np.int32)
    cv2.line(im,tuple(corners[0]),tuple(corners[1]),(27,27,27),tape_thickness)
    cv2.line(im,tuple(corners[0]),(252+shift,258),(31,31,31),tape_thickness)
    if not no_right:
        cv2.line(im,tuple(corners[1]),(348+shift,264),(35,35,35),tape_thickness)
    support=np.ones((600,600),np.uint8)
    if broken:
        cv2.fillConvexPoly(support,np.int32([[282+shift,223],[309+shift,218],
                                           [340+shift,265],[295+shift,280]]),0)
        im[support==0]=24
    return im,support,corners


def test_jetson_geometry_with_a_masked_cap_gap():
    im,support,expected=scene()
    target=identify_front_tape(im,support)
    assert target is not None
    np.testing.assert_allclose(target["corners_px"],expected,atol=7)
    for start,end in target["observed_spans_px"]:
        assert support[round(start[1]),round(start[0])] and support[round(end[1]),round(end[0])]


def test_lateral_shift_follows_lines_instead_of_fixed_roi():
    a=identify_front_tape(*scene()[:2])
    b=identify_front_tape(*scene(26)[:2])
    np.testing.assert_allclose(np.array(b["corners_px"])-a["corners_px"],[[26,0],[26,0]],atol=7)


def test_three_pixel_floor_marks_do_not_support_front_bay():
    im,support,_=scene(tape_thickness=2)
    assert identify_front_tape(im,support) is None


def test_incomplete_pair_is_rejected():
    im,support,_=scene(no_right=True)
    assert identify_front_tape(im,support) is None


def test_simulation_uses_depth_and_clears_on_detection_loss():
    im,support,_=scene()
    candidate=identify_front_tape(im,support)
    tracker=PartialTracker()
    assert tracker.update(candidate) is None
    current=tracker.update(candidate)
    assert current is not None
    path=reverse_preview(current,.78,.49,.49)
    long=reverse_preview(current,.92,.49,.49)
    assert path["mode"]=="simulation_only" and not path["calibrated_metric"]
    assert len(path["poses"])>10 and path["status"]=="ready"
    assert path["poses"][0]["center_px"] == [300.,300.]
    assert path["poses"][0]["heading_rad"] == 0.
    assert "align" in {point["phase"] for point in path["poses"]}
    assert path["poses"][-1]["phase"] == "reverse"
    assert long["poses"][0]["center_px"] == [300.,300.]
    assert long["prepark_center_px"][1]>path["prepark_center_px"][1]+15
    assert tracker.update(None) is None
    assert tracker.update(candidate) is None
