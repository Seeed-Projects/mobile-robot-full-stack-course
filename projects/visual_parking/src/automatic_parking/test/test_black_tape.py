import cv2
import numpy as np

from automatic_parking.black_tape import detect_black_tape


def test_closed_dark_tape():
    im=np.full((420,420,3),208,np.uint8)
    polygon=np.int32([[90,116],[251,75],[288,224],[125,266]])
    cv2.polylines(im,[polygon],True,(27,27,27),7)
    support=np.ones(im.shape[:2],dtype=bool)
    lines,frames=detect_black_tape(im,support)
    assert lines and len(frames)==1
    assert frames[0]["source"]=="black_tape" and frames[0]["quality"]>=.74
    assert np.linalg.norm(np.mean(frames[0]["corners_px"],axis=0)-polygon.mean(axis=0))<8


def test_wide_dark_object_and_invalid_mask():
    im=np.full((420,420,3),210,np.uint8)
    cv2.rectangle(im,(91,112),(290,282),(32,32,32),-1)
    assert detect_black_tape(im,np.ones(im.shape[:2],bool))[1]==[]
    cv2.rectangle(im,(45,50),(286,300),(22,22,22),6)
    assert detect_black_tape(im,np.zeros(im.shape[:2],bool))==([],[])


def test_open_tape_reports_no_closed_frame():
    im=np.full((420,420,3),214,np.uint8)
    cv2.polylines(im,[np.int32([[98,64],[98,272],[282,272],[282,64]])],False,(33,33,33),6)
    lines,frames=detect_black_tape(im,np.ones(im.shape[:2],bool))
    assert lines and not frames


def test_four_dark_edges_with_a_stitch_gap():
    im=np.full((420,420,3),168,np.uint8)
    points=np.int32([[105,81],[285,81],[285,273],[105,273]])
    cv2.polylines(im,[points],True,(30,30,30),6)
    cv2.rectangle(im,(188,74),(199,87),(168,168,168),-1)
    lines,frames=detect_black_tape(im,np.ones(im.shape[:2],bool))
    assert len(lines)>=4 and len(frames)==1
