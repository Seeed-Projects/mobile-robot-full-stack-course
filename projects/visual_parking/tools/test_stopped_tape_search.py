"""Search seeds from a stopped, selected slot never count as a current observation."""
from threading import Event
import numpy as np
from tape_reacquire import TapeReacquirer, stopped_search_window, window_support

def test_focus_only_for_current_paused_visual_task_and_current_wheel_stream():
    plan=dict(plan_id='p',corners=[[.2,.2],[.2,-.2],[-.2,-.2],[-.2,.2]])
    task=dict(plan_id='p',stream='w',vision_hold=True,mode='vision_supervised',ground_epoch='e')
    f=dict(captured=1.,ground_epoch='e',wheel_stream='w',ground_pose=[0.,0.,0.],body_origin_px=[300,300])
    win=stopped_search_window(f,plan,task,'paused',1.2)
    assert win[0]=='p' and win[1]<270 and win[3]>330
    support=np.ones((600,600),bool);support[300,300]=False
    mask=window_support(support,win)
    assert mask[290,290] and not mask[300,300] and not mask[90,90]
    for t,phase,stamp in [(task,'reverse',1.2),(task,'paused',2.),(dict(task,stream='v'),'paused',1.2),
                          (dict(task,plan_id='q'),'paused',1.2),(dict(task,mode='autonomous'),'paused',1.2)]:
        assert stopped_search_window(f,plan,t,phase,stamp) is None
    f['observations']={'p':dict(source='reacquired',corners=[0,1])}
    assert stopped_search_window(f,plan,task,'paused',1.2) is None

def test_two_local_corners_do_not_suppress_search_during_selected_slot_hold():
    m=np.ones((80,80),bool);m[44,44]=False
    old=dict(observed_corner_indices=[0,1],corners_px=[[5,5],[14,5]])
    found=dict(observed_corner_indices=[0,1],corners_px=[[35,35],[50,35]])
    seen=[]
    def verify(image,mask,prior,**kwargs):
        if prior is found:
            seen.append(image)
            assert mask[35,35] and not mask[44,44] and not mask[2,2]
        return prior if image!='covered' or prior is old else None
    worker=TapeReacquirer(Event(),verify=verify)
    win=('locked',23,23,61,61)
    send=lambda image,seq,stamp,w=win:worker.current(image,m,old,'camera',seq,stamp,.49,.67,search_window=w)
    assert send('original',1,10) is old
    key,_,_,_,mask,*_=worker.job
    assert key==('camera','locked') and not mask[2,2] and not mask[44,44]
    for changed in [('other-camera','locked'),('camera','other-lock')]:
        worker.hint=(changed,1,10.,found)
        assert send('covered',2,10.2) is old
    assert not seen
    worker.hint=(key,1,10.,found)
    assert send('covered',2,10.2) is old and seen==['covered']
    worker.hint=(key,1,10.,found)
    assert send('restored',3,10.4) is found and seen[-1]=='restored'
    worker.hint=(key,1,10.,found)
    assert send('expired',20,14.) is old
    assert window_support(m,('a',150,150,200,200)).sum()==0
