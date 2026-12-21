"""Recover a front-facing U-shaped tape test target from a BEV preview."""
import math

import cv2
import numpy as np

from .black_tape import dark_band_profile, intersect_lines
from .parking_math import Slot, rectangular_samples, wrap
from .pose_plan import plan_relative_pose, plan_straight_reverse


def red_tape_mask(image):
    """Bilateral red colour distinguishes a worn red band from a dark wire."""
    blue,green,red=cv2.split(image)
    chroma=cv2.subtract(red,np.maximum(blue,green))
    return np.uint8((red>=68)&(chroma>=34))


def tape_sample_tracks(first, last):
    """Build the original float32 centre samples and transverse offsets."""
    first,last=np.asarray(first,dtype=np.float32),np.asarray(last,dtype=np.float32)
    vector = last-first
    length = float(np.linalg.norm(vector))
    direction = vector/length
    normal = np.array([-direction[1],direction[0]],np.float32)
    count = max(10, int(length/2)+1)
    centers = np.linspace(first,last,count,dtype=np.float32)
    tracks = centers[None,:,:]+np.arange(-8,9,dtype=np.float32)[:,None,None]*normal
    return centers, tracks


def tape_evidence_batch(gray, valid, segments, *, shifts=(-2,-1,0,1,2), red_tape=None):
    """Remap and test equal-length sampling grids together, in input order."""
    groups={}
    output=[]
    for index,(first,last) in enumerate(segments):
        centers,tracks=tape_sample_tracks(first,last)
        groups.setdefault(len(centers),[]).append((index,centers,tracks))
        output.append(None)
    mid=8+np.asarray(shifts,dtype=np.intp)
    window=mid[None,:]+np.arange(-5,6,dtype=np.intp)[:,None]
    for count,group in groups.items():
        # OpenCV internally stores remap dimensions in signed 16-bit values.
        for offset in range(0,len(group),1024):
            batch=group[offset:offset+1024]
            samples=np.concatenate([tracks for _,_,tracks in batch],axis=0)
            xs,ys=samples[:,:,0],samples[:,:,1]

            def remap(plane,interpolation):
                return cv2.remap(plane,xs,ys,interpolation,borderMode=cv2.BORDER_CONSTANT).reshape(
                    len(batch),17,count).transpose(1,0,2)

            values=remap(gray,cv2.INTER_LINEAR)
            mask=remap(valid,cv2.INTER_NEAREST)>0
            if len(mid)==1:
                hits=dark_band_profile(values,mask,mid[0],5,13,.17)[None,...]
            else:
                hits=dark_band_profile(values[window],mask[window],5,5,13,.17)
            if red_tape is not None:
                red=(remap(red_tape,cv2.INTER_NEAREST)>0)&mask
                hits |= red[mid]&(red[mid-1]|red[mid+1]) & mask[mid-4] & mask[mid+4] & ~red[mid-4] & ~red[mid+4]
            hits=hits.any(axis=0)
            visible=mask[8]|hits
            for row,(index,centers,_) in enumerate(batch):
                output[index]=(centers,hits[row],visible[row])
    return output


def tape_evidence(gray, valid, first, last, *, shifts=(-2,-1,0,1,2), red_tape=None):
    """Sample dark tape flanked by lighter ground; retain unobserved gaps."""
    return tape_evidence_batch(gray,valid,((first,last),),shifts=shifts,red_tape=red_tape)[0]


def supported_spans(centers,hits):
    """Keep contiguous pieces; an occlusion is never drawn as measured tape."""
    edges=np.flatnonzero(np.diff(np.r_[False,hits,False].astype(np.int8)))
    return [np.stack((centers[a],centers[b-1])).astype(float).round(1).tolist()
            for a,b in zip(edges[::2],edges[1::2]) if b-a>=3]


def identify_front_tape(image,support,view_m=4.0,body_length_m=.49,front_hint_m=.30):
    if image.ndim!=3 or image.shape[2]!=3 or image.shape[:2]!=support.shape:
        raise ValueError("Expected aligned color image and coverage mask")
    n,m=support.shape
    if n!=m or n<200 or view_m<=0:
        raise ValueError("Expected a square BEV raster")
    ppm=n/view_m
    center=np.array([n/2,n/2])
    expected_y=center[1]-(body_length_m/2+front_hint_m)*ppm
    x0,x1=max(0,int(n/2-.85*ppm)),min(n,int(n/2+.85*ppm)+1)
    y0,y1=max(0,int(expected_y-.38*ppm)),min(n,int(expected_y+.47*ppm)+1)
    gray_org=cv2.cvtColor(image,cv2.COLOR_BGR2GRAY)
    gray=gray_org.astype(np.float32)
    local=cv2.morphologyEx(gray_org,cv2.MORPH_CLOSE,
                           cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(11,11))).astype(np.float32)
    valid=np.uint8(support!=0)*255
    red=red_tape_mask(image)
    threshold=(valid>0)&(((gray<157)&(local-gray>np.maximum(10,.13*local)))|red.astype(bool))
    stripes=np.uint8(threshold[y0:y1,x0:x1])*255
    if not stripes.size:
        return None
    hough=cv2.HoughLinesP(stripes,1,math.pi/360,13,minLineLength=13,maxLineGap=22)
    if hough is None:
        return None
    raw=hough.reshape(-1,4).reshape(-1,2,2).astype(float)+[x0,y0]
    rays=[]
    for a,b in raw:
        length=float(np.linalg.norm(b-a))
        if length>0:
            rays.append((a,b,(b-a)/length,length))
    caps=[r for r in rays if abs(r[2][1])<.30 and abs((r[0][1]+r[1][1])/2-expected_y)<.29*ppm]
    caps.sort(key=lambda r:abs((r[0][1]+r[1][1])/2-expected_y)-.20*r[3])
    rails=[r for r in rays if abs(r[2][0])<.45]
    rails.sort(key=lambda r:-r[3])
    hypotheses=[]
    for c,d,heading,_ in caps[:18]:
        horizontal=heading if heading[0]>0 else -heading
        rail_options=[]
        for r,s,axis,_ in rails[:30]:
            down=axis if axis[1]>0 else -axis
            if abs(down@horizontal)>.40:
                continue
            corner=intersect_lines((c,horizontal),(r,down))
            if corner is None:
                continue
            a,b=sorted(((r-corner)@down,(s-corner)@down))
            if b<.11*ppm or a>.09*ppm or a<-.10*ppm:
                continue
            end=corner+down*min(b,.47*ppm)
            rail_options.append((corner,end,down))
        for i,left in enumerate(rail_options):
            for right in rail_options[i+1:]:
                a,b=sorted((left,right),key=lambda x:x[0][0])
                width=float((b[0]-a[0])@horizontal)
                mid=(a[0]+b[0])/2
                if not .32*ppm<=width<=1.21*ppm or abs(mid[0]-center[0])>.40*ppm:
                    continue
                if a[2]@b[2]<.93:
                    continue
                bounds=sorted(((c-a[0])@horizontal,(d-a[0])@horizontal))
                overlap=max(0.,min(width,bounds[1])-max(0.,bounds[0]))
                if overlap<min(width*.22,.18*ppm):
                    continue
                key=np.r_[a[0],b[0]]
                priority=(abs(mid[1]-expected_y)+.22*abs(mid[0]-center[0])
                          -.12*overlap-.10*(np.linalg.norm(a[1]-a[0])+np.linalg.norm(b[1]-b[0])))
                hypotheses.append((priority,key,a,b))
    hypotheses.sort(key=lambda h:h[0])
    proposals=[]
    considered=[]
    for priority,key,left,right in hypotheses:
        if any(np.linalg.norm(key-previous)<4.5 for previous in considered):
            continue
        if len(considered)>=32:
            break
        considered.append(key)
        # Exclude the innermost few intersection pixels from the flanking samples.
        a,b=left[0],right[0]
        section=a+(b-a)*.055,b+(a-b)*.055
        samples,hits,visible=tape_evidence(gray,valid,*section,red_tape=red)
        q=max(4,len(hits)//4)
        if (hits.sum()<.46*len(hits) or hits.sum()<.64*visible.sum()
                or min(hits[:q].sum(),hits[-q:].sum())<.48*q):
            continue
        spans=supported_spans(samples,hits)
        sides=[]
        for corner,end,_ in (left,right):
            pts,side_hits,side_visible=tape_evidence(gray,valid,corner+.10*(end-corner),end,red_tape=red)
            if (side_hits.sum()<max(5,.47*len(side_hits)) or side_hits.sum()<.59*side_visible.sum()
                    or not np.any(side_hits[:max(3,len(side_hits)//3)])):
                break
            sides.append(float(side_hits.sum()/max(1,side_visible.sum())))
            spans.extend(supported_spans(pts,side_hits))
        if len(sides)!=2:
            continue
        quality=float(np.mean([hits.sum()/max(1,visible.sum()),*sides]))
        proposals.append((quality-.004*max(0.,priority), a,b,spans,quality))
    if not proposals:
        return None
    _,a,b,spans,quality=max(proposals,key=lambda item:item[0])
    return {
        "corners_px":np.stack((a,b)).round(1).tolist(),
        "observed_spans_px":spans,
        "quality":round(quality,3),
        "source":"front_black_u",
    }


class PartialTracker:
    """Require repeat evidence, and discard the overlay on the first miss."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.corners=None
        self.hits=0
        self.mouth_side=None
        self.paired_frames=0
        self.track_id=None
        self.serial=getattr(self,"serial",0)

    def update(self, candidate):
        if not candidate:
            self.reset()
            return None
        paired=len(candidate.get("observed_corner_indices",[0,1]))==2
        fresh=np.asarray(candidate["corners_px"],dtype=float)
        if self.mouth_side != candidate.get("mouth_side",1) or self.corners is None or np.max(np.linalg.norm(fresh-self.corners,axis=1))>13:
            self.mouth_side=candidate.get("mouth_side",1)
            self.corners=fresh
            self.hits=1
            self.paired_frames=int(paired)
            self.serial+=1
            self.track_id=self.serial
            return None
        self.corners=.58*self.corners+.42*fresh
        self.hits+=1
        self.paired_frames=self.paired_frames+1 if paired else 0
        return dict(candidate,corners_px=self.corners.round(1).tolist(),
                    consistent_frames=self.hits,paired_frames=self.paired_frames,track_id=self.track_id)


PARKING_HEADINGS = {'auto': None, 'up': 0., 'down': math.pi,
                    'left': math.pi/2, 'right': -math.pi/2}


def parse_parking_heading(choice, *, allow_pick=False):
    if isinstance(choice,str):
        if choice in PARKING_HEADINGS:
            return PARKING_HEADINGS[choice]
        if choice=='pick' and allow_pick:
            return None
        if choice.startswith('yaw:') and len(choice)<=32:
            value=float(choice[4:])
            if math.isfinite(value) and -math.pi<=value<=math.pi:
                return value
    raise ValueError('无效车头方向')


def slot_at_heading(slot, target_heading):
    """Choose an opening on the same four corners for the desired parked heading."""
    if target_heading is None:
        return slot
    corners = np.asarray(slot.corners)
    candidates = []
    for i in range(4):
        a,b,c,d = corners[(np.arange(4)+i)%4]
        candidates.append(Slot(tuple((a+d)/2),tuple((b+c)/2),float(np.linalg.norm(d-a))))
    return min(candidates,key=lambda candidate:abs(wrap(candidate.yaw+math.pi-target_heading)))


def reverse_preview(candidate,depth_m,body_length_m,body_width_m,pixels=600,view_m=4.,
                    current_pose=(0.,0.,0.),measured_width_m=None,straight_margin_m=None,
                    origin_px=None,vision_radius_m=None,maneuver=False,heading_choice="auto",geometry_only=False, docking_goal=None, center_heading_limit=.065):
    """Preview from the actual body frame in the matched BEV image."""
    ppm=pixels/view_m
    u,v=origin_px if origin_px is not None else (pixels/2,pixels/2)
    a,b=np.asarray(candidate["corners_px"],dtype=float)
    detected_corners = a,b
    edge=b-a
    width_px=float(np.linalg.norm(edge))
    observed=candidate.get("observed_corner_indices",[0,1])
    observed_width=width_px/ppm if len(observed)==2 else None
    if measured_width_m is not None:
        edge *= measured_width_m*ppm/width_px
        width_px=measured_width_m*ppm
        if observed==[0]:
            b=a+edge
        elif observed==[1]:
            a=b-edge
        else:
            midpoint=(a+b)/2
            a,b=midpoint-edge/2,midpoint+edge/2
    toward_open=np.array([-edge[1],edge[0]])/width_px*candidate.get("mouth_side",1)
    entrance=(a+b)/2+toward_open*depth_m*ppm
    end=(a+b)/2

    def ground(p):
        return ((v-p[1])/ppm,(u-p[0])/ppm)

    def screen(p):
        return [round(float(u-p[1]*ppm),1),round(float(v-p[0]*ppm),1)]

    slot=slot_at_heading(Slot(ground(entrance),ground(end),width_px/ppm),parse_parking_heading(heading_choice))
    goal_heading=wrap(slot.yaw+math.pi)
    if geometry_only:
        status,route,staging='select_heading',[],None
    elif straight_margin_m is None:
        status,route,staging=plan_relative_pose(slot,current_pose,body_length_m,body_width_m)
    else:
        status,route,staging=plan_straight_reverse(slot,current_pose,body_length_m,body_width_m,straight_margin_m,
                                                   center_goal=maneuver,docking_goal=docking_goal,
                                                   center_heading_limit=center_heading_limit)
        orientation_change=(status=='already_in_slot' and heading_choice!='auto'
                            and abs(wrap(goal_heading-current_pose[2]))>.10)
        if maneuver and (orientation_change or status not in ('ready','already_in_slot','insufficient_width_or_depth')):
            status,route,staging=plan_relative_pose(slot,current_pose,body_length_m,body_width_m,
                                                  margin=.01,local_radius=math.inf if vision_radius_m is None else vision_radius_m,
                                                  center_approach=True,docking_goal=docking_goal)
    if vision_radius_m is not None:
        cx,cy,_ = current_pose
        outside = any(math.dist(ground(detected_corners[index]),(cx,cy))>vision_radius_m for index in observed)
        if not outside:
            for x,y,yaw,_ in route:
                outline=rectangular_samples((x,y),yaw,body_length_m,body_width_m,max(body_length_m,body_width_m))
                if np.max(np.linalg.norm(outline-[cx,cy],axis=1))>vision_radius_m:
                    outside=True
                    break
        if outside:
            status,route,staging='vision_region_outside',[],None
    segments=[list(p) for i,p in enumerate(route) if i and
              (i+1==len(route) or p[3]!=route[i+1][3])]
    poses=[]
    elapsed=0.
    reverse_distance=0.
    last=route[0] if route else None
    for x,y,yaw,phase in route:
        travel=math.hypot(x-last[0],y-last[1])
        elapsed+=travel/.27 + abs(wrap(yaw-last[2]))/1.15
        if phase=="reverse":
            reverse_distance+=travel
        poses.append({"center_px":screen((x,y)),"heading_rad":round(yaw,5),
                      "phase":phase,"t_s":round(elapsed,3)})
        last=(x,y,yaw,phase)
    return {
        "mode":"simulation_only",
        "calibrated_metric":False,
        "back_corners_px":candidate["corners_px"],
        "observed_corner_indices":observed,
        "width_from_bev_m":round(observed_width,3) if observed_width is not None else None,
        "width_measured_m":measured_width_m,
        "observed_spans_px":candidate["observed_spans_px"],
        "slot_corners_px":[screen(x) for x in slot.corners],
        "poses":poses,
        "heading_choice":heading_choice,
        "goal_heading_rad":round(goal_heading,5),
        "segments":segments,
        "duration_ms":round(elapsed*1000),
        "current_pose":{"frame_id":"base_footprint","center_px":screen(current_pose),
                        "pose_xyyaw":list(current_pose),"heading_rad":round(current_pose[2],5),
                        "source":"bev_vehicle_origin"},
        "prepark_center_px":screen(staging) if staging else None,
        "candidate_source":candidate.get("source"),
        "candidate_count":candidate.get("candidate_count",1),
        "entry_heading_error_deg":round(math.degrees(wrap(slot.yaw+math.pi-current_pose[2])),1),
        "reverse_distance_m":round(reverse_distance,3) if route else None,
        "scene_clearance":"unverified",
        "width_nominal_m":round(slot.width,3),
        "depth_assumed_m":round(depth_m,2),
        "body_length_px":round(body_length_m*ppm,1),
        "body_width_px":round(body_width_m*ppm,1),
        "quality":candidate["quality"],
        "consistent_frames":candidate["consistent_frames"],
        "track_id":candidate["track_id"],
        "status":status,
    }
