"""Find taped bay corners and recover a single marked corner under occlusion."""
import itertools
import math

import cv2
import numpy as np

from .black_tape import intersect_lines
from .partial_slot import identify_front_tape, red_tape_mask, supported_spans, tape_evidence, tape_evidence_batch


# The registered 0.67m dimension lacks a surveyed edge convention.
# The archived BEV fits of the same marked bay are shorter on one axis.
BAY_AXIS_MIN_RATIO = .85
BAY_AXIS_MAX_RATIO = 1.075
BAY_MAX_AXIS_DIFFERENCE = .09


def fit_measured_tape(gray, valid, red, a, b):
    """Refit a rough segment using direct transverse-band evidence along it."""
    delta = b-a
    length = float(np.linalg.norm(delta))
    if length < 30:
        return None
    direction = delta/length
    normal = np.array([-direction[1], direction[0]])
    start, end = a+.08*delta, b-.08*delta
    offsets=np.arange(-6.,7.)
    shifts=offsets[:,None]*normal
    samples=tape_evidence_batch(gray,valid,zip(start+shifts,end+shifts),shifts=(0,),red_tape=red)
    profiles=np.asarray([hits for _,hits,_ in samples])
    observed=np.flatnonzero(profiles.any(axis=0))
    sample_count=profiles.shape[1]
    if (len(observed)<.52*sample_count
            or observed[0]>=.24*sample_count or observed[-1]<.76*sample_count):
        return None
    centres=np.array([np.median(offsets[profiles[:,i]]) for i in observed])
    along=np.linspace(0.,1.,sample_count)[observed]
    samples=start+along[:,None]*(end-start)+centres[:,None]*normal
    ux,uy,x,y=cv2.fitLine(samples.astype(np.float32),cv2.DIST_HUBER,0,.01,.01).ravel()
    axis=np.array([float(ux),float(uy)])
    if abs(axis@direction)<.98:
        return None
    return (np.array([float(x),float(y)]),axis), float(len(observed)*.84*length/sample_count)


def verify_slot_size(gray, valid, red, rough_corners, expected_width_m, expected_depth_m):
    """Measure all four visible edges before assigning the registered bay size."""
    rough = np.asarray(rough_corners,dtype=float)
    ppm = gray.shape[0]/4
    fitted = [fit_measured_tape(gray,valid,red,rough[i],rough[(i+1)%4]) for i in range(4)]
    if any(result is None for result in fitted):
        return None
    lines, spans = zip(*fitted)
    if any(abs(lines[i-1][1]@lines[i][1])>.18 for i in range(4)):
        return None
    corners = [intersect_lines(lines[i-1],lines[i]) for i in range(4)]
    if any(point is None for point in corners):
        return None
    corners = np.asarray(corners)
    lengths = np.linalg.norm(corners-np.roll(corners,-1,axis=0),axis=1)/ppm
    widths, depths = lengths[::2],lengths[1::2]
    width, depth = float(np.mean(widths)), float(np.mean(depths))
    def fits_axis(measured,expected):
        return bool(np.all((measured>=BAY_AXIS_MIN_RATIO*expected)
                           &(measured<=BAY_AXIS_MAX_RATIO*expected)))
    width_ok=fits_axis(widths,expected_width_m)
    depth_ok=fits_axis(depths,expected_depth_m)
    square_ok=abs((width-depth)-(expected_width_m-expected_depth_m)) <= (
        BAY_MAX_AXIS_DIFFERENCE*max(expected_width_m,expected_depth_m))
    return dict(width_m=round(width,4),depth_m=round(depth,4),
                width_state="measured" if width_ok else "conflict",
                depth_state="measured" if depth_ok else "conflict",
                width_overlap_m=round(min(spans[::2])/ppm,4),
                depth_overlap_m=round(min(spans[1::2])/ppm,4),
                consistent=width_ok and depth_ok and square_ok,
                conflict=not (width_ok and depth_ok and square_ok),
                expected_width_m=expected_width_m,expected_depth_m=expected_depth_m,
                observed_sides=4,corners_px=corners.round(2).tolist())


def measure_opposite_edge(gray,valid,red,rays,a,b,mouth_side,width_m,depth_m):
    """Find an independent visible opposite cap before measuring dimensions."""
    unit=(b-a)/np.linalg.norm(b-a)
    normal=np.array([-unit[1],unit[0]])*mouth_side
    ppm=gray.shape[0]/4
    nominal=depth_m*ppm
    options=[]
    for _,first,last,direction,length in rays:
        if abs(direction@unit)<.965 or length<20:
            continue
        offset=float(((first+last)/2-a)@normal)
        if not .58*nominal<=offset<=1.42*nominal:
            continue
        along=sorted(((first-a)@unit,(last-a)@unit))
        if min(np.linalg.norm(b-a),along[1])-max(0.,along[0])<16:
            continue
        options.append((abs(nominal-offset),-length,offset,first,direction))
    seen=[]
    measured_conflict=None
    for _,_,offset,first,direction in sorted(options,key=lambda option: option[:2]):
        if any(abs(offset-old)<3. for old in seen):
            continue
        if len(seen)>=8:
            break
        seen.append(offset)
        c=intersect_lines((b,normal),(first,direction))
        d=intersect_lines((a,normal),(first,direction))
        if c is None or d is None:
            continue
        measured=verify_slot_size(gray,valid,red,[a,b,c,d],width_m,depth_m)
        if measured and measured["consistent"]:
            return measured
        if measured and measured_conflict is None:
            measured_conflict=measured
    return measured_conflict


def canonical_pair(a, b):
    delta=b-a
    return (a,b) if delta[np.argmax(np.abs(delta))]>0 else (b,a)


def spatial_rays(mark, contrast):
    lines=cv2.HoughLinesP(mark,1,math.pi/180,9,minLineLength=8,maxLineGap=5)
    if lines is None:
        return []
    rays=[]
    buckets={}
    for x,y,u,v in lines.reshape(-1,4):
        a,b=canonical_pair(np.array([x,y],dtype=float),np.array([u,v],dtype=float))
        length=float(np.linalg.norm(b-a))
        if length<8:
            continue
        heading=(b-a)/length
        mid=(a+b)/2
        heading_bin=int(round(math.atan2(heading[1],heading[0])*6/math.pi))%6
        bucket=(int(mid[0]//52),int(mid[1]//52),heading_bin)
        points=np.rint(np.linspace(a,b,9)).astype(int)
        strength=float(np.mean(contrast[points[:,1],points[:,0]]))
        priority=strength+min(length,40)*.4
        buckets.setdefault(bucket,[]).append((priority,a,b,heading,length))
    # Retain short local lines so that long furniture edges cannot exhaust the budget.
    for entries in buckets.values():
        chosen=[]
        for row in sorted(entries,key=lambda x:-x[0]):
            _,a,b,axis,_=row
            normal=np.array([-axis[1],axis[0]])
            if any(abs(axis@other[3])>.981 and abs((a-other[1])@normal)<3.0 for other in chosen):
                continue
            chosen.append(row)
            if len(chosen)>=2:
                break
        rays.extend(chosen)
    return rays


def observed_corner(ra,rb,size):
    _,a,b,u,_=ra
    _,c,d,v,_=rb
    if abs(u@v)>.34:
        return None
    # An L corner must be localized by endpoints of both contributing strips.
    corner=intersect_lines((a,u),(c,v))
    if corner is None or np.any(corner<18) or np.any(corner>size-18):
        return None
    p=np.array([(a-corner)@u,(b-corner)@u])
    q=np.array([(c-corner)@v,(d-corner)@v])
    arms=[]
    for values,heading in ((p,u),(q,v)):
        j=int(np.argmax(np.abs(values)))
        run=abs(values[j])
        nearest=abs(values[1-j])
        if not 8<=run or nearest>13 or nearest>.80*run:
            return None
        arms.append((heading*np.sign(values[j]), min(run,56.)))
    return corner,arms


def front_slot_from_one_corner(strong, size, width_px):
    """The partially marked test bay is in front of the vehicle, mouth toward it."""
    center = size / 2
    ranked = []
    for point, arms, _ in strong:
        forward_px = center - point[1]
        lateral_px = point[0] - center
        if not .28 * width_px <= forward_px <= 1.65 * width_px:
            continue
        if not .16 * width_px <= abs(lateral_px) <= .97 * width_px:
            continue
        for cap, rail in (arms, arms[::-1]):
            if -np.sign(lateral_px) * cap[0][0] < .92 or rail[0][1] < .90:
                continue
            if abs(cap[0] @ rail[0]) > .24 or min(cap[1], rail[1]) < .13 * width_px:
                continue
            inferred = point + cap[0] * width_px
            midpoint = (point + inferred) / 2
            if abs(midpoint[0]-center) > .56 * width_px:
                continue
            a,b = canonical_pair(point, inferred)
            quality = (cap[3]+rail[3])/2
            score = (.48 * quality + .16 * min(cap[1]/(.45*width_px),1)
                     + .12 * min(rail[1]/(.38*width_px),1)
                     + .18 * (1-abs(midpoint[0]-center)/(.56*width_px))
                     + .06 * (abs(cap[0][0])+rail[0][1])/2)
            anchor = 0 if a is point else 1
            edge = (b-a) / width_px
            sign = 1 if np.array([-edge[1],edge[0]]) @ rail[0] > 0 else -1
            ranked.append((score, point, {
                "corners_px": np.stack((a,b)).round(1).tolist(),
                "observed_corner_indices": [anchor], "observed_spans_px": cap[2]+rail[2],
                "mouth_side": sign, "quality": round(quality,3), "source": "front_known_width_one_corner",
            }))
    ranked.sort(key=lambda item:-item[0])
    if not ranked:
        return None
    score, anchor, target = ranked[0]
    if any(score-other_score < .055 and np.linalg.norm(anchor-other)>14
           for other_score,other,_ in ranked[1:]):
        return None
    return dict(target,candidate_count=len(ranked))


def search_tape_slots(image,support,body_length_m=.49,bridge=True,expected_width_m=None,
                      expected_depth_m=None):
    """Return the highest-evidence frame, using all regions and orientations."""
    size=image.shape[0]
    width_px = size / 4 * expected_width_m if expected_width_m else None
    if width_px is not None and expected_depth_m is None:
        expected_depth_m=.67

    def width_matches(distance):
        if width_px is not None:
            return .82*width_px <= distance <= 1.18*width_px
        return .32*size/4 <= distance <= 1.36*size/4

    gray_org=cv2.cvtColor(image,cv2.COLOR_BGR2GRAY)
    gray=gray_org.astype(np.float32)
    local=cv2.morphologyEx(gray_org,cv2.MORPH_CLOSE,
                           cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(11,11))).astype(np.float32)
    contrast=local-gray
    valid=np.uint8(support!=0)*255
    red=red_tape_mask(image)
    mark=np.uint8((valid>0)&(((gray<157)&(contrast>np.maximum(9,.13*local)))|red.astype(bool)))*255
    mark[:19]=0
    mark[-19:]=0
    mark[:,:19]=0
    mark[:,-19:]=0
    rays=spatial_rays(mark,contrast)
    cells={}
    for i,row in enumerate(rays):
        for point in row[1:3]:
            k=tuple(np.floor(point/16).astype(int))
            cells.setdefault(k,set()).add(i)
    corners=[]
    seen=set()
    for members in cells.values():
        if len(members)>36:
            members=sorted(members,key=lambda k:-rays[k][0])[:36]
        for i,j in itertools.combinations(sorted(members),2):
            if (i,j) in seen:
                continue
            seen.add((i,j))
            proposal=observed_corner(rays[i],rays[j],size)
            if proposal is None:
                continue
            corner,arms=proposal
            center=float(np.linalg.norm(corner-[size/2,size/2]))
            if center<36:
                continue
            weight=min(30.,min(a[1] for a in arms))+.08*(rays[i][0]+rays[j][0])
            corners.append((weight,corner,arms))
    # Localize and score both arms before combining distant corners.
    strong=[]
    for _,c,arms in sorted(corners,key=lambda x:-x[0])[:260]:
        if any(np.linalg.norm(c-other)<4 and abs(arms[0][0]@supports[0][0])>.96
               and abs(arms[1][0]@supports[1][0])>.96 for other,supports,_ in strong):
            continue
        sampled=[]
        for arm,length in arms:
            points,hits,visible=tape_evidence(gray,valid,c+arm*2,c+arm*max(8.,min(25.,length)),red_tape=red)
            if hits.sum()<4 or hits.mean()<.34 or hits.sum()<.62*visible.sum():
                break
            span=supported_spans(points,hits)
            if not span:
                break
            sampled.append((arm,length,span,float(hits.sum()/max(1,visible.sum()))))
        if len(sampled)==2:
            strong.append((c,sampled,_))
        if len(strong)>=88:
            break
    paired=[]
    for (a,arms_a,_),(b,arms_b,_) in itertools.combinations(strong,2):
        distance=float(np.linalg.norm(b-a))
        if not width_matches(distance):
            continue
        edge=(b-a)/distance
        for i,j in itertools.product((0,1),repeat=2):
            cap_a,cap_b=arms_a[i],arms_b[j]
            rail_a,rail_b=arms_a[1-i],arms_b[1-j]
            colinearity=min(cap_a[0]@edge, -cap_b[0]@edge,rail_a[0]@rail_b[0])
            if colinearity<.91 or max(abs(rail_a[0]@edge),abs(rail_b[0]@edge))>.36:
                continue
            mid=(a+b)/2
            mean_score=float(np.mean([q[3] for q in (cap_a,cap_b,rail_a,rail_b)]))
            proximity=max(0,1-np.linalg.norm(mid-[size/2,size/2])/(size*.47))
            rank=.88*mean_score+.11*colinearity+.055*proximity
            paired.append((rank,a,b,rail_a,rail_b))
    ranked=sorted(paired,key=lambda x:-x[0])
    proven=[]
    for rank,a,b,rail_a,rail_b in ranked[:70]:
        front,back=canonical_pair(a,b)
        if np.linalg.norm(front-a)>1:
            a,b,rail_a,rail_b=b,a,rail_b,rail_a
        if any(np.linalg.norm(a-x)<8 and np.linalg.norm(b-y)<8 for _,x,y,_ in proven):
            continue
        edge=b-a
        pts,hits,visible=tape_evidence(gray,valid,a+.03*edge,b-.03*edge,red_tape=red)
        q=max(4,len(hits)//4)
        if hits.sum()<.18*len(hits) or hits.sum()<.54*visible.sum():
            continue
        if min(hits[:q].sum(),hits[-q:].sum())<4:
            continue
        if not bridge and hits.mean()<.58:
            continue
        spans=supported_spans(pts,hits)+rail_a[2]+rail_b[2]
        normal=np.array([-edge[1],edge[0]])/np.linalg.norm(edge)
        sign=1 if normal@(rail_a[0]+rail_b[0])>0 else -1
        quality=round(float(min(.999,(rank+hits.sum()/max(1,visible.sum()))/2)),3)
        out={"corners_px":np.stack((a,b)).round(1).tolist(),"observed_spans_px":spans,
             "observed_corner_indices":[0,1],
             "mouth_side":sign,"quality":quality,"source":"full_bev_two_corners"}
        if width_px is not None:
            measurement=measure_opposite_edge(gray,valid,red,rays,a,b,sign,expected_width_m,expected_depth_m)
            if measurement:
                out["size_evidence"]=measurement
        proven.append((.70*rank+.30*quality,a,b,out))
        strong_size=out.get("size_evidence",{}).get("consistent")
        if len(proven)>=6 and (width_px is None or strong_size or len(proven)>=12):
            break
    # Preserve the more conservative floor-template detector as an independent vote.
    front=identify_front_tape(image,support,body_length_m=body_length_m)
    if front:
        points=np.asarray(front["corners_px"])
        if width_matches(np.linalg.norm(points[1]-points[0])):
            score=front["quality"]
            if any(np.linalg.norm(points[0]-x)<9 and np.linalg.norm(points[1]-y)<9 for _,x,y,_ in proven):
                score+=.055
            auxiliary=dict(front,mouth_side=1,observed_corner_indices=[0,1])
            if width_px is not None:
                measurement=measure_opposite_edge(gray,valid,red,rays,*points,1,expected_width_m,expected_depth_m)
                if measurement:
                    auxiliary["size_evidence"]=measurement
            proven.append((score,points[0],points[1],auxiliary))
    if not proven:
        return front_slot_from_one_corner(strong,size,width_px) if width_px is not None else None
    items=sorted(proven,key=lambda p: (not p[3].get("size_evidence",{}).get("consistent",False),-p[0]))
    best=items[0][3]
    return dict(best,candidate_count=len(proven))


def refresh_corner_evidence(image,support,previous,expected_width_m=None,expected_depth_m=None):
    """Recheck each L from the current image, allowing one when width is known."""
    if not previous:
        return None
    gray=cv2.cvtColor(image,cv2.COLOR_BGR2GRAY).astype(np.float32)
    valid=np.uint8(support!=0)*255
    red=red_tape_mask(image)
    a,b=np.asarray(previous["corners_px"],dtype=float)
    edge=(b-a)/np.linalg.norm(b-a)
    rail=np.array([-edge[1],edge[0]])*previous.get("mouth_side",1)
    corners=[]
    spans=[]
    scores=[]
    offsets=np.array(list(itertools.product((-4,-2,0,2,4),repeat=2)))[:,::-1]
    for anchor,cap in ((a,edge),(b,-edge)):
        points=anchor+offsets
        axes=np.array([cap,rail])
        starts=(points[:,None,:]+axes*2).reshape(-1,2)
        ends=(points[:,None,:]+axes*16).reshape(-1,2)
        samples=tape_evidence_batch(gray,valid,zip(starts,ends),red_tape=red)
        options=[]
        for index,(point,(dx,dy)) in enumerate(zip(points,offsets)):
            proposed=[]
            for pos,hits,visible in samples[2*index:2*index+2]:
                if (hits.sum()<4 or hits.mean()<.32 or hits.sum()<.55*visible.sum()
                        or not np.any(hits[:5])):
                    break
                support_spans=supported_spans(pos,hits)
                if not support_spans:
                    break
                proposed.append((float(hits.mean()),support_spans))
            if len(proposed)==2:
                evidence=float(np.mean([v[0] for v in proposed]))
                options.append((evidence-.013*math.hypot(dx,dy),point,proposed,evidence))
        if not options:
            corners.append(None)
            continue
        _,point,arms,evidence=max(options,key=lambda item:item[0])
        corners.append(point)
        scores.append(evidence)
        for _,s in arms:
            spans.extend(s)
    observed = [i for i,p in enumerate(corners) if p is not None]
    if len(observed)==2:
        ab=corners[1]-corners[0]
        if abs(np.linalg.norm(ab)-np.linalg.norm(b-a))>10 or abs(edge@ab)/np.linalg.norm(ab)<.97:
            return None
    elif len(observed)==1 and expected_width_m is not None:
        anchor = observed[0]
        corners[1-anchor] = corners[anchor] + edge * (1-2*anchor) * image.shape[0]/4 * expected_width_m
    else:
        return None
    source = "tracked_one_corner" if len(observed)==1 else "tracked_two_corners"
    result=dict(previous,corners_px=np.asarray(corners).round(1).tolist(),
                observed_corner_indices=observed,observed_spans_px=spans,
                quality=round(float(np.mean(scores)),3),source=source)
    prior=result.pop("size_evidence",None)
    if prior and len(observed)==2 and expected_width_m is not None:
        rough=np.asarray(prior["corners_px"],dtype=float)
        if np.max(np.linalg.norm(rough[:2]-corners,axis=1))<12:
            rough[:2]=corners
            size=verify_slot_size(gray,valid,red,rough,expected_width_m,expected_depth_m or .67)
            if size:
                result["size_evidence"]=size
    return result


def prefer_global_slot(local, global_slot):
    """Prefer actual registered dimensions over fresh but incomplete geometry."""
    if global_slot is None:
        return local
    global_size=global_slot.get("size_evidence",{})
    if global_size.get("conflict"):
        return local
    if local is None:
        return global_slot
    local_size=local.get("size_evidence",{})
    if global_size.get("consistent") and not local_size.get("consistent"):
        return global_slot
    if local_size.get("consistent") and not global_size.get("consistent"):
        return local
    a=np.asarray(local['corners_px'],dtype=float)
    b=np.asarray(global_slot['corners_px'],dtype=float)
    distance=np.linalg.norm(a-b,axis=1).max()
    local_count=len(local['observed_corner_indices'])
    global_count=len(global_slot['observed_corner_indices'])
    if global_count>local_count:
        u=a[1]-a[0]
        v=b[1]-b[0]
        if distance<32 and u@v > .94*np.linalg.norm(u)*np.linalg.norm(v):
            return global_slot
    if distance<10 and global_count>=local_count:
        return global_slot
    return local
