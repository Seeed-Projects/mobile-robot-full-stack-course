"""Observations of one selected tape bay, in its persistent ground frame."""
from collections import deque
from functools import lru_cache
from itertools import combinations
import math

import cv2
import numpy as np

from ground_scene import PPM, local, world


MIN_EDGE_SUPPORT_FRACTION = .30
MIN_FIT_BASELINE_PX = 16
MIN_VISIBLE_SPAN_PX = 14
RELATIVE_MIN_SPAN_M = .14
RELATIVE_MAX_ANGLE_DIFFERENCE = .10
RELATIVE_MAX_EXTRAPOLATION_M = .60
TRACKED_PROTECTION_AGE_S = .45
TRACKED_PROTECTION_TRAVEL_M = .015
BAY_SIZE_MIN_RATIO = .85
BAY_SIZE_MAX_RATIO = 1.075
BAY_SIZE_MIN_OVERLAP_M = .12
BAY_SIZE_MAX_AXIS_DIFFERENCE = .09


@lru_cache(maxsize=64)
def edge_fit_pairs(count):
    """Match the original every-third sample candidates in their original order."""
    starts,ends = np.triu_indices(count,k=1)
    selected = (starts%3==0)&((ends-starts-1)%3==0)
    return starts[selected],ends[selected]


def tape_inliers(t, d, tape_rows):
    starts,ends = edge_fit_pairs(len(t))
    dt = t[ends]-t[starts]
    slopes = (d[ends]-d[starts])/dt
    eligible = (dt>=15)&(np.abs(slopes)<=.19)
    if np.any(eligible):
        starts,slopes = starts[eligible],slopes[eligible]
        guesses = d[starts,None]+slopes[:,None]*(t[None,:]-t[starts,None])
        inliers = np.abs(d[None,:]-guesses)<=1.8
        full_tape = inliers&tape_rows
        votes = np.where(np.count_nonzero(full_tape,axis=1)>=4,np.count_nonzero(inliers,axis=1),0)
        best = inliers[np.argmax(votes)]
        if votes.max()>=6 and np.ptp(t[best&tape_rows])>=MIN_FIT_BASELINE_PX:
            return best

    # Sampling every third filtered point can skip a short, clearly visible
    # band when unrelated dark rows precede it. Refit contiguous full-width
    # rows themselves, keeping the line residual and support gates.
    band = np.flatnonzero(tape_rows)
    runs = np.split(band,np.flatnonzero(np.diff(t[band])>4)+1)
    for run in sorted(runs,key=len,reverse=True):
        if len(run)<6 or np.ptp(t[run])<MIN_FIT_BASELINE_PX:
            continue
        slope,offset = np.polyfit(t[run],d[run],1)
        if abs(slope)<=.19 and np.max(np.abs(d[run]-(slope*t[run]+offset)))<=1.8:
            best = np.zeros(t.shape,bool)
            best[run] = True
            return best
    return None


def inner_edge(image, support, a, b, center):
    axis = b-a
    length = np.linalg.norm(axis)
    if length < 20:
        return None
    axis /= length
    normal = np.array([-axis[1], axis[0]])
    if (center-a) @ normal < 0:
        normal *= -1
    ts = np.arange(0, length+1, 3.)
    ds = np.arange(-15, 16)
    samples = a + ts[:, None, None]*axis + ds[None, :, None]*normal
    xy = np.rint(samples).astype(int)
    h,w = support.shape
    x,y = xy[:,:,0],xy[:,:,1]
    valid = (x>=0)&(x<w)&(y>=0)&(y<h)
    x,y = x.clip(0,w-1),y.clip(0,h-1)
    valid &= support[y,x]
    pixels = image[y,x].astype(np.float32)
    # Red and black tape both contrast against the floor in the green channel.
    values = .7*pixels[:,:,1]+.3*pixels[:,:,0]
    center_values = values[:,5:-5]
    floor = np.minimum(values[:,:-10],values[:,10:])
    contrasts = floor-center_values
    ok = valid[:,:-10]&valid[:,10:]&valid[:,5:-5]&(contrasts>=14)
    # A tape strip has dark, connected transverse support beyond its centre.
    # A thin cable can have excellent contrast without that support.
    half_level = center_values+.5*contrasts
    left = valid[:,4:-6]&(values[:,4:-6]<half_level)
    right = valid[:,6:-4]&(values[:,6:-4]<half_level)
    far_left = valid[:,3:-7]&(values[:,3:-7]<half_level)
    far_right = valid[:,7:-3]&(values[:,7:-3]<half_level)
    tape = ok&((left&right)|(left&far_left)|(right&far_right))
    # Anti-aliasing can spread one dark wire over several weak pixels. Count
    # equivalent full-contrast width, normalized by the darkest local point.
    cross_section = np.lib.stride_tricks.sliding_window_view(values,5,axis=1)[:,3:-3]
    owned = np.lib.stride_tricks.sliding_window_view(valid,5,axis=1)[:,3:-3]
    dark = np.maximum(floor[:,:,None]-cross_section,0.)*owned
    tape &= dark.sum(axis=2)>=2.35*dark.max(axis=2)
    score = np.where(ok,contrasts-.65*np.abs(ds[5:-5])+256*tape,-1000)
    idx = np.argmax(score,axis=1)
    rows = np.flatnonzero(score[np.arange(len(ts)),idx]>0)
    if len(rows)<6:
        return None
    tape_rows = tape[rows,idx[rows]]
    if tape_rows.sum()<4:
        return None
    offsets = idx[rows]+5
    # Move from the strip centre to its inner half-contrast boundary.
    vals = values[rows,offsets]
    halfway = .5*(values[rows,offsets+5]+vals)
    inner = offsets.copy()
    for step in range(1,6):
        take = (inner==offsets+step-1)&valid[rows,offsets+step]&(values[rows,offsets+step]<halfway)
        inner[take] += 1
    t,d = ts[rows],ds[inner]+.5
    best = tape_inliers(t,d,tape_rows)
    if best is None:
        return None
    strong_t = t[best&tape_rows]
    # A narrow worn portion can fill small holes between measured tape
    # sections. It cannot extend a measured boundary past those sections.
    best &= (t>=strong_t[0]-3.)&(t<=strong_t[-1]+3.)
    slope,offset=np.polyfit(t[best],d[best],1)
    valid_t=t[best]
    def point(z):
        return a+axis*z+normal*(offset+slope*z)
    runs=np.split(valid_t,np.flatnonzero(np.diff(valid_t)>4)+1)
    spans=[(point(r[0]),point(r[-1])) for r in runs
           if len(r)>=3 and np.any((strong_t>=r[0])&(strong_t<=r[-1]))]
    if sum(np.linalg.norm(q-p) for p,q in spans)<MIN_VISIBLE_SPAN_PX:
        return None
    return point(0),point(length),spans


def register_edges(corners, edges, measured_size=None):
    """Fit one rigid pose to the observed spans of the locked bay, in metres."""
    if not edges:
        return 'wheel', None, 'no_tape'
    target = np.asarray(corners, dtype=float)
    center = target.mean(axis=0)
    ids = np.array([edge['edge'] for edge in edges])
    axes = target[(ids + 1) % 4] - target[ids]
    axes /= np.linalg.norm(axes, axis=1)[:, None]
    spans = [np.asarray(edge['segments']) for edge in edges]
    lengths = [np.linalg.norm(group[:, 1] - group[:, 0], axis=1) for group in spans]
    directions = np.array([group[-1, 1] - group[0, 0] for group in spans])
    baselines = np.linalg.norm(directions, axis=1)
    directions /= baselines[:, None]
    weights = np.array([length.sum() for length in lengths])
    cosines = (axes * directions).sum(axis=1)
    sines = axes[:, 0]*directions[:, 1] - axes[:, 1]*directions[:, 0]
    angles = np.arctan2(sines, cosines)
    yaw = math.atan2(weights @ sines, weights @ cosines)
    if np.max(np.abs(angles - yaw)) > .15 or abs(yaw) > .19:
        return 'wheel', None, 'inconsistent_angles'
    rotation = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    rotated = axes @ rotation.T
    normals = np.column_stack((-rotated[:, 1], rotated[:, 0]))
    origins = (target[ids] - center) @ rotation.T + center
    # An edge constrains its normal only. Use the measured pixels at their
    # actual positions, without extending a short segment to a hidden corner.
    distances = [(group - origin) @ normal for group, origin, normal in zip(spans, origins, normals)]
    rhs = [np.average(dist.mean(axis=1), weights=length) for dist, length in zip(distances, lengths)]
    # The selector supplies a nominal rectangle. The opposing inner tape
    # boundaries define its measured centre even if the nominal size is off.
    rhs = np.array(rhs)
    insets = np.zeros(len(ids))
    for first, opposite in ((0, 2), (1, 3)):
        pair = np.flatnonzero((ids == first) | (ids == opposite))
        if len(pair) != 2:
            continue
        nominal = np.linalg.norm(target[first] - target[(first-1) % 4])
        # Two independently fitted lines constrain their separation even when
        # the vehicle hides most of a side. Require measurable span on both
        # lines. Metric validation keeps its longer evidence requirement.
        minimum_baseline = (MIN_EDGE_SUPPORT_FRACTION * nominal if measured_size is not None
                            else MIN_FIT_BASELINE_PX / PPM)
        if (np.min(baselines[pair]) + 1e-9 < minimum_baseline
                or np.min(weights[pair]) + 1e-9 < MIN_VISIBLE_SPAN_PX / PPM):
            continue
        # Signed inward normal, independent of clockwise corner ordering.
        inward = np.sign(np.sum(normals[pair] * (center-origins[pair]), axis=1))
        half_difference = np.mean(rhs[pair] * inward)
        if abs(half_difference) > min(.08 * nominal, 8/PPM):
            return 'wheel', None, 'inconsistent_size'
        if measured_size is not None and abs(nominal - 2*half_difference - measured_size[first % 2]) > 5.5/PPM:
            return 'wheel', None, 'measured_size_mismatch'
        insets[pair] = half_difference * inward
    scale = np.sqrt(weights)
    shift, _, rank, _ = np.linalg.lstsq(normals * scale[:, None], (rhs - insets)*scale, rcond=.20)
    residual = max(np.max(np.abs(dist - offset - normal @ shift)) for dist, normal, offset in zip(distances, normals, insets))
    if np.linalg.norm(shift) > 15/PPM or residual > 5.5/PPM:
        return 'wheel', None, 'inconsistent_position'
    return ('visual' if rank == 2 else 'line'), [*shift, yaw], None


def register_bay(plan, edges, measured_size=None, *, allow_partial_entry=False, corners=()):
    # A short entrance can still have independently visible intersections at both ends.
    # Use the same four-edge fit for the selected and newly detected rectangles.
    if len({c['index'] for c in corners}) == 4:
        return register_edges(plan['corners'], edges, measured_size)
    if allow_partial_entry and measured_size is None and len(edges) == 4:
        # The vehicle intentionally crosses the entrance. A short visible piece
        # there should not override three well-observed protected boundaries.
        entry = plan['edge_id']
        span = {}
        for edge in edges:
            i = edge['edge']
            nominal = math.dist(plan['corners'][i], plan['corners'][(i + 1) % 4])
            span[i] = sum(math.dist(a, b) for a, b in edge['segments']) / nominal
        protected = [edge for edge in edges if edge['edge'] != entry]
        if (span[entry] < MIN_EDGE_SUPPORT_FRACTION
                and all(span[edge['edge']] >= MIN_EDGE_SUPPORT_FRACTION for edge in protected)):
            return register_edges(plan['corners'], protected)
    return register_edges(plan['corners'], edges, measured_size)


def segment_hull_distance(a, b, low, high):
    """Unsigned distance from a finite tape span to the axis-aligned vehicle hull."""
    a, b = np.asarray(a), np.asarray(b)
    direction = b - a
    enter, exit = 0., 1.
    for p, d, lo, hi in zip(a, direction, low, high):
        if abs(d) < 1e-12:
            if not lo <= p <= hi:
                enter = math.inf
                break
        else:
            near, far = sorted(((lo-p)/d, (hi-p)/d))
            enter, exit = max(enter, near), min(exit, far)
    if enter <= exit:
        return 0.
    endpoints = np.array([a, b])
    endpoint_distance = np.linalg.norm(endpoints - np.clip(endpoints, low, high), axis=1)
    corners = np.array([[x, y] for x in (low[0], high[0]) for y in (low[1], high[1])])
    norm_sq = direction @ direction
    t = np.clip((corners-a) @ direction / norm_sq, 0., 1.) if norm_sq else np.zeros(len(corners))
    corner_distance = np.linalg.norm(corners - a - t[:, None]*direction, axis=1)
    return float(min(endpoint_distance.min(), corner_distance.min()))


def relative_slot_pose(plan, edges, pose):
    """Estimate observable vehicle pose components from the actual tape spans.

    Positive lateral is left when facing the bay's outward axis. Positive
    heading error rotates the vehicle counterclockwise from that axis.
    The nominal rectangle supplies edge identity only.
    """
    entry=plan.get('edge_id')
    if entry not in (0,1,2,3):
        return None
    corners=np.asarray(plan['corners'],dtype=float)
    center=corners.mean(axis=0)
    outward=(corners[entry]+corners[(entry+1)%4])*.5-center
    seed_yaw=math.atan2(outward[1],outward[0])
    side_ids=((entry+1)%4,(entry-1)%4)
    longitudinal_ids=(entry,(entry+2)%4)
    evidence={}
    for edge in edges:
        index=edge['edge']
        spans=np.asarray(edge['segments'],dtype=float)
        if not len(spans):
            continue
        lengths=np.linalg.norm(spans[:,1]-spans[:,0],axis=1)
        start,end=spans[0,0],spans[-1,1]
        direction=end-start
        baseline=np.linalg.norm(direction)
        if not np.all(np.isfinite(spans)) or min(baseline,lengths.sum())<RELATIVE_MIN_SPAN_M:
            continue
        cross=(spans-start) @ np.array([-direction[1],direction[0]])/baseline
        if np.max(np.abs(cross))>2/PPM:
            return None
        expected=seed_yaw+(math.pi/2 if index in longitudinal_ids else 0.)
        yaw_error=math.remainder(math.atan2(direction[1],direction[0])-expected,math.pi)
        if abs(yaw_error)>.19:
            return None
        evidence[index]=(spans,direction,yaw_error,lengths.sum())
    if len(evidence)<2:
        return None
    yaw_errors=[item[2] for item in evidence.values()]
    if max(yaw_errors)-min(yaw_errors)>RELATIVE_MAX_ANGLE_DIFFERENCE:
        return None
    yaw=seed_yaw+float(np.average(yaw_errors,weights=[item[3] for item in evidence.values()]))
    forward=np.array([math.cos(yaw),math.sin(yaw)])
    left=np.array([-forward[1],forward[0]])
    axles=np.asarray(pose[:2])

    def paired_position(ids, axis, perpendicular):
        if not all(i in evidence for i in ids):
            return None
        projections=[np.sort((evidence[i][0]-axles) @ axis,axis=1) for i in ids]
        overlap=sum(max(0.,min(v,y)-max(u,x))
                    for u,v in projections[0] for x,y in projections[1])
        if overlap < .075 or any(max(0., spans.min(), -spans.max())>RELATIVE_MAX_EXTRAPOLATION_M
                                 for spans in projections):
            return None
        offsets=[]
        fixed=[]
        for i in ids:
            spans,direction,_,_=evidence[i]
            point=spans[0,0]
            intercept=lambda p: (point-p) @ perpendicular - (point-p) @ axis * (
                (direction @ perpendicular)/(direction @ axis))
            offsets.append(float(intercept(axles)))
            fixed.append(float(intercept(center)))
        ordered=sorted(ids,key=lambda i: float(((corners[i]+corners[(i+1)%4])*.5-center) @ perpendicular))
        separation=offsets[ids.index(ordered[-1])]-offsets[ids.index(ordered[0])]
        nominal=abs(float((corners[ordered[-1]]-corners[ordered[0]]) @ perpendicular))
        if separation<=.30 or abs(separation-nominal)>.15:
            return None
        return (-float(np.mean(offsets)),float(np.mean(fixed)),ordered)

    lateral=paired_position(side_ids,forward,left)
    along=paired_position(longitudinal_ids,left,forward)
    return dict(lateral_m=lateral[0] if lateral else None,
                along_m=along[0] if along else None,
                heading_error_rad=math.remainder(pose[2]-yaw,2*math.pi),
                axis_yaw_rad=math.remainder(yaw,2*math.pi),
                centerline_offset_m=lateral[1] if lateral else None,
                side_edges=dict(left=lateral[2][-1],right=lateral[2][0]) if lateral else None,
                observed_edges=sorted(evidence))


def observed_edge_separation(edges, pair, expected_axis):
    """Measure normal separation where two finite inner tape edges actually overlap."""
    if not set(pair).issubset(edges):
        return None,None
    spans=[np.asarray(edges[i],dtype=float) for i in pair]
    vectors=[group[-1,1]-group[0,0] for group in spans]
    lengths=[np.linalg.norm(v) for v in vectors]
    if min(lengths)<BAY_SIZE_MIN_OVERLAP_M:
        return None,None
    directions=[v/length if v@expected_axis>=0 else -v/length
                for v,length in zip(vectors,lengths)]
    if directions[0]@directions[1]<math.cos(.10):
        return None,None
    axis=directions[0]+directions[1]
    axis/=np.linalg.norm(axis)
    normal=np.array([-axis[1],axis[0]])
    intervals=[np.sort(group@axis,axis=1) for group in spans]
    overlap=[(max(a,c),min(b,d)) for a,b in intervals[0] for c,d in intervals[1]
             if min(b,d)>max(a,c)]
    length=sum(end-start for start,end in overlap)
    if length<BAY_SIZE_MIN_OVERLAP_M:
        return None,float(length)
    midpoint=sum(.5*(start+end)*(end-start) for start,end in overlap)/length
    offsets=[]
    for group,direction in zip(spans,directions):
        origin=group[0,0]
        offsets.append(origin@normal+(midpoint-origin@axis)*(direction@normal)/(direction@axis))
    return float(abs(offsets[0]-offsets[1])),float(length)


def measure_bay_size(plan, edges, frame):
    expected_width,expected_depth=frame.get('reference_bay_size_m',(.67,.67))
    evidence=dict(plan_id=plan.get('plan_id'),slot_id=plan.get('slot_id'),
                  epoch=frame['ground_epoch'],revision=frame['calibration_revision'],
                  wheel_stream=frame.get('wheel_stream'),seq=frame['seq'],captured=frame['captured'],
                  expected_width_m=expected_width,expected_depth_m=expected_depth,
                  size_basis='projected_inner_tape')
    entry=plan.get('edge_id')
    evidence['measurement_edge_id']=entry
    actual={edge['edge']:edge['segments'] for edge in edges}
    width=depth=(None,None)
    if entry in range(4):
        seed=np.asarray(plan['corners'])
        outward=(seed[entry]+seed[(entry+1)%4])*.5-seed.mean(axis=0)
        left=np.array([-outward[1],outward[0]])
        width=observed_edge_separation(actual,((entry+1)%4,(entry+3)%4),outward)
        depth=observed_edge_separation(actual,(entry,(entry+2)%4),left)
    for name,(distance,overlap),expected in (('width',width,expected_width),('depth',depth,expected_depth)):
        minimum,maximum=expected*BAY_SIZE_MIN_RATIO,expected*BAY_SIZE_MAX_RATIO
        state='unavailable' if distance is None else 'measured' if minimum<=distance<=maximum else 'conflict'
        evidence.update({f'{name}_m':distance,f'{name}_overlap_m':overlap,f'{name}_state':state,
                         f'{name}_min_m':minimum,f'{name}_max_m':maximum})
    difference=(abs(width[0]-depth[0]) if width[0] is not None and depth[0] is not None else None)
    expected_difference=abs(expected_width-expected_depth)
    shape_conflict=(difference is not None
                    and abs(difference-expected_difference)>BAY_SIZE_MAX_AXIS_DIFFERENCE*max(expected_width,expected_depth))
    states=(evidence['width_state'],evidence['depth_state'])
    evidence.update(axis_difference_m=difference,shape_conflict=shape_conflict,
                    conflict='conflict' in states or shape_conflict,
                    consistent=states==('measured','measured') and not shape_conflict)
    return evidence


def _measure_bay(image, support, plan, frame, dimensions, *, allow_partial_entry=False, size_only=False,
                 protected_only=False):
    pose,origin=frame['ground_pose'],frame['body_origin_px']
    def pixel(pt):
        x,y=local(pt,pose)
        return [origin[0]-PPM*y,origin[1]-PPM*x]
    def ground(pt):
        return world(((origin[1]-pt[1])/PPM,(origin[0]-pt[0])/PPM),pose)
    seed=np.array([pixel(pt) for pt in plan['corners']])
    center=seed.mean(axis=0)
    fits=[None if protected_only and i==plan['edge_id'] else inner_edge(image,support,a,b,center)
          for i,(a,b) in enumerate(zip(seed,np.roll(seed,-1,axis=0)))]
    edges=[dict(edge=i,segments=[[ground(p),ground(q)] for p,q in fit[2]])
           for i,fit in enumerate(fits) if fit is not None]
    size_evidence=measure_bay_size(plan,edges,frame)
    if size_only:
        return size_evidence
    corners=[]
    measured_corners={}
    for i,fit in enumerate(fits):
        if fit is None:
            continue
        a,b,spans=fit
        direction=b-a
        prev=fits[(i-1)%4]
        if prev is None:
            continue
        c,d,others=prev
        m=np.column_stack((direction,c-d))
        if abs(np.linalg.det(m))<100:
            continue
        pt=a+direction*np.linalg.solve(m,c-a)[0]
        # Only report a corner if both *visible* arms reach their intersection.
        if all(min(np.linalg.norm(pt-end) for span in group for end in span)<=9
               for group in (spans,others)):
            corners.append(dict(index=i,point=ground(pt)))
            measured_corners[i]=pt
    out=dict(plan_id=plan['plan_id'],epoch=frame['ground_epoch'],seq=frame['seq'],
             captured=frame['captured'],edges=edges,corners=corners,source='wheel',delta=None,
             size_evidence=size_evidence)
    profile = frame.get('geometry_profile') or {}
    width, depth = profile.get('bay_inner_width_m'), profile.get('bay_inner_length_m')
    # A pair containing the entrance measures bay depth; its neighbours measure width.
    measured = None
    if profile.get('revision') == frame.get('calibration_revision') and width and depth:
        measured = (depth, width) if plan['edge_id'] % 2 == 0 else (width, depth)
    if protected_only:
        width, depth = plan['inner_width_m'], plan['inner_depth_m']
        measured = (depth,width) if plan['edge_id']%2==0 else (width,depth)
    out['source'], out['delta'], out['registration_issue'] = register_bay(
        plan, edges, measured, allow_partial_entry=allow_partial_entry, corners=corners)
    if out['size_evidence']['conflict']:
        out.update(source='wheel',delta=None,registration_issue='measured_size_mismatch')
    if protected_only:
        # Apply the tape fitter's cross-section requirement to the owner mask.
        # An exposed sliver through the blind zone cannot support a boundary fit.
        blind=[]
        for i in set(range(4))-{plan['edge_id']}:
            if fits[i] is not None:
                continue
            a,b=seed[i],seed[(i+1)%4]
            axis=b-a
            length=np.linalg.norm(axis)
            normal=np.array([-axis[1],axis[0]])/length
            if (center-a)@normal<0:
                normal=-normal
            centers=np.arange(-5,0)
            offsets=np.concatenate((centers-5,centers,centers+5))
            points=np.rint(a+np.arange(0,length+1,3.)[:,None,None]*axis/length+
                           offsets[None,:,None]*normal).astype(int)
            x,y=points[:,:,0],points[:,:,1]
            # Outside the raster is a loss of coverage, never a certified blind zone.
            if not np.all((0<=x)&(x<support.shape[1])&(0<=y)&(y<support.shape[0])):
                continue
            outside,tape,inside=np.split(support[y,x],3,axis=1)
            usable=np.count_nonzero(np.any(outside&tape&inside,axis=1))*3
            if usable<max(MIN_VISIBLE_SPAN_PX,MIN_EDGE_SUPPORT_FRACTION*length):
                blind.append(i)
        out['blind_edges']=blind
    # The signed half-plane margins establish full interior occupancy. A
    # disjoint observed span can be far from the hull even when its line, if
    # extended past the entrance, passes through it.
    length,width,ox,oy=dimensions
    hull=np.array([[origin[0]-PPM*(oy+side*width/2),origin[1]-PPM*(ox+end*length/2)]
                   for side in (-1,1) for end in (-1,1)])
    low,high=hull.min(axis=0),hull.max(axis=0)
    margins=[None]*4
    observed_margins=[None]*4
    protection=[None]*4
    for i,fit in enumerate(fits):
        if not fit:
            continue
        a,b,spans=fit;v=b-a;n=np.array([-v[1],v[0]])/np.linalg.norm(v)
        if (center-a)@n<0:n=-n
        signed=float(np.min((hull-a)@n)/PPM)
        margins[i]=round(signed,4)
        distance=min(segment_hull_distance(p,q,low,high) for p,q in spans)/PPM
        observed_margins[i]=round(distance,4)
        second=(i+1)%4
        if i in measured_corners and second in measured_corners:
            # Close gaps only on the measured line between its two independently
            # visible ends. Never use the nominal length or a hidden corner.
            direction=v/np.linalg.norm(v)
            ends=[a+((measured_corners[k]-a) @ direction)*direction for k in (i,second)]
            distance=min(distance,segment_hull_distance(*ends,low,high)/PPM)
            hull_along=(hull-a) @ direction
            span_along=(np.array(ends)-a) @ direction
            overlaps=hull_along.min()<=span_along.max() and hull_along.max()>=span_along.min()
            protection[i]=round(min(distance,signed) if overlaps and signed<0 else distance,4)
        elif signed>=0:
            # The inward half-plane provides a conservative lower bound even
            # if an endpoint is occluded. On the outside that bound is unknown.
            protection[i]=round(min(signed,distance),4)
    if out['delta'] is not None:
        out['margins_m']=margins
    if out['source'] in ('visual','line') and not out['registration_issue']:
        relative=relative_slot_pose(plan,edges,pose)
        if relative is not None:
            out['relative_pose']=relative
    out.update(protection_margins_m=protection,observed_boundary_margins_m=observed_margins)
    return out


def freeze_bay(plan, frame, size):
    """Freeze the inner rear edge, side boundaries and dimensions of the selected bay."""
    if not plan or not size or not size.get('consistent') or size.get('revoked'):
        return None
    entry = plan['edge_id']
    protected = set(range(4))-{entry}
    width, depth = size['width_m'],size['depth_m']
    if size['measurement_edge_id']%2 != entry%2:
        width,depth = depth,width
    window = (frame['ground_epoch'],frame['seq'],frame['captured'])
    selected = (frame.get('observations') or {}).get(plan['plan_id'])
    for observation in (selected,frame.get('candidate_tape')):
        if not observation or (observation['epoch'],observation['seq'],observation['captured'])!=window:
            continue
        if observation is selected:
            if (observation.get('plan_id')!=plan['plan_id'] or observation.get('source')!='visual'
                    or observation.get('conflicting_seed') or observation.get('registration_issue')
                    or observation.get('candidate_slot_id') not in (None,plan['slot_id'])):
                continue
        elif observation.get('slot_id')!=plan['slot_id']:
            continue
        edges = {edge['edge']:edge['segments'] for edge in observation['edges']
                 if sum(math.dist(a,b) for a,b in edge['segments'])>=.15}
        if not protected.issubset(edges):
            continue
        rear = (entry+2)%4
        rear_start,rear_end = np.asarray([edges[rear][0][0],edges[rear][-1][1]],dtype=float)
        axis = rear_end-rear_start
        axis /= np.linalg.norm(axis)
        center = np.mean(plan['corners'],axis=0)
        normal = np.array([-axis[1],axis[0]])
        if (center-rear_start)@normal<0:
            normal=-normal
        if axis @ (np.asarray(plan['corners'][(rear+1)%4])-plan['corners'][rear])<0:
            axis=-axis
        intersections = []
        for side in ((entry+1)%4,(entry+3)%4):
            a,b=np.asarray([edges[side][0][0],edges[side][-1][1]],dtype=float)
            direction=b-a
            matrix=np.column_stack((axis,-direction))
            if abs(np.linalg.det(matrix))<.12:
                break
            intersections.append(rear_start+axis*np.linalg.solve(matrix,a-rear_start)[0])
        if len(intersections)!=2 or abs(np.linalg.norm(intersections[1]-intersections[0])-width)>.036:
            continue
        mid=np.mean(intersections,axis=0)
        a,b=mid-axis*width/2,mid+axis*width/2
        corners=[None]*4
        for i,point in enumerate((a,b,b+normal*depth,a+normal*depth),rear):
            corners[i%4]=point.tolist()
        return dict(plan,corners=corners,inner_width_m=width,inner_depth_m=depth,
                    locked_edges={i:edges[i] for i in sorted(protected)},
                    ground_epoch=frame['ground_epoch'],calibration_revision=frame['calibration_revision'],
                    wheel_stream=frame['wheel_stream'],seq=frame['seq'],captured=frame['captured'])
    return None


def observe_locked_bay(image,support,bay,frame,dimensions):
    """One local scan of the selected physical boundaries. The entrance is crossed intentionally."""
    if any(frame.get(key)!=bay[key] for key in ('ground_epoch','calibration_revision','wheel_stream')):
        return None
    return _measure_bay(image,support,bay,frame,dimensions,protected_only=True)


class BayShapeTrack:
    """Apparent tape lengths in one selected ground frame. Never used for metric QA."""
    def __init__(self):
        self.samples = deque(maxlen=3)
        self.template = None
        self.last_delta = None
        self.last_capture = None
        self.identity = None
        self.previous_full = None
        self.boundary_samples = deque(maxlen=3)
        self.boundary_refresh = deque(maxlen=3)
        self.boundary_capture = None
        self.boundary_locked = False
        self.last_boundary_gap_seq = None

    def prepare(self, plan, frame):
        identity = (plan['plan_id'], plan.get('slot_id'), frame['ground_epoch'],
                    frame['calibration_revision'], frame.get('wheel_stream'))
        stamp = frame['captured']
        if identity != self.identity:
            self.boundary_samples.clear()
            self.boundary_refresh.clear()
            self.boundary_capture = None
            self.boundary_locked = False
            self.last_boundary_gap_seq = None
        if (identity != self.identity or self.last_capture is None
                or not 0 < stamp-self.last_capture <= .65):
            self.samples.clear()
            self.template = self.last_delta = self.previous_full = None
        self.identity = identity

    def observe_boundary(self, plan, frame, observation):
        """Keep a fixed measured reference for the three boundaries behind the entrance."""
        stamp = observation['captured']
        seq = observation['seq']
        if self.boundary_capture is not None:
            gap = stamp-self.boundary_capture
            if gap<=0 or gap>.45:
                # Following a capture gap, the fixed world coordinates remain
                # a comparison reference. They supply no new action vote.
                if gap<=0 or len(self.boundary_samples)<3:
                    self.boundary_samples.clear()
                self.boundary_refresh.clear()
                self.boundary_capture = None
                self.last_boundary_gap_seq = seq
        if self.last_boundary_gap_seq is not None:
            observation['last_boundary_gap_seq'] = self.last_boundary_gap_seq
        locked_id = plan.get('slot_id')
        detected_id = frame.get('ground_slot_id')
        entry = plan.get('edge_id')
        if (not locked_id or entry not in range(4) or observation['source']!='visual'
                or observation.get('registration_issue') or (seq,stamp)!=(frame['seq'],frame['captured'])):
            self.boundary_refresh.clear()
            return
        protected = tuple(i for i in range(4) if i!=entry)
        rear = ((entry+2)%4, (entry+3)%4)
        independent = observation.get('matched_seed_corners')
        independently_measured_edges = observation.get('matched_seed_protected_edges')
        if detected_id is not None and detected_id!=locked_id and (
                observation.get('conflicting_seed') or observation.get('disjoint_seed')):
            self.boundary_samples.clear()
            self.boundary_refresh.clear()
            self.boundary_capture = None
            self.boundary_locked = False
            return
        points = corner_points(observation)
        # Corner visibility varies between the two fits. With tight agreement
        # on all three long measured lines, use the selected fit's real corners
        # to match the fixed reference. The alternate need not see both ends.
        usable = set(independent if independent and not independently_measured_edges else points)
        strong = (detected_id is not None and bool(obs_triangle(points,points,usable))
                  and (observation.get('same_bay') or (detected_id==locked_id and len(points)==4))
                  and same_visible_boundary(observation,observation,required_edges=protected))
        references = self.boundary_samples
        agreeing = [(ref,indices) for ref,indices in references
                    if same_visible_boundary(ref,observation,required_edges=protected)]
        # Use the corners corroborated by the agreeing reference frames. A
        # corner missing in the third old exposure carries no geometry vote.
        common = {i for i in usable if sum(i in indices for _,indices in agreeing)>=2}
        matches = (len(common)>=2 and max(math.dist(points[i],points[j]) for i,j in combinations(common,2))>=.20
                   and len(agreeing)>=2)

        if strong and len(references)<3:
            self._remember_boundary(references,observation,usable,protected)
            self.boundary_capture = stamp
            return
        if strong and detected_id==locked_id and not self.boundary_locked:
            # Replace the reference as a group of three new consistent views.
            # A single flicker back to the locked ID cannot replace an anchor.
            refresh = self.boundary_refresh
            self._remember_boundary(refresh,observation,usable,protected)
            if len(refresh)==3:
                references.clear()
                references.extend(refresh)
            self.boundary_capture = stamp
            return
        self.boundary_refresh.clear()
        if len(references)!=3:
            return
        seed = np.asarray(plan['corners'])
        outward = (seed[entry]+seed[(entry+1)%4])*.5-seed.mean(axis=0)
        outward /= np.linalg.norm(outward)
        line_proof = {}
        if not matches:
            reassociated = set(rear).issubset(independent or ()) and self.match_locked_u(
                plan,frame,observation,references,protected,rear,outward)
            if reassociated:
                common=set(rear)
                agreeing=[(ref,common) for ref,_ in reassociated]
                line_proof=dict(proof_kind='locked_u',
                                reference_overlap_min_m=min(x['overlap'] for _,x in reassociated),
                                reference_line_translation_m=max(x['translation'] for _,x in reassociated),
                                reference_line_lateral_m=max(x['lateral'] for _,x in reassociated),
                                reference_line_yaw_rad=max(x['yaw'] for _,x in reassociated),
                                reference_line_residual_m=max(x['residual'] for _,x in reassociated),
                                reference_corner_residual_m=max(x['corner_residual'] for _,x in reassociated))
            else:
                support = {}
                for ref,indices in references:
                    common_real = usable&indices
                    for i,result in fixed_protection_pose(ref,observation,protected,common_real).items():
                        support.setdefault(i,[]).append((ref,result))
                if not support:
                    return
                index,votes = max(support.items(),key=lambda item: len(item[1]))
                if len(votes)<2:
                    return
                common = {index}
                agreeing = [(ref,{index}) for ref,_ in votes]
                line_proof = dict(proof_kind='three_lines',
                                  reference_overlap_min_m=min(x['overlap'] for _,x in votes),
                                  reference_line_translation_m=max(x['translation'] for _,x in votes),
                                  reference_line_yaw_rad=max(x['yaw'] for _,x in votes),
                                  reference_line_residual_m=max(x['residual'] for _,x in votes))
        delta = np.asarray(observation['delta'])
        along = float(delta[:2] @ outward)
        lateral = float(delta[:2] @ np.array([-outward[1],outward[0]]))
        yaw = float(delta[2])
        if not (abs(along)<=.055 and abs(lateral)<=.025 and abs(yaw)<=.065):
            return
        self.boundary_capture = stamp
        # Seeing the original physical marks can sustain the fixed reference,
        # but a nonempty different ID needs its own current image cross-check.
        if detected_id==locked_id or (detected_id is not None and not independent):
            return
        max_corner_difference = max(math.dist(c['point'],points[c['index']])
                                    for ref,_ in agreeing for c in ref['corners'] if c['index'] in common)
        self.boundary_locked = True
        observation['tracked_bay'] = dict(
            plan_id=plan['plan_id'],locked_slot_id=locked_id,seq=seq,captured=stamp,
            observed_slot_id=detected_id,last_boundary_gap_seq=self.last_boundary_gap_seq,
            reference_seqs=[ref['seq'] for ref,_ in references],
            reference_captures=[ref['captured'] for ref,_ in references],
            matched_reference_seqs=[ref['seq'] for ref,_ in agreeing],
            matched_corners=len(common),matched_corner_indices=sorted(common),
            rear_corners=sorted(set(rear)&common),protected_edges=protected,
            along_m=along,lateral_m=lateral,yaw_rad=yaw,max_corner_difference_m=max_corner_difference,**line_proof)

    @staticmethod
    def match_locked_u(plan,frame,observation,references,protected,rear,outward):
        # A partial alternate seed can corroborate the old bay but cannot establish a
        # new target. Both current fits and the preserved world references must agree.
        size_lock=plan.get('size_lock') or {}
        alternate=observation.get('global_size_evidence') or {}
        measured=observation.get('size_evidence') or {}
        if (size_lock.get('revoked') is not False or size_lock.get('consistent') is not True
                or type(size_lock.get('seq')) is not int
                or size_lock.get('plan_id')!=plan['plan_id'] or size_lock.get('slot_id')!=plan['slot_id']
                or size_lock.get('epoch')!=frame['ground_epoch']
                or size_lock.get('revision')!=frame['calibration_revision']
                or size_lock.get('wheel_stream')!=frame.get('wheel_stream')
                or frame.get('ground_slot_id') in (None,plan['slot_id'])
                or alternate.get('slot_id')!=frame['ground_slot_id']
                or (alternate.get('seq'),alternate.get('captured'))!=(observation['seq'],observation['captured'])
                or {edge['edge'] for edge in observation['edges']}!=set(protected)
                or measured.get('depth_state')!='unavailable'
                or alternate.get('depth_state')!='unavailable'
                or any(x.get('width_state')!='measured' or x.get('conflict') is not False for x in (alternate,measured))
                or abs(alternate['width_m']-measured['width_m'])>.012):
            return None
        votes=[]
        for ref,indices in references:
            ref_size=ref.get('size_evidence') or {}
            if (not set(rear).issubset(indices) or ref['seq']<size_lock['seq']
                    or ref_size.get('width_state')!='measured' or ref_size.get('conflict') is not False
                    or abs(ref_size['width_m']-measured['width_m'])>.020):
                continue
            match=fixed_protection_pose(ref,observation,protected,set(rear),reassociation_axis=outward)
            if set(match)==set(rear):
                votes.append((ref,match[rear[0]]))
        return votes if len(votes)>=2 else None

    @staticmethod
    def _remember_boundary(samples, observation, indices, protected):
        recent = list(samples)[-2:]
        shared = indices.intersection(*(visible for _,visible in recent))
        if (recent and (observation['seq']<=recent[-1][0]['seq']
                or observation['captured']-recent[0][0]['captured']>.65
                or not all(same_visible_boundary(ref,observation,required_edges=protected) for ref,_ in recent)
                or not obs_triangle(corner_points(observation),corner_points(recent[0][0]),shared))):
            samples.clear()
        samples.append((observation,indices))

    def refine(self, plan, observation):
        # Two perpendicular lines alone do not give the physical centre.
        # Apply learned dimensions only with both protected sides and the back visible.
        if (self.template is None or observation['source'] != 'visual'
                or len(observation['corners']) < 2 or len(observation['edges']) != 3
                or plan['edge_id'] in {e['edge'] for e in observation['edges']}):
            return
        source, delta, _ = register_edges(self.template, observation['edges'])
        if (source == 'visual' and math.dist(delta[:2], self.last_delta[:2]) <= .025
                and abs(delta[2]-self.last_delta[2]) <= .04):
            observation.update(delta=delta, size_from_track=True)

    def matches_previous_full(self, observation):
        prev = self.previous_full
        return (prev is not None and 0 < observation['captured']-prev['captured'] <= .35
                and math.dist(prev['delta'][:2],observation['delta'][:2])<=.025
                and abs(prev['delta'][2]-observation['delta'][2])<=.04
                and same_visible_boundary(prev,observation))

    def remember(self, plan, observation):
        self.previous_full = None
        if observation['source'] != 'visual':
            self.samples.clear()
            self.template = self.last_delta = None
            return
        self.last_capture = observation['captured']
        if len(observation['corners']) != 4:
            self.samples.clear()
            if not observation.get('size_from_track'):
                self.template = self.last_delta = None
            else:
                self.last_delta = observation['delta']
            return
        pts = np.array([c['point'] for c in sorted(observation['corners'],key=lambda c:c['index'])])
        sides = np.linalg.norm(np.roll(pts,-1,axis=0)-pts,axis=1)
        sizes = (sides[:2]+sides[2:])/2
        delta = observation['delta']
        if (np.max(np.abs(sides[:2]-sides[2:]))>.035 or
                (self.last_delta is not None and (math.dist(delta[:2],self.last_delta[:2])>.025
                                                   or abs(delta[2]-self.last_delta[2])>.04))):
            self.samples.clear()
            self.template = self.last_delta = None
            return
        if self.samples and np.max(np.abs(sizes-self.samples[-1]))>.02:
            self.samples.clear()
            self.template = None
        self.previous_full = observation
        self.samples.append(sizes)
        self.last_delta = delta
        if len(self.samples)==3:
            nominal = np.array(plan['corners'])
            axes = nominal[[1,3]]-nominal[0]
            lengths = np.median(np.stack(self.samples),axis=0)
            u,v = axes / np.linalg.norm(axes,axis=1)[:,None] * lengths[:,None]/2
            self.template = nominal.mean(axis=0) + np.array([-u-v,u-v,u+v,-u+v])


def corner_points(observation):
    return {c['index']:c['point'] for c in observation['corners']}


def obs_triangle(left,right,indices):
    for i,j,k in combinations(sorted(indices),3):
        signs,areas,heights,shortest = [],[],[],[]
        for corners in (left,right):
            a,b,c = (np.asarray(corners[n]) for n in (i,j,k))
            ab,ac = b-a,c-a
            cross = float(ab[0]*ac[1]-ab[1]*ac[0])
            lengths = (np.linalg.norm(ab),np.linalg.norm(ac),np.linalg.norm(c-b))
            signs.append(cross)
            areas.append(abs(cross)/2)
            heights.append(abs(cross)/max(lengths) if max(lengths)>0 else 0.)
            shortest.append(min(lengths))
        if signs[0]*signs[1]>0 and min(heights)>=.12 and min(shortest)>=.20:
            return dict(triangle_altitude_m=min(heights),triangle_shortest_side_m=min(shortest),
                        triangle_area_m2=min(areas))
    return None


def measure_span_agreement(first, second):
    first,second = np.asarray(first),np.asarray(second)
    start,end = first[0,0],first[-1,1]
    axis = (end-start)/np.linalg.norm(end-start)
    normal = np.array([-axis[1],axis[0]])
    # Count physical overlap, excluding gaps in either camera fit.
    intervals_a = np.sort((first-start)@axis,axis=1)
    intervals_b = np.sort((second-start)@axis,axis=1)
    overlap = sum(max(0.,min(v,y)-max(u,x)) for u,v in intervals_a for x,y in intervals_b)
    other_axis = second[-1,1]-second[0,0]
    angle = abs(math.atan2(other_axis@normal,other_axis@axis))
    return float(np.max(np.abs((second-start) @ normal))),float(overlap),min(angle,math.pi-angle)


def fixed_protection_pose(reference,current,protected,common,*,reassociation_axis=None):
    """Fit the rigid change of three actual lines, retaining an actual corner check."""
    if not common:
        return {}
    left = {e['edge']:e['segments'] for e in reference['edges']}
    right = {e['edge']:e['segments'] for e in current['edges']}
    if not set(protected).issubset(left.keys()&right.keys()):
        return {}
    lines=[]
    for edge in protected:
        source,target=np.asarray(left[edge]),np.asarray(right[edge])
        offset,overlap,orientation=measure_span_agreement(source,target)
        if (reassociation_axis is None and offset>.015) or overlap<.15 or orientation>.040:
            return {}
        # The centres are only centres of the measured finite intervals.
        # No corners or lengths are extended or supplied from the nominal bay.
        a,b=source[-1,1]-source[0,0],target[-1,1]-target[0,0]
        axis=a/np.linalg.norm(a)
        cross=float(a[0]*b[1]-a[1]*b[0])
        angle=math.atan2(cross,a@b)
        centres=[]
        for measured in (source,target):
            lengths=np.linalg.norm(measured[:,1]-measured[:,0],axis=1)
            centres.append(np.average(measured.mean(axis=1),axis=0,weights=lengths))
        lines.append((axis,*centres,angle,overlap))
    angles=[line[3] for line in lines]
    overlaps=[line[4] for line in lines]
    if max(angles)-min(angles)>.040:
        return {}
    yaw=float(np.average(angles,weights=overlaps))
    c,s=math.cos(yaw),math.sin(yaw)
    rotate=np.array([[c,s],[-s,c]])
    axes=np.array([line[0] for line in lines])@rotate
    normals=np.column_stack((-axes[:,1],axes[:,0]))
    old=np.array([line[1] for line in lines])
    new=np.array([line[2] for line in lines])
    pivot=old.mean(axis=0)
    moved=(old-pivot)@rotate+pivot
    offsets=np.sum((new-moved)*normals,axis=1)
    translation,_,rank,singular=np.linalg.lstsq(normals,offsets,rcond=.2)
    if rank!=2 or singular[-1]<.45*singular[0]:
        return {}
    size=float(np.linalg.norm(translation))
    residual=float(np.max(np.abs(offsets-normals@translation)))
    previous,current_points=corner_points(reference),corner_points(current)
    errors={i:math.dist((np.asarray(previous[i])-pivot)@rotate+pivot+translation,current_points[i])
            for i in common}
    summary=dict(overlap=min(overlaps),translation=size,yaw=abs(yaw),residual=residual)
    if reassociation_axis is not None:
        lateral=abs(float(translation@np.array([-reassociation_axis[1],reassociation_axis[0]])))
        if size>.040 or lateral>.015 or abs(yaw)>.025 or max(errors.values())>.012:
            return {}
        agreements=[measure_span_agreement((np.asarray(left[i])-pivot)@rotate+pivot+translation,right[i])
                    for i in protected]
        residual=max(residual,*(distance for distance,_,_ in agreements))
        overlap=min(length for _,length,_ in agreements)
        if residual>.008 or overlap<.18 or any(angle>.040 for _,_,angle in agreements):
            return {}
        summary.update(overlap=overlap,residual=residual,lateral=lateral,corner_residual=max(errors.values()))
        return {i:summary for i in common}
    if size>.020 or abs(yaw)>.040 or residual>.008:
        return {}
    return {i:summary for i in common if math.dist(previous[i],current_points[i])<=.015
            and errors[i]<=.012}


def same_visible_boundary(a, b, *, minimum_corners=2, required_edges=(),
                          minimum_overlap=.08, normal_tolerance=.015, angle_tolerance=math.pi):
    """Compare measured intersections and overlapping tape spans in fixed ground coordinates."""
    left = corner_points(a)
    right = corner_points(b)
    shared = left.keys() & right.keys()
    if (len(shared)<minimum_corners or any(math.dist(left[i],right[i])>.015 for i in shared)
            or (minimum_corners>=2 and max(math.dist(left[i],left[j]) for i,j in combinations(shared,2))<.20)):
        return False
    other = {edge['edge']:edge['segments'] for edge in b['edges']}
    matches = set()
    for edge in a['edges']:
        if required_edges and edge['edge'] not in required_edges:
            continue
        second = other.get(edge['edge'])
        if not second:
            continue
        distance,overlap,angle = measure_span_agreement(edge['segments'],second)
        if distance>normal_tolerance or angle>angle_tolerance:
            return False
        if overlap>=minimum_overlap:
            matches.add(edge['edge'])
    return len(matches)>=3 and matches.issuperset(required_edges)


def protected_by_both(best, other):
    # A missing edge in the preferred fit must not conceal a closer measured
    # boundary in the other fit. Additional margins may stop, never certify.
    best_protected=best.get('protection_margins_m',best['margins_m'])
    other_protected=other.get('protection_margins_m',other.get('margins_m',[None]*4))
    best['protection_margins_m']=[min(a,b) if a is not None and b is not None else a
                                 for a,b in zip(best_protected,other_protected)]
    visible=best.get('observed_boundary_margins_m',[None]*4)
    other_visible=other.get('observed_boundary_margins_m',other_protected)
    best['observed_boundary_margins_m']=[min(x for x in pair if x is not None)
                                        if any(x is not None for x in pair) else None
                                        for pair in zip(visible,other_visible,other_protected)]
    return best


def measure_candidate_size(image,support,frame,dimensions,*,include_tape=False, outline=None):
    """Measure the candidate from current pixels. A three-edge U can name its opening."""
    candidate=dict(plan_id=None,slot_id=frame.get('ground_slot_id'),edge_id=0,
                   corners=outline if outline is not None else frame.get('observed_corners'))
    if not candidate['slot_id'] or not candidate['corners'] or frame.get('ground_pose') is None:
        size=measure_bay_size(candidate,[],frame)
        return (size,None) if include_tape else size
    if not include_tape:
        return _measure_bay(image,support,candidate,frame,dimensions,size_only=True)
    observed=_measure_bay(image,support,candidate,frame,dimensions,allow_partial_entry=True)
    size=observed['size_evidence']
    tape={key:observed[key] for key in ('seq','captured','epoch','edges','corners')}
    tape['slot_id']=candidate['slot_id']
    edges=observed['edges']
    supported_edges = {edge['edge'] for edge in edges
                       if sum(math.dist(a,b) for a,b in edge['segments']) >= .18}
    # A fragment at the edge of the mask can be real tape but too short to
    # measure an axis. Keep drawing it while identifying the supported U.
    if len(supported_edges)==3 and not (size['conflict'] or size['consistent']):
        entry,=set(range(4))-supported_edges
        rear={(entry+2)%4,(entry+3)%4}
        if rear.issubset(corner_points(observed)):
            measured=measure_bay_size(dict(candidate,edge_id=entry),edges,frame)
            if measured['width_state']=='measured' and measured['depth_state']=='unavailable':
                size=measured
                tape['opening_edge']=entry
    return size,tape


def verify_search_pair(image, support, tape, pose, dimensions, width, depth):
    """Return the two remeasured ground points for a physically supported bay."""
    first, second = np.asarray(tape['corners_px'], dtype=float)
    axis = second - first
    length = np.linalg.norm(axis)
    if not BAY_SIZE_MIN_RATIO * width * PPM <= length <= 1.18 * width * PPM:
        return None
    axis /= length
    offset = np.array([-axis[1], axis[0]]) * tape['mouth_side'] * depth * PPM
    midpoint = (first + second) / 2
    origin = image.shape[1] / 2, image.shape[0] / 2
    def ground(pixel):
        x, y = pixel
        return world(((origin[1]-y)/PPM, (origin[0]-x)/PPM), pose)
    measured_pair = ground(first), ground(second)
    first = midpoint - axis * width * PPM / 2
    second = midpoint + axis * width * PPM / 2
    outline = [ground(p) for p in (first+offset, first, second, second+offset)]
    frame = dict(ground_pose=pose, body_origin_px=origin, ground_slot_id='probe',
                 ground_epoch=None, calibration_revision=None, seq=None, captured=None,
                 reference_bay_size_m=(width, depth))
    size, measured = measure_candidate_size(image, support, frame, dimensions,
                                           include_tape=True, outline=outline)
    edges = measured['edges']
    points = corner_points(measured)
    # The L detector already saw both raw corners. Require independent support
    # from the metric tape fit, even when a gap hides one inner intersection.
    supporting = {edge['edge'] for edge in edges
                  if sum(math.dist(a,b) for a,b in edge['segments']) >= .18}
    checked = measure_bay_size(dict(corners=outline,edge_id=3),edges,frame)
    if (size['conflict'] or checked['conflict'] or checked['width_state'] != 'measured'
            or not {0, 1, 2}.issubset(supporting)
            or not any(i in points and math.dist(points[i],p)<=.07
                       for i,p in zip((1,2),measured_pair))):
        return None
    return measured_pair


def compare_protected_fits(plan, predicted, checked, measured):
    protected = tuple(i for i in range(4) if i!=plan['edge_id'])
    left,right = corner_points(predicted),corner_points(checked)
    common = left.keys()&right.keys()
    long_lines = len(common)==1
    if long_lines:
        if not same_visible_boundary(predicted,checked,minimum_corners=1,required_edges=protected,
                                     minimum_overlap=.20,normal_tolerance=.010,angle_tolerance=.040):
            return None
    elif not same_visible_boundary(predicted,checked,required_edges=protected):
        return None
    fitted = []
    for observation in (predicted,checked):
        edges = [edge for edge in observation['edges'] if edge['edge'] in protected]
        source,delta,_ = register_edges(plan['corners'],edges,measured)
        if source!='visual':
            return None
        # With all four actual corners, the already validated complete pose
        # measures depth. Leave the equal three-edge fit for comparing the
        # two sets of evidence, independent of which entrance pixels they saw.
        absolute = observation['delta'] if len(common)==4 else delta
        if math.hypot(*absolute[:2])>.05 or abs(absolute[2])>.085:
            return None
        fitted.append(delta)
    first,second = fitted
    distance = math.dist(first[:2],second[:2])
    angle = abs(first[2]-second[2])
    if distance>.020 or angle>.035:
        return None
    triangle = obs_triangle(left,right,common)
    details = dict(matched_corners=len(common),matched_corner_indices=sorted(common),
                   protected_edges=protected,center_difference_m=distance,yaw_difference_rad=angle)
    if long_lines:
        details['matched_seed_protected_edges'] = protected
    return details,triangle


def protected_spans_conflict(plan, predicted, checked):
    protected = set(range(4))-{plan['edge_id']}
    left = {e['edge']:e['segments'] for e in predicted['edges']}
    right = {e['edge']:e['segments'] for e in checked['edges']}
    if not protected.issubset(left.keys()&right.keys()):
        return False
    geometry = [measure_span_agreement(left[i],right[i]) for i in protected]
    return (all(overlap>=.20 for _,overlap,_ in geometry)
            and any(distance>.025 or angle>.080 for distance,_,angle in geometry))


def observe_bay(image, support, plan, frame, dimensions, track=None):
    use_track = track is not None and (frame.get('geometry_profile') or {}).get('mode')=='shadow'
    if use_track:
        track.prepare(plan,frame)
    obs = _observe_bay(image,support,plan,frame,dimensions,track if use_track else None)
    if use_track:
        track.observe_boundary(plan,frame,obs)
        track.remember(plan,obs)
    return obs


def _observe_bay(image, support, plan, frame, dimensions, track):
    """Cross-check the wheel prediction against the current independent two-corner detection."""
    profile = frame.get('geometry_profile') or {}
    allow_partial = profile.get('mode')=='shadow' and 'edge_id' in plan
    predicted = _measure_bay(image, support, plan, frame, dimensions,
                             allow_partial_entry=allow_partial)
    if track is not None:
        track.refine(plan,predicted)
    fresh = frame.get('observed_corners')
    detected_id = frame.get('ground_slot_id')
    selected_id = detected_id==plan.get('slot_id')
    if (not fresh or not detected_id
            or (selected_id and (track is None or len(predicted['corners'])!=3))):
        return predicted
    old = np.asarray(plan['corners'])
    new = np.asarray(fresh)
    shift = new.mean(axis=0) - old.mean(axis=0)
    span = np.min(np.linalg.norm(old - np.roll(old, 1, axis=0), axis=1))
    if np.linalg.norm(shift) > .4 * span:
        if not selected_id:
            # Clear any prior identity after a clearly distant proposal. The
            # proposal is not a measurement of another physical boundary.
            predicted['disjoint_seed'] = True
        return predicted
    # Detector corner numbering may start on another edge or have the opposite winding.
    matches = []
    for order in (new, new[::-1]):
        for start in range(4):
            ordered = np.roll(order, start, axis=0)
            errors = ordered - old - shift
            matches.append((np.sum(errors**2), ordered))
    ordered = min(matches, key=lambda item: item[0])[1]
    direction = lambda points: math.atan2(*(points[1]-points[0])[::-1])
    yaw = math.remainder(direction(ordered)-direction(old), 2*math.pi)
    if abs(yaw) > .35:
        return predicted
    c,s = math.cos(yaw),math.sin(yaw)
    rotated = (old-old.mean(axis=0)) @ np.array([[c,s],[-s,c]]) + new.mean(axis=0)
    if np.max(np.linalg.norm(ordered-rotated,axis=1)) > .12*span:
        return predicted
    small_seed_shift = np.linalg.norm(shift)<.055 and abs(yaw)<.10
    checked = _measure_bay(image,support,dict(plan,corners=ordered.tolist()),frame,dimensions,
                           allow_partial_entry=allow_partial)
    proposed_size=dict(checked['size_evidence'],plan_id=None,slot_id=detected_id)
    predicted['global_size_evidence']=proposed_size
    if checked['source'] != 'visual' or len(checked['edges']) < 3 or not checked['corners']:
        return predicted
    dx, dy, angle = checked['delta']
    center = ordered.mean(axis=0)
    c,s = math.cos(angle),math.sin(angle)
    fitted = (ordered-center) @ np.array([[c,s],[-s,c]]) + center + [dx,dy]
    checked['delta'] = [float(shift[0]+dx), float(shift[1]+dy), yaw+angle]
    # Both searches sampled pixels in the same ground frame. Refit independent
    # segments to the original, locked rectangle before comparing their centres.
    physical = (profile.get('bay_inner_length_m'),profile.get('bay_inner_width_m'))
    measured = None
    if profile.get('revision')==frame.get('calibration_revision') and all(physical):
        measured = physical if plan['edge_id']%2==0 else physical[::-1]
    canonical, correction, _ = register_bay(plan,checked['edges'],measured,
                                             corners=checked['corners'],allow_partial_entry=allow_partial)
    if canonical=='visual':
        checked['delta']=correction
    if predicted['source']=='visual':
        dist = math.dist(predicted['delta'][:2],checked['delta'][:2])
        turn = abs(predicted['delta'][2]-checked['delta'][2])
        # Compare equal observable geometry. Changing visibility of the open
        # entrance can otherwise make two fits of the same three edges disagree.
        agreement = compare_protected_fits(plan,predicted,checked,measured) if canonical=='visual' else None
        if agreement:
            details,triangle = agreement
            matched = protected_by_both(predicted,checked)
            matched['matched_seed_corners'] = details['matched_corner_indices']
            if 'matched_seed_protected_edges' in details:
                matched['matched_seed_protected_edges'] = details['matched_seed_protected_edges']
            if triangle:
                matched['same_bay'] = dict(plan_id=plan['plan_id'],locked_slot_id=plan['slot_id'],
                                           observed_slot_id=detected_id,seq=frame['seq'],captured=frame['captured'],
                                           **details,**triangle)
            return matched
        if selected_id:
            return predicted
        if protected_spans_conflict(plan,predicted,checked):
            predicted['conflicting_seed'] = True
        if not small_seed_shift:
            same = canonical=='visual' and dist<=.06 and turn<=.04 and same_visible_boundary(predicted,checked)
            if same or (dist<.035 and turn<.065):
                best = (checked if same and len(checked['corners'])==4 and len(predicted['corners'])<4
                        else predicted)
                return protected_by_both(best, checked if best is predicted else predicted)
    if selected_id:
        return predicted
    if small_seed_shift:
        return predicted
    if len(checked['corners'])<2:
        return predicted
    if canonical=='visual' and track is not None and track.matches_previous_full(checked):
        return protected_by_both(checked,predicted)
    # This observation describes the scene. A different target-to-wheels transform
    # cannot authorize the old trajectory. Build a new preview from a stopped pose.
    checked['source'] = 'reacquired'
    checked['candidate_slot_id'] = frame['ground_slot_id']
    checked['size_evidence'] = dict(proposed_size,plan_id=plan['plan_id'])
    # The fitted rectangle seeds a new preview. Only edges and corners above
    # carry current pixel evidence; the fit itself can include hidden vertices.
    checked['candidate_corners'] = fitted.tolist()
    checked['candidate_entry_edge'] = plan['edge_id']
    mid = (fitted[plan['edge_id']] + fitted[(plan['edge_id']+1)%4])*.5
    checked['entry_midpoint'] = mid.tolist()
    return checked


class ReverseGuide:
    """Evaluate a selected bay in shadow or measured mode using capture timestamps."""
    def __init__(self, frame, plan_id, heading, entry):
        profile=frame['geometry_profile']
        self.profile=profile
        self.plan_id=plan_id
        self.entry=entry
        self.epoch=frame['ground_epoch']
        self.revision=frame['calibration_revision']
        self.wheel_stream=frame.get('wheel_stream')
        self.heading=heading+frame['ground_pose'][2]
        keys=('body_length_m','body_width_m','bay_inner_length_m','bay_inner_width_m',
              'position_uncertainty_m','stopping_distance_m')
        offsets=('body_center_forward_m','body_center_left_m')
        self.measured=(profile.get('revision')==self.revision and frame.get('metric_accepted') is True
            and all(isinstance(profile.get(k),(int,float)) and 0<profile[k]<5 for k in keys)
            and all(isinstance(profile.get(k),(int,float)) and math.isfinite(profile[k]) for k in offsets))
        self.enabled=self.measured and profile.get('mode')=='closed_loop'
        self.pad=sum(profile.get(k) or 0 for k in ('position_uncertainty_m','stopping_distance_m'))
        self.seq=None
        self.capture=None
        self.streak=0
        self.previous=None
        self.delta=(0.,0.,0.)
        self.last_clear_visual=False
        self.last_clear_capture=None
        self.clear_samples=deque(maxlen=3)
        self.center_samples=deque(maxlen=3)
        self.path_travel=0.
        self.turn_travel=0.
        self.last_yaw=None
        self.last_stamp=-math.inf
        self.blind_travel=0.
        self.last_xy=None
        self.clearance=None
        self.terminal_count=0
        self.recent_candidate=None
        self.candidate_frames=deque(maxlen=2)
        self.candidate_count=0

    def _center_measurement(self, observation, new, usable):
        hint=observation.get('relative_pose') if usable else None
        if hint is None or hint.get('lateral_m') is None:
            self.center_samples.clear()
            return None
        idx=hint['side_edges']
        margins=observation.get('protection_margins_m',[])
        if len(margins)!=4 or any(margins[idx[k]] is None for k in ('left','right')):
            self.center_samples.clear()
            return None
        capture=observation['captured']
        if new:
            previous=self.center_samples[-1] if self.center_samples else None
            if previous and (not 0<capture-previous[0]<=.35
                    or abs(hint['centerline_offset_m']-previous[1])>.025
                    or abs(math.remainder(hint['axis_yaw_rad']-previous[2],2*math.pi))>.06):
                self.center_samples.clear()
            self.center_samples.append((capture,hint['centerline_offset_m'],hint['axis_yaw_rad']))
        if len(self.center_samples)<3:
            return None
        return dict(hint, left_margin_m=margins[idx['left']],right_margin_m=margins[idx['right']],
                    seq=observation['seq'],captured=capture)

    def _remember_clear_protection(self, frame, observation, now, margins):
        dims=frame.get('body_dimensions_m',())
        if len(dims)<2 or not all(math.isfinite(d) and d>0 for d in dims[:2]):
            self.clear_samples.clear()
            return
        capture=observation['captured']
        # These values must be sourced from the current finite-span fit. A
        # prior-only frame or legacy archive with open-ended margins cannot
        # begin a new window of limited motion.
        if 'protection_margins_m' not in observation:
            self.clear_samples.clear()
            return
        spans={edge['edge']:sum(math.dist(a,b) for a,b in edge['segments']) for edge in observation.get('edges',[])}
        if any(spans.get(i,0)<MIN_VISIBLE_SPAN_PX/PPM for i in range(4) if i!=self.entry):
            self.clear_samples.clear()
            return
        radius=math.hypot(dims[0]/2+abs(self.profile.get('body_center_forward_m') or 0.),
                          dims[1]/2+abs(self.profile.get('body_center_left_m') or 0.))
        if self.clear_samples and not 0<capture-self.clear_samples[-1]['capture']<=.35:
            self.clear_samples.clear()
        self.clear_samples.append(dict(capture=capture,margins=tuple(margins),path=self.path_travel,
                                       turn=self.turn_travel,radius=radius,age=now-capture))

    def _bounded_protection(self, now, missing, protected, observed):
        if self.measured or len(self.clear_samples)<3 or len(missing)!=1:
            return None
        edge=missing[0]
        if edge==(self.entry+2)%4:
            return None
        reserve=self.pad+.030*.35
        if any(margin is None or margin<=reserve for i,margin in enumerate(protected)
               if i not in (self.entry,edge)):
            return None
        if any(margin is not None and margin<=reserve for i,margin in enumerate(observed) if i!=self.entry):
            return None
        last=self.clear_samples[-1]
        age=now-last['capture']
        motion=self.path_travel-last['path']+.030*last['age']
        turned=last['radius']*(self.turn_travel-last['turn'])
        samples=[sample['margins'][edge] for sample in self.clear_samples]
        uncertainty=1/PPM + max(samples)-min(samples)
        margin=last['margins'][edge]-uncertainty-motion-turned
        if not 0<=age<=TRACKED_PROTECTION_AGE_S or motion+turned>TRACKED_PROTECTION_TRAVEL_M or margin<=reserve:
            return None
        return dict(edge=edge,last_clear_capture=last['capture'],age_s=age,travel_m=motion+turned,
                    estimated_uncertainty_m=uncertainty,remaining_margin_m=margin,
                    valid_until_mono=last['capture']+TRACKED_PROTECTION_AGE_S,max_travel_m=TRACKED_PROTECTION_TRAVEL_M)

    def evaluate(self,frame,pose,now):
        xy=pose[:2]
        if self.last_xy is not None:
            distance=math.dist(xy,self.last_xy)
            self.blind_travel+=distance
            self.path_travel+=distance
        self.last_xy=tuple(xy)
        if self.last_yaw is not None:
            self.turn_travel+=abs(math.remainder(pose[2]-self.last_yaw,2*math.pi))
        self.last_yaw=pose[2]
        obs=(frame or {}).get('observations',{}).get(self.plan_id)
        same_scene=bool(frame and frame.get('ground_epoch')==self.epoch
                        and frame.get('calibration_revision')==self.revision
                        and (self.wheel_stream is None or frame.get('wheel_stream')==self.wheel_stream))
        same_observation=bool(same_scene and obs and obs['epoch']==self.epoch
                              and obs.get('plan_id') in (None,self.plan_id))
        repeated=bool(same_observation and (obs['seq'],obs['captured'])==(self.seq,self.capture))
        newer=bool(same_observation and (self.seq is None or (obs['seq']>self.seq and obs['captured']>self.capture)))
        fresh=bool((repeated or newer) and 0<=now-obs['captured']<=.45)
        if self.enabled and fresh and not frame.get('metric_observations',{}).get(self.plan_id):
            fresh=False
        new_context=bool(frame and (not same_scene or (obs and not same_observation)))
        capture_gap=bool(newer and self.capture is not None and obs['captured']-self.capture>=.65)
        conflict=bool(same_observation and (obs.get('registration_issue') not in (None,'no_tape')
                                           or obs.get('conflicting_seed')))
        if new_context or capture_gap or conflict:
            self.streak=self.terminal_count=0
            self.previous=None
            self.last_clear_visual=False
            self.clear_samples.clear()
            self.center_samples.clear()
        if new_context:
            self.last_stamp=-math.inf
            self.clearance=None
        candidate = obs if fresh and obs.get('source') == 'reacquired' else None
        candidate_current = bool(candidate and candidate.get('plan_id')==self.plan_id
                                 and candidate.get('candidate_slot_id') and candidate['seq']==frame.get('seq')
                                 and candidate['captured']==frame.get('captured')
                                 and not candidate.get('registration_issue')
                                 and candidate.get('size_evidence',{}).get('consistent')
                                 and len(candidate.get('edges',()))>=3 and len(candidate.get('corners',()))>=2)
        if new_context or capture_gap or (fresh and not candidate_current):
            self.recent_candidate=None
            self.candidate_frames.clear()
            self.candidate_count=0
        if candidate_current and newer:
            if not all(prev['candidate_slot_id'] == candidate['candidate_slot_id']
                       and 0 < candidate['captured']-prev['captured'] < .65
                       and math.dist(prev['delta'][:2],candidate['delta'][:2]) < .035
                       and abs(prev['delta'][2]-candidate['delta'][2]) < .065
                       and same_visible_boundary(prev,candidate) for prev in self.candidate_frames):
                self.candidate_frames.clear()
            self.candidate_count = len(self.candidate_frames)+1
            self.candidate_frames.append(candidate)
            self.recent_candidate = candidate
        full=fresh and obs['source']=='visual' and not conflict
        reason=stop_code=None
        consensus_wait='等待连续三帧一致的车位定位'
        fresh_capture=fresh and newer
        if fresh_capture:
            self.seq=obs['seq']
            self.capture=obs['captured']
            margins=obs.get('margins_m',[])
            delta=obs['delta']
            if full:
                prev=self.previous
                stable=(prev and 0<obs['captured']-prev[0]<.65 and math.dist(prev[1][:2],delta[:2])<.035
                        and abs(prev[1][2]-delta[2])<.065)
                self.streak=self.streak+1 if stable else 1
                self.previous=(obs['captured'],delta)
            else:
                self.streak=0
                self.previous=None
            if full and self.streak>=3:
                self.last_stamp=obs['captured']
                self.blind_travel=.030*(now-obs['captured'])
                c,s=math.cos(self.heading),math.sin(self.heading)
                dx,dy,yaw=delta
                self.delta=(-s*dx+c*dy,c*dx+s*dy,yaw)
                # Use all three protected edges; the open entry is crossed intentionally.
                protected=[m for i,m in enumerate(margins) if i!=self.entry]
                self.clearance=min(protected) if len(protected)==3 and None not in protected else None
            inside=(full and len(margins)==4 and all(m is not None and m>self.pad for m in margins)
                    and frame.get('metric_observations',{}).get(self.plan_id) is True)
            self.terminal_count=self.terminal_count+1 if inside and stable else int(inside)
        if not fresh:
            self.terminal_count=0
        side,along,yaw=self.delta
        if not full or self.streak<3:
            if now-self.last_stamp>=2. or self.blind_travel>=.05:
                reason='胶带定位不足，已到短时推算上限'
                stop_code='blind_budget'
            elif self.clearance is None or self.clearance<=self.pad+self.blind_travel+.03*.35:
                reason='剩余边距不足以覆盖盲倒和制动'
                stop_code='blind_budget'
            if not self.measured and not full:
                reason='末段缺少有效定位及实测边距，请停车核对'
                stop_code='missing_visual'
            if reason and (not full or self.streak < 3):
                if not full and fresh and obs.get('edges') and not self.measured:
                    reason='已见胶带，车位定位尚未一致，缺少实测盲倒边距'
                    stop_code='partial_visual'
                elif full and self.streak < 3:
                    reason=consensus_wait
                    stop_code='visual_consensus'
            if fresh and obs['source']=='line' and obs['delta'] and not reason:
                # A line constrains only its normal component; retain the last full along estimate.
                dx,dy,angle=obs['delta']
                edge=obs['edges'][0]['segments'][0]
                direction=math.atan2(edge[1][1]-edge[0][1],edge[1][0]-edge[0][0])
                if abs(math.cos(direction-self.heading))>.9:
                    side=-math.sin(self.heading)*dx+math.cos(self.heading)*dy
                    yaw=angle
                elif abs(math.cos(direction-self.heading))<.2:
                    along=math.cos(self.heading)*dx+math.sin(self.heading)*dy
                    yaw=angle
        elif abs(side)>.065 or abs(along)>.085 or abs(yaw)>.17:
            reason='视觉与里程计持续偏离，需要重新对正'
            stop_code='position_disagreement'
        if not fresh and not reason:
            reason='末段缺少新鲜画面，请停车等待'
            stop_code='missing_visual'
        if fresh and conflict:
            reason='本帧胶带几何存在冲突，请停车复核'
            stop_code='missing_visual'
        # Distinguish an occluded view near the goal from contradictory
        # geometry. Only the former can end as an operator-confirmed parking.
        recent_occlusion = (fresh and obs['source']=='line' and bool(obs.get('edges'))
                            and obs.get('registration_issue') is None
                            and reason is not None and 0 <= now-self.last_stamp <= .45)
        occlusion_reason = reason
        if obs and obs.get('registration_issue') == 'measured_size_mismatch':
            reason='胶带间距与实测车位尺寸不符，请核对标定'
            stop_code='size_mismatch'
        # A delayed observation may request a zero-speed wait; it never supplies
        # a motion correction. Keep frame identity, freshness and clearance separate.
        delayed=(not self.measured and not fresh and same_observation and obs['source']=='visual'
                 and .45<now-obs['captured']<=1. and 0<=now-self.last_stamp<=1.5
                 and self.last_clear_visual and not conflict)
        protected_margins=(obs or {}).get('protection_margins_m',(obs or {}).get('margins_m',[]))
        observed_margins=(obs or {}).get('observed_boundary_margins_m',[])
        protected=[m for i,m in enumerate(protected_margins) if i!=self.entry]
        boundary_visible=len(protected)==3 and all(m is not None and math.isfinite(m) for m in protected)
        missing_protected=[i for i in range(4) if i!=self.entry
                           and (i>=len(protected_margins) or protected_margins[i] is None
                                or not math.isfinite(protected_margins[i]))]
        recovery_pad=self.pad+.030*.35
        boundary_pad=recovery_pad if candidate else self.pad
        near_boundary=any(i!=self.entry and m is not None and m<=boundary_pad
                          for margins in (protected_margins,observed_margins)
                          for i,m in enumerate(margins))
        observed_recovery_clear=all(i==self.entry or m is None or m>recovery_pad
                                    for i,m in enumerate(observed_margins))
        recovery_room=bool(full and boundary_visible and observed_recovery_clear
                           and min(protected)>recovery_pad)
        if fresh and near_boundary:
            reason='固定车体外沿接近胶带，停车重新对正'
            stop_code='boundary_clearance'
            self.recent_candidate=None
            self.candidate_frames.clear()
            self.candidate_count=0
        elif full and self.streak>=3 and not boundary_visible and not reason:
            reason='保护边可见证据不足，请停稳核对'
            stop_code='partial_visual'
        delayed_wait=bool(delayed and boundary_visible and min(protected)>self.pad)
        if delayed and near_boundary:
            reason='上一帧车身已接近胶带，请停车重新对正'
            stop_code='boundary_clearance'
            delayed_wait=False
        elif delayed_wait:
            reason='视觉帧延迟，已停车等待新帧'
            stop_code='delayed_visual'
        if candidate and not near_boundary:
            reason='已重新找到车位，实测边线与旧路线错开，请停车重算路线'
            stop_code='reacquired'
        if fresh and reason!=consensus_wait:
            self.last_clear_visual=bool(full and not reason and self.streak>=3 and boundary_visible
                                        and min(protected)>self.pad)
            if self.last_clear_visual and recovery_room:
                self.last_clear_capture=obs['captured']
                if fresh_capture:
                    self._remember_clear_protection(frame,obs,now,protected_margins)
        if stop_code in ('reacquired','boundary_clearance','size_mismatch','position_disagreement') or (
                fresh and stop_code=='missing_visual'):
            self.clear_samples.clear()
        same_plan=bool(full and obs.get('plan_id')==self.plan_id and not obs.get('registration_issue'))
        same_geometry=bool(fresh and obs['source'] in ('visual','line') and obs.get('plan_id')==self.plan_id
                           and not obs.get('registration_issue'))
        bounded=(self._bounded_protection(now,missing_protected,protected_margins,observed_margins)
                 if stop_code=='partial_visual' and same_plan and len(protected_margins)==4 else None)
        centering=(self._center_measurement(obs,fresh_capture,same_plan and recovery_room)
                   if fresh and (not same_plan or not recovery_room or now-obs['captured']<=.35) else None)
        can_replan = bool(candidate_current and not near_boundary and self.candidate_count >= 3)
        return dict(source=obs['source'] if fresh else 'wheel',stop=reason,can_replan=can_replan,enabled=self.enabled,
                    stop_code=stop_code,seq=obs['seq'] if fresh else None,captured=obs['captured'] if fresh else None,
                    track_streak=self.streak if fresh else 0,protection_margins_m=protected_margins if fresh else [],
                    observed_boundary_margins_m=observed_margins if fresh else [],
                    missing_protected_edges=missing_protected if fresh else [],
                    last_clear_capture=self.last_clear_capture,
                    centering=centering,bounded_protection=bounded,same_bay=obs.get('same_bay') if same_plan else None,
                    tracked_bay=obs.get('tracked_bay') if same_plan else None,
                    size_evidence=obs.get('size_evidence') if fresh else None,
                    relative_pose=obs.get('relative_pose') if same_geometry else None,
                    stabilizing=reason==consensus_wait or delayed_wait,
                    recovery_room=recovery_room,
                    frame_age_s=round(now-obs['captured'],3) if obs else None,
                    occluded=recent_occlusion and reason==occlusion_reason,
                    side_m=side,along_m=along,yaw_rad=yaw,blind_m=round(self.blind_travel,4),
                    verified=bool(self.enabled and fresh and not reason and self.streak>=3 and self.terminal_count>=3))
