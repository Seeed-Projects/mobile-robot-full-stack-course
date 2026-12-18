"""Screen-only differential-drive paths anchored at the observed body pose."""
import itertools
import math

import numpy as np

from .parking_math import rectangular_samples, wrap


def plan_straight_reverse(slot, start, length, width, margin, step=.026, *, center_goal=False, docking_goal=None, center_heading_limit=.065):
    """Preview an in-place heading correction followed by a straight reverse."""
    length, width = length+2*margin, width+2*margin
    if slot.width<width or slot.length<length:
        return 'insufficient_width_or_depth', [], None
    from .controller import footprint_is_inside, pose_is_inside
    if footprint_is_inside(slot,start,length,width):
        return 'already_in_slot', [], None
    x,y,yaw = start
    ux,uy = math.cos(slot.yaw),math.sin(slot.yaw)
    progress = (x-slot.entrance[0])*ux+(y-slot.entrance[1])*uy
    goal_depth = docking_goal[0] if docking_goal else slot.length/2
    goal_side = docking_goal[1] if docking_goal else 0.
    depth_remaining = goal_depth-progress
    if depth_remaining<=.02:
        return 'straight_no_reverse_distance', [], None
    facing = wrap(slot.yaw+math.pi)
    if abs(wrap(facing-yaw))>=math.pi/2:
        return 'straight_target_not_behind', [], None
    if center_goal:
        gx,gy = slot.at(goal_depth,goal_side)
        toward_center = math.atan2(y-gy,x-gx)
        if abs(wrap(toward_center-facing))>center_heading_limit:
            return 'straight_off_center', [], None
        facing = toward_center
    yaw_delta = wrap(facing-yaw)
    a,b,c,d = slot.corners
    borders = ((a,b),(b,c),(c,d))
    route = [(x,y,yaw,'start')]
    if abs(yaw_delta)>(1e-6 if center_goal else math.radians(1)):
        radius = math.hypot(length/2,width/2)
        turns = math.ceil(abs(yaw_delta)*radius/min(step,.01))
        route.extend((x,y,wrap(yaw+yaw_delta*i/turns),'align') for i in range(1,turns+1))
    if any(_line_touches_body(edge,p,length,width) for p in route for edge in borders):
        return ('straight_align_conflict' if len(route)>1 else 'straight_footprint_conflict'), [], None
    yaw = route[-1][2]
    reverse_x,reverse_y = -math.cos(yaw),-math.sin(yaw)
    distance = depth_remaining/(reverse_x*ux+reverse_y*uy)
    samples = math.ceil(distance/step)
    reverse = [(x+reverse_x*distance*i/samples,y+reverse_y*distance*i/samples,
                yaw,'reverse') for i in range(1,samples+1)]
    if any(_line_touches_body(edge,p,length,width) for p in reverse for edge in borders):
        return 'straight_footprint_conflict', [], None
    if not pose_is_inside(slot,reverse[-1][:3],length,width,.08):
        return 'straight_footprint_conflict', [], None
    return 'ready', route+reverse, None


def _line_touches_body(edge, pose, length, width):
    """Test a nominal slot-border segment against the oriented car rectangle."""
    x,y,yaw,_=pose
    c,s=math.cos(yaw),math.sin(yaw)
    pts=np.asarray(edge)-[x,y]
    pts=pts@np.array([[c,-s],[s,c]])
    lo,hi=0.,1.
    for i,half in enumerate((length/2,width/2)):
        first,delta=pts[0,i],pts[1,i]-pts[0,i]
        if abs(delta)<1e-10:
            if abs(first)>half:
                return False
            continue
        a,b=sorted(((-half-first)/delta,(half-first)/delta))
        lo,hi=max(a,lo),min(b,hi)
        if lo>hi:
            return False
    return True


def _rectangle_projections(slot, pose, length, width):
    """Project both rectangles onto the axes of the separating-axis test."""
    _,_,yaw = pose
    axes = np.array([(math.cos(a),math.sin(a))
                     for a in (yaw,yaw+math.pi/2,slot.yaw,slot.yaw+math.pi/2)])
    body = rectangular_samples(pose[:2],yaw,length,width,max(length,width)) @ axes.T
    target = np.array(slot.corners) @ axes.T
    return axes,body.min(axis=0),body.max(axis=0),target.min(axis=0),target.max(axis=0)


def slot_overlaps_body(slot, pose, length, width):
    _,body_min,body_max,slot_min,slot_max = _rectangle_projections(slot,pose,length,width)
    return not np.any((body_max<slot_min) | (slot_max<body_min))


def _escape_distances(slot, pose, length, width, gear):
    axes,body_min,body_max,slot_min,slot_max = _rectangle_projections(slot,pose,length,width)
    velocity = gear*np.array([math.cos(pose[2]),math.sin(pose[2])])
    projections = axes@velocity
    distances = []
    for j,speed in enumerate(projections):
        if speed>1e-6:
            distances.append((slot_max[j]-body_min[j]+.04)/speed)
        elif speed < -1e-6:
            distances.append((body_max[j]-slot_min[j]+.04)/(-speed))
    clear = min(distances)
    return [clear+.08*i for i in range(3) if clear+.08*i>0.]


def plan_relative_pose(slot,start,body_length,body_width,margin=.025,step=.026,local_radius=None,route_allowed=None, *, center_approach=False, docking_goal=None):
    """Plan stop-turn-drive segments, ending with aligned reverse from the mouth.

    Painted perimeter checking uses the *preview* geometry; the scene and
    occupancy remain unverified. No chassis command is returned.
    """
    if slot.width<body_width+2*margin or slot.length<body_length+2*margin:
        return "insufficient_width_or_depth",[],None
    radius=math.hypot(body_length/2+margin,body_width/2+margin)
    goal_depth,goal_side = docking_goal or (slot.length/2 if local_radius is not None
                                           else slot.length-body_length/2-margin-.01, 0.)
    stage=slot.at(-radius-(.025 if local_radius is not None else .105),goal_side)
    goal=slot.at(goal_depth,goal_side)
    facing=wrap(slot.yaw+math.pi)
    a,b,c,d=slot.corners
    borders=((a,b),(b,c),(c,d))
    baseline=(float(start[0]),float(start[1]),wrap(float(start[2])),"start")

    def hits(route):
        return any(_line_touches_body(edge,p,body_length,body_width) for p in route for edge in borders)

    overlaps_border=hits([baseline])
    if overlaps_border and local_radius is None:
        return "current_pose_intersects_slot_boundary",[],stage

    def turn(route, heading, phase):
        x,y,yaw,_=route[-1]
        delta=wrap(heading-yaw)
        samples=math.ceil(abs(delta)*radius/min(step,.01))
        for i in range(1,samples+1):
            route.append((x,y,wrap(yaw+delta*i/samples),phase))

    def drive(route, target, phase):
        x,y,yaw,_=route[-1]
        dx,dy=target[0]-x,target[1]-y
        samples=math.ceil(math.hypot(dx,dy)/step)
        for i in range(1,samples+1):
            route.append((x+dx*i/samples,y+dy*i/samples,yaw,phase))

    def via(route,target,gear):
        x,y,yaw,_=route[-1]
        dx,dy=target[0]-x,target[1]-y
        if math.hypot(dx,dy)<.004:
            return
        tangent=math.atan2(dy,dx)
        turn(route,tangent+(math.pi if gear<0 else 0.),"approach_turn")
        drive(route,target,"approach_reverse" if gear<0 else "approach_forward")

    prefixes=[[baseline]]
    centered_escape=None
    if overlaps_border:
        prefixes=[]
        for gear in (1,-1):
            for distance in _escape_distances(slot,baseline[:3],body_length,body_width,gear):
                path=[baseline]
                drive(path,(start[0]+gear*distance*math.cos(start[2]),
                            start[1]+gear*distance*math.sin(start[2])),
                      'escape_forward' if gear>0 else 'escape_reverse')
                prefixes.append(path)
        if not prefixes:
            return "no_initial_clearance",[],stage
    along=(start[0]-slot.entrance[0])*math.cos(slot.yaw)+(start[1]-slot.entrance[1])*math.sin(slot.yaw)
    foot_heading=math.cos(start[2]-slot.yaw)
    # If already entering, leave through the mouth in the present gear line
    # before any swing. A side crossing still invalidates the candidate.
    if not overlaps_border and along>-radius-.07 and abs(foot_heading)>.78:
        delta=(-radius-.14-along)/foot_heading
        if abs(delta)>.015:
            escape=[baseline]
            drive(escape,(start[0]+delta*math.cos(start[2]),
                          start[1]+delta*math.sin(start[2])),
                  "pull_out_reverse" if delta<0 else "pull_out_forward")
            if not hits(escape):
                prefixes.insert(0,escape)
                if center_approach and slot_overlaps_body(slot,baseline[:3],body_length,body_width):
                    status,straight,_=plan_straight_reverse(slot,escape[-1][:3],body_length,body_width,
                                                            margin,step,center_goal=True,docking_goal=docking_goal)
                    if status=='ready':
                        centered_escape=escape+straight[1:]
    # Near the closed end of the selected opening the body can be clear while
    # an in-place turn clips a painted edge. Move straight to a turning pocket
    # before trying the normal approach from the other side.
    if (local_radius is not None and not overlaps_border
            and slot_overlaps_body(slot, baseline[:3], 2*radius, 2*radius)):
        for gear in (1,-1):
            distances=_escape_distances(slot,baseline[:3],2*radius,2*radius,gear)
            if not distances:
                continue
            distance=gear*distances[0]
            prefix=[baseline]
            drive(prefix,(start[0]+distance*math.cos(start[2]),
                          start[1]+distance*math.sin(start[2])),
                  'pull_out_forward' if gear>0 else 'pull_out_reverse')
            if not hits(prefix):
                prefixes.append(prefix)
    waypoints=[(stage,)]
    for side in (-1,1):
        waypoints.append((slot.at(-radius-.20,side*.24),stage))
        if local_radius is not None:
            lateral=side*(slot.width/2+radius+.04)
            near=slot.at(-radius-.04,lateral)
            far=slot.at(slot.length+radius+.04,lateral)
            waypoints.extend(((near,stage),(far,near,stage)))
    candidates=[]
    outside=False
    for prefix,targets in itertools.product(prefixes,waypoints):
        for gears in itertools.product((1,-1),repeat=len(targets)):
            path=list(prefix)
            for target,gear in zip(targets,gears):
                via(path,target,gear)
            turn(path,facing,"align")
            drive(path,goal,"reverse")
            # Prefer shorter travel and fewer turns. Check candidates in this
            # order so a feasible direct route avoids testing every detour.
            travel=sum(math.dist(p[:2],q[:2]) for p,q in zip(path,path[1:]))
            turning=sum(abs(wrap(q[2]-p[2])) for p,q in zip(path,path[1:]))
            effort=travel+.24*turning+.035*(len(targets)-1)
            candidates.append((effort,path,len(prefix)))
    candidates.sort(key=lambda candidate:candidate[0])
    if centered_escape is not None:
        candidates.insert(0,(0.,centered_escape,1))
    for _,path,prefix_size in candidates:
        if hits(path[prefix_size-1:] if overlaps_border else path):
            continue
        if local_radius is not None and math.isfinite(local_radius) and any(
            np.max(np.linalg.norm(rectangular_samples((p[0],p[1]),p[2],body_length,
                       body_width,max(body_length,body_width))-[start[0],start[1]],axis=1))>local_radius
            for p in path
        ):
            outside=True
            continue
        if route_allowed is not None and not route_allowed(path):
            continue
        return "ready",path,stage
    return ("vision_region_outside" if outside else "no_slot_geometry_path"),[],stage
