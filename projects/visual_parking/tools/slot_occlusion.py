"""Recover a display-only bay from tape that is visible in the current BEV."""
from collections import defaultdict
from itertools import combinations

import cv2
import numpy as np

from bay_observation import verify_search_pair
from parking_dec07 import refresh_tape, search_tape
from parking_dec07.partial_slot import identify_front_tape, supported_spans
from parking_dec07.slot_search import observed_corner, spatial_rays
from reference_target import match_corners


def undo_rotation(points, turns, size):
    points = np.asarray(points, dtype=float)
    for _ in range(turns):
        points = np.stack((size - 1 - points[..., 1], points[..., 0]), axis=-1)
    return points


def visible_u(image, support, turns, length, width, depth):
    rotated = np.ascontiguousarray(np.rot90(image, turns))
    coverage = np.ascontiguousarray(np.rot90(support, turns))
    observed = identify_front_tape(rotated, coverage, body_length_m=length, front_hint_m=.57)
    if observed is None:
        return None
    size = image.shape[0]
    corners = undo_rotation(observed['corners_px'], turns, size)
    inward = undo_rotation([[0,0],[0,1]], turns, size)
    direction = corners[1] - corners[0]
    if direction[np.argmax(np.abs(direction))] < 0:
        corners = corners[::-1]
        direction = -direction
    mouth = np.array([-direction[1], direction[0]]) @ (inward[1] - inward[0])
    candidate = dict(observed, corners_px=corners.tolist(), observed_corner_indices=[0,1],
                     mouth_side=1 if mouth > 0 else -1, visible_u_turns=turns,
                     body_length_m=length,
                     observed_spans_px=undo_rotation(observed['observed_spans_px'], turns, size).tolist())
    hull = length, length, 0., 0.
    if not verify_search_pair(image, support, candidate, (0.,0.,0.), hull, width, depth):
        return None
    return candidate


def search_idle(image, support, *, body_length_m, expected_width_m, expected_depth_m):
    candidates = []
    if abs(expected_width_m - expected_depth_m) <= .02:
        for turns in range(4):
            candidate = visible_u(image, support, turns, body_length_m, expected_width_m, expected_depth_m)
            if candidate is not None:
                candidates.append(candidate)
    if candidates:
        centers = []
        for candidate in candidates:
            a, b = np.asarray(candidate['corners_px'])
            axis = (b-a) / np.linalg.norm(b-a)
            normal = np.array([-axis[1], axis[0]]) * candidate['mouth_side']
            centers.append((a+b)/2 + normal * expected_depth_m * image.shape[0]/8)
        if np.max(np.linalg.norm(np.asarray(centers) - centers[0],axis=1)) > .08 * image.shape[0]/4:
            return None
        return max(candidates,key=lambda candidate: candidate['quality'])
    return search_tape(image, support, body_length_m=body_length_m,
                       expected_width_m=expected_width_m, expected_depth_m=expected_depth_m)


def refresh_idle(image, support, previous, *, expected_width_m, expected_depth_m):
    local = refresh_tape(image, support, previous, expected_width_m=expected_width_m,
                         expected_depth_m=expected_depth_m)
    if not previous or 'visible_u_turns' not in previous or (local and len(local['observed_corner_indices']) == 2):
        return local
    candidate = visible_u(image, support, previous['visible_u_turns'], previous['body_length_m'],
                          expected_width_m, expected_depth_m)
    if candidate and np.max(np.linalg.norm(np.asarray(candidate['corners_px']) - previous['corners_px'], axis=1)) <= 9.:
        return candidate
    return local


def outline_from_pair(tape, width, depth, ppm):
    """Use the measured heading and midpoint, with the registered dimensions."""
    if not tape or tape['observed_corner_indices'] != [0, 1] or not tape.get('observed_spans_px'):
        return None
    a, b = np.asarray(tape['corners_px'], dtype=float)
    delta = b - a
    length = np.linalg.norm(delta)
    if not .82 * width * ppm <= length <= 1.18 * width * ppm:
        return None
    axis = delta / length
    return reference_outline(a, b, axis, tape['mouth_side'], width, depth, ppm,
                             tape['observed_spans_px'])


def reference_outline(a, b, axis, side, width, depth, ppm, spans):
    mid = (a + b) / 2
    first = mid - axis * width * ppm / 2
    second = mid + axis * width * ppm / 2
    offset = np.array([-axis[1], axis[0]]) * side * depth * ppm
    return dict(corners_px=np.asarray((first, second, second + offset, first + offset)).round(1).tolist(),
                anchors_px=np.asarray((a, b)).round(1).tolist(),
                spans_px=np.asarray(spans).round(1).tolist())


def fit_occluded_outline(image, support, width, depth):
    """Fit a bay from two short observed Ls."""
    outline, _ = short_outline(image, support, width, depth)
    return outline


def strip_evidence(gray, valid, first, last):
    """Count distinct positions where a strip separates two visible flanks."""
    first,last=np.asarray(first,np.float32),np.asarray(last,np.float32)
    axis=last-first
    length=float(np.linalg.norm(axis))
    count=int(length/1.6)+1
    if count<6:
        return [],0.,0.
    axis/=length
    normal=np.array([-axis[1],axis[0]],np.float32)
    points=np.linspace(first,last,count,dtype=np.float32)
    tracks=points[None,:,:]+np.arange(-8,9,dtype=np.float32)[:,None,None]*normal
    x,y=tracks[:,:,0],tracks[:,:,1]
    values=cv2.remap(gray,x,y,cv2.INTER_LINEAR,borderMode=cv2.BORDER_CONSTANT)
    owned=cv2.remap(valid,x,y,cv2.INTER_NEAREST,borderMode=cv2.BORDER_CONSTANT)>0
    lo_core=np.minimum(values[4:11],values[6:13])
    hi_core=np.maximum(values[4:11],values[6:13])
    core=np.clip(values[5:12],lo_core,hi_core)
    lo=(values[:7]+values[1:8])*.5
    hi=(values[9:16]+values[10:17])*.5
    good=cv2.erode(np.uint8(owned), np.ones((11,1),np.uint8))[5:12]>0
    available=np.any(good,axis=0)
    hits=np.any(good&((np.minimum(lo,hi)-core>=12)|(core-np.maximum(lo,hi)>=12)),axis=0)
    spans=supported_spans(points,hits)
    measured=min(length,sum(float(np.linalg.norm(np.asarray(b)-a))+length/(count-1) for a,b in spans))
    return spans,measured,float(available.sum()*length/(count-1))


def edge_corner(gray, valid, anchor, axis, side, width, depth, ppm):
    normal=np.array([-axis[1],axis[0]])*side
    end=anchor+axis*width*ppm
    caps,cap_length,cap_visible=strip_evidence(gray,valid,anchor,end)
    rails,rail_length,rail_visible=strip_evidence(gray,valid,anchor,anchor+normal*min(depth,.21)*ppm)
    if cap_length<.70*width*ppm or rail_length<.09*ppm:
        return None
    if min(np.linalg.norm(np.asarray(p)-anchor) for span in rails for p in span)>6.:
        return None
    outline=reference_outline(anchor,end,axis,side,width,depth,ppm,caps+rails)
    outline['basis']='edge_corner'
    completeness = (cap_length + rail_length) / (cap_visible + rail_visible)
    return outline, .65 + .14 * cap_length / (width * ppm) + .21 * completeness


def visible_edge_support(gray, valid, outline):
    points=np.asarray(outline['corners_px'],np.float32)
    measured_total = visible_total = 0.
    for a,b in zip(points,np.roll(points,-1,axis=0)):
        direction=b-a
        length=np.linalg.norm(direction)
        # Corners can be cut at the mask, but an exposed, visibly empty rail
        # cannot be filled from the dimensions alone.
        _,measured,visible=strip_evidence(gray,valid,a+.08*direction,b-.08*direction)
        if visible >= .24 * length:
            # In a verified two-corner fit the mask can cut through a tape
            # arm. Keep the strict support requirement on exposed edges.
            minimum = .42 if outline.get('basis') == 'paired_corners' and visible < .40 * length else .55
            if measured < minimum * visible:
                return None
            measured_total += min(visible, measured)
            visible_total += visible
    return measured_total / visible_total if visible_total else 1.


def visible_edges_agree(gray, valid, outline):
    return visible_edge_support(gray, valid, outline) is not None


def choose_outline(hypotheses, offset):
    if not hypotheses:
        return None,False
    hypotheses.sort(reverse=True,key=lambda item:item[0])
    score,outline=hypotheses[0]
    if any(score-other_score<.05 and match_corners(outline['corners_px'],other['corners_px']) is None
           for other_score,other in hypotheses[1:]):
        return None,True
    return offset_outline(outline, offset),False


def offset_outline(outline, offset):
    return {key: (np.asarray(value) + offset).round(1).tolist() if key.endswith('_px') else value
            for key, value in outline.items()}


def fit_strip_center(gray, valid, start, end):
    """Fit a line to the centers of locally supported tape cross-sections."""
    delta = end - start
    length = np.linalg.norm(delta)
    axis = delta / length
    normal = np.array([-axis[1], axis[0]], dtype=np.float32)
    points = np.linspace(start, end, int(length / 2) + 1, dtype=np.float32)
    tracks = points[None, :, :] + np.arange(-8, 9, dtype=np.float32)[:, None, None] * normal
    x, y = tracks[:, :, 0], tracks[:, :, 1]
    values = cv2.remap(gray, x, y, cv2.INTER_LINEAR)
    owned = cv2.remap(valid, x, y, cv2.INTER_NEAREST) > 0
    core = (values[4:11] + 2 * values[5:12] + values[6:13]) * .25
    lo = (values[:7] + values[1:8]) * .5
    hi = (values[9:16] + values[10:17]) * .5
    available = cv2.erode(np.uint8(owned), np.ones((11, 1), np.uint8))[5:12] > 0
    contrast = np.maximum(np.minimum(lo, hi) - core, core - np.maximum(lo, hi))
    weight = np.maximum(contrast - 12., 0.) * available
    keep = weight.max(axis=0) > 0
    if np.count_nonzero(keep) < 6:
        return None
    shifts = np.arange(-3, 4) @ weight[:, keep] / weight[:, keep].sum(axis=0)
    samples = points[keep] + shifts[:, None] * normal
    vx, vy, x0, y0 = cv2.fitLine(samples.astype(np.float32), cv2.DIST_L1, 0, .01, .01).ravel()
    fitted = np.array([vx, vy])
    if abs(fitted @ axis) < .994:
        return None
    return np.array([x0, y0]), fitted * np.sign(fitted @ axis)


def refine_edge_corner(gray, valid, outline, width, depth, ppm):
    start, end = np.asarray(outline['anchors_px'])
    axis = (end - start) / np.linalg.norm(end - start)
    normal = np.array([-axis[1], axis[0]])
    side = np.sign(normal @ (np.asarray(outline['corners_px'][3]) - start))
    cap = fit_strip_center(gray, valid, start, end)
    rail = fit_strip_center(gray, valid, start, start + normal * side * min(depth, .21) * ppm)
    if cap is None or rail is None or abs(cap[1] @ rail[1]) > .17:
        return outline
    cross, rail_axis = rail
    point, heading = cap
    perpendicular = np.array([-heading[1], heading[0]])
    corner = cross + ((point - cross) @ perpendicular) / (rail_axis @ perpendicular) * rail_axis
    if np.linalg.norm(corner - start) > 5.:
        return outline
    refined = edge_corner(gray, valid, corner, heading, side, width, depth, ppm)
    return refined[0] if refined and visible_edges_agree(gray, valid, refined[0]) else outline


def merged_edges(gray, mark, width_px):
    """Join collinear fragments and retain both long sides and short returns."""
    lines = cv2.HoughLinesP(mark, 1, np.pi / 180, 12, minLineLength=10, maxLineGap=11)
    segments = [] if lines is None else list(lines.reshape(-1, 2, 2))
    detected = cv2.createLineSegmentDetector().detect(gray)[0]
    if detected is not None:
        segments.extend(detected.reshape(-1, 2, 2))
    starts = np.empty((90, 2))
    axes = np.empty_like(starts)
    normals = np.empty_like(starts)
    lengths = np.empty(len(starts))
    count = 0
    for segment in sorted(segments, key=lambda pair: -np.linalg.norm(pair[1] - pair[0])):
        a, b = np.asarray(segment, dtype=float)
        delta = b - a
        length = np.linalg.norm(delta)
        if length < 9:
            break
        axis = delta / length
        da, db = a - starts[:count], b - starts[:count]
        direction, normal = axes[:count], normals[:count]
        perpendicular = np.maximum(abs((da * normal).sum(axis=1)), abs((db * normal).sum(axis=1)))
        along_a, along_b = (da * direction).sum(axis=1), (db * direction).sum(axis=1)
        lo, hi = np.minimum(along_a, along_b), np.maximum(along_a, along_b)
        same = np.flatnonzero((abs(direction @ axis) >= .994) & (perpendicular <= 4)
                              & (lo <= lengths[:count] + 18) & (hi >= -18))
        if same.size:
            index = same[0]
            left = min(0., lo[index])
            starts[index] += left * axes[index]
            lengths[index] = max(lengths[index], hi[index]) - left
        elif count < len(starts):
            starts[count], axes[count], normals[count], lengths[count] = a, axis, [-axis[1],axis[0]], length
            count += 1
    order = np.argsort(-np.minimum(lengths[:count], width_px), kind='stable')
    return [(starts[i], axes[i], lengths[i]) for i in order]


def long_edge_hypotheses(gray, valid, lines, width, depth, ppm):
    width_px = width * ppm
    ranked = []
    for start, axis, length in lines:
        if length < .42 * width_px:
            break
        lo, hi = start, start + axis * min(length, width_px)
        _, measured, visible = strip_evidence(gray, valid, lo, hi)
        if measured >= .39 * width_px and measured >= .58 * visible:
            ranked.append((measured, start, axis, length))
    for _, start, axis, length in sorted(ranked, key=lambda entry: -entry[0])[:14]:
        normal = np.array([-axis[1], axis[0]])
        seeds = []
        for cross, other_axis, other_length in lines:
            if abs(axis @ other_axis) > .22:
                continue
            distance = ((start-cross) @ normal) / (other_axis @ normal)
            if not -7 <= distance <= other_length + 7:
                continue
            anchor = cross + distance * other_axis
            position = (anchor-start) @ axis
            if -9 <= position <= length - .48 * width_px:
                seeds.append((anchor, axis))
            if .48 * width_px <= position <= length + 9:
                seeds.append((anchor, -axis))
        end = start + length * axis
        seeds.extend((point-direction*extension, direction)
                     for point, direction in ((start, axis), (end, -axis))
                     for extension in (0., 4., 8.))
        tried = []
        for point, heading in seeds:
            if any(np.linalg.norm(point-old) < 2 and heading @ direction > .99
                   for old, direction in tried):
                continue
            tried.append((point, heading))
            for side in (-1, 1):
                candidate = edge_corner(gray, valid, point, heading, side, width, depth, ppm)
                if candidate:
                    yield candidate[1], candidate[0]


def short_outline(image, support, width, depth):
    size = support.shape[0]
    ppm = size / 4
    center = size // 2
    radius = round(1.05 * ppm)
    left, right = center - radius, center + radius
    patch = image[left:right,left:right]
    owned = np.uint8(support[left:right,left:right])
    blind_distance = cv2.distanceTransform(owned, cv2.DIST_L2, 3)
    gray = cv2.cvtColor(patch,cv2.COLOR_BGR2GRAY)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (11, 11))
    dark = cv2.morphologyEx(gray, cv2.MORPH_BLACKHAT, kernel)
    light = cv2.morphologyEx(gray, cv2.MORPH_TOPHAT, kernel)
    contrast = np.maximum(dark, light)
    mark = np.uint8((owned > 0) & (blind_distance < .43 * ppm)
                    & (contrast > np.maximum(12, .14 * gray)))*255
    gray_float = gray.astype(np.float32)
    valid = owned*255
    line_mark = np.uint8((owned > 0) & (blind_distance < .48 * ppm)
                         & (contrast > np.maximum(9, .075 * gray))) * 255
    lines = merged_edges(gray, line_mark, width * ppm)
    hypotheses = list(long_edge_hypotheses(gray_float, valid, lines, width, depth, ppm))

    rays = spatial_rays(mark, contrast)

    def short_corner(observed):
        point, axes = observed
        spans = []
        for direction, run in axes:
            finish = point + direction * min(20., run)
            start = point + direction * 2
            fresh, measured, visible = strip_evidence(gray_float,valid,start,finish)
            if measured<5 or measured<.53*visible:
                return None
            spans.extend(fresh)
        return point, axes, spans

    # Only form corners from line endpoints that are close in the image.
    cells = defaultdict(set)
    for i, ray in enumerate(rays):
        for point in ray[1:3]:
            x, y = np.floor(point / 16).astype(int)
            for dx in (0, 1):
                for dy in (0, 1):
                    cells[x + dx, y + dy].add(i)
    ray_pairs = {pair for members in cells.values()
                 for pair in combinations(sorted(members), 2)}
    corners = []
    verified_cells = defaultdict(list)
    for first, second in sorted(ray_pairs):
        observed = observed_corner(rays[first],rays[second],len(patch))
        if observed is None:
            continue
        point, arms = observed
        cell = tuple(np.floor(point / 4).astype(int))
        heading = arms[0][0] + arms[1][0]
        if any(np.linalg.norm(point - prior) < 2.5 and heading @ direction > 1.90
               for prior, direction in verified_cells[cell]):
            continue
        corner = short_corner(observed)
        if corner is not None:
            corners.append(corner)
            verified_cells[cell].append((point, heading))

    for point,arms,_ in corners:
        for cap,rail in (arms,arms[::-1]):
            axis=cap[0]
            normal=np.array([-axis[1],axis[0]])
            side=1 if normal@rail[0]>0 else -1
            candidate=edge_corner(gray_float,valid,point,axis,side,width,depth,ppm)
            if candidate:
                outline,score=candidate
                hypotheses.append((score,outline))
    for (a, arms, spans), (b, other, other_spans) in combinations(corners, 2):
        distance = np.linalg.norm(b - a)
        if not .87 * width * ppm <= distance <= 1.10 * width * ppm:
            continue
        axis = (b - a) / distance
        cap_a = int(arms[1][0] @ axis > arms[0][0] @ axis)
        cap_b = int(other[1][0] @ axis < other[0][0] @ axis)
        rail_a, rail_b = arms[1 - cap_a][0], other[1 - cap_b][0]
        agreement = min(axis @ arms[cap_a][0], -axis @ other[cap_b][0], rail_a @ rail_b)
        if agreement < .91 or max(abs(axis @ rail_a), abs(axis @ rail_b)) > .36:
            continue
        # The baseline between the two corners must contain tape wherever
        # the camera can see it. An occlusion may cover the middle.
        cap_spans,measured,visible=strip_evidence(gray_float,valid,a+.14*(b-a),b-.14*(b-a))
        if visible>10 and measured<.54*visible:
            continue
        strong_u = measured >= .46*distance and min(arms[1 - cap_a][1], other[1 - cap_b][1]) >= .12 * ppm
        side = 1 if np.array([-axis[1], axis[0]]) @ (rail_a + rail_b) > 0 else -1
        outline = reference_outline(a, b, axis, side, width, depth, ppm, spans+other_spans+cap_spans)
        outline['basis']='paired_corners'
        fill = np.zeros_like(owned)
        cv2.fillConvexPoly(fill, np.rint(outline['corners_px']).astype(np.int32), 1)
        if not strong_u and np.count_nonzero(fill & (owned == 0)) < .35 * np.count_nonzero(fill):
            continue
        score = .69*agreement+.27*min(1.,measured/distance)-.25*abs(distance/ppm-width)
        hypotheses.append((score, outline))
    # A search crop limits feature extraction only. Predicting an edge outside
    # the crop does not make it invisible to the cameras.
    full_gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY).astype(np.float32)
    full_valid = np.uint8(support) * 255
    checked = []
    for score, outline in hypotheses:
        agreement = visible_edge_support(full_gray, full_valid, offset_outline(outline, left))
        if agreement is not None:
            checked.append((.25 * score + .75 * agreement, outline))
    outline, ambiguous = choose_outline(checked,left)
    if outline and outline['basis'] == 'edge_corner':
        outline = refine_edge_corner(full_gray, full_valid, outline, width, depth, ppm)
    return outline, ambiguous


class OccludedOutlineTrack:
    """Only display a reference corroborated on two independent exposures."""
    def __init__(self, executor=None):
        self.executor=executor
        self.search_job=None
        self.reset()

    def reset(self):
        self.last = None
        self.confirmed = None
        self.last_frame = None
        self.conflicted = False
        self.last_search = None

    def locate(self, image, support, width, depth, epoch, seq, stamp, tape=None):
        if self.last_frame and self.last_frame[0] == epoch and (
                seq <= self.last_frame[1] or stamp <= self.last_frame[2]):
            return None
        prior = self.last or self.confirmed
        ppm = image.shape[0] / 4
        outline = outline_from_pair(tape, width, depth, ppm)
        if outline is not None:
            outline=remeasure_occluded_outline(image,support,dict(outline,basis='paired_corners'))
        if outline and tape.get('reference_alternatives'):
            for seed in tape['reference_alternatives']:
                other = refresh_tape(image, support, seed, expected_width_m=width)
                alternate = outline_from_pair(other, width, depth, ppm)
                if alternate is not None:
                    alternate=remeasure_occluded_outline(image,support,dict(alternate,basis='paired_corners'))
                if alternate and match_corners(outline['corners_px'], alternate['corners_px']) is None:
                    self.update(None, epoch, seq, stamp)
                    self.confirmed = None
                    self.conflicted = True
                    return None
        if prior and prior[0] == epoch and 0 < stamp-prior[2] <= .8:
            tracked=remeasure_occluded_outline(image,support,prior[3])
            if outline and tracked and match_corners(outline['corners_px'],tracked['corners_px']) is None:
                self.update(None,epoch,seq,stamp)
                self.confirmed = None
                self.conflicted=True
                return None
            outline=outline or tracked
        candidate,ambiguous=self.search(image,support,width,depth,epoch,stamp,bool(outline))
        if candidate is not None or ambiguous:
            if ambiguous:
                self.update(None, epoch, seq, stamp)
                self.confirmed = None
                self.conflicted = True
                return None
            if candidate and outline and match_corners(outline['corners_px'],candidate['corners_px']) is None:
                self.update(candidate,epoch,seq,stamp)
                self.confirmed = None
                self.conflicted=True
                return None
            outline=outline or candidate
        return self.update(outline, epoch, seq, stamp)

    def search(self,image,support,width,depth,epoch,stamp,tracking):
        candidate,ambiguous=None,False
        if self.search_job is not None:
            source,issued,job=self.search_job
            if not job.done():
                return None,False
            self.search_job=None
            if source==epoch and 0<=stamp-issued<=2.:
                proposal,uncertain=job.result()
                if proposal is not None:
                    candidate=remeasure_occluded_outline(image,support,proposal)
                ambiguous=uncertain and stamp-issued<=.55
        if (self.last_search is None or self.last_search[0]!=epoch
                or stamp-self.last_search[1]>=(1.20 if tracking or candidate else .12)):
            self.last_search=epoch,stamp
            if self.executor is None:
                return short_outline(image,support,width,depth)
            self.search_job=epoch,stamp,self.executor.submit(short_outline,image,support,width,depth)
        return candidate,ambiguous

    def update(self, outline, epoch, seq, stamp):
        if self.last_frame and self.last_frame[0] == epoch and (
                seq <= self.last_frame[1] or stamp <= self.last_frame[2]):
            return None
        self.last_frame = epoch, seq, stamp
        self.conflicted = False
        prior = self.last
        self.last = (epoch,seq,stamp,outline) if outline is not None else None
        confirmed = self.confirmed
        if confirmed and (confirmed[0] != epoch or stamp - confirmed[2] > .8):
            self.confirmed = confirmed = None
        if outline is None:
            return None
        consecutive = prior and prior[0] == epoch and seq > prior[1] and 0 < stamp - prior[2] <= .55
        if confirmed and match_corners(confirmed[3]['corners_px'], outline['corners_px']) is not None:
            self.confirmed = self.last
            return outline
        if consecutive and match_corners(prior[3]['corners_px'], outline['corners_px']) is not None:
            self.confirmed = self.last
            return outline
        self.conflicted = bool(consecutive or confirmed)
        self.confirmed = None
        return None


def remeasure_occluded_outline(image, support, previous):
    """Track the short visible fragments in the current exposure."""
    gray = cv2.cvtColor(image,cv2.COLOR_BGR2GRAY).astype(np.float32)
    valid = np.uint8(support)*255
    anchors = np.asarray(previous['anchors_px'], dtype=float)
    corners = np.asarray(previous['corners_px'], dtype=float)
    basis=previous.get('basis','paired_corners')
    if basis=='edge_corner':
        axis=anchors[1]-anchors[0]
        length=np.linalg.norm(axis)
        axis/=length
        rail=corners[3]-corners[0]
        side=1 if np.array([-axis[1],axis[0]])@rail>0 else -1
        ppm=image.shape[0]/4
        depth = np.linalg.norm(rail) / ppm
        normal = np.array([-axis[1],axis[0]])
        for shift in ((0.,0.), (0.,-2.), (0.,2.), (-2.,0.), (2.,0.)):
            start = anchors[0] + shift[0] * axis + shift[1] * normal
            result = edge_corner(gray,valid,start,axis,side,length/ppm,depth,ppm)
            if result and visible_edges_agree(gray,valid,result[0]):
                return result[0]
        return None
    axis = anchors[1] - anchors[0]
    axis /= np.linalg.norm(axis)
    side = corners[3] - corners[0]
    side /= np.linalg.norm(side)
    arms = [(anchors[0], axis), (anchors[0], side), (anchors[1], -axis), (anchors[1], side)]
    for offset in ([0,0],[2,0],[-2,0],[0,2],[0,-2],[4,0],[-4,0],[0,4],[0,-4],
                   [2,2],[-2,2],[2,-2],[-2,-2]):
        visible = []
        for anchor, direction in arms:
            fresh, measured, owned = strip_evidence(gray, valid, anchor + offset + direction * 2,
                                                     anchor + offset + direction * 22)
            if not fresh or measured < 7 or measured < .55 * owned:
                break
            visible.extend(fresh)
        else:
            outline=dict(corners_px=(corners+offset).round(1).tolist(),
                         anchors_px=(anchors+offset).round(1).tolist(),spans_px=visible,basis=basis)
            if visible_edges_agree(gray,valid,outline):
                return outline
    return None
