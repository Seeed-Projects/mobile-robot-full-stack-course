"""Pixel-space dark-tape diagnostics for a light planar floor."""
import math

import cv2
import numpy as np


def dark_band_profile(samples, valid, index, shoulder, minimum_contrast, relative_contrast):
    """Require a four-pixel contiguous dark core and two visible floor shoulders.

    The width refers to the 600px BEV raster, about 27mm at 150px/m.
    A dark pixel or a narrow wire can have strong contrast without owning that
    transverse run. Retain only the samples with direct visible support.
    """
    left = samples[index-shoulder:index-shoulder+2].astype(np.float32)
    right = samples[index+shoulder-1:index+shoulder+1].astype(np.float32)
    background = np.minimum(left.mean(axis=0), right.mean(axis=0))
    core = samples[index-2:index+3].astype(np.float32)
    middle = np.min(core[1:4],axis=0)
    contrast = background-middle
    threshold = np.maximum(minimum_contrast,relative_contrast*background)
    visible_core = valid[index-2:index+3]
    strong = (background-core > .58*contrast) & visible_core
    worn_band = ((background-core >= np.maximum(threshold,.28*contrast)) & visible_core).all(axis=0)
    wide = strong[:4].all(axis=0) | strong[1:].all(axis=0) | worn_band
    shoulders = (valid[index-shoulder:index-shoulder+2].all(axis=0)
                 & valid[index+shoulder-1:index+shoulder+1].all(axis=0))
    return shoulders & wide & (middle<157) & (contrast>=threshold)


def stripe_support(gray, valid, a, b):
    """Fraction of the edge with a dark band flanked by two brighter bands."""
    a, b = np.array(a,dtype=np.float32), np.array(b,dtype=np.float32)
    unit = b-a
    length = float(np.linalg.norm(unit))
    if length < 24:
        return 0.0
    normal = np.array([-unit[1],unit[0]])/length
    centres = a+np.linspace(.12,.88,33,dtype=np.float32)[:,None]*unit
    offsets = np.arange(-20,21,dtype=np.float32)
    tracks = centres[None,:,:]+offsets[:,None,None]*normal
    xs, ys = tracks[:,:,0], tracks[:,:,1]
    samples = cv2.remap(gray,xs,ys,cv2.INTER_LINEAR,borderMode=cv2.BORDER_CONSTANT)
    eligible = cv2.remap(valid,xs,ys,cv2.INTER_NEAREST,borderMode=cv2.BORDER_CONSTANT)>0
    supported = np.zeros(len(centres),dtype=bool)
    for shift in range(-8,9,2):
        k = 20+shift
        for half in (4,7,10):
            supported |= dark_band_profile(samples,eligible,k,half,12,.13)
    return float(supported.mean())


def order_corners(points):
    center = points.mean(axis=0)
    angles = np.arctan2(points[:,1]-center[1],points[:,0]-center[0])
    return points[np.argsort(angles)]


def intersect_lines(first, second):
    a, u = first
    b, v = second
    divisor = u[0]*v[1]-u[1]*v[0]
    if abs(divisor)<.70:
        return None
    delta = b-a
    return a + ((delta[0]*v[1]-delta[1]*v[0])/divisor)*u


def quadrilateral_from_segments(gray, valid, segments):
    """Accept a seam-gapped target only if all four sides have tape evidence."""
    edges = []
    for x,y,u,v,length in segments:
        a, b = np.array([x,y],dtype=float),np.array([u,v],dtype=float)
        axis = (b-a)/np.linalg.norm(b-a)
        if any(abs(axis @ other[1])>.984 and abs(np.dot(a-other[0], [-axis[1],axis[0]]))<8
               for other in edges):
            continue
        edges.append((a,axis,b,length))
    pairs = []
    for i,e in enumerate(edges):
        for f in edges[i+1:]:
            gap = abs(np.dot(f[0]-e[0],[-e[1][1],e[1][0]]))
            if abs(e[1] @ f[1])>=.971 and 36<=gap<=345:
                pairs.append((e,f))
    coarse = []
    for i,(a,b) in enumerate(pairs):
        for d,e in pairs[i+1:]:
            if abs(a[1] @ d[1])>.28:
                continue
            corner_pairs = ((a,d),(b,d),(b,e),(a,e))
            corners = [intersect_lines(x[:2],y[:2]) for x,y in corner_pairs]
            if any(x is None for x in corners):
                continue
            quad = np.asarray(corners,dtype=float)
            if not np.isfinite(quad).all():
                continue
            if (np.min(quad)<10 or np.max(quad[:,0])>=gray.shape[1]-10
                    or np.max(quad[:,1])>=gray.shape[0]-10):
                continue
            sides = []
            for j,line in enumerate((d,b,e,a)):
                first,last = quad[j],quad[(j+1)%4]
                length = np.linalg.norm(last-first)
                if not 38<=length<=360:
                    break
                unit = (last-first)/length
                bounds = sorted((np.dot(line[0]-first,unit),np.dot(line[2]-first,unit)))
                overlap = max(0,min(length,bounds[1])-max(0,bounds[0]))/length
                if overlap<.32:
                    break
                sides.append(overlap)
            if len(sides)==4:
                coarse.append((min(sides),quad))
    coarse.sort(key=lambda item:item[0],reverse=True)
    for _,quad in coarse[:9]:
        scores = [stripe_support(gray,valid,q,quad[(i+1)%4]) for i,q in enumerate(quad)]
        if min(scores)>=.69 and np.mean(scores)>=.78:
            return [{"corners_px":quad.round(1).tolist(),"quality":round(float(np.mean(scores)),2),
                     "source":"black_tape","evidence":"four_stripe_segments"}]
    return []


def detect_black_tape(image, support):
    """Return polygon candidates and paint-like dark segments in image pixels.

    A polygon requires a rectangular hole, four supported tape edges and an
    outside ground-coverage mask. It is a preview hypothesis, with no heading.
    """
    if image.ndim != 3 or image.shape[2] != 3 or support.shape != image.shape[:2]:
        raise ValueError("Expected a color image and matched preview support")
    valid = np.uint8(support != 0)*255
    valid = cv2.erode(valid,np.ones((5,5),np.uint8))
    gray = cv2.medianBlur(cv2.cvtColor(image,cv2.COLOR_BGR2GRAY),3)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(23,23))
    smooth_background = cv2.morphologyEx(gray,cv2.MORPH_CLOSE,kernel).astype(np.float32)
    mark = np.uint8((gray < 157) & (smooth_background-gray>np.maximum(12,.11*smooth_background))
                    & (valid > 0))*255
    contours_input = cv2.morphologyEx(mark,cv2.MORPH_CLOSE,np.ones((5,5),np.uint8))
    contours, hierarchy = cv2.findContours(contours_input.copy(),cv2.RETR_CCOMP,cv2.CHAIN_APPROX_SIMPLE)
    candidates = []
    if hierarchy is not None:
        canvas_area = image.shape[0]*image.shape[1]
        for index,contour in enumerate(contours):
            if hierarchy[0,index,3] < 0:
                continue
            area = cv2.contourArea(contour)
            if not 1350 <= area <= canvas_area*.46:
                continue
            perimeter = cv2.arcLength(contour,True)
            quad = None
            for precision in (.017,.025,.035,.050):
                fit = cv2.approxPolyDP(contour,precision*perimeter,True)
                if len(fit)==4 and cv2.isContourConvex(fit):
                    quad = order_corners(fit[:,0].astype(np.float32))
                    break
            if quad is None:
                continue
            edges = np.roll(quad,-1,axis=0)-quad
            sizes = np.linalg.norm(edges,axis=1)
            if min(sizes)<34 or max(sizes)>390 or max(sizes)/min(sizes)>3.2:
                continue
            directions = edges/sizes[:,None]
            if np.max(np.abs(np.sum(directions*np.roll(directions,-1,axis=0),axis=1)))>.33:
                continue
            if min(sizes[0]/sizes[2],sizes[2]/sizes[0],sizes[1]/sizes[3],sizes[3]/sizes[1]) < .69:
                continue
            score = [stripe_support(gray,valid,quad[i],quad[(i+1)%4]) for i in range(4)]
            if min(score)<.51 or np.mean(score)<.66:
                continue
            center = quad.mean(axis=0)
            if any(np.linalg.norm(center-q)<19 for _,q,_ in candidates):
                continue
            candidates.append((float(np.mean(score)),center,quad))
    candidates.sort(key=lambda r:r[0],reverse=True)
    outlines = [{"corners_px":q.round(1).tolist(),"quality":round(score,2),"source":"black_tape"}
                for score,_,q in candidates[:6]]

    tape = cv2.HoughLinesP(contours_input,1,math.pi/180,27,minLineLength=29,maxLineGap=10)
    segments = []
    if tape is not None:
        rays = tape.reshape(-1,4)
        lengths = np.linalg.norm(rays[:,2:]-rays[:,:2],axis=1)
        selected_axes = []
        for i in np.argsort(lengths)[::-1][:92]:
            a,b,c,d = map(int,rays[i])
            start = np.array([a,b],dtype=float)
            direction = (rays[i,2:]-start)/lengths[i]
            normal = np.array([-direction[1],direction[0]])
            if any(abs(direction @ axis)>.995 and abs((start-origin) @ normal)<7
                   for origin,axis in selected_axes):
                continue
            if stripe_support(gray,valid,(a,b),(c,d))>=.49:
                segments.append([a,b,c,d,round(float(lengths[i]),1)])
                selected_axes.append((start,direction))
                if len(segments)>=15:
                    break
    if not outlines and len(segments)>=4:
        outlines = quadrilateral_from_segments(gray,valid,segments)
    return segments,outlines
