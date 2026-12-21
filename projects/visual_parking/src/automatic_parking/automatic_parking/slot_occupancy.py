"""Spatial and temporal obstacle evidence for one stationary parking request."""
import numpy as np
from scipy.spatial import cKDTree


SCAN_COUNT = 5
CONFIRM_SCANS = 3
VOXEL_M = .025
CLUSTER_LINK_M = .065


def slot_clusters(xyz, corners, ground_band=.035, max_height=1.):
    """Find clusters intersecting the polygon, with support in separate 3D voxels."""
    points = np.asarray(xyz,dtype=float).reshape(-1,3)
    corners = np.asarray(corners,dtype=float).reshape(4,2)
    lo,hi = corners.min(axis=0)-.08,corners.max(axis=0)+.08
    near = ((points[:,:2]>=lo)&(points[:,:2]<=hi)).all(axis=1)
    points = points[near & (points[:,2]>ground_band) & (points[:,2]<=max_height)]
    if not len(points):
        return []
    sides = np.roll(corners,-1,axis=0)-corners
    offsets = points[:,None,:2]-corners
    cross = sides[:,0]*offsets[:,:,1]-sides[:,1]*offsets[:,:,0]
    inside = (cross>=0).all(axis=1)|(cross<=0).all(axis=1)
    _, groups, counts = np.unique(np.floor(points/VOXEL_M).astype(int),axis=0,return_inverse=True,return_counts=True)
    groups = groups.reshape(-1)
    centers = np.column_stack([np.bincount(groups,weights=axis)/counts for axis in points.T])
    inside_per_voxel = np.bincount(groups,weights=inside,minlength=len(counts))
    parent = list(range(len(centers)))

    def root(i):
        while parent[i]!=i:
            parent[i]=parent[parent[i]]
            i=parent[i]
        return i

    for left,right in cKDTree(centers).query_pairs(CLUSTER_LINK_M,output_type='ndarray'):
        parent[root(left)] = root(right)
    components = {}
    for index in range(len(centers)):
        components.setdefault(root(index),[]).append(index)
    result = []
    for indices in components.values():
        supported = [index for index in indices if inside_per_voxel[index]>0]
        if len(supported)<3 or len(indices)<4 or int(counts[indices].sum())<6:
            continue
        extent = float(np.linalg.norm(np.ptp(centers[indices],axis=0)))
        if extent < .055:
            continue
        result.append({'xy_m':centers[supported,:2].mean(axis=0).tolist(),
                       'inside_voxels':len(supported),'points':int(counts[indices].sum()),'extent_m':round(extent,3)})
    return sorted(result,key=lambda c:-c['inside_voxels'])[:8]


def confirm_clusters(scans):
    """Count support at a common location from distinct new scans."""
    centers = [np.asarray([c['xy_m'] for c in frame]).reshape(-1,2) for frame in scans]
    best = 0
    for frame in centers:
        for point in frame:
            best = max(best,sum(bool(np.any(np.linalg.norm(other-point,axis=1)<=.10)) for other in centers))
    if best>=CONFIRM_SCANS:
        state = 'occupied_candidate'
    elif len(scans)<SCAN_COUNT or best:
        state = 'inconclusive'
    else:
        state = 'no_cluster'
    return {'state':state,'scans':len(scans),'supporting_scans':best}
