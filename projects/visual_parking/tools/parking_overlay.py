"""Read-only BEV overlay geometry in base_footprint coordinates."""
import numpy as np

from automatic_parking.parking_math import rectangular_samples
from automatic_parking.ray_evidence import RayEvidenceGrid

PIXELS_PER_M = 150
CENTER_PX = 300
GROUND_BAND_M = .035
MAX_OBSTACLE_Z_M = 1.0
MAX_CLOUD_AGE_S = .40
MAX_RECEIVE_SKEW_S = .28


def body_coordinates(xyz, tf):
    rotation = np.asarray(tf['quaternion_xyzw'], dtype=float)
    vector = rotation[:3]
    twice_cross = 2 * np.cross(vector, xyz)
    return xyz + rotation[3] * twice_cross + np.cross(vector, twice_cross) + tf['translation_m']


def project_body_cloud(xyz):
    x, y, z = xyz.T
    return np.column_stack((CENTER_PX - y * PIXELS_PER_M, CENTER_PX - x * PIXELS_PER_M, z))


def candidate_floor_heights(xyz, mount, tf):
    """Return heights above the plausible floor for diagnostics when available."""
    floor = (mount or {}).get('mount_height_candidate') or {}
    if not tf or not floor.get('usable') or not floor.get('agrees_with_reference_height'):
        return xyz, 'nominal'
    foot = body_coordinates(np.array([[0,0,-floor['height_z_m']]]),tf)[0]
    normal = body_coordinates(np.asarray([floor['normal_xyz']]),tf)[0]-tf['translation_m']
    corrected = np.column_stack((xyz[:,:2],(xyz-foot) @ normal))
    return corrected, 'height_prior_candidate'


def pose_ground(center_px):
    u, v = center_px
    return (CENTER_PX - v) / PIXELS_PER_M, (CENTER_PX - u) / PIXELS_PER_M


def scene_evidence(preview, xyz, dimensions, clearance, origin):
    if preview is None or xyz is None:
        return {'slot': 'unknown', 'swept_path': 'unknown'}
    corners = np.asarray([pose_ground(p) for p in preview['slot_corners_px']])
    back = corners[1:3].mean(axis=0)
    entrance = corners[[0, 3]].mean(axis=0)
    direction = back - entrance
    grid = RayEvidenceGrid(xyz, origin, dimensions, ground_band=GROUND_BAND_M, max_height=MAX_OBSTACLE_Z_M)
    region = rectangular_samples(corners.mean(axis=0), np.arctan2(direction[1], direction[0]),
                                 np.linalg.norm(direction), preview['width_nominal_m'], grid.cell / 2)
    route = [(*pose_ground(p['center_px']), p['heading_rad'], p['phase']) for p in preview['poses']]
    slot = grid.evaluate(region)
    path = None
    if route:
        length, width = (size + 2 * clearance for size in dimensions[:2])
        swept = np.concatenate([rectangular_samples((x,y),yaw,length,width,grid.cell/2)
                                for x,y,yaw,_ in route])
        path = grid.evaluate(swept, dimensions, route[0][:3])
    return {'slot': slot['state'], 'swept_path': path['state'] if path else 'unknown',
            'slot_cells': slot, 'path_cells': path}


def overlay_points(projected, slot_corners, display_limit):
    """Count all returns in view, then sample each visible class independently."""
    xy = projected[:, :2]
    cloud = projected[((xy >= 0) & (xy < 2 * CENTER_PX)).all(axis=1) & (projected[:, 2] <= MAX_OBSTACLE_Z_M)]
    classes = np.zeros(len(cloud), dtype=np.int8)
    if slot_corners is not None:
        corners = np.asarray(slot_corners)
        edges = np.roll(corners, -1, axis=0) - corners
        delta = cloud[:, None, :2] - corners
        side = edges[:, 0] * delta[:, :, 1] - edges[:, 1] * delta[:, :, 0]
        inside = (side >= 0).all(axis=1) | (side <= 0).all(axis=1)
        z = cloud[:, 2]
        classes[inside] = 3
        classes[inside & (abs(z) <= GROUND_BAND_M)] = 1
        classes[inside & (z > GROUND_BAND_M) & (z <= MAX_OBSTACLE_Z_M)] = 2
    names = ('outside', 'ground', 'raised', 'other')
    counts = dict(zip(names, np.bincount(classes, minlength=len(names)).tolist()))
    dots = []
    for category, limit in enumerate(display_limit):
        points = cloud[classes == category]
        if len(points) > limit:
            points = points[np.linspace(0, len(points) - 1, limit, dtype=int)]
        dots.extend(np.column_stack((points, np.full(len(points), category))).round(3).tolist())
    return {'dots': dots, 'counts': counts if slot_corners is not None else None}


def demo_cloud(slot_corners, box_inside):
    """Generate square-box and floor returns on the archived slot for a labeled demo."""
    rng = np.random.default_rng(182)
    floor_px = rng.uniform(24, 576, (900, 2))
    ground = np.column_stack((floor_px, rng.normal(0, .008, len(floor_px))))
    corners = np.asarray(slot_corners)
    midpoint = corners.mean(axis=0)
    if box_inside:
        center = .76 * corners[0] + .12 * (corners[1] + corners[3])
    else:
        # Move sideways past the mid-point of one side of the slot.
        center = midpoint + (corners[:2].mean(axis=0) - midpoint) * 2.4
    face = rng.uniform(-.07, .07, (180, 2)) * PIXELS_PER_M + center
    box = np.column_stack((face, rng.uniform(.10, .26, len(face))))
    return np.concatenate((ground, box)), center.tolist()
