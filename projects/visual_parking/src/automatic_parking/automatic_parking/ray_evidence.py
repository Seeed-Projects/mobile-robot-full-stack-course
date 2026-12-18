"""Diagnostic 2.5D evidence from real LiDAR endpoints and their preceding rays."""
import numpy as np


class RayEvidenceGrid:
    def __init__(self, xyz, origin, dimensions, cell=.055, ground_band=.035, max_height=1.):
        self.cell = cell
        points = np.asarray(xyz, dtype=float).reshape(-1, 3)
        points = points[np.isfinite(points).all(axis=1)]
        xy_limit = (np.abs(points[:, :2]) <= 3).all(axis=1)
        points = points[xy_limit & (points[:, 2] >= -ground_band) & (points[:, 2] <= max_height)]
        z = points[:, 2]
        self.ground = self.cells(points[np.abs(z) <= ground_band, :2])
        self.occupied = self.cells(points[z > ground_band, :2])
        self.low, self.body = {}, {}
        length, width, height = dimensions
        band_split = max(2 * ground_band, .45 * height)

        # Bound work per scan. Sampling can only reduce coverage, never create it.
        if len(points) > 3200:
            points = points[np.linspace(0, len(points) - 1, 3200, dtype=int)]
        origin = np.asarray(origin, dtype=float)
        for begin in range(0, len(points), 400):
            rays = points[begin:begin + 400] - origin
            distances = np.linalg.norm(rays, axis=1)
            rays = rays[distances >= .15]
            distances = distances[distances >= .15]
            if not len(rays):
                continue
            azimuth = np.floor(np.degrees(np.arctan2(rays[:, 1],rays[:, 0]))).astype(int)
            elevation = np.floor(np.degrees(np.arctan2(rays[:, 2],np.linalg.norm(rays[:, :2],axis=1)))).astype(int)
            beams = azimuth * 181 + elevation
            steps = np.arange(.10, distances.max(), cell / 2)
            samples = origin + (rays / distances[:, None])[:, None, :] * steps[None, :, None]
            x, y, sz = samples.transpose(2, 0, 1)
            before_hit = steps[None, :] < distances[:, None] - cell
            inside_body = (np.abs(x) < length / 2) & (np.abs(y) < width / 2) & (sz >= 0) & (sz <= height)
            # The measured ray must not pass through our own physical envelope.
            visible = before_hit & ~np.any(inside_body & before_hit, axis=1)[:, None]
            self.record_rays(self.low, samples, visible & (sz > ground_band) & (sz <= band_split), beams)
            self.record_rays(self.body, samples, visible & (sz > band_split) & (sz <= height), beams)

    def record_rays(self, layer, samples, mask, beams):
        rays,steps = np.nonzero(mask)
        bins = np.floor(samples[rays,steps,:2] / self.cell).astype(int)
        # The destination already deduplicates beams per cell. Avoid sorting and
        # unboxing a structured (cell x, cell y, beam) array for every batch.
        x = bins[:, 0].tolist()
        y = bins[:, 1].tolist()
        for cell, beam in zip(zip(x, y), beams[rays].tolist()):
            if cell not in layer:
                layer[cell] = set()
            layer[cell].add(beam)

    def cells(self, xy):
        bins = np.floor(np.asarray(xy).reshape(-1, 2) / self.cell).astype(int)
        return set(zip(bins[:, 0].tolist(), bins[:, 1].tolist()))

    def evaluate(self, region, dimensions=None, current_pose=None):
        targets = self.cells(region)
        occupied = targets & self.occupied
        existing = set()
        if current_pose is not None:
            x, y, yaw = current_pose
            margin = np.sqrt(2) * self.cell / 2
            c, s = np.cos(yaw), np.sin(yaw)
            for i, j in targets:
                dx, dy = (i + .5) * self.cell - x, (j + .5) * self.cell - y
                if (abs(c*dx+s*dy) <= dimensions[0]/2-margin
                        and abs(-s*dx+c*dy) <= dimensions[1]/2-margin):
                    existing.add((i, j))
        required = targets - existing
        observed = {key for key in required & self.low.keys() & self.body.keys()
                    if len(self.low[key] | self.body[key]) >= 2}
        unknown = required - observed - occupied
        state = 'occupied' if occupied else 'free' if required and not unknown else 'unknown'
        return {'state': state, 'cells': len(targets), 'already_under_vehicle': len(existing),
                'visible_clear': len(observed - occupied), 'unknown': len(unknown),
                'obstacle': len(occupied), 'ground_hits': len(targets & self.ground)}
