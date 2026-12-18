"""Visualization filters in the measured vehicle coordinate system."""
import numpy as np
from scipy.spatial import cKDTree


def filter_vehicle_cloud(xyz, dimensions, near_m=.75, radius_m=.055, min_points=3):
    """Return separate self and isolated-point masks without altering sensor evidence."""
    length, width, height = dimensions
    x, y, z = xyz.T
    vehicle = ((np.abs(x) <= length / 2) & (np.abs(y) <= width / 2)
               & (z >= 0) & (z <= height))
    outside = np.flatnonzero(~vehicle)
    distances = np.hypot(x[outside], y[outside])
    near = distances <= near_m
    isolated = np.zeros(len(xyz), dtype=bool)
    if near.any():
        samples = xyz[outside[distances <= near_m + radius_m]]
        nearest, _ = cKDTree(samples).query(xyz[outside[near]], k=[min_points], distance_upper_bound=radius_m)
        isolated[outside[near]] = ~np.isfinite(nearest[:, 0])
    return vehicle, isolated
