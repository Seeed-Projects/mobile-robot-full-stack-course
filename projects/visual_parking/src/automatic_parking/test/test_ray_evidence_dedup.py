"""Repeated returns are one observation for each (cell, beam), even across batches."""
import numpy as np

from automatic_parking.ray_evidence import RayEvidenceGrid


def test_cells_preserve_distinct_beams_and_negative_grid_boundaries():
    grid = RayEvidenceGrid([], (0, 0, 0), (.49, .49, .26), cell=.025)
    samples = np.array([
        [[-.001, 0, .1], [-.010, .01, .1], [.025, 0, .1]],
        [[-.011, 0, .1], [-.010, .01, .1], [.025, 0, .1]],
    ])
    beams = np.array([42, -17])
    mask = np.array([[True, True, True], [True, True, False]])
    for _ in range(2):
        grid.record_rays(grid.low, samples, mask, beams)
    assert grid.low == {(-1, 0): {42, -17}, (1, 0): {42}}
    assert grid.cells(samples[:, :, :2]) == {(-1, 0), (1, 0)}
    assert grid.cells([]) == set()
