#!/usr/bin/env python3
"""Evaluate local BEV and optional LiDAR alignment against surveyed floor marks."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull

from parking_overlay import pose_ground


LOCAL_ERROR_LIMIT_M = .020


def fit_xy(source, reference, allow_scale):
    src_center = source.mean(axis=0)
    ref_center = reference.mean(axis=0)
    centered = source - src_center
    left, singular, right = np.linalg.svd(centered.T @ (reference - ref_center))
    if np.linalg.det(left @ right) < 0:
        left[:, -1] *= -1
        singular[-1] *= -1
    rotation = left @ right
    scale = float(singular.sum() / np.square(centered).sum()) if allow_scale else 1.
    offset = ref_center - scale * (src_center @ rotation)
    return rotation, scale, offset


def audit_measurements(record):
    fit, check = record['fit'], record['check']
    rows = fit + check
    if len(fit) < 4 or len(check) < 2 or len({row['id'] for row in rows}) != len(rows):
        raise ValueError('Need four fitting marks and two distinct held-out marks')
    n = len(fit)
    reference = np.asarray([row['body_xy_m'] for row in rows],dtype=float)
    pixels = np.asarray([row['bev_uv_px'] for row in rows],dtype=float)
    if reference.shape != (len(rows),2) or pixels.shape != reference.shape:
        raise ValueError('Each mark needs a two-component measured position and image position')
    if not np.isfinite(reference).all() or not np.isfinite(pixels).all() or not ((0 <= pixels) & (pixels < 600)).all():
        raise ValueError('Invalid surveyed coordinate or image coordinate')
    if any(np.linalg.norm(reference[i]-reference[j]) < .05 for i in range(len(rows)) for j in range(i)):
        raise ValueError('Survey marks must refer to separate floor locations')
    floor_fit = reference[:n]
    singular = np.linalg.svd(floor_fit-floor_fit.mean(axis=0),compute_uv=False)
    if singular[-1]/np.sqrt(n) < .06:
        raise ValueError('Fitting marks must span a two-dimensional patch')
    hull = ConvexHull(floor_fit)
    equations = hull.equations
    in_region = bool(np.all(reference[n:] @ equations[:, :2].T + equations[:, 2] < 1e-6))

    def verify(source, allow_scale):
        if source.shape != reference.shape or not np.isfinite(source).all():
            raise ValueError('Invalid sensor mark coordinates')
        if np.linalg.svd(source[:n]-source[:n].mean(axis=0),compute_uv=False)[-1]/np.sqrt(n) < .03:
            raise ValueError('Sensor fit marks are degenerate')
        rotation, scale, offset = fit_xy(source[:n],floor_fit,allow_scale)
        corrected = scale * (source @ rotation) + offset
        errors = np.linalg.norm(corrected-reference,axis=1)
        return corrected, {'scale': scale, 'translation_m': offset.tolist(),
                           'yaw_deg': float(np.degrees(np.arctan2(rotation[0,1],rotation[0,0]))),
                           'fit_max_m': float(errors[:n].max()), 'held_out_max_m': float(errors[n:].max()),
                           'held_out_errors_m': dict(zip((row['id'] for row in check),errors[n:].tolist())),
                           'passes_local_gate': in_region and bool(errors.max() <= LOCAL_ERROR_LIMIT_M)}

    bev, bev_report = verify(np.asarray([pose_ground(p) for p in pixels]),True)
    result = {'bev_revision':record['bev_revision'], 'local_limit_m':LOCAL_ERROR_LIMIT_M,
              'held_out_inside_fit_region':in_region,'bev':bev_report,'lidar':None,
              'cross_sensor_held_out_max_m':None,'pair_passes_local_gate':False,
              'motion_authorized':False}
    if any('lidar_xy_m' in row for row in rows):
        lidar, lidar_report = verify(np.asarray([row['lidar_xy_m'] for row in rows],dtype=float),False)
        cross_error = float(np.linalg.norm(bev[n:]-lidar[n:],axis=1).max())
        result.update(lidar=lidar_report,cross_sensor_held_out_max_m=cross_error,
                      pair_passes_local_gate=bev_report['passes_local_gate'] and lidar_report['passes_local_gate']
                      and cross_error <= LOCAL_ERROR_LIMIT_M)
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('measurements',type=Path)
    args=parser.parse_args()
    try:
        result=audit_measurements(json.loads(args.measurements.read_text(encoding='utf-8')))
    except (OSError,TypeError,KeyError,ValueError) as exc:
        parser.error(str(exc))
    print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__=='__main__':
    main()
