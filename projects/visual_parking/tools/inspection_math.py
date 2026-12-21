"""Diagnostics for the workbench evidence and the stationary raw LiDAR."""
import math

import cv2
import numpy as np

SIDES = ("front", "right", "rear", "left")


def similarity_fit(source, target):
    """Fit a handedness-preserving isotropic 2D correction for replay."""
    a = source - source.mean(axis=0)
    b = target - target.mean(axis=0)
    energy = float(np.sum(a*a))
    if energy < 1e-9 or np.linalg.matrix_rank(a) < 2:
        raise ValueError("insufficient spread in survey points")
    u, singular, vh = np.linalg.svd(a.T @ b)
    fix = np.diag([1, 1 if np.linalg.det(u @ vh) > 0 else -1])
    rotation = u @ fix @ vh
    scale = float(singular @ np.diag(fix) / energy)
    shift = target.mean(axis=0) - scale*source.mean(axis=0) @ rotation
    return rotation, scale, shift


def replay_survey(checks):
    """Train on three surveyed sides and report the untouched fourth."""
    pairs = {}
    for side in SIDES:
        record = checks.get(side, {})
        if not (record.get("independent") is True and record.get("survey_confirmed") is True):
            return None
        target = np.asarray(record.get("expected", []), dtype=float)
        if target.ndim != 2 or target.shape[1] != 2 or len(target) < 6:
            return None
        sources = [np.asarray(x, dtype=float) for x in record.get("projected", {}).values()]
        if not sources or any(x.shape != target.shape or not np.isfinite(x).all() for x in sources):
            return None
        pairs[side] = np.concatenate(sources), np.tile(target, (len(sources),1))
    folds = []
    for hold in SIDES:
        source, target = pairs[hold]
        train = [pair for name,pair in pairs.items() if name != hold]
        rot,scale,shift = similarity_fit(np.concatenate([p[0] for p in train]),
                                         np.concatenate([p[1] for p in train]))
        error = np.linalg.norm(scale*source @ rot+shift-target, axis=1)
        original = np.linalg.norm(source-target, axis=1)
        folds.append({"side":hold, "raw_p95_mm":round(1000*float(np.quantile(original,.95)),1),
                      "replay_p95_mm":round(1000*float(np.quantile(error,.95)),1),
                      "yaw_deg":round(math.degrees(math.atan2(rot[0,1],rot[0,0])),2),
                      "scale":round(scale,5)})
    return {"method":"leave_one_side_out_similarity", "used_for_projection":False, "sides":folds}


def calibration_status(status):
    checks = []
    for side in SIDES:
        data = status.get("checks", {}).get(side, {})
        projected = data.get("projected", {})
        expected = np.asarray(data.get("expected", []), dtype=float)
        bias = {}
        if expected.shape and expected.ndim == 2 and expected.shape[1] == 2:
            for camera, values in projected.items():
                values = np.asarray(values, dtype=float)
                if values.shape == expected.shape and np.isfinite(values).all():
                    bias[camera] = np.median(values-expected, axis=0).round(5).tolist()
        checks.append({
            "side": side, "passed": data.get("passed") is True,
            "independent": data.get("independent") is True and data.get("survey_confirmed") is True,
            "position": data.get("position"), "points": len(data.get("ids", [])),
            "seam_m": data.get("seam_m"), "absolute_m": data.get("absolute_m", {}),
            "scale_error": data.get("scale_error"), "bias_xy_m": bias,
        })
    try:
        replay = replay_survey(status.get("checks", {}))
    except (ValueError, np.linalg.LinAlgError):
        replay = None
    return {
        "id": status.get("id"), "revision": status.get("revision"),
        "accepted": status.get("accepted") is True, "sides": checks,
        "layout": status.get("layout", {}), "body": status.get("body"),
        "unobserved_pct": status.get("unobserved"),
        "coverage": status.get("coverage_fractions", {}),
        "preview_pct": status.get("preview_coverage_pct", {}).get("edge_preview"),
        "nominal_view_m": 4.0, "pixels": 600, "replay": replay,
        "limits": {"absolute_m": .03, "seam_m": .03, "scale_error": .02, "unobserved_pct": 5},
    }


def line_segments(image, support):
    """Return bright straight edges from the actual preview in pixel space."""
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    white = np.uint8((gray >= 130) & support) * 255
    white = cv2.morphologyEx(white, cv2.MORPH_OPEN, np.ones((2, 2), np.uint8))
    edges = cv2.Canny(white, 42, 122)
    lines = cv2.HoughLinesP(edges, 1, np.pi/180, 23, minLineLength=22, maxLineGap=11)
    if lines is None:
        return []
    values = []
    for x0, y0, x1, y1 in lines.reshape(-1, 4):
        x0, y0, x1, y1 = map(int, (x0, y0, x1, y1))
        length = math.hypot(x1-x0, y1-y0)
        values.append([x0, y0, x1, y1, round(length, 1)])
    return sorted(values, key=lambda line: line[4], reverse=True)[:70]


def floor_plane(points, seed=12, mount_xyz=(.20,.15,.26)):
    """Fit a candidate ground plane in LiDAR axes and quantify support."""
    p = np.asarray(points, dtype=float).reshape(-1, 3)
    p = p[np.isfinite(p).all(axis=1)]
    r = np.linalg.norm(p[:, :2], axis=1)
    p = p[(r >= .42) & (r <= 3.3) & (p[:, 2] < -.06) & (p[:, 2] > -1.1)]
    if len(p) < 80:
        return {"usable": False, "reason": "insufficient_low_returns", "samples": len(p)}
    rng = np.random.default_rng(seed)
    if len(p) > 6500:
        p = p[rng.choice(len(p), size=6500, replace=False)]
    best = np.zeros(len(p), dtype=bool)
    for _ in range(75):
        a, b, c = p[rng.choice(len(p), 3, replace=False)]
        normal = np.cross(b-a, c-a)
        norm = np.linalg.norm(normal)
        if norm < .006:
            continue
        normal /= norm
        if abs(normal[2]) < .90:
            continue
        inliers = np.abs(np.einsum("ij,j->i", p-a, normal)) <= .025
        if inliers.sum() > best.sum():
            best = inliers
    if best.sum() < 75:
        return {"usable": False, "reason": "no_dominant_plane", "samples": len(p)}
    for _ in range(2):
        plane_points = p[best]
        centroid = plane_points.mean(axis=0)
        _, _, vh = np.linalg.svd(plane_points-centroid, full_matrices=False)
        n = vh[-1]
        if n[2] < 0:
            n = -n
        residual = np.abs(np.einsum("ij,j->i", p-centroid, n))
        best = residual <= .025
        if best.sum() < 75:
            return {"usable": False, "reason": "weak_inlier_support", "samples": len(p)}
    points = p[best]
    spread = np.quantile(points[:, :2], .95, axis=0) - np.quantile(points[:, :2], .05, axis=0)
    cells = len(np.unique(np.floor(points[:, :2] / .25).astype(int), axis=0))
    height = float(-n @ centroid / n[2])
    usable = n[2] > .9 and best.mean() >= .25 and min(spread) > .35 and cells >= 12 and height > 0
    return {
        "usable": bool(usable), "reason": None if usable else "limited_plane_coverage",
        "normal_xyz": n.round(6).tolist(),
        "height_z_m": round(height, 4), "tilt_deg": round(math.degrees(math.acos(float(np.clip(n[2], -1, 1)))), 2),
        "normal_angle_x_deg": round(math.degrees(math.atan2(n[0], n[2])), 2),
        "normal_angle_y_deg": round(math.degrees(math.atan2(n[1], n[2])), 2),
        "p95_m": round(float(np.quantile(residual[best], .95)), 4),
        "samples": len(p), "inliers": int(best.sum()), "inlier_pct": round(100*float(best.mean()), 1),
        "span_xy_m": spread.round(3).tolist(), "support_cells": cells,
        "reference_mount_xyz_m": list(mount_xyz),
        "height_delta_m": round(height-mount_xyz[2], 4),
        "agrees_with_reference_height": bool(abs(height-mount_xyz[2]) <= .04),
        "mount_verified": False,
    }


def floor_candidates(points, mount_xyz):
    """Report a second, explicitly prior-constrained floor candidate."""
    points = np.asarray(points,dtype=float).reshape(-1,3)
    dominant = floor_plane(points,mount_xyz=mount_xyz)
    prior_window_m = .075
    near_height = points[np.abs(points[:,2] + mount_xyz[2]) <= prior_window_m]
    candidate = floor_plane(near_height,mount_xyz=mount_xyz)
    return {**dominant, 'height_prior_window_m': prior_window_m,
            'mount_height_candidate': candidate}
