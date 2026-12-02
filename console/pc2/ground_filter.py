"""Ground-aware shadow scan for a levelled G1 map (metres, map Z up)."""
from dataclasses import dataclass
from functools import lru_cache
import os

import numpy as np
from scipy.spatial import cKDTree
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

ANGLE_MIN, ANGLE_MAX, ANGLE_INCREMENT = -3.1425926, 3.1415926, .007
RANGE_MIN, RANGE_MAX, SCAN_TIME = .2, 100., .1
BIN_COUNT = int(np.ceil((ANGLE_MAX - ANGLE_MIN) / ANGLE_INCREMENT))

TILE = .25
GROUND_BAND = .016
FIT_RADIUS = 7.
BODY_ENVELOPE_TOP = 1.80  # Conservative shadow setting above the measured floor.



@lru_cache(maxsize=2)
def _survey_cached(path, mtime_ns):
    survey = np.genfromtxt(path, delimiter=',', names=True, encoding='utf-8-sig')
    xyz = np.column_stack([survey['level_' + axis + '_m'] for axis in 'xyz'])
    if len(xyz) < 6 or not np.isfinite(xyz).all():
        raise ValueError('invalid independent floor survey')
    return cKDTree(xyz[:, :2]), xyz


def _survey(path):
    return _survey_cached(path, os.stat(path).st_mtime_ns)
_survey.cache_clear = _survey_cached.cache_clear


def _reference_at(position):
    try:
        tree, survey = _survey(os.environ.get('G1_FLOOR_SURVEY_CSV', ''))
    except (OSError, ValueError, KeyError):
        return np.nan
    distance, idx = tree.query(position[:2], k=6)
    if distance[0] > .5 or distance[-1] > 1.0:
        return np.nan
    return float(np.median(survey[idx, 2]))


def _extend_support(points, coeff, dense_xy):
    # Sparse beams also provide evidence, but an isolated return cannot certify
    # its own tile. Only connect nearby, mutually consistent tiles to dense seeds.
    close = np.abs(points[:, 2] - (points[:, :2] @ coeff[:2] + coeff[2])) < .010
    xy = np.vstack((dense_xy, points[close, :2]))
    tiles, inv = np.unique(np.floor(xy / TILE).astype(int), axis=0, return_inverse=True)
    counts = np.bincount(inv)
    centers = np.column_stack([np.bincount(inv, weights=xy[:, j])/counts for j in (0, 1)])
    tree = cKDTree(centers)
    pairs = tree.query_pairs(.48, output_type='ndarray')
    graph = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])),
                       shape=(len(tiles), len(tiles)))
    _, labels = connected_components(graph, directed=False)
    anchored = np.unique(labels[inv[:len(dense_xy)]])
    return cKDTree(centers[np.isin(labels, anchored)])


@dataclass
class FrameResult:
    valid: bool
    reason: str
    ground_mask: np.ndarray
    obstacle_mask: np.ndarray
    floor_coeff: object
    rotation: object = None
    translation: object = None
    support: object = None
    front_only: bool = False

    def classify_ground(self, xyz_base):
        """Apply this frame's frozen estimate to other returns from the same frame."""
        points = np.asarray(xyz_base, dtype=np.float64)
        if not self.valid:
            return np.zeros(len(points), dtype=bool)
        mask = _ground_mask(points @ self.rotation.T + self.translation, self.floor_coeff, self.support)
        return mask & (points[:, 0] >= 0) if self.front_only else mask


def _ground_mask(points, coeff, support):
    mask = np.zeros(len(points), dtype=bool)
    finite = np.isfinite(points).all(axis=1)
    delta = points[:, 2] - (points[:, :2] @ coeff[:2] + coeff[2])
    near = np.flatnonzero(finite & (np.abs(delta) <= GROUND_BAND))
    if len(near):
        # The plane is only usable near several observed, inlier floor tiles.
        # A convex hull alone would also remove points in holes in observed support.
        distances, _ = support.query(points[near, :2], k=3)
        mask[near] = (distances[:, 0] <= .34) & (distances[:, 2] <= .60)
    return mask


def _tile_samples(points):
    ij = np.floor(points[:, :2] / TILE).astype(np.int64)
    order = np.lexsort((points[:, 2], ij[:, 1], ij[:, 0]))
    ordered = points[order]
    boundaries = np.flatnonzero(np.any(np.diff(ij[order], axis=0), axis=1)) + 1
    starts = np.r_[0, boundaries]
    counts = np.diff(np.r_[starts, len(ordered)])
    def quantile(fraction):
        return ordered[starts + ((counts-1)*fraction).astype(int)]
    # Ignore vertically mixed tiles as seeds; their returns still enter the scan.
    clean = (counts >= 3) & (quantile(.85)[:, 2] - quantile(.15)[:, 2] < .040)
    return quantile(.5)[clean]


def _fit_floor(tiles, origin, reference):
    if len(tiles) < 18:
        return None
    xy = tiles[:, :2] - origin[:2]
    design = np.column_stack((xy, np.ones(len(xy))))
    z = tiles[:, 2]
    # A raised platform can outnumber real floor returns. Reject hypotheses with
    # a spatially distributed lower layer instead of simply taking the largest plane.
    triples = np.random.default_rng(41).integers(len(tiles), size=(96, 3))
    systems = design[triples]
    usable = np.abs(np.linalg.det(systems)) > .18
    if not usable.any():
        return None
    coeffs = np.linalg.solve(systems[usable], z[triples[usable]][:, :, None])[:, :, 0]
    plausible = ((np.linalg.norm(coeffs[:, :2], axis=1) < .11) &
                 (np.abs(coeffs[:, 2]-reference) <= .020))
    coeffs = coeffs[plausible]
    if not len(coeffs):
        return None
    err = z[:, None] - design @ coeffs.T
    votes = (np.abs(err) <= .019).sum(axis=0)
    votes[(err < -.028).sum(axis=0) > max(3, .065*len(z))] = 0
    best = int(np.argmax(votes))
    if votes[best] < max(18, .44*len(z)):
        return None
    coeff = coeffs[best]
    for _ in range(2):
        inliers = np.abs(z - design @ coeff) <= .020
        if inliers.sum() < 18:
            return None
        coeff = np.linalg.lstsq(design[inliers], z[inliers], rcond=None)[0]
    residual = z - design @ coeff
    inliers = np.abs(residual) <= .018
    if (inliers.sum() < max(18, .44*len(z)) or (residual < -.028).sum() > max(3, .065*len(z))
            or abs(coeff[2]-reference) > .020 or np.linalg.norm(coeff[:2]) >= .11):
        return None
    # A shallow regression through two horizontal levels may match the
    # independent floor anchor beneath the robot while erasing a step ahead.
    # A jump between nearby, internally smooth tile medians on both sides
    # cannot be represented by a single ground plane.
    left, right = cKDTree(xy).query_pairs(.65, output_type='ndarray').T
    higher = residual[left] > residual[right]
    hi_pair, lo_pair = np.where(higher, left, right), np.where(higher, right, left)
    local_jump = ((residual[hi_pair]-residual[lo_pair] > .0215) &
                  (residual[hi_pair] > .006) & (residual[lo_pair] < -.005) &
                  (np.maximum(np.abs(residual[left]), np.abs(residual[right])) < .05))
    hi, lo = hi_pair[local_jump], lo_pair[local_jump]
    if len(np.unique(hi)) >= 3 and len(np.unique(lo)) >= 3:
        midpoints = (xy[hi] + xy[lo]) * .5
        # Require repeated evidence at one edge, not isolated measurements
        # from different walls across the field of view.
        groups = cKDTree(midpoints)
        for center in midpoints:
            neighbors = groups.query_ball_point(center, .65)
            if len(np.unique(hi[neighbors])) >= 3 and len(np.unique(lo[neighbors])) >= 3:
                return None
    spread = np.linalg.eigvalsh(np.cov(xy[inliers].T))
    if spread[0] < .22**2 or spread[1] < .60**2:
        return None
    coeff[2] -= coeff[:2] @ origin[:2]
    return coeff, tiles[inliers, :2]


def filter_frame(xyz_base, rotation_map_from_base, translation_map_from_base, *, front_preview=False):
    """Estimate floor in map at acquisition time, classify in the input's original order.

    The height prior is specific to the map the robot is localized in. No plane or
    stale plane is reused on failure. Consumers must gate scan publication on valid.
    """
    xyz = np.asarray(xyz_base, dtype=np.float64)
    if xyz.ndim != 2 or xyz.shape[1] != 3:
        raise ValueError('expected an N x 3 point cloud')
    R = np.asarray(rotation_map_from_base, dtype=np.float64)
    t = np.asarray(translation_map_from_base, dtype=np.float64)
    def invalid(reason):
        return FrameResult(False, reason, np.zeros(len(xyz), bool),
                           np.isfinite(xyz).all(axis=1), None)
    if (R.shape != (3, 3) or t.shape != (3,) or not np.isfinite(t).all()
            or not np.isfinite(R).all() or not np.allclose(R.T @ R, np.eye(3), atol=1e-5)
            or not np.isclose(np.linalg.det(R), 1., atol=1e-5)):
        return invalid('invalid_transform')
    reference = height_origin = _reference_at(t)
    if not np.isfinite(reference):
        return invalid('missing_independent_floor_reference')
    if not .65 <= t[2]-height_origin <= 1.65:
        return invalid('map_height_inconsistent')
    points = xyz @ R.T + t
    finite = np.isfinite(xyz).all(axis=1)
    r = np.hypot(xyz[:, 0], xyz[:, 1])
    fit_region = finite & (xyz[:, 0] >= 0) if front_preview else finite
    seeds = points[fit_region & (r >= RANGE_MIN) & (r <= FIT_RADIUS) &
                   (points[:, 2] >= height_origin-.22) & (points[:, 2] <= height_origin+.075)]
    if len(seeds):
        stree, _ = _survey(os.environ.get('G1_FLOOR_SURVEY_CSV', ''))
        seeds = seeds[stree.query(seeds[:, :2])[0] <= .45]
    if len(seeds) < 54:
        return invalid('insufficient_ground_samples')
    model = _fit_floor(_tile_samples(seeds), t, reference)
    if model is None:
        return invalid('ambiguous_or_unsupported_floor')
    coeff, dense_xy = model
    # Even a narrow strip of credible returns below the fit can be the real
    # floor beside a platform; do not discard it just because it is outvoted.
    below = seeds[:, 2] - (seeds[:, :2] @ coeff[:2] + coeff[2]) < -.032
    if below.any():
        lower_cells, counts = np.unique(np.floor(seeds[below, :2]/TILE).astype(int),
                                        axis=0, return_counts=True)
        witnessed = lower_cells[counts >= 3]
        if len(witnessed) >= 3 and np.max(np.ptp(witnessed, axis=0))*TILE >= .5:
            return invalid('competing_lower_surface')
    support = _extend_support(seeds, coeff, dense_xy)
    ground = _ground_mask(points, coeff, support) & fit_region
    # Union with the old WK band preserves legacy obstacles. Extra low and
    # suspended returns are selected by height above the local floor. Outside
    # reliable support, uncertain low returns are retained, including drops.
    height = points[:, 2] - (points[:, :2] @ coeff[:2] + coeff[2])
    wk_band = (xyz[:, 2] >= -1.) & (xyz[:, 2] <= .15)
    obstacle = finite & ~ground & (wk_band | (height <= BODY_ENVELOPE_TOP))
    return FrameResult(True, 'ok', ground, obstacle, coeff, R.copy(), t.copy(), support, front_preview)


def project_scan(xyz_base, obstacle_mask):
    """Nearest retained return per original WK beam; empty bins have infinite range."""
    xyz = np.asarray(xyz_base)
    mask = np.asarray(obstacle_mask)
    if xyz.ndim != 2 or xyz.shape[1] != 3 or mask.shape != (len(xyz),) or mask.dtype != bool:
        raise ValueError('expected N x 3 points and a matching boolean inclusion mask')
    xy = xyz[mask & np.isfinite(xyz).all(axis=1), :2].astype(np.float64, copy=False)
    radii = np.hypot(xy[:, 0], xy[:, 1])
    angles = np.arctan2(xy[:, 1], xy[:, 0])
    include = (radii >= RANGE_MIN) & (radii <= RANGE_MAX) & (angles >= ANGLE_MIN) & (angles <= ANGLE_MAX)
    beams = np.floor((angles[include] - ANGLE_MIN) / ANGLE_INCREMENT).astype(int)
    ranges = np.full(BIN_COUNT, np.inf, dtype=np.float32)
    np.minimum.at(ranges, beams, radii[include])
    return ranges
